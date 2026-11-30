// ===========================================================================
// renderer_tests — BVH build, intersect, primIndex, occluded
// assert based: run in Debug. Image outputs go to RENDERER_OUTPUT_DIR.
// ===========================================================================

#include <cassert>
#include <cmath>
#include <iostream>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "math/vec3.h"
#include "core/ray.h"
#include "core/camera.h"
#include "geometry/hit.h"
#include "geometry/triangle.h"
#include "geometry/mesh_gen.h"
#include "accel/aabb.h"
#include "accel/bvh.h"
#include "scene/obj_loader.h"
#include "util/rng.h"

#include "test_util.h"
#include "tests.h"

// BVH
// ---------------------------------------------------------------------------

// outer 가 inner 를 포함하는지 (경계 포함, 부동소수점 여유 eps)
static bool boxContains(AABB const& outer, AABB const& inner, double eps = 1e-12) {
    for (int i = 0; i < 3; ++i) {
        if (inner.min[i] < outer.min[i] - eps) return false;
        if (inner.max[i] > outer.max[i] + eps) return false;
    }
    return true;
}

static bool sameTriangle(Triangle const& a, Triangle const& b) {
    return approx(a.v0, b.v0) && approx(a.v1, b.v1) && approx(a.v2, b.v2);
}

struct BvhStats {
    int nodes = 0;
    int leaves = 0;
    int maxDepth = 0;
    double avgLeafSize = 0.0;
};

// 빌드 결과가 BVH 불변 조건을 모두 지키는지 검사하고 통계를 돌려줌
//  - triangleCount == N, nodeCount <= 2N - 1
//  - primIndices 는 0 ~ N-1 의 순열
//  - triangles[k] == input[primIndices[k]]
//  - 내부 노드: 자식 인덱스 범위 OK, 두 자식 박스 ⊆ 부모 박스
//  - 리프: 리프 박스 ⊇ 자기 삼각형 bounds, primCount <= kMaxPrimsInLeaf
//          (넘으면 중심이 전부 같아서 일찍 멈춘 경우여야 함)
//  - 리프 구간들이 [0, N) 을 겹침 없이 정확히 한 번씩 덮음
//  - 모든 노드를 정확히 한 번 방문 (끊긴 노드 / 중복 연결 없음)
static BvhStats validateBvh(BVH const& bvh, std::vector<Triangle> const& input) {
    int const n = static_cast<int>(input.size());
    std::vector<BVHNode> const& nodes = bvh.getNodes();
    std::vector<Triangle> const& tris = bvh.getTriangles();
    std::vector<int> const& primIndices = bvh.getPrimIndices();

    BvhStats stats;
    if (n == 0) {
        assert(bvh.nodeCount() == 0 && bvh.triangleCount() == 0);
        return stats;
    }

    // 개수
    assert(bvh.triangleCount() == n);
    assert(static_cast<int>(primIndices.size()) == n);
    assert(bvh.nodeCount() >= 1 && bvh.nodeCount() <= 2 * n - 1);

    // primIndices 는 순열
    {
        std::vector<int> seen(n, 0);
        for (int idx : primIndices) {
            assert(idx >= 0 && idx < n);
            ++seen[idx];
        }
        for (int c : seen) assert(c == 1);
    }

    // 재배열된 삼각형 == 원본[primIndices[k]]
    for (int k = 0; k < n; ++k) {
        assert(sameTriangle(tris[k], input[primIndices[k]]));
    }

    // 트리 순회 (스택): 구조 / 박스 포함 / 리프 구간 / 방문 횟수
    std::vector<int> covered(n, 0);
    std::vector<int> visitedNode(nodes.size(), 0);
    std::vector<std::pair<int, int>> stack;   // (노드 번호, 깊이)
    stack.push_back({ 0, 0 });
    int leafPrimSum = 0;

    while (!stack.empty()) {
        auto [nodeIndex, depth] = stack.back();
        stack.pop_back();

        assert(nodeIndex >= 0 && nodeIndex < bvh.nodeCount());
        ++visitedNode[nodeIndex];
        ++stats.nodes;
        if (depth > stats.maxDepth) stats.maxDepth = depth;

        BVHNode const& node = nodes[nodeIndex];
        assert(!node.bounds.isEmpty());

        if (node.isLeaf()) {
            ++stats.leaves;
            leafPrimSum += node.primCount;
            assert(node.firstPrim >= 0 && node.firstPrim + node.primCount <= n);

            for (int k = node.firstPrim; k < node.firstPrim + node.primCount; ++k) {
                ++covered[k];
                assert(boxContains(node.bounds, tris[k].bounds()));
            }

            // 최대 크기를 넘는 리프는 "중심이 전부 같은" 경우에만 허용
            if (node.primCount > BVH::kMaxPrimsInLeaf) {
                Point3 c0 = tris[node.firstPrim].bounds().centroid();
                for (int k = node.firstPrim + 1; k < node.firstPrim + node.primCount; ++k) {
                    assert(approx(tris[k].bounds().centroid(), c0));
                }
            }
        }
        else {
            int left = node.leftChild;
            int right = left + 1;
            assert(left > nodeIndex);                      // 자식은 항상 부모 뒤에 추가됨
            assert(right < bvh.nodeCount());
            assert(boxContains(node.bounds, nodes[left].bounds));
            assert(boxContains(node.bounds, nodes[right].bounds));
            stack.push_back({ left, depth + 1 });
            stack.push_back({ right, depth + 1 });
        }
    }

    for (int c : covered) assert(c == 1);                  // 리프가 [0, N) 을 정확히 한 번씩
    for (int v : visitedNode) assert(v == 1);              // 모든 노드를 정확히 한 번
    assert(stats.nodes == bvh.nodeCount());

    stats.avgLeafSize = static_cast<double>(leafPrimSum) / stats.leaves;
    return stats;
}

static void printBvhStats(char const* label, int triangleCount, BvhStats const& s) {
    std::cout << "  " << label << ": triangles " << triangleCount
        << ", nodes " << s.nodes
        << ", leaves " << s.leaves
        << ", max depth " << s.maxDepth
        << ", avg leaf " << s.avgLeafSize << "\n";
}

// 빈 입력 / 1개 / 리프 크기 이하 / 같은 삼각형 여러 개 / 큰 메쉬 / 재빌드
void testBvhBuild() {
    Triangle const tri(Point3(-1, -1, -2), Point3(1, -1, -2), Point3(0, 1, -2));

    // 빈 입력
    {
        BVH bvh;
        std::vector<Triangle> input;
        bvh.build(input);
        validateBvh(bvh, input);
    }

    // 삼각형 1개 → 루트가 곧 리프
    {
        BVH bvh;
        std::vector<Triangle> input = { tri };
        bvh.build(input);
        validateBvh(bvh, input);
        assert(bvh.nodeCount() == 1);
        assert(bvh.getNodes()[0].isLeaf() && bvh.getNodes()[0].primCount == 1);
    }

    // 리프 최대 크기 이하 → 노드 1개
    {
        BVH bvh;
        std::vector<Triangle> input = makeGridMesh(1, 1, 2.0, 2.0, -2.0);   // 2개
        assert(static_cast<int>(input.size()) <= BVH::kMaxPrimsInLeaf);
        bvh.build(input);
        validateBvh(bvh, input);
        assert(bvh.nodeCount() == 1 && bvh.getNodes()[0].isLeaf());
    }

    // 같은 삼각형 10개 → 중심이 전부 같음 → 무한 재귀 없이 리프 하나
    {
        BVH bvh;
        std::vector<Triangle> input(10, tri);
        bvh.build(input);
        validateBvh(bvh, input);
        assert(bvh.nodeCount() == 1);
        assert(bvh.getNodes()[0].isLeaf() && bvh.getNodes()[0].primCount == 10);
    }

    // 큰 메쉬: 메쉬 구 + 격자
    {
        std::vector<Triangle> input = makeUvSphereMesh(32, 16, 0.5, Point3(0, 0, -1));
        std::vector<Triangle> grid = makeGridMesh(10, 10, 4.0, 4.0, -3.0);
        input.insert(input.end(), grid.begin(), grid.end());
        int const n = static_cast<int>(input.size());           // 960 + 200 = 1160

        BVH bvh;
        bvh.build(input);
        BvhStats s = validateBvh(bvh, input);
        printBvhStats("sphere 32x16 + grid 10x10", n, s);

        // median split 은 매 단계 개수를 반으로 → 깊이 <= ceil(log2(N))
        int const depthBound = static_cast<int>(std::ceil(std::log2(static_cast<double>(n))));
        assert(s.maxDepth <= depthBound);
        assert(s.leaves == (s.nodes + 1) / 2);                  // 이진 트리: 리프 = 내부 노드 + 1

        // 재빌드: 이전 결과가 남지 않아야 함
        std::vector<Triangle> small = { tri };
        bvh.build(small);
        validateBvh(bvh, small);
        assert(bvh.nodeCount() == 1 && bvh.triangleCount() == 1);
    }

    // 더 큰 메쉬: Day 6 측정용 크기 (Debug 에서도 수 초 이내)
    {
        std::vector<Triangle> input = makeUvSphereMesh(128, 64, 0.5, Point3(1.4, 0, -1.2));
        BVH bvh;
        bvh.build(input);
        BvhStats s = validateBvh(bvh, input);
        printBvhStats("sphere 128x64", static_cast<int>(input.size()), s);
    }

    std::cout << "[pass] BVH build\n";
}

// BVH traversal
// ---------------------------------------------------------------------------

// 기준 구현: 삼각형 전체를 closestT 를 줄여가며 순회
static bool linearIntersect(std::vector<Triangle> const& tris, Ray const& ray,
    double tMin, double tMax, HitRecord& rec) {
    bool hit = false;
    double closestT = tMax;
    for (Triangle const& tri : tris) {
        if (tri.intersect(ray, tMin, closestT, rec)) {
            hit = true;
            closestT = rec.t;
        }
    }
    return hit;
}

// 레이 하나를 BVH 와 선형 순회에 넣고 결과가 같은지 확인. 맞았으면 true
static bool checkSameHit(BVH const& bvh, std::vector<Triangle> const& tris,
    Ray const& ray, double tMin, double tMax) {
    HitRecord recLinear, recBvh;
    bool hitLinear = linearIntersect(tris, ray, tMin, tMax, recLinear);
    bool hitBvh = bvh.intersect(ray, tMin, tMax, recBvh);

    assert(hitLinear == hitBvh);
    if (hitLinear) {
        assert(approx(recLinear.t, recBvh.t));
        assert(approx(recLinear.hitPoint, recBvh.hitPoint, 1e-9));
        assert(approx(length(recBvh.normal), 1.0));
    }
    return hitLinear;
}

// 테스트 씬: 메쉬 구 두 개 + 뒤쪽 격자 벽 (구끼리, 구와 벽이 화면에서 겹치도록)
static std::vector<Triangle> makeBvhTestScene() {
    std::vector<Triangle> tris = makeUvSphereMesh(32, 16, 0.5, Point3(0, 0, -1));
    std::vector<Triangle> sphereB = makeUvSphereMesh(64, 32, 0.5, Point3(0.6, 0.1, -1.6));
    std::vector<Triangle> wall = makeGridMesh(12, 8, 6.0, 4.0, -3.0);
    tris.insert(tris.end(), sphereB.begin(), sphereB.end());
    tris.insert(tris.end(), wall.begin(), wall.end());
    return tris;
}

// 빈 BVH / 삼각형 1개 / 카메라 레이 / 무작위 레이 / tMax 경계 / false 일 때 rec 유지
void testBvhIntersect() {
    // 빈 BVH → 항상 false, rec 그대로
    {
        BVH bvh;
        bvh.build({});
        HitRecord rec;
        rec.t = 123.0;
        assert(!bvh.intersect(Ray(Point3(0, 0, 0), Vec3(0, 0, -1)), 1e-4, kInf, rec));
        assert(approx(rec.t, 123.0));
    }

    // 삼각형 1개 → Triangle::intersect 와 같은 결과
    {
        Triangle tri(Point3(-1, -1, -2), Point3(1, -1, -2), Point3(0, 1, -2));
        std::vector<Triangle> tris = { tri };
        BVH bvh;
        bvh.build(tris);

        HitRecord rec;
        assert(bvh.intersect(Ray(Point3(0, 0, 0), Vec3(0, 0, -1)), 1e-4, kInf, rec));
        assert(approx(rec.t, 2.0));
        assert(approx(rec.normal, Vec3(0, 0, 1)));

        rec.t = 123.0;
        assert(!bvh.intersect(Ray(Point3(0, 3, 0), Vec3(0, 0, -1)), 1e-4, kInf, rec));
        assert(approx(rec.t, 123.0));                          // false 면 rec 그대로
    }

    std::vector<Triangle> const tris = makeBvhTestScene();
    BVH bvh;
    bvh.build(tris);

    // 카메라 레이 (실제 렌더와 같은 카메라, Debug 속도 때문에 4픽셀 간격)
    int cameraRays = 0, cameraHits = 0;
    {
        Camera camera(90.0, kTestWidth, kTestHeight);
        constexpr int kStride = 4;
        for (int y = 0; y < kTestHeight; y += kStride) {
            for (int x = 0; x < kTestWidth; x += kStride) {
                Ray ray = camera.generateRay(x + 0.5, y + 0.5);
                ++cameraRays;
                if (checkSameHit(bvh, tris, ray, 1e-4, kInf)) ++cameraHits;
            }
        }
        assert(cameraHits > 0 && cameraHits < cameraRays);     // 맞는 레이와 빗나가는 레이가 둘 다 있어야 의미 있음
    }

    // 무작위 레이 (고정 시드 → 실패하면 같은 입력으로 재현 가능)
    int randomRays = 0, randomHits = 0;
    {
        std::mt19937 rng(20261012);
        std::uniform_real_distribution<double> pos(-3.0, 3.0);
        std::uniform_real_distribution<double> dir(-1.0, 1.0);
        std::uniform_real_distribution<double> range(0.1, 5.0);

        for (int i = 0; i < 3000; ++i) {
            Point3 origin(pos(rng), pos(rng), pos(rng));
            Vec3 d(dir(rng), dir(rng), dir(rng));
            if (lengthSquared(d) < 1e-6) continue;
            Ray ray(origin, normalize(d));
            double tMax = (i % 3 == 0) ? range(rng) : kInf;    // 1/3 은 짧은 tMax
            ++randomRays;
            if (checkSameHit(bvh, tris, ray, 1e-4, tMax)) ++randomHits;
        }
        assert(randomHits > 0);
    }

    // tMax 경계: 가장 가까운 교차 t 바로 앞에서 끊으면 false, 바로 뒤면 true
    {
        Camera camera(90.0, kTestWidth, kTestHeight);
        Ray ray = camera.generateRay(kTestWidth / 2 + 0.5, kTestHeight / 2 + 0.5);   // 정중앙 → 앞쪽 구

        HitRecord rec;
        assert(linearIntersect(tris, ray, 1e-4, kInf, rec));
        double const t = rec.t;

        HitRecord before;
        before.t = 123.0;
        assert(!bvh.intersect(ray, 1e-4, t - 1e-6, before));
        assert(approx(before.t, 123.0));

        HitRecord after;
        assert(bvh.intersect(ray, 1e-4, t + 1e-6, after));
        assert(approx(after.t, t));
    }

    std::cout << "  traversal: " << tris.size() << " triangles, "
        << cameraRays << " camera rays (" << cameraHits << " hits), "
        << randomRays << " random rays (" << randomHits << " hits)\n";
    std::cout << "[pass] BVH intersect\n";
}

// ---------------------------------------------------------------------------
// BVH primIndex
// ---------------------------------------------------------------------------

// BVH 가 알려준 primIndex 가 실제로 맞은 삼각형인지 확인. 맞았으면 true
//  - primIndex 범위
//  - 재배열된 삼각형 == 원래 입력[primIndices[primIndex]]
//  - 그 삼각형 하나만 검사해도 같은 t 로 맞음
//    (공유 변 위에서는 이웃 삼각형도 같은 t 라 "어느 삼각형"인지 대신 "같은 t 로 맞는지"를 비교)
static bool checkPrimIndex(const BVH& bvh, const std::vector<Triangle>& input,
    const Ray& ray, double tMin, double tMax) {
    HitRecord rec;
    rec.primIndex = 777;                                   // 빗나가면 그대로 남아야 함
    if (!bvh.intersect(ray, tMin, tMax, rec)) {
        assert(rec.primIndex == 777);
        return false;
    }

    const int n = static_cast<int>(input.size());
    assert(rec.primIndex >= 0 && rec.primIndex < n);

    const Triangle& reordered = bvh.getTriangles()[rec.primIndex];
    const int original = bvh.getPrimIndices()[rec.primIndex];
    assert(original >= 0 && original < n);
    const Triangle& source = input[original];
    assert(approx(reordered.v0, source.v0) && approx(reordered.v1, source.v1) && approx(reordered.v2, source.v2));

    HitRecord single;
    assert(source.intersect(ray, tMin, tMax, single));
    assert(approx(single.t, rec.t));
    return true;
}

// 삼각형 1개 / 삼각형마다 다른 위치 (번호 → 위치가 1:1) / 카메라 레이 / 무작위 레이 / 빗나감
void testBvhPrimIndex() {
    // 삼각형 1개 → primIndex 0, 원래 번호 0
    {
        std::vector<Triangle> input = { Triangle(Point3(-1, -1, -2), Point3(1, -1, -2), Point3(0, 1, -2)) };
        BVH bvh;
        bvh.build(input);

        HitRecord rec;
        assert(bvh.intersect(Ray(Point3(0, 0, 0), Vec3(0, 0, -1)), 1e-4, kInf, rec));
        assert(rec.primIndex == 0);
        assert(bvh.getPrimIndices()[rec.primIndex] == 0);
    }

    // 겹치지 않는 작은 삼각형 N개를 x 축으로 늘어놓고 입력 순서를 섞음
    // → 각 삼각형 중심을 향해 쏜 레이가 "정확히 그 원래 번호"를 돌려줘야 함
    {
        constexpr int kCount = 50;
        std::vector<int> order(kCount);
        for (int i = 0; i < kCount; ++i) order[i] = i;
        std::mt19937 shuffleRng(1234);
        std::shuffle(order.begin(), order.end(), shuffleRng);   // 입력 순서 ≠ 공간 순서

        std::vector<Triangle> input;
        for (int slot : order) {
            double cx = slot * 2.0;                              // 간격 2, 크기 1 → 겹치지 않음
            input.push_back(Triangle(Point3(cx - 0.5, -0.5, -3), Point3(cx + 0.5, -0.5, -3), Point3(cx, 0.5, -3)));
        }

        BVH bvh;
        bvh.build(input);

        for (int original = 0; original < kCount; ++original) {
            double cx = order[original] * 2.0;
            Ray ray(Point3(cx, -0.1, 0), Vec3(0, 0, -1));        // 이 삼각형 내부만 지나감
            HitRecord rec;
            assert(bvh.intersect(ray, 1e-4, kInf, rec));
            assert(bvh.getPrimIndices()[rec.primIndex] == original);
        }
    }

    const std::vector<Triangle> tris = makeBvhTestScene();
    BVH bvh;
    bvh.build(tris);

    // 카메라 레이
    int hits = 0, rays = 0;
    {
        Camera camera(90.0, kTestWidth, kTestHeight);
        constexpr int kStride = 4;
        for (int y = 0; y < kTestHeight; y += kStride) {
            for (int x = 0; x < kTestWidth; x += kStride) {
                ++rays;
                if (checkPrimIndex(bvh, tris, camera.generateRay(x + 0.5, y + 0.5), 1e-4, kInf)) ++hits;
            }
        }
    }

    // 무작위 레이 (짧은 tMax 포함)
    {
        std::mt19937 rng(20261017);
        std::uniform_real_distribution<double> pos(-3.0, 3.0);
        std::uniform_real_distribution<double> dir(-1.0, 1.0);
        std::uniform_real_distribution<double> range(0.1, 5.0);
        for (int i = 0; i < 3000; ++i) {
            Vec3 d(dir(rng), dir(rng), dir(rng));
            if (lengthSquared(d) < 1e-6) continue;
            Ray ray(Point3(pos(rng), pos(rng), pos(rng)), normalize(d));
            double tMax = (i % 3 == 0) ? range(rng) : kInf;
            ++rays;
            if (checkPrimIndex(bvh, tris, ray, 1e-4, tMax)) ++hits;
        }
    }
    assert(hits > 0 && hits < rays);

    std::cout << "  primIndex: " << rays << " rays (" << hits << " hits)\n";
    std::cout << "[pass] BVH primIndex\n";
}

// ---------------------------------------------------------------------------
// occluded
// ---------------------------------------------------------------------------

// 빈 BVH / 삼각형 1개 / 선형 순회와 일치 (무작위 레이, 짧은 tMax) / tMax·tMin 경계
void testBvhOccluded() {
    // 빈 BVH → 항상 false
    {
        BVH bvh;
        bvh.build({});
        assert(!bvh.occluded(Ray(Point3(0, 0, 0), Vec3(0, 0, -1)), 1e-4, kInf));
    }

    // 삼각형 1개 (z = -2): 구간에 들어오면 true, 아니면 false
    {
        std::vector<Triangle> tris = { Triangle(Point3(-1, -1, -2), Point3(1, -1, -2), Point3(0, 1, -2)) };
        BVH bvh;
        bvh.build(tris);
        Ray forward(Point3(0, 0, 0), Vec3(0, 0, -1));
        assert(bvh.occluded(forward, 1e-4, kInf));
        assert(bvh.occluded(forward, 1e-4, 2.0 + 1e-6));            // 바로 뒤까지
        assert(!bvh.occluded(forward, 1e-4, 2.0 - 1e-6));           // 바로 앞까지
        assert(!bvh.occluded(forward, 2.0 + 1e-6, kInf));           // tMin 이 교차보다 뒤
        assert(!bvh.occluded(Ray(Point3(0, 3, 0), Vec3(0, 0, -1)), 1e-4, kInf));   // 빗나감
    }

    // 큰 씬: occluded == "선형 순회로 구간 안에 교차가 있는가"
    {
        const std::vector<Triangle> tris = makeBvhTestScene();
        BVH bvh;
        bvh.build(tris);

        PCG32 rng(31, 0);
        int rays = 0, blocked = 0;
        for (int i = 0; i < 4000; ++i) {
            Point3 origin(rng.nextDouble() * 6 - 3, rng.nextDouble() * 6 - 3, rng.nextDouble() * 6 - 3);
            Vec3 d(rng.nextDouble() * 2 - 1, rng.nextDouble() * 2 - 1, rng.nextDouble() * 2 - 1);
            if (lengthSquared(d) < 1e-6) continue;
            Ray ray(origin, normalize(d));
            double tMax = (i % 2 == 0) ? 0.1 + rng.nextDouble() * 5.0 : kInf;   // 절반은 짧은 구간

            HitRecord rec;
            bool expected = linearIntersect(tris, ray, 1e-4, tMax, rec);
            assert(bvh.occluded(ray, 1e-4, tMax) == expected);
            ++rays;
            if (expected) ++blocked;

            // 맞는 레이: 가장 가까운 교차 바로 앞에서 끊으면 false (그 앞엔 아무것도 없음)
            if (expected) {
                assert(!bvh.occluded(ray, 1e-4, rec.t - 1e-7));
                assert(bvh.occluded(ray, 1e-4, rec.t + 1e-7));
            }
        }
        assert(blocked > 0 && blocked < rays);
        std::cout << "  occluded: " << rays << " rays (" << blocked << " blocked)\n";
    }

    std::cout << "[pass] BVH occluded\n";
}

// ---------------------------------------------------------------------------
// SAH build (Day 28): 두 빌드 방식 모두 불변 조건·교차 결과 동일 / SAH 비용 비교 / 깊이 / 같은 위치 삼각형
// ---------------------------------------------------------------------------

// 불균일한 씬: 큰 사각형 벽 6장(삼각형 12개) + 촘촘한 작은 구 (SAH 가 median 보다 확실히 나아야 하는 경우)
static std::vector<Triangle> makeUnevenScene() {
    std::vector<Triangle> tris = makeUvSphereMesh(96, 48, 0.3, Point3(0.4, -0.5, -1.2));
    const double s = 2.0;
    const Point3 c[8] = { Point3(-s, -s, -s), Point3(s, -s, -s), Point3(s, s, -s), Point3(-s, s, -s),
                          Point3(-s, -s, s),  Point3(s, -s, s),  Point3(s, s, s),  Point3(-s, s, s) };
    const int quads[6][4] = { {0, 1, 2, 3}, {4, 7, 6, 5}, {0, 4, 5, 1}, {3, 2, 6, 7}, {0, 3, 7, 4}, {1, 5, 6, 2} };
    for (const auto& q : quads) {
        tris.push_back(Triangle(c[q[0]], c[q[1]], c[q[2]]));
        tris.push_back(Triangle(c[q[0]], c[q[2]], c[q[3]]));
    }
    return tris;
}

void testBvhSAH() {
    struct Case { const char* name; std::vector<Triangle> tris; };
    std::vector<Case> cases;
    cases.push_back({ "grid 64x64", makeGridMesh(64, 64, 4.0, 4.0, -2.0) });
    cases.push_back({ "uv sphere 64x32", makeUvSphereMesh(64, 32, 1.0, Point3(0, 0, -3)) });
    cases.push_back({ "two spheres + wall", makeBvhTestScene() });
    cases.push_back({ "uneven (walls + dense sphere)", makeUnevenScene() });
    {
        ObjMesh cornell;
        assert(loadOBJ(std::string(RENDERER_ASSET_DIR) + "/CornellBox-Original.obj", cornell));
        cases.push_back({ "Cornell box", cornell.triangles });
    }

    for (const Case& c : cases) {
        BVH median, sah;
        median.build(c.tris, BVHBuildMethod::Median);
        sah.build(c.tris, BVHBuildMethod::SAH);
        const BvhStats ms = validateBvh(median, c.tris);
        const BvhStats ss = validateBvh(sah, c.tris);
        assert(ms.maxDepth < 64 && ss.maxDepth < 64);              // 순회 스택 64 칸

        // 기본값은 SAH: 인자 없이 빌드한 트리와 같음
        BVH byDefault;
        byDefault.build(c.tris);
        assert(byDefault.nodeCount() == sah.nodeCount() && byDefault.getPrimIndices() == sah.getPrimIndices());

        // 두 트리 모두 선형 순회와 같은 결과 (intersect, occluded, primIndex)
        PCG32 rng(280, 0);
        int hits = 0;
        for (int i = 0; i < 3000; ++i) {
            const Point3 o(rng.nextDouble() * 8.0 - 4.0, rng.nextDouble() * 8.0 - 4.0, rng.nextDouble() * 8.0 - 4.0);
            const Ray ray(o, randomUnitVector(rng));
            const double tMax = (i % 3 == 0) ? 2.0 : kInf;
            const bool hm = checkSameHit(median, c.tris, ray, 1e-9, tMax);
            const bool hs = checkSameHit(sah, c.tris, ray, 1e-9, tMax);
            assert(hm == hs);
            assert(median.occluded(ray, 1e-9, tMax) == hm);
            assert(sah.occluded(ray, 1e-9, tMax) == hs);
            if (hs) {
                HitRecord rec;
                assert(sah.intersect(ray, 1e-9, tMax, rec));
                assert(sameTriangle(sah.getTriangles()[rec.primIndex], c.tris[sah.getPrimIndices()[rec.primIndex]]));
                ++hits;
            }
        }
        assert(hits > 0);

        const double mc = median.sahCost(), sc = sah.sahCost();
        std::cout << "  " << c.name << ": SAH cost median " << mc << " -> SAH " << sc
                  << " (nodes " << ms.nodes << " -> " << ss.nodes << ", depth " << ms.maxDepth << " -> " << ss.maxDepth
                  << ", avg leaf " << ms.avgLeafSize << " -> " << ss.avgLeafSize << ")\n";
        assert(sc > 0.0 && mc > 0.0);
        assert(sc <= mc * 1.001);                                  // SAH 트리가 SAH 비용으로 더 나쁘면 안 됨
    }

    // 불균일한 씬에서는 확실히 나아야 함
    {
        const std::vector<Triangle> tris = makeUnevenScene();
        BVH median, sah;
        median.build(tris, BVHBuildMethod::Median);
        sah.build(tris, BVHBuildMethod::SAH);
        assert(sah.sahCost() < median.sahCost() * 0.9);
    }

    // sahCost: 리프 하나뿐인 트리 = 삼각형 수 × kIntersectCost
    {
        const std::vector<Triangle> three = makeGridMesh(1, 1, 1.0, 1.0, 0.0);   // 2 개
        BVH tiny;
        tiny.build(three, BVHBuildMethod::Median);
        assert(tiny.nodeCount() == 1);
        assert(approx(tiny.sahCost(), 2.0 * BVH::kIntersectCost, 1e-12));
    }

    // 같은 위치의 삼각형 여러 개 (중심점 범위 0): 두 방식 모두 끝나고 리프 하나, 교차 정상
    {
        std::vector<Triangle> same(100, Triangle(Point3(0, 0, -1), Point3(1, 0, -1), Point3(0, 1, -1)));
        for (BVHBuildMethod method : { BVHBuildMethod::Median, BVHBuildMethod::SAH }) {
            BVH bvh;
            bvh.build(same, method);
            const BvhStats st = validateBvh(bvh, same);
            assert(st.leaves == 1 && st.nodes == 1);
            HitRecord rec;
            assert(bvh.intersect(Ray(Point3(0.2, 0.2, 0), Vec3(0, 0, -1)), 0.0, kInf, rec));
        }
    }

    // 재빌드: 같은 BVH 객체를 다른 방식으로 다시 빌드해도 깨끗하게 바뀜
    {
        const std::vector<Triangle> tris = makeBvhTestScene();
        BVH bvh;
        bvh.build(tris, BVHBuildMethod::SAH);
        bvh.build(tris, BVHBuildMethod::Median);
        validateBvh(bvh, tris);
        BVH median;
        median.build(tris, BVHBuildMethod::Median);
        assert(bvh.nodeCount() == median.nodeCount() && bvh.getPrimIndices() == median.getPrimIndices());
    }

    std::cout << "[pass] BVH SAH build\n";
}

