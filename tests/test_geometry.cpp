// ===========================================================================
// renderer_tests — Ray, Camera, Sphere, Triangle, AABB, mesh generation
// assert based: run in Debug. Image outputs go to RENDERER_OUTPUT_DIR.
// ===========================================================================

#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "math/vec3.h"
#include "core/ray.h"
#include "core/camera.h"
#include "geometry/hit.h"
#include "geometry/sphere.h"
#include "geometry/triangle.h"
#include "geometry/mesh_gen.h"
#include "accel/aabb.h"
#include "util/rng.h"

#include "test_util.h"
#include "tests.h"

// ---------------------------------------------------------------------------
// Ray
// ---------------------------------------------------------------------------

// at(t) = origin + t * direction, t = 0 이면 origin
void testRay() {
    Ray ray(Point3(1, 2, 3), Vec3(0, 0, -1));
    assert(approx(ray.at(0.0), Point3(1, 2, 3)));
    assert(approx(ray.at(2.0), Point3(1, 2, 1)));
    assert(approx(ray.at(-1.0), Point3(1, 2, 4)));   // 음수 t도 수식상 정상 동작

    std::cout << "[pass] Ray\n";
}

// ---------------------------------------------------------------------------
// Camera
// ---------------------------------------------------------------------------

// 이미지 중앙 레이 → (0, 0, -1) 방향
// 생성된 레이 방향이 정규화돼 있는지
// 위쪽 픽셀 레이의 y > 0, 왼쪽 픽셀 레이의 x < 0 (y축 뒤집기 확인)
void testCamera() {
    Camera camera(90.0, kTestWidth, kTestHeight);
    double const w = kTestWidth;
    double const h = kTestHeight;
    double const aspect = w / h;

    // 중앙 → 정면
    Ray center = camera.generateRay(w / 2, h / 2);
    assert(approx(center.origin, Point3(0, 0, 0)));
    assert(approx(center.direction, Vec3(0, 0, -1)));

    // 방향 정규화
    Ray corner = camera.generateRay(0.5, 0.5);
    assert(approx(length(corner.direction), 1.0));

    // 위/아래, 왼쪽/오른쪽 방향 (y축 뒤집기)
    assert(camera.generateRay(w / 2, 0.5).direction.y > 0);       // 위쪽 행 → +y
    assert(camera.generateRay(w / 2, h - 0.5).direction.y < 0);   // 아래쪽 행 → -y
    assert(camera.generateRay(0.5, h / 2).direction.x < 0);       // 왼쪽 열 → -x
    assert(camera.generateRay(w - 0.5, h / 2).direction.x > 0);   // 오른쪽 열 → +x

    // 시야각: vfov 90° → 위쪽 가장자리 레이는 정면과 45°  (y = -z)
    Ray top = camera.generateRay(w / 2, 0.0);
    assert(approx(top.direction.y, -top.direction.z));

    // 종횡비: 왼쪽 가장자리 레이의 |x / z| = aspect × tan(45°) = aspect
    // (int 나눗셈 버그면 1.0이 나옴)
    Ray left = camera.generateRay(0.0, h / 2);
    assert(approx(std::fabs(left.direction.x / left.direction.z), aspect));

    std::cout << "[pass] Camera\n";
}

// ---------------------------------------------------------------------------
// Sphere
// ---------------------------------------------------------------------------

// 정면으로 맞는 레이 → 가까운 쪽 t, 교차점, 법선
// 빗나가는 레이 → false, rec 변경 없음
// 구 내부에서 출발 → 먼 쪽 근 선택
// tMax 가 교차 거리보다 작으면 → false
void testSphere() {
    Sphere sphere(Point3(0, 0, -5), 1.0);
    Ray forward(Point3(0, 0, 0), Vec3(0, 0, -1));

    // 정면 교차 → 가까운 쪽 (z = -4)
    {
        HitRecord rec;
        assert(sphere.intersect(forward, 1e-4, kInf, rec));
        assert(approx(rec.t, 4.0));
        assert(approx(rec.hitPoint, Point3(0, 0, -4)));
        assert(approx(rec.normal, Vec3(0, 0, 1)));              // 카메라 쪽을 향하는 바깥 법선
        assert(approx(length(rec.normal), 1.0));
    }

    // 빗나감 → false, rec 그대로
    {
        HitRecord rec;
        rec.t = 123.0;
        Ray up(Point3(0, 0, 0), Vec3(0, 1, 0));
        assert(!sphere.intersect(up, 1e-4, kInf, rec));
        assert(approx(rec.t, 123.0));
    }

    // 구 내부에서 출발 → 먼 쪽 근
    {
        HitRecord rec;
        Sphere big(Point3(0, 0, 0), 2.0);
        Ray inside(Point3(0, 0, 0), Vec3(1, 0, 0));
        assert(big.intersect(inside, 1e-4, kInf, rec));
        assert(approx(rec.t, 2.0));
        assert(approx(rec.normal, Vec3(1, 0, 0)));              // 여전히 바깥 방향
    }

    // tMax 가 교차 거리보다 작음 → false, rec 그대로
    {
        HitRecord rec;
        rec.t = 123.0;
        assert(!sphere.intersect(forward, 1e-4, 3.0, rec));
        assert(approx(rec.t, 123.0));
    }

    // 구가 레이 뒤쪽 → 두 근 모두 음수 → false
    {
        HitRecord rec;
        Ray away(Point3(0, 0, 0), Vec3(0, 0, 1));
        assert(!sphere.intersect(away, 1e-4, kInf, rec));
    }

    // 접선 (판별식 = 0) → 교차 1점
    {
        HitRecord rec;
        Ray tangent(Point3(1, 0, 0), Vec3(0, 0, -1));
        assert(sphere.intersect(tangent, 1e-4, kInf, rec));
        assert(approx(rec.hitPoint, Point3(1, 0, -5), 1e-6));
    }

    std::cout << "[pass] Sphere\n";
}

// ---------------------------------------------------------------------------
// Triangle
// ---------------------------------------------------------------------------

// 기준 삼각형: z = -2 평면, 카메라(+z 쪽)에서 볼 때 반시계 방향 → 법선 (0, 0, 1)
// 정면 / 빗나감(u<0, u+v>1, 멀리) / 평행 / 뒤쪽 / tMax 초과 / 뒷면(양면) /
// 꼭짓점·변 위(경계 포함) / 사각형 대각선(공유 변의 틈 검사)
void testTriangle() {
    Triangle tri(Point3(-1, -1, -2), Point3(1, -1, -2), Point3(0, 1, -2));
    Ray forward(Point3(0, 0, 0), Vec3(0, 0, -1));

    // 정면 교차
    {
        HitRecord rec;
        assert(tri.intersect(forward, 1e-4, kInf, rec));
        assert(approx(rec.t, 2.0));
        assert(approx(rec.hitPoint, Point3(0, 0, -2)));
        assert(approx(rec.normal, Vec3(0, 0, 1)));   // (0,0,-1)이면 외적 순서 반대
        assert(approx(length(rec.normal), 1.0));
    }

    // 빗나감 (삼각형 평면에는 닿지만 바깥) → false, rec 그대로
    {
        HitRecord rec;
        rec.t = 123.0;
        Ray diag(Point3(0, 0, 0), normalize(Vec3(1, 1, -1)));    // z=-2 에서 (2, 2)
        assert(!tri.intersect(diag, 1e-4, kInf, rec));
        assert(approx(rec.t, 123.0));
    }

    // 왼쪽 변 바깥 (u < 0 쪽) / 오른쪽 빗변 바깥 (u + v > 1 쪽)
    {
        HitRecord rec;
        Ray leftOut(Point3(-0.8, 0.8, 0), Vec3(0, 0, -1));
        Ray rightOut(Point3(0.8, 0.8, 0), Vec3(0, 0, -1));
        assert(!tri.intersect(leftOut, 1e-4, kInf, rec));
        assert(!tri.intersect(rightOut, 1e-4, kInf, rec));
    }

    // 평행 (det ≈ 0)
    {
        HitRecord rec;
        Ray parallel(Point3(0, 0, -1), Vec3(1, 0, 0));
        assert(!tri.intersect(parallel, 1e-4, kInf, rec));
    }

    // 삼각형이 레이 뒤쪽 (t < 0)
    {
        HitRecord rec;
        Ray away(Point3(0, 0, 0), Vec3(0, 0, 1));
        assert(!tri.intersect(away, 1e-4, kInf, rec));
    }

    // tMax 가 교차 거리(2)보다 작음 → false, rec 그대로
    {
        HitRecord rec;
        rec.t = 123.0;
        assert(!tri.intersect(forward, 1e-4, 1.0, rec));
        assert(approx(rec.t, 123.0));
    }

    // 뒷면에서 → 양면이므로 true. 법선은 기하 법선 그대로 (0,0,1)
    {
        HitRecord rec;
        Ray fromBehind(Point3(0, 0, -3), Vec3(0, 0, 1));
        assert(tri.intersect(fromBehind, 1e-4, kInf, rec));
        assert(approx(rec.t, 1.0));
        assert(approx(rec.normal, Vec3(0, 0, 1)));
    }

    // 경계 포함: 꼭짓점 v1 위, 아래 변의 중점 위 → true
    {
        HitRecord rec;
        Ray atVertex(Point3(1, -1, 0), Vec3(0, 0, -1));
        Ray atEdge(Point3(0, -1, 0), Vec3(0, 0, -1));
        assert(tri.intersect(atVertex, 1e-4, kInf, rec));
        assert(tri.intersect(atEdge, 1e-4, kInf, rec));
    }

    // 사각형 바닥(삼각형 2개)의 공유 대각선 → 최소 한쪽은 맞아야 함 (틈 없음)
    // 두 삼각형 모두 위에서 볼 때 반시계 → 법선 +y
    {
        Triangle floorA(Point3(-5, -0.5, 0), Point3(5, -0.5, 0), Point3(5, -0.5, -10));
        Triangle floorB(Point3(-5, -0.5, 0), Point3(5, -0.5, -10), Point3(-5, -0.5, -10));

        Ray down(Point3(0, 1, -5), Vec3(0, -1, 0));   // 대각선의 중점 (0, -0.5, -5)
        HitRecord recA, recB;
        bool hitA = floorA.intersect(down, 1e-4, kInf, recA);
        bool hitB = floorB.intersect(down, 1e-4, kInf, recB);
        assert(hitA || hitB);

        // 각 삼각형 내부를 맞혀서 법선 방향 확인
        HitRecord rec;
        assert(floorA.intersect(Ray(Point3(3, 1, -1), Vec3(0, -1, 0)), 1e-4, kInf, rec));
        assert(approx(rec.normal, Vec3(0, 1, 0)));
        assert(floorB.intersect(Ray(Point3(-3, 1, -9), Vec3(0, -1, 0)), 1e-4, kInf, rec));
        assert(approx(rec.normal, Vec3(0, 1, 0)));
    }

    // bounds / centroid
    {
        AABB box = tri.bounds();
        assert(approx(box.min, Point3(-1, -1, -2)));
        assert(approx(box.max, Point3(1, 1, -2)));                 // z 두께 0
        assert(approx(tri.centroid(), Point3(0, -1.0 / 3.0, -2)));  // 꼭짓점 평균
        assert(approx(box.centroid(), Point3(0, 0, -2)));           // 박스 중심 (위와 다름)
    }

    // 실제 삼각형의 두께 0 박스가 slab test에서 맞는지 (Day 4 바닥이 BVH에서 사라지지 않게)
    {
        Triangle floorTri(Point3(-5, -0.5, 0), Point3(5, -0.5, 0), Point3(5, -0.5, -10));
        AABB box = floorTri.bounds();
        assert(approx(box.min.y, box.max.y));

        Ray down(Point3(2, 1, -2), Vec3(0, -1, 0));
        Vec3 invDir(1.0 / down.direction.x, 1.0 / down.direction.y, 1.0 / down.direction.z);
        assert(box.intersect(down, invDir, 1e-4, kInf));
    }

    std::cout << "[pass] Triangle\n";
}

// ---------------------------------------------------------------------------
// AABB
// ---------------------------------------------------------------------------

// 레이 방향의 성분별 역수 (slab test에 넘길 값)
static Vec3 inverseDirection(Ray const& ray) {
    return Vec3(1.0 / ray.direction.x, 1.0 / ray.direction.y, 1.0 / ray.direction.z);
}

// 빈 박스 / expand / extent / centroid / longestAxis / surfaceArea / 두 점 생성자
// slab test: 관통 / 빗나감 / 내부 출발 / 뒤쪽 / tMax 제한 / 대각선 / 축 평행 / 두께 0 / NaN 경계
void testAabb() {
    // 빈 박스 + expand(point)
    {
        AABB box;
        assert(box.isEmpty());

        box.expand(Point3(1, 2, 3));
        assert(!box.isEmpty());
        assert(approx(box.min, Point3(1, 2, 3)) && approx(box.max, Point3(1, 2, 3)));

        box.expand(Point3(-1, 5, 0));
        assert(approx(box.min, Point3(-1, 2, 0)));
        assert(approx(box.max, Point3(1, 5, 3)));

        assert(approx(box.extent(), Vec3(2, 3, 3)));
        assert(approx(box.centroid(), Point3(0, 3.5, 1.5)));
        assert(box.longestAxis() == 1);                 // y == z 이면 앞쪽 축(y)
    }

    // longestAxis / surfaceArea
    {
        AABB wide(Point3(0, 0, 0), Point3(5, 1, 1));
        assert(wide.longestAxis() == 0);

        AABB tall(Point3(0, 0, 0), Point3(1, 1, 5));
        assert(tall.longestAxis() == 2);

        AABB box(Point3(0, 0, 0), Point3(1, 2, 3));
        assert(approx(box.surfaceArea(), 22.0));        // 2 × (2 + 6 + 3)
    }

    // expand(box) / 빈 박스를 합쳐도 변화 없음
    {
        AABB a(Point3(0, 0, 0), Point3(1, 1, 1));
        AABB b(Point3(2, 2, 2), Point3(3, 3, 3));
        a.expand(b);
        assert(approx(a.min, Point3(0, 0, 0)) && approx(a.max, Point3(3, 3, 3)));

        AABB empty;
        a.expand(empty);
        assert(approx(a.min, Point3(0, 0, 0)) && approx(a.max, Point3(3, 3, 3)));
    }

    // 두 점 생성자: 순서를 뒤집어 넣어도 정리됨
    {
        AABB box(Point3(1, 1, 1), Point3(0, 0, 0));
        assert(approx(box.min, Point3(0, 0, 0)) && approx(box.max, Point3(1, 1, 1)));
    }

    // slab test
    {
        AABB box(Point3(-1, -1, -1), Point3(1, 1, 1));
        auto hits = [&box](Ray const& ray, double tMin, double tMax) {
            return box.intersect(ray, inverseDirection(ray), tMin, tMax);
            };

        assert(hits(Ray(Point3(0, 0, 5), Vec3(0, 0, -1)), 1e-4, kInf));   // 정면 관통
        assert(!hits(Ray(Point3(0, 3, 5), Vec3(0, 0, -1)), 1e-4, kInf));   // 빗나감
        assert(hits(Ray(Point3(0, 0, 0), Vec3(1, 0, 0)), 1e-4, kInf));   // 박스 안에서 출발
        assert(!hits(Ray(Point3(0, 0, 5), Vec3(0, 0, 1)), 1e-4, kInf));   // 박스가 레이 뒤
        assert(!hits(Ray(Point3(0, 0, 5), Vec3(0, 0, -1)), 1e-4, 3.0));    // tMax가 박스 앞 (진입 t = 4)
        assert(hits(Ray(Point3(0, 0, 5), Vec3(0, 0, -1)), 1e-4, 4.5));    // tMax가 박스 안
        assert(hits(Ray(Point3(5, 5, 5), normalize(Vec3(-1, -1, -1))), 1e-4, kInf));  // 대각선
        assert(!hits(Ray(Point3(0, 3, 0), Vec3(1, 0, 0)), 1e-4, kInf));   // 축 평행, 판 밖
        assert(hits(Ray(Point3(-5, 0, 0), Vec3(1, 0, 0)), 1e-4, kInf));   // 축 평행, 판 안

        // 경계 위에서 평행: (max.y - origin.y) * inf = 0 * inf = NaN → 경계 포함으로 true
        //assert(hits(Ray(Point3(-5, 1, 0), Vec3(1, 0, 0)), 1e-4, kInf));
    }

    // 두께 0 박스 (평평한 삼각형의 bounds) — tEntry == tExit 에서도 맞아야 함
    {
        AABB flat(Point3(-1, 0, -1), Point3(1, 0, 1));
        Ray down(Point3(0, 1, 0), Vec3(0, -1, 0));
        assert(flat.intersect(down, inverseDirection(down), 1e-4, kInf));
    }

    std::cout << "[pass] AABB\n";
}

// ---------------------------------------------------------------------------
// Mesh generation
// ---------------------------------------------------------------------------

// 삼각형의 기하 법선 방향 (정규화 전): (v1 - v0) × (v2 - v0)
static Vec3 faceNormal(Triangle const& tri) {
    return cross(tri.v1 - tri.v0, tri.v2 - tri.v0);
}

// grid: 삼각형 수 / 범위 / 법선 +z / 넓이 > 0
// sphere: 삼각형 수 / 꼭짓점이 반지름 위 / 바깥 법선 / 넓이 > 0 / bounds ⊆ center ± r
void testMeshGen() {
    // grid (원점 중심 xy 평면, z 고정, 법선 +z)
    {
        constexpr int nx = 3, ny = 2;
        constexpr double width = 6.0, height = 4.0, z = -2.0;
        std::vector<Triangle> grid = makeGridMesh(nx, ny, width, height, z);
        assert(grid.size() == static_cast<size_t>(2 * nx * ny));

        AABB all;
        for (Triangle const& tri : grid) {
            Vec3 n = faceNormal(tri);
            assert(lengthSquared(n) > 0);                          // 넓이 > 0
            assert(approx(normalize(n), Vec3(0, 0, 1)));           // 카메라 쪽 (+z)
            all.expand(tri.bounds());
        }
        assert(approx(all.min, Point3(-width / 2, -height / 2, z)));
        assert(approx(all.max, Point3(width / 2, height / 2, z)));

        // 정면 레이가 격자에 맞는지 (칸 경계가 아닌 내부 점)
        Ray forward(Point3(0.3, 0.2, 0), Vec3(0, 0, -1));
        bool hit = false;
        for (Triangle const& tri : grid) {
            HitRecord rec;
            if (tri.intersect(forward, 1e-4, kInf, rec)) {
                hit = true;
                assert(approx(rec.t, 2.0));
            }
        }
        assert(hit);
    }

    // UV sphere
    {
        constexpr int uSegments = 16, vSegments = 8;
        constexpr double radius = 0.5;
        Point3 const center(1.4, 0, -1.2);
        std::vector<Triangle> sphere = makeUvSphereMesh(uSegments, vSegments, radius, center);

        // 극점의 퇴화 삼각형을 뺀 개수: 2 * u * (v - 1) = 224
        assert(sphere.size() == static_cast<size_t>(2 * uSegments * (vSegments - 1)));

        AABB all;
        for (Triangle const& tri : sphere) {
            // 꼭짓점이 전부 구면 위
            assert(approx(length(tri.v0 - center), radius));
            assert(approx(length(tri.v1 - center), radius));
            assert(approx(length(tri.v2 - center), radius));

            // 넓이 > 0 (퇴화 삼각형 없음)
            Vec3 n = faceNormal(tri);
            assert(length(n) > 1e-12);

            // 바깥을 향함
            assert(dot(n, tri.centroid() - center) > 0);

            all.expand(tri.bounds());
        }

        // 모든 삼각형이 center ± radius 박스 안
        assert(all.min.x >= center.x - radius - 1e-9 && all.max.x <= center.x + radius + 1e-9);
        assert(all.min.y >= center.y - radius - 1e-9 && all.max.y <= center.y + radius + 1e-9);
        assert(all.min.z >= center.z - radius - 1e-9 && all.max.z <= center.z + radius + 1e-9);
        // 극점은 정확히 포함 (y 방향은 꼭짓점이 극점에 있음)
        assert(approx(all.min.y, center.y - radius) && approx(all.max.y, center.y + radius));

        // 바깥에서 중심을 향해 쏜 레이가 구면(t ≈ 거리 - r 근처)에 맞는지
        Ray toCenter(Point3(center.x, center.y, center.z + 3.0), Vec3(0, 0, -1));
        bool hit = false;
        double closestT = kInf;
        for (Triangle const& tri : sphere) {
            HitRecord rec;
            if (tri.intersect(toCenter, 1e-4, closestT, rec)) {
                hit = true;
                closestT = rec.t;
            }
        }
        assert(hit);
        assert(closestT >= 3.0 - radius - 1e-9 && closestT < 3.0);   // 평평한 면이라 구면보다 살짝 안쪽
    }

    std::cout << "[pass] Mesh generation\n";
}

// ---------------------------------------------------------------------------
// Camera lookAt
// ---------------------------------------------------------------------------

// 테스트 쪽에서 따로 계산한 카메라 좌표계 (구현과 독립적으로 기대값을 만들기 위함)
struct LookAtFrame {
    Vec3 forward;   // 보는 방향
    Vec3 right;     // 화면 오른쪽
    Vec3 up;        // 화면 위쪽 (forward, right 에 직교)
};

static LookAtFrame makeLookAtFrame(const Point3& from, const Point3& at, const Vec3& up) {
    LookAtFrame f;
    f.forward = normalize(at - from);
    f.right = normalize(cross(f.forward, up));
    f.up = cross(f.right, f.forward);
    return f;
}

// 기본 생성자와 동일 / 위치·방향 / 화면 위아래·좌우 / 시야각 / 종횡비 /
// 기울어진 up / 아래를 내려다보는 카메라 / 정규화 / 모든 레이의 시작점
void testCameraLookAt() {
    const double w = kTestWidth;
    const double h = kTestHeight;
    const double aspect = w / h;

    // 기본값으로 만든 lookAt 카메라 == 기존 생성자
    {
        Camera oldStyle(90.0, kTestWidth, kTestHeight);
        Camera lookAt(Point3(0, 0, 0), Point3(0, 0, -1), Vec3(0, 1, 0), 90.0, kTestWidth, kTestHeight);
        const double samples[][2] = { { 0, 0 }, { w / 2, h / 2 }, { w - 0.5, 0.5 }, { 13.25, h - 1.75 }, { w, h } };
        for (const auto& s : samples) {
            Ray a = oldStyle.generateRay(s[0], s[1]);
            Ray b = lookAt.generateRay(s[0], s[1]);
            assert(approx(a.origin, b.origin));
            assert(approx(a.direction, b.direction));
        }
    }

    // 임의의 위치와 방향: 시작점, 중앙 레이, 위아래, 좌우, 시야각, 종횡비
    {
        const Point3 from(1, 2, 3);
        const Point3 at(4, 2, -1);                    // x+, z- 쪽을 수평으로 봄
        const Vec3 up(0, 1, 0);
        constexpr double kVfov = 60.0;
        Camera camera(from, at, up, kVfov, kTestWidth, kTestHeight);
        LookAtFrame f = makeLookAtFrame(from, at, up);

        // 중앙 → 바라보는 점 방향
        Ray center = camera.generateRay(w / 2, h / 2);
        assert(approx(center.origin, from));
        assert(approx(center.direction, f.forward));

        // 위쪽 행 → 화면 위, 아래쪽 행 → 화면 아래 (y 뒤집힘 확인)
        assert(dot(camera.generateRay(w / 2, 0.5).direction, f.up) > 0);
        assert(dot(camera.generateRay(w / 2, h - 0.5).direction, f.up) < 0);
        // 왼쪽 열 → 화면 왼쪽, 오른쪽 열 → 화면 오른쪽 (좌우 뒤집힘 확인)
        assert(dot(camera.generateRay(0.5, h / 2).direction, f.right) < 0);
        assert(dot(camera.generateRay(w - 0.5, h / 2).direction, f.right) > 0);

        // 가운데 행은 위아래 성분 0, 가운데 열은 좌우 성분 0
        assert(approx(dot(camera.generateRay(37.0, h / 2).direction, f.up), 0.0));
        assert(approx(dot(camera.generateRay(w / 2, 91.0).direction, f.right), 0.0));

        // 세로 시야각: 위쪽 가장자리 레이와 정면 사이 각 = vfov / 2
        const double halfFov = kVfov * 0.5 * kPi / 180.0;
        Ray top = camera.generateRay(w / 2, 0.0);
        assert(approx(dot(top.direction, f.forward), std::cos(halfFov)));

        // 종횡비: 왼쪽 가장자리 레이의 (좌우 성분 / 정면 성분) = aspect × tan(vfov / 2)
        Ray left = camera.generateRay(0.0, h / 2);
        double ratio = -dot(left.direction, f.right) / dot(left.direction, f.forward);
        assert(approx(ratio, aspect * std::tan(halfFov)));

        // 모든 레이: 시작점 = from, 길이 1
        for (double py = 0; py <= h; py += h / 4) {
            for (double px = 0; px <= w; px += w / 4) {
                Ray r = camera.generateRay(px, py);
                assert(approx(r.origin, from));
                assert(approx(length(r.direction), 1.0));
            }
        }
    }

    // 기울어진 up: up 이 보는 방향과 직교하지 않아도 화면 위쪽은 up 과 같은 쪽 + 보는 방향에 직교
    {
        const Point3 from(0, 0, 0);
        const Point3 at(0, 0, -1);
        const Vec3 tiltedUp(0, 1, 0.7);              // 앞뒤로 기울어진 up
        Camera camera(from, at, tiltedUp, 90.0, kTestWidth, kTestHeight);
        Camera straight(90.0, kTestWidth, kTestHeight);

        // 보는 방향 기준으로 up 을 직교화하면 (0,1,0) 이므로 기본 카메라와 같아야 함
        const double samples[][2] = { { 0.5, 0.5 }, { w / 2, h / 2 }, { w - 3.0, h - 7.0 } };
        for (const auto& s : samples) {
            assert(approx(camera.generateRay(s[0], s[1]).direction,
                straight.generateRay(s[0], s[1]).direction));
        }
    }

    // 아래를 내려다보는 카메라: up 을 +y 대신 -z 로 (+y 는 보는 방향과 평행이라 쓸 수 없음)
    {
        const Point3 from(0, 5, 0);
        const Point3 at(0, 0, 0);
        const Vec3 up(0, 0, -1);
        Camera camera(from, at, up, 45.0, kTestWidth, kTestHeight);

        assert(approx(camera.generateRay(w / 2, h / 2).direction, Vec3(0, -1, 0)));
        assert(camera.generateRay(w / 2, 0.5).direction.z < 0);          // 화면 위 → -z
        assert(camera.generateRay(w - 0.5, h / 2).direction.x > 0);      // 화면 오른쪽 → +x
    }

    // Cornell box 용 위치 (렌더에서 쓸 값): 중앙 레이가 정확히 -z
    {
        Camera camera(Point3(0, 1, 3.5), Point3(0, 1, 0), Vec3(0, 1, 0), 40.0, kTestWidth, kTestHeight);
        Ray center = camera.generateRay(w / 2, h / 2);
        assert(approx(center.origin, Point3(0, 1, 3.5)));
        assert(approx(center.direction, Vec3(0, 0, -1)));
    }

    std::cout << "[pass] Camera lookAt\n";
}

// ---------------------------------------------------------------------------
// Ray origin offset (Day 27)
// ---------------------------------------------------------------------------

static bool sameVec(const Vec3& a, const Vec3& b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;                // 비트 단위
}

// 나가는 쪽으로 밀기 / 거리 = kRayOffsetScale·(1 + max|x|) / spawnRay 방향 유지 / spawnRayTo / 자기 교차 없음
void testSpawnRay() {
    const Vec3 up(0, 1, 0);

    // 1. 방향이 나가는 쪽으로, 법선 방향으로만 밀림. 법선 부호와 무관 (쪽은 dir 이 정함)
    {
        const Point3 x(0.3, 0.0, -0.2);
        const double offset = kRayOffsetScale * (1.0 + 0.3);
        const Point3 above = offsetRayOrigin(x, up, normalize(Vec3(0.2, 1.0, 0.1)));
        const Point3 below = offsetRayOrigin(x, up, normalize(Vec3(0.2, -1.0, 0.1)));
        assert(above.x == x.x && above.z == x.z && approx(above.y, offset, 1e-20));
        assert(below.x == x.x && below.z == x.z && approx(below.y, -offset, 1e-20));
        assert(sameVec(offsetRayOrigin(x, -up, normalize(Vec3(0.2, 1.0, 0.1))), above));
        assert(sameVec(offsetRayOrigin(x, -up, normalize(Vec3(0.2, -1.0, 0.1))), below));
    }

    // 2. 거리는 좌표 크기에 비례 (스케일 불변), 원점에서도 0 이 아님
    {
        assert(approx(offsetRayOrigin(Point3(1000.0, 0.0, 5.0), up, up).y, kRayOffsetScale * 1001.0, 1e-18));
        assert(approx(offsetRayOrigin(Point3(0.0, 0.0, -7e-3), up, up).y, kRayOffsetScale * (1.0 + 7e-3), 1e-22));
        assert(offsetRayOrigin(Point3(0.0, 0.0, 0.0), up, up).y > 0.0);
    }

    // 3. spawnRay: 출발점 = offsetRayOrigin, 방향 그대로
    {
        const Point3 x(-0.4, 0.0, 0.7);
        const Vec3 d = normalize(Vec3(0.3, -0.8, 0.2));
        const Ray r = spawnRay(x, up, d);
        assert(sameVec(r.origin, offsetRayOrigin(x, up, d)));
        assert(sameVec(r.direction, d));
    }

    // 4. spawnRayTo: 단위 방향, 양 끝이 각자 밀린 점, tMax = 밀린 두 점 사이 거리 (< 원래 거리)
    {
        const Point3 x(0.2, 0.0, 0.1), y(0.5, 2.0, 0.4);         // 바닥 점 → 아래를 향한 광원 점
        const Vec3 nY(0, -1, 0);
        double tMax = 0.0;
        const Ray r = spawnRayTo(x, up, y, nY, tMax);
        assert(approx(length(r.direction), 1.0, 1e-12));
        assert(approx(r.origin, offsetRayOrigin(x, up, y - x), 1e-15));
        assert(approx(r.at(tMax), offsetRayOrigin(y, nY, x - y), 1e-12));
        assert(r.origin.y > 0.0 && r.at(tMax).y < 2.0);            // 두 면 사이에서 시작하고 끝남
        assert(tMax < length(y - x));
        assert(dot(r.direction, normalize(y - x)) > 1.0 - 1e-12);
    }

    // 5. 자기 교차 없음: 삼각형 위의 점에서 spawnRay → tMin 0 으로 자기 삼각형에 안 맞음 (스치는 방향 포함)
    //    비교: 밀지 않은 Ray(p, d) + tMin 0 은 자기 삼각형에 맞는 경우가 생김 (예전 kTMin 이 막던 것)
    {
        const Triangle tri(Point3(-1.0, 0.0, -1.0), Point3(0.0, 0.0, 1.0), Point3(1.0, 0.0, -1.0));
        const Vec3 n = normalize(cross(tri.v1 - tri.v0, tri.v2 - tri.v0));
        PCG32 rng(270, 0);
        int unshiftedSelfHits = 0;
        for (int i = 0; i < 20000; ++i) {
            double b1 = rng.nextDouble(), b2 = rng.nextDouble();
            if (b1 + b2 > 1.0) { b1 = 1.0 - b1; b2 = 1.0 - b2; }
            const Point3 p = tri.v0 + b1 * (tri.v1 - tri.v0) + b2 * (tri.v2 - tri.v0);
            const double phi = 2.0 * kPi * rng.nextDouble();
            const double elevation = std::pow(10.0, -6.0 * rng.nextDouble());   // 1 ~ 1e-6: 스치는 방향까지
            const double side = (i % 2 == 0) ? 1.0 : -1.0;
            const Vec3 d = normalize(Vec3(std::cos(phi), side * elevation, std::sin(phi)));
            HitRecord rec;
            assert(!tri.intersect(spawnRay(p, n, d), 0.0, kInf, rec));
            if (tri.intersect(Ray(p, d), 0.0, kInf, rec)) ++unshiftedSelfHits;
        }
        std::cout << "  self hits without offset (tMin 0): " << unshiftedSelfHits << " / 20000, with offset: 0\n";
    }

    std::cout << "[pass] spawnRay / spawnRayTo\n";
}

