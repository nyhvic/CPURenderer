// ===========================================================================
// renderer_tests — 수학/자료구조 단위 테스트
//
// - assert 기반이므로 반드시 Debug 빌드로 실행 (Release는 NDEBUG로 assert 제거)
// - 이미지 출력 테스트는 RENDERER_OUTPUT_DIR (프로젝트 루트/output) 에 저장
// ===========================================================================

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>
#include <random>
#include <cstdint>
#include <fstream>
#include <filesystem>
#include <sstream>
#include<algorithm>

#include "math/vec3.h"
#include "image/image.h"
#include "core/ray.h"
#include "core/camera.h"
#include "geometry/hit.h"
#include "geometry/sphere.h"
#include "geometry/triangle.h"
#include "geometry/mesh_gen.h"
#include "accel/aabb.h"
#include "accel/bvh.h"
#include "util/rng.h"
#include "scene/obj_loader.h"
#include"scene/scene.h"
#include"sampling/sampling.h"
#include"render/bsdf.h"
#include"render/integrator.h"
#include"math/frame.h"
#include "scene/mtl_loader.h"
#include "scene/scene_loader.h"
#include "render/renderer.h"

// ---------------------------------------------------------------------------
// 공통 상수
// ---------------------------------------------------------------------------
constexpr int kTestWidth = 400;   // 정사각형이 아닌 크기 → 너비/높이 뒤바뀜 버그 검출
constexpr int kTestHeight = 225;
constexpr double kInf = std::numeric_limits<double>::infinity();

// ---------------------------------------------------------------------------
// 테스트 도구
// ---------------------------------------------------------------------------

// 두 double이 eps 이내로 같은지
static bool approx(double a, double b, double eps = 1e-9) {
    return std::fabs(a - b) < eps;
}

// 두 Vec3의 모든 성분이 eps 이내로 같은지
static bool approx(Vec3 const& a, Vec3 const& b, double eps = 1e-9) {
    return approx(a.x, b.x, eps) && approx(a.y, b.y, eps) && approx(a.z, b.z, eps);
}

// output/ 에 PPM 저장 후 경로 출력, 실패 시 false
static bool savePPM(Image const& image, std::string const& filename) {
    std::string path = std::string(RENDERER_OUTPUT_DIR) + "/" + filename;
    if (!writePPM(image, path)) {
        std::cerr << "Failed to write: " << path << "\n";
        return false;
    }
    std::cout << "Wrote: " << path << "\n";
    return true;
}

static bool savePFM(const Image& image, const std::string& filename) {
    std::string path = std::string(RENDERER_OUTPUT_DIR) + "/" + filename;
    if (!writePFM(image, path)) {
        std::cerr << "Failed to write PFM : " << path << "\n";
        return false;
    }
    std::cout << "Wrote: " << path << "\n";
    return true;
}

// ---------------------------------------------------------------------------
// Vec3
// ---------------------------------------------------------------------------

// 생성자/기본값, operator[] 읽기·쓰기, 복합 대입, 이항 연산자,
// dot, cross(오른손 좌표계), length / lengthSquared / normalize, 별칭
static void testVec3() {
    // 생성자 / 기본값
    {
        Vec3 v;
        assert(approx(v, Vec3(0, 0, 0)));

        Vec3 w(1, 2, 3);
        assert(approx(w.x, 1) && approx(w.y, 2) && approx(w.z, 3));
    }

    // operator[] 읽기/쓰기
    {
        Vec3 v(1, 2, 3);
        assert(approx(v[0], 1) && approx(v[1], 2) && approx(v[2], 3));

        v[1] = 5;                           // non-const 버전이 double& 를 반환해야 컴파일됨
        assert(approx(v.y, 5));

        Vec3 const c(7, 8, 9);
        assert(approx(c[2], 9));            // const 버전
    }

    // 복합 대입
    {
        Vec3 v(1, 2, 3);
        v += Vec3(1, 1, 1);  assert(approx(v, Vec3(2, 3, 4)));
        v -= Vec3(2, 2, 2);  assert(approx(v, Vec3(0, 1, 2)));
        v *= 2.0;            assert(approx(v, Vec3(0, 2, 4)));
        v /= 2.0;            assert(approx(v, Vec3(0, 1, 2)));

        Vec3 w(1, 1, 1);
        (w += Vec3(1, 1, 1)) += Vec3(1, 1, 1);   // 참조 반환이라 체이닝 가능
        assert(approx(w, Vec3(3, 3, 3)));
    }

    // 이항 연산자
    {
        Vec3 a(1, 2, 3), b(4, 5, 6);
        assert(approx(a + b, Vec3(5, 7, 9)));
        assert(approx(b - a, Vec3(3, 3, 3)));
        assert(approx(-a, Vec3(-1, -2, -3)));
        assert(approx(a * 2.0, Vec3(2, 4, 6)));
        assert(approx(2.0 * a, a * 2.0));          // 스칼라가 왼쪽이어도 동작
        assert(approx(b / 2.0, Vec3(2, 2.5, 3)));
        assert(approx(a * b, Vec3(4, 10, 18)));    // 성분별 곱 (내적 아님)
    }

    // dot
    {
        Vec3 x(1, 0, 0), y(0, 1, 0);
        assert(approx(dot(x, y), 0));                          // 직교
        assert(approx(dot(Vec3(1, 2, 3), Vec3(4, 5, 6)), 32)); // 4 + 10 + 18
    }

    // cross — 오른손 좌표계 확인
    {
        Vec3 x(1, 0, 0), y(0, 1, 0), z(0, 0, 1);
        assert(approx(cross(x, y), z));
        assert(approx(cross(y, z), x));
        assert(approx(cross(z, x), y));
        assert(approx(cross(y, x), -z));                       // 반교환: a×b = -(b×a)

        Vec3 a(1, 2, 3), b(4, 5, 6);
        Vec3 c = cross(a, b);
        assert(approx(dot(c, a), 0) && approx(dot(c, b), 0));  // 두 벡터 모두에 수직
    }

    // length / lengthSquared / normalize
    {
        Vec3 v(3, 4, 0);
        assert(approx(lengthSquared(v), 25));
        assert(approx(length(v), 5));

        Vec3 n = normalize(v);
        assert(approx(length(n), 1));
        assert(approx(n, Vec3(0.6, 0.8, 0)));                  // 방향 유지
    }

    // 별칭 — 같은 타입이라 서로 섞여도 컴파일됨
    {
        Point3 p(1, 2, 3);
        Color  c(0.5, 0.5, 0.5);
        Vec3   d = p + Vec3(1, 1, 1);
        assert(approx(d, Point3(2, 3, 4)));
        assert(approx(c * 2.0, Color(1, 1, 1)));
    }

    // componentMin / componentMax
    {
        Vec3 a(1, 5, -2), b(3, 0, -1);
        assert(approx(componentMin(a, b), Vec3(1, 0, -2)));
        assert(approx(componentMax(a, b), Vec3(3, 5, -1)));
        assert(approx(componentMin(a, a), a));
        assert(approx(componentMax(a, a), a));
    }

    std::cout << "[pass] Vec3\n";
}

// ---------------------------------------------------------------------------
// Image
// ---------------------------------------------------------------------------

// 크기 getter, 기본값 검정, const / non-const at
static void testImageBasics() {
    Image img(kTestWidth, kTestHeight);
    assert(img.getWidth() == kTestWidth && img.getHeight() == kTestHeight);
    assert(approx(img.at(0, 0), Color(0, 0, 0)));               // 기본값 검정

    img.at(kTestWidth - 1, kTestHeight - 1) = Color(1, 2, 3);   // non-const at 으로 쓰기
    Image const& cref = img;
    assert(approx(cref.at(kTestWidth - 1, kTestHeight - 1), Color(1, 2, 3)));  // const at 으로 읽기

    std::cout << "[pass] Image basics\n";
}

// 그라디언트 — 기대: 왼쪽 위 검정 / 오른쪽 위 빨강 / 왼쪽 아래 초록 / 오른쪽 아래 노랑
static bool testGradient() {
    Image img(kTestWidth, kTestHeight);
    for (int y = 0; y < kTestHeight; ++y) {
        for (int x = 0; x < kTestWidth; ++x) {
            double r = double(x) / (kTestWidth - 1);    // -1: 마지막 픽셀이 정확히 1.0
            double g = double(y) / (kTestHeight - 1);
            img.at(x, y) = Color(r, g, 0.0);
        }
    }
    return savePPM(img, "gradient.ppm");
}

// 회색 계단 11칸 — 감마가 맞으면 밝기가 눈으로 보기에 고르게 증가
static bool testGrayRamp() {
    constexpr int kSteps = 11;
    Image img(kTestWidth, kTestHeight);
    for (int y = 0; y < kTestHeight; ++y) {
        for (int x = 0; x < kTestWidth; ++x) {
            int band = x * kSteps / kTestWidth;         // 0 ~ 10
            double v = double(band) / (kSteps - 1);     // 0.0 ~ 1.0
            img.at(x, y) = Color(v, v, v);
        }
    }
    return savePPM(img, "gray_ramp.ppm");
}

// NaN 블록 — 회색 배경 가운데 마젠타 사각형
static bool testNaN() {
    Image img(kTestWidth, kTestHeight);
    double const nan = std::numeric_limits<double>::quiet_NaN();

    for (int y = 0; y < kTestHeight; ++y)
        for (int x = 0; x < kTestWidth; ++x)
            img.at(x, y) = Color(0.2, 0.2, 0.2);

    int cx = kTestWidth / 2, cy = kTestHeight / 2;
    for (int y = cy - 10; y < cy + 10; ++y)
        for (int x = cx - 10; x < cx + 10; ++x)
            img.at(x, y) = Color(nan, 0.0, 0.0);        // 한 채널만 NaN이어도 잡혀야 함

    return savePPM(img, "nan_test.ppm");
}

// ---------------------------------------------------------------------------
// Ray
// ---------------------------------------------------------------------------

// at(t) = origin + t * direction, t = 0 이면 origin
static void testRay() {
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
static void testCamera() {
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
static void testSphere() {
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
static void testTriangle() {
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
static void testAabb() {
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
static void testMeshGen() {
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
static void testBvhBuild() {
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
static void testBvhIntersect() {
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


struct Point2 {
    double x = 0.0;
    double y = 0.0;
};

// [0, 1)² 의 점들을 이미지에 찍기. 같은 픽셀에 여러 번 찍히면 밝아짐 (밀도 확인용)
static void plotPoints2D(Image& image, std::vector<Point2> const& points,
    Color const& color, double intensity = 0.35) {
    int const w = image.getWidth();
    int const h = image.getHeight();
    for (Point2 const& p : points) {
        int px = static_cast<int>(p.x * w);
        int py = static_cast<int>((1.0 - p.y) * h);       // y 위쪽이 1 (수학 좌표처럼)
        if (px < 0 || px >= w || py < 0 || py >= h) continue;
        image.at(px, py) += color * intensity;
    }
}

// 칸별 개수를 막대 이미지로. 흰 가로선 = 기대값(균등이면 모든 막대가 이 근처)
static bool plotHistogram(std::vector<int> const& counts, double expected,
    std::string const& filename) {
    constexpr int kBarWidth = 4;
    constexpr int kHeight = 160;
    int const bins = static_cast<int>(counts.size());
    Image image(bins * kBarWidth, kHeight);

    double const scale = (kHeight * 0.45) / expected;      // 기대값이 높이의 45% 지점
    int const expectedRow = kHeight - 1 - static_cast<int>(expected * scale);

    for (int b = 0; b < bins; ++b) {
        int barHeight = static_cast<int>(counts[b] * scale);
        for (int x = b * kBarWidth; x < (b + 1) * kBarWidth - 1; ++x) {
            for (int y = kHeight - 1; y >= 0 && y >= kHeight - barHeight; --y) {
                image.at(x, y) = Color(0.2, 0.5, 0.9);
            }
        }
    }
    for (int x = 0; x < image.getWidth(); ++x) {
        if (expectedRow >= 0 && expectedRow < kHeight) image.at(x, expectedRow) = Color(1, 1, 1);
    }
    return savePPM(image, filename);
}

// 카이제곱 통계량: Σ (관측 - 기대)² / 기대
static double chiSquare(std::vector<int> const& counts, double expected) {
    double chi2 = 0.0;
    for (int c : counts) {
        double d = c - expected;
        chi2 += d * d / expected;
    }
    return chi2;
}

// 피어슨 상관계수
static double correlation(std::vector<double> const& a, std::vector<double> const& b) {
    size_t const n = a.size();
    double meanA = 0.0, meanB = 0.0;
    for (size_t i = 0; i < n; ++i) { meanA += a[i]; meanB += b[i]; }
    meanA /= n;
    meanB /= n;

    double cov = 0.0, varA = 0.0, varB = 0.0;
    for (size_t i = 0; i < n; ++i) {
        double da = a[i] - meanA, db = b[i] - meanB;
        cov += da * db;
        varA += da * da;
        varB += db * db;
    }
    return cov / std::sqrt(varA * varB);
}

// 비교용 나쁜 생성기: 32비트 LCG의 하위 8비트만 사용 → 주기 256, 격자 패턴
struct BadLcg {
    uint32_t state = 12345;
    double next() {
        state = state * 1103515245u + 12345u;
        return (state & 0xFFu) / 256.0;
    }
};

// 정답값 / 재현성 / 수열 독립성 / 범위 / 평균·분산 / 카이제곱 / 연속 쌍 상관 / 수열 간 상관
static void testRng() {
    // 정답값: pcg-random.org 데모 (seed 42, sequence 54)
    {
        PCG32 rng(42, 54);
        uint32_t const expected[] = { 0xa15c02b7u, 0x7b47f409u, 0xba1d3330u,
                                      0x83d2f293u, 0xbfa4784bu, 0xcbed606eu };
        for (uint32_t e : expected) assert(rng.nextUint32() == e);
    }

    // 재현성: 같은 시드 + 같은 수열 → 같은 수열
    {
        PCG32 a(2026, 7), b(2026, 7);
        for (int i = 0; i < 1000; ++i) assert(a.nextUint32() == b.nextUint32());
    }

    // 수열 독립성: 시드가 같아도 수열 번호가 다르면 다른 값
    {
        PCG32 a(2026, 0), b(2026, 1);
        int same = 0;
        for (int i = 0; i < 1000; ++i) {
            if (a.nextUint32() == b.nextUint32()) ++same;
        }
        assert(same < 5);
    }

    // 분포 검사용 샘플
    constexpr int kN = 100000;
    std::vector<double> samples(kN);
    {
        PCG32 rng(12345, 0);
        for (double& s : samples) s = rng.nextDouble();
    }

    // 범위 [0, 1)
    for (double s : samples) assert(s >= 0.0 && s < 1.0);

    // 평균 1/2, 분산 1/12
    {
        double mean = 0.0;
        for (double s : samples) mean += s;
        mean /= kN;

        double var = 0.0;
        for (double s : samples) var += (s - mean) * (s - mean);
        var /= (kN - 1);

        assert(std::fabs(mean - 0.5) < 0.005);              // 평균의 표준오차 ≈ 0.0009
        assert(std::fabs(var - 1.0 / 12.0) < 0.002);        // 분산 추정의 표준오차 ≈ 0.00024
    }

    // 카이제곱: 64칸, 자유도 63 → 정상이면 63 근처, 100 초과면 고르지 않음
    {
        constexpr int kBins = 64;
        std::vector<int> counts(kBins, 0);
        for (double s : samples) ++counts[static_cast<int>(s * kBins)];
        double chi2 = chiSquare(counts, static_cast<double>(kN) / kBins);
        std::cout << "  rng chi-square (64 bins, dof 63): " << chi2 << "\n";
        assert(chi2 < 100.0);
    }

    // 연속 쌍 (x_i, x_i+1) 상관 ≈ 0
    {
        std::vector<double> a(samples.begin(), samples.end() - 1);
        std::vector<double> b(samples.begin() + 1, samples.end());
        double r = correlation(a, b);
        std::cout << "  rng lag-1 correlation: " << r << "\n";
        assert(std::fabs(r) < 0.015);                        // 표준오차 ≈ 1/sqrt(N) ≈ 0.003
    }

    // 수열 0 과 수열 1 의 같은 위치 값 상관 ≈ 0
    {
        PCG32 s0(777, 0), s1(777, 1);
        std::vector<double> a(kN), b(kN);
        for (int i = 0; i < kN; ++i) { a[i] = s0.nextDouble(); b[i] = s1.nextDouble(); }
        double r = correlation(a, b);
        std::cout << "  rng stream correlation: " << r << "\n";
        assert(std::fabs(r) < 0.015);
    }

    std::cout << "[pass] RNG\n";
}

// 눈으로 확인하는 이미지들
static bool testRngImages() {
    bool ok = true;
    constexpr int kSize = 256;
    constexpr int kPoints = 20000;

    // (u, v) 산점도
    {
        PCG32 rng(1, 0);
        std::vector<Point2> pts(kPoints);
        for (Point2& p : pts) { p.x = rng.nextDouble(); p.y = rng.nextDouble(); }
        Image img(kSize, kSize);
        plotPoints2D(img, pts, Color(1, 1, 1));
        ok &= savePPM(img, "rng_scatter.ppm");
    }

    // 연속 쌍 (x_i, x_i+1)
    {
        PCG32 rng(2, 0);
        std::vector<Point2> pts(kPoints);
        double prev = rng.nextDouble();
        for (Point2& p : pts) {
            double cur = rng.nextDouble();
            p.x = prev;
            p.y = cur;
            prev = cur;
        }
        Image img(kSize, kSize);
        plotPoints2D(img, pts, Color(1, 1, 1));
        ok &= savePPM(img, "rng_pairs.ppm");
    }

    // 수열 0 (빨강) / 수열 1 (초록), 같은 시드
    {
        PCG32 s0(3, 0), s1(3, 1);
        std::vector<Point2> p0(kPoints / 2), p1(kPoints / 2);
        for (Point2& p : p0) { p.x = s0.nextDouble(); p.y = s0.nextDouble(); }
        for (Point2& p : p1) { p.x = s1.nextDouble(); p.y = s1.nextDouble(); }
        Image img(kSize, kSize);
        plotPoints2D(img, p0, Color(1, 0, 0), 0.6);
        plotPoints2D(img, p1, Color(0, 1, 0), 0.6);
        ok &= savePPM(img, "rng_streams.ppm");
    }

    // 히스토그램 64칸
    {
        constexpr int kN = 100000;
        constexpr int kBins = 64;
        PCG32 rng(4, 0);
        std::vector<int> counts(kBins, 0);
        for (int i = 0; i < kN; ++i) ++counts[static_cast<int>(rng.nextDouble() * kBins)];
        ok &= plotHistogram(counts, static_cast<double>(kN) / kBins, "rng_histogram.ppm");
    }

    // 비교용: 나쁜 생성기의 연속 쌍 → 격자 패턴
    {
        BadLcg bad;
        std::vector<Point2> pts(kPoints);
        double prev = bad.next();
        for (Point2& p : pts) {
            double cur = bad.next();
            p.x = prev;
            p.y = cur;
            prev = cur;
        }
        Image img(kSize, kSize);
        plotPoints2D(img, pts, Color(1, 0.6, 0.2));
        ok &= savePPM(img, "rng_bad_lcg_pairs.ppm");
    }

    return ok;
}


// ---------------------------------------------------------------------------
// PFM
// ---------------------------------------------------------------------------

static std::string outputPath(const std::string& filename) {
    return std::string(RENDERER_OUTPUT_DIR) + "/" + filename;
}

// readPFM 을 거치지 않고 파일의 float 데이터를 순서 그대로 읽기 (헤더는 건너뜀)
static std::vector<float> readRawPfmFloats(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    assert(file);

    std::string magic;
    int width = 0, height = 0;
    double scale = 0.0;
    file >> magic >> width >> height >> scale;
    assert(magic == "PF" && scale < 0.0);
    file.get();                                            // 헤더 뒤 개행 1바이트

    std::vector<float> data(static_cast<size_t>(width) * height * 3);
    file.read(reinterpret_cast<char*>(data.data()),
        static_cast<std::streamsize>(data.size() * sizeof(float)));
    assert(file);
    return data;
}

// 왕복 / 방향(파일 바이트 직접 확인) / 값 보존(1 초과, 음수, NaN) / 실패 시 out 유지 / 잘못된 파일 거부
static void testPfm() {
    // 왕복: 픽셀마다 다른 값, 정사각형 아닌 크기
    {
        constexpr int kW = 4, kH = 3;
        Image src(kW, kH);
        for (int y = 0; y < kH; ++y) {
            for (int x = 0; x < kW; ++x) {
                src.at(x, y) = Color(x, y, x * 10 + y);
            }
        }
        assert(savePFM(src, "pfm_roundtrip.pfm"));

        Image dst(1, 1);
        assert(readPFM(outputPath("pfm_roundtrip.pfm"), dst));
        assert(dst.getWidth() == kW && dst.getHeight() == kH);
        for (int y = 0; y < kH; ++y) {
            for (int x = 0; x < kW; ++x) {
                assert(approx(dst.at(x, y), src.at(x, y), 1e-6));
            }
        }
    }

    // 방향: 파일에는 아래 행부터 → 첫 float 3개 = 왼쪽 아래, 마지막 행 첫 픽셀 = 왼쪽 위
    // (왕복 테스트는 쓰기·읽기가 둘 다 뒤집혀도 통과하므로 바이트를 직접 확인)
    {
        constexpr int kW = 3, kH = 2;
        Image img(kW, kH);
        img.at(0, 0) = Color(10, 20, 30);             // 왼쪽 위
        img.at(0, kH - 1) = Color(1, 2, 3);                // 왼쪽 아래
        img.at(kW - 1, 0) = Color(7, 8, 9);                // 오른쪽 위
        assert(savePFM(img, "pfm_orientation.pfm"));

        std::vector<float> raw = readRawPfmFloats(outputPath("pfm_orientation.pfm"));
        assert(raw.size() == static_cast<size_t>(kW * kH * 3));

        assert(raw[0] == 1.0f && raw[1] == 2.0f && raw[2] == 3.0f);

        const size_t top = static_cast<size_t>(kH - 1) * kW * 3;          // 마지막 행 = 이미지 맨 위
        assert(raw[top] == 10.0f && raw[top + 1] == 20.0f && raw[top + 2] == 30.0f);

        const size_t topRight = top + static_cast<size_t>(kW - 1) * 3;    // 행 안에서는 왼쪽 → 오른쪽
        assert(raw[topRight] == 7.0f && raw[topRight + 1] == 8.0f && raw[topRight + 2] == 9.0f);
    }

    // 값 보존: 클램프·감마 없음, NaN 그대로
    {
        Image img(4, 1);
        const double nan = std::numeric_limits<double>::quiet_NaN();
        img.at(0, 0) = Color(5.0, 100.0, 0.25);            // 1 초과
        img.at(1, 0) = Color(-1.0, -0.5, 0.0);             // 음수, 0
        img.at(2, 0) = Color(nan, 1.0, 2.0);               // NaN
        img.at(3, 0) = Color(1e-7, 65504.0, 0.1);          // 아주 작은 값 / 큰 값
        assert(savePFM(img, "pfm_values.pfm"));

        Image dst(1, 1);
        assert(readPFM(outputPath("pfm_values.pfm"), dst));
        assert(approx(dst.at(0, 0), Color(5.0, 100.0, 0.25), 1e-6));
        assert(approx(dst.at(1, 0), Color(-1.0, -0.5, 0.0), 1e-6));
        assert(std::isnan(dst.at(2, 0).x));
        assert(approx(dst.at(2, 0).y, 1.0, 1e-6) && approx(dst.at(2, 0).z, 2.0, 1e-6));
        // float 정밀도: 상대 오차 약 6e-8
        assert(std::fabs(dst.at(3, 0).x - 1e-7) < 1e-13);
        assert(approx(dst.at(3, 0).y, 65504.0, 1e-9));
        assert(std::fabs(dst.at(3, 0).z - 0.1) < 1e-8);
    }

    // 실패하면 out 그대로 / 잘못된 파일 거부
    {
        Image keep(2, 2);
        keep.at(1, 1) = Color(0.5, 0.5, 0.5);

        // 없는 파일
        assert(!readPFM(outputPath("pfm_does_not_exist.pfm"), keep));
        assert(keep.getWidth() == 2 && keep.getHeight() == 2);
        assert(approx(keep.at(1, 1), Color(0.5, 0.5, 0.5)));

        // PPM 파일 (매직 넘버 P3)
        assert(savePPM(keep, "pfm_not_a_pfm.ppm"));
        assert(!readPFM(outputPath("pfm_not_a_pfm.ppm"), keep));
        assert(approx(keep.at(1, 1), Color(0.5, 0.5, 0.5)));

        // 데이터가 잘린 파일: 헤더는 4×3 인데 float 는 1행 분량만
        {
            std::ofstream file(outputPath("pfm_truncated.pfm"), std::ios::binary);
            file << "PF\n4 3\n-1.0\n";
            float row[4 * 3] = {};
            file.write(reinterpret_cast<const char*>(row), sizeof(row));
        }
        assert(!readPFM(outputPath("pfm_truncated.pfm"), keep));
        assert(keep.getWidth() == 2 && keep.getHeight() == 2);
        assert(approx(keep.at(1, 1), Color(0.5, 0.5, 0.5)));
    }

    std::cout << "[pass] PFM\n";
}


// ---------------------------------------------------------------------------
// OBJ
// ---------------------------------------------------------------------------

// 문자열을 OBJ 로 읽기
static bool loadObjString(const std::string& text, ObjMesh& out) {
    std::istringstream input(text);
    return loadOBJ(input, out);
}

// 감기는 방향(CCW)으로 정해지는 면 법선 (Triangle::intersect 와 같은 정의)
static Vec3 unitFaceNormal(const Triangle& tri) {
    return normalize(cross(tri.v1 - tri.v0, tri.v2 - tri.v0));
}

static bool sameVertices(const Triangle& tri, const Point3& a, const Point3& b, const Point3& c) {
    return approx(tri.v0, a) && approx(tri.v1, b) && approx(tri.v2, c);
}

// 삼각형 / 사각형 분할 / 다각형 fan / 면 형식 / 음수 인덱스 / 주석·무시할 줄 /
// 큐브 법선 / usemtl / 잘못된 입력 / 실패 시 out 유지 / 파일 경로 버전
static void testObjLoader() {
    // 삼각형 하나: 꼭짓점 값, 감기는 방향 → 법선 +z
    {
        ObjMesh mesh;
        assert(loadObjString(
            "v 0 0 0\n"
            "v 1 0 0\n"
            "v 0 1 0\n"
            "f 1 2 3\n", mesh));
        assert(mesh.triangles.size() == 1);
        assert(sameVertices(mesh.triangles[0], Point3(0, 0, 0), Point3(1, 0, 0), Point3(0, 1, 0)));
        assert(approx(unitFaceNormal(mesh.triangles[0]), Vec3(0, 0, 1)));
    }

    // 사각형 → 삼각형 2개 (0,1,2) (0,2,3), 둘 다 감기는 방향 유지
    {
        ObjMesh mesh;
        assert(loadObjString(
            "v 0 0 0\n"
            "v 1 0 0\n"
            "v 1 1 0\n"
            "v 0 1 0\n"
            "f 1 2 3 4\n", mesh));
        assert(mesh.triangles.size() == 2);
        assert(sameVertices(mesh.triangles[0], Point3(0, 0, 0), Point3(1, 0, 0), Point3(1, 1, 0)));
        assert(sameVertices(mesh.triangles[1], Point3(0, 0, 0), Point3(1, 1, 0), Point3(0, 1, 0)));
        for (const Triangle& tri : mesh.triangles) assert(approx(unitFaceNormal(tri), Vec3(0, 0, 1)));
    }

    // 오각형 → fan 으로 삼각형 3개, 모두 첫 꼭짓점 공유
    {
        ObjMesh mesh;
        assert(loadObjString(
            "v 0 0 0\nv 2 0 0\nv 3 1 0\nv 1 2 0\nv -1 1 0\n"
            "f 1 2 3 4 5\n", mesh));
        assert(mesh.triangles.size() == 3);
        for (const Triangle& tri : mesh.triangles) {
            assert(approx(tri.v0, Point3(0, 0, 0)));
            assert(approx(unitFaceNormal(tri), Vec3(0, 0, 1)));
        }
        assert(approx(mesh.triangles[2].v2, Point3(-1, 1, 0)));
    }

    // 면 형식 v/vt/vn, v//vn, v/vt → 정점 번호만 사용
    {
        const std::string vertices =
            "v 0 0 0\nv 1 0 0\nv 0 1 0\n"
            "vt 0 0\nvt 1 0\nvt 0 1\n"
            "vn 0 0 1\n";
        const char* faces[] = {
            "f 1/1/1 2/2/1 3/3/1\n",
            "f 1//1 2//1 3//1\n",
            "f 1/1 2/2 3/3\n",
        };
        for (const char* f : faces) {
            ObjMesh mesh;
            assert(loadObjString(vertices + f, mesh));
            assert(mesh.triangles.size() == 1);
            assert(sameVertices(mesh.triangles[0], Point3(0, 0, 0), Point3(1, 0, 0), Point3(0, 1, 0)));
        }
    }

    // 음수 인덱스: 그 줄 시점에서 뒤에서부터
    {
        ObjMesh mesh;
        assert(loadObjString(
            "v 9 9 9\n"                    // 1번 (사용 안 함)
            "v 0 0 0\nv 1 0 0\nv 0 1 0\n"  // 2, 3, 4번
            "f -3 -2 -1\n"                 // → 2, 3, 4번
            "v 5 5 5\n"                    // 5번 추가 후
            "f -4 -3 -2\n", mesh));        // → 여전히 2, 3, 4번
        assert(mesh.triangles.size() == 2);
        for (const Triangle& tri : mesh.triangles) {
            assert(sameVertices(tri, Point3(0, 0, 0), Point3(1, 0, 0), Point3(0, 1, 0)));
        }
    }

    // 주석 / 빈 줄 / 무시할 태그 / 앞뒤 공백 / Windows 줄 끝(\r\n)
    {
        ObjMesh mesh;
        assert(loadObjString(
            "# comment\r\n"
            "\r\n"
            "mtllib scene.mtl\r\n"
            "o Triangle\r\n"
            "g group\r\n"
            "s off\r\n"
            "   v   0 0 0  \r\n"
            "v 1 0 0\r\n"
            "v 0 1 0\r\n"
            "vn 0 0 1\r\n"
            "f 1 2 3\r\n", mesh));
        assert(mesh.triangles.size() == 1);
        assert(sameVertices(mesh.triangles[0], Point3(0, 0, 0), Point3(1, 0, 0), Point3(0, 1, 0)));
    }

    // 큐브: 면 6개 → 삼각형 12개, 모든 법선이 바깥쪽
    {
        ObjMesh mesh;
        assert(loadObjString(
            "v -1 -1 -1\nv  1 -1 -1\nv  1  1 -1\nv -1  1 -1\n"   // 1-4: z = -1
            "v -1 -1  1\nv  1 -1  1\nv  1  1  1\nv -1  1  1\n"   // 5-8: z = +1
            "f 5 6 7 8\n"      // +z
            "f 2 1 4 3\n"      // -z
            "f 6 2 3 7\n"      // +x
            "f 1 5 8 4\n"      // -x
            "f 8 7 3 4\n"      // +y
            "f 1 2 6 5\n",     // -y
            mesh));
        assert(mesh.triangles.size() == 12);
        for (const Triangle& tri : mesh.triangles) {
            Point3 center = (tri.v0 + tri.v1 + tri.v2) / 3.0;
            assert(dot(unitFaceNormal(tri), center) > 0.0);          // 큐브 중심이 원점 → 바깥쪽
        }
    }

    // usemtl: 삼각형마다 재질 id, 같은 이름은 같은 id, 없으면 "default"
    {
        ObjMesh mesh;
        assert(loadObjString(
            "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n"
            "f 1 2 3\n"            // usemtl 이전 → default
            "usemtl red\n"
            "f 1 2 3 4\n"          // red ×2
            "usemtl white\n"
            "f 1 2 3\n"            // white
            "usemtl red\n"
            "f 1 3 4\n",           // red (기존 id 재사용)
            mesh));
        assert(mesh.triangles.size() == 5);
        assert(mesh.materialIDs.size() == mesh.triangles.size());
        assert(mesh.materialNames.size() == 3);

        const std::vector<std::string>& names = mesh.materialNames;
        const std::vector<int>& ids = mesh.materialIDs;
        assert(names[ids[0]] == "default");
        assert(names[ids[1]] == "red" && names[ids[2]] == "red");
        assert(names[ids[3]] == "white");
        assert(names[ids[4]] == "red" && ids[4] == ids[1]);
    }

    // usemtl 이 없는 파일 → 재질 "default" 하나
    {
        ObjMesh mesh;
        assert(loadObjString("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", mesh));
        assert(mesh.materialNames.size() == 1 && mesh.materialNames[0] == "default");
        assert(mesh.materialIDs.size() == 1 && mesh.materialIDs[0] == 0);
    }

    // 면이 없는 파일 → 성공, 빈 결과
    {
        ObjMesh mesh;
        assert(loadObjString("# empty\nv 0 0 0\n", mesh));
        assert(mesh.triangles.empty() && mesh.materialIDs.empty());
    }

    // 잘못된 입력 → false, out 은 이전 값 그대로
    {
        ObjMesh keep;
        assert(loadObjString("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", keep));
        assert(keep.triangles.size() == 1);

        const char* bad[] = {
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 4\n",     // 범위 밖 (정점 3개)
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 0 1 2\n",     // 0 번은 없음
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nf -4 -2 -1\n",  // 음수 범위 밖
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2\n",       // 꼭짓점 2개
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 x\n",     // 숫자 아님
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3a\n",    // 숫자 뒤 쓰레기
            "v 0 0 0\nv 1 0\nv 0 1 0\nf 1 2 3\n",       // 좌표 부족
            "v 0 0 0\nv 1 0 abc\nv 0 1 0\nf 1 2 3\n",   // 좌표가 숫자 아님
            "f 1 2 3\nv 0 0 0\nv 1 0 0\nv 0 1 0\n",     // 정점보다 면이 먼저
        };
        for (const char* text : bad) {
            assert(!loadObjString(text, keep));
            assert(keep.triangles.size() == 1);                  // 실패하면 out 유지
            assert(keep.materialIDs.size() == 1);
        }
    }

    // 파일 경로 버전: 없는 파일 → false / 실제 파일 왕복
    {
        ObjMesh mesh;
        assert(!loadOBJ(std::string(RENDERER_OUTPUT_DIR) + "/obj_does_not_exist.obj", mesh));

        std::filesystem::create_directories(RENDERER_OUTPUT_DIR);
        const std::string path = std::string(RENDERER_OUTPUT_DIR) + "/obj_test_quad.obj";
        {
            std::ofstream file(path);
            file << "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n";
        }
        assert(loadOBJ(path, mesh));
        assert(mesh.triangles.size() == 2);
    }

    std::cout << "[pass] OBJ loader\n";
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
static void testBvhPrimIndex() {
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
static void testCameraLookAt() {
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
// Triangle sampling
// ---------------------------------------------------------------------------

// 점 p 의 무게중심 좌표 (b0, b1, b2). p 가 삼각형 평면 위에 있다고 가정
static Vec3 barycentricOf(const Triangle& tri, const Point3& p) {
    const Vec3 n = cross(tri.v1 - tri.v0, tri.v2 - tri.v0);
    const double denom = dot(n, n);
    const double b0 = dot(n, cross(tri.v2 - tri.v1, p - tri.v1)) / denom;
    const double b1 = dot(n, cross(tri.v0 - tri.v2, p - tri.v2)) / denom;
    return Vec3(b0, b1, 1.0 - b0 - b1);
}

// 삼각형 평면 위 + 삼각형 안 (경계 포함, eps 여유)
static bool onTriangle(const Triangle& tri, const Point3& p, double eps = 1e-9) {
    const Vec3 n = normalize(cross(tri.v1 - tri.v0, tri.v2 - tri.v0));
    if (std::fabs(dot(p - tri.v0, n)) > eps) return false;
    const Vec3 b = barycentricOf(tri, p);
    return b.x >= -eps && b.y >= -eps && b.z >= -eps;
}

// area / 꼭짓점 대응 / 평면·내부 / 평균 = 무게중심 / 중점 분할 4칸 균등 (√ 빠지면 꼭짓점 칸에 몰림)
static void testSampleUniformTriangle() {
    // area
    {
        Triangle right(Point3(0, 0, 0), Point3(2, 0, 0), Point3(0, 3, 0));
        assert(approx(right.area(), 3.0));
        Triangle degenerate(Point3(0, 0, 0), Point3(1, 1, 1), Point3(2, 2, 2));
        assert(approx(degenerate.area(), 0.0));
    }

    // 난수 끝값 → 꼭짓점
    {
        Triangle tri(Point3(1, 2, 3), Point3(4, 2, 3), Point3(1, 6, 3));
        assert(approx(sampleUniformTriangle(tri, 0.0, 0.0), tri.v0));
        assert(approx(sampleUniformTriangle(tri, 0.0, 1.0), tri.v0));     // s = 0 이면 u2 와 무관
        assert(approx(sampleUniformTriangle(tri, 1.0, 1.0), tri.v1));
        assert(approx(sampleUniformTriangle(tri, 1.0, 0.0), tri.v2));
    }

    // 기울어진 3D 삼각형에서 무작위 샘플
    const Triangle tri(Point3(-1, 0.5, -2), Point3(2, 1.5, -3), Point3(0.5, 3, -1));
    constexpr int kN = 200000;
    PCG32 rng(13, 0);

    Vec3 mean(0, 0, 0);
    // 중점으로 나눈 4칸: 0 = v0 쪽, 1 = v1 쪽, 2 = v2 쪽, 3 = 가운데
    std::vector<int> counts(4, 0);
    for (int i = 0; i < kN; ++i) {
        Point3 p = sampleUniformTriangle(tri, rng.nextDouble(), rng.nextDouble());
        assert(onTriangle(tri, p));
        mean += p;

        Vec3 b = barycentricOf(tri, p);
        if (b.x > 0.5) ++counts[0];
        else if (b.y > 0.5) ++counts[1];
        else if (b.z > 0.5) ++counts[2];
        else ++counts[3];
    }
    mean /= kN;
    assert(approx(mean, tri.centroid(), 0.01));                  // 균등이면 평균 = 무게중심

    // 4칸은 넓이가 같으므로 각각 1/4 → 카이제곱 (자유도 3, 정상이면 3 근처, 16 초과는 0.1% 미만)
    const double expected = kN / 4.0;
    double chi2 = 0.0;
    for (int c : counts) chi2 += (c - expected) * (c - expected) / expected;
    std::cout << "  triangle sampling chi-square (4 cells, dof 3): " << chi2 << "\n";
    assert(chi2 < 16.0);

    std::cout << "[pass] Triangle sampling\n";
}

// 눈으로 확인: √ 있는 샘플링 vs √ 없는 샘플링 (꼭짓점 v0 = 왼쪽 아래에 몰리는지)
static bool testTriangleSamplingImages() {
    bool ok = true;
    constexpr int kSize = 256;
    constexpr int kPoints = 30000;
    const Triangle tri(Point3(0.05, 0.05, 0), Point3(0.95, 0.05, 0), Point3(0.5, 0.95, 0));

    PCG32 rng(14, 0);
    std::vector<Point2> uniform(kPoints), naive(kPoints);
    for (int i = 0; i < kPoints; ++i) {
        double u1 = rng.nextDouble(), u2 = rng.nextDouble();
        Point3 p = sampleUniformTriangle(tri, u1, u2);
        uniform[i] = { p.x, p.y };

        double b0 = 1.0 - u1, b1 = u1 * u2, b2 = 1.0 - b0 - b1;   // √ 없는 버전 (잘못된 분포)
        Point3 q = b0 * tri.v0 + b1 * tri.v1 + b2 * tri.v2;
        naive[i] = { q.x, q.y };
    }

    Image a(kSize, kSize), b(kSize, kSize);
    plotPoints2D(a, uniform, Color(1, 1, 1), 0.25);
    plotPoints2D(b, naive, Color(1, 0.6, 0.2), 0.25);
    ok &= savePPM(a, "triangle_sampling_uniform.ppm");
    ok &= savePPM(b, "triangle_sampling_naive.ppm");
    return ok;
}

// ---------------------------------------------------------------------------
// Scene materials / lights
// ---------------------------------------------------------------------------

// 테스트 씬:
//   floor  : 4×4 바닥 (y = 0), 광원 아님
//   lightA : y = 2 의 1×1 사각형, 아래(-y)를 향함 → 삼각형 2개, 넓이 0.5 씩
//   lightB : y = 2 의 2×1 사각형, 아래를 향함   → 삼각형 2개, 넓이 1.0 씩
//   lightA 재질의 넓이 0 삼각형 1개 (세 점이 한 직선) → 광원 목록에서 빠져야 함
static const char* kLightTestObj =
"v -2 0 -2\nv 2 0 -2\nv 2 0 2\nv -2 0 2\n"          // 1-4  floor
"v 0 2 0\nv 1 2 0\nv 1 2 1\nv 0 2 1\n"              // 5-8  lightA
"v -3 2 0\nv -1 2 0\nv -1 2 1\nv -3 2 1\n"          // 9-12 lightB
"v 0 1 0\nv 1 1 0\nv 2 1 0\n"                       // 13-15 degenerate
"usemtl floor\n"
"f 1 4 3 2\n"                                        // 위(+y)를 향함
"usemtl lightA\n"
"f 5 6 7 8\n"                                        // 아래(-y)를 향함
"f 13 14 15\n"                                       // 넓이 0
"usemtl lightB\n"
"f 9 10 11 12\n";

static Scene makeLightTestScene() {
    ObjMesh mesh;
    assert(loadObjString(kLightTestObj, mesh));
    Scene scene;
    assert(scene.build(std::move(mesh)));
    return scene;
}

static int materialIndexOf(const Scene& scene, const std::string& name) {
    for (int id = 0; id < scene.materialCount(); ++id)
        if (scene.materialName(id) == name) return id;
    return -1;
}

// 기본 재질 / setMaterial / 순서 실수 / 광원 목록 / 넓이 0 제외 / 재빌드 / 광원 없는 씬
// selectLight 빈도·pmf·끝값 / sampleLightPoint 위치·pdf / Cornell box 광원 법선 (출력만)
static void testSceneLights() {
    // 기본 재질과 setMaterial
    {
        Scene scene = makeLightTestScene();
        assert(scene.materialCount() == 3);
        for (int id = 0; id < scene.materialCount(); ++id) {
            const Material& m = scene.material(id);
            std::cout << id << ": type " << static_cast<int>(m.type)
                << " albedo " << m.albedo.x << " " << m.albedo.y << " " << m.albedo.z
                << " emission " << m.emission.x << " " << m.emission.y << " " << m.emission.z << "\n";
            assert(approx(scene.material(id).albedo, Color(0.8, 0.8, 0.8)));
            assert(approx(scene.material(id).emission, Color(0, 0, 0)));
        }

        Material red;
        red.albedo = Color(0.9, 0.1, 0.1);
        assert(scene.setMaterial("floor", red));
        assert(approx(scene.material(materialIndexOf(scene, "floor")).albedo, Color(0.9, 0.1, 0.1)));
        assert(!scene.setMaterial("doesNotExist", red));             // 없는 이름 → false
    }

    // 순서 실수: emission 설정 전에 buildLights → 광원 0개 (터지지 않아야 함)
    {
        Scene scene = makeLightTestScene();
        scene.buildLights();
        assert(scene.lightCount() == 0);
        assert(approx(scene.lightArea(), 0.0));
    }

    Scene scene = makeLightTestScene();
    Material lightA, lightB;
    lightA.emission = Color(1, 2, 3);
    lightB.emission = Color(4, 5, 6);
    assert(scene.setMaterial("lightA", lightA));
    assert(scene.setMaterial("lightB", lightB));
    scene.buildLights();

    // 광원 목록: lightA 2개 + lightB 2개 (넓이 0 삼각형 제외), 바닥 제외
    {
        assert(scene.lightCount() == 4);
        assert(approx(scene.lightArea(), 3.0));                      // 0.5 + 0.5 + 1 + 1

        double sum = 0.0;
        int countA = 0, countB = 0;
        for (int i = 0; i < scene.lightCount(); ++i) {
            const AreaLight& l = scene.light(i);
            assert(l.area > 0.0);
            assert(approx(l.area, l.tri.area()));
            assert(l.primIndex >= 0 && l.primIndex < scene.triangleCount());
            assert(l.tri.v0.y == 2.0 && l.tri.v1.y == 2.0 && l.tri.v2.y == 2.0);
            if (approx(l.radiance, Color(1, 2, 3))) { ++countA; assert(approx(l.area, 0.5)); }
            else if (approx(l.radiance, Color(4, 5, 6))) { ++countB; assert(approx(l.area, 1.0)); }
            else assert(false && "unexpected radiance");
            sum += l.area;
        }
        assert(countA == 2 && countB == 2);
        assert(approx(sum, scene.lightArea()));
    }

    // 재빌드: 이전 목록이 남지 않음
    {
        scene.buildLights();
        assert(scene.lightCount() == 4);
        assert(approx(scene.lightArea(), 3.0));
    }

    // selectLight: 끝값, pmf, 빈도 ≈ 넓이 비율
    {
        double pmf = 0.0;
        int first = scene.selectLight(0.0, pmf);
        assert(first == 0);
        assert(approx(pmf, scene.light(0).area / scene.lightArea()));

        int last = scene.selectLight(std::nextafter(1.0, 0.0), pmf);   // 1 바로 아래
        assert(last == scene.lightCount() - 1);
        assert(approx(pmf, scene.light(last).area / scene.lightArea()));

        constexpr int kN = 200000;
        std::vector<int> counts(scene.lightCount(), 0);
        PCG32 rng(15, 0);
        for (int i = 0; i < kN; ++i) {
            int idx = scene.selectLight(rng.nextDouble(), pmf);
            assert(idx >= 0 && idx < scene.lightCount());
            assert(approx(pmf, scene.light(idx).area / scene.lightArea()));
            ++counts[idx];
        }
        for (int i = 0; i < scene.lightCount(); ++i) {
            double expected = scene.light(i).area / scene.lightArea();
            double observed = static_cast<double>(counts[i]) / kN;
            assert(std::fabs(observed - expected) < 0.005);          // 표준오차 ≈ 0.001
        }
    }

    // sampleLightPoint: 점이 고른 광원 위, pdfArea = 1 / 전체 넓이
    {
        PCG32 rng(16, 0);
        for (int i = 0; i < 20000; ++i) {
            int idx = -1;
            double pdfArea = 0.0;
            Point3 p = scene.sampleLightPoint(rng.nextDouble(), rng.nextDouble(), rng.nextDouble(), idx, pdfArea);
            assert(idx >= 0 && idx < scene.lightCount());
            assert(onTriangle(scene.light(idx).tri, p));
            assert(approx(pdfArea, 1.0 / scene.lightArea()));
        }
    }

    // 광원 없는 씬 (usemtl 없음 → default 재질만)
    {
        ObjMesh mesh;
        assert(loadObjString("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", mesh));
        Scene empty;
        assert(empty.build(std::move(mesh)));
        empty.buildLights();
        assert(empty.lightCount() == 0);
        assert(approx(empty.lightArea(), 0.0));
    }

    // Cornell box: 광원 삼각형 법선 출력 (assert 아님 — 결과를 보고 판단)
    //   (0, -1, 0) 이면 정상. (0, 1, 0) 이면 감기는 방향이 반대 → Mitsuba 에서 방이 깜깜해짐
    {
        ObjMesh mesh;
        const std::string path = std::string(RENDERER_ASSET_DIR) + "/CornellBox-Original.obj";
        if (loadOBJ(path, mesh)) {
            Scene cornell;
            assert(cornell.build(std::move(mesh)));
            Material light;
            light.emission = Color(1, 1, 1);
            if (cornell.setMaterial("light", light)) {
                cornell.buildLights();
                std::cout << "  Cornell box lights: " << cornell.lightCount()
                    << ", total area " << cornell.lightArea() << "\n";
                for (int i = 0; i < cornell.lightCount(); ++i) {
                    Vec3 n = unitFaceNormal(cornell.light(i).tri);
                    std::cout << "    light " << i << " normal (" << n.x << ", " << n.y << ", " << n.z << ")"
                        << (n.y < -0.99 ? "  ok (down)" : "  <-- check winding") << "\n";
                }
            }
            else {
                std::cout << "  Cornell box: material 'light' not found\n";
            }
        }
        else {
            std::cout << "  Cornell box: " << path << " not found, skipped\n";
        }
    }

    std::cout << "[pass] Scene materials / lights\n";
}



// ---------------------------------------------------------------------------
// sampleLight
// ---------------------------------------------------------------------------

// 삼각형이 점 x 에서 차지하는 입체각 (정확한 값, Van Oosterom–Strackee 공식)
//   tan(Ω/2) = |a · (b × c)| / (|a||b||c| + (a·b)|c| + (a·c)|b| + (b·c)|a|),  a, b, c = 꼭짓점 − x
static double triangleSolidAngle(const Triangle& tri, const Point3& x) {
    const Vec3 a = tri.v0 - x, b = tri.v1 - x, c = tri.v2 - x;
    const double la = length(a), lb = length(b), lc = length(c);
    const double numer = std::fabs(dot(a, cross(b, c)));
    const double denom = la * lb * lc + dot(a, b) * lc + dot(a, c) * lb + dot(b, c) * la;
    double omega = 2.0 * std::atan2(numer, denom);
    return omega;
}

// 삼각형의 코사인 가중 입체각 ∫ cosθ_x dω (정확한 값, Lambert 의 다각형 공식)
//   (1/2) Σ_edges θ_ij · (n · normalize(v_i × v_j)),  v = 꼭짓점 − x, θ_ij = v_i 와 v_j 사이 각
//   전제: 삼각형 전체가 법선 n 쪽 반구 안에 있음 (지평선에 걸리면 잘라내야 하지만 테스트 케이스는 해당 없음)
static double triangleProjectedSolidAngle(const Triangle& tri, const Point3& x, const Vec3& n) {
    const Vec3 v[3] = { normalize(tri.v0 - x), normalize(tri.v1 - x), normalize(tri.v2 - x) };
    double sum = 0.0;
    for (int i = 0; i < 3; ++i) {
        const Vec3& vi = v[i];
        const Vec3& vj = v[(i + 1) % 3];
        double theta = std::acos(std::clamp(dot(vi, vj), -1.0, 1.0));
        sum += theta * dot(n, normalize(cross(vi, vj)));
    }
    return 0.5 * std::fabs(sum);
}

// 모든 광원 삼각형의 정확한 적분값 (광원 앞면이 x 를 향하고, n 쪽 반구 안에 있다고 가정)
static double exactIntegralOverLights(const Scene& scene, const Point3& x, const Vec3& surfaceN, bool cosineWeighted) {
    double sum = 0.0;
    for (int i = 0; i < scene.lightCount(); ++i) {
        const Triangle& tri = scene.light(i).tri;
        sum += cosineWeighted ? triangleProjectedSolidAngle(tri, x, surfaceN) : triangleSolidAngle(tri, x);
    }
    return sum;
}

// sampleLight 로 같은 적분 추정: E[ g(wi) / pdf ], 무효 샘플은 0
static double integrateOverLightsBySampleLight(const Scene& scene, const Point3& x, const Vec3& surfaceN,
    bool cosineWeighted, int count, uint64_t seed) {
    PCG32 rng(seed, 0);
    double sum = 0.0;
    for (int i = 0; i < count; ++i) {
        LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
        if (s.pdfSolidAngle <= 0.0) continue;
        double g = cosineWeighted ? std::max(0.0, dot(surfaceN, s.wi)) : 1.0;
        sum += g / s.pdfSolidAngle;
    }
    return sum / count;
}

// 광원 없는 씬 / 개별 샘플 값 / 뒷면 / 광원 평면 위 / 입체각 적분 일치 / 코사인 가중 적분 일치
static void testSampleLight() {
    // 광원 없는 씬 → 항상 무효
    {
        ObjMesh mesh;
        assert(loadObjString("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", mesh));
        Scene empty;
        assert(empty.build(std::move(mesh)));
        empty.buildLights();
        LightSample s = empty.sampleLight(Point3(0, 0, 0), 0.3, 0.4, 0.5);
        assert(s.pdfSolidAngle == 0.0);
    }

    // Day 13 테스트 씬: lightA (x,z ∈ [0,1], y = 2, 아래 방향), lightB (x ∈ [-3,-1], z ∈ [0,1], y = 2)
    Scene scene = makeLightTestScene();
    Material lightA, lightB;
    lightA.emission = Color(1, 2, 3);
    lightB.emission = Color(4, 5, 6);
    assert(scene.setMaterial("lightA", lightA));
    assert(scene.setMaterial("lightB", lightB));
    scene.buildLights();
    assert(scene.lightCount() == 4);

    // 개별 샘플: 광원 아래 점에서 → 항상 유효, 각 필드가 서로 맞는지 직접 다시 계산
    {
        const Point3 x(0.3, 0.5, 0.6);
        PCG32 rng(21, 0);
        for (int i = 0; i < 20000; ++i) {
            LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            assert(s.pdfSolidAngle > 0.0);

            // 점이 어떤 광원 삼각형 위에 있고, radiance 가 그 광원 것
            bool found = false;
            for (int k = 0; k < scene.lightCount(); ++k) {
                if (onTriangle(scene.light(k).tri, s.point)) {
                    found = true;
                    assert(approx(s.radiance, scene.light(k).radiance));
                }
            }
            assert(found);

            assert(approx(s.normal, Vec3(0, -1, 0)));            // 두 광원 모두 아래 방향
            assert(approx(s.distance, length(s.point - x)));
            assert(approx(s.wi, normalize(s.point - x)));
            assert(approx(length(s.wi), 1.0));

            // pdf_ω = (1 / A) · d² / cosθ_p 를 테스트 쪽에서 다시 계산
            double cosP = dot(s.normal, -s.wi);
            double expected = (1.0 / scene.lightArea()) * s.distance * s.distance / cosP;
            assert(approx(s.pdfSolidAngle, expected, 1e-9 * expected));
        }
    }

    // 뒷면: 광원보다 위(y > 2)에서 → 항상 무효, radiance 0
    {
        const Point3 above(0.5, 3.0, 0.5);
        PCG32 rng(22, 0);
        for (int i = 0; i < 2000; ++i) {
            LightSample s = scene.sampleLight(above, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            assert(s.pdfSolidAngle == 0.0);
            assert(approx(s.radiance, Color(0, 0, 0)));
        }
    }

    // 광원과 같은 평면 (y = 2) 옆 → cosθ_p = 0 → 무효
    {
        const Point3 side(5.0, 2.0, 0.5);
        PCG32 rng(23, 0);
        for (int i = 0; i < 2000; ++i) {
            LightSample s = scene.sampleLight(side, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            assert(s.pdfSolidAngle == 0.0);
        }
    }

    // 입체각 적분 일치: E[1 / pdf] (광원 샘플) ≈ 광원이 차지하는 입체각 (정확한 공식)
    // 코사인 가중 적분 일치: E[cosθ_x / pdf] ≈ ∫ cosθ_x dω  (Day 15 NEE 의 형태)
    {
        struct Case { Point3 x; Vec3 n; };
        const Case cases[] = {
            { Point3(0.5, 0.5, 0.5),  Vec3(0, 1, 0) },                 // lightA 바로 아래, 위를 보는 바닥
            { Point3(-1.0, 1.0, 0.5), Vec3(0, 1, 0) },                 // 두 광원 사이 아래
            { Point3(2.5, 0.2, -1.0), normalize(Vec3(-1, 1, 0.5)) },   // 멀리서 비스듬히, 기울어진 면
        };
        constexpr int kLight = 400000;
        uint64_t seed = 100;
        for (const Case& c : cases) {
            for (bool cosineWeighted : { false, true }) {
                double exact = exactIntegralOverLights(scene, c.x, c.n, cosineWeighted);
                double byLight = integrateOverLightsBySampleLight(scene, c.x, c.n, cosineWeighted, kLight, seed++);
                double rel = std::fabs(byLight - exact) / exact;
                std::cout << "  solid angle" << (cosineWeighted ? " (cos)" : "      ")
                    << ": exact " << exact << ", sampleLight " << byLight
                    << ", rel diff " << rel << "\n";
                assert(exact > 0.0);
                assert(rel < 0.01);
            }
        }
    }

    std::cout << "[pass] sampleLight\n";
}


// ---------------------------------------------------------------------------
// occluded
// ---------------------------------------------------------------------------

// 빈 BVH / 삼각형 1개 / 선형 순회와 일치 (무작위 레이, 짧은 tMax) / tMax·tMin 경계
static void testBvhOccluded() {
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

// 그림자 레이 씬:
//   floor   : y = 0, 4×4
//   blocker : y = 1, x,z ∈ [0.4, 0.6] (작은 판)
//   light   : y = 2, x,z ∈ [0, 1], 아래 방향
static const char* kShadowTestObj =
"v -2 0 -2\nv 2 0 -2\nv 2 0 2\nv -2 0 2\n"
"v 0.4 1 0.4\nv 0.6 1 0.4\nv 0.6 1 0.6\nv 0.4 1 0.6\n"
"v 0 2 0\nv 1 2 0\nv 1 2 1\nv 0 2 1\n"
"usemtl floor\nf 1 4 3 2\n"
"usemtl blocker\nf 5 8 7 6\n"
"usemtl light\nf 9 10 11 12\n";

// 광원 점까지 그림자 레이: tMax = distance × (1 − ε) 로 광원 자체는 제외
static bool shadowBlocked(const Scene& scene, const Point3& x, const LightSample& s) {
    constexpr double kShadowEpsilon = 1e-4;
    return scene.occluded(Ray(x, s.wi), 1e-4, s.distance * (1.0 - kShadowEpsilon));
}

// 광원 자체 제외 / 자기 표면 제외 (tMin) / 막힌 비율 = 정확한 값 / 막는 물체가 없는 방향
static void testSceneOccluded() {
    ObjMesh mesh;
    assert(loadObjString(kShadowTestObj, mesh));
    Scene scene;
    assert(scene.build(std::move(mesh)));
    Material light;
    light.emission = Color(1, 1, 1);
    assert(scene.setMaterial("light", light));
    scene.buildLights();
    assert(scene.lightCount() == 2);

    // 광원 자체: tMax 를 거리보다 조금 길게 하면 광원에 맞음, 조금 짧게 하면 안 맞음
    {
        const Point3 x(-1.0, 0.0, 0.5);                              // blocker 와 상관없는 위치
        LightSample s = scene.sampleLight(x, 0.3, 0.5, 0.5);
        assert(s.pdfSolidAngle > 0.0);
        assert(!shadowBlocked(scene, x, s));
        assert(scene.occluded(Ray(x, s.wi), 1e-4, s.distance * (1.0 + 1e-4)));
    }

    // 자기 표면: 바닥 위 점에서 출발해도 tMin 덕분에 바닥 자체는 안 맞음
    {
        const Point3 x(-1.0, 0.0, -1.0);
        assert(!scene.occluded(Ray(x, Vec3(0, 1, 0)), 1e-4, 10.0));                 // 위로: 아무것도 없음
        assert(!scene.occluded(Ray(x, normalize(Vec3(1, 0.001, 0))), 1e-4, 1.0));   // 거의 바닥과 평행
    }

    // blocker 바로 아래 (0.5, 0, 0.5): 레이가 y = 1 을 지나는 점 = (x + p) / 2
    //   → p.x, p.z ∈ [0.3, 0.7] 일 때 막힘 → 광원 넓이 1 중 0.4 × 0.4 = 0.16 이 정확한 비율
    {
        const Point3 x(0.5, 0.0, 0.5);
        constexpr int kN = 200000;
        PCG32 rng(32, 0);
        int blocked = 0;
        for (int i = 0; i < kN; ++i) {
            LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            assert(s.pdfSolidAngle > 0.0);
            bool b = shadowBlocked(scene, x, s);

            // 테스트 쪽에서 직접 판정한 결과와 일치
            Point3 mid = (x + s.point) * 0.5;
            bool expected = mid.x > 0.4 && mid.x < 0.6 && mid.z > 0.4 && mid.z < 0.6;
            bool onEdge = std::fabs(mid.x - 0.4) < 1e-9 || std::fabs(mid.x - 0.6) < 1e-9 ||
                std::fabs(mid.z - 0.4) < 1e-9 || std::fabs(mid.z - 0.6) < 1e-9;
            if (!onEdge) assert(b == expected);
            if (b) ++blocked;
        }
        double fraction = static_cast<double>(blocked) / kN;
        std::cout << "  shadow fraction under blocker: " << fraction << " (exact 0.16)\n";
        assert(std::fabs(fraction - 0.16) < 0.005);                  // 표준오차 ≈ 0.0008
    }

    // blocker 와 먼 점: 어떤 광원 점으로 가도 안 막힘
    {
        const Point3 x(-1.5, 0.0, 1.5);
        PCG32 rng(33, 0);
        for (int i = 0; i < 5000; ++i) {
            LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            assert(s.pdfSolidAngle > 0.0);
            assert(!shadowBlocked(scene, x, s));
        }
    }

    std::cout << "[pass] Scene occluded\n";
}


// ---------------------------------------------------------------------------
// BSDF / Direct lighting
// ---------------------------------------------------------------------------

// 값 / 반쪽 검사 / 에너지 보존 (∫ f cosθ dω = albedo)
static void testEvalBSDF() {
    Material m;
    m.albedo = Color(0.2, 0.5, 0.9);
    const Vec3 n(0, 1, 0);
    const Vec3 up = normalize(Vec3(0.3, 1.0, -0.2));
    const Vec3 down = normalize(Vec3(0.1, -1.0, 0.4));

    // 같은 쪽이면 albedo / π (방향과 무관한 상수)
    assert(approx(evalBSDF(m, n, up, up), m.albedo / kPi));
    assert(approx(evalBSDF(m, n, up, normalize(Vec3(-0.8, 0.2, 0.5))), m.albedo / kPi));

    // wo 나 wi 가 반대쪽이면 0
    assert(isBlack(evalBSDF(m, n, up, down)));
    assert(isBlack(evalBSDF(m, n, down, up)));
    assert(isBlack(evalBSDF(m, n, down, down)));
    // 정확히 지평선 위 (cos = 0) 도 0
    assert(isBlack(evalBSDF(m, n, up, Vec3(1, 0, 0))));

    // 에너지 보존: 반구 균등 샘플링 (pdf = 1 / 2π) 으로 ∫ f cosθ dω 추정 ≈ albedo
    {
        constexpr int kN = 200000;
        PCG32 rng(41, 0);
        Color sum(0.0);
        for (int i = 0; i < kN; ++i) {
            double z = rng.nextDouble();                         // cosθ ∈ [0, 1) 균등 → 반구 균등
            double r = std::sqrt(std::max(0.0, 1.0 - z * z));
            double phi = 2.0 * kPi * rng.nextDouble();
            Vec3 wi(r * std::cos(phi), z, r * std::sin(phi));    // n = +y 쪽 반구
            sum += evalBSDF(m, n, up, wi) * (dot(n, wi) * 2.0 * kPi);
        }
        Color estimate = sum / kN;
        std::cout << "  Lambertian energy: (" << estimate.x << ", " << estimate.y << ", " << estimate.z
            << ") vs albedo (0.2, 0.5, 0.9)\n";
        assert(approx(estimate, m.albedo, 0.01));
    }

    std::cout << "[pass] evalBSDF\n";
}

// 꼭짓점 4개 (반시계) 사각형의 코사인 가중 입체각 = 삼각형 2개의 합
static double quadProjectedSolidAngle(const Point3& a, const Point3& b, const Point3& c, const Point3& d,
    const Point3& x, const Vec3& n) {
    return triangleProjectedSolidAngle(Triangle(a, b, c), x, n) + triangleProjectedSolidAngle(Triangle(a, c, d), x, n);
}

// NEE 평균을 정답과 비교 (채널별 상대 오차)
static void checkDirectMean(const Scene& scene, const Point3& x, const Vec3& n, const Vec3& wo,
    const Material& m, const Color& expected, uint64_t seed, const char* label) {
    constexpr int kN = 400000;
    PCG32 rng(seed, 0);
    Color sum(0.0);
    for (int i = 0; i < kN; ++i) sum += estimateDirectLight(scene, x, n, wo, m, rng, false);
    Color mean = sum / kN;
    std::cout << "  " << label << ": NEE (" << mean.x << ", " << mean.y << ", " << mean.z
        << "), exact (" << expected.x << ", " << expected.y << ", " << expected.z << ")\n";
    for (int c = 0; c < 3; ++c) {
        assert(expected[c] > 0.0);
        assert(std::fabs(mean[c] - expected[c]) / expected[c] < 0.01);
    }
}

// 가려짐 없는 두 광원 / blocker 가 일부를 가림 / 표면 뒤쪽 wo / 광원이 표면 아래쪽 반구
static void testEstimateDirectLight() {
    // Day 13 씬: lightA (x,z ∈ [0,1], y = 2, L_e = (1,2,3)), lightB (x ∈ [-3,-1], z ∈ [0,1], y = 2, L_e = (4,5,6))
    Scene scene = makeLightTestScene();
    Material lightA, lightB, floor;
    lightA.emission = Color(1, 2, 3);
    lightB.emission = Color(4, 5, 6);
    floor.albedo = Color(0.5, 0.6, 0.7);
    assert(scene.setMaterial("lightA", lightA));
    assert(scene.setMaterial("lightB", lightB));
    assert(scene.setMaterial("floor", floor));
    scene.buildLights();

    const Vec3 n(0, 1, 0);
    const Vec3 wo = normalize(Vec3(0.2, 1.0, 0.3));          // 카메라 방향 (Lambertian 이라 결과와 무관)

    // 가려짐 없음: 바닥 위 두 점
    {
        const Point3 points[] = { Point3(0.5, 0.0, 0.5), Point3(-1.2, 0.0, 1.5) };
        uint64_t seed = 42;
        for (const Point3& x : points) {
            double psaA = quadProjectedSolidAngle(Point3(0, 2, 0), Point3(1, 2, 0), Point3(1, 2, 1), Point3(0, 2, 1), x, n);
            double psaB = quadProjectedSolidAngle(Point3(-3, 2, 0), Point3(-1, 2, 0), Point3(-1, 2, 1), Point3(-3, 2, 1), x, n);
            Color expected = (floor.albedo / kPi) * (lightA.emission * psaA + lightB.emission * psaB);
            checkDirectMean(scene, x, n, wo, floor, expected, seed++, "unoccluded");
        }
    }

    // 표면 뒤쪽에서 보는 경우 (wo 가 n 반대쪽) → 항상 0
    {
        PCG32 rng(50, 0);
        for (int i = 0; i < 1000; ++i) {
            assert(isBlack(estimateDirectLight(scene, Point3(0.5, 0, 0.5), n, -wo, floor, rng, false)));
        }
    }

    // 광원이 표면 아래쪽 반구에 있는 경우 (n = -y) → 항상 0
    {
        PCG32 rng(51, 0);
        for (int i = 0; i < 1000; ++i) {
            assert(isBlack(estimateDirectLight(scene, Point3(0.5, 0, 0.5), Vec3(0, -1, 0), Vec3(0, -1, 0), floor, rng, false)));
        }
    }

    // blocker 가 일부를 가림 (Day 14 그림자 씬): x = (0.5, 0, 0.5) 에서 광원의 [0.3, 0.7]² 부분이 가려짐
    //   정답 = (albedo / π) · L_e · (전체 광원 − 가려진 부분) 의 코사인 가중 입체각
    {
        ObjMesh mesh;
        assert(loadObjString(kShadowTestObj, mesh));
        Scene shadowScene;
        assert(shadowScene.build(std::move(mesh)));
        Material light, white;
        light.emission = Color(2, 3, 4);
        white.albedo = Color(0.8, 0.7, 0.6);
        assert(shadowScene.setMaterial("light", light));
        assert(shadowScene.setMaterial("floor", white));
        shadowScene.buildLights();

        const Point3 x(0.5, 0, 0.5);
        double full = quadProjectedSolidAngle(Point3(0, 2, 0), Point3(1, 2, 0), Point3(1, 2, 1), Point3(0, 2, 1), x, n);
        double blocked = quadProjectedSolidAngle(Point3(0.3, 2, 0.3), Point3(0.7, 2, 0.3), Point3(0.7, 2, 0.7), Point3(0.3, 2, 0.7), x, n);
        Color expected = (white.albedo / kPi) * light.emission * (full - blocked);
        checkDirectMean(shadowScene, x, n, wo, white, expected, 60, "partially occluded");
    }

    std::cout << "[pass] estimateDirectLight\n";
}

// radiance(Direct): 광원 앞면을 보면 L_e 그대로, 뒷면이면 0, 빗나가면 0, 바닥은 NEE 와 같은 평균
static void testRadianceDirect() {
    IntegratorSettings direct;
    direct.mode = RenderMode::Direct;

    Scene scene = makeLightTestScene();
    Material lightA, lightB, floor;
    lightA.emission = Color(1, 2, 3);
    lightB.emission = Color(4, 5, 6);
    floor.albedo = Color(0.5, 0.6, 0.7);
    assert(scene.setMaterial("lightA", lightA));
    assert(scene.setMaterial("lightB", lightB));
    assert(scene.setMaterial("floor", floor));
    scene.buildLights();

    PCG32 rng(70, 0);

    // 아래에서 lightA 를 올려다봄 (앞면): 광원 위의 NEE 는 같은 평면이라 0 → 정확히 L_e
    for (int i = 0; i < 100; ++i) {
        Color L = radiance(scene, Ray(Point3(0.5, 1.0, 0.5), Vec3(0, 1, 0)), rng, direct);
        assert(approx(L, lightA.emission));
    }

    // 위에서 lightA 를 내려다봄 (뒷면): 방출 없음, NEE 도 0
    for (int i = 0; i < 100; ++i) {
        Color L = radiance(scene, Ray(Point3(0.5, 3.0, 0.5), Vec3(0, -1, 0)), rng, direct);
        assert(isBlack(L));
    }

    // 아무것도 없는 방향 → 0
    assert(isBlack(radiance(scene, Ray(Point3(0, 1, 0), Vec3(1, 0, 0)), rng, direct)));

    // 바닥을 비스듬히 봄: 평균이 정확한 직접 조명과 같음 (방출 없음)
    {
        const Point3 x(0.5, 0.0, 0.5);
        const Point3 eye(0.5 + 0.5, 0.8, 0.5 + 0.3);              // 광원 아래, 바닥 위
        Ray ray(eye, normalize(x - eye));
        constexpr int kN = 400000;
        Color sum(0.0);
        for (int i = 0; i < kN; ++i) sum += radiance(scene, ray, rng, direct);
        Color mean = sum / kN;

        const Vec3 n(0, 1, 0);
        double psaA = quadProjectedSolidAngle(Point3(0, 2, 0), Point3(1, 2, 0), Point3(1, 2, 1), Point3(0, 2, 1), x, n);
        double psaB = quadProjectedSolidAngle(Point3(-3, 2, 0), Point3(-1, 2, 0), Point3(-1, 2, 1), Point3(-3, 2, 1), x, n);
        Color expected = (floor.albedo / kPi) * (lightA.emission * psaA + lightB.emission * psaB);
        std::cout << "  radiance(Direct) on floor: (" << mean.x << ", " << mean.y << ", " << mean.z
            << "), exact (" << expected.x << ", " << expected.y << ", " << expected.z << ")\n";
        for (int c = 0; c < 3; ++c) assert(std::fabs(mean[c] - expected[c]) / expected[c] < 0.01);
    }

    // 감기는 방향이 반대인 바닥 (기하 법선이 -y, 카메라와 광원은 +y 쪽):
    // face-forward 로 법선을 뒤집어야 정상 바닥과 같은 결과
    {
        std::string flipped = kLightTestObj;
        const std::string from = "f 1 4 3 2";
        flipped.replace(flipped.find(from), from.size(), "f 1 2 3 4");
        ObjMesh mesh;
        assert(loadObjString(flipped, mesh));
        Scene flippedScene;
        assert(flippedScene.build(std::move(mesh)));
        assert(flippedScene.setMaterial("lightA", lightA));
        assert(flippedScene.setMaterial("lightB", lightB));
        assert(flippedScene.setMaterial("floor", floor));
        flippedScene.buildLights();

        const Point3 x(0.5, 0.0, 0.5);
        const Point3 eye(1.0, 0.8, 0.8);
        Ray ray(eye, normalize(x - eye));
        HitRecord rec;
        assert(flippedScene.intersect(ray, 1e-4, kInf, rec));
        assert(rec.normal.y < 0);                                  // 기하 법선이 아래를 향하는지 (전제 확인)

        constexpr int kN = 200000;
        Color sum(0.0);
        for (int i = 0; i < kN; ++i) sum += radiance(flippedScene, ray, rng, direct);
        Color mean = sum / kN;

        const Vec3 n(0, 1, 0);
        double psaA = quadProjectedSolidAngle(Point3(0, 2, 0), Point3(1, 2, 0), Point3(1, 2, 1), Point3(0, 2, 1), x, n);
        double psaB = quadProjectedSolidAngle(Point3(-3, 2, 0), Point3(-1, 2, 0), Point3(-1, 2, 1), Point3(-3, 2, 1), x, n);
        Color expected = (floor.albedo / kPi) * (lightA.emission * psaA + lightB.emission * psaB);
        for (int c = 0; c < 3; ++c) assert(std::fabs(mean[c] - expected[c]) / expected[c] < 0.015);
    }

    std::cout << "[pass] radiance (Direct)\n";
}


// ---------------------------------------------------------------------------
// Frame / cosine hemisphere / BSDF sampling
// ---------------------------------------------------------------------------

// 테스트용 무작위 단위 벡터 (구 균등)
static Vec3 randomUnitVector(PCG32& rng) {
    const double z = 1.0 - 2.0 * rng.nextDouble();
    const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
    const double phi = 2.0 * kPi * rng.nextDouble();
    return Vec3(r * std::cos(phi), r * std::sin(phi), z);
}

// 축 방향 / 거의 -z / 무작위 법선: 단위 길이, 서로 직교, 오른손 좌표계 (t × b = n), 왕복 변환
static void testFrame() {
    std::vector<Vec3> normals = {
        Vec3(0, 0, 1), Vec3(0, 0, -1), Vec3(1, 0, 0), Vec3(-1, 0, 0), Vec3(0, 1, 0), Vec3(0, -1, 0),
        normalize(Vec3(1e-9, 1e-9, -1.0)),                      // -z 바로 근처 (특이점 근처)
        normalize(Vec3(1e-9, -2e-9, 1.0)),
    };
    PCG32 rng(81, 0);
    for (int i = 0; i < 2000; ++i) normals.push_back(randomUnitVector(rng));

    for (const Vec3& n : normals) {
        Frame f = Frame::fromNormal(n);
        assert(approx(f.n, n));
        assert(approx(length(f.t), 1.0, 1e-12) && approx(length(f.b), 1.0, 1e-12));
        assert(std::fabs(dot(f.t, f.b)) < 1e-12);
        assert(std::fabs(dot(f.t, f.n)) < 1e-12);
        assert(std::fabs(dot(f.b, f.n)) < 1e-12);
        assert(approx(cross(f.t, f.b), f.n, 1e-12));              // 오른손 좌표계

        // 지역 z 축 = n, 왕복 변환 = 원래 벡터
        assert(approx(f.toWorld(Vec3(0, 0, 1)), n, 1e-12));
        Vec3 v(0.3, -0.7, 0.2);
        assert(approx(f.toLocal(f.toWorld(v)), v, 1e-12));
        assert(approx(f.toWorld(f.toLocal(v)), v, 1e-12));
        assert(approx(f.toLocal(n), Vec3(0, 0, 1), 1e-12));
    }

    std::cout << "[pass] Frame\n";
}

// 끝값 / 단위 길이·위쪽 반구 / cos²θ 균등 (카이제곱) / φ 균등 / E[cosθ] = 2/3 / pdf 적분 = 1
static void testSampleCosineHemisphere() {
    // 끝값: u1 = 0 → 정확히 법선 방향
    assert(approx(sampleCosineHemisphere(0.0, 0.0), Vec3(0, 0, 1)));
    assert(approx(sampleCosineHemisphere(0.0, 0.7), Vec3(0, 0, 1)));

    // pdf 값
    assert(approx(pdfCosineHemisphere(1.0), 1.0 / kPi));
    assert(approx(pdfCosineHemisphere(0.5), 0.5 / kPi));
    assert(pdfCosineHemisphere(0.0) == 0.0);
    assert(pdfCosineHemisphere(-0.3) == 0.0);

    constexpr int kN = 200000;
    constexpr int kBins = 20;
    PCG32 rng(82, 0);
    std::vector<int> cos2Counts(kBins, 0), phiCounts(kBins, 0);
    double sumCos = 0.0, sumX = 0.0, sumY = 0.0;
    for (int i = 0; i < kN; ++i) {
        Vec3 w = sampleCosineHemisphere(rng.nextDouble(), rng.nextDouble());
        assert(approx(length(w), 1.0, 1e-12));
        assert(w.z >= 0.0);
        sumCos += w.z;
        sumX += w.x;
        sumY += w.y;

        // cos²θ = 1 − u1 → [0, 1) 균등이어야 함
        int c = std::min(kBins - 1, static_cast<int>(w.z * w.z * kBins));
        ++cos2Counts[c];
        // φ → [0, 2π) 균등이어야 함
        double phi = std::atan2(w.y, w.x);
        if (phi < 0) phi += 2.0 * kPi;
        int p = std::min(kBins - 1, static_cast<int>(phi / (2.0 * kPi) * kBins));
        ++phiCounts[p];
    }

    auto chi2 = [&](const std::vector<int>& counts) {
        double expected = static_cast<double>(kN) / kBins, sum = 0.0;
        for (int c : counts) sum += (c - expected) * (c - expected) / expected;
        return sum;
        };
    double chiCos = chi2(cos2Counts), chiPhi = chi2(phiCounts);
    std::cout << "  cosine hemisphere chi-square (20 bins, dof 19): cos^2 " << chiCos << ", phi " << chiPhi << "\n";
    assert(chiCos < 45.0);                                       // dof 19 → 0.1% 기준 ≈ 43.8
    assert(chiPhi < 45.0);

    // E[cosθ] = ∫ cosθ · (cosθ / π) dω = 2/3, E[x] = E[y] = 0
    assert(std::fabs(sumCos / kN - 2.0 / 3.0) < 0.003);
    assert(std::fabs(sumX / kN) < 0.005 && std::fabs(sumY / kN) < 0.005);

    // pdf 적분 = 1: 구 균등 방향으로 ∫ pdf dω 추정 (아래쪽 반구는 pdf 0)
    {
        double sum = 0.0;
        for (int i = 0; i < kN; ++i) {
            Vec3 w = randomUnitVector(rng);
            sum += pdfCosineHemisphere(w.z) * 4.0 * kPi;
        }
        assert(std::fabs(sum / kN - 1.0) < 0.01);
    }

    std::cout << "[pass] Cosine hemisphere sampling\n";
}

// 무효 (wo 가 뒤쪽) / 샘플마다: 단위·n 쪽 반구, pdf = cos/π = pdfBSDF, f = albedo/π, 가중치 = albedo /
// 월드 방향 평균 = (2/3)·n (Frame 변환 방향 확인) / pdfBSDF 의 반쪽 검사
static void testSampleBSDF() {
    Material m;
    m.albedo = Color(0.3, 0.6, 0.9);
    PCG32 rng(83, 0);

    for (int trial = 0; trial < 20; ++trial) {
        const Vec3 n = randomUnitVector(rng);
        // n 쪽 반구의 무작위 wo
        Vec3 wo = randomUnitVector(rng);
        if (dot(wo, n) < 0) wo = -wo;
        if (dot(wo, n) < 1e-3) continue;

        // wo 가 뒤쪽이면 무효
        {
            BSDFSample bad = sampleBSDF(m, n, -wo, true, rng.nextDouble(), rng.nextDouble());
            assert(bad.pdfSolidAngle == 0.0);
            assert(pdfBSDF(m, n, -wo, n) == 0.0);
        }

        constexpr int kN = 20000;
        Vec3 meanDir(0.0);
        int valid = 0;
        for (int i = 0; i < kN; ++i) {
            BSDFSample s = sampleBSDF(m, n, wo, true, rng.nextDouble(), rng.nextDouble());
            if (s.pdfSolidAngle <= 0.0) continue;                // 정확히 지평선인 경우만 (사실상 없음)
            ++valid;

            const double cosTheta = dot(n, s.wi);
            assert(approx(length(s.wi), 1.0, 1e-12));
            assert(cosTheta > 0.0);
            assert(approx(s.pdfSolidAngle, cosTheta / kPi, 1e-12));
            assert(approx(pdfBSDF(m, n, wo, s.wi), s.pdfSolidAngle, 1e-12));
            assert(approx(s.f, m.albedo / kPi, 1e-12));

            // 경로 가중치 f · cosθ / pdf = albedo (Lambertian + 코사인 가중 샘플링)
            Color weight = s.f * (cosTheta / s.pdfSolidAngle);
            assert(approx(weight, m.albedo, 1e-9));

            meanDir += s.wi;
        }
        assert(valid > kN * 0.99);
        meanDir /= valid;
        // 지역 좌표 평균 (0, 0, 2/3) → 월드에서 (2/3)·n
        assert(approx(meanDir, n * (2.0 / 3.0), 0.02));

        // pdfBSDF: 아래쪽 wi → 0
        assert(pdfBSDF(m, n, wo, -n) == 0.0);
        assert(approx(pdfBSDF(m, n, wo, n), 1.0 / kPi, 1e-12));
    }

    std::cout << "[pass] BSDF sampling\n";
}

// ---------------------------------------------------------------------------
// Path tracing (BSDF sampling only)
// ---------------------------------------------------------------------------

// 안쪽을 향하는 법선을 가진 정육면체 [-1, 1]³ (모든 면이 재질 "wall")
static const char* kFurnaceObj =
"v -1 -1 -1\nv  1 -1 -1\nv  1  1 -1\nv -1  1 -1\n"
"v -1 -1  1\nv  1 -1  1\nv  1  1  1\nv -1  1  1\n"
"usemtl wall\n"
"f 8 7 6 5\n"      // z = +1 면, 법선 -z (안쪽)
"f 3 4 1 2\n"      // z = -1 면, 법선 +z
"f 7 3 2 6\n"      // x = +1 면, 법선 -x
"f 4 8 5 1\n"      // x = -1 면, 법선 +x
"f 4 3 7 8\n"      // y = +1 면, 법선 -y
"f 5 6 2 1\n";     // y = -1 면, 법선 +y

static Scene makeFurnaceScene(const Color& albedo, const Color& emission) {
    ObjMesh mesh;
    assert(loadObjString(kFurnaceObj, mesh));
    Scene scene;
    assert(scene.build(std::move(mesh)));
    Material wall;
    wall.albedo = albedo;
    wall.emission = emission;
    assert(scene.setMaterial("wall", wall));
    scene.buildLights();
    return scene;
}

static Color meanRadiance(const Scene& scene, const Ray& ray, const IntegratorSettings& integrator,
    int count, uint64_t seed) {
    PCG32 rng(seed, 0);
    Color sum(0.0);
    for (int i = 0; i < count; ++i) sum += radiance(scene, ray, rng, integrator);
    return sum / count;
}

// 퍼니스 (정확한 값) / maxDepth 0 / 광원 뒷면 / 직접 조명 정답과 비교 / Direct 모드와 비교
static void testPathBSDF() {
    IntegratorSettings path;
    path.mode = RenderMode::PathBSDF;

    // 퍼니스: 안쪽 어디서 어느 방향을 봐도 L = L_e · Σ_{k=0..D} a^k  (샘플마다 정확히)
    {
        const Color albedo(0.5, 0.7, 0.9);
        const Color emission(1.0, 2.0, 0.5);
        Scene furnace = makeFurnaceScene(albedo, emission);

        // 주의: 모서리 바로 옆(< kTMin)에서 튕기면 옆 면 교차가 kTMin 에 걸려 무시되고 레이가 상자 밖으로
        // 새어 나감 → 에너지 손실 (자기 교차 epsilon 의 부작용, shadow acne offset TODO 와 같은 문제).
        // 그래서 "모든 레이가 정확" 대신: 에너지는 절대 늘지 않고, 거의 모든 레이(99% 이상)는 정확.
        PCG32 rng(91, 0);
        int total = 0, exact = 0;
        for (int depth = 0; depth <= 6; ++depth) {
            path.maxDepth = depth;
            Color expected(0.0), ak(1.0);
            for (int k = 0; k <= depth; ++k) {
                expected += emission * ak;
                ak = ak * albedo;
            }
            for (int i = 0; i < 200; ++i) {
                Point3 origin(rng.nextDouble() * 1.6 - 0.8, rng.nextDouble() * 1.6 - 0.8, rng.nextDouble() * 1.6 - 0.8);
                Vec3 d(rng.nextDouble() * 2 - 1, rng.nextDouble() * 2 - 1, rng.nextDouble() * 2 - 1);
                if (lengthSquared(d) < 1e-6) continue;
                Color L = radiance(furnace, Ray(origin, normalize(d)), rng, path);
                for (int c = 0; c < 3; ++c) assert(L[c] <= expected[c] + 1e-9);   // 에너지 생성 금지
                ++total;
                if (approx(L, expected, 1e-9)) ++exact;
            }
        }
        std::cout << "  furnace: exact " << exact << " / " << total << " rays (maxDepth 0..6)\n";
        assert(exact >= total * 0.99);
    }

    Scene scene = makeLightTestScene();
    Material lightA, lightB, floor;
    lightA.emission = Color(1, 2, 3);
    lightB.emission = Color(4, 5, 6);
    floor.albedo = Color(0.5, 0.6, 0.7);
    assert(scene.setMaterial("lightA", lightA));
    assert(scene.setMaterial("lightB", lightB));
    assert(scene.setMaterial("floor", floor));
    scene.buildLights();

    // maxDepth 0: 광원 앞면을 보면 L_e, 바닥을 보면 0, 광원 뒷면은 0
    {
        path.maxDepth = 0;
        PCG32 rng(92, 0);
        assert(approx(radiance(scene, Ray(Point3(0.5, 1.0, 0.5), Vec3(0, 1, 0)), rng, path), lightA.emission));
        assert(isBlack(radiance(scene, Ray(Point3(0.5, 1.0, 0.5), Vec3(0, -1, 0)), rng, path)));
        assert(isBlack(radiance(scene, Ray(Point3(0.5, 3.0, 0.5), Vec3(0, -1, 0)), rng, path)));
    }

    // maxDepth 1 (바닥을 봄): 평균 = 정확한 직접 조명 = (albedo/π) · Σ L_e · 코사인 가중 입체각
    // 그리고 같은 레이의 Direct (NEE) 평균과도 같아야 함 — 같은 적분의 다른 추정
    {
        const Point3 x(0.5, 0.0, 0.5);
        const Point3 eye(1.0, 0.8, 0.8);
        const Ray ray(eye, normalize(x - eye));
        const Vec3 n(0, 1, 0);
        double psaA = quadProjectedSolidAngle(Point3(0, 2, 0), Point3(1, 2, 0), Point3(1, 2, 1), Point3(0, 2, 1), x, n);
        double psaB = quadProjectedSolidAngle(Point3(-3, 2, 0), Point3(-1, 2, 0), Point3(-1, 2, 1), Point3(-3, 2, 1), x, n);
        Color exact = (floor.albedo / kPi) * (lightA.emission * psaA + lightB.emission * psaB);

        path.maxDepth = 1;
        Color byPath = meanRadiance(scene, ray, path, 1000000, 93);

        IntegratorSettings direct;
        direct.mode = RenderMode::Direct;
        Color byDirect = meanRadiance(scene, ray, direct, 200000, 94);

        std::cout << "  maxDepth 1: path (" << byPath.x << ", " << byPath.y << ", " << byPath.z
            << "), direct (" << byDirect.x << ", " << byDirect.y << ", " << byDirect.z
            << "), exact (" << exact.x << ", " << exact.y << ", " << exact.z << ")\n";
        for (int c = 0; c < 3; ++c) {
            assert(std::fabs(byPath[c] - exact[c]) / exact[c] < 0.02);    // BSDF 샘플링은 노이즈가 커서 2%
            assert(std::fabs(byDirect[c] - exact[c]) / exact[c] < 0.01);
        }

        // maxDepth 를 늘리면 간접 조명이 더해짐 (광원 표면 albedo 0.8 이 바닥의 빛을 다시 반사)
        // → 평균이 줄어들면 안 됨
        path.maxDepth = 3;
        Color deeper = meanRadiance(scene, ray, path, 300000, 95);
        for (int c = 0; c < 3; ++c) assert(deeper[c] >= byPath[c] * 0.98);
    }

    std::cout << "[pass] Path tracing (BSDF sampling)\n";
}


// ---------------------------------------------------------------------------
// pdfLight
// ---------------------------------------------------------------------------

static Scene makeLitLightTestScene() {
    Scene scene = makeLightTestScene();
    Material lightA, lightB;
    lightA.emission = Color(1, 2, 3);
    lightB.emission = Color(4, 5, 6);
    assert(scene.setMaterial("lightA", lightA));
    assert(scene.setMaterial("lightB", lightB));
    scene.buildLights();
    return scene;
}

// 광원 없음 / 뒷면·같은 평면·같은 점 / sampleLight 와 일치 / intersect 결과로 호출 / ∫ pdf dω = 1
static void testPdfLight() {
    // 광원 없는 씬 → 0
    {
        Scene dark = makeLightTestScene();
        dark.buildLights();
        assert(dark.lightCount() == 0);
        assert(dark.pdfLight(Point3(0.5, 0, 0.5), Point3(0.5, 2, 0.5), Vec3(0, -1, 0)) == 0.0);
    }

    Scene scene = makeLitLightTestScene();
    assert(scene.lightCount() > 0);
    assert(approx(scene.lightArea(), 3.0, 1e-12));                  // lightA 1×1 + lightB 2×1
    const Vec3 down(0, -1, 0);                                       // 두 광원 모두 아래(-y)를 향함

    // 무효인 경우 → 0
    {
        const Point3 y(0.5, 2.0, 0.5);
        assert(scene.pdfLight(Point3(0.5, 3.0, 0.5), y, down) == 0.0);   // 광원 뒷면 (위쪽)
        assert(scene.pdfLight(Point3(5.0, 2.0, 0.5), y, down) == 0.0);   // 같은 평면 (cos = 0)
        assert(scene.pdfLight(y, y, down) == 0.0);                       // 같은 점 (NaN 이면 안 됨)
    }

    // 값: 바로 아래 거리 2 → d² / (cos · A) = 4 / (1 · 3)
    assert(approx(scene.pdfLight(Point3(0.5, 0.0, 0.5), Point3(0.5, 2.0, 0.5), down), 4.0 / 3.0, 1e-12));

    // sampleLight 와 일치 + 공식을 직접 다시 계산한 값 + intersect 로 얻은 점·법선으로 호출
    {
        PCG32 rng(101, 0);
        int checked = 0, hitChecked = 0;
        for (int i = 0; i < 20000; ++i) {
            const Point3 x(rng.nextDouble() * 6 - 4, rng.nextDouble() * 1.9, rng.nextDouble() * 3 - 1);
            LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            if (s.pdfSolidAngle <= 0.0) continue;
            ++checked;

            assert(scene.pdfLight(x, s.point, s.normal) == s.pdfSolidAngle);

            const Vec3 d = s.point - x;
            const double cosY = dot(s.normal, -normalize(d));
            assert(approx(s.pdfSolidAngle, lengthSquared(d) / (cosY * 3.0), 1e-9 * s.pdfSolidAngle));

            // BSDF 레이가 이 방향으로 나가서 광원에 맞은 경우 (Day 17 MIS 에서 호출하는 방식)
            HitRecord rec;
            if (!scene.intersect(Ray(x, s.wi), 1e-4, std::numeric_limits<double>::infinity(), rec)) continue;
            if (std::fabs(rec.t - s.distance) > 1e-6) continue;          // 다른 광원·바닥에 먼저 맞음
            ++hitChecked;
            assert(approx(rec.normal, s.normal, 1e-9));                   // 기하 법선 = 감기 방향 법선
            assert(dot(rec.normal, -s.wi) > 0.0);                         // 앞면
            const double pdfHit = scene.pdfLight(x, rec.hitPoint, rec.normal);
            assert(std::fabs(pdfHit - s.pdfSolidAngle) <= 1e-6 * s.pdfSolidAngle);
        }
        assert(checked > 1000 && hitChecked > 1000);
    }

    // ∫ pdfLight dω = 1: 두 광원이 전부 보이는 점에서 구 균등 방향 ω 로 E[pdfLight · 4π] 추정
    // 광원 앞면에 맞으면 pdfLight, 그 외(바닥·빗나감·뒷면)는 0
    {
        const Point3 x(-0.5, 0.5, 0.5);
        constexpr int kN = 2000000;
        PCG32 rng(102, 0);
        double sum = 0.0;
        for (int i = 0; i < kN; ++i) {
            const Vec3 w = randomUnitVector(rng);
            HitRecord rec;
            if (!scene.intersect(Ray(x, w), 1e-4, std::numeric_limits<double>::infinity(), rec)) continue;
            if (isBlack(scene.material(scene.materialID(rec)).emission)) continue;
            sum += scene.pdfLight(x, rec.hitPoint, rec.normal) * 4.0 * kPi;
        }
        const double integral = sum / kN;
        std::cout << "  integral of pdfLight over sphere: " << integral << " (expected 1)\n";
        assert(std::fabs(integral - 1.0) < 0.02);
    }

    std::cout << "[pass] pdfLight\n";
}


// ---------------------------------------------------------------------------
// power heuristic
// ---------------------------------------------------------------------------

// 값 / 끝값 / 둘 다 0 / 합 = 1 / 단조성
static void testPowerHeuristic() {
    assert(approx(powerHeuristic(1.0, 1.0), 0.5));
    assert(approx(powerHeuristic(3.0, 1.0), 0.9));                   // 9 / (9 + 1)
    assert(approx(powerHeuristic(1.0, 3.0), 0.1));
    assert(powerHeuristic(2.0, 0.0) == 1.0);                         // 다른 기법이 못 뽑는 방향 → 전부
    assert(powerHeuristic(0.0, 2.0) == 0.0);
    assert(powerHeuristic(0.0, 0.0) == 0.0);                         // 0/0 → NaN 이면 안 됨

    // 큰 값에서도 NaN·Inf 없이 (pdfLight 는 광원 바로 옆에서 d² / cos 로 매우 커질 수 있음)
    {
        const double w = powerHeuristic(1e150, 1e150);
        assert(std::isfinite(w) && approx(w, 0.5, 1e-12));
    }

    // 합 = 1, 0 ≤ w ≤ 1, pdfA 가 커지면 w 도 커짐
    PCG32 rng(103, 0);
    for (int i = 0; i < 10000; ++i) {
        const double a = rng.nextDouble() * 100.0 + 1e-6;
        const double b = rng.nextDouble() * 100.0 + 1e-6;
        const double wa = powerHeuristic(a, b), wb = powerHeuristic(b, a);
        assert(wa >= 0.0 && wa <= 1.0);
        assert(approx(wa + wb, 1.0, 1e-12));
        assert(powerHeuristic(a * 2.0, b) >= wa);
    }

    std::cout << "[pass] power heuristic\n";
}


// ---------------------------------------------------------------------------
// Path tracing (NEE + BSDF MIS)
// ---------------------------------------------------------------------------

struct RadianceStats {
    Color mean;
    double variance;          // 세 채널 합의 표본 분산 (노이즈 크기 비교용)
};

static RadianceStats radianceStats(const Scene& scene, const Ray& ray, const IntegratorSettings& integrator,
    int count, uint64_t seed) {
    PCG32 rng(seed, 0);
    Color sum(0.0);
    double sumY = 0.0, sumY2 = 0.0;
    for (int i = 0; i < count; ++i) {
        Color L = radiance(scene, ray, rng, integrator);
        sum += L;
        double y = L.x + L.y + L.z;
        sumY += y;
        sumY2 += y * y;
    }
    RadianceStats st;
    st.mean = sum / count;
    double meanY = sumY / count;
    st.variance = sumY2 / count - meanY * meanY;
    return st;
}

static void assertRelClose(const Color& a, const Color& b, double tol) {
    for (int c = 0; c < 3; ++c) assert(std::fabs(a[c] - b[c]) <= tol * std::fabs(b[c]));
}

// maxDepth 0 / NEE(MIS) 단독 / 직접 조명 정답·분산 / 퍼니스 평균 / 깊은 경로 = PathBSDF
static void testPathMIS() {
    IntegratorSettings path, pathBSDF;
    path.mode = RenderMode::Path;
    pathBSDF.mode = RenderMode::PathBSDF;

    Scene scene = makeLightTestScene();
    Material lightA, lightB, floor;
    lightA.emission = Color(1, 2, 3);
    lightB.emission = Color(4, 5, 6);
    floor.albedo = Color(0.5, 0.6, 0.7);
    assert(scene.setMaterial("lightA", lightA));
    assert(scene.setMaterial("lightB", lightB));
    assert(scene.setMaterial("floor", floor));
    scene.buildLights();

    // maxDepth 0: 광원 앞면 = L_e (가중치 1 — prevPDFBSDF 초기값이 0 이면 여기서 0 이 나옴), 바닥·뒷면 = 0
    {
        path.maxDepth = 0;
        PCG32 rng(111, 0);
        for (int i = 0; i < 100; ++i) {
            assert(approx(radiance(scene, Ray(Point3(0.5, 1.0, 0.5), Vec3(0, 1, 0)), rng, path), lightA.emission));
            assert(isBlack(radiance(scene, Ray(Point3(0.5, 1.0, 0.5), Vec3(0, -1, 0)), rng, path)));
            assert(isBlack(radiance(scene, Ray(Point3(0.5, 3.0, 0.5), Vec3(0, -1, 0)), rng, path)));
        }
    }

    const Point3 x(0.5, 0.0, 0.5);
    const Point3 eye(1.0, 0.8, 0.8);
    const Ray ray(eye, normalize(x - eye));
    const Vec3 n(0, 1, 0);
    const Vec3 wo = normalize(eye - x);
    double psaA = quadProjectedSolidAngle(Point3(0, 2, 0), Point3(1, 2, 0), Point3(1, 2, 1), Point3(0, 2, 1), x, n);
    double psaB = quadProjectedSolidAngle(Point3(-3, 2, 0), Point3(-1, 2, 0), Point3(-1, 2, 1), Point3(-3, 2, 1), x, n);
    const Color exact = (floor.albedo / kPi) * (lightA.emission * psaA + lightB.emission * psaB);

    // NEE(MIS) 단독: 가중치 < 1 이라 직접 조명보다 작음 (나머지는 BSDF 로 맞은 발광이 채움)
    {
        constexpr int kN = 200000;
        PCG32 rng(112, 0);
        Color sumMIS(0.0);
        for (int i = 0; i < kN; ++i) sumMIS += estimateDirectLight(scene, x, n, wo, floor, rng, true);
        Color neeMIS = sumMIS / kN;
        for (int c = 0; c < 3; ++c) {
            assert(neeMIS[c] > 0.5 * exact[c]);                        // 작은 광원 + 확산면 → NEE 가 대부분
            assert(neeMIS[c] < 0.995 * exact[c]);                      // 그래도 전부는 아님
        }
        std::cout << "  NEE (MIS weight) alone: " << neeMIS.x / exact.x * 100.0 << "% of direct (red)\n";
    }

    // maxDepth 1: 평균 = 정확한 직접 조명, 분산은 PathBSDF 보다 훨씬 작음
    {
        path.maxDepth = 1;
        pathBSDF.maxDepth = 1;
        RadianceStats mis = radianceStats(scene, ray, path, 200000, 113);
        RadianceStats bsdf = radianceStats(scene, ray, pathBSDF, 200000, 114);
        std::cout << "  maxDepth 1: MIS (" << mis.mean.x << ", " << mis.mean.y << ", " << mis.mean.z
            << "), exact (" << exact.x << ", " << exact.y << ", " << exact.z << ")\n";
        std::cout << "  variance: PathBSDF " << bsdf.variance << ", MIS " << mis.variance
            << " (" << bsdf.variance / mis.variance << "x lower)\n";
        assertRelClose(mis.mean, exact, 0.01);
        assert(mis.variance * 5.0 < bsdf.variance);
    }

    // 퍼니스: 평균 = L_e · Σ_{k=0..D} a^k (NEE 가 섞여서 레이마다 정확하지는 않음)
    {
        const Color albedo(0.5, 0.7, 0.9);
        const Color emission(1.0, 2.0, 0.5);
        Scene furnace = makeFurnaceScene(albedo, emission);
        const Ray inside(Point3(0.1, 0.2, 0.3), normalize(Vec3(0.3, 0.5, -0.2)));
        for (int depth = 0; depth <= 4; ++depth) {
            path.maxDepth = depth;
            Color expected(0.0), ak(1.0);
            for (int k = 0; k <= depth; ++k) {
                expected += emission * ak;
                ak = ak * albedo;
            }
            RadianceStats st = radianceStats(furnace, inside, path, 100000, 115 + depth);
            assertRelClose(st.mean, expected, 0.01);
        }
        std::cout << "  furnace: mean matches L_e * sum(a^k) for maxDepth 0..4\n";
    }

    // maxDepth 3: 간접 조명까지 PathBSDF 와 같은 평균 (광원 표면 albedo 기본값 0.8 → 바닥 ↔ 광원 사이 반사)
    {
        path.maxDepth = 3;
        pathBSDF.maxDepth = 3;
        RadianceStats mis = radianceStats(scene, ray, path, 300000, 121);
        RadianceStats bsdf = radianceStats(scene, ray, pathBSDF, 2000000, 122);
        std::cout << "  maxDepth 3: MIS (" << mis.mean.x << ", " << mis.mean.y << ", " << mis.mean.z
            << "), PathBSDF (" << bsdf.mean.x << ", " << bsdf.mean.y << ", " << bsdf.mean.z << ")\n";
        assertRelClose(mis.mean, bsdf.mean, 0.02);
        for (int c = 0; c < 3; ++c) assert(mis.mean[c] > exact[c]);  // 간접 조명이 더해짐
    }

    std::cout << "[pass] Path tracing (NEE + BSDF MIS)\n";
}


// ---------------------------------------------------------------------------
// Russian roulette
// ---------------------------------------------------------------------------

// RR 꺼짐 = 비트 단위 동일 / RR 동작 확인 / 퍼니스 평균 / Path 평균과 같음
static void testRussianRoulette() {
    Scene scene = makeLightTestScene();
    Material lightA, lightB, floor;
    lightA.emission = Color(1, 2, 3);
    lightB.emission = Color(4, 5, 6);
    floor.albedo = Color(0.5, 0.6, 0.7);
    assert(scene.setMaterial("lightA", lightA));
    assert(scene.setMaterial("lightB", lightB));
    assert(scene.setMaterial("floor", floor));
    scene.buildLights();

    const Point3 x(0.5, 0.0, 0.5);
    const Point3 eye(1.0, 0.8, 0.8);
    const Ray ray(eye, normalize(x - eye));

    IntegratorSettings noRR, rr;
    noRR.mode = rr.mode = RenderMode::Path;
    noRR.maxDepth = rr.maxDepth = 6;
    noRR.rrDepth = noRR.maxDepth + 1;             // RR 꺼짐 (판정 조건이 한 번도 참이 안 됨)

    // RR 꺼짐: rrDepth = maxDepth + 1 과 1000 은 같은 난수 수열 → 샘플마다 완전히 같은 값
    {
        IntegratorSettings farRR = noRR;
        farRR.rrDepth = 1000;
        PCG32 rngA(131, 0), rngB(131, 0);
        for (int i = 0; i < 20000; ++i) {
            Color a = radiance(scene, ray, rngA, noRR);
            Color b = radiance(scene, ray, rngB, farRR);
            assert(a.x == b.x && a.y == b.y && a.z == b.z);
        }
    }

    // RR 동작: rrDepth = 1 이면 같은 seed 에서도 값이 달라지는 샘플이 생김
    {
        rr.rrDepth = 1;
        PCG32 rngA(132, 0), rngB(132, 0);
        int differ = 0;
        for (int i = 0; i < 2000; ++i) {
            Color a = radiance(scene, ray, rngA, noRR);
            Color b = radiance(scene, ray, rngB, rr);
            if (!(a.x == b.x && a.y == b.y && a.z == b.z)) ++differ;
        }
        assert(differ > 100);
    }

    // 퍼니스: RR 을 첫 반사부터 켜도 평균 = L_e · Σ a^k
    {
        const Color albedo(0.5, 0.7, 0.9);
        const Color emission(1.0, 2.0, 0.5);
        Scene furnace = makeFurnaceScene(albedo, emission);
        const Ray inside(Point3(0.1, 0.2, 0.3), normalize(Vec3(0.3, 0.5, -0.2)));

        IntegratorSettings furnaceRR;
        furnaceRR.mode = RenderMode::Path;
        furnaceRR.maxDepth = 5;
        furnaceRR.rrDepth = 1;
        Color expected(0.0), ak(1.0);
        for (int k = 0; k <= furnaceRR.maxDepth; ++k) {
            expected += emission * ak;
            ak = ak * albedo;
        }
        RadianceStats st = radianceStats(furnace, inside, furnaceRR, 200000, 133);
        std::cout << "  furnace with RR: (" << st.mean.x << ", " << st.mean.y << ", " << st.mean.z
            << "), expected (" << expected.x << ", " << expected.y << ", " << expected.z << ")\n";
        assertRelClose(st.mean, expected, 0.01);
    }

    // 간접 조명이 있는 씬: RR (rrDepth 1, 기본값 5 의 앞당긴 버전) 평균 = RR 없는 Path 평균
    {
        RadianceStats off = radianceStats(scene, ray, noRR, 300000, 134);
        RadianceStats on = radianceStats(scene, ray, rr, 300000, 135);
        std::cout << "  maxDepth 6: no RR (" << off.mean.x << ", " << off.mean.y << ", " << off.mean.z
            << "), RR (" << on.mean.x << ", " << on.mean.y << ", " << on.mean.z << ")\n";
        assertRelClose(on.mean, off.mean, 0.02);
    }

    std::cout << "[pass] Russian roulette\n";
}


// ===========================================================================
// [Day 21-A] 완전 거울 (Conductor, delta BSDF) 테스트 — test_main.cpp 에 붙여넣을 부분
//
// 1) 아래 섹션 전체를 testRussianRoulette() 아래, main() 위에 붙여넣기
//    (randomUnitVector, makeLightTestScene, radianceStats, assertRelClose, loadObjString, approx, PCG32 를 그대로 사용)
// 2) main() 의 단위 테스트 쪽에 testReflect(); testSampleConductor(); testPathConductor(); 추가
//
// 전제: MaterialType { Diffuse, Conductor, Dielectric }, isDelta(m)
//       reflect(wo, n) = 2 dot(n, wo) n - wo
//       Conductor: sampleBSDF → wi = reflect(wo, n), isDelta, pdf = 1, f = R / cos (f·cos/pdf = R)
//                  evalBSDF = 0, pdfBSDF = 0
//       radiancePath: delta 꼭짓점에서 NEE 생략, prevSpecular = s.isDelta
//
// 핵심 검사:
//   - 거울은 노이즈 없이 결정적 → 거울로 본 광원 = 정확히 R · L_e (MIS 가중치 1 이어야 함)
//   - 거울 퍼니스: 레이마다 정확히 L_e · Σ R^k
//   - 거울 + 확산 섞인 퍼니스: Path(MIS) 평균 = 정답 (delta ↔ 비delta 전환에서 MIS 가 맞는지)
// ===========================================================================

// ---------------------------------------------------------------------------
// Conductor (perfect mirror)
// ---------------------------------------------------------------------------

// 길이 유지 / 입사각 = 반사각 / 한 평면 / wo + wr ∥ n / 두 번 반사 = 원래
static void testReflect() {
    PCG32 rng(141, 0);
    for (int i = 0; i < 10000; ++i) {
        const Vec3 n = randomUnitVector(rng);
        const Vec3 wo = randomUnitVector(rng);
        const Vec3 wr = reflect(wo, n);
        assert(approx(length(wr), 1.0, 1e-12));
        assert(approx(dot(n, wr), dot(n, wo), 1e-12));
        assert(std::fabs(dot(cross(n, wo), wr)) < 1e-12);           // n, wo, wr 가 한 평면
        assert(length(cross(wo + wr, n)) < 1e-12);                     // 접선 성분이 상쇄 → 법선 방향만 남음
        assert(approx(reflect(wr, n), wo, 1e-12));
    }
    assert(approx(reflect(Vec3(0, 0, 1), Vec3(0, 0, 1)), Vec3(0, 0, 1)));    // 수직 입사 → 그대로
    assert(approx(reflect(normalize(Vec3(1, 0, 1)), Vec3(0, 0, 1)), normalize(Vec3(-1, 0, 1))));
    std::cout << "[pass] reflect\n";
}

// 샘플: delta, 방향, 가중치 = R / 뒤쪽 wo → 무효 / eval·pdf = 0 (반사 방향 포함) / Diffuse 는 isDelta = false
static void testSampleConductor() {
    Material mirror;
    mirror.type = MaterialType::Conductor;
    mirror.albedo = Color(0.9, 0.8, 0.7);
    assert(isDelta(mirror));

    Material diffuse;
    assert(diffuse.type == MaterialType::Diffuse && !isDelta(diffuse));

    PCG32 rng(142, 0);
    for (int i = 0; i < 5000; ++i) {
        const Vec3 n = randomUnitVector(rng);
        Vec3 wo = randomUnitVector(rng);
        if (dot(n, wo) < 0) wo = -wo;
        if (dot(n, wo) < 1e-6) continue;

        BSDFSample s = sampleBSDF(mirror, n, wo, true, rng.nextDouble(), rng.nextDouble());
        assert(s.isDelta);
        assert(s.pdfSolidAngle > 0.0);
        assert(approx(s.wi, reflect(wo, n), 1e-12));
        const double cosI = dot(n, s.wi);
        assert(cosI > 0.0);
        assert(approx(s.f * (cosI / s.pdfSolidAngle), mirror.albedo, 1e-9));     // 경로 가중치 = R

        // 난수와 무관 (결정적)
        BSDFSample s2 = sampleBSDF(mirror, n, wo, true, rng.nextDouble(), rng.nextDouble());
        assert(s2.wi.x == s.wi.x && s2.wi.y == s.wi.y && s2.wi.z == s.wi.z);
        assert(s2.f.x == s.f.x && s2.f.y == s.f.y && s2.f.z == s.f.z);

        // eval / pdf 는 반사 방향을 넣어도 0 (델타는 값으로 표현 불가)
        assert(isBlack(evalBSDF(mirror, n, wo, s.wi)));
        assert(pdfBSDF(mirror, n, wo, s.wi) == 0.0);
        assert(isBlack(evalBSDF(mirror, n, wo, n)));

        // 뒤쪽 wo → 무효
        assert(sampleBSDF(mirror, n, -wo, true, 0.5, 0.5).pdfSolidAngle == 0.0);

        // Diffuse 샘플은 delta 아님 (기존 동작 유지)
        assert(!sampleBSDF(diffuse, n, wo, true, rng.nextDouble(), rng.nextDouble()).isDelta);
    }
    std::cout << "[pass] Conductor sampling\n";
}

// 퍼니스 상자: 아래·위 면은 재질 "mirror", 나머지 네 면은 "wall" (kFurnaceObj 와 같은 기하, 안쪽 법선)
static const char* kMirrorFurnaceObj =
"v -1 -1 -1\nv  1 -1 -1\nv  1  1 -1\nv -1  1 -1\n"
"v -1 -1  1\nv  1 -1  1\nv  1  1  1\nv -1  1  1\n"
"usemtl wall\n"
"f 8 7 6 5\n"      // z = +1
"f 3 4 1 2\n"      // z = -1
"f 7 3 2 6\n"      // x = +1
"f 4 8 5 1\n"      // x = -1
"usemtl mirror\n"
"f 4 3 7 8\n"      // y = +1
"f 5 6 2 1\n";     // y = -1

static Scene makeMirrorFurnaceScene(const Color& albedo, const Color& emission, bool allMirror) {
    ObjMesh mesh;
    assert(loadObjString(kMirrorFurnaceObj, mesh));
    Scene scene;
    assert(scene.build(std::move(mesh)));
    Material wall, mirror;
    wall.albedo = mirror.albedo = albedo;
    wall.emission = mirror.emission = emission;
    mirror.type = MaterialType::Conductor;
    if (allMirror) wall.type = MaterialType::Conductor;
    assert(scene.setMaterial("wall", wall));
    assert(scene.setMaterial("mirror", mirror));
    scene.buildLights();
    return scene;
}

// 거울에 비친 광원 = R · L_e (정확) / 거울 퍼니스 (정확) / 섞인 퍼니스 평균 / PathBSDF 와 같은 평균
static void testPathConductor() {
    IntegratorSettings path, pathBSDF;
    path.mode = RenderMode::Path;
    pathBSDF.mode = RenderMode::PathBSDF;
    path.rrDepth = pathBSDF.rrDepth = 1000;                          // RR 끔 (결정적 비교를 위해)

    // 바닥이 거울: 바닥을 보면 거울 반사로 lightA 를 봄 → 정확히 R · L_e (NEE 없음, MIS 가중치 1)
    {
        Scene scene = makeLightTestScene();
        Material lightA, lightB, floor;
        lightA.emission = Color(1, 2, 3);
        lightB.emission = Color(4, 5, 6);
        floor.type = MaterialType::Conductor;
        floor.albedo = Color(0.9, 0.8, 0.7);
        assert(scene.setMaterial("lightA", lightA));
        assert(scene.setMaterial("lightB", lightB));
        assert(scene.setMaterial("floor", floor));
        scene.buildLights();

        // (0.4, 1, 0.5) → 바닥 (0.5, 0, 0.5) → 반사 방향 (0.1, 1, 0) → y = 2 에서 x = 0.7 (lightA 안)
        const Point3 eye(0.4, 1.0, 0.5);
        const Ray ray(eye, normalize(Point3(0.5, 0.0, 0.5) - eye));
        const Color expected = floor.albedo * lightA.emission;

        PCG32 rng(143, 0);
        path.maxDepth = 0;
        assert(isBlack(radiance(scene, ray, rng, path)));            // 거울 자체는 빛을 안 냄
        path.maxDepth = 1;
        for (int i = 0; i < 100; ++i) {
            Color L = radiance(scene, ray, rng, path);
            assert(approx(L, expected, 1e-9));                        // 가중치 1 이 아니면 여기서 실패
        }
        // 더 깊으면 광원 표면(albedo 0.8)이 거울 바닥을 통해 다시 빛을 받아서 더해짐 → 줄지는 않음
        path.maxDepth = 3;
        for (int i = 0; i < 100; ++i) {
            Color L = radiance(scene, ray, rng, path);
            for (int c = 0; c < 3; ++c) assert(L[c] >= expected[c] - 1e-9);
        }

        // 반사 방향이 광원을 빗나가면 0 (반사 방향 (0.3, 1, 0) → x = 1.1, lightA 밖)
        const Point3 eye2(0.2, 1.0, 0.5);
        path.maxDepth = 1;
        assert(isBlack(radiance(scene, Ray(eye2, normalize(Point3(0.5, 0.0, 0.5) - eye2)), rng, path)));
    }

    // 전부 거울인 퍼니스: 경로가 결정적 → 레이마다 정확히 L_e · Σ R^k
    {
        const Color albedo(0.5, 0.7, 0.9);
        const Color emission(1.0, 2.0, 0.5);
        Scene furnace = makeMirrorFurnaceScene(albedo, emission, true);
        PCG32 rng(144, 0);
        int total = 0, exact = 0;
        for (int depth = 0; depth <= 6; ++depth) {
            path.maxDepth = depth;
            Color expected(0.0), ak(1.0);
            for (int k = 0; k <= depth; ++k) {
                expected += emission * ak;
                ak = ak * albedo;
            }
            for (int i = 0; i < 200; ++i) {
                Point3 o(rng.nextDouble() * 1.6 - 0.8, rng.nextDouble() * 1.6 - 0.8, rng.nextDouble() * 1.6 - 0.8);
                Vec3 d = randomUnitVector(rng);
                Color L = radiance(furnace, Ray(o, d), rng, path);
                for (int c = 0; c < 3; ++c) assert(L[c] <= expected[c] + 1e-9);
                ++total;
                if (approx(L, expected, 1e-9)) ++exact;
            }
        }
        std::cout << "  mirror furnace: exact " << exact << " / " << total << " rays\n";
        assert(exact >= total * 0.99);                                // 모서리 kTMin 누수만 허용 (Day 16 과 같음)
    }

    // 거울 + 확산 퍼니스: 평균 = L_e · Σ a^k (delta ↔ 비delta 전환마다 MIS 가 맞아야 함), PathBSDF 와도 같음
    {
        const Color albedo(0.5, 0.7, 0.9);
        const Color emission(1.0, 2.0, 0.5);
        Scene furnace = makeMirrorFurnaceScene(albedo, emission, false);
        const Ray inside(Point3(0.1, 0.2, 0.3), normalize(Vec3(0.3, -0.5, -0.2)));
        for (int depth = 1; depth <= 4; ++depth) {
            path.maxDepth = pathBSDF.maxDepth = depth;
            Color expected(0.0), ak(1.0);
            for (int k = 0; k <= depth; ++k) {
                expected += emission * ak;
                ak = ak * albedo;
            }
            RadianceStats mis = radianceStats(furnace, inside, path, 100000, 145 + depth);
            assertRelClose(mis.mean, expected, 0.01);
            RadianceStats bsdf = radianceStats(furnace, inside, pathBSDF, 2000, 150 + depth);
            assertRelClose(bsdf.mean, expected, 1e-3);                // PathBSDF 는 퍼니스에서 노이즈 없음 (모서리 누수만)
        }
        std::cout << "  mixed mirror / diffuse furnace: Path mean = L_e * sum(a^k)\n";
    }

    std::cout << "[pass] Path tracing with conductor\n";
}


// ---------------------------------------------------------------------------
// Dielectric (smooth glass)
// ---------------------------------------------------------------------------

// 정면 / 60° / Brewster / 스치는 각 / 임계각 / 가역성 / 범위
static void testFresnelDielectric() {
    const double ior = 1.5;
    assert(approx(fresnelDielectric(1.0, ior), 0.04, 1e-12));                 // ((1.5 - 1) / (1.5 + 1))^2
    assert(approx(fresnelDielectric(1.0, 1.0 / ior), 0.04, 1e-12));           // 정면은 방향 무관
    assert(approx(fresnelDielectric(0.5, ior), 0.0892, 2e-4));                 // 60°: (0.0018 + 0.1766) / 2

    // Brewster 각 (tanθ = η): 평행 성분 반사 0 → F = r_perp^2 / 2 ≈ 0.0740
    const double thetaB = std::atan(ior);
    assert(approx(fresnelDielectric(std::cos(thetaB), ior), 0.0740, 2e-4));

    assert(fresnelDielectric(1e-6, ior) > 0.99);                               // 스치는 각 → 거울처럼
    assert(fresnelDielectric(1.0, 1.0) == 0.0);                                 // 같은 매질 → 반사 없음

    // 유리 → 공기 임계각 sinθc = 1 / 1.5 (≈ 41.8°)
    const double thetaC = std::asin(1.0 / ior);
    assert(fresnelDielectric(std::cos(thetaC + 1e-6), 1.0 / ior) == 1.0);     // 넘으면 전반사
    assert(fresnelDielectric(std::cos(thetaC - 1e-3), 1.0 / ior) < 1.0);
    assert(fresnelDielectric(std::cos(50.0 * kPi / 180.0), 1.0 / ior) == 1.0);

    // 가역성: 공기 → 유리 (θi) 와 유리 → 공기 (θt) 의 반사율이 같음
    for (int k = 1; k < 90; ++k) {
        const double thetaI = k * kPi / 180.0;
        const double sinT = std::sin(thetaI) / ior;
        const double cosT = std::sqrt(1.0 - sinT * sinT);
        assert(approx(fresnelDielectric(std::cos(thetaI), ior), fresnelDielectric(cosT, 1.0 / ior), 1e-12));
    }

    // 범위, 입력 clamp (부동소수점 오차로 1 을 넘거나 0 보다 작은 cos)
    for (int k = 0; k <= 1000; ++k) {
        const double c = k / 1000.0;
        for (double eta : {ior, 1.0 / ior, 1.33, 2.4}) {
            const double F = fresnelDielectric(c, eta);
            assert(F >= 0.0 && F <= 1.0);
        }
    }
    assert(std::isfinite(fresnelDielectric(1.0 + 1e-15, ior)));
    assert(std::isfinite(fresnelDielectric(-1e-15, ior)));

    std::cout << "[pass] Fresnel dielectric\n";
}

// 단위 길이 / -n 쪽 / Snell / 한 평면 / 되돌리면 원래 방향 / 전반사 ↔ F = 1 일관성
static void testRefract() {
    PCG32 rng(161, 0);
    int refracted = 0, tir = 0;
    for (int i = 0; i < 20000; ++i) {
        const Vec3 n = randomUnitVector(rng);
        Vec3 wo = randomUnitVector(rng);
        if (dot(n, wo) < 0) wo = -wo;
        if (dot(n, wo) < 1e-6) continue;
        const double eta = (i % 2 == 0) ? 1.5 : 1.0 / 1.5;

        Vec3 wt;
        const bool ok = refract(wo, n, eta, wt);
        assert(ok == (fresnelDielectric(dot(n, wo), eta) < 1.0));           // 두 함수의 전반사 판정이 같아야 함
        if (!ok) { ++tir; continue; }
        ++refracted;

        assert(approx(length(wt), 1.0, 1e-9));
        assert(dot(n, wt) < 0.0);                                             // 반대쪽으로 나감
        assert(std::fabs(dot(cross(n, wo), wt)) < 1e-9);                      // n, wo, wt 한 평면
        const double sinI = length(cross(n, wo));
        const double sinT = length(cross(n, wt));
        assert(approx(sinT, sinI / eta, 1e-9));                               // Snell: η_i sinθi = η_t sinθt

        // 반대 방향으로 굴절시키면 원래 방향 (빛의 경로 가역성)
        // 단, 굴절 방향이 거의 지평선(sinθt ≈ 1)이면 반대로는 반올림 오차로 전반사 판정될 수 있어 제외
        if (sinT < 0.999) {
            Vec3 back;
            assert(refract(wt, -n, 1.0 / eta, back));          // 유리 쪽에서 wt 방향을 보는 레이 → 공기로 나가면 wo
            assert(approx(back, wo, 1e-9));
        }
    }
    assert(refracted > 1000 && tir > 1000);                                   // 유리 → 공기에서 전반사가 실제로 생김

    // 정면 입사 → 그대로 통과
    Vec3 wt;
    assert(refract(Vec3(0, 0, 1), Vec3(0, 0, 1), 1.5, wt));
    assert(approx(wt, Vec3(0, 0, -1), 1e-12));
    std::cout << "[pass] refract\n";
}

// 반사 비율 = F / 가중치 (반사 1, 굴절 1/η²) / 방향 / delta / eval·pdf 0 / 전반사면 항상 반사 / 뒤쪽 무효
static void testSampleDielectric() {
    Material glass;
    glass.type = MaterialType::Dielectric;
    glass.ior = 1.5;
    assert(isDelta(glass));

    PCG32 rng(162, 0);
    for (int trial = 0; trial < 40; ++trial) {
        const Vec3 n = randomUnitVector(rng);
        Vec3 wo = randomUnitVector(rng);
        if (dot(n, wo) < 0) wo = -wo;
        if (dot(n, wo) < 0.05) continue;
        const bool frontFace = (trial % 2 == 0);
        const double eta = frontFace ? glass.ior : 1.0 / glass.ior;
        const double F = fresnelDielectric(dot(n, wo), eta);

        constexpr int kN = 20000;
        int reflections = 0;
        for (int i = 0; i < kN; ++i) {
            BSDFSample s = sampleBSDF(glass, n, wo, frontFace, rng.nextDouble(), rng.nextDouble());
            assert(s.isDelta && s.pdfSolidAngle > 0.0);
            const double cosWi = dot(n, s.wi);
            const Color weight = s.f * (std::fabs(cosWi) / s.pdfSolidAngle);
            if (cosWi > 0.0) {                                                  // 반사
                ++reflections;
                assert(approx(s.wi, reflect(wo, n), 1e-12));
                assert(approx(weight, Color(1.0), 1e-9));
            }
            else {                                                            // 굴절
                Vec3 wt;
                assert(refract(wo, n, eta, wt));
                assert(approx(s.wi, wt, 1e-12));
                assert(approx(weight, Color(1.0 / (eta * eta)), 1e-9));        // radiance 1/η² 스케일
            }
            assert(isBlack(evalBSDF(glass, n, wo, s.wi)));
            assert(pdfBSDF(glass, n, wo, s.wi) == 0.0);
        }
        const double ratio = static_cast<double>(reflections) / kN;
        const double sigma = std::sqrt(std::max(F * (1.0 - F), 1e-12) / kN);
        assert(std::fabs(ratio - F) < 5.0 * sigma + 1e-9);                     // 반사 비율 = F
        if (F == 1.0) assert(reflections == kN);                                // 전반사
    }

    // 뒤쪽 wo → 무효
    assert(sampleBSDF(glass, Vec3(0, 0, 1), Vec3(0, 0, -1), true, 0.5, 0.5).pdfSolidAngle == 0.0);
    std::cout << "[pass] Dielectric sampling\n";
}

// Cornell box 의 상자 두 개: 모든 삼각형 법선이 바깥을 향해야 유리의 안/밖 판별(frontFace)이 맞음
static void testCornellBoxWinding() {
    ObjMesh mesh;
    assert(loadOBJ(std::string(RENDERER_ASSET_DIR) + "/CornellBox-Original.obj", mesh));
    for (const char* name : { "shortBox", "tallBox" }) {
        int id = -1;
        for (int k = 0; k < static_cast<int>(mesh.materialNames.size()); ++k)
            if (mesh.materialNames[k] == name) id = k;
        assert(id >= 0);

        Vec3 center(0.0);
        int count = 0;
        for (size_t t = 0; t < mesh.triangles.size(); ++t) {
            if (mesh.materialIDs[t] != id) continue;
            const Triangle& tri = mesh.triangles[t];
            center += (tri.v0 + tri.v1 + tri.v2) / 3.0;
            ++count;
        }
        assert(count > 0);
        center /= count;

        for (size_t t = 0; t < mesh.triangles.size(); ++t) {
            if (mesh.materialIDs[t] != id) continue;
            const Triangle& tri = mesh.triangles[t];
            const Vec3 normal = cross(tri.v1 - tri.v0, tri.v2 - tri.v0);
            const Vec3 out = (tri.v0 + tri.v1 + tri.v2) / 3.0 - center;
            assert(dot(normal, out) > 0.0);                                    // 바깥을 향함
        }
        std::cout << "  " << name << ": " << count << " triangles, all outward\n";
    }
    std::cout << "[pass] Cornell box winding\n";
}

// 면 인덱스는 음수(뒤에서부터) → kFurnaceObj 뒤에 이어 붙여도 이 상자의 정점 8개를 가리킴
static const char* kGlassBoxObj =
"v -0.3 -0.3 -0.3\nv  0.3 -0.3 -0.3\nv  0.3  0.3 -0.3\nv -0.3  0.3 -0.3\n"
"v -0.3 -0.3  0.3\nv  0.3 -0.3  0.3\nv  0.3  0.3  0.3\nv -0.3  0.3  0.3\n"
"usemtl glass\n"
"f -4 -3 -2 -1\n"      // z = +0.3, 법선 +z (바깥)
"f -7 -8 -5 -6\n"      // z = -0.3, 법선 -z
"f -3 -7 -6 -2\n"      // x = +0.3, 법선 +x
"f -8 -4 -1 -5\n"      // x = -0.3, 법선 -x
"f -1 -2 -6 -5\n"      // y = +0.3, 법선 +y
"f -8 -7 -3 -4\n";     // y = -0.3, 법선 -y

static Scene makeGlassFurnaceScene(const Color& emission) {
    ObjMesh mesh;
    assert(loadObjString((std::string(kFurnaceObj) + kGlassBoxObj).c_str(), mesh));
    Scene scene;
    assert(scene.build(std::move(mesh)));
    Material wall, glass;
    wall.albedo = Color(0.0);                     // 빛만 내고 반사 안 함 → 경로는 벽에 닿으면 끝
    wall.emission = emission;
    glass.type = MaterialType::Dielectric;
    glass.ior = 1.5;
    assert(scene.setMaterial("wall", wall));
    assert(scene.setMaterial("glass", glass));
    scene.buildLights();
    return scene;
}

// 유리 퍼니스: 밖에서 출발 = L_e, 안에서 출발 = η² L_e (레이마다 정확히) / Path 와 PathBSDF 둘 다
static void testPathDielectric() {
    // 바깥 상자 면들의 법선이 안쪽인지, 유리 상자 법선이 바깥인지 (테스트 기하 자체 확인)
    {
        ObjMesh mesh;
        assert(loadObjString(kGlassBoxObj, mesh));
        for (const Triangle& tri : mesh.triangles) {
            const Vec3 normal = cross(tri.v1 - tri.v0, tri.v2 - tri.v0);
            assert(dot(normal, (tri.v0 + tri.v1 + tri.v2) / 3.0) > 0.0);
        }
    }

    const Color emission(1.0, 2.0, 0.5);
    const double ior = 1.5;
    Scene furnace = makeGlassFurnaceScene(emission);

    for (RenderMode mode : {RenderMode::Path, RenderMode::PathBSDF}) {
        IntegratorSettings settings;
        settings.mode = mode;
        settings.maxDepth = 64;                   // 유리 안 내부 반사가 여러 번 있어도 끝까지
        settings.rrDepth = 1000;                  // RR 끔 → 가중치가 정확히 곱해짐

        PCG32 rng(163, 0);
        int outsideTotal = 0, outsideExact = 0, insideTotal = 0, insideExact = 0, enteredGlass = 0, trapped = 0;
        const double kCosCritical = std::sqrt(1.0 - 1.0 / (ior * ior));          // cos(41.8°)
        for (int i = 0; i < 8000; ++i) {
            const bool inside = (i % 2 == 1);
            const double range = inside ? 0.25 : 0.95;
            Point3 o(rng.nextDouble() * 2 - 1, rng.nextDouble() * 2 - 1, rng.nextDouble() * 2 - 1);
            o = o * range;
            if (!inside && std::fabs(o.x) < 0.35 && std::fabs(o.y) < 0.35 && std::fabs(o.z) < 0.35) continue;
            const Vec3 d = randomUnitVector(rng);
            // 정육면체 유리 안: 반사는 방향 성분의 부호만 바꿈 → 세 성분이 모두 cos(임계각) 보다 작으면
            // 모든 면에서 전반사되어 영원히 갇힘 (물리적으로 맞음) → 나갈 수 있는 레이만 검사
            if (inside && std::max({ std::fabs(d.x), std::fabs(d.y), std::fabs(d.z) }) < kCosCritical + 1e-3) {
                ++trapped;
                continue;
            }

            const Color expected = inside ? emission * (ior * ior) : emission;
            const Color L = radiance(furnace, Ray(o, d), rng, settings);
            const bool exact = approx(L, expected, 1e-9);
            if (inside) { ++insideTotal; insideExact += exact; }
            else {
                ++outsideTotal; outsideExact += exact;
                HitRecord rec;
                if (furnace.intersect(Ray(o, d), 1e-4, std::numeric_limits<double>::infinity(), rec) &&
                    furnace.materialName(furnace.materialID(rec)) == "glass")
                    ++enteredGlass;
            }
        }
        std::cout << "  " << (mode == RenderMode::Path ? "Path    " : "PathBSDF")
            << ": outside exact " << outsideExact << " / " << outsideTotal
            << " (" << enteredGlass << " hit the glass), inside exact " << insideExact << " / " << insideTotal
            << " (" << trapped << " trapped by total internal reflection, skipped)\n";
        assert(enteredGlass > 100);                                           // 유리를 지나는 레이가 충분히 있어야 의미 있음
        assert(outsideExact >= outsideTotal * 0.99);
        assert(insideExact >= insideTotal * 0.99);                            // 1/η² 빠지면 L_e, η 뒤집히면 L_e / η^4 → 실패
    }
    std::cout << "[pass] Path tracing with dielectric\n";
}


// ---------------------------------------------------------------------------
// [Day 23] MTL loader / scene loader
// ---------------------------------------------------------------------------

// 테스트용 MTL 텍스트 → 재질 목록
static bool loadMtlString(const std::string& text, std::vector<NamedMaterial>& out) {
    std::istringstream in(text);
    return loadMTL(in, out);
}

static const NamedMaterial* findNamed(const std::vector<NamedMaterial>& list, const std::string& name) {
    for (const NamedMaterial& nm : list)
        if (nm.name == name) return &nm;
    return nullptr;
}

// 실제 Cornell MTL 형식 (들여쓰기, 값 뒤 주석, 여러 칸 공백, \r\n) / 종류 매핑 / 기본값 / 순서 / 무시 태그 / 실패 경우 / 파일
static void testMTLLoader() {
    // Cornell 형식: 들여쓰기, 값 뒤 주석, 여러 칸 공백, illum 2 인데 Ni 1.5 (→ Diffuse 여야 함)
    {
        const std::string text =
            "# header comment\r\n"
            "\r\n"
            "newmtl leftWall\r\n"
            "  Ns 10.0000\r\n"
            "  Ni 1.5000\r\n"
            "  illum 2\r\n"
            "  Ka 0.63 0.065 0.05 # Red\r\n"
            "  Kd 0.63 0.065 0.05\r\n"
            "  Ks 0     0    0\r\n"
            "  Ke 0 0 0\r\n"
            "  \r\n"
            "newmtl light\r\n"
            "\tKd 0.78 0.78 0.78\r\n"
            "\tKe 17 12 4\r\n";
        std::vector<NamedMaterial> list;
        assert(loadMtlString(text, list));
        assert(list.size() == 2);
        assert(list[0].name == "leftWall" && list[1].name == "light");          // 파일 순서
        const Material& wall = list[0].material;
        assert(wall.type == MaterialType::Diffuse);                              // Ni 가 있어도 illum 2 → Diffuse
        assert(approx(wall.albedo, Color(0.63, 0.065, 0.05)));
        assert(isBlack(wall.emission));
        const Material& light = list[1].material;
        assert(light.type == MaterialType::Diffuse);                             // illum 없음 → Diffuse
        assert(approx(light.albedo, Color(0.78, 0.78, 0.78)));
        assert(approx(light.emission, Color(17, 12, 4)));
    }

    // 종류 매핑: illum 3 → Conductor (albedo = Ks), illum 7 → Dielectric (ior = Ni), Ke 는 종류와 무관
    {
        const std::string text =
            "newmtl mirror\nKd 0.1 0.2 0.3\nKs 0.9 0.8 0.7\nillum 3\n"
            "newmtl glass\nillum 7\nNi 1.33\nKd 0.5 0.5 0.5\n"                    // illum 이 Kd 보다 먼저 와도 됨
            "newmtl glowingMirror\nillum 3\nKs 1 1 1\nKe 2 3 4\n";
        std::vector<NamedMaterial> list;
        assert(loadMtlString(text, list));
        assert(list.size() == 3);
        const Material& mirror = findNamed(list, "mirror")->material;
        assert(mirror.type == MaterialType::Conductor);
        assert(approx(mirror.albedo, Color(0.9, 0.8, 0.7)));                     // Kd 가 아니라 Ks
        const Material& glass = findNamed(list, "glass")->material;
        assert(glass.type == MaterialType::Dielectric);
        assert(approx(glass.ior, 1.33));
        const Material& glowing = findNamed(list, "glowingMirror")->material;
        assert(glowing.type == MaterialType::Conductor);
        assert(approx(glowing.emission, Color(2, 3, 4)));
    }

    // 기본값: newmtl 만 있으면 Material 기본값과 같음 / 무시하는 태그 / 빈 입력
    {
        std::vector<NamedMaterial> list;
        assert(loadMtlString("newmtl empty\nNs 96\nKa 1 1 1\nd 1.0\nTr 0\nmap_Kd texture file.png\nillum 2\n", list));
        assert(list.size() == 1);
        const Material defaults;
        assert(list[0].material.type == defaults.type);
        assert(approx(list[0].material.albedo, defaults.albedo));
        assert(approx(list[0].material.emission, defaults.emission));

        assert(loadMtlString("", list) && list.empty());
        assert(loadMtlString("# only comments\n\n   \n", list) && list.empty());
    }

    // 실패: out 은 그대로 남아야 함
    {
        const char* bad[] = {
            "Kd 1 1 1\nnewmtl a\n",                    // newmtl 전에 읽는 태그
            "illum 2\nnewmtl a\n",
            "Ni 1.5\nnewmtl a\n",
            "newmtl\n",                                  // 이름 없음
            "newmtl a b\n",                              // 이름 토큰 2개
            "newmtl a\nnewmtl a\n",                      // 같은 이름 두 번
            "newmtl a\nKd 1 1\n",                        // 색 값 2개
            "newmtl a\nKd 1 1 1 1\n",                    // 색 값 4개
            "newmtl a\nKe 1 -1 1\n",                     // 음수
            "newmtl a\nKs 1 x 1\n",                      // 숫자 아님
            "newmtl a\nillum 2.5\n",                     // 정수 아님
            "newmtl a\nillum x\n",
            "newmtl a\nillum 2 3\n",
            "newmtl a\nNi 0\n",                          // 0 이하
            "newmtl a\nNi -1.5\n",
            "newmtl a\nNi 1.5 2\n",
            "newmtl a\nillum 7\n",                       // 유리인데 Ni 없음
        };
        for (const char* text : bad) {
            std::vector<NamedMaterial> list = { { "sentinel", Material{} } };
            assert(!loadMtlString(text, list));
            assert(list.size() == 1 && list[0].name == "sentinel");
        }
        // newmtl 전의 무시 태그는 괜찮음
        std::vector<NamedMaterial> list;
        assert(loadMtlString("Ns 10\nKa 1 1 1\nnewmtl a\n", list) && list.size() == 1);
    }

    // 실제 파일: 재질 8개, 전부 Diffuse, 광원 Ke = (17, 12, 4), 빨강·초록 벽 값
    {
        std::vector<NamedMaterial> list;
        assert(loadMTL(std::string(RENDERER_ASSET_DIR) + "/CornellBox-Original.mtl", list));
        assert(list.size() == 8);
        for (const NamedMaterial& nm : list) assert(nm.material.type == MaterialType::Diffuse);
        assert(approx(findNamed(list, "light")->material.emission, Color(17, 12, 4)));
        assert(approx(findNamed(list, "light")->material.albedo, Color(0.78, 0.78, 0.78)));
        assert(approx(findNamed(list, "leftWall")->material.albedo, Color(0.63, 0.065, 0.05)));
        assert(approx(findNamed(list, "rightWall")->material.albedo, Color(0.14, 0.45, 0.091)));
        for (const char* white : { "floor", "ceiling", "backWall", "shortBox", "tallBox" }) {
            assert(approx(findNamed(list, white)->material.albedo, Color(0.725, 0.71, 0.68)));
            assert(isBlack(findNamed(list, white)->material.emission));
        }

        std::vector<NamedMaterial> untouched = { { "sentinel", Material{} } };
        assert(!loadMTL(std::string(RENDERER_ASSET_DIR) + "/does_not_exist.mtl", untouched));
        assert(untouched.size() == 1);
    }

    std::cout << "[pass] MTL loader\n";
}

static bool writeTextFile(const std::string& path, const std::string& text) {
    std::ofstream file(path, std::ios::binary);
    file << text;
    return static_cast<bool>(file);
}

// 재질 적용 (OBJ 이름 기준) / MTL 에만 있는 재질 무시 / OBJ 재질이 MTL 에 없으면 실패 + 씬 그대로 / 파일 없음 / Cornell
static void testSceneLoader() {
    const std::string objPath = outputPath("scene_loader_test.obj");
    const std::string mtlPath = outputPath("scene_loader_test.mtl");
    const std::string mtlMissing = outputPath("scene_loader_test_missing.mtl");
    assert(writeTextFile(objPath,
        "mtllib something_else.mtl\n"                                      // mtllib 은 무시 (경로는 직접 넘김)
        "v 0 0 0\nv 1 0 0\nv 1 0 1\nv 0 0 1\n"
        "v 0 2 0\nv 1 2 0\nv 1 2 1\nv 0 2 1\n"
        "usemtl floor\nf 1 4 3 2\n"                                         // y = 0 바닥, 법선 +y
        "usemtl lamp\nf 5 6 7 8\n"));                                       // y = 2 광원, 법선 -y
    assert(writeTextFile(mtlPath,
        "newmtl unused\nKd 1 0 0\n"                                         // OBJ 에서 안 씀 → 무시
        "newmtl lamp\nKd 0.5 0.5 0.5\nKe 3 2 1\n"
        "newmtl floor\nillum 3\nKs 0.9 0.9 0.9\n"));
    assert(writeTextFile(mtlMissing, "newmtl floor\nKd 0.5 0.5 0.5\n"));  // lamp 없음

    Scene scene;
    assert(loadScene(objPath, mtlPath, scene));
    assert(scene.triangleCount() == 4);
    assert(scene.materialCount() == 2);
    const Material& floor = scene.material(materialIndexOf(scene, "floor"));
    assert(floor.type == MaterialType::Conductor && approx(floor.albedo, Color(0.9, 0.9, 0.9)));
    const Material& lamp = scene.material(materialIndexOf(scene, "lamp"));
    assert(lamp.type == MaterialType::Diffuse && approx(lamp.emission, Color(3, 2, 1)));
    assert(scene.lightCount() == 2);                                        // buildLights 까지 됨 (사각형 = 삼각형 2개)
    assert(approx(scene.lightArea(), 1.0));

    // 실패 경우: 씬은 이전 상태 그대로
    assert(!loadScene(objPath, mtlMissing, scene));                          // OBJ 의 lamp 가 MTL 에 없음
    assert(!loadScene(objPath, outputPath("no_such_file.mtl"), scene));
    assert(!loadScene(outputPath("no_such_file.obj"), mtlPath, scene));
    assert(scene.triangleCount() == 4 && scene.lightCount() == 2);
    assert(approx(scene.material(materialIndexOf(scene, "lamp")).emission, Color(3, 2, 1)));

    // 실제 Cornell box: 삼각형 36개, 재질 8개, 광원 삼각형 2개, 모두 Diffuse (Day 15 재질 표와 같은 값)
    {
        const std::string assets = RENDERER_ASSET_DIR;
        Scene cornell;
        assert(loadScene(assets + "/CornellBox-Original.obj", assets + "/CornellBox-Original.mtl", cornell));
        assert(cornell.triangleCount() == 36);
        assert(cornell.materialCount() == 8);
        assert(cornell.lightCount() == 2);
        for (int id = 0; id < cornell.materialCount(); ++id)
            assert(cornell.material(id).type == MaterialType::Diffuse);
        assert(approx(cornell.material(materialIndexOf(cornell, "light")).emission, Color(17, 12, 4)));
        assert(approx(cornell.material(materialIndexOf(cornell, "tallBox")).albedo, Color(0.725, 0.71, 0.68)));
    }

    std::cout << "[pass] scene loader\n";
}

// ===========================================================================
// Day 24: ProgressiveRenderer (누적 렌더)
// - 같은 픽셀 합계에 같은 순서로 더하므로 spp를 어떻게 나눠 더해도 비트 단위로 같아야 함
// - reset() 후 다시 렌더 = 새로 만든 렌더러, 스레드 수와 무관, render() = ProgressiveRenderer
// ===========================================================================

static bool sameImageExact(const Image& a, const Image& b) {
    if (a.getWidth() != b.getWidth() || a.getHeight() != b.getHeight()) return false;
    for (int y = 0; y < a.getHeight(); ++y) {
        for (int x = 0; x < a.getWidth(); ++x) {
            const Color& p = a.at(x, y);
            const Color& q = b.at(x, y);
            if (p.x != q.x || p.y != q.y || p.z != q.z) return false;   // 비트 단위 (허용 오차 없음)
        }
    }
    return true;
}

static bool hasNonFinite(const Image& image) {
    for (int y = 0; y < image.getHeight(); ++y)
        for (int x = 0; x < image.getWidth(); ++x) {
            const Color& c = image.at(x, y);
            if (!std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.z)) return true;
        }
    return false;
}

static bool isAllBlack(const Image& image) {
    for (int y = 0; y < image.getHeight(); ++y)
        for (int x = 0; x < image.getWidth(); ++x)
            if (!isBlack(image.at(x, y))) return false;
    return true;
}

static Image once64Image(const Scene& scene, const Camera& camera, const RendererSettings& settings) {
    ProgressiveRenderer r(scene, camera, settings);
    r.addSamples(64);
    return r.image();
}

static void testProgressiveRenderer() {
    // 거울 + 유리 Cornell (delta 재질 포함), 작은 해상도
    const std::string assets = RENDERER_ASSET_DIR;
    Scene scene;
    assert(loadScene(assets + "/CornellBox-Original.obj", assets + "/CornellBox-MirrorGlass.mtl", scene));

    RendererSettings settings;
    settings.width = 40;
    settings.height = 24;
    settings.samplesPerPixel = 256;
    settings.seed = 42;
    settings.threadCount = 0;
    settings.integrator.mode = RenderMode::Path;
    settings.integrator.maxDepth = 8;
    settings.integrator.rrDepth = 5;
    const Camera camera(Point3(0.0, 1.0, 3.5), Point3(0.0, 1.0, 0.0), Vec3(0, 1, 0), 45.0, settings.width, settings.height);

    // 1. 새로 만든 직후: 샘플 0, 검은 이미지, 크기 = 설정
    ProgressiveRenderer fresh(scene, camera, settings);
    assert(fresh.sampleCount() == 0);
    {
        Image empty = fresh.image();
        assert(empty.getWidth() == settings.width && empty.getHeight() == settings.height);
        assert(isAllBlack(empty));
    }

    // 2. 기준: 256 spp 한 번
    ProgressiveRenderer once(scene, camera, settings);
    once.addSamples(256);
    assert(once.sampleCount() == 256);
    const Image reference = once.image();
    assert(!isAllBlack(reference));
    assert(!hasNonFinite(reference));

    // 3. 64 spp x 4번 = 256 한 번 (비트 단위)
    ProgressiveRenderer quarters(scene, camera, settings);
    for (int k = 0; k < 4; ++k) quarters.addSamples(64);
    assert(quarters.sampleCount() == 256);
    assert(sameImageExact(quarters.image(), reference));   // 실패: 지역 합계를 묶어서 더함 or 난수를 복사해서 씀

    // 4. 고르지 않게 나눠도 같음 (1 + 63 + 192)
    ProgressiveRenderer uneven(scene, camera, settings);
    uneven.addSamples(1);
    uneven.addSamples(63);
    uneven.addSamples(192);
    assert(uneven.sampleCount() == 256);
    assert(sameImageExact(uneven.image(), reference));

    // 5. 중간 이미지 = 그 spp로 한 번 렌더한 것 (누적 중에 image()를 불러도 상태가 안 바뀜)
    {
        ProgressiveRenderer partial(scene, camera, settings);
        partial.addSamples(64);
        ProgressiveRenderer once64(scene, camera, settings);
        once64.addSamples(64);
        assert(sameImageExact(partial.image(), once64.image()));
        partial.addSamples(192);
        assert(sameImageExact(partial.image(), reference));
    }

    // 6. reset(): 샘플 0, 검은 이미지, 다시 렌더하면 새로 만든 것과 같음 (난수도 처음 상태로)
    quarters.reset();
    assert(quarters.sampleCount() == 0);
    assert(isAllBlack(quarters.image()));
    quarters.addSamples(256);
    assert(sameImageExact(quarters.image(), reference));   // 실패: reset이 난수를 되돌리지 않음

    // 7. 스레드 수와 무관 (1스레드 = 전체 스레드)
    {
        RendererSettings single = settings;
        single.threadCount = 1;
        ProgressiveRenderer oneThread(scene, camera, single);
        oneThread.addSamples(256);
        assert(sameImageExact(oneThread.image(), reference));
    }

    // 8. render() 감싸는 함수 = ProgressiveRenderer 256 spp
    assert(sameImageExact(render(scene, camera, settings), reference));

    // 9. setCamera(): 카메라를 바꾸면 리셋, 결과 = 그 카메라로 새로 만든 렌더러
    {
        const Camera moved(Point3(0.8, 1.3, 3.0), Point3(0.0, 1.0, 0.0), Vec3(0, 1, 0), 45.0, settings.width, settings.height);
        ProgressiveRenderer viewer(scene, camera, settings);
        viewer.addSamples(64);
        viewer.setCamera(moved);
        assert(viewer.sampleCount() == 0);                   // 바꾸는 순간 누적이 지워짐
        assert(isAllBlack(viewer.image()));
        viewer.addSamples(64);
        ProgressiveRenderer freshMoved(scene, moved, settings);
        freshMoved.addSamples(64);
        assert(sameImageExact(viewer.image(), freshMoved.image()));   // 이전 카메라 샘플이 섞이지 않음
        assert(!sameImageExact(viewer.image(), once64Image(scene, camera, settings)));  // 실제로 다른 시점

        viewer.setCamera(camera);                            // 원래 카메라로 돌아오면 원래 결과
        viewer.addSamples(256);
        assert(sameImageExact(viewer.image(), reference));
    }

    // 10. setIntegratorSettings(): 모드·깊이를 바꾸면 리셋, 결과 = 그 설정으로 새로 만든 렌더러
    {
        RendererSettings shallow = settings;
        shallow.integrator.maxDepth = 2;
        shallow.integrator.rrDepth = 1;
        ProgressiveRenderer viewer(scene, camera, settings);
        viewer.addSamples(64);
        viewer.setIntegratorSettings(shallow.integrator);
        assert(viewer.sampleCount() == 0);
        assert(isAllBlack(viewer.image()));
        viewer.addSamples(64);
        assert(sameImageExact(viewer.image(), once64Image(scene, camera, shallow)));
        assert(!sameImageExact(viewer.image(), once64Image(scene, camera, settings)));  // 실제로 다른 설정

        RendererSettings direct = settings;
        direct.integrator.mode = RenderMode::Direct;
        viewer.setIntegratorSettings(direct.integrator);
        viewer.addSamples(64);
        assert(sameImageExact(viewer.image(), once64Image(scene, camera, direct)));

        viewer.setIntegratorSettings(settings.integrator);  // 원래 설정으로 돌아오면 원래 결과
        viewer.addSamples(256);
        assert(sameImageExact(viewer.image(), reference));
    }

    std::cout << "[pass] ProgressiveRenderer (split / uneven / partial / reset / threads / render() / setCamera / setIntegratorSettings)\n";
}

int main() {

#ifdef NDEBUG
    std::cerr << "Unit tests must be run in debug mode. \n";
    return 1;
#endif

    testVec3();
    testImageBasics();
    testRay();
    testCamera();
    testCameraLookAt();
    testSphere();
    testTriangle();
    testAabb();
    testMeshGen();
    testPfm();
    testBvhBuild();
    testBvhIntersect();
    testBvhPrimIndex();
    testRng();
    testObjLoader();
    testSampleUniformTriangle();
    testSceneLights();
    testSampleLight();
    testBvhOccluded();
    testSceneOccluded();
    testEvalBSDF();
    testEstimateDirectLight();
    testRadianceDirect();
    testFrame();
    testSampleCosineHemisphere();
    testSampleBSDF();
    testPathBSDF();
    testPdfLight();
    testPowerHeuristic();
    testPathMIS();
    testRussianRoulette();
    testReflect();
    testSampleConductor();
    testPathConductor();
    testFresnelDielectric();
    testRefract();
    testSampleDielectric();
    testCornellBoxWinding();
    testPathDielectric();
    testMTLLoader();
    testSceneLoader();
    testProgressiveRenderer();

    std::cout << "All unit tests passed.\n";

    bool ok = true;
    ok &= testGradient();
    ok &= testGrayRamp();
    ok &= testNaN();
    ok &= testRngImages();
    ok &= testTriangleSamplingImages();

    return ok ? 0 : 1;
}