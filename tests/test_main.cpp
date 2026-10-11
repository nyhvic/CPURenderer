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

#include "math/vec3.h"
#include "image/image.h"
#include "core/ray.h"
#include "core/camera.h"
#include "geometry/hit.h"
#include "geometry/sphere.h"
#include "geometry/triangle.h"
#include "geometry/mesh_gen.h"
#include "accel/aabb.h"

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
static bool save(Image const& image, std::string const& filename) {
    std::string path = std::string(RENDERER_OUTPUT_DIR) + "/" + filename;
    if (!writePPM(image, path)) {
        std::cerr << "Failed to write: " << path << "\n";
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
    return save(img, "gradient.ppm");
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
    return save(img, "gray_ramp.ppm");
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

    return save(img, "nan_test.ppm");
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
            return box.intersectBranchless(ray, inverseDirection(ray), tMin, tMax);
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
        assert(flat.intersectBranchlessWithTernary(down, inverseDirection(down), 1e-4, kInf));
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

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
int main() {
    testVec3();
    testImageBasics();
    testRay();
    testCamera();
    testSphere();
    testTriangle();
    testAabb();
    testMeshGen();
    std::cout << "All unit tests passed.\n";

    bool ok = true;
    ok &= testGradient();
    ok &= testGrayRamp();
    ok &= testNaN();

    return ok ? 0 : 1;
}