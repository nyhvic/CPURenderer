#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>

#include "image/image.h"
#include "math/vec3.h"

// ---------------------------------------------------------------------------
// 테스트 도구
// 주의: assert는 Debug 빌드에서만 동작 (Release는 NDEBUG로 전부 제거됨)
// ---------------------------------------------------------------------------
static bool approx(double a, double b, double eps = 1e-9) {
    return std::fabs(a - b) < eps;
}

static bool approx(Vec3 const& a, Vec3 const& b, double eps = 1e-9) {
    return approx(a.x, b.x, eps) && approx(a.y, b.y, eps) && approx(a.z, b.z, eps);
}

// ---------------------------------------------------------------------------
// Vec3 테스트
// ---------------------------------------------------------------------------
static void testVec3() {
    // 생성자 / 기본값
    {
        Vec3 v;
        assert(approx(v, Vec3(0, 0, 0)));   // 기본값 0 초기화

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
        Vec3 X(1, 0, 0), Y(0, 1, 0);
        assert(approx(dot(X, Y), 0));                          // 직교
        assert(approx(dot(Vec3(1, 2, 3), Vec3(4, 5, 6)), 32)); // 4 + 10 + 18
    }

    // cross — 오른손 좌표계 확인
    {
        Vec3 X(1, 0, 0), Y(0, 1, 0), Z(0, 0, 1);
        assert(approx(cross(X, Y), Z));
        assert(approx(cross(Y, Z), X));
        assert(approx(cross(Z, X), Y));
        assert(approx(cross(Y, X), -Z));                       // 반교환: a×b = -(b×a)

        Vec3 a(1, 2, 3), b(4, 5, 6);
        Vec3 c = cross(a, b);
        assert(approx(dot(c, a), 0) && approx(dot(c, b), 0));  // 결과는 두 벡터 모두에 수직
    }

    // length / normalize
    {
        Vec3 v(3, 4, 0);
        assert(approx(length_squared(v), 25));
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
}

// ---------------------------------------------------------------------------
// Image 테스트
// ---------------------------------------------------------------------------

// 크기는 일부러 정사각형이 아님 → 너비/높이를 뒤바꾸는 버그가 바로 드러남
constexpr int kTestWidth = 400;
constexpr int kTestHeight = 225;

// output/ 폴더에 저장하고 결과 출력
static bool save(Image const& image, std::string const& filename) {
    std::string path = std::string(RENDERER_OUTPUT_DIR) + "/" + filename;
    if (!writePPM(image, path)) {
        std::cerr << "Failed to write: " << path << "\n";
        return false;
    }
    std::cout << "Wrote: " << path << "\n";
    return true;
}

static void testImageBasics() {
    Image img(kTestWidth, kTestHeight);
    assert(img.getWidth() == kTestWidth && img.getHeight() == kTestHeight);
    assert(approx(img.at(0, 0), Color(0, 0, 0)));              // 기본값 검정

    img.at(kTestWidth - 1, kTestHeight - 1) = Color(1, 2, 3);  // non-const at 으로 쓰기
    Image const& cref = img;
    assert(approx(cref.at(kTestWidth - 1, kTestHeight - 1), Color(1, 2, 3)));  // const at 으로 읽기
}

// 테스트 1: 그라디언트 — 방향(인덱싱) 검증
// 기대: 왼쪽 위 검정 / 오른쪽 위 빨강 / 왼쪽 아래 초록 / 오른쪽 아래 노랑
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

// 테스트 2: 회색 계단 — 감마 검증
// 선형 값 0.0, 0.1, ..., 1.0 을 가로 11칸으로.
// 감마가 맞으면 밝기가 눈으로 보기에 대략 고르게 증가.
// (감마가 빠지거나 반대면 왼쪽 절반이 거의 까맣게 몰림)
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

// 테스트 3: NaN 표시 — 회색 배경 가운데 NaN 블록이 마젠타로 보여야 함
// (한 픽셀은 눈으로 찾기 힘들어서 작은 블록으로)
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

int main() {
    testVec3();
    std::cout << "All Vec3 tests passed.\n";

    testImageBasics();
    std::cout << "Image basics passed.\n";

    bool ok = true;
    ok &= testGradient();
    ok &= testGrayRamp();
    ok &= testNaN();

    return ok ? 0 : 1;
}