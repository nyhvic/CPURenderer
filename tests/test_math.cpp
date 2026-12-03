// ===========================================================================
// renderer_tests — Vec3, Frame, PCG32
// assert based: run in Debug. Image outputs go to RENDERER_OUTPUT_DIR.
// ===========================================================================

#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

#include "math/vec3.h"
#include "image/image.h"
#include "util/rng.h"
#include "math/frame.h"

#include "test_util.h"
#include "tests.h"

// ---------------------------------------------------------------------------
// Vec3
// ---------------------------------------------------------------------------

// 생성자/기본값, operator[] 읽기·쓰기, 복합 대입, 이항 연산자,
// dot, cross(오른손 좌표계), length / lengthSquared / normalize, 별칭
void testVec3() {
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
void testRng() {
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
bool testRngImages() {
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

// 축 방향 / 거의 -z / 무작위 법선: 단위 길이, 서로 직교, 오른손 좌표계 (t × b = n), 왕복 변환
void testFrame() {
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

// ---------------------------------------------------------------------------
// luminance (BT.709)
// ---------------------------------------------------------------------------

// 흰색 = 1, 검정 = 0, 선형성, 계수 합 1, 초록 > 빨강 > 파랑, 음수 아님
void testLuminance() {
    assert(approx(luminance(Color(1.0, 1.0, 1.0)), 1.0));
    assert(luminance(Color(0.0, 0.0, 0.0)) == 0.0);

    // 회색 c는 밝기 c (조명 세기 스케일과 같은 단위)
    assert(approx(luminance(Color(3.5, 3.5, 3.5)), 3.5));

    // 각 원색의 가중치
    const double r = luminance(Color(1.0, 0.0, 0.0));
    const double g = luminance(Color(0.0, 1.0, 0.0));
    const double b = luminance(Color(0.0, 0.0, 1.0));
    assert(approx(r, 0.2126));
    assert(approx(g, 0.7152));
    assert(approx(b, 0.0722));
    assert(approx(r + g + b, 1.0));
    assert(g > r && r > b);

    // 선형: L(a*c1 + c2) = a*L(c1) + L(c2)
    const Color c1(0.3, 1.7, 0.2), c2(5.0, 0.1, 2.5);
    assert(approx(luminance(2.0 * c1 + c2), 2.0 * luminance(c1) + luminance(c2)));

    std::cout << "[pass] luminance\n";
}
