// ===========================================================================
// renderer_tests — triangle / cosine hemisphere sampling, power heuristic
// assert based: run in Debug. Image outputs go to RENDERER_OUTPUT_DIR.
// ===========================================================================

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "math/vec3.h"
#include "image/image.h"
#include "geometry/triangle.h"
#include "util/rng.h"
#include "sampling/sampling.h"

#include "test_util.h"
#include "tests.h"

// area / 꼭짓점 대응 / 평면·내부 / 평균 = 무게중심 / 중점 분할 4칸 균등 (√ 빠지면 꼭짓점 칸에 몰림)
void testSampleUniformTriangle() {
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
bool testTriangleSamplingImages() {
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

// 끝값 / 단위 길이·위쪽 반구 / cos²θ 균등 (카이제곱) / φ 균등 / E[cosθ] = 2/3 / pdf 적분 = 1
void testSampleCosineHemisphere() {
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

// ---------------------------------------------------------------------------
// power heuristic
// ---------------------------------------------------------------------------

// 값 / 끝값 / 둘 다 0 / 합 = 1 / 단조성
void testPowerHeuristic() {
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
