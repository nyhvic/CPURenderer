// ===========================================================================
// renderer_tests — Lambertian, conductor, dielectric BSDFs
// assert based: run in Debug. Image outputs go to RENDERER_OUTPUT_DIR.
// ===========================================================================

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>

#include "math/vec3.h"
#include "util/rng.h"
#include "scene/scene.h"
#include "render/bsdf.h"
#include "render/integrator.h"
#include "math/frame.h"

#include "test_util.h"
#include "tests.h"

// ---------------------------------------------------------------------------
// BSDF / Direct lighting
// ---------------------------------------------------------------------------

// 값 / 반쪽 검사 / 에너지 보존 (∫ f cosθ dω = albedo)
void testEvalBSDF() {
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

// 무효 (wo 가 뒤쪽) / 샘플마다: 단위·n 쪽 반구, pdf = cos/π = pdfBSDF, f = albedo/π, 가중치 = albedo /
// 월드 방향 평균 = (2/3)·n (Frame 변환 방향 확인) / pdfBSDF 의 반쪽 검사
void testSampleBSDF() {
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
// Conductor (perfect mirror)
// ---------------------------------------------------------------------------

// 길이 유지 / 입사각 = 반사각 / 한 평면 / wo + wr ∥ n / 두 번 반사 = 원래
void testReflect() {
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
void testSampleConductor() {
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

// ---------------------------------------------------------------------------
// Dielectric (smooth glass)
// ---------------------------------------------------------------------------

// 정면 / 60° / Brewster / 스치는 각 / 임계각 / 가역성 / 범위
void testFresnelDielectric() {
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
void testRefract() {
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
void testSampleDielectric() {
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
