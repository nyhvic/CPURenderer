// ===========================================================================
// renderer_tests — direct lighting, path tracing (BSDF / MIS / RR), mirror and glass paths
// assert based: run in Debug. Image outputs go to RENDERER_OUTPUT_DIR.
// ===========================================================================

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <utility>

#include "math/vec3.h"
#include "core/ray.h"
#include "geometry/hit.h"
#include "geometry/triangle.h"
#include "util/rng.h"
#include "scene/obj_loader.h"
#include "scene/scene.h"
#include "render/bsdf.h"
#include "render/integrator.h"

#include "test_util.h"
#include "tests.h"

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
    for (int i = 0; i < kN; ++i) sum += estimateDirectLight(scene, x, n, n, wo, m, rng, false);
    Color mean = sum / kN;
    std::cout << "  " << label << ": NEE (" << mean.x << ", " << mean.y << ", " << mean.z
        << "), exact (" << expected.x << ", " << expected.y << ", " << expected.z << ")\n";
    for (int c = 0; c < 3; ++c) {
        assert(expected[c] > 0.0);
        assert(std::fabs(mean[c] - expected[c]) / expected[c] < 0.01);
    }
}

// 가려짐 없는 두 광원 / blocker 가 일부를 가림 / 표면 뒤쪽 wo / 광원이 표면 아래쪽 반구
void testEstimateDirectLight() {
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
            assert(isBlack(estimateDirectLight(scene, Point3(0.5, 0, 0.5), n, n, -wo, floor, rng, false)));
        }
    }

    // 광원이 표면 아래쪽 반구에 있는 경우 (n = -y) → 항상 0
    {
        PCG32 rng(51, 0);
        for (int i = 0; i < 1000; ++i) {
            assert(isBlack(estimateDirectLight(scene, Point3(0.5, 0, 0.5), Vec3(0, -1, 0), Vec3(0, -1, 0), Vec3(0, -1, 0), floor, rng, false)));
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
void testRadianceDirect() {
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

// OBJ 텍스트의 v 줄 좌표에 scale 을 곱함 (스케일 불변 테스트용)
static std::string scaleObjVertices(const std::string& text, double scale) {
    std::istringstream in(text);
    std::ostringstream out;
    out.precision(17);
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string tag;
        ls >> tag;
        double x = 0, y = 0, z = 0;
        if (tag == "v" && (ls >> x >> y >> z)) out << "v " << x * scale << " " << y * scale << " " << z * scale << "\n";
        else out << line << "\n";
    }
    return out.str();
}

static Scene makeFurnaceScene(const Color& albedo, const Color& emission, double scale = 1.0) {
    ObjMesh mesh;
    assert(loadObjString(scaleObjVertices(kFurnaceObj, scale), mesh));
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
void testPathBSDF() {
    IntegratorSettings path;
    path.mode = RenderMode::PathBSDF;

    // 퍼니스: 안쪽 어디서 어느 방향을 봐도 L = L_e · Σ_{k=0..D} a^k  (샘플마다 정확히)
    {
        const Color albedo(0.5, 0.7, 0.9);
        const Color emission(1.0, 2.0, 0.5);
        Scene furnace = makeFurnaceScene(albedo, emission);

        // Day 16~26: 모서리 바로 옆(< kTMin)에서 튕기면 옆 면 교차가 무시되어 상자 밖으로 샜음 (1399 / 1400).
        // Day 27 레이 출발점 오프셋 이후: 모든 레이가 정확해야 함.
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
        assert(exact == total);
    }

    // 스케일 불변: 같은 퍼니스를 ×1e-3, ×1e3 으로 → 여전히 모든 레이가 정확
    // (고정 kTMin 1e-4 였다면 ×1e-3 상자(폭 2e-3)에서 가까운 벽을 놓침)
    for (double scale : {1e-3, 1e3}) {
        const Color albedo(0.5, 0.7, 0.9);
        const Color emission(1.0, 2.0, 0.5);
        Scene furnace = makeFurnaceScene(albedo, emission, scale);
        PCG32 rng(92, 0);
        path.maxDepth = 6;
        Color expected(0.0), ak(1.0);
        for (int k = 0; k <= 6; ++k) {
            expected += emission * ak;
            ak = ak * albedo;
        }
        int exact = 0;
        for (int i = 0; i < 500; ++i) {
            Point3 origin(rng.nextDouble() * 1.6 - 0.8, rng.nextDouble() * 1.6 - 0.8, rng.nextDouble() * 1.6 - 0.8);
            const Vec3 d = randomUnitVector(rng);
            const Color L = radiance(furnace, Ray(origin * scale, d), rng, path);
            if (approx(L, expected, 1e-9)) ++exact;
        }
        std::cout << "  furnace x" << scale << ": exact " << exact << " / 500 rays (maxDepth 6)\n";
        assert(exact == 500);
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
void testPathMIS() {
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
        for (int i = 0; i < kN; ++i) sumMIS += estimateDirectLight(scene, x, n, n, wo, floor, rng, true);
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
void testRussianRoulette() {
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
void testPathConductor() {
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
        assert(exact == total);                                       // Day 27 오프셋 이후 모서리 누수 없음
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
void testPathDielectric() {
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
                if (furnace.intersect(Ray(o, d), 0.0, kInf, rec) &&
                    furnace.materialName(furnace.materialID(rec)) == "glass")
                    ++enteredGlass;
            }
        }
        std::cout << "  " << (mode == RenderMode::Path ? "Path    " : "PathBSDF")
            << ": outside exact " << outsideExact << " / " << outsideTotal
            << " (" << enteredGlass << " hit the glass), inside exact " << insideExact << " / " << insideTotal
            << " (" << trapped << " trapped by total internal reflection, skipped)\n";
        assert(enteredGlass > 100);                                           // 유리를 지나는 레이가 충분히 있어야 의미 있음
        assert(outsideExact == outsideTotal);                                 // Day 27 오프셋 이후 모두 정확
        assert(insideExact == insideTotal);                                   // 1/η² 빠지면 L_e, η 뒤집히면 L_e / η^4 → 실패
    }
    std::cout << "[pass] Path tracing with dielectric\n";
}

// ---------------------------------------------------------------------------
// Shading normals (Day 27): vn = 면 법선이면 결과 그대로 / 기울인 정점 법선으로 빛이 새지 않음 / 부드러운 구 퍼니스
// ---------------------------------------------------------------------------

// 면마다 자기 면 법선을 vn 으로 붙인 OBJ (같은 기하, 같은 결과여야 함)
static std::string withFaceNormals(const std::string& text) {
    std::istringstream in(text);
    std::ostringstream out;
    out.precision(17);
    std::vector<Point3> v;
    std::string line;
    int vnCount = 0;
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string tag;
        ls >> tag;
        if (tag == "v") {
            double x, y, z;
            ls >> x >> y >> z;
            v.emplace_back(x, y, z);
            out << line << "\n";
        } else if (tag == "f") {
            std::vector<int> idx;
            int k;
            while (ls >> k) idx.push_back(k - 1);
            const Vec3 n = normalize(cross(v[idx[1]] - v[idx[0]], v[idx[2]] - v[idx[0]]));
            out << "vn " << n.x << " " << n.y << " " << n.z << "\nf";
            ++vnCount;
            for (int i : idx) out << " " << i + 1 << "//" << vnCount;
            out << "\n";
        } else {
            out << line << "\n";
        }
    }
    return out.str();
}

// 안쪽을 향한(감기 방향·vn 모두 중심 쪽) UV 구: 안에서 보면 앞면 → 퍼니스용
static std::string smoothSphereInward(int nu, int nv, double radius) {
    std::ostringstream out;
    out.precision(17);
    auto vertexAt = [&](int i, int j) {                                     // i: 경도 0..nu-1, j: 위도 0..nv
        const double phi = 2.0 * kPi * i / nu, theta = kPi * j / nv;
        return Point3(std::sin(theta) * std::cos(phi), std::cos(theta), std::sin(theta) * std::sin(phi)) * radius;
    };
    for (int j = 0; j <= nv; ++j)
        for (int i = 0; i < nu; ++i) {
            const Point3 p = vertexAt(i, j);
            out << "v " << p.x << " " << p.y << " " << p.z << "\n";
            const Vec3 n = -normalize(p);                                   // 안쪽
            out << "vn " << n.x << " " << n.y << " " << n.z << "\n";
        }
    out << "usemtl wall\n";
    auto id = [&](int i, int j) { return j * nu + (i % nu) + 1; };
    auto tri = [&](int a, int b, int c) {
        // 감기 방향이 중심을 향하도록 (안쪽 법선)
        const auto P = [&](int k) { const int j = (k - 1) / nu, i = (k - 1) % nu; return vertexAt(i, j); };
        const Vec3 n = cross(P(b) - P(a), P(c) - P(a));
        const Point3 centroid = (P(a) + P(b) + P(c)) / 3.0;
        if (dot(n, centroid) > 0) std::swap(b, c);
        out << "f " << a << "//" << a << " " << b << "//" << b << " " << c << "//" << c << "\n";
    };
    for (int j = 0; j < nv; ++j)
        for (int i = 0; i < nu; ++i) {
            const int a = id(i, j), b = id(i + 1, j), c = id(i + 1, j + 1), d = id(i, j + 1);
            if (j != 0) tri(a, b, c);                                       // 극에서는 겹친 정점 → 삼각형 하나만
            if (j != nv - 1) tri(a, c, d);
        }
    return out.str();
}

void testShadingNormals() {
    // 1. vn = 면 법선인 퍼니스: 모든 레이가 정확 (vn 경로가 타도 결과는 평평한 법선과 같음)
    {
        ObjMesh mesh;
        assert(loadObjString(withFaceNormals(kFurnaceObj), mesh));
        for (const TriangleNormals& t : mesh.normals) assert(t.valid);
        Scene furnace;
        assert(furnace.build(std::move(mesh)));
        const Color albedo(0.5, 0.7, 0.9), emission(1.0, 2.0, 0.5);
        Material wall;
        wall.albedo = albedo;
        wall.emission = emission;
        assert(furnace.setMaterial("wall", wall));
        furnace.buildLights();

        for (RenderMode mode : {RenderMode::PathBSDF, RenderMode::Path}) {
            IntegratorSettings path;
            path.mode = mode;
            path.maxDepth = 5;
            path.rrDepth = 100;
            Color expected(0.0), ak(1.0);
            for (int k = 0; k <= 5; ++k) { expected += emission * ak; ak = ak * albedo; }
            PCG32 rng(274, 0);
            int exact = 0;
            for (int i = 0; i < 400; ++i) {
                const Point3 o(rng.nextDouble() * 1.6 - 0.8, rng.nextDouble() * 1.6 - 0.8, rng.nextDouble() * 1.6 - 0.8);
                const Color L = radiance(furnace, Ray(o, randomUnitVector(rng)), rng, path);
                if (mode == RenderMode::PathBSDF && approx(L, expected, 1e-9)) ++exact;
                if (mode == RenderMode::Path) assert(maxComponent(L) < maxComponent(expected) * 10.0);   // MIS: 레이별 정확값 아님
            }
            if (mode == RenderMode::PathBSDF) {
                std::cout << "  furnace with vn = face normals: exact " << exact << " / 400 rays (PathBSDF)\n";
                assert(exact == 400);
            }
        }
    }

    // 2. 빛샘 없음: 바닥(기하 법선 +y)의 정점 법선을 60° 기울이고, 바닥 아래에 위를 향한 광원.
    //    위에서 보면 바닥을 뚫지 않는 한 광원에 닿을 길이 없음 → 모든 모드에서 정확히 0.
    //    (기하 법선 검사가 없으면: 기울어진 법선 기준 "위" 방향 중 일부가 실제로는 바닥 아래 → 광원이 보임)
    {
        const double s60 = std::sin(kPi / 3.0), c60 = std::cos(kPi / 3.0);
        std::ostringstream obj;
        obj << "v -2 0 -2\nv 2 0 -2\nv 2 0 2\nv -2 0 2\n"
            << "v -10 -1 -10\nv 10 -1 -10\nv 10 -1 10\nv -10 -1 10\n"
            << "vn " << s60 << " " << c60 << " 0\n"
            << "usemtl floor\nf 1//1 4//1 3//1 2//1\n"                     // 기하 법선 +y, 정점 법선 (sin60, cos60, 0)
            << "usemtl light\nf 5 8 7 6\n";                                 // y = -1, 위(+y)로 방출
        ObjMesh mesh;
        assert(loadObjString(obj.str(), mesh));
        Scene scene;
        assert(scene.build(std::move(mesh)));
        Material floor, light;
        floor.albedo = Color(0.9, 0.9, 0.9);
        light.emission = Color(5.0, 5.0, 5.0);
        assert(scene.setMaterial("floor", floor));
        assert(scene.setMaterial("light", light));
        scene.buildLights();
        assert(scene.lightCount() == 2);

        PCG32 rng(275, 0);
        for (RenderMode mode : {RenderMode::Direct, RenderMode::PathBSDF, RenderMode::Path}) {
            IntegratorSettings settings;
            settings.mode = mode;
            settings.maxDepth = 3;
            settings.rrDepth = 100;
            for (int i = 0; i < 4000; ++i) {
                const Point3 target(rng.nextDouble() * 3.6 - 1.8, 0.0, rng.nextDouble() * 3.6 - 1.8);
                const Point3 eye(rng.nextDouble() * 4.0 - 2.0, 0.05 + rng.nextDouble() * 2.0, rng.nextDouble() * 4.0 - 2.0);
                const Color L = radiance(scene, Ray(eye, normalize(target - eye)), rng, settings);
                assert(isBlack(L));
            }
        }
        // NEE 직접: 광원이 실제 면 아래 → 0 (기울어진 법선 기준 cos 는 양수일 수 있음)
        const Vec3 ng(0, 1, 0), ns(s60, c60, 0);
        for (int i = 0; i < 2000; ++i)
            assert(isBlack(estimateDirectLight(scene, Point3(0.3, 0.0, -0.2), ng, ns, normalize(Vec3(0.2, 1.0, 0.1)), floor, rng, false)));
    }

    // 3. 부드러운 구 퍼니스 (안쪽 법선, 32x16): 에너지는 정확값을 넘지 않고, 버려지는 샘플 때문에 조금만 줄어듦
    {
        ObjMesh mesh;
        assert(loadObjString(smoothSphereInward(32, 16, 1.0), mesh));
        Scene sphere;
        assert(sphere.build(std::move(mesh)));
        const Color albedo(0.6, 0.6, 0.6), emission(1.0, 1.0, 1.0);
        Material wall;
        wall.albedo = albedo;
        wall.emission = emission;
        assert(sphere.setMaterial("wall", wall));
        sphere.buildLights();

        IntegratorSettings path;
        path.mode = RenderMode::PathBSDF;
        path.maxDepth = 6;
        path.rrDepth = 100;
        Color expected(0.0), ak(1.0);
        for (int k = 0; k <= 6; ++k) { expected += emission * ak; ak = ak * albedo; }
        PCG32 rng(276, 0);
        double sum = 0.0;
        constexpr int kN = 4000;
        for (int i = 0; i < kN; ++i) {
            const Point3 o = randomUnitVector(rng) * (0.8 * rng.nextDouble());
            const Color L = radiance(sphere, Ray(o, randomUnitVector(rng)), rng, path);
            assert(L.x <= expected.x + 1e-9);                                // 에너지 증가 금지
            sum += L.x;
        }
        const double ratio = sum / kN / expected.x;
        std::cout << "  smooth sphere furnace: mean / exact = " << ratio << " (energy lost only by rejected samples)\n";
        assert(ratio > 0.97 && ratio <= 1.0 + 1e-12);
    }

    std::cout << "[pass] shading normals (face vn = flat, no light leak, smooth sphere furnace)\n";
}

