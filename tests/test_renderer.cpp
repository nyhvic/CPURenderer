// ===========================================================================
// renderer_tests — ProgressiveRenderer
// assert based: run in Debug. Image outputs go to RENDERER_OUTPUT_DIR.
// ===========================================================================

#include <cassert>
#include <cmath>
#include <iostream>
#include <string>

#include "math/vec3.h"
#include "image/image.h"
#include "core/camera.h"
#include "scene/scene.h"
#include "render/integrator.h"
#include "scene/scene_loader.h"
#include "render/renderer.h"

#include "test_util.h"
#include "tests.h"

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

void testProgressiveRenderer() {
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
