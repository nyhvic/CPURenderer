#include<iostream>
#include<string>
#include"core/camera.h"
#include"image/image.h"
#include"util/timer.h"
#include"scene/scene.h"
#include"render/renderer.h"
#include"scene/scene_loader.h"

namespace {
    // for camera, it will be changed 
    const Point3 kCameraFrom(0.0, 1.0, 3.5);
    const Point3 kCameraAt(0.0, 1.0, 0.0);
    const Vec3   kCameraUp(0, 1, 0);
    constexpr double kVFovDegrees = 45.0;
}

static bool savePPM(const Image& image, const std::string& filename);
static bool savePFM(const Image& image, const std::string& filename);

static bool savePPM(const Image& image, const std::string& filename) {
    std::string path = std::string(RENDERER_OUTPUT_DIR) + "/" + filename;
    if (!writePPM(image, path)) {
        std::cerr << "Failed to write : " << path << "\n";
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


int main() {
    RendererSettings settings;
    settings.width = 800;
    settings.height = 450;
    settings.samplesPerPixel = 256;
    settings.seed = 42;
    settings.threadCount = 0;
    settings.integrator.mode = RenderMode::Path;
    settings.integrator.maxDepth = 8;
    settings.integrator.rrDepth = 5;

    Scene scene;
    {   // scene loading block
        ScopedTimer timer("Load scene");    // OBJ + MTL + BVH build + lights
        const std::string assets = RENDERER_ASSET_DIR;
		const std::string sceneName = "/CornellBox-MirrorGlass";
        if (!loadScene(assets + "/CornellBox-Original.obj", assets + sceneName + ".mtl", scene)) return 1;
    }

    std::cout << "Triangles : " << scene.triangleCount() << "\nMaterials : ";
    for (int id = 0; id < scene.materialCount(); ++id) std::cout << scene.materialName(id) << " ";
    std::cout << "\nLights : " << scene.lightCount() << ", total area " << scene.lightArea() << "\n";


    Camera camera(kCameraFrom, kCameraAt, kCameraUp, kVFovDegrees, settings.width, settings.height);

    Image image(1, 1);
    {   // render block
        ScopedTimer timer("Render");
        image = render(scene, camera, settings);
    }

    bool ok = savePPM(image, "render.ppm");
    ok &= savePFM(image, "day23_mirrorglass_d8_256spp.pfm");

    return ok ? 0 : 1;
}