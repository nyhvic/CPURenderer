#include<iostream>
#include<string>
#include<utility>
#include"core/camera.h"
#include"image/image.h"
#include"util/timer.h"
#include"scene/obj_loader.h"
#include"scene/scene.h"
#include"scene/material.h"
#include"render/renderer.h"

namespace {
    // for camera, it will be changed
    const Point3 kCameraFrom(0.0, 1.0, 3.5);
    const Point3 kCameraAt(0.0, 1.0, 0.0);
    const Vec3   kCameraUp(0, 1, 0);
    constexpr double kVFovDegrees = 45.0;
}

static bool savePPM(const Image& image, const std::string& filename);
static bool savePFM(const Image& image, const std::string& filename);
static bool loadCornellBox(Scene& scene);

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

static bool loadCornellBox(Scene& scene) {
    ObjMesh mesh;
    { // obj loading block
        ScopedTimer timer("Load OBJ");
        if (!loadOBJ(std::string(RENDERER_ASSET_DIR) + "/CornellBox-Original.obj", mesh))return false;
    }

    std::cout << "Triangles : " << mesh.triangles.size() << '\n';
    std::cout << "Materials : ";
    for (const auto& material : mesh.materialNames) { std::cout << material << " "; }
    std::cout << '\n';


    { // Scene building block
        ScopedTimer timer("Scene build");
        if (!scene.build(std::move(mesh)))return false;

        // temporary, be changed when mtl loading is done
        Material light;
        light.emission = Color(17, 12, 4);
        if (!scene.setMaterial("light", light)) {
            std::cerr << "material not found : light" << '\n';
            return false;
        }

        scene.buildLights();
        std::cout << "lights : " << scene.lightCount() << " total area : " << scene.lightArea() << '\n';
    }

    return true;
}


int main() {
    RendererSettings settings;
    settings.width = 800;
    settings.height = 450;
    settings.samplesPerPixel = 64;
    settings.seed = 42;
    settings.threadCount = 0;
    settings.mode = RenderMode::Visibility;

    Scene scene;
    if(!loadCornellBox(scene))return 1;

    Camera camera(kCameraFrom, kCameraAt, kCameraUp, kVFovDegrees, settings.width, settings.height);

    Image image(1, 1);
    {   // render block
        ScopedTimer timer("Render");
        image = render(scene, camera, settings);
    }

    bool ok = savePPM(image, "render.ppm");
    ok &= savePFM(image, "render.pfm");

    return ok ? 0 : 1;
}