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

    // Cornell box materials, copied from assets/CornellBox-Original.mtl (Kd → albedo, Ke → emission).
    // it will be changed when MTL loader is done
    struct MaterialEntry {
        const char* name;
        Color albedo;
        Color emission;
    };

    const MaterialEntry kCornellMaterials[] = {
        { "leftWall",  Color(0.63,  0.065, 0.05),  Color(0, 0, 0) },     // red
        { "rightWall", Color(0.14,  0.45,  0.091), Color(0, 0, 0) },     // green
        { "floor",     Color(0.725, 0.71,  0.68),  Color(0, 0, 0) },
        { "ceiling",   Color(0.725, 0.71,  0.68),  Color(0, 0, 0) },
        { "backWall",  Color(0.725, 0.71,  0.68),  Color(0, 0, 0) },
        { "shortBox",  Color(0.725, 0.71,  0.68),  Color(0, 0, 0) },
        { "tallBox",   Color(0.725, 0.71,  0.68),  Color(0, 0, 0) },
        { "light",     Color(0.78,  0.78,  0.78),  Color(17, 12, 4) },
    };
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
        for (const MaterialEntry& e : kCornellMaterials) {
            Material m;
            m.albedo = e.albedo;
            m.emission = e.emission;
            if (!scene.setMaterial(e.name, m)) {
                std::cerr << "material not found: " << e.name << '\n';
                return false;
            }
        }

        // temporary, for testing conductor, dielectric materials. be changed 
        Material mirror; mirror.type = MaterialType::Conductor; mirror.albedo = Color(0.9, 0.9, 0.9);
        scene.setMaterial("tallBox", mirror);
        Material glass; glass.type = MaterialType::Dielectric; glass.ior = 1.5;
        scene.setMaterial("shortBox", glass);

        scene.buildLights();
        std::cout << "lights : " << scene.lightCount() << " total area : " << scene.lightArea() << '\n';
    }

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