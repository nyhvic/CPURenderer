#include<iostream>
#include<limits>
#include<string>
#include<atomic>
#include<thread>
#include"core/ray.h"
#include"core/camera.h"
#include"geometry/hit.h"
#include"image/image.h"
#include"util/timer.h"
#include"util/rng.h"
#include"scene/obj_loader.h"
#include"scene/scene.h"
#include"scene/material.h"

constexpr int kRenderWidth = 800;
constexpr int kRenderHeight = 450;
constexpr double kVFovDegrees = 45.0;
constexpr double kTMin = 1e-4;
constexpr double kTMax = std::numeric_limits<double>::infinity();
constexpr int kSamplesPerPixel = 64; //spp
constexpr uint64_t kSeed = 42;
constexpr unsigned kThreadCount = 9;
constexpr double kShadowEpsilon = 1e-12;

enum class DebugView { Normal, MaterialId, Visibility };
constexpr DebugView kDebugView = DebugView::Visibility;

static bool savePPM(const Image& image, const std::string& filename);
static bool savePFM(const Image& image, const std::string& filename);
static bool renderScene();
static Color skyColor(const Ray& ray);
static Color normalToColor(const Vec3& normal);
static Color renderPixel(int x, int y, const Camera& camera, const Scene& scene, PCG32& rng);
static void renderRows(Image& image, const Camera& camera, const Scene& scene, std::atomic<int>& nextRow);
static unsigned resolveThreadCount(unsigned requested);
static Color materialColor(int id);

static bool savePPM(Image const& image, std::string const& filename) {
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

static bool renderScene() {
	Image image(kRenderWidth, kRenderHeight);
    Point3 origin{ 0,1.0,3.5 };
    Point3 lookAt{ 0,1.0,0 };
    Vec3 up{ 0,1.0,0 };
    Camera camera(origin, lookAt, up, kVFovDegrees, kRenderWidth, kRenderHeight);
    PCG32 rng(42);

    ObjMesh mesh;
    { // obj loading block
        ScopedTimer timer("Load OBJ");
        if (!loadOBJ(std::string(RENDERER_ASSET_DIR) + "/CornellBox-Original.obj", mesh))return false;
    }

    std::cout << "Triangles : " << mesh.triangles.size() << '\n';
    std::cout << "Materials : ";
    for (auto material : mesh.materialNames) { std::cout << material << " "; }
    std::cout << '\n';


    Scene scene;
    { // Scene building block
        ScopedTimer timer("Scene build");
        if (!scene.build(std::move(mesh)))return false;

        // temporal, be changed when mtl loading is done
        Material light;
        light.emission = Color(17, 12, 4);
        if (!scene.setMaterial("light", light)) {
            std::cerr << "material not found : light";
            return false;
        }

        scene.buildLights();
        std::cout << "lights : " << scene.lightCount() << " total area : " << scene.lightArea() << '\n';
    }

    { // render block
        ScopedTimer timer("Render");
        // Render pixel (x, y)
        // Generate a ray from the camera through the pixel and compute the color x spp times and sum
        // each thread render a single row
        unsigned threadCount = resolveThreadCount(kThreadCount);
        std::cout << "threads: " << threadCount << '\n';
        std::atomic<int> nextRow{ 0 };
        std::vector<std::thread> threads;
        threads.reserve(threadCount);
        for (unsigned i = 0; i < threadCount; ++i) {
            threads.emplace_back(renderRows, std::ref(image), std::cref(camera),
                std::cref(scene), std::ref(nextRow));
        }
        for (std::thread& t : threads) t.join();
    }

    bool good = true;
    good &= savePPM(image, "render.ppm");
    good &= savePFM(image, "render.pfm");
    return good;
}

static Color skyColor(const Ray& ray) {
	double s = 0.5 * (ray.direction.y + 1.0);
	return (1.0 - s) * Color(1.0, 1.0, 1.0) + s * Color(0.5, 0.7, 1.0);
}

static Color normalToColor(const Vec3& normal) {
	// just to see sphere's normal, and map to RGB color
	return 0.5 * (normal + Color(1, 1, 1));
}

static Color renderPixel(int x, int y, const Camera& camera, const Scene& scene, PCG32& rng) {
    Color sum(0, 0, 0);

    for (int i = 0; i < kSamplesPerPixel; ++i) {
        // random position inside pixel, only antialiasing
        double u = rng.nextDouble();
        double v = rng.nextDouble();
        Ray ray = camera.generateRay(x + u, y + v); // generates ray at random position in pixel
        HitRecord rec;

        bool hit = scene.intersect(ray, kTMin, kTMax, rec);
        if constexpr (kDebugView == DebugView::Normal) {
            sum += hit ? normalToColor(rec.normal) : skyColor(ray);
        }
        else if constexpr (kDebugView == DebugView::MaterialId) {
            sum += hit ? materialColor(scene.materialID(rec)) : skyColor(ray);
        }
        else if constexpr (kDebugView == DebugView::Visibility) {
            if (!hit)continue;
            const Point3 x = rec.hitPoint;
            const Color& em = scene.material(scene.materialID(rec)).emission;
            if (em.x > 0 || em.y > 0 || em.z > 0) { sum += Color(1, 1, 1); continue; }
            Vec3 n = rec.normal;
            if (dot(n, ray.direction) > 0) n = -n;
            LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            if (s.pdfSolidAngle <= 0 || dot(n, s.wi) <= 0 || scene.occluded(Ray(x,s.wi), kTMin, s.distance * (1 - kShadowEpsilon))) continue;
            sum += Color(1, 1, 1);
        }
    }
    return sum / kSamplesPerPixel;
}

static void renderRows(Image& image, const Camera& camera, const Scene& scene, std::atomic<int>& nextRow) {
    while (true) {
        int y = nextRow.fetch_add(1);
        if (y >= kRenderHeight)return;
        for (int x = 0; x < kRenderWidth; ++x) {
            PCG32 rng(kSeed, static_cast<uint64_t>(y) * kRenderWidth + x);
            image.at(x, y) = renderPixel(x, y, camera, scene, rng);
        }
    }
}

static unsigned resolveThreadCount(unsigned requested) {
    if (requested > 0) return requested;
    return std::thread::hardware_concurrency();
}

static Color materialColor(int id) {
    static const Color kPalette[] = {
        Color(0.90, 0.10, 0.10),   // red
        Color(0.10, 0.80, 0.10),   // green
        Color(0.15, 0.30, 0.95),   // blue
        Color(0.95, 0.85, 0.10),   // yellow
        Color(0.10, 0.85, 0.85),   // cyan
        Color(0.90, 0.15, 0.85),   // magenta
        Color(1.00, 0.50, 0.05),   // orange
        Color(0.55, 0.25, 0.85),   // purple
        Color(0.95, 0.95, 0.95),   // white
        Color(0.50, 0.50, 0.50),   // gray
    };
    constexpr int kPaletteSize = static_cast<int>(sizeof(kPalette) / sizeof(kPalette[0]));

    if (id < 0) return Color(0, 0, 0);        // invalid id → black
    return kPalette[id % kPaletteSize];
}

int main() {
    if (renderScene()) {
        return 0;
    }
    return 1;
}