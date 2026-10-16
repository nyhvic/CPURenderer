#include<iostream>
#include<limits>
#include<string>
#include<atomic>
#include<thread>
#include"core/ray.h"
#include"core/camera.h"
#include"geometry/hit.h"
#include"geometry/triangle.h"
#include"image/image.h"
#include"geometry/mesh_gen.h"
#include"util/timer.h"
#include"util/rng.h"
#include"accel/bvh.h"
#include"scene/obj_loader.h"

constexpr int kRenderWidth = 800;
constexpr int kRenderHeight = 450;
constexpr double kVFovDegrees = 90.0;
constexpr double kTMin = 1e-4;
constexpr double kTMax = std::numeric_limits<double>::infinity();
constexpr int kSamplesPerPixel = 32; //spp
constexpr uint64_t kSeed = 42;
constexpr unsigned kThreadCount = 9;

static bool savePPM(const Image& image, const std::string& filename);
static bool savePFM(const Image& image, const std::string& filename);
static bool renderScene();
static Color skyColor(const Ray& ray);
static Color normalToColor(const Vec3& normal);
static bool hitScene(const Ray& ray, const BVH& bvh, double tMin, double tMax, HitRecord& rec);
static Color renderPixel(int x, int y, const Camera& camera, const BVH& bvh, PCG32& rng);
static void renderRows(Image& image, const Camera& camera, const BVH& bvh, std::atomic<int>& nextRow);
static unsigned resolveThreadCount(unsigned requested);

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
	Camera camera(kVFovDegrees, kRenderWidth, kRenderHeight);
    PCG32 rng(42);

    ObjMesh mesh;
    { // obj loading block
        ScopedTimer timer("Load OBJ");
        loadOBJ(std::string(RENDERER_ASSET_DIR) + "/CornellBox-Original.obj", mesh);
    }

    std::cout << "Triangles : " << mesh.triangles.size() << '\n';
    std::cout << "Materials : ";
    for (auto material : mesh.materialNames) { std::cout << material << " "; }
    std::cout << '\n';

    // temporary, add camera movement in day 12
    const Vec3 offset(0, -1, -3.5);

    for (Triangle& triangle : mesh.triangles) { 
        triangle.v0 += offset;
        triangle.v1 += offset;
        triangle.v2 += offset;
    }

    BVH bvh;
    { // BVH building block
        ScopedTimer timer("BVH build");
        bvh.build(mesh.triangles);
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
                std::cref(bvh), std::ref(nextRow));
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

static bool hitScene(const Ray& ray, const BVH& bvh, double tMin, double tMax, HitRecord& rec) {
    // sphere didn't use bvh, so removed sphere handling, this project will not use sphere intersection, use mesh
    // if it is needed, TODO : implement bvh for sphere  
    // idk why it uses separate function
    return bvh.intersect(ray, tMin, tMax, rec);
}

static Color renderPixel(int x, int y, const Camera& camera, const BVH& bvh, PCG32& rng) {
    Color sum(0, 0, 0);

    for (int i = 0; i < kSamplesPerPixel; ++i) {
        // random position inside pixel, only antialiasing
        double u = rng.nextDouble();
        double v = rng.nextDouble();
        Ray ray = camera.generateRay(x + u, y + v); // generates ray at random position in pixel
        HitRecord rec;

        bool hit = hitScene(ray, bvh, kTMin, kTMax, rec);
        sum += hit ? normalToColor(rec.normal) : skyColor(ray);
    }
    return sum / kSamplesPerPixel;
}

static void renderRows(Image& image, const Camera& camera, const BVH& bvh, std::atomic<int>& nextRow) {
    while (true) {
        int y = nextRow.fetch_add(1);
        if (y >= kRenderHeight)return;
        for (int x = 0; x < kRenderWidth; ++x) {
            PCG32 rng(kSeed, static_cast<uint64_t>(y) * kRenderWidth + x);
            image.at(x, y) = renderPixel(x, y, camera, bvh, rng);
        }
    }
}

static unsigned resolveThreadCount(unsigned requested) {
    if (requested > 0) return requested;
    return std::thread::hardware_concurrency();
}

int main() {
    if (renderScene()) {
        return 0;
    }
    return 1;
}