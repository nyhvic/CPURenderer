#include<iostream>
#include<limits>
#include<string>
#include<chrono>
#include"core/ray.h"
#include"core/camera.h"
#include"geometry/hit.h"
#include"geometry/sphere.h"
#include"geometry/triangle.h"
#include"image/image.h"
#include"geometry/mesh_gen.h"
#include"util/timer.h"
#include"util/rng.h"
#include"accel/bvh.h"

constexpr int kRenderWidth = 800;
constexpr int kRenderHeight = 450;
constexpr double kVFovDegrees = 90.0;
constexpr double kTMin = 1e-4;
constexpr double kTMax = std::numeric_limits<double>::infinity();
constexpr int kSamplesPerPixel = 32; //spp

static bool savePPM(const Image& image, const std::string& filename);
static bool savePPMPFM(const Image& image, const std::string& filename);
static bool renderScene();
static Color skyColor(const Ray& ray);
static Color normalToColor(const Vec3& normal);
static bool hitScene(const Ray& ray, const BVH& bvh, double tMin, double tMax, HitRecord& rec);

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

    std::vector<Triangle> triangles = {
		Triangle(Point3(-5, -0.5, 0), Point3(5, -0.5, 0),   Point3(5, -0.5, -10)), // floor triangle
		Triangle(Point3(-5, -0.5, 0), Point3(5, -0.5, -10), Point3(-5, -0.5, -10)), // floor triangle
		Triangle(Point3(-1, -0.5, -1.5), Point3(1, -0.5, -1.5), Point3(0, 0.5, -1.5)) // triangle in front of camera, behind of sphere
    };

    std::vector<Triangle> sphereMesh = makeUvSphereMesh(64, 32, 0.5, Point3(1.4, 0, -1.2));

    triangles.insert(triangles.end(), sphereMesh.begin(), sphereMesh.end());

    BVH bvh;
    { // BVH building block
        ScopedTimer timer("BVH build");
        bvh.build(triangles);
    }

    { // render block
        ScopedTimer timer("Render");
        for (int y = 0; y < kRenderHeight; ++y) {
            for (int x = 0; x < kRenderWidth; ++x) {
                // Render pixel (x, y)
                // Generate a ray from the camera through the pixel and compute the color x spp times and sum
                Color sum(0, 0, 0);

                for (int i = 0; i < kSamplesPerPixel; ++i) {
                    // pixel offset, without direction, only antialiasing
                    double u = rng.nextDouble();
                    double v = rng.nextDouble();
                    Ray ray = camera.generateRay(x + u, y + v); // generates ray at random position in pixel
                    HitRecord rec;

                    bool hit = hitScene(ray, bvh, kTMin, kTMax, rec);
                    sum += hit ? normalToColor(rec.normal) : skyColor(ray);
                }

                image.at(x, y) = sum / kSamplesPerPixel;
            }
        }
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

int main() {
    if (renderScene()) {
        return 0;
    }
    return 1;
}