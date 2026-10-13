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
#include"accel/bvh.h"

constexpr int kRenderWidth = 400;
constexpr int kRenderHeight = 225;
constexpr double kVFovDegrees = 90.0;
constexpr double kTMin = 1e-4;
constexpr double kTMax = std::numeric_limits<double>::infinity();

static bool save(Image const& image, std::string const& filename);
static bool renderScene();
static Color skyColor(const Ray& ray);
static Color normalToColor(const Vec3& normal);
static bool hitScene(const Ray& ray, const BVH& bvh, double tMin, double tMax, HitRecord& rec);

static bool save(Image const& image, std::string const& filename) {
    std::string path = std::string(RENDERER_OUTPUT_DIR) + "/" + filename;
    if (!writePPM(image, path)) {
        std::cerr << "Failed to write: " << path << "\n";
        return false;
    }
    std::cout << "Wrote: " << path << "\n";
    return true;
}

static bool renderScene() {
	Image image(kRenderWidth, kRenderHeight);
	Camera camera(kVFovDegrees, kRenderWidth, kRenderHeight);

    std::vector<Triangle> triangles = {
		Triangle(Point3(-5, -0.5, 0), Point3(5, -0.5, 0),   Point3(5, -0.5, -10)), // floor triangle
		Triangle(Point3(-5, -0.5, 0), Point3(5, -0.5, -10), Point3(-5, -0.5, -10)), // floor triangle
		Triangle(Point3(-1, -0.5, -1.5), Point3(1, -0.5, -1.5), Point3(0, 0.5, -1.5)) // triangle in front of camera, behind of sphere
    };

	//std::vector<Triangle> sphereMesh = makeUvSphereMesh(32, 16, 0.5, Point3(1.4, 0, -1.2)); // UV sphere mesh test-0
    std::vector<Triangle> sphereMesh = makeUvSphereMesh(64, 32, 0.5, Point3(1.4, 0, -1.2)); // UV sphere mesh test-1
    //std::vector<Triangle> sphereMesh = makeUvSphereMesh(128, 64, 0.5, Point3(1.4, 0, -1.2)); // UV sphere mesh test-2

    triangles.insert(triangles.end(), sphereMesh.begin(), sphereMesh.end());

    BVH bvh;
    {
        ScopedTimer timer("BVH build");
        bvh.build(triangles);
    }

	ScopedTimer timer("Render");
    for(int y=0; y<kRenderHeight; ++y) {
        for (int x = 0; x < kRenderWidth; ++x) {
            // Render pixel (x, y)
            // Generate a ray from the camera through the pixel and compute the color
            Ray ray = camera.generateRay(x + 0.5, y + 0.5); // +0.5 to sample at pixel center
            HitRecord rec;
            
            bool hit = hitScene(ray, bvh, kTMin, kTMax, rec);
			image.at(x, y) = hit ? normalToColor(rec.normal) : skyColor(ray);
        }
    }
    return save(image, "render.ppm");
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