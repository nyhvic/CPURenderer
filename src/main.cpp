#include<iostream>
#include<limits>
#include<string>
#include"core/ray.h"
#include"core/camera.h"
#include"geometry/hit.h"
#include"geometry/sphere.h"
#include"image/image.h"

constexpr int kRenderWidth = 400;
constexpr int kRenderHeight = 225;
constexpr double kVFovDegrees = 90.0;
constexpr double kTMin = 1e-4;
constexpr double kTMax = std::numeric_limits<double>::infinity();

static bool save(Image const& image, std::string const& filename);
static bool renderScene();
static Color skyColor(const Ray& ray);
static Color normalToColor(const Vec3& normal);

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

	std::vector<Sphere> spheres = { Sphere(Point3(0, 0, -1), 0.5),Sphere(Point3(0, -100, -1), 100) }; // A sphere in front of the camera, and a large sphere as the ground
	
    for(int y=0; y<kRenderHeight; ++y) {
        for (int x = 0; x < kRenderWidth; ++x) {
            // Render pixel (x, y)
            // Generate a ray from the camera through the pixel and compute the color
            Ray ray = camera.generateRay(x + 0.5, y + 0.5); // +0.5 to sample at pixel center
            HitRecord rec;
            
            //for multiple spheres
            bool hit = false;
            double closestT = kTMax;
            Vec3 hitnormal;

            for (const Sphere& sphere : spheres) {
                // it seems dirty, split into functions later 
                if (!sphere.intersect(ray, kTMin, kTMax, rec)) continue;
				hit = true;
                if (closestT < rec.t) continue;
				closestT = rec.t;
				hitnormal = rec.normal;
            }
			image.at(x, y) = hit ? normalToColor(hitnormal) : skyColor(ray);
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

int main() {
    if (renderScene()) {
        return 0;
    }
    return 1;
}