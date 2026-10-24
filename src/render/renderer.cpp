#include"render/renderer.h"
#include"util/rng.h"
#include <atomic>      
#include <cstdint>     
#include <functional>  
#include <iostream>    
#include <thread>      
#include <vector>      


static Color renderPixel(int x, int y, const Camera& camera, const Scene& scene, const RendererSettings& settings, PCG32& rng);
static void renderRows(Image& image, const Camera& camera, const Scene& scene, const RendererSettings& settings, std::atomic<int>& nextRow);
static unsigned resolveThreadCount(unsigned requested);

Image render(const Scene& scene, const Camera& camera, const RendererSettings& settings) {
    Image image(settings.width, settings.height);

    // Render pixel (x, y)
    // Generate a ray from the camera through the pixel and compute the color x spp times and sum
    // each thread takes the next row until none remain
    unsigned threadCount = resolveThreadCount(settings.threadCount);
    std::cout << "threads: " << threadCount << '\n';
    std::atomic<int> nextRow{ 0 };
    std::vector<std::thread> threads;
    threads.reserve(threadCount);
    for (unsigned i = 0; i < threadCount; ++i) {
        threads.emplace_back(renderRows, std::ref(image), std::cref(camera),
            std::cref(scene), std::cref(settings), std::ref(nextRow));
    }
    for (std::thread& t : threads) t.join();

    return image;
}

static Color renderPixel(int x, int y, const Camera& camera, const Scene& scene, const RendererSettings& settings, PCG32& rng) {
    Color sum(0, 0, 0);

    for (int i = 0; i < settings.samplesPerPixel; ++i) {
        // random position inside pixel, only antialiasing
        double u = rng.nextDouble();
        double v = rng.nextDouble();
        Ray ray = camera.generateRay(x + u, y + v); // generates ray at random position in pixel
        HitRecord rec;

        sum += radiance(scene, ray, rng, settings.integrator);
    }
    return sum / settings.samplesPerPixel;
}

static void renderRows(Image& image, const Camera& camera, const Scene& scene, const RendererSettings& settings, std::atomic<int>& nextRow) {
    while (true) {
        int y = nextRow.fetch_add(1);
        if (y >= settings.height)return;
        for (int x = 0; x < settings.width; ++x) {
            PCG32 rng(settings.seed, static_cast<uint64_t>(y) * settings.width + x);
            image.at(x, y) = renderPixel(x, y, camera, scene, settings, rng);
        }
    }
}

static unsigned resolveThreadCount(unsigned requested) {
    if (requested > 0) return requested;
    unsigned n = std::thread::hardware_concurrency();
    return n > 0 ? n : 1;
}
