#include"render/renderer.h"
#include"util/rng.h"
#include <atomic>      
#include <cstdint>     
#include<cassert>   
#include <thread>      
#include <vector>      

static unsigned resolveThreadCount(unsigned requested);

Image render(const Scene& scene, const Camera& camera, const RendererSettings& settings) {

    // Render pixel (x, y)
    // Generate a ray from the camera through the pixel and compute the color x spp times and sum
    // each thread takes the next row until none remain
	ProgressiveRenderer renderer(scene, camera, settings);
	renderer.addSamples(settings.samplesPerPixel);
	Image image = renderer.image();

    return image;
}

static unsigned resolveThreadCount(unsigned requested) {
    if (requested > 0) return requested;
    unsigned n = std::thread::hardware_concurrency();
    return n > 0 ? n : 1;
}

ProgressiveRenderer::ProgressiveRenderer(const Scene& scene, const Camera& camera, const RendererSettings& settings) : mScene(scene), mCamera(camera), mSettings(settings) {
	initBuffers();
}

void ProgressiveRenderer::initBuffers() {
	mSums.clear();
	mSums.resize(mSettings.width * mSettings.height, Color(0, 0, 0));
	mRngs.clear();
	mRngs.reserve(mSettings.width * mSettings.height);
	for (int y = 0; y < mSettings.height; ++y) {
		for (int x = 0; x < mSettings.width; ++x) {
			mRngs.emplace_back(PCG32(mSettings.seed, static_cast<uint64_t>(y) * mSettings.width + x));
		}
	}
	mSamples = 0;
}

void ProgressiveRenderer::addSamples(int spp) {
    assert(spp > 0);
    unsigned threadCount = resolveThreadCount(mSettings.threadCount);
    std::atomic<int> nextRow{ 0 };
    std::vector<std::thread> threads;
    threads.reserve(threadCount);
    for (unsigned i = 0; i < threadCount; ++i) {
        threads.emplace_back([this,spp,&nextRow]() {
            this->addRows(spp, nextRow);
        });
    }
    for (std::thread& t : threads) t.join();

    mSamples += spp;
}

void ProgressiveRenderer::addRows(int spp, std::atomic<int>& nextRow) {
	while (true) {
		int y = nextRow.fetch_add(1);
		if (y >= mSettings.height)return;
		for (int x = 0; x < mSettings.width; ++x) {
			const int index = y * mSettings.width + x;
			for (int i = 0; i < spp; ++i) {
				double u = mRngs[y * mSettings.width + x].nextDouble();
				double v = mRngs[y * mSettings.width + x].nextDouble();
				Ray ray = mCamera.generateRay(x + u, y + v);
				mSums[index] += radiance(mScene, ray, mRngs[index], mSettings.integrator);
			}
		}
	}

}

int ProgressiveRenderer::sampleCount() const {
    return mSamples;
}

Image ProgressiveRenderer::image() const {
	Image img(mSettings.width, mSettings.height);
    if (mSamples == 0) return img;

	for (int y = 0; y < mSettings.height; ++y) {
		for (int x = 0; x < mSettings.width; ++x) {
			img.at(x, y) = mSums[y * mSettings.width + x] / static_cast<double>(mSamples);
		}
	}
	return img;
}

void ProgressiveRenderer::reset() {
	initBuffers();
}

void ProgressiveRenderer::setCamera(const Camera& camera) {
	mCamera = camera;
	reset();
}

void ProgressiveRenderer::setIntegratorSettings(const IntegratorSettings& integrator) {
	mSettings.integrator = integrator;
	reset();
}