#pragma once
#include <cstdint>
#include<vector>
#include<atomic>
#include"util/rng.h"
#include "core/camera.h"
#include "image/image.h"
#include "render/integrator.h"
#include "scene/scene.h"

struct RendererSettings {
	int width = 800;
	int height = 450;
	int samplesPerPixel = 64;
	unsigned threadCount = 0; // 0 - all hardware threads
	uint64_t seed = 42;
	IntegratorSettings integrator;
};

class ProgressiveRenderer {
	const Scene& mScene; // must not be destroyed before the renderer
	Camera mCamera;
	RendererSettings mSettings;

	std::vector<Color> mSums;
	std::vector<PCG32> mRngs;
	int mSamples = 0;

	void addRows(int spp, std::atomic<int>& nextRow); // addSamples() calls this
	void initBuffers(); // called by constructor and reset()

public:
	ProgressiveRenderer(const Scene& scene, const Camera& camera, const RendererSettings& settings);
	void addSamples(int spp);
	int sampleCount()const;
	Image image()const;
	void reset();
	void setCamera(const Camera& camera);
	void setIntegratorSettings(const IntegratorSettings& integrator);
};

Image render(const Scene& scene, const Camera& camera, const RendererSettings& settings);