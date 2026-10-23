#pragma once
#include <cstdint>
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
	RenderMode mode = RenderMode::Visibility;
};

Image render(const Scene& scene, const Camera& camera, const RendererSettings& settings);