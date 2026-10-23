#pragma once
#include"core/ray.h"
#include "scene/scene.h"
#include "util/rng.h"

enum class RenderMode { Normal, MaterialID, Visibility, Direct };

// Radiance carried along one camera ray (one Monte Carlo sample)
Color radiance(const Scene& scene, const Ray& ray, PCG32& rng, RenderMode mode);