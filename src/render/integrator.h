#pragma once
#include"core/ray.h"
#include "scene/scene.h"
#include "util/rng.h"

enum class RenderMode { Normal, MaterialID, Visibility, Direct, PathBSDF, Path };

struct IntegratorSettings {
	RenderMode mode = RenderMode::Direct;
	int maxDepth = 8; // max number of bounces, 0 - camera to light source onle, 1 - direct, 2~ indirect
	int rrDepth = 5;
};

// Radiance carried along one camera ray (one Monte Carlo sample)
Color radiance(const Scene& scene, const Ray& ray, PCG32& rng, const IntegratorSettings& integrator);

// one sample NEE estimate of direct lighting
// at x, f(wo,wi) * L_e * V * \cos\theta_x / pdf_w
// useMIS is temporary, revisit when making integrator class
Color estimateDirectLight(const Scene& scene, const Point3& x, const Vec3& ng,const Vec3& ns, const Vec3& wo, const Material& material, PCG32& rng, bool useMIS);