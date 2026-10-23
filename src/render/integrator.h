#pragma once
#include"core/ray.h"
#include "scene/scene.h"
#include "util/rng.h"

enum class RenderMode { Normal, MaterialID, Visibility, Direct };

// Radiance carried along one camera ray (one Monte Carlo sample)
Color radiance(const Scene& scene, const Ray& ray, PCG32& rng, RenderMode mode);

// one sample NEE estimate of direct lighting
// at x, f(wo,wi) * L_e * V * \cos\theta_x / pdf_w
Color estimateDirectLight(const Scene& scene, const Point3& x, const Vec3& n, const Vec3& wo, const Material& material, PCG32& rng);