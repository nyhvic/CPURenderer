#pragma once
#include"math/vec3.h"
#include"scene/material.h"

inline Color evalBSDF(const Material& m, const Vec3& n, const Vec3& wo, const Vec3& wi);

inline Color evalBSDF(const Material& m, const Vec3& n, const Vec3& wo, const Vec3& wi) {
	// \int f \cdot \cos\theta dw = f * \pi = albedo, f = albedo/\pi
	if (dot(n, wo) <= 0 || dot(n, wi) <= 0)return Color(0, 0, 0);
	return m.albedo / kPi;
}

