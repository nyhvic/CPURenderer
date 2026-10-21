#pragma once
#include"geometry/triangle.h"
#include"math/vec3.h"

struct AreaLight {
	Triangle tri;
	Color radiance;
	double area = 0.0;
	int primIndex = -1; // BVH leaf order index, for debugging
};

struct LightSample {
	// L_direct(x) = \int f(x,wi) * L_e(p) * V(x,p) * \cos\theta_x dw
	// one sample : f(x,wi) * L_e(p) * V(x,p) * \cos\theta_x
	Point3 point; // sampled point on light, p
	Vec3 normal; // light source's normal, n_p, used for \cos\theta_p
	Color radiance; // L_e(p)
	Vec3 wi; // wi = normalize(p-x)
	double distance = 0.0; // |p-x|
	double pdfSolidAngle = 0.0; // pdf for solid angle, pdf_w = pdf_A * |p-x|^2 / \cos\theta_p
};