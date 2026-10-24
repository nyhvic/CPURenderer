#pragma once
#include"math/vec3.h"
#include"scene/material.h"
#include"sampling/sampling.h"
#include"math/frame.h"

struct BSDFSample {
	// L_o(x,wo) = \int f(x,wo,wi) * L_i(x,wi) * \cos\theta_x dw
	// one sample : f(x,wo,wi) * L_i(x,wi) * \cos\theta_x / pdf_w
	Vec3 wi; // sampled incoming direction, wi = frame.toWorld(local)
	Color f; // f(x,wo,wi)
	double pdfSolidAngle = 0.0; // pdf_w = \cos\theta_x / \pi
};

inline Color evalBSDF(const Material& m, const Vec3& n, const Vec3& wo, const Vec3& wi);
inline BSDFSample sampleBSDF(const Material& m, const Vec3& n, const Vec3& wo, double u1, double u2);
inline double pdfBSDF(const Material& m, const Vec3& n, const Vec3& wo, const Vec3& wi);

inline Color evalBSDF(const Material& m, const Vec3& n, const Vec3& wo, const Vec3& wi) {
	// \int f \cdot \cos\theta dw = f * \pi = albedo, f = albedo/\pi
	if (dot(n, wo) <= 0 || dot(n, wi) <= 0)return Color(0, 0, 0);
	return m.albedo / kPi;
}

BSDFSample sampleBSDF(const Material& m, const Vec3& n, const Vec3& wo, double u1, double u2) {
	BSDFSample s;
	if (dot(n, wo) <= 0)return s;

	Vec3 local = sampleCosineHemisphere(u1, u2); // hemisphere's local coordinate vector 
	if (local.z <= 0)return s; // u1 = 1, \cos\theta = 0

	s.wi = Frame::fromNormal(n).toWorld(local);
	s.pdfSolidAngle = pdfCosineHemisphere(local.z); // local.z = \cos\theta
	s.f = evalBSDF(m, n, wo, s.wi); // f(x,wo,wi)
	return s;
}

double pdfBSDF(const Material& m, const Vec3& n, const Vec3& wo, const Vec3& wi) {
	return dot(n, wo) > 0 ? pdfCosineHemisphere(dot(n, wi)) : 0;
}