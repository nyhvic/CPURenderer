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
	double pdfSolidAngle = 0.0; // diffuse : pdf_w = \cos\theta_x / \pi, delta : pdf_w = 1.0
	bool isDelta = false; // delta distribution, conductor or dielectric
};

inline Color evalBSDF(const Material& m, const Vec3& n, const Vec3& wo, const Vec3& wi);
inline double pdfBSDF(const Material& m, const Vec3& n, const Vec3& wo, const Vec3& wi);
inline Vec3 reflect(const Vec3& wo, const Vec3& n);

inline BSDFSample sampleBSDF(const Material& m, const Vec3& n, const Vec3& wo, double u1, double u2);
inline BSDFSample sampleDiffuse(const Material& m, const Vec3& n, const Vec3& wo, double u1, double u2);
inline BSDFSample sampleConductor(const Material& m, const Vec3& n, const Vec3& wo);
inline BSDFSample sampleDielectric(const Material& m, const Vec3& n, const Vec3& wo, double u1, double u2);

inline Color evalBSDF(const Material& m, const Vec3& n, const Vec3& wo, const Vec3& wi) {
	// in diffuse
	// \int f \cdot \cos\theta dw = f * \pi = albedo, f = albedo/\pi
	if (isDelta(m))return Color(0.0);
	if (dot(n, wo) <= 0 || dot(n, wi) <= 0)return Color(0, 0, 0);
	return m.albedo / kPi;
}

inline BSDFSample sampleBSDF(const Material& m, const Vec3& n, const Vec3& wo, double u1, double u2) {
	switch (m.type) {
	case MaterialType::Diffuse:
		return sampleDiffuse(m, n, wo, u1, u2);
	case MaterialType::Conductor:
		return sampleConductor(m, n, wo);
	case MaterialType::Dielectric:
		return sampleDielectric(m, n, wo, u1, u2);
	}
	return BSDFSample();
}

inline BSDFSample sampleDiffuse(const Material& m, const Vec3& n, const Vec3& wo, double u1, double u2) {
	BSDFSample s;
	if (dot(n, wo) <= 0)return s;

	Vec3 local = sampleCosineHemisphere(u1, u2); // hemisphere's local coordinate vector 
	if (local.z <= 0)return s; // u1 = 1, \cos\theta = 0

	s.wi = Frame::fromNormal(n).toWorld(local);
	s.pdfSolidAngle = pdfCosineHemisphere(local.z); // local.z = \cos\theta
	s.f = evalBSDF(m, n, wo, s.wi); // f(x,wo,wi)
	return s;
}

inline BSDFSample sampleConductor(const Material& m, const Vec3& n, const Vec3& wo) {
	// perfect mirror now,
	// f(x,wo,wi) = R \delta(wo-wi) / \cos\theta_i 
	BSDFSample s;
	if (dot(n, wo) <= 0)return s;
	Vec3 wi = reflect(wo, n);
	double cosI = dot(n, wi);
	if (cosI <= 0)return s;
	s.wi = wi;
	s.isDelta = true;
	s.pdfSolidAngle = 1.0; // Delta function
	s.f = m.albedo / cosI; // f(x,wo,wi) = R / \cos\theta_i
	return s;
}

inline BSDFSample sampleDielectric(const Material& m, const Vec3& n, const Vec3& wo, double u1, double u2) {
	BSDFSample s;
	return s; // TODO : implement dielectric sampling
}

inline double pdfBSDF(const Material& m, const Vec3& n, const Vec3& wo, const Vec3& wi) {
	if (isDelta(m))return 0.0;
	return dot(n, wo) > 0 ? pdfCosineHemisphere(dot(n, wi)) : 0.0;
}

inline Vec3 reflect(const Vec3& wo, const Vec3& n) {
	// reflectance direction, wi = wo - 2 * dot(wo,n) * n
	return 2 * dot(n, wo) * n - wo;
}