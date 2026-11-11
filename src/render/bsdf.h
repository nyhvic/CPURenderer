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
inline double fresnelDielectric(double cosI, double eta); 
// returns F, Fresnel reflectance, 1 on total internal reflection
// eta = eta_t / eta_i, cosI = dot(n, wo) > 0 , F in [0, 1], 1 on total internal reflection
inline bool refract(const Vec3& wo, const Vec3& n, double eta, Vec3& wt); 
// returns false if total internal reflection, 
// wt = refracted direction(-n side)

inline BSDFSample sampleBSDF(const Material& m, const Vec3& n, const Vec3& wo, bool frontFace, double u1, double u2);
inline BSDFSample sampleDiffuse(const Material& m, const Vec3& n, const Vec3& wo, double u1, double u2);
inline BSDFSample sampleConductor(const Material& m, const Vec3& n, const Vec3& wo);
inline BSDFSample sampleDielectric(const Material& m, const Vec3& n, const Vec3& wo, bool frontFace, double u1);

inline Color evalBSDF(const Material& m, const Vec3& n, const Vec3& wo, const Vec3& wi) {
	// in diffuse
	// \int f \cdot \cos\theta dw = f * \pi = albedo, f = albedo/\pi
	if (isDelta(m))return Color(0.0);
	if (dot(n, wo) <= 0 || dot(n, wi) <= 0)return Color(0, 0, 0);
	return m.albedo / kPi;
}	

inline BSDFSample sampleBSDF(const Material& m, const Vec3& n, const Vec3& wo, bool frontFace, double u1, double u2) {
	switch (m.type) {
	case MaterialType::Diffuse:
		return sampleDiffuse(m, n, wo, u1, u2);
	case MaterialType::Conductor:
		return sampleConductor(m, n, wo);
	case MaterialType::Dielectric:
		return sampleDielectric(m, n, wo, frontFace, u1);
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

inline BSDFSample sampleDielectric(const Material& m, const Vec3& n, const Vec3& wo, bool frontFace, double u1) {
	BSDFSample s;
	double cosI = dot(n, wo);
	if (cosI <= 0)return s;
	double eta = frontFace ? m.ior : 1.0 / m.ior; // eta = eta_t / eta_i
	double F = fresnelDielectric(cosI, eta);
	if (u1 < F) {
		s.wi = reflect(wo, n);
		s.pdfSolidAngle = F;
		s.f = Color(F / cosI);
	}
	else {
		Vec3 wt;
		if (!refract(wo, n, eta, wt))return s; // should not happen
		s.wi = wt;
		s.pdfSolidAngle = 1.0 - F;
		s.f = Color((1.0 - F) / (eta * eta * std::abs(dot(n, wt))));
	}
	s.isDelta = true;
	return s;
}

inline double pdfBSDF(const Material& m, const Vec3& n, const Vec3& wo, const Vec3& wi) {
	if (isDelta(m))return 0.0;
	return dot(n, wo) > 0 ? pdfCosineHemisphere(dot(n, wi)) : 0.0;
}

inline Vec3 reflect(const Vec3& wo, const Vec3& n) {
	// reflectance direction, wi = wo - 2 * dot(wo,n) * n
	return 2 * dot(n, wo) * n - wo;
}

inline double fresnelDielectric(double cosI, double eta) {
	cosI = std::clamp(cosI, 0.0, 1.0); // cosI always >= 0
	double sinT2 = (1.0 - cosI * cosI) / (eta * eta); // sin_i / sin_t = eta_t / eta_i = eta
	if (sinT2 >= 1.0)return 1.0; // total internal reflection
	double cosT = std::sqrt(1.0 - sinT2);

	double rParl = (eta * cosI - cosT) / (eta * cosI + cosT);
	double rPerp = (cosI - eta * cosT) / (cosI + eta * cosT);

	double F = 0.5 * (rParl * rParl + rPerp * rPerp);
	return F;
}

inline bool refract(const Vec3& wo, const Vec3& n, double eta, Vec3& wt) {
	double cosI = std::clamp(dot(n, wo), 0.0, 1.0);
	double sinT2 = (1.0 - cosI * cosI) / (eta * eta);
	if (sinT2 >= 1.0)return false; // total internal reflection
	double cosT = std::sqrt(1.0 - sinT2);
	wt = -wo / eta + (cosI / eta - cosT) * n;
	return true;
}