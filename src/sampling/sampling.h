#pragma once
#include<cmath>
#include<algorithm>
#include"geometry/triangle.h"

inline Point3 sampleUniformTriangle(const Triangle& tri, double u1, double u2) {
	double s = std::sqrt(u1);
	double b0 = 1 - s;
	double b1 = u2 * s;
	double b2 = 1 - b0 - b1;
	return b0 * tri.v0 + b1* tri.v1 + b2* tri.v2;
}

inline Vec3 sampleCosineHemisphere(double u1, double u2) {
	// p(w) = \cos\theta / \pi
	// dw = \sin\theta d\theta d\phi, p(\theta,\phi) = \cos\theta * \sin\theta / \pi
	// p(\theta) = 2 \cos\theta \sin\theta = sin2\theta, p(\phi) = 1 / 2\pi (\theta, \phi are independent, \int p = 1)
	// F(\theta) = \sin^2\theta, F(\phi) = \phi / 2\pi
	// u1 = \sin^2\theta, u2 = \phi / 2\pi, \sin\theta = \sqrt{u1}, \phi = 2\pi u2
	// x = \sin\theta \cos\phi, y = \sin\theta \sin\phi, z = \cos\theta
	double r = std::sqrt(u1); // \sin\theta
	double phi = 2 * kPi * u2; // \phi
	double x = r * std::cos(phi);
	double y = r * std::sin(phi);
	double z = std::sqrt(std::max(0.0, 1 - u1));
	return Vec3(x, y, z);
}

inline double pdfCosineHemisphere(double cosTheta) {
	return cosTheta > 0 ? cosTheta / kPi : 0;
}

inline double powerHeuristic(double pdfA, double pdfB) {
	// return pdfA^2/((pdfA^2+pdfB^2)
	double pdfA2 = pdfA * pdfA;
	double pdfB2 = pdfB * pdfB;
	if (pdfA2 + pdfB2 <= 0.0)return 0.0;
	return pdfA2 / (pdfA2 + pdfB2);
}