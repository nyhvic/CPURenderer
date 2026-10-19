#pragma once
#include<cmath>
#include"geometry/triangle.h"

inline Point3 sampleUniformTriangle(const Triangle& tri, double u1, double u2) {
	double s = std::sqrt(u1);
	double b0 = 1 - s;
	double b1 = u2 * s;
	double b2 = 1 - b0 - b1;
	return b0 * tri.v0 + b1* tri.v1 + b2* tri.v2;
}