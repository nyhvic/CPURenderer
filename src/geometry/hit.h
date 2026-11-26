#pragma once
#include "math/vec3.h"

struct HitRecord {
	double t = 0;
	Point3 hitPoint;
	Vec3 normal; // hit triangle's normal, geometry normal ng, for light, offset, 
	Vec3 shadingNormal; // hit normal calculated by barycentric coord, interpolated normal ns, for BSDF, cos
	int primIndex = -1; // hit triangle index(bvh's order)
	double u = 0; // hit triangle's barycentric coord, hitPoint = (1-u-v)*v0 + u*v1 + v*v2 (Moller-Trumbore u, v)
	double v = 0;
};