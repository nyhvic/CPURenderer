#pragma once
#include "math/vec3.h"

struct HitRecord {
	double t = 0;
	Point3 hitPoint;
	Vec3 normal;
	int primIndex = -1; // hit triangle index(bvh's order)
};