#pragma once
#include"geometry/triangle.h"
#include"math/vec3.h"

struct AreaLight {
	Triangle tri;
	Color radiance;
	double area = 0.0;
	int primIndex = -1; // BVH leaf order index, for debugging
};