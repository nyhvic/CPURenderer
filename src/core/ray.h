#pragma once
#include "math/vec3.h"

struct Ray {
	Point3 origin;
	// direction must be normalized
	Vec3 direction;
	Ray() = default;
	Ray(const Point3& origin, const Vec3& direction) : origin(origin), direction(direction) {}
	Point3 at(double t) const {
		return origin + direction * t;
	}
};