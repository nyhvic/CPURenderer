#pragma once
#include<algorithm>
#include<cmath>
#include "math/vec3.h"

constexpr double kRayOffsetScale = 1e-9; // offset grows with coordinate size.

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

inline Point3 offsetRayOrigin(const Point3& x, const Vec3& n, const Vec3& dir); // x pushed off surface along n to the side same dir
inline Ray spawnRay(const Point3& x, const Vec3& n, const Vec3& dir);
inline Ray spawnRayTo(const Point3& x, const Vec3& nX, const Point3& y, const Vec3& nY, double& tMax); // for shadow ray

inline Point3 offsetRayOrigin(const Point3& x, const Vec3& n, const Vec3& dir) {
	double offset = kRayOffsetScale * (1 + std::max({ std::abs(x.x), std::abs(x.y), std::abs(x.z) }));
	Vec3 offsetDirection = dot(n, dir) > 0 ? n : -n;
	return x + offset * offsetDirection;
}

inline Ray spawnRay(const Point3& x, const Vec3& n, const Vec3& dir) {
	Point3 origin = offsetRayOrigin(x, n, dir);
	return Ray(origin, dir);
}

inline Ray spawnRayTo(const Point3& x, const Vec3& nX, const Point3& y, const Vec3& nY, double& tMax) {
	Vec3 offsetDir = normalize(y - x);
	Point3 originX = offsetRayOrigin(x, nX, offsetDir);
	Point3 originY = offsetRayOrigin(y, nY, -offsetDir);
	Vec3 dir = originY - originX;
	tMax = length(dir);
	dir /= tMax;
	return Ray(originX, dir);
}