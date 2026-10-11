#pragma once
#include<limits>
#include"math/vec3.h"
#include"core/ray.h"

struct AABB {
	Point3 min = Point3(std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max());
	Point3 max = Point3(std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest());

	AABB() = default;
	AABB(const Point3& u, const Point3& v) {
		min = componentMin(u, v);
		max = componentMax(u, v);
	}
	
	void expand(const Point3& point) {
		min = componentMin(min, point);
		max = componentMax(max, point);
	}

	void expand(const AABB& box) {
		min = componentMin(min, box.min);
		max = componentMax(max, box.max);
	}

	bool isEmpty() const {
		return (min.x > max.x) || (min.y > max.y) || (min.z > max.z);
	}

	Vec3 extent() const {
		return max - min;
	}

	Point3 centroid() const {
		return (min + max) * 0.5;
	}

	int longestAxis() const {
		// Returns 0 for x-axis, 1 for y-axis, 2 for z-axis
		Vec3 ext = extent();
		if (ext.x >= ext.y && ext.x >= ext.z) return 0;
		else if (ext.y >= ext.z) return 1;
		else return 2;
	}

	double surfaceArea() const {
		Vec3 ext = extent();
		return 2.0 * (ext.x * ext.y + ext.x * ext.z + ext.y * ext.z);
	}

	bool intersect(const Ray& ray, const Vec3& invDir, double tMin, double tMax) const {
		// slab method for ray-AABB intersection
		double tEntry = tMin;
		double tExit = tMax;
		for (int i = 0; i < 3; ++i) {
			// ray : ray.origin + t * ray.direction
			// [t[0],t[1]] : the interval of t for which the ray intersects the slab in dimension i
			double t0 = (min[i] - ray.origin[i]) * invDir[i];
			double t1 = (max[i] - ray.origin[i]) * invDir[i];
			if (invDir[i] < 0.0) std::swap(t0, t1);
			tEntry = std::max(tEntry, t0);
			tExit = std::min(tExit, t1);
			if (tEntry > tExit) return false;
		}
		return true;
	}

	bool intersectBranchless(const Ray& ray, const Vec3& invDir, double tMin, double tMax) const {
		// branchless slab method for ray-AABB intersection, nan unsafe
		double tEntry = tMin;
		double tExit = tMax;
		for (int i = 0; i < 3; ++i) {
			double t0 = (min[i] - ray.origin[i]) * invDir[i];
			double t1 = (max[i] - ray.origin[i]) * invDir[i];
			// branchless swap
			double tMinDim = std::min(t0, t1);
			double tMaxDim = std::max(t0, t1);
			tEntry = std::max(tEntry, tMinDim);
			tExit = std::min(tExit, tMaxDim);
		}
		return tEntry <= tExit;
	}

	bool intersectBranchlessWithTernary(const Ray& ray, const Vec3& invDir, double tMin, double tMax) const {
		// branchless slab method for ray-AABB intersection, nan safe same as intersect, but ternary operator may make branch operation
		double tEntry = tMin;
		double tExit = tMax;
		for (int i = 0; i < 3; ++i) {
			double t0 = (min[i] - ray.origin[i]) * invDir[i];
			double t1 = (max[i] - ray.origin[i]) * invDir[i];
			bool negative = invDir[i] < 0.0;
			double tNear = negative ? t1 : t0;
			double tFar = negative ? t0 : t1;
			tEntry = std::max(tEntry, tNear);
			tExit = std::min(tExit, tFar);
		}
		return tEntry <= tExit;
	}
};