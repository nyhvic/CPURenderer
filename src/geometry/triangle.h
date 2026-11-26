#pragma once
#include "core/ray.h"
#include "geometry/hit.h"
#include "accel/aabb.h"
#include<cmath>

struct Triangle {
	Point3 v0, v1, v2;
	// clockwise, normal : (v1-v0) x (v2-v0)

	Triangle() = default;
	Triangle(const Point3& v0, const Point3& v1, const Point3& v2) : v0(v0), v1(v1), v2(v2) {}

	bool intersect(const Ray& ray, double tMin, double tMax, HitRecord& rec)const {
		constexpr double epsilon = 1e-8; // i chose it randomly, no consideration, maybe changed
		// if i use float, i can use std::numeric_limits<float>::epsilon()

		// Moller–Trumbore intersection algorithm
		// ray : t * ray.direction + ray.origin, triangle : v0 + u * (v1 - v0) + v * (v2 - v0), u >= 0, v >= 0, u + v <= 1
		Vec3 edge1 = v1 - v0;
		Vec3 edge2 = v2 - v0;
		Vec3 pvec = cross(ray.direction, edge2);
		double det = dot(edge1, pvec);
		if (std::abs(det) < epsilon) return false; // parallel 
		double invDet = 1.0 / det;
		Vec3 tvec = ray.origin - v0;
		double u = dot(tvec, pvec) * invDet;
		if (u < 0.0 || u > 1.0) return false;
		Vec3 qvec = cross(tvec, edge1);
		double v = dot(ray.direction, qvec) * invDet;
		if (u + v > 1.0 || v < 0.0) return false;
		double t = dot(edge2, qvec) * invDet;
		if (t < tMin || t > tMax) return false;

		rec.t = t;
		rec.u = u;
		rec.v = v;
		rec.hitPoint = ray.at(rec.t);
		rec.normal = normalize(cross(edge1, edge2));
		rec.shadingNormal = rec.normal;
		return true;
	}

	AABB bounds() const {
		AABB box;
		box.expand(v0);
		box.expand(v1);
		box.expand(v2);
		return box;
	}

	Point3 centroid() const {
		return (v0 + v1 + v2) / 3.0;
	}

	double area()const { return 0.5 * length(cross(v1 - v0, v2 - v0)); }
};