#pragma once
#include "core/ray.h"
#include "geometry/hit.h"
#include<cmath>

struct Sphere {
	Point3 center;
	double radius;
	
	Sphere() = default;
	Sphere(const Point3& center, double radius) : center(center) {
		assert(radius > 0);
		this->radius = radius;
	}

	bool intersect(const Ray& ray, double tMin, double tMax, HitRecord& rec)const {
		// ray : t * ray.direction + ray.origin, sphere : (p - sphere.center)^2 = sphere.radius^2
		Vec3 oc = ray.origin - center;
		double a = lengthSquared(ray.direction);
		double halfb = dot(oc, ray.direction);
		double c = lengthSquared(oc) - radius * radius;
		double disc = halfb * halfb - a * c;
		if (disc < 0) { return false; }
		
		double sqrtD = sqrt(disc);
		double root = (-halfb - sqrtD) / a;
		if (root < tMin || root > tMax) {
			root = (-halfb + sqrtD) / a;
			if (root < tMin || root > tMax) {
				return false;
			}
		}
		rec.t = root;
		rec.hitPoint = ray.at(rec.t);
		rec.normal = (rec.hitPoint - center) / radius; //normalize!
		return true;
	}
};