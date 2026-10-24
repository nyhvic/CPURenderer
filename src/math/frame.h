#pragma once
#include<cmath>
#include"math/vec3.h"

struct Frame {
	Vec3 t, b, n;
	// orthonoaml basis, n = z axis of local frame

	static Frame fromNormal(const Vec3& normal) {
		// make orthogonal basis using normal, normal is z axis of local frame.
		// normal must be normalized
		// Duff et al. 2017, “Building an Orthonormal Basis, Revisited

		Frame f;
		f.n = normal;
		double sign = std::copysign(1.0, normal.z);
		double a = -1.0 / (sign + normal.z);
		double c = normal.x * normal.y * a;
		f.t = Vec3(1 + sign * normal.x * normal.x * a, sign * c, -sign * normal.x);
		f.b = Vec3(c, sign + normal.y * normal.y * a, -normal.y);
		return f;
	}

	Vec3 toWorld(const Vec3& local)const {
		return local.x * t + local.y * b + local.z * n;
	}
	Vec3 toLocal(const Vec3& world)const {
		return Vec3(dot(world, t), dot(world, b), dot(world, n));
	}
};