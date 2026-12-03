#pragma once
#include <cmath>
#include <cassert>
#include<algorithm>

inline constexpr double kPi = 3.14159265358979323846;

struct Vec3 {
	double x = 0;
	double y = 0;
	double z = 0;

	Vec3() = default;
	explicit Vec3(double val) : x(val), y(val), z(val){}
	Vec3(double x, double y, double z) : x(x), y(y), z(z) {}

	double operator[] (size_t i) const {
		assert(i < 3);
		if (i == 0) return x;
		if (i == 1) return y;
		return z;
	}

	double& operator[] (size_t i) {
		assert(0<=i && i < 3);
		if (i == 0) return x;
		if (i == 1) return y;
		return z;
	}

	Vec3& operator+=(Vec3 const& v) {
		x += v.x;
		y += v.y;
		z += v.z;
		return *this;
	}

	Vec3& operator-=(Vec3 const& v) {
		x -= v.x;
		y -= v.y;
		z -= v.z;
		return *this;
	}

	Vec3& operator*=(const double t) {
		x *= t;
		y *= t;
		z *= t;
		return *this;
	}

	Vec3& operator/=(const double t) {
		assert(t != 0);
		double temp = 1 / t;
		x *= temp;
		y *= temp;
		z *= temp;
		return *this;
	}
};

// using alias for convenience, maybe changed in future
using Point3 = Vec3;   // 3D point
using Color = Vec3;    // RGB color

inline Vec3 operator+(Vec3 const& u, Vec3 const& v) {
	return Vec3(u.x + v.x, u.y + v.y, u.z + v.z);
}

inline Vec3 operator-(Vec3 const& u, Vec3 const& v) {
	return Vec3(u.x - v.x, u.y - v.y, u.z - v.z);
}

inline Vec3 operator*(Vec3 const& v, double t) {
	return Vec3(v.x * t, v.y * t, v.z * t);
}

inline Vec3 operator*(double t, Vec3 const& v) {
	return Vec3(v.x * t, v.y * t, v.z * t);
}

inline Vec3 operator/(Vec3 const& v, double t) {
	assert(t != 0);
	double temp = 1 / t;
	return Vec3(v.x * temp, v.y * temp, v.z * temp);
}

inline Vec3 operator-(Vec3 const& v) {
	return Vec3(-v.x, -v.y, -v.z);
}

inline Vec3 operator*(Vec3 const& u, Vec3 const& v) {
	// Hadamard product (component-wise multiplication)
	return Vec3(u.x * v.x, u.y * v.y, u.z * v.z);
}

inline double dot(Vec3 const& u, Vec3 const& v) {
	return u.x * v.x + u.y * v.y + u.z * v.z;
}

inline Vec3 cross(Vec3 const& u, Vec3 const& v) {
	return Vec3(
		u.y * v.z - u.z * v.y,
		u.z * v.x - u.x * v.z,
		u.x * v.y - u.y * v.x
	);
}

inline double lengthSquared(Vec3 const& v) {
	return v.x * v.x + v.y * v.y + v.z * v.z;
}

inline double length(Vec3 const& v) {
	return std::sqrt(lengthSquared(v));
}

inline Vec3 normalize(Vec3 const& v) {
	double len = length(v);
	assert(len != 0);
	return v / len;
}

inline Vec3 componentMin(const Vec3& u, const Vec3& v) {
	return {std::min(u.x, v.x), std::min(u.y, v.y), std::min(u.z, v.z)};
}

inline Vec3 componentMax(const Vec3& u, const Vec3& v) {
	return { std::max(u.x, v.x), std::max(u.y, v.y), std::max(u.z, v.z) };
}

inline bool isBlack(const Color& c) { return c.x == 0.0 && c.y == 0.0 && c.z == 0.0; }
inline double maxComponent(const Vec3& v) { return std::max(v.x, std::max(v.y, v.z)); }
inline Vec3 faceForward(const Vec3& n, const Vec3& rayDir) { return dot(n, rayDir) > 0 ? -n : n; }

// relative luminance of linear RGB, ITU-R BT.709 primaries (= sRGB): Y = 0.2126 R + 0.7152 G + 0.0722 B
inline double luminance(const Color& c) { return 0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z; }