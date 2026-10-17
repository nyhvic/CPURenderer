#pragma once
#include<cmath>
#include<cassert>
#include"core/ray.h"
#include "math/vec3.h"

class Camera {
	Point3 origin;
	Point3 upperLeft;
	Vec3 horizontal;
	Vec3 vertical;
	double imageWidth;
	double imageHeight;
public:
	Camera() = default;
	Camera(const Point3& lookFrom, const Point3& lookAt, const Vec3& up, double vfovDegrees, int width, int height) {
		imageWidth = width;
		imageHeight = height;
		assert(imageWidth > 0 && imageHeight > 0);
		double aspectRatio = static_cast<double>(imageWidth) / imageHeight;
		double vfovtheta = vfovDegrees * kPi / 180.0;

		//look at camera	
		Vec3 w = normalize(lookFrom - lookAt);
		assert(lengthSquared(lookFrom - lookAt) > 0);
		assert(lengthSquared(cross(up, w)) > 0);
		Vec3 u = normalize(cross(up, w));
		Vec3 v = cross(w, u);

		double halfHeight = std::tan(vfovtheta / 2.0);
		double halfWidth = aspectRatio * halfHeight;

		origin = lookFrom;

		horizontal = 2 * halfWidth * u;
		vertical = 2 * halfHeight * v;
		upperLeft = origin - w - halfWidth * u + halfHeight * v;
	}
	Camera(double vfovDegrees, int width, int height) : Camera(Point3(0, 0, 0), Point3(0, 0, -1), Vec3(0, 1, 0), vfovDegrees, width, height){}

	Ray generateRay(double px, double py)const {
		// generate a ray from pixel to the scene, where px and py are pixel coordinates
		double u = px / imageWidth;
		double v = py / imageHeight;
		return Ray(origin, normalize(upperLeft + u * horizontal - v * vertical - origin));
	}
};