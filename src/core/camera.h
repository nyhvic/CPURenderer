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
	Camera(double vfovDegrees, int imageWidth, int imageHeight) : imageWidth(imageWidth), imageHeight(imageHeight) {
		assert(imageWidth > 0 && imageHeight > 0);
		double aspectRatio = static_cast<double>(imageWidth) / imageHeight;
		double vfovtheta = vfovDegrees * kPi / 180.0;
		double viewportHeight = 2.0 * std::tan(vfovtheta / 2.0);
		double viewportWidth = aspectRatio * viewportHeight;
		horizontal = Vec3(viewportWidth, 0, 0);
		vertical = Vec3(0, viewportHeight, 0);
		upperLeft = origin - horizontal / 2.0 + vertical / 2.0 - Vec3(0, 0, 1);
	}

	Ray generateRay(double px, double py)const {
		// generate a ray from pixel to the scene, where px and py are pixel coordinates
		double u = px / imageWidth;
		double v = py / imageHeight;
		return Ray(origin, normalize(upperLeft + u * horizontal - v * vertical - origin));
	}
};