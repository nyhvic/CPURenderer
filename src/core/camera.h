#pragma once
#include<cmath>
#include<cassert>
#include"core/ray.h"
#include "math/vec3.h"

class Camera {
	Point3 mOrigin;
	Point3 mUpperLeft;
	Vec3 mHorizontal;
	Vec3 mVertical;
	double mImageWidth;
	double mImageHeight;
public:
	Camera() = default;
	Camera(const Point3& lookFrom, const Point3& lookAt, const Vec3& up, double vfovDegrees, int width, int height) {
		mImageWidth = width;
		mImageHeight = height;
		assert(mImageWidth > 0 && mImageHeight > 0);
		double aspectRatio = static_cast<double>(mImageWidth) / mImageHeight;
		double vfovtheta = vfovDegrees * kPi / 180.0;

		//look at camera	
		Vec3 w = normalize(lookFrom - lookAt);
		assert(lengthSquared(lookFrom - lookAt) > 0);
		assert(lengthSquared(cross(up, w)) > 0);
		Vec3 u = normalize(cross(up, w));
		Vec3 v = cross(w, u);

		double halfHeight = std::tan(vfovtheta / 2.0);
		double halfWidth = aspectRatio * halfHeight;

		mOrigin = lookFrom;

		mHorizontal = 2 * halfWidth * u;
		mVertical = 2 * halfHeight * v;
		mUpperLeft = mOrigin - w - halfWidth * u + halfHeight * v;
	}
	Camera(double vfovDegrees, int width, int height) : Camera(Point3(0, 0, 0), Point3(0, 0, -1), Vec3(0, 1, 0), vfovDegrees, width, height){}

	Ray generateRay(double px, double py)const {
		// generate a ray from pixel to the scene, where px and py are pixel coordinates
		double u = px / mImageWidth;
		double v = py / mImageHeight;
		return Ray(mOrigin, normalize(mUpperLeft + u * mHorizontal - v * mVertical - mOrigin));
	}
};