#pragma once
#include"scene/light.h"
#include"scene/material.h"
#include"geometry/triangle.h"
#include"math/vec3.h"
#include<vector>


class LightSampler {
	std::vector<AreaLight> mLights;
	std::vector<double> mCDF; // lightCdf[i] = (area_0 + ... + area_i) / totalLightArea
	double mTotalArea = 0.0;

public:
	void build(const std::vector<Triangle>& tris, const std::vector<int>& primIndices, const std::vector<int>& materialIDs, const std::vector<Material>& materials);
	
	//returns lights index, pmf = lights[i]'s pmf
	int selectLight(double u, double& pmf) const;
	
	// returns a uniform point on light source selected proportional to area. 
	// lightIndex = selectLight(u0,pmf) pdfArea = 1 / totalLightArea. pdf for area
	Point3 sampleLightPoint(double u0, double u1, double u2, int& lightIndex, double& pdfArea)const; 
	
	// returns LightSample using sampleLightPoint
	LightSample sampleLight(const Point3& x, double u0, double u1, double u2)const;

	// returns solid angle pdf sampleLight(x,...) would have produced for point y (for MIS)
	double pdfLight(const Point3& x, const Point3& y, const Vec3& lightNormal) const;

	int lightCount() const;
	const AreaLight& light(int i) const;
	double totalArea() const;
};