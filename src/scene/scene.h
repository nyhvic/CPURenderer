#pragma once
#include<string>
#include<vector>
#include"accel/bvh.h"
#include"scene/obj_loader.h"
#include"scene/material.h"
#include"scene/light.h"

class Scene {
	BVH mBvh; // indices are realigned by bvh build
	std::vector<int> mMaterialIDs; // same as original mesh's indices
	std::vector<TriangleNormals> mNormals;
	std::vector<std::string> mMaterialNames;
	std::vector<Material> mMaterials; // same length as materialNames
	std::vector<AreaLight> mLights;
	std::vector<double> mLightCDF; // lightCdf[i] = (area_0 + ... + area_i) / totalLightArea
	double mTotalLightArea = 0.0;


public:
	bool build(ObjMesh mesh, BVHBuildMethod method = BVHBuildMethod::SAH);
	void buildLights();

	bool intersect(const Ray& ray, double tMin, double tMax, HitRecord& rec) const;
	bool occluded(const Ray& ray, double tMin, double tMax)const;
	bool visible(const Point3& x, const Vec3& nX, const Point3& y, const Vec3& nY) const;

	int materialID(const HitRecord& rec)const; //returns mesh's index, bvh.getTriangles()[k]  ==  mesh.triangles[ bvh.primIndices[k] ]
	const std::string& materialName(int id)const;

	int selectLight(double u, double& pmf) const; //returns lights index, pmf = lights[i]'s pmf
	Point3 sampleLightPoint(double u0, double u1, double u2, int& lightIndex, double& pdfArea)const; 
	// returns a uniform point on light source selected propotional to area. lightIndex = selectLight(u0,pmf) pdfArea = 1 / totalLightArea.
	// pdf for area
	LightSample sampleLight(const Point3& x, double u0, double u1, double u2)const;
	// returns LightSample using sampleLightPoint
	double pdfLight(const Point3& x, const Point3& y, const Vec3& lightNormal) const;
	// returns solid angle pdf sampleLight(x,...) would have produced for point y (for MIS)

	bool setMaterial(const std::string& name, const Material& material);
	const Material& material(int id)const;
	int materialCount()const;
	int triangleCount()const;
	int lightCount()const;
	const AreaLight& light(int i)const;
	double lightArea()const;
};