#include"scene/scene.h"
#include<cassert>
#include<utility>
#include<algorithm>
#include<iterator>

bool Scene::build(ObjMesh mesh, BVHBuildMethod method) {
	if (mesh.triangles.size() != mesh.materialIDs.size())return false;
	for (int id : mesh.materialIDs)
		if (id < 0 || id >= static_cast<int>(mesh.materialNames.size())) return false;
	if (mesh.normals.empty()) mesh.normals.resize(mesh.triangles.size());   // no vertex normals given: flat
	if (mesh.normals.size() != mesh.triangles.size()) return false;
	mBvh.build(mesh.triangles, method);
	mMaterialIDs = std::move(mesh.materialIDs);
	mNormals = std::move(mesh.normals);
	mMaterialNames = std::move(mesh.materialNames);
	mMaterials.assign(mMaterialNames.size(), Material{}); // temporal, be changed when mtl loading is done
	return true;
}

bool Scene::intersect(const Ray& ray, double tMin, double tMax, HitRecord& rec) const {
	if (!mBvh.intersect(ray, tMin, tMax, rec)) return false;
	
	int ind = mBvh.getPrimIndices()[rec.primIndex];

	if (mNormals[ind].valid) {
		const TriangleNormals& tri = mNormals[ind];
		const Vec3 n = (1 - rec.u - rec.v) * tri.n0 + rec.u * tri.n1 + rec.v * tri.n2;
		if (length(n) > 1e-12) rec.shadingNormal = normalize(n);
	}
	return true;
}

bool Scene::visible(const Point3& x, const Vec3& nX, const Point3& y, const Vec3& nY) const {
	double tMax = 0.0;
	const Ray shadow = spawnRayTo(x, nX, y, nY, tMax);
	return !occluded(shadow, 0.0, tMax);
}

int Scene::materialID(const HitRecord& rec) const {
	assert(rec.primIndex >= 0 && rec.primIndex < triangleCount());

	int original = mBvh.getPrimIndices()[rec.primIndex]; // bvh index to mesh index
	return mMaterialIDs[original];
}

const std::string& Scene::materialName(int id)const {
	assert(id >= 0 && id < materialCount());
	return mMaterialNames[id];
}

int Scene::materialCount()const {
	return static_cast<int>(mMaterialNames.size());
}

int Scene::triangleCount()const {
	return mBvh.triangleCount();
}

bool Scene::setMaterial(const std::string& name, const Material& material) {
	auto it = std::find(mMaterialNames.begin(), mMaterialNames.end(), name);
	if (it == mMaterialNames.end()) { return false; }
	int id = static_cast<int>(std::distance(mMaterialNames.begin(), it));
	mMaterials[id] = material;
	return true;
}

const Material& Scene::material(int id)const {
	assert(id >= 0 && id < materialCount());
	return mMaterials[id];
}

void Scene::buildLights() {
	mLightSampler.build(mBvh.getTriangles(), mBvh.getPrimIndices(), mMaterialIDs, mMaterials);
}

int Scene::selectLight(double u, double& pmf)const {
	return mLightSampler.selectLight(u, pmf);
}

int Scene::lightCount()const {
	return mLightSampler.lightCount();
}

const AreaLight& Scene::light(int i)const {
	return mLightSampler.light(i);
}

double Scene::lightArea()const {
	return mLightSampler.totalArea();
}

Point3 Scene::sampleLightPoint(double u0, double u1, double u2, int& lightIndex, double& pdfArea)const {
	return mLightSampler.sampleLightPoint(u0, u1, u2, lightIndex, pdfArea);
}

LightSample Scene::sampleLight(const Point3& x, double u0, double u1, double u2)const {
	return mLightSampler.sampleLight(x, u0, u1, u2);
}

double Scene::pdfLight(const Point3& x, const Point3& y, const Vec3& lightNormal)const {
	return mLightSampler.pdfLight(x, y, lightNormal);
}

bool Scene::occluded(const Ray& ray, double tMin, double tMax)const {
	return mBvh.occluded(ray, tMin, tMax);
}