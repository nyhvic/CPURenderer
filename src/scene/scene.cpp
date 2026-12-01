#include"scene/scene.h"
#include"sampling/sampling.h"
#include<cassert>
#include<utility>
#include<algorithm>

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
	mLights.clear();
	mLightCDF.clear();
	mTotalLightArea = 0.0;
	const auto& tris = mBvh.getTriangles();
	const auto& prim = mBvh.getPrimIndices();
	for (int i = 0; i < static_cast<int>(tris.size()); ++i) {
		const Material& m = mMaterials[mMaterialIDs[prim[i]]]; // bvh's i'th triangle's material
		if (m.emission.x == 0.0 && m.emission.y == 0.0 && m.emission.z == 0.0)continue;

		double a = tris[i].area();
		if (a <= 1e-12)continue;
		mLights.push_back({ tris[i],m.emission,a,i });
		mTotalLightArea += a;
	}

	if (mLights.empty())return;

	double sum = 0.0;
	for (const AreaLight& light : mLights) {
		sum += light.area;
		mLightCDF.push_back(sum / mTotalLightArea);
	}
	mLightCDF.back() = 1.0;
}

int Scene::selectLight(double u, double& pmf)const {
	assert(!mLights.empty());
	
	auto it = std::upper_bound(mLightCDF.begin(), mLightCDF.end(), u);
	int i = std::distance(mLightCDF.begin(), it);
	if (i >= lightCount())i = lightCount() - 1;
	pmf = mLights[i].area / mTotalLightArea;
	return i;
}

int Scene::lightCount()const {
	return static_cast<int>(mLights.size());
}

const AreaLight& Scene::light(int i)const {
	assert(i >= 0 && i < lightCount());
	return mLights[i];
}

double Scene::lightArea()const {
	return mTotalLightArea;
}

Point3 Scene::sampleLightPoint(double u0, double u1, double u2, int& lightIndex, double& pdfArea)const {
	double pmf = 0.0;
	lightIndex = selectLight(u0, pmf);

	pdfArea = pmf / mLights[lightIndex].area;
	return sampleUniformTriangle(mLights[lightIndex].tri, u1, u2);
}

LightSample Scene::sampleLight(const Point3& x, double u0, double u1, double u2)const {
	LightSample s;
	if (mLights.empty())return s;

	int idx = 0;
	double pdfArea = 0.0;

	Point3 p = sampleLightPoint(u0, u1, u2, idx, pdfArea);
	const AreaLight& l = mLights[idx];
	Vec3 n = normalize(cross(l.tri.v1 - l.tri.v0, l.tri.v2 - l.tri.v0)); // n_p

	Vec3 d = p - x;
	double dist2 = lengthSquared(d);
	if (dist2 <= 0.0)return s;

	double dist = std::sqrt(dist2);
	Vec3 wi = d / dist; // wi = normalize(p - x)

	double cosLight = dot(n, -wi); // \cos\theta_p = n_p * (-wi)
	if (cosLight <= 0.0)return s; // x is behind the lightsource

	s.point = p;
	s.normal = n;
	s.radiance = l.radiance; // L_e(p)
	s.wi = wi;
	s.distance = dist;
	s.pdfSolidAngle = pdfLight(x, p, n);  // pdfArea * dist2 / cosLight; //pdf_w = pdf_A * | p - x | ^ 2 / \cos\theta_p, unified to pdfLight for consistency
	return s;
}

double Scene::pdfLight(const Point3& x, const Point3& y, const Vec3& lightNormal)const {
	if (lightCount() == 0)return 0.0;

	Vec3 d = y - x;
	double dist2 = lengthSquared(d);
	if (dist2 <= 0.0)return 0.0;
	double cosY = dot(lightNormal, -normalize(d));
	if (cosY <= 0.0)return 0.0;

	return dist2 / (cosY * lightArea());
}

bool Scene::occluded(const Ray& ray, double tMin, double tMax)const {
	return mBvh.occluded(ray, tMin, tMax);
}