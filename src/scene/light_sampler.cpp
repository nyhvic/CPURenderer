#include"scene/light_sampler.h"
#include"sampling/sampling.h"
#include<algorithm>
#include<cassert>
#include<cmath>
#include<iterator>

void LightSampler::build(const std::vector<Triangle>& tris, const std::vector<int>& primIndices, const std::vector<int>& materialIDs, const std::vector<Material>& materials) {
	mLights.clear();
	mCDF.clear();
	mTotalArea = 0.0;

	for (int i = 0; i < static_cast<int>(tris.size()); ++i) {
		const Material& m = materials[materialIDs[primIndices[i]]]; // bvh's i'th triangle's material
		if (m.emission.x == 0.0 && m.emission.y == 0.0 && m.emission.z == 0.0)continue;

		double a = tris[i].area();
		if (a <= 1e-12)continue;
		mLights.push_back({ tris[i],m.emission,a,i });
		mTotalArea += a;
	}

	if (mLights.empty())return;

	double sum = 0.0;
	for (const AreaLight& light : mLights) {
		sum += light.area;
		mCDF.push_back(sum / mTotalArea);
	}
	mCDF.back() = 1.0;
}

int LightSampler::selectLight(double u, double& pmf) const {
	assert(!mLights.empty());

	auto it = std::upper_bound(mCDF.begin(), mCDF.end(), u);
	int i = static_cast<int>(std::distance(mCDF.begin(), it));
	if (i >= lightCount())i = lightCount() - 1;
	pmf = mLights[i].area / mTotalArea;
	return i;
}

Point3 LightSampler::sampleLightPoint(double u0, double u1, double u2, int& lightIndex, double& pdfArea)const {
	double pmf = 0.0;
	lightIndex = selectLight(u0, pmf);

	pdfArea = pmf / mLights[lightIndex].area;
	return sampleUniformTriangle(mLights[lightIndex].tri, u1, u2);
}

LightSample LightSampler::sampleLight(const Point3& x, double u0, double u1, double u2)const {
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
	s.pdfSolidAngle = pdfLight(x, p, n); // pdf_A * dist^2 / cos_p, same as MIS
	return s;
}

double LightSampler::pdfLight(const Point3& x, const Point3& y, const Vec3& lightNormal) const {
	if (lightCount() == 0)return 0.0;

	Vec3 d = y - x;
	double dist2 = lengthSquared(d);
	if (dist2 <= 0.0)return 0.0;
	double cosY = dot(lightNormal, -normalize(d));
	if (cosY <= 0.0)return 0.0;

	return dist2 / (cosY * totalArea());
}

int LightSampler::lightCount() const {
    return static_cast<int>(mLights.size());
}

const AreaLight& LightSampler::light(int i) const {
	assert(i >= 0 && i < lightCount());
    return mLights[i];
}

double LightSampler::totalArea() const {
    return mTotalArea;
}