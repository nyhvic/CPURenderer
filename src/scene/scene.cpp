#include"scene/scene.h"
#include<cassert>
#include<utility>

bool Scene::build(ObjMesh mesh) {
	if (mesh.triangles.size() != mesh.materialIDs.size())return false;
	for (int id : mesh.materialIDs)
		if (id < 0 || id >= static_cast<int>(mesh.materialNames.size())) return false;
	bvh.build(mesh.triangles);
	materialIDs = std::move(mesh.materialIDs);
	materialNames = std::move(mesh.materialNames);
	return true;
}

bool Scene::intersect(const Ray& ray, double tMin, double tMax, HitRecord& rec) const {
	return bvh.intersect(ray, tMin, tMax, rec);
}

int Scene::materialID(const HitRecord& rec) const {
	assert(rec.primIndex >= 0 && rec.primIndex < triangleCount());

	int original = bvh.getPrimIndices()[rec.primIndex]; // bvh index to mesh index
	return materialIDs[original];
}

const std::string& Scene::materialName(int id)const {
	assert(id >= 0 && id < materialCount());
	return materialNames[id];
}

int Scene::materialCount()const {
	return static_cast<int>(materialNames.size());
}

int Scene::triangleCount()const {
	return bvh.triangleCount();
}