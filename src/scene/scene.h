#pragma once
#include<string>
#include<vector>
#include"accel/bvh.h"
#include"scene/obj_loader.h"

class Scene {
	BVH bvh; // indices are realigned by bvh build
	std::vector<int> materialIDs; // same as original mesh's indices
	std::vector<std::string> materialNames;

public:
	bool build(ObjMesh mesh);
	bool intersect(const Ray& ray, double tMin, double tMax, HitRecord& rec) const;

	int materialID(const HitRecord& rec)const; //returns mesh's index, bvh.getTriangles()[k]  ==  mesh.triangles[ bvh.primIndices[k] ]
	const std::string& materialName(int id)const;
	int materialCount()const;
	int triangleCount()const;
};