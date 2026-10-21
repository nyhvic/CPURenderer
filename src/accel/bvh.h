#pragma once
#include "accel/aabb.h"
#include "geometry/triangle.h"
#include "geometry/hit.h"
#include "core/ray.h"
#include <vector>

struct BVHNode {
	AABB bounds;
	int leftChild = 0;
	int firstPrim = 0;
	int primCount = 0;
	int splitAxis = 0; // for intersection traversal optimization

	bool isLeaf() const {
		return primCount > 0;
	}
};

class BVH {
	std::vector<BVHNode> nodes; 
	std::vector<Triangle> triangles;
	std::vector<int> primIndices;

	void buildNode(int nodeIndex, int start, int end, const std::vector<AABB>& primBounds, const std::vector<Point3>& primCentroids);

public:
	static constexpr int kMaxPrimsInLeaf = 4;
	void build(const std::vector<Triangle>& input);
	bool intersect(const Ray& ray, double tMin, double tMax, HitRecord& rec) const;
	bool occluded(const Ray& ray, double tMin, double tMax) const;

	int nodeCount() const { return static_cast<int>(nodes.size()); }
	int triangleCount() const { return static_cast<int>(triangles.size()); }
	const std::vector<BVHNode>& getNodes() const { return nodes; }
	const std::vector<Triangle>& getTriangles() const { return triangles; }
	const std::vector<int>& getPrimIndices() const { return primIndices; }
};