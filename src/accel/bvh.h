#pragma once
#include "accel/aabb.h"
#include "geometry/triangle.h"
#include "geometry/hit.h"
#include "core/ray.h"
#include <vector>

enum class BVHBuildMethod { Median, SAH };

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
	std::vector<BVHNode> mNodes; 
	std::vector<Triangle> mTriangles;
	std::vector<int> mPrimIndices;
	BVHBuildMethod mMethod = BVHBuildMethod::SAH; // set by build(), read by buildNode()

	void buildNode(int nodeIndex, int start, int end, const std::vector<AABB>& primBounds, const std::vector<Point3>& primCentroids);
	int splitMedian(int start, int end, int axis, const std::vector<Point3>& primCentroids);
	int splitSAH(int start, int end, int axis, const AABB& nodeBounds, const AABB& centroidBounds, const std::vector<AABB>& primBounds, const std::vector<Point3>& primCentroids);

public:
	static constexpr int kMaxPrimsInLeaf = 4;
	static constexpr int kSAHBuckets = 12;
	static constexpr double kTraversalCost = 1.0;    // relative costs of one node visit / one triangle test
	static constexpr double kIntersectCost = 1.0;
	void build(const std::vector<Triangle>& input, BVHBuildMethod method = BVHBuildMethod::SAH);
	double sahCost()const;
	bool intersect(const Ray& ray, double tMin, double tMax, HitRecord& rec) const;
	bool occluded(const Ray& ray, double tMin, double tMax) const;

	int nodeCount() const { return static_cast<int>(mNodes.size()); }
	int triangleCount() const { return static_cast<int>(mTriangles.size()); }
	const std::vector<BVHNode>& getNodes() const { return mNodes; }
	const std::vector<Triangle>& getTriangles() const { return mTriangles; }
	const std::vector<int>& getPrimIndices() const { return mPrimIndices; }
};