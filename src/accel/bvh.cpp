#include "accel/bvh.h"
#include "math/vec3.h"
#include<algorithm>
#include<numeric>
#include<cassert>

void BVH::build(const std::vector<Triangle>& input) {
	mNodes.clear();
	mTriangles.clear();
	mPrimIndices.clear();

	int n = static_cast<int>(input.size());

	if (n==0) return;

	mPrimIndices.resize(n);
	std::iota(mPrimIndices.begin(), mPrimIndices.end(), 0	);

	std::vector<AABB> primBounds(n);
	std::vector<Point3> primCentroids(n);

	for (int i = 0; i < n; ++i) {
		primBounds[i] = input[i].bounds();
		primCentroids[i] = input[i].centroid();
	}

	mNodes.reserve(2 * n);
	mTriangles.reserve(n);

	mNodes.push_back(BVHNode()); // root node

	buildNode(0, 0, n, primBounds, primCentroids);

	for (int i = 0; i < n; ++i) {
		mTriangles.push_back(input[mPrimIndices[i]]);
	}

	assert(mNodes.size() <= 2 * n - 1);
}

void BVH::buildNode(int nodeIndex, int start, int end, const std::vector<AABB>& primBounds, const std::vector<Point3>& primCentroids) {
	AABB nodeBounds;
	for (int i = start; i < end; ++i) {
		nodeBounds.expand(primBounds[mPrimIndices[i]]);
	}
	mNodes[nodeIndex].bounds = nodeBounds;

	int count = end - start;
	if (count <= kMaxPrimsInLeaf) {
		mNodes[nodeIndex].firstPrim = start;
		mNodes[nodeIndex].primCount = count;
		return;
	}

	AABB centroidBounds;
	for (int i = start; i < end; ++i) {
		centroidBounds.expand(primCentroids[mPrimIndices[i]]);
	}
	int axis = centroidBounds.longestAxis();
	mNodes[nodeIndex].splitAxis = axis;

	if (centroidBounds.extent()[axis] == 0) {
		// All centroids are the same along this axis, create a leaf node
		mNodes[nodeIndex].firstPrim = start;
		mNodes[nodeIndex].primCount = count;
		return;
	}

	int mid = start + count / 2;
	std::nth_element(mPrimIndices.begin() + start, mPrimIndices.begin() + mid, mPrimIndices.begin() + end,
		[&primCentroids, axis](int a, int b) {
			return primCentroids[a][axis] < primCentroids[b][axis];
		}); // partitioning

	int leftChild = static_cast<int>(mNodes.size());
	mNodes[nodeIndex].leftChild = leftChild;
	mNodes.push_back(BVHNode()); // left child
	mNodes.push_back(BVHNode()); // right child

	buildNode(leftChild, start, mid, primBounds, primCentroids);
	buildNode(leftChild + 1, mid, end, primBounds, primCentroids);
}

bool BVH::intersect(const Ray& ray, double tMin, double tMax, HitRecord& rec) const {
	if (mNodes.empty()) return false;

	Vec3 invDir(1.0 / ray.direction.x, 1.0 / ray.direction.y, 1.0 / ray.direction.z);
	int dirIsNeg[3] = { invDir.x < 0, invDir.y < 0, invDir.z < 0 };

	bool hit = false;
	double closestT = tMax;

	int stack[64];
	int stackSize = 0;
	stack[stackSize++] = 0; // start with root node

	while (stackSize > 0) {
		int nodeIndex = stack[--stackSize];
		const BVHNode& node = mNodes[nodeIndex];
		if (!node.bounds.intersect(ray, invDir, tMin, closestT)) continue;
		if (node.isLeaf()) {
			for (int i = 0; i < node.primCount; ++i) {
				int primIndex = mPrimIndices[node.firstPrim + i];
				if (mTriangles[node.firstPrim+i].intersect(ray, tMin, closestT, rec)) {
					hit = true;
					closestT = rec.t;
					rec.primIndex = node.firstPrim + i;
				}
			}
		}
		else {
			assert(stackSize + 2 <= 64); // ensure we don't overflow the stack)
			stack[stackSize++] = node.leftChild + 1 - dirIsNeg[node.splitAxis]; // push the child opposite to the ray direction first
			stack[stackSize++] = node.leftChild + dirIsNeg[node.splitAxis]; // push the child in the direction of the ray

		}
	}
	return hit;
}

bool BVH::occluded(const Ray& ray, double tMin, double tMax)const {
	if (mNodes.empty()) return false;

	Vec3 invDir(1.0 / ray.direction.x, 1.0 / ray.direction.y, 1.0 / ray.direction.z);
	int dirIsNeg[3] = { invDir.x < 0, invDir.y < 0, invDir.z < 0 };

	int stack[64];
	int stackSize = 0;
	stack[stackSize++] = 0; // start with root node
	HitRecord tmp;

	while (stackSize > 0) {
		int nodeIndex = stack[--stackSize];
		const BVHNode& node = mNodes[nodeIndex];
		if (!node.bounds.intersect(ray, invDir, tMin, tMax)) continue;
		if (node.isLeaf()) {
			for (int i = 0; i < node.primCount; ++i) {
				int primIndex = mPrimIndices[node.firstPrim + i];
				if (mTriangles[node.firstPrim + i].intersect(ray, tMin, tMax, tmp)) {
					return true;
				}
			}
		}
		else {
			assert(stackSize + 2 <= 64); // ensure we don't overflow the stack)
			stack[stackSize++] = node.leftChild + 1 - dirIsNeg[node.splitAxis]; // push the child opposite to the ray direction first
			stack[stackSize++] = node.leftChild + dirIsNeg[node.splitAxis]; // push the child in the direction of the ray

		}
	}
	return false;
}