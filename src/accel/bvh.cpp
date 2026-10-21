#include "accel/bvh.h"
#include "math/vec3.h"
#include<algorithm>
#include<numeric>
#include<cassert>

void BVH::build(const std::vector<Triangle>& input) {
	nodes.clear();
	triangles.clear();
	primIndices.clear();

	int n = static_cast<int>(input.size());

	if (n==0) return;

	primIndices.resize(n);
	std::iota(primIndices.begin(), primIndices.end(), 0	);

	std::vector<AABB> primBounds(n);
	std::vector<Point3> primCentroids(n);

	for (int i = 0; i < n; ++i) {
		primBounds[i] = input[i].bounds();
		primCentroids[i] = input[i].centroid();
	}

	nodes.reserve(2 * n);
	triangles.reserve(n);

	nodes.push_back(BVHNode()); // root node

	buildNode(0, 0, n, primBounds, primCentroids);

	for (int i = 0; i < n; ++i) {
		triangles.push_back(input[primIndices[i]]);
	}

	assert(nodes.size() <= 2 * n - 1);
}

void BVH::buildNode(int nodeIndex, int start, int end, const std::vector<AABB>& primBounds, const std::vector<Point3>& primCentroids) {
	AABB nodeBounds;
	for (int i = start; i < end; ++i) {
		nodeBounds.expand(primBounds[primIndices[i]]);
	}
	nodes[nodeIndex].bounds = nodeBounds;

	int count = end - start;
	if (count <= kMaxPrimsInLeaf) {
		nodes[nodeIndex].firstPrim = start;
		nodes[nodeIndex].primCount = count;
		return;
	}

	AABB centroidBounds;
	for (int i = start; i < end; ++i) {
		centroidBounds.expand(primCentroids[primIndices[i]]);
	}
	int axis = centroidBounds.longestAxis();
	nodes[nodeIndex].splitAxis = axis;

	if (centroidBounds.extent()[axis] == 0) {
		// All centroids are the same along this axis, create a leaf node
		nodes[nodeIndex].firstPrim = start;
		nodes[nodeIndex].primCount = count;
		return;
	}

	int mid = start + count / 2;
	std::nth_element(primIndices.begin() + start, primIndices.begin() + mid, primIndices.begin() + end,
		[&primCentroids, axis](int a, int b) {
			return primCentroids[a][axis] < primCentroids[b][axis];
		}); // partitioning

	int leftChild = static_cast<int>(nodes.size());
	nodes[nodeIndex].leftChild = leftChild;
	nodes.push_back(BVHNode()); // left child
	nodes.push_back(BVHNode()); // right child

	buildNode(leftChild, start, mid, primBounds, primCentroids);
	buildNode(leftChild + 1, mid, end, primBounds, primCentroids);
}

bool BVH::intersect(const Ray& ray, double tMin, double tMax, HitRecord& rec) const {
	if (nodes.empty()) return false;

	Vec3 invDir(1.0 / ray.direction.x, 1.0 / ray.direction.y, 1.0 / ray.direction.z);
	int dirIsNeg[3] = { invDir.x < 0, invDir.y < 0, invDir.z < 0 };

	bool hit = false;
	double closestT = tMax;

	int stack[64];
	int stackSize = 0;
	stack[stackSize++] = 0; // start with root node

	while (stackSize > 0) {
		int nodeIndex = stack[--stackSize];
		const BVHNode& node = nodes[nodeIndex];
		if (!node.bounds.intersect(ray, invDir, tMin, closestT)) continue;
		if (node.isLeaf()) {
			for (int i = 0; i < node.primCount; ++i) {
				int primIndex = primIndices[node.firstPrim + i];
				if (triangles[node.firstPrim+i].intersect(ray, tMin, closestT, rec)) {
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
	if (nodes.empty()) return false;

	Vec3 invDir(1.0 / ray.direction.x, 1.0 / ray.direction.y, 1.0 / ray.direction.z);
	int dirIsNeg[3] = { invDir.x < 0, invDir.y < 0, invDir.z < 0 };

	int stack[64];
	int stackSize = 0;
	stack[stackSize++] = 0; // start with root node
	HitRecord tmp;

	while (stackSize > 0) {
		int nodeIndex = stack[--stackSize];
		const BVHNode& node = nodes[nodeIndex];
		if (!node.bounds.intersect(ray, invDir, tMin, tMax)) continue;
		if (node.isLeaf()) {
			for (int i = 0; i < node.primCount; ++i) {
				int primIndex = primIndices[node.firstPrim + i];
				if (triangles[node.firstPrim + i].intersect(ray, tMin, tMax, tmp)) {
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