#include "accel/bvh.h"
#include "math/vec3.h"
#include<algorithm>
#include<numeric>
#include<cassert>
#include<limits>

void BVH::build(const std::vector<Triangle>& input, BVHBuildMethod method) {
	mNodes.clear();
	mTriangles.clear();
	mPrimIndices.clear();
	
	mMethod = method;

	int n = static_cast<int>(input.size());

	if (n==0) return;

	mPrimIndices.resize(n);
	std::iota(mPrimIndices.begin(), mPrimIndices.end(), 0);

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
	auto makeLeaf = [&] { mNodes[nodeIndex].firstPrim = start; mNodes[nodeIndex].primCount = count; };
	if (count == 1 || (mMethod == BVHBuildMethod::Median && count <= kMaxPrimsInLeaf)) { makeLeaf(); return; }
	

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

	const int mid = (mMethod == BVHBuildMethod::SAH)
		? splitSAH(start, end, axis, nodeBounds, centroidBounds, primBounds, primCentroids)
		: splitMedian(start, end, axis, primCentroids);
	if (mid < 0) { makeLeaf(); return; }

	int leftChild = static_cast<int>(mNodes.size());
	mNodes[nodeIndex].leftChild = leftChild;
	mNodes.push_back(BVHNode()); // left child
	mNodes.push_back(BVHNode()); // right child

	buildNode(leftChild, start, mid, primBounds, primCentroids);
	buildNode(leftChild + 1, mid, end, primBounds, primCentroids);
}

int BVH::splitMedian(int start, int end, int axis, const std::vector<Point3>& primCentroids){
	int mid = start + (end - start) / 2;
	std::nth_element(mPrimIndices.begin() + start, mPrimIndices.begin() + mid, mPrimIndices.begin() + end,
		[&primCentroids, axis](int a, int b) {
			return primCentroids[a][axis] < primCentroids[b][axis];
		}); // partitioning
	return mid;
}

int BVH::splitSAH(int start, int end, int axis, const AABB& nodeBounds, const AABB& centroidBounds, const std::vector<AABB>& primBounds, const std::vector<Point3>& primCentroids) {
	const double nodeArea = nodeBounds.surfaceArea();
	if (nodeArea <= 0.0) return splitMedian(start, end, axis, primCentroids);   // degenerate box

	// 1) buckets along the axis (centroid extent > 0 is checked by the caller)
	struct Bucket { int count = 0; AABB bounds; };
	Bucket buckets[kSAHBuckets];
	const double cmin = centroidBounds.min[axis];
	const double extent = centroidBounds.extent()[axis];
	auto bucketOf = [&](int prim) {
		const int b = static_cast<int>(kSAHBuckets * (primCentroids[prim][axis] - cmin) / extent);
		return std::min(b, kSAHBuckets - 1);           // the largest centroid gives exactly kSAHBuckets
		};
	for (int i = start; i < end; ++i) {
		const int prim = mPrimIndices[i];
		Bucket& b = buckets[bucketOf(prim)];
		++b.count;
		b.bounds.expand(primBounds[prim]);
	}

	// 2) split k = "buckets 0..k left, k+1.. right" (k = 0 .. kSAHBuckets-2): sweep once from each side
	constexpr int kSplits = kSAHBuckets - 1;
	int leftCount[kSplits], rightCount[kSplits];
	double leftArea[kSplits], rightArea[kSplits];
	AABB acc;
	int n = 0;
	for (int k = 0; k < kSplits; ++k) {                // left to right
		n += buckets[k].count;
		acc.expand(buckets[k].bounds);                  // an empty bucket's bounds change nothing
		leftCount[k] = n;
		leftArea[k] = n > 0 ? acc.surfaceArea() : 0.0;
	}
	acc = AABB();
	n = 0;
	for (int k = kSplits - 1; k >= 0; --k) {           // right to left
		n += buckets[k + 1].count;
		acc.expand(buckets[k + 1].bounds);
		rightCount[k] = n;
		rightArea[k] = n > 0 ? acc.surfaceArea() : 0.0;
	}

	// 3) cheapest split (both sides must have triangles)
	int best = -1;
	double bestCost = std::numeric_limits<double>::infinity();
	for (int k = 0; k < kSplits; ++k) {
		if (leftCount[k] == 0 || rightCount[k] == 0) continue;
		const double cost = kTraversalCost +
			kIntersectCost * (leftCount[k] * leftArea[k] + rightCount[k] * rightArea[k]) / nodeArea;
		if (cost < bestCost) { bestCost = cost; best = k; }
	}
	if (best < 0) return splitMedian(start, end, axis, primCentroids);   // should not happen when extent > 0

	// 4) leaf if it is cheaper (only for small nodes: big leaves make the leaf loop long)
	const int count = end - start;
	if (count <= kMaxPrimsInLeaf && count * kIntersectCost <= bestCost) return -1;

	// 5) partition: buckets 0..best to the left
	const auto midIt = std::partition(mPrimIndices.begin() + start, mPrimIndices.begin() + end,
		[&](int prim) { return bucketOf(prim) <= best; });
	const int mid = static_cast<int>(midIt - mPrimIndices.begin());
	if (mid == start || mid == end) return splitMedian(start, end, axis, primCentroids);   // safety
	return mid;
}

double BVH::sahCost() const {
	if (mNodes.empty()) return 0.0;
	const double rootArea = mNodes[0].bounds.surfaceArea();
	double cost = 0.0;
	for (const BVHNode& node : mNodes) {
		const double p = node.bounds.surfaceArea() / rootArea;   // probability that a ray through the root visits it
		cost += node.isLeaf() ? p * node.primCount * kIntersectCost : p * kTraversalCost;
	}
	return cost;
}

bool BVH::intersect(const Ray& ray, double tMin, double tMax, HitRecord& rec) const {
	if (mNodes.empty()) return false;

	Vec3 invDir(1.0 / ray.direction.x, 1.0 / ray.direction.y, 1.0 / ray.direction.z);
	int dirIsNeg[3] = { invDir.x < 0, invDir.y < 0, invDir.z < 0 };

	bool hit = false;
	double closestT = tMax;

	int stack[128];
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
			assert(stackSize + 2 <= 128); // ensure we don't overflow the stack)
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

	int stack[128];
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
			assert(stackSize + 2 <= 128); // ensure we don't overflow the stack)
			stack[stackSize++] = node.leftChild + 1 - dirIsNeg[node.splitAxis]; // push the child opposite to the ray direction first
			stack[stackSize++] = node.leftChild + dirIsNeg[node.splitAxis]; // push the child in the direction of the ray

		}
	}
	return false;
}