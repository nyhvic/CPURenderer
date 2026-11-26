#include "obj_loader.h"
#include<fstream>
#include<sstream>
#include<algorithm>
#include<string>
#include<vector>
#include<charconv>
#include<string_view>

// one OBJ index (1-based, negative = from the end) → 0-based, range checked against count
static bool parseObjIndex(std::string_view text, int count, int& out);
// "v", "v/vt", "v//vn", "v/vt/vn" → vertex index and (if present) normal index
static bool parseFaceVertex(const std::string& token, int vertexCount, int normalCount,int& vertex, int& normal, bool& hasNormal);

static int findOrAddMaterial(std::vector<std::string>& names, const std::string& name);

// one OBJ index: 1-based, negative = from the end (-1 = last one so far) → 0-based, checked against count
static bool parseObjIndex(std::string_view text, int count, int& out) {
	int value = 0;
	auto [ptr, ec] = std::from_chars(text.data(), text.data() + text.size(), value);
	if (ec != std::errc() || ptr != text.data() + text.size()) return false;   // empty or not a whole number
	if (value == 0) return false;
	value = value > 0 ? value - 1 : count + value;
	if (value < 0 || value >= count) return false;
	out = value;
	return true;
}

// "v", "v/vt", "v//vn", "v/vt/vn" → vertex index, and normal index when there is a third field
static bool parseFaceVertex(const std::string& token, int vertexCount, int normalCount,
	int& vertex, int& normal, bool& hasNormal) {
	const std::string_view s(token);
	const size_t slash1 = s.find('/');
	if (!parseObjIndex(s.substr(0, slash1), vertexCount, vertex)) return false;   // npos → whole token

	hasNormal = false;
	if (slash1 == std::string_view::npos) return true;                            // "v"
	const size_t slash2 = s.find('/', slash1 + 1);
	if (slash2 == std::string_view::npos) return true;                            // "v/vt": texture ignored
	if (!parseObjIndex(s.substr(slash2 + 1), normalCount, normal)) return false;  // "v//vn", "v/vt/vn"
	hasNormal = true;
	return true;
}

static int findOrAddMaterial(std::vector<std::string>& names, const std::string& name) {
	auto it = std::find(names.begin(), names.end(), name);
	if (it != names.end()) {
		return static_cast<int>(std::distance(names.begin(), it));
	}
	names.push_back(name);
	return static_cast<int>(names.size() - 1);
}


bool loadOBJ(std::istream& input, ObjMesh& out) {
	std::vector<Point3> vertices;
	std::vector<Vec3> normals;
	ObjMesh result;
	int currentMaterial = -1;
	std::string line;
	std::vector<int> face;
	std::vector<int> faceNormals;

	while (std::getline(input, line)) {
		std::istringstream ls(line);
		std::string tag;
		ls >> tag;

		if (tag.empty() || tag[0] == '#') continue;

		if (tag == "v") {
			double x, y, z;
			if (!(ls >> x >> y >> z)) return false;
			vertices.emplace_back(x, y, z);
		}

		else if (tag == "usemtl") {
			std::string name;
			ls >> name;
			currentMaterial = findOrAddMaterial(result.materialNames, name);
		}

		else if (tag == "f") {
			face.clear();
			faceNormals.clear();
			int withNormal = 0;
			std::string token;
			while (ls >> token) {
				int vi = 0, ni = 0;
				bool hasN = false;
				const int vertexCount = static_cast<int>(vertices.size());
				const int normalCount = static_cast<int>(normals.size());
				if (!parseFaceVertex(token, vertexCount, normalCount, vi, ni, hasN))return false;
				face.push_back(vi);
				faceNormals.push_back(ni);
				if (hasN)++withNormal;
			}
			if (face.size() < 3)return false;
			if (currentMaterial < 0) currentMaterial = findOrAddMaterial(result.materialNames, "default");
			if (withNormal != 0 && withNormal != face.size()) return false;   // mixed face
			const bool faceHasNormals = (withNormal == face.size());

			for (size_t k = 1; k + 1 < face.size(); ++k) {
				result.triangles.push_back(Triangle(vertices[face[0]], vertices[face[k]], vertices[face[k + 1]]));
				result.materialIDs.push_back(currentMaterial);
				TriangleNormals tn;                        // valid = false
				if (faceHasNormals) {
					tn.n0 = normals[faceNormals[0]];
					tn.n1 = normals[faceNormals[k]];
					tn.n2 = normals[faceNormals[k + 1]];
					tn.valid = true;
				}
				result.normals.push_back(tn);              // always: same length as triangles
			}
		}

		else if (tag == "vn") {
			double x, y, z;
			if (!(ls >> x >> y >> z)) return false;
			Vec3 n(x, y, z);
			if (length(n) < 1e-12) return false;   // can't normalize
			normals.push_back(normalize(n));
		}
	}

	out = std::move(result);
	return true;
}

bool loadOBJ(const std::string& path, ObjMesh& out) {
	std::ifstream file(path);
	if (!file) return false;
	return loadOBJ(file, out);
}