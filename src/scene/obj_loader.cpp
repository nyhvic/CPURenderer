#include "obj_loader.h"
#include<fstream>
#include<sstream>
#include<algorithm>
#include<string>
#include<vector>
#include<charconv>

static bool parseIndex(const std::string& token, int vertexCount, int& outIndex);
static int findOrAddMaterial(std::vector<std::string>& names, const std::string& name);

static bool parseIndex(const std::string& token, int vertexCount, int& outIndex) {
	// f 1/4/7 2/5/8 3/6/9
	size_t end = token.find('/');
	if (end == std::string::npos)end = token.size();
	int value = 0;
	auto [ptr, ec] = std::from_chars(token.data(), token.data() + end, value);
	if (ec != std::errc() || ptr != token.data() + end) return false;
	
	if (value == 0) return false;

	if (value > 0)  value = value - 1;
	else value = vertexCount + value;

	if (value < 0 || value >= vertexCount) return false;
	outIndex = value;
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
	ObjMesh result;
	int currentMaterial = -1;
	std::string line;
	std::vector<int> face;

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
			std::string token;
			while (ls >> token) {
				int idx = 0;
				if (!parseIndex(token, static_cast<int>(vertices.size()), idx))return false;
				face.push_back(idx);
			}
			if (face.size() < 3)return false;
			if (currentMaterial < 0) currentMaterial = findOrAddMaterial(result.materialNames, "default");
			for (size_t k = 1; k + 1 < face.size(); ++k) {
				result.triangles.push_back(Triangle(vertices[face[0]], vertices[face[k]], vertices[face[k + 1]]));
				result.materialIDs.push_back(currentMaterial);
			}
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