#pragma once
#include<vector>
#include<string>
#include<iostream>
#include"geometry/triangle.h"

struct TriangleNormals {
	Vec3 n0, n1, n2;
	bool valid = false;
};

struct ObjMesh {
	std::vector<Triangle> triangles;
	std::vector<int> materialIDs;
	std::vector<std::string> materialNames;
	std::vector<TriangleNormals> normals;
};

bool loadOBJ(std::istream& input, ObjMesh& out); // called by another loadOBJ, and making test easy
bool loadOBJ(const std::string& path, ObjMesh& out);