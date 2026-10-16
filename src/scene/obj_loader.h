#pragma once
#include<vector>
#include<string>
#include<iostream>
#include"geometry/triangle.h"

struct ObjMesh {
	std::vector<Triangle> triangles;
	std::vector<int> materialIDs;
	std::vector<std::string> materialNames;
};

bool loadOBJ(std::istream& input, ObjMesh& out); // called by another loadOBJ, and making test easy
bool loadOBJ(const std::string& path, ObjMesh& out);