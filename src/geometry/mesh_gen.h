#pragma once
#include "math/vec3.h"
#include "geometry/triangle.h"
#include<vector>

std::vector<Triangle> makeGridMesh(int nx, int ny, double width, double height, double z);
std::vector<Triangle> makeUvSphereMesh(int uSegments, int vSegments, double radius, const Point3& center);