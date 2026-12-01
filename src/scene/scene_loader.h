#pragma once
#include <string>
#include"scene/scene.h"
#include"accel/bvh.h"

// loadOBJ → build → loadMTL → material for every OBJ material name → buildLights
// Fails if a file cannot be read or an OBJ material is missing in the MTL.
bool loadScene(const std::string& objPath, const std::string& mtlPath, Scene& scene, BVHBuildMethod method = BVHBuildMethod::SAH);