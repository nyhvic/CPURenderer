#pragma once
#include"math/vec3.h"
#include"core/camera.h"
#include"scene/scene.h"
#include<vector>
#include<string>

struct ScenePreset {
    const char* name;        // "original", "glass", ... 
    const char* objFile;     // file name in assets directory
    const char* mtlFile;
    Point3 cameraFrom;
    Point3 cameraAt;
    Vec3   cameraUp;
    double vFovDegrees;
};

const std::vector<ScenePreset>& scenePresets();               // all list of presets
const ScenePreset* findScenePreset(const std::string& name); // nullptr if not found
bool loadScenePreset(const ScenePreset& preset, Scene& scene, BVHBuildMethod method = BVHBuildMethod::SAH);
Camera makeCamera(const ScenePreset& preset, int width, int height);