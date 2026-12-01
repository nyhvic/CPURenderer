#include"common/scene_presets.h"
#include"scene/scene_loader.h"
#include"math/vec3.h"

namespace {
	const Point3 kCornellCameraFrom(0.0, 1.0, 3.5);
	const Point3 kCornellCameraAt(0.0, 1.0, 0.0);
	const Vec3   kCornellCameraUp(0, 1, 0);
	constexpr double kCornellVFovDegrees = 45.0;
}

const std::vector<ScenePreset>& scenePresets() {
	static const std::vector<ScenePreset> presets = {
		{ "original", "CornellBox-Original.obj", "CornellBox-Original.mtl", kCornellCameraFrom, kCornellCameraAt, kCornellCameraUp, kCornellVFovDegrees },
		{ "mirror",   "CornellBox-Original.obj",   "CornellBox-Mirror.mtl",   kCornellCameraFrom, kCornellCameraAt, kCornellCameraUp, kCornellVFovDegrees },
		{ "glass",   "CornellBox-Original.obj",   "CornellBox-Glass.mtl",   kCornellCameraFrom, kCornellCameraAt, kCornellCameraUp, kCornellVFovDegrees },
		{ "mirrorglass",   "CornellBox-Original.obj",   "CornellBox-MirrorGlass.mtl",   kCornellCameraFrom, kCornellCameraAt, kCornellCameraUp, kCornellVFovDegrees },
		{ "sphere",       "CornellBox-Sphere.obj",     "CornellBox-Sphere.mtl",   kCornellCameraFrom, kCornellCameraAt, kCornellCameraUp, kCornellVFovDegrees },
		{ "spheremirror", "CornellBox-Sphere.obj",     "CornellBox-SphereMirror.mtl",   kCornellCameraFrom, kCornellCameraAt, kCornellCameraUp, kCornellVFovDegrees },
		{ "sphereglass",  "CornellBox-Sphere.obj",     "CornellBox-SphereGlass.mtl",   kCornellCameraFrom, kCornellCameraAt, kCornellCameraUp, kCornellVFovDegrees },
		{ "sphereflat",   "CornellBox-SphereFlat.obj", "CornellBox-Sphere.mtl",   kCornellCameraFrom, kCornellCameraAt, kCornellCameraUp, kCornellVFovDegrees }
	};
	return presets;
}
const ScenePreset* findScenePreset(const std::string& name){
		for (const auto& preset : scenePresets()) {
		if (name == preset.name) return &preset;
	}
	return nullptr;
}
bool loadScenePreset(const ScenePreset& preset, Scene& scene, BVHBuildMethod method){
	return loadScene(std::string(RENDERER_ASSET_DIR) + "/" + preset.objFile, std::string(RENDERER_ASSET_DIR) + "/" + preset.mtlFile, scene, method);
}
Camera makeCamera(const ScenePreset& preset, int width, int height) {
	return Camera(preset.cameraFrom, preset.cameraAt, preset.cameraUp, preset.vFovDegrees, width, height);
}