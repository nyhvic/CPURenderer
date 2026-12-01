#include "scene/scene_loader.h"
#include <iostream>          
#include <utility>            
#include <vector>            
#include "scene/obj_loader.h" 
#include "scene/mtl_loader.h"


bool loadScene(const std::string& objPath, const std::string& mtlPath, Scene& scene, BVHBuildMethod method) {
    ObjMesh mesh;
	if (!loadOBJ(objPath, mesh)) {
		std::cerr << "Failed to load OBJ: " << objPath << "\n";
		return false;
	}

	std::vector<NamedMaterial> materials;
    if(!loadMTL(mtlPath, materials)) {
        std::cerr << "Failed to load MTL: " << mtlPath << "\n";
        return false;
    }

    Scene tempScene;
    if(!tempScene.build(std::move(mesh), method)) {
        std::cerr << "Failed to build scene: " << objPath << "\n";
        return false;
    }

    for (int id = 0; id < tempScene.materialCount(); ++id) {
        const std::string& name = tempScene.materialName(id);
        const NamedMaterial* found = nullptr;
        for (const NamedMaterial& nm : materials)
            if (nm.name == name) { found = &nm; break; }
        if (!found) {
            std::cerr << "material '" << name << "' used in OBJ but missing in MTL: " << mtlPath << "\n";
            return false;
        }
        tempScene.setMaterial(name, found->material);
    }

	tempScene.buildLights();

	scene = std::move(tempScene);
    return true;
}