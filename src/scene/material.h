#pragma once
#include"math/vec3.h"

enum class MaterialType {
	Diffuse,
	Conductor, // perfect mirror with reflectance R and reflected direction w_r now, 
	// TODO : \eta, k
	Dielectric
};

struct Material {
	MaterialType type = MaterialType::Diffuse;
	Color albedo = Color(0.8, 0.8, 0.8); // diffuse : albedo, conductor : reflectance
	Color emission = Color(0, 0, 0);
	double ior = 1.5; // Dielectric only
};

inline bool isDelta(const Material& m) {
	return m.type == MaterialType::Conductor || m.type == MaterialType::Dielectric;
}	