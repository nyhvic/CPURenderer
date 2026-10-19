#pragma once
#include"math/vec3.h"

struct Material {
	Color albedo = Color(0.8, 0.8, 0.8);
	Color emission = Color(0, 0, 0);
};