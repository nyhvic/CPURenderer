#pragma once
#include<string>
#include<iostream>
#include<vector>
#include"scene/material.h"	

struct NamedMaterial {
	std::string name;
	Material material;
};

bool loadMTL(std::istream& input, std::vector<NamedMaterial>& out);
bool loadMTL(const std::string& path, std::vector<NamedMaterial>& out);