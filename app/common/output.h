#pragma once
#include"image/image.h"
#include<string>


bool savePPM(const Image& image, const std::string& filename);
bool savePFM(const Image& image, const std::string& filename);