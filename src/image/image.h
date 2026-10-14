#pragma once
#include<cassert>
#include <vector>
#include<string>
#include "math/vec3.h"

class Image {
	int width;
	int height;
	std::vector<Color> pixels;
public:
	Image(int width, int height) {
		assert(width > 0 && height > 0);
		this->width = width;
		this->height = height;
		pixels.resize(width * height);
	}

	int getWidth() const { return width; }
	int getHeight() const { return height; }

	const Color& at(int x, int y) const { 
		assert(x >= 0 && x < width && y >= 0 && y < height);
		return pixels[y * width + x]; 
	}
	Color& at(int x, int y) { 
		assert(x >= 0 && x < width && y >= 0 && y < height);
		return pixels[y * width + x]; 
	}
};

bool writePPM(const Image& image, const std::string& path);
bool writePFM(const Image& image, const std::string& path);
bool readPFM(const std::string& path, Image& out);