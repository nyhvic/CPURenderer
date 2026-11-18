#pragma once
#include<cassert>
#include <vector>
#include<string>
#include "math/vec3.h"

class Image {
	int mWidth;
	int mHeight;
	std::vector<Color> mPixels;
public:
	Image(int width, int height) {
		assert(width > 0 && height > 0);
		this->mWidth = width;
		this->mHeight = height;
		mPixels.resize(width * height);
	}

	int getWidth() const { return mWidth; }
	int getHeight() const { return mHeight; }

	const Color& at(int x, int y) const { 
		assert(x >= 0 && x < mWidth && y >= 0 && y < mHeight);
		return mPixels[y * mWidth + x]; 
	}
	Color& at(int x, int y) { 
		assert(x >= 0 && x < mWidth && y >= 0 && y < mHeight);
		return mPixels[y * mWidth + x];
	}
};

bool writePPM(const Image& image, const std::string& path);
bool writePFM(const Image& image, const std::string& path);
bool readPFM(const std::string& path, Image& out);