#include "image/image.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>

static constexpr double kDisplayGamma = 2.2;

static int linearToSrgb8(double value) {
        double clamped = std::clamp(value, 0.0, 1.0);
        double encoded = std::pow(clamped, 1.0 / kDisplayGamma);
        return static_cast<int>(encoded * 255.0 + 0.5);
}

bool hasNaN(Color const& c) {
        return std::isnan(c.x) || std::isnan(c.y) || std::isnan(c.z);
}


bool writePPM(const Image& image, const std::string& path) {
    std::filesystem::path fsPath(path);
    if (fsPath.has_parent_path()) {
        std::filesystem::create_directories(fsPath.parent_path());
    }

    std::ofstream file(path);
    if (!file.is_open()) {
        return false;
    }

    file << "P3\n" << image.getWidth() << " " << image.getHeight() << "\n255\n";

    // same conversion as the viewer (clip, gamma, NaN -> magenta)
    const std::vector<uint8_t> rgb = toRGB8(image);
    for (size_t i = 0; i < rgb.size(); i += 3) {
        // uint8_t would be written as a character: print as a number
        file << static_cast<int>(rgb[i]) << " "
            << static_cast<int>(rgb[i + 1]) << " "
            << static_cast<int>(rgb[i + 2]) << "\n";
    }

    return static_cast<bool>(file);
}

bool writePFM(const Image& image, const std::string& path) {
    std::filesystem::path fsPath(path);
    if (fsPath.has_parent_path()) {
        std::filesystem::create_directories(fsPath.parent_path());
    }

    std::ofstream file(path, std::ios::binary);
    if (!file.is_open()) {
        return false;
    }


    file << "PF\n" << image.getWidth() << " " << image.getHeight() << "\n" << "-1.0\n";

    std::vector<float> row(image.getWidth() * 3);
    for (int y = image.getHeight() - 1; y >= 0; --y) {
        for (int x = 0; x < image.getWidth(); ++x) {
            const Color& c = image.at(x, y);
            row[3 * x] = static_cast<float>(c.x);
            row[3 * x + 1] = static_cast<float>(c.y);
            row[3 * x + 2] = static_cast<float>(c.z);
        }
        file.write(reinterpret_cast<char const*>(row.data()),
            static_cast<std::streamsize>(row.size() * sizeof(float)));
    }

    return static_cast<bool>(file);
}

bool readPFM(std::string const& path, Image& out) {
    std::ifstream file(path, std::ios::binary);
    if (!file) return false;

    // Header: "PF" <width> <height> <scale>
    std::string magic;
    int width = 0;
    int height = 0;
    double scale = 0.0;
    file >> magic >> width >> height >> scale;

    if (!file) return false;
    if (magic != "PF") return false;              // only 3-channel color PFM
    if (width <= 0 || height <= 0) return false;  // Image ctor asserts > 0
    if (scale >= 0.0) return false;               // only little endian (negative scale)

    // ">> scale" leaves the single whitespace after the header in the stream.
    // Skip it, or every float will be shifted by one byte.
    file.get();

    Image image(width, height);
    std::vector<float> row(static_cast<size_t>(width) * 3);
    std::streamsize const rowBytes = static_cast<std::streamsize>(row.size() * sizeof(float));

    // Rows are stored bottom to top
    for (int y = height - 1; y >= 0; --y) {
        file.read(reinterpret_cast<char*>(row.data()), rowBytes);
        if (!file) return false;                  // file too short

        for (int x = 0; x < width; ++x) {
            image.at(x, y) = Color(row[3 * x], row[3 * x + 1], row[3 * x + 2]);
        }
    }

    out = std::move(image);
    return true;
}

std::vector<uint8_t> toRGB8(const Image& image, double exposure) {
	std::vector<uint8_t> rgb;
	rgb.reserve(static_cast<size_t>(image.getWidth()) * static_cast<size_t>(image.getHeight()) * 3);
	for (int y = 0; y < image.getHeight(); ++y) {
		for (int x = 0; x < image.getWidth(); ++x) {
			const Color& color = image.at(x, y);
			Color scaledColor = color * exposure;
			if (hasNaN(scaledColor)) {
				rgb.push_back(255); // NaN debug color - magenta
				rgb.push_back(0);
				rgb.push_back(255);
				continue;
			}
			rgb.push_back(static_cast<uint8_t>(linearToSrgb8(scaledColor.x)));
			rgb.push_back(static_cast<uint8_t>(linearToSrgb8(scaledColor.y)));
			rgb.push_back(static_cast<uint8_t>(linearToSrgb8(scaledColor.z)));
		}
	}
	return rgb;
}