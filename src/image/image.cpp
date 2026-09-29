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


bool writePPM(Image const& image, std::string const& path) {
    std::filesystem::path fsPath(path);
    if (fsPath.has_parent_path()) {
        std::filesystem::create_directories(fsPath.parent_path());
    }

    std::ofstream file(path);
    if (!file.is_open()) {
        return false;
    }


    file << "P3\n" << image.getWidth() << " " << image.getHeight() << "\n255\n";

    for (int y = 0; y < image.getHeight(); ++y) {
        for (int x = 0; x < image.getWidth(); ++x) {
            Color const& color = image.at(x, y);

            if (hasNaN(color)) {
				file << "255 0 255\n";   // NaN debug color - magenta
                continue;
            }

            file << linearToSrgb8(color.x) << " "
                << linearToSrgb8(color.y) << " "
                << linearToSrgb8(color.z) << "\n";
        }
    }

    return static_cast<bool>(file);
}