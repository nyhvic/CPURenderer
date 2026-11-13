#include"common/output.h"
#include<iostream>

bool savePPM(const Image& image, const std::string& filename) {
    std::string path = std::string(RENDERER_OUTPUT_DIR) + "/" + filename;
    if (!writePPM(image, path)) {
        std::cerr << "Failed to write : " << path << "\n";
        return false;
    }
    std::cout << "Wrote: " << path << "\n";
    return true;
}

bool savePFM(const Image& image, const std::string& filename) {
    std::string path = std::string(RENDERER_OUTPUT_DIR) + "/" + filename;
    if (!writePFM(image, path)) {
        std::cerr << "Failed to write PFM : " << path << "\n";
        return false;
    }
    std::cout << "Wrote: " << path << "\n";
    return true;
}