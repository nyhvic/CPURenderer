#include "scene/mtl_loader.h"
#include <fstream>
#include <sstream>

namespace {

    // raw values of one newmtl block, converted to Material when the block ends
    struct MTLEntry {
        std::string name;
        Color kd = Color(0.8, 0.8, 0.8);
        Color ks = Color(0.0);
        Color ke = Color(0.0);
        int illum = 2;
        double ni = 0.0;          // 0 = not given
    };

    // "  Kd 0.63 0.065 0.05 # Red\r" → "Kd 0.63 0.065 0.05"
    std::string cleanLine(const std::string& raw) {
        std::string line = raw.substr(0, raw.find('#'));
        const char* ws = " \t\r\n";
        size_t begin = line.find_first_not_of(ws);
        if (begin == std::string::npos) return "";
        size_t end = line.find_last_not_of(ws);
        return line.substr(begin, end - begin + 1);
    }

    // reads exactly 3 non-negative numbers and nothing else
    bool readColor(std::istringstream& ss, Color& out) {
        double x, y, z;
        if (!(ss >> x >> y >> z)) return false;
        std::string extra;
        if (ss >> extra) return false;
        if (x < 0 || y < 0 || z < 0) return false;
        out = Color(x, y, z);
        return true;
    }

    //   MTLEntry → Material
    //   illum 3 → Conductor, albedo = ks
    //   illum 7 → Dielectric, ior = ni (ni <= 0 → return false)
    //   otherwise → Diffuse, albedo = kd
    //   always emission = ke
    bool toMaterial(const MTLEntry& e, Material& out) {
		if (e.illum == 3) {
			out.type = MaterialType::Conductor;
			out.albedo = e.ks;
		}
		else if (e.illum == 7) {
			if (e.ni <= 0) return false;
			out.type = MaterialType::Dielectric;
			out.ior = e.ni;
		}
		else {
			out.type = MaterialType::Diffuse;
			out.albedo = e.kd;
		}
		out.emission = e.ke;
        return true;
    }

    bool finishEntry(const MTLEntry& e, std::vector<NamedMaterial>& result) {
        for (const NamedMaterial& nm : result)
            if (nm.name == e.name) return false;          // duplicate newmtl
        Material m;
        if (!toMaterial(e, m)) return false;
        result.push_back({ e.name, m });
        return true;
    }

} // namespace

bool loadMTL(std::istream& in, std::vector<NamedMaterial>& out) {
    std::vector<NamedMaterial> result;
    MTLEntry current;
    bool hasCurrent = false;

    std::string raw;
    while (std::getline(in, raw)) {
        std::string line = cleanLine(raw);
        if (line.empty()) continue;

        std::istringstream ss(line);
        std::string tag;
        ss >> tag;

        if (tag == "newmtl") {
            if(hasCurrent){
                if (!finishEntry(current, result)) return false;
            }
            current = MTLEntry{};
            if (!(ss >> current.name)) return false;      // no name
            std::string extra;
            if (ss >> extra) return false;
            hasCurrent = true;
            continue;
        }

		if (tag == "Kd") {
			if (!hasCurrent) return false;
			if (!readColor(ss, current.kd)) return false;
		}
		else if (tag == "Ks") {
			if (!hasCurrent) return false;
			if (!readColor(ss, current.ks)) return false;
		}
		else if (tag == "Ke") {
			if (!hasCurrent) return false;
			if (!readColor(ss, current.ke)) return false;
		}
		else if (tag == "illum") {
            if (!hasCurrent) return false;
			int illum;
			if (!(ss >> illum)) return false;
			std::string extra;
			if (ss >> extra) return false;
			current.illum = illum;
		}
		else if (tag == "Ni") {
            if (!hasCurrent) return false;
			double ni;
			if (!(ss >> ni)) return false;
			std::string extra;
			if (ss >> extra) return false;
			if (ni <= 0) return false;
			current.ni = ni;
		}
    }

	if (hasCurrent) {
		if (!finishEntry(current, result)) return false;
	}

    out = std::move(result);
    return true;
}

bool loadMTL(const std::string& path, std::vector<NamedMaterial>& out) {
    std::ifstream file(path);
    if (!file) return false;
    return loadMTL(file, out);
}