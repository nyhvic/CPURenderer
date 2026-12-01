#include<iostream>
#include<string>
#include<charconv>
#include"core/camera.h"
#include"image/image.h"
#include"util/timer.h"
#include"scene/scene.h"
#include"render/renderer.h"
#include"common/scene_presets.h"
#include"common/output.h"

namespace {
	// TODO : performance arguments 

	struct CliOptions {
		// for cli, default values and command line options
		std::string sceneName = "original";
		int spp = 256;
		int maxDepth = 8;
		int rrDepth = 5;
		int width = 800;
		int height = 450;
		std::string out = "render";
		BVHBuildMethod bvhMethod = BVHBuildMethod::SAH;
	};

	enum class ParseResult { Ok, Help, Error };

	void printUsage(const CliOptions& defaults) {
		std::cout << "Usage: renderer [options]\n"
			<< "  --scene  <name>  scene preset (default " << defaults.sceneName << "):";
		for (const auto& preset : scenePresets()) std::cout << " " << preset.name;
		std::cout << "\n"
			<< "  --spp    <n>     samples per pixel, >= 1 (default " << defaults.spp << ")\n"
			<< "  --depth  <n>     max depth, >= 0 (default " << defaults.maxDepth << ")\n"
			<< "  --rr     <n>     Russian roulette start depth, >= 1, > depth disables (default " << defaults.rrDepth << ")\n"
			<< "  --width  <n>     image width, >= 1 (default " << defaults.width << ")\n"
			<< "  --height <n>     image height, >= 1 (default " << defaults.height << ")\n"
			<< "  --out    <name>  output file name without extension, writes .ppm and .pfm (default " << defaults.out << ")\n"
			<< "  --help           show this message\n"
			<< "  --bvh    <method> BVH build method, 'median' or 'sah' (default " << (defaults.bvhMethod == BVHBuildMethod::SAH ? "sah" : "median") << ")\n";
	}

	// whole text must be an integer >= minValue, out unchanged on failure
	bool parseInt(const std::string& text, int minValue, int& out) {
		int value = 0;
		auto [ptr, ec] = std::from_chars(text.data(), text.data() + text.size(), value);
		if (ec != std::errc() || ptr != text.data() + text.size() || value < minValue) return false;
		out = value;
		return true;
	}

	ParseResult parseArgs(int argc, char** argv, CliOptions& options) {
		for (int i = 1; i < argc; ++i) {
			const std::string arg = argv[i];
			if (arg == "--help") return ParseResult::Help;


			// it looks dirty...
			if (arg != "--scene" && arg != "--out" && arg != "--spp" && arg != "--depth" &&
				arg != "--rr" && arg != "--width" && arg != "--height" && arg != "--bvh") {
				std::cerr << "Unknown argument: " << arg << "\n";
				return ParseResult::Error;
			}
			if (i + 1 >= argc) {
				std::cerr << "Missing value for " << arg << "\n";
				return ParseResult::Error;
			}
			const std::string value = argv[++i];

			bool ok = true;
			if (arg == "--scene")       options.sceneName = value;
			else if (arg == "--out")    options.out = value;
			else if (arg == "--spp")    ok = parseInt(value, 1, options.spp);
			else if (arg == "--depth")  ok = parseInt(value, 0, options.maxDepth);
			else if (arg == "--rr")     ok = parseInt(value, 1, options.rrDepth);
			else if (arg == "--width")  ok = parseInt(value, 1, options.width);
			else if (arg == "--height") ok = parseInt(value, 1, options.height);
			else if (arg == "--bvh") {
				if (value == "median") options.bvhMethod = BVHBuildMethod::Median;
				else if (value == "sah") options.bvhMethod = BVHBuildMethod::SAH;
				else ok = false;
			}

			if (!ok) {
				std::cerr << "Invalid value for " << arg << ": " << value << "\n";
				return ParseResult::Error;
			}
		}
		return ParseResult::Ok;
	}
}

int main(int argc, char** argv) {

	CliOptions options;
	const ParseResult parseResult = parseArgs(argc, argv, options);

	// i think nothing is different between --help and invalid args, why --help should exist
	if (parseResult != ParseResult::Ok) {
		printUsage(CliOptions{});
		return parseResult == ParseResult::Help ? 0 : 1;
	}

	RendererSettings settings;
	settings.width = options.width;
	settings.height = options.height;
	settings.samplesPerPixel = options.spp;
	settings.seed = 42;
	settings.threadCount = 0;
	settings.integrator.mode = RenderMode::Path;
	settings.integrator.maxDepth = options.maxDepth;
	settings.integrator.rrDepth = options.rrDepth;
	const ScenePreset* scenePreset = findScenePreset(options.sceneName);

	if (!scenePreset) {
		std::cerr << "Unknown scene preset: " << options.sceneName << "\n";
		return 1;
	}

	Scene scene;
	{
		ScopedTimer timer("Load Scene");
		if (!loadScenePreset(*scenePreset, scene)) {
			std::cerr << "Failed to load scene: " << options.sceneName << "\n";
			return 1;
		}
	}

	std::cout << "Triangles : " << scene.triangleCount() << "\nMaterials : ";
	for (int id = 0; id < scene.materialCount(); ++id) std::cout << scene.materialName(id) << " ";
	std::cout << "\nLights : " << scene.lightCount() << ", total area " << scene.lightArea() << "\n";


	Camera camera = makeCamera(*scenePreset, settings.width, settings.height);

	//ProgressiveRenderer renderer(scene, camera, settings);

	Image image(1, 1);
	{   // render block
		ScopedTimer timer("Render");
		//renderer.addSamples(settings.samplesPerPixel);
		image = render(scene, camera, settings);
	}

	bool ok = savePPM(image, options.out + ".ppm");
	ok &= savePFM(image, options.out + ".pfm");

	return ok ? 0 : 1;
}