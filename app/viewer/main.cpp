#include<GLFW/glfw3.h>
#include<imgui.h>
#include<imgui_impl_glfw.h>
#include<imgui_impl_opengl2.h>	
#include<iostream>
#include<sstream>
#include<algorithm>
#include<cmath>
#include"common/scene_presets.h"
#include"render/renderer.h"
#include"util/timer.h"
#include"common/output.h"

namespace {
	constexpr int kWidth = 800;
	constexpr int kHeight = 450;
	constexpr int kDisplayScale = 2;
	constexpr double kRotateSpeed = 0.005;
	constexpr double kMaxPitch = 89.0 * kPi / 180.0;
	constexpr double kZoomStep = 0.9;
	constexpr double kMinDistance = 0.5;
	constexpr double kMaxDistance = 10.0;
}

namespace { // struct seem dirty, split?
	struct OrbitCamera {
		Point3 target;
		double distance = 0.0;
		double yaw = 0.0;
		double pitch = 0.0;

		Point3 lookFrom() const;   // target + distance * (cos(pitch)·sin(yaw), sin(pitch), cos(pitch)·cos(yaw))
	};
	OrbitCamera orbitFromPreset(const ScenePreset & preset);

	Point3 OrbitCamera::lookFrom()const {
		return target + distance * Vec3{ std::cos(pitch) * std::sin(yaw), std::sin(pitch), std::cos(pitch) * std::cos(yaw) };
	}

	OrbitCamera orbitFromPreset(const ScenePreset & preset) {
		OrbitCamera ret;
		Vec3 offset = preset.cameraFrom - preset.cameraAt;
		ret.target = preset.cameraAt;
		ret.distance = length(offset);
		ret.pitch = std::asin(offset.y / ret.distance);
		ret.yaw = std::atan2(offset.x, offset.z);
		return ret;
	}
}

int main() {
	// init renderer
	RendererSettings settings;
	settings.width = kWidth;
	settings.height = kHeight;
	settings.seed = 42;
	settings.threadCount = 0;
	settings.integrator.mode = RenderMode::Path;
	settings.integrator.maxDepth = 8;
	settings.integrator.rrDepth = 5;
	const ScenePreset* scenePreset = findScenePreset("original");
	IntegratorSettings integrator = settings.integrator;

	if (!scenePreset) {
		std::cerr << "Unknown scene preset: " << "original" << "\n";
		return 1;
	}

	Scene scene;
	if (!loadScenePreset(*scenePreset, scene)) {
		std::cerr << "Failed to load scene: " << "original" << "\n";
		return 1;
	}

	Camera camera = makeCamera(*scenePreset, settings.width, settings.height);
	OrbitCamera orbit = orbitFromPreset(*scenePreset);

	ProgressiveRenderer renderer(scene, camera, settings);

	if (!glfwInit()) {
		return 1;
	}

	glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);

	GLFWwindow* window = glfwCreateWindow(settings.width * kDisplayScale, settings.height * kDisplayScale, "renderer viewer", nullptr, nullptr);
	if (!window) {
		glfwTerminate();
		return 1;
	}

	glfwMakeContextCurrent(window);
	glfwSwapInterval(1); // vsync

	// imgui init
	IMGUI_CHECKVERSION();
	ImGui::CreateContext();
	ImGui_ImplGlfw_InitForOpenGL(window, true);
	ImGui_ImplOpenGL2_Init();

	// init texture
	GLuint texture = 0;
	glGenTextures(1, &texture);
	glBindTexture(GL_TEXTURE_2D, texture);

	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);

	glPixelStorei(GL_UNPACK_ALIGNMENT, 1);

	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, settings.width, settings.height, 0, GL_RGB, GL_UNSIGNED_BYTE, nullptr);

	Timer timer;

	float exposure = 1.0f;     
	bool paused = false;
	int targetSpp = 0; // 0 - no limit
	double renderMs = 0.0;     
	std::string lastSaved;

	while (!glfwWindowShouldClose(window))
	{	
		glfwPollEvents();
		ImGui_ImplOpenGL2_NewFrame();
		ImGui_ImplGlfw_NewFrame();
		ImGui::NewFrame();

		bool resetRequested = false;
		bool saveRequested = false;
		bool resetViewRequested = false;
		bool integratorChanged = false;
		int modeIndex = static_cast<int>(integrator.mode); // order must match enum RenderMode in integrator.h

		ImGui::Begin("Renderer");
		ImGui::Text("%d spp | render %.1f ms | %.0f fps",
			renderer.sampleCount(), renderMs, ImGui::GetIO().Framerate);
		ImGui::SliderFloat("Exposure", &exposure, 0.1f, 10.0f, "%.2f", ImGuiSliderFlags_Logarithmic);
		ImGui::Checkbox("Pause", &paused);
		if (ImGui::InputInt("Target spp", &targetSpp)) targetSpp = std::max(0, targetSpp);
		if (ImGui::Button("Reset View")) resetViewRequested = true;
		if (ImGui::Button("Reset")) resetRequested = true;
		ImGui::SameLine();
		if (ImGui::Combo("Mode", &modeIndex, "Normal\0MaterialID\0Visibility\0Direct\0PathBSDF\0Path\0")) {
			integrator.mode = static_cast<RenderMode>(modeIndex);
			integratorChanged = true;
		}
		integratorChanged |= ImGui::SliderInt("Max depth", &integrator.maxDepth, 0, 16);
		integratorChanged |= ImGui::SliderInt("RR depth", &integrator.rrDepth, 1, 17);
		if (ImGui::Button("Save PFM")) saveRequested = true;
		if (!lastSaved.empty()) ImGui::Text("saved: %s", lastSaved.c_str());
		ImGui::End();

		ImGuiIO& io = ImGui::GetIO();
		bool cameraChanged = false;

		if (!io.WantCaptureKeyboard) {
			if (ImGui::IsKeyPressed(ImGuiKey_R, false)) resetRequested = true;
			if (ImGui::IsKeyPressed(ImGuiKey_Escape, false)) glfwSetWindowShouldClose(window, GLFW_TRUE);
		}

		if (!io.WantCaptureMouse) {                               
			if (ImGui::IsMouseDown(ImGuiMouseButton_Left) &&
				(io.MouseDelta.x != 0.0f || io.MouseDelta.y != 0.0f)) {
				orbit.yaw -= io.MouseDelta.x * kRotateSpeed;      
				orbit.pitch += io.MouseDelta.y * kRotateSpeed;
				orbit.pitch = std::clamp(orbit.pitch, -kMaxPitch, kMaxPitch);
				cameraChanged = true;
			}
			if (io.MouseWheel != 0.0f) {
				orbit.distance *= std::pow(kZoomStep, io.MouseWheel);
				orbit.distance = std::clamp(orbit.distance, kMinDistance, kMaxDistance);
				cameraChanged = true;
			}
		}
		if (resetViewRequested) { orbit = orbitFromPreset(*scenePreset); cameraChanged = true; }

		if (cameraChanged) {
			renderer.setCamera(Camera(orbit.lookFrom(), orbit.target, Vec3(0, 1, 0),
				scenePreset->vFovDegrees, settings.width, settings.height));
		}

		if (resetRequested) renderer.reset();

		if (integratorChanged) renderer.setIntegratorSettings(integrator);
		
		const bool reachedTarget = targetSpp > 0 && renderer.sampleCount() >= targetSpp;
		if (!paused && !reachedTarget) {
			timer.reset();
			renderer.addSamples(1); // add 1 spp per frame
			renderMs = timer.elapsedMs();
		}

		const Image image = renderer.image();
		if (saveRequested) {
			std::ostringstream name;
			name << "viewer_" << scenePreset->name << "_d" << settings.integrator.maxDepth << "_" << renderer.sampleCount() << "spp.pfm";
			savePFM(image, name.str());
			lastSaved = name.str();

		}
		const std::vector<uint8_t> rgb = toRGB8(image, exposure);
		        
		ImGui::Render();                  

		glClearColor(0.2f, 0.3f, 0.3f, 1.0f);
		glClear(GL_COLOR_BUFFER_BIT);

		glBindTexture(GL_TEXTURE_2D, texture);
		glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, settings.width, settings.height, GL_RGB, GL_UNSIGNED_BYTE, rgb.data());

		int fbWidth = 0, fbHeight = 0;
		glfwGetFramebufferSize(window, &fbWidth, &fbHeight);
		glViewport(0, 0, fbWidth, fbHeight);        

		glEnable(GL_TEXTURE_2D);
		glBegin(GL_QUADS);                          
		glTexCoord2f(0, 1); glVertex2f(-1, -1); 
		glTexCoord2f(1, 1); glVertex2f(1, -1);
		glTexCoord2f(1, 0); glVertex2f(1, 1);  
		glTexCoord2f(0, 0); glVertex2f(-1, 1);
		glEnd();
		glDisable(GL_TEXTURE_2D);

		ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());

		glfwSwapBuffers(window);
	}

	ImGui_ImplOpenGL2_Shutdown();
	ImGui_ImplGlfw_Shutdown();
	ImGui::DestroyContext();

	glDeleteTextures(1, &texture);
	glfwDestroyWindow(window);
	glfwTerminate();

	return 0;
}