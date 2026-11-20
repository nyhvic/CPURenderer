#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl2.h>	
#include <iostream>
#include<sstream>
#include"common/scene_presets.h"
#include"render/renderer.h"
#include"util/timer.h"
#include"common/output.h"

const unsigned int kWidth = 800;
const unsigned int kHeight = 450;
const unsigned int kDisplayScale = 2;

int main() {

	std::ostringstream oss;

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

		ImGui::Begin("Renderer");
		ImGui::Text("%d spp | render %.1f ms | %.0f fps",
			renderer.sampleCount(), renderMs, ImGui::GetIO().Framerate);
		ImGui::SliderFloat("Exposure", &exposure, 0.1f, 10.0f, "%.2f", ImGuiSliderFlags_Logarithmic);
		ImGui::Checkbox("Pause", &paused);
		if (ImGui::InputInt("Target spp", &targetSpp)) targetSpp = std::max(0, targetSpp);
		if (ImGui::Button("Reset")) resetRequested = true;
		ImGui::SameLine();
		if (ImGui::Button("Save PFM")) saveRequested = true;
		if (!lastSaved.empty()) ImGui::Text("saved: %s", lastSaved.c_str());
		ImGui::End();

		if (!ImGui::GetIO().WantCaptureKeyboard) {
			if (ImGui::IsKeyPressed(ImGuiKey_R, false)) resetRequested = true;
			if (ImGui::IsKeyPressed(ImGuiKey_Escape, false)) glfwSetWindowShouldClose(window, GLFW_TRUE);
		}

		if (resetRequested) renderer.reset();
		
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