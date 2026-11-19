#include <GLFW/glfw3.h>
#include <iostream>
#include<sstream>
#include<iomanip>
#include"common/scene_presets.h"
#include"render/renderer.h"
#include"util/timer.h"

const unsigned int kWidth = 800;
const unsigned int kHeight = 450;

int main(void) {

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

	glfwInitHint(GLFW_RESIZABLE, GLFW_FALSE);

	GLFWwindow* window = glfwCreateWindow(settings.width, settings.height, "renderer viewer", nullptr, nullptr);
	if (!window) {
		glfwTerminate();
		return 1;
	}

	glfwMakeContextCurrent(window);
	glfwSwapInterval(1); // vsync

	// init texture
	GLuint texture = 0;
	glGenTextures(1, &texture);
	glBindTexture(GL_TEXTURE_2D, texture);

	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);

	glPixelStorei(GL_UNPACK_ALIGNMENT, 1);

	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, settings.width, settings.height, 0, GL_RGB, GL_UNSIGNED_BYTE, nullptr);

	Timer timer;

	while (!glfwWindowShouldClose(window))
	{	
		glfwPollEvents();
		if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
			glfwSetWindowShouldClose(window, true);

		else if (glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS) 
			renderer.reset();

		glClearColor(0.2f, 0.3f, 0.3f, 1.0f);
		glClear(GL_COLOR_BUFFER_BIT);

		oss.str("");
		oss.clear();

		timer.reset();
		renderer.addSamples(1); // add 1 spp per frame
		std::vector<uint8_t> rgb = toRGB8(renderer.image(), 1.0);

		glBindTexture(GL_TEXTURE_2D, texture);
		glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, settings.width, settings.height, GL_RGB, GL_UNSIGNED_BYTE, rgb.data());

		double elapsed = timer.elapsedMs();
		oss << std::fixed << std::setprecision(1) << "renderer viewer - " << renderer.sampleCount() << " spp - " << elapsed << " ms";
		glfwSetWindowTitle(window, oss.str().c_str());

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

		glfwSwapBuffers(window);
	}

	glDeleteTextures(1, &texture);
	glfwDestroyWindow(window);
	glfwTerminate();

	return 0;
}