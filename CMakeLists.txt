cmake_minimum_required(VERSION 3.20)
project(Renderer LANGUAGES CXX)
enable_testing()

# ---- C++ standard ----
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)   # standard C++ only (no gnu++17 etc.)

# ---- Default build type: Release ----
# Only applies when no build type is given.
# (VS presets like x64-Debug / x64-Release still take priority.)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# ---- Warning flags (applied per target) ----
function(set_project_warnings target)
    if(MSVC)
        # /utf-8: source files contain Korean comments (avoids C4819)
        target_compile_options(${target} PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

# ---- Project folders (app and tests only; renderer_core knows no paths) ----
# Output images go to <project root>/output instead of the build folder.
set(RENDERER_PATH_DEFINITIONS
    RENDERER_OUTPUT_DIR="${CMAKE_SOURCE_DIR}/output"
    RENDERER_ASSET_DIR="${CMAKE_SOURCE_DIR}/assets"
)

# ===========================================================================
# renderer_core — the renderer itself (math, BVH, scene, BSDF, integrator, render loop).
# Add every new .cpp here. Header-only files need no entry.
# No file paths, no console output policy: those belong to app/.
# ===========================================================================
add_library(renderer_core STATIC
    src/image/image.cpp
    src/geometry/mesh_gen.cpp
    src/accel/bvh.cpp
    src/scene/obj_loader.cpp
    src/scene/mtl_loader.cpp
    src/scene/scene_loader.cpp
    src/scene/scene.cpp
    src/render/integrator.cpp
    src/render/renderer.cpp
    src/scene/light_sampler.cpp
)

# PUBLIC: propagated to every target that links renderer_core.
# Lets you write #include "math/vec3.h" relative to src/.
target_include_directories(renderer_core PUBLIC src)
set_project_warnings(renderer_core)

# ===========================================================================
# renderer_app_common — shared by the executables (cli now, viewer on Day 25):
# scene presets, camera presets, image output
# ===========================================================================
add_library(renderer_app_common STATIC
    app/common/scene_presets.cpp
    app/common/output.cpp
)

# #include "common/scene_presets.h" relative to app/
target_include_directories(renderer_app_common PUBLIC app)
target_link_libraries(renderer_app_common PUBLIC renderer_core)
target_compile_definitions(renderer_app_common PUBLIC ${RENDERER_PATH_DEFINITIONS})
set_project_warnings(renderer_app_common)

# ===========================================================================
# renderer — command line render program
# ===========================================================================
add_executable(renderer
    app/cli/main.cpp
)
target_link_libraries(renderer PRIVATE renderer_app_common)
set_project_warnings(renderer)

# ===========================================================================
# renderer_tests — unit tests (assert-based: run in Debug)
# Links renderer_core only; the folders are given directly (scene loader / PFM tests).
# ===========================================================================
add_executable(renderer_tests
    tests/test_main.cpp
    tests/test_util.cpp
    tests/test_math.cpp
    tests/test_image.cpp
    tests/test_geometry.cpp
    tests/test_bvh.cpp
    tests/test_scene.cpp
    tests/test_sampling.cpp
    tests/test_bsdf.cpp
    tests/test_integrator.cpp
    tests/test_renderer.cpp
)
target_link_libraries(renderer_tests PRIVATE renderer_core)
target_compile_definitions(renderer_tests PRIVATE ${RENDERER_PATH_DEFINITIONS})
set_project_warnings(renderer_tests)
# ctest runs the unit tests (CI: ctest --test-dir build -C Debug)
add_test(NAME renderer_tests COMMAND renderer_tests)

# ===========================================================================
# renderer_viewer — realtime viewer (GLFW + OpenGL), off in CI
# ===========================================================================
option(RENDERER_BUILD_VIEWER "Build the realtime viewer (downloads GLFW)" ON)

if(RENDERER_BUILD_VIEWER)
    include(FetchContent)
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(glfw
        GIT_REPOSITORY https://github.com/glfw/glfw.git
        GIT_TAG 3.4
        GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(glfw)
    find_package(OpenGL REQUIRED)

    add_executable(renderer_viewer app/viewer/main.cpp)
    target_link_libraries(renderer_viewer PRIVATE renderer_app_common imgui)
    set_project_warnings(renderer_viewer)

    FetchContent_Declare(imgui
        GIT_REPOSITORY https://github.com/ocornut/imgui.git
        GIT_TAG v1.91.5
        GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(imgui)          # no CMakeLists in imgui: only downloads

    add_library(imgui STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_demo.cpp 
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl2.cpp)
    target_include_directories(imgui PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
    target_link_libraries(imgui PUBLIC glfw OpenGL::GL)

    endif()