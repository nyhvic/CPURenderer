cmake_minimum_required(VERSION 3.20)
project(Renderer LANGUAGES CXX)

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

# ===========================================================================
# renderer_core — shared code used by both the renderer and the tests.
# Add every new .cpp (e.g. bvh.cpp) here. Header-only files need no entry.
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
)

# PUBLIC: propagated to every target that links renderer_core.
# Lets you write #include "math/vec3.h" relative to src/.
target_include_directories(renderer_core PUBLIC src)

# Output images go to <project root>/output instead of the build folder.
target_compile_definitions(renderer_core PUBLIC
    RENDERER_OUTPUT_DIR="${CMAKE_SOURCE_DIR}/output"
    RENDERER_ASSET_DIR="${CMAKE_SOURCE_DIR}/assets"
)

set_project_warnings(renderer_core)

# ===========================================================================
# renderer — the actual render program
# ===========================================================================
add_executable(renderer
    src/main.cpp
)
target_link_libraries(renderer PRIVATE renderer_core)
set_project_warnings(renderer)

# ===========================================================================
# renderer_tests — unit tests (assert-based: run in Debug)
# ===========================================================================
add_executable(renderer_tests
    tests/test_main.cpp
)
target_link_libraries(renderer_tests PRIVATE renderer_core)
set_project_warnings(renderer_tests)