cmake_minimum_required(VERSION 3.20)
project(Renderer LANGUAGES CXX)

# ---- C++ 표준 ----
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)   # 컴파일러 전용 확장(gnu++17 등) 끄고 표준만 사용

# ---- 기본 빌드 타입: Release ----
# 빌드 타입을 지정하지 않았을 때만 적용 (VS의 x64-Debug/x64-Release 선택은 그대로 우선)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# ---- 실행 파일 ----
add_executable(renderer
    src/main.cpp
    src/image/image.cpp
)

# #include "math/vec3.h" 처럼 src/ 기준 경로로 include 가능하게
target_include_directories(renderer PRIVATE src)

# 출력 이미지 폴더를 프로젝트 루트/output 으로 고정
# (코드에서 RENDERER_OUTPUT_DIR 매크로 사용 → 빌드 폴더 안에 PPM이 묻히지 않음)
target_compile_definitions(renderer PRIVATE
    RENDERER_OUTPUT_DIR="${CMAKE_SOURCE_DIR}/output"
)

# ---- 경고 ----
if(MSVC)
    # /utf-8: 한글 주석 때문에 생기는 C4819 경고/깨짐 방지
    target_compile_options(renderer PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(renderer PRIVATE -Wall -Wextra -Wpedantic)
endif()
