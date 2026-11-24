#pragma once
// Shared helpers for the unit tests (split from test_main.cpp, Day 26).
// Module-local helpers stay static in their own test_*.cpp.

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "math/vec3.h"
#include "image/image.h"
#include "geometry/triangle.h"
#include "util/rng.h"
#include "scene/obj_loader.h"
#include "scene/scene.h"

// ---------------------------------------------------------------------------
// 공통 상수
// ---------------------------------------------------------------------------
inline constexpr int kTestWidth = 400;   // 정사각형이 아닌 크기 → 너비/높이 뒤바뀜 버그 검출
inline constexpr int kTestHeight = 225;
inline constexpr double kInf = std::numeric_limits<double>::infinity();

// 두 double이 eps 이내로 같은지
bool approx(double a, double b, double eps = 1e-9);

// 두 Vec3의 모든 성분이 eps 이내로 같은지
bool approx(Vec3 const& a, Vec3 const& b, double eps = 1e-9);

// output/ 에 PPM 저장 후 경로 출력, 실패 시 false
bool savePPM(Image const& image, std::string const& filename);

struct Point2 {
    double x = 0.0;
    double y = 0.0;
};

// [0, 1)² 의 점들을 이미지에 찍기. 같은 픽셀에 여러 번 찍히면 밝아짐 (밀도 확인용)
void plotPoints2D(Image& image, std::vector<Point2> const& points,
    Color const& color, double intensity = 0.35);

std::string outputPath(const std::string& filename);

// 문자열을 OBJ 로 읽기
bool loadObjString(const std::string& text, ObjMesh& out);

// 점 p 의 무게중심 좌표 (b0, b1, b2). p 가 삼각형 평면 위에 있다고 가정
Vec3 barycentricOf(const Triangle& tri, const Point3& p);

// 삼각형 평면 위 + 삼각형 안 (경계 포함, eps 여유)
bool onTriangle(const Triangle& tri, const Point3& p, double eps = 1e-9);

// ---------------------------------------------------------------------------
// Scene materials / lights
// ---------------------------------------------------------------------------
// 테스트 씬:
//   floor  : 4×4 바닥 (y = 0), 광원 아님
//   lightA : y = 2 의 1×1 사각형, 아래(-y)를 향함 → 삼각형 2개, 넓이 0.5 씩
//   lightB : y = 2 의 2×1 사각형, 아래를 향함   → 삼각형 2개, 넓이 1.0 씩
//   lightA 재질의 넓이 0 삼각형 1개 (세 점이 한 직선) → 광원 목록에서 빠져야 함
inline constexpr const char* kLightTestObj =
"v -2 0 -2\nv 2 0 -2\nv 2 0 2\nv -2 0 2\n"          // 1-4  floor
"v 0 2 0\nv 1 2 0\nv 1 2 1\nv 0 2 1\n"              // 5-8  lightA
"v -3 2 0\nv -1 2 0\nv -1 2 1\nv -3 2 1\n"          // 9-12 lightB
"v 0 1 0\nv 1 1 0\nv 2 1 0\n"                       // 13-15 degenerate
"usemtl floor\n"
"f 1 4 3 2\n"                                        // 위(+y)를 향함
"usemtl lightA\n"
"f 5 6 7 8\n"                                        // 아래(-y)를 향함
"f 13 14 15\n"                                       // 넓이 0
"usemtl lightB\n"
"f 9 10 11 12\n";

Scene makeLightTestScene();

// 삼각형의 코사인 가중 입체각 ∫ cosθ_x dω (정확한 값, Lambert 의 다각형 공식)
//   (1/2) Σ_edges θ_ij · (n · normalize(v_i × v_j)),  v = 꼭짓점 − x, θ_ij = v_i 와 v_j 사이 각
//   전제: 삼각형 전체가 법선 n 쪽 반구 안에 있음 (지평선에 걸리면 잘라내야 하지만 테스트 케이스는 해당 없음)
double triangleProjectedSolidAngle(const Triangle& tri, const Point3& x, const Vec3& n);

// 그림자 레이 씬:
//   floor   : y = 0, 4×4
//   blocker : y = 1, x,z ∈ [0.4, 0.6] (작은 판)
//   light   : y = 2, x,z ∈ [0, 1], 아래 방향
inline constexpr const char* kShadowTestObj =
"v -2 0 -2\nv 2 0 -2\nv 2 0 2\nv -2 0 2\n"
"v 0.4 1 0.4\nv 0.6 1 0.4\nv 0.6 1 0.6\nv 0.4 1 0.6\n"
"v 0 2 0\nv 1 2 0\nv 1 2 1\nv 0 2 1\n"
"usemtl floor\nf 1 4 3 2\n"
"usemtl blocker\nf 5 8 7 6\n"
"usemtl light\nf 9 10 11 12\n";

// 테스트용 무작위 단위 벡터 (구 균등)
Vec3 randomUnitVector(PCG32& rng);
