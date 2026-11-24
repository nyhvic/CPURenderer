#include "test_util.h"

// ---------------------------------------------------------------------------
// 테스트 도구
// ---------------------------------------------------------------------------

// 두 double이 eps 이내로 같은지
bool approx(double a, double b, double eps) {
    return std::fabs(a - b) < eps;
}

// 두 Vec3의 모든 성분이 eps 이내로 같은지
bool approx(Vec3 const& a, Vec3 const& b, double eps) {
    return approx(a.x, b.x, eps) && approx(a.y, b.y, eps) && approx(a.z, b.z, eps);
}

// output/ 에 PPM 저장 후 경로 출력, 실패 시 false
bool savePPM(Image const& image, std::string const& filename) {
    std::string path = std::string(RENDERER_OUTPUT_DIR) + "/" + filename;
    if (!writePPM(image, path)) {
        std::cerr << "Failed to write: " << path << "\n";
        return false;
    }
    std::cout << "Wrote: " << path << "\n";
    return true;
}

// [0, 1)² 의 점들을 이미지에 찍기. 같은 픽셀에 여러 번 찍히면 밝아짐 (밀도 확인용)
void plotPoints2D(Image& image, std::vector<Point2> const& points,
    Color const& color, double intensity) {
    int const w = image.getWidth();
    int const h = image.getHeight();
    for (Point2 const& p : points) {
        int px = static_cast<int>(p.x * w);
        int py = static_cast<int>((1.0 - p.y) * h);       // y 위쪽이 1 (수학 좌표처럼)
        if (px < 0 || px >= w || py < 0 || py >= h) continue;
        image.at(px, py) += color * intensity;
    }
}

// ---------------------------------------------------------------------------
// PFM
// ---------------------------------------------------------------------------

std::string outputPath(const std::string& filename) {
    return std::string(RENDERER_OUTPUT_DIR) + "/" + filename;
}

// ---------------------------------------------------------------------------
// OBJ
// ---------------------------------------------------------------------------

// 문자열을 OBJ 로 읽기
bool loadObjString(const std::string& text, ObjMesh& out) {
    std::istringstream input(text);
    return loadOBJ(input, out);
}

// ---------------------------------------------------------------------------
// Triangle sampling
// ---------------------------------------------------------------------------

// 점 p 의 무게중심 좌표 (b0, b1, b2). p 가 삼각형 평면 위에 있다고 가정
Vec3 barycentricOf(const Triangle& tri, const Point3& p) {
    const Vec3 n = cross(tri.v1 - tri.v0, tri.v2 - tri.v0);
    const double denom = dot(n, n);
    const double b0 = dot(n, cross(tri.v2 - tri.v1, p - tri.v1)) / denom;
    const double b1 = dot(n, cross(tri.v0 - tri.v2, p - tri.v2)) / denom;
    return Vec3(b0, b1, 1.0 - b0 - b1);
}

// 삼각형 평면 위 + 삼각형 안 (경계 포함, eps 여유)
bool onTriangle(const Triangle& tri, const Point3& p, double eps) {
    const Vec3 n = normalize(cross(tri.v1 - tri.v0, tri.v2 - tri.v0));
    if (std::fabs(dot(p - tri.v0, n)) > eps) return false;
    const Vec3 b = barycentricOf(tri, p);
    return b.x >= -eps && b.y >= -eps && b.z >= -eps;
}

Scene makeLightTestScene() {
    ObjMesh mesh;
    assert(loadObjString(kLightTestObj, mesh));
    Scene scene;
    assert(scene.build(std::move(mesh)));
    return scene;
}

// 삼각형의 코사인 가중 입체각 ∫ cosθ_x dω (정확한 값, Lambert 의 다각형 공식)
//   (1/2) Σ_edges θ_ij · (n · normalize(v_i × v_j)),  v, θ_ij = v_i 와 v_j 사이 각
//   전제: 삼각형 전체가 법선 n 쪽 반구 안에 있음 (지평선에 걸리면 잘라내야 하지만 테스트 케이스는 해당 없음)
double triangleProjectedSolidAngle(const Triangle& tri, const Point3& x, const Vec3& n) {
    const Vec3 v[3] = { normalize(tri.v0 - x), normalize(tri.v1 - x), normalize(tri.v2 - x) };
    double sum = 0.0;
    for (int i = 0; i < 3; ++i) {
        const Vec3& vi = v[i];
        const Vec3& vj = v[(i + 1) % 3];
        double theta = std::acos(std::clamp(dot(vi, vj), -1.0, 1.0));
        sum += theta * dot(n, normalize(cross(vi, vj)));
    }
    return 0.5 * std::fabs(sum);
}

// ---------------------------------------------------------------------------
// Frame / cosine hemisphere / BSDF sampling
// ---------------------------------------------------------------------------

// 테스트용 무작위 단위 벡터 (구 균등)
Vec3 randomUnitVector(PCG32& rng) {
    const double z = 1.0 - 2.0 * rng.nextDouble();
    const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
    const double phi = 2.0 * kPi * rng.nextDouble();
    return Vec3(r * std::cos(phi), r * std::sin(phi), z);
}
