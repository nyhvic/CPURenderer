// ===========================================================================
// renderer_tests — OBJ/MTL/scene loaders, lights, light sampling, occlusion
// assert based: run in Debug. Image outputs go to RENDERER_OUTPUT_DIR.
// ===========================================================================

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "math/vec3.h"
#include "core/ray.h"
#include "geometry/hit.h"
#include "geometry/triangle.h"
#include "util/rng.h"
#include "scene/obj_loader.h"
#include "scene/scene.h"
#include "render/bsdf.h"
#include "render/integrator.h"
#include "scene/mtl_loader.h"
#include "scene/scene_loader.h"

#include "test_util.h"
#include "tests.h"

// 감기는 방향(CCW)으로 정해지는 면 법선 (Triangle::intersect 와 같은 정의)
static Vec3 unitFaceNormal(const Triangle& tri) {
    return normalize(cross(tri.v1 - tri.v0, tri.v2 - tri.v0));
}

static bool sameVertices(const Triangle& tri, const Point3& a, const Point3& b, const Point3& c) {
    return approx(tri.v0, a) && approx(tri.v1, b) && approx(tri.v2, c);
}

// 삼각형 / 사각형 분할 / 다각형 fan / 면 형식 / 음수 인덱스 / 주석·무시할 줄 /
// 큐브 법선 / usemtl / 잘못된 입력 / 실패 시 out 유지 / 파일 경로 버전
void testObjLoader() {
    // 삼각형 하나: 꼭짓점 값, 감기는 방향 → 법선 +z
    {
        ObjMesh mesh;
        assert(loadObjString(
            "v 0 0 0\n"
            "v 1 0 0\n"
            "v 0 1 0\n"
            "f 1 2 3\n", mesh));
        assert(mesh.triangles.size() == 1);
        assert(sameVertices(mesh.triangles[0], Point3(0, 0, 0), Point3(1, 0, 0), Point3(0, 1, 0)));
        assert(approx(unitFaceNormal(mesh.triangles[0]), Vec3(0, 0, 1)));
    }

    // 사각형 → 삼각형 2개 (0,1,2) (0,2,3), 둘 다 감기는 방향 유지
    {
        ObjMesh mesh;
        assert(loadObjString(
            "v 0 0 0\n"
            "v 1 0 0\n"
            "v 1 1 0\n"
            "v 0 1 0\n"
            "f 1 2 3 4\n", mesh));
        assert(mesh.triangles.size() == 2);
        assert(sameVertices(mesh.triangles[0], Point3(0, 0, 0), Point3(1, 0, 0), Point3(1, 1, 0)));
        assert(sameVertices(mesh.triangles[1], Point3(0, 0, 0), Point3(1, 1, 0), Point3(0, 1, 0)));
        for (const Triangle& tri : mesh.triangles) assert(approx(unitFaceNormal(tri), Vec3(0, 0, 1)));
    }

    // 오각형 → fan 으로 삼각형 3개, 모두 첫 꼭짓점 공유
    {
        ObjMesh mesh;
        assert(loadObjString(
            "v 0 0 0\nv 2 0 0\nv 3 1 0\nv 1 2 0\nv -1 1 0\n"
            "f 1 2 3 4 5\n", mesh));
        assert(mesh.triangles.size() == 3);
        for (const Triangle& tri : mesh.triangles) {
            assert(approx(tri.v0, Point3(0, 0, 0)));
            assert(approx(unitFaceNormal(tri), Vec3(0, 0, 1)));
        }
        assert(approx(mesh.triangles[2].v2, Point3(-1, 1, 0)));
    }

    // 면 형식 v/vt/vn, v//vn, v/vt → 정점 번호만 사용
    {
        const std::string vertices =
            "v 0 0 0\nv 1 0 0\nv 0 1 0\n"
            "vt 0 0\nvt 1 0\nvt 0 1\n"
            "vn 0 0 1\n";
        const char* faces[] = {
            "f 1/1/1 2/2/1 3/3/1\n",
            "f 1//1 2//1 3//1\n",
            "f 1/1 2/2 3/3\n",
        };
        for (const char* f : faces) {
            ObjMesh mesh;
            assert(loadObjString(vertices + f, mesh));
            assert(mesh.triangles.size() == 1);
            assert(sameVertices(mesh.triangles[0], Point3(0, 0, 0), Point3(1, 0, 0), Point3(0, 1, 0)));
        }
    }

    // 음수 인덱스: 그 줄 시점에서 뒤에서부터
    {
        ObjMesh mesh;
        assert(loadObjString(
            "v 9 9 9\n"                    // 1번 (사용 안 함)
            "v 0 0 0\nv 1 0 0\nv 0 1 0\n"  // 2, 3, 4번
            "f -3 -2 -1\n"                 // → 2, 3, 4번
            "v 5 5 5\n"                    // 5번 추가 후
            "f -4 -3 -2\n", mesh));        // → 여전히 2, 3, 4번
        assert(mesh.triangles.size() == 2);
        for (const Triangle& tri : mesh.triangles) {
            assert(sameVertices(tri, Point3(0, 0, 0), Point3(1, 0, 0), Point3(0, 1, 0)));
        }
    }

    // 주석 / 빈 줄 / 무시할 태그 / 앞뒤 공백 / Windows 줄 끝(\r\n)
    {
        ObjMesh mesh;
        assert(loadObjString(
            "# comment\r\n"
            "\r\n"
            "mtllib scene.mtl\r\n"
            "o Triangle\r\n"
            "g group\r\n"
            "s off\r\n"
            "   v   0 0 0  \r\n"
            "v 1 0 0\r\n"
            "v 0 1 0\r\n"
            "vn 0 0 1\r\n"
            "f 1 2 3\r\n", mesh));
        assert(mesh.triangles.size() == 1);
        assert(sameVertices(mesh.triangles[0], Point3(0, 0, 0), Point3(1, 0, 0), Point3(0, 1, 0)));
    }

    // 큐브: 면 6개 → 삼각형 12개, 모든 법선이 바깥쪽
    {
        ObjMesh mesh;
        assert(loadObjString(
            "v -1 -1 -1\nv  1 -1 -1\nv  1  1 -1\nv -1  1 -1\n"   // 1-4: z = -1
            "v -1 -1  1\nv  1 -1  1\nv  1  1  1\nv -1  1  1\n"   // 5-8: z = +1
            "f 5 6 7 8\n"      // +z
            "f 2 1 4 3\n"      // -z
            "f 6 2 3 7\n"      // +x
            "f 1 5 8 4\n"      // -x
            "f 8 7 3 4\n"      // +y
            "f 1 2 6 5\n",     // -y
            mesh));
        assert(mesh.triangles.size() == 12);
        for (const Triangle& tri : mesh.triangles) {
            Point3 center = (tri.v0 + tri.v1 + tri.v2) / 3.0;
            assert(dot(unitFaceNormal(tri), center) > 0.0);          // 큐브 중심이 원점 → 바깥쪽
        }
    }

    // usemtl: 삼각형마다 재질 id, 같은 이름은 같은 id, 없으면 "default"
    {
        ObjMesh mesh;
        assert(loadObjString(
            "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n"
            "f 1 2 3\n"            // usemtl 이전 → default
            "usemtl red\n"
            "f 1 2 3 4\n"          // red ×2
            "usemtl white\n"
            "f 1 2 3\n"            // white
            "usemtl red\n"
            "f 1 3 4\n",           // red (기존 id 재사용)
            mesh));
        assert(mesh.triangles.size() == 5);
        assert(mesh.materialIDs.size() == mesh.triangles.size());
        assert(mesh.materialNames.size() == 3);

        const std::vector<std::string>& names = mesh.materialNames;
        const std::vector<int>& ids = mesh.materialIDs;
        assert(names[ids[0]] == "default");
        assert(names[ids[1]] == "red" && names[ids[2]] == "red");
        assert(names[ids[3]] == "white");
        assert(names[ids[4]] == "red" && ids[4] == ids[1]);
    }

    // usemtl 이 없는 파일 → 재질 "default" 하나
    {
        ObjMesh mesh;
        assert(loadObjString("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", mesh));
        assert(mesh.materialNames.size() == 1 && mesh.materialNames[0] == "default");
        assert(mesh.materialIDs.size() == 1 && mesh.materialIDs[0] == 0);
    }

    // 면이 없는 파일 → 성공, 빈 결과
    {
        ObjMesh mesh;
        assert(loadObjString("# empty\nv 0 0 0\n", mesh));
        assert(mesh.triangles.empty() && mesh.materialIDs.empty());
    }

    // 잘못된 입력 → false, out 은 이전 값 그대로
    {
        ObjMesh keep;
        assert(loadObjString("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", keep));
        assert(keep.triangles.size() == 1);

        const char* bad[] = {
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 4\n",     // 범위 밖 (정점 3개)
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 0 1 2\n",     // 0 번은 없음
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nf -4 -2 -1\n",  // 음수 범위 밖
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2\n",       // 꼭짓점 2개
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 x\n",     // 숫자 아님
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3a\n",    // 숫자 뒤 쓰레기
            "v 0 0 0\nv 1 0\nv 0 1 0\nf 1 2 3\n",       // 좌표 부족
            "v 0 0 0\nv 1 0 abc\nv 0 1 0\nf 1 2 3\n",   // 좌표가 숫자 아님
            "f 1 2 3\nv 0 0 0\nv 1 0 0\nv 0 1 0\n",     // 정점보다 면이 먼저
        };
        for (const char* text : bad) {
            assert(!loadObjString(text, keep));
            assert(keep.triangles.size() == 1);                  // 실패하면 out 유지
            assert(keep.materialIDs.size() == 1);
        }
    }

    // 파일 경로 버전: 없는 파일 → false / 실제 파일 왕복
    {
        ObjMesh mesh;
        assert(!loadOBJ(std::string(RENDERER_OUTPUT_DIR) + "/obj_does_not_exist.obj", mesh));

        std::filesystem::create_directories(RENDERER_OUTPUT_DIR);
        const std::string path = std::string(RENDERER_OUTPUT_DIR) + "/obj_test_quad.obj";
        {
            std::ofstream file(path);
            file << "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n";
        }
        assert(loadOBJ(path, mesh));
        assert(mesh.triangles.size() == 2);
    }

    std::cout << "[pass] OBJ loader\n";
}

// OBJ 정점 법선 (Day 27): vn 읽기·정규화 / 토큰 형식 4가지 / 음수 번호(법선 개수 기준) / fan 순서 / vn 없는 면 / 실패
static bool sameNormal(const Vec3& a, const Vec3& b) { return approx(a, b, 1e-12); }

void testObjNormals() {
    const std::string tri = "v 0 0 0\nv 1 0 0\nv 0 1 0\n";
    const std::string vn3 = "vn 0 0 2\nvn 1 0 0\nvn 0 3 4\n";              // 정규화 안 된 vn 포함
    const Vec3 n1(0, 0, 1), n2(1, 0, 0), n3(0, 0.6, 0.8);

    // v//vn: 법선이 정규화되어 면의 정점 순서대로
    {
        ObjMesh mesh;
        assert(loadObjString(tri + vn3 + "f 1//1 2//2 3//3\n", mesh));
        assert(mesh.triangles.size() == 1 && mesh.normals.size() == 1);
        const TriangleNormals& t = mesh.normals[0];
        assert(t.valid);
        assert(sameNormal(t.n0, n1) && sameNormal(t.n1, n2) && sameNormal(t.n2, n3));
        assert(approx(length(t.n2), 1.0, 1e-12));
    }
    // 정점 번호와 법선 번호는 독립 (정점 순서와 다르게)
    {
        ObjMesh mesh;
        assert(loadObjString(tri + vn3 + "f 1//3 2//1 3//2\n", mesh));
        assert(sameNormal(mesh.normals[0].n0, n3) && sameNormal(mesh.normals[0].n1, n1) && sameNormal(mesh.normals[0].n2, n2));
    }
    // v/vt/vn (vt 는 무시), v/vt (법선 없음)
    {
        ObjMesh mesh;
        assert(loadObjString(tri + vn3 + "vt 0 0\nvt 1 0\nvt 0 1\nf 1/1/1 2/2/2 3/3/3\n", mesh));
        assert(mesh.normals[0].valid && sameNormal(mesh.normals[0].n2, n3));
        ObjMesh noNormal;
        assert(loadObjString(tri + "vt 0 0\nvt 1 0\nvt 0 1\nf 1/1 2/2 3/3\n", noNormal));
        assert(noNormal.normals.size() == 1 && !noNormal.normals[0].valid);
    }
    // 음수 법선 번호: 그때까지 읽은 vn 개수 기준 (-1 = 마지막 vn)
    {
        ObjMesh mesh;
        assert(loadObjString(tri + "vn 1 0 0\nvn 0 1 0\nf -3//-1 -2//-2 -1//-1\nvn 0 0 1\nf 1//-1 2//-1 3//-3\n", mesh));
        assert(mesh.normals.size() == 2);
        assert(sameNormal(mesh.normals[0].n0, Vec3(0, 1, 0)) && sameNormal(mesh.normals[0].n1, Vec3(1, 0, 0)));
        assert(sameNormal(mesh.normals[1].n0, Vec3(0, 0, 1)) && sameNormal(mesh.normals[1].n2, Vec3(1, 0, 0)));
    }
    // 사각형 fan: (0,1,2), (0,2,3) → 법선도 같은 순서
    {
        ObjMesh mesh;
        assert(loadObjString("v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n"
                             "vn 1 0 0\nvn 0 1 0\nvn 0 0 1\nvn 1 1 0\n"
                             "f 1//1 2//2 3//3 4//4\n", mesh));
        assert(mesh.triangles.size() == 2 && mesh.normals.size() == 2);
        const Vec3 a(1, 0, 0), b(0, 1, 0), c(0, 0, 1), d = normalize(Vec3(1, 1, 0));
        assert(sameNormal(mesh.normals[0].n0, a) && sameNormal(mesh.normals[0].n1, b) && sameNormal(mesh.normals[0].n2, c));
        assert(sameNormal(mesh.normals[1].n0, a) && sameNormal(mesh.normals[1].n1, c) && sameNormal(mesh.normals[1].n2, d));
    }
    // 한 파일에 vn 있는 면과 없는 면: 삼각형별 표시, 길이는 항상 삼각형 수와 같음
    {
        ObjMesh mesh;
        assert(loadObjString(tri + vn3 + "f 1//1 2//2 3//3\nf 1 2 3\nf 3//3 2//2 1//1\n", mesh));
        assert(mesh.normals.size() == mesh.triangles.size() && mesh.normals.size() == 3);
        assert(mesh.normals[0].valid && !mesh.normals[1].valid && mesh.normals[2].valid);
    }
    // 실제 Cornell: vn 없음 → 36 개 모두 valid = false
    {
        ObjMesh mesh;
        assert(loadOBJ(std::string(RENDERER_ASSET_DIR) + "/CornellBox-Original.obj", mesh));
        assert(mesh.normals.size() == mesh.triangles.size() && mesh.triangles.size() == 36);
        for (const TriangleNormals& t : mesh.normals) assert(!t.valid);
    }
    // 실패 → false, out 유지
    {
        ObjMesh keep;
        assert(loadObjString(tri + "f 1 2 3\n", keep));
        const char* bad[] = {
            "f 1//0 2//1 3//1\n",              // 법선 0 번은 없음
            "f 1//4 2//1 3//1\n",              // 범위 밖 (vn 3 개)
            "f 1//-4 2//1 3//1\n",             // 음수 범위 밖
            "f 1// 2//1 3//1\n",               // 법선 칸이 비어 있음
            "f 1/1/1/1 2//1 3//1\n",           // 칸이 4 개
            "f 1//1 2 3//3\n",                 // 한 면에 법선 있는/없는 정점이 섞임
            "f //1 2//1 3//1\n",               // 정점 칸이 비어 있음
        };
        for (const char* face : bad) {
            assert(!loadObjString(tri + vn3 + face, keep));
            assert(keep.triangles.size() == 1 && keep.normals.size() == 1 && !keep.normals[0].valid);
        }
        assert(!loadObjString(tri + "vn 1 0\nf 1 2 3\n", keep));              // vn 숫자 2 개
        assert(!loadObjString(tri + "vn 0 0 0\nf 1//1 2//1 3//1\n", keep));  // 길이 0 (정규화 불가)
        assert(!loadObjString(tri + "f 1//1 2//1 3//1\nvn 1 0 0\n", keep));  // vn 이 면보다 나중
        assert(keep.triangles.size() == 1);
    }

    std::cout << "[pass] OBJ vertex normals\n";
}

// Scene 셰이딩 법선 (Day 27): u, v / 꼭짓점 근처 = 그 정점 법선 / 보간 = 단위 벡터 / vn 없으면 기하 법선
// / BVH 재배열 후에도 맞는 삼각형의 법선 / build 에 법선 없는 메쉬 · 길이 어긋난 메쉬
void testSceneShadingNormal() {
    const Vec3 n0 = normalize(Vec3(-1, 0, 2)), n1 = normalize(Vec3(1, 0, 2)), n2 = normalize(Vec3(0, 1, 2));

    // 삼각형 하나 (z = 0, 기하 법선 +z), 정점 법선 3 개
    ObjMesh mesh;
    assert(loadObjString("v 0 0 0\nv 1 0 0\nv 0 1 0\n"
                         "vn -1 0 2\nvn 1 0 2\nvn 0 1 2\n"
                         "f 1//1 2//2 3//3\n", mesh));
    Scene scene;
    assert(scene.build(std::move(mesh)));
    const Vec3 down(0, 0, -1);
    auto hitAt = [&](double x, double y, HitRecord& rec) {
        return scene.intersect(Ray(Point3(x, y, 1.0), down), 0.0, kInf, rec);
    };

    // u, v: hitPoint = (1-u-v) v0 + u v1 + v v2
    {
        HitRecord rec;
        assert(hitAt(0.2, 0.3, rec));
        assert(approx(rec.u, 0.2, 1e-12) && approx(rec.v, 0.3, 1e-12));
        assert(approx(rec.normal, Vec3(0, 0, 1), 1e-12));                  // 기하 법선은 그대로
    }
    // 꼭짓점 바로 옆 = 그 정점의 법선 (n1 ↔ u, n2 ↔ v 가 바뀌면 여기서 실패)
    {
        HitRecord rec;
        assert(hitAt(1e-9, 1e-9, rec) && approx(rec.shadingNormal, n0, 1e-6));
        assert(hitAt(1.0 - 2e-9, 1e-9, rec) && approx(rec.shadingNormal, n1, 1e-6));
        assert(hitAt(1e-9, 1.0 - 2e-9, rec) && approx(rec.shadingNormal, n2, 1e-6));
    }
    // 무게중심: normalize(n0 + n1 + n2), 어디서든 단위 벡터
    {
        HitRecord rec;
        assert(hitAt(1.0 / 3.0, 1.0 / 3.0, rec));
        assert(approx(rec.shadingNormal, normalize(n0 + n1 + n2), 1e-12));
        PCG32 rng(273, 0);
        for (int i = 0; i < 1000; ++i) {
            double a = rng.nextDouble(), b = rng.nextDouble();
            if (a + b > 1.0) { a = 1.0 - a; b = 1.0 - b; }
            assert(hitAt(a, b, rec));
            assert(approx(length(rec.shadingNormal), 1.0, 1e-12));
            assert(approx(rec.shadingNormal, normalize((1 - a - b) * n0 + a * n1 + b * n2), 1e-9));
        }
    }
    // vn 없는 메쉬: 셰이딩 법선 = 기하 법선
    {
        ObjMesh flat;
        assert(loadObjString("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", flat));
        Scene flatScene;
        assert(flatScene.build(std::move(flat)));
        HitRecord rec;
        assert(flatScene.intersect(Ray(Point3(0.2, 0.2, 1.0), down), 0.0, kInf, rec));
        assert(rec.shadingNormal.x == rec.normal.x && rec.shadingNormal.y == rec.normal.y &&
               rec.shadingNormal.z == rec.normal.z);                       // 비트 단위로 같음
    }
    // BVH 재배열 후에도 맞은 삼각형(원래 번호)의 법선: 삼각형 i 의 정점 법선 = normalize(i+1, 0, 4) 고정
    {
        std::ostringstream obj;
        constexpr int kCount = 64;
        for (int i = 0; i < kCount; ++i) {
            const double x = (i % 8) * 2.0, y = (i / 8) * 2.0;                 // 겹치지 않게 흩어 놓기
            obj << "v " << x << " " << y << " 0\nv " << x + 1 << " " << y << " 0\nv " << x << " " << y + 1 << " 0\n";
            obj << "vn " << i + 1 << " 0 4\n";
        }
        for (int i = 0; i < kCount; ++i) {
            const int v = 3 * i + 1, n = i + 1;
            obj << "f " << v << "//" << n << " " << v + 1 << "//" << n << " " << v + 2 << "//" << n << "\n";
        }
        ObjMesh grid;
        assert(loadObjString(obj.str(), grid));
        Scene gridScene;
        assert(gridScene.build(std::move(grid)));
        for (int i = 0; i < kCount; ++i) {
            const double x = (i % 8) * 2.0 + 0.25, y = (i / 8) * 2.0 + 0.25;
            HitRecord rec;
            assert(gridScene.intersect(Ray(Point3(x, y, 1.0), down), 0.0, kInf, rec));
            assert(approx(rec.shadingNormal, normalize(Vec3(i + 1, 0, 4)), 1e-12));
        }
    }
    // build: 법선을 안 채운 메쉬(직접 만든 ObjMesh) → 평평한 법선으로 동작 / 길이가 어긋나면 실패
    {
        ObjMesh manual;
        manual.triangles.push_back(Triangle(Point3(0, 0, 0), Point3(1, 0, 0), Point3(0, 1, 0)));
        manual.materialIDs.push_back(0);
        manual.materialNames.push_back("default");
        Scene manualScene;
        assert(manualScene.build(manual));
        HitRecord rec;
        assert(manualScene.intersect(Ray(Point3(0.2, 0.2, 1.0), down), 0.0, kInf, rec));
        assert(approx(rec.shadingNormal, Vec3(0, 0, 1), 1e-12));

        ObjMesh wrong = manual;
        wrong.triangles.push_back(Triangle(Point3(2, 0, 0), Point3(3, 0, 0), Point3(2, 1, 0)));
        wrong.materialIDs.push_back(0);
        wrong.normals.resize(1);                                            // 삼각형 2 개, 법선 1 개
        assert(!manualScene.build(wrong));
        assert(manualScene.triangleCount() == 1);                           // 실패하면 씬 그대로
    }

    std::cout << "[pass] Scene shading normal\n";
}

static int materialIndexOf(const Scene& scene, const std::string& name) {
    for (int id = 0; id < scene.materialCount(); ++id)
        if (scene.materialName(id) == name) return id;
    return -1;
}

// 기본 재질 / setMaterial / 순서 실수 / 광원 목록 / 넓이 0 제외 / 재빌드 / 광원 없는 씬
// selectLight 빈도·pmf·끝값 / sampleLightPoint 위치·pdf / Cornell box 광원 법선 (출력만)
void testSceneLights() {
    // 기본 재질과 setMaterial
    {
        Scene scene = makeLightTestScene();
        assert(scene.materialCount() == 3);
        for (int id = 0; id < scene.materialCount(); ++id) {
            const Material& m = scene.material(id);
            std::cout << id << ": type " << static_cast<int>(m.type)
                << " albedo " << m.albedo.x << " " << m.albedo.y << " " << m.albedo.z
                << " emission " << m.emission.x << " " << m.emission.y << " " << m.emission.z << "\n";
            assert(approx(scene.material(id).albedo, Color(0.8, 0.8, 0.8)));
            assert(approx(scene.material(id).emission, Color(0, 0, 0)));
        }

        Material red;
        red.albedo = Color(0.9, 0.1, 0.1);
        assert(scene.setMaterial("floor", red));
        assert(approx(scene.material(materialIndexOf(scene, "floor")).albedo, Color(0.9, 0.1, 0.1)));
        assert(!scene.setMaterial("doesNotExist", red));             // 없는 이름 → false
    }

    // 순서 실수: emission 설정 전에 buildLights → 광원 0개 (터지지 않아야 함)
    {
        Scene scene = makeLightTestScene();
        scene.buildLights();
        assert(scene.lightCount() == 0);
        assert(approx(scene.lightArea(), 0.0));
    }

    Scene scene = makeLightTestScene();
    Material lightA, lightB;
    lightA.emission = Color(1, 2, 3);
    lightB.emission = Color(4, 5, 6);
    assert(scene.setMaterial("lightA", lightA));
    assert(scene.setMaterial("lightB", lightB));
    scene.buildLights();

    // 광원 목록: lightA 2개 + lightB 2개 (넓이 0 삼각형 제외), 바닥 제외
    {
        assert(scene.lightCount() == 4);
        assert(approx(scene.lightArea(), 3.0));                      // 0.5 + 0.5 + 1 + 1

        double sum = 0.0;
        int countA = 0, countB = 0;
        for (int i = 0; i < scene.lightCount(); ++i) {
            const AreaLight& l = scene.light(i);
            assert(l.area > 0.0);
            assert(approx(l.area, l.tri.area()));
            assert(l.primIndex >= 0 && l.primIndex < scene.triangleCount());
            assert(l.tri.v0.y == 2.0 && l.tri.v1.y == 2.0 && l.tri.v2.y == 2.0);
            if (approx(l.radiance, Color(1, 2, 3))) { ++countA; assert(approx(l.area, 0.5)); }
            else if (approx(l.radiance, Color(4, 5, 6))) { ++countB; assert(approx(l.area, 1.0)); }
            else assert(false && "unexpected radiance");
            sum += l.area;
        }
        assert(countA == 2 && countB == 2);
        assert(approx(sum, scene.lightArea()));
    }

    // 재빌드: 이전 목록이 남지 않음
    {
        scene.buildLights();
        assert(scene.lightCount() == 4);
        assert(approx(scene.lightArea(), 3.0));
    }

    // selectLight: 끝값, pmf, 빈도 ≈ 넓이 비율
    {
        double pmf = 0.0;
        int first = scene.selectLight(0.0, pmf);
        assert(first == 0);
        assert(approx(pmf, scene.light(0).area / scene.lightArea()));

        int last = scene.selectLight(std::nextafter(1.0, 0.0), pmf);   // 1 바로 아래
        assert(last == scene.lightCount() - 1);
        assert(approx(pmf, scene.light(last).area / scene.lightArea()));

        constexpr int kN = 200000;
        std::vector<int> counts(scene.lightCount(), 0);
        PCG32 rng(15, 0);
        for (int i = 0; i < kN; ++i) {
            int idx = scene.selectLight(rng.nextDouble(), pmf);
            assert(idx >= 0 && idx < scene.lightCount());
            assert(approx(pmf, scene.light(idx).area / scene.lightArea()));
            ++counts[idx];
        }
        for (int i = 0; i < scene.lightCount(); ++i) {
            double expected = scene.light(i).area / scene.lightArea();
            double observed = static_cast<double>(counts[i]) / kN;
            assert(std::fabs(observed - expected) < 0.005);          // 표준오차 ≈ 0.001
        }
    }

    // sampleLightPoint: 점이 고른 광원 위, pdfArea = 1 / 전체 넓이
    {
        PCG32 rng(16, 0);
        for (int i = 0; i < 20000; ++i) {
            int idx = -1;
            double pdfArea = 0.0;
            Point3 p = scene.sampleLightPoint(rng.nextDouble(), rng.nextDouble(), rng.nextDouble(), idx, pdfArea);
            assert(idx >= 0 && idx < scene.lightCount());
            assert(onTriangle(scene.light(idx).tri, p));
            assert(approx(pdfArea, 1.0 / scene.lightArea()));
        }
    }

    // 광원 없는 씬 (usemtl 없음 → default 재질만)
    {
        ObjMesh mesh;
        assert(loadObjString("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", mesh));
        Scene empty;
        assert(empty.build(std::move(mesh)));
        empty.buildLights();
        assert(empty.lightCount() == 0);
        assert(approx(empty.lightArea(), 0.0));
    }

    // Cornell box: 광원 삼각형 법선 출력 (assert 아님 — 결과를 보고 판단)
    //   (0, -1, 0) 이면 정상. (0, 1, 0) 이면 감기는 방향이 반대 → Mitsuba 에서 방이 깜깜해짐
    {
        ObjMesh mesh;
        const std::string path = std::string(RENDERER_ASSET_DIR) + "/CornellBox-Original.obj";
        if (loadOBJ(path, mesh)) {
            Scene cornell;
            assert(cornell.build(std::move(mesh)));
            Material light;
            light.emission = Color(1, 1, 1);
            if (cornell.setMaterial("light", light)) {
                cornell.buildLights();
                std::cout << "  Cornell box lights: " << cornell.lightCount()
                    << ", total area " << cornell.lightArea() << "\n";
                for (int i = 0; i < cornell.lightCount(); ++i) {
                    Vec3 n = unitFaceNormal(cornell.light(i).tri);
                    std::cout << "    light " << i << " normal (" << n.x << ", " << n.y << ", " << n.z << ")"
                        << (n.y < -0.99 ? "  ok (down)" : "  <-- check winding") << "\n";
                }
            }
            else {
                std::cout << "  Cornell box: material 'light' not found\n";
            }
        }
        else {
            std::cout << "  Cornell box: " << path << " not found, skipped\n";
        }
    }

    std::cout << "[pass] Scene materials / lights\n";
}

// ---------------------------------------------------------------------------
// sampleLight
// ---------------------------------------------------------------------------

// 삼각형이 점 x 에서 차지하는 입체각 (정확한 값, Van Oosterom–Strackee 공식)
//   tan(Ω/2) = |a · (b × c)| / (|a||b||c| + (a·b)|c| + (a·c)|b| + (b·c)|a|),  a, b, c = 꼭짓점 − x
static double triangleSolidAngle(const Triangle& tri, const Point3& x) {
    const Vec3 a = tri.v0 - x, b = tri.v1 - x, c = tri.v2 - x;
    const double la = length(a), lb = length(b), lc = length(c);
    const double numer = std::fabs(dot(a, cross(b, c)));
    const double denom = la * lb * lc + dot(a, b) * lc + dot(a, c) * lb + dot(b, c) * la;
    double omega = 2.0 * std::atan2(numer, denom);
    return omega;
}

// 모든 광원 삼각형의 정확한 적분값 (광원 앞면이 x 를 향하고, n 쪽 반구 안에 있다고 가정)
static double exactIntegralOverLights(const Scene& scene, const Point3& x, const Vec3& surfaceN, bool cosineWeighted) {
    double sum = 0.0;
    for (int i = 0; i < scene.lightCount(); ++i) {
        const Triangle& tri = scene.light(i).tri;
        sum += cosineWeighted ? triangleProjectedSolidAngle(tri, x, surfaceN) : triangleSolidAngle(tri, x);
    }
    return sum;
}

// sampleLight 로 같은 적분 추정: E[ g(wi) / pdf ], 무효 샘플은 0
static double integrateOverLightsBySampleLight(const Scene& scene, const Point3& x, const Vec3& surfaceN,
    bool cosineWeighted, int count, uint64_t seed) {
    PCG32 rng(seed, 0);
    double sum = 0.0;
    for (int i = 0; i < count; ++i) {
        LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
        if (s.pdfSolidAngle <= 0.0) continue;
        double g = cosineWeighted ? std::max(0.0, dot(surfaceN, s.wi)) : 1.0;
        sum += g / s.pdfSolidAngle;
    }
    return sum / count;
}

// 광원 없는 씬 / 개별 샘플 값 / 뒷면 / 광원 평면 위 / 입체각 적분 일치 / 코사인 가중 적분 일치
void testSampleLight() {
    // 광원 없는 씬 → 항상 무효
    {
        ObjMesh mesh;
        assert(loadObjString("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", mesh));
        Scene empty;
        assert(empty.build(std::move(mesh)));
        empty.buildLights();
        LightSample s = empty.sampleLight(Point3(0, 0, 0), 0.3, 0.4, 0.5);
        assert(s.pdfSolidAngle == 0.0);
    }

    // Day 13 테스트 씬: lightA (x,z ∈ [0,1], y = 2, 아래 방향), lightB (x ∈ [-3,-1], z ∈ [0,1], y = 2)
    Scene scene = makeLightTestScene();
    Material lightA, lightB;
    lightA.emission = Color(1, 2, 3);
    lightB.emission = Color(4, 5, 6);
    assert(scene.setMaterial("lightA", lightA));
    assert(scene.setMaterial("lightB", lightB));
    scene.buildLights();
    assert(scene.lightCount() == 4);

    // 개별 샘플: 광원 아래 점에서 → 항상 유효, 각 필드가 서로 맞는지 직접 다시 계산
    {
        const Point3 x(0.3, 0.5, 0.6);
        PCG32 rng(21, 0);
        for (int i = 0; i < 20000; ++i) {
            LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            assert(s.pdfSolidAngle > 0.0);

            // 점이 어떤 광원 삼각형 위에 있고, radiance 가 그 광원 것
            bool found = false;
            for (int k = 0; k < scene.lightCount(); ++k) {
                if (onTriangle(scene.light(k).tri, s.point)) {
                    found = true;
                    assert(approx(s.radiance, scene.light(k).radiance));
                }
            }
            assert(found);

            assert(approx(s.normal, Vec3(0, -1, 0)));            // 두 광원 모두 아래 방향
            assert(approx(s.distance, length(s.point - x)));
            assert(approx(s.wi, normalize(s.point - x)));
            assert(approx(length(s.wi), 1.0));

            // pdf_ω = (1 / A) · d² / cosθ_p 를 테스트 쪽에서 다시 계산
            double cosP = dot(s.normal, -s.wi);
            double expected = (1.0 / scene.lightArea()) * s.distance * s.distance / cosP;
            assert(approx(s.pdfSolidAngle, expected, 1e-9 * expected));
        }
    }

    // 뒷면: 광원보다 위(y > 2)에서 → 항상 무효, radiance 0
    {
        const Point3 above(0.5, 3.0, 0.5);
        PCG32 rng(22, 0);
        for (int i = 0; i < 2000; ++i) {
            LightSample s = scene.sampleLight(above, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            assert(s.pdfSolidAngle == 0.0);
            assert(approx(s.radiance, Color(0, 0, 0)));
        }
    }

    // 광원과 같은 평면 (y = 2) 옆 → cosθ_p = 0 → 무효
    {
        const Point3 side(5.0, 2.0, 0.5);
        PCG32 rng(23, 0);
        for (int i = 0; i < 2000; ++i) {
            LightSample s = scene.sampleLight(side, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            assert(s.pdfSolidAngle == 0.0);
        }
    }

    // 입체각 적분 일치: E[1 / pdf] (광원 샘플) ≈ 광원이 차지하는 입체각 (정확한 공식)
    // 코사인 가중 적분 일치: E[cosθ_x / pdf] ≈ ∫ cosθ_x dω  (Day 15 NEE 의 형태)
    {
        struct Case { Point3 x; Vec3 n; };
        const Case cases[] = {
            { Point3(0.5, 0.5, 0.5),  Vec3(0, 1, 0) },                 // lightA 바로 아래, 위를 보는 바닥
            { Point3(-1.0, 1.0, 0.5), Vec3(0, 1, 0) },                 // 두 광원 사이 아래
            { Point3(2.5, 0.2, -1.0), normalize(Vec3(-1, 1, 0.5)) },   // 멀리서 비스듬히, 기울어진 면
        };
        constexpr int kLight = 400000;
        uint64_t seed = 100;
        for (const Case& c : cases) {
            for (bool cosineWeighted : { false, true }) {
                double exact = exactIntegralOverLights(scene, c.x, c.n, cosineWeighted);
                double byLight = integrateOverLightsBySampleLight(scene, c.x, c.n, cosineWeighted, kLight, seed++);
                double rel = std::fabs(byLight - exact) / exact;
                std::cout << "  solid angle" << (cosineWeighted ? " (cos)" : "      ")
                    << ": exact " << exact << ", sampleLight " << byLight
                    << ", rel diff " << rel << "\n";
                assert(exact > 0.0);
                assert(rel < 0.01);
            }
        }
    }

    std::cout << "[pass] sampleLight\n";
}

// 광원 점까지 그림자 레이: tMax = distance × (1 − ε) 로 광원 자체는 제외
static bool shadowBlocked(const Scene& scene, const Point3& x, const LightSample& s) {
    constexpr double kShadowEpsilon = 1e-4;
    return scene.occluded(Ray(x, s.wi), 1e-4, s.distance * (1.0 - kShadowEpsilon));
}

// 광원 자체 제외 / 자기 표면 제외 (tMin) / 막힌 비율 = 정확한 값 / 막는 물체가 없는 방향
void testSceneOccluded() {
    ObjMesh mesh;
    assert(loadObjString(kShadowTestObj, mesh));
    Scene scene;
    assert(scene.build(std::move(mesh)));
    Material light;
    light.emission = Color(1, 1, 1);
    assert(scene.setMaterial("light", light));
    scene.buildLights();
    assert(scene.lightCount() == 2);

    // 광원 자체: tMax 를 거리보다 조금 길게 하면 광원에 맞음, 조금 짧게 하면 안 맞음
    {
        const Point3 x(-1.0, 0.0, 0.5);                              // blocker 와 상관없는 위치
        LightSample s = scene.sampleLight(x, 0.3, 0.5, 0.5);
        assert(s.pdfSolidAngle > 0.0);
        assert(!shadowBlocked(scene, x, s));
        assert(scene.occluded(Ray(x, s.wi), 1e-4, s.distance * (1.0 + 1e-4)));
    }

    // 자기 표면: 바닥 위 점에서 출발해도 tMin 덕분에 바닥 자체는 안 맞음
    {
        const Point3 x(-1.0, 0.0, -1.0);
        assert(!scene.occluded(Ray(x, Vec3(0, 1, 0)), 1e-4, 10.0));                 // 위로: 아무것도 없음
        assert(!scene.occluded(Ray(x, normalize(Vec3(1, 0.001, 0))), 1e-4, 1.0));   // 거의 바닥과 평행
    }

    // blocker 바로 아래 (0.5, 0, 0.5): 레이가 y = 1 을 지나는 점 = (x + p) / 2
    //   → p.x, p.z ∈ [0.3, 0.7] 일 때 막힘 → 광원 넓이 1 중 0.4 × 0.4 = 0.16 이 정확한 비율
    {
        const Point3 x(0.5, 0.0, 0.5);
        constexpr int kN = 200000;
        PCG32 rng(32, 0);
        int blocked = 0;
        for (int i = 0; i < kN; ++i) {
            LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            assert(s.pdfSolidAngle > 0.0);
            bool b = shadowBlocked(scene, x, s);

            // 테스트 쪽에서 직접 판정한 결과와 일치
            Point3 mid = (x + s.point) * 0.5;
            bool expected = mid.x > 0.4 && mid.x < 0.6 && mid.z > 0.4 && mid.z < 0.6;
            bool onEdge = std::fabs(mid.x - 0.4) < 1e-9 || std::fabs(mid.x - 0.6) < 1e-9 ||
                std::fabs(mid.z - 0.4) < 1e-9 || std::fabs(mid.z - 0.6) < 1e-9;
            if (!onEdge) assert(b == expected);
            if (b) ++blocked;
        }
        double fraction = static_cast<double>(blocked) / kN;
        std::cout << "  shadow fraction under blocker: " << fraction << " (exact 0.16)\n";
        assert(std::fabs(fraction - 0.16) < 0.005);                  // 표준오차 ≈ 0.0008
    }

    // blocker 와 먼 점: 어떤 광원 점으로 가도 안 막힘
    {
        const Point3 x(-1.5, 0.0, 1.5);
        PCG32 rng(33, 0);
        for (int i = 0; i < 5000; ++i) {
            LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            assert(s.pdfSolidAngle > 0.0);
            assert(!shadowBlocked(scene, x, s));
        }
    }

    std::cout << "[pass] Scene occluded\n";
}

// 두 표면 점 사이 가시성 (Day 27): blocker 아래 막힘 비율 / 먼 점 / 대칭 / 같은 평면 위 두 점 / 모서리 / 자기 면 무시
void testSceneVisible() {
    ObjMesh mesh;
    assert(loadObjString(kShadowTestObj, mesh));
    Scene scene;
    assert(scene.build(std::move(mesh)));
    Material light;
    light.emission = Color(1, 1, 1);
    assert(scene.setMaterial("light", light));
    scene.buildLights();
    const Vec3 up(0, 1, 0);

    // blocker 바로 아래: 판정이 중간점 규칙과 일치, 보이는 비율 = 1 − 0.16
    {
        const Point3 x(0.5, 0.0, 0.5);
        constexpr int kN = 50000;
        PCG32 rng(271, 0);
        int seen = 0;
        for (int i = 0; i < kN; ++i) {
            LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            assert(s.pdfSolidAngle > 0.0);
            const bool v = scene.visible(x, up, s.point, s.normal);
            assert(v == scene.visible(s.point, s.normal, x, up));            // 대칭
            const Point3 mid = (x + s.point) * 0.5;
            const bool blocked = mid.x > 0.4 && mid.x < 0.6 && mid.z > 0.4 && mid.z < 0.6;
            const bool onEdge = std::fabs(mid.x - 0.4) < 1e-9 || std::fabs(mid.x - 0.6) < 1e-9 ||
                std::fabs(mid.z - 0.4) < 1e-9 || std::fabs(mid.z - 0.6) < 1e-9;
            if (!onEdge) assert(v == !blocked);
            if (v) ++seen;
        }
        const double fraction = static_cast<double>(seen) / kN;
        std::cout << "  visible fraction under blocker: " << fraction << " (exact 0.84)\n";
        assert(std::fabs(fraction - 0.84) < 0.01);
    }

    // blocker 와 먼 점: 광원 점 모두 보임 (광원 자체·바닥 자체에 안 맞음)
    {
        const Point3 x(-1.5, 0.0, 1.5);
        PCG32 rng(272, 0);
        for (int i = 0; i < 5000; ++i) {
            LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            assert(scene.visible(x, up, s.point, s.normal));
        }
    }

    // 같은 평면(바닥) 위 두 점: 바닥 바로 위로 지나가므로 바닥에 안 맞음
    assert(scene.visible(Point3(-1.5, 0.0, -1.5), up, Point3(1.5, 0.0, 1.5), up));
    assert(scene.visible(Point3(-1.9, 0.0, 0.3), up, Point3(1.9, 0.0, 0.3), up));

    // 자기 면은 무시: x 의 바닥 반대편 점도 "보임" → 같은 쪽인지는 호출하는 쪽이 cos > 0 으로 판단
    assert(scene.visible(Point3(0.0, 0.0, 0.0), up, Point3(0.0, -1.0, 0.0), up));

    // 다른 물체는 막음: 바닥 위 점 → blocker 위 (y = 2 근처) 점은 blocker 가 가림
    assert(!scene.visible(Point3(0.5, 0.0, 0.5), up, Point3(0.5, 1.5, 0.5), Vec3(0, -1, 0)));

    // 모서리: 바닥과 벽이 만나는 곳 바로 옆의 두 점 (거리 ~1.4e-5) → 서로 보임
    {
        ObjMesh corner;
        assert(loadObjString(
            "v 0 0 0\nv 1 0 0\nv 1 0 1\nv 0 0 1\n"        // floor y = 0
            "v 0 1 0\nv 0 1 1\n"                        // wall x = 0
            "usemtl floor\nf 1 4 3 2\n"
            "usemtl wall\nf 1 5 6 4\n", corner));
        Scene cornerScene;
        assert(cornerScene.build(std::move(corner)));
        const Point3 onFloor(1e-5, 0.0, 0.5), onWall(0.0, 1e-5, 0.5);
        assert(cornerScene.visible(onFloor, up, onWall, Vec3(1, 0, 0)));
        assert(cornerScene.visible(onWall, Vec3(1, 0, 0), onFloor, up));
    }

    std::cout << "[pass] Scene visible\n";
}

// ---------------------------------------------------------------------------
// pdfLight
// ---------------------------------------------------------------------------

static Scene makeLitLightTestScene() {
    Scene scene = makeLightTestScene();
    Material lightA, lightB;
    lightA.emission = Color(1, 2, 3);
    lightB.emission = Color(4, 5, 6);
    assert(scene.setMaterial("lightA", lightA));
    assert(scene.setMaterial("lightB", lightB));
    scene.buildLights();
    return scene;
}

// 광원 없음 / 뒷면·같은 평면·같은 점 / sampleLight 와 일치 / intersect 결과로 호출 / ∫ pdf dω = 1
void testPdfLight() {
    // 광원 없는 씬 → 0
    {
        Scene dark = makeLightTestScene();
        dark.buildLights();
        assert(dark.lightCount() == 0);
        assert(dark.pdfLight(Point3(0.5, 0, 0.5), Point3(0.5, 2, 0.5), Vec3(0, -1, 0)) == 0.0);
    }

    Scene scene = makeLitLightTestScene();
    assert(scene.lightCount() > 0);
    assert(approx(scene.lightArea(), 3.0, 1e-12));                  // lightA 1×1 + lightB 2×1
    const Vec3 down(0, -1, 0);                                       // 두 광원 모두 아래(-y)를 향함

    // 무효인 경우 → 0
    {
        const Point3 y(0.5, 2.0, 0.5);
        assert(scene.pdfLight(Point3(0.5, 3.0, 0.5), y, down) == 0.0);   // 광원 뒷면 (위쪽)
        assert(scene.pdfLight(Point3(5.0, 2.0, 0.5), y, down) == 0.0);   // 같은 평면 (cos = 0)
        assert(scene.pdfLight(y, y, down) == 0.0);                       // 같은 점 (NaN 이면 안 됨)
    }

    // 값: 바로 아래 거리 2 → d² / (cos · A) = 4 / (1 · 3)
    assert(approx(scene.pdfLight(Point3(0.5, 0.0, 0.5), Point3(0.5, 2.0, 0.5), down), 4.0 / 3.0, 1e-12));

    // sampleLight 와 일치 + 공식을 직접 다시 계산한 값 + intersect 로 얻은 점·법선으로 호출
    {
        PCG32 rng(101, 0);
        int checked = 0, hitChecked = 0;
        for (int i = 0; i < 20000; ++i) {
            const Point3 x(rng.nextDouble() * 6 - 4, rng.nextDouble() * 1.9, rng.nextDouble() * 3 - 1);
            LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
            if (s.pdfSolidAngle <= 0.0) continue;
            ++checked;

            assert(scene.pdfLight(x, s.point, s.normal) == s.pdfSolidAngle);

            const Vec3 d = s.point - x;
            const double cosY = dot(s.normal, -normalize(d));
            assert(approx(s.pdfSolidAngle, lengthSquared(d) / (cosY * 3.0), 1e-9 * s.pdfSolidAngle));

            // BSDF 레이가 이 방향으로 나가서 광원에 맞은 경우 (Day 17 MIS 에서 호출하는 방식)
            HitRecord rec;
            if (!scene.intersect(Ray(x, s.wi), 1e-4, std::numeric_limits<double>::infinity(), rec)) continue;
            if (std::fabs(rec.t - s.distance) > 1e-6) continue;          // 다른 광원·바닥에 먼저 맞음
            ++hitChecked;
            assert(approx(rec.normal, s.normal, 1e-9));                   // 기하 법선 = 감기 방향 법선
            assert(dot(rec.normal, -s.wi) > 0.0);                         // 앞면
            const double pdfHit = scene.pdfLight(x, rec.hitPoint, rec.normal);
            assert(std::fabs(pdfHit - s.pdfSolidAngle) <= 1e-6 * s.pdfSolidAngle);
        }
        assert(checked > 1000 && hitChecked > 1000);
    }

    // ∫ pdfLight dω = 1: 두 광원이 전부 보이는 점에서 구 균등 방향 ω 로 E[pdfLight · 4π] 추정
    // 광원 앞면에 맞으면 pdfLight, 그 외(바닥·빗나감·뒷면)는 0
    {
        const Point3 x(-0.5, 0.5, 0.5);
        constexpr int kN = 2000000;
        PCG32 rng(102, 0);
        double sum = 0.0;
        for (int i = 0; i < kN; ++i) {
            const Vec3 w = randomUnitVector(rng);
            HitRecord rec;
            if (!scene.intersect(Ray(x, w), 1e-4, std::numeric_limits<double>::infinity(), rec)) continue;
            if (isBlack(scene.material(scene.materialID(rec)).emission)) continue;
            sum += scene.pdfLight(x, rec.hitPoint, rec.normal) * 4.0 * kPi;
        }
        const double integral = sum / kN;
        std::cout << "  integral of pdfLight over sphere: " << integral << " (expected 1)\n";
        assert(std::fabs(integral - 1.0) < 0.02);
    }

    std::cout << "[pass] pdfLight\n";
}

// Cornell box 의 상자 두 개: 모든 삼각형 법선이 바깥을 향해야 유리의 안/밖 판별(frontFace)이 맞음
void testCornellBoxWinding() {
    ObjMesh mesh;
    assert(loadOBJ(std::string(RENDERER_ASSET_DIR) + "/CornellBox-Original.obj", mesh));
    for (const char* name : { "shortBox", "tallBox" }) {
        int id = -1;
        for (int k = 0; k < static_cast<int>(mesh.materialNames.size()); ++k)
            if (mesh.materialNames[k] == name) id = k;
        assert(id >= 0);

        Vec3 center(0.0);
        int count = 0;
        for (size_t t = 0; t < mesh.triangles.size(); ++t) {
            if (mesh.materialIDs[t] != id) continue;
            const Triangle& tri = mesh.triangles[t];
            center += (tri.v0 + tri.v1 + tri.v2) / 3.0;
            ++count;
        }
        assert(count > 0);
        center /= count;

        for (size_t t = 0; t < mesh.triangles.size(); ++t) {
            if (mesh.materialIDs[t] != id) continue;
            const Triangle& tri = mesh.triangles[t];
            const Vec3 normal = cross(tri.v1 - tri.v0, tri.v2 - tri.v0);
            const Vec3 out = (tri.v0 + tri.v1 + tri.v2) / 3.0 - center;
            assert(dot(normal, out) > 0.0);                                    // 바깥을 향함
        }
        std::cout << "  " << name << ": " << count << " triangles, all outward\n";
    }
    std::cout << "[pass] Cornell box winding\n";
}

// ---------------------------------------------------------------------------
// [Day 23] MTL loader / scene loader
// ---------------------------------------------------------------------------

// 테스트용 MTL 텍스트 → 재질 목록
static bool loadMtlString(const std::string& text, std::vector<NamedMaterial>& out) {
    std::istringstream in(text);
    return loadMTL(in, out);
}

static const NamedMaterial* findNamed(const std::vector<NamedMaterial>& list, const std::string& name) {
    for (const NamedMaterial& nm : list)
        if (nm.name == name) return &nm;
    return nullptr;
}

// 실제 Cornell MTL 형식 (들여쓰기, 값 뒤 주석, 여러 칸 공백, \r\n) / 종류 매핑 / 기본값 / 순서 / 무시 태그 / 실패 경우 / 파일
void testMTLLoader() {
    // Cornell 형식: 들여쓰기, 값 뒤 주석, 여러 칸 공백, illum 2 인데 Ni 1.5 (→ Diffuse 여야 함)
    {
        const std::string text =
            "# header comment\r\n"
            "\r\n"
            "newmtl leftWall\r\n"
            "  Ns 10.0000\r\n"
            "  Ni 1.5000\r\n"
            "  illum 2\r\n"
            "  Ka 0.63 0.065 0.05 # Red\r\n"
            "  Kd 0.63 0.065 0.05\r\n"
            "  Ks 0     0    0\r\n"
            "  Ke 0 0 0\r\n"
            "  \r\n"
            "newmtl light\r\n"
            "\tKd 0.78 0.78 0.78\r\n"
            "\tKe 17 12 4\r\n";
        std::vector<NamedMaterial> list;
        assert(loadMtlString(text, list));
        assert(list.size() == 2);
        assert(list[0].name == "leftWall" && list[1].name == "light");          // 파일 순서
        const Material& wall = list[0].material;
        assert(wall.type == MaterialType::Diffuse);                              // Ni 가 있어도 illum 2 → Diffuse
        assert(approx(wall.albedo, Color(0.63, 0.065, 0.05)));
        assert(isBlack(wall.emission));
        const Material& light = list[1].material;
        assert(light.type == MaterialType::Diffuse);                             // illum 없음 → Diffuse
        assert(approx(light.albedo, Color(0.78, 0.78, 0.78)));
        assert(approx(light.emission, Color(17, 12, 4)));
    }

    // 종류 매핑: illum 3 → Conductor (albedo = Ks), illum 7 → Dielectric (ior = Ni), Ke 는 종류와 무관
    {
        const std::string text =
            "newmtl mirror\nKd 0.1 0.2 0.3\nKs 0.9 0.8 0.7\nillum 3\n"
            "newmtl glass\nillum 7\nNi 1.33\nKd 0.5 0.5 0.5\n"                    // illum 이 Kd 보다 먼저 와도 됨
            "newmtl glowingMirror\nillum 3\nKs 1 1 1\nKe 2 3 4\n";
        std::vector<NamedMaterial> list;
        assert(loadMtlString(text, list));
        assert(list.size() == 3);
        const Material& mirror = findNamed(list, "mirror")->material;
        assert(mirror.type == MaterialType::Conductor);
        assert(approx(mirror.albedo, Color(0.9, 0.8, 0.7)));                     // Kd 가 아니라 Ks
        const Material& glass = findNamed(list, "glass")->material;
        assert(glass.type == MaterialType::Dielectric);
        assert(approx(glass.ior, 1.33));
        const Material& glowing = findNamed(list, "glowingMirror")->material;
        assert(glowing.type == MaterialType::Conductor);
        assert(approx(glowing.emission, Color(2, 3, 4)));
    }

    // 기본값: newmtl 만 있으면 Material 기본값과 같음 / 무시하는 태그 / 빈 입력
    {
        std::vector<NamedMaterial> list;
        assert(loadMtlString("newmtl empty\nNs 96\nKa 1 1 1\nd 1.0\nTr 0\nmap_Kd texture file.png\nillum 2\n", list));
        assert(list.size() == 1);
        const Material defaults;
        assert(list[0].material.type == defaults.type);
        assert(approx(list[0].material.albedo, defaults.albedo));
        assert(approx(list[0].material.emission, defaults.emission));

        assert(loadMtlString("", list) && list.empty());
        assert(loadMtlString("# only comments\n\n   \n", list) && list.empty());
    }

    // 실패: out 은 그대로 남아야 함
    {
        const char* bad[] = {
            "Kd 1 1 1\nnewmtl a\n",                    // newmtl 전에 읽는 태그
            "illum 2\nnewmtl a\n",
            "Ni 1.5\nnewmtl a\n",
            "newmtl\n",                                  // 이름 없음
            "newmtl a b\n",                              // 이름 토큰 2개
            "newmtl a\nnewmtl a\n",                      // 같은 이름 두 번
            "newmtl a\nKd 1 1\n",                        // 색 값 2개
            "newmtl a\nKd 1 1 1 1\n",                    // 색 값 4개
            "newmtl a\nKe 1 -1 1\n",                     // 음수
            "newmtl a\nKs 1 x 1\n",                      // 숫자 아님
            "newmtl a\nillum 2.5\n",                     // 정수 아님
            "newmtl a\nillum x\n",
            "newmtl a\nillum 2 3\n",
            "newmtl a\nNi 0\n",                          // 0 이하
            "newmtl a\nNi -1.5\n",
            "newmtl a\nNi 1.5 2\n",
            "newmtl a\nillum 7\n",                       // 유리인데 Ni 없음
        };
        for (const char* text : bad) {
            std::vector<NamedMaterial> list = { { "sentinel", Material{} } };
            assert(!loadMtlString(text, list));
            assert(list.size() == 1 && list[0].name == "sentinel");
        }
        // newmtl 전의 무시 태그는 괜찮음
        std::vector<NamedMaterial> list;
        assert(loadMtlString("Ns 10\nKa 1 1 1\nnewmtl a\n", list) && list.size() == 1);
    }

    // 실제 파일: 재질 8개, 전부 Diffuse, 광원 Ke = (17, 12, 4), 빨강·초록 벽 값
    {
        std::vector<NamedMaterial> list;
        assert(loadMTL(std::string(RENDERER_ASSET_DIR) + "/CornellBox-Original.mtl", list));
        assert(list.size() == 8);
        for (const NamedMaterial& nm : list) assert(nm.material.type == MaterialType::Diffuse);
        assert(approx(findNamed(list, "light")->material.emission, Color(17, 12, 4)));
        assert(approx(findNamed(list, "light")->material.albedo, Color(0.78, 0.78, 0.78)));
        assert(approx(findNamed(list, "leftWall")->material.albedo, Color(0.63, 0.065, 0.05)));
        assert(approx(findNamed(list, "rightWall")->material.albedo, Color(0.14, 0.45, 0.091)));
        for (const char* white : { "floor", "ceiling", "backWall", "shortBox", "tallBox" }) {
            assert(approx(findNamed(list, white)->material.albedo, Color(0.725, 0.71, 0.68)));
            assert(isBlack(findNamed(list, white)->material.emission));
        }

        std::vector<NamedMaterial> untouched = { { "sentinel", Material{} } };
        assert(!loadMTL(std::string(RENDERER_ASSET_DIR) + "/does_not_exist.mtl", untouched));
        assert(untouched.size() == 1);
    }

    std::cout << "[pass] MTL loader\n";
}

static bool writeTextFile(const std::string& path, const std::string& text) {
    std::ofstream file(path, std::ios::binary);
    file << text;
    return static_cast<bool>(file);
}

// 재질 적용 (OBJ 이름 기준) / MTL 에만 있는 재질 무시 / OBJ 재질이 MTL 에 없으면 실패 + 씬 그대로 / 파일 없음 / Cornell
void testSceneLoader() {
    const std::string objPath = outputPath("scene_loader_test.obj");
    const std::string mtlPath = outputPath("scene_loader_test.mtl");
    const std::string mtlMissing = outputPath("scene_loader_test_missing.mtl");
    assert(writeTextFile(objPath,
        "mtllib something_else.mtl\n"                                      // mtllib 은 무시 (경로는 직접 넘김)
        "v 0 0 0\nv 1 0 0\nv 1 0 1\nv 0 0 1\n"
        "v 0 2 0\nv 1 2 0\nv 1 2 1\nv 0 2 1\n"
        "usemtl floor\nf 1 4 3 2\n"                                         // y = 0 바닥, 법선 +y
        "usemtl lamp\nf 5 6 7 8\n"));                                       // y = 2 광원, 법선 -y
    assert(writeTextFile(mtlPath,
        "newmtl unused\nKd 1 0 0\n"                                         // OBJ 에서 안 씀 → 무시
        "newmtl lamp\nKd 0.5 0.5 0.5\nKe 3 2 1\n"
        "newmtl floor\nillum 3\nKs 0.9 0.9 0.9\n"));
    assert(writeTextFile(mtlMissing, "newmtl floor\nKd 0.5 0.5 0.5\n"));  // lamp 없음

    Scene scene;
    assert(loadScene(objPath, mtlPath, scene));
    assert(scene.triangleCount() == 4);
    assert(scene.materialCount() == 2);
    const Material& floor = scene.material(materialIndexOf(scene, "floor"));
    assert(floor.type == MaterialType::Conductor && approx(floor.albedo, Color(0.9, 0.9, 0.9)));
    const Material& lamp = scene.material(materialIndexOf(scene, "lamp"));
    assert(lamp.type == MaterialType::Diffuse && approx(lamp.emission, Color(3, 2, 1)));
    assert(scene.lightCount() == 2);                                        // buildLights 까지 됨 (사각형 = 삼각형 2개)
    assert(approx(scene.lightArea(), 1.0));

    // 실패 경우: 씬은 이전 상태 그대로
    assert(!loadScene(objPath, mtlMissing, scene));                          // OBJ 의 lamp 가 MTL 에 없음
    assert(!loadScene(objPath, outputPath("no_such_file.mtl"), scene));
    assert(!loadScene(outputPath("no_such_file.obj"), mtlPath, scene));
    assert(scene.triangleCount() == 4 && scene.lightCount() == 2);
    assert(approx(scene.material(materialIndexOf(scene, "lamp")).emission, Color(3, 2, 1)));

    // 실제 Cornell box: 삼각형 36개, 재질 8개, 광원 삼각형 2개, 모두 Diffuse (Day 15 재질 표와 같은 값)
    {
        const std::string assets = RENDERER_ASSET_DIR;
        Scene cornell;
        assert(loadScene(assets + "/CornellBox-Original.obj", assets + "/CornellBox-Original.mtl", cornell));
        assert(cornell.triangleCount() == 36);
        assert(cornell.materialCount() == 8);
        assert(cornell.lightCount() == 2);
        for (int id = 0; id < cornell.materialCount(); ++id)
            assert(cornell.material(id).type == MaterialType::Diffuse);
        assert(approx(cornell.material(materialIndexOf(cornell, "light")).emission, Color(17, 12, 4)));
        assert(approx(cornell.material(materialIndexOf(cornell, "tallBox")).albedo, Color(0.725, 0.71, 0.68)));
    }

    std::cout << "[pass] scene loader\n";
}

// BVH 빌드 방식 전달 (Day 28): loadScene / Scene::build 에 Median·SAH → 같은 씬이면 교차 결과(재질, 법선, t)가 같음
void testSceneBuildMethod() {
    const std::string assets = RENDERER_ASSET_DIR;
    Scene median, sah, byDefault;
    assert(loadScene(assets + "/CornellBox-Sphere.obj", assets + "/CornellBox-Sphere.mtl", median, BVHBuildMethod::Median));
    assert(loadScene(assets + "/CornellBox-Sphere.obj", assets + "/CornellBox-Sphere.mtl", sah, BVHBuildMethod::SAH));
    assert(loadScene(assets + "/CornellBox-Sphere.obj", assets + "/CornellBox-Sphere.mtl", byDefault));
    assert(median.triangleCount() == sah.triangleCount() && sah.triangleCount() == byDefault.triangleCount());
    assert(median.lightCount() == sah.lightCount());

    PCG32 rng(281, 0);
    int hits = 0;
    for (int i = 0; i < 5000; ++i) {
        const Point3 o(rng.nextDouble() * 1.8 - 0.9, rng.nextDouble() * 1.9 + 0.05, rng.nextDouble() * 1.8 - 0.9);
        const Ray ray(o, randomUnitVector(rng));
        HitRecord a, b, c;
        const bool ha = median.intersect(ray, 0.0, kInf, a);
        const bool hb = sah.intersect(ray, 0.0, kInf, b);
        const bool hc = byDefault.intersect(ray, 0.0, kInf, c);
        assert(ha == hb && hb == hc);
        if (!ha) continue;
        ++hits;
        assert(approx(a.t, b.t, 1e-12) && b.t == c.t);                // 기본값 = SAH: 같은 트리, 같은 t
        assert(median.materialID(a) == sah.materialID(b));
        assert(approx(a.normal, b.normal, 1e-12));
        assert(approx(a.shadingNormal, b.shadingNormal, 1e-9));      // 정점 법선 대응도 트리와 무관
    }
    assert(hits > 4000);                                              // 닫힌 상자 안에서 출발 → 거의 다 맞음
    std::cout << "[pass] Scene build method (median / SAH give the same hits)\n";
}

