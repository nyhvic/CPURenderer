// ===========================================================================
// renderer_tests — Image, PPM/PFM output
// assert based: run in Debug. Image outputs go to RENDERER_OUTPUT_DIR.
// ===========================================================================

#include <cassert>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "math/vec3.h"
#include "image/image.h"

#include "test_util.h"
#include "tests.h"

static bool savePFM(const Image& image, const std::string& filename) {
    std::string path = std::string(RENDERER_OUTPUT_DIR) + "/" + filename;
    if (!writePFM(image, path)) {
        std::cerr << "Failed to write PFM : " << path << "\n";
        return false;
    }
    std::cout << "Wrote: " << path << "\n";
    return true;
}

// ---------------------------------------------------------------------------
// Image
// ---------------------------------------------------------------------------

// 크기 getter, 기본값 검정, const / non-const at
void testImageBasics() {
    Image img(kTestWidth, kTestHeight);
    assert(img.getWidth() == kTestWidth && img.getHeight() == kTestHeight);
    assert(approx(img.at(0, 0), Color(0, 0, 0)));               // 기본값 검정

    img.at(kTestWidth - 1, kTestHeight - 1) = Color(1, 2, 3);   // non-const at 으로 쓰기
    Image const& cref = img;
    assert(approx(cref.at(kTestWidth - 1, kTestHeight - 1), Color(1, 2, 3)));  // const at 으로 읽기

    std::cout << "[pass] Image basics\n";
}

// 그라디언트 — 기대: 왼쪽 위 검정 / 오른쪽 위 빨강 / 왼쪽 아래 초록 / 오른쪽 아래 노랑
bool testGradient() {
    Image img(kTestWidth, kTestHeight);
    for (int y = 0; y < kTestHeight; ++y) {
        for (int x = 0; x < kTestWidth; ++x) {
            double r = double(x) / (kTestWidth - 1);    // -1: 마지막 픽셀이 정확히 1.0
            double g = double(y) / (kTestHeight - 1);
            img.at(x, y) = Color(r, g, 0.0);
        }
    }
    return savePPM(img, "gradient.ppm");
}

// 회색 계단 11칸 — 감마가 맞으면 밝기가 눈으로 보기에 고르게 증가
bool testGrayRamp() {
    constexpr int kSteps = 11;
    Image img(kTestWidth, kTestHeight);
    for (int y = 0; y < kTestHeight; ++y) {
        for (int x = 0; x < kTestWidth; ++x) {
            int band = x * kSteps / kTestWidth;         // 0 ~ 10
            double v = double(band) / (kSteps - 1);     // 0.0 ~ 1.0
            img.at(x, y) = Color(v, v, v);
        }
    }
    return savePPM(img, "gray_ramp.ppm");
}

// NaN 블록 — 회색 배경 가운데 마젠타 사각형
bool testNaN() {
    Image img(kTestWidth, kTestHeight);
    double const nan = std::numeric_limits<double>::quiet_NaN();

    for (int y = 0; y < kTestHeight; ++y)
        for (int x = 0; x < kTestWidth; ++x)
            img.at(x, y) = Color(0.2, 0.2, 0.2);

    int cx = kTestWidth / 2, cy = kTestHeight / 2;
    for (int y = cy - 10; y < cy + 10; ++y)
        for (int x = cx - 10; x < cx + 10; ++x)
            img.at(x, y) = Color(nan, 0.0, 0.0);        // 한 채널만 NaN이어도 잡혀야 함

    return savePPM(img, "nan_test.ppm");
}

// readPFM 을 거치지 않고 파일의 float 데이터를 순서 그대로 읽기 (헤더는 건너뜀)
static std::vector<float> readRawPfmFloats(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    assert(file);

    std::string magic;
    int width = 0, height = 0;
    double scale = 0.0;
    file >> magic >> width >> height >> scale;
    assert(magic == "PF" && scale < 0.0);
    file.get();                                            // 헤더 뒤 개행 1바이트

    std::vector<float> data(static_cast<size_t>(width) * height * 3);
    file.read(reinterpret_cast<char*>(data.data()),
        static_cast<std::streamsize>(data.size() * sizeof(float)));
    assert(file);
    return data;
}

// 왕복 / 방향(파일 바이트 직접 확인) / 값 보존(1 초과, 음수, NaN) / 실패 시 out 유지 / 잘못된 파일 거부
void testPfm() {
    // 왕복: 픽셀마다 다른 값, 정사각형 아닌 크기
    {
        constexpr int kW = 4, kH = 3;
        Image src(kW, kH);
        for (int y = 0; y < kH; ++y) {
            for (int x = 0; x < kW; ++x) {
                src.at(x, y) = Color(x, y, x * 10 + y);
            }
        }
        assert(savePFM(src, "pfm_roundtrip.pfm"));

        Image dst(1, 1);
        assert(readPFM(outputPath("pfm_roundtrip.pfm"), dst));
        assert(dst.getWidth() == kW && dst.getHeight() == kH);
        for (int y = 0; y < kH; ++y) {
            for (int x = 0; x < kW; ++x) {
                assert(approx(dst.at(x, y), src.at(x, y), 1e-6));
            }
        }
    }

    // 방향: 파일에는 아래 행부터 → 첫 float 3개 = 왼쪽 아래, 마지막 행 첫 픽셀 = 왼쪽 위
    // (왕복 테스트는 쓰기·읽기가 둘 다 뒤집혀도 통과하므로 바이트를 직접 확인)
    {
        constexpr int kW = 3, kH = 2;
        Image img(kW, kH);
        img.at(0, 0) = Color(10, 20, 30);             // 왼쪽 위
        img.at(0, kH - 1) = Color(1, 2, 3);                // 왼쪽 아래
        img.at(kW - 1, 0) = Color(7, 8, 9);                // 오른쪽 위
        assert(savePFM(img, "pfm_orientation.pfm"));

        std::vector<float> raw = readRawPfmFloats(outputPath("pfm_orientation.pfm"));
        assert(raw.size() == static_cast<size_t>(kW * kH * 3));

        assert(raw[0] == 1.0f && raw[1] == 2.0f && raw[2] == 3.0f);

        const size_t top = static_cast<size_t>(kH - 1) * kW * 3;          // 마지막 행 = 이미지 맨 위
        assert(raw[top] == 10.0f && raw[top + 1] == 20.0f && raw[top + 2] == 30.0f);

        const size_t topRight = top + static_cast<size_t>(kW - 1) * 3;    // 행 안에서는 왼쪽 → 오른쪽
        assert(raw[topRight] == 7.0f && raw[topRight + 1] == 8.0f && raw[topRight + 2] == 9.0f);
    }

    // 값 보존: 클램프·감마 없음, NaN 그대로
    {
        Image img(4, 1);
        const double nan = std::numeric_limits<double>::quiet_NaN();
        img.at(0, 0) = Color(5.0, 100.0, 0.25);            // 1 초과
        img.at(1, 0) = Color(-1.0, -0.5, 0.0);             // 음수, 0
        img.at(2, 0) = Color(nan, 1.0, 2.0);               // NaN
        img.at(3, 0) = Color(1e-7, 65504.0, 0.1);          // 아주 작은 값 / 큰 값
        assert(savePFM(img, "pfm_values.pfm"));

        Image dst(1, 1);
        assert(readPFM(outputPath("pfm_values.pfm"), dst));
        assert(approx(dst.at(0, 0), Color(5.0, 100.0, 0.25), 1e-6));
        assert(approx(dst.at(1, 0), Color(-1.0, -0.5, 0.0), 1e-6));
        assert(std::isnan(dst.at(2, 0).x));
        assert(approx(dst.at(2, 0).y, 1.0, 1e-6) && approx(dst.at(2, 0).z, 2.0, 1e-6));
        // float 정밀도: 상대 오차 약 6e-8
        assert(std::fabs(dst.at(3, 0).x - 1e-7) < 1e-13);
        assert(approx(dst.at(3, 0).y, 65504.0, 1e-9));
        assert(std::fabs(dst.at(3, 0).z - 0.1) < 1e-8);
    }

    // 실패하면 out 그대로 / 잘못된 파일 거부
    {
        Image keep(2, 2);
        keep.at(1, 1) = Color(0.5, 0.5, 0.5);

        // 없는 파일
        assert(!readPFM(outputPath("pfm_does_not_exist.pfm"), keep));
        assert(keep.getWidth() == 2 && keep.getHeight() == 2);
        assert(approx(keep.at(1, 1), Color(0.5, 0.5, 0.5)));

        // PPM 파일 (매직 넘버 P3)
        assert(savePPM(keep, "pfm_not_a_pfm.ppm"));
        assert(!readPFM(outputPath("pfm_not_a_pfm.ppm"), keep));
        assert(approx(keep.at(1, 1), Color(0.5, 0.5, 0.5)));

        // 데이터가 잘린 파일: 헤더는 4×3 인데 float 는 1행 분량만
        {
            std::ofstream file(outputPath("pfm_truncated.pfm"), std::ios::binary);
            file << "PF\n4 3\n-1.0\n";
            float row[4 * 3] = {};
            file.write(reinterpret_cast<const char*>(row), sizeof(row));
        }
        assert(!readPFM(outputPath("pfm_truncated.pfm"), keep));
        assert(keep.getWidth() == 2 && keep.getHeight() == 2);
        assert(approx(keep.at(1, 1), Color(0.5, 0.5, 0.5)));
    }

    std::cout << "[pass] PFM\n";
}
