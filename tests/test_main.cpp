// ===========================================================================
// renderer_tests — entry point
//
// - assert based: run in Debug (Release defines NDEBUG and removes every assert)
// - tests live in tests/test_<module>.cpp, shared helpers in test_util.h/.cpp
// - image outputs go to RENDERER_OUTPUT_DIR (project root/output)
// ===========================================================================

#include <iostream>

#include "tests.h"

int main() {

#ifdef NDEBUG
    std::cerr << "Unit tests must be run in debug mode. \n";
    return 1;
#endif

    testVec3();
    testLuminance();
    testImageBasics();
    testRay();
    testCamera();
    testCameraLookAt();
    testSphere();
    testTriangle();
    testAabb();
    testMeshGen();
    testSpawnRay();
    testPfm();
    testBvhBuild();
    testBvhIntersect();
    testBvhPrimIndex();
    testRng();
    testObjLoader();
    testObjNormals();
    testSceneShadingNormal();
    testSceneBuildMethod();
    testSampleUniformTriangle();
    testSceneLights();
    testSampleLight();
    testBvhOccluded();
    testBvhSAH();
    testSceneOccluded();
    testSceneVisible();
    testEvalBSDF();
    testEstimateDirectLight();
    testRadianceDirect();
    testFrame();
    testSampleCosineHemisphere();
    testSampleBSDF();
    testPathBSDF();
    testPdfLight();
    testPowerHeuristic();
    testPathMIS();
    testRussianRoulette();
    testReflect();
    testSampleConductor();
    testPathConductor();
    testFresnelDielectric();
    testRefract();
    testSampleDielectric();
    testCornellBoxWinding();
    testPathDielectric();
    testShadingNormals();
    testMTLLoader();
    testSceneLoader();
    testProgressiveRenderer();

    std::cout << "All unit tests passed.\n";

    bool ok = true;
    ok &= testGradient();
    ok &= testGrayRamp();
    ok &= testNaN();
    ok &= testRngImages();
    ok &= testTriangleSamplingImages();

    return ok ? 0 : 1;
}
