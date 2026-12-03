#pragma once
// Test entry points, one group per tests/test_<module>.cpp (called from test_main.cpp).

// test_math.cpp
void testVec3();
void testRng();
bool testRngImages();
void testFrame();
void testLuminance();

// test_image.cpp
void testImageBasics();
bool testGradient();
bool testGrayRamp();
bool testNaN();
void testPfm();

// test_geometry.cpp
void testRay();
void testCamera();
void testSphere();
void testTriangle();
void testAabb();
void testMeshGen();
void testCameraLookAt();
void testSpawnRay();

// test_bvh.cpp
void testBvhBuild();
void testBvhIntersect();
void testBvhPrimIndex();
void testBvhOccluded();
void testBvhSAH();

// test_scene.cpp
void testObjLoader();
void testObjNormals();
void testSceneShadingNormal();
void testSceneBuildMethod();
void testSceneLights();
void testSampleLight();
void testSceneOccluded();
void testSceneVisible();
void testPdfLight();
void testCornellBoxWinding();
void testMTLLoader();
void testSceneLoader();

// test_sampling.cpp
void testSampleUniformTriangle();
bool testTriangleSamplingImages();
void testSampleCosineHemisphere();
void testPowerHeuristic();

// test_bsdf.cpp
void testEvalBSDF();
void testSampleBSDF();
void testReflect();
void testSampleConductor();
void testFresnelDielectric();
void testRefract();
void testSampleDielectric();

// test_integrator.cpp
void testEstimateDirectLight();
void testRadianceDirect();
void testPathBSDF();
void testPathMIS();
void testRussianRoulette();
void testPathConductor();
void testPathDielectric();
void testShadingNormals();

// test_renderer.cpp
void testProgressiveRenderer();
