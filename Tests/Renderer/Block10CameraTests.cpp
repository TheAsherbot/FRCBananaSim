/**
 * @file Block10CameraTests.cpp
 * @brief Automated tests for Block 10 offscreen camera optics, Brown-Conrady distortion, motion blur, and NT4 Limelight Server.
 */

#include "Renderer/Block10CameraTests.h"

#include "Field/FieldSchema.h"
#include "Renderer/CameraOptics.h"
#include "Renderer/Renderer.h"
#include "Vision/LimelightNT4Bridge.h"
#include "Vision/LimelightProfileStore.h"
#include "Vision/VisionSystem.h"

#include <glm/gtc/matrix_transform.hpp>
#include <networktables/DoubleArrayTopic.h>
#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTableInstance.h>
#include <nlohmann/json.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <thread>
#include <vector>

namespace FRCBananaSim::Tests
{
namespace
{
    constexpr double kPi = 3.14159265358979323846;

    struct BrightRegionStats
    {
        int count = 0;
        double centroidX = 0.0;
        double centroidY = 0.0;
        int minX = 1000000;
        int maxX = -1;
        double meanLuma = 0.0;
        double stdDevLuma = 0.0;
    };

    BrightRegionStats AnalyzeBrightPixels(
        const std::vector<uint8_t>& rgba,
        int w,
        int h,
        uint8_t lumaThreshold = 140,
        int yStart = 0,
        int yEnd = -1)
    {
        BrightRegionStats s;
        if (yEnd < 0 || yEnd > h) yEnd = h;
        yStart = std::max(0, yStart);

        double sumX = 0.0, sumY = 0.0, sumW = 0.0;
        double lumaSum = 0.0, lumaSqSum = 0.0;
        int totalPx = 0;

        for (int y = yStart; y < yEnd; ++y)
        {
            for (int x = 0; x < w; ++x)
            {
                const size_t idx = (static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)) * 4u;
                const double r = rgba[idx + 0];
                const double g = rgba[idx + 1];
                const double b = rgba[idx + 2];
                const double luma = 0.2126 * r + 0.7152 * g + 0.0722 * b;
                lumaSum += luma;
                lumaSqSum += luma * luma;
                ++totalPx;

                if (luma >= static_cast<double>(lumaThreshold))
                {
                    const double weight = luma - static_cast<double>(lumaThreshold) + 1.0;
                    sumX += static_cast<double>(x) * weight;
                    sumY += static_cast<double>(y) * weight;
                    sumW += weight;
                    ++s.count;
                    s.minX = std::min(s.minX, x);
                    s.maxX = std::max(s.maxX, x);
                }
            }
        }
        if (sumW > 0.0)
        {
            s.centroidX = sumX / sumW;
            s.centroidY = sumY / sumW;
        }
        if (totalPx > 0)
        {
            s.meanLuma = lumaSum / static_cast<double>(totalPx);
            const double var = std::max(0.0, (lumaSqSum / static_cast<double>(totalPx)) - s.meanLuma * s.meanLuma);
            s.stdDevLuma = std::sqrt(var);
        }
        return s;
    }

    void TestCameraIntrinsicsDistortionAndJson(TestContext& ctx)
    {
        using namespace Renderer;

        const auto ll3g = CreateLimelightPresetIntrinsics(LimelightModelPreset::Limelight3G);
        TEST_EXPECT_EQ(ctx, ll3g.width, 1280);
        TEST_EXPECT_EQ(ctx, ll3g.height, 800);
        TEST_EXPECT_NEAR(ctx, ll3g.HorizontalFovDeg(), 82.0, 0.2);

        // Distortion round-trip accuracy
        CameraIntrinsics ci = ll3g;
        ci.k1 = -0.28;
        ci.k2 = 0.09;
        ci.k3 = -0.01;
        ci.p1 = 0.004;
        ci.p2 = -0.003;

        const glm::dvec2 undist(0.32, -0.21);
        const glm::dvec2 dist = ci.DistortNormalized(undist);
        const glm::dvec2 recovered = ci.UndistortNormalized(dist, 12);
        TEST_EXPECT_NEAR(ctx, recovered.x, undist.x, 1e-6);
        TEST_EXPECT_NEAR(ctx, recovered.y, undist.y, 1e-6);
        TEST_EXPECT_TRUE(ctx, ci.ComputeRecommendedOverscanScale() > 1.05f);

        // OpenCV calibration JSON loader
        const std::filesystem::path tmpCalib = std::filesystem::temp_directory_path() / "block10_opencv_calib.json";
        {
            nlohmann::json j = {
                { "image_width", 640 },
                { "image_height", 480 },
                { "camera_matrix", { { 555.5, 0.0, 324.2 }, { 0.0, 556.8, 238.9 }, { 0.0, 0.0, 1.0 } } },
                { "distortion_coefficients", { -0.31, 0.11, 0.002, -0.0015, -0.02 } }
            };
            std::ofstream ofs(tmpCalib);
            ofs << j.dump(2);
        }

        CameraIntrinsics loaded;
        std::string err;
        TEST_EXPECT_TRUE(ctx, LoadCameraCalibrationJson(tmpCalib, loaded, &err));
        TEST_EXPECT_EQ(ctx, loaded.width, 640);
        TEST_EXPECT_EQ(ctx, loaded.height, 480);
        TEST_EXPECT_NEAR(ctx, loaded.fx, 555.5, 1e-4);
        TEST_EXPECT_NEAR(ctx, loaded.fy, 556.8, 1e-4);
        TEST_EXPECT_NEAR(ctx, loaded.cx, 324.2, 1e-4);
        TEST_EXPECT_NEAR(ctx, loaded.cy, 238.9, 1e-4);
        TEST_EXPECT_NEAR(ctx, loaded.k1, -0.31, 1e-4);
        TEST_EXPECT_NEAR(ctx, loaded.k2, 0.11, 1e-4);
        TEST_EXPECT_NEAR(ctx, loaded.p1, 0.002, 1e-5);
        TEST_EXPECT_NEAR(ctx, loaded.p2, -0.0015, 1e-5);
        TEST_EXPECT_NEAR(ctx, loaded.k3, -0.02, 1e-4);

        // Camera store JSON round-trip
        const std::filesystem::path tmpStore = std::filesystem::temp_directory_path() / "block10_camera_store.json";
        CameraSystemStore store = CreateDefaultCameraSystemStore();
        store.nt4Mode = LimelightNT4Mode::Client;
        store.nt4Port = 5811;
        store.cameras[0].intrinsics = loaded;
        store.cameras[0].optics.exposureTimeMs = 6.5f;
        TEST_EXPECT_TRUE(ctx, SaveCameraSystemStore(tmpStore, store, &err));

        CameraSystemStore reloaded;
        TEST_EXPECT_TRUE(ctx, LoadCameraSystemStore(tmpStore, reloaded, &err));
        TEST_EXPECT_EQ(ctx, static_cast<int>(reloaded.nt4Mode), static_cast<int>(LimelightNT4Mode::Client));
        TEST_EXPECT_EQ(ctx, static_cast<int>(reloaded.nt4Port), 5811);
        TEST_EXPECT_NEAR(ctx, reloaded.cameras[0].intrinsics.fx, 555.5, 1e-4);
        TEST_EXPECT_NEAR(ctx, reloaded.cameras[0].optics.exposureTimeMs, 6.5f, 1e-4f);

        std::error_code ec;
        std::filesystem::remove(tmpCalib, ec);
        std::filesystem::remove(tmpStore, ec);
    }

    void TestGpuBrownConradyMotionBlurExposureAndNoise(TestContext& ctx)
    {
        using namespace Renderer;

        FRCBananaSim::Renderer::Renderer renderer(640, 480, "Block10CameraGpuTest", true);
        if (!renderer.IsValid())
        {
            return;
        }

        // Use DarkStudio backdrop + High tier with shadows off so target contrast is clean and fast
        RenderProfile prof = CreateVenuePreset(VenuePresetId::ChampionshipArena);
        prof.fidelityTier = RenderFidelityTier::Medium;
        prof.shadows.projectionMode = ShadowProjectionMode::Off;
        prof.ibl.enabled = false;
        prof.ibl.backdropStyle = SkyboxBackdropStyle::DarkStudio;
        prof.ibl.backdropExposure = 0.05f;
        renderer.ApplyRenderSettings(prof);

        // 1. Brown-Conrady Distortion Match Test
        {
            SimCameraConfig cam;
            cam.name = "test_dist";
            cam.enabled = true;
            cam.mountOffsetNwuM = { 0.0, 0.0, 0.0 };
            cam.yawDeg = 0.0;
            cam.pitchDeg = 0.0;
            cam.rollDeg = 0.0;
            cam.intrinsics.width = 640;
            cam.intrinsics.height = 480;
            cam.intrinsics.fx = 520.0;
            cam.intrinsics.fy = 520.0;
            cam.intrinsics.cx = 320.0;
            cam.intrinsics.cy = 240.0;
            cam.intrinsics.k1 = -0.35;
            cam.intrinsics.k2 = 0.12;
            cam.intrinsics.p1 = 0.012;
            cam.intrinsics.p2 = -0.008;
            cam.optics.bloomEnabled = false;
            cam.optics.sensorNoiseStdDev = 0.0f;
            cam.optics.shotNoiseStrength = 0.0f;
            cam.optics.enableMotionBlur = false;
            cam.optics.toneMapMode = ToneMapMode::LinearOff;

            // Place a bright small sphere off-axis in front of camera (+Z forward in Engine)
            const glm::vec3 targetWorld(-0.95f, 0.55f, 3.0f);
            std::vector<SceneTriangleBatch> tris(1);
            const float hs = 0.04f;
            tris[0].color = glm::vec3(1.0f, 1.0f, 1.0f);
            tris[0].positions = {
                targetWorld + glm::vec3(-hs, -hs, 0.0f),
                targetWorld + glm::vec3( hs, -hs, 0.0f),
                targetWorld + glm::vec3( hs,  hs, 0.0f),
                targetWorld + glm::vec3(-hs, -hs, 0.0f),
                targetWorld + glm::vec3( hs,  hs, 0.0f),
                targetWorld + glm::vec3(-hs,  hs, 0.0f)
            };

            RenderFrameSubmission sub;
            sub.extraTriangles = &tris;

            // Undistorted render
            cam.optics.enableDistortion = false;
            auto poseUndist = ComputeCameraWorldPoseAndMotion(cam, glm::vec3(0.0f), glm::quat(1.0f, 0, 0, 0), glm::vec3(0.0f), glm::vec3(0.0f));
            TEST_EXPECT_TRUE(ctx, renderer.RenderSimCamera(cam, poseUndist, sub));
            int rw = 0, rh = 0;
            std::vector<uint8_t> imgUndist;
            TEST_EXPECT_TRUE(ctx, renderer.ReadCameraImageRgba8(cam.name, rw, rh, imgUndist));
            const auto statsUndist = AnalyzeBrightPixels(imgUndist, rw, rh, 200);
            TEST_EXPECT_TRUE(ctx, statsUndist.count > 5);

            glm::dvec2 expectedUndist{};
            double depthM = 0.0;
            TEST_EXPECT_TRUE(ctx, cam.intrinsics.ProjectWorldPoint(poseUndist.viewMatrix, targetWorld, expectedUndist, depthM, false));
            TEST_EXPECT_NEAR(ctx, statsUndist.centroidX, expectedUndist.x, 1.5);
            TEST_EXPECT_NEAR(ctx, statsUndist.centroidY, expectedUndist.y, 1.5);

            // Distorted render matching Brown-Conrady coefficients
            cam.optics.enableDistortion = true;
            auto poseDist = ComputeCameraWorldPoseAndMotion(cam, glm::vec3(0.0f), glm::quat(1.0f, 0, 0, 0), glm::vec3(0.0f), glm::vec3(0.0f));
            TEST_EXPECT_TRUE(ctx, renderer.RenderSimCamera(cam, poseDist, sub));
            std::vector<uint8_t> imgDist;
            TEST_EXPECT_TRUE(ctx, renderer.ReadCameraImageRgba8(cam.name, rw, rh, imgDist));
            const auto statsDist = AnalyzeBrightPixels(imgDist, rw, rh, 200);
            TEST_EXPECT_TRUE(ctx, statsDist.count > 5);

            glm::dvec2 expectedDist{};
            TEST_EXPECT_TRUE(ctx, cam.intrinsics.ProjectWorldPoint(poseDist.viewMatrix, targetWorld, expectedDist, depthM, true));
            TEST_EXPECT_NEAR(ctx, statsDist.centroidX, expectedDist.x, 2.0);
            TEST_EXPECT_NEAR(ctx, statsDist.centroidY, expectedDist.y, 2.0);
            // Barrel distortion pulls off-axis point noticeably inward toward cx, cy
            TEST_EXPECT_TRUE(ctx, std::abs(statsDist.centroidX - 320.0) < std::abs(statsUndist.centroidX - 320.0) - 5.0);
        }

        // 2. 360 deg/s Spinning Chassis Motion Blur & Rolling Shutter Test
        {
            SimCameraConfig cam;
            cam.name = "test_blur";
            cam.enabled = true;
            cam.mountOffsetNwuM = { 0.0, 0.0, 0.0 };
            cam.yawDeg = 0.0;
            cam.pitchDeg = 0.0;
            cam.rollDeg = 0.0;
            cam.intrinsics.width = 640;
            cam.intrinsics.height = 480;
            cam.intrinsics.fx = 550.0;
            cam.intrinsics.fy = 550.0;
            cam.intrinsics.cx = 320.0;
            cam.intrinsics.cy = 240.0;
            cam.optics.enableDistortion = false;
            cam.optics.bloomEnabled = false;
            cam.optics.sensorNoiseStdDev = 0.0f;
            cam.optics.shotNoiseStrength = 0.0f;
            cam.optics.autoNormalizeExposure = true;
            cam.optics.toneMapMode = ToneMapMode::LinearOff;
            cam.optics.motionBlurSamples = 24;

            // Vertical bright bar at z = 4.0 m
            std::vector<SceneTriangleBatch> barTris(1);
            barTris[0].color = glm::vec3(1.0f, 1.0f, 1.0f);
            const float bw = 0.04f, bh = 1.2f, bz = 4.0f;
            barTris[0].positions = {
                { -bw, -bh, bz }, {  bw, -bh, bz }, {  bw,  bh, bz },
                { -bw, -bh, bz }, {  bw,  bh, bz }, { -bw,  bh, bz }
            };
            RenderFrameSubmission sub;
            sub.extraTriangles = &barTris;

            // Spinning at 360 deg/s around Engine +Y axis
            const glm::vec3 angVel360(0.0f, static_cast<float>(2.0 * kPi), 0.0f);

            int rw = 0, rh = 0;
            std::vector<uint8_t> imgNoBlur, img4ms, img16ms, imgRolling;

            cam.optics.enableMotionBlur = false;
            cam.optics.exposureTimeMs = 16.0f;
            auto pose0 = ComputeCameraWorldPoseAndMotion(cam, glm::vec3(0.0f), glm::quat(1.0f, 0, 0, 0), glm::vec3(0.0f), angVel360);
            TEST_EXPECT_TRUE(ctx, renderer.RenderSimCamera(cam, pose0, sub));
            TEST_EXPECT_TRUE(ctx, renderer.ReadCameraImageRgba8(cam.name, rw, rh, imgNoBlur));
            const auto s0 = AnalyzeBrightPixels(imgNoBlur, rw, rh, 60);
            const int spanOff = s0.maxX - s0.minX;

            cam.optics.enableMotionBlur = true;
            cam.optics.exposureTimeMs = 4.0f;
            auto pose4 = ComputeCameraWorldPoseAndMotion(cam, glm::vec3(0.0f), glm::quat(1.0f, 0, 0, 0), glm::vec3(0.0f), angVel360);
            TEST_EXPECT_TRUE(ctx, renderer.RenderSimCamera(cam, pose4, sub));
            TEST_EXPECT_TRUE(ctx, renderer.ReadCameraImageRgba8(cam.name, rw, rh, img4ms));
            const auto s4 = AnalyzeBrightPixels(img4ms, rw, rh, 30);
            const int span4 = s4.maxX - s4.minX;

            cam.optics.exposureTimeMs = 16.0f;
            auto pose16 = ComputeCameraWorldPoseAndMotion(cam, glm::vec3(0.0f), glm::quat(1.0f, 0, 0, 0), glm::vec3(0.0f), angVel360);
            TEST_EXPECT_TRUE(ctx, renderer.RenderSimCamera(cam, pose16, sub));
            TEST_EXPECT_TRUE(ctx, renderer.ReadCameraImageRgba8(cam.name, rw, rh, img16ms));
            const auto s16 = AnalyzeBrightPixels(img16ms, rw, rh, 15);
            const int span16 = s16.maxX - s16.minX;

            std::cout << "  [Block10 MotionBlur 360deg/s] spanOff=" << spanOff
                      << "px span4ms=" << span4 << "px span16ms=" << span16 << "px\n";
            TEST_EXPECT_TRUE(ctx, span4 > spanOff + 4);
            TEST_EXPECT_TRUE(ctx, span16 > span4 + 15);

            // Expected angular blur at 16ms * 360 deg/s = 5.76 deg -> ~55 px
            const double expectedBlurPx = cam.intrinsics.fx * std::tan(2.0 * kPi * 0.016);
            TEST_EXPECT_NEAR(ctx, static_cast<double>(span16 - spanOff), expectedBlurPx, 18.0);

            // Rolling shutter test: top band vs bottom band horizontal centroid skew
            cam.optics.rollingShutterEnabled = true;
            cam.optics.rollingShutterReadoutMs = 16.0f;
            cam.optics.exposureTimeMs = 4.0f;
            auto poseRoll = ComputeCameraWorldPoseAndMotion(cam, glm::vec3(0.0f), glm::quat(1.0f, 0, 0, 0), glm::vec3(0.0f), angVel360);
            TEST_EXPECT_TRUE(ctx, renderer.RenderSimCamera(cam, poseRoll, sub));
            TEST_EXPECT_TRUE(ctx, renderer.ReadCameraImageRgba8(cam.name, rw, rh, imgRolling));
            const auto topStats = AnalyzeBrightPixels(imgRolling, rw, rh, 25, 100, 160);
            const auto botStats = AnalyzeBrightPixels(imgRolling, rw, rh, 25, 320, 380);
            TEST_EXPECT_TRUE(ctx, topStats.count > 10 && botStats.count > 10);
            TEST_EXPECT_TRUE(ctx, std::abs(topStats.centroidX - botStats.centroidX) > 6.0);
        }

        // 3. Exposure, Gain & Sensor Noise Test
        {
            SimCameraConfig cam;
            cam.name = "test_exp";
            cam.enabled = true;
            cam.mountOffsetNwuM = { 0.0, 0.0, 0.0 };
            cam.yawDeg = 0.0;
            cam.pitchDeg = 0.0;
            cam.rollDeg = 0.0;
            cam.intrinsics.width = 160;
            cam.intrinsics.height = 120;
            cam.intrinsics.fx = 150.0;
            cam.intrinsics.fy = 150.0;
            cam.intrinsics.cx = 80.0;
            cam.intrinsics.cy = 60.0;
            cam.optics.enableDistortion = false;
            cam.optics.enableMotionBlur = false;
            cam.optics.bloomEnabled = false;
            cam.optics.autoNormalizeExposure = false;
            cam.optics.referenceExposureMs = 4.0f;
            cam.optics.toneMapMode = ToneMapMode::LinearOff;
            cam.optics.sensorNoiseStdDev = 0.0f;
            cam.optics.shotNoiseStrength = 0.0f;

            std::vector<SceneTriangleBatch> wallTris(1);
            wallTris[0].color = glm::vec3(0.20f, 0.20f, 0.20f);
            wallTris[0].positions = {
                { -5.0f, -5.0f, 2.0f }, {  5.0f, -5.0f, 2.0f }, {  5.0f,  5.0f, 2.0f },
                { -5.0f, -5.0f, 2.0f }, {  5.0f,  5.0f, 2.0f }, { -5.0f,  5.0f, 2.0f }
            };
            RenderFrameSubmission sub;
            sub.extraTriangles = &wallTris;

            auto pose = ComputeCameraWorldPoseAndMotion(cam, glm::vec3(0.0f), glm::quat(1.0f, 0, 0, 0), glm::vec3(0.0f), glm::vec3(0.0f));
            int rw = 0, rh = 0;
            std::vector<uint8_t> imgLow, imgHigh, imgNoisy;

            cam.optics.exposureTimeMs = 2.0f;
            cam.optics.gainDb = 0.0f;
            TEST_EXPECT_TRUE(ctx, renderer.RenderSimCamera(cam, pose, sub));
            TEST_EXPECT_TRUE(ctx, renderer.ReadCameraImageRgba8(cam.name, rw, rh, imgLow));
            const auto stLow = AnalyzeBrightPixels(imgLow, rw, rh, 1);

            cam.optics.exposureTimeMs = 8.0f;
            cam.optics.gainDb = 6.0f;
            TEST_EXPECT_TRUE(ctx, renderer.RenderSimCamera(cam, pose, sub));
            TEST_EXPECT_TRUE(ctx, renderer.ReadCameraImageRgba8(cam.name, rw, rh, imgHigh));
            const auto stHigh = AnalyzeBrightPixels(imgHigh, rw, rh, 1);
            TEST_EXPECT_TRUE(ctx, stHigh.meanLuma > stLow.meanLuma + 40.0);

            cam.optics.sensorNoiseStdDev = 0.04f;
            cam.optics.shotNoiseStrength = 0.05f;
            TEST_EXPECT_TRUE(ctx, renderer.RenderSimCamera(cam, pose, sub));
            TEST_EXPECT_TRUE(ctx, renderer.ReadCameraImageRgba8(cam.name, rw, rh, imgNoisy));
            const auto stNoisy = AnalyzeBrightPixels(imgNoisy, rw, rh, 1);
            TEST_EXPECT_TRUE(ctx, stNoisy.stdDevLuma > stHigh.stdDevLuma + 5.0);

            cam.optics.sensorNoiseStdDev = 0.0f;
            cam.optics.shotNoiseStrength = 0.0f;
            cam.optics.blackLevel = 0.15f;
            std::vector<uint8_t> imgBlackLift;
            TEST_EXPECT_TRUE(ctx, renderer.RenderSimCamera(cam, pose, sub));
            TEST_EXPECT_TRUE(ctx, renderer.ReadCameraImageRgba8(cam.name, rw, rh, imgBlackLift));
            const auto stBlack = AnalyzeBrightPixels(imgBlackLift, rw, rh, 1);
            TEST_EXPECT_TRUE(ctx, stBlack.meanLuma > stLow.meanLuma + 25.0);
        }

        std::string glErr;
        TEST_EXPECT_TRUE(ctx, renderer.CheckGlErrors(&glErr));
    }

    void TestLimelightNT4ServerAndVisibility(TestContext& ctx)
    {
        using namespace Renderer;

        Vision::LimelightProfileStore emptyProfileStore;
        Vision::VisionSystem vs;
        Robot::Schema::RobotCameraConfig scCam;
        scCam.name = "limelight";
        scCam.cameraKind = "limelight_hw";
        scCam.ntTableName = "limelight";
        scCam.mountOffsetM = { 0.0, 0.0, 0.35 };
        scCam.optics.sensorNoiseStdDev = 0.0;
        Robot::Schema::ApplyCameraHardwarePreset(scCam, "limelight_3g");
        scCam.intrinsics.k1 = scCam.intrinsics.k2 = scCam.intrinsics.k3 = 0.0;
        Robot::Schema::VisionPipelineConfig p0;
        p0.index = 0; p0.type = "apriltag";
        scCam.pipelines = { p0 };
        vs.ConfigureFromSidecar({ scCam }, emptyProfileStore, "b10camtest");
        vs.SetAllowAnalyticalHeadless(true);
        vs.SetCameraActive(0, true);

        const double fieldL = 16.54, fieldW = 8.21;
        const glm::dvec3 robotNwu(5.0, 4.0, 0.0);
        const glm::dvec3 robotEngD = Field::FieldCoords::WpiNwuToEngine(robotNwu, fieldL, fieldW);
        const glm::vec3 robotEng(static_cast<float>(robotEngD.x), static_cast<float>(robotEngD.y), static_cast<float>(robotEngD.z));
        const glm::quat robotRotEng(1.0f, 0.0f, 0.0f, 0.0f);

        std::vector<Field::AprilTag> tags;
        tags.push_back({ 7, { 8.0, 4.3, 0.35 }, 180.0 });
        tags.push_back({ 12, { 2.0, 4.0, 0.35 }, 0.0 });

        vs.UpdateCpuBudget(0.02);
        vs.UpdateCameraPoseAndMotion(0, robotEng, robotRotEng, glm::vec3(0.0f), glm::vec3(0.0f), robotNwu, 0.0, 0.0, 0.0, fieldL, fieldW);
        vs.EvaluateCamera(0, tags, fieldL, fieldW, nullptr);
        const auto mVisible = vs.GetCameras()[0].result;

        TEST_EXPECT_TRUE(ctx, mVisible.valid);
        TEST_EXPECT_EQ(ctx, static_cast<int64_t>(std::lround(mVisible.tid)), int64_t(7));
        TEST_EXPECT_EQ(ctx, mVisible.rawfiducials.size(), size_t(7));
        TEST_EXPECT_TRUE(ctx, mVisible.tx < -4.0 && mVisible.tx > -8.0);
        TEST_EXPECT_NEAR(ctx, mVisible.ty, 0.0, 0.5);
        TEST_EXPECT_TRUE(ctx, mVisible.ta > 0.01);
        TEST_EXPECT_NEAR(ctx, mVisible.botpose_wpiblue[0], 5.0, 1e-4);
        TEST_EXPECT_NEAR(ctx, mVisible.botpose_wpiblue[1], 4.0, 1e-4);

        // Occluded tag -> valid = false
        vs.EvaluateCamera(0, tags, fieldL, fieldW, nullptr,
            [](const glm::vec3&, const glm::vec3&) { return true; });
        TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].result.valid);
        TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].result.tid, -1.0, 1e-6);

        // Restore unoccluded result for NT4 publish loop
        vs.EvaluateCamera(0, tags, fieldL, fieldW, nullptr);

        // Real NT4 Server -> Independent NT4 Client read verification
        const unsigned int testPort = 15810;
        Vision::LimelightNT4Bridge server;
        TEST_EXPECT_TRUE(ctx, server.StartServer("", static_cast<uint16_t>(testPort)));

        nt::NetworkTableInstance client = nt::NetworkTableInstance::Create();
        client.StartClient4("Block10TestRobotClient");
        client.SetServer("127.0.0.1", testPort);
        {
            auto tvSub = client.GetDoubleTopic("/limelight/tv").Subscribe(0.0);
        auto txSub = client.GetDoubleTopic("/limelight/tx").Subscribe(0.0);
        auto tySub = client.GetDoubleTopic("/limelight/ty").Subscribe(0.0);
        auto taSub = client.GetDoubleTopic("/limelight/ta").Subscribe(0.0);
        auto tidSub = client.GetDoubleTopic("/limelight/tid").Subscribe(-1.0);
        auto clSub = client.GetDoubleTopic("/limelight/cl").Subscribe(0.0);
        auto tlSub = client.GetDoubleTopic("/limelight/tl").Subscribe(0.0);
        auto bpSub = client.GetDoubleArrayTopic("/limelight/botpose_wpiblue").Subscribe({});

        bool gotData = false;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(3000);
        while (std::chrono::steady_clock::now() < deadline)
        {
            server.Publish(vs);
            server.Flush();
            client.Flush();
            if (client.IsConnected() && tvSub.Get(0.0) > 0.5 && static_cast<int64_t>(tidSub.Get(-1.0)) == 7)
            {
                gotData = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }

        TEST_EXPECT_TRUE(ctx, gotData);
        if (gotData)
        {
            TEST_EXPECT_NEAR(ctx, tvSub.Get(0.0), 1.0, 1e-6);
            TEST_EXPECT_NEAR(ctx, txSub.Get(0.0), mVisible.tx, 1e-4);
            TEST_EXPECT_NEAR(ctx, tySub.Get(0.0), mVisible.ty, 1e-4);
            TEST_EXPECT_NEAR(ctx, taSub.Get(0.0), mVisible.ta, 1e-4);
            TEST_EXPECT_NEAR(ctx, tidSub.Get(-1.0), 7.0, 1e-6);
            TEST_EXPECT_NEAR(ctx, clSub.Get(0.0), mVisible.cl, 1e-4);
            TEST_EXPECT_NEAR(ctx, tlSub.Get(0.0), mVisible.tl, 1e-4);
            const auto bp = bpSub.Get();
            TEST_EXPECT_EQ(ctx, bp.size(), size_t(11));
            if (bp.size() >= 11)
            {
                TEST_EXPECT_NEAR(ctx, bp[0], 5.0, 1e-4);
                TEST_EXPECT_NEAR(ctx, bp[1], 4.0, 1e-4);
                TEST_EXPECT_NEAR(ctx, bp[7], 1.0, 1e-4);
            }
        }

        }
        client.StopClient();
        nt::NetworkTableInstance::Destroy(client);
        server.Stop();
    }
} // namespace

void TestCameraVisualPlanAndDefaults(TestContext& ctx)
{
    using namespace Renderer;
    // Default optics = historical pipeline for every main tier (incl. Legacy main:
    // Follow Main still runs HDR + optics, exactly as before visual tuning existed).
    const CameraOpticsSettings def;
    TEST_EXPECT_EQ(ctx, def.tierOverride, -1);
    for (auto mainTier : { RenderFidelityTier::Ultra, RenderFidelityTier::High,
                           RenderFidelityTier::Medium, RenderFidelityTier::LowLegacy })
    {
        const auto plan = ComputeCameraPassPlan(def, mainTier, true);
        TEST_EXPECT_TRUE(ctx, plan.tier == mainTier);
        TEST_EXPECT_FALSE(ctx, plan.legacyDirect);
        TEST_EXPECT_TRUE(ctx, plan.hdrTarget);
        TEST_EXPECT_TRUE(ctx, plan.opticsPass);
        TEST_EXPECT_TRUE(ctx, plan.velocityMrt);
        TEST_EXPECT_TRUE(ctx, plan.bloom);   // bloom on, intensity 0.16
        TEST_EXPECT_TRUE(ctx, plan.velMax);  // motion blur 12 samples
    }
    // DiagnosticClay main -> Medium camera (historical).
    TEST_EXPECT_TRUE(ctx, ResolveCameraRenderTier(def, RenderFidelityTier::DiagnosticClay)
        == RenderFidelityTier::Medium);
    // Shadow/IBL gating unchanged.
    TEST_EXPECT_TRUE(ctx, ComputeCameraPassPlan(def, RenderFidelityTier::Ultra, true).shadowPass);
    TEST_EXPECT_FALSE(ctx, ComputeCameraPassPlan(def, RenderFidelityTier::Ultra, false).shadowPass);
    TEST_EXPECT_FALSE(ctx, ComputeCameraPassPlan(def, RenderFidelityTier::High, true).shadowPass);
    TEST_EXPECT_TRUE(ctx, ComputeCameraPassPlan(def, RenderFidelityTier::High, true).iblUpdate);
    TEST_EXPECT_FALSE(ctx, ComputeCameraPassPlan(def, RenderFidelityTier::Medium, true).iblUpdate);

    // Explicit Legacy: every heavy pass skipped.
    CameraOpticsSettings legacy = def;
    legacy.tierOverride = static_cast<int>(RenderFidelityTier::LowLegacy);
    const auto lp = ComputeCameraPassPlan(legacy, RenderFidelityTier::Ultra, true);
    TEST_EXPECT_TRUE(ctx, lp.tier == RenderFidelityTier::LowLegacy);
    TEST_EXPECT_TRUE(ctx, lp.legacyDirect);
    TEST_EXPECT_FALSE(ctx, lp.hdrTarget);
    TEST_EXPECT_FALSE(ctx, lp.bloom);
    TEST_EXPECT_FALSE(ctx, lp.velocityMrt);
    TEST_EXPECT_FALSE(ctx, lp.velMax);
    TEST_EXPECT_FALSE(ctx, lp.opticsPass);
    TEST_EXPECT_FALSE(ctx, lp.iblUpdate);
    TEST_EXPECT_FALSE(ctx, lp.shadowPass);

    // Explicit tier wins over main; toggles gate their passes.
    CameraOpticsSettings tuned = def;
    tuned.tierOverride = static_cast<int>(RenderFidelityTier::Ultra);
    tuned.bloomEnabled = false;
    tuned.enableMotionBlur = false;
    const auto tp = ComputeCameraPassPlan(tuned, RenderFidelityTier::LowLegacy, true);
    TEST_EXPECT_TRUE(ctx, tp.tier == RenderFidelityTier::Ultra);
    TEST_EXPECT_FALSE(ctx, tp.legacyDirect);
    TEST_EXPECT_FALSE(ctx, tp.bloom);
    TEST_EXPECT_FALSE(ctx, tp.velMax);
    TEST_EXPECT_TRUE(ctx, tp.shadowPass);
    tuned.rollingShutterEnabled = true;
    TEST_EXPECT_TRUE(ctx, ComputeCameraPassPlan(tuned, RenderFidelityTier::LowLegacy, true).velMax);
}

void RunBlock10CameraTests(TestContext& ctx)
{
    TestCameraVisualPlanAndDefaults(ctx);
    TestCameraIntrinsicsDistortionAndJson(ctx);
    TestGpuBrownConradyMotionBlurExposureAndNoise(ctx);
    TestLimelightNT4ServerAndVisibility(ctx);
}
} // namespace FRCBananaSim::Tests
