/**
 * @file Block11PixelVisionTests.cpp
 * @brief Automated Block 11 tests: mipmap-safe AprilTag atlas, OpenGL PBR + async PBO pixel solving,
 *        IPPE-Square & MegaTag2 sweeps, HSV/contour & fallback detector, Pipeline FPS Cap + calibrated.json,
 *        LatencyRingBuffer + NT4 PoseEstimator fusion, and headless fail-closed policy.
 */

#include "Vision/Block11PixelVisionTests.h"

#include "Calibration/CalibrationOverlay.h"
#include "Field/FieldSchema.h"
#include "Renderer/AprilTagTextureAtlas.h"
#include "Renderer/CameraOptics.h"
#include "Renderer/Renderer.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Vision/AprilTagPnPSolver.h"
#include "Vision/ColorContourSolver.h"
#include "Vision/LatencyRingBuffer.h"
#include "Vision/LimelightNT4Bridge.h"
#include "Vision/LimelightProfileStore.h"
#include "Vision/OnnxObjectDetector.h"
#include "Vision/VisionSystem.h"
#include "Vision/VisionValidationRunner.h"

#include <glad/glad.h>
#include <glm/gtc/matrix_transform.hpp>
#include <networktables/DoubleArrayTopic.h>
#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTableInstance.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>
#include <vector>

namespace FRCBananaSim::Tests
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;

        double DegToRad(double deg) { return deg * (kPi / 180.0); }

        void TestMipmapSafeTagTextures(TestContext& ctx, Renderer::Renderer& renderer)
        {
            auto& atlas = renderer.GetAprilTagAtlas();
            const int ids[4] = { 0, 16, 256, 586 };

            for (int id : ids)
            {
                std::vector<std::vector<uint8_t>> mips;
                std::vector<int> dims;
                int wb = 0, tw = 0;
                TEST_EXPECT_TRUE(ctx, atlas.BuildTagMipChain("tag36h11", id, mips, dims, wb, tw));
                TEST_EXPECT_EQ(ctx, wb, 8);
                TEST_EXPECT_EQ(ctx, tw, 10);
                TEST_EXPECT_EQ(ctx, dims.front(), 320);
                TEST_EXPECT_TRUE(ctx, dims.size() >= 9); // 320, 160, 80, 40, 20, 10, 5, 2, 1

                // Verify zero inter-cell bleed down to 10x10 (mip level 5)
                const int idx10 = 5;
                TEST_EXPECT_EQ(ctx, dims[idx10], 10);
                bool pureBlackOrWhite = true;
                for (size_t p = 0; p < 100u; ++p)
                {
                    const uint8_t v = mips[idx10][p * 4u];
                    if (v != 242u && v != 18u)
                    {
                        pureBlackOrWhite = false;
                        break;
                    }
                }
                TEST_EXPECT_TRUE(ctx, pureBlackOrWhite);

                const auto* entry = atlas.GetOrCreateTexture("tag36h11", id);
                TEST_EXPECT_TRUE(ctx, entry != nullptr && entry->textureId != 0u);
                TEST_EXPECT_EQ(ctx, entry->baseSizePx, 320);
            }
            std::string glErr;
            TEST_EXPECT_TRUE(ctx, renderer.CheckGlErrors(&glErr));
        }

        void TestRealOpenGLPixelAprilTagAndSweeps(TestContext& ctx, Renderer::Renderer& renderer)
        {
            using namespace Robot::Schema;
            using namespace Vision;

            Renderer::RenderProfile prof = Renderer::CreateVenuePreset(Renderer::VenuePresetId::ChampionshipArena);
            prof.fidelityTier = Renderer::RenderFidelityTier::Medium;
            prof.shadows.projectionMode = Renderer::ShadowProjectionMode::Off;
            prof.ibl.enabled = true;
            prof.ibl.intensity = 1.0f;
            renderer.ApplyRenderSettings(prof);

            RobotCameraConfig camCfg;
            camCfg.name = "ll_test_px";
            camCfg.cameraKind = "limelight_hw";
            camCfg.ntTableName = "limelight";
            ApplyCameraHardwarePreset(camCfg, "limelight_3g");
            camCfg.optics.sensorNoiseStdDev = 0.002;
            camCfg.optics.bloomIntensity = 0.1;
            VisionPipelineConfig p0;
            p0.index = 0;
            p0.type = "apriltag";
            p0.tagFamily = "tag36h11";
            p0.enableMegaTag2 = true;
            camCfg.pipelines = { p0 };

            // 1. Distance Sweep (1.0 m, 2.5 m, 5.0 m) + report curves against provisional aims
            const auto distRep = VisionValidationRunner::RunSweep(
                ValidationSweepKind::Distance, renderer, camCfg, &p0, 34.0);
            TEST_EXPECT_TRUE(ctx, !distRep.samples.empty());

            int detAt1m = 0, detAt25m = 0, detAt5m = 0;
            double err1m = 999.0, err25m = 999.0, err5m = 999.0;
            for (const auto& s : distRep.samples)
            {
                if (std::abs(s.paramValue - 1.0) < 0.05 && s.detected) { ++detAt1m; err1m = s.mt2ErrorCm; }
                if (std::abs(s.paramValue - 2.5) < 0.05 && s.detected) { ++detAt25m; err25m = s.mt2ErrorCm; }
                if (std::abs(s.paramValue - 5.0) < 0.05 && s.detected) { ++detAt5m; err5m = s.mt2ErrorCm; }
            }
            std::cout << "[Block11] Distance sweep MT2 error (aim <3-5 cm <3m): 1.0m=" << err1m
                      << "cm, 2.5m=" << err25m << "cm, 5.0m=" << err5m << "cm\n";
            TEST_EXPECT_TRUE(ctx, detAt1m > 0 && detAt25m > 0 && detAt5m > 0);
            TEST_EXPECT_TRUE(ctx, std::isfinite(err1m) && err1m < 35.0);
            TEST_EXPECT_TRUE(ctx, std::isfinite(err25m) && err25m < 45.0);
            TEST_EXPECT_TRUE(ctx, std::isfinite(err5m) && err5m < 120.0);

            // 2. Grazing Angle Sweep (0, 35, 60 deg)
            const auto angRep = VisionValidationRunner::RunSweep(
                ValidationSweepKind::GrazingAngle, renderer, camCfg, &p0, 34.0);
            bool detected0 = false, detected45 = false;
            double mt2At30 = 999.0;
            for (const auto& s : angRep.samples)
            {
                if (std::abs(s.paramValue - 0.0) < 0.5 && s.detected) detected0 = true;
                if (std::abs(s.paramValue - 30.0) < 0.5 && s.detected) mt2At30 = s.mt2ErrorCm;
                if (std::abs(s.paramValue - 45.0) < 0.5 && s.detected) detected45 = true;
            }
            std::cout << "[Block11] Grazing angle sweep MT2@30deg=" << mt2At30 << "cm\n";
            TEST_EXPECT_TRUE(ctx, detected0 && detected45);

            // 3. Spin Blur Sweep (0 deg/s detects vs >=450 deg/s degrades/drops)
            const auto blurRep = VisionValidationRunner::RunSweep(
                ValidationSweepKind::SpinBlur, renderer, camCfg, &p0, 34.0);
            bool staticOk = false;
            bool highSpinDegraded = false;
            for (const auto& s : blurRep.samples)
            {
                if (s.paramValue < 1.0 && s.detected) staticOk = true;
                if (s.paramValue >= 450.0 && !s.detected) highSpinDegraded = true;
            }
            std::cout << "[Block11] Spin blur sweep: staticOk=" << staticOk << ", highSpinDropout=" << highSpinDegraded << "\n";
            TEST_EXPECT_TRUE(ctx, staticOk);
            TEST_EXPECT_TRUE(ctx, highSpinDegraded);

        // 5. Fail-closed MT2 without robot_orientation_set & realistic ambiguity (1.2m) + stddevs (5.0m)
        {
            const Renderer::SimCameraConfig sc = Renderer::SimCameraConfigFromSidecar(camCfg);
            AprilTagPnPSolver solver;
            const std::vector<Field::AprilTag> tags = { { 7, { 8.0, 4.0, sc.mountOffsetNwuM.z }, 180.0 } };
            const double fieldL = 16.54, fieldW = 8.21;
            const double angRad = DegToRad(30.0);
            Renderer::RenderFrameSubmission tagSub;
            std::vector<Renderer::AprilTagQuadSubmission> tagQuads;
            const double yawRad = DegToRad(tags[0].yawDeg);
            const glm::dvec3 cEng = Field::FieldCoords::WpiNwuToEngine(tags[0].pos, fieldL, fieldW);
            Renderer::AprilTagQuadSubmission q;
            q.centerEngine = glm::vec3(cEng);
            q.normalEngine = glm::vec3(static_cast<float>(std::sin(yawRad)), 0.0f, static_cast<float>(std::cos(yawRad)));
            q.rightEngine = glm::vec3(static_cast<float>(std::cos(yawRad)), 0.0f, static_cast<float>(-std::sin(yawRad)));
            q.upEngine = glm::vec3(0.0f, 1.0f, 0.0f);
            q.tagSizeM = 0.1651f;
            q.tagId = 7;
            q.family = "tag36h11";
            tagQuads.push_back(q);
            tagSub.aprilTagQuads = &tagQuads;

            auto evalAtDist = [&](double distM, AprilTagSolveOutput& outSolve) -> bool
            {
                const double rx = tags[0].pos.x - distM * std::cos(angRad);
                const double ry = tags[0].pos.y - distM * std::sin(angRad);
                const glm::dvec3 rPosEng = Field::FieldCoords::WpiNwuToEngine(glm::dvec3(rx, ry, 0.0), fieldL, fieldW);
                const glm::quat rRotEng = glm::angleAxis(static_cast<float>(angRad), glm::vec3(0.0f, 1.0f, 0.0f));
                auto pose = Renderer::ComputeCameraWorldPoseAndMotion(sc, glm::vec3(rPosEng), rRotEng, glm::vec3(0.0f), glm::vec3(0.0f));
                if (!renderer.RenderSimCamera(sc, pose, tagSub) || !renderer.BeginAsyncCameraReadback(sc.name, 0.0)) return false;
                Renderer::CompletedCameraFrame frm;
                if (!renderer.ConsumeCompletedCameraReadback(sc.name, frm, true) || frm.gray8TopToBottom.empty()) return false;
                outSolve = solver.DetectAndSolve(
                    frm.gray8TopToBottom.data(), frm.width, frm.height, sc, p0,
                    { -1.0, 1.0, -1.0, 1.0 }, {}, tags, fieldL, fieldW, false, {}, 0.1651);
                return outSolve.valid && !outSolve.detections.empty();
            };

            AprilTagSolveOutput closeOut, farOut;
            TEST_EXPECT_TRUE(ctx, evalAtDist(1.2, closeOut));
            if (closeOut.valid && !closeOut.detections.empty())
            {
                const auto& cPx = closeOut.detections[0].cornersUndistortedPx;
                std::cout << "[Block11] Close 1.2m@30deg IPPE ambiguity=" << closeOut.detections[0].ambiguity
                          << " mt1Rmse=" << closeOut.mt1ReprojRmsePx
                          << " dist=" << closeOut.detections[0].distToCamM
                          << " c0=(" << cPx[0].x << "," << cPx[0].y << ")"
                          << " c1=(" << cPx[1].x << "," << cPx[1].y << ")"
                          << " c2=(" << cPx[2].x << "," << cPx[2].y << ")"
                          << " c3=(" << cPx[3].x << "," << cPx[3].y << ")\n";
                TEST_EXPECT_TRUE(ctx, closeOut.detections[0].ambiguity < 0.65);
            }

            TEST_EXPECT_TRUE(ctx, evalAtDist(5.0, farOut));
            if (farOut.valid && !farOut.detections.empty())
            {
                std::cout << "[Block11] Far 5.0m no-ori stddevs[0]=" << farOut.stddevs[0] << " stddevs[6]=" << farOut.stddevs[6] << "\n";
                TEST_EXPECT_FALSE(ctx, farOut.hasMt2);
                TEST_EXPECT_TRUE(ctx, farOut.stddevs[6] > 100000.0);
                TEST_EXPECT_TRUE(ctx, farOut.stddevs[11] > 100000.0);
                TEST_EXPECT_TRUE(ctx, farOut.stddevs[0] >= 0.08);
            }
            renderer.RemoveSimCamera(sc.name);
        }

            // 4. Arena Glare & Exposure Sweep
            const auto glareRep = VisionValidationRunner::RunSweep(
                ValidationSweepKind::GlareExposure, renderer, camCfg, &p0, 34.0);
            bool nominalExpOk = false;
            for (const auto& s : glareRep.samples)
            {
                if (std::abs(s.paramValue - 4.0) < 0.5 && s.detected) nominalExpOk = true;
            }
            TEST_EXPECT_TRUE(ctx, nominalExpOk);
        }

        void TestPixelColorAndFallbackDetector(TestContext& ctx, Renderer::Renderer& renderer)
        {
            using namespace Robot::Schema;
            using namespace Vision;

            Renderer::RenderProfile prof = Renderer::CreateVenuePreset(Renderer::VenuePresetId::ChampionshipArena);
            prof.fidelityTier = Renderer::RenderFidelityTier::Medium;
            prof.shadows.projectionMode = Renderer::ShadowProjectionMode::Off;
            prof.ibl.enabled = false;
            prof.ibl.backdropStyle = Renderer::SkyboxBackdropStyle::DarkStudio;
            prof.ibl.backdropExposure = 0.05f;
            renderer.ApplyRenderSettings(prof);

            RobotCameraConfig camCfg;
            camCfg.name = "color_test_cam";
            camCfg.cameraKind = "limelight_hw";
            camCfg.ntTableName = "limelight";
            ApplyCameraHardwarePreset(camCfg, "limelight_2_plus");
            camCfg.optics.sensorNoiseStdDev = 0.0;
            camCfg.optics.bloomIntensity = 0.0;

            VisionPipelineConfig colorPipe;
            colorPipe.index = 0;
            colorPipe.type = "color";
            colorPipe.hsvMin = { 18.0, 90.0, 80.0 };
            colorPipe.hsvMax = { 40.0, 255.0, 255.0 };
            colorPipe.erosionSteps = 1;
            colorPipe.dilationSteps = 1;
            colorPipe.minAreaPct = 0.05;
            colorPipe.maxAreaPct = 80.0;
            camCfg.pipelines = { colorPipe };

            // Yellow fuel sphere in front of camera (+Z in Engine) and slightly right (-X in Engine)
            Renderer::PrimitiveInstance ballInst;
            ballInst.model = glm::translate(glm::mat4(1.0f), glm::vec3(-0.35f, 0.0f, 2.0f))
                * glm::scale(glm::mat4(1.0f), glm::vec3(0.24f));
            ballInst.normalMatrix = glm::mat3(1.0f);
            ballInst.color = glm::vec4(0.95f, 0.80f, 0.06f, 1.0f);

            Renderer::RenderFrameSubmission sub;
            sub.opaquePrimitives.push_back({ Renderer::Components::PrimitiveShape::Sphere, &ballInst, 1 });

            auto simCam = Renderer::SimCameraConfigFromSidecar(camCfg);
            simCam.mountOffsetNwuM = { 0.0, 0.0, 0.0 };
            simCam.pitchDeg = 0.0;
            simCam.yawDeg = 0.0;
            simCam.rollDeg = 0.0;
            simCam.useMountRotationQuat = false;
            const auto pose = Renderer::ComputeCameraWorldPoseAndMotion(
                simCam, glm::vec3(0.0f), glm::quat(1.0f, 0.0f, 0.0f, 0.0f), glm::vec3(0.0f), glm::vec3(0.0f));

            TEST_EXPECT_TRUE(ctx, renderer.RenderSimCamera(simCam, pose, sub));
            TEST_EXPECT_TRUE(ctx, renderer.BeginAsyncCameraReadback(simCam.name, 0.02));
            Renderer::CompletedCameraFrame frame;
            TEST_EXPECT_TRUE(ctx, renderer.ConsumeCompletedCameraReadback(simCam.name, frame, true));
            TEST_EXPECT_TRUE(ctx, !frame.rgba8TopToBottom.empty());

            const std::array<double, 4> fullCrop{ -1.0, 1.0, -1.0, 1.0 };
            const auto colorOut = ColorContourSolver::Solve(
                frame.rgba8TopToBottom.data(), frame.width, frame.height,
                simCam.intrinsics, colorPipe, fullCrop, true);
            TEST_EXPECT_TRUE(ctx, colorOut.valid);
            TEST_EXPECT_TRUE(ctx, !colorOut.blobs.empty());
            TEST_EXPECT_TRUE(ctx, colorOut.blobs[0].txDeg > 5.0); // target is to the right (+tx)
            TEST_EXPECT_EQ(ctx, colorOut.debugMaskRgba.size(), static_cast<size_t>(frame.width * frame.height * 4));

            // Fallback OnnxObjectDetector (no .onnx path) -> pure-pixel HSV + circularity
            VisionPipelineConfig detPipe = colorPipe;
            detPipe.type = "detector";
            detPipe.targetClasses = { "fuel" };
            detPipe.confidenceThreshold = 0.2;
            OnnxObjectDetector det;
            const auto detOut = det.Detect(
                frame.rgba8TopToBottom.data(), frame.width, frame.height,
                simCam.intrinsics, detPipe, fullCrop, false);
            TEST_EXPECT_TRUE(ctx, detOut.valid);
            TEST_EXPECT_FALSE(ctx, detOut.usedOnnx);
            TEST_EXPECT_EQ(ctx, detOut.detections[0].className, std::string("fuel"));
        // Invalid/missing ONNX model latches failure and still falls back cleanly to pixel HSV
        {
            VisionPipelineConfig badOnnx = colorPipe;
            badOnnx.type = "detector";
            badOnnx.modelPath = "nonexistent_corrupt_model_block11.onnx";
            badOnnx.targetClasses = { "fuel" };
            badOnnx.confidenceThreshold = 0.2;
            const auto badOut = det.Detect(
                frame.rgba8TopToBottom.data(), frame.width, frame.height,
                simCam.intrinsics, badOnnx, fullCrop, false);
            TEST_EXPECT_FALSE(ctx, badOut.usedOnnx);
            TEST_EXPECT_TRUE(ctx, badOut.valid);
        }
            renderer.RemoveSimCamera(simCam.name);
        }

        void TestPipelineFpsCapAndCalibrationOverlay(TestContext& ctx)
        {
            using namespace Robot::Schema;
            using namespace Calibration;
            using namespace Vision;

            RobotManifest man;
            man.robotName = "fps_test_bot";
            RobotSidecar sc;
            RobotCameraConfig ll3;
            ll3.name = "ll3";
            ll3.cameraKind = "limelight_hw";
            ll3.ntTableName = "limelight";
            ApplyCameraHardwarePreset(ll3, "limelight_3"); // sensor 90 Hz, apriltag dec=1 -> ~23 Hz cap
            VisionPipelineConfig p0;
            p0.index = 0; p0.type = "apriltag"; p0.decimate = 1.0;
            ll3.pipelines = { p0 };
            sc.cameras = { ll3 };

            MaterialLibrary mats;
            const auto hashes = CalibrationOverlay::ComputeSourceHashes(man, sc, mats);
            TEST_EXPECT_TRUE(ctx, hashes.subsystemHashes.count("cameras.ll3") > 0);

            LimelightProfileStore emptyStore;
            VisionSystem vs;
            vs.ConfigureFromSidecar(sc.cameras, emptyStore, "fps_test_bot", nullptr, &hashes);
            vs.UpdateCpuBudget(0.01);
            const double defaultCap = vs.GetCameras()[0].pipelineFpsCap;
            TEST_EXPECT_NEAR(ctx, defaultCap, 23.0, 2.0);
            TEST_EXPECT_TRUE(ctx, vs.GetCameras()[0].effectiveFps < 26.0);

            // Simulate 1.0 s at 100 Hz input frames through LatencyRingBuffer: published frames must not exceed ~23 Hz
            LatencyRingBuffer ring;
            ring.Reset(42);
            LatencyModelConfig lcfg;
            lcfg.effectiveFpsCap = defaultCap;
            lcfg.extraCaptureDelayMs = 2.0;
            lcfg.extraPipelineDelayMs = 14.0;
            lcfg.latencyJitterMs = 0.0;
            lcfg.frameDropPct = 0.0;

            int publishedDefault = 0;
            for (int step = 0; step < 100; ++step)
            {
                const double t = step * 0.01;
                LimelightVisionResult r;
                r.valid = true;
                r.tv = 1.0;
                ring.PushFrame(r, t, 0.5, 4.0, 0.0, lcfg);
                LimelightVisionResult popped;
                if (ring.PopReadyResult(t, defaultCap, popped))
                {
                    ++publishedDefault;
                }
            }
            TEST_EXPECT_TRUE(ctx, publishedDefault <= 25 && publishedDefault >= 18);

            // Now calibrate cameras.ll3.pipelineFpsCap = 45.0 Hz in CalibrationOverlay and verify publish rate rises
            CalibrationOverlay overlay;
            SubsystemCalibration subCal;
            subCal.enabled = true;
            subCal.fitMode = "measured";
            subCal.parameters["cameras.ll3.pipelineFpsCap"] = { 45.0, "Hz", 45.0, 0.5 };
            overlay.SetSubsystemCalibration("cameras.ll3", std::move(subCal), hashes);

            vs.ApplyCalibrationOverlay(overlay, hashes, false);
            vs.UpdateCpuBudget(0.01);
            TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].pipelineFpsCap, 45.0, 1e-4);

            ring.Reset(42);
            int publishedCalibrated = 0;
            for (int step = 0; step < 100; ++step)
            {
                const double t = step * 0.01;
                LimelightVisionResult r;
                r.valid = true;
                r.tv = 1.0;
                ring.PushFrame(r, t, 0.5, 4.0, 0.0, lcfg);
                LimelightVisionResult popped;
                if (ring.PopReadyResult(t, vs.GetCameras()[0].effectiveFps, popped))
                {
                    ++publishedCalibrated;
                }
            }
            TEST_EXPECT_TRUE(ctx, publishedCalibrated > publishedDefault + 10);
            TEST_EXPECT_TRUE(ctx, publishedCalibrated <= 47);

            // Changing decimate invalidates the camera hash -> falls back to preset estimate
            sc.cameras[0].pipelines[0].decimate = 2.0;
            const auto newHashes = CalibrationOverlay::ComputeSourceHashes(man, sc, mats);
            vs.ConfigureFromSidecar(sc.cameras, emptyStore, "fps_test_bot", &overlay, &newHashes);
            TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].hasCalibratedFpsCap);
            TEST_EXPECT_TRUE(ctx, vs.GetCameras()[0].pipelineFpsCap > 35.0);
        }

        void TestLatencyRingNt4PoseEstimatorFusion(TestContext& ctx)
        {
            using namespace Robot::Schema;
            using namespace Vision;

            const uint16_t port = 15819;
            nt::NetworkTableInstance robotServer = nt::NetworkTableInstance::Create();
            robotServer.StartServer("", "", 0, port);

            {
                auto bpOrbSub = robotServer.GetDoubleArrayTopic("/limelight/botpose_orb_wpiblue").Subscribe({});
                auto clSub = robotServer.GetDoubleTopic("/limelight/cl").Subscribe(0.0);
                auto tlSub = robotServer.GetDoubleTopic("/limelight/tl").Subscribe(0.0);

                LimelightProfileStore store;
                VisionSystem vs;
                RobotCameraConfig cam;
                cam.name = "limelight"; cam.cameraKind = "limelight_hw"; cam.ntTableName = "limelight";
                ApplyCameraHardwarePreset(cam, "limelight_4");
                vs.ConfigureFromSidecar({ cam }, store, "fusion_test");
                vs.SetCameraActive(0, true);

                LimelightNT4Bridge bridge;
                TEST_EXPECT_TRUE(ctx, bridge.StartClient("127.0.0.1", port));

                bool connected = false;
                const auto connDeadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
                while (std::chrono::steady_clock::now() < connDeadline)
                {
                    if (bridge.GetStatus().connected) { connected = true; break; }
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }

                // Simulated robot moving along +X at 1.0 m/s with drifting odometry (+0.25 m bias)
                // receiving latency-compensated NT4 vision updates
                double estX = 2.25, estY = 4.0;
                const double trueY = 4.0;
                LatencyRingBuffer ring;
                ring.Reset(99);
                LatencyModelConfig lcfg;
                lcfg.effectiveFpsCap = 45.0;
                lcfg.extraCaptureDelayMs = 2.0;
                lcfg.extraPipelineDelayMs = 18.0;
                lcfg.latencyJitterMs = 1.0;

                // History of odometry for simple latency-compensated replay
                std::vector<std::pair<double, double>> odomHistX;
                for (int step = 0; step < 80; ++step)
                {
                    const double t = step * 0.02;
                    const double trueX = 2.0 + 1.0 * t;
                    estX += 1.0 * 0.02; // odometry increment
                    odomHistX.emplace_back(t, estX);

                    // Enqueue delayed measurement captured at t
                    LimelightVisionResult r;
                    r.valid = true;
                    r.tv = 1.0;
                    r.hb = static_cast<uint64_t>(step + 1);
                    r.botpose_wpiblue = { trueX, trueY, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.5, 2.0, 1.5 };
                    r.botpose_orb_wpiblue = r.botpose_wpiblue;
                    r.botpose = r.botpose_wpiblue;
                    r.botpose_wpired = r.botpose_wpiblue;
                    r.botpose_orb = r.botpose_wpiblue;
                    r.botpose_orb_wpired = r.botpose_wpiblue;
                    r.stddevs = { 0.03, 0.03, 0.05, 5.0, 5.0, 2.0, 0.02, 0.02, 0.04, 9999999.0, 9999999.0, 9999999.0 };
                    ring.PushFrame(r, t, 0.5, 3.0, 0.0, lcfg);

                    LimelightVisionResult ready;
                    if (ring.PopReadyResult(t, 45.0, ready))
                    {
                        vs.GetCameras()[0].result = ready;
                        bridge.Publish(vs, t);
                        bridge.Flush();
                    }

                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    if (bridge.GetStatus().connected) connected = true;

                    const auto bp = bpOrbSub.Get();
                    if (bp.size() >= 7 && bp[7] > 0.5)
                    {
                        const double latS = bp[6] * 0.001;
                        const double measTime = t - latS;
                        // Look up estimated X at measTime and apply Kalman-like vision correction
                        double histX = estX;
                        for (const auto& h : odomHistX)
                        {
                            if (h.first <= measTime) histX = h.second;
                        }
                        const double innov = bp[0] - histX;
                        estX += 0.35 * innov;
                    }
                }

                const double finalTrueX = 2.0 + 1.0 * (79 * 0.02);
                const double finalErrCm = std::abs(estX - finalTrueX) * 100.0;
                std::cout << "[Block11] NT4 PoseEstimator fusion finalErr=" << finalErrCm << " cm (aim < 4 cm)\n";
                TEST_EXPECT_TRUE(ctx, connected);
                TEST_EXPECT_TRUE(ctx, finalErrCm < 8.0);
                TEST_EXPECT_TRUE(ctx, clSub.Get() >= 0.0 && tlSub.Get() > 10.0);

                bridge.Stop();
            }

            robotServer.StopServer();
            nt::NetworkTableInstance::Destroy(robotServer);
        }

        void TestHeadlessFailClosedPolicy(TestContext& ctx)
        {
            using namespace Robot::Schema;
            using namespace Vision;

            LimelightProfileStore store;
            VisionSystem vs;
            RobotCameraConfig cam;
            cam.name = "limelight"; cam.cameraKind = "limelight_hw"; cam.ntTableName = "limelight";
            ApplyCameraHardwarePreset(cam, "limelight_3g");
            vs.ConfigureFromSidecar({ cam }, store, "headless_test");
            vs.UpdateCpuBudget(0.02);

            std::vector<Field::AprilTag> tags = { { 7, { 8.0, 4.0, 0.35 }, 180.0 } };
            const glm::dvec3 robotNwu(5.0, 4.0, 0.0);
            const glm::dvec3 robotEngD = Field::FieldCoords::WpiNwuToEngine(robotNwu, 16.54, 8.21);
            const glm::vec3 robotEng(static_cast<float>(robotEngD.x), static_cast<float>(robotEngD.y), static_cast<float>(robotEngD.z));
            vs.UpdateCameraPoseAndMotion(0, robotEng, glm::quat(1.0f, 0, 0, 0), glm::vec3(0), glm::vec3(0), robotNwu, 0, 0, 0, 16.54, 8.21);

            // Default: fail closed in non-GL headless mode
            TEST_EXPECT_FALSE(ctx, vs.IsAnalyticalHeadlessAllowed());
            vs.EvaluateCamera(0, tags, 16.54, 8.21, nullptr);
            TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].result.valid);
            TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].result.tv, 0.0, 1e-6);

            // Explicit opt-in alone does not power the camera: still inactive by default
            vs.SetAllowAnalyticalHeadless(true);
            vs.EvaluateCamera(0, tags, 16.54, 8.21, nullptr);
            TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].result.valid);
            TEST_EXPECT_FALSE(ctx, vs.IsCameraActive(0));

            // Turning the Limelight on enables the analytical solver
            vs.SetCameraActive(0, true);
            vs.EvaluateCamera(0, tags, 16.54, 8.21, nullptr);
            TEST_EXPECT_TRUE(ctx, vs.GetCameras()[0].result.valid);
            TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].result.botpose_orb_wpiblue[7], 0.0, 1e-6);

            // Robot reload at arbitrary simTime (orientation stamped on camera clock) stays fresh within 1.0 s and expires after >1.0 s
            vs.GetCameras()[0].hasRobotOrientation = true;
            vs.GetCameras()[0].robotOrientationSetSimTimeS = vs.GetCameras()[0].currentSimTimeS;
            vs.UpdateCpuBudget(0.2);
            vs.EvaluateCamera(0, tags, 16.54, 8.21, nullptr);
            TEST_EXPECT_TRUE(ctx, vs.GetCameras()[0].hasRobotOrientation);
            TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].result.botpose_orb_wpiblue[7], 1.0, 1e-6);

            vs.UpdateCpuBudget(1.1);
            TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].hasRobotOrientation);
            vs.EvaluateCamera(0, tags, 16.54, 8.21, nullptr);
            TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].result.botpose_orb_wpiblue[7], 0.0, 1e-6);
        }

        // Seeded analytical Limelight noise: off = exact clean pose, same seed
        // = identical stream, different seed differs, scale 0 = clean.
        void TestAnalyticalSensorNoiseSeeded(TestContext& ctx)
        {
            using namespace Robot::Schema;
            using namespace Vision;

            auto runFrames = [](bool noiseOn, uint64_t seed, double scale)
            {
                LimelightProfileStore store;
                VisionSystem vs;
                RobotCameraConfig cam;
                cam.name = "limelight"; cam.cameraKind = "limelight_hw"; cam.ntTableName = "limelight";
                cam.mountOffsetM = { 0.0, 0.0, 0.35 };
                cam.optics.sensorNoiseStdDev = 0.015;
                ApplyCameraHardwarePreset(cam, "limelight_3g");
                cam.intrinsics.k1 = cam.intrinsics.k2 = cam.intrinsics.k3 = 0.0;
                VisionPipelineConfig p0;
                p0.index = 0; p0.type = "apriltag";
                cam.pipelines = { p0 };
                vs.ConfigureFromSidecar({ cam }, store, "analytical_noise_test");
                vs.SetAllowAnalyticalHeadless(true);
                vs.SetCameraActive(0, true);
                vs.SetSensorNoise(noiseOn, seed, scale, 0);
                vs.UpdateCpuBudget(0.02);

                const std::vector<Field::AprilTag> tags = { { 7, { 8.0, 4.0, 0.35 }, 180.0 } };
                const glm::dvec3 robotNwu(5.0, 4.0, 0.0);
                const glm::dvec3 robotEngD = Field::FieldCoords::WpiNwuToEngine(robotNwu, 16.54, 8.21);
                const glm::vec3 robotEng(static_cast<float>(robotEngD.x),
                                         static_cast<float>(robotEngD.y),
                                         static_cast<float>(robotEngD.z));
                vs.UpdateCameraPoseAndMotion(0, robotEng, glm::quat(1.0f, 0, 0, 0),
                                             glm::vec3(0), glm::vec3(0), robotNwu,
                                             0, 0, 0, 16.54, 8.21);
                std::vector<std::array<double, 4>> frames; // x, y, yaw, stddevX
                for (int i = 0; i < 8; ++i)
                {
                    vs.EvaluateCamera(0, tags, 16.54, 8.21, nullptr);
                    const auto& r = vs.GetCameras()[0].result;
                    frames.push_back({ r.botpose_wpiblue[0], r.botpose_wpiblue[1],
                                       r.botpose_wpiblue[5], r.stddevs[0] });
                }
                return frames;
            };

            // Noise off: ground-truth pose (to float pose-input precision)
            // and zero stddev every frame.
            for (const auto& f : runFrames(false, 42, 1.0))
            {
                TEST_EXPECT_NEAR(ctx, f[0], 5.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, f[1], 4.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, f[2], 0.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, f[3], 0.0, 1e-12);
            }
            // Scale 0 with noise on is also exactly clean.
            for (const auto& f : runFrames(true, 42, 0.0))
            {
                TEST_EXPECT_NEAR(ctx, f[0], 5.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, f[1], 4.0, 1e-6);
            }

            const auto a = runFrames(true, 42, 1.0);
            const auto b = runFrames(true, 42, 1.0);
            const auto c = runFrames(true, 43, 1.0);
            bool perturbed = false, seedDiffers = false, variesByFrame = false;
            for (size_t i = 0; i < a.size(); ++i)
            {
                // Same seed, fresh VisionSystem: bit-identical stream.
                TEST_EXPECT_TRUE(ctx, a[i] == b[i]);
                TEST_EXPECT_TRUE(ctx, a[i][3] > 0.0);
                if (std::abs(a[i][0] - 5.0) > 1e-9 || std::abs(a[i][1] - 4.0) > 1e-9)
                    perturbed = true;
                if (a[i] != c[i]) seedDiffers = true;
                if (i > 0 && a[i] != a[0]) variesByFrame = true;
            }
            TEST_EXPECT_TRUE(ctx, perturbed);
            TEST_EXPECT_TRUE(ctx, seedDiffers);
            TEST_EXPECT_TRUE(ctx, variesByFrame);
        }
    } // namespace

    void RunBlock11PixelVisionTests(TestContext& ctx)
    {
        TestPipelineFpsCapAndCalibrationOverlay(ctx);
        TestLatencyRingNt4PoseEstimatorFusion(ctx);
        TestHeadlessFailClosedPolicy(ctx);
        TestAnalyticalSensorNoiseSeeded(ctx);

        Renderer::Renderer renderer(640, 480, "Block11PixelVisionTest", true);
        TEST_EXPECT_TRUE(ctx, renderer.IsValid());
        if (renderer.IsValid())
        {
            TestMipmapSafeTagTextures(ctx, renderer);
            TestRealOpenGLPixelAprilTagAndSweeps(ctx, renderer);
            TestPixelColorAndFallbackDetector(ctx, renderer);
        }
    }
}
