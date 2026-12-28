/**
 * @file LimelightFetchTest.cpp
 * @brief Fixture-JSON parser tests (multiple LimelightOS spellings/nestings), calibrated.json
 *        overlay roundtrip for cameras.<name>.* fetch params, and VisionSystem applying
 *        overlay intrinsics/latency/exposure/gain over sidecar defaults.
 */

#include "Robot/LimelightFetchTest.h"

#include "Calibration/CalibrationOverlay.h"
#include "Calibration/CalibrationParameterRegistry.h"
#include "Calibration/LimelightFetch.h"
#include "Renderer/CameraOptics.h"
#include "Vision/VisionSystem.h"

#include <chrono>
#include <cmath>
#include <iostream>

namespace FRCBananaSim::Tests
{
    void RunLimelightFetchTest(TestContext& ctx)
    {
        std::cout << "[RUN ] LimelightFetchTest\n";
        using namespace Calibration;

        // --- Lens calibration parser: Limelight cal-file shape + wrapped variant ---
        {
            Renderer::CameraIntrinsics intr{};
            std::string err;
            const char* cal = R"({
                "cameraMatrix": [812.5, 0, 641.2, 0, 815.0, 398.7, 0, 0, 1],
                "distCoeffs": [-0.12, 0.04, 0.001, -0.002, 0.01],
                "resolution": [1280, 800]
            })";
            TEST_EXPECT_TRUE(ctx, Renderer::ParseCameraCalibrationJson(cal, intr, &err));
            TEST_EXPECT_NEAR(ctx, intr.fx, 812.5, 1e-9);
            TEST_EXPECT_NEAR(ctx, intr.fy, 815.0, 1e-9);
            TEST_EXPECT_NEAR(ctx, intr.cx, 641.2, 1e-9);
            TEST_EXPECT_NEAR(ctx, intr.k1, -0.12, 1e-9);
            TEST_EXPECT_NEAR(ctx, intr.p1, 0.001, 1e-9);
            TEST_EXPECT_NEAR(ctx, intr.k3, 0.01, 1e-9);
            TEST_EXPECT_EQ(ctx, intr.width, 1280);

            Renderer::CameraIntrinsics wrapped{};
            const char* calWrapped = R"({"calibration": {
                "camera_matrix": [[700,0,320],[0,705,240],[0,0,1]],
                "distortion_coefficients": [-0.2, 0.05, 0, 0, 0],
                "image_width": 640, "image_height": 480 }})";
            TEST_EXPECT_TRUE(ctx, Renderer::ParseCameraCalibrationJson(calWrapped, wrapped, &err));
            TEST_EXPECT_NEAR(ctx, wrapped.fx, 700.0, 1e-9);
            TEST_EXPECT_EQ(ctx, wrapped.height, 480);

            // Real Limelight .cal download shape (default.cal, LL4 2025.0).
            Renderer::CameraIntrinsics calFile{};
            const char* calDownload = R"({"DISPLAY_NAME":"","DISTORTION_COEFFICIENTS":[0.1330862707993348,-0.2113665466580202,-0.0002420671538952231,0.00046640587067764915,0.0562197447969295],"INTRINSICS_MATRIX":[733.9692008354544,0.0,633.4094257306177,0.0,733.4868038334221,416.25717401515607,0.0,0.0,1.0],"REPROJECTION_ERROR":0.0,"RES_X":1280.0,"RES_Y":800.0})";
            TEST_EXPECT_TRUE(ctx, Renderer::ParseCameraCalibrationJson(calDownload, calFile, &err));
            TEST_EXPECT_NEAR(ctx, calFile.fx, 733.9692008354544, 1e-9);
            TEST_EXPECT_NEAR(ctx, calFile.cy, 416.25717401515607, 1e-9);
            TEST_EXPECT_NEAR(ctx, calFile.k1, 0.1330862707993348, 1e-12);
            TEST_EXPECT_NEAR(ctx, calFile.p1, -0.0002420671538952231, 1e-12);
            TEST_EXPECT_NEAR(ctx, calFile.k3, 0.0562197447969295, 1e-12);
            TEST_EXPECT_EQ(ctx, calFile.width, 1280);
            TEST_EXPECT_EQ(ctx, calFile.height, 800);

            Renderer::CameraIntrinsics bad{};
            TEST_EXPECT_FALSE(ctx, Renderer::ParseCameraCalibrationJson("{\"nope\": 1}", bad, &err));
            TEST_EXPECT_FALSE(ctx, Renderer::ParseCameraCalibrationJson("not json", bad, &err));
        }

        // --- /results + /status parsers, several spellings ---
        {
            LimelightResultsSample s;
            TEST_EXPECT_TRUE(ctx, ParseLimelightResultsJson(
                R"({"cl": 7.5, "tl": 13.25, "hb": 1234, "pID": 2, "fps": 44.5})", s));
            TEST_EXPECT_TRUE(ctx, s.hasCl && s.hasTl && s.hasFps && s.hasHeartbeat);
            TEST_EXPECT_NEAR(ctx, s.clMs, 7.5, 1e-9);
            TEST_EXPECT_NEAR(ctx, s.tlMs, 13.25, 1e-9);
            TEST_EXPECT_EQ(ctx, s.pipelineIndex, 2);

            LimelightResultsSample nested;
            TEST_EXPECT_TRUE(ctx, ParseLimelightResultsJson(
                R"({"Results": {"captureLatency": 6.0, "pipelineLatency": 20.0, "heartbeat": 9}})", nested));
            TEST_EXPECT_NEAR(ctx, nested.clMs, 6.0, 1e-9);
            TEST_EXPECT_NEAR(ctx, nested.tlMs, 20.0, 1e-9);

            LimelightResultsSample status;
            TEST_EXPECT_TRUE(ctx, ParseLimelightStatusJson(
                R"({"fps": 23.4, "pipelineIndex": 1, "temperature": 55})", status));
            TEST_EXPECT_NEAR(ctx, status.fps, 23.4, 1e-9);
            TEST_EXPECT_EQ(ctx, status.pipelineIndex, 1);

            LimelightResultsSample hw;
            TEST_EXPECT_TRUE(ctx, ParseLimelightResultsJson(R"({"cl": 5, "tl": 9, "hw": [50, 30, 40, 31.5]})", hw));
            TEST_EXPECT_TRUE(ctx, hw.hasFps);
            TEST_EXPECT_NEAR(ctx, hw.fps, 31.5, 1e-9);

            LimelightResultsSample junk;
            TEST_EXPECT_FALSE(ctx, ParseLimelightResultsJson("[]", junk));
        }

        // --- Pipeline exposure/gain parsers ---
        {
            LimelightFetchedCalibration f;
            // Bare exposure = Limelight ticks of 0.01 ms; nested input object.
            TEST_EXPECT_TRUE(ctx, ParseLimelightPipelineJson(
                R"({"name": "AprilTag", "input": {"exposure": 450, "gain": 2.0}})", f));
            TEST_EXPECT_TRUE(ctx, f.hasExposure && f.hasGain);
            TEST_EXPECT_NEAR(ctx, f.exposureTimeMs, 4.5, 1e-9);
            TEST_EXPECT_NEAR(ctx, f.gain, 2.0, 1e-9);
            TEST_EXPECT_TRUE(ctx, f.pipelineName == "AprilTag");

            LimelightFetchedCalibration f2;
            TEST_EXPECT_TRUE(ctx, ParseLimelightPipelineJson(
                R"({"exposureTimeMs": 2.25, "sensorGainDb": 6.0206})", f2));
            TEST_EXPECT_NEAR(ctx, f2.exposureTimeMs, 2.25, 1e-9);
            TEST_EXPECT_NEAR(ctx, f2.gain, 2.0, 1e-3);

            LimelightFetchedCalibration f3;
            TEST_EXPECT_FALSE(ctx, ParseLimelightPipelineJson(R"({"unrelated": true})", f3));
        }

        // --- Unreachable host: fails fast, produces NO values ---
        {
            LimelightFetchOptions opts;
            opts.port = 1; // nothing listens here
            opts.sampleSeconds = 10.0;
            opts.requestTimeoutMs = 300;
            LimelightFetchedCalibration f;
            std::string err;
            const auto t0 = std::chrono::steady_clock::now();
            TEST_EXPECT_FALSE(ctx, FetchLimelightCalibration("127.0.0.1", opts, f, &err));
            const double elapsed = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - t0).count();
            TEST_EXPECT_TRUE(ctx, elapsed < 5.0); // not the full 10 s sample window
            TEST_EXPECT_TRUE(ctx, !f.hasIntrinsics && !f.hasFps && !f.hasLatency &&
                                      !f.hasExposure && !f.hasGain);
            TEST_EXPECT_TRUE(ctx, err.find("Could not reach") != std::string::npos);
        }

        // --- Registry specs exist for every fetched param ---
        for (const char* key : {
                 "cameras.limelight.pipelineFpsCap",
                 "cameras.limelight.intrinsics.fx",
                 "cameras.limelight.intrinsics.k1",
                 "cameras.limelight.captureLatencyMs",
                 "cameras.limelight.pipelineLatencyMs",
                 "cameras.limelight.exposureTimeMs",
                 "cameras.limelight.gain" })
        {
            TEST_EXPECT_TRUE(ctx, CalibrationParameterRegistry::FindSpec(key) != nullptr);
        }

        // --- Overlay roundtrip + VisionSystem applies overlay over sidecar ---
        {
            Robot::Schema::RobotCameraConfig cam;
            cam.name = "limelight";
            cam.cameraKind = "limelight_hw";
            cam.ntTableName = "limelight";
            cam.hardwarePreset = "limelight_4";
            Robot::Schema::ApplyCameraHardwarePreset(cam, "limelight_4");
            Robot::Schema::VisionPipelineConfig pipe;
            pipe.index = 0;
            pipe.type = "apriltag";
            cam.pipelines.push_back(pipe);
            const double sidecarFx = cam.intrinsics.fx;

            Robot::Schema::RobotManifest manifest;
            Robot::Schema::RobotSidecar sidecar;
            sidecar.cameras.push_back(cam);
            Robot::Schema::MaterialLibrary materials;
            const auto hashes = CalibrationOverlay::ComputeSourceHashes(manifest, sidecar, materials);

            CalibrationOverlay overlay;
            SubsystemCalibration sub;
            sub.enabled = true;
            sub.fitMode = "limelight_fetch";
            auto put = [&](const char* field, double value) {
                CalibratedParamEntry e;
                e.siValue = value;
                e.value = value;
                sub.parameters[std::string("cameras.limelight") + field] = e;
            };
            put(".pipelineFpsCap", 41.0);
            put(".intrinsics.widthPx", 1280.0);
            put(".intrinsics.heightPx", 800.0);
            put(".intrinsics.fx", 812.5);
            put(".intrinsics.fy", 815.0);
            put(".intrinsics.cx", 641.2);
            put(".intrinsics.cy", 398.7);
            put(".intrinsics.k1", -0.12);
            put(".captureLatencyMs", 7.5);
            put(".pipelineLatencyMs", 13.25);
            put(".exposureTimeMs", 4.5);
            put(".gain", 2.0);
            overlay.MergeSubsystemCalibration("cameras.limelight", sub, hashes);

            // JSON roundtrip preserves fetched params.
            CalibrationOverlay reloaded;
            std::string err;
            TEST_EXPECT_TRUE(ctx, reloaded.LoadFromString(overlay.ToJsonString(), &err));
            double v = 0.0;
            TEST_EXPECT_TRUE(ctx, reloaded.TryGetValidSI(
                "cameras.limelight", "cameras.limelight.intrinsics.fx", hashes, v, false));
            TEST_EXPECT_NEAR(ctx, v, 812.5, 1e-9);

            Vision::VisionSystem vision;
            Vision::LimelightProfileStore profiles;
            vision.ConfigureFromSidecar(sidecar.cameras, profiles, "test", &reloaded, &hashes);
            TEST_EXPECT_EQ(ctx, static_cast<int>(vision.GetCameraCount()), 1);
            const auto& st = vision.GetCameras()[0];
            TEST_EXPECT_TRUE(ctx, st.hasCalibratedIntrinsics);
            TEST_EXPECT_NEAR(ctx, st.renderConfig.intrinsics.fx, 812.5, 1e-9);
            TEST_EXPECT_NEAR(ctx, st.renderConfig.intrinsics.k1, -0.12, 1e-9);
            TEST_EXPECT_TRUE(ctx, std::abs(st.renderConfig.intrinsics.fx - sidecarFx) > 1.0);
            TEST_EXPECT_TRUE(ctx, st.hasCalibratedCaptureLatency && st.hasCalibratedPipelineLatency);
            TEST_EXPECT_NEAR(ctx, st.calibratedCaptureLatencyMs, 7.5, 1e-9);
            TEST_EXPECT_NEAR(ctx, st.calibratedPipelineLatencyMs, 13.25, 1e-9);
            TEST_EXPECT_NEAR(ctx, st.renderConfig.optics.exposureTimeMs, 4.5f, 1e-6);
            TEST_EXPECT_NEAR(ctx, st.renderConfig.optics.gainDb, 20.0 * std::log10(2.0), 1e-4);
            TEST_EXPECT_NEAR(ctx, st.pipelineFpsCap, 41.0, 1e-9);
            // Sidecar object itself was not mutated by the overlay application.
            TEST_EXPECT_NEAR(ctx, sidecar.cameras[0].intrinsics.fx, sidecarFx, 1e-12);
        }

        std::cout << "[DONE] LimelightFetchTest\n";
    }
}
