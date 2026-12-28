/**
 * @file LimelightBackendAndNT4Tests.cpp
 * @brief Tests for VisionSystem pipelines, SystemCore CPU budget, LimelightNT4Bridge, and LimelightHttpServer.
 */

#include "Vision/LimelightBackendAndNT4Tests.h"

#include "Field/FieldSchema.h"
#include "Headless/HeadlessEnvironment.h"
#include "Physics/JoltContext.h"
#include "Physics/PhysicsConfig.h"
#include "Vision/LimelightHttpServer.h"
#include "Vision/LimelightNT4Bridge.h"
#include "Vision/LimelightProfileStore.h"
#include "Vision/VisionSystem.h"

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>

#include <networktables/DoubleArrayTopic.h>
#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/StringTopic.h>
#include <nlohmann/json.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace FRCBananaSim::Tests
{
    using namespace Robot::Schema;
    using namespace Vision;

    namespace
    {
        std::string HttpRoundTrip(int port, const std::string& rawRequest)
        {
            SOCKET s = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
            if (s == INVALID_SOCKET) return "";

            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            addr.sin_port = htons(static_cast<u_short>(port));

            if (::connect(s, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR)
            {
                ::closesocket(s);
                return "";
            }
            ::send(s, rawRequest.data(), static_cast<int>(rawRequest.size()), 0);
            std::string resp;
            char buf[2048];
            for (;;)
            {
                const int n = ::recv(s, buf, sizeof(buf), 0);
                if (n <= 0) break;
                resp.append(buf, static_cast<size_t>(n));
                if (resp.find("Connection: close") != std::string::npos) continue;
            }
            ::closesocket(s);
            return resp;
        }
    } // namespace

    void RunLimelightBackendAndNT4Tests(TestContext& ctx)
    {
        const double fieldL = 16.54, fieldW = 8.21;
        const glm::dvec3 robotNwu(5.0, 4.0, 0.0);
        const glm::dvec3 robotEngD = Field::FieldCoords::WpiNwuToEngine(robotNwu, fieldL, fieldW);
        const glm::vec3 robotEng(static_cast<float>(robotEngD.x), static_cast<float>(robotEngD.y), static_cast<float>(robotEngD.z));
        const glm::quat robotRotEng(1.0f, 0.0f, 0.0f, 0.0f);

        std::vector<Field::AprilTag> tags;
        tags.push_back({ 7, { 8.0, 4.3, 0.35 }, 180.0 });
        tags.push_back({ 8, { 8.0, 3.7, 0.35 }, 180.0 });
        tags.push_back({ 12, { 2.0, 4.0, 0.35 }, 0.0 }); // behind camera

        // 1. SystemCore CPU Budget & Latency Scaling (1 vs 4 streams)
        {
            LimelightProfileStore emptyStore;
            VisionSystem vs1;
            RobotCameraConfig sc0;
            sc0.name = "sc0"; sc0.cameraKind = "systemcore_usb"; sc0.systemcoreUsbPort = 0; sc0.ntTableName = "limelightsc0";
            ApplyCameraHardwarePreset(sc0, "arducam_ov9281");
            vs1.ConfigureFromSidecar({ sc0 }, emptyStore, "testbot");
            vs1.SetCameraActive(0, true);
            vs1.UpdateCpuBudget(0.01);
            const auto stats1 = vs1.GetCpuStats();

            std::vector<RobotCameraConfig> fourCams;
            for (int i = 0; i < 4; ++i)
            {
                RobotCameraConfig c = sc0;
                c.name = "sc" + std::to_string(i);
                c.systemcoreUsbPort = i;
                c.ntTableName = "limelightsc" + std::to_string(i);
                fourCams.push_back(c);
            }
            VisionSystem vs4;
            vs4.ConfigureFromSidecar(fourCams, emptyStore, "testbot");
            for (size_t i = 0; i < vs4.GetCameraCount(); ++i) vs4.SetCameraActive(i, true);
            vs4.UpdateCpuBudget(0.01);
            const auto stats4 = vs4.GetCpuStats();

            TEST_EXPECT_EQ(ctx, stats1.activeSystemCoreCameras, 1);
            TEST_EXPECT_EQ(ctx, stats4.activeSystemCoreCameras, 4);
            TEST_EXPECT_TRUE(ctx, stats4.totalCpuLoadPct > stats1.totalCpuLoadPct + 30.0);
            TEST_EXPECT_TRUE(ctx, stats4.latencyPenaltyMs > stats1.latencyPenaltyMs + 10.0);
            TEST_EXPECT_TRUE(ctx, stats4.fpsScale < 0.9);
        }

        // 2. AprilTag MT1/MT2, RawFiducials, t2d, Filters & JSON Output
        {
            LimelightProfileStore emptyStore;
            VisionSystem vs;
            vs.SetAllowAnalyticalHeadless(true);
            RobotCameraConfig cam;
            cam.name = "limelight";
            cam.cameraKind = "limelight_hw";
            cam.ntTableName = "limelight";
            cam.mountOffsetM = { 0.0, 0.0, 0.35 };
            cam.optics.sensorNoiseStdDev = 0.0;
            ApplyCameraHardwarePreset(cam, "limelight_3g");
            cam.intrinsics.k1 = cam.intrinsics.k2 = cam.intrinsics.k3 = 0.0;
            VisionPipelineConfig p0;
            p0.index = 0; p0.type = "apriltag"; p0.jsonDumpEnabled = true;
            cam.pipelines = { p0 };

            vs.ConfigureFromSidecar({ cam }, emptyStore, "testbot");
            vs.SetAllowAnalyticalHeadless(true);
            vs.SetCameraActive(0, true);
            vs.UpdateCpuBudget(0.02);
            vs.UpdateCameraPoseAndMotion(0, robotEng, robotRotEng, glm::vec3(0.0f), glm::vec3(0.0f), robotNwu, 0.0, 0.0, 0.0, fieldL, fieldW);
            vs.EvaluateCamera(0, tags, fieldL, fieldW, nullptr);

            const auto& r1 = vs.GetCameras()[0].result;
            TEST_EXPECT_TRUE(ctx, r1.valid);
            TEST_EXPECT_EQ(ctx, r1.rawfiducials.size(), size_t(14)); // 2 visible tags * 7 doubles
            TEST_EXPECT_EQ(ctx, r1.t2d.size(), size_t(17));
            TEST_EXPECT_EQ(ctx, r1.stddevs.size(), size_t(12));
            TEST_EXPECT_EQ(ctx, r1.botpose_wpiblue.size(), size_t(11));
            TEST_EXPECT_NEAR(ctx, r1.botpose_wpiblue[0], 5.0, 1e-3);
            TEST_EXPECT_NEAR(ctx, r1.botpose_wpiblue[1], 4.0, 1e-3);
            TEST_EXPECT_NEAR(ctx, r1.botpose_wpiblue[7], 2.0, 1e-6);

            // Parse generated JSON Results dump
            auto parsed = nlohmann::json::parse(r1.jsonDump);
            TEST_EXPECT_TRUE(ctx, parsed.contains("Results"));
            TEST_EXPECT_EQ(ctx, parsed["Results"]["v"].get<int>(), 1);
            TEST_EXPECT_EQ(ctx, parsed["Results"]["Fiducial"].size(), size_t(2));

            // MegaTag2 yaw pinning via robot_orientation_set & fiducial_id_filters_set
            vs.GetCameras()[0].hasRobotOrientation = true;
            vs.GetCameras()[0].robotOrientationSet = { 12.5, 0.0, 0.0, 0.0, 0.0, 0.0 };
            vs.GetCameras()[0].fiducialIdFilters = { 8 };
            vs.EvaluateCamera(0, tags, fieldL, fieldW, nullptr);
            const auto& rFiltered = vs.GetCameras()[0].result;
            TEST_EXPECT_TRUE(ctx, rFiltered.valid);
            TEST_EXPECT_EQ(ctx, static_cast<int>(std::lround(rFiltered.tid)), 8);
            TEST_EXPECT_EQ(ctx, rFiltered.rawfiducials.size(), size_t(7));
            TEST_EXPECT_NEAR(ctx, rFiltered.botpose_orb_wpiblue[5], 12.5, 1e-4);

            // Occlusion check drops targets
            vs.EvaluateCamera(0, tags, fieldL, fieldW, nullptr, [](const glm::vec3&, const glm::vec3&) { return true; });
            TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].result.valid);
            TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].result.tv, 0.0, 1e-6);
        }

        // 3. Live NT4 Bridge Client <-> Standalone Robot Server (bidirectional controls + telemetry)
        {
            const uint16_t testNtPort = 15812;
            nt::NetworkTableInstance robotServer = nt::NetworkTableInstance::Create();
            robotServer.StartServer("", "", 0, testNtPort);
            {
                auto tvSub = robotServer.GetDoubleTopic("/limelight/tv").Subscribe(0.0);
                auto tidSub = robotServer.GetDoubleTopic("/limelight/tid").Subscribe(-1.0);
                auto bpOrbSub = robotServer.GetDoubleArrayTopic("/limelight/botpose_orb_wpiblue").Subscribe({});
                auto pipePub = robotServer.GetDoubleTopic("/limelight/pipeline").Publish();
                auto oriPub = robotServer.GetDoubleArrayTopic("/limelight/robot_orientation_set").Publish();

                LimelightProfileStore emptyStore;
                VisionSystem vs;
                vs.SetAllowAnalyticalHeadless(true);
                RobotCameraConfig cam;
                cam.name = "limelight"; cam.cameraKind = "limelight_hw"; cam.ntTableName = "limelight";
                ApplyCameraHardwarePreset(cam, "limelight_3g");
                cam.intrinsics.k1 = cam.intrinsics.k2 = 0.0;
                cam.optics.sensorNoiseStdDev = 0.0;
                VisionPipelineConfig p0{ 0, "AT0", "apriltag" };
                VisionPipelineConfig p3{ 3, "Det3", "detector" };
                cam.pipelines = { p0, p3 };
                vs.ConfigureFromSidecar({ cam }, emptyStore, "nttest");
                vs.SetAllowAnalyticalHeadless(true);
                vs.SetCameraActive(0, true);

                LimelightNT4Bridge bridge;
                TEST_EXPECT_TRUE(ctx, bridge.StartClient("127.0.0.1", testNtPort));

                bool ok = false;
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(3000);
                while (std::chrono::steady_clock::now() < deadline)
                {
                    oriPub.Set(std::vector<double>{ 22.0, 0.0, 0.0, 0.0, 0.0, 0.0 });
                    pipePub.Set(3.0);
                    robotServer.Flush();

                    bridge.PollSubscribers(vs);
                    vs.UpdateCpuBudget(0.02);
                    vs.UpdateCameraPoseAndMotion(0, robotEng, robotRotEng, glm::vec3(0.0f), glm::vec3(0.0f), robotNwu, 0.0, 0.0, 0.0, fieldL, fieldW);
                    vs.EvaluateCamera(0, tags, fieldL, fieldW, nullptr);
                    bridge.Publish(vs);
                    bridge.Flush();

                    if (bridge.GetStatus().connected && vs.GetCameras()[0].config.activePipeline == 3 && vs.GetCameras()[0].hasRobotOrientation)
                    {
                        ok = true;
                        break;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }
                TEST_EXPECT_TRUE(ctx, ok);
                TEST_EXPECT_EQ(ctx, vs.GetCameras()[0].config.activePipeline, 3);
                TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].robotOrientationSet[0], 22.0, 1e-4);

                bridge.Stop();
            }
            robotServer.StopServer();
            nt::NetworkTableInstance::Destroy(robotServer);
        }

        // 4. Embedded LimelightHttpServer Web UI (:15901), REST (/results, /status, /config), and MJPEG (:15900)
        {
            const std::filesystem::path tmpStore = std::filesystem::temp_directory_path() / "bananasim_block10_test_profiles.json";
            std::filesystem::remove(tmpStore);

            LimelightProfileStore profileStore;
            VisionSystem vs;
            vs.SetAllowAnalyticalHeadless(true);
            RobotCameraConfig cam;
            cam.name = "limelight"; cam.cameraKind = "limelight_hw"; cam.ntTableName = "limelight";
            ApplyCameraHardwarePreset(cam, "limelight_2_plus");
            vs.ConfigureFromSidecar({ cam }, profileStore, "httptest");
            vs.SetAllowAnalyticalHeadless(true);
            vs.SetCameraActive(0, true);
            vs.UpdateCpuBudget(0.02);
            vs.UpdateCameraPoseAndMotion(0, robotEng, robotRotEng, glm::vec3(0.0f), glm::vec3(0.0f), robotNwu, 0.0, 0.0, 0.0, fieldL, fieldW);
            vs.EvaluateCamera(0, tags, fieldL, fieldW, nullptr);

            // Seed a synthetic 8x8 RGBA frame encoded as JPEG
            std::vector<uint8_t> rgba(8u * 8u * 4u, 200u);
            std::vector<uint8_t> jpg;
            TEST_EXPECT_TRUE(ctx, LimelightHttpServer::EncodeRgbaToJpeg(8, 8, rgba.data(), 80, jpg));
            TEST_EXPECT_TRUE(ctx, jpg.size() > 16);
            vs.SetJpegFrame(0, jpg);

            LimelightHttpServer http;
            const int basePort = 15900;
            TEST_EXPECT_TRUE(ctx, http.Start(vs, profileStore, tmpStore, "httptest", basePort));

            const std::string webResp = HttpRoundTrip(basePort + 1, "GET / HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n");
            TEST_EXPECT_TRUE(ctx, webResp.find("200 OK") != std::string::npos);
            TEST_EXPECT_TRUE(ctx, webResp.find("FRCBananaSim Limelight Studio") != std::string::npos);

            const std::string resResp = HttpRoundTrip(basePort + 7, "GET /results HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n");
            TEST_EXPECT_TRUE(ctx, resResp.find("200 OK") != std::string::npos);
            TEST_EXPECT_TRUE(ctx, resResp.find("\"Results\"") != std::string::npos);

            const std::string postBody = R"({"activePipeline":2,"exposureTimeMs":11.5,"blackLevel":0.02})";
            std::ostringstream postReq;
            postReq << "POST /config HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Type: application/json\r\nContent-Length: "
                    << postBody.size() << "\r\n\r\n" << postBody;
            const std::string cfgResp = HttpRoundTrip(basePort + 7, postReq.str());
            TEST_EXPECT_TRUE(ctx, cfgResp.find("200 OK") != std::string::npos);
            TEST_EXPECT_EQ(ctx, vs.GetCameras()[0].config.activePipeline, 2);
            TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].config.optics.exposureTimeMs, 11.5, 1e-4);
            TEST_EXPECT_TRUE(ctx, std::filesystem::exists(tmpStore));

            // Test MJPEG stream receives multipart boundary + JPEG header
            {
                SOCKET ms = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
                TEST_EXPECT_TRUE(ctx, ms != INVALID_SOCKET);
                if (ms != INVALID_SOCKET)
                {
                    sockaddr_in addr{};
                    addr.sin_family = AF_INET;
                    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
                    addr.sin_port = htons(static_cast<u_short>(basePort));
                    if (::connect(ms, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0)
                    {
                        const std::string req = "GET /stream.mjpg HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n";
                        ::send(ms, req.data(), static_cast<int>(req.size()), 0);
                        char buf[4096];
                        std::string mjpegData;
                        for (int attempt = 0; attempt < 15 && mjpegData.find("--limelightframe") == std::string::npos; ++attempt)
                        {
                            const int n = ::recv(ms, buf, sizeof(buf), 0);
                            if (n > 0) mjpegData.append(buf, static_cast<size_t>(n));
                            else std::this_thread::sleep_for(std::chrono::milliseconds(20));
                        }
                        TEST_EXPECT_TRUE(ctx, mjpegData.find("multipart/x-mixed-replace") != std::string::npos);
                        TEST_EXPECT_TRUE(ctx, mjpegData.find("--limelightframe") != std::string::npos);
                    }
                    ::closesocket(ms);
                }
            }

            http.Stop();
            std::filesystem::remove(tmpStore);
        }

        // 5. Limelights start inactive; per-camera Turn On/Off gates detect + NT publish
        {
            LimelightProfileStore emptyStore;
            VisionSystem vs;
            vs.SetAllowAnalyticalHeadless(true);
            RobotCameraConfig camA;
            camA.name = "limelight"; camA.cameraKind = "limelight_hw"; camA.ntTableName = "limelight";
            camA.mountOffsetM = { 0.0, 0.0, 0.35 };
            camA.optics.sensorNoiseStdDev = 0.0;
            ApplyCameraHardwarePreset(camA, "limelight_3g");
            camA.intrinsics.k1 = camA.intrinsics.k2 = camA.intrinsics.k3 = 0.0;
            VisionPipelineConfig p0;
            p0.index = 0; p0.type = "apriltag";
            camA.pipelines = { p0 };
            RobotCameraConfig camB = camA;
            camB.name = "limelight-back"; camB.ntTableName = "limelight-back";
            vs.ConfigureFromSidecar({ camA, camB }, emptyStore, "powertest");
            vs.SetAllowAnalyticalHeadless(true);

            // Default: both inactive, never due, cleared result, no detection
            TEST_EXPECT_FALSE(ctx, vs.IsCameraActive(0));
            TEST_EXPECT_FALSE(ctx, vs.IsCameraActive(1));
            vs.UpdateCpuBudget(0.05);
            TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].dueThisStep);
            TEST_EXPECT_FALSE(ctx, vs.GetCameras()[1].dueThisStep);
            vs.UpdateCameraPoseAndMotion(0, robotEng, robotRotEng, glm::vec3(0.0f), glm::vec3(0.0f), robotNwu, 0.0, 0.0, 0.0, fieldL, fieldW);
            vs.EvaluateCamera(0, tags, fieldL, fieldW, nullptr);
            TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].result.valid);
            TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].result.tv, 0.0, 1e-9);
            TEST_EXPECT_EQ(ctx, vs.GetCameras()[0].result.botpose_wpiblue.size(), size_t(11));
            TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].result.botpose_wpiblue[7], 0.0, 1e-9);

            // Pixel path also gated: frame counter does not advance while inactive
            std::vector<uint8_t> gray(64u * 64u, 0u);
            CapturedCameraFrame frame;
            frame.width = 64; frame.height = 64;
            frame.grayTopToBottom = gray.data();
            frame.graySizeBytes = gray.size();
            vs.ProcessCameraPixels(0, frame, tags, fieldL, fieldW);
            TEST_EXPECT_EQ(ctx, vs.GetCameras()[0].frameCounter, uint32_t(0));

            // NT: inactive publishes exactly one cleared state, then dedupes
            const uint16_t powerPort = 15813;
            nt::NetworkTableInstance powerServer = nt::NetworkTableInstance::Create();
            powerServer.StartServer("", "", 0, powerPort);
            {
                auto tvSub = powerServer.GetDoubleTopic("/limelight/tv").Subscribe(-1.0);
                LimelightNT4Bridge bridge;
                TEST_EXPECT_TRUE(ctx, bridge.StartClient("127.0.0.1", powerPort));
                bridge.Publish(vs, 0.0);
                bridge.Flush();
                const uint64_t afterFirst = bridge.GetStatus().publishedFrames;
                TEST_EXPECT_TRUE(ctx, afterFirst >= 1);
                bridge.Publish(vs, 0.02);
                bridge.Flush();
                TEST_EXPECT_EQ(ctx, bridge.GetStatus().publishedFrames, afterFirst);

                // Turn ONLY camera 0 on: it detects/publishes, camera 1 stays off
                TEST_EXPECT_TRUE(ctx, vs.SetCameraActive(0, true));
                TEST_EXPECT_TRUE(ctx, vs.IsCameraActive(0));
                TEST_EXPECT_FALSE(ctx, vs.IsCameraActive(1));
                vs.UpdateCpuBudget(0.001);
                TEST_EXPECT_TRUE(ctx, vs.GetCameras()[0].dueThisStep);
                TEST_EXPECT_FALSE(ctx, vs.GetCameras()[1].dueThisStep);
                vs.EvaluateCamera(0, tags, fieldL, fieldW, nullptr);
                TEST_EXPECT_TRUE(ctx, vs.GetCameras()[0].result.valid);
                TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].result.tv, 1.0, 1e-9);
                bridge.Publish(vs, 0.04);
                bridge.Flush();
                TEST_EXPECT_TRUE(ctx, bridge.GetStatus().publishedFrames > afterFirst);

                // REST config patch toggles power without persisting it
                std::string patchErr;
                TEST_EXPECT_TRUE(ctx, vs.ApplyConfigJsonPatch(1, "{\"active\":true}", emptyStore, "", "powertest", &patchErr));
                TEST_EXPECT_TRUE(ctx, vs.IsCameraActive(1));
                TEST_EXPECT_TRUE(ctx, vs.ApplyConfigJsonPatch(1, "{\"active\":false}", emptyStore, "", "powertest", &patchErr));
                TEST_EXPECT_FALSE(ctx, vs.IsCameraActive(1));

                // Turn camera 0 off: result cleared immediately, one cleared NT publish, then dedupe
                TEST_EXPECT_TRUE(ctx, vs.SetCameraActive(0, false));
                TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].result.valid);
                TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].result.tv, 0.0, 1e-9);
                TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].result.botpose_wpiblue[0], 0.0, 1e-9);
                TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].result.botpose_wpiblue[7], 0.0, 1e-9);
                vs.UpdateCpuBudget(0.05);
                TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].dueThisStep);
                bridge.Publish(vs, 0.06);
                bridge.Flush();
                const uint64_t afterOff = bridge.GetStatus().publishedFrames;
                bridge.Publish(vs, 0.08);
                bridge.Flush();
                TEST_EXPECT_EQ(ctx, bridge.GetStatus().publishedFrames, afterOff);
                (void)tvSub;
                bridge.Stop();
            }
            powerServer.StopServer();
            nt::NetworkTableInstance::Destroy(powerServer);
        }
        // Camera visuals: default untouched, patch persists to profile, reset restores
        {
            RobotCameraConfig cam;
            cam.name = "limelight"; cam.cameraKind = "limelight_hw"; cam.ntTableName = "limelight";
            cam.mountOffsetM = { 0.25, 0.0, 0.35 };
            ApplyCameraHardwarePreset(cam, "limelight_4");
            VisionPipelineConfig p0; p0.index = 0; p0.type = "apriltag";
            cam.pipelines = { p0 };
            const auto tmpStore = std::filesystem::temp_directory_path() / "bananasim_visual_test_profiles.json";
            std::error_code ec; std::filesystem::remove(tmpStore, ec);
            LimelightProfileStore store;
            VisionSystem vs;
            vs.ConfigureFromSidecar({ cam }, store, "visualtest");
            TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].visual.has);
            TEST_EXPECT_EQ(ctx, vs.GetCameras()[0].renderConfig.optics.tierOverride, -1);
            TEST_EXPECT_TRUE(ctx, vs.GetCameras()[0].renderConfig.optics.enableMotionBlur);
            TEST_EXPECT_EQ(ctx, vs.GetCameras()[0].renderConfig.optics.motionBlurSamples, 12);

            std::string err;
            TEST_EXPECT_TRUE(ctx, vs.ApplyConfigJsonPatch(0,
                "{\"visual\":{\"tierOverride\":3,\"bloomEnabled\":false,\"gamma\":1.8,\"motionBlurSamples\":4}}",
                store, tmpStore, "visualtest", &err));
            TEST_EXPECT_TRUE(ctx, vs.GetCameras()[0].visual.has);
            TEST_EXPECT_EQ(ctx, vs.GetCameras()[0].renderConfig.optics.tierOverride, 3);
            TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].renderConfig.optics.bloomEnabled);
            TEST_EXPECT_NEAR(ctx, vs.GetCameras()[0].renderConfig.optics.gamma, 1.8, 1e-6);

            LimelightProfileStore reloaded;
            TEST_EXPECT_TRUE(ctx, reloaded.LoadFromFile(tmpStore, &err));
            const auto* ov = reloaded.FindOverride("visualtest", "limelight");
            TEST_EXPECT_TRUE(ctx, ov != nullptr && ov->visual.has);
            if (ov)
            {
                TEST_EXPECT_EQ(ctx, ov->visual.tierOverride, 3);
                TEST_EXPECT_FALSE(ctx, ov->visual.bloomEnabled);
                TEST_EXPECT_EQ(ctx, ov->visual.motionBlurSamples, 4);
                // Untouched visual fields keep historical defaults.
                TEST_EXPECT_TRUE(ctx, ov->visual.enableDistortion);
                TEST_EXPECT_NEAR(ctx, ov->visual.bloomThreshold, 1.15, 1e-9);
            }
            VisionSystem vs2;
            vs2.ConfigureFromSidecar({ cam }, reloaded, "visualtest");
            TEST_EXPECT_EQ(ctx, vs2.GetCameras()[0].renderConfig.optics.tierOverride, 3);

            TEST_EXPECT_TRUE(ctx, vs.ApplyConfigJsonPatch(0, "{\"resetVisual\":true}",
                store, tmpStore, "visualtest", &err));
            TEST_EXPECT_FALSE(ctx, vs.GetCameras()[0].visual.has);
            TEST_EXPECT_EQ(ctx, vs.GetCameras()[0].renderConfig.optics.tierOverride, -1);
            std::filesystem::remove(tmpStore, ec);
        }

        // 6. Three Limelight Modes (Fast, Hybrid Raycast+Analytical, VisionOnly) & Jolt Occlusion
        {
            using namespace FRCBananaSim::Headless;
            LimelightMode mode = LimelightMode::None;
            TEST_EXPECT_TRUE(ctx, ParseLimelightMode("fast", mode) && mode == LimelightMode::Analytical);
            TEST_EXPECT_TRUE(ctx, ParseLimelightMode("analytical", mode) && mode == LimelightMode::Analytical);
            TEST_EXPECT_TRUE(ctx, ParseLimelightMode("hybrid", mode) && mode == LimelightMode::Hybrid);
            TEST_EXPECT_TRUE(ctx, ParseLimelightMode("vision", mode) && mode == LimelightMode::Full);
            TEST_EXPECT_TRUE(ctx, ParseLimelightMode("vision-only", mode) && mode == LimelightMode::Full);
            TEST_EXPECT_TRUE(ctx, ParseLimelightMode("full", mode) && mode == LimelightMode::Full);

            EnvironmentOptions eo;
            std::string errMsg;
            eo.limelight = LimelightMode::Analytical;
            TEST_EXPECT_TRUE(ctx, ValidateEnvironmentOptions(eo, errMsg));
            eo.limelight = LimelightMode::Hybrid;
            TEST_EXPECT_TRUE(ctx, ValidateEnvironmentOptions(eo, errMsg));
            eo.limelight = LimelightMode::Full;
            TEST_EXPECT_FALSE(ctx, ValidateEnvironmentOptions(eo, errMsg));

            FRCBananaSim::Physics::JoltContext jolt;
            TEST_EXPECT_TRUE(ctx, jolt.Initialize());
            auto& bi = jolt.GetPhysicsSystem().GetBodyInterface();

            const double fieldL = 16.54, fieldW = 8.21;
            const glm::dvec3 robotNwu(5.0, 4.0, 0.0);
            const glm::vec3 camEng = Field::FieldCoords::WpiNwuToEngine(glm::dvec3(5.0, 4.0, 0.35), fieldL, fieldW);
            const glm::vec3 tag7Eng = Field::FieldCoords::WpiNwuToEngine(glm::dvec3(8.5, 4.35, 0.65), fieldL, fieldW);
            const glm::vec3 tag8Eng = Field::FieldCoords::WpiNwuToEngine(glm::dvec3(8.5, 3.65, 0.65), fieldL, fieldW);

            // Solid wall halfway between camera and Tag 7 only
            const glm::vec3 wallPos = 0.5f * (camEng + tag7Eng);
            JPH::Ref<JPH::BoxShape> wallShape = new JPH::BoxShape(JPH::Vec3(0.25f, 0.5f, 0.1f));
            JPH::BodyCreationSettings wallCfg(wallShape, JPH::RVec3(wallPos.x, wallPos.y, wallPos.z), JPH::Quat::sIdentity(),
                JPH::EMotionType::Static, FRCBananaSim::Physics::ObjectLayers::NonMoving);
            JPH::BodyID wallId = bi.CreateAndAddBody(wallCfg, JPH::EActivation::DontActivate);

            // Self-robot body overlapping camera origin (must be ignored via ignoredBodies)
            JPH::Ref<JPH::BoxShape> selfShape = new JPH::BoxShape(JPH::Vec3(0.35f, 0.35f, 0.35f));
            JPH::BodyCreationSettings selfCfg(selfShape, JPH::RVec3(camEng.x, camEng.y, camEng.z), JPH::Quat::sIdentity(),
                JPH::EMotionType::Dynamic, FRCBananaSim::Physics::ObjectLayers::Moving);
            JPH::BodyID selfId = bi.CreateAndAddBody(selfCfg, JPH::EActivation::DontActivate);

            // Trigger/Sensor body in front of Tag 8 (must NOT occlude)
            const glm::vec3 sensPos = 0.5f * (camEng + tag8Eng);
            JPH::Ref<JPH::BoxShape> sensShape = new JPH::BoxShape(JPH::Vec3(0.3f, 0.5f, 0.1f));
            JPH::BodyCreationSettings sensCfg(sensShape, JPH::RVec3(sensPos.x, sensPos.y, sensPos.z), JPH::Quat::sIdentity(),
                JPH::EMotionType::Static, FRCBananaSim::Physics::ObjectLayers::Sensor);
            sensCfg.mIsSensor = true;
            JPH::BodyID sensId = bi.CreateAndAddBody(sensCfg, JPH::EActivation::DontActivate);

            jolt.GetPhysicsSystem().OptimizeBroadPhase();

            std::vector<JPH::BodyID> ignored = { selfId };
            TEST_EXPECT_TRUE(ctx, jolt.IsRayOccludedForVision(camEng, tag7Eng, ignored, 0.06f));
            TEST_EXPECT_FALSE(ctx, jolt.IsRayOccludedForVision(camEng, tag8Eng, ignored, 0.06f));

            const std::vector<Field::AprilTag> hybridTags = {
                { 7, glm::dvec3(8.5, 4.35, 0.65), 180.0 },
                { 8, glm::dvec3(8.5, 3.65, 0.65), 180.0 }
            };
            LimelightProfileStore emptyStore;
            VisionSystem vs;
            RobotCameraConfig cam;
            cam.name = "limelight"; cam.cameraKind = "limelight_hw"; cam.ntTableName = "limelight";
            cam.mountOffsetM = { 0.0, 0.0, 0.35 };
            cam.optics.sensorNoiseStdDev = 0.0;
            ApplyCameraHardwarePreset(cam, "limelight_3g");
            VisionPipelineConfig p0; p0.index = 0; p0.type = "apriltag";
            cam.pipelines = { p0 };
            vs.ConfigureFromSidecar({ cam }, emptyStore, "hybridtest");
            vs.SetAllowAnalyticalHeadless(true);
            vs.SetCameraActive(0, true);
            vs.UpdateCpuBudget(0.02);
            vs.UpdateCameraPoseAndMotion(
                0,
                Field::FieldCoords::WpiNwuToEngine(robotNwu, fieldL, fieldW),
                glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                glm::vec3(0.0f), glm::vec3(0.0f),
                robotNwu, 0.0, 0.0, 0.0, fieldL, fieldW);

            // Fast mode (no raycast): both tags visible
            vs.EvaluateCamera(0, hybridTags, fieldL, fieldW, nullptr);
            {
                const auto fastSnap = vs.SnapshotCameras();
                TEST_EXPECT_TRUE(ctx, fastSnap[0].result.valid);
                TEST_EXPECT_EQ(ctx, fastSnap[0].result.rawfiducials.size(), size_t(14));
            }

            // Hybrid mode (Jolt raycast): Tag 7 occluded by wall, Tag 8 visible through sensor + self-body
            vs.EvaluateCamera(0, hybridTags, fieldL, fieldW, nullptr,
                [&](const glm::vec3& orig, const glm::vec3& tgt)
                {
                    return jolt.IsRayOccludedForVision(orig, tgt, ignored, 0.06f);
                });
            {
                const auto hybridSnap = vs.SnapshotCameras();
                const auto& hr = hybridSnap[0].result;
                TEST_EXPECT_TRUE(ctx, hr.valid);
                TEST_EXPECT_EQ(ctx, hr.rawfiducials.size(), size_t(7));
                TEST_EXPECT_EQ(ctx, static_cast<int>(std::lround(hr.tid)), 8);
            }

            bi.RemoveBody(wallId); bi.DestroyBody(wallId);
            bi.RemoveBody(selfId); bi.DestroyBody(selfId);
            bi.RemoveBody(sensId); bi.DestroyBody(sensId);
            jolt.Shutdown();
        }

        // 7. VisionThreadingMode (Multithreaded worker vs Main Thread Only synchronous stop)
        {
            TEST_EXPECT_EQ(ctx, std::string(ToString(VisionThreadingMode::Multithreaded)), std::string("multithreaded"));
            TEST_EXPECT_EQ(ctx, std::string(ToString(VisionThreadingMode::MainThreadOnly)), std::string("main-thread"));

            LimelightProfileStore emptyStore;
            VisionSystem vs;
            RobotCameraConfig cam;
            cam.name = "limelight"; cam.cameraKind = "limelight_hw"; cam.ntTableName = "limelight";
            ApplyCameraHardwarePreset(cam, "limelight_3g");
            VisionPipelineConfig p0; p0.index = 0; p0.type = "apriltag";
            cam.pipelines = { p0 };
            vs.ConfigureFromSidecar({ cam }, emptyStore, "threadtest");
            vs.SetCameraActive(0, true);
            vs.UpdateCpuBudget(0.02);

            TEST_EXPECT_FALSE(ctx, vs.IsAsyncWorkerRunning());

            VisionSystem::AsyncFrameSubmission job;
            job.camIndex = 0;
            job.width = 64;
            job.height = 64;
            job.captureSimTimeS = 0.02;
            job.grayTopToBottom.assign(64u * 64u, 128u);
            job.detectorThreads = 2;
            vs.SubmitAsyncCameraFrame(std::move(job));
            vs.WaitForAsyncIdle();
            TEST_EXPECT_TRUE(ctx, vs.IsAsyncWorkerRunning());

            // Switching to MainThreadOnly stops the worker cleanly and continues solving on caller thread.
            vs.StopAsyncWorker();
            TEST_EXPECT_FALSE(ctx, vs.IsAsyncWorkerRunning());

            std::vector<uint8_t> gray(64u * 64u, 128u);
            CapturedCameraFrame cap;
            cap.width = 64;
            cap.height = 64;
            cap.captureSimTimeS = 0.04;
            cap.grayTopToBottom = gray.data();
            cap.graySizeBytes = gray.size();
            vs.ProcessCameraPixels(0, cap, {}, 16.54, 8.21, 1);
            TEST_EXPECT_FALSE(ctx, vs.IsAsyncWorkerRunning());
        }
    }
}
