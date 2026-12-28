/**
 * @file VrCoreTests.cpp
 * @brief Automated headless CTest suite for FRCBananaSim VR:
 *        1:1 Station Stage anchor & 6-DOF walking math, recenter, asymmetric OpenXR projection,
 *        HUD quad laser-ray intersection, single-pass shared-shadow stereo GL render, and
 *        Standalone Quest LAN Host/Client binary protocol + loopback transport.
 */

#include "VR/VrCoreTests.h"

#include "Bridge/NetworkHalBridge.h"
#include "Bridge/SharedMemoryProtocol.h"
#include "Bridge/SimDeviceDispatcher.h"
#include "Calibration/Sha256.h"
#include "Field/FieldLoader.h"
#include "Renderer/GlApi.h"
#include "Renderer/Renderer.h"
#include "VR/VrAssetCache.h"
#include "VR/VrClientSession.h"
#include "VR/VrGamepadDriver.h"
#include "VR/VrHostServer.h"
#include "VR/VrHudSurface.h"
#include "VR/VrNetProtocol.h"
#include "VR/VrRemoteSceneBuilder.h"
#include "VR/VrSession.h"
#include "VR/VrStationRig.h"

#include <glm/gtc/matrix_transform.hpp>

#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <thread>
#include <unordered_map>
#include <vector>

#if defined(_WIN32)
    #define WIN32_LEAN_AND_MEAN
    #define NOMINMAX
    #include <winsock2.h>
    #include <ws2tcpip.h>
#endif

namespace FRCBananaSim::Tests
{
    namespace
    {
        void TestStationAnchorAndWalking(TestContext& ctx)
        {
            Field::FieldManifest manifest{};
            std::string err;
            const bool loaded = Field::LoadFieldManifest(
                "FRCBananaSim/Resources/Fields/REBUILT Block_Field/field.json", manifest, err);
            TEST_EXPECT_TRUE(ctx, loaded);
            if (!loaded) return;

            // Blue1 standing at real height 1.70 m at stage origin (0, 1.70, 0)
            const auto blueAnchor = VR::ComputeStationStageAnchor(
                manifest, Control::AllianceStation::Blue1, false);
            const auto& blueSt = manifest.allianceStations.at("Blue1");
            const glm::dvec3 expectedBlueEye = Field::FieldCoords::WpiNwuToEngine(
                glm::dvec3(blueSt.camXM, blueSt.camYM, 1.70),
                manifest.fieldLengthM, manifest.fieldWidthM);

            const VR::VrPose standingOrigin{ glm::vec3(0.0f, 1.70f, 0.0f), glm::quat(1.0f, 0.0f, 0.0f, 0.0f) };
            const VR::VrPose worldBlue = VR::TransformStagePoseToWorld(blueAnchor, standingOrigin);
            TEST_EXPECT_NEAR(ctx, worldBlue.position.x, static_cast<float>(expectedBlueEye.x), 1e-3f);
            TEST_EXPECT_NEAR(ctx, worldBlue.position.y, 1.70f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, worldBlue.position.z, static_cast<float>(expectedBlueEye.z), 1e-3f);

            // Verify forward sightline matches camHeadingDeg
            const double hRad = blueSt.camHeadingDeg * 3.141592653589793 / 180.0;
            const glm::vec3 expectedFwd(static_cast<float>(std::sin(hRad)), 0.0f, static_cast<float>(std::cos(hRad)));
            const glm::vec3 actualFwd = worldBlue.orientation * glm::vec3(0.0f, 0.0f, -1.0f);
            TEST_EXPECT_NEAR(ctx, glm::dot(glm::normalize(actualFwd), glm::normalize(expectedFwd)), 1.0f, 1e-3f);

            // Verify 6-DOF real-world walking: stepping 1.0 m forward (-Z stage) moves exactly 1.0 m along expectedFwd
            const VR::VrPose walkedStage{ glm::vec3(0.0f, 1.70f, -1.0f), glm::quat(1.0f, 0.0f, 0.0f, 0.0f) };
            const VR::VrPose worldWalked = VR::TransformStagePoseToWorld(blueAnchor, walkedStage);
            const glm::vec3 delta = worldWalked.position - worldBlue.position;
            TEST_EXPECT_NEAR(ctx, glm::length(delta), 1.0f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, glm::dot(glm::normalize(delta), glm::normalize(expectedFwd)), 1.0f, 1e-3f);

            // Verify Recenter in Standing mode: snaps XZ to station center & faces into field while keeping physical height
            VR::VrStageAnchor recAnchor = blueAnchor;
            const VR::VrPose offCenterHead{
                glm::vec3(0.75f, 1.82f, -0.45f),
                glm::angleAxis(glm::radians(35.0f), glm::vec3(0.0f, 1.0f, 0.0f))
            };
            VR::RecenterStageAnchor(recAnchor, offCenterHead);
            const VR::VrPose recenteredWorld = VR::TransformStagePoseToWorld(recAnchor, offCenterHead);
            TEST_EXPECT_NEAR(ctx, recenteredWorld.position.x, static_cast<float>(expectedBlueEye.x), 1e-3f);
            TEST_EXPECT_NEAR(ctx, recenteredWorld.position.y, 1.82f, 1e-3f); // physical height preserved!
            TEST_EXPECT_NEAR(ctx, recenteredWorld.position.z, static_cast<float>(expectedBlueEye.z), 1e-3f);
            const glm::vec3 recFwd = recenteredWorld.orientation * glm::vec3(0.0f, 0.0f, -1.0f);
            TEST_EXPECT_NEAR(ctx, glm::dot(glm::normalize(recFwd), glm::normalize(expectedFwd)), 1.0f, 1e-3f);

            // Verify Seated mode Recenter pins eye height to station camZM
            VR::VrStageAnchor seatedAnchor = VR::ComputeStationStageAnchor(
                manifest, Control::AllianceStation::Red2, true);
            const auto& redSt = manifest.allianceStations.at("Red2");
            VR::RecenterStageAnchor(seatedAnchor, VR::VrPose{ glm::vec3(0.2f, 1.05f, 0.1f), glm::quat(1, 0, 0, 0) });
            const VR::VrPose seatedWorld = VR::TransformStagePoseToWorld(
                seatedAnchor, VR::VrPose{ glm::vec3(0.2f, 1.05f, 0.1f), glm::quat(1, 0, 0, 0) });
            TEST_EXPECT_NEAR(ctx, seatedWorld.position.y, static_cast<float>(redSt.camZM), 1e-3f);
        }

        void TestAsymmetricProjectionAndHudRay(TestContext& ctx)
        {
            VR::VrFov asymFov{ -0.92f, 0.78f, 0.85f, -0.80f };
            const float nearP = 0.05f;
            const float farP = 100.0f;
            const glm::mat4 proj = VR::CreateOpenXrProjection(asymFov, nearP, farP);

            auto projectNdc = [&](const glm::vec3& eyePt) {
                const glm::vec4 clip = proj * glm::vec4(eyePt, 1.0f);
                return glm::vec3(clip) / clip.w;
            };

            const glm::vec3 leftEdge = projectNdc(glm::vec3(std::tan(asymFov.angleLeft), 0.0f, -1.0f));
            const glm::vec3 rightEdge = projectNdc(glm::vec3(std::tan(asymFov.angleRight), 0.0f, -1.0f));
            const glm::vec3 topEdge = projectNdc(glm::vec3(0.0f, std::tan(asymFov.angleUp), -1.0f));
            const glm::vec3 botEdge = projectNdc(glm::vec3(0.0f, std::tan(asymFov.angleDown), -1.0f));
            const glm::vec3 nearCenter = projectNdc(glm::vec3(0.0f, 0.0f, -nearP));
            const glm::vec3 farCenter = projectNdc(glm::vec3(0.0f, 0.0f, -farP));

            TEST_EXPECT_NEAR(ctx, leftEdge.x, -1.0f, 1e-4f);
            TEST_EXPECT_NEAR(ctx, rightEdge.x, 1.0f, 1e-4f);
            TEST_EXPECT_NEAR(ctx, topEdge.y, 1.0f, 1e-4f);
            TEST_EXPECT_NEAR(ctx, botEdge.y, -1.0f, 1e-4f);
            TEST_EXPECT_NEAR(ctx, nearCenter.z, -1.0f, 1e-4f);
            TEST_EXPECT_NEAR(ctx, farCenter.z, 1.0f, 1e-4f);

            // HUD Quad ray intersection
            const VR::VrHudQuadTransform quad = VR::MakeDefaultDriverStationHudQuad();
            const VR::VrPose aimCenter{ glm::vec3(0.0f, quad.posInStage.y, 0.0f), glm::quat(1.0f, 0.0f, 0.0f, 0.0f) };
            const VR::VrHudRayHit hit = VR::VrHudSurface::IntersectAimRayWithQuad(aimCenter, quad);
            TEST_EXPECT_TRUE(ctx, hit.hit);
            TEST_EXPECT_NEAR(ctx, hit.uv.x, 0.5f, 0.02f);
            TEST_EXPECT_NEAR(ctx, hit.uv.y, 0.5f, 0.02f);

            // Aim pointing away (+Z) must miss
            const VR::VrPose aimAway{
                glm::vec3(0.0f, quad.posInStage.y, 0.0f),
                glm::angleAxis(3.14159265f, glm::vec3(0.0f, 1.0f, 0.0f))
            };
            TEST_EXPECT_TRUE(ctx, !VR::VrHudSurface::IntersectAimRayWithQuad(aimAway, quad).hit);
        }

        void TestSharedShadowStereoGlRender(TestContext& ctx)
        {
            Renderer::Renderer renderer(320, 240, "VrStereoTest", /*hiddenWindow=*/true);
            if (!renderer.IsValid())
            {
                std::cout << "  [SKIP] OpenGL context unavailable on this runner.\n";
                return;
            }

            TEST_EXPECT_TRUE(ctx, renderer.GetGlMajorVersion() >= 3);
            std::cout << "  [VR GL] Active OpenGL " << renderer.GetGlMajorVersion()
                      << "." << renderer.GetGlMinorVersion() << " Core (OpenXR compiled="
                      << (VR::VrSession::IsOpenXrCompiledIn() ? "YES" : "NO") << ")\n";

            // Build a small scene with a bright red cube close to the eyes so stereo parallax is clear
            Renderer::PrimitiveInstance cube{};
            cube.model = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.5f, -2.0f))
                * glm::scale(glm::mat4(1.0f), glm::vec3(0.55f, 0.55f, 0.55f));
            cube.normalMatrix = glm::mat3(1.0f);
            cube.color = glm::vec4(0.95f, 0.20f, 0.15f, 1.0f);

            Renderer::RenderFrameSubmission sub{};
            sub.opaquePrimitives.push_back(Renderer::PrimitiveBatchView{
                Renderer::Components::PrimitiveShape::Cube, &cube, 1 });

            const int w = 160, h = 160;
            GLuint fbos[2]{}, texs[2]{}, rbos[2]{};
            glGenFramebuffers(2, fbos);
            glGenTextures(2, texs);
            glGenRenderbuffers(2, rbos);
            for (int i = 0; i < 2; ++i)
            {
                glBindFramebuffer(GL_FRAMEBUFFER, fbos[i]);
                glBindTexture(GL_TEXTURE_2D, texs[i]);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, texs[i], 0);
                glBindRenderbuffer(GL_RENDERBUFFER, rbos[i]);
                glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, w, h);
                glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, rbos[i]);
            }
            glBindFramebuffer(GL_FRAMEBUFFER, 0);

            VR::VrStageAnchor anchor = VR::CreateCustomStageAnchor(glm::vec3(0.0f), 0.0f, 1.5f, false, "Test");
            std::array<VR::VrPose, 2> eyeStagePoses = {
                VR::VrPose{ glm::vec3(-0.032f, 1.5f, 0.0f), glm::quat(1, 0, 0, 0) },
                VR::VrPose{ glm::vec3(+0.032f, 1.5f, 0.0f), glm::quat(1, 0, 0, 0) }
            };
            std::array<VR::VrFov, 2> eyeFovs = {
                VR::VrFov{ -0.78f, 0.72f, 0.75f, -0.75f },
                VR::VrFov{ -0.72f, 0.78f, 0.75f, -0.75f }
            };
            std::array<VR::VrEyeView, 2> eyeViews{};
            glm::mat4 cycView{ 1.0f };
            float uFov = 90.0f, uAspect = 1.0f;
            VR::BuildStereoEyeViews(anchor, eyeStagePoses, eyeFovs, 0.05f, 100.0f,
                eyeViews, cycView, uFov, uAspect);

            // 1. Single shared shadow pass for both eyes
            renderer.PrepareSharedShadowPass(sub, cycView, uFov, uAspect, 0.05f);

            // 2. Render both eyes reusing shadows
            std::vector<uint8_t> eyePixels[2];
            for (int eye = 0; eye < 2; ++eye)
            {
                Renderer::ExternalViewRenderDesc desc{};
                desc.targetFbo = fbos[eye];
                desc.width = w;
                desc.height = h;
                desc.viewMat = eyeViews[eye].viewMat;
                desc.projMat = eyeViews[eye].projMat;
                desc.cameraPos = eyeViews[eye].eyePosWorld;
                desc.fovDeg = uFov;
                desc.nearPlane = 0.05f;
                desc.updateShadows = false;
                desc.sampleShadows = true;
                desc.targetIsSrgb = true;
                renderer.RenderExternalView(eye == 0 ? "test_vr_l" : "test_vr_r", desc, sub);
                TEST_EXPECT_TRUE(ctx, renderer.GetGpuFrameStats().shadowPasses == 0);

                eyePixels[eye].resize(static_cast<size_t>(w) * h * 4u, 0);
                glBindTexture(GL_TEXTURE_2D, texs[eye]);
                glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, eyePixels[eye].data());
            }
            glBindTexture(GL_TEXTURE_2D, 0);

            std::string glErr;
            TEST_EXPECT_TRUE(ctx, renderer.CheckGlErrors(&glErr));

            // Verify both eyes rendered non-zero pixels and exhibit stereo parallax difference
            uint64_t diffSum = 0;
            uint64_t leftBright = 0;
            for (size_t i = 0; i < eyePixels[0].size(); i += 4)
            {
                if (eyePixels[0][i] > 60) ++leftBright;
                diffSum += static_cast<uint64_t>(std::abs(int(eyePixels[0][i]) - int(eyePixels[1][i])));
            }
            TEST_EXPECT_TRUE(ctx, leftBright > 50);
            TEST_EXPECT_TRUE(ctx, diffSum > 5000);

            glDeleteFramebuffers(2, fbos);
            glDeleteTextures(2, texs);
            glDeleteRenderbuffers(2, rbos);
        }

        void TestVrNetProtocolAndLoopback(TestContext& ctx)
        {
            using namespace VR::Net;

            // 1. Binary codec round-trip (6 robots + 100 balls + DS state + indicator lights)
            WorldDeltaPacket pkt{};
            pkt.seq = 42;
            pkt.simTimeS = 18.75;
            pkt.presentationMode = static_cast<uint8_t>(VR::VrPresentationMode::CompetitionCoach);
            pkt.activeStation = static_cast<uint8_t>(Control::AllianceStation::Red2);
            pkt.dsFlags = Bridge::Shared::kDsEnabled | Bridge::Shared::kDsAutonomous | Bridge::Shared::kDsAttached;
            pkt.matchTimeS = 135.0;
            pkt.matchElapsedS = 12.5;
            pkt.blueScore = 34;
            pkt.redScore = 41;
            pkt.batteryVoltage = 11.85f;
            pkt.busCurrentA = 88.2f;
            pkt.matchRunning = 1;
            std::memcpy(pkt.matchPhase, "Auto", 5);
            std::memcpy(pkt.gameSpecificMessage, "R", 2);
            pkt.indicatorLitMask = 0x55ULL;

            for (uint16_t i = 0; i < 106; ++i)
            {
                PackedEntityPose e{};
                e.entityId = i;
                e.kind = (i < 6) ? 0 : 1;
                e.flags = 1;
                e.pos[0] = 0.1f * i; e.pos[1] = 0.25f; e.pos[2] = -0.05f * i;
                e.quat[0] = 1.0f;
                pkt.entities.push_back(e);
            }

            const auto bytes = EncodeWorldDelta(pkt);
            TEST_EXPECT_TRUE(ctx, bytes.size() < 4500u); // Fits comfortably inside LAN UDP budget

            WorldDeltaPacket decoded{};
            TEST_EXPECT_TRUE(ctx, DecodeWorldDelta(bytes.data(), bytes.size(), decoded));
            TEST_EXPECT_TRUE(ctx, decoded.seq == 42);
            TEST_EXPECT_TRUE(ctx, decoded.blueScore == 34 && decoded.redScore == 41);
            TEST_EXPECT_TRUE(ctx, decoded.dsFlags == pkt.dsFlags);
            TEST_EXPECT_TRUE(ctx, decoded.indicatorLitMask == 0x55ULL);
            TEST_EXPECT_TRUE(ctx, decoded.entities.size() == 106u);
            TEST_EXPECT_NEAR(ctx, decoded.batteryVoltage, 11.85f, 1e-4f);
            TEST_EXPECT_TRUE(ctx, std::string(decoded.matchPhase) == "Auto");

            // 2. Live loopback VrHostServer <-> VrClientSession test (ports 3420 / 3421)
            VrHostConfig cfg{ 3420, 3421 };
            VrHostServer server(cfg);
            SessionManifestPacket man{};
            man.fieldSeasonName = "REBUILT_TEST";
            man.robotDisplayName = "Robot Comp 2";
            man.fieldLengthM = 16.54;
            man.fieldWidthM = 8.21;
            man.presentationMode = VR::VrPresentationMode::CompetitionCoach;
            man.activeStation = static_cast<uint8_t>(Control::AllianceStation::Blue2);
            Field::AllianceStationPose st{};
            st.camXM = -1.0; st.camYM = 4.0; st.camZM = 1.7;
            man.stations.emplace_back("Blue2", st);
            server.SetSessionManifest(man);
            TEST_EXPECT_TRUE(ctx, server.Start());

            VrClientSession client;
            TEST_EXPECT_TRUE(ctx, client.Connect("127.0.0.1", 3420, 3421));
            TEST_EXPECT_TRUE(ctx, client.HasManifest());
            const auto rxMan = client.GetManifest();
            TEST_EXPECT_TRUE(ctx, rxMan.fieldSeasonName == "REBUILT_TEST");
            TEST_EXPECT_TRUE(ctx, rxMan.robotDisplayName == "Robot Comp 2");
            TEST_EXPECT_TRUE(ctx, rxMan.stations.size() == 1u);

            // Wait briefly for UDP subscription packet to register peer, then broadcast delta
            WorldDeltaPacket rxDelta{};
            bool gotDelta = false;
            for (int attempt = 0; attempt < 20 && !gotDelta; ++attempt)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
                pkt.seq = 100 + attempt;
                server.BroadcastWorldDelta(pkt);
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
                gotDelta = client.GetLatestWorldDelta(rxDelta);
            }
            TEST_EXPECT_TRUE(ctx, gotDelta);
            TEST_EXPECT_TRUE(ctx, rxDelta.redScore == 41);
            TEST_EXPECT_TRUE(ctx, rxDelta.entities.size() == 106u);

            // Verify Client -> Host control command (Solo-HUD Start Match)
            TEST_EXPECT_TRUE(ctx, client.SendControl(ClientControlPacket{ ClientCommandKind::StartMatch, 1, 0.0f }));
            ClientControlPacket rxCmd{};
            bool gotCmd = false;
            for (int attempt = 0; attempt < 20 && !gotCmd; ++attempt)
            {
                gotCmd = server.PopClientControl(rxCmd);
                if (!gotCmd) std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            TEST_EXPECT_TRUE(ctx, gotCmd);
            TEST_EXPECT_TRUE(ctx, rxCmd.kind == ClientCommandKind::StartMatch);

            // 3. Phase 4 SHA-256 VrAssetCache download + second-pass cache hit + VrRemoteSceneBuilder
            const std::string testAssetDisk = "FRCBananaSim/Resources/Fields/REBUILT Block_Field/field.json";
            const std::string testAssetSha = Calibration::ComputeFileRawSha256(testAssetDisk);
            TEST_EXPECT_TRUE(ctx, !testAssetSha.empty());
            server.RegisterAssetFile("field_json_test", testAssetDisk);

            SessionManifestPacket assetMan = man;
            AssetDescriptor ad{};
            ad.logicalId = "field_json_test";
            ad.relativePath = "field.json";
            ad.sha256 = testAssetSha;
            std::error_code ec;
            ad.byteSize = std::filesystem::file_size(testAssetDisk, ec);
            assetMan.assets.push_back(ad);

            EntityVisualDescriptor evPrim{};
            evPrim.entityId = 0;
            evPrim.visualKind = 0;
            evPrim.primitiveShape = static_cast<uint8_t>(Renderer::Components::PrimitiveShape::Cube);
            evPrim.scale[0] = 0.8f; evPrim.scale[1] = 0.4f; evPrim.scale[2] = 0.8f;
            evPrim.colorRgba[0] = 0.2f; evPrim.colorRgba[1] = 0.6f; evPrim.colorRgba[2] = 1.0f; evPrim.colorRgba[3] = 1.0f;
            assetMan.entityVisuals.push_back(evPrim);

            EntityVisualDescriptor evGlb{};
            evGlb.entityId = 1;
            evGlb.visualKind = 1;
            evGlb.assetLogicalId = "field_json_test";
            evGlb.assetScopeKey = "field";
            assetMan.entityVisuals.push_back(evGlb);

            IndicatorLightDescriptor ind{};
            ind.allianceIsRed = 1;
            assetMan.indicatorLights.push_back(ind);

            const std::string cacheDir = (std::filesystem::temp_directory_path() / "bananasim_vr_cache_test").string();
            std::filesystem::remove_all(cacheDir, ec);

            std::unordered_map<std::string, std::string> cachedMap;
            const auto rep1 = VrAssetCache::SyncManifestAssets(client, assetMan, cacheDir, cachedMap);
            TEST_EXPECT_TRUE(ctx, rep1.totalAssets == 1u);
            TEST_EXPECT_TRUE(ctx, rep1.downloaded == 1u);
            TEST_EXPECT_TRUE(ctx, rep1.cacheHits == 0u);
            TEST_EXPECT_TRUE(ctx, rep1.failed == 0u);
            TEST_EXPECT_TRUE(ctx, cachedMap.count("field_json_test") == 1u);

            const auto rep2 = VrAssetCache::SyncManifestAssets(client, assetMan, cacheDir, cachedMap);
            TEST_EXPECT_TRUE(ctx, rep2.cacheHits == 1u);
            TEST_EXPECT_TRUE(ctx, rep2.downloaded == 0u);
            TEST_EXPECT_TRUE(ctx, rep2.failed == 0u);

            VrRemoteSceneBuilder remoteBuilder;
            remoteBuilder.ConfigureFromManifest(assetMan, cachedMap);
            Renderer::RenderFrameSubmission remoteSub{};
            remoteBuilder.BuildSubmission(rxDelta, remoteSub);
            TEST_EXPECT_TRUE(ctx, !remoteSub.opaquePrimitives.empty());
            TEST_EXPECT_TRUE(ctx, remoteSub.opaqueGlbs.size() == 1u);
            TEST_EXPECT_TRUE(ctx, remoteSub.opaqueGlbs[0].path == cachedMap["field_json_test"]);

            std::filesystem::remove_all(cacheDir, ec);
            client.Disconnect();
            server.Stop();
        }

        void TestPhase5NetworkHalBridgeAndGamepad(TestContext& ctx)
        {
            // 1. Phase 5 Wireless LAN HALSim UDP v4 binary bridge round-trip
            auto dispatcher = std::make_shared<Bridge::SimDeviceDispatcher>();
            TEST_EXPECT_TRUE(ctx, dispatcher->RegisterMotor(7, 4, "talonfx", "rio", false));

            Bridge::NetworkHalBridge netBridge(3430);
            netBridge.SetDispatcher(dispatcher);
            TEST_EXPECT_TRUE(ctx, netBridge.Start());

#if defined(_WIN32)
            WSADATA wsa{};
            WSAStartup(MAKEWORD(2, 2), &wsa);
            SOCKET cliSock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
            DWORD tvMs = 250;
            setsockopt(cliSock, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&tvMs), sizeof(tvMs));

            sockaddr_in dst{};
            dst.sin_family = AF_INET;
            dst.sin_port = htons(3430);
            inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);

            Bridge::Shared::CommandFrame cmdFrame{};
            cmdFrame.count = 1;
            cmdFrame.dsFlags = Bridge::Shared::kDsEnabled | Bridge::Shared::kDsAttached | Bridge::Shared::kDsAutonomous;
            cmdFrame.allianceStation = static_cast<uint8_t>(Control::AllianceStation::Blue2);
            cmdFrame.entries[0].kind = Bridge::Shared::DeviceKind::TalonFX;
            cmdFrame.entries[0].id = 7;
            cmdFrame.entries[0].flags = Bridge::Shared::kCommandPresent | Bridge::Shared::kCommandDemandValid;
            cmdFrame.entries[0].motorVoltage = 8.5;

            const auto cmdBytes = Bridge::NetHal::EncodeCommandPacket(1, cmdFrame);
            sendto(cliSock, reinterpret_cast<const char*>(cmdBytes.data()),
                static_cast<int>(cmdBytes.size()), 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));

            bool connected = false;
            for (int i = 0; i < 20 && !connected; ++i)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                connected = netBridge.IsClientConnected();
            }
            TEST_EXPECT_TRUE(ctx, connected);

            Control::SimInputs inputs{};
            TEST_EXPECT_TRUE(ctx, netBridge.UpdateInputs(inputs));
            TEST_EXPECT_TRUE(ctx, netBridge.DriverStationEnabled());
            TEST_EXPECT_TRUE(ctx, netBridge.Autonomous());
            TEST_EXPECT_TRUE(ctx, inputs.allianceStation == Control::AllianceStation::Blue2);
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[4].demand, 8.5, 1e-4);

            Control::SimOutputs outputs{};
            outputs.batteryTerminalVoltage = 12.15;
            outputs.rotorPositionsRot[4] = 42.25;
            netBridge.SendOutputs(outputs);

            uint8_t rxBuf[4096]{};
            sockaddr_in from{};
            int fromLen = sizeof(from);
            const int n = recvfrom(cliSock, reinterpret_cast<char*>(rxBuf), sizeof(rxBuf), 0,
                reinterpret_cast<sockaddr*>(&from), &fromLen);
            TEST_EXPECT_TRUE(ctx, n > 0);
            uint64_t fbSeq = 0;
            Bridge::Shared::FeedbackFrame fb{};
            TEST_EXPECT_TRUE(ctx, Bridge::NetHal::DecodeFeedbackPacket(rxBuf, static_cast<size_t>(std::max(0, n)), fbSeq, fb));
            TEST_EXPECT_NEAR(ctx, fb.batteryVoltage, 12.15, 1e-3);
            TEST_EXPECT_TRUE(ctx, fb.count >= 1u);
            closesocket(cliSock);
#endif
            netBridge.Stop();

            // 2. Phase 5 Bluetooth Xbox Gamepad -> Swerve + Mechanism SimInputs
            VR::VrGamepadState pad{};
            pad.connected = true;
            pad.leftY = 1.0f; // Full forward
            pad.leftTrigger = 0.8f;
            pad.rightTrigger = 1.0f;
            Control::SimOutputs out0{};
            Control::SimInputs in0{};
            VR::VrGamepadDriveConfig cfg{};
            VR::VrGamepadDriver::BuildSwerveSimInputs(pad, out0, cfg, 0.0, in0);
            TEST_EXPECT_TRUE(ctx, in0.robotEnabled);
            for (uint32_t m = 0; m < 4; ++m)
            {
                TEST_EXPECT_NEAR(ctx, in0.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand, cfg.maxDriveVolts, 0.05);
            }
            TEST_EXPECT_NEAR(ctx, in0.motorCommands[8].demand, 8.0, 0.05);
            TEST_EXPECT_NEAR(ctx, in0.motorCommands[9].demand, 11.5, 0.05);

            // Slow-mode scaling check
            pad.leftBumper = true;
            VR::VrGamepadDriver::BuildSwerveSimInputs(pad, out0, cfg, 0.0, in0);
            TEST_EXPECT_NEAR(ctx, in0.motorCommands[Robot::DeviceSlotMap::DriveSlot(0)].demand,
                cfg.maxDriveVolts * cfg.slowModeScale, 0.05);

            // X-lock check (zero drive voltage, non-zero steer targets)
            pad.buttonX = true;
            VR::VrGamepadDriver::BuildSwerveSimInputs(pad, out0, cfg, 0.0, in0);
            TEST_EXPECT_NEAR(ctx, in0.motorCommands[Robot::DeviceSlotMap::DriveSlot(0)].demand, 0.0, 1e-4);
            TEST_EXPECT_TRUE(ctx, std::abs(in0.motorCommands[Robot::DeviceSlotMap::SteerSlot(0)].demand) > 1.0);

            // Oculus Touch extended state fields sanity check
            VR::VrControllerState touchCtrl{};
            touchCtrl.active = true;
            touchCtrl.triggerValue = 0.85f;
            touchCtrl.triggerPressed = true;
            touchCtrl.gripValue = 0.90f;
            touchCtrl.gripPressed = true;
            touchCtrl.primaryButton = true;
            touchCtrl.secondaryButton = true;
            touchCtrl.thumbstickClick = true;
            touchCtrl.menuButton = true;
            touchCtrl.thumbstick = { 0.5f, -0.75f };
            TEST_EXPECT_TRUE(ctx, touchCtrl.active && touchCtrl.gripPressed && touchCtrl.primaryButton &&
                                  touchCtrl.secondaryButton && touchCtrl.thumbstickClick && touchCtrl.menuButton);
        }
    } // namespace

    void RunVrCoreTests(TestContext& ctx)
    {
        std::cout << "[Test] Running VrCoreTests...\n";
        TestStationAnchorAndWalking(ctx);
        TestAsymmetricProjectionAndHudRay(ctx);
        TestSharedShadowStereoGlRender(ctx);
        TestVrNetProtocolAndLoopback(ctx);
        TestPhase5NetworkHalBridgeAndGamepad(ctx);
    }
}
