/**
 * @file QuestMain.cpp
 * @brief Standalone Meta Quest NativeActivity entry point (Android ARM64, EGL 3.2, OpenXR).
 *
 * Supports BOTH Phase 4 and Phase 5 modes seamlessly:
 *  - Phase 4 (PC Host Sync): Auto-discovers FRCBananaSim --vr-host on LAN Wi-Fi, caches field & robot
 *    .glb assets via SHA-256 VrAssetCache, receives 90 Hz per-link transforms + DS/Match state, and
 *    renders the full Block 9 PBR/IBL/Shared-Shadow scene natively at 90/120 Hz via FRCBananaRender.
 *  - Phase 5 (On-Quest Local Physics): Runs Jolt Physics v5.6.0 (ARM64 NEON) + SimulationWorld directly
 *    on the Quest, accepts wireless robot code via NetworkHalBridge (UDP :3310, BANANASIM_NET_HOST) or
 *    HALSimWebSocketServer (:3300/wpilibws), and falls back to Android Bluetooth Xbox gamepad driving
 *    (VrGamepadDriver) for completely PC-free practice.
 */

#include <android/input.h>
#include <android/keycodes.h>
#include <android/log.h>
#include <android_native_app_glue.h>
#include <EGL/egl.h>
#include <GLES3/gl32.h>

#include "Bridge/SharedMemoryProtocol.h"
#include "Renderer/Renderer.h"
#include "Renderer/UI/CoachStationPanel.h"
#include "VR/VrAssetCache.h"
#include "VR/VrClientSession.h"
#include "VR/VrGamepadDriver.h"
#include "VR/VrHudSurface.h"
#include "VR/VrRemoteSceneBuilder.h"
#include "VR/VrSession.h"
#include "VR/VrStationRig.h"

#if FRCBANANASIM_QUEST_HAS_LOCAL_PHYSICS
    #include "Core/SimulationWorld.h"
    #include "Renderer/Scene/FieldVisualBuilder.h"
    #include "Renderer/Scene/RobotVisualBuilder.h"
    #include "Renderer/Systems/RenderSystem.h"
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, "BananaSimVR", __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "BananaSimVR", __VA_ARGS__)

namespace
{
    struct EglContextState
    {
        EGLDisplay display = EGL_NO_DISPLAY;
        EGLConfig config = nullptr;
        EGLContext context = EGL_NO_CONTEXT;
        EGLSurface surface = EGL_NO_SURFACE;

        bool Initialize()
        {
            display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
            if (display == EGL_NO_DISPLAY) return false;
            EGLint major = 0, minor = 0;
            if (!eglInitialize(display, &major, &minor)) return false;

            const EGLint cfgAttribs[] = {
                EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
                EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
                EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8,
                EGL_DEPTH_SIZE, 24,
                EGL_NONE
            };
            EGLint numCfg = 0;
            if (!eglChooseConfig(display, cfgAttribs, &config, 1, &numCfg) || numCfg < 1) return false;

            const EGLint ctxAttribs[] = { EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE };
            context = eglCreateContext(display, config, EGL_NO_CONTEXT, ctxAttribs);
            if (context == EGL_NO_CONTEXT) return false;

            const EGLint pbAttribs[] = { EGL_WIDTH, 16, EGL_HEIGHT, 16, EGL_NONE };
            surface = eglCreatePbufferSurface(display, config, pbAttribs);
            if (surface == EGL_NO_SURFACE) return false;

            return eglMakeCurrent(display, surface, surface, context) == EGL_TRUE;
        }

        void Shutdown()
        {
            if (display != EGL_NO_DISPLAY)
            {
                eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
                if (surface != EGL_NO_SURFACE) eglDestroySurface(display, surface);
                if (context != EGL_NO_CONTEXT) eglDestroyContext(display, context);
                eglTerminate(display);
            }
            display = EGL_NO_DISPLAY;
            context = EGL_NO_CONTEXT;
            surface = EGL_NO_SURFACE;
        }
    };

    // Bluetooth Xbox / Android Gamepad input handler -> FRCBananaSim::VR::VrGamepadState
    int32_t OnAndroidInputEvent(struct android_app* app, AInputEvent* event)
    {
        auto* pad = static_cast<FRCBananaSim::VR::VrGamepadState*>(app->userData);
        if (!pad || !event) return 0;

        const int32_t src = AInputEvent_getSource(event);
        const bool isGamepad = ((src & AINPUT_SOURCE_GAMEPAD) == AINPUT_SOURCE_GAMEPAD)
            || ((src & AINPUT_SOURCE_JOYSTICK) == AINPUT_SOURCE_JOYSTICK);
        if (!isGamepad) return 0;

        pad->connected = true;
        const int32_t type = AInputEvent_getType(event);
        if (type == AINPUT_EVENT_TYPE_MOTION)
        {
            pad->leftX = AMotionEvent_getAxisValue(event, AMOTION_EVENT_AXIS_X, 0);
            pad->leftY = -AMotionEvent_getAxisValue(event, AMOTION_EVENT_AXIS_Y, 0);
            pad->rightX = AMotionEvent_getAxisValue(event, AMOTION_EVENT_AXIS_Z, 0);
            pad->rightY = -AMotionEvent_getAxisValue(event, AMOTION_EVENT_AXIS_RZ, 0);
            pad->leftTrigger = std::max(
                AMotionEvent_getAxisValue(event, AMOTION_EVENT_AXIS_LTRIGGER, 0),
                AMotionEvent_getAxisValue(event, AMOTION_EVENT_AXIS_BRAKE, 0));
            pad->rightTrigger = std::max(
                AMotionEvent_getAxisValue(event, AMOTION_EVENT_AXIS_RTRIGGER, 0),
                AMotionEvent_getAxisValue(event, AMOTION_EVENT_AXIS_GAS, 0));
            return 1;
        }
        else if (type == AINPUT_EVENT_TYPE_KEY)
        {
            const bool down = (AKeyEvent_getAction(event) == AKEY_EVENT_ACTION_DOWN);
            switch (AKeyEvent_getKeyCode(event))
            {
            case AKEYCODE_BUTTON_A: pad->buttonA = down; return 1;
            case AKEYCODE_BUTTON_B: pad->buttonB = down; return 1;
            case AKEYCODE_BUTTON_X: pad->buttonX = down; return 1;
            case AKEYCODE_BUTTON_Y: pad->buttonY = down; return 1;
            case AKEYCODE_BUTTON_L1: pad->leftBumper = down; return 1;
            case AKEYCODE_BUTTON_R1: pad->rightBumper = down; return 1;
            default: break;
            }
        }
        return 0;
    }
} // namespace

void android_main(struct android_app* app)
{
    LOGI("FRCBananaSim Standalone Quest starting (Phase 4 PBR/GLB + Phase 5 Local Jolt/Wireless HALSim)...");

    FRCBananaSim::VR::VrGamepadState gamepad{};
    app->userData = &gamepad;
    app->onInputEvent = OnAndroidInputEvent;

    EglContextState egl{};
    if (!egl.Initialize())
    {
        LOGE("EGL 3.2 initialization failed");
        return;
    }

    FRCBananaSim::VR::VrSession vrSession;
    FRCBananaSim::VR::VrSessionInitDesc initDesc{};
    initDesc.appName = "FRCBananaSimQuest";
    initDesc.resolutionScale = 0.85f;
    initDesc.androidVm = app->activity->vm;
    initDesc.androidActivity = app->activity->clazz;
    initDesc.androidEglConfig = egl.config;

    if (!vrSession.Initialize(initDesc))
    {
        LOGE("OpenXR Initialize failed: %s", vrSession.GetLastError().c_str());
        egl.Shutdown();
        return;
    }

    // Full Block 9 GLES 3.2 Renderer attached to the active EGL context
    FRCBananaSim::Renderer::Renderer renderer(FRCBananaSim::Renderer::ExternalContext{});
    if (!renderer.IsValid())
    {
        LOGE("FRCBananaRender GLES 3.2 failed to initialize");
        vrSession.Shutdown();
        egl.Shutdown();
        return;
    }
    // Mobile VR performance default: Medium PBR tier with 2-cascade shared shadows
    renderer.GetRenderSettings().fidelityTier = FRCBananaSim::Renderer::RenderFidelityTier::Medium;

    FRCBananaSim::VR::VrHudSurface hudSurface;
    hudSurface.Initialize(initDesc.hudQuadWidth, initDesc.hudQuadHeight);

    const std::string dataRoot = (app->activity && app->activity->externalDataPath)
        ? std::string(app->activity->externalDataPath)
        : std::string("/sdcard/Android/data/com.frcbananasim.vr/files");
    const std::string assetCacheDir = dataRoot + "/cache";

    FRCBananaSim::VR::Net::VrClientSession netClient;
    FRCBananaSim::VR::Net::VrRemoteSceneBuilder remoteSceneBuilder;
    FRCBananaSim::Field::FieldManifest fieldManifest{};
    FRCBananaSim::VR::VrStageAnchor anchor =
        FRCBananaSim::VR::ComputeStationStageAnchor(fieldManifest, FRCBananaSim::Control::AllianceStation::Blue1, false);
    FRCBananaSim::VR::VrHudQuadTransform hudQuad = FRCBananaSim::VR::MakeDefaultDriverStationHudQuad();
    FRCBananaSim::VR::Net::WorldDeltaPacket latestDelta{};

    FRCBananaSim::Renderer::UI::VrCoachHudData hudData{};
    hudData.vrMode = FRCBananaSim::VR::VrPresentationMode::SoloFullHud;

#if FRCBANANASIM_QUEST_HAS_LOCAL_PHYSICS
    // Phase 5: Optional On-Quest local SimulationWorld (loads robot/field from externalDataPath/Resources)
    FRCBananaSim::Core::SimulationWorld localWorld;
    FRCBananaSim::Renderer::Systems::RenderSystem* localRenderSys = nullptr;
    bool localPhysicsReady = false;
    double localYawZeroRad = 0.0;
    double physicsAccumS = 0.0;
    {
        namespace fs = std::filesystem;
        const fs::path resDir = fs::path(dataRoot) / "Resources";
        const fs::path robotsDir = resDir / "Robots";
        if (fs::is_directory(robotsDir))
        {
            for (const auto& entry : fs::directory_iterator(robotsDir))
            {
                if (!entry.is_directory()) continue;
                if (fs::is_regular_file(entry.path() / "manifest.json") &&
                    fs::is_regular_file(entry.path() / "sidecar.json"))
                {
                    if (localWorld.Initialize(true, false, true, 4))
                    {
                        FRCBananaSim::Core::RobotSlotConfig cfg{};
                        cfg.enabled = true;
                        cfg.paths.manifestPath = (entry.path() / "manifest.json").string();
                        cfg.paths.sidecarPath = (entry.path() / "sidecar.json").string();
                        cfg.paths.materialsPath = (resDir / "Config" / "materials.json").string();
                        cfg.paths.displayName = entry.path().filename().string();
                        cfg.enableTransports = true;
                        cfg.enableWebSocket = true;   // :3300/wpilibws
                        cfg.enableNetworkHal = true;  // UDP :3310 wireless halsim_bananasim
                        std::string err;
                        if (localWorld.ConfigureRobotSlot(0, cfg, err))
                        {
                            localRenderSys = &localWorld.GetScene().AddSystem<FRCBananaSim::Renderer::Systems::RenderSystem>(
                                localWorld.GetScene(), renderer);
                            localPhysicsReady = true;
                            hudData.robotName = cfg.paths.displayName;
                            LOGI("Phase 5 Local Jolt Physics ready for '%s' (UDP :3310 + WS :3300 + Bluetooth Gamepad)",
                                cfg.paths.displayName.c_str());
                        }
                    }
                    break;
                }
            }
        }
    }
#endif

    FRCBananaSim::Renderer::UI::VrCoachHudActions hudActions{};
    hudActions.onStartMatch = [&]() {
        if (netClient.IsConnected())
            netClient.SendControl({ FRCBananaSim::VR::Net::ClientCommandKind::StartMatch, 0, 0.0f });
#if FRCBANANASIM_QUEST_HAS_LOCAL_PHYSICS
        else if (localPhysicsReady && localWorld.GetMatchController())
            localWorld.GetMatchController()->StartMatch();
#endif
    };
    hudActions.onStopMatch = [&]() {
        if (netClient.IsConnected())
            netClient.SendControl({ FRCBananaSim::VR::Net::ClientCommandKind::StopMatch, 0, 0.0f });
#if FRCBANANASIM_QUEST_HAS_LOCAL_PHYSICS
        else if (localPhysicsReady && localWorld.GetMatchController())
            localWorld.GetMatchController()->StopMatch();
#endif
    };
    hudActions.onResetField = [&]() {
        if (netClient.IsConnected())
            netClient.SendControl({ FRCBananaSim::VR::Net::ClientCommandKind::ResetField, 0, 0.0f });
#if FRCBANANASIM_QUEST_HAS_LOCAL_PHYSICS
        else if (localPhysicsReady && localWorld.GetMatchController())
            localWorld.GetMatchController()->ResetField();
#endif
    };
    hudActions.onClearScore = [&]() {
        if (netClient.IsConnected())
            netClient.SendControl({ FRCBananaSim::VR::Net::ClientCommandKind::ClearScore, 0, 0.0f });
#if FRCBANANASIM_QUEST_HAS_LOCAL_PHYSICS
        else if (localPhysicsReady && localWorld.GetMatchController())
            localWorld.GetMatchController()->ClearScore();
#endif
    };
    hudActions.onSpawnBall = [&]() {
        if (netClient.IsConnected())
            netClient.SendControl({ FRCBananaSim::VR::Net::ClientCommandKind::SpawnBall, 0, 0.0f });
#if FRCBANANASIM_QUEST_HAS_LOCAL_PHYSICS
        else if (localPhysicsReady)
            localWorld.SpawnFreeGamePiece(glm::vec3(0.0f, 0.4f, 1.2f), glm::vec3(0.0f));
#endif
    };
    hudActions.onSelectStation = [&](int idx) {
        if (netClient.IsConnected())
            netClient.SendControl({ FRCBananaSim::VR::Net::ClientCommandKind::SetAllianceStation,
                                    static_cast<uint8_t>(idx), 0.0f });
    };
    hudActions.onSetVrMode = [&](FRCBananaSim::VR::VrPresentationMode m) {
        hudData.vrMode = m;
        if (netClient.IsConnected())
            netClient.SendControl({ FRCBananaSim::VR::Net::ClientCommandKind::SetPresentationMode,
                                    static_cast<uint8_t>(m), 0.0f });
    };
    hudActions.onRecenterVr = [&]() {
        FRCBananaSim::VR::RecenterStageAnchor(anchor, vrSession.GetLastHeadPoseStage());
    };

    auto nextDiscover = std::chrono::steady_clock::now();
    auto lastFrameT = std::chrono::steady_clock::now();
    FRCBananaSim::Renderer::RenderFrameSubmission frameSubmission{};

    while (!app->destroyRequested)
    {
        int events = 0;
        android_poll_source* source = nullptr;
        while (ALooper_pollOnce(0, nullptr, &events, reinterpret_cast<void**>(&source)) >= 0)
        {
            if (source) source->process(app, source);
            if (app->destroyRequested) break;
        }
        if (app->destroyRequested) break;

        if (!vrSession.PollEvents()) break;

        const auto now = std::chrono::steady_clock::now();
        const float dt = std::clamp(std::chrono::duration<float>(now - lastFrameT).count(), 1e-4f, 0.05f);
        lastFrameT = now;

        // 1. Auto-discover PC FRCBananaSim Host (--vr-host) on LAN Wi-Fi
        if (!netClient.IsConnected() && now >= nextDiscover)
        {
            nextDiscover = now + std::chrono::seconds(2);
            FRCBananaSim::VR::Net::DiscoveredHost host{};
            if (FRCBananaSim::VR::Net::VrClientSession::DiscoverHost(host, FRCBananaSim::VR::Net::kDefaultUdpPort, 120))
            {
                LOGI("Discovered PC Host %s:%u (field=%s robot=%s)",
                    host.ip.c_str(), host.tcpPort, host.fieldName.c_str(), host.robotName.c_str());
                if (netClient.Connect(host.ip, FRCBananaSim::VR::Net::kDefaultUdpPort, host.tcpPort))
                {
                    const auto man = netClient.GetManifest();
                    std::unordered_map<std::string, std::string> localAssetPaths;
                    const auto syncRep = FRCBananaSim::VR::Net::VrAssetCache::SyncManifestAssets(
                        netClient, man, assetCacheDir, localAssetPaths);
                    LOGI("VrAssetCache synced: total=%zu hits=%zu downloaded=%zu failed=%zu",
                        syncRep.totalAssets, syncRep.cacheHits, syncRep.downloaded, syncRep.failed);

                    remoteSceneBuilder.ConfigureFromManifest(man, localAssetPaths);
                    fieldManifest.seasonName = man.fieldSeasonName;
                    fieldManifest.fieldLengthM = man.fieldLengthM;
                    fieldManifest.fieldWidthM = man.fieldWidthM;
                    fieldManifest.allianceStations.clear();
                    for (const auto& [k, v] : man.stations) fieldManifest.allianceStations[k] = v;
                    hudData.robotName = man.robotDisplayName;
                    hudData.fieldName = man.fieldSeasonName;
                    hudData.vrMode = man.presentationMode;
                    anchor = FRCBananaSim::VR::ComputeStationStageAnchor(
                        fieldManifest, static_cast<FRCBananaSim::Control::AllianceStation>(man.activeStation), false);
                }
            }
        }

        // 2. Step either PC-Host Sync (Phase 4) or On-Quest Local Jolt Physics (Phase 5)
        if (netClient.IsConnected() && netClient.GetLatestWorldDelta(latestDelta))
        {
            hudData.transportConnected = true;
            hudData.transportLabel = "PC Host LAN Sync (GLB)";
            hudData.dsEnabled = (latestDelta.dsFlags & FRCBananaSim::Bridge::Shared::kDsEnabled) != 0;
            hudData.dsAutonomous = (latestDelta.dsFlags & FRCBananaSim::Bridge::Shared::kDsAutonomous) != 0;
            hudData.dsTest = (latestDelta.dsFlags & FRCBananaSim::Bridge::Shared::kDsTest) != 0;
            hudData.dsEStopped = (latestDelta.dsFlags & FRCBananaSim::Bridge::Shared::kDsEStop) != 0;
            hudData.dsAttached = (latestDelta.dsFlags & FRCBananaSim::Bridge::Shared::kDsAttached) != 0;
            hudData.dsMatchTimeS = latestDelta.matchTimeS;
            hudData.matchElapsedS = latestDelta.matchElapsedS;
            hudData.matchPhase = latestDelta.matchPhase;
            hudData.blueScore = latestDelta.blueScore;
            hudData.redScore = latestDelta.redScore;
            hudData.batteryVoltage = latestDelta.batteryVoltage;
            hudData.busCurrentA = latestDelta.busCurrentA;
            hudData.brownedOut = latestDelta.brownedOut != 0;
            hudData.matchRunning = latestDelta.matchRunning != 0;
            hudData.hasMatchController = true;
            hudData.vrMode = (latestDelta.presentationMode == 0)
                ? FRCBananaSim::VR::VrPresentationMode::SoloFullHud
                : FRCBananaSim::VR::VrPresentationMode::CompetitionCoach;

            remoteSceneBuilder.BuildSubmission(latestDelta, frameSubmission);
        }
#if FRCBANANASIM_QUEST_HAS_LOCAL_PHYSICS
        else if (localPhysicsReady)
        {
            auto* slot0 = localWorld.GetSlot(0);
            const bool netHalLive = slot0 && slot0->netHalBridge && slot0->netHalBridge->IsClientConnected();
            const bool wsLive = slot0 && slot0->wsServer && slot0->wsServer->IsClientConnected();
            if (!netHalLive && !wsLive && gamepad.connected && slot0)
            {
                if (gamepad.buttonY) localYawZeroRad = slot0->outputs.gyroYaw;
                FRCBananaSim::Control::SimInputs padIn{};
                FRCBananaSim::VR::VrGamepadDriver::BuildSwerveSimInputs(
                    gamepad, slot0->outputs, FRCBananaSim::VR::VrGamepadDriveConfig{}, localYawZeroRad, padIn);
                localWorld.SetSlotDirectInputs(0, padIn);
                hudData.transportConnected = true;
                hudData.transportLabel = "Bluetooth Xbox (Offline Jolt)";
                hudData.dsEnabled = true;
            }
            else if (slot0)
            {
                localWorld.ClearSlotDirectInputs(0);
                hudData.transportConnected = netHalLive || wsLive;
                hudData.transportLabel = netHalLive ? "Wireless HALSim UDP :3310"
                    : (wsLive ? "HALSim WebSocket :3300" : "Waiting for PC Host / Laptop / Gamepad");
                hudData.dsEnabled = slot0->lastTransportState.robotEnabled;
                hudData.dsAutonomous = slot0->lastTransportState.autonomous;
                hudData.dsEStopped = slot0->lastTransportState.eStopped;
            }

            physicsAccumS += dt;
            int steps = 0;
            constexpr double kOuterDt = 1.0 / 200.0;
            while (physicsAccumS >= kOuterDt && steps < 6)
            {
                physicsAccumS -= kOuterDt;
                localWorld.Step(kOuterDt);
                ++steps;
            }
            if (slot0)
            {
                hudData.batteryVoltage = slot0->outputs.batteryTerminalVoltage;
                hudData.busCurrentA = slot0->outputs.totalBusCurrent;
                hudData.brownedOut = slot0->outputs.isBrownedOut;
            }
            if (localRenderSys)
            {
                localRenderSys->BuildSubmission(frameSubmission);
            }
        }
#endif

        // 3. OpenXR Stereo Render Pass (Shared Cyclopean Shadows + Dual Eyes + Optional Solo HUD Quad)
        if (!vrSession.IsSessionRunning() || !vrSession.WaitAndBeginFrame()) continue;

        bool submitHud = false;
        if (vrSession.ShouldRenderFrame())
        {
            std::array<FRCBananaSim::VR::VrEyeView, 2> eyes{};
            glm::mat4 cycView{ 1.0f };
            float uFov = 100.0f, uAspect = 1.15f;
            if (vrSession.LocateViewsAndControllers(anchor, 0.05f, 250.0f, eyes, cycView, uFov, uAspect))
            {
                const auto& rCtrl = vrSession.GetRightController();
                if (rCtrl.recenterJustPressed)
                {
                    FRCBananaSim::VR::RecenterStageAnchor(anchor, vrSession.GetLastHeadPoseStage());
                }
                if (rCtrl.modeToggleJustPressed)
                {
                    hudActions.onSetVrMode(
                        hudData.vrMode == FRCBananaSim::VR::VrPresentationMode::SoloFullHud
                            ? FRCBananaSim::VR::VrPresentationMode::CompetitionCoach
                            : FRCBananaSim::VR::VrPresentationMode::SoloFullHud);
                }

                renderer.PrepareSharedShadowPass(frameSubmission, cycView, uFov, uAspect, 0.05f);

                for (int eye = 0; eye < 2; ++eye)
                {
                    uint32_t fbo = 0; int w = 0, h = 0; bool srgb = true;
                    if (!vrSession.AcquireEyeSwapchainFbo(eye, fbo, w, h, srgb)) continue;

                    FRCBananaSim::Renderer::ExternalViewRenderDesc desc{};
                    desc.targetFbo = fbo;
                    desc.width = w;
                    desc.height = h;
                    desc.viewMat = eyes[eye].viewMat;
                    desc.projMat = eyes[eye].projMat;
                    desc.cameraPos = eyes[eye].eyePosWorld;
                    desc.fovDeg = uFov;
                    desc.nearPlane = 0.05f;
                    desc.updateShadows = false;
                    desc.sampleShadows = true;
                    desc.targetIsSrgb = srgb;
                    desc.blitDepthToTarget = true;
                    renderer.RenderExternalView(eye == 0 ? "quest_eye_0" : "quest_eye_1", desc, frameSubmission);
                    vrSession.ReleaseEyeSwapchain(eye);
                }

                // Competition Realism Coach mode omits HUD quad completely -> zero HUD in Quest headset!
                if (hudData.vrMode == FRCBananaSim::VR::VrPresentationMode::SoloFullHud && hudSurface.IsInitialized())
                {
                    uint32_t hudFbo = 0; int hw = 0, hh = 0;
                    if (vrSession.AcquireHudQuadFbo(hudFbo, hw, hh))
                    {
                        hudSurface.RenderHudQuad(hudFbo, hw, hh, dt, rCtrl, hudQuad, [&]()
                        {
                            FRCBananaSim::Renderer::UI::DrawVrSoloQuadHud(hudData, hudActions);
                        });
                        vrSession.ReleaseHudQuad();
                        submitHud = true;
                    }
                }
            }
        }
        vrSession.EndFrame(submitHud, hudQuad);
    }

    netClient.Disconnect();
#if FRCBANANASIM_QUEST_HAS_LOCAL_PHYSICS
    if (localPhysicsReady) localWorld.Shutdown();
#endif
    hudSurface.Shutdown();
    vrSession.Shutdown();
    egl.Shutdown();
}
