#include "Game/GameApp.h"
#include "Game/AnalyticalLimelight.h"
#include "Game/GameCameras.h"
#include "Game/GameInput.h"
#include "Game/GameMenus.h"
#include "Game/Hud.h"
#include "Game/MatchFlow.h"
#include "Game/RobotLogic/AutoAim.h"
#include "Game/RobotLogic/DriveModule.h"
#include "Game/RobotLogic/IntakeModule.h"
#include "Game/RobotLogic/ShooterModule.h"
#include "Game/RobotLogic/TurretModule.h"
#include "Core/Engine.h"
#include "Core/SimulationWorld.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Field/FieldLoader.h"
#include "Field/FieldSchema.h"
#include "Physics/Components/JointComponent.h"
#include "Playground/RobotSession.h"
#include "Renderer/Components/MeshComponent.h"
#include "Renderer/Renderer.h"
#include "Renderer/Scene/FieldVisualBuilder.h"
#include "Renderer/Scene/RobotVisualBuilder.h"
#include "Renderer/Systems/RenderSystem.h"
#include "Robot/LinkFrame.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryManager.h"
#include "Utils/Log.h"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <imgui/imgui.h>
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace FRCBananaSim::Game
{
    namespace
    {
        std::string Lower(std::string s)
        {
            std::transform(s.begin(), s.end(), s.begin(),
                [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
            return s;
        }
        bool Contains(const std::string& haystack, const char* needle)
        {
            return Lower(haystack).find(needle) != std::string::npos;
        }

        // Bind one sidecar mechanism to its plant slot/limits/gear.
        // Sidecar + assembled plant are the single source; nothing about
        // the mechanism is re-typed in game code.
        RobotLogic::MechanismBinding BindMechanism(
            Core::ECS::Core::Scene& scene, Core::RobotSlot& slot,
            const Robot::Schema::MechanismConfig& cfg)
        {
            RobotLogic::MechanismBinding b;
            b.name = cfg.name;
            b.gearRatio = cfg.gearRatio > 0.0 ? cfg.gearRatio : 1.0;
            b.rollerRadiusM = cfg.rollerRadiusM;
            for (const auto& roller : slot.loadedSidecar.rollers)
            {
                if (roller.mechanism == cfg.name)
                    b.rollerRadiusM = std::max(b.rollerRadiusM, roller.radiusM);
            }
            auto it = slot.robot.mechanismEntities.find(cfg.name);
            if (it == slot.robot.mechanismEntities.end()) return b;
            const auto entity = it->second;
            using namespace Robot::Mechanisms::Components;
            if (auto* arm = scene.GetComponent<ArmComponent>(entity))
            {
                b.present = true;
                b.gearRatio = arm->gearRatio > 0.0 ? arm->gearRatio : b.gearRatio;
                b.isServo = arm->actuatorType == ActuatorType::Servo ||
                            cfg.actuatorType == "servo";
                b.pwmChannel = arm->pwmChannel;
                b.servoTravelDeg = cfg.servo.travelRangeDeg > 1.0
                    ? cfg.servo.travelRangeDeg : 300.0;
                b.motorSlot = arm->GetPrimaryMotorSlot();
                if (arm->jointEntity != Core::ECS::Core::invalidEntity)
                {
                    if (auto* jc = scene.GetComponent<
                            Physics::Components::JointComponent>(arm->jointEntity))
                    {
                        b.hasLimits = jc->hasLimits;
                        b.minJointRad = jc->minLimit;
                        b.maxJointRad = jc->maxLimit;
                    }
                }
                if (!b.hasLimits)
                {
                    // Fall back to the sidecar joint override limits.
                    if (const auto* ov =
                            slot.loadedSidecar.FindJointOverride(cfg.targetJoint))
                    {
                        if (ov->hasLimits)
                        {
                            b.hasLimits = true;
                            const double scale = ov->unit == "deg"
                                ? RobotLogic::kPi / 180.0 : 1.0;
                            b.minJointRad = ov->lower * scale;
                            b.maxJointRad = ov->upper * scale;
                        }
                    }
                }
            }
            else if (auto* fw = scene.GetComponent<FlywheelComponent>(entity))
            {
                b.present = true;
                b.gearRatio = fw->gearRatio > 0.0 ? fw->gearRatio : b.gearRatio;
                b.motorSlot = fw->GetPrimaryMotorSlot();
                if (b.rollerRadiusM <= 0.0) b.rollerRadiusM = fw->rollerRadiusM;
            }
            return b;
        }
    }

    int RunGame(int argc, char* argv[])
    {
        // Zero setup: same robot discovery as Main (baked bundle layout
        // resolves through Resources/ next to the exe).
        const auto robotSelection = Session::ResolveRobotSelection(argc, argv);
        if (robotSelection.helpRequested)
        {
            std::cout << Session::RobotSelectionUsage();
            return 0;
        }
        if (!robotSelection.ok)
        {
            std::cerr << robotSelection.error;
            return 2;
        }
        Telemetry::TelemetryManager::Get().Initialize();
        Telemetry::TelemetryManager::Get().SetMode(Telemetry::TelemetryMode::Minimal);

        Renderer::Renderer renderer(1600, 900, "BananaGame");
        if (!renderer.IsValid())
        {
            SIM_LOG_FATAL("Failed to initialize renderer");
            return -1;
        }

        Core::SimulationWorld world;
        if (!world.Initialize(true))
        {
            SIM_LOG_FATAL("Failed to initialize SimulationWorld");
            return -1;
        }
        auto& scene = world.GetScene();
        auto renderSystem = std::make_unique<Renderer::Systems::RenderSystem>(scene, renderer);
        auto* renderSystemPtr = renderSystem.get();
        scene.AddSystem(std::move(renderSystem));
        // Indicator-light faces are submitted per frame (like Main).
        std::vector<Renderer::SceneTriangleBatch> sceneExtraTriangles;
        renderSystemPtr->SetExtraTriangles(&sceneExtraTriangles);

        const std::filesystem::path robotDir =
            std::filesystem::path(robotSelection.paths.manifestPath).parent_path();
        Renderer::RobotVisualSets robotVisuals;
        std::vector<Renderer::RollerVisualBinding> rollerVisuals;
        world.onRobotAssembled = [&](uint32_t slotIdx, Robot::AssembledRobot& assembled)
        {
            if (slotIdx != 0) return;
            Renderer::BuildAutoVisualsForRobot(scene, assembled, robotDir, false,
                renderer.GetRenderSettings().smartPbr.renderRobotGlbMeshes,
                renderer.GetRenderSettings().smartPbr.renderBumpersOnGlb,
                robotVisuals, rollerVisuals);
        };

        Core::RobotSlotConfig slotConfig;
        slotConfig.enabled = true;
        // Blue alliance, station 2 (alliance pick default). This is
        // also what makes ScoringEngine credit RobotInZone zones to
        // Blue and resolves the station start pose on field load.
        slotConfig.allianceStation = Control::AllianceStation::Blue2;
        slotConfig.paths = robotSelection.paths;
        slotConfig.hasExplicitStartPose = false;
        slotConfig.enableTransports = false; // game drives the plant directly
        std::string slotError;
        if (!world.ConfigureRobotSlot(0, slotConfig, slotError))
        {
            SIM_LOG_FATAL("Failed to assemble robot: " << slotError);
            return -1;
        }
        auto* slot = world.GetSlot(0);

        // Baked field pack: first pack found under Resources (bundle or repo).
        std::vector<Core::ECS::Core::Entity> fieldVisuals;
        std::vector<std::pair<Core::ECS::Core::Entity, int>> fieldIndicators;
        bool hasFieldGlb = false;
        std::string fieldStatus = "no field pack found";
        std::filesystem::path fieldPackDir;
        for (const char* root : { "Resources", "FRCBananaSim/Resources",
                                  "../FRCBananaSim/Resources", "../../FRCBananaSim/Resources" })
        {
            auto packs = Field::ListFieldPacks(root);
            if (packs.empty()) continue;
            auto pack = std::filesystem::path(root) / "Fields" / packs[0];
            std::string err;
            if (world.LoadFieldFromFile((pack / "field.json").string(), err))
            {
                fieldStatus = packs[0];
                fieldPackDir = pack;
                Renderer::BuildFieldVisuals(scene, renderer, world.GetFieldManifest(),
                    pack, false, fieldVisuals, hasFieldGlb, fieldIndicators);
            }
            else fieldStatus = err;
            break;
        }
        const auto& fieldManifest = world.GetFieldManifest();
        const double fieldLengthM = fieldManifest.fieldLengthM > 0.0
            ? fieldManifest.fieldLengthM : 16.54;
        const double fieldWidthM = fieldManifest.fieldWidthM > 0.0
            ? fieldManifest.fieldWidthM : 8.21;

        // ---- Phase 2: robot logic modules bound from the sidecar ----
        RobotLogic::IntakeModule intake;
        RobotLogic::ShooterModule shooter;
        RobotLogic::TurretModule turret;
        RobotLogic::AutoAim autoAim;
        std::string mechStatus;
        for (const auto& cfg : slot->loadedSidecar.mechanisms)
        {
            auto binding = BindMechanism(scene, *slot, cfg);
            if (!binding.present) continue;
            const std::string role = Lower(cfg.role);
            if (role == "turret" && !turret.turret.present)
            {
                turret.turret = binding;
                mechStatus += " turret:" + cfg.name;
            }
            else if (Contains(cfg.name, "hood") && !shooter.hood.present)
            {
                shooter.hood = binding;
                mechStatus += " hood:" + cfg.name;
            }
            else if (role == "flywheel" && !shooter.flywheel.present)
            {
                shooter.flywheel = binding;
                mechStatus += " flywheel:" + cfg.name;
            }
            else if ((Contains(cfg.name, "intake") &&
                      Contains(cfg.name, "pivot")) || role == "four_bar")
            {
                if (!intake.pivot.present)
                {
                    intake.pivot = binding;
                    mechStatus += " pivot:" + cfg.name;
                }
            }
            else if (role == "intake")
            {
                if (Contains(cfg.name, "funnel") ||
                    Contains(cfg.name, "basket"))
                {
                    shooter.feedRollers.push_back(binding);
                    mechStatus += " feed:" + cfg.name;
                }
                else
                {
                    intake.rollers.push_back(binding);
                    mechStatus += " intake:" + cfg.name;
                }
            }
        }
        // Robot with no distinct feed rollers: the intake roller doubles
        // as the feed (modules leave idle demands untouched, so they do
        // not fight over the shared slot).
        if (shooter.feedRollers.empty() && !intake.rollers.empty())
            shooter.feedRollers = intake.rollers;
        if (mechStatus.empty()) mechStatus = " (none bound)";

        // Hood travel + turret stops come from the plant bindings.
        if (shooter.hood.present && shooter.hood.hasLimits)
        {
            autoAim.config.hoodMinJointRad = shooter.hood.minJointRad;
            autoAim.config.hoodMaxJointRad = shooter.hood.maxJointRad;
        }
        autoAim.config.hasTurret = turret.turret.present;
        autoAim.config.turretMinAzimuthRad = turret.MinAzimuthRad();
        autoAim.config.turretMaxAzimuthRad = turret.MaxAzimuthRad();

        // Hub target: blue alliance hub scoring zone from the field pack
        // (blue alliance is the default; no alliance pick yet).
        bool hasHub = false;
        RobotLogic::Vec3 hubTarget;
        for (const auto& zone : fieldManifest.scoringZones)
        {
            if (!Contains(zone.alliance, "blue")) continue;
            if (zone.type != "PieceEntersZone") continue;
            const bool isHub = Contains(zone.id, "hub") ||
                               Contains(zone.name, "hub");
            if (isHub || !hasHub)
            {
                hubTarget = { zone.centerM.x, zone.centerM.y, zone.centerM.z };
                hasHub = true;
                if (isHub) break;
            }
        }
        // Ball size/mass from the field pack piece type when declared.
        if (!fieldManifest.pieceTypes.empty())
        {
            const auto& piece = fieldManifest.pieceTypes[0];
            const double diameter = piece.EffectiveSizeM().z;
            if (diameter > 0.01) autoAim.config.ballRadiusM = diameter * 0.5;
            if (piece.massKg > 0.01) autoAim.config.ballMassKg = piece.massKg;
        }

        // Analytical Limelight: sidecar camera (prefer limelight-main),
        // AprilTags from the field pack. No rendering, no NT.
        AnalyticalLimelight limelight;
        std::string cameraStatus = "no camera in sidecar (default mount estimate)";
        {
            const Robot::Schema::RobotCameraConfig* chosen = nullptr;
            for (const auto& cam : slot->loadedSidecar.cameras)
            {
                if (!cam.enabled) continue;
                if (cam.name == "limelight-main") { chosen = &cam; break; }
                if (!chosen && cam.cameraKind == "limelight_hw") chosen = &cam;
                if (!chosen) chosen = &cam;
            }
            if (chosen)
            {
                auto& c = limelight.config;
                c.mountOffsetRobotM = { chosen->mountOffsetM.x,
                                        chosen->mountOffsetM.y,
                                        chosen->mountOffsetM.z };
                const glm::dvec3 fwd = glm::normalize(chosen->mountRotationQuat) *
                                       glm::dvec3(1.0, 0.0, 0.0);
                c.mountYawRad = std::atan2(fwd.y, fwd.x);
                c.mountPitchRad = std::asin(std::clamp(fwd.z, -1.0, 1.0));
                c.horizontalFovDeg = chosen->intrinsics.horizontalFovDeg;
                c.verticalFovDeg = chosen->intrinsics.verticalFovDeg;
                c.frameRateHz = chosen->targetFps > 1.0 ? chosen->targetFps : 90.0;
                // Latency from sidecar optics config (not measured).
                c.latencyS = (chosen->optics.extraPipelineDelayMs +
                              chosen->optics.exposureTimeMs) / 1000.0;
                c.latencyJitterS = chosen->optics.latencyJitterMs / 1000.0;
                cameraStatus = chosen->name;
            }
            if (!fieldPackDir.empty())
            {
                const std::string layoutName = fieldManifest.aprilTagLayout.empty()
                    ? "apriltags.json" : fieldManifest.aprilTagLayout;
                Field::AprilTagLayout layout;
                std::string tagErr;
                if (Field::LoadAprilTagLayout(fieldPackDir / layoutName,
                                              layout, tagErr))
                {
                    for (const auto& tag : layout.tags)
                    {
                        limelight.tags.push_back(AnalyticalTag{
                            tag.id, { tag.pos.x, tag.pos.y, tag.pos.z },
                            tag.yawDeg });
                    }
                }
            }
        }

        auto robotEnginePos = [&]() -> glm::vec3
        {
            if (auto* ct = scene.GetComponent<
                    Core::ECS::Components::TransformComponent>(
                    slot->robot.chassisEntity))
                return ct->position;
            return glm::vec3(0.0f);
        };

        // GameCameras owns the renderer camera (orbit representation);
        // keyboard/mouse camera control stays off so WASD/Tab/scroll
        // never fight the game cameras.
        auto& camera = renderer.GetCamera();
        camera.SetMode(Renderer::Camera::Mode::Orbit);
        camera.SetKeyboardMovementEnabled(false);
        GameCameras cameras;
        cameras.Configure(fieldManifest);
        cameras.Snap(robotEnginePos());

        // Robot start pose: Blue2 station pose when the pack defines
        // one, else the clearance-checked spawn SimulationWorld
        // resolved on field load (seeded into PracticePose).
        Field::PoseConfig startPose;
        if (auto* matchCtl = world.GetMatchController())
            startPose = matchCtl->PracticePose();
        if (auto it = fieldManifest.allianceStations.find("Blue2");
            it != fieldManifest.allianceStations.end() &&
            it->second.hasStartPose)
        {
            startPose.xM = it->second.xM;
            startPose.yM = it->second.yM;
            startPose.headingDeg = it->second.headingDeg;
        }

        enum class State { Menu, Countdown, Playing, Paused, Results };
        enum class MenuPage { Main, Controls, Quality };
        State state = State::Menu;
        MenuPage menuPage = MenuPage::Main;
        GameInput input;
        RobotLogic::DriveModule drive;
        GameActions actions;
        bool quit = false;
        bool showDebug = false; // F3 overlay, off by default
        MatchFlow::Countdown countdown;

        // Quality = renderer fidelity tier, in-memory only (never
        // writes the user's render_profiles.json).
        int qualityIndex = 2;
        switch (renderer.GetRenderSettings().fidelityTier)
        {
        case Renderer::RenderFidelityTier::LowLegacy: qualityIndex = 0; break;
        case Renderer::RenderFidelityTier::Medium: qualityIndex = 1; break;
        case Renderer::RenderFidelityTier::High: qualityIndex = 2; break;
        case Renderer::RenderFidelityTier::Ultra: qualityIndex = 3; break;
        default: qualityIndex = 2; break;
        }
        auto applyQuality = [&](int index)
        {
            static constexpr Renderer::RenderFidelityTier kTiers[4] = {
                Renderer::RenderFidelityTier::LowLegacy,
                Renderer::RenderFidelityTier::Medium,
                Renderer::RenderFidelityTier::High,
                Renderer::RenderFidelityTier::Ultra };
            qualityIndex = std::clamp(index, 0, 3);
            auto profile = renderer.GetRenderSettings();
            profile.fidelityTier = kTiers[qualityIndex];
            renderer.ApplyRenderSettings(profile);
        };

        // Phase 2 runtime state (debug overlay + solve cache;
        // AutoAim's numeric solve runs at 25 Hz, not every 200 Hz
        // plant step).
        double simTimeS = 0.0;
        double nextSolveS = 0.0;
        AnalyticalLimelight::Estimate estimate;
        RobotLogic::AutoAim::Solution solution;
        double holdTurretAzimuthRad = 0.0;

        auto resetMatch = [&]()
        {
            if (world.HasFieldManifest())
                world.TeleportRobot(0,
                    glm::dvec3(startPose.xM, startPose.yM, 0.002),
                    glm::radians(startPose.headingDeg), true);
            // ResetFieldPieces only: ClearAllGamePieces destroys the
            // managed piece entities and the reset cannot respawn
            // them, which would delete every field ball on restart.
            world.ResetFieldPieces();
            if (auto* matchCtl = world.GetMatchController())
            {
                matchCtl->ClearScore();
                // Start+Stop: mode Match with the clock at 0 and
                // stopped; the countdown end calls StartMatch again.
                matchCtl->StartMatch();
                matchCtl->StopMatch();
            }
            limelight.Reset();
            estimate = AnalyticalLimelight::Estimate{};
            solution = RobotLogic::AutoAim::Solution{};
            holdTurretAzimuthRad = 0.0;
            nextSolveS = simTimeS;
            cameras.Snap(robotEnginePos());
        };
        auto startCountdown = [&]()
        {
            resetMatch();
            menuPage = MenuPage::Main;
            countdown.Start(3.0);
            state = State::Countdown;
        };

        Core::Engine engine(Session::kOuterStepHz, 0.0);
        engine.SetFixedUpdateCallback([&](double dt)
        {
            if (state != State::Playing) return;
            // Match clock/phase/scoring advance inside world.Step
            // (MatchController + ScoringEngine); the game only gates
            // driver input and stops stepping at the buzzer.
            auto* matchCtl = world.GetMatchController();
            const double matchElapsedS =
                matchCtl ? matchCtl->MatchElapsedS() : 0.0;
            if (matchCtl && MatchFlow::IsFinished(
                    fieldManifest.matchTiming, matchElapsedS))
                return; // Update callback moves to Results
            const bool driverAllowed = !matchCtl ||
                MatchFlow::DriverControlAllowed(
                    fieldManifest.matchTiming, matchElapsedS);
            GameActions effective = actions;
            if (!driverAllowed)
            {
                // Auto: sit still (zero demands, mechanisms idle).
                effective.driveForward = 0.0;
                effective.driveLeft = 0.0;
                effective.rotate = 0.0;
                effective.intake = false;
                effective.shoot = false;
                effective.liftIntake = false;
            }
            simTimeS += dt;
            Control::SimInputs inputs{};
            inputs.robotEnabled = true;
            inputs.isAutonomous = matchCtl && MatchFlow::IsAutonomous(
                fieldManifest.matchTiming, matchElapsedS);
            inputs.dsAttached = true;
            inputs.allianceStation = Control::AllianceStation::Blue2;
            // Per-slot current limits from the sidecar (same seeding
            // Playground/Main do before driving the plant directly).
            if (slot->robot.dispatcher)
                slot->robot.dispatcher->SeedInputLimits(inputs);
            drive.Apply(effective, slot->outputs.gyroYaw, slot->loadedSidecar,
                        slot->outputs, inputs);

            // True pose/velocity from the plant (engine -> NWU).
            const auto chassisWorld = Robot::LinkFrame::GetWorld(
                scene, slot->robot.chassisEntity, &world.GetJoltContext());
            const glm::dvec3 robotPosNwu = Field::FieldCoords::EngineToWpiNwu(
                glm::dvec3(chassisWorld.position), fieldLengthM, fieldWidthM);
            const RobotLogic::Vec3 chassisVelNwu{
                chassisWorld.linearVelocity.z,
                chassisWorld.linearVelocity.x,
                chassisWorld.linearVelocity.y };
            estimate = limelight.Update(simTimeS,
                RobotLogic::Vec3{ robotPosNwu.x, robotPosNwu.y, 0.0 },
                slot->outputs.gyroYaw);

            if (simTimeS >= nextSolveS)
            {
                nextSolveS = simTimeS + 0.04; // 25 Hz aim solve
                RobotLogic::AutoAim::Input aimIn;
                aimIn.robotPosNwu = estimate.botposeNwu;
                aimIn.robotYawRad = estimate.botposeYawRad;
                // Chassis velocity stands in for odometry velocity
                // (estimate: no odometry noise modeled in the game).
                aimIn.chassisVelNwu = chassisVelNwu;
                aimIn.targetNwu = hubTarget;
                aimIn.hasBotpose = estimate.valid && hasHub;
                solution = autoAim.Solve(aimIn);
                if (solution.valid)
                    holdTurretAzimuthRad = solution.turretAzimuthRad;
            }

            // Shift = intake, E = lift, Space = aim + spin up + feed
            // when every interlock is green.
            intake.Apply(effective.intake && !effective.shoot,
                         effective.liftIntake && !effective.shoot,
                         slot->outputs, inputs);
            turret.Apply(holdTurretAzimuthRad, slot->outputs, inputs);
            RobotLogic::ShooterModule::Command shootCmd;
            shootCmd.spinUp = effective.shoot;
            shootCmd.feedRequested = effective.shoot;
            shootCmd.turretOnTarget = solution.valid &&
                solution.turretInRange && turret.GetStatus().onTarget;
            // Spin up toward the solved speed; without a solution use a
            // mid-range estimate so the flywheel is ready when aim locks.
            shootCmd.targetExitSpeedMps = solution.valid
                ? solution.exitSpeedMps : 8.0;
            shootCmd.targetHoodJointRad = solution.valid
                ? solution.hoodJointRad
                : 0.5 * (autoAim.config.hoodMinJointRad +
                         autoAim.config.hoodMaxJointRad);
            shooter.Apply(shootCmd, dt, slot->outputs, inputs);

            world.SetSlotDirectInputs(0, inputs);
            world.Step(dt);
        });
        engine.SetUpdateCallback([&](double dt)
        {
            if (renderer.ShouldClose() || quit) { engine.RequestExit(); return; }
            actions = input.Poll(renderer.GetInput(), renderer.GetWindow());
            if (actions.toggleDriveFrame) drive.fieldCentric = !drive.fieldCentric;
            if (actions.toggleDebug) showDebug = !showDebug;
            if (actions.cameraSelect >= 0)
                cameras.Select(static_cast<GameCameraMode>(actions.cameraSelect));
            if (actions.cycleCamera != 0) cameras.Cycle(actions.cycleCamera);

            if (actions.pause && state == State::Playing)
            {
                state = State::Paused;
                menuPage = MenuPage::Main;
            }
            else if (actions.pause && state == State::Paused &&
                     menuPage == MenuPage::Main)
                state = State::Playing;
            else if (actions.pause && menuPage != MenuPage::Main &&
                     (state == State::Menu || state == State::Paused))
                menuPage = MenuPage::Main;

            if (actions.restart && state != State::Menu) startCountdown();
            if (actions.confirm)
            {
                if (menuPage != MenuPage::Main &&
                    (state == State::Menu || state == State::Paused))
                    menuPage = MenuPage::Main;
                else if (state == State::Menu) startCountdown();
                else if (state == State::Paused) state = State::Playing;
                else if (state == State::Results) startCountdown();
            }

            // Countdown ticks on frame time with the world and the
            // match clock frozen; at zero the match clock starts.
            if (state == State::Countdown && countdown.Update(dt))
            {
                if (auto* matchCtl = world.GetMatchController())
                    matchCtl->StartMatch();
                state = State::Playing;
            }
            if (state == State::Playing)
            {
                if (auto* matchCtl = world.GetMatchController();
                    matchCtl && MatchFlow::IsFinished(
                        fieldManifest.matchTiming,
                        matchCtl->MatchElapsedS()))
                {
                    matchCtl->StopMatch();
                    state = State::Results;
                }
            }

            // Camera pose is applied before BeginFrame, whose
            // ProcessInput derives the eye from the orbit pose.
            const GameCameraPose pose = cameras.Update(dt, robotEnginePos());
            camera.orbitTarget = pose.orbitTarget;
            camera.yawDegrees = pose.yawDeg;
            camera.pitchDegrees = pose.pitchDeg;
            camera.orbitDistance = pose.distanceM;
            camera.fovDegrees = pose.fovDeg;
            drive.fieldReferenceYawRad = cameras.FacingHeadingRad();
        });
        engine.SetRenderCallback([&](double)
        {
            if (renderer.ShouldClose()) return;
            if (slot->robot.flywheelSystem) slot->robot.flywheelSystem->RenderUpdate();
            if (slot->robot.swerveSystem) slot->robot.swerveSystem->RenderUpdate();
            // Indicator lights: bright while the bound zone/segment
            // is active per the timeline, flashing before a shift
            // ends, dim otherwise (ScoringEngine::IndicatorLit,
            // same as Main). Box lights recolor their mesh; picked
            // faces are submitted as extra triangles each frame.
            auto* matchCtl = world.GetMatchController();
            const double matchElapsedS =
                matchCtl ? matchCtl->MatchElapsedS() : 0.0;
            const double displayMatchS =
                (state == State::Menu || state == State::Countdown)
                    ? 0.0 : matchElapsedS;
            renderer.SyncAllianceState("Blue", displayMatchS);
            sceneExtraTriangles.clear();
            for (const auto& light : fieldManifest.indicatorLights)
            {
                if (!light.enabled || light.faceTrianglesM.empty()) continue;
                const bool lit = !matchCtl ||
                    matchCtl->Scoring().IndicatorLit(light, displayMatchS);
                const glm::vec3 base = light.alliance == "Red"
                    ? glm::vec3(1.0f, 0.15f, 0.15f)
                    : glm::vec3(0.15f, 0.35f, 1.0f);
                Renderer::SceneTriangleBatch batch;
                batch.color = lit ? base : base * 0.12f;
                batch.positions.reserve(light.faceTrianglesM.size());
                for (const auto& v : light.faceTrianglesM)
                {
                    const auto e = Field::FieldCoords::WpiNwuToEngine(
                        v, fieldLengthM, fieldWidthM);
                    batch.positions.push_back(
                        { static_cast<float>(e.x),
                          static_cast<float>(e.y) + 0.002f,
                          static_cast<float>(e.z) });
                }
                sceneExtraTriangles.push_back(std::move(batch));
            }
            for (auto& [entity, index] : fieldIndicators)
            {
                if (index < 0 ||
                    index >= static_cast<int>(
                        fieldManifest.indicatorLights.size()))
                    continue;
                auto* mesh = scene.GetComponent<
                    Renderer::Components::MeshComponent>(entity);
                if (!mesh) continue;
                const auto& light = fieldManifest.indicatorLights[index];
                const bool lit = !matchCtl ||
                    matchCtl->Scoring().IndicatorLit(light, displayMatchS);
                const glm::vec3 base = light.alliance == "Red"
                    ? glm::vec3(1.0f, 0.15f, 0.15f)
                    : glm::vec3(0.15f, 0.35f, 1.0f);
                mesh->color = lit ? base : base * 0.12f;
                mesh->alpha = lit ? 1.0f : 0.55f;
            }

            renderer.BeginFrame();
            scene.RenderUpdateSystems();
            renderer.FlushDebugDraw();

            const int blueScore =
                matchCtl ? matchCtl->Scoring().BlueScore() : 0;
            const int redScore =
                matchCtl ? matchCtl->Scoring().RedScore() : 0;

            // HUD: game timer, shift timer, blue/red points, phase.
            // Nothing else (plan Q10).
            if (state == State::Playing || state == State::Countdown)
                DrawHud(ComputeHudState(fieldManifest.matchTiming,
                                        displayMatchS,
                                        blueScore, redScore));
            if (state == State::Countdown)
                DrawCountdown(countdown.DisplaySeconds());

            MenuInfo menuInfo;
            menuInfo.blueScore = blueScore;
            menuInfo.redScore = redScore;
            menuInfo.qualityIndex = qualityIndex;
            menuInfo.fieldCentric = drive.fieldCentric;
            menuInfo.cameraName = cameras.Name();
            MenuResult menu;
            if (state == State::Menu || state == State::Paused)
            {
                if (menuPage == MenuPage::Controls)
                    menu = DrawControlsScreen(menuInfo);
                else if (menuPage == MenuPage::Quality)
                    menu = DrawQualityMenu(menuInfo);
                else if (state == State::Menu)
                    menu = DrawMainMenu(menuInfo);
                else
                    menu = DrawPauseMenu(menuInfo);
            }
            else if (state == State::Results)
                menu = DrawResultsMenu(menuInfo);
            switch (menu.action)
            {
            case MenuAction::Play:
            case MenuAction::Restart: startCountdown(); break;
            case MenuAction::Resume: state = State::Playing; break;
            case MenuAction::Quit: quit = true; break;
            case MenuAction::OpenControls: menuPage = MenuPage::Controls; break;
            case MenuAction::OpenQuality: menuPage = MenuPage::Quality; break;
            case MenuAction::Back: menuPage = MenuPage::Main; break;
            case MenuAction::MainMenu:
                resetMatch();
                menuPage = MenuPage::Main;
                state = State::Menu;
                break;
            case MenuAction::SetQuality: applyQuality(menu.qualityIndex); break;
            case MenuAction::None: break;
            }

            if (showDebug)
            {
                char buf[512];
                std::vector<std::string> lines;
                lines.push_back("Field: " + fieldStatus);
                lines.push_back("Mechanisms:" + mechStatus);
                std::snprintf(buf, sizeof(buf),
                    "Limelight (analytical): %s, %d tags",
                    cameraStatus.c_str(),
                    static_cast<int>(limelight.tags.size()));
                lines.emplace_back(buf);
                std::snprintf(buf, sizeof(buf),
                    "%s drive (C to toggle)%s | camera: %s (1-5/V)",
                    drive.fieldCentric ? "Field-centric" : "Robot-centric",
                    actions.controllerConnected ? " | controller" : "",
                    cameras.Name());
                lines.emplace_back(buf);
                std::snprintf(buf, sizeof(buf),
                    "Limelight tv=%d tags=%d tx=%.1f (estimate)",
                    estimate.valid ? 1 : 0, estimate.visibleTagCount,
                    estimate.txDeg);
                lines.emplace_back(buf);
                if (solution.valid)
                {
                    std::snprintf(buf, sizeof(buf),
                        "Aim hub %.2f m az %.0f deg hood %.0f deg "
                        "exit %.1f m/s%s",
                        solution.distanceM,
                        solution.turretAzimuthRad * 180.0 / RobotLogic::kPi,
                        solution.hoodJointRad * 180.0 / RobotLogic::kPi,
                        solution.exitSpeedMps,
                        solution.turretInRange ? "" : " OUT OF TURRET RANGE");
                    lines.emplace_back(buf);
                }
                else
                {
                    lines.push_back("Aim: " + (hasHub
                        ? solution.reason
                        : std::string("no hub zone in field pack")));
                }
                std::snprintf(buf, sizeof(buf),
                    "Intake %s%s | Flywheel %s | %s",
                    intake.GetStatus().deployedTarget ? "deployed" : "lifted",
                    intake.GetStatus().rollersRunning ? " running" : "",
                    shooter.GetStatus().flywheelAtSpeed
                        ? "at speed" : "spinning",
                    shooter.GetStatus().feeding ? "FEEDING" :
                        (actions.shoot ? "holding (interlock)" : "ready"));
                lines.emplace_back(buf);
                std::snprintf(buf, sizeof(buf),
                    "Match t=%.1f phase=%s running=%d quality=%s",
                    matchElapsedS,
                    matchCtl ? matchCtl->Phase().c_str() : "(none)",
                    matchCtl && matchCtl->MatchRunning() ? 1 : 0,
                    QualityName(qualityIndex));
                lines.emplace_back(buf);
                DrawDebugOverlay(lines);
            }
            renderer.EndFrame();
        });
        engine.Run();
        Telemetry::TelemetryManager::Get().Shutdown();
        return 0;
    }
}
