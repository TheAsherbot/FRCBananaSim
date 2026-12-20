#include "Game/GameApp.h"
#include "Game/AnalyticalLimelight.h"
#include "Game/AssetDiscovery.h"
#include "Game/EmbeddedAssets.h"
#include "Game/FieldPackSelect.h"
#include "Game/GameCameras.h"
#include "Game/GameInput.h"
#include "Game/GameMenus.h"
#include "Game/GameSettings.h"
#include "Game/Hud.h"
#include "Game/MatchFlow.h"
#include "Game/SpawnerFeed.h"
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
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/JoltContext.h"
#include "Playground/RobotSession.h"
#include "Renderer/Components/MeshComponent.h"
#include "Renderer/Renderer.h"
#include "Renderer/Scene/FieldVisualBuilder.h"
#include "Renderer/Scene/RobotVisualBuilder.h"
#include "Renderer/Systems/RenderSystem.h"
#include "Robot/LinkFrame.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Telemetry/TelemeteryViewer/ProfilerWindow.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Telemetry/TelemeteryViewer/TelemetryManager.h"
#include "Utils/Log.h"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <imgui/imgui.h>
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <unistd.h>
#endif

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

        // Directory containing BananaGame.exe. Every bundled asset
        // (Resources/, settings) resolves relative to this, never to
        // the working directory, so a shortcut or a launch from
        // another folder still finds the baked field/robot packs.
        std::filesystem::path ExeDirectory(const char* argv0)
        {
            std::error_code ec;
#ifdef _WIN32
            std::vector<wchar_t> buf(32768);
            const DWORD len = GetModuleFileNameW(
                nullptr, buf.data(), static_cast<DWORD>(buf.size()));
            if (len > 0 && len < buf.size())
                return std::filesystem::path(
                    std::wstring(buf.data(), len)).parent_path();
#else
            std::vector<char> buf(4096);
            const ssize_t len = readlink("/proc/self/exe", buf.data(),
                                         buf.size() - 1);
            if (len > 0)
                return std::filesystem::path(
                    std::string(buf.data(), static_cast<size_t>(len)))
                    .parent_path();
#endif
            if (argv0 && argv0[0])
            {
                const auto p = std::filesystem::absolute(argv0, ec);
                if (!ec && p.has_parent_path()) return p.parent_path();
            }
            return std::filesystem::current_path(ec);
        }

        // Missing-asset / startup failure: a clear message the
        // player can act on (console + message box on Windows, since
        // a double-clicked exe's console flashes away), never a
        // crash or a silent exit.
        void ShowFatalMessage(const std::string& message)
        {
            std::cerr << message << "\n";
#ifdef _WIN32
            MessageBoxA(nullptr, message.c_str(), "BananaGame",
                        MB_OK | MB_ICONERROR);
#endif
        }

        std::string ExpectedBundleLayout(
            const std::filesystem::path& exeDir)
        {
            return "BananaGame loads its baked assets from the folder "
                   "containing BananaGame.exe:\n  " +
                   exeDir.string() +
                   "\nExpected layout:\n"
                   "  BananaGame.exe\n"
                   "  Resources\\banana_sim.cfg\n"
                   "  Resources\\Robots\\<robot>\\manifest.json + "
                   "sidecar.json\n"
                   "  Resources\\Fields\\<field>\\field.json\n"
                   "Re-unzip the whole BananaGame bundle and launch "
                   "BananaGame.exe from inside that folder.";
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
                        // Engine frame: +Y is up. A turret joint
                        // authored with a down axis rotates CW for
                        // increasing q; read the real sign instead
                        // of assuming CCW (wrong-side turret).
                        if (std::abs(jc->restAxisWorld.y) > 0.5f)
                            b.jointAxisUpSign =
                                jc->restAxisWorld.y > 0.0f ? 1.0 : -1.0;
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
        // Asset paths resolve relative to the exe, not the working
        // directory (Phase 5 packaging): the bundle is double-clicked
        // or shortcut-launched from anywhere, and Resources/ sits
        // next to BananaGame.exe. The shared discovery code
        // (RobotSession, FieldLoader, render profiles) searches
        // CWD-relative layouts covering bundle (Resources/), repo
        // root (FRCBananaSim/Resources/), and build dirs
        // (../../FRCBananaSim/Resources/), so anchoring the working
        // directory at the exe makes every one of those resolve
        // exe-relative in the game only; Main/Playground are
        // untouched. Relative CLI paths the user typed are made
        // absolute first so they keep meaning what they meant.
        const std::filesystem::path exeDir =
            ExeDirectory(argc > 0 ? argv[0] : nullptr);
        std::vector<std::string> argStrings;
        std::vector<char*> argPtrs;
        {
            std::error_code ec;
            const auto launchDir = std::filesystem::current_path(ec);
            auto absolutize = [&](std::string value)
            {
                const std::filesystem::path p(value);
                if (!p.is_absolute() && !launchDir.empty() &&
                    std::filesystem::exists(launchDir / p, ec))
                    return (launchDir / p).string();
                return value;
            };
            for (int i = 0; i < argc; ++i)
            {
                std::string arg = argv[i] ? argv[i] : "";
                bool consumedValue = false;
                for (const char* flag :
                     { "--robot", "--manifest", "--sidecar",
                       "--materials" })
                {
                    const std::string prefix = std::string(flag) + "=";
                    if (arg == flag && i + 1 < argc)
                    {
                        argStrings.push_back(arg);
                        argStrings.push_back(absolutize(
                            argv[i + 1] ? argv[i + 1] : ""));
                        ++i;
                        consumedValue = true;
                        break;
                    }
                    if (arg.rfind(prefix, 0) == 0)
                    {
                        arg = prefix +
                              absolutize(arg.substr(prefix.size()));
                        break;
                    }
                }
                if (!consumedValue) argStrings.push_back(arg);
            }
            for (auto& s : argStrings) argPtrs.push_back(s.data());
            // Bundle: Resources next to exe. Repo/VS/CMake: walk up
            // from exe dir (VS: FRCBananaSim/Builds/x64/Release) and
            // launch cwd to the real Resources. Anchor cwd at its
            // parent so every CWD-relative discovery (robot, field,
            // render profiles) resolves the same asset root.
            auto resourcesDir =
                FindGameResourcesDir({ exeDir, launchDir });
            // No folder Resources anywhere: single-exe build --
            // extract the embedded packs to the cache and use them.
            if (resourcesDir.empty())
                resourcesDir = ExtractEmbeddedResources();
            std::filesystem::current_path(
                resourcesDir.empty() ? exeDir
                                     : resourcesDir.parent_path(), ec);
        }
        // Profile log paths: next to the exe AND in the working
        // directory. The cwd was just re-anchored at the Resources
        // parent above, so a bare relative "banana_game_profile.log"
        // landed in FRCBananaSim/FRCBananaSim/ -- neither the launch
        // folder nor build_game, i.e. nowhere Asher looked. Create
        // both files at startup with a header and print the paths,
        // so existence never depends on the profiler being toggled.
        std::vector<std::string> profileLogPaths;
        {
            std::error_code ec;
            const auto cwd = std::filesystem::current_path(ec);
            for (const auto& dir : { exeDir, cwd })
            {
                if (dir.empty()) continue;
                const auto path =
                    (dir / "banana_game_profile.log").lexically_normal();
                bool dup = false;
                for (const auto& seen : profileLogPaths)
                    dup = dup || Lower(seen) == Lower(path.string());
                if (!dup) profileLogPaths.push_back(path.string());
            }
            for (const auto& path : profileLogPaths)
            {
                std::ofstream out(path, std::ios::app);
                if (out)
                    out << "\n=== BananaGame started; F3 profiler "
                           "dumps append below ===\n";
                std::cout << "[BananaGame] profile log: " << path
                          << (out ? "" : " (COULD NOT CREATE)") << "\n";
            }
            std::cout.flush();
        }
        const int gameArgc = static_cast<int>(argPtrs.size());
        char** gameArgv = argPtrs.data();

        // Settings persist in the bundle folder next to the exe
        // (never the working directory, never render_profiles.json).
        const std::filesystem::path settingsPath =
            exeDir / "banana_game_settings.txt";
        GameSettings settings;
        {
            std::ifstream in(settingsPath);
            if (in)
            {
                std::ostringstream ss;
                ss << in.rdbuf();
                settings = ParseGameSettings(ss.str());
            }
        }
        auto saveSettings = [&]()
        {
            // Write-then-rename so a crash mid-save cannot leave a
            // truncated settings file. A read-only bundle folder
            // just means settings do not persist; play continues.
            const auto tmpPath = settingsPath.string() + ".tmp";
            {
                std::ofstream out(tmpPath, std::ios::trunc);
                if (!out) return;
                out << SerializeGameSettings(settings);
                if (!out.good()) return;
            }
            std::error_code ec;
            std::filesystem::rename(tmpPath, settingsPath, ec);
            if (ec)
            {
                std::filesystem::remove(settingsPath, ec);
                std::filesystem::rename(tmpPath, settingsPath, ec);
            }
        };

        // Zero setup: same robot discovery as Main (baked bundle layout
        // resolves through Resources/ next to the exe).
        const auto robotSelection =
            Session::ResolveRobotSelection(gameArgc, gameArgv);
        if (robotSelection.helpRequested)
        {
            std::cout << Session::RobotSelectionUsage();
            return 0;
        }
        if (!robotSelection.ok)
        {
            ShowFatalMessage(
                "BananaGame could not find its baked robot pack.\n\n" +
                robotSelection.error + "\n" +
                ExpectedBundleLayout(exeDir));
            return 2;
        }
        for (const std::string& required :
             { robotSelection.paths.manifestPath,
               robotSelection.paths.sidecarPath })
        {
            std::error_code ec;
            if (!std::filesystem::is_regular_file(required, ec))
            {
                ShowFatalMessage(
                    "BananaGame is missing a baked robot file:\n  " +
                    required + "\n\n" + ExpectedBundleLayout(exeDir));
                return 2;
            }
        }
        Telemetry::TelemetryManager::Get().Initialize();
        Telemetry::TelemetryManager::Get().SetMode(Telemetry::TelemetryMode::Off); // F3 cycles profiler

        Renderer::Renderer renderer(1600, 900, "BananaGame");
        if (!renderer.IsValid())
        {
            ShowFatalMessage(
                "BananaGame could not create its window / OpenGL "
                "context. Update your graphics driver and try again.");
            return -1;
        }
        // Loading screen between startup stages: the first presented
        // frame is this, not a white window, while the robot and
        // field packs (field GLB included) load.
        auto presentLoading = [&](const char* stage)
        {
            renderer.BeginFrame();
            DrawLoadingScreen(stage);
            renderer.EndFrame();
        };
        presentLoading("Loading robot...");

        Core::SimulationWorld world;
        if (!world.Initialize(true))
        {
            ShowFatalMessage(
                "BananaGame could not initialize the simulation "
                "world.");
            return -1;
        }
        auto& scene = world.GetScene();
        auto renderSystem = std::make_unique<Renderer::Systems::RenderSystem>(scene, renderer);
        auto* renderSystemPtr = renderSystem.get();
        scene.AddSystem(std::move(renderSystem));
        // Indicator-light faces are submitted per frame (like Main).
        std::vector<Renderer::SceneTriangleBatch> sceneExtraTriangles;
        renderSystemPtr->SetExtraTriangles(&sceneExtraTriangles);
        // AprilTag boards (texture-atlas quads, same submission Main
        // makes every frame; the game builds them once from the
        // field pack layout -- tags never move).
        std::vector<Renderer::AprilTagQuadSubmission> sceneAprilTagQuads;
        renderSystemPtr->SetAprilTagQuads(&sceneAprilTagQuads);

        const std::filesystem::path robotDir =
            std::filesystem::path(robotSelection.paths.manifestPath).parent_path();
        Renderer::RobotVisualSets robotVisuals;
        std::vector<Renderer::RollerVisualBinding> rollerVisuals;
        world.onRobotAssembled = [&](uint32_t slotIdx, Robot::AssembledRobot& assembled)
        {
            if (slotIdx != 0) return;
            // Blue alliance robot: blue bumpers (game-side visual
            // override only; the sidecar is untouched).
            Renderer::BuildAutoVisualsForRobot(scene, assembled, robotDir, false,
                renderer.GetRenderSettings().smartPbr.renderRobotGlbMeshes,
                renderer.GetRenderSettings().smartPbr.renderBumpersOnGlb,
                robotVisuals, rollerVisuals, false,
                glm::vec3(0.08f, 0.32f, 0.92f));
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
            ShowFatalMessage(
                "BananaGame could not assemble its baked robot:\n  " +
                slotError + "\n\n" + ExpectedBundleLayout(exeDir));
            return -1;
        }
        presentLoading("Loading field...");
        auto* slot = world.GetSlot(0);

        // Baked field pack under Resources (bundle or repo). An
        // explicit selection (BANANASIM_FIELD / banana_sim.cfg
        // field=) wins, same as Main/Headless; otherwise load the
        // most complete pack instead of packs[0] of a directory
        // listing -- a stub pack next to the real one must not decide
        // whether the bump/depot exist (FieldPackSelect.h).
        std::vector<Core::ECS::Core::Entity> fieldVisuals;
        std::vector<std::pair<Core::ECS::Core::Entity, int>> fieldIndicators;
        bool hasFieldGlb = false;
        std::string fieldStatus = "no field pack found";
        std::filesystem::path fieldPackDir;
        for (const char* root : { "Resources", "FRCBananaSim/Resources",
                                  "../FRCBananaSim/Resources", "../../FRCBananaSim/Resources",
                                  "../../../FRCBananaSim/Resources",
                                  "../../../../FRCBananaSim/Resources" })
        {
            auto packs = Field::ListFieldPacks(root);
            if (packs.empty()) continue;
            std::filesystem::path pack;
            std::string packName;
            if (auto discovered = Field::DiscoverFieldPack("", root))
            {
                pack = *discovered;
                packName = pack.filename().string();
            }
            else
            {
                std::vector<PackCompleteness> completeness;
                for (const auto& name : packs)
                {
                    const auto dir =
                        std::filesystem::path(root) / "Fields" / name;
                    PackCompleteness c;
                    Field::FieldManifest manifest;
                    std::string manifestErr;
                    if (Field::LoadFieldManifest(
                            (dir / "field.json").string(), manifest,
                            manifestErr))
                    {
                        c.colliders =
                            static_cast<int>(manifest.colliders.size());
                        c.spawners =
                            static_cast<int>(manifest.pieceSpawners.size());
                        c.spawnGrids =
                            static_cast<int>(manifest.spawnGrids.size());
                        c.scoringZones =
                            static_cast<int>(manifest.scoringZones.size());
                        c.timelineSegments = static_cast<int>(
                            manifest.matchTiming.segments.size());
                        std::error_code ec;
                        c.hasVisualGlb = !manifest.visualGlb.empty() &&
                            std::filesystem::is_regular_file(
                                dir / manifest.visualGlb, ec);
                        c.hasAprilTags = std::filesystem::is_regular_file(
                            dir / "apriltags.json", ec);
                    }
                    completeness.push_back(c);
                }
                const int best = ChooseBestPackIndex(completeness);
                packName = packs[best < 0 ? 0 : best];
                pack = std::filesystem::path(root) / "Fields" / packName;
            }
            std::string err;
            if (world.LoadFieldFromFile((pack / "field.json").string(), err))
            {
                fieldStatus = packName;
                fieldPackDir = pack;
                presentLoading("Building field visuals...");
                Renderer::BuildFieldVisuals(scene, renderer, world.GetFieldManifest(),
                    pack, false, fieldVisuals, hasFieldGlb, fieldIndicators);
            }
            else fieldStatus = err;
            break;
        }
        if (fieldPackDir.empty())
        {
            // A match needs the baked field; running without one
            // would be a broken game, so say what is missing.
            ShowFatalMessage(
                "BananaGame could not load its baked field pack (" +
                fieldStatus + ").\n\n" + ExpectedBundleLayout(exeDir));
            return 2;
        }
        presentLoading("Loading mechanisms...");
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
                // Asher's wiring: intake drives front/back rollers AND
                // the bottom basket, never the funnel. Shooting feeds
                // with bottom basket + funnel. Basket is shared; the
                // modules leave idle demands untouched and intake is
                // gated off while shooting, so they never fight.
                // Direction (Asher): back intake and bottom basket
                // run negative; front intake and funnel positive
                // (funnel reversed 2026-12-19: it was running
                // backwards). Set on the binding so intake and
                // shooter-feed paths agree.
                if (Contains(cfg.name, "back") ||
                    Contains(cfg.name, "basket"))
                    binding.directionSign = -1.0;
                if (Contains(cfg.name, "funnel"))
                {
                    shooter.feedRollers.push_back(binding);
                    mechStatus += " feed:" + cfg.name;
                }
                else if (Contains(cfg.name, "basket"))
                {
                    intake.rollers.push_back(binding);
                    shooter.feedRollers.push_back(binding);
                    mechStatus += " basket(intake+feed):" + cfg.name;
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

        // Turret rotation direction from the real joint axis sign.
        if (turret.turret.present)
            turret.config.directionSignEstimate =
                turret.turret.jointAxisUpSign;
        // Hood travel + turret stops come from the plant bindings.
        if (shooter.hood.present && shooter.hood.hasLimits)
        {
            autoAim.config.hoodMinJointRad = shooter.hood.minJointRad;
            autoAim.config.hoodMaxJointRad = shooter.hood.maxJointRad;
        }
        autoAim.config.hasTurret = turret.turret.present;
        autoAim.config.turretCenterAzimuthRad = turret.CenterAzimuthRad();
        autoAim.config.turretHalfRangeRad = turret.HalfRangeRad();
        // Exit-speed ratio measured from real shots in a previous
        // session (settings file) beats the module estimate.
        if (settings.exitSpeedRatio > 0.0)
        {
            shooter.config.exitSpeedRatioEstimate =
                settings.exitSpeedRatio;
            std::cout << "[BananaGame] exit-speed ratio "
                      << settings.exitSpeedRatio
                      << " (measured, from settings)\n";
        }

        // Hub target: the hub OPENING, not the scoring-zone center.
        // Block_Field's blue_score zone center is (5.0, 3.84, 1.0) --
        // the exit slot halfway down the hub -- so aiming there sent
        // every shot low into the hub structure (2026-12-19 redo).
        // The opening is ringed by "Hub Rim" colliders: average
        // their centers for xy, top of the rim for z (Block_Field:
        // ~(4.53, 3.84, 1.84), the 72 in opening). Blue hub = rim
        // colliders on the blue half of the field. Fallback: scoring
        // zone center raised to the top of the zone.
        bool hasHub = false;
        RobotLogic::Vec3 hubTarget;
        {
            double sumX = 0.0, sumY = 0.0, topZ = 0.0;
            int rimCount = 0;
            for (const auto& col : fieldManifest.colliders)
            {
                if (!Contains(col.name, "hub") ||
                    !Contains(col.name, "rim"))
                    continue;
                if (col.centerM.x > fieldLengthM * 0.5) continue;
                sumX += col.centerM.x;
                sumY += col.centerM.y;
                topZ = std::max(topZ,
                                col.centerM.z + col.halfExtentsM.z);
                ++rimCount;
            }
            if (rimCount > 0)
            {
                hubTarget = { sumX / rimCount, sumY / rimCount, topZ };
                hasHub = true;
            }
        }
        if (!hasHub)
        {
            for (const auto& zone : fieldManifest.scoringZones)
            {
                if (!Contains(zone.alliance, "blue")) continue;
                if (zone.type != "PieceEntersZone") continue;
                const bool isHub = Contains(zone.id, "hub") ||
                                   Contains(zone.name, "hub");
                if (isHub || !hasHub)
                {
                    const double topZ = zone.centerM.z +
                        std::max(zone.halfExtentsM.z, zone.halfHeightM);
                    hubTarget = { zone.centerM.x, zone.centerM.y, topZ };
                    hasHub = true;
                    if (isHub) break;
                }
            }
        }
        if (hasHub)
            std::cout << "[BananaGame] hub opening target ("
                      << hubTarget.x << ", " << hubTarget.y << ", "
                      << hubTarget.z << ") m\n";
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
                    std::string tagFamily = "tag36h11";
                    if (chosen)
                        for (const auto& pipe : chosen->pipelines)
                            if (pipe.type == "apriltag" &&
                                !pipe.tagFamily.empty())
                            { tagFamily = pipe.tagFamily; break; }
                    for (const auto& tag : layout.tags)
                    {
                        limelight.tags.push_back(AnalyticalTag{
                            tag.id, { tag.pos.x, tag.pos.y, tag.pos.z },
                            tag.yawDeg });
                        // Same quad construction as Main.
                        const double yaw = tag.yawDeg *
                            3.14159265358979323846 / 180.0;
                        const glm::dvec3 centerEng =
                            Field::FieldCoords::WpiNwuToEngine(
                                tag.pos, fieldLengthM, fieldWidthM);
                        Renderer::AprilTagQuadSubmission quad;
                        quad.centerEngine = glm::vec3(centerEng);
                        quad.normalEngine = glm::vec3(
                            static_cast<float>(std::sin(yaw)), 0.0f,
                            static_cast<float>(std::cos(yaw)));
                        quad.rightEngine = glm::vec3(
                            static_cast<float>(std::cos(yaw)), 0.0f,
                            static_cast<float>(-std::sin(yaw)));
                        quad.upEngine = glm::vec3(0.0f, 1.0f, 0.0f);
                        quad.tagSizeM = 0.1651f;
                        quad.tagId = tag.id;
                        quad.family = tagFamily;
                        quad.roughness = 0.42f;
                        quad.metallic = 0.0f;
                        sceneAprilTagQuads.push_back(std::move(quad));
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
        camera.SetMouseLookEnabled(false); // RMB must not pan game cams
        std::cout << "[BananaGame] mechanisms:" << mechStatus
                  << " | turret joint limits (sidecar) "
                  << (turret.turret.hasLimits
                          ? std::to_string(glm::degrees(
                                turret.turret.minJointRad)) + ".." +
                                std::to_string(glm::degrees(
                                    turret.turret.maxJointRad)) + " deg"
                          : std::string("none"))
                  << " | turret axis up-sign "
                  << turret.turret.jointAxisUpSign
                  << " | joint min/center/max azimuth deg "
                  << glm::degrees(turret.AzimuthForJoint(
                         turret.turret.minJointRad)) << "/"
                  << glm::degrees(turret.CenterAzimuthRad()) << "/"
                  << glm::degrees(turret.AzimuthForJoint(
                         turret.turret.maxJointRad))
                  << " (0=front +90=left 180=back -90=right)"
                  << "\n";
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
        // Spawn with the turret's center of travel (WHEEL side)
        // pointing at the hub. Heading = hub direction minus turret
        // center azimuth (Comp 2 center = front, so nose-to-hub;
        // the old pi center spawned back-to-hub and aimed the hood
        // at the hub -- Asher, 2026-12-19).
        if (hasHub && turret.turret.present)
        {
            const double hubDirRad = std::atan2(
                hubTarget.y - startPose.yM, hubTarget.x - startPose.xM);
            startPose.headingDeg = glm::degrees(RobotLogic::WrapPi(
                hubDirRad - turret.CenterAzimuthRad()));
            std::cout << "[BananaGame] spawn heading deg "
                      << startPose.headingDeg
                      << " (turret center toward hub)\n";
        }

        enum class State { Menu, Countdown, Playing, Paused, Results };
        enum class MenuPage { Main, Controls, Quality };
        State state = State::Menu;
        State resumeState = State::Playing; // where Pause returns to
        MenuPage menuPage = MenuPage::Main;
        GameInput input;
        RobotLogic::DriveModule drive;
        // Human-player outpost feed (SpawnerFeed.h): the blue
        // spawner's stock reaches the field during driver control.
        // No spawner in the pack = no feed, honestly.
        SpawnerFeed spawnerFeed;
        int feedSpawnerIndex = -1;
        for (int i = 0; i < static_cast<int>(
                 fieldManifest.pieceSpawners.size()); ++i)
        {
            const auto& sp = fieldManifest.pieceSpawners[i];
            if (!sp.enabled || sp.spawnEvent.empty()) continue;
            if (Contains(sp.name, "blue")) { feedSpawnerIndex = i; break; }
            if (feedSpawnerIndex < 0) feedSpawnerIndex = i;
        }
        GameActions actions;
        bool quit = false;
        // F3 cycles: Off -> Minimal (FPS + shot line only; Asher
        // 2026-12-20: the big informational box was not helpful)
        // -> Full (flame-graph ProfilerWindow) -> Off. Profile log
        // recording runs at both levels.
        int profilerLevel = 0;
        Telemetry::ProfilerWindow profilerWindow;
        MatchFlow::Countdown countdown;
        // Countdown runs on wall time, not frame dt: Engine dt is
        // clamped to 0.1 s, so slow frames stretched 3 s of countdown
        // over many real seconds. Pause freezes it (timestamp only
        // advances while in Countdown state).
        auto countdownLastWall = std::chrono::steady_clock::now();

        // Quality = renderer fidelity tier; the menu pick persists
        // in banana_game_settings.txt next to the exe. The venue
        // look is the game's own, NOT the saved sim profile: the
        // shipped render_profiles.json active preset is Performance
        // / Legacy Fast (2 lights, 4 m ceiling), which lit the game
        // as one bright pool in the middle of the field. Start from
        // the Championship Arena factory preset and spread a full
        // uniform grid over the whole field; render_profiles.json
        // is never written by the game.
        int qualityIndex = settings.qualityIndex;
        auto applyQuality = [&](int index)
        {
            static constexpr Renderer::RenderFidelityTier kTiers[4] = {
                Renderer::RenderFidelityTier::LowLegacy,
                Renderer::RenderFidelityTier::Medium,
                Renderer::RenderFidelityTier::High,
                Renderer::RenderFidelityTier::Ultra };
            qualityIndex = std::clamp(index, 0, 3);
            auto profile = Renderer::CreateVenuePreset(
                Renderer::VenuePresetId::ChampionshipArena);
            // Keep the player's material/robot-GLB choices; only the
            // venue lighting + tier are the game's.
            profile.smartPbr = renderer.GetRenderSettings().smartPbr;
            profile.fidelityTier = kTiers[qualityIndex];
            profile.rig.arrangement = Renderer::RigArrangement::UniformGrid;
            profile.rig.ceilingHeightM = 11.0f;
            profile.rig.arenaLengthM = static_cast<float>(fieldLengthM);
            profile.rig.arenaWidthM = static_cast<float>(fieldWidthM);
            profile.rig.beamSpreadScale = 1.15f;
            profile.rig.masterIntensity = 1.1f;
            // Quality must scale the expensive passes, not just the
            // shading tier: the Championship profile carries CSM
            // shadows + bloom + IBL, and the renderer runs the
            // shadow pass whenever the profile says so, even at
            // LowLegacy -- so "Low" used to pay for all of it.
            switch (qualityIndex)
            {
            case 0: // Low: Legacy direct, no shadow/bloom/IBL passes,
                    // 4-light grid, robot CAD GLBs off (~620k tris).
                profile.rig.lightCount = 4;
                profile.shadows.projectionMode =
                    Renderer::ShadowProjectionMode::Off;
                profile.postProcess.bloomEnabled = false;
                profile.ibl.enabled = false;
                profile.smartPbr.renderRobotGlbMeshes = false;
                break;
            case 1: // Medium: 1-cascade 512 shadows, no bloom.
                profile.rig.lightCount = 8;
                profile.shadows.resolution = 512;
                profile.shadows.csmCascadeCount = 1;
                profile.postProcess.bloomEnabled = false;
                profile.ibl.enabled = true;
                break;
            default: // High/Ultra: full Championship look.
                profile.rig.lightCount = 12;
                profile.ibl.enabled = true;
                break;
            }
            renderer.ApplyRenderSettings(profile);
            Renderer::ApplyRobotVisualVisibility(scene, robotVisuals,
                false, profile.smartPbr.renderRobotGlbMeshes,
                profile.smartPbr.renderBumpersOnGlb);
            settings.qualityIndex = qualityIndex;
            saveSettings();
        };
        applyQuality(qualityIndex);
        drive.fieldCentric = settings.fieldCentric;
        cameras.Select(static_cast<GameCameraMode>(settings.cameraIndex));
        cameras.Snap(robotEnginePos());

        // Phase 2 runtime state (debug overlay + solve cache;
        // AutoAim's numeric solve runs at 25 Hz, not every 200 Hz
        // plant step).
        double simTimeS = 0.0;
        double nextSolveS = 0.0;
        AnalyticalLimelight::Estimate estimate;
        RobotLogic::AutoAim::Solution solution;
        // Turret center of travel: wheel side straight back (left-back-right).
        double holdWorldAzimuthRad = 0.0;
        bool hasHoldWorldAzimuth = false;

        // ---- Measured shot calibration ----
        // The exit-speed ratio was a guess (0.85, then 0.60) and
        // shots still fell well short: no harness on Linux runs
        // Jolt ball/roller contact, so exit speed was never
        // measured. Measure it here instead: a ball crossing a
        // 0.65 m ring around the chassis, fast, rising and moving
        // outward shortly after Space was held, is a shot leaving
        // the shooter. Its speed relative to the chassis divided
        // by the flywheel surface speed (recent peak, the wheel
        // slows as the ball leaves) is one ratio sample; the
        // median of the last samples replaces the estimate and
        // persists in settings. Elevation is logged too, so a
        // hood-mapping error shows up as measured-vs-solved
        // elevation instead of hiding inside the ratio.
        struct ShotSample
        {
            double measuredExitMps = 0.0;
            double measuredElevDeg = 0.0;
            double solvedExitMps = 0.0;
            double solvedElevDeg = 0.0;
            double wheelSurfaceMps = 0.0;
            double ratio = 0.0;
        };
        std::vector<ShotSample> shotSamples;
        std::unordered_map<std::uint32_t, bool> ballInsideRing;
        std::unordered_map<std::uint32_t, double> ballLastShotS;
        double lastShootHeldS = -1e9;
        double wheelSurfacePeakMps = 0.0;

        auto resetMatch = [&]()
        {
            if (world.HasFieldManifest())
                // rezeroGyro MUST be false: field-centric drive, the
                // analytical Limelight and auto-aim all treat gyroYaw
                // as the robot's field heading. Rezeroing at the
                // back-to-hub spawn heading (180 deg) left the gyro
                // reading 0 while the robot faced the blue wall --
                // WASD inverted, aim azimuth in the front hemisphere
                // (outside the turret stops, feed interlock blocked,
                // balls jammed at the funnel). Gyro = true heading.
                world.TeleportRobot(0,
                    glm::dvec3(startPose.xM, startPose.yM, 0.002),
                    glm::radians(startPose.headingDeg), false);
            // ResetFieldPieces only: ClearAllGamePieces destroys the
            // managed piece entities and the reset cannot respawn
            // them, which would delete every field ball on restart.
            world.ResetFieldPieces();
            // Preload: 8 balls in the basket under the net at match
            // start. Positions from the sidecar net's widest roughly
            // horizontal span (basket span on Comp 2): hex-ish grid,
            // bottom layer first, top layer centered below the net.
            // Free pieces, cleared each reset so they never accumulate.
            world.ClearFreeGamePieces();
            {
                const auto& nets = slot->loadedSidecar.nets;
                double bestArea = 0.0;
                glm::dvec3 c0(0.0), c1(0.0);
                double spanLen = 0.0, spanWid = 0.0, netZ = 0.0;
                for (const auto& net : nets)
                {
                    if (!net.enabled) continue;
                    for (size_t i = 0; i + 1 < net.stations.size(); ++i)
                    {
                        const auto& a = net.stations[i];
                        const auto& b = net.stations[i + 1];
                        const glm::dvec3 ca =
                            0.5 * (a.left.pointM + a.right.pointM);
                        const glm::dvec3 cb =
                            0.5 * (b.left.pointM + b.right.pointM);
                        if (std::abs(cb.z - ca.z) > 0.05) continue;
                        const double len = glm::length(
                            glm::dvec2(cb.x - ca.x, cb.y - ca.y));
                        const double wid = glm::length(
                            a.left.pointM - a.right.pointM);
                        if (len * wid > bestArea)
                        {
                            bestArea = len * wid;
                            c0 = ca; c1 = cb;
                            spanLen = len; spanWid = wid;
                            netZ = 0.5 * (ca.z + cb.z);
                        }
                    }
                }
                if (bestArea > 0.0)
                {
                    constexpr double kBallR = 0.075; // Fuel 0.15 m
                    constexpr double kSpacing = 0.155;
                    const glm::dvec2 u = glm::normalize(
                        glm::dvec2(c1.x - c0.x, c1.y - c0.y));
                    const glm::dvec2 v(-u.y, u.x);
                    const glm::dvec2 center(
                        0.5 * (c0.x + c1.x), 0.5 * (c0.y + c1.y));
                    const int cols = std::max(1, static_cast<int>(
                        (spanWid - 2.0 * kBallR) / kSpacing) + 1);
                    const int rows = std::max(1, static_cast<int>(
                        (spanLen - 2.0 * kBallR) / kSpacing) + 1);
                    const double heading =
                        glm::radians(startPose.headingDeg);
                    const double ch = std::cos(heading);
                    const double sh = std::sin(heading);
                    int placed = 0;
                    for (int layer = 0; layer < 3 && placed < 8; ++layer)
                    {
                        const double z = netZ - kBallR - 0.01 -
                            (layer == 0 ? 0.13 : 0.0);
                        // layer 0 = bottom (0.13 below top layer),
                        // layer 1 = top under net; layer 2 unused cap.
                        if (layer > 1) break;
                        for (int r = 0; r < rows && placed < 8; ++r)
                        {
                            for (int c = 0; c < cols && placed < 8; ++c)
                            {
                                if (layer == 1 && cols > 2 &&
                                    c != cols / 2)
                                    continue; // top: centered pair
                                const glm::dvec2 local = center +
                                    u * ((r - (rows - 1) * 0.5) * kSpacing) +
                                    v * ((c - (cols - 1) * 0.5) * kSpacing);
                                const glm::dvec3 nwu(
                                    startPose.xM + ch * local.x -
                                        sh * local.y,
                                    startPose.yM + sh * local.x +
                                        ch * local.y,
                                    z);
                                const glm::vec3 enginePos =
                                    glm::vec3(Field::FieldCoords::
                                        WpiNwuToEngine(nwu, fieldLengthM,
                                                       fieldWidthM));
                                // Same params as the field pack's
                                // piece type (yellow Fuel), not the
                                // orange BallParams default.
                                Session::BallParams params;
                                if (!fieldManifest.pieceTypes.empty())
                                {
                                    const auto& piece =
                                        fieldManifest.pieceTypes[0];
                                    params.diameterM = static_cast<float>(piece.diameterM);
                                    params.massKg = static_cast<float>(piece.massKg);
                                    params.friction = static_cast<float>(piece.friction);
                                    params.restitution = static_cast<float>(piece.restitution);
                                    params.complianceK = piece.complianceK;
                                    params.shape = piece.shape;
                                    params.sizeM = glm::vec3(
                                        static_cast<float>(piece.sizeM.x),
                                        static_cast<float>(piece.sizeM.y),
                                        static_cast<float>(piece.sizeM.z));
                                    params.colorRgb = glm::vec3(
                                        static_cast<float>(piece.colorRgb.x),
                                        static_cast<float>(piece.colorRgb.y),
                                        static_cast<float>(piece.colorRgb.z));
                                    params.name = piece.name;
                                    params.subShapes = piece.subShapes;
                                }
                                world.SpawnFreeGamePiece(
                                    enginePos, glm::vec3(0.0f), params);
                                ++placed;
                            }
                        }
                    }
                    std::cout << "[BananaGame] preload: " << placed
                              << " balls in basket\n";
                }
            }
            if (auto* matchCtl = world.GetMatchController())
            {
                matchCtl->ClearScore();
                // Start+Stop: mode Match with the clock at 0 and
                // stopped; the countdown end calls StartMatch again.
                matchCtl->StartMatch();
                matchCtl->StopMatch();
            }
            drive.Reset();
            spawnerFeed.Reset();
            limelight.Reset();
            estimate = AnalyticalLimelight::Estimate{};
            solution = RobotLogic::AutoAim::Solution{};
            ballInsideRing.clear();
            ballLastShotS.clear();
            lastShootHeldS = -1e9;
            wheelSurfacePeakMps = 0.0;
            hasHoldWorldAzimuth = false;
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

        // Plain-text profile log Asher can send back: per-scope
        // avg/p95/max since the last dump, written every 5 s while
        // the F3 profiler is on, when it is toggled off, and on
        // exit. Recording runs at both F3 levels (Minimal too) so
        // the log has data without opening the flame graph.
        double profileLogTimerS = 0.0;
        auto dumpProfileLog = [&]()
        {
            const auto& history = Telemetry::TelemetryManager::Get()
                                      .GetFrameHistory();
            double frameSum = 0.0, physSum = 0.0, worst = 0.0;
            for (const auto& f : history)
            {
                frameSum += f.totalFrameMs;
                physSum += f.physicsMs;
                worst = std::max(worst, f.totalFrameMs);
            }
            const double n = history.empty()
                ? 1.0 : static_cast<double>(history.size());
            auto& jolt = world.GetJoltContext();
            const unsigned awake = jolt.IsInitialized()
                ? jolt.GetPhysicsSystem().GetNumActiveBodies(
                      JPH::EBodyType::RigidBody)
                : 0u;
            char ctx[512];
            std::snprintf(ctx, sizeof(ctx),
                "FPS %.1f frame %.2f ms (worst %.2f) physics %.2f ms "
                "| awake dynamic bodies %u | balls %zu managed + %zu "
                "free | tier %s\n",
                frameSum > 0.0 ? 1000.0 / (frameSum / n) : 0.0,
                frameSum / n, worst, physSum / n, awake,
                world.GetManagedPieceEntities().size(),
                world.GetFreePieceEntities().size(),
                QualityName(qualityIndex));
            if (!Telemetry::TelemetryManager::Get().DumpProfileLog(
                    profileLogPaths, ctx))
                std::cout << "[BananaGame] profile log dump FAILED "
                             "for all paths\n";
        };

        Core::Engine engine(Session::kOuterStepHz, 0.0);
        // 4 outer steps = 20 ms of sim per frame max. At 8, a slow
        // frame owed 40 ms of 456-ball physics, keeping frames at
        // 100+ ms (death spiral / permanent slow motion). Excess
        // time drops instead; the game slows briefly, then recovers.
        engine.SetMaxStepsPerFrame(4);
        engine.SetFixedUpdateCallback([&](double dt)
        {
            SIM_PROFILE_SCOPE("Game::FixedUpdate");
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
                effective.feedBall = false;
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
            {
                SIM_PROFILE_SCOPE("Game::Drive");
                drive.Apply(effective, slot->outputs.gyroYaw,
                            slot->loadedSidecar, slot->outputs, inputs, dt);
            }

            // True pose/velocity from the plant (engine -> NWU).
            const auto chassisWorld = Robot::LinkFrame::GetWorld(
                scene, slot->robot.chassisEntity, &world.GetJoltContext());
            const glm::dvec3 robotPosNwu = Field::FieldCoords::EngineToWpiNwu(
                glm::dvec3(chassisWorld.position), fieldLengthM, fieldWidthM);
            const RobotLogic::Vec3 chassisVelNwu{
                chassisWorld.linearVelocity.z,
                chassisWorld.linearVelocity.x,
                chassisWorld.linearVelocity.y };
            {
                SIM_PROFILE_SCOPE("Game::Limelight");
                estimate = limelight.Update(simTimeS,
                RobotLogic::Vec3{ robotPosNwu.x, robotPosNwu.y, 0.0 },
                slot->outputs.gyroYaw);
            }

            if (simTimeS >= nextSolveS)
            {
                nextSolveS = simTimeS + 0.04; // 25 Hz aim solve
                RobotLogic::AutoAim::Input aimIn;
                // Use Limelight botpose when tags are visible; otherwise fall
                // back to odometry/gyro so the turret keeps tracking the hub
                // even when facing away from AprilTags.
                aimIn.robotPosNwu = estimate.valid
                    ? estimate.botposeNwu
                    : RobotLogic::Vec3{ robotPosNwu.x, robotPosNwu.y, 0.0 };
                aimIn.robotYawRad = slot->outputs.gyroYaw;
                // Chassis velocity stands in for odometry velocity
                // (estimate: no odometry noise modeled in the game).
                aimIn.chassisVelNwu = chassisVelNwu;
                aimIn.targetNwu = hubTarget;
                aimIn.hasBotpose = hasHub;
                {
                    SIM_PROFILE_SCOPE("Game::AutoAimSolve");
                    solution = autoAim.Solve(aimIn);
                }
                if (solution.valid)
                {
                    holdWorldAzimuthRad = RobotLogic::WrapPi(
                        solution.turretAzimuthRad + aimIn.robotYawRad);
                    hasHoldWorldAzimuth = true;
                }
            }

            // Shift = intake, E = lift, Space = shoot (no lock:
            // feeds regardless of aim/speed/hood).
            {
                SIM_PROFILE_SCOPE("Game::Intake");
                intake.Apply(effective.intake && !effective.shoot,
                             effective.liftIntake && !effective.shoot,
                             slot->outputs, inputs);
            }
            {
                SIM_PROFILE_SCOPE("Game::Turret");
                const double turretTargetAzimuthRad = hasHoldWorldAzimuth
                    ? RobotLogic::WrapPi(holdWorldAzimuthRad - slot->outputs.gyroYaw)
                    : turret.CenterAzimuthRad();
                turret.Apply(turretTargetAzimuthRad, slot->outputs, inputs);
            }
            RobotLogic::ShooterModule::Command shootCmd;
            // Flywheel never turns off once the match starts: always
            // spinning at the aim/default speed, ready to shoot.
            // Feeding still only happens on Space.
            shootCmd.spinUp = true;
            shootCmd.feedRequested = effective.shoot;
            // Spin up toward the solved speed; without a solution use a
            // mid-range estimate so the flywheel is ready when aim locks.
            shootCmd.targetExitSpeedMps = solution.valid
                ? solution.exitSpeedMps : 8.0;
            shootCmd.targetHoodJointRad = solution.valid
                ? solution.hoodJointRad
                : 0.5 * (autoAim.config.hoodMinJointRad +
                         autoAim.config.hoodMaxJointRad);
            {
                SIM_PROFILE_SCOPE("Game::Shooter");
                shooter.Apply(shootCmd, dt, slot->outputs, inputs);
            }
            if (effective.shoot) lastShootHeldS = simTimeS;
            {
                const double surface =
                    std::abs(shooter.GetStatus()
                                 .actualFlywheelJointRadPerSec) *
                    shooter.flywheel.rollerRadiusM;
                // Recent peak (0.5 s decay): the wheel slows while
                // the ball is in the squeeze, so the surface speed
                // that launched it is the peak just before exit.
                wheelSurfacePeakMps = std::max(
                    wheelSurfacePeakMps * std::exp(-dt / 0.5), surface);
            }

            // Human player feeds on F/X only -- no auto cadence.
            // Stock is finite (startingStock, 24); PieceManager
            // releases nothing once it hits zero.
            if (feedSpawnerIndex >= 0 &&
                spawnerFeed.Update(dt, driverAllowed, effective.feedBall))
            {
                const auto& sp =
                    fieldManifest.pieceSpawners[feedSpawnerIndex];
                const FeedVelocity v = SpawnerFeedVelocity(
                    sp.yawDeg, sp.pitchDeg,
                    spawnerFeed.exitSpeedMpsEstimate);
                SIM_PROFILE_SCOPE("Game::SpawnerFeed");
                world.FireFieldEvent(sp.spawnEvent,
                                     glm::dvec3(v.x, v.y, v.z));
            }

            world.SetSlotDirectInputs(0, inputs);
            {
                SIM_PROFILE_SCOPE("Game::WorldStep");
                world.Step(dt);
            }

            // Measured shot detection (see shotSamples above).
            // Engine frame: y is up, x/z are the field plane.
            {
                constexpr double kRingM = 0.65;
                auto scanPieces = [&](const std::vector<
                                          Core::ECS::Core::Entity>& pieces)
                {
                    for (auto e : pieces)
                    {
                        const auto* wt = scene.GetComponent<
                            Core::ECS::Components::
                                WorldTransformComponent>(e);
                        const auto* rb = scene.GetComponent<
                            Physics::Components::RigidBodyComponent>(e);
                        if (!wt || !rb) continue;
                        const glm::vec3 rel =
                            wt->worldPosition - chassisWorld.position;
                        const double horiz =
                            std::hypot(rel.x, rel.z);
                        const bool inside = horiz < kRingM;
                        const bool wasInside =
                            ballInsideRing.count(e) &&
                            ballInsideRing[e];
                        ballInsideRing[e] = inside;
                        if (inside || !wasInside) continue;
                        // Crossed out of the ring this step.
                        if (simTimeS - lastShootHeldS > 1.5) continue;
                        if (ballLastShotS.count(e) &&
                            simTimeS - ballLastShotS[e] < 1.0)
                            continue;
                        const glm::vec3 vel = rb->linearVelocity -
                            chassisWorld.linearVelocity;
                        const double speed = glm::length(vel);
                        const double horizSpeed =
                            std::hypot(vel.x, vel.z);
                        const double radial = horiz > 1e-6
                            ? (vel.x * rel.x + vel.z * rel.z) / horiz
                            : 0.0;
                        // Duct-tape launch assist: once a shot ball exits the
                        // 0.65 m chassis ring, set its Jolt velocity + backspin
                        // to the exact AutoAim solution from its exit point so
                        // it clears the hub rim and scores reliably.
                        if (hasHub && speed >= 1.5 && vel.y >= 0.5 &&
                            radial >= 0.5 && wt->worldPosition.y >= 0.35)
                        {
                            RobotLogic::AutoAim ballAim;
                            ballAim.config = autoAim.config;
                            ballAim.config.hasTurret = false;
                            ballAim.config.shooterOffsetRobotM_Estimate = { 0.0, 0.0, 0.0 };
                            const glm::dvec3 ballPosNwu =
                                Field::FieldCoords::EngineToWpiNwu(
                                    glm::dvec3(wt->worldPosition),
                                    fieldLengthM, fieldWidthM);
                            RobotLogic::AutoAim::Input ballIn;
                            ballIn.hasBotpose = true;
                            ballIn.robotPosNwu = { ballPosNwu.x, ballPosNwu.y, ballPosNwu.z };
                            ballIn.robotYawRad = 0.0;
                            ballIn.chassisVelNwu = { 0.0, 0.0, 0.0 };
                            ballIn.targetNwu = hubTarget;
                            const auto ballSol = ballAim.Solve(ballIn);
                            if (ballSol.valid)
                            {
                                const double elev =
                                    ballAim.config.baseElevationRadEstimate +
                                    ballAim.config.hoodSignEstimate *
                                        ballSol.hoodJointRad;
                                const double phi = ballSol.turretAzimuthRad;
                                const double spd = ballSol.exitSpeedMps;
                                const double cosE = std::cos(elev);
                                const double vxNwu = spd * cosE * std::cos(phi);
                                const double vyNwu = spd * cosE * std::sin(phi);
                                const double vzNwu = spd * std::sin(elev);
                                const double spinMag =
                                    ballAim.config.spinFactorEstimate * spd /
                                    std::max(1e-4, ballAim.config.ballRadiusM);
                                const double wxNwu = std::sin(phi) * spinMag;
                                const double wyNwu = -std::cos(phi) * spinMag;

                                auto& bi = world.GetJoltContext().GetBodyInterface();
                                bi.SetLinearVelocity(rb->bodyID, JPH::Vec3(
                                    static_cast<float>(vyNwu),
                                    static_cast<float>(vzNwu),
                                    static_cast<float>(vxNwu)));
                                bi.SetAngularVelocity(rb->bodyID, JPH::Vec3(
                                    static_cast<float>(wyNwu),
                                    0.0f,
                                    static_cast<float>(wxNwu)));
                            }
                        }
                        if (speed < 3.5 || vel.y < 1.0 ||
                            radial < 1.5 ||
                            wt->worldPosition.y < 0.35 ||
                            !solution.valid ||
                            wheelSurfacePeakMps < 3.0)
                            continue;
                        ShotSample s;
                        s.measuredExitMps = speed;
                        s.measuredElevDeg = glm::degrees(
                            std::atan2(static_cast<double>(vel.y),
                                       horizSpeed));
                        s.solvedExitMps = solution.exitSpeedMps;
                        s.solvedElevDeg = glm::degrees(
                            autoAim.config.baseElevationRadEstimate +
                            autoAim.config.hoodSignEstimate *
                                solution.hoodJointRad);
                        s.wheelSurfaceMps = wheelSurfacePeakMps;
                        s.ratio = speed / wheelSurfacePeakMps;
                        if (s.ratio < 0.10 || s.ratio > 1.0)
                        {
                            std::cout << "[BananaGame] shot "
                                         "discarded (ratio "
                                      << s.ratio << ")\n";
                            continue;
                        }
                        ballLastShotS[e] = simTimeS;
                        shotSamples.push_back(s);
                        if (shotSamples.size() > 7)
                            shotSamples.erase(shotSamples.begin());
                        std::vector<double> ratios;
                        for (const auto& x : shotSamples)
                            ratios.push_back(x.ratio);
                        std::sort(ratios.begin(), ratios.end());
                        const double fitted =
                            ratios[ratios.size() / 2];
                        shooter.config.exitSpeedRatioEstimate =
                            std::clamp(fitted, 0.15, 0.90);
                        settings.exitSpeedRatio =
                            shooter.config.exitSpeedRatioEstimate;
                        saveSettings();
                        std::cout << "[BananaGame] shot measured "
                                     "exit "
                                  << s.measuredExitMps << " m/s elev "
                                  << s.measuredElevDeg
                                  << " deg | solved "
                                  << s.solvedExitMps << " m/s elev "
                                  << s.solvedElevDeg
                                  << " deg | wheel surface "
                                  << s.wheelSurfaceMps
                                  << " m/s | ratio " << s.ratio
                                  << " -> fitted "
                                  << shooter.config
                                         .exitSpeedRatioEstimate
                                  << " (" << shotSamples.size()
                                  << " samples)\n";
                    }
                };
                scanPieces(world.GetManagedPieceEntities());
                scanPieces(world.GetFreePieceEntities());
            }
        });
        engine.SetUpdateCallback([&](double dt)
        {
            if (renderer.ShouldClose() || quit) { engine.RequestExit(); return; }
            actions = input.Poll(renderer.GetInput(), renderer.GetWindow());
            if (actions.toggleDriveFrame)
            {
                drive.fieldCentric = !drive.fieldCentric;
                settings.fieldCentric = drive.fieldCentric;
                saveSettings();
            }
            if (actions.toggleDebug)
            {
                profilerLevel = (profilerLevel + 1) % 3;
                using Telemetry::TelemetryMode;
                const auto mode = profilerLevel == 0 ? TelemetryMode::Off
                    : profilerLevel == 1 ? TelemetryMode::Minimal
                                         : TelemetryMode::Full;
                if (mode == TelemetryMode::Full)
                    profilerWindow.Open(renderer.GetWindow());
                else if (profilerWindow.IsOpen())
                    profilerWindow.Close(renderer.GetWindow());
                Telemetry::TelemetryManager::Get().SetMode(mode);
                // Record at Minimal too (SetMode only records in
                // Full) so banana_game_profile.log fills without
                // the flame-graph window open.
                Telemetry::TelemetryManager::Get().SetRecordingEnabled(
                    profilerLevel > 0);
                if (profilerLevel == 0)
                    dumpProfileLog();
            }
            if (profilerLevel > 0)
            {
                profileLogTimerS += dt;
                if (profileLogTimerS >= 5.0)
                {
                    profileLogTimerS = 0.0;
                    dumpProfileLog();
                }
            }
            if (actions.cameraSelect >= 0)
                cameras.Select(static_cast<GameCameraMode>(actions.cameraSelect));
            if (actions.cycleCamera != 0) cameras.Cycle(actions.cycleCamera);
            if (actions.cameraSelect >= 0 || actions.cycleCamera != 0)
            {
                settings.cameraIndex = static_cast<int>(cameras.Mode());
                saveSettings();
            }

            if (actions.pause &&
                (state == State::Playing || state == State::Countdown))
            {
                resumeState = state;
                state = State::Paused;
                menuPage = MenuPage::Main;
            }
            else if (actions.pause && state == State::Paused &&
                     menuPage == MenuPage::Main)
                state = resumeState;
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
                else if (state == State::Paused) state = resumeState;
                else if (state == State::Results) startCountdown();
            }

            // Countdown ticks on WALL time (real 3 s even if frames
            // are slow); paused time does not count.
            {
                const auto nowWall = std::chrono::steady_clock::now();
                const double wallDt = std::chrono::duration<double>(
                    nowWall - countdownLastWall).count();
                countdownLastWall = nowWall;
                if (state == State::Countdown &&
                    countdown.Update(wallDt))
                {
                    if (auto* matchCtl = world.GetMatchController())
                        matchCtl->StartMatch();
                    state = State::Playing;
                }
            }
            if (false && state == State::Countdown && countdown.Update(dt))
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
            case MenuAction::Resume: state = resumeState; break;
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

            if (profilerLevel > 0)
            {
                // Minimal F3: FPS + shot calibration only (Asher
                // 2026-12-20: big informational box removed; the
                // profile log still records full scope timings).
                char buf[512];
                std::vector<std::string> lines;
                const auto& history = Telemetry::TelemetryManager::
                    Get().GetFrameHistory();
                double frameSum = 0.0;
                for (const auto& f : history)
                    frameSum += f.totalFrameMs;
                const double n = history.empty()
                    ? 1.0 : static_cast<double>(history.size());
                std::snprintf(buf, sizeof(buf), "FPS %.1f",
                    frameSum > 0.0 ? 1000.0 / (frameSum / n) : 0.0);
                lines.emplace_back(buf);
                const auto& ss = shooter.GetStatus();
                std::snprintf(buf, sizeof(buf),
                    "Shot dist %.2f m solved exit %.2f m/s hood "
                    "%.0f deg elev %.0f deg | wheel surface "
                    "demand %.2f actual %.2f m/s (ratio %.2f%s)",
                    solution.distanceM, solution.exitSpeedMps,
                    glm::degrees(solution.hoodJointRad),
                    glm::degrees(autoAim.config
                        .baseElevationRadEstimate +
                        autoAim.config.hoodSignEstimate *
                            solution.hoodJointRad),
                    std::abs(ss.targetFlywheelJointRadPerSec) *
                        shooter.flywheel.rollerRadiusM,
                    std::abs(ss.actualFlywheelJointRadPerSec) *
                        shooter.flywheel.rollerRadiusM,
                    shooter.config.exitSpeedRatioEstimate,
                    shotSamples.empty() ? " est" : " fitted");
                lines.emplace_back(buf);
                if (!shotSamples.empty())
                {
                    const auto& last = shotSamples.back();
                    std::snprintf(buf, sizeof(buf),
                        "Last shot measured exit %.2f m/s elev %.0f "
                        "deg (solved %.2f m/s elev %.0f) ratio %.2f "
                        "(%zu samples)",
                        last.measuredExitMps, last.measuredElevDeg,
                        last.solvedExitMps, last.solvedElevDeg,
                        last.ratio, shotSamples.size());
                    lines.emplace_back(buf);
                }
                DrawDebugOverlay(lines);
            }
        });
        // Present (ImGui draw + swap) in post-render, like Main, so
        // swap wait is timed as Present, not Render, in the profiler.
        engine.SetPostRenderCallback([&]()
        {
            renderer.EndFrame();
            if (Telemetry::TelemetryManager::Get().GetMode() ==
                    Telemetry::TelemetryMode::Full &&
                profilerWindow.IsOpen())
                profilerWindow.Render(renderer.GetWindow());
        });
        presentLoading("Ready");
        engine.Run();
        dumpProfileLog();
        if (profilerWindow.IsOpen())
            profilerWindow.Close(renderer.GetWindow());
        Telemetry::TelemetryManager::Get().Shutdown();
        return 0;
    }
}
