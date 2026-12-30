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
#include "Game/ShotLaunchAssist.h"
#include "Game/SpawnerFeed.h"
#include "Game/RobotLogic/AutoAim.h"
#include "Game/RobotLogic/DriveModule.h"
#include "Game/RobotLogic/IntakeModule.h"
#include "Game/RobotLogic/ShooterModule.h"
#include "Game/RobotLogic/TurretModule.h"
#include "Control/SimControlBoundary.h"
#include "Core/Engine.h"
#include "Core/SimulationWorld.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Field/FieldLoader.h"
#include "Field/FieldSchema.h"
#include "Physics/Components/JointComponent.h"
#include "Playground/RobotSession.h"
#include "Renderer/Components/MeshComponent.h"
#include "Renderer/GlApi.h"
#include "Renderer/Renderer.h"
#include "Renderer/Scene/FieldVisualBuilder.h"
#include "Renderer/Scene/RobotVisualBuilder.h"
#include "Renderer/Systems/RenderSystem.h"
#include "Robot/LinkFrame.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Telemetry/SliceProfileStats.h"
#include "Telemetry/TelemeteryViewer/TelemetryManager.h"
#include "Utils/DebugDraw.h"
#include "Utils/Log.h"
#include "VR/VrHudSurface.h"
#include "VR/VrSession.h"
#include "VR/VrStationRig.h"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <imgui/imgui.h>
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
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

        // BananaGame-specific in-memory roller geometry override so
        // FrontIntake wheels run at 4.25" base dia (+0.25"), expand up
        // to 4.75" at speed, and bottom out at a 3.5" core dia without
        // modifying sidecar.json on disk.
        void ApplyGameFrontIntakeRollerTuning(Robot::Schema::RobotSidecar& sidecar)
        {
            constexpr double kInchesToM = 0.0254;
            constexpr double kDiaIncreaseM = 0.25 * kInchesToM;
            constexpr double kExpandedDiaM = 4.75 * kInchesToM;
            constexpr double kCompressionCoreRadiusM = 0.5 * 3.5 * kInchesToM;

            for (auto& mech : sidecar.mechanisms)
            {
                if (mech.name == "FrontIntake" && mech.rollerRadiusM > 0.04)
                {
                    mech.rollerRadiusM += 0.5 * kDiaIncreaseM;
                    mech.maxDiameterExpansionM =
                        std::max(0.0, kExpandedDiaM - 2.0 * mech.rollerRadiusM);
                }
            }
            for (auto& roller : sidecar.rollers)
            {
                if (roller.mechanism == "FrontIntake" && roller.radiusM >= 0.045)
                {
                    roller.radiusM += 0.5 * kDiaIncreaseM;
                    roller.maxDiameterExpansionM =
                        std::max(0.0, kExpandedDiaM - 2.0 * roller.radiusM);
                    roller.coreRadiusM = kCompressionCoreRadiusM;
                }
            }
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
        bool cliStartVr = false;
        bool cliVrSeated = false;
        bool cliProfileFrames = false;
        int cliBenchFrames = 0;
        int cliQualityOverride = -1;
        bool cliBenchDrive = false;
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
                if (arg == "--vr") { cliStartVr = true; continue; }
                if (arg == "--vr-seated") { cliVrSeated = true; continue; }
                if (arg == "--profile-frames") { cliProfileFrames = true; continue; }
                if (arg == "--bench-drive") { cliBenchDrive = true; continue; }
                if (arg == "--quality" && i + 1 < argc)
                {
                    cliQualityOverride = std::clamp(std::atoi(argv[++i]), 0, 3);
                    continue;
                }
                if (arg == "--bench-frames" && i + 1 < argc)
                {
                    cliBenchFrames = std::max(1, std::atoi(argv[++i]));
                    continue;
                }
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
            // Prefer folder Resources next to the exe or in the repo;
            // fall back to RCDATA-embedded assets for standalone .exe copies.
            auto resourcesDir = FindGameResourcesDir({ exeDir, launchDir });
            if (resourcesDir.empty())
                resourcesDir = ExtractEmbeddedResources();
            std::filesystem::current_path(
                resourcesDir.empty() ? exeDir : resourcesDir.parent_path(), ec);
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
        Telemetry::TelemetryManager::Get().SetMode(Telemetry::TelemetryMode::Minimal);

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
            if (cliProfileFrames) glFinish();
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

        const std::filesystem::path robotDir =
            std::filesystem::path(robotSelection.paths.manifestPath).parent_path();
        Renderer::RobotVisualSets robotVisuals;
        std::vector<Renderer::RollerVisualBinding> rollerVisuals;
        world.onRobotAssembled = [&](uint32_t slotIdx, Robot::AssembledRobot& assembled)
        {
            if (slotIdx != 0) return;
            Renderer::BuildAutoVisualsForRobot(scene, assembled, robotDir, false,
                /*renderRobotGlbMeshes=*/false,
                /*renderBumpersOnGlb=*/false,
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
        Robot::Schema::RobotSchemaLoader robotLoader;
        if (!robotLoader.LoadRobot(
                slotConfig.paths.manifestPath,
                slotConfig.paths.sidecarPath,
                slotConfig.paths.materialsPath))
        {
            slotError = "Failed to load Schema v1 files for slot 0";
            for (const auto& e : robotLoader.GetErrors())
                slotError += "\n - " + e;
            ShowFatalMessage(
                "BananaGame could not assemble its baked robot:\n  " +
                slotError + "\n\n" + ExpectedBundleLayout(exeDir));
            return -1;
        }
        Robot::Schema::RobotSidecar tunedSidecar = robotLoader.GetSidecar();
        ApplyGameFrontIntakeRollerTuning(tunedSidecar);
        const auto* calPtr = robotLoader.GetCalibrationOverlay().IsEmpty()
            ? nullptr : &robotLoader.GetCalibrationOverlay();
        if (!world.AssembleRobotSlotFromData(
                0,
                robotLoader.GetManifest(),
                tunedSidecar,
                robotLoader.GetMaterials(),
                slotConfig,
                slotError,
                calPtr,
                &robotLoader.GetBaseSourceHashes()))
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
                                  "../FRCBananaSim/Resources", "../../FRCBananaSim/Resources" })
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
                if (Contains(cfg.name, "funnel"))
                {
                    binding.directionSign = 1.0;
                    shooter.feedRollers.push_back(binding);
                    mechStatus += " feed:" + cfg.name;
                }
                else if (Contains(cfg.name, "basket"))
                {
                    // BottomBasket feeds toward the funnel (-X NWU) during both
                    // intaking and shooting; negative spin pulls ball-tops backward.
                    binding.directionSign = -1.0;
                    intake.rollers.push_back(binding);
                    shooter.feedRollers.push_back(binding);
                    mechStatus += " intake+feed:" + cfg.name;
                }
                else
                {
                    // Rear intake counter-rotates relative to front intake to pull balls inward.
                    binding.directionSign = Contains(cfg.name, "back") ? -1.0 : 1.0;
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

        // Hub target: the Blue hub funnel opening (rim/top colliders), not
        // the internal drop-chute zone center, so ballistic arcs clear the
        // rim cleanly.
        bool hasHub = false;
        RobotLogic::Vec3 hubTarget;
        {
            double sumX = 0.0, sumY = 0.0, topZ = 0.0;
            int rimCount = 0;
            for (const auto& col : fieldManifest.colliders)
            {
                if (!Contains(col.name, "hub") || !Contains(col.name, "rim"))
                    continue;
                if (col.centerM.x > fieldLengthM * 0.5) continue;
                sumX += col.centerM.x;
                sumY += col.centerM.y;
                topZ = std::max(topZ, col.centerM.z + col.halfExtentsM.z);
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
        for (const auto& cfg : slot->loadedSidecar.mechanisms)
        {
            if (Lower(cfg.role) == "turret")
            {
                auto it = slot->robot.mechanismEntities.find(cfg.name);
                if (it != slot->robot.mechanismEntities.end())
                {
                    if (auto* arm = scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(it->second);
                        arm && arm->jointEntity != Core::ECS::Core::invalidEntity)
                    {
                        if (auto* jc = scene.GetComponent<Physics::Components::JointComponent>(arm->jointEntity);
                            jc && jc->restCaptured)
                        {
                            const glm::vec3 engOff = glm::inverse(jc->restParentRotation) *
                                (jc->restAnchorWorld - jc->restParentPosition);
                            autoAim.config.shooterOffsetRobotM_Estimate.x = engOff.z;
                            autoAim.config.shooterOffsetRobotM_Estimate.y = engOff.x;
                        }
                    }
                }
                break;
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

        // Analytical Limelights: use all enabled sidecar cameras (preferring
        // limelight-main on ties), with AprilTags from the field pack.
        struct NamedLimelight
        {
            std::string name;
            AnalyticalLimelight model;
        };
        std::vector<NamedLimelight> limelights;
        size_t loadedTagCount = 0;
        std::string cameraStatus = "no camera in sidecar (default mount estimate)";
        {
            std::vector<const Robot::Schema::RobotCameraConfig*> chosenCams;
            for (const auto& cam : slot->loadedSidecar.cameras)
            {
                if (cam.enabled && cam.name == "limelight-main")
                    chosenCams.push_back(&cam);
            }
            for (const auto& cam : slot->loadedSidecar.cameras)
            {
                if (!cam.enabled || cam.name == "limelight-main") continue;
                if (cam.cameraKind == "limelight_hw")
                    chosenCams.push_back(&cam);
            }
            for (const auto& cam : slot->loadedSidecar.cameras)
            {
                if (!cam.enabled || cam.name == "limelight-main" || cam.cameraKind == "limelight_hw") continue;
                chosenCams.push_back(&cam);
            }

            auto configureCamera = [](AnalyticalLimelight& ll, const Robot::Schema::RobotCameraConfig& chosen)
            {
                auto& c = ll.config;
                c.mountOffsetRobotM = { chosen.mountOffsetM.x,
                                        chosen.mountOffsetM.y,
                                        chosen.mountOffsetM.z };
                const glm::dvec3 fwd = glm::normalize(chosen.mountRotationQuat) *
                                       glm::dvec3(1.0, 0.0, 0.0);
                c.mountYawRad = std::atan2(fwd.y, fwd.x);
                c.mountPitchRad = std::asin(std::clamp(fwd.z, -1.0, 1.0));
                c.horizontalFovDeg = chosen.intrinsics.horizontalFovDeg;
                c.verticalFovDeg = chosen.intrinsics.verticalFovDeg;
                c.frameRateHz = chosen.targetFps > 1.0 ? chosen.targetFps : 90.0;
                // Latency from sidecar optics config (not measured).
                c.latencyS = (chosen.optics.extraPipelineDelayMs +
                              chosen.optics.exposureTimeMs) / 1000.0;
                c.latencyJitterS = chosen.optics.latencyJitterMs / 1000.0;
            };

            if (chosenCams.empty())
            {
                limelights.push_back(NamedLimelight{ "default", AnalyticalLimelight{} });
            }
            else
            {
                cameraStatus.clear();
                for (const auto* chosen : chosenCams)
                {
                    NamedLimelight entry;
                    entry.name = chosen->name;
                    configureCamera(entry.model, *chosen);
                    limelights.push_back(std::move(entry));
                    if (!cameraStatus.empty()) cameraStatus += ", ";
                    cameraStatus += chosen->name;
                }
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
                    loadedTagCount = layout.tags.size();
                    for (auto& ll : limelights)
                    {
                        for (const auto& tag : layout.tags)
                        {
                            ll.model.tags.push_back(AnalyticalTag{
                                tag.id, { tag.pos.x, tag.pos.y, tag.pos.z },
                                tag.yawDeg });
                        }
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
        // keyboard/mouse camera control stays off so WASD/Tab/right-click/scroll
        // never fight the game cameras.
        auto& camera = renderer.GetCamera();
        camera.SetMode(Renderer::Camera::Mode::Orbit);
        camera.SetKeyboardMovementEnabled(false);
        camera.SetMouseLookEnabled(false);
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
        bool showDebug = false; // F3 overlay, off by default
        MatchFlow::Countdown countdown;
        int rebindingSlot = -1;
        bool rebindingController = false;
        bool settingsChanged = false;

        // OpenXR PCVR + Oculus Touch integration (from Dev VR stack)
        if (cliVrSeated) settings.vrSeated = true;
        VR::VrSession vrSession;
        VR::VrHudSurface vrHudSurface;
        VR::VrHudQuadTransform vrHudQuad = VR::MakeDefaultDriverStationHudQuad();
        VR::VrStageAnchor vrAnchor{};
        std::string vrStatusMsg;
        auto refreshVrAnchor = [&]()
        {
            vrAnchor = VR::ComputeStationStageAnchor(
                fieldManifest, Control::AllianceStation::Blue2, settings.vrSeated);
        };
        refreshVrAnchor();
        auto startVrSessionFn = [&]()
        {
            if (vrSession.IsActive()) return;
            VR::VrSessionInitDesc desc{};
            desc.appName = "BananaGame";
            desc.resolutionScale = 0.85f;
            if (vrSession.Initialize(desc))
            {
                vrHudSurface.Initialize(desc.hudQuadWidth, desc.hudQuadHeight);
                refreshVrAnchor();
                settings.vrEnabled = true;
                saveSettings();
                const auto& tel = vrSession.GetTelemetry();
                vrStatusMsg = "VR Active: " + (tel.systemName.empty() ? std::string("OpenXR Headset") : tel.systemName);
            }
            else
            {
                vrStatusMsg = vrSession.GetLastError().empty()
                    ? "OpenXR headset/runtime not found."
                    : vrSession.GetLastError();
            }
        };
        auto stopVrSessionFn = [&]()
        {
            vrHudSurface.Shutdown();
            vrSession.Shutdown();
            settings.vrEnabled = false;
            saveSettings();
            vrStatusMsg.clear();
        };
        if (cliStartVr || settings.vrEnabled)
        {
            startVrSessionFn();
        }

        // Quality = renderer fidelity tier. The first-run default
        // (Medium, GameSettings) is the preset chosen to hold 60 FPS
        // on a typical gaming PC; the menu pick persists in
        // banana_game_settings.txt next to the exe. Only the tier is
        // overridden -- the rest of the render profile still comes
        // from Resources/Config/render_profiles.json, which the game
        // never writes.
        const int savedQualityIndex = settings.qualityIndex;
        if (cliQualityOverride >= 0) settings.qualityIndex = cliQualityOverride;
        int qualityIndex = settings.qualityIndex;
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
            profile.smartPbr.renderRobotGlbMeshes = false;
            profile.smartPbr.renderBumpersOnGlb = false;
            // Full-field overhead arena lighting so all stations, trenches,
            // depots, and corners are evenly lit without narrow center spots.
            profile.rig.arrangement = Renderer::RigArrangement::UniformGrid;
            profile.rig.fixtureType = Renderer::FixtureType::SkylightPanel;
            profile.rig.lightCount = 6;
            profile.rig.ceilingHeightM = 11.0f;
            profile.rig.beamSpreadScale = 1.30f;
            profile.rig.masterIntensity = 1.15f;
            renderer.ApplyRenderSettings(profile);
            settings.qualityIndex = qualityIndex;
            saveSettings();
        };
        applyQuality(qualityIndex);
        if (cliQualityOverride >= 0)
        {
            settings.qualityIndex = savedQualityIndex;
            saveSettings();
        }
        drive.fieldCentric = settings.fieldCentric;
        cameras.Select(static_cast<GameCameraMode>(settings.cameraIndex));
        cameras.Snap(robotEnginePos());

        // Phase 2 runtime state (debug overlay + solve cache;
        // AutoAim's numeric solve runs at 25 Hz, not every 200 Hz
        // plant step).
        double simTimeS = 0.0;
        double nextSolveS = 0.0;
        double profAutoAimMs = 0.0;
        double profWorldStepMs = 0.0;
        uint64_t profAutoAimCalls = 0;
        AnalyticalLimelight::Estimate estimate;
        RobotLogic::AutoAim::Solution solution;
        double holdWorldAzimuthRad = 0.0;
        bool hasHoldWorldAzimuth = false;
        bool hasVisionFix = false;
        RobotLogic::Vec3 lastVisionPosNwu{};
        double lastVisionYawRad = 0.0;
        double lastVisionGyroYawRad = 0.0;
        double lastVisionSimTimeS = 0.0;
        ShotLaunchAssistState launchAssist;

        auto resetMatch = [&]()
        {
            if (world.HasFieldManifest())
                world.TeleportRobot(0,
                    glm::dvec3(startPose.xM, startPose.yM, 0.002),
                    glm::radians(startPose.headingDeg), true);
            // ResetFieldPieces clears any previously spawned preloads / spawner pieces too:
            world.ResetFieldPieces();
            {
                const std::string preloadType = !fieldManifest.pieceTypes.empty()
                    ? fieldManifest.pieceTypes[0].id : std::string("fuel");
                const double hRad = glm::radians(startPose.headingDeg);
                const double cH = std::cos(hRad), sH = std::sin(hRad);
                static constexpr double kRowsX[3] = { -0.01, 0.125, 0.260 };
                for (int r = 0; r < 3; ++r)
                {
                    const int cols = (r % 2 == 0) ? 3 : 2;
                    for (int c = 0; c < cols; ++c)
                    {
                        const double lx = kRowsX[r];
                        const double ly = (c - (cols - 1) * 0.5) * 0.156;
                        world.SpawnManagedGamePiece(preloadType,
                            glm::dvec3(startPose.xM + cH * lx - sH * ly,
                                       startPose.yM + sH * lx + cH * ly,
                                       0.248));
                    }
                }
            }
            if (auto* matchCtl = world.GetMatchController())
            {
                matchCtl->SetPostMatchSettleDuration(3.0);
                matchCtl->ClearScore();
                // Start+Stop: mode Match with the clock at 0 and
                // stopped; the countdown end calls StartMatch again.
                matchCtl->StartMatch();
                matchCtl->StopMatch();
            }
            drive.Reset();
            intake.Reset();
            shooter.Reset();
            spawnerFeed.Reset();
            for (auto& ll : limelights) ll.model.Reset();
            hasVisionFix = false;
            lastVisionPosNwu = RobotLogic::Vec3{};
            lastVisionYawRad = 0.0;
            lastVisionGyroYawRad = 0.0;
            lastVisionSimTimeS = 0.0;
            estimate = AnalyticalLimelight::Estimate{};
            solution = RobotLogic::AutoAim::Solution{};
            holdWorldAzimuthRad = 0.0;
            hasHoldWorldAzimuth = false;
            launchAssist.Reset();
            nextSolveS = simTimeS;
            cameras.Snap(robotEnginePos());
        };
        auto startCountdown = [&]()
        {
            resetMatch();
            menuPage = MenuPage::Main;
            rebindingSlot = -1;
            countdown.Start(3.0);
            state = State::Countdown;
        };

        Core::Engine engine(Session::kOuterStepHz, 0.0);
        engine.SetFramePacingCallback([&]() -> bool
        {
            if (!vrSession.IsActive()) return false;
            if (!vrSession.PollEvents())
            {
                stopVrSessionFn();
                return false;
            }
            if (vrSession.IsSessionRunning())
            {
                return vrSession.WaitAndBeginFrame();
            }
            return false;
        });
        engine.SetFixedUpdateCallback([&](double dt)
        {
            if (state != State::Playing) return;
            // Match clock/phase/scoring advance inside world.Step
            // (MatchController + ScoringEngine). Once the match ends,
            // kill robot controls and keep counting balls for 3s.
            auto* matchCtl = world.GetMatchController();
            const double matchElapsedS =
                matchCtl ? matchCtl->MatchElapsedS() : 0.0;
            const bool inPostGrace = matchCtl && matchCtl->IsPostMatchGrace();
            const bool clockDone = matchCtl && MatchFlow::IsFinished(
                fieldManifest.matchTiming, matchElapsedS);
            if (clockDone && !inPostGrace)
                return; // Update callback moves to Results
            const bool driverAllowed = !matchCtl ||
                (!inPostGrace && MatchFlow::DriverControlAllowed(
                    fieldManifest.matchTiming, matchElapsedS));
            GameActions effective = actions;
            if (cliBenchDrive)
            {
                effective.driveForward = 1.0;
                effective.intake = true;
                effective.shoot = true;
            }
            if (!driverAllowed)
            {
                // 5s AutoGrace and 3s post-match settle: kill robot controls.
                drive.Reset();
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
            inputs.robotEnabled = driverAllowed;
            inputs.isAutonomous = matchCtl && MatchFlow::IsAutonomous(
                fieldManifest.matchTiming, matchElapsedS);
            inputs.dsAttached = true;
            inputs.allianceStation = Control::AllianceStation::Blue2;
            // True pose/velocity from the plant (engine -> NWU).
            const auto chassisWorld = Robot::LinkFrame::GetWorld(
                scene, slot->robot.chassisEntity, &world.GetJoltContext());
            const glm::dvec3 robotPosNwu = Field::FieldCoords::EngineToWpiNwu(
                glm::dvec3(chassisWorld.position), fieldLengthM, fieldWidthM);
            const RobotLogic::Vec3 chassisVelNwu{
                chassisWorld.linearVelocity.z,
                chassisWorld.linearVelocity.x,
                chassisWorld.linearVelocity.y };
            // Per-slot current limits from the sidecar (same seeding
            // Playground/Main do before driving the plant directly).
            if (slot->robot.dispatcher)
                slot->robot.dispatcher->SeedInputLimits(inputs);
            if (driverAllowed)
            {
                const RobotLogic::DriveModule::ActualMotion actualMotion{
                    chassisVelNwu.x, chassisVelNwu.y, slot->outputs.gyroYawRate };
                drive.Apply(effective, slot->outputs.gyroYaw, slot->loadedSidecar,
                            slot->outputs, inputs, dt, &actualMotion);
            }
            else
            {
                Control::ClearMotorDemands(inputs);
            }
            AnalyticalLimelight::Estimate bestEst;
            for (auto& ll : limelights)
            {
                const auto camEst = ll.model.Update(simTimeS,
                    RobotLogic::Vec3{ robotPosNwu.x, robotPosNwu.y, 0.0 },
                    slot->outputs.gyroYaw);
                if (camEst.valid && (!bestEst.valid || camEst.visibleTagCount > bestEst.visibleTagCount))
                {
                    bestEst = camEst;
                }
            }
            if (bestEst.valid)
            {
                estimate = bestEst;
                hasVisionFix = true;
                lastVisionPosNwu = bestEst.botposeNwu;
                lastVisionYawRad = bestEst.botposeYawRad;
                lastVisionGyroYawRad = slot->outputs.gyroYaw;
                lastVisionSimTimeS = simTimeS;
            }
            else if (hasVisionFix && (simTimeS - lastVisionSimTimeS) <= 1.0)
            {
                // Brief odometry/gyro continuity when turning between AprilTag views.
                lastVisionPosNwu.x += chassisVelNwu.x * dt;
                lastVisionPosNwu.y += chassisVelNwu.y * dt;
                estimate = bestEst;
                estimate.valid = true;
                estimate.botposeNwu = lastVisionPosNwu;
                estimate.botposeYawRad = lastVisionYawRad + (slot->outputs.gyroYaw - lastVisionGyroYawRad);
            }
            else
            {
                estimate = bestEst;
            }

            if (simTimeS >= nextSolveS)
            {
                nextSolveS = simTimeS + 0.04; // 25 Hz aim solve
                RobotLogic::AutoAim::Input aimIn;
                // Prefer Limelight botpose when tags are visible; otherwise
                // fall back to chassis odometry/gyro so distance hood + flywheel
                // speed stay live regardless of tag visibility.
                aimIn.robotPosNwu = estimate.valid
                    ? estimate.botposeNwu
                    : RobotLogic::Vec3{ robotPosNwu.x, robotPosNwu.y, 0.0 };
                aimIn.robotYawRad = estimate.valid
                    ? estimate.botposeYawRad
                    : slot->outputs.gyroYaw;
                // Chassis velocity stands in for odometry velocity
                // (estimate: no odometry noise modeled in the game).
                aimIn.chassisVelNwu = chassisVelNwu;
                aimIn.targetNwu = hubTarget;
                aimIn.hasBotpose = hasHub;
                const auto aaStart = cliProfileFrames ? std::chrono::steady_clock::now()
                                                      : std::chrono::steady_clock::time_point{};
                solution = autoAim.Solve(aimIn);
                if (cliProfileFrames)
                {
                    profAutoAimMs += std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - aaStart).count();
                    ++profAutoAimCalls;
                }
                if (solution.valid)
                {
                    holdWorldAzimuthRad = RobotLogic::WrapPi(
                        solution.turretAzimuthRad + aimIn.robotYawRad);
                    hasHoldWorldAzimuth = true;
                }
            }

            // Run intake (FrontIntake/BackIntake/BottomBasket) whenever intake is held,
            // and let shooter.Apply override shared feed/basket rollers while shooting.
            intake.Apply(effective.intake,
                         effective.liftIntake && !effective.shoot,
                         slot->outputs, inputs);
            const double turretTargetAzimuthRad = hasHoldWorldAzimuth
                ? RobotLogic::WrapPi(holdWorldAzimuthRad - slot->outputs.gyroYaw)
                : 0.5 * (turret.MinAzimuthRad() + turret.MaxAzimuthRad());
            turret.Apply(turretTargetAzimuthRad, slot->outputs, inputs);
            RobotLogic::ShooterModule::Command shootCmd;
            // Keep flywheel continuously spun up throughout active play so shots
            // fire immediately without spinup lag when holding Shoot.
            shootCmd.spinUp = driverAllowed;
            shootCmd.feedRequested = effective.shoot;
            // User override: if holding Shoot (Space / trigger), feed and fire
            // whether the turret is aimed / in-range or not.
            shootCmd.turretOnTarget = effective.shoot;
            // Spin up toward the solved speed; without a solution use a
            // mid-range estimate so the flywheel is ready when aim locks.
            shootCmd.targetExitSpeedMps = solution.valid
                ? solution.exitSpeedMps : 8.0;
            shootCmd.targetHoodJointRad = solution.valid
                ? solution.hoodJointRad
                : 0.5 * (autoAim.config.hoodMinJointRad +
                         autoAim.config.hoodMaxJointRad);
            shooter.Apply(shootCmd, dt, slot->outputs, inputs);

            // Human player feeds the outpost stock during driver
            // control (auto cadence, F/X for one now). A blocked
            // spawn point or empty stock simply releases nothing;
            // the next interval retries.
            if (feedSpawnerIndex >= 0 &&
                spawnerFeed.Update(dt, driverAllowed, effective.feedBall))
            {
                const auto& sp =
                    fieldManifest.pieceSpawners[feedSpawnerIndex];
                const FeedVelocity v = SpawnerFeedVelocity(
                    sp.yawDeg, sp.pitchDeg,
                    spawnerFeed.exitSpeedMpsEstimate);
                world.FireFieldEvent(sp.spawnEvent,
                                     glm::dvec3(v.x, v.y, v.z));
            }

            world.SetSlotDirectInputs(0, inputs);
            const auto wsStart = cliProfileFrames ? std::chrono::steady_clock::now()
                                                  : std::chrono::steady_clock::time_point{};
            world.Step(dt);
            if (cliProfileFrames)
            {
                profWorldStepMs += std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - wsStart).count();
            }
            const double wheelSurfaceMps =
                std::abs(shooter.GetStatus().actualFlywheelJointRadPerSec) *
                shooter.flywheel.rollerRadiusM;
            StepShotLaunchAssist(
                world, slot->robot.chassisEntity, autoAim, solution,
                hubTarget, hasHub, effective.shoot, wheelSurfaceMps,
                simTimeS, dt, fieldLengthM, fieldWidthM,
                launchAssist, shooter.config.exitSpeedRatioEstimate);
        });
        engine.SetUpdateCallback([&](double dt)
        {
            if (renderer.ShouldClose() || quit) { engine.RequestExit(); return; }
            const VR::VrControllerState* vrLeft = vrSession.IsActive() ? &vrSession.GetLeftController() : nullptr;
            const VR::VrControllerState* vrRight = vrSession.IsActive() ? &vrSession.GetRightController() : nullptr;
            const bool inMenu = (state == State::Menu || state == State::Paused || state == State::Results);

            if (inMenu && menuPage == MenuPage::Controls && rebindingSlot >= 0)
            {
                if (!rebindingController)
                {
                    int capturedKey = -1;
                    bool canceled = false;
                    if (GameInput::CaptureNextKey(renderer.GetInput(), capturedKey, canceled))
                    {
                        if (!canceled)
                        {
                            int* keyPtrs[] = {
                                &settings.keyForward, &settings.keyBackward, &settings.keyStrafeLeft,
                                &settings.keyStrafeRight, &settings.keyRotateLeft, &settings.keyRotateRight,
                                &settings.keyIntake, &settings.keyShoot, &settings.keyLiftIntake,
                                &settings.keyFeedBall, &settings.keyToggleDriveFrame, &settings.keyCycleCameraNext,
                                &settings.keyCycleCameraPrev, &settings.keyPause, &settings.keyRestart,
                                &settings.keyToggleDebug, &settings.keyConfirm
                            };
                            if (rebindingSlot >= 0 && rebindingSlot < 17)
                            {
                                *keyPtrs[rebindingSlot] = capturedKey;
                                saveSettings();
                            }
                        }
                        rebindingSlot = -1;
                    }
                }
                else
                {
                    ControllerControl capturedCtrl = ControllerControl::None;
                    bool cleared = false;
                    if (renderer.GetInput().WasKeyPressed(GLFW_KEY_ESCAPE))
                    {
                        rebindingSlot = -1;
                    }
                    else if (input.CaptureNextControllerControl(vrLeft, vrRight, settings.ctrlTriggerThreshold,
                                                                capturedCtrl, cleared, renderer.GetInput()))
                    {
                        ControllerControl* ctrlPtrs[] = {
                            &settings.ctrlIntake, &settings.ctrlShoot, &settings.ctrlAltShoot,
                            &settings.ctrlLiftIntake, &settings.ctrlFeedBall, &settings.ctrlToggleDriveFrame,
                            &settings.ctrlCycleCameraNext, &settings.ctrlCycleCameraPrev, &settings.ctrlPause,
                            &settings.ctrlRestart, &settings.ctrlRecenterVr, &settings.ctrlConfirm
                        };
                        if (rebindingSlot >= 0 && rebindingSlot < 12)
                        {
                            *ctrlPtrs[rebindingSlot] = capturedCtrl;
                            saveSettings();
                        }
                        rebindingSlot = -1;
                    }
                }
                actions = GameActions{};
            }
            else
            {
                actions = input.Poll(renderer.GetInput(), renderer.GetWindow(), settings,
                                     vrLeft, vrRight, inMenu && vrSession.IsActive());
            }

            if (actions.recenterVr && vrSession.IsActive())
            {
                VR::RecenterStageAnchor(vrAnchor, vrSession.GetLastHeadPoseStage());
            }
            if (actions.toggleDriveFrame)
            {
                drive.fieldCentric = !drive.fieldCentric;
                settings.fieldCentric = drive.fieldCentric;
                saveSettings();
            }
            if (actions.toggleDebug) showDebug = !showDebug;
            if (actions.cameraSelect >= 0)
                cameras.Select(static_cast<GameCameraMode>(actions.cameraSelect));
            if (actions.cycleCamera != 0) cameras.Cycle(actions.cycleCamera);
            if (actions.cameraSelect >= 0 || actions.cycleCamera != 0)
            {
                settings.cameraIndex = static_cast<int>(cameras.Mode());
                saveSettings();
            }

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
            {
                rebindingSlot = -1;
                menuPage = MenuPage::Main;
            }

            if (actions.restart && state != State::Menu) startCountdown();
            if (actions.confirm)
            {
                if (menuPage != MenuPage::Main &&
                    (state == State::Menu || state == State::Paused))
                {
                    rebindingSlot = -1;
                    menuPage = MenuPage::Main;
                }
                else if (state == State::Menu) startCountdown();
                else if (state == State::Paused) state = State::Playing;
                else if (state == State::Results) startCountdown();
            }

            // Countdown ticks on frame time with the world and the
            // match clock frozen; at zero the match clock starts.
            if (state == State::Countdown && countdown.Update(dt))
            {
                if (auto* matchCtl = world.GetMatchController())
                {
                    matchCtl->SetPostMatchSettleDuration(3.0);
                    matchCtl->StartMatch();
                }
                state = State::Playing;
            }
            if (state == State::Playing)
            {
                if (auto* matchCtl = world.GetMatchController();
                    matchCtl && MatchFlow::IsFinished(
                        fieldManifest.matchTiming,
                        matchCtl->MatchElapsedS()) &&
                    !matchCtl->IsPostMatchGrace())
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
            if (vrSession.IsActive())
            {
                double blueHeadingDeg = 0.0;
                if (auto stIt = fieldManifest.allianceStations.find("Blue2");
                    stIt != fieldManifest.allianceStations.end())
                {
                    blueHeadingDeg = stIt->second.camHeadingDeg;
                }
                drive.fieldReferenceYawRad = glm::radians(blueHeadingDeg);
            }
            else
            {
                drive.fieldReferenceYawRad = cameras.FacingHeadingRad();
            }
        });
        engine.SetRenderCallback([&](double)
        {
            if (renderer.ShouldClose()) return;
            if (slot->robot.flywheelSystem) slot->robot.flywheelSystem->RenderUpdate();
            if (slot->robot.swerveSystem) slot->robot.swerveSystem->RenderUpdate();
            for (const auto& rv : rollerVisuals)
            {
                if (rv.visualEntity == Core::ECS::Core::invalidEntity ||
                    rv.driverEntity == Core::ECS::Core::invalidEntity)
                    continue;
                auto* fw = scene.GetComponent<
                    Robot::Mechanisms::Components::FlywheelComponent>(rv.driverEntity);
                auto* t = scene.GetComponent<
                    Core::ECS::Components::TransformComponent>(rv.visualEntity);
                if (!fw || !t) continue;
                const double dirScale = rv.speedRatio * (rv.inverted ? -1.0 : 1.0);
                const float spinRad = static_cast<float>(fw->angularPositionRad * dirScale);
                t->rotation = glm::angleAxis(spinRad, rv.spinAxisLocal) * rv.baseLocalRot;
                if (rv.maxDiameterExpansionM > 1e-6 && rv.baseRadiusM > 1e-6)
                {
                    const double effR =
                        Robot::Mechanisms::Components::RollerComponent::ComputeEffectiveRadiusM(
                            rv.baseRadiusM, rv.maxDiameterExpansionM,
                            rv.expansionRefRpm, fw->angularVelocityRadPerSec * dirScale);
                    const float radialScale = static_cast<float>(effR / rv.baseRadiusM);
                    t->scale = glm::vec3(
                        rv.baseLocalScale.x * radialScale,
                        rv.baseLocalScale.y,
                        rv.baseLocalScale.z * radialScale);
                }
            }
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
            const bool inPostGrace = matchCtl && matchCtl->IsPostMatchGrace();

            HudState hudState = ComputeHudState(
                fieldManifest.matchTiming, displayMatchS, blueScore, redScore);
            if (state == State::Playing && inPostGrace)
            {
                hudState.phase = "Final Count";
                hudState.gameRemainingS = 0.0;
                hudState.shiftRemainingS = matchCtl->PostMatchGraceRemainingS();
            }

            MenuInfo menuInfo;
            menuInfo.blueScore = blueScore;
            menuInfo.redScore = redScore;
            menuInfo.qualityIndex = qualityIndex;
            menuInfo.fieldCentric = drive.fieldCentric;
            menuInfo.cameraName = cameras.Name();
            menuInfo.vrCompiledIn = VR::VrSession::IsOpenXrCompiledIn();
            menuInfo.vrActive = vrSession.IsActive();
            menuInfo.vrSeated = settings.vrSeated;
            menuInfo.vrStatus = vrStatusMsg;
            menuInfo.controllerConnected = actions.controllerConnected;
            menuInfo.vrControllerConnected = actions.vrControllerConnected;
            menuInfo.settings = &settings;
            menuInfo.rebindingSlot = &rebindingSlot;
            menuInfo.rebindingController = &rebindingController;
            menuInfo.settingsChanged = &settingsChanged;

            MenuResult desktopMenu;
            MenuResult vrMenu;
            auto drawGameUi = [&](MenuResult& outMenu)
            {
                if (state == State::Playing || state == State::Countdown)
                    DrawHud(hudState);
                if (state == State::Countdown)
                    DrawCountdown(countdown.DisplaySeconds());

                if (state == State::Menu || state == State::Paused)
                {
                    if (menuPage == MenuPage::Controls)
                        outMenu = DrawControlsScreen(menuInfo);
                    else if (menuPage == MenuPage::Quality)
                        outMenu = DrawQualityMenu(menuInfo);
                    else if (state == State::Menu)
                        outMenu = DrawMainMenu(menuInfo);
                    else
                        outMenu = DrawPauseMenu(menuInfo);
                }
                else if (state == State::Results)
                    outMenu = DrawResultsMenu(menuInfo);
            };

            drawGameUi(desktopMenu);

            const auto& hist = Telemetry::TelemetryManager::Get().GetFrameHistory();
            if (showDebug)
            {
                char buf[512];
                std::vector<std::string> lines;
                if (!hist.empty())
                {
                    const auto& fh = hist.back();
                    const auto& gs = renderer.GetGpuFrameStats();
                    const double fps = fh.totalFrameMs > 1e-3 ? (1000.0 / fh.totalFrameMs) : 0.0;
                    std::snprintf(buf, sizeof(buf),
                        "Perf: %.1f FPS | frame=%.1f ms (phys=%.1f upd=%.1f rnd=%.1f pres=%.1f) | dc=%u tris=%llu",
                        fps, fh.totalFrameMs, fh.physicsMs, fh.updateMs, fh.renderMs, fh.presentMs,
                        gs.drawCalls, static_cast<unsigned long long>(gs.trianglesSubmitted));
                    lines.emplace_back(buf);
                }
                lines.push_back("Field: " + fieldStatus);
                if (feedSpawnerIndex >= 0)
                {
                    const auto& sp =
                        fieldManifest.pieceSpawners[feedSpawnerIndex];
                    const int stock = world.GetPieceManager()
                        ? world.GetPieceManager()->SpawnerStock(
                              feedSpawnerIndex)
                        : 0;
                    std::snprintf(buf, sizeof(buf),
                        "Human player: %s stock %d (F feeds now)",
                        sp.name.c_str(), stock);
                    lines.emplace_back(buf);
                }
                lines.push_back("Mechanisms:" + mechStatus);
                std::snprintf(buf, sizeof(buf),
                    "Limelight (analytical): %s, %d tags",
                    cameraStatus.c_str(),
                    static_cast<int>(loadedTagCount));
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
                if (vrSession.IsActive())
                {
                    const auto& lCtrlDbg = vrSession.GetLeftController();
                    const auto& rCtrlDbg = vrSession.GetRightController();
                    std::snprintf(buf, sizeof(buf),
                        "VR L(act=%d aim=%d stk=%.2f,%.2f) R(act=%d stk=%.2f,%.2f) -> drv=(%.2f,%.2f,%.2f)",
                        lCtrlDbg.active ? 1 : 0, lCtrlDbg.aimPoseValid ? 1 : 0,
                        lCtrlDbg.thumbstick.x, lCtrlDbg.thumbstick.y,
                        rCtrlDbg.active ? 1 : 0,
                        rCtrlDbg.thumbstick.x, rCtrlDbg.thumbstick.y,
                        actions.driveForward, actions.driveLeft, actions.rotate);
                    lines.emplace_back(buf);
                }
                DrawDebugOverlay(lines);
            }
            renderer.EndFrame();
            if (cliProfileFrames) glFinish();

            // Render OpenXR Stereo Eye Views + VR HUD/Menus Quad when VR headset is active
            if (vrSession.IsActive())
            {
                bool submitHudQuad = false;
                if (vrSession.ShouldRenderFrame())
                {
                    std::array<VR::VrEyeView, 2> eyeViews{};
                    glm::mat4 cycView{ 1.0f };
                    float unionFovDeg = 100.0f;
                    float unionAspect = 1.15f;
                    if (vrSession.LocateViewsAndControllers(
                            vrAnchor, 0.05f, 300.0f,
                            eyeViews, cycView, unionFovDeg, unionAspect))
                    {
                        const auto& rCtrl = vrSession.GetRightController();
                        const auto& lCtrl = vrSession.GetLeftController();
                        const auto& sub = renderSystemPtr->GetLastSubmission();
                        renderer.PrepareSharedShadowPass(sub, cycView, unionFovDeg, unionAspect, 0.05f);

                        const auto& aimCtrl = (rCtrl.active && rCtrl.aimPoseValid) ? rCtrl : lCtrl;
                        VR::VrHudRayHit hudHit{};
                        if (aimCtrl.active && aimCtrl.aimPoseValid)
                        {
                            hudHit = VR::VrHudSurface::IntersectAimRayWithQuad(aimCtrl.aimPoseStage, vrHudQuad);
                        }

                        for (int eye = 0; eye < 2; ++eye)
                        {
                            uint32_t eyeFbo = 0;
                            int eyeW = 0, eyeH = 0;
                            bool eyeIsSrgb = true;
                            if (!vrSession.AcquireEyeSwapchainFbo(eye, eyeFbo, eyeW, eyeH, eyeIsSrgb)) continue;

                            Renderer::ExternalViewRenderDesc desc{};
                            desc.targetFbo = eyeFbo;
                            desc.width = eyeW;
                            desc.height = eyeH;
                            desc.viewMat = eyeViews[eye].viewMat;
                            desc.projMat = eyeViews[eye].projMat;
                            desc.cameraPos = eyeViews[eye].eyePosWorld;
                            desc.fovDeg = unionFovDeg;
                            desc.nearPlane = 0.05f;
                            desc.updateShadows = false;
                            desc.sampleShadows = true;
                            desc.targetIsSrgb = eyeIsSrgb;
                            desc.blitDepthToTarget = true;
                            renderer.RenderExternalView(eye == 0 ? "game_vr_eye_0" : "game_vr_eye_1", desc, sub);

                            if (aimCtrl.active && aimCtrl.aimPoseValid && hudHit.hit &&
                                (state == State::Menu || state == State::Paused || state == State::Results))
                            {
                                const glm::vec3 rayStart = aimCtrl.aimPoseWorld.position;
                                const auto hitWorld = VR::TransformStagePoseToWorld(
                                    vrAnchor, VR::VrPose{ hudHit.hitPosStage, glm::quat(1.0f, 0.0f, 0.0f, 0.0f) });
                                Utils::DebugDraw::Line(rayStart, hitWorld.position,
                                    glm::vec3(0.25f, 0.85f, 1.0f), false);
                                glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(eyeFbo));
                                glViewport(0, 0, eyeW, eyeH);
                                renderer.FlushDebugDrawForView(
                                    eyeViews[eye].viewMat, eyeViews[eye].projMat, true);
                            }
                            vrSession.ReleaseEyeSwapchain(eye);
                        }

                        if (vrHudSurface.IsInitialized())
                        {
                            uint32_t hudFbo = 0;
                            int hudW = 0, hudH = 0;
                            if (vrSession.AcquireHudQuadFbo(hudFbo, hudW, hudH))
                            {
                                const float frameDt = std::clamp(ImGui::GetIO().DeltaTime, 1.0f / 240.0f, 0.05f);
                                vrHudSurface.RenderHudQuad(hudFbo, hudW, hudH, frameDt, aimCtrl, vrHudQuad, [&]()
                                {
                                    drawGameUi(vrMenu);
                                });
                                vrSession.ReleaseHudQuad();
                                submitHudQuad = true;
                            }
                        }
                    }
                }
                vrSession.EndFrame(submitHudQuad, vrHudQuad);
            }

            if (settingsChanged)
            {
                settingsChanged = false;
                saveSettings();
            }

            const bool benchPlaying = (cliBenchFrames > 0);
            if (benchPlaying)
            {
                if (state == State::Menu)
                {
                    resetMatch();
                    if (auto* mCtl = world.GetMatchController())
                    {
                        mCtl->SetPostMatchSettleDuration(3.0);
                        mCtl->StartMatch();
                    }
                    state = State::Playing;
                }
                if (--cliBenchFrames == 0) quit = true;
            }

            const MenuResult activeMenu = (vrMenu.action != MenuAction::None) ? vrMenu : desktopMenu;
            switch (activeMenu.action)
            {
            case MenuAction::Play:
            case MenuAction::Restart: startCountdown(); break;
            case MenuAction::Resume: state = State::Playing; break;
            case MenuAction::Quit: quit = true; break;
            case MenuAction::OpenControls: menuPage = MenuPage::Controls; break;
            case MenuAction::OpenQuality: menuPage = MenuPage::Quality; break;
            case MenuAction::Back: rebindingSlot = -1; menuPage = MenuPage::Main; break;
            case MenuAction::MainMenu:
                resetMatch();
                rebindingSlot = -1;
                menuPage = MenuPage::Main;
                state = State::Menu;
                break;
            case MenuAction::SetQuality: applyQuality(activeMenu.qualityIndex); break;
            case MenuAction::ToggleVr:
                if (vrSession.IsActive()) stopVrSessionFn();
                else startVrSessionFn();
                break;
            case MenuAction::ToggleVrSeated:
                settings.vrSeated = !settings.vrSeated;
                saveSettings();
                refreshVrAnchor();
                break;
            case MenuAction::RecenterVr:
                if (vrSession.IsActive())
                    VR::RecenterStageAnchor(vrAnchor, vrSession.GetLastHeadPoseStage());
                break;
            case MenuAction::None: break;
            }
        });
        presentLoading("Ready");
        if (cliProfileFrames)
        {
            Telemetry::SliceProfiler::Reset();
            Telemetry::SliceProfiler::SetFrameEnabled(true);
            Telemetry::SliceProfiler::SetEnabled(true);
        }
        const auto wallStart = std::chrono::steady_clock::now();
        engine.Run();
        const double wallSec = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - wallStart).count();
        if (cliProfileFrames)
        {
            const auto chassisDbg = Robot::LinkFrame::GetWorld(scene, slot->robot.chassisEntity, &world.GetJoltContext());
            const glm::dvec3 chassisNwu = Field::FieldCoords::EngineToWpiNwu(glm::dvec3(chassisDbg.position), fieldLengthM, fieldWidthM);
            std::printf("[GameStateProf] startPose=(%.2f,%.2f,%.1fdeg) posNwu=(%.2f,%.2f) velNwu=(%.2f,%.2f) gyroYaw=%.3f camIdx=%d fieldRefYaw=%.3f fc=%d | "
                "hasHub=%d hub=(%.2f,%.2f,%.2f) tags=%zu cam='%s' estValid=%d visTags=%d | "
                "solValid=%d inRange=%d reason='%s' | "
                "mech: turret=%d onTgt=%d fly=%d atSpd=%d hood=%d isSvo=%d hoodStl=%d hoodTgt=%.3f hoodAct=%.3f feed=%zu feeding=%d | "
                "actualFlyVel=%.2f tgtFlyVel=%.2f\n",
                startPose.xM, startPose.yM, startPose.headingDeg,
                chassisNwu.x, chassisNwu.y, chassisDbg.linearVelocity.z, chassisDbg.linearVelocity.x,
                slot->outputs.gyroYaw, settings.cameraIndex, drive.fieldReferenceYawRad, drive.fieldCentric ? 1 : 0,
                hasHub ? 1 : 0, hubTarget.x, hubTarget.y, hubTarget.z,
                loadedTagCount, cameraStatus.c_str(), estimate.valid ? 1 : 0, estimate.visibleTagCount,
                solution.valid ? 1 : 0, solution.turretInRange ? 1 : 0, solution.reason.c_str(),
                turret.turret.present ? 1 : 0, turret.GetStatus().onTarget ? 1 : 0,
                shooter.flywheel.present ? 1 : 0, shooter.GetStatus().flywheelAtSpeed ? 1 : 0,
                shooter.hood.present ? 1 : 0, shooter.hood.isServo ? 1 : 0, shooter.GetStatus().hoodSettled ? 1 : 0,
                shooter.GetStatus().targetHoodJointRad, shooter.GetStatus().actualHoodJointRad,
                shooter.feedRollers.size(), shooter.GetStatus().feeding ? 1 : 0,
                shooter.GetStatus().actualFlywheelJointRadPerSec, shooter.GetStatus().targetFlywheelJointRadPerSec);
            std::printf("[GameFixedProf] autoAimCalls=%llu autoAimMs=%.2f (avg=%.3f ms) worldStepMs=%.2f\n",
                static_cast<unsigned long long>(profAutoAimCalls),
                profAutoAimMs,
                profAutoAimCalls > 0 ? (profAutoAimMs / static_cast<double>(profAutoAimCalls)) : 0.0,
                profWorldStepMs);
            Telemetry::SliceProfiler::PrintFrameReport(std::cout);
            Telemetry::SliceProfiler::PrintSliceReport(std::cout, simTimeS, wallSec);
            Telemetry::SliceProfiler::SetFrameEnabled(false);
            Telemetry::SliceProfiler::SetEnabled(false);
        }
        vrHudSurface.Shutdown();
        vrSession.Shutdown();
        Telemetry::TelemetryManager::Get().Shutdown();
        return 0;
    }
}
