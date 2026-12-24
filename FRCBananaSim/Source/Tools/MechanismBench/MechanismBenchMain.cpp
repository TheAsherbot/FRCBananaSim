/**
 * @file MechanismBenchMain.cpp
 * @brief Standalone executable entry point for MechanismBench.
 */

#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Systems/TransformPropagationSystem.h"
#include "Core/Engine.h"
#include "Physics/JoltContext.h"
#include "Physics/PhysicsConfig.h"
#include "Playground/RobotSession.h"
#include "Renderer/Renderer.h"
#include "Renderer/Systems/RenderSystem.h"
#include "Telemetry/TelemeteryViewer/TelemetryManager.h"
#include "Tools/MechanismBench/MechanismBenchApp.h"
#include "Utils/Log.h"

#include <imgui/imgui.h>
#include <implot.h>

#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

namespace
{
    int RunSmokeTest()
    {
        using namespace FRCBananaSim;
        using namespace FRCBananaSim::Tools::MechanismBench;

        Telemetry::TelemetryManager::Get().Initialize();
        Telemetry::TelemetryManager::Get().SetMode(Telemetry::TelemetryMode::Minimal);

        IMGUI_CHECKVERSION();
        ImGuiContext* imguiCtx = ImGui::CreateContext();
        ImPlotContext* implotCtx = ImPlot::CreateContext();
        if (!imguiCtx || !implotCtx)
        {
            std::fprintf(stderr, "MechanismBench smoke test failed: ImGui/ImPlot init error.\n");
            if (implotCtx) ImPlot::DestroyContext(implotCtx);
            if (imguiCtx) ImGui::DestroyContext(imguiCtx);
            return 1;
        }

        Physics::JoltContext jolt;
        if (!jolt.Initialize())
        {
            std::fprintf(stderr, "MechanismBench smoke test failed: Jolt init error.\n");
            ImPlot::DestroyContext(implotCtx);
            ImGui::DestroyContext(imguiCtx);
            return 1;
        }

        Core::ECS::Core::Scene scene;
        scene.SetFixedDeltaTime(Physics::PhysicsConfig::fixedDeltaTime);
        scene.AddSystem(std::make_unique<Core::ECS::Systems::TransformPropagationSystem>(scene));

        const std::filesystem::path resDir = Session::Detail::FindResourcesDir();
        Session::RobotSelection sel;
        if (!resDir.empty() && std::filesystem::is_directory(resDir / "Robots" / "Reference2026"))
        {
            sel.ok = true;
            sel.paths = Session::Detail::PathsForRobotDir(resDir / "Robots" / "Reference2026", resDir, "");
        }

        MechanismBenchApp app;
        if (!app.Initialize(scene, jolt, sel))
        {
            std::fprintf(stderr, "MechanismBench smoke test failed: App Initialize returned false.\n");
            ImPlot::DestroyContext(implotCtx);
            ImGui::DestroyContext(imguiCtx);
            return 1;
        }

        if (sel.ok && !app.GetAssembledRobot().isSuccess)
        {
            std::fprintf(stderr, "MechanismBench smoke test failed: Robot assembly unsuccessful: %s\n",
                app.GetAssembledRobot().errorMessage.c_str());
            app.Shutdown();
            ImPlot::DestroyContext(implotCtx);
            ImGui::DestroyContext(imguiCtx);
            return 1;
        }

        // Spawn a non-ball piece with gravity disabled and step 20 ticks
        auto& sp = app.GetSpawnerPanel().ActiveSpawner();
        sp.piece = BuiltInGamePiecePresets().at(1); // 2024 Note (Torus)
        sp.applyGravity = false;
        app.SpawnFromConfig(sp);
        for (int i = 0; i < 20; ++i)
        {
            app.FixedUpdate(Physics::PhysicsConfig::fixedDeltaTime);
        }

        // Full-field reference: colliders load headless (no renderer),
        // field pieces are not auto-spawned, clear removes the bodies.
        std::string loadedFieldPath;
        for (const auto& pack : DiscoverFieldPacks())
        {
            if (app.LoadFieldPack(pack.fieldJsonPath, false) &&
                app.FieldColliderBodyCount() > 0)
            {
                loadedFieldPath = pack.fieldJsonPath;
                break;
            }
        }
        if (!loadedFieldPath.empty())
        {
            if (!app.HasField())
            {
                std::fprintf(stderr, "MechanismBench smoke test failed: field not loaded.\n");
                app.Shutdown(); ImPlot::DestroyContext(implotCtx); ImGui::DestroyContext(imguiCtx);
                return 1;
            }
            for (int i = 0; i < 20; ++i)
                app.FixedUpdate(Physics::PhysicsConfig::fixedDeltaTime);
        }

        // Verify preset round-trip serialization in memory/temp
        const BenchPreset captured = app.CaptureBenchPreset();
        if (!loadedFieldPath.empty() &&
            (!captured.fieldEnabled || captured.fieldJsonPath != loadedFieldPath))
        {
            std::fprintf(stderr, "MechanismBench smoke test failed: preset lost field selection.\n");
            app.Shutdown(); ImPlot::DestroyContext(implotCtx); ImGui::DestroyContext(imguiCtx);
            return 1;
        }
        const std::filesystem::path tmpPreset = std::filesystem::temp_directory_path() / "bananasim_bench_smoke.bench.json";
        std::string err;
        if (!SaveBenchPreset(tmpPreset.string(), captured, err))
        {
            std::fprintf(stderr, "MechanismBench smoke test failed: SaveBenchPreset error: %s\n", err.c_str());
            app.Shutdown();
            ImPlot::DestroyContext(implotCtx);
            ImGui::DestroyContext(imguiCtx);
            return 1;
        }
        BenchPreset reloaded;
        if (!LoadBenchPreset(tmpPreset.string(), reloaded, err))
        {
            std::fprintf(stderr, "MechanismBench smoke test failed: LoadBenchPreset error: %s\n", err.c_str());
            std::filesystem::remove(tmpPreset);
            app.Shutdown();
            ImPlot::DestroyContext(implotCtx);
            ImGui::DestroyContext(imguiCtx);
            return 1;
        }
        std::filesystem::remove(tmpPreset);
        if (!loadedFieldPath.empty() &&
            (!reloaded.fieldEnabled || reloaded.fieldJsonPath != loadedFieldPath))
        {
            std::fprintf(stderr, "MechanismBench smoke test failed: field preset round-trip.\n");
            app.Shutdown(); ImPlot::DestroyContext(implotCtx); ImGui::DestroyContext(imguiCtx);
            return 1;
        }
        app.ClearField();
        if (app.HasField() || app.FieldColliderBodyCount() != 0)
        {
            std::fprintf(stderr, "MechanismBench smoke test failed: field clear leaked bodies.\n");
            app.Shutdown(); ImPlot::DestroyContext(implotCtx); ImGui::DestroyContext(imguiCtx);
            return 1;
        }
        // Reload after clear (switching fields) must recreate colliders.
        if (!loadedFieldPath.empty() &&
            (!app.LoadFieldPack(loadedFieldPath, false) || app.FieldColliderBodyCount() == 0))
        {
            std::fprintf(stderr, "MechanismBench smoke test failed: field reload after clear.\n");
            app.Shutdown(); ImPlot::DestroyContext(implotCtx); ImGui::DestroyContext(imguiCtx);
            return 1;
        }

        app.Shutdown();
        ImPlot::DestroyContext(implotCtx);
        ImGui::DestroyContext(imguiCtx);
        Telemetry::TelemetryManager::Get().Shutdown();
        return 0;
    }
}

int main(int argc, char* argv[])
{
    bool smokeTest = false;
    std::string presetPath;
    std::vector<char*> filteredArgv;
    filteredArgv.push_back(argv[0]);

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i] ? argv[i] : "";
        if (arg == "--smoke-test")
        {
            smokeTest = true;
        }
        else if (arg == "--preset" && i + 1 < argc)
        {
            presetPath = argv[++i];
        }
        else if (arg.rfind("--preset=", 0) == 0)
        {
            presetPath = arg.substr(9);
        }
        else
        {
            filteredArgv.push_back(argv[i]);
        }
    }

    if (smokeTest)
    {
        return RunSmokeTest();
    }

    const auto robotSelection = FRCBananaSim::Session::ResolveRobotSelection(
        static_cast<int>(filteredArgv.size()), filteredArgv.data());
    if (robotSelection.helpRequested)
    {
        std::cout << FRCBananaSim::Session::RobotSelectionUsage()
                  << "  --preset <path>      Load a saved .bench.json preset on startup.\n"
                  << "  --smoke-test         Run headless initialization smoke check and exit.\n";
        return 0;
    }

    FRCBananaSim::Telemetry::TelemetryManager::Get().Initialize();
    FRCBananaSim::Telemetry::TelemetryManager::Get().SetMode(FRCBananaSim::Telemetry::TelemetryMode::Minimal);

    FRCBananaSim::Renderer::Renderer renderer(1600, 900, "FRC Banana Simulator — MechanismBench");
    if (!renderer.IsValid())
    {
        SIM_LOG_FATAL("Failed to initialize OpenGL renderer window");
        return -1;
    }

    auto& camera = renderer.GetCamera();
    camera.SetMode(FRCBananaSim::Renderer::Camera::Mode::Orbit);
    camera.orbitTarget = glm::vec3(0.0f, 0.35f, 0.0f);
    camera.orbitDistance = 2.0f;
    camera.pitchDegrees = 20.0f;
    camera.yawDegrees = -35.0f;

    FRCBananaSim::Physics::JoltContext joltContext;
    if (!joltContext.Initialize())
    {
        SIM_LOG_FATAL("Failed to initialize Jolt Physics Context");
        return -1;
    }

    FRCBananaSim::Core::ECS::Core::Scene scene;
    scene.SetFixedDeltaTime(FRCBananaSim::Physics::PhysicsConfig::fixedDeltaTime);
    scene.AddSystem(std::make_unique<FRCBananaSim::Core::ECS::Systems::TransformPropagationSystem>(scene));
    scene.AddSystem(std::make_unique<FRCBananaSim::Renderer::Systems::RenderSystem>(scene, renderer));

    FRCBananaSim::Tools::MechanismBench::MechanismBenchApp app;
    if (!app.Initialize(scene, joltContext, robotSelection, presetPath, &renderer))
    {
        SIM_LOG_WARN("MechanismBench started without an active rig; select a robot/mechanism in UI.");
    }

    FRCBananaSim::Core::Engine engine(FRCBananaSim::Session::kOuterStepHz, 0.0);
    engine.SetFixedUpdateCallback([&](double dt) {
        app.FixedUpdate(dt);
    });

    engine.SetUpdateCallback([&](double dt) {
        if (renderer.ShouldClose())
        {
            engine.RequestExit();
            return;
        }

        renderer.BeginFrame();
        camera.ProcessInput(renderer.GetInput(), static_cast<float>(dt));

        if (app.cameraFocusRequested)
        {
            camera.orbitTarget = app.cameraFocusTarget;
            camera.orbitDistance = app.cameraFocusDistance;
            app.cameraFocusRequested = false;
        }

        app.RenderUpdate(camera, renderer.GetWindow(), dt);
        scene.RenderUpdateSystems();
        app.RenderDebugVisuals();
        renderer.FlushDebugDraw();
        app.RenderUI();
        renderer.EndFrame();
    });

    engine.Run();
    app.Shutdown();
    FRCBananaSim::Telemetry::TelemetryManager::Get().Shutdown();
    return 0;
}
