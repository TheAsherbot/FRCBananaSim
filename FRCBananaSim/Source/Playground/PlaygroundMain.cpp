/**
 * @file PlaygroundMain.cpp
 * @brief Standalone executable runner for visual differential mechanism prototyping.
 */

#include "Core/Engine.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Systems/TransformPropagationSystem.h"
#include "Physics/PhysicsConfig.h"
#include "Physics/JoltContext.h"
#include "Renderer/Renderer.h"
#include "Renderer/Systems/RenderSystem.h"
#include "Playground/PlaygroundScene.h"
#include "Playground/RobotSession.h"
#include "Telemetry/TelemeteryViewer/TelemetryManager.h"
#include "Utils/Log.h"

#include <iostream>

using namespace FRCBananaSim::Core::ECS::Core;
using namespace FRCBananaSim::Playground;

int main(int argc, char* argv[])
{
    // 0. Select the robot for the runthrough scene (same CLI/config/
    // discovery as Main). Other scenes do not need a robot, so a failed
    // selection is reported in that scene instead of blocking startup.
    const auto robotSelection =
        FRCBananaSim::Session::ResolveRobotSelection(argc, argv);
    if (robotSelection.helpRequested)
    {
        std::cout << FRCBananaSim::Session::RobotSelectionUsage();
        return 0;
    }

    // 1. Initialize Telemetry Infrastructure
    FRCBananaSim::Telemetry::TelemetryManager::Get().Initialize();
    FRCBananaSim::Telemetry::TelemetryManager::Get().SetMode(FRCBananaSim::Telemetry::TelemetryMode::Minimal);

    // 2. Initialize 3D Hardware Renderer (1600x900 OpenGL 3.3 Core)
    FRCBananaSim::Renderer::Renderer renderer(1600, 900, "FRC Banana Simulator — Block 6 Physical Interaction Playground");
    if (!renderer.IsValid())
    {
        SIM_LOG_FATAL("Failed to initialize OpenGL renderer window");
        return -1;
    }

    // Configure 3D Camera Orbiting Centered on Block 6 Physical Rig
    auto& camera = renderer.GetCamera();
    camera.SetMode(FRCBananaSim::Renderer::Camera::Mode::Orbit);
    camera.orbitTarget = glm::vec3(0.0f, 0.85f, 0.2f);
    camera.orbitDistance = 2.6f;
    camera.pitchDegrees = 20.0f;
    camera.yawDegrees = -35.0f;

    // 3. Initialize Jolt Physics
    FRCBananaSim::Physics::JoltContext joltContext;
    if (!joltContext.Initialize())
    {
        SIM_LOG_FATAL("Failed to initialize Jolt Physics Context");
        return -1;
    }

    // 4. ECS Scene & Presentation Systems
    Scene scene;
    scene.SetFixedDeltaTime(FRCBananaSim::Physics::PhysicsConfig::fixedDeltaTime);
    scene.AddSystem(std::make_unique<FRCBananaSim::Core::ECS::Systems::TransformPropagationSystem>(scene));
    scene.AddSystem(std::make_unique<FRCBananaSim::Renderer::Systems::RenderSystem>(scene, renderer));

    // 5. Initialize the Playground Scene
    PlaygroundScene playground;
    if (robotSelection.ok)
        playground.SetRobotPaths(robotSelection.paths);
    else
        playground.SetRobotSelectionError(robotSelection.error);
    playground.SetCamera(&camera);
    if (!playground.Initialize(scene, joltContext))
    {
        SIM_LOG_FATAL("Failed to initialize Differential Mechanism Playground");
        return -1;
    }

    std::cout << "===================================================================\n";
    std::cout << "  FRC Banana Simulator: Block 6 Physical Interaction Playground Ready\n";
    std::cout << "  Orbit Camera: Hold Right Mouse Button + Drag to rotate\n";
    std::cout << "  Zoom: Mouse Scroll Wheel\n";
    std::cout << "===================================================================\n";

    // 6. Fixed outer step loop (robot plant substeps at the constant
    // 1 kHz rate inside PlaygroundScene; see RobotSession.h).
    FRCBananaSim::Core::Engine engine(
        FRCBananaSim::Session::kOuterStepHz, 0.0);

    engine.SetFixedUpdateCallback([&](double dt)
        {
            playground.FixedUpdate(dt);
        });

    // 7. Frame Update & Presentation Loop
    engine.SetUpdateCallback([&](double dt)
        {
            if (renderer.ShouldClose())
            {
                engine.RequestExit();
                return;
            }

            renderer.BeginFrame();

            // Step camera navigation
            camera.ProcessInput(renderer.GetInput(), static_cast<float>(dt));

            if (playground.cameraFocusRequested)
            {
                camera.orbitTarget = playground.cameraFocusTarget;
                camera.orbitDistance = playground.cameraFocusDistance;
                playground.cameraFocusRequested = false;
            }

            // Render 3D Scene Mesh Hierarchy
            scene.RenderUpdateSystems();

            // Submit 3D Debug Lines (Colliders, Rollers, Meters, Aiming Lasers, Trajectory Arcs)
            playground.RenderDebugVisuals();
            renderer.FlushDebugDraw();

            // Render Playground UI Overlay
            playground.RenderUI();

            renderer.EndFrame();
        });

    engine.Run();

    FRCBananaSim::Telemetry::TelemetryManager::Get().Shutdown();
    return 0;
}