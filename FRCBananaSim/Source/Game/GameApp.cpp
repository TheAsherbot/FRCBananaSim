#include "Game/GameApp.h"
#include "Game/GameInput.h"
#include "Game/RobotLogic/DriveModule.h"
#include "Core/Engine.h"
#include "Core/SimulationWorld.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Field/FieldLoader.h"
#include "Playground/RobotSession.h"
#include "Renderer/Renderer.h"
#include "Renderer/Scene/FieldVisualBuilder.h"
#include "Renderer/Scene/RobotVisualBuilder.h"
#include "Renderer/Systems/RenderSystem.h"
#include "Telemetry/TelemeteryViewer/TelemetryManager.h"
#include "Utils/Log.h"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <imgui/imgui.h>
#include <filesystem>
#include <iostream>
#include <vector>

namespace FRCBananaSim::Game
{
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
        scene.AddSystem(std::move(renderSystem));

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
                Renderer::BuildFieldVisuals(scene, renderer, world.GetFieldManifest(),
                    pack, false, fieldVisuals, hasFieldGlb, fieldIndicators);
            }
            else fieldStatus = err;
            break;
        }

        auto& camera = renderer.GetCamera();
        camera.SetMode(Renderer::Camera::Mode::Orbit);
        camera.orbitDistance = 6.0f;
        camera.pitchDegrees = 35.0f;
        camera.yawDegrees = -90.0f;
        glm::vec3 lastChassisPos{ 0.0f };
        bool cameraAnchored = false;

        enum class State { Menu, Playing, Paused };
        State state = State::Menu;
        GameInput input;
        RobotLogic::DriveModule drive;
        GameActions actions;
        bool quit = false;

        auto resetMatch = [&]()
        {
            world.ClearAllGamePieces();
            world.ResetFieldPieces();
            // TODO(Phase 3): full match reset (robot pose/score/clock).
        };

        Core::Engine engine(Session::kOuterStepHz, 0.0);
        engine.SetFixedUpdateCallback([&](double dt)
        {
            if (state != State::Playing) return;
            Control::SimInputs inputs{};
            inputs.robotEnabled = true;
            drive.Apply(actions, slot->outputs.gyroYaw, slot->loadedSidecar,
                        slot->outputs, inputs);
            // Phase 2 stubs: intake/shoot/lift input is real, mechanism
            // modules land next phase. No duct-tape motor hacks here.
            world.SetSlotDirectInputs(0, inputs);
            world.Step(dt);
        });
        engine.SetUpdateCallback([&](double)
        {
            if (renderer.ShouldClose() || quit) { engine.RequestExit(); return; }
            actions = input.Poll(renderer.GetInput(), renderer.GetWindow());
            if (actions.toggleDriveFrame) drive.fieldCentric = !drive.fieldCentric;
            if (actions.pause && state == State::Playing) state = State::Paused;
            else if (actions.pause && state == State::Paused) state = State::Playing;
            if (actions.restart && state != State::Menu) { resetMatch(); state = State::Playing; }

            if (auto* ct = scene.GetComponent<Core::ECS::Components::TransformComponent>(
                    slot->robot.chassisEntity))
            {
                if (!cameraAnchored)
                {
                    camera.orbitTarget = ct->position + glm::vec3(0.0f, 0.3f, 0.0f);
                    cameraAnchored = true;
                }
                else camera.orbitTarget += ct->position - lastChassisPos;
                lastChassisPos = ct->position;
            }
        });
        engine.SetRenderCallback([&](double)
        {
            if (renderer.ShouldClose()) return;
            if (slot->robot.flywheelSystem) slot->robot.flywheelSystem->RenderUpdate();
            if (slot->robot.swerveSystem) slot->robot.swerveSystem->RenderUpdate();
            renderer.BeginFrame();
            scene.RenderUpdateSystems();
            renderer.FlushDebugDraw();

            const ImVec2 center(ImGui::GetIO().DisplaySize.x * 0.5f,
                                ImGui::GetIO().DisplaySize.y * 0.5f);
            if (state == State::Menu || state == State::Paused)
            {
                ImGui::SetNextWindowPos(center, ImGuiCond_Always, ImVec2(0.5f, 0.5f));
                ImGui::Begin(state == State::Menu ? "BananaGame" : "Paused", nullptr,
                    ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse);
                ImGui::Text("Field: %s", fieldStatus.c_str());
                ImGui::Text("WASD drive, arrows rotate, Shift intake, Space shoot, E lift");
                ImGui::Text("C: %s drive", drive.fieldCentric ? "field-centric" : "robot-centric");
                if (ImGui::Button(state == State::Menu ? "Play" : "Resume", ImVec2(220, 40)))
                    state = State::Playing;
                if (state == State::Paused && ImGui::Button("Restart", ImVec2(220, 40)))
                {
                    resetMatch();
                    state = State::Playing;
                }
                if (ImGui::Button("Quit", ImVec2(220, 40))) quit = true;
                ImGui::End();
            }
            else
            {
                ImGui::SetNextWindowPos(ImVec2(16, 16));
                ImGui::Begin("##hud", nullptr,
                    ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoDecoration);
                ImGui::Text("%s drive (C to toggle)%s",
                    drive.fieldCentric ? "Field-centric" : "Robot-centric",
                    actions.controllerConnected ? " | controller" : "");
                if (actions.intake) ImGui::Text("Intake (Phase 2)");
                if (actions.shoot) ImGui::Text("Shoot (Phase 2)");
                if (actions.liftIntake) ImGui::Text("Lift intake (Phase 2)");
                ImGui::End();
            }
            renderer.EndFrame();
        });
        engine.Run();
        Telemetry::TelemetryManager::Get().Shutdown();
        return 0;
    }
}
