/**
 * @file PhysicsComparisonDemoMain.cpp
 * @brief Side-by-side 3D visual comparison of Level 1 (Jolt Tuned), Level 2 (Hybrid Tiered),
 *        and Level 3 (Custom Sphere Solver) across all 4 required contact scenarios.
 */

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <implot.h>
#include "backend/imgui_impl_glfw.h"
#include "backend/imgui_impl_opengl3.h"

#include "Core/SimulationWorld.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Field/FieldLoader.h"
#include "Field/FieldSchema.h"
#include "Field/PieceManager.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Physics/PhysicsConfig.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Playground/RobotSession.h"
#include "Renderer/Camera.h"
#include "Renderer/Renderer.h"
#include "Renderer/Scene/FieldVisualBuilder.h"
#include "Renderer/Scene/RobotVisualBuilder.h"
#include "Renderer/Scene/ViewportCameraController.h"
#include "Renderer/Systems/RenderSystem.h"
#include "Robot/DeviceSlotMap.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyLockInterface.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace
{
    using namespace FRCBananaSim;

    enum class DemoScenario : int
    {
        BallToBall = 0,
        BallToField = 1,
        BallToRobotExterior = 2,
        BallToRobotInterior = 3,
        BallsIdle = 4,
        Count = 5
    };

    const char* ScenarioLabel(DemoScenario sc)
    {
        switch (sc)
        {
        case DemoScenario::BallToBall: return "1. Ball-to-Ball Contact (~500 Balls)";
        case DemoScenario::BallToField: return "2. Ball-to-Field Contact (Block_Field, ~500 Balls)";
        case DemoScenario::BallToRobotExterior: return "3. Ball-to-Exterior Robot Geometry (~500 Balls)";
        case DemoScenario::BallToRobotInterior: return "4. Ball-to-Interior Robot (Intake + Hopper + Shooter)";
        case DemoScenario::BallsIdle: return "5. Balls Idle (~500 Settled Balls)";
        default: return "Unknown";
        }
    }

    const char* ScenarioShortName(DemoScenario sc)
    {
        switch (sc)
        {
        case DemoScenario::BallToBall: return "1: Ball-Ball";
        case DemoScenario::BallToField: return "2: Ball-Field";
        case DemoScenario::BallToRobotExterior: return "3: Robot Exterior";
        case DemoScenario::BallToRobotInterior: return "4: Robot Interior";
        case DemoScenario::BallsIdle: return "5: Balls Idle";
        default: return "?";
        }
    }

    struct TierMetadata
    {
        const char* title;
        const char* viewportId;
        Physics::BallPhysicsMode mode;
        ImVec4 accentColor;
    };

    constexpr std::array<TierMetadata, 3> kTiers = { {
        { "Level 1: Jolt Tuned (Ref)", "demo_lvl1", Physics::BallPhysicsMode::JoltLevel1, ImVec4(0.35f, 0.78f, 1.0f, 1.0f) },
        { "Level 2: Hybrid Tiered", "demo_lvl2", Physics::BallPhysicsMode::HybridLevel2, ImVec4(0.95f, 0.78f, 0.25f, 1.0f) },
        { "Level 3: Custom Solver", "demo_lvl3", Physics::BallPhysicsMode::CustomSolverLevel3, ImVec4(0.35f, 0.92f, 0.52f, 1.0f) }
    } };

    void GlfwErrorCallback(int error, const char* description)
    {
        std::fprintf(stderr, "GLFW error (%d): %s\n", error, description ? description : "(null)");
    }

    glm::vec3 WorldNwuToEngine(const Core::SimulationWorld& world, const glm::dvec3& pNwu)
    {
        if (world.HasFieldManifest())
        {
            return glm::vec3(Field::FieldCoords::WpiNwuToEngine(
                pNwu, world.GetFieldManifest().fieldLengthM, world.GetFieldManifest().fieldWidthM));
        }
        return glm::vec3(Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(pNwu));
    }

    glm::dvec3 GetRobotPosNwu(const Core::SimulationWorld& world, uint32_t slotIdx)
    {
        const auto* slot = world.GetSlot(slotIdx);
        if (!slot || slot->robot.chassisEntity == Core::ECS::Core::invalidEntity) return {};
        const auto* tc = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(slot->robot.chassisEntity);
        if (!tc) return {};
        if (world.HasFieldManifest())
        {
            return Field::FieldCoords::EngineToWpiNwu(
                glm::dvec3(tc->position), world.GetFieldManifest().fieldLengthM, world.GetFieldManifest().fieldWidthM);
        }
        return Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(tc->position));
    }

    double GetRobotHeadingDeg(const Core::SimulationWorld& world, uint32_t slotIdx)
    {
        const auto* slot = world.GetSlot(slotIdx);
        if (!slot || slot->robot.chassisEntity == Core::ECS::Core::invalidEntity) return 0.0;
        const auto* tc = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(slot->robot.chassisEntity);
        if (!tc) return 0.0;
        const glm::dquat qNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineQuatToNWU(glm::dquat(tc->rotation));
        const double siny = 2.0 * (qNwu.w * qNwu.z + qNwu.x * qNwu.y);
        const double cosy = 1.0 - 2.0 * (qNwu.y * qNwu.y + qNwu.z * qNwu.z);
        return std::atan2(siny, cosy) * 180.0 / 3.14159265358979323846;
    }

    std::filesystem::path ResolveBlockFieldJson(std::filesystem::path& outPackDir)
    {
        const auto resDir = Session::Detail::FindResourcesDir();
        if (auto pack = Field::DiscoverFieldPack("Block_Field", resDir))
        {
            outPackDir = *pack;
            return *pack / "field.json";
        }
        return {};
    }

    struct BallSample
    {
        glm::vec3 pos{ 0.0f };
        float speed = 0.0f;
    };

    void CollectBallSamples(Core::SimulationWorld& world, std::vector<BallSample>& outSamples)
    {
        outSamples.clear();
        auto& scene = world.GetScene();
        const bool useCustom = (world.GetBallPhysicsMode() == Physics::BallPhysicsMode::CustomSolverLevel3);
        const auto& lockIf = world.GetJoltContext().GetPhysicsSystem().GetBodyLockInterfaceNoLock();

        scene.Each<Interaction::Components::GamePieceComponent>(
            [&](Core::ECS::Core::Entity e, Interaction::Components::GamePieceComponent& gp)
        {
            const auto* tc = scene.GetComponent<Core::ECS::Components::TransformComponent>(e);
            if (!tc) return;
            BallSample s;
            s.pos = tc->position;
            if (useCustom || gp.customSolverManaged)
            {
                s.speed = glm::length(gp.linearVelocity);
            }
            else
            {
                const auto* rb = scene.GetComponent<Physics::Components::RigidBodyComponent>(e);
                const JPH::Body* jb = (rb && !rb->bodyID.IsInvalid()) ? lockIf.TryGetBody(rb->bodyID) : nullptr;
                if (jb && jb->IsInBroadPhase())
                {
                    const JPH::Vec3 v = jb->GetLinearVelocity();
                    s.speed = std::sqrt(v.GetX() * v.GetX() + v.GetY() * v.GetY() + v.GetZ() * v.GetZ());
                }
                else
                {
                    s.speed = glm::length(gp.linearVelocity);
                }
            }
            outSamples.push_back(s);
        });
    }

    struct ParityMetrics
    {
        double rmsPosDeltaMm = 0.0;
        double maxPosDeltaMm = 0.0;
        double maxSpeedDeltaMps = 0.0;
        double robotPosDeltaMm = 0.0;
        double robotHeadingDeltaDeg = 0.0;
        double maxBallHeightM = 0.0;
    };

    constexpr int kHistoryCap = 240;

    struct TierInstance
    {
        std::unique_ptr<Core::SimulationWorld> world;
        std::unique_ptr<Renderer::Systems::RenderSystem> renderSystem;
        std::vector<Core::ECS::Core::Entity> fieldVisualEntities;
        std::vector<std::pair<Core::ECS::Core::Entity, int>> fieldIndicators;
        Renderer::RobotVisualSets robotVisuals;
        std::vector<Renderer::RollerVisualBinding> rollerVisuals;
        Renderer::ViewportCameraController camera;
        Renderer::RenderFrameSubmission submission;

        std::vector<BallSample> samples;
        Physics::BallSolverStats stats{};
        ParityMetrics parity{};

        double lastStepWallMs = 0.0;
        double emaStepWallMs = 0.0;
        double minStepWallMs = 1e9;
        double peak3StepWallMs = 0.0;
        double prev1Ms = 0.0;
        double prev2Ms = 0.0;
        double totalStepWallS = 0.0;
        uint64_t stepCount = 0;

        std::array<float, kHistoryCap> stepMsHistory{};
        int historyWriteIdx = 0;
        int historyCount = 0;

        void PushHistory(float stepMs)
        {
            if (stepCount >= 3)
            {
                minStepWallMs = std::min(minStepWallMs, static_cast<double>(stepMs));
                peak3StepWallMs = std::max(peak3StepWallMs, (prev2Ms + prev1Ms + static_cast<double>(stepMs)) / 3.0);
            }
            prev2Ms = prev1Ms;
            prev1Ms = static_cast<double>(stepMs);
            stepMsHistory[static_cast<size_t>(historyWriteIdx)] = stepMs;
            historyWriteIdx = (historyWriteIdx + 1) % kHistoryCap;
            historyCount = std::min(historyCount + 1, kHistoryCap);
        }
    };

    class PhysicsComparisonDemoApp
    {
    public:
        bool Initialize(Renderer::Renderer* renderer, const Session::RobotPaths& robotPaths, DemoScenario initialScenario)
        {
            renderer_ = renderer;
            robotPaths_ = robotPaths;
            fieldJsonPath_ = ResolveBlockFieldJson(fieldPackDir_);
            if (fieldJsonPath_.empty() || !Field::LoadFieldManifest(fieldJsonPath_.string(), blockFieldManifest_, lastError_))
            {
                hasBlockField_ = false;
            }
            else
            {
                // Demo spawns its own controlled 500 balls;
                // field-pack pieces would pollute the comparison.
                blockFieldManifest_.spawnPiecesOnLoad = false;
                hasBlockField_ = true;
            }
            return BuildScenario(initialScenario);
        }

        void Shutdown()
        {
            if (renderer_)
            {
                renderer_->ClearViewports();
            }
            for (auto& tier : tiers_)
            {
                tier.renderSystem.reset();
                if (tier.world)
                {
                    tier.world->Shutdown();
                    tier.world.reset();
                }
            }
        }

        bool BuildScenario(DemoScenario sc)
        {
            if (renderer_)
            {
                renderer_->ClearViewports();
            }
            currentScenario_ = sc;
            simStepIndex_ = 0;
            lastError_.clear();

            for (size_t i = 0; i < 3; ++i)
            {
                auto& t = tiers_[i];
                t.renderSystem.reset();
                if (t.world)
                {
                    t.world->Shutdown();
                    t.world.reset();
                }
                t.fieldVisualEntities.clear();
                t.fieldIndicators.clear();
                t.robotVisuals = {};
                t.rollerVisuals.clear();
                t.samples.clear();
                t.stats = {};
                t.parity = {};
                t.lastStepWallMs = 0.0;
                t.emaStepWallMs = 0.0;
                t.minStepWallMs = 1e9;
                t.peak3StepWallMs = 0.0;
                t.prev1Ms = 0.0;
                t.prev2Ms = 0.0;
                t.totalStepWallS = 0.0;
                t.stepCount = 0;
                t.historyWriteIdx = 0;
                t.historyCount = 0;

                t.world = std::make_unique<Core::SimulationWorld>();
                if (!t.world->Initialize(/*createDefaultGround=*/true, /*deterministicPhysics=*/true))
                {
                    lastError_ = "Failed to initialize SimulationWorld.";
                    return false;
                }
                t.world->SetBallPhysicsMode(kTiers[i].mode);
                t.renderSystem = std::make_unique<Renderer::Systems::RenderSystem>(t.world->GetScene(), *renderer_);

                if ((sc == DemoScenario::BallToField || sc == DemoScenario::BallToRobotExterior || sc == DemoScenario::BallsIdle) && hasBlockField_)
                {
                    if (!t.world->LoadField(blockFieldManifest_))
                    {
                        lastError_ = "Failed to load Block_Field manifest.";
                        return false;
                    }
                    bool hasGlb = false;
                    Renderer::BuildFieldVisuals(
                        t.world->GetScene(), *renderer_, t.world->GetFieldManifest(), fieldPackDir_,
                        /*hideSolidMeshes=*/false, t.fieldVisualEntities, hasGlb, t.fieldIndicators);
                }

                // Populate scenario entities & robots identically across all 3 tiers
                if (sc == DemoScenario::BallToBall)
                {
                    PopulateBallToBallScenario(*t.world);
                }
                else if (sc == DemoScenario::BallToField)
                {
                    PopulateBallToFieldScenario(*t.world);
                }
                else if (sc == DemoScenario::BallToRobotExterior)
                {
                    if (!PopulateRobotExteriorScenario(*t.world, t)) return false;
                }
                else if (sc == DemoScenario::BallToRobotInterior)
                {
                    if (!PopulateRobotInteriorScenario(*t.world, t)) return false;
                }
                else if (sc == DemoScenario::BallsIdle)
                {
                    PopulateBallsIdleScenario(*t.world);
                }

                t.stats = t.world->GetBallSolverStats();
                ApplyCameraPresetToTier(t, sc);
            }

            if (syncCameras_)
            {
                tiers_[1].camera.SyncFrom(tiers_[0].camera);
                tiers_[2].camera.SyncFrom(tiers_[0].camera);
            }
            UpdateVisibilityMode();
            UpdateMetricsAndSubmissions();
            return true;
        }

        void StepSimOnce()
        {
            const double dtS = Physics::PhysicsConfig::fixedDeltaTime; // 0.005 s (200 Hz)
            Control::SimInputs inputs{};
            BuildScenarioInputs(currentScenario_, simStepIndex_, inputs);

            for (size_t i = 0; i < 3; ++i)
            {
                auto& t = tiers_[i];
                if (!t.world) continue;
                if (t.world->GetSlot(0))
                {
                    t.world->SetSlotDirectInputs(0, inputs);
                }

                const auto t0 = std::chrono::steady_clock::now();
                t.world->Step(dtS);
                const auto t1 = std::chrono::steady_clock::now();

                const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
                t.lastStepWallMs = ms;
                t.emaStepWallMs = (t.stepCount == 0) ? ms : (0.90 * t.emaStepWallMs + 0.10 * ms);
                t.totalStepWallS += ms * 0.001;
                ++t.stepCount;
                t.PushHistory(static_cast<float>(ms));
            }
            ++simStepIndex_;
        }

        void Update(double realDtS, bool forceStepFrame = false)
        {
            if (paused_ && !forceStepFrame)
            {
                UpdateMetricsAndSubmissions();
                return;
            }

            constexpr double kPhysicsDt = Physics::PhysicsConfig::fixedDeltaTime;
            int stepsToRun = 0;
            if (forceStepFrame)
            {
                stepsToRun = 4; // 20 ms
            }
            else
            {
                accumulatorS_ += std::clamp(realDtS, 0.0, 0.05) * static_cast<double>(simSpeed_);
                stepsToRun = static_cast<int>(std::floor(accumulatorS_ / kPhysicsDt));
                stepsToRun = std::clamp(stepsToRun, 0, 8);
                accumulatorS_ -= static_cast<double>(stepsToRun) * kPhysicsDt;
            }

            for (int s = 0; s < stepsToRun; ++s)
            {
                StepSimOnce();
            }

            // Keep follow camera tracking Level 1 robot smoothly
            if (followRobot_ && (currentScenario_ == DemoScenario::BallToRobotExterior || currentScenario_ == DemoScenario::BallToRobotInterior))
            {
                const glm::vec3 trackPos = GetRobotEnginePos(*tiers_[0].world);
                for (auto& t : tiers_)
                {
                    t.camera.UpdateFollow(trackPos);
                }
            }

            UpdateMetricsAndSubmissions();
        }

        void RenderUI()
        {
            const ImGuiViewport* mainVp = ImGui::GetMainViewport();
            ImGui::SetNextWindowPos(mainVp->Pos);
            ImGui::SetNextWindowSize(mainVp->Size);
            ImGui::Begin("##PhysicsComparisonRoot", nullptr,
                ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus);

            RenderTopControls();
            ImGui::Separator();

            const float availH = ImGui::GetContentRegionAvail().y;
            const float hudH = std::max(210.0f, std::min(285.0f, availH * 0.34f));
            const float vpH = std::max(220.0f, availH - hudH - 8.0f);

            RenderViewports(vpH);
            RenderMetricsHud(hudH);

            ImGui::End();
        }

        DemoScenario CurrentScenario() const { return currentScenario_; }
        const std::array<TierInstance, 3>& Tiers() const { return tiers_; }
        const std::string& LastError() const { return lastError_; }

    private:
        Session::BallParams DefaultDemoBallParams() const
        {
            Session::BallParams p;
            p.diameterM = 0.1524f;
            p.massKg = 0.2268f;
            p.friction = 0.85f;
            p.restitution = 0.45f;
            p.complianceK = 25000.0;
            p.colorRgb = glm::vec3(1.00f, 0.58f, 0.08f);
            p.spawnAsleep = false;
            return p;
        }

        void PopulateBallToBallScenario(Core::SimulationWorld& world)
        {
            // ~500 dynamic balls: a tight 4x10x10 pyramid drop + two horizontal colliding clusters
            const auto params = DefaultDemoBallParams();
            const float spacing = 0.160f;
            int spawned = 0;

            // Layer stack: 10 x 10 x 4 = 400 balls dropping & spreading on carpet
            for (int layer = 0; layer < 4; ++layer)
            {
                const float y = 0.085f + layer * 0.156f;
                for (int ix = 0; ix < 10; ++ix)
                {
                    for (int iz = 0; iz < 10; ++iz)
                    {
                        const float x = (ix - 4.5f) * spacing + ((layer & 1) ? 0.03f : 0.0f);
                        const float z = (iz - 4.5f) * spacing + ((layer & 1) ? 0.03f : 0.0f);
                        world.SpawnFreeGamePiece(glm::vec3(x, y, z), glm::vec3(0.0f), params);
                        ++spawned;
                    }
                }
            }

            // Counter-moving side clusters: 50 balls from -X and 50 balls from +X = 500 total
            for (int k = 0; k < 50; ++k)
            {
                const int row = k / 5;
                const int col = k % 5;
                const float zOff = (row - 4.5f) * 0.18f;
                const float yOff = 0.085f + (col % 2) * 0.16f;
                const float xMag = 1.65f + (col / 2) * 0.18f;
                world.SpawnFreeGamePiece(glm::vec3(-xMag, yOff, zOff), glm::vec3(+4.2f, 0.25f, 0.0f), params);
                world.SpawnFreeGamePiece(glm::vec3(+xMag, yOff, zOff), glm::vec3(-4.2f, 0.25f, 0.0f), params);
                spawned += 2;
            }
            (void)spawned;
        }

        void PopulateBallsIdleScenario(Core::SimulationWorld& world)
        {
            auto params = DefaultDemoBallParams();
            params.spawnAsleep = true;
            for (int i = 0; i < 500; ++i)
            {
                const int col = i % 25;
                const int row = i / 25;
                const double xNwu = 2.0 + row * 0.25;
                const double yNwu = 1.0 + col * 0.25;
                world.SpawnFreeGamePiece(WorldNwuToEngine(world, { xNwu, yNwu, 0.076 }), glm::vec3(0.0f), params);
            }
        }

        void PopulateBallToFieldScenario(Core::SimulationWorld& world)
        {
            // Field pieces are not spawned (spawnPiecesOnLoad=false);
            // spawn the full 500 volley balls aimed at walls, ramps & hub!
            auto params = DefaultDemoBallParams();
            params.colorRgb = glm::vec3(1.00f, 0.42f, 0.05f);

            const auto& man = world.GetFieldManifest();
            for (int i = 0; i < 500; ++i)
            {
                const int lane = i % 23;
                const int tier = i / 23;
                const double xNwu = 2.0 + (tier % 2) * 1.1;
                const double yNwu = 0.9 + (lane / 22.0) * (man.fieldWidthM - 1.8);
                const double zNwu = 0.55 + ((tier / 2) % 4) * 0.28;
                const double vx = (i % 3 == 0) ? -4.5 : +5.2;
                const double vy = ((lane % 2 == 0) ? 1.0 : -1.0) * 1.8;
                const glm::dvec3 pEng = Field::FieldCoords::WpiNwuToEngine({ xNwu, yNwu, zNwu }, man.fieldLengthM, man.fieldWidthM);
                const glm::vec3 vEng(static_cast<float>(vy), 0.8f, static_cast<float>(vx));
                world.SpawnFreeGamePiece(glm::vec3(pEng), vEng, params);
            }
        }

        bool ConfigureRobotVisuals(Core::SimulationWorld& world, TierInstance& t)
        {
            Core::RobotSlotConfig cfg;
            cfg.paths = robotPaths_;
            cfg.enableTransports = false;
            if (!world.ConfigureRobotSlot(0, cfg, lastError_))
            {
                return false;
            }
            auto* slot = world.GetSlot(0);
            if (!slot)
            {
                lastError_ = "Robot slot 0 missing after configure.";
                return false;
            }
            Renderer::BuildAutoVisualsForRobot(
                world.GetScene(),
                slot->robot,
                std::filesystem::path(robotPaths_.manifestPath).parent_path(),
                /*hideSolidMeshes=*/!showColliders_,
                /*renderRobotGlbMeshes=*/!showColliders_,
                /*renderBumpersOnGlb=*/true,
                t.robotVisuals,
                t.rollerVisuals,
                /*buildNetStrandEntities=*/true);
            Renderer::AttachSwerveWheelVisuals(world.GetScene(), slot->robot, t.robotVisuals, true);
            return true;
        }

        bool PopulateRobotExteriorScenario(Core::SimulationWorld& world, TierInstance& t)
        {
            if (!ConfigureRobotVisuals(world, t)) return false;

            if (world.HasFieldManifest())
            {
                world.TeleportRobot(0, glm::dvec3(6.30, 2.75, 0.002), 0.0, true);
            }
            else
            {
                world.TeleportRobot(0, glm::dvec3(0.0, 0.0, 0.002), 0.0, true);
            }

            // 500 floor balls ahead of the robot (field pieces not spawned)
            auto params = DefaultDemoBallParams();
            params.spawnAsleep = true;
            for (int i = 0; i < 500; ++i)
            {
                const int col = i % 20;
                const int row = i / 20;
                const double xNwu = 7.45 + row * 0.22;
                const double yNwu = 1.85 + col * 0.22;
                world.SpawnFreeGamePiece(WorldNwuToEngine(world, { xNwu, yNwu, 0.076 }), glm::vec3(0.0f), params);
            }
            return true;
        }

        bool PopulateRobotInteriorScenario(Core::SimulationWorld& world, TierInstance& t)
        {
            if (!ConfigureRobotVisuals(world, t)) return false;
            world.TeleportRobot(0, glm::dvec3(0.0, 0.0, 0.002), 0.0, true);

            // Warm up mechanisms 100 steps (0.5 s) cleanly across all tiers
            Control::SimInputs warm{};
            BuildScenarioInputs(DemoScenario::BallToRobotInterior, 0, warm);
            for (int w = 0; w < 100; ++w)
            {
                world.SetSlotDirectInputs(0, warm);
                world.Step(Physics::PhysicsConfig::fixedDeltaTime);
            }

            const auto params = DefaultDemoBallParams();
            // 6 balls in hopper/basket + 4 floor balls lined up directly into FrontIntake!
            const std::vector<glm::dvec3> interiorSpawns = {
                { 0.05,  0.00, 0.28 },
                { 0.22, -0.18, 0.28 },
                { 0.22,  0.18, 0.28 },
                { 0.14, -0.09, 0.28 },
                { 0.14,  0.09, 0.28 },
                { 0.32,  0.00, 0.30 },
                { 1.00,  0.00, 0.076 },
                { 1.30, -0.12, 0.076 },
                { 1.30,  0.12, 0.076 },
                { 1.65, -0.04, 0.076 },
            };
            for (const auto& sp : interiorSpawns)
            {
                world.SpawnFreeGamePiece(WorldNwuToEngine(world, sp), glm::vec3(0.0f), params);
            }
            return true;
        }

        void BuildScenarioInputs(DemoScenario sc, uint64_t stepIdx, Control::SimInputs& out) const
        {
            out = Control::SimInputs{};
            out.robotEnabled = true;

            if (sc == DemoScenario::BallToRobotExterior)
            {
                const double tS = static_cast<double>(stepIdx) * Physics::PhysicsConfig::fixedDeltaTime;
                const double driveV = (tS < 3.5) ? 8.0 : -4.0;
                for (uint32_t sw = 0; sw < Control::SWERVE_MODULE_COUNT; ++sw)
                {
                    out.motorCommands[Robot::DeviceSlotMap::SteerSlot(sw)].mode = Control::MotorControlMode::Voltage;
                    out.motorCommands[Robot::DeviceSlotMap::SteerSlot(sw)].demand = 0.0;
                    out.motorCommands[Robot::DeviceSlotMap::DriveSlot(sw)].mode = Control::MotorControlMode::Voltage;
                    out.motorCommands[Robot::DeviceSlotMap::DriveSlot(sw)].demand = driveV;
                }
            }
            else if (sc == DemoScenario::BallToRobotInterior)
            {
                // FrontIntake=+6V, BackIntake=-12V, BottomBasket=-9.6V, Funnel=+9V, Flywheel=+12V
                out.motorCommands[11].mode = Control::MotorControlMode::Voltage; out.motorCommands[11].demand = 12.0;
                out.motorCommands[12].mode = Control::MotorControlMode::Voltage; out.motorCommands[12].demand = 9.0;
                out.motorCommands[13].mode = Control::MotorControlMode::Voltage; out.motorCommands[13].demand = -9.6;
                out.motorCommands[14].mode = Control::MotorControlMode::Voltage; out.motorCommands[14].demand = 6.0;
                out.motorCommands[15].mode = Control::MotorControlMode::Voltage; out.motorCommands[15].demand = -12.0;

                const double tS = static_cast<double>(stepIdx) * Physics::PhysicsConfig::fixedDeltaTime;
                const double driveV = (tS < 1.8) ? 4.0 : 0.0;
                for (uint32_t sw = 0; sw < Control::SWERVE_MODULE_COUNT; ++sw)
                {
                    out.motorCommands[Robot::DeviceSlotMap::SteerSlot(sw)].mode = Control::MotorControlMode::Voltage;
                    out.motorCommands[Robot::DeviceSlotMap::SteerSlot(sw)].demand = 0.0;
                    out.motorCommands[Robot::DeviceSlotMap::DriveSlot(sw)].mode = Control::MotorControlMode::Voltage;
                    out.motorCommands[Robot::DeviceSlotMap::DriveSlot(sw)].demand = driveV;
                }
            }
        }

        glm::vec3 GetRobotEnginePos(const Core::SimulationWorld& world) const
        {
            const auto* slot = world.GetSlot(0);
            if (!slot || slot->robot.chassisEntity == Core::ECS::Core::invalidEntity) return glm::vec3(0.0f);
            const auto* tc = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(slot->robot.chassisEntity);
            return tc ? tc->position : glm::vec3(0.0f);
        }

        void ApplyCameraPresetToTier(TierInstance& t, DemoScenario sc)
        {
            if (sc == DemoScenario::BallToBall)
            {
                t.camera.ApplyPreset(Renderer::ViewportCameraPreset::IsoLocal, glm::vec3(0.0f));
                t.camera.GetCamera().orbitTarget = glm::vec3(0.0f, 0.25f, 0.0f);
                t.camera.GetCamera().orbitDistance = 4.5f;
            }
            else if (sc == DemoScenario::BallToField)
            {
                t.camera.ApplyPreset(Renderer::ViewportCameraPreset::FieldOverview, glm::vec3(0.0f),
                    hasBlockField_ ? blockFieldManifest_.fieldLengthM : 16.54,
                    hasBlockField_ ? blockFieldManifest_.fieldWidthM : 8.21);
            }
            else
            {
                const glm::vec3 rPos = GetRobotEnginePos(*t.world);
                t.camera.ApplyPreset(Renderer::ViewportCameraPreset::FollowRobot, rPos,
                    hasBlockField_ ? blockFieldManifest_.fieldLengthM : 16.54,
                    hasBlockField_ ? blockFieldManifest_.fieldWidthM : 8.21);
                t.camera.GetCamera().orbitTarget = rPos + glm::vec3(0.0f, 0.35f, 0.0f);
                t.camera.GetCamera().orbitDistance = (sc == DemoScenario::BallToRobotInterior) ? 3.2f : 4.2f;
            }
        }

        void UpdateVisibilityMode()
        {
            for (auto& t : tiers_)
            {
                if (!t.world || !t.world->GetSlot(0)) continue;
                Renderer::ApplyRobotVisualVisibility(
                    t.world->GetScene(),
                    t.robotVisuals,
                    /*hideSolidMeshes=*/!showColliders_,
                    /*renderRobotGlbMeshes=*/!showColliders_,
                    /*renderBumpersOnGlb=*/true);
            }
        }

        void UpdateMetricsAndSubmissions()
        {
            for (size_t i = 0; i < 3; ++i)
            {
                auto& t = tiers_[i];
                if (!t.world || !t.renderSystem) continue;

                if (auto* slot = t.world->GetSlot(0))
                {
                    if (slot->robot.flywheelSystem) slot->robot.flywheelSystem->RenderUpdate();
                    if (slot->robot.swerveSystem) slot->robot.swerveSystem->RenderUpdate();
                }
                t.world->GetScene().RenderUpdateSystems();
                t.renderSystem->BuildSubmission(t.submission);

                t.stats = t.world->GetBallSolverStats();
                CollectBallSamples(*t.world, t.samples);
            }

            // Compute parity metrics against Tier 0 (Level 1 Jolt reference)
            const auto& ref = tiers_[0];
            const glm::dvec3 refRobotPos = GetRobotPosNwu(*ref.world, 0);
            const double refRobotHdg = GetRobotHeadingDeg(*ref.world, 0);

            for (size_t i = 0; i < 3; ++i)
            {
                auto& t = tiers_[i];
                ParityMetrics m{};
                const size_t n = std::min(ref.samples.size(), t.samples.size());
                double sumSqM2 = 0.0;
                for (size_t bi = 0; bi < n; ++bi)
                {
                    const glm::vec3 dPos = t.samples[bi].pos - ref.samples[bi].pos;
                    const double dSq = static_cast<double>(glm::dot(dPos, dPos));
                    sumSqM2 += dSq;
                    m.maxPosDeltaMm = std::max(m.maxPosDeltaMm, std::sqrt(dSq) * 1000.0);
                    m.maxSpeedDeltaMps = std::max(m.maxSpeedDeltaMps,
                        std::abs(static_cast<double>(t.samples[bi].speed) - static_cast<double>(ref.samples[bi].speed)));
                    m.maxBallHeightM = std::max(m.maxBallHeightM, static_cast<double>(t.samples[bi].pos.y));
                }
                if (n > 0)
                {
                    m.rmsPosDeltaMm = std::sqrt(sumSqM2 / static_cast<double>(n)) * 1000.0;
                }
                if (t.world->GetSlot(0) && ref.world->GetSlot(0))
                {
                    const glm::dvec3 rPos = GetRobotPosNwu(*t.world, 0);
                    m.robotPosDeltaMm = glm::length(rPos - refRobotPos) * 1000.0;
                    double dh = GetRobotHeadingDeg(*t.world, 0) - refRobotHdg;
                    while (dh > 180.0) dh -= 360.0;
                    while (dh < -180.0) dh += 360.0;
                    m.robotHeadingDeltaDeg = std::abs(dh);
                }
                t.parity = m;
            }
        }

        void RenderTopControls()
        {
            ImGui::TextColored(ImVec4(0.98f, 0.85f, 0.25f, 1.0f), "FRC BananaSim - Physics Engine Comparison Demo");
            ImGui::SameLine();
            ImGui::Text("  |  Sim t = %.3f s  |", tiers_[0].world ? tiers_[0].world->SimTimeS() : 0.0);
            ImGui::SameLine();

            for (int si = 0; si < static_cast<int>(DemoScenario::Count); ++si)
            {
                const DemoScenario sc = static_cast<DemoScenario>(si);
                const bool active = (sc == currentScenario_);
                if (active) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.52f, 0.82f, 1.0f));
                if (ImGui::Button(ScenarioShortName(sc)))
                {
                    BuildScenario(sc);
                }
                if (active) ImGui::PopStyleColor();
                ImGui::SameLine();
            }

            ImGui::NewLine();
            if (ImGui::Button(paused_ ? "Play" : "Pause", ImVec2(72, 0)))
            {
                paused_ = !paused_;
            }
            ImGui::SameLine();
            if (ImGui::Button("Step +20ms"))
            {
                paused_ = true;
                Update(0.0, true);
            }
            ImGui::SameLine();
            if (ImGui::Button("Reset"))
            {
                BuildScenario(currentScenario_);
            }
            ImGui::SameLine();
            ImGui::SetNextItemWidth(95.0f);
            ImGui::SliderFloat("Speed", &simSpeed_, 0.1f, 2.0f, "%.2fx");
            ImGui::SameLine();

            const char* layoutNames[] = { "Side-by-Side (L1 | L2 | L3)", "Focus: Level 1", "Focus: Level 2", "Focus: Level 3" };
            ImGui::SetNextItemWidth(205.0f);
            ImGui::Combo("##Layout", &layoutMode_, layoutNames, 4);
            ImGui::SameLine();

            if (ImGui::Checkbox("Sync Cams", &syncCameras_))
            {
                if (syncCameras_)
                {
                    tiers_[1].camera.SyncFrom(tiers_[0].camera);
                    tiers_[2].camera.SyncFrom(tiers_[0].camera);
                }
            }
            ImGui::SameLine();
            ImGui::Checkbox("L1 Ghost Overlay", &showGhostOverlay_);
            ImGui::SameLine();
            if (ImGui::Checkbox("Physics Colliders", &showColliders_))
            {
                UpdateVisibilityMode();
            }
            ImGui::SameLine();
            ImGui::Checkbox("Follow Robot", &followRobot_);
            ImGui::SameLine();
            if (ImGui::Button("Reset Cams"))
            {
                for (auto& t : tiers_) ApplyCameraPresetToTier(t, currentScenario_);
            }
        }

        void RenderViewports(float paneH)
        {
            Renderer::ViewportOptions baseOpt;
            baseOpt.showGrid = true;
            baseOpt.shadowsEnabled = true;
            baseOpt.gridHalfExtentM = hasBlockField_ ? static_cast<float>(blockFieldManifest_.fieldLengthM * 0.6) : 10.0f;

            const int numShown = (layoutMode_ == 0) ? 3 : 1;
            const float availW = ImGui::GetContentRegionAvail().x;
            const float paneW = std::max(160.0f, (availW - ImGui::GetStyle().ItemSpacing.x * (numShown - 1)) / numShown);

            for (int showIdx = 0; showIdx < numShown; ++showIdx)
            {
                const size_t tierIdx = (layoutMode_ == 0) ? static_cast<size_t>(showIdx) : static_cast<size_t>(layoutMode_ - 1);
                auto& t = tiers_[tierIdx];
                const auto& meta = kTiers[tierIdx];

                if (showIdx > 0) ImGui::SameLine();

                ImGui::BeginChild(meta.viewportId, ImVec2(paneW, paneH), true, ImGuiWindowFlags_NoScrollbar);
                const float speedup = (tierIdx > 0 && t.emaStepWallMs > 1e-6 && tiers_[0].emaStepWallMs > 1e-6)
                    ? static_cast<float>(tiers_[0].emaStepWallMs / t.emaStepWallMs)
                    : 1.0f;
                ImGui::TextColored(meta.accentColor, "%s  |  %.2f ms/step (%.2fx vs L1)  |  Custom=%u  Cold=%u",
                    meta.title, t.emaStepWallMs, speedup, t.stats.customSolverBalls, t.stats.hybridColdBalls);

                const ImVec2 imgSz = ImGui::GetContentRegionAvail();
                const int w = std::max(64, static_cast<int>(imgSz.x));
                const int h = std::max(64, static_cast<int>(imgSz.y));

                Renderer::ViewportOptions opt = baseOpt;
                if (showGhostOverlay_ && tierIdx > 0)
                {
                    opt.ghostOverlay = &tiers_[0].submission;
                    opt.ghostTint = glm::vec4(0.15f, 0.85f, 1.0f, 0.35f);
                }

                const uint32_t tex = renderer_->RenderViewport(meta.viewportId, t.camera.GetCamera(), t.submission, w, h, opt);
                if (tex != 0u)
                {
                    ImGui::Image(
                        reinterpret_cast<ImTextureID>(static_cast<uintptr_t>(tex)),
                        ImVec2(static_cast<float>(w), static_cast<float>(h)),
                        ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
                    if (t.camera.HandleImGuiInput(ImGui::IsItemHovered()) && syncCameras_)
                    {
                        for (size_t j = 0; j < 3; ++j)
                        {
                            if (j != tierIdx) tiers_[j].camera.SyncFrom(t.camera);
                        }
                    }
                }
                ImGui::EndChild();
            }
        }

        void RenderMetricsHud(float hudH)
        {
            const float availW = ImGui::GetContentRegionAvail().x;
            const float tableW = availW * 0.56f;

            ImGui::BeginChild("##ComparisonTablePane", ImVec2(tableW, hudH), true);
            ImGui::Text("Scenario: %s   (Balls = %u)", ScenarioLabel(currentScenario_), tiers_[0].stats.totalBalls);
            if (ImGui::BeginTable("##TierComparison", 10, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp))
            {
                ImGui::TableSetupColumn("Tier");
                ImGui::TableSetupColumn("EMA ms");
                ImGui::TableSetupColumn("Peak (3f)");
                ImGui::TableSetupColumn("Low");
                ImGui::TableSetupColumn("Speedup");
                ImGui::TableSetupColumn("JoltAct / Slp");
                ImGui::TableSetupColumn("Cold / Cust");
                ImGui::TableSetupColumn("Ball RMS mm");
                ImGui::TableSetupColumn("Ball Max mm");
                ImGui::TableSetupColumn("Robot dPos");
                ImGui::TableHeadersRow();

                for (size_t i = 0; i < 3; ++i)
                {
                    const auto& t = tiers_[i];
                    const auto& meta = kTiers[i];
                    const double ratio = (t.emaStepWallMs > 1e-6 && tiers_[0].emaStepWallMs > 1e-6)
                        ? (tiers_[0].emaStepWallMs / t.emaStepWallMs) : 1.0;

                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0); ImGui::TextColored(meta.accentColor, "%s", meta.title);
                    ImGui::TableSetColumnIndex(1); ImGui::Text("%.3f", t.emaStepWallMs);
                    ImGui::TableSetColumnIndex(2); ImGui::Text("%.3f", t.peak3StepWallMs);
                    ImGui::TableSetColumnIndex(3); ImGui::Text("%.3f", (t.minStepWallMs < 1e8) ? t.minStepWallMs : t.emaStepWallMs);
                    ImGui::TableSetColumnIndex(4); ImGui::Text("%.2fx", ratio);
                    ImGui::TableSetColumnIndex(5); ImGui::Text("%u / %u", t.stats.joltActiveBalls, t.stats.joltSleepingBalls);
                    ImGui::TableSetColumnIndex(6); ImGui::Text("%u / %u", t.stats.hybridColdBalls, t.stats.customSolverBalls);
                    ImGui::TableSetColumnIndex(7); ImGui::Text("%.1f", t.parity.rmsPosDeltaMm);
                    ImGui::TableSetColumnIndex(8); ImGui::Text("%.1f", t.parity.maxPosDeltaMm);
                    ImGui::TableSetColumnIndex(9); ImGui::Text("%.1f mm", t.parity.robotPosDeltaMm);
                }
                ImGui::EndTable();
            }
            if (!lastError_.empty())
            {
                ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.35f, 1.0f), "Error: %s", lastError_.c_str());
            }
            ImGui::EndChild();

            ImGui::SameLine();

            ImGui::BeginChild("##StepTimePlotPane", ImVec2(0.0f, hudH), true);
            if (ImPlot::BeginPlot("Step Wall Time (ms per 5 ms physics tick)", ImVec2(-1.0f, -1.0f), ImPlotFlags_NoMenus))
            {
                ImPlot::SetupAxes("Step Window", "ms", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                for (size_t i = 0; i < 3; ++i)
                {
                    const auto& t = tiers_[i];
                    if (t.historyCount > 0)
                    {
                        std::array<float, kHistoryCap> ordered{};
                        const int start = (t.historyWriteIdx - t.historyCount + kHistoryCap) % kHistoryCap;
                        for (int k = 0; k < t.historyCount; ++k)
                        {
                            ordered[static_cast<size_t>(k)] = t.stepMsHistory[static_cast<size_t>((start + k) % kHistoryCap)];
                        }
                        ImPlotSpec spec;
                        spec.LineColor = kTiers[i].accentColor;
                        spec.LineWeight = 2.0f;
                        ImPlot::PlotLine(kTiers[i].title, ordered.data(), t.historyCount, 1.0, 0.0, spec);
                    }
                }
                ImPlot::EndPlot();
            }
            ImGui::EndChild();
        }

        Renderer::Renderer* renderer_ = nullptr;
        Session::RobotPaths robotPaths_;
        std::filesystem::path fieldPackDir_;
        std::filesystem::path fieldJsonPath_;
        Field::FieldManifest blockFieldManifest_;
        bool hasBlockField_ = false;
        std::string lastError_;

        DemoScenario currentScenario_ = DemoScenario::BallToRobotExterior;
        std::array<TierInstance, 3> tiers_;
        uint64_t simStepIndex_ = 0;
        double accumulatorS_ = 0.0;
        float simSpeed_ = 1.0f;
        bool paused_ = false;
        bool syncCameras_ = true;
        bool showGhostOverlay_ = false;
        bool showColliders_ = false;
        bool followRobot_ = true;
        int layoutMode_ = 0;
    };
} // namespace

int main(int argc, char* argv[])
{
    int smokeFrames = 0;
    bool smokeCycleAll = false;
    DemoScenario initialScenario = DemoScenario::BallToRobotExterior;
    std::vector<const char*> passArgs;
    passArgs.push_back(argv[0]);

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--smoke-test")
        {
            smokeFrames = 40;
            smokeCycleAll = true;
        }
        else if (arg == "--smoke-frames" && i + 1 < argc)
        {
            smokeFrames = std::max(1, std::atoi(argv[++i]));
        }
        else if (arg == "--scenario" && i + 1 < argc)
        {
            const int scNum = std::atoi(argv[++i]);
            if (scNum >= 1 && scNum <= 4)
            {
                initialScenario = static_cast<DemoScenario>(scNum - 1);
            }
        }
        else if (arg == "--help" || arg == "-h")
        {
            std::cout
                << "PhysicsComparisonDemo options:\n"
                << "  --scenario <1|2|3|4>   Initial comparison scenario (default 3)\n"
                << "  --smoke-frames <N>     Render N stepped frames and exit 0\n"
                << "  --smoke-test           Step & render all 4 scenarios briefly and exit 0\n"
                << Session::RobotSelectionUsage();
            return 0;
        }
        else
        {
            passArgs.push_back(argv[i]);
        }
    }

    const auto robotSel = Session::ResolveRobotSelection(
        static_cast<int>(passArgs.size()),
        const_cast<char**>(passArgs.data()));
    if (!robotSel.ok)
    {
        std::cerr << robotSel.error << "\n";
        return 1;
    }

    glfwSetErrorCallback(GlfwErrorCallback);
    if (!glfwInit())
    {
        std::fprintf(stderr, "Failed to initialize GLFW.\n");
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    if (smokeFrames > 0)
    {
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    }

    GLFWwindow* window = glfwCreateWindow(1680, 960, "FRC BananaSim - Physics Engine Level 1/2/3 Comparison Demo", nullptr, nullptr);
    if (!window)
    {
        std::fprintf(stderr, "Failed to create GLFW window.\n");
        glfwTerminate();
        return 1;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(smokeFrames > 0 ? 0 : 1);

    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress)))
    {
        std::fprintf(stderr, "Failed to load OpenGL functions via GLAD.\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    int exitCode = 0;
    {
        Renderer::ExternalContext ext;
        ext.window = window;
        auto renderer = std::make_unique<Renderer::Renderer>(ext);
        if (!renderer->IsValid())
        {
            std::fprintf(stderr, "Failed to initialize Renderer.\n");
            exitCode = 1;
        }
        else
        {
            PhysicsComparisonDemoApp app;
            if (!app.Initialize(renderer.get(), robotSel.paths, initialScenario))
            {
                std::fprintf(stderr, "Failed to initialize scenario: %s\n", app.LastError().c_str());
                exitCode = 1;
            }
            else
            {
                int frameCounter = 0;
                double prevTime = glfwGetTime();
                while (!glfwWindowShouldClose(window))
                {
                    glfwPollEvents();
                    const double now = glfwGetTime();
                    const double dt = (smokeFrames > 0) ? (1.0 / 60.0) : std::min(0.1, std::max(0.0, now - prevTime));
                    prevTime = now;

                    if (smokeCycleAll && smokeFrames > 0 && frameCounter > 0 && (frameCounter % 10) == 0)
                    {
                        const int nextSc = (static_cast<int>(app.CurrentScenario()) + 1) % static_cast<int>(DemoScenario::Count);
                        if (!app.BuildScenario(static_cast<DemoScenario>(nextSc)))
                        {
                            std::fprintf(stderr, "Scenario switch failed: %s\n", app.LastError().c_str());
                            exitCode = 1;
                            break;
                        }
                    }

                    app.Update(dt, smokeFrames > 0);

                    ImGui_ImplOpenGL3_NewFrame();
                    ImGui_ImplGlfw_NewFrame();
                    ImGui::NewFrame();
                    app.RenderUI();
                    ImGui::Render();

                    int displayW = 0, displayH = 0;
                    glfwGetFramebufferSize(window, &displayW, &displayH);
                    glViewport(0, 0, displayW, displayH);
                    glClearColor(0.07f, 0.08f, 0.10f, 1.0f);
                    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
                    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
                    glfwSwapBuffers(window);

                    ++frameCounter;
                    if (smokeFrames > 0 && frameCounter >= smokeFrames)
                    {
                        const auto& t = app.Tiers();
                        std::cout << "[PhysicsComparisonDemo] Smoke completed (" << frameCounter << " frames) "
                                  << "L1=" << t[0].emaStepWallMs << "ms L2=" << t[1].emaStepWallMs
                                  << "ms L3=" << t[2].emaStepWallMs << "ms balls=" << t[0].stats.totalBalls << "\n";
                        break;
                    }
                }
            }
            app.Shutdown();
        }
        renderer.reset();
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return exitCode;
}
