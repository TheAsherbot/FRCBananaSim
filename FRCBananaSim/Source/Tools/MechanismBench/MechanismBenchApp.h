/**
 * @file MechanismBenchApp.h
 * @brief Top-level application state and orchestration for MechanismBench.
 */

#pragma once

#include "Bridge/HALSimWebSocketServer.h"
#include "Bridge/SharedMemoryBridge.h"
#include "Control/SimControlBoundary.h"
#include "Core/ECS/Core/Entity.h"
#include "Core/ECS/Core/Scene.h"
#include "Field/FieldSchema.h"
#include "Physics/FieldColliderBodies.h"
#include "Physics/JoltContext.h"
#include "Playground/RobotSession.h"
#include "Renderer/Camera.h"
#include "Renderer/Scene/RobotVisualBuilder.h"
#include "Robot/MechanismIsolation.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Tools/MechanismBench/BenchPreset.h"
#include "Tools/MechanismBench/BenchTelemetryPanel.h"
#include "Tools/MechanismBench/GamePieceSpawnerPanel.h"
#include "Tools/MechanismBench/MechanismControlPanel.h"

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

struct GLFWwindow;

namespace FRCBananaSim::Renderer { class Renderer; }

namespace FRCBananaSim::Tools::MechanismBench
{
    struct SpawnedPieceRecord
    {
        Core::ECS::Core::Entity entity = Core::ECS::Core::invalidEntity;
        bool active = false;
        std::string name;
        glm::vec3 spawnPos{ 0.0f };
        bool wasLaunched = false;
        bool hasHitGround = false;
        double exitSpeedMps = 0.0;
        double exitElevDeg = 0.0;
        double exitAzimDeg = 0.0;
        std::vector<glm::vec3> trail;
    };

    class MechanismBenchApp
    {
    public:
        static constexpr size_t kMaxPieces = 64;

        MechanismBenchApp();
        ~MechanismBenchApp();

        bool Initialize(
            Core::ECS::Core::Scene& scene,
            Physics::JoltContext& jolt,
            const Session::RobotSelection& initialSelection,
            const std::string& presetPath = "",
            Renderer::Renderer* renderer = nullptr);

        /** @brief Attach/detach the renderer used for field visuals (nullptr = colliders only). */
        void SetRenderer(Renderer::Renderer* renderer);

        /** @brief Load a full field pack (shared field visuals + static colliders) as
         *  shot reference. Field pieces are NOT auto-spawned; the bench spawner owns
         *  pieces. Returns false (keeping any previous field) on a bad pack. */
        bool LoadFieldPack(const std::string& fieldJsonPath, bool focusCamera = true);
        void ClearField();
        bool HasField() const { return fieldLoaded_; }
        size_t FieldColliderBodyCount() const { return fieldBodies_.colliders.size(); }
        const std::string& FieldName() const { return fieldName_; }
        const std::string& FieldJsonPath() const { return fieldJsonPath_; }

        void Shutdown();

        void FixedUpdate(double dt);
        // Simulation transport: pause, slow/fast motion, single-step.
        void SetPaused(bool paused) { paused_ = paused; }
        bool IsPaused() const { return paused_; }
        void SetSimSpeed(double speed) { simSpeed_ = speed; }
        double SimSpeed() const { return simSpeed_; }
        void QueueSteps(int steps) { queuedSteps_ += steps; }
        double SimTimeS() const { return simTimeS_; }
        void RenderUpdate(const Renderer::Camera& camera, GLFWwindow* window, double dt);
        void RenderDebugVisuals();
        void RenderUI();

        bool LoadRobotFromPaths(const Session::RobotPaths& paths);
        bool LoadRobotFolder(const std::string& folderPath);
        bool RebuildIsolatedRig();
        void SpawnFromConfig(const SpawnerConfig& spawner);
        void ClearAllPieces();

        bool ApplyBenchPreset(const BenchPreset& preset);
        BenchPreset CaptureBenchPreset() const;

        bool cameraFocusRequested = false;
        glm::vec3 cameraFocusTarget{ 0.0f, 0.35f, 0.0f };
        float cameraFocusDistance = 2.0f;

        const Robot::AssembledRobot& GetAssembledRobot() const { return assembledRobot_; }
        const Robot::MechanismIsolationReport& GetIsolationReport() const { return isolationReport_; }
        const Control::SimOutputs& GetOutputs() const { return robotOutputs_; }
        GamePieceSpawnerPanel& GetSpawnerPanel() { return spawnerPanel_; }
        MechanismControlPanel& GetControlPanel() { return controlPanel_; }

    private:
        void RefreshAvailableRobots();
        void DestroyFieldVisuals();
        void RebuildFieldVisuals();
        void FocusCameraOnField();
        void RenderFieldUI();
        void RenderSimulationUI();
        void StepSimulation(double dt);
        void CreateOrDestroyGround();
        void UpdateMountPose();
        void UpdateSidecarWatcher(double dt);
        void UpdateSpawnedPieces(double dt);
        void UpdateRollerVisuals(double dt);
        void DestroyPieceEntity(Core::ECS::Core::Entity& entity);
        void LaunchExternalSidecarConfigurator();
        void ResetMechanismPoses();

        Core::ECS::Core::Scene* scene_ = nullptr;
        Physics::JoltContext* jolt_ = nullptr;
        Renderer::Renderer* renderer_ = nullptr;

        // Full-field reference (visuals + colliders only; no scoring/match logic).
        bool fieldLoaded_ = false;
        std::string fieldJsonPath_;
        std::string fieldName_;
        std::string fieldStatus_ = "No field loaded.";
        Field::FieldManifest fieldManifest_;
        std::filesystem::path fieldPackDir_;
        Physics::FieldBodies fieldBodies_;
        std::vector<Core::ECS::Core::Entity> fieldVisualEntities_;
        std::vector<std::pair<Core::ECS::Core::Entity, int>> fieldIndicators_;
        bool fieldHasGlb_ = false;
        bool lastHideSolidMeshes_ = false;
        std::vector<DiscoveredFieldPack> availableFieldPacks_;
        int selectedFieldPackIdx_ = 0;

        std::vector<std::pair<std::string, std::string>> availableRobots_;
        std::string currentRobotDir_;
        std::string manifestPath_;
        std::string sidecarPath_;
        std::string materialsPath_;
        std::string calibratedPath_;
        std::string loadStatus_;

        Robot::Schema::RobotManifest fullManifest_;
        Robot::Schema::RobotSidecar fullSidecar_;
        Robot::Schema::MaterialLibrary materials_;
        Calibration::CalibrationOverlay calibrationOverlay_;
        Calibration::CalibrationSourceHashes baseSourceHashes_;

        Robot::MechanismIsolationOptions isolationOptions_;
        Robot::MechanismIsolationReport isolationReport_;
        Robot::Schema::RobotManifest isolatedManifest_;
        Robot::Schema::RobotSidecar isolatedSidecar_;
        Robot::AssembledRobot assembledRobot_;

        Renderer::RobotVisualSets visualSets_;
        std::vector<Renderer::RollerVisualBinding> rollerVisuals_;
        Core::ECS::Core::Entity groundEntity_ = Core::ECS::Core::invalidEntity;

        std::unique_ptr<Bridge::HALSimWebSocketServer> wsServer_;
        std::unique_ptr<Bridge::SharedMemoryBridge> sharedBridge_;
        Session::TransportSession transportSession_;
        Session::TransportState transportState_;
        Control::SimInputs manualInputs_;
        Control::SimInputs transportInputs_;
        Control::SimOutputs robotOutputs_;

        bool pinBaseRigidly_ = true;
        bool carpetFloorEnabled_ = true;
        glm::vec3 mountOffsetEngine_{ 0.0f, 0.0f, 0.0f };
        glm::vec3 mountTiltDeg_{ 0.0f, 0.0f, 0.0f };

        bool manualEnabled_ = true;
        bool manualAutonomous_ = false;
        bool wsDsEnabled_ = true;
        bool wsDsAuto_ = false;

        bool showPhysicsColliders_ = true;
        bool showActiveRollers_ = true;
        bool hideSolidMeshes_ = false;
        bool showGlbMeshes_ = true;
        bool showTrajectoryTrails_ = true;

        bool autoReloadSidecar_ = true;
        double watcherAccumS_ = 0.0;
        std::filesystem::file_time_type lastSidecarWriteTime_{};
        bool hasLastSidecarWriteTime_ = false;

        double simTimeS_ = 0.0;
        bool paused_ = false;
        double simSpeed_ = 1.0;
        double speedCredit_ = 0.0;
        int queuedSteps_ = 0;
        size_t newestPieceIdx_ = 0;
        bool hasNewestPiece_ = false;
        std::vector<SpawnedPieceRecord> piecePool_;
        size_t nextPieceIdx_ = 0;

        MechanismControlPanel controlPanel_;
        GamePieceSpawnerPanel spawnerPanel_;
        BenchTelemetryPanel telemetryPanel_;
        bool prevSpaceDown_ = false;
    };
}
