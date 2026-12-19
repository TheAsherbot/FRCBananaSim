/**
 * @file SimulatedRobotSession.h
 * @brief Embedded FRCBananaEngine physics + HALSim transport session inside CalibrationConfigurator.
 *
 * Allows calibration actions registered by robot code to drive a live simulated robot using the
 * current Draft CalibrationOverlay and MaterialLibrary before any real-robot data exists.
 */

#pragma once

#include "Bridge/HALSimWebSocketServer.h"
#include "Bridge/SharedMemoryBridge.h"
#include "Calibration/CalibrationOverlay.h"
#include "Calibration/CalibrationPoseReconstructor.h"
#include "Control/SimControlBoundary.h"
#include "Core/ECS/Core/Entity.h"
#include "Core/ECS/Core/Scene.h"
#include "Field/FieldSchema.h"
#include "Physics/FieldColliderBodies.h"
#include "Physics/JoltContext.h"
#include "Playground/RobotSession.h"
#include "Recording/RecordingAdapters.h"
#include "Recording/RecordingTypes.h"
#include "Renderer/Scene/RobotVisualBuilder.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"

#include <filesystem>
#include <glm/vec3.hpp>
#include <memory>
#include <string>
#include <vector>

namespace FRCBananaSim::Renderer
{
    class Renderer;
}

namespace FRCBananaSim::Tools::CalibrationConfigurator
{
    /**
     * @class SimulatedRobotSession
     * @brief Owns a live Jolt world, ECS scene, assembled robot, and HALSim bridges for
     *        in-configurator simulated calibration runs.
     */
    class SimulatedRobotSession
    {
    public:
        enum class InputSource
        {
            HalTransport = 0,
            ExternalFrames = 1
        };

        SimulatedRobotSession() = default;
        ~SimulatedRobotSession();

        SimulatedRobotSession(const SimulatedRobotSession&) = delete;
        SimulatedRobotSession& operator=(const SimulatedRobotSession&) = delete;

        void SetInputSource(InputSource source);
        InputSource GetInputSource() const { return m_inputSource; }
        void SetReplayInputPolicy(Recording::ReplayInputPolicy policy) { m_replayPolicy = policy; }
        void SetRobotDirectory(const std::filesystem::path& robotDir) { m_robotDir = robotDir; }
        void SetVisualVisibility(bool hideSolidMeshes, bool renderRobotGlbMeshes, bool renderBumpersOnGlb);

        /**
         * @brief Starts (or restarts) the embedded physics engine and HALSim transports.
         */
        bool Start(
            const Robot::Schema::RobotManifest& manifest,
            const Robot::Schema::RobotSidecar& sidecar,
            const Robot::Schema::MaterialLibrary& materials,
            const Calibration::CalibrationOverlay& overlay,
            const Calibration::CalibrationSourceHashes& sourceHashes,
            std::string& outError);

        /**
         * @brief Rebuilds the assembled robot in place using updated parameters/materials while
         *        preserving active HALSim bridge connections.
         */
        bool Rebuild(
            const Robot::Schema::RobotManifest& manifest,
            const Robot::Schema::RobotSidecar& sidecar,
            const Robot::Schema::MaterialLibrary& materials,
            const Calibration::CalibrationOverlay& overlay,
            const Calibration::CalibrationSourceHashes& sourceHashes,
            std::string& outError);

        /**
         * @brief Stops simulation, destroys Jolt/ECS state, and shuts down bridges.
         */
        void Stop();

        bool IsRunning() const { return m_active; }
        bool IsTransportConnected() const { return m_active && m_transportState.Connected(); }
        bool IsRobotEnabled() const { return m_active && m_transportState.robotEnabled; }
        bool IsSharedMemoryActive() const { return m_active && m_transportState.active == Session::ActiveTransport::SharedMemory; }
        double GetSimTimeS() const { return m_simTimeS; }
        std::string GetTransportLabel() const;

        /**
         * @brief Advances physics at fixed 200 Hz outer / 1 kHz plant substeps from wall delta time (HalTransport mode).
         */
        void StepFrame(double wallDtS);

        /**
         * @brief Feeds a v3 recording frame in ExternalFrames mode, mapping channels to sidecar slots and
         * stepping Jolt + plant models across 1 kHz substeps paced by frame.fpgaTimeS.
         */
        void InjectFrame(const Recording::Frame& frame, const Recording::RecordingSchema& schema);

        /**
         * @brief Teleports the Jolt chassis and resets swerve/IMU pose to a given NWU Pose2d.
         */
        void ResetToPose(double xM, double yM, double headingRad, bool rezeroGyro = true);

        /**
         * @brief Loads a field pack (Jolt colliders + optional render visuals) into the session scene.
         */
        bool LoadField(
            const Field::FieldManifest& manifest,
            const std::filesystem::path& packDir,
            Renderer::Renderer* renderer = nullptr,
            bool hideSolidMeshes = false);
        void ClearField();

        void UpdateVisualsBeforeRender();

        Core::ECS::Core::Scene* GetScene() { return m_scene.get(); }
        const Core::ECS::Core::Scene* GetScene() const { return m_scene.get(); }
        const Robot::AssembledRobot& GetRobot() const { return m_robot; }

        glm::vec3 GetChassisWorldPosEngine() const;

        /**
         * @brief Spawns a dynamic game-piece sphere in front of (or at an arbitrary position relative to) the robot.
         */
        void SpawnGamePieceBall(
            const glm::vec3& localOffsetFromChassis = glm::vec3(0.0f, 0.25f, 0.95f),
            const glm::vec3& localVelocityFromChassis = glm::vec3(0.0f, 0.0f, -0.75f));

        /**
         * @brief Removes all dynamically spawned game pieces from the scene.
         */
        void ClearGamePieces();

        /**
         * @brief Populates a ReconstructedRobotScene snapshot from the live ECS transforms for replay/ghost rendering.
         */
        void ExtractSceneSnapshot(
            const Robot::Schema::RobotManifest* manifest,
            Calibration::ReconstructedRobotScene& outScene) const;

    private:
        bool BuildSceneAndRobot(
            const Robot::Schema::RobotManifest& manifest,
            const Robot::Schema::RobotSidecar& sidecar,
            const Robot::Schema::MaterialLibrary& materials,
            const Calibration::CalibrationOverlay& overlay,
            const Calibration::CalibrationSourceHashes& sourceHashes,
            std::string& outError);

        bool m_active = false;
        InputSource m_inputSource = InputSource::HalTransport;
        Recording::ReplayInputPolicy m_replayPolicy = Recording::ReplayInputPolicy::Auto;
        double m_simTimeS = 0.0;
        double m_stepAccumS = 0.0;
        bool m_hasLastFrameTime = false;
        double m_lastFrameTimeS = 0.0;

        std::filesystem::path m_robotDir;
        Robot::Schema::RobotSidecar m_sidecar{};
        bool m_renderRobotGlbMeshes = true;
        bool m_renderBumpersOnGlb = true;
        bool m_hideSolidMeshes = false;

        std::unique_ptr<Physics::JoltContext> m_jolt;
        std::unique_ptr<Core::ECS::Core::Scene> m_scene;
        Robot::AssembledRobot m_robot;
        Renderer::RobotVisualSets m_visualSets{};
        std::vector<Renderer::RollerVisualBinding> m_rollerVisuals;
        Core::ECS::Core::Entity m_groundEntity = Core::ECS::Core::invalidEntity;
        std::vector<Core::ECS::Core::Entity> m_spawnedBalls;

        bool m_hasField = false;
        Field::FieldManifest m_fieldManifest{};
        std::filesystem::path m_fieldPackDir;
        Physics::FieldBodies m_fieldBodies{};
        std::vector<Core::ECS::Core::Entity> m_fieldVisualEntities;
        bool m_hasFieldVisualGlb = false;
        std::vector<std::pair<Core::ECS::Core::Entity, int>> m_fieldIndicators;

        Recording::Recording m_unitScratch;

        Bridge::SharedMemoryBridge m_sharedBridge;
        Bridge::HALSimWebSocketServer m_wsServer;
        Session::TransportState m_transportState{};
        Session::TransportSession m_transportSession{};
        Control::SimInputs m_inputs{};
        Control::SimOutputs m_outputs{};
    };
}
