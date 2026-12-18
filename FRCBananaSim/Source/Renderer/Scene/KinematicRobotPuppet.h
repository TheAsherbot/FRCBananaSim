/**
 * @file KinematicRobotPuppet.h
 * @brief Kinematic ECS robot display puppet driven by recorded frames or replay predictions.
 */

#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>

#include "Calibration/ReplayRunner.h"
#include "Recording/RecordingTypes.h"
#include "Renderer/Scene/RobotVisualBuilder.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"

namespace FRCBananaSim::Core::ECS::Core
{
    class Scene;
}

namespace FRCBananaSim::Renderer
{
    /**
     * @class KinematicRobotPuppet
     * @brief Builds an AssembledRobot with jolt=nullptr and RobotVisualBuilder, then drives its chassis,
     * swerve wheels, and mechanism joints kinematically from v3 recording frames or replay predictions.
     */
    class KinematicRobotPuppet
    {
    public:
        KinematicRobotPuppet() = default;
        ~KinematicRobotPuppet();

        KinematicRobotPuppet(const KinematicRobotPuppet&) = delete;
        KinematicRobotPuppet& operator=(const KinematicRobotPuppet&) = delete;

        bool Build(
            Core::ECS::Core::Scene& scene,
            const Robot::Schema::RobotManifest& manifest,
            const Robot::Schema::RobotSidecar& sidecar,
            const Robot::Schema::MaterialLibrary& materials,
            const std::filesystem::path& robotDir,
            bool renderRobotGlbMeshes = true,
            bool renderBumpersOnGlb = true,
            std::string* outError = nullptr);

        void Teardown();

        bool IsBuilt() const { return built_; }

        void SetFieldDimensions(bool hasField, double fieldLengthM = 16.54, double fieldWidthM = 8.21);

        void SetVisualVisibility(bool hideSolidMeshes, bool renderRobotGlbMeshes, bool renderBumpersOnGlb);

        /**
         * @brief Applies chassis pose, swerve wheel states, and mechanism joint states from a v3 Frame.
         * @param overridePoseNwu Optional NWU position override (m) when pose comes from external resolver (e.g. Limelight/odometry).
         * @param overrideYawRad Optional NWU yaw override (rad).
         */
        void Apply(
            const Recording::Frame& frame,
            const Recording::RecordingSchema& schema,
            const Robot::Schema::RobotSidecar& sidecar,
            const glm::dvec3* overridePoseNwu = nullptr,
            const double* overrideYawRad = nullptr);

        /**
         * @brief Applies a ReplayPredictedPoint (Model mode) for a specific active mechanism (or swerve).
         */
        void ApplyReplayPoint(
            const std::string& activeMechName,
            const Calibration::ReplayPredictedPoint& pt,
            const Robot::Schema::RobotSidecar& sidecar);

        Robot::AssembledRobot& GetRobot() { return robot_; }
        const Robot::AssembledRobot& GetRobot() const { return robot_; }
        const RobotVisualSets& GetVisualSets() const { return visualSets_; }

        glm::vec3 GetChassisWorldPosEngine() const;
        glm::quat GetChassisWorldRotEngine() const;

    private:
        void SetChassisPoseNwu(double xM, double yM, double zM, double rollRad, double pitchRad, double yawRad);
        void SetMechanismState(const std::string& mechName, double pos, double vel, double posB, double velB, bool hasB);
        void SetSwerveModuleState(uint32_t moduleIdx, double steerPosRad, double drivePosRad);
        void RunKinematicsUpdate();

        Core::ECS::Core::Scene* scene_ = nullptr;
        Robot::AssembledRobot robot_;
        RobotVisualSets visualSets_;
        std::vector<RollerVisualBinding> rollerVisuals_;
        bool built_ = false;

        bool hasField_ = false;
        double fieldLengthM_ = 16.54;
        double fieldWidthM_ = 8.21;

        Recording::Recording unitScratch_;
    };
}
