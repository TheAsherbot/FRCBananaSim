/**
 * @file MechanismControlPanel.h
 * @brief Left workbench panel for robot loading, multi-mechanism isolation, mount pose, and manual/robot-code control.
 */

#pragma once

#include "Control/SimControlBoundary.h"
#include "Core/ECS/Core/Entity.h"
#include "Core/ECS/Core/Scene.h"
#include "Robot/MechanismIsolation.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"

#include <functional>
#include <string>
#include <vector>

namespace FRCBananaSim::Tools::MechanismBench
{
    enum class MechManualMode : int
    {
        Voltage = 0,
        ClosedLoop = 1,
        Step = 2,
        SineSweep = 3,
        ServoPwm = 4,
        DiffPitchRoll = 5
    };

    enum class MechControlKind : uint8_t
    {
        ArmJoint = 0,
        Elevator = 1,
        Flywheel = 2,
        ServoPwm = 3,
        Differential = 4
    };

    struct MechControlEntry
    {
        std::string name;
        std::string role;
        MechControlKind kind = MechControlKind::ArmJoint;
        MechManualMode mode = MechManualMode::Voltage;
        Core::ECS::Core::Entity entity = Core::ECS::Core::invalidEntity;

        uint32_t motorSlot = 0;
        uint32_t motorSlotB = 0;
        uint32_t pwmChannel = 0;
        uint32_t pwmChannelB = 1;

        float commandedVoltage = 0.0f;
        float commandedVoltageB = 0.0f;
        float targetValue = 0.0f;      ///< Target deg (arm), m (elev), or RPM (flywheel)
        float stepLowV = 0.0f;
        float stepHighV = 6.0f;
        bool stepActive = false;
        float sineAmpV = 6.0f;
        float sineFreqHz = 0.75f;
        float servoNorm = 0.5f;
        float diffPitchV = 0.0f;
        float diffRollV = 0.0f;
        bool brakeMode = true;

        bool hasLimits = false;
        double minLimit = -3.14159265;
        double maxLimit = 3.14159265;
        double gearRatio = 1.0;
        double travelRangeDeg = 180.0;
    };

    struct BenchAppCallbacks
    {
        std::function<void(const std::string& folder)> openRobotFolder;
        std::function<void()> browseRobotFolder;
        std::function<void()> launchSidecarConfigurator;
        std::function<void()> reloadFromDisk;
        std::function<void()> rebuildIsolation;
        std::function<void()> toggleCarpetFloor;
        std::function<void()> resetMechanismPoses;
        std::function<void()> savePresetDialog;
        std::function<void()> loadPresetDialog;
    };

    class MechanismControlPanel
    {
    public:
        void RebuildControls(
            Core::ECS::Core::Scene& scene,
            const Robot::AssembledRobot& robot,
            const Robot::Schema::RobotSidecar& isolatedSidecar,
            Control::SimInputs& manualInputs);

        void ApplyManualInputs(
            double simTimeS,
            const Robot::AssembledRobot& robot,
            Control::SimInputs& manualInputs) const;

        void Render(
            Core::ECS::Core::Scene& scene,
            const Robot::AssembledRobot& robot,
            const Robot::Schema::RobotManifest& fullManifest,
            const Robot::Schema::RobotSidecar& fullSidecar,
            const Robot::MechanismIsolationReport& isoReport,
            Robot::MechanismIsolationOptions& isolation,
            const std::vector<std::pair<std::string, std::string>>& availableRobots,
            const std::string& currentRobotDir,
            const std::string& loadStatus,
            bool& autoReloadSidecar,
            bool& pinBaseRigidly,
            bool& carpetFloorEnabled,
            glm::vec3& mountOffsetEngine,
            glm::vec3& mountTiltDeg,
            bool& manualEnabled,
            bool& manualAutonomous,
            bool sharedConnected,
            bool sharedEStopped,
            bool wsRunning,
            bool wsConnected,
            bool& dsWsEnabled,
            bool& dsWsAuto,
            bool& showPhysicsColliders,
            bool& showActiveRollers,
            bool& hideSolidMeshes,
            bool& showGlbMeshes,
            const BenchAppCallbacks& callbacks,
            double fieldLengthM = 0.0,
            double fieldWidthM = 0.0);

        const std::vector<MechControlEntry>& Entries() const { return entries_; }

    private:
        std::vector<MechControlEntry> entries_;
    };
}
