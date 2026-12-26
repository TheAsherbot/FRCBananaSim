/**
 * @file ConfiguratorState.h
 * @brief Central document model, CAD ingestion state, auto-generator, and linter for SidecarConfigurator.
 */

#pragma once

#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Robot/Schema/MaterialLibrary.h"

#include <string>
#include <vector>
#include <set>

namespace FRCBananaSim::Tools::Configurator
{
    /**
     * @class ConfiguratorState
     * @brief Manages the open CAD manifest, active sidecar configuration, diagnostics, and linter passes.
     */
    class ConfiguratorState
    {
    public:
        /**
         * @brief Default constructor initializing blank document state.
         */
        ConfiguratorState();

        /**
         * @brief Opens and ingests an exported CAD folder containing manifest.json (and optional sidecar/materials).
         * @param folderPath Directory path containing CAD exports.
         * @return True if manifest.json was loaded and validated successfully.
         */
        bool LoadCADFolder(const std::string& folderPath);

        /**
         * @brief Directly loads a manifest.json file.
         * @param filePath Full path to manifest.json.
         * @return True if parsing and topological verification succeeded.
         */
        bool LoadManifest(const std::string& filePath);

        /**
         * @brief Directly loads an existing sidecar.json file.
         * @param filePath Full path to sidecar.json.
         * @return True if parsed successfully.
         */
        bool LoadSidecar(const std::string& filePath);

        /**
         * @brief Serializes and writes the current RobotSidecar model to a JSON file.
         * @param filePath Target output path (defaults to sidecarPath or folder/sidecar.json).
         * @return True if serialized and written cleanly.
         */
        bool SaveSidecar(const std::string& filePath = "");

        /**
         * @brief True when the in-memory sidecar differs from the last loaded/saved snapshot.
         * Computed by serialization diff, so direct panel edits are covered.
         */
        bool IsSidecarDirty() const;

        /**
         * @brief Reverts all CAD colliders on a link back to their default CAD values in sidecar.json.
         * @param linkName Name of the link.
         */
        void RevertLinkCADColliders(const std::string& linkName);

        /**
         * @brief Reverts a specific CAD collider on a link back to its default CAD value in sidecar.json.
         * @param linkName Name of the link.
         * @param colliderName Name of the collider.
         */
        void RevertCADCollider(const std::string& linkName, const std::string& colliderName);

        /**
         * @brief Removes a CAD collider from active simulation via sidecar manifestOverrides.
         * @param linkName Name of the link.
         * @param colliderName Name of the collider.
         */
        void RemoveCADCollider(const std::string& linkName, const std::string& colliderName);

        /**
         * @brief Restores a previously removed CAD collider back to active simulation.
         * @param linkName Name of the link.
         * @param colliderName Name of the collider.
         */
        void RestoreCADCollider(const std::string& linkName, const std::string& colliderName);

        /**
         * @brief Checks if a specific CAD collider has been modified from its original CAD default.
         * @param linkName Name of the link.
         * @param colliderName Name of the collider.
         * @return True if modified in manifestOverrides.
         */
        bool IsCADColliderModified(const std::string& linkName, const std::string& colliderName) const;

        /**
         * @brief Checks if a specific CAD collider has been removed from active simulation.
         * @param linkName Name of the link.
         * @param colliderName Name of the collider.
         * @return True if removed in manifestOverrides.
         */
        bool IsCADColliderRemoved(const std::string& linkName, const std::string& colliderName) const;

        /**
         * @brief Checks if any CAD collider on a link has been modified or removed from its original CAD defaults.
         * @param linkName Name of the link.
         * @return True if at least one collider is modified or removed.
         */
        bool IsLinkCADModified(const std::string& linkName) const;

        /**
         * @brief Computes NWU world poses for all links based on kinematic joints.
         * @return Map of link name -> pair(posM, rotQuat).
         */
        std::unordered_map<std::string, std::pair<glm::dvec3, glm::dquat>> ComputeLinkPosesNWU() const;

        /**
         * @brief Moves a collider from one link to another, transforming its coordinate frame and recording in sidecar.
         * @param fromLink Source link name.
         * @param toLink Destination link name.
         * @param colliderName Name of the collider to move.
         * @return True if successfully moved.
         */
        bool MoveColliderToLink(const std::string& fromLink, const std::string& toLink, const std::string& colliderName);

        /**
         * @brief Changes a mechanism's parent link while adjusting mountOffsetM and spinAxis to preserve its NWU world position/axis.
         * @return True if the mechanism was updated.
         */
        bool SetMechanismParentLinkPreserveWorld(Robot::Schema::MechanismConfig& mech, const std::string& newParentLink);

        /**
         * @brief Changes an explicit roller's parent link while adjusting mountOffsetM and axisLocal to preserve its NWU world position/axis.
         * @return True if the roller was updated.
         */
        bool SetRollerParentLinkPreserveWorld(Robot::Schema::RollerConfig& roller, const std::string& newParentLink);

        /**
         * @brief Changes a sensor's parent link while adjusting mountOffsetM, mountRotationQuat, and beam endpoints to preserve its NWU world pose.
         * @return True if the sensor was updated.
         */
        bool SetSensorParentLinkPreserveWorld(Robot::Schema::SensorConfig& sensor, const std::string& newParentLink);

        /**
         * @brief Changes a camera's parent link while adjusting mountOffsetM and mountRotationQuat to preserve its NWU world pose.
         */
        bool SetCameraParentLinkPreserveWorld(Robot::Schema::RobotCameraConfig& cam, const std::string& newParentLink);

        /**
         * @brief One-click bootstrap feature: inspects manifest.json to auto-seed a starter sidecar.
         * @param includeSwerve True to seed a 4-module swerve drivetrain + IMU + bumpers; false for Mechanism-Only mode.
         */
        void AutoGenerateStarterSidecar(bool includeSwerve = true);

        /**
         * @brief Populates sidecar.electrical from BatteryModel::FRCStandard() or BatteryModel::FTCStandard().
         * @param isFtc True for FTC 12V NiMH battery (0.120 ohm), false for FRC 12V SLA battery (0.023 ohm).
         */
        void ApplyBatteryPreset(bool isFtc);

        /**
         * @brief Runs live diagnostic validation across CAN topologies, PWM channels, orphan joints, and differentials.
         */
        void RunLinter();

        /**
         * @brief Resets all document state to defaults.
         */
        void Clear();

        /**
         * @brief Resolves a robot folder path to its canonical path on disk across current directory, parent dirs, and Resources/Robots.
         * @param inputPath Raw folder path (relative, prefixed with ../, or absolute).
         * @return Canonical path string if resolved, or normalized inputPath.
         */
        static std::string ResolveRobotPath(const std::string& inputPath);

        /**
         * @brief Normalizes and checks if two folder paths refer to the same directory on disk.
         * @param a First path string.
         * @param b Second path string.
         * @return True if equivalent or identical.
         */
        static bool ArePathsEquivalent(const std::string& a, const std::string& b);

        /**
         * @brief Resolves the path to configurator_settings.json across project directory hierarchies.
         * @param customPath Optional explicit path.
         * @return Resolved settings file path.
         */
        static std::string ResolveSettingsPath(const std::string& customPath = "");

        /**
         * @brief Loads the list of up to 3 most recently opened robot folders from settings.
         * @param settingsFilePath Optional custom path to configurator_settings.json.
         * @return Vector of up to 3 recent robot directory paths (MRU order).
         */
        static std::vector<std::string> GetRecentRobots(const std::string& settingsFilePath = "");

        /**
         * @brief Adds a robot folder to the MRU list (max 3), updates lastRobotPath, and saves to settings JSON.
         * @param folderPath The directory path of the robot.
         * @param settingsFilePath Optional custom path to configurator_settings.json.
         */
        static void AddRecentRobot(const std::string& folderPath, const std::string& settingsFilePath = "");

        // Document paths
        std::string cadFolderPath;
        std::string manifestPath;
        std::string sidecarPath;
        std::string materialsPath;

        // Data models
        Robot::Schema::RobotManifest manifest;
        Robot::Schema::RobotSidecar sidecar;
        Robot::Schema::MaterialLibrary materials;
        // Swerve modules stashed when the user turns swerve off in the
        // configurator, so turning it back on in the same session restores
        // their module setup instead of reseeding defaults. Not saved.
        std::vector<Robot::Schema::SwerveModuleConfig> stashedSwerveModules;

        // Status flags
        bool isCadLoaded{ false };
        bool isSidecarLoaded{ false };
        // A sidecar file exists on disk but failed to parse. Saving over
        // blockedSavePath is refused so a blank model can never replace it.
        bool sidecarLoadFailed{ false };
        std::string blockedSavePath;
        uint32_t sidecarVersion{ 1 };

        // Selection state
        enum class ActiveInspectorTab
        {
            CADSelection = 0,
            SwerveDrivetrain,
            Mechanisms,
            Couplings,
            Sensors,
            MassReconciliation,
            Bumpers,
            Nets,
            Cameras,
            Electrical
        };
        ActiveInspectorTab activeInspectorTab{ ActiveInspectorTab::CADSelection };

        std::string selectedLink;
        std::string selectedJoint;
        std::string selectedMechanism;
        std::string selectedRoller;
        std::string selectedCoupling;
        std::string selectedSensor;
        std::string selectedCollider;
        std::string selectedNet;
        std::string selectedCamera;

        // Net anchor vertex picking: armed from the Nets tab, resolved by a
        // click on a collider vertex in the CAD viewport. Indices are
        // validated again at click time; -1 / active=false means disarmed.
        struct NetVertexPick
        {
            bool active{ false };
            int netIndex{ -1 };
            int stationIndex{ -1 };
            bool leftSide{ true };
        };
        NetVertexPick netVertexPick;

        void ArmNetVertexPick(int netIndex, int stationIndex, bool leftSide)
        {
            netVertexPick.active = true;
            netVertexPick.netIndex = netIndex;
            netVertexPick.stationIndex = stationIndex;
            netVertexPick.leftSide = leftSide;
        }
        void ClearNetVertexPick()
        {
            netVertexPick = NetVertexPick{};
        }
        /** True when the armed pick still points at a real anchor. */
        bool IsNetVertexPickValid() const
        {
            if (!netVertexPick.active) return false;
            if (netVertexPick.netIndex < 0 ||
                netVertexPick.netIndex >= static_cast<int>(sidecar.nets.size()))
                return false;
            const auto& net = sidecar.nets[static_cast<size_t>(netVertexPick.netIndex)];
            return netVertexPick.stationIndex >= 0 &&
                   netVertexPick.stationIndex < static_cast<int>(net.stations.size());
        }

        // Active hover state (visible to all rendering passes, headers, HUD, and 3D viewport)
        std::string hoveredLink;
        std::string hoveredJoint;
        std::string hoveredMechanism;
        std::string hoveredRoller;
        std::string hoveredCoupling;
        std::string hoveredSensor;
        std::string hoveredCollider;
        int hoveredSwerveModule{ -1 };
        bool hoveredBumper{ false };
        std::string hoveredNet;
        std::string hoveredCamera;

        // Next-frame accumulated hover state (double-buffered)
        std::string nextHoveredLink;
        std::string nextHoveredJoint;
        std::string nextHoveredMechanism;
        std::string nextHoveredRoller;
        std::string nextHoveredCoupling;
        std::string nextHoveredSensor;
        std::string nextHoveredCollider;
        int nextHoveredSwerveModule{ -1 };
        bool nextHoveredBumper{ false };
        std::string nextHoveredNet;
        std::string nextHoveredCamera;

        void SetHoveredLink(const std::string& name)
        {
            hoveredLink = name;
            nextHoveredLink = name;
        }
        void SetHoveredJoint(const std::string& name)
        {
            hoveredJoint = name;
            nextHoveredJoint = name;
        }
        void SetHoveredMechanism(const std::string& name, const std::string& /*jointName*/ = "", const std::string& /*linkName*/ = "")
        {
            hoveredMechanism = name;
            nextHoveredMechanism = name;
        }
        void SetHoveredRoller(const std::string& name)
        {
            hoveredRoller = name;
            nextHoveredRoller = name;
        }
        void SetHoveredCoupling(const std::string& name, const std::string& /*jointName*/ = "")
        {
            hoveredCoupling = name;
            nextHoveredCoupling = name;
        }
        void SetHoveredSensor(const std::string& name, const std::string& /*linkName*/ = "", const std::string& /*jointName*/ = "")
        {
            hoveredSensor = name;
            nextHoveredSensor = name;
        }
        void SetHoveredCollider(const std::string& colName, const std::string& /*linkName*/ = "")
        {
            hoveredCollider = colName;
            nextHoveredCollider = colName;
        }
        void SetHoveredSwerveModule(int idx)
        {
            hoveredSwerveModule = idx;
            nextHoveredSwerveModule = idx;
        }
        void SetHoveredBumper(bool hov)
        {
            hoveredBumper = hov;
            nextHoveredBumper = hov;
        }
        void SetHoveredNet(const std::string& name)
        {
            hoveredNet = name;
            nextHoveredNet = name;
        }
        void SetHoveredCamera(const std::string& name)
        {
            hoveredCamera = name;
            nextHoveredCamera = name;
        }

        /**
         * @brief Updates double-buffered hover state at the start of each frame before UI panels render.
         */
        void ClearHoverState()
        {
            hoveredLink = nextHoveredLink;
            hoveredJoint = nextHoveredJoint;
            hoveredMechanism = nextHoveredMechanism;
            hoveredRoller = nextHoveredRoller;
            hoveredCoupling = nextHoveredCoupling;
            hoveredSensor = nextHoveredSensor;
            hoveredCollider = nextHoveredCollider;
            hoveredSwerveModule = nextHoveredSwerveModule;
            hoveredBumper = nextHoveredBumper;
            hoveredNet = nextHoveredNet;
            hoveredCamera = nextHoveredCamera;

            nextHoveredLink.clear();
            nextHoveredJoint.clear();
            nextHoveredMechanism.clear();
            nextHoveredRoller.clear();
            nextHoveredCoupling.clear();
            nextHoveredSensor.clear();
            nextHoveredCollider.clear();
            nextHoveredSwerveModule = -1;
            nextHoveredBumper = false;
            nextHoveredNet.clear();
            nextHoveredCamera.clear();
        }

    private:
        std::string savedSidecarJson;     // Snapshot at last load/save (dirty check).
        std::string originalSidecarJson;  // Raw loaded JSON (unknown-field preservation).
        void CaptureSavedSnapshot();
        std::string SerializeWithUnknownFields() const;

    public:
        // Diagnostics
        std::string statusMessage{ "Ready. Open a CAD folder or load Reference2026 to begin." };
        std::vector<std::string> linterErrors;
        std::vector<std::string> linterWarnings;
    };
}
