/**
 * @file CalibrationMenuBuilder.h
 * @brief Dynamic schema-driven navigation page builder for CalibrationConfigurator.
 *
 * Inspects a loaded robot's manifest.json, sidecar.json, and MaterialLibrary to generate
 * only the calibration pages relevant to that robot, grouping child rollers under owning
 * Intake / Shooter mechanisms and separating Swerve Steering from Driving & Tires.
 */

#pragma once

#include "Robot/Schema/MaterialLibrary.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"

#include <string>
#include <vector>

namespace FRCBananaSim::Calibration
{
    enum class CalibrationPageKind
    {
        Electrical = 0,
        SwerveSteering,
        SwerveDrivingTires,
        Intake,
        ShooterFlywheel,
        ArmHoodWrist,
        Elevator,
        Differential,
        Coupling,
        RollersFallback,
        Materials,
        CameraVision,
        SensorNoise
    };

    struct CalibrationPageDescriptor
    {
        std::string id;
        std::string title;
        CalibrationPageKind kind = CalibrationPageKind::Electrical;
        std::string overlaySubsystem;  ///< Key inside calibrated.json (e.g. "electrical", "swerve", "mechanisms.Shooter")
        std::string targetId;          ///< Archive/test target id (e.g. "swerve_steering", "mechanisms.Shooter")
        std::string mechanismName;
        std::string mechanismRole;
        std::vector<std::string> childRollers;    ///< Owned rollers grouped under this mechanism
        std::vector<std::string> paramKeys;       ///< Concrete CalibrationParameterRegistry keys for this page
    };

    class CalibrationMenuBuilder
    {
    public:
        /**
         * @brief Generates the ordered list of calibration pages from the loaded robot schema.
         */
        // Sensor Noise pages likewise come only from AddIMU registration
        // evidence (registeredImuNames), never from sidecar sensors alone.
        // Vision/Limelight pages are NOT generated from the sidecar alone:
        // they appear only when the season code actually registers
        // limelight calibration (the limelight_report test synced from the
        // robot). includeVisionPages carries that registration evidence.
        static std::vector<CalibrationPageDescriptor> BuildPages(
            const Robot::Schema::RobotManifest& manifest,
            const Robot::Schema::RobotSidecar& sidecar,
            const Robot::Schema::MaterialLibrary& materials,
            bool includeVisionPages = false,
            const std::vector<std::string>& registeredImuNames = {});

        /**
         * @brief Returns unique material names referenced by manifest links/colliders and sidecar rollers/carpet.
         */
        static std::vector<std::string> CollectActiveMaterialNames(
            const Robot::Schema::RobotManifest& manifest,
            const Robot::Schema::RobotSidecar& sidecar);
    };
}
