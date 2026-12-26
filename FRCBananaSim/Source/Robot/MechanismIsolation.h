/**
 * @file MechanismIsolation.h
 * @brief Builds an isolated RobotManifest and RobotSidecar subset for testing 1..N mechanisms independently.
 */

#pragma once

#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"

#include <string>
#include <vector>

namespace FRCBananaSim::Robot
{
    /**
     * @struct MechanismIsolationOptions
     * @brief Selection and isolation policy for extracting 1..N mechanisms from a full robot.
     */
    struct MechanismIsolationOptions
    {
        std::vector<std::string> selectedMechanisms;   ///< Mechanism names to include (1..N). Empty = nothing selected.
        bool includeCoupledAndChildMechanisms = true;  ///< Transitively include couplings, child-link mechanisms, rollers, sensors.
        bool includeRootLinkColliders = false;         ///< Keep colliders and visual mesh on the root/chassis link.
        bool includeBumpers = false;                   ///< Keep virtual/CAD bumpers (requires root colliders or explicit target link).
        bool includeRootImu = true;                    ///< Keep root IMU sensor so connected robot code reads valid gyro state.
        std::vector<std::string> extraIncludedLinks;   ///< Additional link names whose colliders/visuals should stay active.
        std::vector<std::string> enabledNets;          ///< Net names to keep (only kept if all station anchors are on included links).
    };

    /**
     * @struct MechanismIsolationReport
     * @brief Diagnostic summary of what was included and ignored during isolation.
     */
    struct MechanismIsolationReport
    {
        bool ok = false;
        std::string errorMessage;
        std::vector<std::string> includedMechanisms;
        std::vector<std::string> includedLinks;
        std::vector<std::string> includedJoints;
        std::vector<std::string> includedRollers;
        std::vector<std::string> includedSensors;
        std::vector<std::string> includedNets;
        std::vector<std::string> ignoredDeviceDescriptions; ///< Swerve/unselected CAN & PWM devices ignored if robot code connects.
    };

    /**
     * @brief Extracts a self-consistent subset RobotManifest and RobotSidecar for the selected mechanisms.
     *
     * Preserves original CAN IDs, CAN buses, and PWM channels on all included mechanisms and sensors
     * so unmodified WPILib robot code can connect via Shared Memory or HALSim WebSocket.
     */
    bool BuildIsolatedManifestAndSidecar(
        const Schema::RobotManifest& fullManifest,
        const Schema::RobotSidecar& fullSidecar,
        const MechanismIsolationOptions& options,
        Schema::RobotManifest& outManifest,
        Schema::RobotSidecar& outSidecar,
        MechanismIsolationReport& outReport);
}
