/**
 * @file CalibrationOverlay.h
 * @brief Non-destructive runtime calibration overlay (calibrated.json v1) with per-subsystem SHA-256 invalidation and atomic revert.
 */

#pragma once

#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Robot/Drivetrain/Model/SwerveParams.h"

#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace FRCBananaSim::Calibration
{
    /**
     * @struct CalibrationSourceHashes
     * @brief Canonical whole-file and per-subsystem SHA-256 digests computed from base manifest/sidecar/materials.
     */
    struct CalibrationSourceHashes
    {
        std::string manifestSha256;
        std::string sidecarSha256;
        std::string materialsSha256;
        std::unordered_map<std::string, std::string> subsystemHashes;

        std::string GetSubsystemHash(std::string_view subsystem) const;
    };

    /**
     * @struct CalibratedParamEntry
     * @brief Single calibrated scalar entry stored under subsystems.<subsys>.parameters.<key>.
     */
    struct CalibratedParamEntry
    {
        double value = 0.0;
        std::string unit;
        double siValue = 0.0;
        double sigma = 0.0;
    };

    /**
     * @struct MaterialScalarOverride
     * @brief Calibrated bulk/surface properties override for an individual material.
     */
    struct MaterialScalarOverride
    {
        std::string name;
        double densityKgM3 = 2700.0;
        double friction = 0.7;
        double restitution = 0.0;
    };

    /**
     * @struct MaterialPairOverride
     * @brief Calibrated interfacial friction/restitution/rolling resistance override for a material pair.
     */
    struct MaterialPairOverride
    {
        std::string materialA;
        std::string materialB;
        double staticFriction = 0.7;
        double dynamicFriction = 0.6;
        double rollingResistance = 0.0;
        double restitution = 0.0;
    };

    /**
     * @struct SubsystemCalibration
     * @brief All calibrated parameters and provenance metadata for one subsystem.
     */
    struct SubsystemCalibration
    {
        bool enabled = true;
        std::string sourceSha256;
        std::string calibratedAtUtc;
        std::string fitMode;
        std::unordered_map<std::string, double> residualRms;
        std::unordered_map<std::string, CalibratedParamEntry> parameters;
        std::vector<MaterialScalarOverride> materialOverrides;
        std::vector<MaterialPairOverride> materialPairs;
    };

    /**
     * @struct SubsystemStatus
     * @brief Staleness and activation status comparing calibrated.json against current base schema digests.
     */
    struct SubsystemStatus
    {
        std::string subsystem;
        bool present = false;
        bool enabled = false;
        bool stale = false;
        std::string recordedSha256;
        std::string currentSha256;
        std::string message;
    };

    /**
     * @class CalibrationOverlay
     * @brief Loads, validates, saves, reverts, and applies calibrated.json without modifying manifest.json or sidecar.json.
     */
    class CalibrationOverlay
    {
    public:
        std::string schemaVersion = "2.0.0";
        std::string robotName;
        CalibrationSourceHashes recordedSourceHashes;
        std::unordered_map<std::string, SubsystemCalibration> subsystems;

        /**
         * @brief Computes canonical whole-file and per-subsystem SHA-256 digests from base schema inputs
         *        (before any calibrated.json overlay is applied).
         */
        static CalibrationSourceHashes ComputeSourceHashes(
            const Robot::Schema::RobotManifest& manifest,
            const Robot::Schema::RobotSidecar& sidecar,
            const Robot::Schema::MaterialLibrary& baseMaterials);

        /**
         * @brief Clears all recorded calibration data and resets metadata to empty defaults.
         */
        void Clear();

        bool IsEmpty() const { return subsystems.empty(); }

        /**
         * @brief Deserializes calibrated.json from disk. Returns false on I/O or parse/schema failure.
         */
        bool LoadFromFile(const std::string& filepath, std::string* outError = nullptr);

        /**
         * @brief Deserializes calibrated.json from a JSON string.
         */
        bool LoadFromString(std::string_view jsonText, std::string* outError = nullptr);

        /**
         * @brief Atomically serializes calibrated.json to disk via a sibling temp file.
         */
        bool SaveToFile(const std::string& filepath, std::string* outError = nullptr) const;

        /**
         * @brief Serializes this overlay to canonical pretty-printed JSON string.
         */
        std::string ToJsonString() const;

        /**
         * @brief Evaluates staleness and enabled status for every known subsystem.
         */
        std::vector<SubsystemStatus> EvaluateStatuses(const CalibrationSourceHashes& currentHashes) const;

        /**
         * @brief Returns true if subsystem exists, is enabled, and matches currentHashes (or allowStale).
         */
        bool IsSubsystemValid(
            std::string_view subsystem,
            const CalibrationSourceHashes& currentHashes,
            bool allowStale = false,
            std::string* outReason = nullptr) const;

        /**
         * @brief Resolves a calibrated SI parameter if its owning subsystem is enabled and non-stale.
         */
        bool TryGetValidSI(
            std::string_view subsystem,
            std::string_view paramKey,
            const CalibrationSourceHashes& currentHashes,
            double& outSI,
            bool allowStale = false) const;

        /**
         * @brief Sets or replaces calibration for a subsystem, stamping current sourceHashes.
         */
        void SetSubsystemCalibration(
            const std::string& subsystem,
            SubsystemCalibration calibration,
            const CalibrationSourceHashes& currentHashes);

        /**
         * @brief Merges fitted parameters/metrics into an existing subsystem calibration (preserving other keys).
         */
        void MergeSubsystemCalibration(
            const std::string& subsystem,
            SubsystemCalibration calibration,
            const CalibrationSourceHashes& currentHashes);

        /**
         * @brief Enables or disables a subsystem overlay without deleting its fitted values.
         */
        bool SetSubsystemEnabled(const std::string& subsystem, bool enabled);

        /**
         * @brief Removes calibrated overrides for one subsystem cleanly.
         */
        bool RevertSubsystem(const std::string& subsystem);

        /**
         * @brief Returns calibrated electrical config applying overlay precedence (defaults -> sidecar -> calibrated).
         */
        Robot::Schema::ElectricalConfig ResolveElectrical(
            const Robot::Schema::ElectricalConfig& baseSidecar,
            const CalibrationSourceHashes& currentHashes,
            bool allowStale = false) const;

        /**
         * @brief Applies calibrated swerve + materials overlays onto SwerveDrivetrainConfig when valid.
         */
        void ApplyToSwerveConfig(
            Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfg,
            const CalibrationSourceHashes& currentHashes,
            bool allowStale = false) const;

        /**
         * @brief Applies calibrated material pair overrides onto MaterialLibrary when valid.
         */
        void ApplyToMaterialLibrary(
            Robot::Schema::MaterialLibrary& materials,
            const CalibrationSourceHashes& currentHashes,
            bool allowStale = false) const;
    };
}
