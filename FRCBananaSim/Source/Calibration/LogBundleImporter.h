/**
 * @file LogBundleImporter.h
 * @brief Fail-closed log bundle reader (JSON/CSV) and ZOH command-to-measurement timeline container for calibration and replay.
 */

#pragma once

#include "Control/SimControlBoundary.h"

#include <array>
#include <string>
#include <string_view>
#include <vector>

namespace FRCBananaSim::Calibration
{
    enum class LogTestType
    {
        Unknown = 0,
        BatteryLoad,
        SteerScrub,
        DriveCoast,
        DriveTraction,
        FullSwerve,
        Flywheel,
        Intake,
        Arm,
        Elevator,
        Differential,
        Coupled
    };

    /**
     * @struct CalibrationLogSample
     * @brief Single timestamped snapshot of control commands and measured plant/robot state (all canonical SI).
     */
    struct CalibrationLogSample
    {
        double timestampS = 0.0;

        // Electrical channels
        double batteryVoltageV = 12.6;
        double totalCurrentA = 0.0;

        // Swerve per-module commands (up to 4 modules) and measurements
        std::array<Control::MotorCommand, Control::SWERVE_MODULE_COUNT> steerCmds{};
        std::array<Control::MotorCommand, Control::SWERVE_MODULE_COUNT> driveCmds{};
        std::array<double, Control::SWERVE_MODULE_COUNT> steerPosRad{};
        std::array<double, Control::SWERVE_MODULE_COUNT> steerVelRadps{};
        std::array<double, Control::SWERVE_MODULE_COUNT> steerCurrentA{};
        std::array<double, Control::SWERVE_MODULE_COUNT> drivePosRad{};
        std::array<double, Control::SWERVE_MODULE_COUNT> driveVelRadps{};
        std::array<double, Control::SWERVE_MODULE_COUNT> driveCurrentA{};

        // Chassis pose & twist in NWU world/body frame
        double chassisX_m = 0.0;
        double chassisY_m = 0.0;
        double chassisYawRad = 0.0;
        double chassisVxMps = 0.0;
        double chassisVyMps = 0.0;
        double chassisOmegaRadps = 0.0;

        // Mechanism command & sensor channels (Axis A / primary)
        Control::MotorCommand mechCmd{};
        double mechPosSI = 0.0;     ///< rad (flywheel/arm/intake/turret/hood) or m (elevator)
        double mechVelSI = 0.0;     ///< rad/s or m/s
        double mechCurrentA = 0.0;

        // Secondary mechanism axis channels (Axis B for differential / coaxial / coupled mechanisms)
        Control::MotorCommand mechCmdB{};
        double mechPosBSI = 0.0;
        double mechVelBSI = 0.0;
        double mechCurrentBA = 0.0;
    };

    /**
     * @struct CalibrationLogBundle
     * @brief Validated log dataset plus metadata and deterministic train/holdout split indices.
     */
    struct CalibrationLogBundle
    {
        // Newly constructed bundles are current-format (v3 recorder);
        // imported files overwrite this with the version on disk, so
        // legacy bundles stay labeled legacy and are filtered out.
        std::string schemaVersion = "3.0.0";
        std::string robotName;
        std::string subsystem;          ///< e.g. "electrical", "swerve", "mechanisms.FrontIntake", "couplings.ArmWrist"
        std::string testId;             ///< Registered season-code test ID (e.g. "intake_roller_step")
        std::string recordedAtUtc;      ///< ISO-8601 UTC timestamp when captured
        bool isSimulated = false;       ///< True if captured against simulated robot; false for real robot
        LogTestType testType = LogTestType::Unknown;
        double holdoutFraction = 0.25;  ///< Trailing fraction held out for out-of-sample residual validation
        uint32_t activeModuleMask = 0xFu; ///< Bitmask of logged swerve modules (0b0001..0b1111)
        std::vector<CalibrationLogSample> samples;

        size_t GetTrainEndIndex() const;
        bool IsValid(std::string* outError = nullptr) const;
    };

    /**
     * @class LogBundleImporter
     * @brief Parses and strictly validates calibration bundles from directory (bundle_meta.json + samples.csv)
     *        or single-file JSON strings/files. Fails closed on missing channels, NaN/Inf, or non-monotonic time.
     */
    class LogBundleImporter
    {
    public:
        static LogTestType ParseTestType(std::string_view name);
        static std::string TestTypeToString(LogTestType t);

        /**
         * @brief Loads a calibration bundle directory (expects bundle_meta.json and samples.csv) or a JSON bundle file.
         */
        static bool LoadFromPath(const std::string& path, CalibrationLogBundle& outBundle, std::string* outError = nullptr);

        /**
         * @brief Loads a single-file JSON bundle from string (used by tests & live/bundled transfers).
         */
        static bool LoadFromJsonString(std::string_view jsonText, CalibrationLogBundle& outBundle, std::string* outError = nullptr);

        /**
         * @brief Serializes a bundle cleanly to JSON string.
         */
        static std::string ToJsonString(const CalibrationLogBundle& bundle);

        /**
         * @brief Saves a bundle as bundle_meta.json + samples.csv in the specified directory.
         */
        static bool SaveToDirectory(const CalibrationLogBundle& bundle, const std::string& dirPath, std::string* outError = nullptr);
    };
}
