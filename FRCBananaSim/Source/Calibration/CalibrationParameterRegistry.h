/**
 * @file CalibrationParameterRegistry.h
 * @brief Canonical single-source metadata registry for all calibratable physical parameters (units, bounds, priors, subsystem ownership).
 */

#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace FRCBananaSim::Calibration
{
    /**
     * @struct CalibratedParamSpec
     * @brief Canonical specification for one calibratable physics parameter shared across runtime, fitters, and UI.
     */
    struct CalibratedParamSpec
    {
        std::string canonicalKey;   ///< Key or pattern (e.g. "swerve.steer.scrubEffectiveRadiusM", "mechanisms.<name>.momentOfInertiaKgM2")
        std::string displayName;    ///< Human-friendly label for GUI display
        std::string subsystem;      ///< Owning subsystem ("electrical", "swerve", "materials", "mechanisms.flywheel", "mechanisms.intake", "mechanisms.arm", "mechanisms.elevator", "mechanisms.differential", "couplings", "rollers")
        std::string unit;           ///< Canonical SI display/storage unit (e.g. "Ohm", "V", "m", "Nm", "Nms/rad", "kg*m^2")
        double defaultValue = 0.0;  ///< Baseline default in canonical SI units
        double priorMean = 0.0;     ///< MAP prior center in SI units
        double priorStd = 1.0;      ///< MAP prior 1-sigma in SI units
        double minBound = 0.0;      ///< Lower hard physical bound in SI units
        double maxBound = 1.0;      ///< Upper hard physical bound in SI units
        bool fittable = true;       ///< True if eligible for staged automated identification
        std::string description;    ///< Plain-language explanation of what this parameter does
        std::string quickMeasureHint; ///< Concise instruction for measuring/estimating on the real robot
    };

    /**
     * @class CalibrationParameterRegistry
     * @brief Authoritative parameter metadata lookup, unit conversion to SI, and physical bound clamping.
     */
    class CalibrationParameterRegistry
    {
    public:
        /**
         * @brief Returns the full immutable catalog of calibratable parameter definitions.
         */
        static const std::vector<CalibratedParamSpec>& GetAllSpecs();

        /**
         * @brief Looks up a parameter spec by concrete key, normalizing "mechanisms.<instance>.<field>"
         *        to the canonical pattern "mechanisms.<name>.<field>".
         *        When mechanismRole is provided ("flywheel", "arm", "elevator"), disambiguates shared field names.
         */
        static const CalibratedParamSpec* FindSpec(
            std::string_view key,
            std::string_view mechanismRole = "");

        /**
         * @brief Returns specs belonging to a subsystem, expanding "mechanisms.<name>" placeholders when
         *        a concrete mechanism subsystem (e.g. "mechanisms.shooter") and role (e.g. "flywheel") are given.
         */
        static std::vector<CalibratedParamSpec> GetSpecsForSubsystem(
            std::string_view subsystem,
            std::string_view mechanismRole = "");

        /**
         * @brief Maps any concrete parameter key to its subsystem owner ("electrical", "swerve",
         *        "materials", or "mechanisms.<instance>").
         */
        static std::string ExtractSubsystemFromKey(std::string_view key);

        /**
         * @brief Converts rawValue in `unit` to canonical SI using Core::Units and validates against the spec.
         */
        static std::optional<double> ConvertToSI(
            double rawValue,
            std::string_view unit,
            std::string_view key,
            std::string* outError = nullptr);

        /**
         * @brief Clamps an SI scalar to the parameter's physical [minBound, maxBound] if registered.
         */
        static double ClampToBounds(std::string_view key, double siValue);

        /**
         * @brief Validates that an SI scalar is finite and within [minBound, maxBound] (if registered).
         */
        static bool ValidateValue(std::string_view key, double siValue, std::string* outReason = nullptr);
    };
}
