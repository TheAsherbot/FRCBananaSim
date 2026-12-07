/**
 * @file CalibrationParameterRegistry.cpp
 * @brief Single-source catalog of calibratable physical parameters and unit/bound helpers.
 */

#include "Calibration/CalibrationParameterRegistry.h"
#include "Core/Units/Units.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        std::string NormalizeKeyForLookup(std::string_view key)
        {
            constexpr std::string_view kPrefix = "mechanisms.";
            if (key.rfind(kPrefix, 0) == 0)
            {
                const size_t dotAfterInstance = key.find('.', kPrefix.size());
                if (dotAfterInstance != std::string_view::npos)
                {
                    return "mechanisms.<name>" + std::string(key.substr(dotAfterInstance));
                }
            }
            return std::string(key);
        }

        std::string ReplaceMechanismPlaceholder(std::string_view canonicalKey, std::string_view instanceName)
        {
            constexpr std::string_view kPlaceholder = "mechanisms.<name>";
            if (canonicalKey.rfind(kPlaceholder, 0) == 0 && !instanceName.empty())
            {
                return "mechanisms." + std::string(instanceName) + std::string(canonicalKey.substr(kPlaceholder.size()));
            }
            return std::string(canonicalKey);
        }

        const std::vector<CalibratedParamSpec>& BuildCatalog()
        {
            static const std::vector<CalibratedParamSpec> kSpecs = {
                // --- Electrical / Battery ---
                { "electrical.openCircuitVoltageV", "electrical", "V", 12.6, 12.6, 0.35, 10.5, 13.8, true,
                  "Rest open-circuit battery terminal voltage V_oc" },
                { "electrical.internalResistanceOhm", "electrical", "Ohm", 0.023, 0.023, 0.010, 0.005, 0.080, true,
                  "Lumped battery + main breaker + bus internal resistance R_int" },
                { "electrical.quiescentCurrentA", "electrical", "A", 1.5, 1.5, 1.0, 0.1, 10.0, true,
                  "Baseline RoboRIO / CAN / radio quiescent draw" },

                // --- Swerve Steer & Scrub ---
                { "swerve.steer.coulombFrictionTorqueNm", "swerve", "Nm", 0.08, 0.08, 0.10, 0.0, 2.5, true,
                  "Steer azimuth coulomb bearing/seal friction torque" },
                { "swerve.steer.viscousDampingNmsPerRad", "swerve", "Nms/rad", 0.015, 0.015, 0.030, 0.0, 0.50, true,
                  "Steer azimuth viscous damping coefficient" },
                { "swerve.steer.housingInertiaKgM2", "swerve", "kg*m^2", 0.004, 0.004, 0.004, 0.0002, 0.050, true,
                  "Steer fork/housing rotational inertia about kingpin" },
                { "swerve.steer.scrubEffectiveRadiusM", "swerve", "m", 0.012, 0.012, 0.008, 0.0, 0.050, true,
                  "Effective tread scrub contact patch half-radius for 5-point brush model" },
                { "swerve.steer.scrubStaticToKineticRatio", "swerve", "dimensionless", 1.15, 1.15, 0.25, 0.50, 2.50, true,
                  "Static-to-kinetic friction ratio in contact-patch steer scrub" },

                // --- Swerve Drive & Tire Contact ---
                { "swerve.drive.coulombFrictionTorqueNm", "swerve", "Nm", 0.10, 0.10, 0.15, 0.0, 3.0, true,
                  "Drive axle coulomb bearing/geartrain friction torque" },
                { "swerve.drive.viscousDampingNmsPerRad", "swerve", "Nms/rad", 0.008, 0.008, 0.020, 0.0, 0.50, true,
                  "Drive axle viscous damping coefficient" },
                { "swerve.tire.rollingResistanceCoeff", "swerve", "dimensionless", 0.015, 0.015, 0.015, 0.0, 0.10, true,
                  "Tire-carpet dimensionless rolling resistance C_rr" },
                { "swerve.tire.muStatic", "swerve", "dimensionless", 1.15, 1.15, 0.20, 0.20, 2.00, true,
                  "Static tire-carpet traction coefficient" },
                { "swerve.tire.muKinetic", "swerve", "dimensionless", 0.95, 0.95, 0.20, 0.15, 1.80, true,
                  "Kinetic sliding tire-carpet traction coefficient" },
                { "swerve.tire.lateralFrictionRatio", "swerve", "dimensionless", 1.0, 1.0, 0.20, 0.40, 1.60, true,
                  "Lateral cornering friction/stiffness ratio relative to longitudinal" },
                { "swerve.tire.wheelRadiusM", "swerve", "m", 0.0508, 0.0508, 0.003, 0.025, 0.10, false,
                  "Loaded rolling wheel radius" },

                // --- Mechanisms: Flywheel ---
                { "mechanisms.<name>.momentOfInertiaKgM2", "mechanisms.flywheel", "kg*m^2", 0.0035, 0.0035, 0.005, 1e-5, 1.0, true,
                  "Flywheel total effective rotational inertia at output shaft" },
                { "mechanisms.<name>.coulombFrictionTorqueNm", "mechanisms.flywheel", "Nm", 0.05, 0.05, 0.50, 0.0, 10.0, true,
                  "Flywheel bearing/belt coulomb friction torque" },
                { "mechanisms.<name>.viscousDampingNmsPerRad", "mechanisms.flywheel", "Nms/rad", 0.002, 0.002, 0.050, 0.0, 5.0, true,
                  "Flywheel viscous aerodynamic/bearing damping" },

                // --- Mechanisms: Arm / Hood / Wrist ---
                { "mechanisms.<name>.effectiveInertiaKgM2", "mechanisms.arm", "kg*m^2", 0.35, 0.35, 0.50, 1e-4, 25.0, true,
                  "Arm effective joint rotational inertia" },
                { "mechanisms.<name>.gravityTorquePeakNm", "mechanisms.arm", "Nm", 8.0, 8.0, 10.0, 0.0, 200.0, true,
                  "Peak gravitational torque m*g*r_com at horizontal" },
                { "mechanisms.<name>.comAngleOffsetRad", "mechanisms.arm", "rad", 0.0, 0.0, 0.25, -3.14159265, 3.14159265, true,
                  "Center-of-mass angle offset relative to zeroed sensor angle" },
                { "mechanisms.<name>.coulombFrictionTorqueNm", "mechanisms.arm", "Nm", 0.15, 0.15, 0.30, 0.0, 10.0, true,
                  "Arm joint coulomb friction torque" },
                { "mechanisms.<name>.viscousDampingNmsPerRad", "mechanisms.arm", "Nms/rad", 0.05, 0.05, 0.20, 0.0, 5.0, true,
                  "Arm joint viscous damping coefficient" },
                { "mechanisms.<name>.springStiffnessNmPerRad", "mechanisms.arm", "Nm/rad", 0.0, 0.0, 5.0, 0.0, 100.0, true,
                  "Torsion/spring assist torsional stiffness" },
                { "mechanisms.<name>.springZeroAngleRad", "mechanisms.arm", "rad", 0.0, 0.0, 0.5, -3.14159265, 3.14159265, true,
                  "Neutral preload angle of spring/gas-strut assist" },

                // --- Mechanisms: Elevator ---
                { "mechanisms.<name>.effectiveMassKg", "mechanisms.elevator", "kg", 6.0, 6.0, 5.0, 0.2, 100.0, true,
                  "Reflected effective linear carriage mass (including cascade coupling)" },
                { "mechanisms.<name>.staticFrictionN", "mechanisms.elevator", "N", 4.0, 4.0, 5.0, 0.0, 100.0, true,
                  "Linear elevator bearing/rigging coulomb friction force" },
                { "mechanisms.<name>.viscousDampingNsPerM", "mechanisms.elevator", "N*s/m", 8.0, 8.0, 15.0, 0.0, 200.0, true,
                  "Linear elevator viscous damping coefficient" },
                { "mechanisms.<name>.drumRadiusM", "mechanisms.elevator", "m", 0.025, 0.025, 0.005, 0.005, 0.15, true,
                  "Effective pulley/sprocket pitch radius" },
                { "mechanisms.<name>.gravityScale", "mechanisms.elevator", "dimensionless", 1.0, 1.0, 0.15, 0.0, 2.0, true,
                  "Effective vertical gravity load multiplier (accounts for inclination / spring preload delta)" }
            };
            return kSpecs;
        }

        std::string NormalizeMechanismRoleToSubsystem(std::string_view role)
        {
            if (role == "flywheel" || role == "intake") return "mechanisms.flywheel";
            if (role == "arm" || role == "wrist" || role == "turret" || role == "four_bar") return "mechanisms.arm";
            if (role == "elevator") return "mechanisms.elevator";
            return std::string(role);
        }
    }

    const std::vector<CalibratedParamSpec>& CalibrationParameterRegistry::GetAllSpecs()
    {
        return BuildCatalog();
    }

    const CalibratedParamSpec* CalibrationParameterRegistry::FindSpec(
        std::string_view key,
        std::string_view mechanismRole)
    {
        const std::string normalized = NormalizeKeyForLookup(key);
        const std::string roleSub = mechanismRole.empty()
            ? ""
            : NormalizeMechanismRoleToSubsystem(mechanismRole);
        const CalibratedParamSpec* fallback = nullptr;
        for (const auto& spec : BuildCatalog())
        {
            if (spec.canonicalKey == normalized)
            {
                if (!roleSub.empty() && spec.subsystem == roleSub)
                {
                    return &spec;
                }
                if (!fallback) fallback = &spec;
            }
        }
        return fallback;
    }

    std::vector<CalibratedParamSpec> CalibrationParameterRegistry::GetSpecsForSubsystem(
        std::string_view subsystem,
        std::string_view mechanismRole)
    {
        std::vector<CalibratedParamSpec> out;
        std::string targetSub(subsystem);
        std::string mechInstance;

        constexpr std::string_view kMechPrefix = "mechanisms.";
        if (subsystem.rfind(kMechPrefix, 0) == 0 && !mechanismRole.empty())
        {
            mechInstance = std::string(subsystem.substr(kMechPrefix.size()));
            targetSub = NormalizeMechanismRoleToSubsystem(mechanismRole);
        }

        for (const auto& spec : BuildCatalog())
        {
            if (spec.subsystem == targetSub)
            {
                CalibratedParamSpec copy = spec;
                if (!mechInstance.empty())
                {
                    copy.canonicalKey = ReplaceMechanismPlaceholder(spec.canonicalKey, mechInstance);
                    copy.subsystem = std::string(subsystem);
                }
                out.push_back(std::move(copy));
            }
        }
        return out;
    }

    std::string CalibrationParameterRegistry::ExtractSubsystemFromKey(std::string_view key)
    {
        if (key.rfind("electrical.", 0) == 0) return "electrical";
        if (key.rfind("swerve.", 0) == 0) return "swerve";
        if (key.rfind("materials.", 0) == 0) return "materials";
        constexpr std::string_view kMechPrefix = "mechanisms.";
        if (key.rfind(kMechPrefix, 0) == 0)
        {
            const size_t dotAfterInstance = key.find('.', kMechPrefix.size());
            if (dotAfterInstance != std::string_view::npos)
            {
                return std::string(key.substr(0, dotAfterInstance));
            }
            return std::string(key);
        }
        return "";
    }

    std::optional<double> CalibrationParameterRegistry::ConvertToSI(
        double rawValue,
        std::string_view unit,
        std::string_view key,
        std::string* outError)
    {
        if (!std::isfinite(rawValue))
        {
            if (outError) *outError = "Parameter value is non-finite for key: " + std::string(key);
            return std::nullopt;
        }

        double si = rawValue;
        if (!unit.empty() && unit != "dimensionless" && unit != "none")
        {
            const std::string unitStr(unit);
            if (!Core::Units::Units::IsValidUnit(unitStr))
            {
                if (outError) *outError = "Unrecognized unit '" + unitStr + "' for key: " + std::string(key);
                return std::nullopt;
            }
            si = Core::Units::Units::ToSI(rawValue, unitStr);
        }

        std::string reason;
        if (!ValidateValue(key, si, &reason))
        {
            if (outError) *outError = reason;
            return std::nullopt;
        }
        return si;
    }

    double CalibrationParameterRegistry::ClampToBounds(std::string_view key, double siValue)
    {
        const CalibratedParamSpec* spec = FindSpec(key);
        if (!spec || !std::isfinite(siValue))
        {
            return spec ? spec->defaultValue : siValue;
        }
        return std::clamp(siValue, spec->minBound, spec->maxBound);
    }

    bool CalibrationParameterRegistry::ValidateValue(std::string_view key, double siValue, std::string* outReason)
    {
        if (!std::isfinite(siValue))
        {
            if (outReason) *outReason = "Non-finite value for key: " + std::string(key);
            return false;
        }

        const CalibratedParamSpec* spec = FindSpec(key);
        if (spec && (siValue < spec->minBound || siValue > spec->maxBound))
        {
            if (outReason)
            {
                std::ostringstream oss;
                oss << "Parameter '" << key << "' value " << siValue << " " << spec->unit
                    << " outside physical bounds [" << spec->minBound << ", " << spec->maxBound << "]";
                *outReason = oss.str();
            }
            return false;
        }
        return true;
    }
}
