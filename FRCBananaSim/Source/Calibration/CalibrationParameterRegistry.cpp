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
        std::string NormalizePrefixPattern(std::string_view key, std::string_view prefix, std::string_view placeholder)
        {
            if (key.rfind(prefix, 0) == 0)
            {
                const size_t dotAfterInstance = key.find('.', prefix.size());
                if (dotAfterInstance != std::string_view::npos)
                {
                    return std::string(placeholder) + std::string(key.substr(dotAfterInstance));
                }
            }
            return {};
        }

        std::string NormalizeKeyForLookup(std::string_view key)
        {
            if (auto s = NormalizePrefixPattern(key, "mechanisms.", "mechanisms.<name>"); !s.empty()) return s;
            if (auto s = NormalizePrefixPattern(key, "couplings.", "couplings.<name>"); !s.empty()) return s;
            if (auto s = NormalizePrefixPattern(key, "rollers.", "rollers.<name>"); !s.empty()) return s;
            if (auto s = NormalizePrefixPattern(key, "materials.", "materials.<name>"); !s.empty()) return s;
            if (auto s = NormalizePrefixPattern(key, "cameras.", "cameras.<name>"); !s.empty()) return s;
            if (auto s = NormalizePrefixPattern(key, "sensors.", "sensors.<name>"); !s.empty()) return s;
            return std::string(key);
        }

        std::string ReplaceInstancePlaceholder(
            std::string_view canonicalKey,
            std::string_view placeholder,
            std::string_view prefix,
            std::string_view instanceName)
        {
            if (canonicalKey.rfind(placeholder, 0) == 0 && !instanceName.empty())
            {
                return std::string(prefix) + std::string(instanceName) +
                       std::string(canonicalKey.substr(placeholder.size()));
            }
            return std::string(canonicalKey);
        }

        const std::vector<CalibratedParamSpec>& BuildCatalog()
        {
            static const std::vector<CalibratedParamSpec> kSpecs = {
                // =============================================================
                // --- Electrical / Battery ---
                // =============================================================
                { "electrical.openCircuitVoltageV", "Open-Circuit Battery Voltage", "electrical", "V",
                  12.6, 12.6, 0.35, 10.5, 13.8, true,
                  "Resting battery terminal voltage with negligible load current.",
                  "Measure with a multimeter or Driver Station while the robot is enabled and idle." },
                { "electrical.internalResistanceOhm", "Battery & Bus Internal Resistance", "electrical", "Ohm",
                  0.023, 0.023, 0.010, 0.005, 0.080, true,
                  "Total voltage sag per amp drawn across battery cells, main breaker, and PDP/PDH wiring.",
                  "Check with a Battery Beak or fit from a high-current pulse test: R = (V_rest - V_load) / I_total." },
                { "electrical.quiescentCurrentA", "Quiescent Baseline Current", "electrical", "A",
                  1.5, 1.5, 1.0, 0.1, 10.0, true,
                  "Steady current drawn by the RoboRIO, radio, CAN bus, and sensors when motors are off.",
                  "Read total PDH/PDP current while disabled or enabled with all motors at 0 V." },
                { "electrical.brownoutWarningV", "Brownout Warning Threshold", "electrical", "V",
                  6.8, 6.8, 0.3, 5.5, 9.5, false,
                  "Battery voltage below which simulated brownout warnings trigger.",
                  "Match WPILib / RoboRIO hardware warning threshold (default 6.8 V)." },
                { "electrical.brownoutShutoffV", "Brownout Shutoff Threshold", "electrical", "V",
                  6.3, 6.3, 0.3, 5.0, 8.5, false,
                  "Battery voltage below which PWM/CAN outputs cut off in brownout protection.",
                  "Match RoboRIO brownout voltage setting (default 6.3 V)." },
                { "electrical.brownoutRecoveryV", "Brownout Recovery Threshold", "electrical", "V",
                  7.5, 7.5, 0.3, 6.0, 10.5, false,
                  "Battery voltage required for brownout outputs to re-enable.",
                  "Keep 0.8-1.2 V above brownout shutoff to reflect hysteresis." },
                { "electrical.regulatedRailVoltageV", "Regulated Servo Rail Voltage", "electrical", "V",
                  6.0, 6.0, 0.3, 4.8, 7.5, false,
                  "Output voltage of the VRM/RPM powering PWM smart servos.",
                  "Measure servo power rail with a multimeter under idle load (typically 6.0 V)." },
                { "electrical.regulatedRailCurrentLimitA", "Regulated Rail Current Limit", "electrical", "A",
                  2.2, 2.2, 0.5, 0.5, 10.0, false,
                  "Maximum current supplied by the regulated servo rail before rail droop/limit.",
                  "Check VRM/RPM datasheet continuous current rating (e.g. 2.2 A for REV RPM 6V)." },
                { "electrical.regulatedRailEfficiency", "Regulated Rail Efficiency", "electrical", "dimensionless",
                  0.88, 0.88, 0.05, 0.50, 1.0, false,
                  "DC-DC converter efficiency when converting 12V battery power to the servo rail.",
                  "Leave at 0.85-0.90 unless measuring heavy servo power draw." },

                // =============================================================
                // --- Swerve Steering ---
                // =============================================================
                { "swerve.steer.coulombFrictionTorqueNm", "Steer Bearing Coulomb Friction", "swerve", "Nm",
                  0.08, 0.08, 0.50, 0.0, 8.0, true,
                  "Constant breakaway and sliding friction torque inside the steer gearbox and kingpin bearings.",
                  "Lift robot on blocks and slowly ramp steer voltage until the module just starts turning." },
                { "swerve.steer.viscousDampingNmsPerRad", "Steer Viscous Damping", "swerve", "Nms/rad",
                  0.015, 0.015, 0.030, 0.0, 0.50, true,
                  "Speed-proportional drag torque in the steer azimuth drive.",
                  "Fit from an off-ground steer step/sweep test comparing top steer speed vs applied voltage." },
                { "swerve.steer.housingInertiaKgM2", "Steer Fork Rotational Inertia", "swerve", "kg*m^2",
                  0.004, 0.004, 0.004, 0.0002, 0.050, true,
                  "Rotational inertia of the swerve fork/wheel assembly about the vertical steering axis.",
                  "Fit from off-ground steer step acceleration or estimate from CAD inertia tensor." },
                { "swerve.steer.scrubEffectiveRadiusM", "Steer Carpet Scrub Contact Radius", "swerve", "m",
                  0.012, 0.012, 0.006, 0.0, 0.025, true,
                  "Effective contact patch lever arm resisting steering rotation on carpet.",
                  "Measure tread width (~0.025-0.038 m) and fit via an on-carpet steer sweep test." },
                { "swerve.steer.scrubStaticToKineticRatio", "Steer Scrub Static/Kinetic Ratio", "swerve", "dimensionless",
                  1.15, 1.15, 0.25, 0.50, 2.50, true,
                  "Multiplier for extra stiction when steering breaks away from rest on carpet.",
                  "Observe breakaway delay in slow on-carpet steer reversals vs steady turning." },
                { "swerve.steer.coupleRatio", "Steer-to-Drive Bevel Coupling Ratio", "swerve", "dimensionless",
                  0.0, 0.0, 2.0, -6.0, 6.0, true,
                  "Coaxial swerve bevel gear ratio (drive motor rotor revolutions per azimuth revolution, matching CTRE kCoupleRatio). 0 disables coupling.",
                  "Use CTRE Tuner X kCoupleRatio (~3.125-3.857 for SDS MK4i/MK5n) or fit from a steer-step test." },
                { "swerve.steer.voltageDeadbandV", "Steer ESC Voltage Deadband", "swerve", "V",
                  0.0, 0.0, 0.12, 0.0, 0.30, true,
                  "Inverter dead-time and static voltage offset before steer motor torque develops (typically 0.10-0.25 V on TalonFX).",
                  "Fit from steer step/holding logs where small holding voltages produce negligible current." },
                { "swerve.steer.efficiency", "Steer Gearbox Efficiency", "swerve", "dimensionless",
                  0.92, 0.92, 0.05, 0.40, 1.0, false,
                  "Mechanical torque efficiency of the steer stage gears.",
                  "Use ~0.90-0.95 for spur/planetary, ~0.85 if heavily loaded bevel." },

                // =============================================================
                // --- Swerve Driving & Tires ---
                // =============================================================
                { "swerve.drive.coulombFrictionTorqueNm", "Drive Axle Coulomb Friction", "swerve", "Nm",
                  0.10, 0.10, 0.15, 0.0, 3.0, true,
                  "Constant mechanical drag torque in the drive bevel/spur gears and wheel bearings.",
                  "Measure minimum drive voltage to roll on blocks or fit from drive coastdown." },
                { "swerve.drive.viscousDampingNmsPerRad", "Drive Viscous Damping", "swerve", "Nms/rad",
                  0.008, 0.008, 0.020, 0.0, 0.50, true,
                  "Speed-proportional losses in drive bearings and grease.",
                  "Fit from drive free-speed / coastdown deceleration slope." },
                { "swerve.drive.voltageDeadbandV", "Drive ESC Voltage Deadband", "swerve", "V",
                  0.0, 0.0, 0.12, 0.0, 0.30, true,
                  "Inverter dead-time and static voltage offset before drive motor current develops (typically 0.10-0.20 V on TalonFX).",
                  "Fit from low-voltage drive ramps or steady-state V-I logs." },
                { "swerve.drive.efficiency", "Drive Gearbox Efficiency", "swerve", "dimensionless",
                  0.96, 0.96, 0.04, 0.40, 1.0, false,
                  "Mechanical torque transmission efficiency from drive motor to wheel axle.",
                  "Typically 0.92-0.96 for commercial swerve modules." },
                { "swerve.tire.rollingResistanceCoeff", "Tire-Carpet Rolling Resistance (Crr)", "swerve", "dimensionless",
                  0.015, 0.015, 0.015, 0.0, 0.10, true,
                  "Dimensionless rolling drag force divided by normal weight on FRC carpet.",
                  "Run a straight-line drive coastdown test or push robot with a luggage scale on carpet." },
                { "swerve.tire.muStatic", "Tire Static Traction Coefficient", "swerve", "dimensionless",
                  1.15, 1.15, 0.20, 0.20, 2.00, true,
                  "Peak grip coefficient before the tire breaks loose and begins skidding.",
                  "Pull chassis horizontally on carpet with a force gauge until wheels slip, divided by robot weight." },
                { "swerve.tire.muKinetic", "Tire Kinetic Sliding Coefficient", "swerve", "dimensionless",
                  0.95, 0.95, 0.20, 0.15, 1.80, true,
                  "Sliding traction coefficient while wheels are actively spinning faster than ground speed.",
                  "Measure steady drag force while wheels skid or fit from a high-voltage traction ramp." },
                { "swerve.tire.lateralFrictionRatio", "Lateral-to-Longitudinal Grip Ratio", "swerve", "dimensionless",
                  1.0, 1.0, 0.20, 0.40, 1.60, true,
                  "Sideways cornering grip multiplier relative to forward drive grip.",
                  "Adjust if robot drifts wider or tighter in high-speed turns than simulated." },
                { "swerve.tire.wheelRadiusM", "Loaded Tire Rolling Radius", "swerve", "m",
                  0.0508, 0.0508, 0.003, 0.025, 0.10, false,
                  "Effective rolling radius of the wheel under robot weight (half of worn tread diameter).",
                  "Measure wheel diameter with calipers or roll 10 turns and divide distance by 20*pi." },
                { "swerve.tire.loadSensitivityBeta", "Tire Load Sensitivity Exponent", "swerve", "dimensionless",
                  0.12, 0.12, 0.08, 0.0, 0.50, false,
                  "Reduces peak friction coefficient slightly under heavy weight transfer.",
                  "Keep 0.08-0.18 for compliant tread; reduce toward 0 for hard wheels." },
                { "swerve.tire.stribeckVelocityMps", "Tire Stribeck Slip Transition Speed", "swerve", "m/s",
                  0.15, 0.15, 0.10, 0.02, 1.0, false,
                  "Relative wheel slip velocity where static grip transitions down to kinetic grip.",
                  "Default 0.15 m/s; lower for sharper breakaway snap." },

                // =============================================================
                // --- Mechanisms: Shooter / Flywheel ---
                // =============================================================
                { "mechanisms.<name>.momentOfInertiaKgM2", "Flywheel Rotational Inertia", "mechanisms.flywheel", "kg*m^2",
                  0.0035, 0.0035, 0.005, 1e-5, 1.0, true,
                  "Total effective rotational inertia of the shooter wheel, shaft, and pulleys at the output shaft.",
                  "Estimate from CAD mass properties or fit from step spin-up acceleration." },
                { "mechanisms.<name>.coulombFrictionTorqueNm", "Flywheel Coulomb Friction", "mechanisms.flywheel", "Nm",
                  0.05, 0.05, 0.50, 0.0, 10.0, true,
                  "Constant bearing and belt preload drag opposing shooter rotation.",
                  "Measure minimum voltage to start spinning or fit from the end of a coastdown curve." },
                { "mechanisms.<name>.viscousDampingNmsPerRad", "Flywheel Viscous / Aero Damping", "mechanisms.flywheel", "Nms/rad",
                  0.002, 0.002, 0.050, 0.0, 5.0, true,
                  "Speed-dependent aerodynamic windage and bearing drag on the shooter.",
                  "Fit from exponential decay at high RPM during a coastdown test." },
                { "mechanisms.<name>.efficiency", "Flywheel Drive Efficiency", "mechanisms.flywheel", "dimensionless",
                  0.95, 0.95, 0.05, 0.40, 1.0, false,
                  "Belt/gear power efficiency from motor shaft to shooter wheel.",
                  "Typically 0.92-0.98 for direct or single-stage belt drive." },
                { "mechanisms.<name>.rollerInertiaKgM2", "Secondary Roller Reflected Inertia", "mechanisms.flywheel", "kg*m^2",
                  0.0, 0.0, 0.002, 0.0, 0.50, false,
                  "Additional rotational inertia of coupled feeder/compression rollers.",
                  "Compute from CAD inertia of secondary rollers if mechanically linked." },

                // =============================================================
                // --- Mechanisms: Intake (Dedicated, never merged into shooter) ---
                // =============================================================
                { "mechanisms.<name>.momentOfInertiaKgM2", "Intake Roller Rotational Inertia", "mechanisms.intake", "kg*m^2",
                  0.0015, 0.0015, 0.003, 1e-5, 0.50, true,
                  "Effective rotational inertia of the intake shafts, tubes, and pulleys.",
                  "Fit from a roller step + coast test or read from CAD about the spin axis." },
                { "mechanisms.<name>.coulombFrictionTorqueNm", "Intake Bearing & Belt Friction", "mechanisms.intake", "Nm",
                  0.06, 0.06, 0.40, 0.0, 10.0, true,
                  "Constant friction from polycord belts, bearings, and dead-axle seals.",
                  "Measure minimum duty/voltage to spin the intake rollers smoothly." },
                { "mechanisms.<name>.viscousDampingNmsPerRad", "Intake Viscous Damping", "mechanisms.intake", "Nms/rad",
                  0.003, 0.003, 0.050, 0.0, 5.0, true,
                  "Speed-proportional drag along the intake drive train.",
                  "Fit from high-speed intake spin-up and coastdown telemetry." },
                { "mechanisms.<name>.efficiency", "Intake Transmission Efficiency", "mechanisms.intake", "dimensionless",
                  0.90, 0.90, 0.06, 0.35, 1.0, false,
                  "Power efficiency across intake belts/chains.",
                  "Use ~0.85-0.92 for polycord or multi-roller belt drives." },

                // =============================================================
                // --- Mechanisms: Arm / Hood / Wrist / Turret / Four-Bar ---
                // =============================================================
                { "mechanisms.<name>.effectiveInertiaKgM2", "Effective Joint Rotational Inertia", "mechanisms.arm", "kg*m^2",
                  0.35, 0.35, 0.50, 1e-4, 25.0, true,
                  "Total rotational inertia about the pivot (arm link plus reflected motor rotor inertia).",
                  "Fit from dynamic sweep acceleration or compute J_link + N * J_rotor * G^2." },
                { "mechanisms.<name>.gravityTorquePeakNm", "Peak Gravity Torque (m*g*r_com)", "mechanisms.arm", "Nm",
                  8.0, 8.0, 10.0, 0.0, 200.0, true,
                  "Maximum gravitational torque when the mechanism's center of mass is horizontal (0 Nm for vertical-axis turrets).",
                  "Hold arm horizontal with a scale at a known lever arm, or calculate mass * 9.81 * COM distance." },
                { "mechanisms.<name>.comAngleOffsetRad", "Center-of-Mass Angle Offset", "mechanisms.arm", "rad",
                  0.0, 0.0, 0.25, -3.14159265, 3.14159265, true,
                  "Angle offset between encoder zero and true horizontal center of mass.",
                  "Note the angle where gravity pull is maximum (cos=1) relative to your zeroed angle." },
                { "mechanisms.<name>.coulombFrictionTorqueNm", "Pivot Coulomb Friction", "mechanisms.arm", "Nm",
                  0.15, 0.15, 0.30, 0.0, 10.0, true,
                  "Constant static/sliding friction torque in pivot bearings, chains, or gearboxes.",
                  "Command slow up/down motion and take half the difference between up and down holding voltages." },
                { "mechanisms.<name>.viscousDampingNmsPerRad", "Pivot Viscous Damping", "mechanisms.arm", "Nms/rad",
                  0.05, 0.05, 0.20, 0.0, 5.0, true,
                  "Velocity-proportional damping resisting angular motion.",
                  "Fit from multi-speed oscillation or sine sweep telemetry." },
                { "mechanisms.<name>.springStiffnessNmPerRad", "Counterbalance Spring Stiffness", "mechanisms.arm", "Nm/rad",
                  0.0, 0.0, 5.0, 0.0, 100.0, true,
                  "Torsional spring rate assisting or opposing joint deflection from rest angle.",
                  "Measure torque change per radian when deflecting against surgical tubing or torsion springs." },
                { "mechanisms.<name>.springZeroAngleRad", "Spring Neutral Angle", "mechanisms.arm", "rad",
                  0.0, 0.0, 0.5, -3.14159265, 3.14159265, true,
                  "Joint angle where the counterbalance spring exerts zero net torque.",
                  "Observe angle where tubing/spring goes slack." },
                { "mechanisms.<name>.constantSpringPreloadNm", "Constant Spring / Gas Strut Preload", "mechanisms.arm", "Nm",
                  0.0, 0.0, 5.0, -100.0, 100.0, false,
                  "Constant counterbalance torque (or peak gas-strut torque) supporting the arm.",
                  "Measure static support torque subtracted from gravity load." },
                { "mechanisms.<name>.efficiency", "Pivot Gearbox Efficiency", "mechanisms.arm", "dimensionless",
                  0.90, 0.90, 0.06, 0.35, 1.0, false,
                  "Mechanical efficiency of the planetary/chain/belt stage.",
                  "Use ~0.85-0.92 for multi-stage planetaries + chain." },

                // =============================================================
                // --- Mechanisms: Elevator ---
                // =============================================================
                { "mechanisms.<name>.effectiveMassKg", "Effective Linear Carriage Mass", "mechanisms.elevator", "kg",
                  6.0, 6.0, 5.0, 0.2, 100.0, true,
                  "Effective inertial mass including cascade stage multipliers and reflected motor inertia.",
                  "Weigh carriage + stages (for cascade sum k^2 * m_k) or fit from step acceleration." },
                { "mechanisms.<name>.staticFrictionN", "Linear Rigging & Bearing Friction", "mechanisms.elevator", "N",
                  4.0, 4.0, 5.0, 0.0, 100.0, true,
                  "Constant sliding friction force from linear bearings, pads, and rigging.",
                  "Measure upward vs downward holding force with a scale or fit from up/down sweep." },
                { "mechanisms.<name>.viscousDampingNsPerM", "Linear Viscous Damping", "mechanisms.elevator", "N*s/m",
                  8.0, 8.0, 15.0, 0.0, 200.0, true,
                  "Speed-proportional drag force along elevator travel.",
                  "Fit from steady-velocity up/down elevator sweeps." },
                { "mechanisms.<name>.drumRadiusM", "Spool / Sprocket Pitch Radius", "mechanisms.elevator", "m",
                  0.025, 0.025, 0.005, 0.005, 0.15, true,
                  "Effective pitch radius converting motor shaft rotation to linear cable/chain travel.",
                  "Measure sprocket pitch diameter / 2 or spool + half rope diameter." },
                { "mechanisms.<name>.gravityScale", "Effective Gravity Multiplier", "mechanisms.elevator", "dimensionless",
                  1.0, 1.0, 0.15, 0.0, 2.0, true,
                  "Scales vertical gravity load (sin(tiltAngle) for angled elevators, or cascade force factor).",
                  "Set to sin(elevationAngle) for tilted elevators; 1.0 for vertical." },
                { "mechanisms.<name>.springPreloadForceN", "Constant-Force Spring Counterbalance", "mechanisms.elevator", "N",
                  0.0, 0.0, 15.0, -300.0, 300.0, false,
                  "Upward preload force from constant-force springs or surgical tubing.",
                  "Add rated force of all parallel constant-force springs (in Newtons)." },
                { "mechanisms.<name>.efficiency", "Elevator Gearbox Efficiency", "mechanisms.elevator", "dimensionless",
                  0.90, 0.90, 0.06, 0.35, 1.0, false,
                  "Mechanical power efficiency across elevator gearbox and pulleys.",
                  "Typically 0.85-0.92 for belt/chain rigged elevators." },

                // =============================================================
                // --- Mechanisms: Differential (Coupled 2-DOF) ---
                // =============================================================
                { "mechanisms.<name>.inertiaAKgM2", "Differential Axis A Effective Inertia", "mechanisms.differential", "kg*m^2",
                  0.12, 0.12, 0.25, 1e-4, 20.0, true,
                  "Lumped rotational inertia along primary differential axis A (e.g. wrist pitch).",
                  "Estimate from CAD or fit from single-axis differential sweep." },
                { "mechanisms.<name>.inertiaBKgM2", "Differential Axis B Effective Inertia", "mechanisms.differential", "kg*m^2",
                  0.06, 0.06, 0.15, 1e-4, 20.0, true,
                  "Lumped rotational inertia along secondary differential axis B (e.g. wrist roll).",
                  "Estimate from CAD or fit from opposing-motor differential sweep." },
                { "mechanisms.<name>.coulombFrictionANm", "Differential Axis A Coulomb Friction", "mechanisms.differential", "Nm",
                  0.10, 0.10, 0.25, 0.0, 10.0, true,
                  "Breakaway/sliding Coulomb friction torque on differential joint A.",
                  "Run both motors together (pure axis A) slowly and note breakaway voltage." },
                { "mechanisms.<name>.coulombFrictionBNm", "Differential Axis B Coulomb Friction", "mechanisms.differential", "Nm",
                  0.08, 0.08, 0.20, 0.0, 10.0, true,
                  "Breakaway/sliding Coulomb friction torque on differential joint B.",
                  "Run motors in opposition (pure axis B) slowly and note breakaway voltage." },
                { "mechanisms.<name>.viscousDampingANmsPerRad", "Differential Axis A Viscous Damping", "mechanisms.differential", "Nms/rad",
                  0.03, 0.03, 0.10, 0.0, 5.0, true,
                  "Speed-proportional damping along differential axis A.",
                  "Fit from steady-velocity axis A motion." },
                { "mechanisms.<name>.viscousDampingBNmsPerRad", "Differential Axis B Viscous Damping", "mechanisms.differential", "Nms/rad",
                  0.02, 0.02, 0.10, 0.0, 5.0, true,
                  "Speed-proportional damping along differential axis B.",
                  "Fit from steady-velocity axis B motion." },
                { "mechanisms.<name>.efficiency", "Differential Gear Mesh Efficiency", "mechanisms.differential", "dimensionless",
                  0.92, 0.92, 0.06, 0.35, 1.0, false,
                  "Baseline power efficiency through the differential spider/bevel cluster.",
                  "Typically 0.85-0.95 for bevel gears or CoreXY belts." },
                { "mechanisms.<name>.crossAxisFrictionCoupling", "Coupled Cross-Axis Load Friction", "mechanisms.differential", "dimensionless",
                  0.08, 0.08, 0.10, 0.0, 1.0, true,
                  "Fraction of one axis's bevel/mesh torque that increases friction on the other axis when loaded.",
                  "Hold/load axis B while driving axis A; fit the extra drag observed vs unloaded axis A." },
                { "mechanisms.<name>.crossAxisViscousDragNmsPerRad", "Coupled Cross-Axis Viscous Drag", "mechanisms.differential", "Nms/rad",
                  0.005, 0.005, 0.03, -1.0, 1.0, true,
                  "Cross-coupled viscous torque exerted on axis B when axis A spins (and vice versa) via shared carrier.",
                  "Spin motor A while leaving motor B uncommanded and measure induced velocity/drag on B." },
                { "mechanisms.<name>.meshEfficiencyLoss", "Differential Bevel Mesh Loss", "mechanisms.differential", "dimensionless",
                  0.05, 0.05, 0.05, 0.0, 0.50, true,
                  "Additional torque loss inside the bevel/belt differential mesh under opposing motor loads.",
                  "Compare current draw when both motors oppose vs drive unloaded." },
                { "mechanisms.<name>.backlashRad", "Differential Gear Backlash", "mechanisms.differential", "rad",
                  0.01, 0.01, 0.02, 0.0, 0.25, false,
                  "Angular free play in bevel gears or belts before reversing torque engages the opposite tooth flank.",
                  "Gently rock output link by hand while holding both motors locked and measure angle play." },

                // =============================================================
                // --- Coaxial & Coupled Mechanisms (couplings.<name>.<field>) ---
                // =============================================================
                { "couplings.<name>.efficiency", "Transmission Efficiency", "couplings", "dimensionless",
                  0.95, 0.95, 0.05, 0.30, 1.0, true,
                  "Mechanical torque transmission efficiency between master and slave shafts.",
                  "Measure output torque / (ratio * input torque) or fit from coupled current draw." },
                { "couplings.<name>.backlashRad", "Transmission Backlash / Slop", "couplings", "rad",
                  0.01, 0.01, 0.02, 0.0, 0.25, true,
                  "Deadband play (chain slack, belt stretch, gear lash) before slave joint tracks master reversal.",
                  "Hold master shaft fixed and measure how far the slave link rocks freely." },
                { "couplings.<name>.couplingStiffnessNmPerRad", "Transmission Torsional Stiffness", "couplings", "Nm/rad",
                  5000.0, 5000.0, 4000.0, 10.0, 200000.0, false,
                  "Effective spring stiffness of the belt, chain, or shaft connecting master and slave.",
                  "Increase for stiff gear drives; decrease for long compliant belts or cables." },
                { "couplings.<name>.couplingDampingNmsPerRad", "Transmission Structural Damping", "couplings", "Nms/rad",
                  50.0, 50.0, 40.0, 0.1, 10000.0, false,
                  "Internal damping of oscillation across the mechanical coupling.",
                  "Tune to match oscillation settling rate after abrupt stops." },
                { "couplings.<name>.coaxialBearingDragNm", "Coaxial Inter-Shaft Bearing Drag", "couplings", "Nm",
                  0.05, 0.05, 0.10, 0.0, 10.0, true,
                  "Coulomb friction torque transferred between coaxial/nested shafts when one spins relative to the other.",
                  "Spin the inner shaft while the outer shaft is free and measure whether the outer shaft creeps." },
                { "couplings.<name>.coaxialViscousCouplingNmsPerRad", "Coaxial Viscous Shear Coupling", "couplings", "Nms/rad",
                  0.01, 0.01, 0.04, 0.0, 5.0, true,
                  "Speed-proportional drag torque transferred across coaxial sleeve bearings/seals.",
                  "Fit from slave shaft drift velocity as master shaft speed varies." },
                { "couplings.<name>.loadTransferFrictionCoeff", "Load-Dependent Coupling Friction", "couplings", "dimensionless",
                  0.04, 0.04, 0.08, 0.0, 1.0, true,
                  "Extra friction torque proportional to transmitted load (belt tension / gear radial load).",
                  "Compare free-running friction vs friction while lifting/holding a heavy slave load." },

                // =============================================================
                // --- Rollers (rollers.<name>.<field>) ---
                // =============================================================
                { "rollers.<name>.complianceK", "Roller Radial Compliance Stiffness", "rollers", "N/m",
                  25000.0, 25000.0, 10000.0, 500.0, 500000.0, false,
                  "Effective radial spring constant of compliant silicone/foam rollers compressing a game piece.",
                  "Press roller with a known force and measure compression depth: k = F / delta_x." },
                { "rollers.<name>.frictionMu", "Roller Surface Friction Coefficient", "rollers", "dimensionless",
                  0.85, 0.85, 0.25, 0.05, 2.50, false,
                  "Tangential grip coefficient between roller tread and game piece.",
                  "Adjust or edit the underlying Material Pair in the Materials page." },
                { "rollers.<name>.restitutionE", "Roller Bounce Restitution", "rollers", "dimensionless",
                  0.20, 0.20, 0.15, 0.0, 0.95, false,
                  "Elastic bounce coefficient when a game piece impacts the roller.",
                  "Drop a game piece onto the stationary roller and take sqrt(bounceHeight / dropHeight)." },
                { "rollers.<name>.speedRatio", "Roller-to-Motor Speed Ratio", "rollers", "dimensionless",
                  1.0, 1.0, 0.2, 0.05, 10.0, false,
                  "Surface gear ratio between the driving mechanism shaft and this specific roller.",
                  "Compute pulley/sprocket tooth ratio from driver shaft to this roller." },
                { "rollers.<name>.maxDiameterExpansionM", "Max Centrifugal Diameter Expansion", "rollers", "m",
                  0.0, 0.0, 0.006, 0.0, 0.05, false,
                  "Total outer diameter growth (e.g. 0.0127 m = 0.5 in) reached at or above the reference angular speed.",
                  "Measure high-speed diameter with a strobe/high-speed video minus static wheel diameter." },
                { "rollers.<name>.expansionRefRadPerSec", "Expansion Reference Angular Speed", "rollers", "rad/s",
                  157.07963268, 157.07963268, 50.0, 10.0, 2000.0, false,
                  "Roller shaft angular velocity (rad/s; 157.08 rad/s = 1500 RPM) at which full centrifugal diameter expansion is reached.",
                  "Use free-speed or operating RPM of the roller shaft converted to rad/s (RPM * pi / 30)." },
                { "rollers.<name>.coreRadiusM", "Solid Inner Hub Core Radius", "rollers", "m",
                  0.0, 0.0, 0.005, 0.0, 0.15, false,
                  "Impenetrable inner plastic hub/axle radius (m) inside compliant wheels; 0 auto-derives ~45% of outer radius.",
                  "Measure the solid wheel core/hub radius inside the compliant fingers or spokes." },

                // =============================================================
                // --- Materials (materials.<name>.<field>) ---
                // =============================================================
                { "materials.<name>.densityKgM3", "Material Bulk Density", "materials", "kg/m^3",
                  1200.0, 1200.0, 500.0, 10.0, 20000.0, false,
                  "Mass per unit volume used for link mass/inertia checks.",
                  "Weigh a sample block of known volume or look up material datasheet." },
                { "materials.<name>.friction", "Material Base Surface Friction", "materials", "dimensionless",
                  0.50, 0.50, 0.20, 0.01, 2.50, false,
                  "Fallback friction coefficient when no explicit Material Pair entry exists for two contacting materials.",
                  "Place a sample on a ramp and measure tilt angle at slip: mu = tan(theta)." },
                { "materials.<name>.restitution", "Material Bounce Restitution", "materials", "dimensionless",
                  0.15, 0.15, 0.10, 0.0, 0.98, false,
                  "Elastic rebound coefficient (0 = dead stop, 1 = perfect bounce).",
                  "Drop object from known height h0 and measure bounce h1: e = sqrt(h1 / h0)." },


                // --- Sensor Noise (sensors.<name>.<field>, SN-3) ---
                { "sensors.<name>.gyroWhiteNoiseDensity", "Gyro White Noise Density", "sensors", "rad/s/sqrt(Hz)",
                  0.0, 0.001, 0.001, 0.0, 0.1, true,
                  "Measured from stationary Allan fit; preset prior until fitted.",
                  "Record 60-120 s stationary, fit on Sensor Noise page." },
                { "sensors.<name>.gyroBiasInstability", "Gyro Bias Instability", "sensors", "rad/s",
                  0.0, 0.0001, 0.0001, 0.0, 0.01, true,
                  "Allan floor bias drift magnitude.", "Stationary Allan fit." },
                { "sensors.<name>.gyroBiasCorrelationTimeS", "Gyro Bias Correlation Time", "sensors", "s",
                  300.0, 300.0, 100.0, 1.0, 3600.0, true,
                  "Bias drift correlation time from Allan floor location.", "Stationary Allan fit." },
                { "sensors.<name>.gyroInitialBiasStdDev", "Gyro Initial Bias StdDev", "sensors", "rad/s",
                  0.0, 0.0, 0.001, 0.0, 0.01, true,
                  "Per-power-cycle turn-on bias spread.", "Multiple stationary recordings across power cycles." },
                { "sensors.<name>.gyroScaleFactorErrorPpm", "Gyro Scale Factor Error", "sensors", "ppm",
                  0.0, 0.0, 1000.0, -50000.0, 50000.0, true,
                  "Rate scale error from rotation test.", "Slow full rotations vs known angle." },
                { "sensors.<name>.encoderPositionNoiseStdDevRot", "Encoder Position Noise", "sensors", "rot",
                  0.0, 0.0, 0.001, 0.0, 0.1, true,
                  "Excess position noise above CPR quantization.", "Stationary encoder recording." },
                { "sensors.<name>.encoderVelocityNoiseStdDevRps", "Encoder Velocity Noise", "sensors", "rot/s",
                  0.0, 0.0, 0.01, 0.0, 1.0, true,
                  "Excess velocity noise above windowing.", "Stationary encoder recording." },
                // =============================================================
                // --- Vision Cameras (cameras.<name>.<field>) ---
                // =============================================================
                { "cameras.<name>.pipelineFpsCap", "Measured Pipeline FPS Cap", "cameras", "Hz",
                  30.0, 30.0, 15.0, 4.0, 240.0, false,
                  "Measured hardware vision pipeline throughput cap (Hz). Preset-seeded unless calibrated from real Limelight FPS.",
                  "Read average FPS from the Limelight Web UI or NT while running your target pipeline and enter it here." },
                { "cameras.<name>.intrinsics.widthPx", "Lens Calibration Image Width", "cameras", "px",
                  1280.0, 1280.0, 320.0, 16.0, 8192.0, false,
                  "Image width the lens calibration (fx/fy/cx/cy) was measured at.",
                  "Fetch from Limelight (:5807/cal-file) or import a ChArUco calibration JSON." },
                { "cameras.<name>.intrinsics.heightPx", "Lens Calibration Image Height", "cameras", "px",
                  800.0, 800.0, 200.0, 16.0, 8192.0, false,
                  "Image height the lens calibration (fx/fy/cx/cy) was measured at.",
                  "Fetch from Limelight (:5807/cal-file) or import a ChArUco calibration JSON." },
                { "cameras.<name>.intrinsics.fx", "Lens Focal Length fx", "cameras", "px",
                  800.0, 800.0, 200.0, 10.0, 20000.0, false,
                  "Calibrated horizontal focal length in pixels; overrides the sidecar preset at runtime.",
                  "Fetch from Limelight (:5807/cal-file) or import a ChArUco calibration JSON." },
                { "cameras.<name>.intrinsics.fy", "Lens Focal Length fy", "cameras", "px",
                  800.0, 800.0, 200.0, 10.0, 20000.0, false,
                  "Calibrated vertical focal length in pixels; overrides the sidecar preset at runtime.",
                  "Fetch from Limelight (:5807/cal-file) or import a ChArUco calibration JSON." },
                { "cameras.<name>.intrinsics.cx", "Lens Principal Point cx", "cameras", "px",
                  640.0, 640.0, 160.0, 0.0, 8192.0, false,
                  "Calibrated principal point X in pixels.",
                  "Fetch from Limelight (:5807/cal-file) or import a ChArUco calibration JSON." },
                { "cameras.<name>.intrinsics.cy", "Lens Principal Point cy", "cameras", "px",
                  400.0, 400.0, 100.0, 0.0, 8192.0, false,
                  "Calibrated principal point Y in pixels.",
                  "Fetch from Limelight (:5807/cal-file) or import a ChArUco calibration JSON." },
                { "cameras.<name>.intrinsics.k1", "Lens Distortion k1", "cameras", "dimensionless",
                  -0.11, -0.11, 0.10, -2.0, 2.0, false,
                  "Brown-Conrady radial distortion k1 from lens calibration.",
                  "Fetch from Limelight (:5807/cal-file) or import a ChArUco calibration JSON." },
                { "cameras.<name>.intrinsics.k2", "Lens Distortion k2", "cameras", "dimensionless",
                  0.03, 0.03, 0.10, -2.0, 2.0, false,
                  "Brown-Conrady radial distortion k2 from lens calibration.",
                  "Fetch from Limelight (:5807/cal-file) or import a ChArUco calibration JSON." },
                { "cameras.<name>.intrinsics.k3", "Lens Distortion k3", "cameras", "dimensionless",
                  0.0, 0.0, 0.05, -2.0, 2.0, false,
                  "Brown-Conrady radial distortion k3 from lens calibration.",
                  "Fetch from Limelight (:5807/cal-file) or import a ChArUco calibration JSON." },
                { "cameras.<name>.intrinsics.p1", "Lens Distortion p1", "cameras", "dimensionless",
                  0.0, 0.0, 0.01, -1.0, 1.0, false,
                  "Brown-Conrady tangential distortion p1 from lens calibration.",
                  "Fetch from Limelight (:5807/cal-file) or import a ChArUco calibration JSON." },
                { "cameras.<name>.intrinsics.p2", "Lens Distortion p2", "cameras", "dimensionless",
                  0.0, 0.0, 0.01, -1.0, 1.0, false,
                  "Brown-Conrady tangential distortion p2 from lens calibration.",
                  "Fetch from Limelight (:5807/cal-file) or import a ChArUco calibration JSON." },
                { "cameras.<name>.captureLatencyMs", "Measured Capture Latency (cl)", "cameras", "ms",
                  6.0, 6.0, 3.0, 0.0, 250.0, false,
                  "Measured Limelight capture latency cl (ms); seeds the latency model instead of the preset estimate.",
                  "Fetch from Limelight (samples :5807/results cl) or average cl from NT/JSON results." },
                { "cameras.<name>.pipelineLatencyMs", "Measured Pipeline Latency (tl)", "cameras", "ms",
                  12.0, 12.0, 6.0, 0.0, 250.0, false,
                  "Measured Limelight pipeline latency tl (ms); seeds the latency model instead of the preset estimate.",
                  "Fetch from Limelight (samples :5807/results tl) or average tl from NT/JSON results." },
                { "cameras.<name>.exposureTimeMs", "Measured Exposure Time", "cameras", "ms",
                  4.0, 4.0, 2.0, 0.0, 100.0, false, // min 0: bounds clamp SI seconds too
                  "Active-pipeline exposure time from the real Limelight; overrides sidecar optics default.",
                  "Fetch from Limelight (active pipeline settings) or read the Input tab exposure (ticks x 0.01 ms)." },
                { "cameras.<name>.gain", "Measured Sensor Gain", "cameras", "dimensionless",
                  1.0, 1.0, 0.5, 0.05, 32.0, false,
                  "Active-pipeline sensor gain multiplier from the real Limelight; overrides sidecar optics default.",
                  "Fetch from Limelight (active pipeline settings)." }
            };
            return kSpecs;
        }

        std::string NormalizeMechanismRoleToSubsystem(std::string_view role)
        {
            if (role == "flywheel" || role == "shooter") return "mechanisms.flywheel";
            if (role == "intake") return "mechanisms.intake";
            if (role == "arm" || role == "hood" || role == "wrist" || role == "turret" || role == "four_bar")
                return "mechanisms.arm";
            if (role == "elevator") return "mechanisms.elevator";
            if (role == "differential") return "mechanisms.differential";
            if (role == "coupling" || role == "coaxial" || role == "power_coupling" ||
                role == "elevator_cascade" || role == "four_bar_loop")
                return "couplings";
            if (role == "roller") return "rollers";
            if (role == "material" || role == "materials") return "materials";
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
        std::string instanceName;
        std::string placeholder;
        std::string prefix;

        if (subsystem.rfind("mechanisms.", 0) == 0 && !mechanismRole.empty())
        {
            instanceName = std::string(subsystem.substr(11));
            targetSub = NormalizeMechanismRoleToSubsystem(mechanismRole);
            placeholder = "mechanisms.<name>";
            prefix = "mechanisms.";
        }
        else if (subsystem.rfind("couplings.", 0) == 0)
        {
            instanceName = std::string(subsystem.substr(10));
            targetSub = "couplings";
            placeholder = "couplings.<name>";
            prefix = "couplings.";
        }
        else if (subsystem.rfind("rollers.", 0) == 0)
        {
            instanceName = std::string(subsystem.substr(8));
            targetSub = "rollers";
            placeholder = "rollers.<name>";
            prefix = "rollers.";
        }
        else if (subsystem.rfind("materials.", 0) == 0)
        {
            instanceName = std::string(subsystem.substr(10));
            targetSub = "materials";
            placeholder = "materials.<name>";
            prefix = "materials.";
        }
        else if (subsystem.rfind("cameras.", 0) == 0)
        {
            instanceName = std::string(subsystem.substr(8));
            targetSub = "cameras";
            placeholder = "cameras.<name>";
            prefix = "cameras.";
        }
        else if (subsystem.rfind("sensors.", 0) == 0)
        {
            instanceName = std::string(subsystem.substr(8));
            targetSub = "sensors";
            placeholder = "sensors.<name>";
            prefix = "sensors.";
        }

        for (const auto& spec : BuildCatalog())
        {
            if (spec.subsystem == targetSub)
            {
                CalibratedParamSpec copy = spec;
                if (!instanceName.empty() && !placeholder.empty())
                {
                    copy.canonicalKey = ReplaceInstancePlaceholder(spec.canonicalKey, placeholder, prefix, instanceName);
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

        auto extractNamed = [&](std::string_view pfx) -> std::string {
            if (key.rfind(pfx, 0) == 0)
            {
                const size_t dotAfter = key.find('.', pfx.size());
                if (dotAfter != std::string_view::npos)
                {
                    return std::string(key.substr(0, dotAfter));
                }
                return std::string(key);
            }
            return "";
        };

        if (auto s = extractNamed("mechanisms."); !s.empty()) return s;
        if (auto s = extractNamed("couplings."); !s.empty()) return s;
        if (auto s = extractNamed("rollers."); !s.empty()) return s;
        if (auto s = extractNamed("cameras."); !s.empty()) return s;
        if (auto s = extractNamed("sensors."); !s.empty()) return s;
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
        if (!unit.empty() && unit != "dimensionless" && unit != "none" && unit != "Hz" && unit != "fps")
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
