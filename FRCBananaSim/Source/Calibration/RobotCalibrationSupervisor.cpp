#include "Calibration/RobotCalibrationSupervisor.h"

#include "Calibration/Sha256.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        constexpr double PI = 3.14159265358979323846;
        constexpr double TWO_PI = 2.0 * PI;

        CalibrationActionArgSpec MakeDoubleArg(
            std::string name,
            double defVal,
            double minVal,
            double maxVal,
            std::string unit,
            std::string desc)
        {
            CalibrationActionArgSpec a;
            a.name = std::move(name);
            a.type = CalibrationArgType::Double;
            a.required = false;
            a.defaultDouble = defVal;
            a.minValue = minVal;
            a.maxValue = maxVal;
            a.unit = std::move(unit);
            a.description = std::move(desc);
            return a;
        }

        CalibrationActionArgSpec MakeBoolArg(std::string name, bool defVal, std::string desc)
        {
            CalibrationActionArgSpec a;
            a.name = std::move(name);
            a.type = CalibrationArgType::Bool;
            a.required = false;
            a.defaultBool = defVal;
            a.description = std::move(desc);
            return a;
        }

        double ClampVoltage(double v, double maxAbsV)
        {
            return std::clamp(v, -std::abs(maxAbsV), std::abs(maxAbsV));
        }

        Control::MotorCommand MakeVoltageCmd(double v)
        {
            Control::MotorCommand c;
            c.mode = Control::MotorControlMode::Voltage;
            c.demand = v;
            return c;
        }

        void SetSteerAll(CalibrationCommandOutput& cmd, double voltageV)
        {
            for (auto& s : cmd.steerCmds)
            {
                s = MakeVoltageCmd(voltageV);
            }
        }

        void SetDriveAll(CalibrationCommandOutput& cmd, double voltageV)
        {
            for (auto& d : cmd.driveCmds)
            {
                d = MakeVoltageCmd(voltageV);
            }
        }
    } // namespace

    double ParsedActionArgs::GetDouble(const std::string& key, double fallback) const
    {
        auto it = doubles.find(key);
        return (it != doubles.end()) ? it->second : fallback;
    }

    int64_t ParsedActionArgs::GetInt(const std::string& key, int64_t fallback) const
    {
        auto it = ints.find(key);
        return (it != ints.end()) ? it->second : fallback;
    }

    bool ParsedActionArgs::GetBool(const std::string& key, bool fallback) const
    {
        auto it = bools.find(key);
        return (it != bools.end()) ? it->second : fallback;
    }

    std::string ParsedActionArgs::GetString(const std::string& key, const std::string& fallback) const
    {
        auto it = strings.find(key);
        return (it != strings.end()) ? it->second : fallback;
    }

    RobotCalibrationSupervisor::RobotCalibrationSupervisor(std::string robotName)
        : m_robotName(std::move(robotName))
    {
    }

    void RobotCalibrationSupervisor::RegisterAction(RegisteredCalibrationAction action)
    {
        for (auto& existing : m_actions)
        {
            if (existing.spec.actionId == action.spec.actionId)
            {
                existing = std::move(action);
                return;
            }
        }
        m_actions.push_back(std::move(action));
    }

    void RobotCalibrationSupervisor::ClearActions()
    {
        m_actions.clear();
    }

    void RobotCalibrationSupervisor::RegisterStandardActions()
    {
        // 1. Battery load step
        RegisterAction({
            {
                "battery_load",
                "Battery Load Pulse",
                "electrical",
                "Stage 0: Electrical",
                LogTestType::BatteryLoad,
                1.0,
                10.0,
                0.5,
                true,
                "Stepped balanced motor load pulses on lifted drive/mechanism to identify battery internal resistance (Rint).",
                CalibrationSafetyLimits{-1e9, 1e9, 1e9, 160.0, 6.0, 12.0, 12.0},
                {
                    MakeDoubleArg("durationS", 4.0, 1.0, 10.0, "s", "Total test duration"),
                    MakeDoubleArg("voltageV", 6.0, 1.0, 10.0, "V", "Load pulse voltage amplitude"),
                    MakeDoubleArg("heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout")
                }
            },
            [](const ParsedActionArgs& args) {
                ExpectedMotionPreview p;
                p.estimatedDurationS = args.GetDouble("durationS", 4.0);
                p.peakCommandV = args.GetDouble("voltageV", 6.0);
                p.wheelsOffGround = true;
                p.summary = "Alternating drive current pulses on blocks; no net translation.";
                return p;
            },
            [](double t, const ParsedActionArgs& args, const CalibrationHardwareState&) {
                CalibrationCommandOutput out;
                out.outputsActive = true;
                const double v = ClampVoltage(args.GetDouble("voltageV", 6.0), 10.0);
                // Alternating +/- pulses around 1 Hz so wheels cancel displacement
                const double phase = std::fmod(t, 1.0);
                const double cmdV = (phase < 0.35) ? v : ((phase >= 0.5 && phase < 0.85) ? -v : 0.0);
                SetDriveAll(out, cmdV);
                return out;
            }
        });

        // 2. Swerve Stage 1: Off-ground steer open-loop step + chirp
        RegisterAction({
            {
                "steer_air",
                "Swerve Steer (Off-Ground)",
                "swerve",
                "Stage 1: Steer + Scrub",
                LogTestType::SteerScrub,
                1.5,
                12.0,
                0.5,
                true,
                "All 4 swerve azimuth modules spin with wheels off ground: voltage steps + slow sweep.",
                CalibrationSafetyLimits{-1e9, 1e9, 1e9, 80.0, 6.5, 12.0, 12.0},
                {
                    MakeDoubleArg("durationS", 4.5, 1.5, 12.0, "s", "Total steer sweep duration"),
                    MakeDoubleArg("voltageV", 6.5, 1.0, 11.0, "V", "Peak steer motor voltage"),
                    MakeBoolArg("wheelsOffGround", true, "Confirm chassis is supported on blocks"),
                    MakeDoubleArg("heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout")
                }
            },
            [](const ParsedActionArgs& args) {
                ExpectedMotionPreview p;
                p.estimatedDurationS = args.GetDouble("durationS", 4.5);
                p.peakCommandV = args.GetDouble("voltageV", 6.5);
                p.wheelsOffGround = args.GetBool("wheelsOffGround", true);
                p.summary = "Steer azimuth +/- steps & reversing chirp (wheels lifted).";
                return p;
            },
            [](double t, const ParsedActionArgs& args, const CalibrationHardwareState&) {
                CalibrationCommandOutput out;
                out.outputsActive = true;
                const double dur = args.GetDouble("durationS", 4.5);
                const double v = ClampVoltage(args.GetDouble("voltageV", 6.5), 11.0);
                double cmdV = 0.0;
                if (t < 0.35 * dur)
                {
                    cmdV = (std::fmod(t, 1.2) < 0.6) ? v : -v;
                }
                else
                {
                    const double u = (t - 0.35 * dur) / std::max(0.1, 0.65 * dur);
                    cmdV = v * std::sin(TWO_PI * (0.4 + 1.8 * u) * t);
                }
                SetSteerAll(out, cmdV);
                return out;
            }
        });

        // 3. Swerve Stage 2: On-carpet steer scrub sweep
        RegisterAction({
            {
                "steer_carpet",
                "Swerve Steer + Scrub (On-Carpet)",
                "swerve",
                "Stage 1b: Carpet Scrub",
                LogTestType::SteerScrub,
                1.5,
                12.0,
                0.5,
                false,
                "On-carpet slow-to-fast steer sweep with drive held at 0 V to isolate contact scrub torque.",
                CalibrationSafetyLimits{-1e9, 1e9, 1e9, 90.0, 6.5, 12.0, 12.0},
                {
                    MakeDoubleArg("durationS", 5.0, 1.5, 12.0, "s", "Carpet scrub duration"),
                    MakeDoubleArg("voltageV", 7.5, 1.5, 12.0, "V", "Peak steer excitation voltage"),
                    MakeDoubleArg("heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout")
                }
            },
            [](const ParsedActionArgs& args) {
                ExpectedMotionPreview p;
                p.estimatedDurationS = args.GetDouble("durationS", 5.0);
                p.peakCommandV = args.GetDouble("voltageV", 7.5);
                p.wheelsOffGround = false;
                p.summary = "Chassis stationary on carpet; steer pods sweep CW/CCW to excite breakaway + viscous scrub.";
                return p;
            },
            [](double t, const ParsedActionArgs& args, const CalibrationHardwareState&) {
                CalibrationCommandOutput out;
                out.outputsActive = true;
                const double dur = args.GetDouble("durationS", 5.0);
                const double v = ClampVoltage(args.GetDouble("voltageV", 7.5), 12.0);
                const double env = std::min(1.0, t / 0.3) * std::min(1.0, std::max(0.0, (dur - t) / 0.2));
                const double u = t / std::max(0.1, dur);
                const double cmdV = env * v * std::sin(TWO_PI * (0.35 + 1.25 * u) * t);
                SetSteerAll(out, cmdV);
                SetDriveAll(out, 0.0);
                return out;
            }
        });

        // 4. Drive coastdown
        RegisterAction({
            {
                "drive_coast",
                "Drive Acceleration + Coastdown",
                "swerve",
                "Stage 2: Drive & Rolling",
                LogTestType::DriveCoast,
                1.5,
                10.0,
                0.5,
                false,
                "Straight-line drive acceleration followed by 0 V / coastdown to isolate drive inertia and rolling resistance.",
                CalibrationSafetyLimits{-1e9, 1e9, 1e9, 120.0, 6.5, 12.0, 12.0},
                {
                    MakeDoubleArg("durationS", 4.0, 1.5, 10.0, "s", "Total test duration"),
                    MakeDoubleArg("voltageV", 6.0, 1.0, 10.0, "V", "Forward acceleration voltage"),
                    MakeDoubleArg("accelFraction", 0.45, 0.2, 0.7, "ratio", "Fraction of test spent accelerating"),
                    MakeDoubleArg("heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout")
                }
            },
            [](const ParsedActionArgs& args) {
                ExpectedMotionPreview p;
                p.estimatedDurationS = args.GetDouble("durationS", 4.0);
                p.peakCommandV = args.GetDouble("voltageV", 6.0);
                p.maxExcursionSI = 4.5;
                p.summary = "Straight sprint along field length followed by coastdown.";
                return p;
            },
            [](double t, const ParsedActionArgs& args, const CalibrationHardwareState&) {
                CalibrationCommandOutput out;
                out.outputsActive = true;
                const double dur = args.GetDouble("durationS", 4.0);
                const double v = ClampVoltage(args.GetDouble("voltageV", 6.0), 10.0);
                const double accelT = dur * std::clamp(args.GetDouble("accelFraction", 0.45), 0.2, 0.7);
                SetSteerAll(out, 0.0);
                SetDriveAll(out, (t <= accelT) ? v : 0.0);
                return out;
            }
        });

        // 5. Drive traction ramp
        RegisterAction({
            {
                "drive_traction",
                "Drive Traction Ramp",
                "swerve",
                "Stage 2b: Tire Grip",
                LogTestType::DriveTraction,
                1.5,
                10.0,
                0.5,
                false,
                "Forward/reverse high-torque drive ramp to excite tire longitudinal slip and stiffness.",
                CalibrationSafetyLimits{-1e9, 1e9, 1e9, 150.0, 6.0, 12.0, 12.0},
                {
                    MakeDoubleArg("durationS", 4.0, 1.5, 10.0, "s", "Total traction test duration"),
                    MakeDoubleArg("voltageV", 9.0, 2.0, 12.0, "V", "Peak drive ramp voltage"),
                    MakeDoubleArg("heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout")
                }
            },
            [](const ParsedActionArgs& args) {
                ExpectedMotionPreview p;
                p.estimatedDurationS = args.GetDouble("durationS", 4.0);
                p.peakCommandV = args.GetDouble("voltageV", 9.0);
                p.maxExcursionSI = 4.0;
                p.summary = "Symmetric forward then braking/reverse drive ramp (~3-4m runway needed).";
                return p;
            },
            [](double t, const ParsedActionArgs& args, const CalibrationHardwareState&) {
                CalibrationCommandOutput out;
                out.outputsActive = true;
                const double dur = args.GetDouble("durationS", 4.0);
                const double v = ClampVoltage(args.GetDouble("voltageV", 9.0), 12.0);
                const double half = 0.5 * dur;
                double cmdV = 0.0;
                if (t < half)
                {
                    cmdV = v * (t / half);
                }
                else
                {
                    cmdV = -v * ((t - half) / half);
                }
                SetSteerAll(out, 0.0);
                SetDriveAll(out, cmdV);
                return out;
            }
        });

        // 6. Flywheel step & spin-down
        RegisterAction({
            {
                "flywheel_step",
                "Flywheel Step + Coast",
                "mechanisms.shooter",
                "Stage 3: Flywheel",
                LogTestType::Flywheel,
                1.5,
                12.0,
                0.5,
                true,
                "Flywheel voltage steps followed by open-circuit coastdown to separate inertia, kV, kS, and drag.",
                CalibrationSafetyLimits{-1e9, 1e9, 1200.0, 100.0, 6.5, 12.0, 12.0},
                {
                    MakeDoubleArg("durationS", 5.0, 1.5, 12.0, "s", "Total duration"),
                    MakeDoubleArg("voltageV", 8.0, 1.0, 12.0, "V", "Peak flywheel voltage"),
                    MakeDoubleArg("heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout")
                }
            },
            [](const ParsedActionArgs& args) {
                ExpectedMotionPreview p;
                p.estimatedDurationS = args.GetDouble("durationS", 5.0);
                p.peakCommandV = args.GetDouble("voltageV", 8.0);
                p.wheelsOffGround = true;
                p.summary = "Flywheel ramps/steps to speed then coasts down safely.";
                return p;
            },
            [](double t, const ParsedActionArgs& args, const CalibrationHardwareState&) {
                CalibrationCommandOutput out;
                out.outputsActive = true;
                const double dur = args.GetDouble("durationS", 5.0);
                const double v = ClampVoltage(args.GetDouble("voltageV", 8.0), 12.0);
                double cmdV = 0.0;
                if (t < 0.25 * dur) cmdV = 0.5 * v;
                else if (t < 0.60 * dur) cmdV = v;
                else cmdV = 0.0;
                out.mechCmd = MakeVoltageCmd(cmdV);
                return out;
            }
        });

        // 7. Arm soft-limited sine excitation
        RegisterAction({
            {
                "arm_sine",
                "Arm Multi-Amplitude Sweep",
                "mechanisms.arm",
                "Stage 3: Arm",
                LogTestType::Arm,
                1.5,
                12.0,
                0.4,
                true,
                "Slow soft-limited arm oscillation around safe mid-angle to fit m*g*r, inertia, damping, and friction.",
                CalibrationSafetyLimits{-0.2, 2.2, 12.0, 80.0, 6.5, 12.0, 12.0},
                {
                    MakeDoubleArg("durationS", 5.0, 1.5, 12.0, "s", "Total sweep duration"),
                    MakeDoubleArg("voltageV", 3.5, 0.5, 8.0, "V", "Peak arm excitation voltage"),
                    MakeDoubleArg("minAngleRad", -0.1, -0.5, 1.5, "rad", "Lower soft-stop bound"),
                    MakeDoubleArg("maxAngleRad", 2.0, 0.2, 3.0, "rad", "Upper soft-stop bound"),
                    MakeDoubleArg("heartbeatTimeoutS", 0.4, 0.1, 2.0, "s", "Watchdog timeout")
                }
            },
            [](const ParsedActionArgs& args) {
                ExpectedMotionPreview p;
                p.estimatedDurationS = args.GetDouble("durationS", 5.0);
                p.peakCommandV = args.GetDouble("voltageV", 3.5);
                p.maxExcursionSI = args.GetDouble("maxAngleRad", 2.0);
                p.summary = "Smooth reversing voltage waves on arm within configured soft-stop angles.";
                return p;
            },
            [](double t, const ParsedActionArgs& args, const CalibrationHardwareState& hw) {
                CalibrationCommandOutput out;
                out.outputsActive = true;
                const double v = ClampVoltage(args.GetDouble("voltageV", 3.5), 8.0);
                const double minRad = args.GetDouble("minAngleRad", -0.1);
                const double maxRad = args.GetDouble("maxAngleRad", 2.0);
                double cmdV = v * std::sin(TWO_PI * 0.55 * t) + 0.5 * v * std::sin(TWO_PI * 1.15 * t);
                cmdV = ClampVoltage(cmdV, v);
                if (hw.sensors.mechPosSI <= minRad + 0.05 && cmdV < 0.0) cmdV = 0.0;
                if (hw.sensors.mechPosSI >= maxRad - 0.05 && cmdV > 0.0) cmdV = 0.0;
                out.mechCmd = MakeVoltageCmd(cmdV);
                return out;
            }
        });

        // 8. Elevator soft-limited step/sine
        RegisterAction({
            {
                "elevator_step",
                "Elevator Stroke Sweep",
                "mechanisms.elevator",
                "Stage 3: Elevator",
                LogTestType::Elevator,
                1.5,
                12.0,
                0.4,
                true,
                "Bounded vertical elevator pulses within safe min/max height to identify carriage mass, drag, and friction.",
                CalibrationSafetyLimits{-0.02, 1.4, 4.5, 90.0, 6.5, 12.0, 12.0},
                {
                    MakeDoubleArg("durationS", 4.5, 1.5, 12.0, "s", "Total elevator sweep duration"),
                    MakeDoubleArg("voltageV", 4.0, 0.5, 9.0, "V", "Peak elevator drive voltage"),
                    MakeDoubleArg("minHeightM", 0.0, -0.02, 0.5, "m", "Lower soft-stop height"),
                    MakeDoubleArg("maxHeightM", 1.2, 0.2, 2.5, "m", "Upper soft-stop height"),
                    MakeDoubleArg("heartbeatTimeoutS", 0.4, 0.1, 2.0, "s", "Watchdog timeout")
                }
            },
            [](const ParsedActionArgs& args) {
                ExpectedMotionPreview p;
                p.estimatedDurationS = args.GetDouble("durationS", 4.5);
                p.peakCommandV = args.GetDouble("voltageV", 4.0);
                p.maxExcursionSI = args.GetDouble("maxHeightM", 1.2);
                p.summary = "Safe-bounded elevator lift and return sweep.";
                return p;
            },
            [](double t, const ParsedActionArgs& args, const CalibrationHardwareState& hw) {
                CalibrationCommandOutput out;
                out.outputsActive = true;
                const double dur = args.GetDouble("durationS", 4.5);
                const double v = ClampVoltage(args.GetDouble("voltageV", 4.0), 9.0);
                const double minM = args.GetDouble("minHeightM", 0.0);
                const double maxM = args.GetDouble("maxHeightM", 1.2);
                double cmdV = (t < 0.55 * dur) ? v : -0.6 * v;
                if (hw.sensors.mechPosSI >= maxM - 0.03 && cmdV > 0.0) cmdV = 0.0;
                if (hw.sensors.mechPosSI <= minM + 0.02 && cmdV < 0.0) cmdV = 0.0;
                out.mechCmd = MakeVoltageCmd(cmdV);
                return out;
            }
        });
    }

    std::vector<CalibrationActionSpec> RobotCalibrationSupervisor::ListActions() const
    {
        std::vector<CalibrationActionSpec> out;
        out.reserve(m_actions.size());
        for (const auto& a : m_actions)
        {
            out.push_back(a.spec);
        }
        return out;
    }

    const CalibrationActionSpec* RobotCalibrationSupervisor::FindActionSpec(const std::string& actionId) const
    {
        for (const auto& a : m_actions)
        {
            if (a.spec.actionId == actionId)
            {
                return &a.spec;
            }
        }
        return nullptr;
    }

    bool RobotCalibrationSupervisor::ValidateAndParseArgs(
        const std::string& actionId,
        std::string_view argsJson,
        ParsedActionArgs& outArgs,
        std::string* outError) const
    {
        const CalibrationActionSpec* spec = FindActionSpec(actionId);
        if (!spec)
        {
            if (outError) *outError = "Unknown calibration actionId: " + actionId;
            return false;
        }

        nlohmann::json obj = nlohmann::json::object();
        if (!argsJson.empty())
        {
            obj = nlohmann::json::parse(argsJson.begin(), argsJson.end(), nullptr, false);
            if (obj.is_discarded() || !obj.is_object())
            {
                if (outError) *outError = "Action arguments must be a valid JSON object.";
                return false;
            }
        }

        // Reject unknown keys to fail closed on typos
        for (auto it = obj.begin(); it != obj.end(); ++it)
        {
            bool known = false;
            for (const auto& argSpec : spec->args)
            {
                if (argSpec.name == it.key())
                {
                    known = true;
                    break;
                }
            }
            if (!known)
            {
                if (outError) *outError = "Unsupported argument '" + it.key() + "' for action '" + actionId + "'.";
                return false;
            }
        }

        outArgs = ParsedActionArgs{};
        for (const auto& argSpec : spec->args)
        {
            const bool present = obj.contains(argSpec.name);
            if (!present && argSpec.required)
            {
                if (outError) *outError = "Missing required argument '" + argSpec.name + "'.";
                return false;
            }

            switch (argSpec.type)
            {
            case CalibrationArgType::Double:
            {
                double val = argSpec.defaultDouble;
                if (present)
                {
                    if (!obj[argSpec.name].is_number())
                    {
                        if (outError) *outError = "Argument '" + argSpec.name + "' must be numeric.";
                        return false;
                    }
                    val = obj[argSpec.name].get<double>();
                }
                if (!std::isfinite(val) || val < argSpec.minValue || val > argSpec.maxValue)
                {
                    if (outError)
                    {
                        *outError = "Argument '" + argSpec.name + "' out of safe bounds [" +
                                    std::to_string(argSpec.minValue) + ", " +
                                    std::to_string(argSpec.maxValue) + "].";
                    }
                    return false;
                }
                outArgs.doubles[argSpec.name] = val;
                break;
            }
            case CalibrationArgType::Int:
            {
                int64_t val = argSpec.defaultInt;
                if (present)
                {
                    if (!obj[argSpec.name].is_number_integer())
                    {
                        if (outError) *outError = "Argument '" + argSpec.name + "' must be an integer.";
                        return false;
                    }
                    val = obj[argSpec.name].get<int64_t>();
                }
                if (static_cast<double>(val) < argSpec.minValue || static_cast<double>(val) > argSpec.maxValue)
                {
                    if (outError) *outError = "Argument '" + argSpec.name + "' out of integer bounds.";
                    return false;
                }
                outArgs.ints[argSpec.name] = val;
                break;
            }
            case CalibrationArgType::Bool:
            {
                bool val = argSpec.defaultBool;
                if (present)
                {
                    if (!obj[argSpec.name].is_boolean())
                    {
                        if (outError) *outError = "Argument '" + argSpec.name + "' must be boolean.";
                        return false;
                    }
                    val = obj[argSpec.name].get<bool>();
                }
                outArgs.bools[argSpec.name] = val;
                break;
            }
            case CalibrationArgType::Enum:
            {
                std::string val = argSpec.defaultString;
                if (present)
                {
                    if (!obj[argSpec.name].is_string())
                    {
                        if (outError) *outError = "Argument '" + argSpec.name + "' must be an enum string.";
                        return false;
                    }
                    val = obj[argSpec.name].get<std::string>();
                }
                if (!argSpec.allowedEnums.empty() &&
                    std::find(argSpec.allowedEnums.begin(), argSpec.allowedEnums.end(), val) == argSpec.allowedEnums.end())
                {
                    if (outError) *outError = "Argument '" + argSpec.name + "' value '" + val + "' not allowed.";
                    return false;
                }
                outArgs.strings[argSpec.name] = val;
                break;
            }
            case CalibrationArgType::String:
            {
                std::string val = argSpec.defaultString;
                if (present)
                {
                    if (!obj[argSpec.name].is_string())
                    {
                        if (outError) *outError = "Argument '" + argSpec.name + "' must be a string.";
                        return false;
                    }
                    val = obj[argSpec.name].get<std::string>();
                }
                outArgs.strings[argSpec.name] = val;
                break;
            }
            }
        }
        return true;
    }

    bool RobotCalibrationSupervisor::ComputeExpectedMotionPreview(
        const std::string& actionId,
        std::string_view argsJson,
        ExpectedMotionPreview& outPreview,
        std::string* outError) const
    {
        ParsedActionArgs parsed;
        if (!ValidateAndParseArgs(actionId, argsJson, parsed, outError))
        {
            return false;
        }
        for (const auto& a : m_actions)
        {
            if (a.spec.actionId == actionId)
            {
                if (a.previewFn)
                {
                    outPreview = a.previewFn(parsed);
                }
                else
                {
                    outPreview = ExpectedMotionPreview{};
                    outPreview.summary = a.spec.expectedMotionSummary;
                    outPreview.estimatedDurationS = parsed.GetDouble("durationS", a.spec.minDurationS);
                    outPreview.wheelsOffGround = a.spec.requiresWheelsOffGround;
                }
                return true;
            }
        }
        return false;
    }

    PreflightReport RobotCalibrationSupervisor::RunPreflightCheck(
        const std::string& actionId,
        std::string_view argsJson,
        const CalibrationHardwareState& hw,
        const std::string& clientId,
        const std::string& sessionId) const
    {
        PreflightReport report;
        report.actionId = actionId;
        report.passed = true;

        auto addCheck = [&](std::string name, bool ok, std::string detail) {
            report.checks.push_back({std::move(name), ok, std::move(detail)});
            if (!ok) report.passed = false;
        };

        addCheck("robot_enabled", hw.robotEnabled && !hw.emergencyStopPressed,
                 hw.emergencyStopPressed ? "Emergency stop latched" : (hw.robotEnabled ? "Enabled" : "Robot disabled"));
        addCheck("no_fms_conflict", !hw.fmsAttached,
                 hw.fmsAttached ? "Cannot run calibration while attached to FMS" : "Local/test mode OK");

        std::string ownerErr;
        const bool ownerOk = (m_state != SupervisorState::Running) ||
                             CheckOwnershipForMutation(clientId, sessionId, &ownerErr);
        addCheck("ownership_available", ownerOk, ownerOk ? "Session available" : ownerErr);

        ParsedActionArgs parsed;
        std::string argErr;
        const bool argsOk = ValidateAndParseArgs(actionId, argsJson, parsed, &argErr);
        addCheck("action_and_args", argsOk, argsOk ? "Action & bounds validated" : argErr);

        const CalibrationActionSpec* spec = FindActionSpec(actionId);
        if (spec)
        {
            const bool vbatOk = hw.sensors.batteryVoltageV >= spec->defaultLimits.minBatteryVoltageV;
            addCheck("battery_voltage", vbatOk,
                     "Vbat=" + std::to_string(hw.sensors.batteryVoltageV) + "V (min " +
                     std::to_string(spec->defaultLimits.minBatteryVoltageV) + "V)");

            const bool posOk = hw.sensors.mechPosSI >= spec->defaultLimits.minPositionSI &&
                               hw.sensors.mechPosSI <= spec->defaultLimits.maxPositionSI;
            addCheck("initial_position_limits", posOk,
                     posOk ? "Within safe mechanism limits" : "Mechanism outside initial safe bounds");

            if (spec->requiresWheelsOffGround && parsed.bools.count("wheelsOffGround"))
            {
                const bool lifted = parsed.GetBool("wheelsOffGround", false);
                addCheck("wheels_off_ground_confirmed", lifted,
                         lifted ? "Operator confirmed chassis supported on blocks" : "Requires wheelsOffGround=true confirmation");
            }
        }
        return report;
    }

    bool RobotCalibrationSupervisor::CheckOwnershipForMutation(
        const std::string& clientId,
        const std::string& sessionId,
        std::string* outErr) const
    {
        if (m_ownerClientId.empty())
        {
            return true;
        }
        if (clientId != m_ownerClientId || sessionId != m_activeSessionId)
        {
            if (outErr)
            {
                *outErr = "Ownership lock held by client '" + m_ownerClientId + "' session '" + m_activeSessionId + "'.";
            }
            return false;
        }
        return true;
    }

    bool RobotCalibrationSupervisor::CheckSafetyLimits(
        const CalibrationActionSpec& spec,
        const CalibrationHardwareState& hw,
        std::string& outViolation) const
    {
        if (!hw.robotEnabled || hw.emergencyStopPressed)
        {
            outViolation = hw.emergencyStopPressed ? "Emergency stop asserted" : "Robot disabled mid-test";
            return false;
        }
        if (hw.fmsAttached)
        {
            outViolation = "FMS attached mid-test";
            return false;
        }
        if (hw.sensors.batteryVoltageV < spec.defaultLimits.minBatteryVoltageV)
        {
            outViolation = "Battery brownout limit breached (" + std::to_string(hw.sensors.batteryVoltageV) + " V)";
            return false;
        }
        double peakCurrent = std::abs(hw.sensors.totalCurrentA);
        peakCurrent = std::max(peakCurrent, std::abs(hw.sensors.mechCurrentA));
        for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
        {
            peakCurrent = std::max(peakCurrent, std::abs(hw.sensors.steerCurrentA[i]));
            peakCurrent = std::max(peakCurrent, std::abs(hw.sensors.driveCurrentA[i]));
        }
        if (peakCurrent > spec.defaultLimits.maxAbsCurrentA)
        {
            outViolation = "Over-current limit breached (" + std::to_string(peakCurrent) + " A)";
            return false;
        }
        if (hw.sensors.mechPosSI < spec.defaultLimits.minPositionSI ||
            hw.sensors.mechPosSI > spec.defaultLimits.maxPositionSI)
        {
            outViolation = "Mechanism position soft-limit breached (" + std::to_string(hw.sensors.mechPosSI) + ")";
            return false;
        }
        if (std::abs(hw.sensors.mechVelSI) > spec.defaultLimits.maxAbsVelocitySI)
        {
            outViolation = "Mechanism over-speed limit breached (" + std::to_string(hw.sensors.mechVelSI) + ")";
            return false;
        }
        return true;
    }

    void RobotCalibrationSupervisor::EngageSafeStop(SupervisorState newState, const std::string& reason)
    {
        m_lastCmd = CalibrationCommandOutput{};
        m_lastCmd.outputsActive = false;
        m_state = newState;
        if (!reason.empty())
        {
            m_lastError = reason;
        }
        if (m_safeStopCallback)
        {
            m_safeStopCallback();
        }
        if (m_recordedSamples.size() >= 2)
        {
            FinalizeRecordedBundle();
        }
        m_ownerClientId.clear();
        m_activeSessionId.clear();
    }

    void RobotCalibrationSupervisor::FinalizeRecordedBundle()
    {
        const CalibrationActionSpec* spec = FindActionSpec(m_activeActionId);
        CalibrationLogBundle bundle;
        bundle.schemaVersion = "1.0.0";
        bundle.robotName = m_robotName;
        bundle.subsystem = spec ? spec->subsystem : "unknown";
        bundle.testType = spec ? spec->testType : LogTestType::Unknown;
        bundle.holdoutFraction = 0.25;
        bundle.activeModuleMask = 0xFu;
        bundle.samples = m_recordedSamples;

        const std::string jsonText = LogBundleImporter::ToJsonString(bundle);
        const std::string sha = ComputeSha256Hex(jsonText);

        const uint32_t seq = m_nextBundleSeq++;
        const uint32_t chunkSize = m_chunkSize;
        const uint32_t numChunks = static_cast<uint32_t>((jsonText.size() + chunkSize - 1) / chunkSize);

        m_serializedChunks.clear();
        m_serializedChunks.reserve(numChunks);
        for (uint32_t i = 0; i < numChunks; ++i)
        {
            const size_t offset = static_cast<size_t>(i) * chunkSize;
            const size_t len = std::min<size_t>(chunkSize, jsonText.size() - offset);
            m_serializedChunks.push_back(CalibrationProtocolCodec::EncodeChunkFrame(
                seq, i, numChunks, reinterpret_cast<const uint8_t*>(jsonText.data() + offset), len));
        }

        m_lastBundle = std::move(bundle);
        m_bundleMeta.bundleId = m_activeActionId + "_" + std::to_string(seq);
        m_bundleMeta.bundleSeq = seq;
        m_bundleMeta.robotName = m_robotName;
        m_bundleMeta.subsystem = m_lastBundle.subsystem;
        m_bundleMeta.testType = m_lastBundle.testType;
        m_bundleMeta.totalBytes = jsonText.size();
        m_bundleMeta.chunkSize = chunkSize;
        m_bundleMeta.numChunks = numChunks;
        m_bundleMeta.sha256 = sha;
        m_bundleMeta.sampleCount = m_lastBundle.samples.size();
        m_hasBundle = true;
        m_bundleAcked = false;
    }

    ProtocolResponse RobotCalibrationSupervisor::HandleCommand(
        const ProtocolCommand& cmd,
        double nowS,
        const CalibrationHardwareState& hw,
        std::vector<std::vector<uint8_t>>& outChunks)
    {
        outChunks.clear();
        ProtocolResponse resp;
        resp.cmdId = cmd.cmdId;
        resp.type = cmd.type;
        resp.sessionId = cmd.sessionId;

        if (cmd.type == "LIST_ACTIONS")
        {
            resp.ok = true;
            resp.payloadJson = CalibrationProtocolCodec::ActionsToJsonString(ListActions());
            return resp;
        }

        if (cmd.type == "PREFLIGHT_CHECK")
        {
            const PreflightReport report = RunPreflightCheck(cmd.actionId, cmd.argsJson, hw, cmd.clientId, cmd.sessionId);
            resp.ok = report.passed;
            resp.error = report.passed ? "" : "Preflight check failed.";
            resp.payloadJson = CalibrationProtocolCodec::PreflightToJsonString(report);
            if (report.passed && m_state != SupervisorState::Running)
            {
                m_state = SupervisorState::PreflightReady;
            }
            return resp;
        }

        if (cmd.type == "START_ACTION")
        {
            if (cmd.clientId.empty() || cmd.sessionId.empty())
            {
                resp.ok = false;
                resp.error = "START_ACTION requires non-empty clientId and sessionId.";
                return resp;
            }
            if (m_state == SupervisorState::Running)
            {
                resp.ok = false;
                resp.error = "Another calibration action is already running (owned by '" + m_ownerClientId + "').";
                return resp;
            }
            const PreflightReport preflight = RunPreflightCheck(cmd.actionId, cmd.argsJson, hw, cmd.clientId, cmd.sessionId);
            if (!preflight.passed)
            {
                resp.ok = false;
                resp.error = "Preflight failed; refusing to start calibration action.";
                resp.payloadJson = CalibrationProtocolCodec::PreflightToJsonString(preflight);
                return resp;
            }
            ParsedActionArgs parsed;
            std::string argErr;
            if (!ValidateAndParseArgs(cmd.actionId, cmd.argsJson, parsed, &argErr))
            {
                resp.ok = false;
                resp.error = argErr;
                return resp;
            }

            const CalibrationActionSpec* spec = FindActionSpec(cmd.actionId);
            m_ownerClientId = cmd.clientId;
            m_activeSessionId = cmd.sessionId;
            m_activeActionId = cmd.actionId;
            m_activeStage = spec ? spec->stageLabel : "";
            m_activeArgs = std::move(parsed);
            m_actionStartS = nowS;
            m_lastStepS = nowS;
            m_lastHeartbeatS = nowS;
            m_lastLiveTelemetryS = -1e9;
            m_heartbeatTimeoutS = m_activeArgs.GetDouble("heartbeatTimeoutS", spec ? spec->defaultHeartbeatTimeoutS : 0.5);
            m_lastError.clear();
            m_safetyLimitsOk = true;
            m_recordedSamples.clear();
            m_hasBundle = false;
            m_bundleAcked = false;
            m_state = SupervisorState::Running;

            resp.ok = true;
            resp.payloadJson = CalibrationProtocolCodec::StatusToJsonString(GetStatus(nowS));
            return resp;
        }

        if (cmd.type == "HEARTBEAT")
        {
            HeartbeatMessage hb;
            hb.clientId = cmd.clientId;
            hb.sessionId = cmd.sessionId;
            hb.seq = cmd.cmdId;
            resp.ok = HandleHeartbeat(hb, nowS);
            if (!resp.ok)
            {
                resp.error = "Heartbeat rejected (client/session mismatch or not running).";
            }
            return resp;
        }

        if (cmd.type == "ABORT")
        {
            if (m_state == SupervisorState::Running)
            {
                std::string ownerErr;
                if (!CheckOwnershipForMutation(cmd.clientId, cmd.sessionId, &ownerErr))
                {
                    resp.ok = false;
                    resp.error = ownerErr;
                    return resp;
                }
                EngageSafeStop(SupervisorState::Aborted, "Aborted by operator command.");
            }
            resp.ok = true;
            resp.payloadJson = CalibrationProtocolCodec::StatusToJsonString(GetStatus(nowS));
            return resp;
        }

        if (cmd.type == "REQUEST_BUNDLE_INFO")
        {
            if (!m_hasBundle)
            {
                resp.ok = false;
                resp.error = "No recorded calibration bundle is available yet.";
                return resp;
            }
            resp.ok = true;
            resp.payloadJson = CalibrationProtocolCodec::BundleMetaToJsonString(m_bundleMeta);
            return resp;
        }

        if (cmd.type == "REQUEST_CHUNKS")
        {
            if (!m_hasBundle)
            {
                resp.ok = false;
                resp.error = "No recorded calibration bundle available.";
                return resp;
            }
            if (!cmd.bundleId.empty() && cmd.bundleId != m_bundleMeta.bundleId)
            {
                resp.ok = false;
                resp.error = "Requested bundleId does not match latest bundle '" + m_bundleMeta.bundleId + "'.";
                return resp;
            }

            if (cmd.chunkIndices.empty())
            {
                outChunks = m_serializedChunks;
            }
            else
            {
                for (uint32_t idx : cmd.chunkIndices)
                {
                    if (idx >= m_serializedChunks.size())
                    {
                        resp.ok = false;
                        resp.error = "Chunk index out of bounds: " + std::to_string(idx);
                        outChunks.clear();
                        return resp;
                    }
                    outChunks.push_back(m_serializedChunks[idx]);
                }
            }
            resp.ok = true;
            resp.payloadJson = nlohmann::json{
                {"bundleId", m_bundleMeta.bundleId},
                {"sentCount", outChunks.size()},
                {"totalChunks", m_serializedChunks.size()}
            }.dump();
            return resp;
        }

        if (cmd.type == "BUNDLE_ACK")
        {
            if (!m_hasBundle)
            {
                resp.ok = false;
                resp.error = "No bundle waiting for acknowledgment.";
                return resp;
            }
            if (cmd.bundleId != m_bundleMeta.bundleId ||
                cmd.sha256 != m_bundleMeta.sha256 ||
                cmd.sampleCount != m_bundleMeta.sampleCount)
            {
                resp.ok = false;
                resp.error = "BUNDLE_ACK checksum, bundleId, or sampleCount mismatch.";
                return resp;
            }
            m_bundleAcked = true;
            resp.ok = true;
            resp.payloadJson = CalibrationProtocolCodec::StatusToJsonString(GetStatus(nowS));
            return resp;
        }

        resp.ok = false;
        resp.error = "Unknown calibration command type: " + cmd.type;
        return resp;
    }

    bool RobotCalibrationSupervisor::HandleHeartbeat(const HeartbeatMessage& hb, double nowS)
    {
        if (m_state != SupervisorState::Running)
        {
            return false;
        }
        if (hb.clientId != m_ownerClientId || hb.sessionId != m_activeSessionId)
        {
            return false;
        }
        m_lastHeartbeatS = nowS;
        return true;
    }

    void RobotCalibrationSupervisor::HandleClientDisconnect(const std::string& clientId)
    {
        if (m_state == SupervisorState::Running && !clientId.empty() && clientId == m_ownerClientId)
        {
            EngageSafeStop(SupervisorState::Aborted, "Owning calibration client disconnected.");
        }
    }

    void RobotCalibrationSupervisor::TriggerEmergencyStop(const std::string& reason)
    {
        EngageSafeStop(SupervisorState::Fault, reason.empty() ? "Emergency stop engaged." : reason);
    }

    void RobotCalibrationSupervisor::ClearFaults()
    {
        if (m_state != SupervisorState::Running)
        {
            m_state = SupervisorState::Idle;
            m_lastError.clear();
            m_safetyLimitsOk = true;
        }
    }

    CalibrationCommandOutput RobotCalibrationSupervisor::Step(
        double nowS,
        const CalibrationHardwareState& hw,
        bool* outEmitLiveTelemetry,
        CalibrationLogSample* outLiveSample)
    {
        if (outEmitLiveTelemetry) *outEmitLiveTelemetry = false;
        m_lastStepS = nowS;

        if (m_state != SupervisorState::Running)
        {
            m_lastCmd = CalibrationCommandOutput{};
            return m_lastCmd;
        }

        // 1. Watchdog timeout check (fail closed!)
        if ((nowS - m_lastHeartbeatS) > m_heartbeatTimeoutS)
        {
            EngageSafeStop(SupervisorState::Aborted, "Heartbeat watchdog timeout exceeded.");
            return m_lastCmd;
        }

        // 2. Find registered action & spec
        const RegisteredCalibrationAction* regAction = nullptr;
        for (const auto& a : m_actions)
        {
            if (a.spec.actionId == m_activeActionId)
            {
                regAction = &a;
                break;
            }
        }
        if (!regAction)
        {
            EngageSafeStop(SupervisorState::Fault, "Active action missing from registry.");
            return m_lastCmd;
        }

        // 3. Safety limits interlock check
        std::string violation;
        if (!CheckSafetyLimits(regAction->spec, hw, violation))
        {
            m_safetyLimitsOk = false;
            EngageSafeStop(SupervisorState::Fault, violation);
            return m_lastCmd;
        }

        // 4. Completion check
        const double elapsedS = std::max(0.0, nowS - m_actionStartS);
        const double targetDurationS = m_activeArgs.GetDouble("durationS", regAction->spec.minDurationS);
        if (elapsedS >= targetDurationS)
        {
            EngageSafeStop(SupervisorState::Completed, "");
            return m_lastCmd;
        }

        // 5. Generate action command & record deterministic sample
        CalibrationCommandOutput cmd = regAction->commandFn
            ? regAction->commandFn(elapsedS, m_activeArgs, hw)
            : CalibrationCommandOutput{};

        CalibrationLogSample sample = hw.sensors;
        sample.timestampS = elapsedS;
        sample.steerCmds = cmd.steerCmds;
        sample.driveCmds = cmd.driveCmds;
        sample.mechCmd = cmd.mechCmd;

        if (!m_recordedSamples.empty() && sample.timestampS <= m_recordedSamples.back().timestampS)
        {
            sample.timestampS = m_recordedSamples.back().timestampS + 1e-4;
        }
        m_recordedSamples.push_back(sample);

        if ((nowS - m_lastLiveTelemetryS) >= m_liveTelemetryPeriodS)
        {
            m_lastLiveTelemetryS = nowS;
            if (outEmitLiveTelemetry) *outEmitLiveTelemetry = true;
            if (outLiveSample) *outLiveSample = sample;
        }

        m_lastCmd = cmd;
        return cmd;
    }

    SupervisorStatus RobotCalibrationSupervisor::GetStatus(double nowS) const
    {
        SupervisorStatus st;
        st.protocolVersion = CAL_PROTOCOL_VERSION;
        st.robotName = m_robotName;
        st.state = m_state;
        st.activeActionId = m_activeActionId;
        st.activeStage = m_activeStage;
        st.ownerClientId = m_ownerClientId;
        st.activeSessionId = m_activeSessionId;
        st.elapsedS = (m_state == SupervisorState::Running) ? std::max(0.0, nowS - m_actionStartS) : 0.0;
        st.sampleCount = static_cast<uint64_t>(m_recordedSamples.size());
        st.watchdogRemainingS = (m_state == SupervisorState::Running)
            ? std::max(0.0, m_heartbeatTimeoutS - (nowS - m_lastHeartbeatS))
            : 0.0;
        st.safetyLimitsOk = m_safetyLimitsOk;
        st.lastError = m_lastError;
        st.lastBundleId = m_bundleMeta.bundleId;
        st.lastBundleSeq = m_bundleMeta.bundleSeq;
        st.bundleAvailable = m_hasBundle;
        st.bundleAcked = m_bundleAcked;
        return st;
    }
}
