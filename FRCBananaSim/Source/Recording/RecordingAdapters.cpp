/**
 * @file RecordingAdapters.cpp
 * @brief Recording -> CalibrationLogBundle projection (see RecordingAdapters.h).
 */

#include "Recording/RecordingAdapters.h"

#include "Recording/UnitConversion.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace FRCBananaSim::Recording
{
    namespace
    {
        using Calibration::CalibrationLogBundle;
        using Calibration::CalibrationLogSample;
        using Calibration::LogTestType;

        const float kNaN = std::numeric_limits<float>::quiet_NaN();

        float ValueAt(const Frame& frame, int channelIdx)
        {
            if (channelIdx < 0 || static_cast<size_t>(channelIdx) >= frame.values.size()) return kNaN;
            return frame.values[static_cast<size_t>(channelIdx)];
        }

        double FiniteOr(float v, double fallback)
        {
            return std::isfinite(v) ? static_cast<double>(v) : fallback;
        }

        const MechanismChannels* FindSchemaMechanism(const RecordingSchema& schema, const std::string& name)
        {
            for (const auto& m : schema.mechanisms)
            {
                if (m.name == name) return &m;
            }
            return nullptr;
        }

        // First candidate key (in order) that exists on the mechanism.
        int ResolveChannel(const RecordingSchema& schema, const std::string& mech,
                           const std::vector<std::string>& candidateKeys)
        {
            for (const auto& key : candidateKeys)
            {
                const int idx = schema.ChannelIndex(mech, key);
                if (idx >= 0) return idx;
            }
            return -1;
        }

        /// Channel indices for one motor/axis; -1 = channel absent.
        struct AxisChannels
        {
            int appliedV = -1, cmdMode = -1, cmdDemand = -1, pos = -1, vel = -1;
            int statorA = -1, supplyA = -1, brake = -1;
        };

        // Canonical prefixes first, then tolerated spellings, so the adapter
        // keeps working if the recorder's exact prefix choice differs.
        AxisChannels ResolveAxis(const RecordingSchema& schema, const std::string& mech,
                                 const std::vector<std::string>& prefixes)
        {
            AxisChannels axis;
            auto resolve = [&](const char* field) {
                std::vector<std::string> candidates;
                for (const auto& p : prefixes) candidates.push_back(p + field);
                return ResolveChannel(schema, mech, candidates);
            };
            axis.appliedV = resolve("appliedV");
            axis.cmdMode = resolve("cmdMode");
            axis.cmdDemand = resolve("cmdDemand");
            axis.pos = resolve("pos");
            axis.vel = resolve("vel");
            axis.statorA = resolve("statorA");
            axis.supplyA = resolve("supplyA");
            axis.brake = resolve("brake");
            return axis;
        }

        bool IsClosedLoopCode(int code)
        {
            return code == kCmdPositionVoltage || code == kCmdVelocityVoltage || code == kCmdMotionMagic;
        }

        Control::MotorControlMode MapCmdMode(int code)
        {
            switch (code)
            {
            case kCmdDutyCycle: return Control::MotorControlMode::DutyCycle;
            case kCmdVoltage: return Control::MotorControlMode::Voltage;
            case kCmdTorqueCurrent: return Control::MotorControlMode::TorqueCurrent;
            case kCmdPositionVoltage:
            case kCmdMotionMagic: return Control::MotorControlMode::PositionVoltage;
            case kCmdVelocityVoltage: return Control::MotorControlMode::VelocityVoltage;
            default: return Control::MotorControlMode::Disabled;
            }
        }

        int CmdCodeAt(const Frame& frame, const AxisChannels& axis)
        {
            const float v = ValueAt(frame, axis.cmdMode);
            if (!std::isfinite(v)) return kCmdDisabled;
            return static_cast<int>(std::lround(v));
        }

        struct AxisStats
        {
            bool hasAppliedV = false;    ///< Channel exists with >= 1 finite sample.
            bool hasClosedLoop = false;  ///< Any closed-loop cmdMode sample.
            bool hasCommand = false;     ///< Any enabled, non-trivial command/applied sample.
            bool posAllMissing = true;
        };

        AxisStats ComputeStats(const Recording& rec, const AxisChannels& axis)
        {
            AxisStats stats;
            size_t commanded = 0;
            for (const Frame& f : rec.frames)
            {
                const float applied = ValueAt(f, axis.appliedV);
                if (std::isfinite(applied))
                {
                    stats.hasAppliedV = true;
                    if (std::abs(applied) > 0.05f) ++commanded;
                }
                const int code = CmdCodeAt(f, axis);
                if (IsClosedLoopCode(code)) stats.hasClosedLoop = true;
                const float demand = ValueAt(f, axis.cmdDemand);
                if (code != kCmdDisabled && std::isfinite(demand) && std::abs(demand) > 1e-3f)
                {
                    ++commanded;
                }
                if (std::isfinite(ValueAt(f, axis.pos))) stats.posAllMissing = false;
            }
            // Commanded in > 2% of frames (counting applied/command hits).
            stats.hasCommand = !rec.frames.empty() &&
                               static_cast<double>(commanded) > 0.02 * static_cast<double>(rec.frames.size());
            return stats;
        }

        // Returns true when this axis should replay from recorded appliedV.
        bool ResolveUseApplied(ReplayInputPolicy policy, const AxisStats& stats,
                               const std::string& context, std::vector<std::string>& warnings)
        {
            switch (policy)
            {
            case ReplayInputPolicy::AppliedVoltage:
                if (!stats.hasAppliedV)
                {
                    warnings.push_back(context +
                        ": AppliedVoltage replay requested but no appliedV data; falling back to Command");
                    return false;
                }
                return true;
            case ReplayInputPolicy::Command:
                if (stats.hasClosedLoop)
                {
                    warnings.push_back(context +
                        ": Command replay of closed-loop modes (Position/VelocityVoltage/MotionMagic) "
                        "produces 0 V in replay; use AppliedVoltage");
                }
                return false;
            case ReplayInputPolicy::Auto:
            default:
                if (stats.hasAppliedV) return true;
                if (stats.hasClosedLoop)
                {
                    warnings.push_back(context +
                        ": closed-loop command with no appliedV data; Command replay produces 0 V");
                }
                return false;
            }
        }

        Control::MotorCommand BuildCommand(const Frame& frame, const AxisChannels& axis, bool useApplied,
                                           double statorLimitA, double supplyLimitA,
                                           Control::NeutralMode defaultNeutral)
        {
            Control::MotorCommand cmd;
            cmd.statorCurrentLimit = statorLimitA;
            cmd.supplyCurrentLimit = supplyLimitA;
            const float brake = ValueAt(frame, axis.brake);
            cmd.neutralMode = std::isfinite(brake)
                                  ? (brake >= 0.5f ? Control::NeutralMode::Brake : Control::NeutralMode::Coast)
                                  : defaultNeutral;
            if (useApplied)
            {
                // Measured voltage as-is: already includes real battery sag.
                // Replay only clamps it to the modeled bus (sanity bound).
                cmd.mode = Control::MotorControlMode::Voltage;
                cmd.demand = FiniteOr(ValueAt(frame, axis.appliedV), 0.0);
            }
            else
            {
                cmd.mode = MapCmdMode(CmdCodeAt(frame, axis));
                cmd.demand = FiniteOr(ValueAt(frame, axis.cmdDemand), 0.0);
            }
            return cmd;
        }

        std::string JoinWarnings(const std::vector<std::string>& warnings)
        {
            std::string joined;
            for (size_t i = 0; i < warnings.size(); ++i)
            {
                if (i > 0) joined += "; ";
                joined += warnings[i];
            }
            return joined;
        }
    }

    LogTestType TestTypeForRole(const std::string& role)
    {
        if (role == "elevator") return LogTestType::Elevator;
        if (role == "arm" || role == "hood" || role == "wrist" || role == "turret" || role == "four_bar")
            return LogTestType::Arm;
        if (role == "flywheel" || role == "shooter") return LogTestType::Flywheel;
        if (role == "intake" || role == "roller") return LogTestType::Intake;
        if (role == "differential") return LogTestType::Differential;
        if (role == "coupling" || role == "coaxial" || role == "power_coupling" ||
            role == "elevator_cascade" || role == "four_bar_loop")
            return LogTestType::Coupled;
        if (role == "swerve") return LogTestType::FullSwerve;
        if (role == "battery" || role == "electrical") return LogTestType::BatteryLoad;
        return LogTestType::Unknown;
    }

    CalibrationLogBundle ToFitBundle(
        const Recording& recordingIn,
        const std::string& mechanismName,
        const Robot::Schema::RobotSidecar& sidecar,
        ReplayInputPolicy policy,
        std::string* outWarning)
    {
        std::vector<std::string> warnings;
        // Motor rotations -> mechanism SI from the sidecar, before any
        // fitting math sees the values.
        UnitConversionResult converted = ConvertMotorUnitsToSI(recordingIn, sidecar, mechanismName);
        for (const auto& note : converted.notes) warnings.push_back("converted: " + note);
        const Recording& recording = converted.recording;
        CalibrationLogBundle bundle;
        bundle.schemaVersion = "3.0.0"; // derived from a v3 recording
        bundle.robotName = recording.schema.robotName;
        bundle.testId = recording.label;
        bundle.recordedAtUtc = recording.recordedAtUtc;

        const MechanismChannels* schemaMech = FindSchemaMechanism(recording.schema, mechanismName);
        if (schemaMech == nullptr)
        {
            warnings.push_back("mechanism '" + mechanismName + "' is not in the recording schema");
            bundle.testType = LogTestType::Unknown;
            bundle.subsystem = "mechanisms." + mechanismName;
            if (outWarning) *outWarning = JoinWarnings(warnings);
            return bundle;
        }

        // Sidecar role is authoritative for fitting; schema kind is fallback.
        const Robot::Schema::MechanismConfig* sidecarMech = nullptr;
        for (const auto& m : sidecar.mechanisms)
        {
            if (m.name == mechanismName) { sidecarMech = &m; break; }
        }
        bool isCoupling = false;
        for (const auto& c : sidecar.couplings)
        {
            if (c.name == mechanismName) { isCoupling = true; break; }
        }

        std::string role = sidecarMech ? sidecarMech->role : "";
        if (role.empty() && isCoupling) role = "coupling";
        if (role.empty()) role = schemaMech->kind;
        LogTestType testType = TestTypeForRole(role);
        if (testType == LogTestType::Unknown)
        {
            // Last resort: the schema kind may still name a known family.
            testType = TestTypeForRole(schemaMech->kind);
        }
        if (testType == LogTestType::Unknown)
        {
            warnings.push_back("no fitter for mechanism '" + mechanismName + "' (role '" + role +
                               "', kind '" + schemaMech->kind + "')");
        }
        bundle.testType = testType;
        if (testType == LogTestType::BatteryLoad)
        {
            bundle.subsystem = "electrical";
        }
        else if (schemaMech->kind == "swerve" || role == "swerve")
        {
            bundle.subsystem = "swerve";
        }
        else if (isCoupling || testType == LogTestType::Coupled)
        {
            bundle.subsystem = "couplings." + mechanismName;
        }
        else
        {
            bundle.subsystem = "mechanisms." + mechanismName;
        }

        if (!converted.Ok())
        {
            for (const auto& err : converted.errors) warnings.push_back(err);
            if (outWarning) *outWarning = JoinWarnings(warnings);
            return bundle; // no samples: unconverted motor units must not fit
        }

        const RecordingSchema& schema = recording.schema;
        const int vbatIdx = schema.ChannelIndex("Battery", "vbat");
        int totalAIdx = schema.ChannelIndex("Battery", "totalCurrent");
        if (totalAIdx < 0) totalAIdx = schema.ChannelIndex("Battery", "totalA");
        const int poseX = schema.ChannelIndex("Pose", "x");
        const int poseY = schema.ChannelIndex("Pose", "y");
        const int poseYaw = schema.ChannelIndex("Pose", "yaw");
        // Chassis speeds live on the swerve mechanism when present.
        int vxIdx = -1, vyIdx = -1, omegaIdx = -1;
        for (const auto& m : schema.mechanisms)
        {
            if (m.kind != "swerve") continue;
            vxIdx = schema.ChannelIndex(m.name, "chassis.vx");
            if (vxIdx < 0) vxIdx = schema.ChannelIndex(m.name, "vx");
            vyIdx = schema.ChannelIndex(m.name, "chassis.vy");
            if (vyIdx < 0) vyIdx = schema.ChannelIndex(m.name, "vy");
            omegaIdx = schema.ChannelIndex(m.name, "chassis.omega");
            if (omegaIdx < 0) omegaIdx = schema.ChannelIndex(m.name, "omega");
            break;
        }
        // Fallback total current: sum of every mechanism's supplyA channels.
        std::vector<int> supplyIdx;
        if (totalAIdx < 0)
        {
            const auto keys = schema.QualifiedChannelKeys();
            for (size_t i = 0; i < keys.size(); ++i)
            {
                const std::string& k = keys[i];
                if (k.size() > 8 && k.compare(k.size() - 8, 8, ".supplyA") == 0)
                {
                    supplyIdx.push_back(static_cast<int>(i));
                }
            }
        }

        const double t0 = recording.frames.empty() ? 0.0 : recording.frames.front().fpgaTimeS;
        bundle.samples.resize(recording.frames.size());
        for (size_t i = 0; i < recording.frames.size(); ++i)
        {
            const Frame& f = recording.frames[i];
            CalibrationLogSample& s = bundle.samples[i];
            s.timestampS = f.fpgaTimeS - t0;
            s.batteryVoltageV = FiniteOr(ValueAt(f, vbatIdx), 12.6);
            if (totalAIdx >= 0)
            {
                s.totalCurrentA = FiniteOr(ValueAt(f, totalAIdx), 0.0);
            }
            else
            {
                double sum = 0.0;
                for (int idx : supplyIdx) sum += FiniteOr(ValueAt(f, idx), 0.0);
                s.totalCurrentA = sum;
            }
            s.chassisX_m = FiniteOr(ValueAt(f, poseX), 0.0);
            s.chassisY_m = FiniteOr(ValueAt(f, poseY), 0.0);
            s.chassisYawRad = FiniteOr(ValueAt(f, poseYaw), 0.0);
            s.chassisVxMps = FiniteOr(ValueAt(f, vxIdx), 0.0);
            s.chassisVyMps = FiniteOr(ValueAt(f, vyIdx), 0.0);
            s.chassisOmegaRadps = FiniteOr(ValueAt(f, omegaIdx), 0.0);
        }

        const bool isSwerve = (schemaMech->kind == "swerve" || role == "swerve");
        const bool isTwoAxis = (testType == LogTestType::Differential || testType == LogTestType::Coupled);

        if (testType == LogTestType::BatteryLoad)
        {
            // Samples already carry batteryVoltageV/totalCurrentA.
        }
        else if (isSwerve)
        {
            static const std::array<const char*, 4> kModuleNames = { "FL", "FR", "BL", "BR" };
            std::array<AxisChannels, 4> steer, drive;
            std::array<bool, 4> steerApplied{}, driveApplied{};
            bool anySteerCommand = false, anyDriveCommand = false;
            uint32_t activeMask = 0;
            for (size_t m = 0; m < 4; ++m)
            {
                const std::string mod = kModuleNames[m];
                const std::string num = std::to_string(m);
                std::string lower = mod;
                for (char& c : lower) c = static_cast<char>(c - 'A' + 'a');
                steer[m] = ResolveAxis(schema, mechanismName,
                    { mod + ".steer.", lower + ".steer.", mod + "Steer.", "module" + num + ".steer.",
                      "m" + num + ".steer.", num + ".steer." });
                drive[m] = ResolveAxis(schema, mechanismName,
                    { mod + ".drive.", lower + ".drive.", mod + "Drive.", "module" + num + ".drive.",
                      "m" + num + ".drive.", num + ".drive." });
                const AxisStats steerStats = ComputeStats(recording, steer[m]);
                const AxisStats driveStats = ComputeStats(recording, drive[m]);
                anySteerCommand = anySteerCommand || steerStats.hasCommand;
                anyDriveCommand = anyDriveCommand || driveStats.hasCommand;
                if (!steerStats.posAllMissing || !driveStats.posAllMissing) activeMask |= (1u << m);
                steerApplied[m] = ResolveUseApplied(policy, steerStats,
                    mechanismName + "." + mod + ".steer", warnings);
                driveApplied[m] = ResolveUseApplied(policy, driveStats,
                    mechanismName + "." + mod + ".drive", warnings);
            }
            bundle.activeModuleMask = activeMask != 0 ? activeMask : 0xFu;

            // Sub-type inference from which motors carry commands.
            if (anySteerCommand && anyDriveCommand)
            {
                bundle.testType = LogTestType::FullSwerve;
            }
            else if (anySteerCommand)
            {
                bundle.testType = LogTestType::SteerScrub;
            }
            else if (anyDriveCommand)
            {
                bundle.testType = LogTestType::DriveCoast;
            }
            else
            {
                bundle.testType = LogTestType::FullSwerve;
                warnings.push_back(mechanismName +
                    ": no steer or drive commands found; assuming FullSwerve");
            }

            const Control::NeutralMode driveNeutral =
                (bundle.testType == LogTestType::DriveCoast) ? Control::NeutralMode::Coast
                                                             : Control::NeutralMode::Brake;
            for (size_t i = 0; i < recording.frames.size(); ++i)
            {
                const Frame& f = recording.frames[i];
                CalibrationLogSample& s = bundle.samples[i];
                for (size_t m = 0; m < 4; ++m)
                {
                    s.steerCmds[m] = BuildCommand(f, steer[m], steerApplied[m],
                        sidecar.swerve.steerStatorLimitA, sidecar.swerve.steerSupplyLimitA,
                        Control::NeutralMode::Brake);
                    s.driveCmds[m] = BuildCommand(f, drive[m], driveApplied[m],
                        sidecar.swerve.driveStatorLimitA, sidecar.swerve.driveSupplyLimitA,
                        driveNeutral);
                    s.steerPosRad[m] = FiniteOr(ValueAt(f, steer[m].pos), 0.0);
                    s.steerVelRadps[m] = FiniteOr(ValueAt(f, steer[m].vel), 0.0);
                    s.steerCurrentA[m] = FiniteOr(ValueAt(f, steer[m].statorA), 0.0);
                    s.drivePosRad[m] = FiniteOr(ValueAt(f, drive[m].pos), 0.0);
                    s.driveVelRadps[m] = FiniteOr(ValueAt(f, drive[m].vel), 0.0);
                    s.driveCurrentA[m] = FiniteOr(ValueAt(f, drive[m].statorA), 0.0);
                }
            }
        }
        else if (isTwoAxis)
        {
            const AxisChannels axisA = ResolveAxis(schema, mechanismName,
                { "A.", "a.", "axisA.", "mechA." });
            const AxisChannels axisB = ResolveAxis(schema, mechanismName,
                { "B.", "b.", "axisB.", "mechB." });
            const AxisStats statsA = ComputeStats(recording, axisA);
            const AxisStats statsB = ComputeStats(recording, axisB);
            if (statsA.posAllMissing && statsB.posAllMissing)
            {
                warnings.push_back(mechanismName + ": no position data on either axis");
            }
            const bool appliedA = ResolveUseApplied(policy, statsA, mechanismName + ".A", warnings);
            const bool appliedB = ResolveUseApplied(policy, statsB, mechanismName + ".B", warnings);
            auto limitAt = [&](const std::vector<double>& limits, size_t idx, double fallback) {
                return idx < limits.size() ? limits[idx] : fallback;
            };
            const double statorA = sidecarMech ? limitAt(sidecarMech->statorCurrentLimits, 0,
                                                         sidecarMech->statorCurrentLimitA) : 60.0;
            const double statorB = sidecarMech ? limitAt(sidecarMech->statorCurrentLimits, 1,
                                                         sidecarMech->statorCurrentLimitA) : 60.0;
            const double supplyA = sidecarMech ? limitAt(sidecarMech->supplyCurrentLimits, 0,
                                                         sidecarMech->supplyCurrentLimitA) : 40.0;
            const double supplyB = sidecarMech ? limitAt(sidecarMech->supplyCurrentLimits, 1,
                                                         sidecarMech->supplyCurrentLimitA) : 40.0;
            for (size_t i = 0; i < recording.frames.size(); ++i)
            {
                const Frame& f = recording.frames[i];
                CalibrationLogSample& s = bundle.samples[i];
                s.mechCmd = BuildCommand(f, axisA, appliedA, statorA, supplyA, Control::NeutralMode::Brake);
                s.mechPosSI = FiniteOr(ValueAt(f, axisA.pos), 0.0);
                s.mechVelSI = FiniteOr(ValueAt(f, axisA.vel), 0.0);
                s.mechCurrentA = FiniteOr(ValueAt(f, axisA.statorA), 0.0);
                s.mechCmdB = BuildCommand(f, axisB, appliedB, statorB, supplyB, Control::NeutralMode::Brake);
                s.mechPosBSI = FiniteOr(ValueAt(f, axisB.pos), 0.0);
                s.mechVelBSI = FiniteOr(ValueAt(f, axisB.vel), 0.0);
                s.mechCurrentBA = FiniteOr(ValueAt(f, axisB.statorA), 0.0);
            }
        }
        else
        {
            const AxisChannels axis = ResolveAxis(schema, mechanismName, { "" });
            const AxisStats stats = ComputeStats(recording, axis);
            if (stats.posAllMissing)
            {
                warnings.push_back(mechanismName + ": no position data in recording");
            }
            const bool useApplied = ResolveUseApplied(policy, stats, mechanismName, warnings);
            // Multi-motor mechanism: statorA/supplyA stream as the SUM over
            // leader + followers (see recorder FollowerMotor), and the
            // sidecar lists every controller, so per-motor current limits
            // scale to mechanism totals for replay -- otherwise the plant
            // (scaled by motorCount) would clamp at one motor's limit.
            const size_t motorCount = sidecarMech
                ? std::max<size_t>(1, sidecarMech->controllers.size()) : 1;
            if (motorCount > 1)
            {
                warnings.push_back(mechanismName + ": " + std::to_string(motorCount) +
                    " sidecar controllers; statorA/supplyA treated as summed "
                    "leader+follower totals, replay current limits scaled x" +
                    std::to_string(motorCount));
            }
            const double statorLimit = (sidecarMech ? sidecarMech->statorCurrentLimitA : 60.0) *
                                       static_cast<double>(motorCount);
            const double supplyLimit = (sidecarMech ? sidecarMech->supplyCurrentLimitA : 40.0) *
                                       static_cast<double>(motorCount);
            for (size_t i = 0; i < recording.frames.size(); ++i)
            {
                const Frame& f = recording.frames[i];
                CalibrationLogSample& s = bundle.samples[i];
                s.mechCmd = BuildCommand(f, axis, useApplied, statorLimit, supplyLimit,
                                         Control::NeutralMode::Brake);
                s.mechPosSI = FiniteOr(ValueAt(f, axis.pos), 0.0);
                s.mechVelSI = FiniteOr(ValueAt(f, axis.vel), 0.0);
                s.mechCurrentA = FiniteOr(ValueAt(f, axis.statorA), 0.0);
            }
        }

        if (outWarning) *outWarning = JoinWarnings(warnings);
        return bundle;
    }
}
