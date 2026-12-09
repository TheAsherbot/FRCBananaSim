#include "Calibration/RobotCalibrationSupervisor.h"

#include "Calibration/Sha256.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        std::string CurrentUtcTimestampIso8601()
        {
            const std::time_t now = std::time(nullptr);
            std::tm tmUtc{};
#ifdef _WIN32
            gmtime_s(&tmUtc, &now);
#else
            gmtime_r(&now, &tmUtc);
#endif
            char buf[32]{};
            std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ",
                tmUtc.tm_year + 1900, tmUtc.tm_mon + 1, tmUtc.tm_mday,
                tmUtc.tm_hour, tmUtc.tm_min, tmUtc.tm_sec);
            return std::string(buf);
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
        peakCurrent = std::max(peakCurrent, std::abs(hw.sensors.mechCurrentBA));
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
        auto commandedVolts = [&hw](const Control::MotorCommand& cmd) {
            if (cmd.mode == Control::MotorControlMode::Voltage)
            {
                return std::abs(cmd.demand);
            }
            if (cmd.mode == Control::MotorControlMode::DutyCycle)
            {
                return std::abs(cmd.demand) * std::abs(hw.sensors.batteryVoltageV);
            }
            return 0.0;
        };
        for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
        {
            if (commandedVolts(hw.sensors.steerCmds[i]) > spec.defaultLimits.maxAbsSteerVoltageV)
            {
                outViolation = "Steer voltage limit breached";
                return false;
            }
            if (commandedVolts(hw.sensors.driveCmds[i]) > spec.defaultLimits.maxAbsDriveVoltageV)
            {
                outViolation = "Drive voltage limit breached";
                return false;
            }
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
        if (m_state != SupervisorState::Running)
        {
            return;
        }
        for (const auto& a : m_actions)
        {
            if (a.spec.actionId == m_activeActionId && a.onStopFn)
            {
                a.onStopFn();
                break;
            }
        }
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
        m_activeActionId.clear();
        m_activeStage.clear();
    }

    void RobotCalibrationSupervisor::FinalizeRecordedBundle()
    {
        const CalibrationActionSpec* spec = FindActionSpec(m_activeActionId);
        CalibrationLogBundle bundle;
        bundle.schemaVersion = "2.0.0";
        bundle.robotName = m_robotName;
        bundle.subsystem = spec ? spec->subsystem : "unknown";
        bundle.testId = m_activeActionId;
        bundle.recordedAtUtc = CurrentUtcTimestampIso8601();
        bundle.isSimulated = m_isSimulatedHost;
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
        m_bundleMeta.testId = m_lastBundle.testId;
        m_bundleMeta.isSimulated = m_isSimulatedHost;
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

            const RegisteredCalibrationAction* regAction = nullptr;
            for (const auto& a : m_actions)
            {
                if (a.spec.actionId == cmd.actionId)
                {
                    regAction = &a;
                    break;
                }
            }
            const CalibrationActionSpec* spec = regAction ? &regAction->spec : nullptr;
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
            if (regAction && regAction->onStartFn)
            {
                regAction->onStartFn(m_activeArgs, hw);
            }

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
        if (!regAction->isDoneFn && elapsedS >= targetDurationS)
        {
            EngageSafeStop(SupervisorState::Completed, "");
            return m_lastCmd;
        }
        if (elapsedS >= regAction->spec.maxDurationS)
        {
            EngageSafeStop(SupervisorState::Fault, "Calibration action exceeded maxDurationS.");
            return m_lastCmd;
        }

        // 5. Execute season-code callback or command generator & record deterministic sample
        if (regAction->onPeriodicFn)
        {
            regAction->onPeriodicFn(elapsedS, m_activeArgs, hw);
        }

        CalibrationCommandOutput cmd = regAction->commandFn
            ? regAction->commandFn(elapsedS, m_activeArgs, hw)
            : CalibrationCommandOutput{};

        CalibrationLogSample sample = hw.sensors;
        sample.timestampS = elapsedS;
        if (regAction->commandFn)
        {
            sample.steerCmds = cmd.steerCmds;
            sample.driveCmds = cmd.driveCmds;
            sample.mechCmd = cmd.mechCmd;
            sample.mechCmdB = cmd.mechCmdB;
        }

        if (!m_recordedSamples.empty() && sample.timestampS <= m_recordedSamples.back().timestampS)
        {
            sample.timestampS = m_recordedSamples.back().timestampS + 1e-4;
        }
        m_recordedSamples.push_back(sample);

        if (regAction->isDoneFn && regAction->isDoneFn(elapsedS, m_activeArgs, hw))
        {
            EngageSafeStop(SupervisorState::Completed, "");
            return m_lastCmd;
        }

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
