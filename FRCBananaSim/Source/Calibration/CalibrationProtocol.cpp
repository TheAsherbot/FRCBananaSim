#include "Calibration/CalibrationProtocol.h"

#include "Calibration/Sha256.h"

#include <nlohmann/json.hpp>

#include <cmath>
#include <cstring>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        nlohmann::json FiniteOrNull(double value)
        {
            return std::isfinite(value) ? nlohmann::json(value) : nlohmann::json(nullptr);
        }

        double NumberOrDefault(const nlohmann::json& obj, const char* key, double fallback)
        {
            if (!obj.is_object() || !obj.contains(key))
            {
                return fallback;
            }
            const auto& v = obj.at(key);
            if (v.is_null())
            {
                return fallback;
            }
            if (v.is_number())
            {
                return v.get<double>();
            }
            return fallback;
        }

        void WriteU32LE(std::vector<uint8_t>& out, uint32_t value)
        {
            out.push_back(static_cast<uint8_t>(value & 0xFFu));
            out.push_back(static_cast<uint8_t>((value >> 8) & 0xFFu));
            out.push_back(static_cast<uint8_t>((value >> 16) & 0xFFu));
            out.push_back(static_cast<uint8_t>((value >> 24) & 0xFFu));
        }

        uint32_t ReadU32LE(const uint8_t* ptr)
        {
            return static_cast<uint32_t>(ptr[0]) |
                   (static_cast<uint32_t>(ptr[1]) << 8) |
                   (static_cast<uint32_t>(ptr[2]) << 16) |
                   (static_cast<uint32_t>(ptr[3]) << 24);
        }

        nlohmann::json MotorCommandToJson(const Control::MotorCommand& cmd)
        {
            return {
                {"mode", static_cast<int>(cmd.mode)},
                {"demand", cmd.demand}
            };
        }

        void MotorCommandFromJson(const nlohmann::json& j, Control::MotorCommand& out)
        {
            if (!j.is_object())
            {
                return;
            }
            out.mode = static_cast<Control::MotorControlMode>(j.value("mode", 0));
            out.demand = j.value("demand", 0.0);
        }

        void SetError(std::string* outError, const std::string& msg)
        {
            if (outError)
            {
                *outError = msg;
            }
        }
    } // namespace

    std::string CalibrationProtocolCodec::SupervisorStateToString(SupervisorState state)
    {
        switch (state)
        {
        case SupervisorState::Idle: return "IDLE";
        case SupervisorState::PreflightReady: return "PREFLIGHT_OK";
        case SupervisorState::Running: return "RUNNING";
        case SupervisorState::Completed: return "COMPLETE";
        case SupervisorState::Aborted: return "ABORTED";
        case SupervisorState::Fault: return "FAULT";
        }
        return "IDLE";
    }

    SupervisorState CalibrationProtocolCodec::ParseSupervisorState(std::string_view text)
    {
        if (text == "PREFLIGHT_OK") return SupervisorState::PreflightReady;
        if (text == "RUNNING") return SupervisorState::Running;
        if (text == "COMPLETE") return SupervisorState::Completed;
        if (text == "ABORTED") return SupervisorState::Aborted;
        if (text == "FAULT") return SupervisorState::Fault;
        return SupervisorState::Idle;
    }

    std::string CalibrationProtocolCodec::ArgTypeToString(CalibrationArgType type)
    {
        switch (type)
        {
        case CalibrationArgType::Double: return "double";
        case CalibrationArgType::Int: return "int";
        case CalibrationArgType::Bool: return "bool";
        case CalibrationArgType::Enum: return "enum";
        case CalibrationArgType::String: return "string";
        }
        return "double";
    }

    CalibrationArgType CalibrationProtocolCodec::ParseArgType(std::string_view text)
    {
        if (text == "int") return CalibrationArgType::Int;
        if (text == "bool") return CalibrationArgType::Bool;
        if (text == "enum") return CalibrationArgType::Enum;
        if (text == "string") return CalibrationArgType::String;
        return CalibrationArgType::Double;
    }

    std::string CalibrationProtocolCodec::CommandToJsonString(const ProtocolCommand& cmd)
    {
        nlohmann::json argsObj = nlohmann::json::object();
        if (!cmd.argsJson.empty())
        {
            auto parsed = nlohmann::json::parse(cmd.argsJson, nullptr, false);
            if (!parsed.is_discarded() && parsed.is_object())
            {
                argsObj = std::move(parsed);
            }
        }

        nlohmann::json j = {
            {"cmdId", cmd.cmdId},
            {"type", cmd.type},
            {"clientId", cmd.clientId},
            {"sessionId", cmd.sessionId},
            {"actionId", cmd.actionId},
            {"args", argsObj},
            {"bundleId", cmd.bundleId},
            {"chunkIndices", cmd.chunkIndices},
            {"sha256", cmd.sha256},
            {"sampleCount", cmd.sampleCount}
        };
        return j.dump();
    }

    bool CalibrationProtocolCodec::CommandFromJsonString(std::string_view text, ProtocolCommand& outCmd, std::string* outError)
    {
        auto j = nlohmann::json::parse(text.begin(), text.end(), nullptr, false);
        if (j.is_discarded() || !j.is_object())
        {
            SetError(outError, "Invalid JSON command payload.");
            return false;
        }
        outCmd = ProtocolCommand{};
        outCmd.cmdId = j.value("cmdId", uint64_t{0});
        outCmd.type = j.value("type", std::string{});
        outCmd.clientId = j.value("clientId", std::string{});
        outCmd.sessionId = j.value("sessionId", std::string{});
        outCmd.actionId = j.value("actionId", std::string{});
        if (j.contains("args") && j["args"].is_object())
        {
            outCmd.argsJson = j["args"].dump();
        }
        outCmd.bundleId = j.value("bundleId", std::string{});
        if (j.contains("chunkIndices") && j["chunkIndices"].is_array())
        {
            for (const auto& item : j["chunkIndices"])
            {
                if (item.is_number_unsigned() || item.is_number_integer())
                {
                    outCmd.chunkIndices.push_back(item.get<uint32_t>());
                }
            }
        }
        outCmd.sha256 = j.value("sha256", std::string{});
        outCmd.sampleCount = j.value("sampleCount", uint64_t{0});
        return !outCmd.type.empty();
    }

    std::string CalibrationProtocolCodec::ResponseToJsonString(const ProtocolResponse& resp)
    {
        nlohmann::json payloadObj = nlohmann::json::object();
        if (!resp.payloadJson.empty())
        {
            auto parsed = nlohmann::json::parse(resp.payloadJson, nullptr, false);
            if (!parsed.is_discarded())
            {
                payloadObj = std::move(parsed);
            }
        }
        nlohmann::json j = {
            {"cmdId", resp.cmdId},
            {"ok", resp.ok},
            {"error", resp.error},
            {"type", resp.type},
            {"sessionId", resp.sessionId},
            {"payload", payloadObj}
        };
        return j.dump();
    }

    bool CalibrationProtocolCodec::ResponseFromJsonString(std::string_view text, ProtocolResponse& outResp, std::string* outError)
    {
        auto j = nlohmann::json::parse(text.begin(), text.end(), nullptr, false);
        if (j.is_discarded() || !j.is_object())
        {
            SetError(outError, "Invalid JSON response payload.");
            return false;
        }
        outResp = ProtocolResponse{};
        outResp.cmdId = j.value("cmdId", uint64_t{0});
        outResp.ok = j.value("ok", false);
        outResp.error = j.value("error", std::string{});
        outResp.type = j.value("type", std::string{});
        outResp.sessionId = j.value("sessionId", std::string{});
        if (j.contains("payload"))
        {
            outResp.payloadJson = j["payload"].dump();
        }
        return true;
    }

    std::string CalibrationProtocolCodec::HeartbeatToJsonString(const HeartbeatMessage& hb)
    {
        return nlohmann::json{
            {"clientId", hb.clientId},
            {"sessionId", hb.sessionId},
            {"seq", hb.seq}
        }.dump();
    }

    bool CalibrationProtocolCodec::HeartbeatFromJsonString(std::string_view text, HeartbeatMessage& outHb, std::string* outError)
    {
        auto j = nlohmann::json::parse(text.begin(), text.end(), nullptr, false);
        if (j.is_discarded() || !j.is_object())
        {
            SetError(outError, "Invalid JSON heartbeat payload.");
            return false;
        }
        outHb.clientId = j.value("clientId", std::string{});
        outHb.sessionId = j.value("sessionId", std::string{});
        outHb.seq = j.value("seq", uint64_t{0});
        return true;
    }

    std::string CalibrationProtocolCodec::StatusToJsonString(const SupervisorStatus& status)
    {
        return nlohmann::json{
            {"protocolVersion", status.protocolVersion},
            {"robotName", status.robotName},
            {"state", SupervisorStateToString(status.state)},
            {"activeActionId", status.activeActionId},
            {"activeStage", status.activeStage},
            {"ownerClientId", status.ownerClientId},
            {"activeSessionId", status.activeSessionId},
            {"elapsedS", status.elapsedS},
            {"sampleCount", status.sampleCount},
            {"watchdogRemainingS", status.watchdogRemainingS},
            {"safetyLimitsOk", status.safetyLimitsOk},
            {"lastError", status.lastError},
            {"lastBundleId", status.lastBundleId},
            {"lastBundleSeq", status.lastBundleSeq},
            {"bundleAvailable", status.bundleAvailable},
            {"bundleAcked", status.bundleAcked}
        }.dump();
    }

    bool CalibrationProtocolCodec::StatusFromJsonString(std::string_view text, SupervisorStatus& outStatus, std::string* outError)
    {
        auto j = nlohmann::json::parse(text.begin(), text.end(), nullptr, false);
        if (j.is_discarded() || !j.is_object())
        {
            SetError(outError, "Invalid JSON status payload.");
            return false;
        }
        outStatus = SupervisorStatus{};
        outStatus.protocolVersion = j.value("protocolVersion", std::string{CAL_PROTOCOL_VERSION});
        outStatus.robotName = j.value("robotName", std::string{});
        outStatus.state = ParseSupervisorState(j.value("state", std::string{"IDLE"}));
        outStatus.activeActionId = j.value("activeActionId", std::string{});
        outStatus.activeStage = j.value("activeStage", std::string{});
        outStatus.ownerClientId = j.value("ownerClientId", std::string{});
        outStatus.activeSessionId = j.value("activeSessionId", std::string{});
        outStatus.elapsedS = j.value("elapsedS", 0.0);
        outStatus.sampleCount = j.value("sampleCount", uint64_t{0});
        outStatus.watchdogRemainingS = j.value("watchdogRemainingS", 0.0);
        outStatus.safetyLimitsOk = j.value("safetyLimitsOk", true);
        outStatus.lastError = j.value("lastError", std::string{});
        outStatus.lastBundleId = j.value("lastBundleId", std::string{});
        outStatus.lastBundleSeq = j.value("lastBundleSeq", uint32_t{0});
        outStatus.bundleAvailable = j.value("bundleAvailable", false);
        outStatus.bundleAcked = j.value("bundleAcked", false);
        return true;
    }

    std::string CalibrationProtocolCodec::ActionsToJsonString(const std::vector<CalibrationActionSpec>& specs)
    {
        nlohmann::json arr = nlohmann::json::array();
        for (const auto& s : specs)
        {
            nlohmann::json argsArr = nlohmann::json::array();
            for (const auto& a : s.args)
            {
                argsArr.push_back({
                    {"name", a.name},
                    {"type", ArgTypeToString(a.type)},
                    {"required", a.required},
                    {"minValue", a.minValue},
                    {"maxValue", a.maxValue},
                    {"defaultDouble", a.defaultDouble},
                    {"defaultInt", a.defaultInt},
                    {"defaultBool", a.defaultBool},
                    {"defaultString", a.defaultString},
                    {"allowedEnums", a.allowedEnums},
                    {"unit", a.unit},
                    {"description", a.description}
                });
            }

            arr.push_back({
                {"actionId", s.actionId},
                {"displayName", s.displayName},
                {"subsystem", s.subsystem},
                {"targetCategory", s.targetCategory},
                {"targetMechanism", s.targetMechanism},
                {"stageLabel", s.stageLabel},
                {"testType", LogBundleImporter::TestTypeToString(s.testType)},
                {"minDurationS", s.minDurationS},
                {"maxDurationS", s.maxDurationS},
                {"defaultHeartbeatTimeoutS", s.defaultHeartbeatTimeoutS},
                {"requiresWheelsOffGround", s.requiresWheelsOffGround},
                {"description", s.description},
                {"purpose", s.purpose},
                {"requiredSetup", s.requiredSetup},
                {"hazards", s.hazards},
                {"expectedMotionSummary", s.expectedMotionSummary},
                {"measuredData", s.measuredData},
                {"defaultLimits", {
                    {"minPositionSI", FiniteOrNull(s.defaultLimits.minPositionSI)},
                    {"maxPositionSI", FiniteOrNull(s.defaultLimits.maxPositionSI)},
                    {"maxAbsVelocitySI", FiniteOrNull(s.defaultLimits.maxAbsVelocitySI)},
                    {"maxAbsCurrentA", s.defaultLimits.maxAbsCurrentA},
                    {"minBatteryVoltageV", s.defaultLimits.minBatteryVoltageV},
                    {"maxAbsSteerVoltageV", s.defaultLimits.maxAbsSteerVoltageV},
                    {"maxAbsDriveVoltageV", s.defaultLimits.maxAbsDriveVoltageV}
                }},
                {"args", argsArr}
            });
        }
        return nlohmann::json{{"actions", arr}}.dump();
    }

    bool CalibrationProtocolCodec::ActionsFromJsonString(
        std::string_view text,
        std::vector<CalibrationActionSpec>& outSpecs,
        std::string* outError)
    {
        auto j = nlohmann::json::parse(text.begin(), text.end(), nullptr, false);
        if (j.is_discarded())
        {
            SetError(outError, "Invalid JSON action list.");
            return false;
        }
        const nlohmann::json* arrPtr = j.is_array() ? &j : (j.is_object() && j.contains("actions") && j["actions"].is_array() ? &j["actions"] : nullptr);
        if (!arrPtr)
        {
            SetError(outError, "Missing actions array.");
            return false;
        }
        outSpecs.clear();
        for (const auto& item : *arrPtr)
        {
            CalibrationActionSpec spec;
            spec.actionId = item.contains("actionId") ? item.value("actionId", std::string{}) : item.value("id", std::string{});
            spec.displayName = item.value("displayName", spec.actionId);
            spec.subsystem = item.value("subsystem", std::string{});
            spec.targetCategory = item.value("targetCategory", std::string{});
            spec.targetMechanism = item.value("targetMechanism", std::string{});
            spec.stageLabel = item.value("stageLabel", std::string{});
            spec.testType = LogBundleImporter::ParseTestType(item.value("testType", std::string{}));
            spec.minDurationS = item.value("minDurationS", 0.5);
            spec.maxDurationS = item.value("maxDurationS", 20.0);
            spec.defaultHeartbeatTimeoutS = item.value("defaultHeartbeatTimeoutS", 0.5);
            spec.requiresWheelsOffGround = item.value("requiresWheelsOffGround", false);
            spec.description = item.value("description", std::string{});
            spec.purpose = item.value("purpose", std::string{});
            spec.requiredSetup = item.value("requiredSetup", std::string{});
            spec.hazards = item.value("hazards", std::string{});
            spec.expectedMotionSummary = item.contains("expectedMotionSummary")
                ? item.value("expectedMotionSummary", std::string{})
                : item.value("expectedMotion", std::string{});
            if (item.contains("measuredData") && item["measuredData"].is_array())
            {
                for (const auto& md : item["measuredData"])
                {
                    if (md.is_string()) spec.measuredData.push_back(md.get<std::string>());
                }
            }

            if (item.contains("defaultLimits") && item["defaultLimits"].is_object())
            {
                const auto& lim = item["defaultLimits"];
                spec.defaultLimits.minPositionSI = NumberOrDefault(lim, "minPositionSI", -std::numeric_limits<double>::infinity());
                spec.defaultLimits.maxPositionSI = NumberOrDefault(lim, "maxPositionSI", std::numeric_limits<double>::infinity());
                spec.defaultLimits.maxAbsVelocitySI = NumberOrDefault(lim, "maxAbsVelocitySI", std::numeric_limits<double>::infinity());
                spec.defaultLimits.maxAbsCurrentA = lim.value("maxAbsCurrentA", 120.0);
                spec.defaultLimits.minBatteryVoltageV = lim.value("minBatteryVoltageV", 6.5);
                spec.defaultLimits.maxAbsSteerVoltageV = lim.value("maxAbsSteerVoltageV", 16.0);
                spec.defaultLimits.maxAbsDriveVoltageV = lim.value("maxAbsDriveVoltageV", 16.0);
            }

            if (item.contains("args") && item["args"].is_array())
            {
                for (const auto& a : item["args"])
                {
                    CalibrationActionArgSpec arg;
                    arg.name = a.value("name", std::string{});
                    arg.type = ParseArgType(a.value("type", std::string{"double"}));
                    arg.required = a.value("required", true);
                    arg.minValue = a.value("minValue", -1e9);
                    arg.maxValue = a.value("maxValue", 1e9);
                    arg.defaultDouble = a.value("defaultDouble", 0.0);
                    arg.defaultInt = a.value("defaultInt", int64_t{0});
                    arg.defaultBool = a.value("defaultBool", false);
                    arg.defaultString = a.value("defaultString", std::string{});
                    if (a.contains("allowedEnums") && a["allowedEnums"].is_array())
                    {
                        for (const auto& ev : a["allowedEnums"])
                        {
                            if (ev.is_string())
                            {
                                arg.allowedEnums.push_back(ev.get<std::string>());
                            }
                        }
                    }
                    arg.unit = a.value("unit", std::string{});
                    arg.description = a.value("description", std::string{});
                    spec.args.push_back(std::move(arg));
                }
            }
            outSpecs.push_back(std::move(spec));
        }
        return true;
    }

    std::string CalibrationProtocolCodec::PreflightToJsonString(const PreflightReport& report)
    {
        nlohmann::json arr = nlohmann::json::array();
        for (const auto& c : report.checks)
        {
            arr.push_back({
                {"name", c.name},
                {"passed", c.passed},
                {"detail", c.detail}
            });
        }
        return nlohmann::json{
            {"passed", report.passed},
            {"actionId", report.actionId},
            {"checks", arr}
        }.dump();
    }

    bool CalibrationProtocolCodec::PreflightFromJsonString(
        std::string_view text,
        PreflightReport& outReport,
        std::string* outError)
    {
        auto j = nlohmann::json::parse(text.begin(), text.end(), nullptr, false);
        if (j.is_discarded() || !j.is_object())
        {
            SetError(outError, "Invalid JSON preflight report.");
            return false;
        }
        outReport = PreflightReport{};
        outReport.passed = j.value("passed", false);
        outReport.actionId = j.value("actionId", std::string{});
        if (j.contains("checks") && j["checks"].is_array())
        {
            for (const auto& c : j["checks"])
            {
                PreflightCheckItem item;
                item.name = c.value("name", std::string{});
                item.passed = c.value("passed", false);
                item.detail = c.value("detail", std::string{});
                outReport.checks.push_back(std::move(item));
            }
        }
        return true;
    }

    std::string CalibrationProtocolCodec::SampleToJsonString(const CalibrationLogSample& sample)
    {
        nlohmann::json steerCmds = nlohmann::json::array();
        nlohmann::json driveCmds = nlohmann::json::array();
        for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
        {
            steerCmds.push_back(MotorCommandToJson(sample.steerCmds[i]));
            driveCmds.push_back(MotorCommandToJson(sample.driveCmds[i]));
        }

        nlohmann::json j = {
            {"t", sample.timestampS},
            {"vbat", sample.batteryVoltageV},
            {"ibat", sample.totalCurrentA},
            {"steerCmds", steerCmds},
            {"driveCmds", driveCmds},
            {"steerPos", sample.steerPosRad},
            {"steerVel", sample.steerVelRadps},
            {"steerCur", sample.steerCurrentA},
            {"drivePos", sample.drivePosRad},
            {"driveVel", sample.driveVelRadps},
            {"driveCur", sample.driveCurrentA},
            {"x", sample.chassisX_m},
            {"y", sample.chassisY_m},
            {"yaw", sample.chassisYawRad},
            {"vx", sample.chassisVxMps},
            {"vy", sample.chassisVyMps},
            {"omega", sample.chassisOmegaRadps},
            {"mechCmd", MotorCommandToJson(sample.mechCmd)},
            {"mechPos", sample.mechPosSI},
            {"mechVel", sample.mechVelSI},
            {"mechCur", sample.mechCurrentA},
            {"mechCmdB", MotorCommandToJson(sample.mechCmdB)},
            {"mechPosB", sample.mechPosBSI},
            {"mechVelB", sample.mechVelBSI},
            {"mechCurB", sample.mechCurrentBA}
        };
        return j.dump();
    }

    bool CalibrationProtocolCodec::SampleFromJsonString(
        std::string_view text,
        CalibrationLogSample& outSample,
        std::string* outError)
    {
        auto j = nlohmann::json::parse(text.begin(), text.end(), nullptr, false);
        if (j.is_discarded() || !j.is_object())
        {
            SetError(outError, "Invalid JSON telemetry sample.");
            return false;
        }
        outSample = CalibrationLogSample{};
        outSample.timestampS = j.value("t", 0.0);
        outSample.batteryVoltageV = j.value("vbat", 12.6);
        outSample.totalCurrentA = j.value("ibat", 0.0);

        auto copyArray4 = [&](const char* key, std::array<double, Control::SWERVE_MODULE_COUNT>& dst) {
            if (j.contains(key) && j[key].is_array())
            {
                const auto& arr = j[key];
                for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT && i < arr.size(); ++i)
                {
                    dst[i] = arr[i].get<double>();
                }
            }
        };

        if (j.contains("steerCmds") && j["steerCmds"].is_array())
        {
            for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT && i < j["steerCmds"].size(); ++i)
            {
                MotorCommandFromJson(j["steerCmds"][i], outSample.steerCmds[i]);
            }
        }
        if (j.contains("driveCmds") && j["driveCmds"].is_array())
        {
            for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT && i < j["driveCmds"].size(); ++i)
            {
                MotorCommandFromJson(j["driveCmds"][i], outSample.driveCmds[i]);
            }
        }

        copyArray4("steerPos", outSample.steerPosRad);
        copyArray4("steerVel", outSample.steerVelRadps);
        copyArray4("steerCur", outSample.steerCurrentA);
        copyArray4("drivePos", outSample.drivePosRad);
        copyArray4("driveVel", outSample.driveVelRadps);
        copyArray4("driveCur", outSample.driveCurrentA);

        outSample.chassisX_m = j.value("x", 0.0);
        outSample.chassisY_m = j.value("y", 0.0);
        outSample.chassisYawRad = j.value("yaw", 0.0);
        outSample.chassisVxMps = j.value("vx", 0.0);
        outSample.chassisVyMps = j.value("vy", 0.0);
        outSample.chassisOmegaRadps = j.value("omega", 0.0);

        if (j.contains("mechCmd"))
        {
            MotorCommandFromJson(j["mechCmd"], outSample.mechCmd);
        }
        outSample.mechPosSI = j.value("mechPos", 0.0);
        outSample.mechVelSI = j.value("mechVel", 0.0);
        outSample.mechCurrentA = j.value("mechCur", 0.0);
        if (j.contains("mechCmdB"))
        {
            MotorCommandFromJson(j["mechCmdB"], outSample.mechCmdB);
        }
        outSample.mechPosBSI = j.value("mechPosB", 0.0);
        outSample.mechVelBSI = j.value("mechVelB", 0.0);
        outSample.mechCurrentBA = j.value("mechCurB", 0.0);
        return true;
    }

    std::string CalibrationProtocolCodec::BundleMetaToJsonString(const BundleTransferMeta& meta)
    {
        return nlohmann::json{
            {"bundleId", meta.bundleId},
            {"bundleSeq", meta.bundleSeq},
            {"robotName", meta.robotName},
            {"subsystem", meta.subsystem},
            {"testId", meta.testId},
            {"isSimulated", meta.isSimulated},
            {"testType", LogBundleImporter::TestTypeToString(meta.testType)},
            {"totalBytes", meta.totalBytes},
            {"chunkSize", meta.chunkSize},
            {"numChunks", meta.numChunks},
            {"sha256", meta.sha256},
            {"sampleCount", meta.sampleCount}
        }.dump();
    }

    bool CalibrationProtocolCodec::BundleMetaFromJsonString(
        std::string_view text,
        BundleTransferMeta& outMeta,
        std::string* outError)
    {
        auto j = nlohmann::json::parse(text.begin(), text.end(), nullptr, false);
        if (j.is_discarded() || !j.is_object())
        {
            SetError(outError, "Invalid JSON bundle metadata.");
            return false;
        }
        outMeta = BundleTransferMeta{};
        outMeta.bundleId = j.value("bundleId", std::string{});
        outMeta.bundleSeq = j.value("bundleSeq", uint32_t{0});
        outMeta.robotName = j.value("robotName", std::string{});
        outMeta.subsystem = j.value("subsystem", std::string{});
        outMeta.testId = j.value("testId", std::string{});
        outMeta.isSimulated = j.value("isSimulated", false);
        outMeta.testType = LogBundleImporter::ParseTestType(j.value("testType", std::string{}));
        outMeta.totalBytes = j.value("totalBytes", uint64_t{0});
        outMeta.chunkSize = j.value("chunkSize", uint32_t{16384});
        outMeta.numChunks = j.value("numChunks", uint32_t{0});
        outMeta.sha256 = j.value("sha256", std::string{});
        outMeta.sampleCount = j.value("sampleCount", uint64_t{0});
        return !outMeta.bundleId.empty() && !outMeta.sha256.empty();
    }

    std::vector<uint8_t> CalibrationProtocolCodec::EncodeChunkFrame(
        uint32_t bundleSeq,
        uint32_t chunkIndex,
        uint32_t numChunks,
        const uint8_t* data,
        size_t size)
    {
        std::vector<uint8_t> out;
        out.reserve(16 + size);
        WriteU32LE(out, bundleSeq);
        WriteU32LE(out, chunkIndex);
        WriteU32LE(out, numChunks);
        WriteU32LE(out, static_cast<uint32_t>(size));
        if (data && size > 0)
        {
            out.insert(out.end(), data, data + size);
        }
        return out;
    }

    bool CalibrationProtocolCodec::DecodeChunkFrame(
        const uint8_t* raw,
        size_t rawSize,
        ChunkFrame& outFrame,
        std::string* outError)
    {
        if (!raw || rawSize < 16)
        {
            SetError(outError, "Chunk frame too small (<16 bytes).");
            return false;
        }
        outFrame.bundleSeq = ReadU32LE(raw + 0);
        outFrame.chunkIndex = ReadU32LE(raw + 4);
        outFrame.numChunks = ReadU32LE(raw + 8);
        const uint32_t payloadBytes = ReadU32LE(raw + 12);
        if (rawSize != 16 + static_cast<size_t>(payloadBytes))
        {
            SetError(outError, "Chunk frame byte count mismatch.");
            return false;
        }
        if (outFrame.numChunks == 0 || outFrame.chunkIndex >= outFrame.numChunks)
        {
            SetError(outError, "Chunk frame index out of bounds.");
            return false;
        }
        outFrame.payload.assign(raw + 16, raw + 16 + payloadBytes);
        return true;
    }

    void ChunkReassembler::Reset(const BundleTransferMeta& meta)
    {
        m_meta = meta;
        m_chunks.assign(meta.numChunks, {});
        m_received.assign(meta.numChunks, 0);
        m_receivedCount = 0;
    }

    bool ChunkReassembler::AcceptChunk(const ChunkFrame& frame, std::string* outError)
    {
        if (frame.bundleSeq != m_meta.bundleSeq)
        {
            SetError(outError, "Chunk bundle sequence mismatch.");
            return false;
        }
        if (frame.numChunks != m_meta.numChunks || frame.chunkIndex >= m_meta.numChunks)
        {
            SetError(outError, "Chunk index or total chunk count mismatch.");
            return false;
        }
        if (m_received[frame.chunkIndex] == 0)
        {
            m_received[frame.chunkIndex] = 1;
            ++m_receivedCount;
        }
        m_chunks[frame.chunkIndex] = frame.payload;
        return true;
    }

    bool ChunkReassembler::IsComplete() const
    {
        return m_meta.numChunks > 0 && m_receivedCount == m_meta.numChunks;
    }

    std::vector<uint32_t> ChunkReassembler::GetMissingChunks() const
    {
        std::vector<uint32_t> missing;
        for (uint32_t i = 0; i < m_received.size(); ++i)
        {
            if (m_received[i] == 0)
            {
                missing.push_back(i);
            }
        }
        return missing;
    }

    bool ChunkReassembler::VerifyAndAssembleBundle(CalibrationLogBundle& outBundle, std::string* outError) const
    {
        if (!IsComplete())
        {
            SetError(outError, "Bundle transfer incomplete: missing chunks remain.");
            return false;
        }

        std::string jsonPayload;
        jsonPayload.reserve(static_cast<size_t>(m_meta.totalBytes));
        for (const auto& chunk : m_chunks)
        {
            jsonPayload.append(reinterpret_cast<const char*>(chunk.data()), chunk.size());
        }

        if (jsonPayload.size() != m_meta.totalBytes)
        {
            SetError(outError, "Reassembled bundle byte count mismatch.");
            return false;
        }

        const std::string actualSha = ComputeSha256Hex(jsonPayload);
        if (actualSha != m_meta.sha256)
        {
            SetError(outError, "Reassembled bundle SHA-256 verification failed.");
            return false;
        }

        std::string parseErr;
        if (!LogBundleImporter::LoadFromJsonString(jsonPayload, outBundle, &parseErr))
        {
            SetError(outError, "Reassembled bundle JSON failed validation: " + parseErr);
            return false;
        }

        if (outBundle.samples.size() != m_meta.sampleCount)
        {
            SetError(outError, "Reassembled bundle sample count mismatch.");
            return false;
        }
        return true;
    }
}
