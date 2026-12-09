/**
 * @file LogBundleImporter.cpp
 * @brief Fail-closed log bundle ingestion (directory CSV+JSON or single JSON), monotonic check, and serialization.
 */

#include "Calibration/LogBundleImporter.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <nlohmann/json.hpp>
#include <sstream>
#include <unordered_map>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        Control::MotorControlMode ParseCmdMode(std::string_view s)
        {
            if (s == "Voltage" || s == "voltage") return Control::MotorControlMode::Voltage;
            if (s == "DutyCycle" || s == "duty_cycle") return Control::MotorControlMode::DutyCycle;
            if (s == "TorqueCurrent" || s == "torque_current") return Control::MotorControlMode::TorqueCurrent;
            if (s == "PositionVoltage" || s == "position_voltage") return Control::MotorControlMode::PositionVoltage;
            if (s == "VelocityVoltage" || s == "velocity_voltage") return Control::MotorControlMode::VelocityVoltage;
            return Control::MotorControlMode::Disabled;
        }

        std::string CmdModeToString(Control::MotorControlMode m)
        {
            switch (m)
            {
            case Control::MotorControlMode::Voltage: return "Voltage";
            case Control::MotorControlMode::DutyCycle: return "DutyCycle";
            case Control::MotorControlMode::TorqueCurrent: return "TorqueCurrent";
            case Control::MotorControlMode::PositionVoltage: return "PositionVoltage";
            case Control::MotorControlMode::VelocityVoltage: return "VelocityVoltage";
            default: return "Disabled";
            }
        }

        bool IsFiniteSample(const CalibrationLogSample& s)
        {
            if (!std::isfinite(s.timestampS) || !std::isfinite(s.batteryVoltageV) || !std::isfinite(s.totalCurrentA))
                return false;
            if (!std::isfinite(s.chassisX_m) || !std::isfinite(s.chassisY_m) || !std::isfinite(s.chassisYawRad) ||
                !std::isfinite(s.chassisVxMps) || !std::isfinite(s.chassisVyMps) || !std::isfinite(s.chassisOmegaRadps))
                return false;
            if (!std::isfinite(s.mechCmd.demand) || !std::isfinite(s.mechPosSI) ||
                !std::isfinite(s.mechVelSI) || !std::isfinite(s.mechCurrentA))
                return false;
            if (!std::isfinite(s.mechCmdB.demand) || !std::isfinite(s.mechPosBSI) ||
                !std::isfinite(s.mechVelBSI) || !std::isfinite(s.mechCurrentBA))
                return false;
            for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
            {
                if (!std::isfinite(s.steerCmds[i].demand) || !std::isfinite(s.driveCmds[i].demand) ||
                    !std::isfinite(s.steerPosRad[i]) || !std::isfinite(s.steerVelRadps[i]) ||
                    !std::isfinite(s.steerCurrentA[i]) || !std::isfinite(s.drivePosRad[i]) ||
                    !std::isfinite(s.driveVelRadps[i]) || !std::isfinite(s.driveCurrentA[i]))
                {
                    return false;
                }
            }
            return true;
        }

        std::vector<std::string> SplitCsvLine(const std::string& line)
        {
            std::vector<std::string> cols;
            std::string cur;
            for (char c : line)
            {
                if (c == ',')
                {
                    cols.push_back(cur);
                    cur.clear();
                }
                else if (c != '\r')
                {
                    cur.push_back(c);
                }
            }
            cols.push_back(cur);
            return cols;
        }

        bool ParseDoubleStrict(const std::string& s, double& outVal)
        {
            if (s.empty()) return false;
            try
            {
                size_t idx = 0;
                outVal = std::stod(s, &idx);
                return idx == s.size() && std::isfinite(outVal);
            }
            catch (...)
            {
                return false;
            }
        }
    }

    size_t CalibrationLogBundle::GetTrainEndIndex() const
    {
        if (samples.size() < 4) return samples.size();
        const double frac = std::clamp(holdoutFraction, 0.0, 0.5);
        size_t endIdx = static_cast<size_t>(std::floor(static_cast<double>(samples.size()) * (1.0 - frac)));
        return std::clamp<size_t>(endIdx, 2u, samples.size());
    }

    bool CalibrationLogBundle::IsValid(std::string* outError) const
    {
        if (testType == LogTestType::Unknown)
        {
            if (outError) *outError = "Unknown or unspecified bundle testType";
            return false;
        }
        if (samples.size() < 2)
        {
            if (outError) *outError = "Log bundle must contain at least 2 samples";
            return false;
        }
        for (size_t i = 0; i < samples.size(); ++i)
        {
            if (!IsFiniteSample(samples[i]))
            {
                if (outError) *outError = "Non-finite value detected in log sample " + std::to_string(i);
                return false;
            }
            if (i > 0 && samples[i].timestampS <= samples[i - 1].timestampS)
            {
                if (outError)
                {
                    *outError = "Non-monotonic timestamp at index " + std::to_string(i) +
                        ": " + std::to_string(samples[i].timestampS) +
                        " <= " + std::to_string(samples[i - 1].timestampS);
                }
                return false;
            }
        }
        if (samples.back().timestampS - samples.front().timestampS <= 1e-4)
        {
            if (outError) *outError = "Total bundle duration is zero/degenerate";
            return false;
        }
        return true;
    }

    LogTestType LogBundleImporter::ParseTestType(std::string_view name)
    {
        if (name == "battery_load") return LogTestType::BatteryLoad;
        if (name == "steer_scrub") return LogTestType::SteerScrub;
        if (name == "drive_coast") return LogTestType::DriveCoast;
        if (name == "drive_traction") return LogTestType::DriveTraction;
        if (name == "full_swerve") return LogTestType::FullSwerve;
        if (name == "flywheel") return LogTestType::Flywheel;
        if (name == "intake") return LogTestType::Intake;
        if (name == "arm") return LogTestType::Arm;
        if (name == "elevator") return LogTestType::Elevator;
        if (name == "differential") return LogTestType::Differential;
        if (name == "coupled") return LogTestType::Coupled;
        return LogTestType::Unknown;
    }

    std::string LogBundleImporter::TestTypeToString(LogTestType t)
    {
        switch (t)
        {
        case LogTestType::BatteryLoad: return "battery_load";
        case LogTestType::SteerScrub: return "steer_scrub";
        case LogTestType::DriveCoast: return "drive_coast";
        case LogTestType::DriveTraction: return "drive_traction";
        case LogTestType::FullSwerve: return "full_swerve";
        case LogTestType::Flywheel: return "flywheel";
        case LogTestType::Intake: return "intake";
        case LogTestType::Arm: return "arm";
        case LogTestType::Elevator: return "elevator";
        case LogTestType::Differential: return "differential";
        case LogTestType::Coupled: return "coupled";
        default: return "unknown";
        }
    }

    bool LogBundleImporter::LoadFromPath(const std::string& path, CalibrationLogBundle& outBundle, std::string* outError)
    {
        namespace fs = std::filesystem;
        const fs::path p(path);
        if (!fs::exists(p))
        {
            if (outError) *outError = "Log bundle path does not exist: " + path;
            return false;
        }

        if (!fs::is_directory(p))
        {
            std::ifstream in(p, std::ios::binary);
            if (!in.is_open())
            {
                if (outError) *outError = "Failed to open bundle JSON: " + path;
                return false;
            }
            std::ostringstream ss;
            ss << in.rdbuf();
            return LoadFromJsonString(ss.str(), outBundle, outError);
        }

        // Directory bundle: bundle_meta.json + samples.csv
        const fs::path metaPath = p / "bundle_meta.json";
        const fs::path csvPath = p / "samples.csv";
        if (!fs::exists(metaPath) || !fs::exists(csvPath))
        {
            if (outError) *outError = "Directory bundle missing bundle_meta.json or samples.csv: " + path;
            return false;
        }

        outBundle = CalibrationLogBundle{};
        try
        {
            std::ifstream metaIn(metaPath, std::ios::binary);
            nlohmann::json meta;
            metaIn >> meta;
            outBundle.schemaVersion = meta.value("schemaVersion", "1.0.0");
            outBundle.robotName = meta.value("robotName", "");
            outBundle.subsystem = meta.value("subsystem", "");
            outBundle.testId = meta.value("testId", "");
            outBundle.recordedAtUtc = meta.value("recordedAtUtc", "");
            outBundle.isSimulated = meta.value("isSimulated", false);
            outBundle.testType = ParseTestType(meta.value("testType", "unknown"));
            outBundle.holdoutFraction = meta.value("holdoutFraction", 0.25);
            outBundle.activeModuleMask = meta.value("activeModuleMask", 0xFu);
        }
        catch (const std::exception& e)
        {
            if (outError) *outError = std::string("Failed parsing bundle_meta.json: ") + e.what();
            return false;
        }

        std::ifstream csvIn(csvPath);
        std::string headerLine;
        if (!std::getline(csvIn, headerLine))
        {
            if (outError) *outError = "samples.csv is empty";
            return false;
        }
        const auto headers = SplitCsvLine(headerLine);
        std::unordered_map<std::string, size_t> colIdx;
        for (size_t i = 0; i < headers.size(); ++i)
        {
            colIdx[headers[i]] = i;
        }
        if (colIdx.find("timestamp_s") == colIdx.end())
        {
            if (outError) *outError = "samples.csv missing required column 'timestamp_s'";
            return false;
        }

        std::string line;
        while (std::getline(csvIn, line))
        {
            if (line.empty() || line == "\r") continue;
            const auto cols = SplitCsvLine(line);
            if (cols.size() != headers.size())
            {
                if (outError) *outError = "CSV row column count mismatch in samples.csv";
                return false;
            }

            CalibrationLogSample s;
            auto readNum = [&](const std::string& name, double& dst, bool required = false) -> bool {
                auto it = colIdx.find(name);
                if (it == colIdx.end()) return !required;
                return ParseDoubleStrict(cols[it->second], dst);
            };
            auto readStr = [&](const std::string& name) -> std::string {
                auto it = colIdx.find(name);
                return (it != colIdx.end()) ? cols[it->second] : "";
            };

            if (!readNum("timestamp_s", s.timestampS, true))
            {
                if (outError) *outError = "Invalid timestamp_s value in samples.csv";
                return false;
            }
            if (!readNum("battery_voltage_V", s.batteryVoltageV) ||
                !readNum("total_current_A", s.totalCurrentA) ||
                !readNum("chassis_x_m", s.chassisX_m) ||
                !readNum("chassis_y_m", s.chassisY_m) ||
                !readNum("chassis_yaw_rad", s.chassisYawRad) ||
                !readNum("chassis_vx_mps", s.chassisVxMps) ||
                !readNum("chassis_vy_mps", s.chassisVyMps) ||
                !readNum("chassis_omega_radps", s.chassisOmegaRadps) ||
                !readNum("mech_cmd_val", s.mechCmd.demand) ||
                !readNum("mech_pos_SI", s.mechPosSI) ||
                !readNum("mech_vel_SI", s.mechVelSI) ||
                !readNum("mech_current_A", s.mechCurrentA) ||
                !readNum("mechB_cmd_val", s.mechCmdB.demand) ||
                !readNum("mechB_pos_SI", s.mechPosBSI) ||
                !readNum("mechB_vel_SI", s.mechVelBSI) ||
                !readNum("mechB_current_A", s.mechCurrentBA))
            {
                if (outError) *outError = "Malformed scalar number in samples.csv";
                return false;
            }
            if (const auto m = readStr("mech_cmd_mode"); !m.empty()) s.mechCmd.mode = ParseCmdMode(m);
            if (const auto mB = readStr("mechB_cmd_mode"); !mB.empty()) s.mechCmdB.mode = ParseCmdMode(mB);

            for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
            {
                const std::string pfx = "m" + std::to_string(i) + "_";
                if (!readNum(pfx + "steer_cmd_val", s.steerCmds[i].demand) ||
                    !readNum(pfx + "drive_cmd_val", s.driveCmds[i].demand) ||
                    !readNum(pfx + "steer_pos_rad", s.steerPosRad[i]) ||
                    !readNum(pfx + "steer_vel_radps", s.steerVelRadps[i]) ||
                    !readNum(pfx + "steer_current_A", s.steerCurrentA[i]) ||
                    !readNum(pfx + "drive_pos_rad", s.drivePosRad[i]) ||
                    !readNum(pfx + "drive_vel_radps", s.driveVelRadps[i]) ||
                    !readNum(pfx + "drive_current_A", s.driveCurrentA[i]))
                {
                    if (outError) *outError = "Malformed module number in samples.csv";
                    return false;
                }
                if (const auto sm = readStr(pfx + "steer_cmd_mode"); !sm.empty()) s.steerCmds[i].mode = ParseCmdMode(sm);
                if (const auto dm = readStr(pfx + "drive_cmd_mode"); !dm.empty()) s.driveCmds[i].mode = ParseCmdMode(dm);
                double brakeVal = 1.0;
                if (readNum(pfx + "steer_brake", brakeVal))
                    s.steerCmds[i].neutralMode = (brakeVal >= 0.5) ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
                double dBrake = 0.0;
                if (readNum(pfx + "drive_brake", dBrake))
                    s.driveCmds[i].neutralMode = (dBrake >= 0.5) ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
            }

            outBundle.samples.push_back(s);
        }

        return outBundle.IsValid(outError);
    }

    bool LogBundleImporter::LoadFromJsonString(std::string_view jsonText, CalibrationLogBundle& outBundle, std::string* outError)
    {
        outBundle = CalibrationLogBundle{};
        try
        {
            const nlohmann::json root = nlohmann::json::parse(jsonText);
            outBundle.schemaVersion = root.value("schemaVersion", "1.0.0");
            outBundle.robotName = root.value("robotName", "");
            outBundle.subsystem = root.value("subsystem", "");
            outBundle.testId = root.value("testId", "");
            outBundle.recordedAtUtc = root.value("recordedAtUtc", "");
            outBundle.isSimulated = root.value("isSimulated", false);
            outBundle.testType = ParseTestType(root.value("testType", "unknown"));
            outBundle.holdoutFraction = root.value("holdoutFraction", 0.25);
            outBundle.activeModuleMask = root.value("activeModuleMask", 0xFu);

            if (!root.contains("samples") || !root["samples"].is_array())
            {
                if (outError) *outError = "Bundle JSON missing 'samples' array";
                return false;
            }

            for (const auto& j : root["samples"])
            {
                if (!j.is_object() || !j.contains("t") || !j["t"].is_number())
                {
                    if (outError) *outError = "Sample missing required numeric timestamp 't'";
                    return false;
                }
                CalibrationLogSample s;
                s.timestampS = j["t"].get<double>();
                s.batteryVoltageV = j.value("batteryVoltageV", 12.6);
                s.totalCurrentA = j.value("totalCurrentA", 0.0);
                s.chassisX_m = j.value("chassisX_m", 0.0);
                s.chassisY_m = j.value("chassisY_m", 0.0);
                s.chassisYawRad = j.value("chassisYawRad", 0.0);
                s.chassisVxMps = j.value("chassisVxMps", 0.0);
                s.chassisVyMps = j.value("chassisVyMps", 0.0);
                s.chassisOmegaRadps = j.value("chassisOmegaRadps", 0.0);

                if (j.contains("mech") && j["mech"].is_object())
                {
                    const auto& mj = j["mech"];
                    s.mechCmd.mode = ParseCmdMode(mj.value("cmdMode", "Disabled"));
                    s.mechCmd.demand = mj.value("cmdVal", 0.0);
                    s.mechCmd.neutralMode = mj.value("brake", true) ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
                    s.mechCmd.statorCurrentLimit = mj.value("statorLimitA", 60.0);
                    s.mechCmd.supplyCurrentLimit = mj.value("supplyLimitA", 40.0);
                    s.mechPosSI = mj.value("posSI", 0.0);
                    s.mechVelSI = mj.value("velSI", 0.0);
                    s.mechCurrentA = mj.value("currentA", 0.0);
                }
                if (j.contains("mechB") && j["mechB"].is_object())
                {
                    const auto& mjB = j["mechB"];
                    s.mechCmdB.mode = ParseCmdMode(mjB.value("cmdMode", "Disabled"));
                    s.mechCmdB.demand = mjB.value("cmdVal", 0.0);
                    s.mechCmdB.neutralMode = mjB.value("brake", true) ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
                    s.mechCmdB.statorCurrentLimit = mjB.value("statorLimitA", 60.0);
                    s.mechCmdB.supplyCurrentLimit = mjB.value("supplyLimitA", 40.0);
                    s.mechPosBSI = mjB.value("posSI", 0.0);
                    s.mechVelBSI = mjB.value("velSI", 0.0);
                    s.mechCurrentBA = mjB.value("currentA", 0.0);
                }

                if (j.contains("modules") && j["modules"].is_array())
                {
                    const auto& mods = j["modules"];
                    const size_t n = std::min<size_t>(mods.size(), Control::SWERVE_MODULE_COUNT);
                    for (size_t i = 0; i < n; ++i)
                    {
                        const auto& m = mods[i];
                        s.steerCmds[i].mode = ParseCmdMode(m.value("steerCmdMode", "Disabled"));
                        s.steerCmds[i].demand = m.value("steerCmdVal", 0.0);
                        s.steerCmds[i].neutralMode = m.value("steerBrake", true) ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
                        s.steerCmds[i].statorCurrentLimit = m.value("steerStatorLimitA", 40.0);
                        s.steerCmds[i].supplyCurrentLimit = m.value("steerSupplyLimitA", 40.0);

                        s.driveCmds[i].mode = ParseCmdMode(m.value("driveCmdMode", "Disabled"));
                        s.driveCmds[i].demand = m.value("driveCmdVal", 0.0);
                        s.driveCmds[i].neutralMode = m.value("driveBrake", false) ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
                        s.driveCmds[i].statorCurrentLimit = m.value("driveStatorLimitA", 60.0);
                        s.driveCmds[i].supplyCurrentLimit = m.value("driveSupplyLimitA", 40.0);

                        s.steerPosRad[i] = m.value("steerPosRad", 0.0);
                        s.steerVelRadps[i] = m.value("steerVelRadps", 0.0);
                        s.steerCurrentA[i] = m.value("steerCurrentA", 0.0);
                        s.drivePosRad[i] = m.value("drivePosRad", 0.0);
                        s.driveVelRadps[i] = m.value("driveVelRadps", 0.0);
                        s.driveCurrentA[i] = m.value("driveCurrentA", 0.0);
                    }
                }
                outBundle.samples.push_back(s);
            }

            return outBundle.IsValid(outError);
        }
        catch (const std::exception& e)
        {
            if (outError) *outError = std::string("Failed parsing log bundle JSON: ") + e.what();
            return false;
        }
    }

    std::string LogBundleImporter::ToJsonString(const CalibrationLogBundle& bundle)
    {
        nlohmann::json root;
        root["schemaVersion"] = bundle.schemaVersion;
        root["robotName"] = bundle.robotName;
        root["subsystem"] = bundle.subsystem;
        if (!bundle.testId.empty()) root["testId"] = bundle.testId;
        if (!bundle.recordedAtUtc.empty()) root["recordedAtUtc"] = bundle.recordedAtUtc;
        if (bundle.isSimulated) root["isSimulated"] = bundle.isSimulated;
        root["testType"] = TestTypeToString(bundle.testType);
        root["holdoutFraction"] = bundle.holdoutFraction;
        root["activeModuleMask"] = bundle.activeModuleMask;

        nlohmann::json arr = nlohmann::json::array();
        for (const auto& s : bundle.samples)
        {
            nlohmann::json mods = nlohmann::json::array();
            for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
            {
                mods.push_back({
                    { "steerCmdMode", CmdModeToString(s.steerCmds[i].mode) },
                    { "steerCmdVal", s.steerCmds[i].demand },
                    { "steerBrake", s.steerCmds[i].neutralMode == Control::NeutralMode::Brake },
                    { "steerStatorLimitA", s.steerCmds[i].statorCurrentLimit },
                    { "steerSupplyLimitA", s.steerCmds[i].supplyCurrentLimit },
                    { "driveCmdMode", CmdModeToString(s.driveCmds[i].mode) },
                    { "driveCmdVal", s.driveCmds[i].demand },
                    { "driveBrake", s.driveCmds[i].neutralMode == Control::NeutralMode::Brake },
                    { "driveStatorLimitA", s.driveCmds[i].statorCurrentLimit },
                    { "driveSupplyLimitA", s.driveCmds[i].supplyCurrentLimit },
                    { "steerPosRad", s.steerPosRad[i] },
                    { "steerVelRadps", s.steerVelRadps[i] },
                    { "steerCurrentA", s.steerCurrentA[i] },
                    { "drivePosRad", s.drivePosRad[i] },
                    { "driveVelRadps", s.driveVelRadps[i] },
                    { "driveCurrentA", s.driveCurrentA[i] }
                });
            }

            nlohmann::json j = {
                { "t", s.timestampS },
                { "batteryVoltageV", s.batteryVoltageV },
                { "totalCurrentA", s.totalCurrentA },
                { "chassisX_m", s.chassisX_m },
                { "chassisY_m", s.chassisY_m },
                { "chassisYawRad", s.chassisYawRad },
                { "chassisVxMps", s.chassisVxMps },
                { "chassisVyMps", s.chassisVyMps },
                { "chassisOmegaRadps", s.chassisOmegaRadps },
                { "modules", mods },
                { "mech", {
                    { "cmdMode", CmdModeToString(s.mechCmd.mode) },
                    { "cmdVal", s.mechCmd.demand },
                    { "brake", s.mechCmd.neutralMode == Control::NeutralMode::Brake },
                    { "statorLimitA", s.mechCmd.statorCurrentLimit },
                    { "supplyLimitA", s.mechCmd.supplyCurrentLimit },
                    { "posSI", s.mechPosSI },
                    { "velSI", s.mechVelSI },
                    { "currentA", s.mechCurrentA }
                } },
                { "mechB", {
                    { "cmdMode", CmdModeToString(s.mechCmdB.mode) },
                    { "cmdVal", s.mechCmdB.demand },
                    { "brake", s.mechCmdB.neutralMode == Control::NeutralMode::Brake },
                    { "statorLimitA", s.mechCmdB.statorCurrentLimit },
                    { "supplyLimitA", s.mechCmdB.supplyCurrentLimit },
                    { "posSI", s.mechPosBSI },
                    { "velSI", s.mechVelBSI },
                    { "currentA", s.mechCurrentBA }
                } }
            };
            arr.push_back(std::move(j));
        }
        root["samples"] = std::move(arr);
        return root.dump(2);
    }

    bool LogBundleImporter::SaveToDirectory(const CalibrationLogBundle& bundle, const std::string& dirPath, std::string* outError)
    {
        namespace fs = std::filesystem;
        try
        {
            const fs::path dir(dirPath);
            fs::create_directories(dir);

            nlohmann::json meta = {
                { "schemaVersion", bundle.schemaVersion },
                { "robotName", bundle.robotName },
                { "subsystem", bundle.subsystem },
                { "testId", bundle.testId },
                { "recordedAtUtc", bundle.recordedAtUtc },
                { "isSimulated", bundle.isSimulated },
                { "testType", TestTypeToString(bundle.testType) },
                { "holdoutFraction", bundle.holdoutFraction },
                { "activeModuleMask", bundle.activeModuleMask }
            };
            {
                std::ofstream out(dir / "bundle_meta.json", std::ios::binary | std::ios::trunc);
                out << meta.dump(2) << "\n";
            }

            std::ofstream csv(dir / "samples.csv", std::ios::binary | std::ios::trunc);
            csv << std::setprecision(9);
            csv << "timestamp_s,battery_voltage_V,total_current_A,"
                << "chassis_x_m,chassis_y_m,chassis_yaw_rad,chassis_vx_mps,chassis_vy_mps,chassis_omega_radps,"
                << "mech_cmd_mode,mech_cmd_val,mech_pos_SI,mech_vel_SI,mech_current_A,"
                << "mechB_cmd_mode,mechB_cmd_val,mechB_pos_SI,mechB_vel_SI,mechB_current_A";
            for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
            {
                const std::string pfx = ",m" + std::to_string(i) + "_";
                csv << pfx << "steer_cmd_mode" << pfx << "steer_cmd_val" << pfx << "steer_brake"
                    << pfx << "drive_cmd_mode" << pfx << "drive_cmd_val" << pfx << "drive_brake"
                    << pfx << "steer_pos_rad" << pfx << "steer_vel_radps" << pfx << "steer_current_A"
                    << pfx << "drive_pos_rad" << pfx << "drive_vel_radps" << pfx << "drive_current_A";
            }
            csv << "\n";

            for (const auto& s : bundle.samples)
            {
                csv << s.timestampS << "," << s.batteryVoltageV << "," << s.totalCurrentA << ","
                    << s.chassisX_m << "," << s.chassisY_m << "," << s.chassisYawRad << ","
                    << s.chassisVxMps << "," << s.chassisVyMps << "," << s.chassisOmegaRadps << ","
                    << CmdModeToString(s.mechCmd.mode) << "," << s.mechCmd.demand << ","
                    << s.mechPosSI << "," << s.mechVelSI << "," << s.mechCurrentA << ","
                    << CmdModeToString(s.mechCmdB.mode) << "," << s.mechCmdB.demand << ","
                    << s.mechPosBSI << "," << s.mechVelBSI << "," << s.mechCurrentBA;
                for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
                {
                    csv << "," << CmdModeToString(s.steerCmds[i].mode)
                        << "," << s.steerCmds[i].demand
                        << "," << (s.steerCmds[i].neutralMode == Control::NeutralMode::Brake ? 1 : 0)
                        << "," << CmdModeToString(s.driveCmds[i].mode)
                        << "," << s.driveCmds[i].demand
                        << "," << (s.driveCmds[i].neutralMode == Control::NeutralMode::Brake ? 1 : 0)
                        << "," << s.steerPosRad[i] << "," << s.steerVelRadps[i] << "," << s.steerCurrentA[i]
                        << "," << s.drivePosRad[i] << "," << s.driveVelRadps[i] << "," << s.driveCurrentA[i];
                }
                csv << "\n";
            }
            return true;
        }
        catch (const std::exception& e)
        {
            if (outError) *outError = std::string("Failed saving bundle directory: ") + e.what();
            return false;
        }
    }
}
