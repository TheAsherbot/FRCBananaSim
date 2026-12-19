/**
 * @file LegacyRunConverter.cpp
 * @brief v2 CalibrationLogBundle -> v3 Recording (see LegacyRunConverter.h).
 */

#include "Recording/LegacyRunConverter.h"

#include "Calibration/LogBundleImporter.h"
#include "Recording/FrameCodec.h"
#include "Recording/RecordingAdapters.h"
#include "Recording/RecordingStore.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <limits>

namespace FRCBananaSim::Recording
{
    namespace
    {
        using Calibration::CalibrationLogBundle;
        using Calibration::LogTestType;

        const float kNaN = std::numeric_limits<float>::quiet_NaN();

        std::vector<ChannelDef> MotorChannels(const std::string& prefix)
        {
            return {
                { prefix + "appliedV", "V" },
                { prefix + "cmdMode", "" },
                { prefix + "cmdDemand", "" },
                { prefix + "pos", "" },
                { prefix + "vel", "" },
                { prefix + "statorA", "A" },
                { prefix + "supplyA", "A" },
                { prefix + "brake", "" }
            };
        }

        int RecorderCode(Control::MotorControlMode mode)
        {
            switch (mode)
            {
            case Control::MotorControlMode::DutyCycle: return kCmdDutyCycle;
            case Control::MotorControlMode::Voltage: return kCmdVoltage;
            case Control::MotorControlMode::TorqueCurrent: return kCmdTorqueCurrent;
            case Control::MotorControlMode::PositionVoltage: return kCmdPositionVoltage;
            case Control::MotorControlMode::VelocityVoltage: return kCmdVelocityVoltage;
            default: return kCmdDisabled;
            }
        }

        // Appends one motor's 8 channel values in MotorChannels order.
        void AppendMotor(std::vector<float>& values, const Control::MotorCommand& cmd,
                         double pos, double vel, double statorA)
        {
            // v2 recorded commands, not measured voltage: appliedV is only
            // synthesized where the command itself was a voltage.
            values.push_back(cmd.mode == Control::MotorControlMode::Voltage
                                 ? static_cast<float>(cmd.demand) : kNaN);
            values.push_back(static_cast<float>(RecorderCode(cmd.mode)));
            values.push_back(static_cast<float>(cmd.demand));
            values.push_back(static_cast<float>(pos));
            values.push_back(static_cast<float>(vel));
            values.push_back(static_cast<float>(statorA));
            values.push_back(kNaN); // supplyA was not recorded per motor in v2.
            values.push_back(cmd.neutralMode == Control::NeutralMode::Brake ? 1.0f : 0.0f);
        }

        std::string MechanismNameFor(const CalibrationLogBundle& bundle)
        {
            const std::string& sub = bundle.subsystem;
            for (const char* prefix : { "mechanisms.", "couplings." })
            {
                const std::string p = prefix;
                if (sub.rfind(p, 0) == 0 && sub.size() > p.size()) return sub.substr(p.size());
            }
            switch (bundle.testType)
            {
            case LogTestType::SteerScrub:
            case LogTestType::DriveCoast:
            case LogTestType::DriveTraction:
            case LogTestType::FullSwerve:
                return "Swerve";
            case LogTestType::BatteryLoad:
                return "Battery";
            default:
                return sub.empty() ? "Mechanism" : sub;
            }
        }

        std::string KindFor(LogTestType type)
        {
            switch (type)
            {
            case LogTestType::Elevator: return "elevator";
            case LogTestType::Arm: return "arm";
            case LogTestType::Flywheel: return "flywheel";
            case LogTestType::Intake: return "roller";
            case LogTestType::Differential: return "differential";
            case LogTestType::Coupled: return "coupling";
            case LogTestType::SteerScrub:
            case LogTestType::DriveCoast:
            case LogTestType::DriveTraction:
            case LogTestType::FullSwerve: return "swerve";
            case LogTestType::BatteryLoad: return "battery";
            default: return "";
            }
        }

        bool IsSwerveType(LogTestType type)
        {
            return type == LogTestType::SteerScrub || type == LogTestType::DriveCoast ||
                   type == LogTestType::DriveTraction || type == LogTestType::FullSwerve;
        }

        bool IsTwoAxisType(LogTestType type)
        {
            return type == LogTestType::Differential || type == LogTestType::Coupled;
        }
    }

    bool LoadLegacyRun(const std::string& path, Recording& out, std::string* err)
    {
        CalibrationLogBundle bundle;
        if (!Calibration::LogBundleImporter::LoadFromPath(path, bundle, err)) return false;

        const std::string mechName = MechanismNameFor(bundle);
        const bool isSwerve = IsSwerveType(bundle.testType);
        const bool isTwoAxis = IsTwoAxisType(bundle.testType);
        const bool isBattery = bundle.testType == LogTestType::BatteryLoad;

        Recording rec;
        rec.label = bundle.testId.empty()
                        ? std::filesystem::path(path).stem().string()
                        : bundle.testId;
        rec.source = "calibration";
        rec.recordedAtUtc = bundle.recordedAtUtc;
        rec.active = { mechName };
        rec.bundleVerified = false;
        rec.finalizedBy = "legacy-converter";

        RecordingSchema& schema = rec.schema;
        schema.robotName = bundle.robotName;
        schema.bootId = 0; // Unknown for legacy runs.
        schema.hasPose = true; // v2 samples always carry chassis pose fields.
        schema.frameLayoutVersion = 1;

        if (!isBattery)
        {
            MechanismChannels mech;
            mech.name = mechName;
            mech.kind = KindFor(bundle.testType);
            if (isSwerve)
            {
                static const std::array<const char*, 4> kMods = { "FL", "FR", "BL", "BR" };
                for (const char* mod : kMods)
                {
                    for (auto& c : MotorChannels(std::string(mod) + ".steer.")) mech.channels.push_back(c);
                    for (auto& c : MotorChannels(std::string(mod) + ".drive.")) mech.channels.push_back(c);
                }
                mech.channels.push_back({ "chassis.vx", "m/s" });
                mech.channels.push_back({ "chassis.vy", "m/s" });
                mech.channels.push_back({ "chassis.omega", "rad/s" });
                mech.channels.push_back({ "gyroYaw", "rad" });
            }
            else if (isTwoAxis)
            {
                for (auto& c : MotorChannels("A.")) mech.channels.push_back(c);
                for (auto& c : MotorChannels("B.")) mech.channels.push_back(c);
            }
            else
            {
                mech.channels = MotorChannels("");
            }
            schema.mechanisms.push_back(std::move(mech));
        }
        schema.mechanisms.push_back({ "Battery", "battery", { { "vbat", "V" }, { "totalCurrent", "A" } } });
        schema.hash = ComputeSchemaHash(schema);

        rec.frames.reserve(bundle.samples.size());
        for (size_t i = 0; i < bundle.samples.size(); ++i)
        {
            const auto& s = bundle.samples[i];
            Frame f;
            f.seq = static_cast<uint32_t>(i);
            f.recordingId = 0;
            f.fpgaTimeS = s.timestampS;
            f.matchTimeS = 0.0f;
            f.flags = static_cast<uint8_t>(kFrameEnabled | kFrameTest);
            if (isSwerve)
            {
                for (size_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
                {
                    AppendMotor(f.values, s.steerCmds[m], s.steerPosRad[m], s.steerVelRadps[m],
                                s.steerCurrentA[m]);
                    AppendMotor(f.values, s.driveCmds[m], s.drivePosRad[m], s.driveVelRadps[m],
                                s.driveCurrentA[m]);
                }
                f.values.push_back(static_cast<float>(s.chassisVxMps));
                f.values.push_back(static_cast<float>(s.chassisVyMps));
                f.values.push_back(static_cast<float>(s.chassisOmegaRadps));
                f.values.push_back(kNaN); // gyroYaw was not recorded in v2.
            }
            else if (isTwoAxis)
            {
                AppendMotor(f.values, s.mechCmd, s.mechPosSI, s.mechVelSI, s.mechCurrentA);
                AppendMotor(f.values, s.mechCmdB, s.mechPosBSI, s.mechVelBSI, s.mechCurrentBA);
            }
            else if (!isBattery)
            {
                AppendMotor(f.values, s.mechCmd, s.mechPosSI, s.mechVelSI, s.mechCurrentA);
            }
            f.values.push_back(static_cast<float>(s.batteryVoltageV));
            f.values.push_back(static_cast<float>(s.totalCurrentA));
            // Pose (x, y, z, roll, pitch, yaw); v2 only had planar pose.
            f.values.push_back(static_cast<float>(s.chassisX_m));
            f.values.push_back(static_cast<float>(s.chassisY_m));
            f.values.push_back(kNaN);
            f.values.push_back(kNaN);
            f.values.push_back(kNaN);
            f.values.push_back(static_cast<float>(s.chassisYawRad));
            rec.frames.push_back(std::move(f));
        }

        if (!rec.frames.empty())
        {
            rec.events.push_back({ rec.frames.front().fpgaTimeS,
                "converted from v2 bundle; appliedV synthesized from Voltage commands where present" });
        }

        out = std::move(rec);
        return true;
    }

    namespace
    {
        namespace fs = std::filesystem;

        bool IsV3RecordingDir(const fs::path& dir)
        {
            std::error_code ec;
            return fs::is_regular_file(dir / "recording.json", ec);
        }

        bool IsCompleteV3RecordingDir(const fs::path& dir)
        {
            std::error_code ec;
            return IsV3RecordingDir(dir) && fs::is_regular_file(dir / "frames.csv", ec);
        }

        bool IsLegacyBundleDir(const fs::path& dir)
        {
            std::error_code ec;
            return fs::is_regular_file(dir / "bundle_meta.json", ec) &&
                   fs::is_regular_file(dir / "samples.csv", ec);
        }

        // Sorted directory listing; false (with err set) when the directory
        // exists but cannot be listed. A missing directory lists as empty.
        bool ListSorted(const fs::path& dir, std::vector<fs::path>& out, std::string* err)
        {
            out.clear();
            std::error_code ec;
            if (!fs::exists(dir, ec)) return true;
            for (const auto& entry : fs::directory_iterator(dir, ec))
            {
                out.push_back(entry.path());
            }
            if (ec)
            {
                if (err) *err = "failed to list " + dir.string() + ": " + ec.message();
                return false;
            }
            std::sort(out.begin(), out.end());
            return true;
        }

        // Collects legacy bundle paths (JSON files and bundle directories)
        // directly inside `dir`. v3 recording folders and anything else
        // (temp files, unrelated folders) are not legacy runs.
        void CollectLegacyBundles(const std::vector<fs::path>& children,
                                  std::vector<fs::path>& out)
        {
            std::error_code ec;
            for (const fs::path& child : children)
            {
                if (fs::is_regular_file(child, ec) && child.extension() == ".json")
                {
                    out.push_back(child);
                }
                else if (fs::is_directory(child, ec) && IsLegacyBundleDir(child))
                {
                    out.push_back(child);
                }
            }
        }

        LegacyConvertEntry ConvertOneLegacyRun(const fs::path& source, const std::string& robotDir)
        {
            LegacyConvertEntry entry;
            entry.sourcePath = source.string();
            // Deterministic destination next to the original, so a re-run
            // finds the earlier conversion and skips instead of duplicating.
            std::error_code destEc;
            const std::string base = fs::is_directory(source, destEc)
                                         ? source.filename().string()
                                         : source.stem().string();
            const fs::path dest = source.parent_path() / (base + "_v3");
            entry.outputDir = dest.string();

            std::error_code ec;
            if (fs::exists(dest, ec))
            {
                if (IsCompleteV3RecordingDir(dest))
                {
                    entry.status = LegacyConvertStatus::Skipped;
                    entry.message = "already converted";
                }
                else
                {
                    // Never overwrite whatever is there; surface it instead.
                    entry.status = LegacyConvertStatus::Failed;
                    entry.message = "destination " + dest.filename().string() +
                                    " already exists but is not a complete v3 recording; "
                                    "left untouched (rename or remove it to convert this run)";
                }
                return entry;
            }

            Recording rec;
            std::string loadErr;
            if (!LoadLegacyRun(source.string(), rec, &loadErr))
            {
                entry.status = LegacyConvertStatus::Failed;
                entry.message = loadErr.empty() ? "failed to load legacy bundle" : loadErr;
                return entry;
            }
            rec.robotDir = robotDir;
            rec.events.push_back({ rec.frames.empty() ? 0.0 : rec.frames.front().fpgaTimeS,
                                   "batch-converted from " + source.filename().string() +
                                       "; original v2 bundle kept" });

            std::string saveErr;
            if (!SaveRecording(dest.string(), rec, &saveErr))
            {
                entry.status = LegacyConvertStatus::Failed;
                entry.message = saveErr.empty() ? "failed to save v3 recording" : saveErr;
                return entry;
            }
            entry.status = LegacyConvertStatus::Converted;
            entry.frameCount = rec.frames.size();
            entry.message = "converted " + std::to_string(entry.frameCount) + " frame(s)";
            return entry;
        }
    }

    size_t LegacyConvertReport::ConvertedCount() const
    {
        return static_cast<size_t>(std::count_if(entries.begin(), entries.end(),
            [](const LegacyConvertEntry& e) { return e.status == LegacyConvertStatus::Converted; }));
    }

    size_t LegacyConvertReport::SkippedCount() const
    {
        return static_cast<size_t>(std::count_if(entries.begin(), entries.end(),
            [](const LegacyConvertEntry& e) { return e.status == LegacyConvertStatus::Skipped; }));
    }

    size_t LegacyConvertReport::FailedCount() const
    {
        return static_cast<size_t>(std::count_if(entries.begin(), entries.end(),
            [](const LegacyConvertEntry& e) { return e.status == LegacyConvertStatus::Failed; }));
    }

    std::string LegacyConvertReport::Summary() const
    {
        if (entries.empty())
        {
            return "No legacy v2 runs found under calibration_runs/; nothing to convert.";
        }
        std::string out = "Converted " + std::to_string(ConvertedCount()) +
                          " legacy run(s) to v3, skipped " + std::to_string(SkippedCount()) +
                          " already converted, " + std::to_string(FailedCount()) +
                          " failed. Originals kept.";
        for (const auto& e : entries)
        {
            if (e.status != LegacyConvertStatus::Failed) continue;
            out += " Failed: " + fs::path(e.sourcePath).filename().string() +
                   " (" + e.message + ").";
        }
        return out;
    }

    bool ConvertAllLegacyRuns(const std::string& robotDir, LegacyConvertReport& outReport,
                              std::string* err)
    {
        outReport = LegacyConvertReport{};
        if (robotDir.empty())
        {
            if (err) *err = "Robot directory is empty.";
            return false;
        }
        const fs::path runsRoot = fs::path(robotDir) / "calibration_runs";

        std::vector<fs::path> topLevel;
        if (!ListSorted(runsRoot, topLevel, err)) return false;

        std::vector<fs::path> sources;
        CollectLegacyBundles(topLevel, sources);
        std::error_code ec;
        for (const fs::path& child : topLevel)
        {
            if (!fs::is_directory(child, ec)) continue;
            // backups/ holds archived-away runs; v3 folders and bundle
            // directories were already handled (or are not target folders).
            if (child.filename() == "backups" || IsV3RecordingDir(child) ||
                IsLegacyBundleDir(child))
            {
                continue;
            }
            std::vector<fs::path> targetChildren;
            std::string listErr;
            if (!ListSorted(child, targetChildren, &listErr))
            {
                LegacyConvertEntry entry;
                entry.status = LegacyConvertStatus::Failed;
                entry.sourcePath = child.string();
                entry.message = listErr;
                outReport.entries.push_back(std::move(entry));
                continue;
            }
            CollectLegacyBundles(targetChildren, sources);
        }

        std::sort(sources.begin(), sources.end());
        for (const fs::path& source : sources)
        {
            outReport.entries.push_back(ConvertOneLegacyRun(source, robotDir));
        }
        std::sort(outReport.entries.begin(), outReport.entries.end(),
                  [](const LegacyConvertEntry& a, const LegacyConvertEntry& b) {
                      return a.sourcePath < b.sourcePath;
                  });
        return true;
    }
}
