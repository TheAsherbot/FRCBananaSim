/**
 * @file LegacyRunConverterTest.cpp
 * @brief v2 bundle -> v3 Recording -> legacy projection gives identical
 *        fit inputs; batch convert-all writes v3 folders next to the
 *        originals, skips already-converted runs, and reports failures;
 *        originals untouched.
 */

#include "LegacyRunConverterTest.h"
#include "TestFramework.h"
#include "Calibration/LogBundleImporter.h"
#include "Recording/LegacyRunConverter.h"
#include "Recording/RecordingAdapters.h"
#include "Recording/RecordingStore.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

namespace FRCBananaSim::Tests
{
    namespace
    {
        using ::FRCBananaSim::Recording::Recording;
        using ::FRCBananaSim::Recording::RecordingSchema;
        using ::FRCBananaSim::Recording::MechanismChannels;
        using ::FRCBananaSim::Recording::ChannelDef;
        using ::FRCBananaSim::Recording::Frame;
        using Calibration::CalibrationLogBundle;
        using Calibration::LogBundleImporter;
        using Calibration::LogTestType;
        namespace fs = std::filesystem;

        CalibrationLogBundle MakeElevatorBundle()
        {
            CalibrationLogBundle bundle;
            bundle.robotName = "TestBot";
            bundle.subsystem = "mechanisms.Elevator";
            bundle.testId = "elevator_quasistatic_up";
            bundle.recordedAtUtc = "2026-12-01T00:00:00Z";
            bundle.testType = LogTestType::Elevator;
            for (size_t i = 0; i < 50; ++i)
            {
                Calibration::CalibrationLogSample s;
                s.timestampS = 0.02 * static_cast<double>(i);
                s.batteryVoltageV = 12.4 - 0.01 * static_cast<double>(i);
                s.totalCurrentA = 20.0 + static_cast<double>(i);
                s.mechCmd.mode = Control::MotorControlMode::Voltage;
                s.mechCmd.demand = 0.1 * static_cast<double>(i);
                s.mechCmd.statorCurrentLimit = 55.0;
                s.mechCmd.supplyCurrentLimit = 35.0;
                s.mechCmd.neutralMode = Control::NeutralMode::Brake;
                s.mechPosSI = 0.01 * static_cast<double>(i);
                s.mechVelSI = 0.5;
                s.mechCurrentA = 15.0;
                s.chassisX_m = 1.0;
                s.chassisY_m = 2.0;
                s.chassisYawRad = 0.25;
                bundle.samples.push_back(s);
            }
            return bundle;
        }
    }

    void RunLegacyRunConverterTest(TestContext& ctx)
    {
        std::cout << "[RUN ] LegacyRunConverterTest\n";
        const fs::path dir = fs::temp_directory_path() / "bananasim_legacy_converter_test";
        std::error_code ec;
        fs::remove_all(dir, ec);
        fs::create_directories(dir, ec);

        const CalibrationLogBundle original = MakeElevatorBundle();
        const fs::path jsonPath = dir / "elevator_quasistatic_up.json";
        const std::string jsonText = LogBundleImporter::ToJsonString(original);
        {
            std::ofstream out(jsonPath, std::ios::binary | std::ios::trunc);
            out << jsonText;
        }

        Recording rec;
        std::string err;
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::LoadLegacyRun(jsonPath.string(), rec, &err));
        TEST_EXPECT_EQ(ctx, rec.label, std::string("elevator_quasistatic_up"));
        TEST_EXPECT_EQ(ctx, rec.source, std::string("calibration"));
        TEST_EXPECT_FALSE(ctx, rec.bundleVerified);
        TEST_EXPECT_EQ(ctx, rec.finalizedBy, std::string("legacy-converter"));
        TEST_EXPECT_EQ(ctx, rec.frames.size(), size_t{ 50 });
        TEST_EXPECT_EQ(ctx, rec.active.size(), size_t{ 1 });
        TEST_EXPECT_TRUE(ctx, rec.schema.ChannelIndex("Elevator", "appliedV") >= 0);
        TEST_EXPECT_TRUE(ctx, rec.schema.ChannelIndex("Battery", "vbat") >= 0);
        TEST_EXPECT_TRUE(ctx, rec.schema.hasPose);
        TEST_EXPECT_TRUE(ctx, !rec.events.empty()); // Provenance marker.
        if (rec.frames.size() == 50)
        {
            const int appliedIdx = rec.schema.ChannelIndex("Elevator", "appliedV");
            // Voltage command synthesized into appliedV (labeled as such).
            TEST_EXPECT_NEAR(ctx, rec.frames[10].values[static_cast<size_t>(appliedIdx)], 1.0, 1e-6);
            TEST_EXPECT_EQ(ctx, rec.frames[10].flags,
                           static_cast<uint8_t>(::FRCBananaSim::Recording::kFrameEnabled | ::FRCBananaSim::Recording::kFrameTest));
        }

        // Original file untouched.
        {
            std::ifstream in(jsonPath, std::ios::binary);
            std::ostringstream ss;
            ss << in.rdbuf();
            TEST_EXPECT_EQ(ctx, ss.str(), jsonText);
        }

        // Project back: identical fit inputs (limits come from the sidecar,
        // so give it the same limits the bundle carried).
        Robot::Schema::RobotSidecar sidecar;
        Robot::Schema::MechanismConfig elevator;
        elevator.name = "Elevator";
        elevator.role = "elevator";
        elevator.statorCurrentLimitA = 55.0;
        elevator.supplyCurrentLimitA = 35.0;
        sidecar.mechanisms.push_back(elevator);

        std::string warning;
        const auto roundTrip = ::FRCBananaSim::Recording::ToLegacyBundle(rec, "Elevator", sidecar, ::FRCBananaSim::Recording::ReplayInputPolicy::Auto, &warning);
        TEST_EXPECT_TRUE(ctx, roundTrip.testType == LogTestType::Elevator);
        TEST_EXPECT_EQ(ctx, roundTrip.subsystem, original.subsystem);
        TEST_EXPECT_EQ(ctx, roundTrip.samples.size(), original.samples.size());
        if (roundTrip.samples.size() == original.samples.size())
        {
            for (size_t i = 0; i < original.samples.size(); i += 7)
            {
                const auto& a = original.samples[i];
                const auto& b = roundTrip.samples[i];
                TEST_EXPECT_NEAR(ctx, b.timestampS, a.timestampS, 1e-9);
                TEST_EXPECT_TRUE(ctx, b.mechCmd.mode == a.mechCmd.mode);
                TEST_EXPECT_NEAR(ctx, b.mechCmd.demand, a.mechCmd.demand, 1e-6);
                TEST_EXPECT_NEAR(ctx, b.mechPosSI, a.mechPosSI, 1e-6);
                TEST_EXPECT_NEAR(ctx, b.mechVelSI, a.mechVelSI, 1e-6);
                TEST_EXPECT_NEAR(ctx, b.mechCurrentA, a.mechCurrentA, 1e-6);
                TEST_EXPECT_NEAR(ctx, b.batteryVoltageV, a.batteryVoltageV, 1e-6);
                TEST_EXPECT_NEAR(ctx, b.totalCurrentA, a.totalCurrentA, 1e-6);
                TEST_EXPECT_NEAR(ctx, b.chassisX_m, a.chassisX_m, 1e-6);
                TEST_EXPECT_TRUE(ctx, b.mechCmd.neutralMode == a.mechCmd.neutralMode);
            }
        }

        // Directory bundle form (bundle_meta.json + samples.csv) also loads.
        const fs::path bundleDir = dir / "run_dir";
        TEST_EXPECT_TRUE(ctx, LogBundleImporter::SaveToDirectory(original, bundleDir.string(), &err));
        Recording fromDir;
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::LoadLegacyRun(bundleDir.string(), fromDir, &err));
        TEST_EXPECT_EQ(ctx, fromDir.frames.size(), size_t{ 50 });
        TEST_EXPECT_EQ(ctx, fromDir.label, std::string("elevator_quasistatic_up"));

        // Swerve bundle converts with module channels.
        {
            CalibrationLogBundle swerve;
            swerve.robotName = "TestBot";
            swerve.subsystem = "swerve";
            swerve.testId = "steer_scrub_1";
            swerve.testType = LogTestType::SteerScrub;
            for (size_t i = 0; i < 50; ++i)
            {
                Calibration::CalibrationLogSample s;
                s.timestampS = 0.02 * static_cast<double>(i);
                s.batteryVoltageV = 12.0;
                s.totalCurrentA = 30.0;
                for (size_t m = 0; m < 4; ++m)
                {
                    s.steerCmds[m].mode = Control::MotorControlMode::Voltage;
                    s.steerCmds[m].demand = 2.0;
                    s.steerPosRad[m] = 0.02 * static_cast<double>(i);
                    s.driveCmds[m].mode = Control::MotorControlMode::Disabled;
                    s.driveCmds[m].neutralMode = Control::NeutralMode::Coast;
                }
                swerve.samples.push_back(s);
            }
            const fs::path swervePath = dir / "steer_scrub_1.json";
            {
                std::ofstream out(swervePath, std::ios::binary | std::ios::trunc);
                out << LogBundleImporter::ToJsonString(swerve);
            }
            Recording swerveRec;
            TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::LoadLegacyRun(swervePath.string(), swerveRec, &err));
            TEST_EXPECT_TRUE(ctx, swerveRec.schema.ChannelIndex("Swerve", "FL.steer.pos") >= 0);
            TEST_EXPECT_TRUE(ctx, swerveRec.schema.ChannelIndex("Swerve", "BR.drive.cmdMode") >= 0);
            const auto back = ::FRCBananaSim::Recording::ToLegacyBundle(swerveRec, "Swerve", sidecar,
                                             ::FRCBananaSim::Recording::ReplayInputPolicy::Auto, &warning);
            TEST_EXPECT_TRUE(ctx, back.testType == LogTestType::SteerScrub);
            if (back.samples.size() == swerve.samples.size())
            {
                TEST_EXPECT_NEAR(ctx, back.samples[10].steerCmds[2].demand, 2.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, back.samples[10].steerPosRad[2], 0.2, 1e-6);
                TEST_EXPECT_TRUE(ctx, back.samples[10].driveCmds[0].neutralMode ==
                                          Control::NeutralMode::Coast); // Brake channel preserved.
            }
        }

        // Missing path fails closed.
        Recording dummy;
        TEST_EXPECT_FALSE(ctx, ::FRCBananaSim::Recording::LoadLegacyRun((dir / "nope.json").string(), dummy, &err));

        // ---- Batch convert-all over a synthetic robot archive ----
        namespace Rec = ::FRCBananaSim::Recording;
        const fs::path robotDir = dir / "robot";
        const fs::path targetDir = robotDir / "calibration_runs" / "mechanisms.Elevator";
        fs::create_directories(targetDir, ec);
        auto writeFile = [](const fs::path& p, const std::string& text) {
            std::error_code wec;
            fs::create_directories(p.parent_path(), wec);
            std::ofstream out(p, std::ios::binary | std::ios::trunc);
            out << text;
        };
        const std::string bundleText = LogBundleImporter::ToJsonString(original);
        writeFile(targetDir / "run_a.json", bundleText);          // target JSON bundle
        TEST_EXPECT_TRUE(ctx, LogBundleImporter::SaveToDirectory(
                                  original, (targetDir / "run_b").string(), &err)); // bundle dir
        writeFile(robotDir / "calibration_runs" / "loose.json", bundleText); // top-level bundle
        writeFile(targetDir / "broken.json", "{not a bundle");    // unreadable -> Failed
        writeFile(targetDir / "blocked.json", bundleText);        // destination blocked below
        writeFile(targetDir / "blocked_v3" / "keep.txt", "mine"); // not a v3 recording
        const fs::path backupRun =
            robotDir / "calibration_runs" / "backups" / "20260101_000000" /
            "mechanisms.Elevator" / "old.json";
        writeFile(backupRun, bundleText);                         // archived away: skipped entirely
        writeFile(robotDir / "calibration_runs" / "test_001_20260101Z" / "recording.json", "{}");
        writeFile(robotDir / "calibration_runs" / "test_001_20260101Z" / "frames.csv", "t,seq\n");

        Rec::LegacyConvertReport report;
        TEST_EXPECT_TRUE(ctx, Rec::ConvertAllLegacyRuns(robotDir.string(), report, &err));
        TEST_EXPECT_EQ(ctx, report.entries.size(), size_t{ 5 });
        TEST_EXPECT_EQ(ctx, report.ConvertedCount(), size_t{ 3 });
        TEST_EXPECT_EQ(ctx, report.SkippedCount(), size_t{ 0 });
        TEST_EXPECT_EQ(ctx, report.FailedCount(), size_t{ 2 });
        TEST_EXPECT_TRUE(ctx, report.Summary().find("Converted 3") != std::string::npos);
        TEST_EXPECT_TRUE(ctx, report.Summary().find("broken.json") != std::string::npos);
        TEST_EXPECT_TRUE(ctx, report.Summary().find("blocked.json") != std::string::npos);

        // Converted folders sit next to their originals and load as v3.
        for (const fs::path& outDir : { targetDir / "run_a_v3", targetDir / "run_b_v3",
                                        robotDir / "calibration_runs" / "loose_v3" })
        {
            Recording loaded;
            TEST_EXPECT_TRUE(ctx, Rec::LoadRecording(outDir.string(), loaded, &err));
            TEST_EXPECT_EQ(ctx, loaded.frames.size(), size_t{ 50 });
            TEST_EXPECT_EQ(ctx, loaded.label, std::string("elevator_quasistatic_up"));
            TEST_EXPECT_EQ(ctx, loaded.finalizedBy, std::string("legacy-converter"));
            TEST_EXPECT_EQ(ctx, loaded.robotDir, robotDir.string());
            bool hasProvenance = false;
            for (const auto& e : loaded.events)
            {
                if (e.text.find("batch-converted from") != std::string::npos) hasProvenance = true;
            }
            TEST_EXPECT_TRUE(ctx, hasProvenance);
        }
        for (const auto& e : report.entries)
        {
            if (e.status == Rec::LegacyConvertStatus::Converted)
            {
                TEST_EXPECT_EQ(ctx, e.frameCount, size_t{ 50 });
            }
        }

        // Originals, the blocked destination, and backups are untouched.
        {
            std::ifstream in(targetDir / "run_a.json", std::ios::binary);
            std::ostringstream ss;
            ss << in.rdbuf();
            TEST_EXPECT_EQ(ctx, ss.str(), bundleText);
            std::ifstream keep(targetDir / "blocked_v3" / "keep.txt", std::ios::binary);
            std::ostringstream kss;
            kss << keep.rdbuf();
            TEST_EXPECT_EQ(ctx, kss.str(), std::string("mine"));
        }
        TEST_EXPECT_FALSE(ctx, fs::exists(backupRun.parent_path() / "old_v3", ec));
        TEST_EXPECT_FALSE(ctx, fs::exists(targetDir / "broken_v3", ec));

        // Re-running skips the converted runs instead of duplicating them;
        // the two failures are reported again, not hidden.
        Rec::LegacyConvertReport second;
        TEST_EXPECT_TRUE(ctx, Rec::ConvertAllLegacyRuns(robotDir.string(), second, &err));
        TEST_EXPECT_EQ(ctx, second.entries.size(), size_t{ 5 });
        TEST_EXPECT_EQ(ctx, second.ConvertedCount(), size_t{ 0 });
        TEST_EXPECT_EQ(ctx, second.SkippedCount(), size_t{ 3 });
        TEST_EXPECT_EQ(ctx, second.FailedCount(), size_t{ 2 });
        TEST_EXPECT_TRUE(ctx, second.Summary().find("skipped 3") != std::string::npos);

        // No calibration_runs yet: successful empty report. Empty robot
        // directory: scan-level failure.
        const fs::path emptyRobot = dir / "empty_robot";
        fs::create_directories(emptyRobot, ec);
        Rec::LegacyConvertReport empty;
        TEST_EXPECT_TRUE(ctx, Rec::ConvertAllLegacyRuns(emptyRobot.string(), empty, &err));
        TEST_EXPECT_TRUE(ctx, empty.entries.empty());
        TEST_EXPECT_TRUE(ctx, empty.Summary().find("No legacy v2 runs") != std::string::npos);
        Rec::LegacyConvertReport unused;
        TEST_EXPECT_FALSE(ctx, Rec::ConvertAllLegacyRuns("", unused, &err));

        fs::remove_all(dir, ec);
    }
}
