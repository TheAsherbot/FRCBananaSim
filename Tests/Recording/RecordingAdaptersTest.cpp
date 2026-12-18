/**
 * @file RecordingAdaptersTest.cpp
 * @brief Role -> LogTestType mapping, Auto/AppliedV/Command policy,
 *        closed-loop warning, and swerve sub-type inference, all against
 *        in-memory sidecar structs.
 */

#include "RecordingAdaptersTest.h"
#include "TestFramework.h"
#include "Recording/FrameCodec.h"
#include "Recording/RecordingAdapters.h"

#include <cmath>
#include <iostream>
#include <limits>

namespace FRCBananaSim::Tests
{
    namespace
    {
        using ::FRCBananaSim::Recording::Recording;
        using ::FRCBananaSim::Recording::RecordingSchema;
        using ::FRCBananaSim::Recording::MechanismChannels;
        using ::FRCBananaSim::Recording::ChannelDef;
        using ::FRCBananaSim::Recording::Frame;
        using Calibration::LogTestType;
        using Robot::Schema::MechanismConfig;
        using Robot::Schema::RobotSidecar;

        const float kNaN = std::numeric_limits<float>::quiet_NaN();

        std::vector<ChannelDef> MotorChannels(const std::string& prefix = "")
        {
            return { { prefix + "appliedV", "V" }, { prefix + "cmdMode", "" },
                     { prefix + "cmdDemand", "" }, { prefix + "pos", "" },
                     { prefix + "vel", "" }, { prefix + "statorA", "A" },
                     { prefix + "supplyA", "A" } };
        }

        // One mechanism + Battery + Pose, `frames` frames at 50 Hz.
        Recording MakeMechRecording(const std::string& name, const std::string& kind, size_t frames)
        {
            Recording rec;
            rec.label = "test_label";
            rec.recordedAtUtc = "2026-12-18T13:00:00Z";
            rec.schema.robotName = "TestBot";
            rec.schema.hasPose = true;
            rec.schema.mechanisms = {
                { name, kind, MotorChannels() },
                { "Battery", "battery", { { "vbat", "V" }, { "totalA", "A" } } }
            };
            rec.schema.hash = ::FRCBananaSim::Recording::ComputeSchemaHash(rec.schema);
            for (size_t i = 0; i < frames; ++i)
            {
                Frame f;
                f.seq = static_cast<uint32_t>(i);
                f.fpgaTimeS = 900.0 + 0.02 * static_cast<double>(i);
                f.flags = static_cast<uint8_t>(::FRCBananaSim::Recording::kFrameEnabled | ::FRCBananaSim::Recording::kFrameTest);
                f.values.assign(rec.schema.ChannelCount(), kNaN);
                f.values[7] = 12.1f;  // Battery.vbat
                f.values[8] = 42.0f;  // Battery.totalA
                f.values[9] = 2.0f;   // Pose.x
                f.values[10] = 3.0f;  // Pose.y
                f.values[14] = 0.5f;  // Pose.yaw
                rec.frames.push_back(f);
            }
            return rec;
        }

        Recording MakeSwerveRecording(bool steerCommanded, bool driveCommanded)
        {
            Recording rec;
            rec.label = "swerve_test";
            rec.schema.robotName = "TestBot";
            rec.schema.hasPose = true;
            MechanismChannels swerve{ "Swerve", "swerve", {} };
            for (const char* mod : { "FL", "FR", "BL", "BR" })
            {
                for (auto& c : MotorChannels(std::string(mod) + ".steer.")) swerve.channels.push_back(c);
                for (auto& c : MotorChannels(std::string(mod) + ".drive.")) swerve.channels.push_back(c);
            }
            swerve.channels.push_back({ "chassis.vx", "m/s" });
            swerve.channels.push_back({ "chassis.vy", "m/s" });
            swerve.channels.push_back({ "chassis.omega", "rad/s" });
            swerve.channels.push_back({ "gyroYaw", "rad" });
            rec.schema.mechanisms = {
                swerve,
                { "Battery", "battery", { { "vbat", "V" }, { "totalA", "A" } } }
            };
            rec.schema.hash = ::FRCBananaSim::Recording::ComputeSchemaHash(rec.schema);
            for (size_t i = 0; i < 50; ++i)
            {
                Frame f;
                f.seq = static_cast<uint32_t>(i);
                f.fpgaTimeS = 100.0 + 0.02 * static_cast<double>(i);
                f.values.assign(rec.schema.ChannelCount(), 0.0f);
                auto set = [&](const std::string& key, float v) {
                    f.values[static_cast<size_t>(rec.schema.ChannelIndex("Swerve", key))] = v;
                };
                for (const char* mod : { "FL", "FR", "BL", "BR" })
                {
                    set(std::string(mod) + ".steer.cmdMode", steerCommanded ? 2.0f : 0.0f);
                    set(std::string(mod) + ".steer.cmdDemand", steerCommanded ? 3.0f : 0.0f);
                    set(std::string(mod) + ".steer.appliedV", steerCommanded ? 2.8f : 0.0f);
                    set(std::string(mod) + ".steer.pos", 0.1f);
                    set(std::string(mod) + ".drive.cmdMode", driveCommanded ? 2.0f : 0.0f);
                    set(std::string(mod) + ".drive.cmdDemand", driveCommanded ? 6.0f : 0.0f);
                    set(std::string(mod) + ".drive.appliedV", driveCommanded ? 5.5f : 0.0f);
                    set(std::string(mod) + ".drive.vel", 20.0f);
                }
                set("chassis.vx", 1.5f);
                f.values[static_cast<size_t>(rec.schema.ChannelIndex("Battery", "vbat"))] = 11.9f;
                f.values[static_cast<size_t>(rec.schema.ChannelIndex("Battery", "totalA"))] = 80.0f;
                rec.frames.push_back(f);
            }
            return rec;
        }
    }

    void RunRecordingAdaptersTest(TestContext& ctx)
    {
        std::cout << "[RUN ] RecordingAdaptersTest\n";

        // Role table.
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("elevator") == LogTestType::Elevator);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("arm") == LogTestType::Arm);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("hood") == LogTestType::Arm);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("wrist") == LogTestType::Arm);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("turret") == LogTestType::Arm);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("four_bar") == LogTestType::Arm);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("flywheel") == LogTestType::Flywheel);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("shooter") == LogTestType::Flywheel);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("intake") == LogTestType::Intake);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("roller") == LogTestType::Intake);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("differential") == LogTestType::Differential);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("coupling") == LogTestType::Coupled);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("battery") == LogTestType::BatteryLoad);
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::TestTypeForRole("gripper") == LogTestType::Unknown);

        RobotSidecar sidecar;
        MechanismConfig elevator;
        elevator.name = "Elevator";
        elevator.role = "elevator";
        elevator.statorCurrentLimitA = 55.0;
        elevator.supplyCurrentLimitA = 35.0;
        sidecar.mechanisms.push_back(elevator);
        MechanismConfig shooter;
        shooter.name = "Shooter";
        shooter.role = "shooter";
        sidecar.mechanisms.push_back(shooter);

        // Closed-loop command + measured appliedV: Auto picks appliedV as-is.
        {
            Recording rec = MakeMechRecording("Elevator", "elevator", 50);
            for (auto& f : rec.frames)
            {
                f.values[0] = 3.25f;                       // appliedV (already sagged)
                f.values[1] = static_cast<float>(::FRCBananaSim::Recording::kCmdMotionMagic);
                f.values[2] = 1.10f;                       // position setpoint, m
                f.values[3] = 0.50f;
                f.values[4] = 0.20f;
                f.values[5] = 18.0f;
            }
            std::string warning;
            const auto bundle = ::FRCBananaSim::Recording::ToLegacyBundle(rec, "Elevator", sidecar, ::FRCBananaSim::Recording::ReplayInputPolicy::Auto, &warning);
            TEST_EXPECT_TRUE(ctx, bundle.testType == LogTestType::Elevator);
            TEST_EXPECT_EQ(ctx, bundle.subsystem, std::string("mechanisms.Elevator"));
            TEST_EXPECT_EQ(ctx, bundle.testId, std::string("test_label"));
            TEST_EXPECT_TRUE(ctx, warning.empty());
            TEST_EXPECT_EQ(ctx, bundle.samples.size(), size_t{ 50 });
            if (!bundle.samples.empty())
            {
                const auto& s = bundle.samples[10];
                TEST_EXPECT_NEAR(ctx, s.timestampS, 0.20, 1e-9); // Relative to first frame.
                TEST_EXPECT_TRUE(ctx, s.mechCmd.mode == Control::MotorControlMode::Voltage);
                TEST_EXPECT_NEAR(ctx, s.mechCmd.demand, 3.25, 1e-6); // As-is, no re-sag.
                TEST_EXPECT_NEAR(ctx, s.mechCmd.statorCurrentLimit, 55.0, 1e-9);
                TEST_EXPECT_NEAR(ctx, s.mechPosSI, 0.50, 1e-6);
                TEST_EXPECT_NEAR(ctx, s.mechCurrentA, 18.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, s.batteryVoltageV, 12.1, 1e-6);
                TEST_EXPECT_NEAR(ctx, s.totalCurrentA, 42.0, 1e-6); // Kept honest.
                TEST_EXPECT_NEAR(ctx, s.chassisX_m, 2.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, s.chassisYawRad, 0.5, 1e-6);
            }

            // Explicit Command on closed-loop data warns and passes mode through.
            const auto cmdBundle = ::FRCBananaSim::Recording::ToLegacyBundle(rec, "Elevator", sidecar,
                                                  ::FRCBananaSim::Recording::ReplayInputPolicy::Command, &warning);
            TEST_EXPECT_TRUE(ctx, warning.find("closed-loop") != std::string::npos);
            if (!cmdBundle.samples.empty())
            {
                TEST_EXPECT_TRUE(ctx, cmdBundle.samples[0].mechCmd.mode ==
                                          Control::MotorControlMode::PositionVoltage);
                TEST_EXPECT_NEAR(ctx, cmdBundle.samples[0].mechCmd.demand, 1.10, 1e-6);
            }
        }

        // Open-loop duty cycle with no appliedV data: Auto picks Command.
        {
            Recording rec = MakeMechRecording("Shooter", "flywheel", 50);
            for (auto& f : rec.frames)
            {
                f.values[0] = kNaN; // appliedV unknown
                f.values[1] = static_cast<float>(::FRCBananaSim::Recording::kCmdDutyCycle);
                f.values[2] = 0.75f;
                f.values[3] = 10.0f;
                f.values[4] = 300.0f;
                f.values[5] = 25.0f;
            }
            std::string warning;
            const auto bundle = ::FRCBananaSim::Recording::ToLegacyBundle(rec, "Shooter", sidecar, ::FRCBananaSim::Recording::ReplayInputPolicy::Auto, &warning);
            TEST_EXPECT_TRUE(ctx, bundle.testType == LogTestType::Flywheel); // Role "shooter".
            TEST_EXPECT_TRUE(ctx, warning.empty());
            if (!bundle.samples.empty())
            {
                TEST_EXPECT_TRUE(ctx, bundle.samples[0].mechCmd.mode ==
                                          Control::MotorControlMode::DutyCycle);
                TEST_EXPECT_NEAR(ctx, bundle.samples[0].mechCmd.demand, 0.75, 1e-6);
            }
            // Explicit AppliedVoltage with no data falls back with a warning.
            const auto fallback = ::FRCBananaSim::Recording::ToLegacyBundle(rec, "Shooter", sidecar,
                                                 ::FRCBananaSim::Recording::ReplayInputPolicy::AppliedVoltage, &warning);
            TEST_EXPECT_TRUE(ctx, warning.find("falling back") != std::string::npos);
            if (!fallback.samples.empty())
            {
                TEST_EXPECT_TRUE(ctx, fallback.samples[0].mechCmd.mode ==
                                          Control::MotorControlMode::DutyCycle);
            }
        }

        // Swerve sub-type inference.
        {
            std::string warning;
            const auto scrub = ::FRCBananaSim::Recording::ToLegacyBundle(MakeSwerveRecording(true, false), "Swerve", sidecar,
                                              ::FRCBananaSim::Recording::ReplayInputPolicy::Auto, &warning);
            TEST_EXPECT_TRUE(ctx, scrub.testType == LogTestType::SteerScrub);
            TEST_EXPECT_EQ(ctx, scrub.subsystem, std::string("swerve"));
            TEST_EXPECT_EQ(ctx, scrub.activeModuleMask, 0xFu);
            if (!scrub.samples.empty())
            {
                // Auto -> appliedV as Voltage demand.
                TEST_EXPECT_TRUE(ctx, scrub.samples[0].steerCmds[0].mode ==
                                          Control::MotorControlMode::Voltage);
                TEST_EXPECT_NEAR(ctx, scrub.samples[0].steerCmds[0].demand, 2.8, 1e-6);
                TEST_EXPECT_NEAR(ctx, scrub.samples[0].chassisVxMps, 1.5, 1e-6);
            }

            const auto coast = ::FRCBananaSim::Recording::ToLegacyBundle(MakeSwerveRecording(false, true), "Swerve", sidecar,
                                              ::FRCBananaSim::Recording::ReplayInputPolicy::Auto, &warning);
            TEST_EXPECT_TRUE(ctx, coast.testType == LogTestType::DriveCoast);
            if (!coast.samples.empty())
            {
                TEST_EXPECT_TRUE(ctx, coast.samples[0].driveCmds[0].neutralMode ==
                                          Control::NeutralMode::Coast);
            }

            const auto full = ::FRCBananaSim::Recording::ToLegacyBundle(MakeSwerveRecording(true, true), "Swerve", sidecar,
                                             ::FRCBananaSim::Recording::ReplayInputPolicy::Auto, &warning);
            TEST_EXPECT_TRUE(ctx, full.testType == LogTestType::FullSwerve);
        }

        // Differential two-axis projection.
        {
            Recording rec;
            rec.label = "wrist_diff";
            rec.schema.robotName = "TestBot";
            MechanismChannels diff{ "WristDiff", "differential", {} };
            for (auto& c : MotorChannels("A.")) diff.channels.push_back(c);
            for (auto& c : MotorChannels("B.")) diff.channels.push_back(c);
            rec.schema.mechanisms = {
                diff,
                { "Battery", "battery", { { "vbat", "V" }, { "totalA", "A" } } }
            };
            rec.schema.hash = ::FRCBananaSim::Recording::ComputeSchemaHash(rec.schema);
            MechanismConfig diffCfg;
            diffCfg.name = "WristDiff";
            diffCfg.role = "differential";
            diffCfg.statorCurrentLimits = { 30.0, 25.0 };
            RobotSidecar diffSidecar;
            diffSidecar.mechanisms.push_back(diffCfg);
            for (size_t i = 0; i < 10; ++i)
            {
                Frame f;
                f.seq = static_cast<uint32_t>(i);
                f.fpgaTimeS = 0.02 * static_cast<double>(i);
                f.values.assign(rec.schema.ChannelCount(), 0.0f);
                f.values[0] = 2.0f;   // A.appliedV
                f.values[3] = 0.3f;   // A.pos
                f.values[7] = -1.0f;  // B.appliedV
                f.values[10] = -0.2f; // B.pos
                rec.frames.push_back(f);
            }
            std::string warning;
            const auto bundle = ::FRCBananaSim::Recording::ToLegacyBundle(rec, "WristDiff", diffSidecar,
                                               ::FRCBananaSim::Recording::ReplayInputPolicy::Auto, &warning);
            TEST_EXPECT_TRUE(ctx, bundle.testType == LogTestType::Differential);
            if (!bundle.samples.empty())
            {
                TEST_EXPECT_NEAR(ctx, bundle.samples[0].mechCmd.demand, 2.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, bundle.samples[0].mechCmdB.demand, -1.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, bundle.samples[0].mechPosBSI, -0.2, 1e-6);
                TEST_EXPECT_NEAR(ctx, bundle.samples[0].mechCmd.statorCurrentLimit, 30.0, 1e-9);
                TEST_EXPECT_NEAR(ctx, bundle.samples[0].mechCmdB.statorCurrentLimit, 25.0, 1e-9);
            }
        }

        // Battery mechanism and unknown mechanism.
        {
            Recording rec = MakeMechRecording("Elevator", "elevator", 10);
            std::string warning;
            const auto battery = ::FRCBananaSim::Recording::ToLegacyBundle(rec, "Battery", sidecar, ::FRCBananaSim::Recording::ReplayInputPolicy::Auto, &warning);
            TEST_EXPECT_TRUE(ctx, battery.testType == LogTestType::BatteryLoad);
            TEST_EXPECT_EQ(ctx, battery.subsystem, std::string("electrical"));
            TEST_EXPECT_EQ(ctx, battery.samples.size(), size_t{ 10 });

            const auto missing = ::FRCBananaSim::Recording::ToLegacyBundle(rec, "Nope", sidecar, ::FRCBananaSim::Recording::ReplayInputPolicy::Auto, &warning);
            TEST_EXPECT_TRUE(ctx, missing.testType == LogTestType::Unknown);
            TEST_EXPECT_TRUE(ctx, missing.samples.empty());
            TEST_EXPECT_TRUE(ctx, warning.find("Nope") != std::string::npos);
        }
    }
}
