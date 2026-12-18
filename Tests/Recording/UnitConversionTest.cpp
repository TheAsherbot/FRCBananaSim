/**
 * @file UnitConversionTest.cpp
 * @brief Adapter schema unit tagging, desktop conversion math
 *        (rotations -> rad/m, velocity, setpoint), missing-drum/gear
 *        errors, and the mechanism-SI path staying untouched.
 */

#include "UnitConversionTest.h"
#include "TestFramework.h"
#include "Recording/FrameCodec.h"
#include "Recording/RecordingAdapters.h"
#include "Recording/UnitConversion.h"

#include <cmath>
#include <iostream>
#include <limits>

namespace FRCBananaSim::Tests
{
    namespace
    {
        using ::FRCBananaSim::Recording::ChannelDef;
        using ::FRCBananaSim::Recording::Frame;
        using ::FRCBananaSim::Recording::MechanismChannels;
        using ::FRCBananaSim::Recording::Recording;
        using Robot::Schema::MechanismConfig;
        using Robot::Schema::RobotSidecar;

        constexpr double kTwoPi = 6.283185307179586;
        const float kNaN = std::numeric_limits<float>::quiet_NaN();

        std::vector<ChannelDef> MotorChannels(const std::string& prefix, bool motorUnits)
        {
            const std::string kind = motorUnits
                ? ::FRCBananaSim::Recording::kUnitKindMotorRotations
                : ::FRCBananaSim::Recording::kUnitKindMechanismSI;
            return { { prefix + "appliedV", "V", ::FRCBananaSim::Recording::kUnitKindMechanismSI },
                     { prefix + "cmdMode", "mode", ::FRCBananaSim::Recording::kUnitKindMechanismSI },
                     { prefix + "cmdDemand", "demand", kind },
                     { prefix + "pos", motorUnits ? "motorRot" : "rad", kind },
                     { prefix + "vel", motorUnits ? "motorRot/s" : "rad/s", kind },
                     { prefix + "statorA", "A", ::FRCBananaSim::Recording::kUnitKindMechanismSI },
                     { prefix + "supplyA", "A", ::FRCBananaSim::Recording::kUnitKindMechanismSI } };
        }

        Recording MakeRecording(const std::string& name, const std::string& kind, bool motorUnits)
        {
            Recording rec;
            rec.label = "unit_test";
            rec.schema.robotName = "TestBot";
            rec.schema.mechanisms = { { name, kind, MotorChannels("", motorUnits) } };
            rec.schema.hash = ::FRCBananaSim::Recording::ComputeSchemaHash(rec.schema);
            Frame f;
            f.seq = 0;
            f.fpgaTimeS = 100.0;
            f.values.assign(rec.schema.ChannelCount(), kNaN);
            rec.frames.push_back(f);
            return rec;
        }

        void Set(Recording& rec, const std::string& mech, const std::string& key, float v)
        {
            rec.frames[0].values[static_cast<size_t>(rec.schema.ChannelIndex(mech, key))] = v;
        }

        float Get(const Recording& rec, const std::string& mech, const std::string& key)
        {
            return rec.frames[0].values[static_cast<size_t>(rec.schema.ChannelIndex(mech, key))];
        }
    }

    void RunUnitConversionTest(TestContext& ctx)
    {
        std::cout << "[RUN ] UnitConversionTest\n";
        using namespace ::FRCBananaSim::Recording;

        // --- Schema unit tagging survives JSON round-trip; absent = SI ---
        {
            Recording rec = MakeRecording("Elevator", "elevator", true);
            RecordingSchema parsed;
            std::string err;
            TEST_EXPECT_TRUE(ctx, ParseSchemaJson(SchemaToJson(rec.schema), parsed, &err));
            TEST_EXPECT_TRUE(ctx, HasMotorUnitChannels(parsed, "Elevator"));
            TEST_EXPECT_TRUE(ctx, parsed.mechanisms[0].channels[3].unitKind == kUnitKindMotorRotations);
            TEST_EXPECT_TRUE(ctx, parsed.mechanisms[0].channels[3].unit == "motorRot");

            RecordingSchema legacy;
            TEST_EXPECT_TRUE(ctx, ParseSchemaJson(
                R"({"robotName":"B","mechanisms":[{"name":"Arm","kind":"arm","channels":[{"key":"pos","unit":"rad"}]}]})",
                legacy, &err));
            TEST_EXPECT_FALSE(ctx, HasMotorUnitChannels(legacy));
            TEST_EXPECT_TRUE(ctx, legacy.mechanisms[0].channels[0].unitKind == kUnitKindMechanismSI);
        }

        // --- Rotary: rotations -> rad via sidecar gearRatio ---
        {
            Recording rec = MakeRecording("Arm", "arm", true);
            Set(rec, "Arm", "pos", 25.0f);       // 25 motor rot
            Set(rec, "Arm", "vel", 50.0f);       // 50 rot/s
            Set(rec, "Arm", "cmdMode", 4.0f);    // PositionVoltage
            Set(rec, "Arm", "cmdDemand", 12.5f); // motor-rot setpoint
            RobotSidecar sidecar;
            MechanismConfig mech;
            mech.name = "Arm"; mech.role = "arm"; mech.gearRatio = 25.0;
            sidecar.mechanisms.push_back(mech);

            auto out = ConvertMotorUnitsToSI(rec, sidecar);
            TEST_EXPECT_TRUE(ctx, out.Ok());
            TEST_EXPECT_NEAR(ctx, Get(out.recording, "Arm", "pos"), kTwoPi, 1e-5);
            TEST_EXPECT_NEAR(ctx, Get(out.recording, "Arm", "vel"), 2.0 * kTwoPi, 1e-4);
            TEST_EXPECT_NEAR(ctx, Get(out.recording, "Arm", "cmdDemand"), kTwoPi / 2.0, 1e-5);
            TEST_EXPECT_FALSE(ctx, HasMotorUnitChannels(out.recording.schema));
            TEST_EXPECT_TRUE(ctx, out.recording.schema.mechanisms[0].channels[3].unit == "rad");
            TEST_EXPECT_TRUE(ctx, !out.notes.empty());
            // Input untouched.
            TEST_EXPECT_NEAR(ctx, Get(rec, "Arm", "pos"), 25.0, 1e-6);
        }

        // --- Linear elevator: rotations -> m via gearRatio + drumRadius_m ---
        {
            Recording rec = MakeRecording("Elevator", "elevator", true);
            Set(rec, "Elevator", "pos", 9.0f);   // 9 motor rot, gear 9 => 1 mech rot
            Set(rec, "Elevator", "vel", 18.0f);
            Set(rec, "Elevator", "cmdMode", 2.0f);   // Voltage: demand untouched
            Set(rec, "Elevator", "cmdDemand", 6.0f);
            RobotSidecar sidecar;
            MechanismConfig mech;
            mech.name = "Elevator"; mech.role = "elevator";
            mech.gearRatio = 9.0; mech.drumRadiusM = 0.0254;
            sidecar.mechanisms.push_back(mech);

            auto out = ConvertMotorUnitsToSI(rec, sidecar);
            TEST_EXPECT_TRUE(ctx, out.Ok());
            TEST_EXPECT_NEAR(ctx, Get(out.recording, "Elevator", "pos"), kTwoPi * 0.0254, 1e-6);
            TEST_EXPECT_NEAR(ctx, Get(out.recording, "Elevator", "vel"), 2.0 * kTwoPi * 0.0254, 1e-6);
            TEST_EXPECT_NEAR(ctx, Get(out.recording, "Elevator", "cmdDemand"), 6.0, 1e-6);
            TEST_EXPECT_TRUE(ctx, out.recording.schema.mechanisms[0].channels[3].unit == "m");

            // Fit path sees meters, with the conversion labeled.
            std::string warning;
            auto bundle = ToLegacyBundle(rec, "Elevator", sidecar,
                                         ReplayInputPolicy::AppliedVoltage, &warning);
            TEST_EXPECT_TRUE(ctx, bundle.samples.size() == 1);
            TEST_EXPECT_NEAR(ctx, bundle.samples[0].mechPosSI, kTwoPi * 0.0254, 1e-6);
            TEST_EXPECT_TRUE(ctx, warning.find("converted:") != std::string::npos);
            TEST_EXPECT_TRUE(ctx, warning.find("drumRadius_m=0.0254") != std::string::npos);
        }

        // --- Missing drum: clear error, empty fit bundle, never assumed ---
        {
            Recording rec = MakeRecording("Elevator", "elevator", true);
            Set(rec, "Elevator", "pos", 9.0f);
            RobotSidecar sidecar;
            MechanismConfig mech;
            mech.name = "Elevator"; mech.role = "elevator"; mech.gearRatio = 9.0;
            mech.drumRadiusM = 0.0;
            sidecar.mechanisms.push_back(mech);

            auto out = ConvertMotorUnitsToSI(rec, sidecar);
            TEST_EXPECT_FALSE(ctx, out.Ok());
            TEST_EXPECT_TRUE(ctx, out.errors[0].find("drumRadius_m") != std::string::npos);
            TEST_EXPECT_TRUE(ctx, HasMotorUnitChannels(out.recording.schema)); // unconverted

            std::string warning;
            auto bundle = ToLegacyBundle(rec, "Elevator", sidecar,
                                         ReplayInputPolicy::AppliedVoltage, &warning);
            TEST_EXPECT_TRUE(ctx, bundle.samples.empty());
            TEST_EXPECT_TRUE(ctx, warning.find("drumRadius_m") != std::string::npos);
        }

        // --- Missing sidecar mechanism / bad gear: errors ---
        {
            Recording rec = MakeRecording("Arm", "arm", true);
            RobotSidecar empty;
            auto out = ConvertMotorUnitsToSI(rec, empty);
            TEST_EXPECT_FALSE(ctx, out.Ok());
            TEST_EXPECT_TRUE(ctx, out.errors[0].find("not in the sidecar") != std::string::npos);

            RobotSidecar sidecar;
            MechanismConfig mech;
            mech.name = "Arm"; mech.role = "arm"; mech.gearRatio = 0.0;
            sidecar.mechanisms.push_back(mech);
            out = ConvertMotorUnitsToSI(rec, sidecar);
            TEST_EXPECT_FALSE(ctx, out.Ok());
            TEST_EXPECT_TRUE(ctx, out.errors[0].find("gearRatio") != std::string::npos);
        }

        // --- Mechanism-SI path unchanged ---
        {
            Recording rec = MakeRecording("Arm", "arm", false);
            Set(rec, "Arm", "pos", 1.25f);
            RobotSidecar sidecar; // even with no sidecar entry: nothing to convert
            auto out = ConvertMotorUnitsToSI(rec, sidecar);
            TEST_EXPECT_TRUE(ctx, out.Ok());
            TEST_EXPECT_TRUE(ctx, out.notes.empty());
            TEST_EXPECT_NEAR(ctx, Get(out.recording, "Arm", "pos"), 1.25, 1e-6);
        }

        // --- Differential axes use gearRatios[0]/[1] ---
        {
            Recording rec;
            rec.schema.robotName = "TestBot";
            MechanismChannels diff{ "Wrist", "differential", {} };
            for (auto& c : MotorChannels("A.", true)) diff.channels.push_back(c);
            for (auto& c : MotorChannels("B.", true)) diff.channels.push_back(c);
            rec.schema.mechanisms = { diff };
            Frame f;
            f.values.assign(rec.schema.ChannelCount(), kNaN);
            rec.frames.push_back(f);
            Set(rec, "Wrist", "A.pos", 50.0f);
            Set(rec, "Wrist", "B.pos", 25.0f);
            RobotSidecar sidecar;
            MechanismConfig mech;
            mech.name = "Wrist"; mech.role = "differential";
            mech.gearRatios = { 50.0, 25.0 };
            sidecar.mechanisms.push_back(mech);
            auto out = ConvertMotorUnitsToSI(rec, sidecar);
            TEST_EXPECT_TRUE(ctx, out.Ok());
            TEST_EXPECT_NEAR(ctx, Get(out.recording, "Wrist", "A.pos"), kTwoPi, 1e-5);
            TEST_EXPECT_NEAR(ctx, Get(out.recording, "Wrist", "B.pos"), kTwoPi, 1e-5);
        }

        // --- Swerve motor units use sidecar steer/drive ratios ---
        {
            Recording rec;
            rec.schema.robotName = "TestBot";
            MechanismChannels swerve{ "Swerve", "swerve", {} };
            for (auto& c : MotorChannels("FL.steer.", true)) swerve.channels.push_back(c);
            for (auto& c : MotorChannels("FL.drive.", true)) swerve.channels.push_back(c);
            rec.schema.mechanisms = { swerve };
            Frame f;
            f.values.assign(rec.schema.ChannelCount(), kNaN);
            rec.frames.push_back(f);
            Set(rec, "Swerve", "FL.steer.pos", 26.0909f);
            Set(rec, "Swerve", "FL.drive.vel", 5.27f);
            RobotSidecar sidecar; // defaults: steer 26.0909, drive 5.27
            auto out = ConvertMotorUnitsToSI(rec, sidecar);
            TEST_EXPECT_TRUE(ctx, out.Ok());
            TEST_EXPECT_NEAR(ctx, Get(out.recording, "Swerve", "FL.steer.pos"), kTwoPi, 1e-4);
            TEST_EXPECT_NEAR(ctx, Get(out.recording, "Swerve", "FL.drive.vel"), kTwoPi, 1e-4);
        }
    }
}
