/**
 * @file FitGateTest.cpp
 * @brief Unexcited, saturated, and gapped recordings are flagged; a clean
 *        recording passes.
 */

#include "FitGateTest.h"
#include "TestFramework.h"
#include "Recording/FitGates.h"
#include "Recording/FrameCodec.h"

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

        // Elevator quasistatic ramp: appliedV 0->6 V, pos 0->1 m over 5 s.
        Recording MakeCleanRecording()
        {
            Recording rec;
            rec.label = "elevator_ramp";
            rec.schema.robotName = "TestBot";
            rec.schema.mechanisms = {
                { "Elevator", "elevator",
                  { { "appliedV", "V" }, { "cmdMode", "" }, { "cmdDemand", "V" },
                    { "pos", "m" }, { "vel", "m/s" }, { "statorA", "A" }, { "supplyA", "A" } } },
                { "Battery", "battery", { { "vbat", "V" }, { "totalA", "A" } } }
            };
            rec.schema.hash = ::FRCBananaSim::Recording::ComputeSchemaHash(rec.schema);
            for (size_t i = 0; i < 250; ++i)
            {
                const double frac = static_cast<double>(i) / 249.0;
                Frame f;
                f.seq = static_cast<uint32_t>(i);
                f.fpgaTimeS = 100.0 + 0.02 * static_cast<double>(i);
                f.values.assign(rec.schema.ChannelCount(), 0.0f);
                f.values[0] = static_cast<float>(6.0 * frac);       // appliedV
                f.values[1] = 2.0f;                                 // cmdMode Voltage
                f.values[2] = f.values[0];
                f.values[3] = static_cast<float>(frac);             // pos, m
                f.values[4] = 0.2f;                                 // vel, m/s
                f.values[5] = static_cast<float>(5.0 + 10.0 * frac); // statorA
                f.values[7] = 12.3f;
                f.values[8] = 30.0f;
                rec.frames.push_back(f);
            }
            return rec;
        }

        bool HasReasonContaining(const ::FRCBananaSim::Recording::FitGateResult& result, const std::string& needle)
        {
            for (const auto& r : result.reasons)
            {
                if (r.find(needle) != std::string::npos) return true;
            }
            return false;
        }
    }

    void RunFitGateTest(TestContext& ctx)
    {
        std::cout << "[RUN ] FitGateTest\n";

        // Clean recording passes with no reasons.
        {
            const auto result = ::FRCBananaSim::Recording::EvaluateFitGates(MakeCleanRecording(), "Elevator");
            TEST_EXPECT_TRUE(ctx, result.pass);
            TEST_EXPECT_TRUE(ctx, result.reasons.empty());
        }

        // Unexcited: nothing moved, nothing driven.
        {
            Recording rec = MakeCleanRecording();
            for (auto& f : rec.frames)
            {
                f.values[0] = 0.0f;
                f.values[2] = 0.0f;
                f.values[3] = 0.5f;
                f.values[4] = 0.0f;
            }
            const auto result = ::FRCBananaSim::Recording::EvaluateFitGates(rec, "Elevator");
            TEST_EXPECT_FALSE(ctx, result.pass);
            TEST_EXPECT_TRUE(ctx, HasReasonContaining(result, "excitation"));
        }

        // Saturated: pinned at bus voltage the whole run.
        {
            Recording rec = MakeCleanRecording();
            for (size_t i = 0; i < rec.frames.size(); ++i)
            {
                // Small ramp at the start so excitation passes, then pinned.
                rec.frames[i].values[0] = i < 10 ? static_cast<float>(i) : 12.0f;
                rec.frames[i].values[2] = rec.frames[i].values[0];
            }
            const auto result = ::FRCBananaSim::Recording::EvaluateFitGates(rec, "Elevator");
            TEST_EXPECT_FALSE(ctx, result.pass);
            TEST_EXPECT_TRUE(ctx, HasReasonContaining(result, "saturated"));
        }

        // Gapped: a 100-frame dropped span inside the recording.
        {
            Recording rec = MakeCleanRecording();
            rec.gaps = { { 50, 149, "dropped" } };
            const auto result = ::FRCBananaSim::Recording::EvaluateFitGates(rec, "Elevator");
            TEST_EXPECT_FALSE(ctx, result.pass);
            TEST_EXPECT_TRUE(ctx, HasReasonContaining(result, "gap"));
        }

        // Timestamp jump (unrecorded pause).
        {
            Recording rec = MakeCleanRecording();
            for (size_t i = 125; i < rec.frames.size(); ++i) rec.frames[i].fpgaTimeS += 2.0;
            const auto result = ::FRCBananaSim::Recording::EvaluateFitGates(rec, "Elevator");
            TEST_EXPECT_FALSE(ctx, result.pass);
            TEST_EXPECT_TRUE(ctx, HasReasonContaining(result, "timestamp jump"));
        }

        // Mostly-NaN position.
        {
            Recording rec = MakeCleanRecording();
            const float nan = std::numeric_limits<float>::quiet_NaN();
            for (size_t i = 0; i < rec.frames.size(); ++i)
            {
                if (i % 2 == 0) rec.frames[i].values[3] = nan;
            }
            const auto result = ::FRCBananaSim::Recording::EvaluateFitGates(rec, "Elevator");
            TEST_EXPECT_FALSE(ctx, result.pass);
            TEST_EXPECT_TRUE(ctx, HasReasonContaining(result, "NaN"));
        }

        // Too short, and unknown mechanism.
        {
            Recording rec = MakeCleanRecording();
            rec.frames.resize(5);
            TEST_EXPECT_FALSE(ctx, ::FRCBananaSim::Recording::EvaluateFitGates(rec, "Elevator").pass);
            const auto missing = ::FRCBananaSim::Recording::EvaluateFitGates(MakeCleanRecording(), "Nope");
            TEST_EXPECT_FALSE(ctx, missing.pass);
            TEST_EXPECT_TRUE(ctx, HasReasonContaining(missing, "not in the recording schema"));
        }

        // Battery gate: flat total current is unexcited for a battery fit.
        {
            const auto result = ::FRCBananaSim::Recording::EvaluateFitGates(MakeCleanRecording(), "Battery");
            TEST_EXPECT_FALSE(ctx, result.pass);
            TEST_EXPECT_TRUE(ctx, HasReasonContaining(result, "battery excitation"));
        }
    }
}
