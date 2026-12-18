/**
 * @file ClockAlignmentTest.cpp
 * @brief Pose/botpose samples interpolate to frame sample-time; arrival-time
 *        jitter does not move the aligned pose.
 */

#include "ClockAlignmentTest.h"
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

        // Pose.x moves at exactly 2 m/s in FPGA time; frames every 20 ms
        // starting at t=1000. Pose samples are NaN except every 5th frame
        // (100 ms pose rate), like a botpose channel.
        Recording MakeRecording()
        {
            Recording rec;
            rec.schema.robotName = "TestBot";
            rec.schema.hasPose = true;
            rec.schema.mechanisms = {
                { "Elevator", "elevator", { { "pos", "m" } } }
            };
            rec.schema.hash = ::FRCBananaSim::Recording::ComputeSchemaHash(rec.schema);
            const float nan = std::numeric_limits<float>::quiet_NaN();
            const int poseX = rec.schema.ChannelIndex("Pose", "x");
            const int poseYaw = rec.schema.ChannelIndex("Pose", "yaw");
            for (size_t i = 0; i <= 50; ++i)
            {
                Frame f;
                f.seq = static_cast<uint32_t>(i);
                f.fpgaTimeS = 1000.0 + 0.02 * static_cast<double>(i);
                f.values.assign(rec.schema.ChannelCount(), nan);
                f.values[0] = static_cast<float>(0.01 * static_cast<double>(i));
                if (i % 5 == 0)
                {
                    f.values[static_cast<size_t>(poseX)] =
                        static_cast<float>(2.0 * (f.fpgaTimeS - 1000.0));
                    f.values[static_cast<size_t>(poseYaw)] = 0.25f;
                }
                rec.frames.push_back(f);
            }
            return rec;
        }
    }

    void RunClockAlignmentTest(TestContext& ctx)
    {
        std::cout << "[RUN ] ClockAlignmentTest\n";
        const Recording rec = MakeRecording();
        const int poseX = rec.schema.ChannelIndex("Pose", "x");

        // Exact sample time returns the sample.
        TEST_EXPECT_NEAR(ctx, ::FRCBananaSim::Recording::InterpolateChannel(rec, poseX, 1000.20), 0.40, 1e-6);
        // Between pose samples (NaN frames in between): linear interpolation
        // to the requested FPGA time, not a snap to the nearest sample.
        TEST_EXPECT_NEAR(ctx, ::FRCBananaSim::Recording::InterpolateChannel(rec, poseX, 1000.25), 0.50, 1e-6);
        TEST_EXPECT_NEAR(ctx, ::FRCBananaSim::Recording::InterpolateChannel(rec, poseX, 1000.23), 0.46, 1e-6);
        // Clamps outside the finite range.
        TEST_EXPECT_NEAR(ctx, ::FRCBananaSim::Recording::InterpolateChannel(rec, poseX, 999.0), 0.0, 1e-6);
        TEST_EXPECT_NEAR(ctx, ::FRCBananaSim::Recording::InterpolateChannel(rec, poseX, 1002.0), 2.0, 1e-6);
        // Dense channel interpolates between adjacent frames.
        TEST_EXPECT_NEAR(ctx, ::FRCBananaSim::Recording::InterpolateChannel(rec, 0, 1000.03), 0.015, 1e-6);
        // Invalid channel / all-NaN channel returns NaN.
        TEST_EXPECT_TRUE(ctx, std::isnan(::FRCBananaSim::Recording::InterpolateChannel(rec, -1, 1000.0)));
        const int poseZ = rec.schema.ChannelIndex("Pose", "z");
        TEST_EXPECT_TRUE(ctx, std::isnan(::FRCBananaSim::Recording::InterpolateChannel(rec, poseZ, 1000.5)));

        // Arrival jitter does not move the aligned pose: the same samples
        // stamped by capture (FPGA) time align identically no matter when
        // they arrived, because alignment never uses arrival time. Simulate
        // by aligning at a frame's sample time from a recording whose frame
        // grid is offset (different arrival/batching) but whose pose samples
        // carry the same capture timestamps.
        {
            Recording shifted = MakeRecording();
            // Drop the first 3 frames (late join / jittered batching); the
            // surviving pose samples keep their capture timestamps.
            shifted.frames.erase(shifted.frames.begin(), shifted.frames.begin() + 3);
            TEST_EXPECT_NEAR(ctx, ::FRCBananaSim::Recording::InterpolateChannel(shifted, poseX, 1000.25), 0.50, 1e-6);
            TEST_EXPECT_NEAR(ctx, ::FRCBananaSim::Recording::InterpolateChannel(shifted, poseX, 1000.43), 0.86, 1e-6);
        }

        // Pose helper.
        std::array<double, 6> pose{};
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::InterpolatePose(rec, 1000.25, pose));
        TEST_EXPECT_NEAR(ctx, pose[0], 0.50, 1e-6);  // x
        TEST_EXPECT_TRUE(ctx, std::isnan(pose[2]));  // z never sampled
        TEST_EXPECT_NEAR(ctx, pose[5], 0.25, 1e-6);  // yaw

        Recording noPose = rec;
        noPose.schema.hasPose = false;
        TEST_EXPECT_FALSE(ctx, ::FRCBananaSim::Recording::InterpolatePose(noPose, 1000.25, pose));
    }
}
