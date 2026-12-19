/**
 * @file RecordingStoreTest.cpp
 * @brief recording.json + frames.csv write/read round-trip, NaN cells,
 *        gaps/events persistence, and atomic-write leftovers.
 */

#include "RecordingStoreTest.h"
#include "TestFramework.h"
#include "Recording/FrameCodec.h"
#include "Recording/RecordingStore.h"

#include <cmath>
#include <filesystem>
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
        namespace fs = std::filesystem;

        Recording MakeRecording()
        {
            Recording rec;
            rec.label = "elevator_up_sweep";
            rec.source = "calibration";
            rec.robotDir = "C:/robots/Banana2027";
            rec.fieldPack = "2026-rebuilt";
            rec.recordedAtUtc = "2026-12-18T13:00:00Z";
            rec.active = { "Elevator" };
            rec.bundleVerified = true;
            rec.finalizedBy = "bundle";
            rec.clockOffsetS = 0.0123;
            rec.schema.robotName = "TestBot";
            rec.schema.bootId = 77;
            rec.schema.hasPose = true;
            rec.schema.limelights = { "limelight-front" };
            rec.schema.mechanisms = {
                { "Elevator", "elevator",
                  { { "appliedV", "V" }, { "cmdMode", "" }, { "cmdDemand", "V" },
                    { "pos", "m" }, { "vel", "m/s" }, { "statorA", "A" }, { "supplyA", "A" } } },
                { "Battery", "battery", { { "vbat", "V" }, { "totalA", "A" } } }
            };
            rec.schema.hash = ::FRCBananaSim::Recording::ComputeSchemaHash(rec.schema);

            const float nan = std::numeric_limits<float>::quiet_NaN();
            for (uint32_t i = 0; i < 5; ++i)
            {
                Frame f;
                f.seq = 10 + i;
                f.recordingId = 0x5A31;
                f.fpgaTimeS = 500.0 + 0.02 * i;
                f.matchTimeS = 100.0f - 0.02f * static_cast<float>(i);
                f.flags = static_cast<uint8_t>(::FRCBananaSim::Recording::kFrameEnabled | ::FRCBananaSim::Recording::kFrameTest);
                f.values.assign(rec.schema.ChannelCount(), 0.0f);
                f.values[0] = 1.5f + static_cast<float>(i);
                f.values[3] = 0.1f * static_cast<float>(i);
                f.values[5] = (i == 2) ? nan : 12.0f;   // Missing current mid-run.
                f.values[7] = 12.4f;
                f.values[9] = 1.0f + 0.5f * static_cast<float>(i); // Pose.x
                rec.frames.push_back(f);
            }
            rec.gaps = { { 13, 14, "dropped" } };
            rec.events = { { 500.04, "hit top" } };
            return rec;
        }
    }

    void RunRecordingStoreTest(TestContext& ctx)
    {
        std::cout << "[RUN ] RecordingStoreTest\n";
        const fs::path dir = fs::temp_directory_path() / "bananasim_recording_store_test";
        std::error_code ec;
        fs::remove_all(dir, ec);

        const Recording rec = MakeRecording();
        std::string err;
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::SaveRecording(dir.string(), rec, &err));
        TEST_EXPECT_TRUE(ctx, fs::exists(dir / "recording.json"));
        TEST_EXPECT_TRUE(ctx, fs::exists(dir / "frames.csv"));
        // Atomic writes leave no temp files behind.
        TEST_EXPECT_FALSE(ctx, fs::exists(dir / "recording.json.tmp"));
        TEST_EXPECT_FALSE(ctx, fs::exists(dir / "frames.csv.tmp"));

        Recording loaded;
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::LoadRecording(dir.string(), loaded, &err));
        TEST_EXPECT_EQ(ctx, loaded.label, rec.label);
        TEST_EXPECT_EQ(ctx, loaded.source, rec.source);
        TEST_EXPECT_EQ(ctx, loaded.robotDir, rec.robotDir);
        TEST_EXPECT_EQ(ctx, loaded.fieldPack, rec.fieldPack);
        TEST_EXPECT_EQ(ctx, loaded.recordedAtUtc, rec.recordedAtUtc);
        TEST_EXPECT_EQ(ctx, loaded.active.size(), size_t{ 1 });
        TEST_EXPECT_TRUE(ctx, loaded.bundleVerified);
        TEST_EXPECT_EQ(ctx, loaded.finalizedBy, std::string("bundle"));
        TEST_EXPECT_NEAR(ctx, loaded.clockOffsetS, 0.0123, 1e-12);
        TEST_EXPECT_EQ(ctx, loaded.schema.hash, rec.schema.hash);
        TEST_EXPECT_EQ(ctx, loaded.schema.bootId, 77u);
        TEST_EXPECT_EQ(ctx, loaded.frames.size(), rec.frames.size());
        TEST_EXPECT_EQ(ctx, loaded.gaps.size(), size_t{ 1 });
        if (!loaded.gaps.empty())
        {
            TEST_EXPECT_EQ(ctx, loaded.gaps[0].fromSeq, 13u);
            TEST_EXPECT_EQ(ctx, loaded.gaps[0].toSeq, 14u);
            TEST_EXPECT_EQ(ctx, loaded.gaps[0].reason, std::string("dropped"));
        }
        TEST_EXPECT_EQ(ctx, loaded.events.size(), size_t{ 1 });
        if (!loaded.events.empty())
        {
            TEST_EXPECT_NEAR(ctx, loaded.events[0].fpgaTimeS, 500.04, 1e-12);
            TEST_EXPECT_EQ(ctx, loaded.events[0].text, std::string("hit top"));
        }
        if (loaded.frames.size() == rec.frames.size())
        {
            const Frame& f = loaded.frames[2];
            TEST_EXPECT_EQ(ctx, f.seq, 12u);
            TEST_EXPECT_EQ(ctx, f.recordingId, 0x5A31u);
            TEST_EXPECT_NEAR(ctx, f.fpgaTimeS, 500.04, 1e-12);
            TEST_EXPECT_NEAR(ctx, f.matchTimeS, 99.96, 1e-4);
            TEST_EXPECT_EQ(ctx, f.flags, rec.frames[2].flags);
            TEST_EXPECT_NEAR(ctx, f.values[0], 3.5, 1e-6);
            TEST_EXPECT_TRUE(ctx, std::isnan(f.values[5])); // Empty cell round-trips as NaN.
            TEST_EXPECT_NEAR(ctx, f.values[9], 2.0, 1e-6);
        }

        // Overwriting an existing recording works (rename over target).
        Recording renamed = rec;
        renamed.label = "elevator_down_sweep";
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::SaveRecording(dir.string(), renamed, &err));
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::LoadRecording(dir.string(), loaded, &err));
        TEST_EXPECT_EQ(ctx, loaded.label, std::string("elevator_down_sweep"));

        // Missing directory fails closed.
        TEST_EXPECT_FALSE(ctx, ::FRCBananaSim::Recording::LoadRecording((dir / "does_not_exist").string(), loaded, &err));

        fs::remove_all(dir, ec);
    }
}
