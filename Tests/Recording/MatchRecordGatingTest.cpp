/**
 * @file MatchRecordGatingTest.cpp
 * @brief MatchRecordSession: records only while Record button AND robot alive;
 *        a gap > 1.0 s splits into a new `_partN` recording; gaps <= 1 s stay
 *        in the same file (back-filled, `paused`, or `dropped`); schema change
 *        splits; saved recordings round-trip through RecordingStore.
 */

#include "MatchRecordGatingTest.h"
#include "TestFramework.h"
#include "Recording/MatchRecordSession.h"
#include "Recording/RecordingStore.h"

#include <filesystem>
#include <iostream>
#include <vector>

namespace FRCBananaSim::Tests
{
    namespace
    {
        using namespace ::FRCBananaSim::Recording;
        namespace fs = std::filesystem;

        RecordingSchema MakeSchema(uint32_t hash, uint32_t boot)
        {
            RecordingSchema s;
            s.robotName = "MatchBot";
            s.hash = hash;
            s.bootId = boot;
            MechanismChannels bat;
            bat.name = "Battery";
            bat.kind = "battery";
            bat.channels = { { "vbat", "V" }, { "totalA", "A" } };
            s.mechanisms.push_back(bat);
            return s;
        }

        /// 50 Hz robot stream; desktop time == robot FPGA time.
        struct FakeRobot
        {
            uint32_t seq = 100;
            double t = 10.0;
            size_t channels = 2;

            Frame Next()
            {
                Frame f;
                f.seq = seq++;
                f.fpgaTimeS = t;
                f.matchTimeS = 135.0f;
                f.flags = kFrameEnabled | kFrameTeleop;
                f.values.assign(channels, 12.3f);
                t += 0.02;
                return f;
            }
        };

        /// Run `ticks` 50 Hz ticks, delivering each produced frame unless `deliver` is false.
        void Run(MatchRecordSession& s, FakeRobot& r, int ticks, bool button, bool alive,
                 bool deliver = true, const MatchContext& match = {})
        {
            for (int i = 0; i < ticks; ++i)
            {
                Frame f = r.Next();
                std::vector<Frame> frames;
                if (deliver) frames.push_back(f);
                s.Update(f.fpgaTimeS, button, alive, frames, match);
            }
        }

        size_t CountGaps(const ::FRCBananaSim::Recording::Recording& rec, const std::string& reason)
        {
            size_t n = 0;
            for (const auto& g : rec.gaps) if (g.reason == reason) ++n;
            return n;
        }

        void TestGate(TestContext& ctx)
        {
            MatchRecordSession s;
            s.SetSchema(MakeSchema(0xAAAA, 1));
            s.SetUtcNowOverride("20261219_130000Z");
            FakeRobot r;

            Run(s, r, 50, /*button*/ false, /*alive*/ true);
            TEST_EXPECT_FALSE(ctx, s.HasOpenRecording());
            Run(s, r, 50, /*button*/ true, /*alive*/ false);
            TEST_EXPECT_FALSE(ctx, s.HasOpenRecording());
            TEST_EXPECT_FALSE(ctx, s.IsGateOpen());

            Run(s, r, 50, true, true);
            TEST_EXPECT_TRUE(ctx, s.IsGateOpen());
            TEST_EXPECT_TRUE(ctx, s.HasOpenRecording());
            TEST_EXPECT_EQ(ctx, s.Current().frames.size(), static_cast<size_t>(50));
            TEST_EXPECT_EQ(ctx, s.Current().source, std::string("match"));
            TEST_EXPECT_EQ(ctx, s.CurrentFolderName(), std::string("practice_20261219_130000Z"));

            FinishedMatchRecording done;
            TEST_EXPECT_FALSE(ctx, s.TakeFinished(done));
        }

        void TestLongGapSplits(TestContext& ctx)
        {
            MatchRecordSession s;
            s.SetSchema(MakeSchema(0xAAAA, 1));
            s.SetUtcNowOverride("20261219_130000Z");
            FakeRobot r;
            MatchContext m;
            m.event = "TXCMP";
            m.matchType = "Qualification";
            m.matchNumber = 12;

            Run(s, r, 50, true, true, true, m);
            // Robot code stops (no frames) for 1.2 s: wall-time split.
            Run(s, r, 60, true, true, /*deliver*/ false, m);
            TEST_EXPECT_FALSE(ctx, s.HasOpenRecording());
            FinishedMatchRecording done;
            TEST_EXPECT_TRUE(ctx, s.TakeFinished(done));
            TEST_EXPECT_EQ(ctx, done.folderName, std::string("TXCMP_Q12_20261219_130000Z"));
            TEST_EXPECT_EQ(ctx, done.recording.frames.size(), static_cast<size_t>(50));
            TEST_EXPECT_EQ(ctx, done.recording.finalizedBy, std::string("match-gap"));

            Run(s, r, 20, true, true, true, m);
            TEST_EXPECT_TRUE(ctx, s.HasOpenRecording());
            TEST_EXPECT_EQ(ctx, s.CurrentFolderName(), std::string("TXCMP_Q12_20261219_130000Z_part2"));

            // Record toggled off for 1.5 s while frames keep flowing: split.
            Run(s, r, 75, /*button*/ false, true, true, m);
            TEST_EXPECT_FALSE(ctx, s.HasOpenRecording());
            TEST_EXPECT_TRUE(ctx, s.TakeFinished(done));
            TEST_EXPECT_EQ(ctx, done.recording.frames.size(), static_cast<size_t>(20));
            TEST_EXPECT_EQ(ctx, CountGaps(done.recording, "paused"), static_cast<size_t>(0)); // trailing pause is not a gap
            Run(s, r, 10, true, true, true, m);
            TEST_EXPECT_EQ(ctx, s.CurrentFolderName(), std::string("TXCMP_Q12_20261219_130000Z_part3"));
        }

        void TestShortGapsStay(TestContext& ctx)
        {
            MatchRecordSession s;
            s.SetSchema(MakeSchema(0xAAAA, 1));
            FakeRobot r;

            Run(s, r, 50, true, true);
            // Record off for 0.5 s while frames flow -> `paused`, same file.
            Run(s, r, 25, false, true);
            TEST_EXPECT_TRUE(ctx, s.HasOpenRecording());
            Run(s, r, 25, true, true);
            TEST_EXPECT_TRUE(ctx, s.HasOpenRecording());
            TEST_EXPECT_EQ(ctx, s.Current().frames.size(), static_cast<size_t>(75));
            TEST_EXPECT_EQ(ctx, CountGaps(s.Current(), "paused"), static_cast<size_t>(1));
            TEST_EXPECT_TRUE(ctx, s.TakeBackfillRequests().empty()); // paused spans are never back-filled

            // Wi-Fi blip: 10 frames lost (0.2 s), then recovered by backfill.
            std::vector<Frame> lost;
            for (int i = 0; i < 10; ++i)
            {
                Frame f = r.Next();
                lost.push_back(f);
                s.Update(f.fpgaTimeS, true, true, {}, {});
            }
            Run(s, r, 1, true, true);
            auto reqs = s.TakeBackfillRequests();
            TEST_EXPECT_EQ(ctx, reqs.size(), static_cast<size_t>(1));
            if (!reqs.empty())
            {
                TEST_EXPECT_EQ(ctx, reqs[0].first, lost.front().seq);
                TEST_EXPECT_EQ(ctx, reqs[0].second, lost.back().seq);
            }
            TEST_EXPECT_EQ(ctx, s.PendingBackfillSeqCount(), static_cast<size_t>(10));
            // Backfill arrives out of order mixed with a live frame.
            std::vector<Frame> batch(lost.rbegin(), lost.rend());
            Frame live = r.Next();
            batch.push_back(live);
            s.Update(live.fpgaTimeS, true, true, batch, {});
            TEST_EXPECT_EQ(ctx, s.PendingBackfillSeqCount(), static_cast<size_t>(0));
            TEST_EXPECT_EQ(ctx, s.Current().frames.size(), static_cast<size_t>(75 + 10 + 2));
            bool sorted = true;
            for (size_t i = 1; i < s.Current().frames.size(); ++i)
                if (s.Current().frames[i].seq <= s.Current().frames[i - 1].seq) sorted = false;
            TEST_EXPECT_TRUE(ctx, sorted);

            // Unrecoverable blip: 5 frames lost, backfill never comes -> `dropped`.
            for (int i = 0; i < 5; ++i)
            {
                Frame f = r.Next();
                s.Update(f.fpgaTimeS, true, true, {}, {});
            }
            Run(s, r, 100, true, true); // 2 s of live frames; backfill times out at 1.5 s
            TEST_EXPECT_TRUE(ctx, s.HasOpenRecording());
            TEST_EXPECT_EQ(ctx, CountGaps(s.Current(), "dropped"), static_cast<size_t>(1));
            TEST_EXPECT_EQ(ctx, s.PendingBackfillSeqCount(), static_cast<size_t>(0));
            TEST_EXPECT_TRUE(ctx, s.TakeBackfillRequests().size() >= static_cast<size_t>(2)); // initial + retries

            FinishedMatchRecording done;
            TEST_EXPECT_FALSE(ctx, s.TakeFinished(done));
        }

        void TestSchemaChangeAndFpgaJump(TestContext& ctx)
        {
            MatchRecordSession s;
            s.SetSchema(MakeSchema(0xAAAA, 1));
            s.SetUtcNowOverride("20261219_130000Z");
            FakeRobot r;
            Run(s, r, 20, true, true);
            s.SetSchema(MakeSchema(0xAAAA, 2)); // robot code restarted (new boot id)
            TEST_EXPECT_FALSE(ctx, s.HasOpenRecording());
            FinishedMatchRecording done;
            TEST_EXPECT_TRUE(ctx, s.TakeFinished(done));
            TEST_EXPECT_EQ(ctx, done.recording.finalizedBy, std::string("schema-change"));

            r.seq = 0;
            Run(s, r, 20, true, true);
            TEST_EXPECT_EQ(ctx, s.CurrentPart(), 2);
            // Robot sample time jumps 2 s between consecutive delivered frames.
            r.t += 2.0;
            Frame f = r.Next();
            s.Update(f.fpgaTimeS - 1.9, true, true, { f }, {}); // arrives promptly in wall time
            TEST_EXPECT_TRUE(ctx, s.TakeFinished(done));
            TEST_EXPECT_EQ(ctx, done.recording.frames.size(), static_cast<size_t>(20));
            TEST_EXPECT_TRUE(ctx, s.HasOpenRecording());
            TEST_EXPECT_EQ(ctx, s.Current().frames.size(), static_cast<size_t>(1));

            // Frames from a mismatched schema width are never mixed in.
            Frame bad = r.Next();
            bad.values.resize(7);
            s.Update(bad.fpgaTimeS - 1.9, true, true, { bad }, {});
            TEST_EXPECT_EQ(ctx, s.Current().frames.size(), static_cast<size_t>(1));
        }

        void TestSaveRoundTrip(TestContext& ctx)
        {
            MatchRecordSession s;
            s.SetSchema(MakeSchema(0xBEEF, 7));
            s.SetRecordingMeta("C:/robots/MatchBot", "2026-rebuilt");
            s.SetClockOffset(0.25);
            FakeRobot r;
            Run(s, r, 30, true, true);
            s.AddEvents({ { r.t - 0.1, "auto start" }, { 1.0, "too early" } });
            s.FinalizeNow("user-stop");
            FinishedMatchRecording done;
            TEST_EXPECT_TRUE(ctx, s.TakeFinished(done));
            TEST_EXPECT_EQ(ctx, done.recording.events.size(), static_cast<size_t>(1));

            const fs::path dir = fs::temp_directory_path() / "bananasim_match_record_test" / done.folderName;
            std::error_code ec;
            fs::remove_all(dir.parent_path(), ec);
            std::string err;
            TEST_EXPECT_TRUE(ctx, SaveRecording(dir.string(), done.recording, &err));
            ::FRCBananaSim::Recording::Recording loaded;
            TEST_EXPECT_TRUE(ctx, LoadRecording(dir.string(), loaded, &err));
            TEST_EXPECT_EQ(ctx, loaded.source, std::string("match"));
            TEST_EXPECT_EQ(ctx, loaded.frames.size(), static_cast<size_t>(30));
            TEST_EXPECT_EQ(ctx, loaded.fieldPack, std::string("2026-rebuilt"));
            TEST_EXPECT_NEAR(ctx, loaded.clockOffsetS, 0.25, 1e-9);
            TEST_EXPECT_EQ(ctx, loaded.finalizedBy, std::string("user-stop"));
            fs::remove_all(dir.parent_path(), ec);
        }
    } // namespace

    void RunMatchRecordGatingTest(TestContext& ctx)
    {
        std::cout << "[MatchRecordGatingTest] gating, segmentation, backfill, save\n";
        TestGate(ctx);
        TestLongGapSplits(ctx);
        TestShortGapsStay(ctx);
        TestSchemaChangeAndFpgaJump(ctx);
        TestSaveRoundTrip(ctx);
    }
}
