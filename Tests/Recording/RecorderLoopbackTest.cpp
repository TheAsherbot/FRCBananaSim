#include "RecorderLoopbackTest.h"

#include "Calibration/BananaSimStreamClient.h"
#include "Calibration/ChunkTransfer.h"
#include "Calibration/Sha256.h"
#include "Recording/FrameCodec.h"

#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace FRCBananaSim::Tests
{
    namespace
    {
        using namespace FRCBananaSim::Calibration;
        namespace Rec = FRCBananaSim::Recording;

        struct FakeTransport final : BananaSimStreamClient::ITransport
        {
            std::vector<std::string> requests;
            bool PublishRequest(const std::string& json) override
            {
                requests.push_back(json);
                return true;
            }
            bool IsConnected() const override { return true; }
        };

        Rec::RecordingSchema MakeSchema(uint32_t bootId)
        {
            Rec::RecordingSchema schema;
            schema.robotName = "TestBot";
            schema.bootId = bootId;
            schema.hasPose = false;
            schema.limelights = {"limelight"};
            Rec::MechanismChannels elevator;
            elevator.name = "Elevator";
            elevator.kind = "elevator";
            elevator.channels = {{"appliedV", "V"}, {"cmdMode", ""},
                                 {"cmdDemand", "V"}, {"pos", "m"},
                                 {"vel", "m/s"}, {"statorA", "A"},
                                 {"supplyA", "A"}};
            Rec::MechanismChannels battery;
            battery.name = "Battery";
            battery.kind = "battery";
            battery.channels = {{"vbat", "V"}, {"totalA", "A"}};
            schema.mechanisms = {elevator, battery};
            schema.hash = Rec::ComputeSchemaHash(schema);
            return schema;
        }

        std::string StateJson(uint64_t alive, const char* recState, uint32_t recId,
                              const std::string& label, uint32_t firstSeq,
                              uint32_t lastSeq, bool bundleAvailable = false)
        {
            return std::string("{\"aliveCounter\":") + std::to_string(alive) +
                   ",\"mode\":\"test\",\"enabled\":true,"
                   "\"fms\":{\"connected\":false,\"event\":\"\",\"matchType\":\"\","
                   "\"matchNum\":0,\"alliance\":\"\"},"
                   "\"recording\":{\"state\":\"" + recState +
                   "\",\"id\":" + std::to_string(recId) +
                   ",\"label\":\"" + label +
                   "\",\"active\":[\"Elevator\"],\"firstSeq\":" +
                   std::to_string(firstSeq) +
                   ",\"lastSeq\":" + std::to_string(lastSeq) +
                   ",\"bundleAvailable\":" + (bundleAvailable ? "true" : "false") +
                   ",\"bundleAcked\":false,\"events\":[]},"
                   "\"bufferFirstSeq\":" + std::to_string(firstSeq) +
                   ",\"softLimitFlags\":[]}";
        }

        Rec::Frame MakeFrame(const Rec::RecordingSchema& schema, uint32_t seq,
                             uint32_t recId, double fpgaTimeS)
        {
            Rec::Frame f;
            f.seq = seq;
            f.recordingId = recId;
            f.fpgaTimeS = fpgaTimeS;
            f.matchTimeS = 0.0f;
            f.flags = Rec::kFrameEnabled | Rec::kFrameTest;
            f.values.assign(schema.ChannelCount(), 0.0f);
            f.values[0] = 4.0f;  // Elevator.appliedV
            f.values[3] = 0.01f * static_cast<float>(seq - 100); // pos
            f.values[7] = 12.4f; // Battery.vbat
            return f;
        }

        void WriteU32LE(std::string& out, uint32_t v)
        {
            out.push_back(static_cast<char>(v & 0xFFu));
            out.push_back(static_cast<char>((v >> 8) & 0xFFu));
            out.push_back(static_cast<char>((v >> 16) & 0xFFu));
            out.push_back(static_cast<char>((v >> 24) & 0xFFu));
        }
    } // namespace

    void RunRecorderLoopbackTest(TestContext& ctx)
    {
        const auto schema = MakeSchema(0x1234);
        const uint32_t recId = (0x1234u << 16) | 1u;

        BananaSimStreamClient client("LoopbackTest");
        auto transport = std::make_unique<FakeTransport>();
        FakeTransport* fake = transport.get();
        client.AttachTransport(std::move(transport));

        double fakeNow = 1000.0;
        client.SetNowFnForTest([&fakeNow] { return fakeNow; });

        std::vector<Rec::Recording> started;
        std::vector<Rec::Recording> finished;
        client.SetCallbacks(
            [&started](const Rec::Recording& r) { started.push_back(r); },
            [&finished](const Rec::Recording& r) { finished.push_back(r); });

        client.InjectProtocolVersion("3.0.0");
        client.InjectSchemaJson(Rec::SchemaToJson(schema));
        TEST_EXPECT_TRUE(ctx, client.HasSchema());
        TEST_EXPECT_EQ(ctx, client.GetSchema().hash, schema.hash);
        TEST_EXPECT_EQ(ctx, client.GetSchema().bootId, 0x1234u);

        client.InjectStateJson(StateJson(1, "IDLE", 0, "", 0, 0));
        client.Poll();
        TEST_EXPECT_TRUE(ctx, client.IsRobotAlive());
        fakeNow += 0.6; // aliveCounter stalls past the 0.5 s window
        TEST_EXPECT_FALSE(ctx, client.IsRobotAlive());
        fakeNow -= 0.6;

        // Test-enable edge opens a recording.
        client.InjectStateJson(StateJson(2, "RECORDING", recId, "elevator_sweep", 100, 100));
        TEST_EXPECT_EQ(ctx, started.size(), size_t{1});
        TEST_EXPECT_TRUE(ctx, started[0].label == "elevator_sweep");
        TEST_EXPECT_TRUE(ctx, client.HasLiveRecording());

        // Stream seq 100..109 with 104-105 dropped.
        std::vector<Rec::Frame> allFrames;
        std::vector<Rec::Frame> liveFrames;
        for (uint32_t seq = 100; seq <= 109; ++seq)
        {
            Rec::Frame f = MakeFrame(schema, seq, recId, 50.0 + (seq - 100) * 0.02);
            allFrames.push_back(f);
            if (seq != 104 && seq != 105) liveFrames.push_back(f);
        }
        const auto liveBytes = Rec::EncodeFrames(schema, liveFrames);
        client.InjectFramesRaw(liveBytes.data(), liveBytes.size());
        TEST_EXPECT_EQ(ctx, client.DrainFrames().size(), size_t{8});
        const auto gaps = client.GetCurrentGaps();
        TEST_EXPECT_EQ(ctx, gaps.size(), size_t{1});
        if (gaps.size() == 1)
        {
            TEST_EXPECT_EQ(ctx, gaps[0].fromSeq, 104u);
            TEST_EXPECT_EQ(ctx, gaps[0].toSeq, 105u);
        }

        // Schema-hash rejection: a batch under another hash is dropped whole.
        auto staleSchema = schema;
        staleSchema.hash = schema.hash + 1;
        const auto staleBytes = Rec::EncodeFrames(
            staleSchema, {MakeFrame(staleSchema, 110, recId, 50.2)});
        client.InjectFramesRaw(staleBytes.data(), staleBytes.size());
        TEST_EXPECT_EQ(ctx, client.GetRejectedFrameBatchCount(), uint64_t{1});
        TEST_EXPECT_TRUE(ctx, client.DrainFrames().empty());

        // Disable edge: READY finalizes from live frames, unverified.
        client.InjectStateJson(StateJson(3, "READY", recId, "elevator_sweep", 100, 109, true));
        TEST_EXPECT_EQ(ctx, finished.size(), size_t{1});
        TEST_EXPECT_FALSE(ctx, finished[0].bundleVerified);
        TEST_EXPECT_EQ(ctx, finished[0].frames.size(), size_t{8});
        TEST_EXPECT_EQ(ctx, finished[0].gaps.size(), size_t{1});

        // Backfill the gap.
        std::string err;
        TEST_EXPECT_TRUE(ctx, client.RequestBackfill({{104, 105}}, recId, &err));
        TEST_EXPECT_EQ(ctx, fake->requests.size(), size_t{1});
        TEST_EXPECT_TRUE(ctx, fake->requests[0].find("BACKFILL") != std::string::npos);
        const auto backfillBytes = Rec::EncodeFrames(
            schema, {allFrames[4], allFrames[5]});
        client.InjectBackfillRaw(backfillBytes.data(), backfillBytes.size());
        TEST_EXPECT_EQ(ctx, client.DrainFrames().size(), size_t{2});
        TEST_EXPECT_TRUE(ctx, client.GetCurrentGaps().empty());

        // Final bundle: BSB1 payload in 64-byte chunks, chunk 1 dropped once.
        const std::string schemaJson = Rec::SchemaToJson(schema);
        const std::string metaJson =
            "{\"recordingId\":" + std::to_string(recId) +
            ",\"label\":\"elevator_sweep\",\"active\":[\"Elevator\"],"
            "\"firstSeq\":100,\"lastSeq\":109,\"frameCount\":10,"
            "\"truncated\":false,\"events\":[{\"fpgaTimeS\":50.1,\"text\":\"hit top\"}]}";
        std::string payload = "BSB1";
        WriteU32LE(payload, static_cast<uint32_t>(schemaJson.size()));
        payload += schemaJson;
        WriteU32LE(payload, static_cast<uint32_t>(metaJson.size()));
        payload += metaJson;
        const auto bundleFrameBytes = Rec::EncodeFrames(schema, allFrames);
        payload.append(reinterpret_cast<const char*>(bundleFrameBytes.data()),
                       bundleFrameBytes.size());

        constexpr size_t kChunk = 64;
        const uint32_t numChunks =
            static_cast<uint32_t>((payload.size() + kChunk - 1) / kChunk);
        BundleTransferMeta meta;
        meta.bundleId = "rec_" + std::to_string(recId);
        meta.bundleSeq = recId;
        meta.recordingId = recId;
        meta.robotName = "TestBot";
        meta.totalBytes = payload.size();
        meta.chunkSize = static_cast<uint32_t>(kChunk);
        meta.numChunks = numChunks;
        meta.sha256 = ComputeSha256Hex(payload);
        meta.sampleCount = 10;

        TEST_EXPECT_TRUE(ctx, client.StartBundleDownload(recId, &err));
        TEST_EXPECT_TRUE(ctx, fake->requests.back().find("REQUEST_BUNDLE") !=
                                  std::string::npos);
        client.InjectTransferMetaJson(BundleMetaToJsonString(meta));
        auto sendChunk = [&](uint32_t i) {
            const size_t off = static_cast<size_t>(i) * kChunk;
            const size_t len = std::min(kChunk, payload.size() - off);
            const auto frame = EncodeChunkFrame(
                recId, i, numChunks,
                reinterpret_cast<const uint8_t*>(payload.data()) + off, len);
            client.InjectTransferChunkRaw(frame.data(), frame.size());
        };
        for (uint32_t i = 0; i < numChunks; ++i)
        {
            if (i != 1) sendChunk(i);
        }
        TEST_EXPECT_TRUE(ctx, client.GetBundleDownloadStatus() ==
                                  BananaSimStreamClient::BundleDownloadStatus::Receiving);
        // Whole-bundle retry request, then the missing chunk lands.
        const size_t requestsBeforeRetry = fake->requests.size();
        TEST_EXPECT_TRUE(ctx, client.StartBundleDownload(recId, &err));
        TEST_EXPECT_EQ(ctx, fake->requests.size(), requestsBeforeRetry + 1);
        sendChunk(1);
        TEST_EXPECT_TRUE(ctx, client.GetBundleDownloadStatus() ==
                                  BananaSimStreamClient::BundleDownloadStatus::Complete);

        Rec::Recording verified;
        TEST_EXPECT_TRUE(ctx, client.TakeDownloadedBundle(verified, &err));
        TEST_EXPECT_TRUE(ctx, verified.bundleVerified);
        TEST_EXPECT_TRUE(ctx, verified.finalizedBy == "bundle");
        TEST_EXPECT_EQ(ctx, verified.frames.size(), size_t{10});
        TEST_EXPECT_TRUE(ctx, verified.gaps.empty());
        TEST_EXPECT_EQ(ctx, verified.events.size(), size_t{1});
        TEST_EXPECT_TRUE(ctx, fake->requests.back().find("BUNDLE_ACK") !=
                                  std::string::npos);

        // Crash finalize: aliveCounter stalls >2 s during RECORDING.
        const uint32_t recId2 = (0x1234u << 16) | 2u;
        client.InjectStateJson(StateJson(10, "RECORDING", recId2, "crash_test", 200, 200));
        TEST_EXPECT_EQ(ctx, started.size(), size_t{2});
        fakeNow += 2.1;
        client.Poll();
        TEST_EXPECT_EQ(ctx, finished.size(), size_t{2});
        TEST_EXPECT_TRUE(ctx, finished[1].finalizedBy == "desktop-timeout");
        TEST_EXPECT_FALSE(ctx, finished[1].bundleVerified);
        fakeNow -= 2.1;

        // Stale schema: a new boot mid-recording finalizes the old recording
        // unverified, and old-hash frames are then rejected.
        const uint32_t recId3 = (0x1234u << 16) | 3u;
        client.InjectStateJson(StateJson(11, "RECORDING", recId3, "reboot_test", 300, 300));
        TEST_EXPECT_EQ(ctx, started.size(), size_t{3});
        const auto newBootSchema = MakeSchema(0x5678);
        client.InjectSchemaJson(Rec::SchemaToJson(newBootSchema));
        TEST_EXPECT_EQ(ctx, finished.size(), size_t{3});
        TEST_EXPECT_TRUE(ctx, finished[2].finalizedBy == "desktop-timeout");
        TEST_EXPECT_FALSE(ctx, finished[2].bundleVerified);
        const uint64_t rejectedBefore = client.GetRejectedFrameBatchCount();
        // Same layout hash (bootId is excluded from the hash), so craft a
        // genuinely different layout to prove hash rejection still applies.
        auto otherLayout = newBootSchema;
        otherLayout.mechanisms[0].channels.push_back({"extra", ""});
        otherLayout.hash = Rec::ComputeSchemaHash(otherLayout);
        const auto otherBytes = Rec::EncodeFrames(
            otherLayout, {MakeFrame(otherLayout, 301, recId3, 60.0)});
        client.InjectFramesRaw(otherBytes.data(), otherBytes.size());
        TEST_EXPECT_EQ(ctx, client.GetRejectedFrameBatchCount(), rejectedBefore + 1);

        // ChunkTransfer round-trip + SHA failure honesty.
        ChunkReassembler reassembler;
        reassembler.Reset(meta);
        std::string assembled;
        TEST_EXPECT_FALSE(ctx, reassembler.VerifyAndAssemble(assembled, &err));
        for (uint32_t i = 0; i < numChunks; ++i)
        {
            const size_t off = static_cast<size_t>(i) * kChunk;
            const size_t len = std::min(kChunk, payload.size() - off);
            ChunkFrame frame;
            const auto bytes = EncodeChunkFrame(
                recId, i, numChunks,
                reinterpret_cast<const uint8_t*>(payload.data()) + off, len);
            TEST_EXPECT_TRUE(ctx, DecodeChunkFrame(bytes.data(), bytes.size(), frame, &err));
            TEST_EXPECT_TRUE(ctx, reassembler.AcceptChunk(frame, &err));
        }
        TEST_EXPECT_TRUE(ctx, reassembler.IsComplete());
        TEST_EXPECT_TRUE(ctx, reassembler.VerifyAndAssemble(assembled, &err));
        TEST_EXPECT_TRUE(ctx, assembled == payload);
        auto badMeta = meta;
        badMeta.sha256 = std::string(64, '0');
        ChunkReassembler bad;
        bad.Reset(badMeta);
        for (uint32_t i = 0; i < numChunks; ++i)
        {
            const size_t off = static_cast<size_t>(i) * kChunk;
            const size_t len = std::min(kChunk, payload.size() - off);
            ChunkFrame frame;
            const auto bytes = EncodeChunkFrame(
                recId, i, numChunks,
                reinterpret_cast<const uint8_t*>(payload.data()) + off, len);
            DecodeChunkFrame(bytes.data(), bytes.size(), frame, nullptr);
            bad.AcceptChunk(frame, nullptr);
        }
        TEST_EXPECT_FALSE(ctx, bad.VerifyAndAssemble(assembled, &err));
    }
}
