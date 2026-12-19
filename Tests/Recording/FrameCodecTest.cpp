/**
 * @file FrameCodecTest.cpp
 * @brief Frame encode/decode round-trip, NaN preservation, hash/truncation
 *        rejection, batched messages, and schema JSON round-trip.
 */

#include "FrameCodecTest.h"
#include "TestFramework.h"
#include "Recording/FrameCodec.h"

#include <cmath>
#include <cstring>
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

        RecordingSchema MakeSchema()
        {
            RecordingSchema schema;
            schema.robotName = "TestBot";
            schema.bootId = 0x1234;
            schema.hasPose = true;
            schema.limelights = { "limelight-front" };
            schema.mechanisms = {
                { "Elevator", "elevator",
                  { { "appliedV", "V" }, { "cmdMode", "" }, { "cmdDemand", "V" },
                    { "pos", "m" }, { "vel", "m/s" }, { "statorA", "A" }, { "supplyA", "A" } } },
                { "Battery", "battery", { { "vbat", "V" }, { "totalA", "A" } } }
            };
            schema.hash = ::FRCBananaSim::Recording::ComputeSchemaHash(schema);
            return schema;
        }
    }

    void RunFrameCodecTest(TestContext& ctx)
    {
        std::cout << "[RUN ] FrameCodecTest\n";
        const RecordingSchema schema = MakeSchema();
        TEST_EXPECT_EQ(ctx, schema.ChannelCount(), size_t{ 7 + 2 + 6 });
        TEST_EXPECT_EQ(ctx, schema.ChannelIndex("Elevator", "pos"), 3);
        TEST_EXPECT_EQ(ctx, schema.ChannelIndex("Battery", "totalA"), 8);
        TEST_EXPECT_EQ(ctx, schema.ChannelIndex("Pose", "x"), 9);
        TEST_EXPECT_EQ(ctx, schema.ChannelIndex("Pose", "yaw"), 14);
        TEST_EXPECT_EQ(ctx, schema.ChannelIndex("Elevator", "nope"), -1);
        TEST_EXPECT_EQ(ctx, schema.ChannelIndex("Nope", "pos"), -1);

        // Round-trip, including a NaN with a payload bit pattern.
        const float nan = std::numeric_limits<float>::quiet_NaN();
        uint32_t nanBits = 0x7FC00042u;
        float payloadNan = 0.0f;
        std::memcpy(&payloadNan, &nanBits, sizeof(payloadNan));

        std::vector<Frame> frames(3);
        for (size_t i = 0; i < frames.size(); ++i)
        {
            frames[i].seq = 100 + static_cast<uint32_t>(i);
            frames[i].recordingId = 0x5A31;
            frames[i].fpgaTimeS = 1234.5 + 0.02 * static_cast<double>(i);
            frames[i].matchTimeS = 135.0f - 0.02f * static_cast<float>(i);
            frames[i].flags = static_cast<uint8_t>(::FRCBananaSim::Recording::kFrameEnabled | ::FRCBananaSim::Recording::kFrameTest | ::FRCBananaSim::Recording::kFrameHighRate);
            frames[i].values.assign(schema.ChannelCount(), 0.0f);
            frames[i].values[0] = 4.5f;
            frames[i].values[3] = 0.25f * static_cast<float>(i);
            frames[i].values[5] = nan;
            frames[i].values[6] = payloadNan;
        }

        const auto bytes = ::FRCBananaSim::Recording::EncodeFrames(schema, frames);
        TEST_EXPECT_EQ(ctx, bytes.size(), frames.size() * (::FRCBananaSim::Recording::kFrameHeaderBytes + 15 * sizeof(float)));
        TEST_EXPECT_EQ(ctx, bytes[0], uint8_t{ 0x5E }); // 0xBA5E little-endian.
        TEST_EXPECT_EQ(ctx, bytes[1], uint8_t{ 0xBA });

        std::vector<Frame> decoded;
        std::string err;
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::DecodeFrames(bytes.data(), bytes.size(), schema, decoded, &err));
        TEST_EXPECT_EQ(ctx, decoded.size(), frames.size());
        if (decoded.size() == frames.size())
        {
            TEST_EXPECT_EQ(ctx, decoded[1].seq, 101u);
            TEST_EXPECT_EQ(ctx, decoded[1].recordingId, 0x5A31u);
            TEST_EXPECT_NEAR(ctx, decoded[1].fpgaTimeS, 1234.52, 1e-9);
            TEST_EXPECT_NEAR(ctx, decoded[1].matchTimeS, 134.98, 1e-4);
            TEST_EXPECT_EQ(ctx, decoded[1].flags, frames[1].flags);
            TEST_EXPECT_TRUE(ctx, std::isnan(decoded[1].values[5]));
            uint32_t roundTripBits = 0;
            std::memcpy(&roundTripBits, &decoded[1].values[6], sizeof(roundTripBits));
            TEST_EXPECT_EQ(ctx, roundTripBits, nanBits);
            TEST_EXPECT_NEAR(ctx, decoded[2].values[3], 0.5, 1e-6);
        }

        // Empty message decodes to zero frames.
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::DecodeFrames(nullptr, 0, schema, decoded, &err));
        TEST_EXPECT_TRUE(ctx, decoded.empty());

        // Hash mismatch is rejected and clears the output.
        RecordingSchema other = schema;
        other.hash ^= 0xFFFFu;
        TEST_EXPECT_FALSE(ctx, ::FRCBananaSim::Recording::DecodeFrames(bytes.data(), bytes.size(), other, decoded, &err));
        TEST_EXPECT_TRUE(ctx, decoded.empty());
        TEST_EXPECT_TRUE(ctx, err.find("hash") != std::string::npos);

        // Truncation is rejected.
        TEST_EXPECT_FALSE(ctx, ::FRCBananaSim::Recording::DecodeFrames(bytes.data(), bytes.size() - 3, schema, decoded, &err));

        // Bad magic is rejected.
        auto corrupted = bytes;
        corrupted[0] = 0x00;
        TEST_EXPECT_FALSE(ctx, ::FRCBananaSim::Recording::DecodeFrames(corrupted.data(), corrupted.size(), schema, decoded, &err));

        // Layout version mismatch is rejected.
        RecordingSchema futureLayout = schema;
        futureLayout.frameLayoutVersion = 2;
        TEST_EXPECT_FALSE(ctx, ::FRCBananaSim::Recording::DecodeFrames(bytes.data(), bytes.size(), futureLayout, decoded, &err));

        // Hash excludes bootId but reacts to layout changes.
        RecordingSchema rebooted = schema;
        rebooted.bootId = 0x9999;
        TEST_EXPECT_EQ(ctx, ::FRCBananaSim::Recording::ComputeSchemaHash(rebooted), schema.hash);
        RecordingSchema renamed = schema;
        renamed.mechanisms[0].channels[0].key = "volts";
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::ComputeSchemaHash(renamed) != schema.hash);

        // Schema JSON round-trip.
        RecordingSchema parsed;
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::ParseSchemaJson(::FRCBananaSim::Recording::SchemaToJson(schema), parsed, &err));
        TEST_EXPECT_EQ(ctx, parsed.robotName, schema.robotName);
        TEST_EXPECT_EQ(ctx, parsed.hash, schema.hash);
        TEST_EXPECT_EQ(ctx, parsed.bootId, schema.bootId);
        TEST_EXPECT_TRUE(ctx, parsed.hasPose);
        TEST_EXPECT_EQ(ctx, parsed.limelights.size(), size_t{ 1 });
        TEST_EXPECT_EQ(ctx, parsed.ChannelCount(), schema.ChannelCount());
        TEST_EXPECT_EQ(ctx, parsed.mechanisms[0].channels[3].key, std::string("pos"));

        // Robot-published form: poseSource as a string, no bootId.
        const std::string robotJson = R"({
            "robotName": "Banana2027", "schemaHash": 424242,
            "mechanisms": [{"name": "Wrist", "kind": "arm",
                            "channels": [{"key": "appliedV", "unit": "V"}, {"key": "pos", "unit": "rad"}]}],
            "poseSource": "swerve-odometry", "limelights": ["limelight"],
            "frameLayoutVersion": 1 })";
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::ParseSchemaJson(robotJson, parsed, &err));
        TEST_EXPECT_TRUE(ctx, parsed.hasPose);
        TEST_EXPECT_EQ(ctx, parsed.hash, 424242u);
        TEST_EXPECT_EQ(ctx, parsed.ChannelIndex("Pose", "yaw"), 7);

        // Recorder-published form: poseSource object with a Pose2d channel
        // set (x/y/yaw only) and a Limelight carrying its streamed channels.
        // Both materialize as mechanism entries in wire order so frame
        // sizes match exactly.
        const std::string recorderJson = R"({
            "protocolVersion": "3.0.0", "robotName": "Banana2027", "bootId": 99,
            "schemaHash": 777, "frameLayoutVersion": 1, "channelCount": 12,
            "mechanisms": [
                {"name": "Elevator", "kind": "elevator", "channels": [
                    {"key": "appliedV", "unit": "V", "index": 0},
                    {"key": "pos", "unit": "m", "index": 1}]},
                {"name": "Battery", "kind": "battery", "channels": [
                    {"key": "vbat", "unit": "V", "index": 2},
                    {"key": "totalCurrent", "unit": "A", "index": 3}]}],
            "poseSource": {"type": "pose2d", "channels": [
                {"key": "x", "unit": "m", "index": 4},
                {"key": "y", "unit": "m", "index": 5},
                {"key": "yaw", "unit": "rad", "index": 6}]},
            "limelights": [{"name": "limelight-front", "table": "limelight-front", "channels": [
                {"key": "tv", "unit": "bool", "index": 7},
                {"key": "botpose.x", "unit": "m", "index": 8},
                {"key": "botpose.y", "unit": "m", "index": 9},
                {"key": "botpose.yaw", "unit": "deg", "index": 10},
                {"key": "cl", "unit": "ms", "index": 11}]}] })";
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::ParseSchemaJson(recorderJson, parsed, &err));
        TEST_EXPECT_EQ(ctx, parsed.ChannelCount(), size_t{ 12 });
        TEST_EXPECT_EQ(ctx, parsed.ChannelIndex("Pose", "x"), 4);
        TEST_EXPECT_EQ(ctx, parsed.ChannelIndex("Pose", "yaw"), 6);
        TEST_EXPECT_EQ(ctx, parsed.ChannelIndex("Pose", "z"), -1); // Pose2d has no z.
        TEST_EXPECT_EQ(ctx, parsed.ChannelIndex("limelight-front", "botpose.x"), 8);
        TEST_EXPECT_EQ(ctx, parsed.limelights.size(), size_t{ 1 });
        // And it survives a SchemaToJson round-trip without duplicating.
        RecordingSchema reparsed;
        TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::ParseSchemaJson(
                                  ::FRCBananaSim::Recording::SchemaToJson(parsed), reparsed, &err));
        TEST_EXPECT_EQ(ctx, reparsed.ChannelCount(), size_t{ 12 });
        TEST_EXPECT_EQ(ctx, reparsed.ChannelIndex("limelight-front", "botpose.x"), 8);

        // Shared golden-frame vector (P4): the Java recorder's encodeFrame
        // must produce these exact bytes for these inputs, and vice versa.
        // flags=0x23 (enabled|test|highRate), schemaHash=0xDEADBEEF,
        // seq=0x01020304, recordingId=0x5A310001, fpgaTimeS=1234.5,
        // matchTimeS=135.25f, values={4.5,-0.25,NaN,0,0.001,-12,60}.
        // The same hex is recorded in BananaSimRecorder.java encodeFrame.
        {
            RecordingSchema golden;
            golden.robotName = "Golden";
            golden.hash = 0xDEADBEEFu;
            golden.mechanisms = {
                { "Elevator", "elevator",
                  { { "appliedV", "V" }, { "cmdMode", "mode" }, { "cmdDemand", "demand" },
                    { "pos", "m" }, { "vel", "m/s" }, { "statorA", "A" }, { "supplyA", "A" } } }
            };
            Frame frame;
            frame.flags = 0x23;
            frame.seq = 0x01020304u;
            frame.recordingId = 0x5A310001u;
            frame.fpgaTimeS = 1234.5;
            frame.matchTimeS = 135.25f;
            frame.values = { 4.5f, -0.25f, nan, 0.0f, 0.001f, -12.0f, 60.0f };
            const auto goldenBytes = ::FRCBananaSim::Recording::EncodeFrames(golden, { frame });
            const char* expectedHex =
                "5eba0123efbeadde040302010100315a00000000004a934000"
                "40074300009040000080be0000c07f000000006f12833a000040c100007042";
            std::string actualHex;
            const char* digits = "0123456789abcdef";
            for (uint8_t byte : goldenBytes)
            {
                actualHex.push_back(digits[byte >> 4]);
                actualHex.push_back(digits[byte & 0xF]);
            }
            TEST_EXPECT_EQ(ctx, actualHex, std::string(expectedHex));
            std::vector<Frame> goldenDecoded;
            TEST_EXPECT_TRUE(ctx, ::FRCBananaSim::Recording::DecodeFrames(
                goldenBytes.data(), goldenBytes.size(), golden, goldenDecoded, &err));
            TEST_EXPECT_EQ(ctx, goldenDecoded.size(), size_t{ 1 });
        }

        // Malformed JSON fails closed.
        TEST_EXPECT_FALSE(ctx, ::FRCBananaSim::Recording::ParseSchemaJson("{not json", parsed, &err));
        TEST_EXPECT_FALSE(ctx, ::FRCBananaSim::Recording::ParseSchemaJson(R"({"mechanisms": [{"kind": "arm"}]})", parsed, &err));
    }
}
