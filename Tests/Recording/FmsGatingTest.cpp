#include "FmsGatingTest.h"

#include "Calibration/BananaSimStreamClient.h"
#include "Recording/FrameCodec.h"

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

        std::string StateJson(uint64_t alive, bool fmsConnected, bool enabled,
                              bool explicitFmsEnabled, bool fmsEnabledValue)
        {
            std::string fms = "{\"connected\":";
            fms += fmsConnected ? "true" : "false";
            if (explicitFmsEnabled)
            {
                fms += ",\"enabled\":";
                fms += fmsEnabledValue ? "true" : "false";
            }
            fms += ",\"event\":\"TestEvent\",\"matchType\":\"qual\","
                   "\"matchNum\":7,\"alliance\":\"red\"}";
            return std::string("{\"aliveCounter\":") + std::to_string(alive) +
                   ",\"mode\":\"teleop\",\"enabled\":" +
                   (enabled ? "true" : "false") + ",\"fms\":" + fms +
                   ",\"recording\":{\"state\":\"READY\",\"id\":12345,"
                   "\"label\":\"match\",\"active\":[],\"firstSeq\":0,"
                   "\"lastSeq\":10,\"bundleAvailable\":true,"
                   "\"bundleAcked\":false,\"events\":[]},"
                   "\"bufferFirstSeq\":0,\"softLimitFlags\":[]}";
        }
    } // namespace

    void RunFmsGatingTest(TestContext& ctx)
    {
        BananaSimStreamClient client("FmsGatingTest");
        auto transport = std::make_unique<FakeTransport>();
        FakeTransport* fake = transport.get();
        client.AttachTransport(std::move(transport));

        Rec::RecordingSchema schema;
        schema.robotName = "TestBot";
        schema.bootId = 1;
        schema.hash = Rec::ComputeSchemaHash(schema);
        client.InjectSchemaJson(Rec::SchemaToJson(schema));

        std::string err;

        // FMS connected + enabled: no backfill, no bundle, nothing sent.
        client.InjectStateJson(StateJson(1, true, true, false, false));
        TEST_EXPECT_TRUE(ctx, client.IsFmsEnabled());
        TEST_EXPECT_FALSE(ctx, client.RequestBackfill({{1, 5}}, 12345, &err));
        TEST_EXPECT_FALSE(ctx, err.empty());
        TEST_EXPECT_FALSE(ctx, client.StartBundleDownload(12345, &err));
        Rec::Recording out;
        TEST_EXPECT_FALSE(ctx, client.DownloadBundleBlocking(12345, 100, 0, out, &err));
        TEST_EXPECT_TRUE(ctx, fake->requests.empty());

        // Explicit fms.enabled=true gates even while the robot is disabled.
        client.InjectStateJson(StateJson(2, true, false, true, true));
        TEST_EXPECT_TRUE(ctx, client.IsFmsEnabled());
        TEST_EXPECT_FALSE(ctx, client.RequestBackfill({{1, 5}}, 12345, &err));
        TEST_EXPECT_TRUE(ctx, fake->requests.empty());

        // FMS connected but robot disabled (between matches): transfers run.
        client.InjectStateJson(StateJson(3, true, false, false, false));
        TEST_EXPECT_FALSE(ctx, client.IsFmsEnabled());
        TEST_EXPECT_TRUE(ctx, client.RequestBackfill({{1, 5}}, 12345, &err));
        TEST_EXPECT_EQ(ctx, fake->requests.size(), size_t{1});
        TEST_EXPECT_TRUE(ctx, client.StartBundleDownload(12345, &err));
        TEST_EXPECT_EQ(ctx, fake->requests.size(), size_t{2});

        // No FMS at all: transfers run.
        client.InjectStateJson(StateJson(4, false, true, false, false));
        TEST_EXPECT_FALSE(ctx, client.IsFmsEnabled());
        TEST_EXPECT_TRUE(ctx, client.RequestBackfill({{6, 8}}, 12345, &err));
        TEST_EXPECT_EQ(ctx, fake->requests.size(), size_t{3});

        // Empty backfill range is a no-op success even under FMS (nothing
        // would be sent anyway).
        client.InjectStateJson(StateJson(5, true, true, false, false));
        TEST_EXPECT_TRUE(ctx, client.RequestBackfill({}, 12345, &err));
        TEST_EXPECT_EQ(ctx, fake->requests.size(), size_t{3});
    }
}
