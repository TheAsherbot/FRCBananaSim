/**
 * @file LockstepEndToEndTest.cpp
 * @brief Block 8C-1: synthetic lockstep client end-to-end.
 *
 * Drives the exact Headless::RunSlices loop the headless runner
 * ships, against a fake extension client that acks each 20 ms
 * slice with a deterministic command sequence. Verifies:
 *  - identical integrated result at 1x / 10x / 20x (determinism:
 *    speed changes pacing only, never slice size or order),
 *  - ack timeout fails visibly within its bound (never hangs),
 *  - environment option validation (speed range, robots, vision),
 *  - generic field-pack environment transform (extent + ball
 *    fractions derived from the pack, no season hardcode),
 *  - seeded pose jitter reproducibility.
 */
#include "LockstepEndToEndTest.h"
#include "Bridge/SharedMemoryBridge.h"
#include "Headless/HeadlessEnvironment.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>

namespace FRCBananaSim::Tests
{
namespace
{
    struct SyntheticRun
    {
        bool ok = false;
        double integrated = 0.0;
        Headless::LockstepTelemetry telemetry;
        std::string error;
    };

    // One bridge + fake extension client. The client acks each
    // step request and publishes a deterministic command value
    // (function of ack index only); the "sim" integrates it over
    // each 20 ms slice. Any speed-dependent result is a bug.
    SyntheticRun RunSynthetic(double speedX, const std::string& shmName)
    {
        SyntheticRun run;
        Bridge::SharedMemoryBridge bridge(shmName);
        if (!bridge.Start())
        {
            run.error = "bridge Start failed";
            return run;
        }
        auto* state = bridge.StateForTest();
        std::atomic<bool> stop{false};
        std::atomic<double> command{0.0};
        state->lockstepEnabled.store(1, std::memory_order_release);
        std::thread client([&]()
        {
            uint64_t handled = 0;
            while (!stop.load())
            {
                state->clientHeartbeatNs.store(
                    static_cast<uint64_t>(std::chrono::duration_cast<
                        std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now()
                            .time_since_epoch()).count()),
                    std::memory_order_release);
                const uint64_t seq =
                    state->simStepRequestSeq.load(std::memory_order_acquire);
                if (seq > handled)
                {
                    handled = seq;
                    // Deterministic per-slice command (ack index).
                    command.store(1.0 + 0.01 * static_cast<double>(handled));
                    state->clientStepAckSeq.store(
                        seq, std::memory_order_release);
                }
                std::this_thread::yield();
            }
        });

        double integrated = 0.0;
        auto pulse = [&](std::string& error) -> bool
        {
            if (!bridge.IsClientLockstepEnabled())
            {
                error = "client not lockstep-enabled";
                return false;
            }
            if (!bridge.StepLockstepSync(20'000'000ULL,
                                         std::chrono::milliseconds(2000)))
            {
                error = "lockstep ack timeout";
                return false;
            }
            return true;
        };
        auto step = [&]()
        {
            integrated += command.load() * Headless::kRobotLoopSliceS;
        };
        run.ok = Headless::RunSlices(0.5, speedX, pulse, step, nullptr,
                                     run.telemetry, run.error);
        run.integrated = integrated;
        stop.store(true);
        client.join();
        bridge.Stop();
        return run;
    }
}

void RunLockstepEndToEndTest(TestContext& ctx)
{
    std::cout << "[TEST] LockstepEndToEndTest: determinism across speeds + ack timeout\n";

    // Determinism at 1x / 10x / 20x (25 slices of 20 ms = 0.5 s).
    const auto r1 = RunSynthetic(1.0, "Local\\BananaSimLockstepE2E_1x");
    const auto r10 = RunSynthetic(10.0, "Local\\BananaSimLockstepE2E_10x");
    const auto r20 = RunSynthetic(20.0, "Local\\BananaSimLockstepE2E_20x");
    TEST_EXPECT_TRUE(ctx, r1.ok);
    TEST_EXPECT_TRUE(ctx, r10.ok);
    TEST_EXPECT_TRUE(ctx, r20.ok);
    TEST_EXPECT_NEAR(ctx, r1.integrated, r10.integrated, 1e-12);
    TEST_EXPECT_NEAR(ctx, r1.integrated, r20.integrated, 1e-12);
    TEST_EXPECT_NEAR(ctx, r1.telemetry.simTimeS, 0.5, 1e-9);
    TEST_EXPECT_EQ(ctx, static_cast<int>(r1.telemetry.slices), 25);
    // Achieved speed tracks request (generous bounds for CI load).
    TEST_EXPECT_TRUE(ctx, r1.telemetry.AchievedSpeedX() > 0.5 &&
                          r1.telemetry.AchievedSpeedX() < 1.5);
    TEST_EXPECT_TRUE(ctx, r20.telemetry.AchievedSpeedX() > 5.0);
    TEST_EXPECT_TRUE(ctx, r20.telemetry.cpuMsPerStep >= 0.0);

    // Ack timeout: client enabled but never acks -> bounded,
    // visible failure instead of a hang.
    {
        Bridge::SharedMemoryBridge bridge("Local\\BananaSimLockstepE2E_Timeout");
        TEST_EXPECT_TRUE(ctx, bridge.Start());
        auto* state = bridge.StateForTest();
        TEST_EXPECT_TRUE(ctx, state != nullptr);
        state->lockstepEnabled.store(1, std::memory_order_release);
        Headless::LockstepTelemetry telemetry;
        std::string error;
        const auto t0 = std::chrono::steady_clock::now();
        const bool ok = Headless::RunSlices(
            1.0, 20.0,
            [&](std::string& e) -> bool
            {
                if (!bridge.StepLockstepSync(20'000'000ULL,
                                             std::chrono::milliseconds(150)))
                {
                    e = "lockstep ack timeout";
                    return false;
                }
                return true;
            },
            []() {}, nullptr, telemetry, error);
        const double elapsedS = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t0).count();
        TEST_EXPECT_FALSE(ctx, ok);
        TEST_EXPECT_TRUE(ctx, error.find("ack timeout") != std::string::npos);
        TEST_EXPECT_TRUE(ctx, elapsedS < 2.0); // bounded, never hangs
        bridge.Stop();
    }

    // Option validation: out-of-range is an error, never clamped.
    {
        Headless::EnvironmentOptions o;
        std::string error;
        TEST_EXPECT_TRUE(ctx, Headless::ValidateEnvironmentOptions(o, error));
        o.speedX = 25.0;
        TEST_EXPECT_FALSE(ctx, Headless::ValidateEnvironmentOptions(o, error));
        o.speedX = 0.5;
        TEST_EXPECT_FALSE(ctx, Headless::ValidateEnvironmentOptions(o, error));
        o.speedX = 20.0;
        o.robotsPerWorker = 3;
        TEST_EXPECT_FALSE(ctx, Headless::ValidateEnvironmentOptions(o, error));
        o.robotsPerWorker = 6;
        o.limelight = Headless::LimelightMode::Full;
        TEST_EXPECT_FALSE(ctx, Headless::ValidateEnvironmentOptions(o, error));
        TEST_EXPECT_TRUE(ctx, error.find("pixel vision") != std::string::npos);
    }

    // Generic environment transform on a synthetic pack: extent
    // keeps the Blue-side fraction of the pack's own length, ball
    // fractions keep an evenly spaced subset of placed pieces.
    {
        Field::FieldManifest m;
        m.fieldLengthM = 10.0;
        m.fieldWidthM = 5.0;
        for (int i = 0; i < 10; ++i)
        {
            Field::Collider c;
            c.name = "c" + std::to_string(i);
            c.centerM = {0.5 + i, 2.5, 0.5};
            m.colliders.push_back(c);
        }
        Field::PieceType type;
        type.id = "piece";
        type.count = 16;
        m.pieceTypes.push_back(type);
        for (int i = 0; i < 16; ++i)
        {
            Field::PieceSpawn s;
            s.typeId = "piece";
            s.positionM = {0.3 * i, 1.0, 0.1};
            m.pieceSpawns.push_back(s);
        }
        Field::PieceSpawner spawner;
        spawner.name = "hp";
        spawner.typeId = "piece";
        spawner.positionM = {1.0, 1.0, 0.3};
        spawner.startingStock = 8;
        spawner.capacity = 8;
        m.pieceSpawners.push_back(spawner);

        Headless::EnvironmentOptions o;
        o.fieldExtent = Headless::FieldExtent::Half;
        o.balls = Headless::BallCount::Half;
        const auto rep = Headless::ApplyEnvironmentToManifest(m, o);
        TEST_EXPECT_EQ(ctx, static_cast<int>(rep.collidersAfter), 5);
        TEST_EXPECT_EQ(ctx, static_cast<int>(rep.piecesBefore), 16);
        TEST_EXPECT_EQ(ctx, static_cast<int>(rep.piecesAfter), 8);
        TEST_EXPECT_EQ(ctx, m.pieceSpawners[0].startingStock, 4);
        // No count top-up after selection.
        TEST_EXPECT_EQ(ctx, m.pieceTypes[0].count, 0);

        Headless::EnvironmentOptions none;
        none.balls = Headless::BallCount::None;
        Field::FieldManifest m2 = m;
        const auto rep2 = Headless::ApplyEnvironmentToManifest(m2, none);
        TEST_EXPECT_EQ(ctx, static_cast<int>(rep2.piecesAfter), 0);
        TEST_EXPECT_FALSE(ctx, m2.pieceSpawners[0].enabled);
    }

    // Seeded jitter: same seed reproduces, different robot differs,
    // magnitude bounded by the requested jitter.
    {
        Headless::EnvironmentOptions o;
        o.poseJitterPosM = 0.25;
        o.poseJitterHeadingDeg = 10.0;
        o.seed = 42;
        const auto a = Headless::ComputePoseJitter(o, 0);
        const auto b = Headless::ComputePoseJitter(o, 0);
        const auto c = Headless::ComputePoseJitter(o, 1);
        TEST_EXPECT_NEAR(ctx, a.dxM, b.dxM, 1e-12);
        TEST_EXPECT_NEAR(ctx, a.dHeadingDeg, b.dHeadingDeg, 1e-12);
        TEST_EXPECT_TRUE(ctx, std::abs(a.dxM) <= 0.25 &&
                              std::abs(a.dyM) <= 0.25 &&
                              std::abs(a.dHeadingDeg) <= 10.0);
        TEST_EXPECT_TRUE(ctx, a.dxM != c.dxM || a.dyM != c.dyM);
    }
}
}
