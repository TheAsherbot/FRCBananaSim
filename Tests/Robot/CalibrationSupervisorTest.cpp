/**
 * @file CalibrationSupervisorTest.cpp
 * @brief Verifies robot calibration supervisor preflight, safety limits, ownership lock, heartbeat watchdog safe-stop,
 *        chunked transfer corruption rejection, packet-drop retry recovery, and live NT4 loopback + BUNDLE_ACK.
 */

#include "Robot/CalibrationSupervisorTest.h"

#include "Calibration/NT4CalibrationBridge.h"
#include "Calibration/RobotCalibrationSupervisor.h"
#include "Calibration/Sha256.h"

#include <atomic>
#include <chrono>
#include <string>
#include <thread>
#include <vector>

namespace FRCBananaSim::Tests
{
    using namespace FRCBananaSim::Calibration;

    namespace
    {
        CalibrationHardwareState MakeNominalHw(double vbat = 12.6)
        {
            CalibrationHardwareState hw;
            hw.robotEnabled = true;
            hw.fmsAttached = false;
            hw.emergencyStopPressed = false;
            hw.sensors.batteryVoltageV = vbat;
            hw.sensors.mechPosSI = 0.3;
            hw.sensors.mechVelSI = 0.0;
            return hw;
        }

        CalibrationLogBundle MakeDummyBundle(size_t count = 180)
        {
            CalibrationLogBundle b;
            b.schemaVersion = "1.0.0";
            b.robotName = "SupervisorTestBot";
            b.subsystem = "swerve";
            b.testType = LogTestType::SteerScrub;
            b.holdoutFraction = 0.25;
            b.activeModuleMask = 0xFu;
            b.samples.reserve(count);
            for (size_t i = 0; i < count; ++i)
            {
                CalibrationLogSample s;
                s.timestampS = static_cast<double>(i) * 0.005;
                s.batteryVoltageV = 12.4 - 0.001 * static_cast<double>(i);
                s.totalCurrentA = 12.0;
                for (size_t m = 0; m < 4; ++m)
                {
                    s.steerCmds[m].mode = Control::MotorControlMode::Voltage;
                    s.steerCmds[m].demand = 5.0;
                    s.steerPosRad[m] = 0.02 * static_cast<double>(i);
                    s.steerVelRadps[m] = 4.0;
                }
                b.samples.push_back(s);
            }
            return b;
        }
    } // namespace

    void RunCalibrationSupervisorTest(TestContext& ctx)
    {
        std::cout << "[RUN ] CalibrationSupervisorTest\n";

        // 1. Typed argument validation, preflight checks, and motion preview
        {
            RobotCalibrationSupervisor sup("TestBot");
            sup.RegisterStandardActions();
            CalibrationHardwareState hw = MakeNominalHw();
            std::vector<std::vector<uint8_t>> chunks;

            ProtocolCommand badCmd;
            badCmd.cmdId = 1;
            badCmd.type = "START_ACTION";
            badCmd.clientId = "cfgA";
            badCmd.sessionId = "s1";
            badCmd.actionId = "steer_air";
            badCmd.argsJson = R"({"voltageV": 99.0, "durationS": 2.0})";
            TEST_EXPECT_TRUE(ctx, !sup.HandleCommand(badCmd, 0.0, hw, chunks).ok);

            badCmd.cmdId = 2;
            badCmd.argsJson = R"({"unknownField": 123})";
            TEST_EXPECT_TRUE(ctx, !sup.HandleCommand(badCmd, 0.0, hw, chunks).ok);

            hw.fmsAttached = true;
            ProtocolCommand pfCmd;
            pfCmd.cmdId = 3;
            pfCmd.type = "PREFLIGHT_CHECK";
            pfCmd.clientId = "cfgA";
            pfCmd.sessionId = "s1";
            pfCmd.actionId = "steer_air";
            pfCmd.argsJson = R"({"voltageV": 5.0, "durationS": 2.0, "wheelsOffGround": true})";
            TEST_EXPECT_TRUE(ctx, !sup.HandleCommand(pfCmd, 0.0, hw, chunks).ok);

            hw.fmsAttached = false;
            pfCmd.cmdId = 4;
            TEST_EXPECT_TRUE(ctx, sup.HandleCommand(pfCmd, 0.0, hw, chunks).ok);

            ExpectedMotionPreview preview;
            std::string err;
            TEST_EXPECT_TRUE(ctx, sup.ComputeExpectedMotionPreview(
                "arm_sine", R"({"durationS": 4.0, "voltageV": 3.0})", preview, &err));
            TEST_EXPECT_NEAR(ctx, preview.estimatedDurationS, 4.0, 1e-6);
            TEST_EXPECT_NEAR(ctx, preview.peakCommandV, 3.0, 1e-6);
        }

        // 2. Ownership lock, heartbeat watchdog timeout -> immediate SafeStop, and safety limit breach
        {
            RobotCalibrationSupervisor sup("SafetyBot");
            sup.RegisterStandardActions();
            int safeStopCalls = 0;
            sup.SetSafeStopCallback([&]() { ++safeStopCalls; });

            CalibrationHardwareState hw = MakeNominalHw();
            std::vector<std::vector<uint8_t>> chunks;

            ProtocolCommand startCmd;
            startCmd.cmdId = 10;
            startCmd.type = "START_ACTION";
            startCmd.clientId = "ownerClient";
            startCmd.sessionId = "sess1";
            startCmd.actionId = "arm_sine";
            startCmd.argsJson = R"({"durationS": 3.0, "voltageV": 4.0, "heartbeatTimeoutS": 0.25})";
            TEST_EXPECT_TRUE(ctx, sup.HandleCommand(startCmd, 0.0, hw, chunks).ok);

            const auto out1 = sup.Step(0.05, hw);
            TEST_EXPECT_TRUE(ctx, out1.outputsActive);
            TEST_EXPECT_TRUE(ctx, sup.GetStatus(0.05).state == SupervisorState::Running);

            // Competing client rejected
            ProtocolCommand hijackCmd = startCmd;
            hijackCmd.cmdId = 11;
            hijackCmd.clientId = "rogueClient";
            hijackCmd.sessionId = "rogueSess";
            TEST_EXPECT_TRUE(ctx, !sup.HandleCommand(hijackCmd, 0.06, hw, chunks).ok);
            hijackCmd.type = "ABORT";
            TEST_EXPECT_TRUE(ctx, !sup.HandleCommand(hijackCmd, 0.06, hw, chunks).ok);

            sup.HandleHeartbeat({"ownerClient", "sess1", 2}, 0.20);
            TEST_EXPECT_TRUE(ctx, sup.Step(0.22, hw).outputsActive);

            // Exceed 0.20 + 0.25 = 0.45 -> fail closed immediately
            const auto outTimeout = sup.Step(0.46, hw);
            TEST_EXPECT_TRUE(ctx, !outTimeout.outputsActive);
            TEST_EXPECT_NEAR(ctx, outTimeout.mechCmd.demand, 0.0, 1e-12);
            TEST_EXPECT_TRUE(ctx, sup.GetStatus(0.46).state == SupervisorState::Aborted);
            TEST_EXPECT_TRUE(ctx, safeStopCalls >= 1);

            // Hard position soft-limit fault mid-run
            sup.ClearFaults();
            startCmd.cmdId = 12;
            startCmd.sessionId = "sess2";
            TEST_EXPECT_TRUE(ctx, sup.HandleCommand(startCmd, 1.0, hw, chunks).ok);
            TEST_EXPECT_TRUE(ctx, sup.Step(1.05, hw).outputsActive);
            hw.sensors.mechPosSI = 3.1; // exceeds defaultLimits maxPositionSI=2.2
            const auto outLimit = sup.Step(1.10, hw);
            TEST_EXPECT_TRUE(ctx, !outLimit.outputsActive);
            TEST_EXPECT_TRUE(ctx, sup.GetStatus(1.10).state == SupervisorState::Fault);
            TEST_EXPECT_TRUE(ctx, !sup.GetStatus(1.10).safetyLimitsOk);
        }

        // 3. Chunk slicing, missing chunk detection, corruption rejection, and valid reassembly
        {
            const CalibrationLogBundle orig = MakeDummyBundle(180);
            const std::string jsonStr = LogBundleImporter::ToJsonString(orig);
            const std::string sha = ComputeSha256Hex(jsonStr);

            const uint32_t chunkSize = 4096;
            const uint32_t numChunks = static_cast<uint32_t>((jsonStr.size() + chunkSize - 1) / chunkSize);
            TEST_EXPECT_TRUE(ctx, numChunks >= 3);

            BundleTransferMeta meta;
            meta.bundleId = "test_bundle_1";
            meta.bundleSeq = 7;
            meta.robotName = orig.robotName;
            meta.subsystem = orig.subsystem;
            meta.testType = orig.testType;
            meta.totalBytes = jsonStr.size();
            meta.chunkSize = chunkSize;
            meta.numChunks = numChunks;
            meta.sha256 = sha;
            meta.sampleCount = orig.samples.size();

            ChunkReassembler reassembler;
            reassembler.Reset(meta);

            for (uint32_t i = 0; i < numChunks; ++i)
            {
                if (i == 1) continue;
                const size_t off = static_cast<size_t>(i) * chunkSize;
                const size_t len = std::min<size_t>(chunkSize, jsonStr.size() - off);
                const auto raw = CalibrationProtocolCodec::EncodeChunkFrame(
                    meta.bundleSeq, i, numChunks, reinterpret_cast<const uint8_t*>(jsonStr.data() + off), len);
                ChunkFrame decoded;
                TEST_EXPECT_TRUE(ctx, CalibrationProtocolCodec::DecodeChunkFrame(raw.data(), raw.size(), decoded));
                TEST_EXPECT_TRUE(ctx, reassembler.AcceptChunk(decoded));
            }

            TEST_EXPECT_TRUE(ctx, !reassembler.IsComplete());
            const auto missing = reassembler.GetMissingChunks();
            TEST_EXPECT_TRUE(ctx, missing.size() == 1 && missing[0] == 1);

            // Corrupt chunk 1 -> SHA-256 check MUST fail
            {
                const size_t off = chunkSize;
                const size_t len = std::min<size_t>(chunkSize, jsonStr.size() - off);
                std::vector<uint8_t> corrupt(jsonStr.data() + off, jsonStr.data() + off + len);
                corrupt[10] ^= 0x55;
                const auto raw = CalibrationProtocolCodec::EncodeChunkFrame(
                    meta.bundleSeq, 1, numChunks, corrupt.data(), corrupt.size());
                ChunkFrame decoded;
                TEST_EXPECT_TRUE(ctx, CalibrationProtocolCodec::DecodeChunkFrame(raw.data(), raw.size(), decoded));
                TEST_EXPECT_TRUE(ctx, reassembler.AcceptChunk(decoded));
            }
            CalibrationLogBundle badOut;
            std::string verifyErr;
            TEST_EXPECT_TRUE(ctx, !reassembler.VerifyAndAssembleBundle(badOut, &verifyErr));

            // Replace with clean chunk 1 -> passes SHA-256 & sample count check
            {
                const size_t off = chunkSize;
                const size_t len = std::min<size_t>(chunkSize, jsonStr.size() - off);
                const auto raw = CalibrationProtocolCodec::EncodeChunkFrame(
                    meta.bundleSeq, 1, numChunks, reinterpret_cast<const uint8_t*>(jsonStr.data() + off), len);
                ChunkFrame decoded;
                TEST_EXPECT_TRUE(ctx, CalibrationProtocolCodec::DecodeChunkFrame(raw.data(), raw.size(), decoded));
                TEST_EXPECT_TRUE(ctx, reassembler.AcceptChunk(decoded));
            }
            CalibrationLogBundle goodOut;
            TEST_EXPECT_TRUE(ctx, reassembler.VerifyAndAssembleBundle(goodOut, &verifyErr));
            TEST_EXPECT_TRUE(ctx, goodOut.samples.size() == orig.samples.size());
            TEST_EXPECT_NEAR(ctx, goodOut.samples.back().batteryVoltageV, orig.samples.back().batteryVoltageV, 1e-9);
        }

        // 4. Full live NT4 client-server loopback: LIST -> PREFLIGHT -> START + HEARTBEAT + LIVE -> DROP + RETRY -> BUNDLE_ACK
        {
            RobotCalibrationSupervisor sup("NT4LoopbackBot");
            sup.RegisterStandardActions();
            sup.SetChunkSize(2048);
            sup.SetLiveTelemetryPeriodS(0.05);

            constexpr unsigned int testPort = 15810;
            RobotNT4CalibrationHost host(sup);
            TEST_EXPECT_TRUE(ctx, host.StartServer("127.0.0.1", testPort));

            CalibrationNT4Client client("TestCalClient");
            client.ConnectToHost("127.0.0.1", testPort);

            CalibrationHardwareState hw = MakeNominalHw(12.5);
            std::atomic<bool> keepRunning{true};
            double simTimeS = 0.0;
            std::thread serverThread([&]() {
                while (keepRunning.load())
                {
                    hw.sensors.steerPosRad[0] = 0.5 * simTimeS;
                    hw.sensors.steerVelRadps[0] = 2.0;
                    host.PollAndStep(simTimeS, hw);
                    simTimeS += 0.01;
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                }
            });

            const auto connDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
            while (!client.IsConnected() && std::chrono::steady_clock::now() < connDeadline)
            {
                client.Poll();
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            TEST_EXPECT_TRUE(ctx, client.IsConnected());

            if (client.IsConnected())
            {
                std::vector<CalibrationActionSpec> actions;
                std::string err;
                TEST_EXPECT_TRUE(ctx, client.RequestActionsBlocking(2000, actions, &err));
                TEST_EXPECT_TRUE(ctx, actions.size() >= 6);

                PreflightReport pf;
                const std::string args = R"({"durationS": 1.6, "voltageV": 5.5, "wheelsOffGround": true, "heartbeatTimeoutS": 0.6})";
                TEST_EXPECT_TRUE(ctx, client.RunPreflightBlocking("steer_air", args, 2000, pf, &err));
                TEST_EXPECT_TRUE(ctx, pf.passed);

                TEST_EXPECT_TRUE(ctx, client.StartActionBlocking("steer_air", args, 2000, &err));

                std::vector<CalibrationLogSample> allLive;
                const auto runDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
                while (std::chrono::steady_clock::now() < runDeadline)
                {
                    client.SendHeartbeat();
                    client.Poll();
                    std::vector<CalibrationLogSample> batch;
                    client.DrainLiveSamples(batch);
                    allLive.insert(allLive.end(), batch.begin(), batch.end());
                    if (client.HasStatus() && client.GetLatestStatus().state == SupervisorState::Completed)
                    {
                        break;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }

                TEST_EXPECT_TRUE(ctx, client.HasStatus());
                TEST_EXPECT_TRUE(ctx, client.GetLatestStatus().state == SupervisorState::Completed);
                TEST_EXPECT_TRUE(ctx, client.GetLatestStatus().bundleAvailable);
                TEST_EXPECT_TRUE(ctx, !client.GetLatestStatus().bundleAcked);
                TEST_EXPECT_TRUE(ctx, allLive.size() >= 3);

                client.InjectReceiveChunkDropOnce(0);
                client.InjectReceiveChunkDropOnce(2);

                CalibrationLogBundle downloaded;
                TEST_EXPECT_TRUE(ctx, client.DownloadBundleWithRetriesBlocking(3000, 4, downloaded, &err));
                TEST_EXPECT_TRUE(ctx, downloaded.robotName == "NT4LoopbackBot");
                TEST_EXPECT_TRUE(ctx, downloaded.samples.size() >= 20);
                TEST_EXPECT_TRUE(ctx, sup.IsBundleAcked());
            }

            keepRunning.store(false);
            serverThread.join();
            client.Disconnect();
            host.Stop();
        }
    }
}
