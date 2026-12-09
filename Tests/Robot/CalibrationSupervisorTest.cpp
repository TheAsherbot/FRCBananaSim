/**
 * @file CalibrationSupervisorTest.cpp
 * @brief Verifies robot calibration supervisor preflight, safety limits, ownership lock, heartbeat watchdog safe-stop,
 *        chunked transfer corruption rejection, packet-drop retry recovery, and live NT4 loopback + BUNDLE_ACK.
 */

#include "Robot/CalibrationSupervisorTest.h"

#include "Calibration/NT4CalibrationBridge.h"
#include "Calibration/RobotCalibrationSupervisor.h"
#include "Calibration/Sha256.h"
#include "../../FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.h"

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
        CalibrationActionArgSpec MakeDoubleArg(
            std::string name,
            double defVal,
            double minVal,
            double maxVal,
            std::string unit,
            std::string desc)
        {
            CalibrationActionArgSpec a;
            a.name = std::move(name);
            a.type = CalibrationArgType::Double;
            a.required = false;
            a.defaultDouble = defVal;
            a.minValue = minVal;
            a.maxValue = maxVal;
            a.unit = std::move(unit);
            a.description = std::move(desc);
            return a;
        }

        CalibrationActionArgSpec MakeBoolArg(std::string name, bool defVal, std::string desc)
        {
            CalibrationActionArgSpec a;
            a.name = std::move(name);
            a.type = CalibrationArgType::Bool;
            a.required = false;
            a.defaultBool = defVal;
            a.description = std::move(desc);
            return a;
        }

        void RegisterSeasonTestActions(
            RobotCalibrationSupervisor& sup,
            int* startCount = nullptr,
            int* periodicCount = nullptr,
            int* stopCount = nullptr)
        {
            RegisteredCalibrationAction intakeTest;
            intakeTest.spec.actionId = "custom_intake_step";
            intakeTest.spec.displayName = "Front Intake Roller Step";
            intakeTest.spec.subsystem = "mechanisms.FrontIntake";
            intakeTest.spec.targetCategory = "intake";
            intakeTest.spec.targetMechanism = "FrontIntake";
            intakeTest.spec.stageLabel = "Intake";
            intakeTest.spec.testType = LogTestType::Intake;
            intakeTest.spec.minDurationS = 1.0;
            intakeTest.spec.maxDurationS = 10.0;
            intakeTest.spec.defaultHeartbeatTimeoutS = 0.5;
            intakeTest.spec.requiresWheelsOffGround = true;
            intakeTest.spec.description = "Runs FrontIntake through IntakeSubsystem::SetPercent() with module clamps intact.";
            intakeTest.spec.purpose = "Identify intake roller inertia and friction without bypassing subsystem interlocks.";
            intakeTest.spec.requiredSetup = "Intake deployed clear of bumpers; no game piece present.";
            intakeTest.spec.hazards = "High-speed silicone rollers; keep hands clear.";
            intakeTest.spec.expectedMotionSummary = "Rollers spin at commanded duty then coast.";
            intakeTest.spec.measuredData = {"mechCmd", "mechPosSI", "mechVelSI", "mechCurrentA", "batteryVoltageV"};
            intakeTest.spec.defaultLimits = {-0.2, 2.2, 1200.0, 80.0, 6.5, 12.0, 12.0};
            intakeTest.spec.args = {
                MakeDoubleArg("durationS", 3.0, 1.0, 10.0, "s", "Test duration"),
                MakeDoubleArg("voltageV", 4.0, 0.5, 10.0, "V", "Module target voltage"),
                MakeBoolArg("wheelsOffGround", true, "Confirm robot clearance"),
                MakeDoubleArg("heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout")
            };
            intakeTest.previewFn = [](const ParsedActionArgs& args) {
                ExpectedMotionPreview p;
                p.estimatedDurationS = args.GetDouble("durationS", 3.0);
                p.peakCommandV = args.GetDouble("voltageV", 4.0);
                p.wheelsOffGround = args.GetBool("wheelsOffGround", true);
                p.summary = "FrontIntake subsystem step & coast.";
                return p;
            };
            intakeTest.onStartFn = [startCount](const ParsedActionArgs&, const CalibrationHardwareState&) {
                if (startCount) ++(*startCount);
            };
            intakeTest.onPeriodicFn = [periodicCount](double, const ParsedActionArgs&, const CalibrationHardwareState&) {
                if (periodicCount) ++(*periodicCount);
            };
            intakeTest.onStopFn = [stopCount]() {
                if (stopCount) ++(*stopCount);
            };
            sup.RegisterAction(std::move(intakeTest));

            RegisteredCalibrationAction diffTest;
            diffTest.spec.actionId = "custom_diff_wrist";
            diffTest.spec.displayName = "Differential Wrist Coupled Sweep";
            diffTest.spec.subsystem = "mechanisms.DiffWrist";
            diffTest.spec.targetCategory = "differential";
            diffTest.spec.targetMechanism = "DiffWrist";
            diffTest.spec.testType = LogTestType::Differential;
            diffTest.spec.minDurationS = 1.0;
            diffTest.spec.maxDurationS = 10.0;
            diffTest.spec.defaultHeartbeatTimeoutS = 0.5;
            diffTest.spec.description = "Sweeps axis A while axis B is held/loaded to measure differential cross-coupling.";
            diffTest.spec.purpose = "Identify cross-axis friction and mesh efficiency.";
            diffTest.spec.requiredSetup = "Wrist centered in free air.";
            diffTest.spec.hazards = "Pinch hazard at wrist bevel housing.";
            diffTest.spec.expectedMotionSummary = "Wrist pitches then rolls safely inside soft limits.";
            diffTest.spec.measuredData = {"mechPosSI", "mechVelSI", "mechPosBSI", "mechVelBSI", "mechCurrentA", "mechCurrentBA"};
            diffTest.spec.defaultLimits = {-0.2, 2.2, 12.0, 80.0, 6.5, 12.0, 12.0};
            diffTest.spec.args = {
                MakeDoubleArg("durationS", 3.0, 1.0, 10.0, "s", "Sweep duration"),
                MakeDoubleArg("voltageV", 3.5, 0.5, 8.0, "V", "Excitation amplitude"),
                MakeDoubleArg("heartbeatTimeoutS", 0.4, 0.1, 2.0, "s", "Watchdog timeout")
            };
            sup.RegisterAction(std::move(diffTest));
        }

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

        // 1. Typed argument validation, preflight checks, motion preview, and empty-by-default registry
        {
            RobotCalibrationSupervisor sup("TestBot");
            TEST_EXPECT_TRUE(ctx, sup.ListActions().empty()); // No hardcoded base-8 tests!
            {
                // LIST_ACTIONS with zero registered tests is a successful
                // synced-empty response the configurator can display,
                // not a fetch failure.
                CalibrationHardwareState listHw = MakeNominalHw();
                std::vector<std::vector<uint8_t>> listChunks;
                ProtocolCommand listCmd;
                listCmd.cmdId = 100;
                listCmd.type = "LIST_ACTIONS";
                const ProtocolResponse listResp = sup.HandleCommand(listCmd, 0.0, listHw, listChunks);
                TEST_EXPECT_TRUE(ctx, listResp.ok);
                std::vector<CalibrationActionSpec> parsed;
                std::string parseErr;
                TEST_EXPECT_TRUE(ctx, CalibrationProtocolCodec::ActionsFromJsonString(
                    listResp.payloadJson, parsed, &parseErr));
                TEST_EXPECT_TRUE(ctx, parsed.empty());
            }
            int startCalls = 0, periodicCalls = 0, stopCalls = 0;
            RegisterSeasonTestActions(sup, &startCalls, &periodicCalls, &stopCalls);
            {
                CalibrationHardwareState listHw = MakeNominalHw();
                std::vector<std::vector<uint8_t>> listChunks;
                ProtocolCommand listCmd;
                listCmd.cmdId = 101;
                listCmd.type = "LIST_ACTIONS";
                const ProtocolResponse listResp = sup.HandleCommand(listCmd, 0.0, listHw, listChunks);
                TEST_EXPECT_TRUE(ctx, listResp.ok);
                std::vector<CalibrationActionSpec> parsed;
                std::string parseErr;
                TEST_EXPECT_TRUE(ctx, CalibrationProtocolCodec::ActionsFromJsonString(
                    listResp.payloadJson, parsed, &parseErr));
                TEST_EXPECT_TRUE(ctx, !parsed.empty());
                TEST_EXPECT_TRUE(ctx, parsed.front().displayName == "Front Intake Roller Step");
            }
            CalibrationHardwareState hw = MakeNominalHw();
            std::vector<std::vector<uint8_t>> chunks;

            ProtocolCommand badCmd;
            badCmd.cmdId = 1;
            badCmd.type = "START_ACTION";
            badCmd.clientId = "cfgA";
            badCmd.sessionId = "s1";
            badCmd.actionId = "custom_intake_step";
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
            pfCmd.actionId = "custom_intake_step";
            pfCmd.argsJson = R"({"voltageV": 5.0, "durationS": 2.0, "wheelsOffGround": true})";
            TEST_EXPECT_TRUE(ctx, !sup.HandleCommand(pfCmd, 0.0, hw, chunks).ok);

            hw.fmsAttached = false;
            pfCmd.cmdId = 4;
            TEST_EXPECT_TRUE(ctx, sup.HandleCommand(pfCmd, 0.0, hw, chunks).ok);

            ExpectedMotionPreview preview;
            std::string err;
            TEST_EXPECT_TRUE(ctx, sup.ComputeExpectedMotionPreview(
                "custom_intake_step", R"({"durationS": 4.0, "voltageV": 3.0})", preview, &err));
            TEST_EXPECT_NEAR(ctx, preview.estimatedDurationS, 4.0, 1e-6);
            TEST_EXPECT_NEAR(ctx, preview.peakCommandV, 3.0, 1e-6);
        }

        // 2. Season-code callback lifecycle, ownership lock, heartbeat watchdog timeout -> immediate SafeStop, and safety limit breach
        {
            RobotCalibrationSupervisor sup("SafetyBot");
            int startCalls = 0, periodicCalls = 0, stopCalls = 0;
            RegisterSeasonTestActions(sup, &startCalls, &periodicCalls, &stopCalls);
            int safeStopCalls = 0;
            sup.SetSafeStopCallback([&]() { ++safeStopCalls; });

            CalibrationHardwareState hw = MakeNominalHw();
            std::vector<std::vector<uint8_t>> chunks;

            ProtocolCommand startCmd;
            startCmd.cmdId = 10;
            startCmd.type = "START_ACTION";
            startCmd.clientId = "ownerClient";
            startCmd.sessionId = "sess1";
            startCmd.actionId = "custom_diff_wrist";
            startCmd.argsJson = R"({"durationS": 3.0, "voltageV": 4.0, "heartbeatTimeoutS": 0.25})";
            TEST_EXPECT_TRUE(ctx, sup.HandleCommand(startCmd, 0.0, hw, chunks).ok);

            // Also verify season-code lifecycle callbacks on custom_intake_step
            {
                RobotCalibrationSupervisor cbSup("CallbackBot");
                int sCnt = 0, pCnt = 0, stCnt = 0;
                RegisterSeasonTestActions(cbSup, &sCnt, &pCnt, &stCnt);
                ProtocolCommand cStart = startCmd;
                cStart.actionId = "custom_intake_step";
                cStart.argsJson = R"({"durationS": 1.2, "voltageV": 4.0, "wheelsOffGround": true})";
                TEST_EXPECT_TRUE(ctx, cbSup.HandleCommand(cStart, 0.0, hw, chunks).ok);
                TEST_EXPECT_EQ(ctx, sCnt, 1);
                cbSup.Step(0.05, hw);
                TEST_EXPECT_EQ(ctx, pCnt, 1);
                cbSup.TriggerEmergencyStop("test stop");
                TEST_EXPECT_EQ(ctx, stCnt, 1);
            }

            sup.Step(0.05, hw);
            TEST_EXPECT_TRUE(ctx, sup.GetStatus(0.05).state == SupervisorState::Running);

            // Idle safe-stop must not call module stop/safe-stop, and isDone
            // completes before the nominal duration.
            {
                RobotCalibrationSupervisor doneSup("DoneBot");
                int doneStopCalls = 0;
                int doneSafeStopCalls = 0;
                doneSup.SetSafeStopCallback([&]() { ++doneSafeStopCalls; });
                doneSup.TriggerEmergencyStop("idle");
                TEST_EXPECT_EQ(ctx, doneSafeStopCalls, 0);
                RegisteredCalibrationAction doneAction;
                doneAction.spec.actionId = "done_action";
                doneAction.spec.minDurationS = 0.1;
                doneAction.spec.maxDurationS = 5.0;
                doneAction.spec.args = {
                    MakeDoubleArg("durationS", 3.0, 0.1, 5.0, "s", "Nominal duration"),
                    MakeDoubleArg("heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout")
                };
                doneAction.isDoneFn = [](double elapsedS, const ParsedActionArgs&, const CalibrationHardwareState&) {
                    return elapsedS >= 0.1;
                };
                doneAction.onStopFn = [&]() { ++doneStopCalls; };
                doneSup.RegisterAction(std::move(doneAction));
                ProtocolCommand doneStart;
                doneStart.cmdId = 20;
                doneStart.type = "START_ACTION";
                doneStart.clientId = "doneClient";
                doneStart.sessionId = "doneSession";
                doneStart.actionId = "done_action";
                doneStart.argsJson = R"({"durationS":3.0,"heartbeatTimeoutS":0.5})";
                TEST_EXPECT_TRUE(ctx, doneSup.HandleCommand(doneStart, 0.0, hw, chunks).ok);
                doneSup.Step(0.05, hw);
                TEST_EXPECT_TRUE(ctx, doneSup.GetStatus(0.05).state == SupervisorState::Running);
                doneSup.Step(0.11, hw);
                TEST_EXPECT_TRUE(ctx, doneSup.GetStatus(0.11).state == SupervisorState::Completed);
                TEST_EXPECT_EQ(ctx, doneStopCalls, 1);
                TEST_EXPECT_EQ(ctx, doneSafeStopCalls, 1);
                doneSup.TriggerEmergencyStop("repeat");
                TEST_EXPECT_EQ(ctx, doneStopCalls, 1);
                TEST_EXPECT_EQ(ctx, doneSafeStopCalls, 1);
            }

            // Steer/drive voltage limits trip on commanded volts.
            {
                RobotCalibrationSupervisor voltSup("VoltBot");
                RegisteredCalibrationAction voltAction;
                voltAction.spec.actionId = "volt_action";
                voltAction.spec.minDurationS = 3.0;
                voltAction.spec.maxDurationS = 5.0;
                voltAction.spec.defaultLimits.maxAbsSteerVoltageV = 6.0;
                voltAction.spec.args = {
                    MakeDoubleArg("heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout")
                };
                voltSup.RegisterAction(std::move(voltAction));
                ProtocolCommand voltStart;
                voltStart.cmdId = 21;
                voltStart.type = "START_ACTION";
                voltStart.clientId = "voltClient";
                voltStart.sessionId = "voltSession";
                voltStart.actionId = "volt_action";
                voltStart.argsJson = R"({"heartbeatTimeoutS":0.5})";
                CalibrationHardwareState voltHw = MakeNominalHw();
                TEST_EXPECT_TRUE(ctx, voltSup.HandleCommand(voltStart, 0.0, voltHw, chunks).ok);
                voltHw.sensors.steerCmds[0].mode = Control::MotorControlMode::Voltage;
                voltHw.sensors.steerCmds[0].demand = 7.0;
                voltSup.Step(0.05, voltHw);
                TEST_EXPECT_TRUE(ctx, voltSup.GetStatus(0.05).state == SupervisorState::Fault);
            }

            // Competing client rejected
            ProtocolCommand hijackCmd = startCmd;
            hijackCmd.cmdId = 11;
            hijackCmd.clientId = "rogueClient";
            hijackCmd.sessionId = "rogueSess";
            TEST_EXPECT_TRUE(ctx, !sup.HandleCommand(hijackCmd, 0.06, hw, chunks).ok);
            hijackCmd.type = "ABORT";
            TEST_EXPECT_TRUE(ctx, !sup.HandleCommand(hijackCmd, 0.06, hw, chunks).ok);

            sup.HandleHeartbeat({"ownerClient", "sess1", 2}, 0.20);
            sup.Step(0.22, hw);
            TEST_EXPECT_TRUE(ctx, sup.GetStatus(0.22).state == SupervisorState::Running);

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
            sup.Step(1.05, hw);
            TEST_EXPECT_TRUE(ctx, sup.GetStatus(1.05).state == SupervisorState::Running);
            hw.sensors.mechPosSI = 3.1; // exceeds defaultLimits maxPositionSI=2.2
            const auto outLimit = sup.Step(1.10, hw);
            TEST_EXPECT_TRUE(ctx, !outLimit.outputsActive);
            TEST_EXPECT_TRUE(ctx, sup.GetStatus(1.10).state == SupervisorState::Fault);
            TEST_EXPECT_TRUE(ctx, !sup.GetStatus(1.10).safetyLimitsOk);
        }

        // 3. Chunk slicing, missing chunk detection, corruption rejection, and valid reassembly
        {
            CalibrationLogBundle orig = MakeDummyBundle(180);
            orig.samples[0].mechCmd.mode = Control::MotorControlMode::PositionVoltage;
            orig.samples[0].mechCmd.supplyCurrentLimit = 33.0;
            orig.samples[0].steerCmds[0].supplyCurrentLimit = 22.0;
            const std::string jsonStr = LogBundleImporter::ToJsonString(orig);
            {
                CalibrationLogBundle roundTripped;
                std::string loadErr;
                TEST_EXPECT_TRUE(ctx, LogBundleImporter::LoadFromJsonString(jsonStr, roundTripped, &loadErr));
                TEST_EXPECT_TRUE(ctx, roundTripped.samples[0].mechCmd.mode == Control::MotorControlMode::PositionVoltage);
                TEST_EXPECT_NEAR(ctx, roundTripped.samples[0].mechCmd.supplyCurrentLimit, 33.0, 1e-9);
                TEST_EXPECT_NEAR(ctx, roundTripped.samples[0].steerCmds[0].supplyCurrentLimit, 22.0, 1e-9);
            }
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

        // 4. Full live NT4 client-server loopback: LIST (v2 metadata) -> PREFLIGHT -> START + HEARTBEAT + LIVE -> DROP + RETRY -> BUNDLE_ACK
        {
            RobotCalibrationSupervisor sup("NT4LoopbackBot");
            RegisterSeasonTestActions(sup);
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
                    hw.sensors.mechPosBSI = 0.25 * simTimeS;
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
                TEST_EXPECT_EQ(ctx, actions.size(), static_cast<size_t>(2));
                TEST_EXPECT_TRUE(ctx, !actions[0].purpose.empty());
                TEST_EXPECT_TRUE(ctx, !actions[0].hazards.empty());
                TEST_EXPECT_TRUE(ctx, !actions[0].requiredSetup.empty());
                TEST_EXPECT_TRUE(ctx, !actions[0].measuredData.empty());
                TEST_EXPECT_EQ(ctx, actions[0].targetCategory, "intake");
                TEST_EXPECT_EQ(ctx, actions[0].targetMechanism, "FrontIntake");

                PreflightReport pf;
                const std::string args = R"({"durationS": 1.6, "voltageV": 5.5, "wheelsOffGround": true, "heartbeatTimeoutS": 0.6})";
                TEST_EXPECT_TRUE(ctx, client.RunPreflightBlocking("custom_intake_step", args, 2000, pf, &err));
                TEST_EXPECT_TRUE(ctx, pf.passed);

                TEST_EXPECT_TRUE(ctx, client.StartActionBlocking("custom_intake_step", args, 2000, &err));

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

        // 7. Standalone zero-dependency BananaCalibrationAgent.h NT4 loopback interoperability
        {
            namespace AgentNS = ::FRCBananaSim::RobotIntegration;
            AgentNS::BananaCalibrationAgent agent("StandaloneBot", true);
            int safeStopCalls = 0;
            int periodicCalls = 0;
            agent.SetSafeStopCallback([&]() { ++safeStopCalls; });

            AgentNS::CalibrationActionSpec spec;
            spec.actionId = "standalone_intake_step";
            spec.displayName = "Standalone Intake Step";
            spec.subsystem = "mechanisms.FrontIntake";
            spec.targetCategory = "intake";
            spec.targetMechanism = "FrontIntake";
            spec.testType = AgentNS::LogTestType::Intake;
            spec.minDurationS = 0.5;
            spec.maxDurationS = 10.0;
            spec.defaultHeartbeatTimeoutS = 0.6;
            spec.description = "Self-contained C++ agent loopback test";
            spec.purpose = "Verify standalone BananaCalibrationAgent.h over NT4 v2";
            spec.measuredData = {"vbat", "mechPos", "mechVel", "mechCur"};
            spec.args = {
                AgentNS::CalibrationActionArgSpec::DoubleArg("durationS", 1.0, 0.2, 5.0, "s", "Test duration"),
                AgentNS::CalibrationActionArgSpec::DoubleArg("voltage", 6.0, 1.0, 12.0, "V", "Step voltage"),
                AgentNS::CalibrationActionArgSpec::DoubleArg("heartbeatTimeoutS", 0.6, 0.1, 2.0, "s", "Watchdog")
            };

            agent.RegisterTest(
                spec,
                [](const AgentNS::ParsedActionArgs&, const AgentNS::CalibrationHardwareState&) {},
                [&](double, const AgentNS::ParsedActionArgs&, const AgentNS::CalibrationHardwareState&) {
                    ++periodicCalls;
                },
                []() {});

            constexpr unsigned int kStandalonePort = 5817;
            agent.StartStandaloneServer("127.0.0.1", kStandalonePort);

            CalibrationNT4Client client("StandaloneTester");
            client.ConnectToHost("127.0.0.1", kStandalonePort);

            std::atomic<bool> keepRunning{true};
            double simTimeS = 0.0;
            std::thread serverThread([&]() {
                while (keepRunning.load())
                {
                    agent.Periodic(simTimeS, true, false, [&](AgentNS::CalibrationLogSample& s) {
                        s.batteryVoltageV = 12.4;
                        s.mechCmd.SetVoltage(6.0);
                        s.mechPosSI = 0.5 * simTimeS;
                        s.mechVelSI = 3.0;
                        s.mechCurrentA = 4.2;
                    });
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
                TEST_EXPECT_EQ(ctx, actions.size(), static_cast<size_t>(1));
                TEST_EXPECT_EQ(ctx, actions[0].actionId, "standalone_intake_step");

                PreflightReport pf;
                const std::string args = R"({"durationS": 0.6, "voltage": 6.0, "heartbeatTimeoutS": 0.6})";
                TEST_EXPECT_TRUE(ctx, client.RunPreflightBlocking("standalone_intake_step", args, 2000, pf, &err));
                TEST_EXPECT_TRUE(ctx, pf.passed);

                TEST_EXPECT_TRUE(ctx, client.StartActionBlocking("standalone_intake_step", args, 2000, &err));

                const auto runDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
                while (std::chrono::steady_clock::now() < runDeadline)
                {
                    client.SendHeartbeat();
                    client.Poll();
                    if (client.HasStatus() && client.GetLatestStatus().state == SupervisorState::Completed)
                    {
                        break;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }

                TEST_EXPECT_TRUE(ctx, client.HasStatus());
                TEST_EXPECT_TRUE(ctx, client.GetLatestStatus().state == SupervisorState::Completed);
                TEST_EXPECT_TRUE(ctx, client.GetLatestStatus().bundleAvailable);
                TEST_EXPECT_TRUE(ctx, periodicCalls >= 5);
                TEST_EXPECT_TRUE(ctx, safeStopCalls >= 1);

                CalibrationLogBundle downloaded;
                TEST_EXPECT_TRUE(ctx, client.DownloadBundleWithRetriesBlocking(3000, 4, downloaded, &err));
                TEST_EXPECT_TRUE(ctx, downloaded.robotName == "StandaloneBot");
                TEST_EXPECT_TRUE(ctx, downloaded.samples.size() >= 10);
                TEST_EXPECT_TRUE(ctx, agent.IsBundleAcked());
            }

            keepRunning.store(false);
            serverThread.join();
            client.Disconnect();
            agent.Stop();
        }
    }
}
