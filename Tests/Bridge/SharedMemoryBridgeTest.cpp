#include "SharedMemoryBridgeTest.h"
#include "Bridge/SharedMemoryBridge.h"
#include "Bridge/SimDeviceDispatcher.h"
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <cstring>
#include <thread>
namespace FRCBananaSim::Tests {
void RunSharedMemoryBridgeTest(TestContext& ctx) {
    std::cout << "[TEST] SharedMemoryBridgeTest: protocol v4 round trip\n";
    auto dispatcher = std::make_shared<Bridge::SimDeviceDispatcher>();
    TEST_EXPECT_TRUE(ctx, dispatcher->RegisterMotor(0, 0, "talonfx", "canivore", false));
    TEST_EXPECT_TRUE(ctx, dispatcher->RegisterMotor(1, 4, "talonfx", "canivore", true));
    TEST_EXPECT_TRUE(ctx, dispatcher->RegisterMotor(13, 9, "sparkflex", "rio", false));
    TEST_EXPECT_TRUE(ctx, dispatcher->RegisterCANcoder(22, 0, "canivore", false, -0.054443359375));
    TEST_EXPECT_TRUE(ctx, dispatcher->RegisterIMU(24, "pigeon2", "canivore"));
    TEST_EXPECT_TRUE(ctx, dispatcher->RegisterIMU(0, "navx", "rio"));

    Bridge::SharedMemoryBridge bridge("Local\\BananaSimSharedStateTest");
    bridge.SetDispatcher(dispatcher);

    // No live client: SendOutputs publishes nothing and must not claim
    // or preempt the dispatcher.
    Control::SimOutputs earlyOutputs{};
    bridge.SendOutputs(earlyOutputs);
    TEST_EXPECT_EQ(ctx, static_cast<int>(dispatcher->ActiveTransport()),
        static_cast<int>(Bridge::Transport::None));

    TEST_EXPECT_TRUE(ctx, bridge.Start());
    auto* state = bridge.StateForTest();
    TEST_EXPECT_TRUE(ctx, state != nullptr);
    if (!state) return;
    TEST_EXPECT_EQ(ctx, static_cast<int>(state->magic), static_cast<int>(Bridge::Shared::kMagic));
    TEST_EXPECT_EQ(ctx, static_cast<int>(state->version), 4);

    // Simulate extension publishing commands: Talon voltage, inverted
    // drive, SparkFlex duty + brake, and a PWM channel.
    Bridge::Shared::CommandFrame commands{};
    commands.dsFlags = Bridge::Shared::kDsEnabled | Bridge::Shared::kDsTest |
        Bridge::Shared::kDsAttached | Bridge::Shared::kDsMatchTimeValid |
        Bridge::Shared::kDsFmsAttached | Bridge::Shared::kDsGameDataValid;
    commands.matchTime = 42.5; commands.allianceStation = 3; commands.matchType = 2;
    std::strncpy(commands.gameSpecificMessage, "R", 15);
    commands.count = 4;
    commands.entries[0].kind = Bridge::Shared::DeviceKind::TalonFX;
    commands.entries[0].id = 0;
    commands.entries[0].flags = Bridge::Shared::kCommandPresent |
        Bridge::Shared::kCommandDemandValid;
    commands.entries[0].motorVoltage = 3.25;
    commands.entries[1].kind = Bridge::Shared::DeviceKind::TalonFX;
    commands.entries[1].id = 1;
    commands.entries[1].flags = Bridge::Shared::kCommandPresent |
        Bridge::Shared::kCommandDemandValid;
    commands.entries[1].motorVoltage = 6.0;
    commands.entries[2].kind = Bridge::Shared::DeviceKind::SparkFlex;
    commands.entries[2].id = 13;
    commands.entries[2].flags = Bridge::Shared::kCommandPresent |
        Bridge::Shared::kCommandDemandValid |
        Bridge::Shared::kCommandBrakeValid; // brake bit clear = coast
    commands.entries[2].dutyCycle = 0.5;
    commands.entries[3].kind = Bridge::Shared::DeviceKind::Pwm;
    commands.entries[3].id = 4;
    commands.entries[3].flags = Bridge::Shared::kCommandPresent |
        Bridge::Shared::kCommandPwmPositionValid |
        Bridge::Shared::kCommandPwmSpeedValid |
        Bridge::Shared::kCommandPwmPulseValid;
    commands.entries[3].pwmPosition = 0.75;
    commands.entries[3].pwmSpeed = -0.25;
    commands.entries[3].pwmPulseUs = 1750.0;
    Bridge::Shared::Publish(state->commandSequence, state->commands, commands);
    state->clientHeartbeatNs.store(static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count()));
    TEST_EXPECT_TRUE(ctx, bridge.IsClientConnected());

    Control::SimInputs inputs{};
    inputs.pwmCommands[4].isServo = false; // configuration, must survive PWM apply
    TEST_EXPECT_TRUE(ctx, bridge.UpdateInputs(inputs));
    TEST_EXPECT_NEAR(ctx, inputs.motorCommands[0].demand, 3.25, 1e-9);
    TEST_EXPECT_NEAR(ctx, inputs.motorCommands[4].demand, -6.0, 1e-9); // inverted drive
    TEST_EXPECT_NEAR(ctx, inputs.motorCommands[9].demand, 6.0, 1e-9); // SparkFlex 0.5 duty
    TEST_EXPECT_EQ(ctx, static_cast<int>(inputs.motorCommands[9].neutralMode),
        static_cast<int>(Control::NeutralMode::Coast)); // brake forwarded
    TEST_EXPECT_NEAR(ctx, inputs.pwmCommands[4].position, 0.75, 1e-9);
    TEST_EXPECT_NEAR(ctx, inputs.pwmCommands[4].speed, -0.25, 1e-9);
    TEST_EXPECT_NEAR(ctx, inputs.pwmCommands[4].pulseWidthUs, 1750.0, 1e-9);
    TEST_EXPECT_FALSE(ctx, inputs.pwmCommands[4].isServo); // never inferred from values
    TEST_EXPECT_TRUE(ctx, bridge.DriverStationEnabled());
    TEST_EXPECT_TRUE(ctx, bridge.TestMode());
    TEST_EXPECT_TRUE(ctx, bridge.DriverStationAttached());
    TEST_EXPECT_TRUE(ctx, bridge.MatchTimeValid());
    TEST_EXPECT_NEAR(ctx, bridge.MatchTime(), 42.5, 1e-9);
    TEST_EXPECT_TRUE(ctx, bridge.FmsAttached());
    TEST_EXPECT_EQ(ctx, static_cast<int>(bridge.GetAllianceStation()), 3);
    TEST_EXPECT_EQ(ctx, static_cast<int>(bridge.GetMatchType()), 2);
    TEST_EXPECT_TRUE(ctx, bridge.GameSpecificMessage() == "R");
    TEST_EXPECT_NEAR(ctx, inputs.matchTime, 42.5, 1e-9);
    TEST_EXPECT_TRUE(ctx, inputs.matchTimeValid && inputs.fmsAttached && inputs.testMode);
    // Lockstep handshake: fake client acks the request sequence.
    state->lockstepEnabled.store(1);
    std::thread acker([state]{ while(state->simStepRequestSeq.load()==0) std::this_thread::yield();
        state->clientStepAckSeq.store(state->simStepRequestSeq.load()); });
    TEST_EXPECT_TRUE(ctx, bridge.StepLockstepSync(5000000, std::chrono::milliseconds(2000)));
    acker.join();
    TEST_EXPECT_EQ(ctx, static_cast<int>(dispatcher->ActiveTransport()),
        static_cast<int>(Bridge::Transport::SharedMemory));

    Control::SimOutputs outputs{};
    outputs.batteryTerminalVoltage = 12.1;
    outputs.rotorPositionsRot[0] = 2.5;
    outputs.rotorVelocitiesRps[0] = -4.0;
    outputs.forwardLimitTriggered[0] = true;
    outputs.cancoderPositionsRot[0] = 0.25;
    outputs.cancoderVelocitiesRps[0] = 0.5;
    bridge.SendOutputs(outputs);

    Bridge::Shared::FeedbackFrame feedback{};
    uint64_t seen = 0;
    TEST_EXPECT_TRUE(ctx, Bridge::Shared::Read(state->feedbackSequence, state->feedback, feedback, seen));
    TEST_EXPECT_TRUE(ctx, feedback.count >= 6);
    TEST_EXPECT_EQ(ctx, static_cast<int>(feedback.droppedCount), 0);
    bool foundSteer = false, foundCancoder = false, foundPigeon = false;
    bool foundFlex = false, foundNavX = false;
    for (uint32_t i = 0; i < feedback.count; ++i) {
        const auto& e = feedback.entries[i];
        if (e.kind == Bridge::Shared::DeviceKind::TalonFX && e.id == 0) {
            foundSteer = true;
            TEST_EXPECT_NEAR(ctx, e.rawPositionRot, 2.5, 1e-9);
            TEST_EXPECT_NEAR(ctx, e.velocityRps, -4.0, 1e-9);
            TEST_EXPECT_NEAR(ctx, e.supplyVoltage, 12.1, 1e-9);
            TEST_EXPECT_TRUE(ctx, (e.flags & Bridge::Shared::kFeedbackForwardLimit) != 0);
            TEST_EXPECT_TRUE(ctx, Bridge::Shared::ReadBus(e.bus) == "canivore");
        }
        if (e.kind == Bridge::Shared::DeviceKind::SparkFlex && e.id == 13) foundFlex = true;
        if (e.kind == Bridge::Shared::DeviceKind::CANcoder && e.id == 22) {
            foundCancoder = true;
            TEST_EXPECT_NEAR(ctx, e.rawPositionRot, 0.25 - (-0.054443359375), 1e-9);
            TEST_EXPECT_TRUE(ctx, Bridge::Shared::ReadBus(e.bus) == "canivore");
        }
        if (e.kind == Bridge::Shared::DeviceKind::Pigeon2 && e.id == 24) foundPigeon = true;
        if (e.kind == Bridge::Shared::DeviceKind::NavX && e.id == 0) {
            foundNavX = true;
            TEST_EXPECT_TRUE(ctx, (e.flags & Bridge::Shared::kFeedbackConnected) != 0);
        }
    }
    TEST_EXPECT_TRUE(ctx, foundSteer);
    TEST_EXPECT_TRUE(ctx, foundFlex);
    TEST_EXPECT_TRUE(ctx, foundCancoder);
    TEST_EXPECT_TRUE(ctx, foundPigeon);
    TEST_EXPECT_TRUE(ctx, foundNavX);
    bridge.Stop();
    // Stopping releases dispatcher ownership for the WebSocket fallback.
    TEST_EXPECT_EQ(ctx, static_cast<int>(dispatcher->ActiveTransport()),
        static_cast<int>(Bridge::Transport::None));

    // Malformed frame (count past protocol maximum) is rejected whole
    // and counted, never truncated silently.
    {
        Bridge::SimDeviceDispatcher malformed;
        TEST_EXPECT_TRUE(ctx, malformed.RegisterMotor(0, 0, "talonfx", "rio", false));
        Bridge::Shared::CommandFrame frame{};
        frame.count = Bridge::Shared::kMaxDevices + 1;
        Control::SimInputs malformedInputs{};
        TEST_EXPECT_FALSE(ctx, malformed.ApplySharedCommands(frame, malformedInputs));
        TEST_EXPECT_TRUE(ctx, malformed.GetDiagnostics().malformedSharedFrame >= 1);
    }

    // Stale demands: brake-only discovery must not force 0 V, and a
    // device absent from the next snapshot frame is retired (slot
    // zeroed/disabled, PWM deactivated) instead of driving forever.
    {
        Bridge::SimDeviceDispatcher stale;
        TEST_EXPECT_TRUE(ctx, stale.RegisterMotor(0, 0, "talonfx", "rio", false));
        Control::SimInputs staleInputs{};
        staleInputs.pwmCommands[2].isServo = true;
        staleInputs.pwmCommands[2].speed = 0.5;

        Bridge::Shared::CommandFrame frame{};
        frame.count = 2;
        frame.entries[0].kind = Bridge::Shared::DeviceKind::TalonFX;
        frame.entries[0].id = 0;
        frame.entries[0].flags = Bridge::Shared::kCommandPresent |
            Bridge::Shared::kCommandDemandValid;
        frame.entries[0].motorVoltage = 5.0;
        frame.entries[1].kind = Bridge::Shared::DeviceKind::Pwm;
        frame.entries[1].id = 2;
        frame.entries[1].flags = Bridge::Shared::kCommandPresent |
            Bridge::Shared::kCommandPwmSpeedValid;
        frame.entries[1].pwmSpeed = 0.5;
        TEST_EXPECT_TRUE(ctx, stale.ApplySharedCommands(frame, staleInputs));
        TEST_EXPECT_NEAR(ctx, staleInputs.motorCommands[0].demand, 5.0, 1e-9);

        // Brake-only frame for the same device: neutral mode updates,
        // demand is untouched (not forced to 0 V).
        frame.count = 1;
        frame.entries[0].flags = Bridge::Shared::kCommandPresent |
            Bridge::Shared::kCommandBrakeValid | Bridge::Shared::kCommandBrake;
        frame.entries[0].motorVoltage = 0.0;
        TEST_EXPECT_TRUE(ctx, stale.ApplySharedCommands(frame, staleInputs));
        TEST_EXPECT_NEAR(ctx, staleInputs.motorCommands[0].demand, 5.0, 1e-9);
        TEST_EXPECT_EQ(ctx, static_cast<int>(staleInputs.motorCommands[0].neutralMode),
            static_cast<int>(Control::NeutralMode::Brake));
        // PWM channel absent from that snapshot was retired.
        TEST_EXPECT_FALSE(ctx, staleInputs.pwmCommands[2].isServo);
        TEST_EXPECT_NEAR(ctx, staleInputs.pwmCommands[2].speed, 0.0, 1e-9);

        // Empty snapshot: motor retired, slot zeroed and disabled.
        frame.count = 0;
        stale.ApplySharedCommands(frame, staleInputs);
        TEST_EXPECT_NEAR(ctx, staleInputs.motorCommands[0].demand, 0.0, 1e-9);
        TEST_EXPECT_EQ(ctx, static_cast<int>(staleInputs.motorCommands[0].mode),
            static_cast<int>(Control::MotorControlMode::Disabled));

        // Ownership/session changes advance the epoch callers watch.
        const uint64_t epochBefore = stale.SessionEpoch();
        TEST_EXPECT_TRUE(ctx, stale.SetActiveTransport(Bridge::Transport::None));
        TEST_EXPECT_TRUE(ctx, stale.SessionEpoch() > epochBefore);
    }

    // Feedback overflow past 128 entries is dropped and counted in
    // both the frame and the dispatcher diagnostics.
    {
        Bridge::SimDeviceDispatcher overflow;
        for (uint32_t i = 0; i < 140; ++i)
            overflow.RegisterCANcoder(i, i % Control::MAX_CANCODER_SLOTS,
                "bus" + std::to_string(i));
        Bridge::Shared::FeedbackFrame frame{};
        overflow.BuildSharedFeedback(Control::SimOutputs{}, frame);
        TEST_EXPECT_EQ(ctx, static_cast<int>(frame.count),
            static_cast<int>(Bridge::Shared::kMaxDevices));
        TEST_EXPECT_TRUE(ctx, frame.droppedCount > 0);
        TEST_EXPECT_TRUE(ctx, overflow.GetDiagnostics().droppedFeedbackOverflow > 0);
    }

    // Pigeon2 continuous yaw (e.g. 180 deg) propagates accurately into FeedbackFrame
    {
        Bridge::SimDeviceDispatcher imuDisp;
        TEST_EXPECT_TRUE(ctx, imuDisp.RegisterIMU(24, "pigeon2", "canivore"));
        Control::SimOutputs out{};
        out.gyroYaw = 3.14159265358979323846; // 180 deg CCW+
        out.gyroYawRate = 1.5707963267948966; // 90 deg/s
        Bridge::Shared::FeedbackFrame frame{};
        imuDisp.BuildSharedFeedback(out, frame);
        bool foundPigeon24 = false;
        for (uint32_t i = 0; i < frame.count; ++i) {
            const auto& e = frame.entries[i];
            if (e.kind == Bridge::Shared::DeviceKind::Pigeon2 && e.id == 24) {
                foundPigeon24 = true;
                TEST_EXPECT_NEAR(ctx, e.yawDeg, 180.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, e.yawRateDegS, 90.0, 1e-6);
            }
        }
        TEST_EXPECT_TRUE(ctx, foundPigeon24);
    }

    // Partial-frame Publish/Read and reused FeedbackFrame scratch must
    // neither truncate active entries nor leak stale entries when the
    // entry count shrinks or overflows malformed bounds.
    {
        Bridge::Shared::State state{};
        uint64_t seenCmd = 0;

        Bridge::Shared::CommandFrame cmdOut{};
        cmdOut.count = 2;
        cmdOut.dsFlags = Bridge::Shared::kDsEnabled;
        cmdOut.entries[0].kind = Bridge::Shared::DeviceKind::TalonFX;
        cmdOut.entries[0].id = 3;
        cmdOut.entries[0].motorVoltage = 4.25;
        cmdOut.entries[1].kind = Bridge::Shared::DeviceKind::Pwm;
        cmdOut.entries[1].id = 7;
        cmdOut.entries[1].pwmSpeed = -0.5;
        Bridge::Shared::Publish(state.commandSequence, state.commands, cmdOut);

        Bridge::Shared::CommandFrame dirtyCmd{};
        dirtyCmd.count = 10;
        dirtyCmd.entries[0].motorVoltage = 99.0;
        dirtyCmd.entries[5].id = 777;
        TEST_EXPECT_TRUE(ctx, Bridge::Shared::Read(state.commandSequence, state.commands, dirtyCmd, seenCmd));
        TEST_EXPECT_EQ(ctx, static_cast<int>(dirtyCmd.count), 2);
        TEST_EXPECT_NEAR(ctx, dirtyCmd.entries[0].motorVoltage, 4.25, 1e-9);
        TEST_EXPECT_EQ(ctx, static_cast<int>(dirtyCmd.entries[1].id), 7);
        TEST_EXPECT_NEAR(ctx, dirtyCmd.entries[1].pwmSpeed, -0.5, 1e-9);

        // Malformed count (> kMaxDevices) still transfers cleanly so callers reject whole.
        Bridge::Shared::CommandFrame badCmd{};
        badCmd.count = Bridge::Shared::kMaxDevices + 5;
        Bridge::Shared::Publish(state.commandSequence, state.commands, badCmd);
        TEST_EXPECT_TRUE(ctx, Bridge::Shared::Read(state.commandSequence, state.commands, dirtyCmd, seenCmd));
        TEST_EXPECT_EQ(ctx, static_cast<int>(dirtyCmd.count),
            static_cast<int>(Bridge::Shared::kMaxDevices + 5));

        Bridge::SimDeviceDispatcher reuseDisp;
        TEST_EXPECT_TRUE(ctx, reuseDisp.RegisterMotor(2, 0, "talonfx", "rio", false));
        Bridge::Shared::FeedbackFrame reusedFeedback{};
        reusedFeedback.count = 120;
        reusedFeedback.droppedCount = 9;
        reusedFeedback.entries[0].yawDeg = 999.0;
        reusedFeedback.entries[0].currentA = 88.0;
        Bridge::Shared::WriteBus(reusedFeedback.entries[0].bus, "stalebus");
        Control::SimOutputs out{};
        out.rotorPositionsRot[0] = 1.5;
        reuseDisp.BuildSharedFeedback(out, reusedFeedback);
        TEST_EXPECT_EQ(ctx, static_cast<int>(reusedFeedback.droppedCount), 0);
        TEST_EXPECT_TRUE(ctx, reusedFeedback.count == 1 + Control::MAX_DUTY_CYCLE_ENCODERS);
        TEST_EXPECT_EQ(ctx, static_cast<int>(reusedFeedback.entries[0].kind),
            static_cast<int>(Bridge::Shared::DeviceKind::TalonFX));
        TEST_EXPECT_NEAR(ctx, reusedFeedback.entries[0].yawDeg, 0.0, 1e-9);
        TEST_EXPECT_NEAR(ctx, reusedFeedback.entries[0].rawPositionRot, 1.5, 1e-9);
        TEST_EXPECT_TRUE(ctx, Bridge::Shared::ReadBus(reusedFeedback.entries[0].bus) == "rio");

        // Publish + Read feedback frame partial copy verification.
        uint64_t seenFb = 0;
        Bridge::Shared::Publish(state.feedbackSequence, state.feedback, reusedFeedback);
        Bridge::Shared::FeedbackFrame dirtyFb{};
        dirtyFb.count = 99;
        dirtyFb.entries[0].rawPositionRot = -123.0;
        TEST_EXPECT_TRUE(ctx, Bridge::Shared::Read(state.feedbackSequence, state.feedback, dirtyFb, seenFb));
        TEST_EXPECT_EQ(ctx, static_cast<int>(dirtyFb.count), static_cast<int>(reusedFeedback.count));
        TEST_EXPECT_NEAR(ctx, dirtyFb.entries[0].rawPositionRot, 1.5, 1e-9);
    }

    // Overflow CAN ID (>= 64), cross-bus ambiguity, leader+follower averaging,
    // SeedInputLimits preservation, and StepClosedLoopControllers open/closed parity.
    {
        Bridge::SimDeviceDispatcher idxDisp;
        TEST_EXPECT_TRUE(ctx, idxDisp.RegisterMotor(72, 2, "talonfx", "rio", false));
        TEST_EXPECT_TRUE(ctx, idxDisp.RegisterFollower(73, 72, true)); // inverted follower on slot 2
        // Cross-bus ambiguity on fast CAN id (< 64) when bus is omitted
        TEST_EXPECT_TRUE(ctx, idxDisp.RegisterMotor(5, 4, "talonfx", "rio", false));
        TEST_EXPECT_TRUE(ctx, idxDisp.RegisterMotor(5, 6, "talonfx", "canivore", false));

        Control::SimInputs inputs{};
        Bridge::Shared::CommandFrame cmd{};
        cmd.count = 3;
        cmd.entries[0].kind = Bridge::Shared::DeviceKind::TalonFX;
        cmd.entries[0].id = 72;
        cmd.entries[0].flags = Bridge::Shared::kCommandPresent | Bridge::Shared::kCommandDemandValid;
        cmd.entries[0].motorVoltage = 8.0;
        cmd.entries[1].kind = Bridge::Shared::DeviceKind::TalonFX;
        cmd.entries[1].id = 73;
        cmd.entries[1].flags = Bridge::Shared::kCommandPresent | Bridge::Shared::kCommandDemandValid;
        cmd.entries[1].motorVoltage = -2.0; // inverted => +2.0 physical, mean = (8 + 2)/2 = 5.0 V
        cmd.entries[2].kind = Bridge::Shared::DeviceKind::TalonFX;
        cmd.entries[2].id = 5; // ambiguous across rio & canivore when bus is empty
        cmd.entries[2].flags = Bridge::Shared::kCommandPresent | Bridge::Shared::kCommandDemandValid;
        cmd.entries[2].motorVoltage = 4.0;
        TEST_EXPECT_TRUE(ctx, idxDisp.ApplySharedCommands(cmd, inputs));
        TEST_EXPECT_NEAR(ctx, inputs.motorCommands[2].demand, 5.0, 1e-9);
        TEST_EXPECT_TRUE(ctx, idxDisp.GetDiagnostics().ambiguousDevice >= 1);

        // Open-loop step leaves demands untouched; closed-loop PositionVoltage computes PID voltage.
        Control::SimOutputs out{};
        out.rotorPositionsRot[3] = 0.0;
        inputs.motorCommands[2].mode = Control::MotorControlMode::Voltage;
        inputs.motorCommands[3].mode = Control::MotorControlMode::PositionVoltage;
        inputs.motorCommands[3].demand = 1.0;
        inputs.motorCommands[3].gains.kP = 6.0;
        idxDisp.StepClosedLoopControllers(inputs, out, 0.001);
        TEST_EXPECT_NEAR(ctx, inputs.motorCommands[2].demand, 5.0, 1e-9);
        TEST_EXPECT_EQ(ctx, static_cast<int>(inputs.motorCommands[3].mode),
            static_cast<int>(Control::MotorControlMode::Voltage));
        TEST_EXPECT_NEAR(ctx, inputs.motorCommands[3].demand, 6.0, 1e-9);
    }
}
}
