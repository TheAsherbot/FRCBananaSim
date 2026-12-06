#include "SharedMemoryBridgeTest.h"
#include "Bridge/SharedMemoryBridge.h"
#include "Bridge/SimDeviceDispatcher.h"
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
namespace FRCBananaSim::Tests {
void RunSharedMemoryBridgeTest(TestContext& ctx) {
    std::cout << "[TEST] SharedMemoryBridgeTest: protocol v2 round trip\n";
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
    TEST_EXPECT_EQ(ctx, static_cast<int>(state->version), 2);

    // Simulate extension publishing commands: Talon voltage, inverted
    // drive, SparkFlex duty + brake, and a PWM channel.
    Bridge::Shared::CommandFrame commands{};
    commands.dsFlags = Bridge::Shared::kDsEnabled | Bridge::Shared::kDsTest |
        Bridge::Shared::kDsAttached;
    commands.count = 4;
    commands.entries[0].kind = Bridge::Shared::DeviceKind::TalonFX;
    commands.entries[0].id = 0;
    commands.entries[0].flags = Bridge::Shared::kCommandPresent;
    commands.entries[0].motorVoltage = 3.25;
    commands.entries[1].kind = Bridge::Shared::DeviceKind::TalonFX;
    commands.entries[1].id = 1;
    commands.entries[1].flags = Bridge::Shared::kCommandPresent;
    commands.entries[1].motorVoltage = 6.0;
    commands.entries[2].kind = Bridge::Shared::DeviceKind::SparkFlex;
    commands.entries[2].id = 13;
    commands.entries[2].flags = Bridge::Shared::kCommandPresent |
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
}
}
