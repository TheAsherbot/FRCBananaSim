#include "SharedMemoryBridgeTest.h"
#include "Bridge/SharedMemoryBridge.h"
#include "Bridge/SimDeviceDispatcher.h"
#include <chrono>
#include <iostream>
#include <memory>
namespace FRCBananaSim::Tests {
void RunSharedMemoryBridgeTest(TestContext& ctx) {
    std::cout << "[TEST] SharedMemoryBridgeTest: protocol round trip\n";
    auto dispatcher = std::make_shared<Bridge::SimDeviceDispatcher>();
    dispatcher->RegisterMotor(0, 0, "talonfx", "canivore", false);
    dispatcher->RegisterMotor(1, 4, "talonfx", "canivore", true);
    dispatcher->RegisterCANcoder(22, 0, "canivore", false, -0.054443359375);
    dispatcher->RegisterIMU(24, "pigeon2", "canivore");

    Bridge::SharedMemoryBridge bridge("Local\\BananaSimSharedStateTest");
    bridge.SetDispatcher(dispatcher);
    TEST_EXPECT_TRUE(ctx, bridge.Start());
    auto* state = bridge.StateForTest();
    TEST_EXPECT_TRUE(ctx, state != nullptr);
    if (!state) return;
    TEST_EXPECT_EQ(ctx, static_cast<int>(state->magic), static_cast<int>(Bridge::Shared::kMagic));
    TEST_EXPECT_EQ(ctx, static_cast<int>(state->version), 1);

    // Simulate extension publishing commands.
    Bridge::Shared::CommandFrame commands{};
    commands.dsFlags = 1U | 4U | 16U;
    commands.count = 2;
    commands.entries[0].kind = Bridge::Shared::DeviceKind::TalonFX;
    commands.entries[0].id = 0;
    commands.entries[0].flags = 1U;
    commands.entries[0].motorVoltage = 3.25;
    commands.entries[1].kind = Bridge::Shared::DeviceKind::TalonFX;
    commands.entries[1].id = 1;
    commands.entries[1].flags = 1U;
    commands.entries[1].motorVoltage = 6.0;
    Bridge::Shared::Publish(state->commandSequence, state->commands, commands);
    state->clientHeartbeatNs.store(static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count()));
    TEST_EXPECT_TRUE(ctx, bridge.IsClientConnected());

    Control::SimInputs inputs{};
    TEST_EXPECT_TRUE(ctx, bridge.UpdateInputs(inputs));
    TEST_EXPECT_NEAR(ctx, inputs.motorCommands[0].demand, 3.25, 1e-9);
    TEST_EXPECT_NEAR(ctx, inputs.motorCommands[4].demand, -6.0, 1e-9); // inverted drive
    TEST_EXPECT_TRUE(ctx, bridge.DriverStationEnabled());
    TEST_EXPECT_TRUE(ctx, bridge.TestMode());

    Control::SimOutputs outputs{};
    outputs.batteryTerminalVoltage = 12.1;
    outputs.rotorPositionsRot[0] = 2.5;
    outputs.rotorVelocitiesRps[0] = -4.0;
    outputs.cancoderPositionsRot[0] = 0.25;
    outputs.cancoderVelocitiesRps[0] = 0.5;
    bridge.SendOutputs(outputs);

    Bridge::Shared::FeedbackFrame feedback{};
    uint64_t seen = 0;
    TEST_EXPECT_TRUE(ctx, Bridge::Shared::Read(state->feedbackSequence, state->feedback, feedback, seen));
    TEST_EXPECT_TRUE(ctx, feedback.count >= 4);
    bool foundSteer = false, foundCancoder = false, foundPigeon = false;
    for (uint32_t i = 0; i < feedback.count; ++i) {
        const auto& e = feedback.entries[i];
        if (e.kind == Bridge::Shared::DeviceKind::TalonFX && e.id == 0) {
            foundSteer = true;
            TEST_EXPECT_NEAR(ctx, e.rawPositionRot, 2.5, 1e-9);
            TEST_EXPECT_NEAR(ctx, e.velocityRps, -4.0, 1e-9);
            TEST_EXPECT_NEAR(ctx, e.supplyVoltage, 12.1, 1e-9);
        }
        if (e.kind == Bridge::Shared::DeviceKind::CANcoder && e.id == 22) {
            foundCancoder = true;
            TEST_EXPECT_NEAR(ctx, e.rawPositionRot, 0.25 - (-0.054443359375), 1e-9);
        }
        if (e.kind == Bridge::Shared::DeviceKind::Pigeon2 && e.id == 24) foundPigeon = true;
    }
    TEST_EXPECT_TRUE(ctx, foundSteer);
    TEST_EXPECT_TRUE(ctx, foundCancoder);
    TEST_EXPECT_TRUE(ctx, foundPigeon);
    bridge.Stop();
}
}
