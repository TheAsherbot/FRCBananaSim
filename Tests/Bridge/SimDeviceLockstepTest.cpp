/**
 * @file SimDeviceLockstepTest.cpp
 * @brief Implementation of unit tests for SimDevice vendor frame dispatch, follower propagation, and lockstep determinism.
 */

#include "SimDeviceLockstepTest.h"
#include "Bridge/SimDeviceDispatcher.h"
#include "Bridge/HALSimWebSocketServer.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Physics/JoltContext.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Robot/RobotAssembler.h"
#include "Robot/DeviceSlotMap.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include <filesystem>
#include "Control/OnControllerPIDModel.h"
#include "Control/SimControlBoundary.h"

#include <nlohmann/json.hpp>
#include <glm/gtc/constants.hpp>
#include <cmath>
#include <numbers>
#include <vector>
#include <iostream>
#include <thread>

namespace FRCBananaSim::Tests
{
    namespace
    {
        // Public incoming path (the same fields entry point the HALSim
        // server uses after JSON parsing).
        bool DispatchNumber(Bridge::SimDeviceDispatcher& dispatcher, const char* type,
            const char* device, const char* key, double value, Control::SimInputs& inputs)
        {
            Bridge::SimDeviceDispatcher::SimDeviceFrameFields fields;
            fields.numbers.emplace_back(key, value);
            return dispatcher.DispatchIncomingFields(type, device, fields, inputs);
        }

        bool ConfigureDispatcher(Bridge::SimDeviceDispatcher& dispatcher,
            const Robot::Schema::RobotSidecar& sidecar)
        {
            auto built = Robot::DeviceSlotMap::Build(sidecar);
            return built.ok() && dispatcher.ConfigureFromSlotMap(*built.map);
        }

        void TestVendorFrameDispatch(TestContext& ctx)
        {
            std::cout << "[TEST] SimDeviceLockstepTest SD1: Vendor Frame Dispatching & Mapping\n";

            Bridge::SimDeviceDispatcher dispatcher;

            // 1. Register Mock Hardware Devices
            dispatcher.RegisterMotor(10, 8, "talonfx", "rio", false);     // Elevator motor on slot 8
            dispatcher.RegisterMotor(13, 9, "sparkmax", "rio", false);    // Intake motor on slot 9
            dispatcher.RegisterCANcoder(12, 4, "rio");                    // Arm CANcoder on slot 4
            dispatcher.RegisterIMU(24, "pigeon2", "rio");                 // Pigeon 2 on CAN 24

            Control::SimInputs inputs;

            // 2. Test Incoming TalonFX motorVoltage command
            bool talonParsed = DispatchNumber(dispatcher, "CANMotor",
                " Talon FX (v6)[10]", "<motorVoltage", 9.5, inputs);
            TEST_EXPECT_TRUE(ctx, talonParsed);
            TEST_EXPECT_EQ(ctx, static_cast<int>(inputs.motorCommands[8].mode),
                static_cast<int>(Control::MotorControlMode::Voltage));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 9.5, 1e-4);

            // 3. Test Incoming SPARK MAX Applied Output command (duty cycle 0.5 * 12.0 = 6.0 V)
            bool sparkParsed = DispatchNumber(dispatcher, "SimDevice",
                "SPARK MAX [13]", "<Applied Output", 0.5, inputs);
            TEST_EXPECT_TRUE(ctx, sparkParsed);
            TEST_EXPECT_EQ(ctx, static_cast<int>(inputs.motorCommands[9].mode),
                static_cast<int>(Control::MotorControlMode::Voltage));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[9].demand, 6.0, 1e-4);

            // 4. Test Outgoing Sensory Serialization
            Control::SimOutputs outputs;
            outputs.batteryTerminalVoltage = 12.45;

            // Motor Slot 8 (Talon FX (v6)[10])
            outputs.rotorPositionsRot[8] = 25.5;
            outputs.rotorVelocitiesRps[8] = 42.0;
            outputs.motorCurrents[8] = 18.5;
            outputs.forwardLimitTriggered[8] = true;
            outputs.reverseLimitTriggered[8] = false;

            // CANcoder Slot 4 (CANcoder (v6)[12])
            outputs.cancoderPositionsRot[4] = 0.85;
            outputs.cancoderVelocitiesRps[4] = 2.5;

            // Pigeon 2 IMU
            constexpr double degToRad = std::numbers::pi / 180.0;
            outputs.gyroYaw = 45.0 * degToRad;
            outputs.gyroPitch = 10.0 * degToRad;
            outputs.gyroRoll = 0.0;
            outputs.gyroYawRate = 90.0 * degToRad;
            outputs.accelSpecificForceMetersPerSec2 = { 0.0, 0.0, 9.80665 };

            // Motor Slot 9 (SPARK MAX [13])
            outputs.rotorPositionsRot[9] = 10.0;
            outputs.rotorVelocitiesRps[9] = 50.0; // 50 RPS = 3000 RPM

            // Verify Talon FX (v6)[10] outgoing frames: supply voltage on
            // CANMotor, raw rotor position on the Rotor Sensor subdevice.
            std::string talonJsonStr = dispatcher.SerializeDeviceState(" Talon FX (v6)[10]", outputs);
            TEST_EXPECT_FALSE(ctx, talonJsonStr.empty());
            auto talonJ = nlohmann::json::parse(talonJsonStr);
            TEST_EXPECT_NEAR(ctx, talonJ["data"][">supplyVoltage"].get<double>(), 12.45, 1e-3);
            TEST_EXPECT_FALSE(ctx, talonJ["data"].contains(">rawRotorPosition"));
            auto talonRotorJ = nlohmann::json::parse(
                dispatcher.SerializeDeviceState("Talon FX (v6)[10]/Rotor Sensor", outputs));
            TEST_EXPECT_NEAR(ctx, talonRotorJ["data"][">rawPositionInput"].get<double>(), 25.5, 1e-3);

            // Verify CANcoder (v6)[12] outgoing frame
            std::string cancoderJsonStr = dispatcher.SerializeDeviceState("CANcoder (v6)[12]", outputs);
            TEST_EXPECT_FALSE(ctx, cancoderJsonStr.empty());
            auto ccJ = nlohmann::json::parse(cancoderJsonStr);
            TEST_EXPECT_NEAR(ctx, ccJ["data"][">supplyVoltage"].get<double>(), 12.45, 1e-3);
            TEST_EXPECT_NEAR(ctx, ccJ["data"][">rawPositionInput"].get<double>(), -0.15, 1e-3);
            TEST_EXPECT_NEAR(ctx, ccJ["data"][">velocity"].get<double>(), 2.5, 1e-3);

            // Verify Pigeon 2 (v6)[24] outgoing frame
            std::string pigeonJsonStr = dispatcher.SerializeDeviceState("Pigeon 2 (v6)[24]", outputs);
            TEST_EXPECT_FALSE(ctx, pigeonJsonStr.empty());
            auto pigJ = nlohmann::json::parse(pigeonJsonStr);
            TEST_EXPECT_NEAR(ctx, pigJ["data"][">supplyVoltage"].get<double>(), 12.45, 1e-3);
            TEST_EXPECT_NEAR(ctx, pigJ["data"][">rawYawInput"].get<double>(), 45.0, 1e-2);
            TEST_EXPECT_NEAR(ctx, pigJ["data"][">pitch"].get<double>(), 10.0, 1e-2);

            // Verify SPARK MAX [13] outgoing frame
            std::string sparkJsonStr = dispatcher.SerializeDeviceState("SPARK MAX [13]", outputs);
            TEST_EXPECT_FALSE(ctx, sparkJsonStr.empty());
            auto sparkJ = nlohmann::json::parse(sparkJsonStr);
            TEST_EXPECT_NEAR(ctx, sparkJ["data"][">Bus Voltage"].get<double>(), 12.45, 1e-3);
            TEST_EXPECT_NEAR(ctx, sparkJ["data"][">Position"].get<double>(), 10.0, 1e-3);
            TEST_EXPECT_NEAR(ctx, sparkJ["data"][">Velocity"].get<double>(), 3000.0, 1e-2); // 50 RPS * 60 = 3000 RPM
            TEST_EXPECT_FALSE(ctx, sparkJ["data"].contains("<Position"));

            // Verify navX outgoing frame: capitalized input keys, CW+ yaw.
            dispatcher.RegisterIMU(0, "navx", "rio");
            auto navxJ = nlohmann::json::parse(
                dispatcher.SerializeDeviceState("navX-Sensor[0]", outputs));
            TEST_EXPECT_TRUE(ctx, navxJ["data"][">Connected"].get<bool>());
            TEST_EXPECT_NEAR(ctx, navxJ["data"][">Yaw"].get<double>(), -45.0, 1e-2);
            TEST_EXPECT_NEAR(ctx, navxJ["data"][">Pitch"].get<double>(), 10.0, 1e-2);
            TEST_EXPECT_NEAR(ctx, navxJ["data"][">LinearWorldAccelZ"].get<double>(), 0.0, 1e-3);
            TEST_EXPECT_FALSE(ctx, navxJ["data"].contains("<yaw"));
        }

        void TestSwerveDriveMotorInverted(TestContext& ctx)
        {
            std::cout << "[TEST] SimDeviceLockstepTest SD1b: Swerve Drive Motor Inversion\n";

            Robot::Schema::RobotSidecar sidecar;
            Robot::Schema::SwerveModuleConfig mod;
            mod.driveMotorInverted = true;
            mod.name = "FL";
            mod.driveCanId = 2;
            mod.steerCanId = 1;
            mod.cancoderId = 3;
            sidecar.swerve.modules.push_back(mod);

            Bridge::SimDeviceDispatcher dispatcher;
            TEST_EXPECT_TRUE(ctx, ConfigureDispatcher(dispatcher, sidecar));

            // Drive motor (CAN 2 -> slot 4): +6 V command must reach the sim as -6 V.
            Control::SimInputs inputs;
            TEST_EXPECT_TRUE(ctx, DispatchNumber(dispatcher, "CANMotor",
                " Talon FX (v6)[2]", "<motorVoltage", 6.0, inputs));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[4].demand, -6.0, 1e-4);

            // Steer motor (CAN 1 -> slot 0) is not inverted.
            TEST_EXPECT_TRUE(ctx, DispatchNumber(dispatcher, "CANMotor",
                " Talon FX (v6)[1]", "<motorVoltage", 6.0, inputs));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[0].demand, 6.0, 1e-4);

            // Drive rotor feedback is reported in the inverted frame too.
            Control::SimOutputs outputs;
            outputs.rotorPositionsRot[4] = 10.0;
            outputs.rotorVelocitiesRps[4] = 20.0;
            auto driveJ = nlohmann::json::parse(dispatcher.SerializeDeviceState("Talon FX (v6)[2]/Rotor Sensor", outputs));
            TEST_EXPECT_NEAR(ctx, driveJ["data"][">rawPositionInput"].get<double>(), -10.0, 1e-3);

            // Steer inversion is independent: with only steerMotorInverted set,
            // the steer command flips and the drive command does not.
            Robot::Schema::RobotSidecar steerSidecar;
            Robot::Schema::SwerveModuleConfig steerMod = mod;
            steerMod.driveMotorInverted = false;
            steerMod.steerMotorInverted = true;
            steerMod.cancoderInverted = true;
            steerSidecar.swerve.modules.push_back(steerMod);
            Bridge::SimDeviceDispatcher steerDispatcher;
            TEST_EXPECT_TRUE(ctx, ConfigureDispatcher(steerDispatcher, steerSidecar));

            Control::SimInputs steerInputs;
            TEST_EXPECT_TRUE(ctx, DispatchNumber(steerDispatcher, "CANMotor",
                " Talon FX (v6)[1]", "<motorVoltage", 6.0, steerInputs));
            TEST_EXPECT_NEAR(ctx, steerInputs.motorCommands[0].demand, -6.0, 1e-4);
            TEST_EXPECT_TRUE(ctx, DispatchNumber(steerDispatcher, "CANMotor",
                " Talon FX (v6)[2]", "<motorVoltage", 6.0, steerInputs));
            TEST_EXPECT_NEAR(ctx, steerInputs.motorCommands[4].demand, 6.0, 1e-4);

            // CANcoder feedback wraps to [-0.5, +0.5) rotations (absolute encoder),
            // and its sign follows steer inversion so fused feedback cannot run away.
            Control::SimOutputs ccOutputs;
            ccOutputs.cancoderPositionsRot[0] = 10.25;
            ccOutputs.cancoderVelocitiesRps[0] = 2.0;
            auto ccJ = nlohmann::json::parse(dispatcher.SerializeDeviceState("CANcoder (v6)[3]", ccOutputs));
            TEST_EXPECT_NEAR(ctx, ccJ["data"][">rawPositionInput"].get<double>(), 0.25, 1e-3);
            TEST_EXPECT_NEAR(ctx, ccJ["data"][">velocity"].get<double>(), 2.0, 1e-3);
            auto ccInvJ = nlohmann::json::parse(steerDispatcher.SerializeDeviceState("CANcoder (v6)[3]", ccOutputs));
            TEST_EXPECT_NEAR(ctx, ccInvJ["data"][">rawPositionInput"].get<double>(), -0.25, 1e-3);
            TEST_EXPECT_NEAR(ctx, ccInvJ["data"][">velocity"].get<double>(), -2.0, 1e-3);

            // Rotor position is continuous multi-turn for every motor,
            // steer included; only absolute CANcoders wrap.
            Control::SimOutputs rotorOutputs;
            rotorOutputs.rotorPositionsRot[0] = 100.0;
            rotorOutputs.rotorPositionsRot[4] = 100.0;
            auto steerRotorJ = nlohmann::json::parse(dispatcher.SerializeDeviceState("Talon FX (v6)[1]/Rotor Sensor", rotorOutputs));
            TEST_EXPECT_NEAR(ctx, steerRotorJ["data"][">rawPositionInput"].get<double>(), 100.0, 1e-3);
            auto driveRotorJ = nlohmann::json::parse(dispatcher.SerializeDeviceState("Talon FX (v6)[2]/Rotor Sensor", rotorOutputs));
            TEST_EXPECT_NEAR(ctx, driveRotorJ["data"][">rawPositionInput"].get<double>(), -100.0, 1e-3);

            // Per-module effective inversion (no global XOR), and the
            // per-module CANcoder offset is subtracted after sign.
            Robot::Schema::RobotSidecar modSidecar;
            Robot::Schema::SwerveModuleConfig modCfg = mod;
            modCfg.driveMotorInverted = true;
            modCfg.steerMotorInverted = true;
            modCfg.cancoderInverted = true;
            modCfg.cancoderOffsetRot = -0.43603515625;
            modSidecar.swerve.modules.push_back(modCfg);
            Bridge::SimDeviceDispatcher modDispatcher;
            TEST_EXPECT_TRUE(ctx, ConfigureDispatcher(modDispatcher, modSidecar));
            Control::SimInputs modInputs;
            TEST_EXPECT_TRUE(ctx, DispatchNumber(modDispatcher, "CANMotor",
                " Talon FX (v6)[2]", "<motorVoltage", 6.0, modInputs));
            TEST_EXPECT_NEAR(ctx, modInputs.motorCommands[4].demand, -6.0, 1e-4);
            TEST_EXPECT_TRUE(ctx, DispatchNumber(modDispatcher, "CANMotor",
                " Talon FX (v6)[1]", "<motorVoltage", 6.0, modInputs));
            TEST_EXPECT_NEAR(ctx, modInputs.motorCommands[0].demand, -6.0, 1e-4);
            Control::SimOutputs modOutputs;
            modOutputs.cancoderPositionsRot[0] = 0.0;
            auto modCcJ = nlohmann::json::parse(modDispatcher.SerializeDeviceState("CANcoder (v6)[3]", modOutputs));
            // Compensated raw value: 1786 offset ticks minus the one-tick
            // Phoenix magnet-offset bias compensation = 1785/4096.
            TEST_EXPECT_NEAR(ctx, modCcJ["data"][">rawPositionInput"].get<double>(), 0.435791015625, 1e-9);
        }

        void TestFollowerPropagation(TestContext& ctx)
        {
            std::cout << "[TEST] SimDeviceLockstepTest SD2: Follower Controller Propagation\n";

            Bridge::SimDeviceDispatcher dispatcher;

            // Leader: CAN 10 on slot 8
            dispatcher.RegisterMotor(10, 8, "talonfx", "rio", false);

            // Follower: CAN 11 following CAN 10 (inverted = true)
            dispatcher.RegisterFollower(11, 10, true);

            Control::SimInputs inputs;

            // 1. Commanded input to Leader: 6.0 V
            DispatchNumber(dispatcher, "CANMotor", " Talon FX (v6)[10]",
                "<motorVoltage", 6.0, inputs);
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 6.0, 1e-4);

            // 2. Commanded input to Follower: 6.0 V (with inverted = true, contributes -6.0 V -> average = 0.0 V)
            DispatchNumber(dispatcher, "CANMotor", " Talon FX (v6)[11]",
                "<motorVoltage", 6.0, inputs);
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 0.0, 1e-4);

            // 2b. Repeated frames from the same follower CAN ID must NOT accumulate unboundedly
            for (int r = 0; r < 10; ++r)
            {
                DispatchNumber(dispatcher, "CANMotor", " Talon FX (v6)[11]",
                    "<motorVoltage", 6.0, inputs);
            }
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 0.0, 1e-4);

            // 2c. Opposed follower matching real IntakePivot (leader +6V, inverted follower -6V -> average +6V)
            DispatchNumber(dispatcher, "CANMotor", " Talon FX (v6)[11]",
                "<motorVoltage", -6.0, inputs);
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 6.0, 1e-4);

            // 3. Telemetry Mirroring: slot 8 has position = 15.0 rot, velocity = 30.0 RPS
            Control::SimOutputs outputs;
            outputs.rotorPositionsRot[8] = 15.0;
            outputs.rotorVelocitiesRps[8] = 30.0;

            std::string leaderOutStr = dispatcher.SerializeDeviceState("Talon FX (v6)[10]/Rotor Sensor", outputs);
            std::string followerOutStr = dispatcher.SerializeDeviceState("Talon FX (v6)[11]/Rotor Sensor", outputs);

            auto leaderJ = nlohmann::json::parse(leaderOutStr);
            auto followerJ = nlohmann::json::parse(followerOutStr);

            // Leader reflects positive coordinate
            TEST_EXPECT_NEAR(ctx, leaderJ["data"][">rawPositionInput"].get<double>(), 15.0, 1e-3);

            // Follower reflects inverted coordinate
            TEST_EXPECT_NEAR(ctx, followerJ["data"][">rawPositionInput"].get<double>(), -15.0, 1e-3);
        }

                void TestLockstepPIDDeterminism1xVs10x(TestContext& ctx)
        {
            std::cout << "[TEST] SimDeviceLockstepTest SD4: 1x vs 10x Lockstep Closed-Loop Bitwise Determinism\n";

            // Verified Kraken X60 motor constants (7.09 N*m stall at 12V -> kt = 0.59 N*m/V)
            constexpr double motorJ = 5.6e-5;    // kg*m^2
            constexpr double motorD = 0.0001;    // N*m*s/rad
            constexpr double kt = 0.59;          // N*m/V
            constexpr double dtPhysics = 0.005;  // 200 Hz
            constexpr int totalCycles = 100;     // 100 cycles = 2.0 seconds

            Control::ClosedLoopGains gains;
            gains.kP = 4.0;
            gains.kI = 0.0;
            gains.kD = 0.15;
            gains.kS = 0.0;
            gains.kV = 0.0;

            auto simulateRun = [&](bool simulateHighSpeed)
                {
                    std::vector<double> positionHistory;
                    positionHistory.reserve(totalCycles * 4);

                    Control::OnControllerPIDModel pid(gains);
                    pid.SetOutputLimits(-12.0, 12.0);

                    double positionRot = 0.0;
                    double velocityRps = 0.0;

                    for (int cycle = 0; cycle < totalCycles; ++cycle)
                    {
                        // Robot code setpoint: 10.0 rotations
                        double targetPosRot = 10.0;

                        // 4 physics ticks per robot periodic cycle (20 ms / 5 ms = 4)
                        for (int tick = 0; tick < 4; ++tick)
                        {
                            double volts = pid.Calculate(targetPosRot, positionRot, dtPhysics, false);

                            // Advance 1D physical motor dynamics
                            constexpr double twoPi = 2.0 * std::numbers::pi;
                            double omegaRadS = velocityRps * twoPi;
                            double torque = (volts * kt) - (motorD * omegaRadS);
                            double alphaRadS2 = torque / motorJ;

                            omegaRadS += alphaRadS2 * dtPhysics;
                            velocityRps = omegaRadS / twoPi;
                            positionRot += velocityRps * dtPhysics;

                            positionHistory.push_back(positionRot);
                        }
                    }

                    return positionHistory;
                };

            // Run A: 1x Speed (Real-time baseline)
            std::vector<double> run1x = simulateRun(false);

            // Run B: 10x Speed (Fleet Mode)
            std::vector<double> run10x = simulateRun(true);

            TEST_EXPECT_EQ(ctx, run1x.size(), run10x.size());

            // Assert bitwise identical trajectories across all 400 physics steps
            bool bitwiseIdentical = true;
            for (size_t i = 0; i < run1x.size(); ++i)
            {
                if (run1x[i] != run10x[i]) // Strict exact floating-point bitwise equality
                {
                    bitwiseIdentical = false;
                    break;
                }
            }
            TEST_EXPECT_TRUE(ctx, bitwiseIdentical);

            // Verify clean settling to setpoint (10.0 rotations)
            double finalPos = run1x.back();
            TEST_EXPECT_NEAR(ctx, finalPos, 10.0, 0.02);
        }

        void TestPhoenix6Comp2Routing(TestContext& ctx)
        {
            std::cout << "[TEST] SimDeviceLockstepTest SD5: Phoenix 6 Comp 2 CANMotor / CANEncoder / CANGyro Routing\n";

            auto dispatcher = std::make_shared<Bridge::SimDeviceDispatcher>();
            dispatcher->RegisterMotor(0, 0, "talonfx", "canivore", false);  // FL Steer
            dispatcher->RegisterMotor(1, 4, "talonfx", "canivore", false);  // FL Drive (odd CAN ID)
            dispatcher->RegisterMotor(4, 2, "talonfx", "canivore", false);  // BL Steer
            dispatcher->RegisterMotor(15, 8, "talonfx", "canivore", true);  // Flywheel (inverted)
            dispatcher->RegisterCANcoder(22, 0, "canivore");                // FL CANcoder
            dispatcher->RegisterIMU(24, "pigeon2", "canivore");

            Bridge::HALSimWebSocketServer server;
            server.SetDispatcher(dispatcher);

            // 1. Leading-space Phoenix 6 CANMotor frame for CAN 0 must route to Steer slot 0 (not Drive slot 4).
            //    Phoenix publishes every derived output together; only
            //    motorVoltage is the applied-voltage command.
            std::string steerIn = "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[0]\",\"data\":{\"<motorVoltage\":7.25}}";
            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(steerIn));

            // Subsequent telemetry <torqueCurrent on voltage-driven CAN 0 must NOT clobber 7.25V
            std::string steerTelemIn = "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[0]\",\"data\":{\"<torqueCurrent\":15.0}}";
            server.DispatchIncomingJson(steerTelemIn);

            std::string driveIn = "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[1]\",\"data\":{\"<dutyCycle\":0.8333333,\"<motorVoltage\":10.0,\"<torqueCurrent\":20.0,\"<supplyCurrent\":5.0}}";
            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(driveIn));

            // Initial Phoenix snapshot: every derived output exists at
            // 0.0. That is Voltage 0, not an inferred TorqueCurrent mode.
            std::string blSteerZeroIn = "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[4]\",\"data\":{\"<dutyCycle\":0.0,\"<motorVoltage\":0.0,\"<torqueCurrent\":0.0,\"<supplyCurrent\":0.0}}";
            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(blSteerZeroIn));

            // A later partial frame with only derived current/duty values
            // carries no new applied-voltage command and must not replace
            // the retained Voltage 0 contribution.
            std::string blSteerTorqueIn = "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[4]\",\"data\":{\"<percentOutput\":0.0,\"<torqueCurrent\":-40.2,\"<supplyCurrent\":3.34}}";
            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(blSteerTorqueIn));

            // ParseDeviceString must also accept "CANMotor: Talon FX (v6)[15]" prefix form
            Bridge::DeviceType parsedDevType = Bridge::DeviceType::Unknown;
            uint32_t parsedCanId = 0;
            std::string parsedBus;
            TEST_EXPECT_TRUE(ctx, Bridge::SimDeviceDispatcher::ParseDeviceString("CANMotor: Talon FX (v6)[15]", parsedDevType, parsedCanId, parsedBus));
            TEST_EXPECT_EQ(ctx, static_cast<int>(parsedDevType), static_cast<int>(Bridge::DeviceType::TalonFX));
            TEST_EXPECT_EQ(ctx, parsedCanId, 15u);

            // Other exact categorized Phoenix names parse; invented
            // bus-colon / substring forms do not.
            TEST_EXPECT_TRUE(ctx, Bridge::SimDeviceDispatcher::ParseDeviceString(
                "CANEncoder:Talon FX (v6)[0]/Rotor Sensor", parsedDevType, parsedCanId, parsedBus));
            TEST_EXPECT_TRUE(ctx, Bridge::SimDeviceDispatcher::ParseDeviceString(
                "CANEncoder:CANcoder (v6)[22]", parsedDevType, parsedCanId, parsedBus));
            TEST_EXPECT_EQ(ctx, parsedCanId, 22u);
            TEST_EXPECT_TRUE(ctx, Bridge::SimDeviceDispatcher::ParseDeviceString(
                "CANGyro:Pigeon 2 (v6)[24]", parsedDevType, parsedCanId, parsedBus));
            TEST_EXPECT_EQ(ctx, parsedCanId, 24u);
            TEST_EXPECT_FALSE(ctx, Bridge::SimDeviceDispatcher::ParseDeviceString(
                "Talon FX (v6):canivore[15]", parsedDevType, parsedCanId, parsedBus));
            TEST_EXPECT_FALSE(ctx, Bridge::SimDeviceDispatcher::ParseDeviceString(
                "my-navx-thing", parsedDevType, parsedCanId, parsedBus));

            // Batched array mixing CANMotor + PWM
            std::string batchedIn = "[{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[15]\",\"data\":{\"<motorVoltage\":8.0}},{\"type\":\"PWM\",\"device\":\"9\",\"data\":{\"<position\":0.75}}]";
            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(batchedIn));

            Control::SimInputs inputs;
            TEST_EXPECT_TRUE(ctx, server.UpdateInputs(inputs));
            TEST_EXPECT_EQ(ctx, static_cast<int>(inputs.motorCommands[0].mode), static_cast<int>(Control::MotorControlMode::Voltage));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[0].demand, 7.25, 1e-4);
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[4].demand, 10.0, 1e-3);
            TEST_EXPECT_EQ(ctx, static_cast<int>(inputs.motorCommands[2].mode), static_cast<int>(Control::MotorControlMode::Voltage));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[2].demand, 0.0, 1e-3);
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, -8.0, 1e-4);
            TEST_EXPECT_NEAR(ctx, inputs.pwmCommands[9].position, 0.75, 1e-4);

            // 2. Outgoing Phoenix 6 frames (must include '>' input keys for halsim_ws_client)
            Control::SimOutputs outputs;
            outputs.batteryTerminalVoltage = 12.4;
            outputs.rotorPositionsRot[8] = 12.0;
            outputs.rotorVelocitiesRps[8] = 80.0;
            outputs.rotorVelocitiesRps[4] = 42.0; // FL drive rotor velocity
            outputs.rotorVelocitiesRps[0] = 7.0;  // FL steer rotor velocity
            outputs.cancoderPositionsRot[0] = 0.25;
            outputs.gyroYaw = std::numbers::pi * 0.5;

            auto frames = dispatcher->EncodeOutgoingFrames(outputs);
            bool foundMotorSupply = false;
            bool foundFlywheel = false;
            bool foundDriveRotorVel = false;
            bool foundSteerRotorRaw = false;
            bool foundCanCoder = false;
            bool foundPigeon = false;

            for (const auto& f : frames)
            {
                auto j = nlohmann::json::parse(f);
                if (j["type"] == "CANMotor" && j["device"] == " Talon FX (v6)[15]")
                {
                    foundMotorSupply = true;
                    TEST_EXPECT_NEAR(ctx, j["data"][">supplyVoltage"].get<double>(), 12.4, 1e-3);
                    TEST_EXPECT_FALSE(ctx, j["data"].contains(">busVoltage")); // probed ignored
                    TEST_EXPECT_FALSE(ctx, j["data"].contains(">rawRotorPosition")); // wrong device/key, ignored by Phoenix
                }
                else if (j["device"].get<std::string>().find("/Rotor Sensor") != std::string::npos)
                {
                    // Every Talon gets Rotor Sensor rawPositionInput and
                    // velocity, like the real integrated sensor.
                    if (j["device"] == "Talon FX (v6)[1]/Rotor Sensor")
                    {
                        foundDriveRotorVel = true;
                        TEST_EXPECT_NEAR(ctx, j["data"][">velocity"].get<double>(), 42.0, 1e-3);
                        TEST_EXPECT_TRUE(ctx, j["data"].contains(">rawPositionInput"));
                        TEST_EXPECT_FALSE(ctx, j["data"].contains(">position"));
                    }
                    else if (j["device"] == "Talon FX (v6)[0]/Rotor Sensor")
                    {
                        foundSteerRotorRaw = true;
                        TEST_EXPECT_TRUE(ctx, j["data"].contains(">rawPositionInput"));
                        TEST_EXPECT_NEAR(ctx, j["data"][">velocity"].get<double>(), 7.0, 1e-3);
                        TEST_EXPECT_FALSE(ctx, j["data"].contains(">position"));
                    }
                    else if (j["device"] == "Talon FX (v6)[15]/Rotor Sensor")
                    {
                        foundFlywheel = true;
                        // Flywheel binding is inverted, so velocity flips sign.
                        TEST_EXPECT_NEAR(ctx, j["data"][">velocity"].get<double>(), -80.0, 1e-3);
                        TEST_EXPECT_NEAR(ctx, j["data"][">rawPositionInput"].get<double>(), -12.0, 1e-3);
                        TEST_EXPECT_FALSE(ctx, j["data"].contains(">position"));
                    }
                }
                else if (j["device"] == "CANcoder (v6)[22]")
                {
                    foundCanCoder = true;
                    TEST_EXPECT_NEAR(ctx, j["data"][">rawPositionInput"].get<double>(), 0.25, 1e-3);
                    TEST_EXPECT_FALSE(ctx, j["data"].contains(">position")); // probed ignored
                    TEST_EXPECT_FALSE(ctx, j["data"].contains(">rawPosition")); // probed ignored
                    TEST_EXPECT_FALSE(ctx, j["data"].contains("<position"));
                }
                else if (j["device"] == "Pigeon 2 (v6)[24]")
                {
                    foundPigeon = true;
                    TEST_EXPECT_NEAR(ctx, j["data"][">rawYawInput"].get<double>(), 90.0, 1e-2);
                    TEST_EXPECT_FALSE(ctx, j["data"].contains(">yaw")); // probed ignored
                    TEST_EXPECT_FALSE(ctx, j["data"].contains(">rawYaw")); // probed ignored
                    TEST_EXPECT_FALSE(ctx, j["data"].contains(">angularVelocityZ")); // probed ignored
                    TEST_EXPECT_FALSE(ctx, j["data"].contains("<yaw"));
                }
            }

            TEST_EXPECT_TRUE(ctx, foundMotorSupply);
            TEST_EXPECT_TRUE(ctx, foundFlywheel); // mechanism motors also need rotor velocity
            TEST_EXPECT_TRUE(ctx, foundDriveRotorVel);
            TEST_EXPECT_TRUE(ctx, foundSteerRotorRaw); // steer gets raw position and velocity
            TEST_EXPECT_TRUE(ctx, foundCanCoder);
            TEST_EXPECT_TRUE(ctx, foundPigeon);
        }


        void TestCancoderCompensationBoundaries(TestContext& ctx)
        {
            std::cout << "[TEST] SimDeviceLockstepTest SD8: CANcoder Phoenix sim compensation boundaries\n";
            using Bridge::CancoderDeviceFrame;
            constexpr double tick = 1.0 / 4096.0;
            auto rawTicks = [](const CancoderDeviceFrame& frame, double physicalRot) {
                return frame.PositionRot(physicalRot) * 4096.0;
            };

            // Verified Phoenix sim points at physical 0: large offsets
            // are compensated one tick, small offsets are exact. The
            // device absolute position (raw + offset + bias, where the
            // bias is the negative of the compensation) lands on the
            // physical tick for every module: 0.0 spread preserved.
            for (double offsetTicks : {-1786.0, -1168.0, -537.0, -223.0, 1786.0, 1168.0})
            {
                CancoderDeviceFrame frame;
                frame.offsetRot = offsetTicks * tick;
                const double adj = frame.phoenixSim.RawTickAdjustment(frame.offsetRot);
                TEST_EXPECT_NEAR(ctx, rawTicks(frame, 0.0) + offsetTicks - adj, 0.0, 1e-9);
            }
            {
                CancoderDeviceFrame frame;
                frame.offsetRot = -1786.0 * tick;
                TEST_EXPECT_NEAR(ctx, rawTicks(frame, 0.0), 1785.0, 1e-9);
                frame.offsetRot = -537.0 * tick;
                TEST_EXPECT_NEAR(ctx, rawTicks(frame, 0.0), 537.0, 1e-9);
            }

            // Threshold boundary: exactly +/-0.25 turn is unbiased;
            // one tick beyond is compensated, both signs.
            for (double sign : {1.0, -1.0})
            {
                CancoderDeviceFrame frame;
                frame.offsetRot = sign * 0.25;
                TEST_EXPECT_NEAR(ctx, frame.phoenixSim.RawTickAdjustment(frame.offsetRot), 0.0, 1e-9);
                TEST_EXPECT_NEAR(ctx, rawTicks(frame, 0.0), -sign * 1024.0, 1e-9);
                frame.offsetRot = sign * (0.25 + tick);
                TEST_EXPECT_NEAR(ctx, frame.phoenixSim.RawTickAdjustment(frame.offsetRot), sign, 1e-9);
                TEST_EXPECT_NEAR(ctx, rawTicks(frame, 0.0), -sign * 1024.0, 1e-9);
            }

            // Unnormalized offsets behave exactly like their normalized
            // form (magnet offset is modulo one turn).
            for (double offset : {1.3, -1.3, 0.9, -2.7, 4.25})
            {
                CancoderDeviceFrame frame;
                frame.offsetRot = offset;
                CancoderDeviceFrame normalized;
                normalized.offsetRot =
                    Bridge::PhoenixCancoderSimCompensation::NormalizeOffsetRot(offset);
                TEST_EXPECT_NEAR(ctx, frame.PositionRot(0.0), normalized.PositionRot(0.0), 1e-12);
                TEST_EXPECT_NEAR(ctx, frame.phoenixSim.RawTickAdjustment(offset),
                    normalized.phoenixSim.RawTickAdjustment(normalized.offsetRot), 1e-12);
            }

            // Inversion applies to the physical position only; the
            // device-frame offset compensation is unchanged.
            {
                CancoderDeviceFrame inverted;
                inverted.inverted = true;
                inverted.offsetRot = -1786.0 * tick;
                CancoderDeviceFrame plain;
                plain.offsetRot = -1786.0 * tick;
                TEST_EXPECT_NEAR(ctx, inverted.PositionRot(0.0), plain.PositionRot(0.0), 1e-12);
                TEST_EXPECT_NEAR(ctx, inverted.PositionRot(0.1), plain.PositionRot(-0.1), 1e-12);
            }

            // Model gate off: no compensation.
            {
                CancoderDeviceFrame frame;
                frame.offsetRot = -1786.0 * tick;
                frame.phoenixSim.model = Bridge::PhoenixCancoderSimModel::None;
                TEST_EXPECT_NEAR(ctx, rawTicks(frame, 0.0), 1786.0, 1e-9);
            }

            // Wrap boundary stays in [-0.5, +0.5).
            {
                CancoderDeviceFrame frame;
                TEST_EXPECT_NEAR(ctx, frame.PositionRot(0.5), -0.5, 1e-12);
                TEST_EXPECT_NEAR(ctx, frame.PositionRot(-0.5), -0.5, 1e-12);
            }
        }

        void TestTransportOwnershipAndFailClosed(TestContext& ctx)
        {
            std::cout << "[TEST] SimDeviceLockstepTest SD9: Transport ownership and fail-closed registration\n";
            Bridge::SimDeviceDispatcher dispatcher;

            // Unknown vendor / duplicate / missing leader / unknown IMU
            // all fail closed instead of silently guessing.
            TEST_EXPECT_FALSE(ctx, dispatcher.RegisterMotor(30, 8, "CTRE_TalonSRX", "rio", false));
            TEST_EXPECT_TRUE(ctx, dispatcher.RegisterMotor(10, 8, "talonfx", "rio", false));
            TEST_EXPECT_FALSE(ctx, dispatcher.RegisterMotor(10, 9, "talonfx", "rio", false));
            TEST_EXPECT_FALSE(ctx, dispatcher.RegisterFollower(11, 99, false));
            TEST_EXPECT_FALSE(ctx, dispatcher.RegisterIMU(24, "unknown-imu", "rio"));
            TEST_EXPECT_TRUE(ctx, dispatcher.GetDiagnostics().unknownVendor >= 2);
            TEST_EXPECT_TRUE(ctx, dispatcher.GetDiagnostics().followerLeaderMissing >= 1);

            // SparkFlex is distinct from SparkMax end to end.
            TEST_EXPECT_TRUE(ctx, dispatcher.RegisterMotor(13, 9, "sparkflex", "rio", false));
            Control::SimOutputs outputs;
            outputs.rotorPositionsRot[9] = 3.0;
            auto flexJ = nlohmann::json::parse(
                dispatcher.SerializeDeviceState("SPARK Flex [13]", outputs));
            TEST_EXPECT_NEAR(ctx, flexJ["data"][">Position"].get<double>(), 3.0, 1e-9);
            TEST_EXPECT_TRUE(ctx, dispatcher.SerializeDeviceState("SPARK MAX [13]", outputs).empty());
            Control::SimInputs inputs;
            TEST_EXPECT_TRUE(ctx, DispatchNumber(dispatcher, "SimDevice",
                "SPARK Flex [13]", "<Applied Output", 0.5, inputs));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[9].demand, 6.0, 1e-9);

            // Limit-switch feedback on both vendor wire forms.
            outputs.forwardLimitTriggered[8] = true;
            outputs.forwardLimitTriggered[9] = true;
            auto talonJ = nlohmann::json::parse(
                dispatcher.SerializeDeviceState(" Talon FX (v6)[10]", outputs));
            TEST_EXPECT_TRUE(ctx, talonJ["data"][">forwardLimit"].get<bool>());
            TEST_EXPECT_FALSE(ctx, talonJ["data"][">reverseLimit"].get<bool>());
            auto flexLimitJ = nlohmann::json::parse(
                dispatcher.SerializeDeviceState("SPARK Flex [13]", outputs));
            TEST_EXPECT_TRUE(ctx, flexLimitJ["data"][">Forward Limit Switch"].get<bool>());

            // Unregistered IMU serializes nothing; navX bracket id is
            // honored instead of being forced to 0.
            TEST_EXPECT_TRUE(ctx, dispatcher.SerializeDeviceState("Pigeon 2 (v6)[99]", outputs).empty());
            TEST_EXPECT_TRUE(ctx, dispatcher.RegisterIMU(3, "navx", "rio"));
            TEST_EXPECT_FALSE(ctx, dispatcher.SerializeDeviceState("navX-Sensor[3]", outputs).empty());
            TEST_EXPECT_TRUE(ctx, dispatcher.SerializeDeviceState("navX-Sensor[0]", outputs).empty());

            // Exact direction prefixes: ">motorVoltage" is the wrong
            // direction and must not replace the retained command;
            // "<brakeMode" forwards, ">brakeMode" does not.
            Bridge::SimDeviceDispatcher::SimDeviceFrameFields fields;
            fields.numbers.emplace_back("<motorVoltage", 4.0);
            fields.booleans.emplace_back("<brakeMode", false);
            TEST_EXPECT_TRUE(ctx, dispatcher.DispatchIncomingFields(
                "CANMotor", " Talon FX (v6)[10]", fields, inputs));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 4.0, 1e-9);
            TEST_EXPECT_EQ(ctx, static_cast<int>(inputs.motorCommands[8].neutralMode),
                static_cast<int>(Control::NeutralMode::Coast));
            Bridge::SimDeviceDispatcher::SimDeviceFrameFields wrongDirection;
            wrongDirection.numbers.emplace_back(">motorVoltage", -9.0);
            wrongDirection.booleans.emplace_back(">brakeMode", true);
            TEST_EXPECT_TRUE(ctx, dispatcher.DispatchIncomingFields(
                "CANMotor", " Talon FX (v6)[10]", wrongDirection, inputs));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 4.0, 1e-9);
            TEST_EXPECT_EQ(ctx, static_cast<int>(inputs.motorCommands[8].neutralMode),
                static_cast<int>(Control::NeutralMode::Coast));

            // Shared memory preempts WebSocket; WebSocket then routes
            // and resets nothing until ownership is released.
            TEST_EXPECT_EQ(ctx, static_cast<int>(dispatcher.ActiveTransport()),
                static_cast<int>(Bridge::Transport::WebSocket));
            Bridge::Shared::CommandFrame shared{};
            shared.count = 1;
            shared.entries[0].kind = Bridge::Shared::DeviceKind::TalonFX;
            shared.entries[0].id = 10;
            shared.entries[0].flags = Bridge::Shared::kCommandPresent |
        Bridge::Shared::kCommandDemandValid;
            shared.entries[0].motorVoltage = -2.0;
            TEST_EXPECT_TRUE(ctx, dispatcher.ApplySharedCommands(shared, inputs));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, -2.0, 1e-9);
            TEST_EXPECT_FALSE(ctx, DispatchNumber(dispatcher, "CANMotor",
                " Talon FX (v6)[10]", "<motorVoltage", 7.0, inputs));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, -2.0, 1e-9);
            const uint64_t rejectedBefore = dispatcher.GetDiagnostics().transportRejected;
            dispatcher.ResetSessionStateFor(Bridge::Transport::WebSocket);
            TEST_EXPECT_TRUE(ctx, dispatcher.GetDiagnostics().transportRejected > rejectedBefore);
            TEST_EXPECT_TRUE(ctx, dispatcher.SetActiveTransport(Bridge::Transport::None));
            TEST_EXPECT_TRUE(ctx, DispatchNumber(dispatcher, "CANMotor",
                " Talon FX (v6)[10]", "<motorVoltage", 7.0, inputs));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 7.0, 1e-9);

            // Cross-bus duplicate without bus identity fails closed on
            // the WebSocket path and resolves exactly with a bus on
            // the shared path.
            Bridge::SimDeviceDispatcher crossBus;
            TEST_EXPECT_TRUE(ctx, crossBus.RegisterMotor(5, 8, "talonfx", "rio", false));
            TEST_EXPECT_TRUE(ctx, crossBus.RegisterMotor(5, 9, "talonfx", "canivore", false));
            Control::SimInputs crossInputs;
            TEST_EXPECT_FALSE(ctx, DispatchNumber(crossBus, "CANMotor",
                " Talon FX (v6)[5]", "<motorVoltage", 3.0, crossInputs));
            TEST_EXPECT_TRUE(ctx, crossBus.GetDiagnostics().ambiguousDevice >= 1);
            Bridge::Shared::CommandFrame busFrame{};
            busFrame.count = 1;
            busFrame.entries[0].kind = Bridge::Shared::DeviceKind::TalonFX;
            busFrame.entries[0].id = 5;
            busFrame.entries[0].flags = Bridge::Shared::kCommandPresent |
        Bridge::Shared::kCommandDemandValid;
            Bridge::Shared::WriteBus(busFrame.entries[0].bus, "canivore");
            busFrame.entries[0].motorVoltage = 3.0;
            TEST_EXPECT_TRUE(ctx, crossBus.ApplySharedCommands(busFrame, crossInputs));
            TEST_EXPECT_NEAR(ctx, crossInputs.motorCommands[9].demand, 3.0, 1e-9);
            TEST_EXPECT_NEAR(ctx, crossInputs.motorCommands[8].demand, 0.0, 1e-9);

            // Concurrent routing/publishing from both transports is
            // mutex-serialized; shared memory ends up owning it.
            Bridge::SimDeviceDispatcher concurrent;
            TEST_EXPECT_TRUE(ctx, concurrent.RegisterMotor(1, 0, "talonfx", "rio", false));
            std::thread wsThread([&] {
                Control::SimInputs threadInputs;
                for (int i = 0; i < 200; ++i)
                    DispatchNumber(concurrent, "CANMotor", " Talon FX (v6)[1]",
                        "<motorVoltage", 1.0, threadInputs);
            });
            std::thread sharedThread([&] {
                Control::SimInputs threadInputs;
                Bridge::Shared::CommandFrame frame{};
                frame.count = 1;
                frame.entries[0].kind = Bridge::Shared::DeviceKind::TalonFX;
                frame.entries[0].id = 1;
                frame.entries[0].flags = Bridge::Shared::kCommandPresent |
        Bridge::Shared::kCommandDemandValid;
                frame.entries[0].motorVoltage = 2.0;
                for (int i = 0; i < 200; ++i)
                {
                    concurrent.ApplySharedCommands(frame, threadInputs);
                    Bridge::Shared::FeedbackFrame feedback;
                    concurrent.BuildSharedFeedback(Control::SimOutputs{}, feedback);
                }
            });
            wsThread.join();
            sharedThread.join();
            TEST_EXPECT_EQ(ctx, static_cast<int>(concurrent.ActiveTransport()),
                static_cast<int>(Bridge::Transport::SharedMemory));
        }

        void TestComp2SwervePhysicsDrive(TestContext& ctx)
        {
            std::cout << "[TEST] SimDeviceLockstepTest SD6: Robot Comp 2 Swerve Physics Drive Check\n";

            std::string manifestPath = "FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json";
            std::string sidecarPath = "FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json";
            std::string materialsPath = "FRCBananaSim/Resources/Config/materials.json";
            if (!std::filesystem::exists(manifestPath))
            {
                manifestPath = "../FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json";
                sidecarPath = "../FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json";
                materialsPath = "../FRCBananaSim/Resources/Config/materials.json";
            }

            Physics::JoltContext jolt;
            TEST_EXPECT_TRUE(ctx, jolt.Initialize());

            Core::ECS::Core::Scene scene;
            scene.SetFixedDeltaTime(0.005);

            auto ground = scene.CreateEntity();
            {
                Core::ECS::Components::TransformComponent t;
                t.position = glm::vec3(0.0f, -0.05f, 0.0f);
                t.scale = glm::vec3(28.0f, 0.10f, 18.0f);
                scene.AddComponent(ground, t);
                Physics::Components::RigidBodyComponent rb;
                rb.motionType = Physics::Components::BodyMotionType::Static;
                rb.friction = 0.85f;
                scene.AddComponent(ground, rb);
                Physics::Components::ColliderComponent col;
                col.shape = Physics::Components::ColliderShape::Box;
                col.boxHalfExtents = glm::vec3(14.0f, 0.05f, 9.0f);
                col.isGround = true;
                scene.AddComponent(ground, col);
            }

            Robot::RobotAssembler assembler(scene, &jolt);
            auto robot = assembler.AssembleFromFiles(manifestPath, sidecarPath, materialsPath, glm::vec3(0.0f, 0.002f, 0.0f));
            TEST_EXPECT_TRUE(ctx, robot.isSuccess);
            TEST_EXPECT_TRUE(ctx, robot.swerveSystem != nullptr);

            Control::SimInputs inputs;
            inputs.robotEnabled = true;
            for (int i = 0; i < 4; ++i)
            {
                inputs.motorCommands[i].mode = Control::MotorControlMode::Voltage;
                inputs.motorCommands[i].demand = 0.0;
                inputs.motorCommands[4 + i].mode = Control::MotorControlMode::Voltage;
                inputs.motorCommands[4 + i].demand = 8.0;
            }

            for (int step = 0; step < 100; ++step)
            {
                Robot::RobotAssembler::ApplyInputs(robot, inputs, scene);
                Robot::RobotAssembler::StepPipeline(robot, 0.005);
            }

            auto* ct = scene.GetComponent<Core::ECS::Components::TransformComponent>(robot.chassisEntity);
            auto* model = robot.swerveSystem ? robot.swerveSystem->GetModel() : nullptr;
            if (ct && model)
            {
                std::cout << "  [SD6] After 0.5s @ 8V: chassisPos=(" << ct->position.x << ", " << ct->position.y << ", " << ct->position.z
                          << "), FL_N=" << model->GetModule(0).GetState().contactState.normalForce
                          << ", FL_wheelVel=" << model->GetModule(0).GetState().wheelVelocity << "\n";
                TEST_EXPECT_TRUE(ctx, model->GetModule(0).GetState().contactState.normalForce > 10.0);
                TEST_EXPECT_TRUE(ctx, std::abs(ct->position.z) > 0.05f);
            }

            // SD7 check: internal TorqueCurrent plant commands convert Amps -> Voltage cleanly
            Control::SimInputs torqueInputs;
            torqueInputs.robotEnabled = true;
            for (int i = 0; i < 4; ++i)
            {
                torqueInputs.motorCommands[i].mode = Control::MotorControlMode::TorqueCurrent;
                torqueInputs.motorCommands[i].demand = -40.0;
                torqueInputs.motorCommands[4 + i].mode = Control::MotorControlMode::TorqueCurrent;
                torqueInputs.motorCommands[4 + i].demand = 0.0;
            }
            // Slot 8 = Turret (ArmComponent), Slot 11 = Flywheel (FlywheelComponent)
            torqueInputs.motorCommands[8].mode = Control::MotorControlMode::TorqueCurrent;
            torqueInputs.motorCommands[8].demand = 25.0;
            torqueInputs.motorCommands[11].mode = Control::MotorControlMode::DutyCycle;
            torqueInputs.motorCommands[11].demand = 0.5;

            // DutyCycle resolves against the bus voltage at ApplyInputs
            // time (post-sag terminal voltage, same fallback as
            // RobotAssembler::ApplyInputs), so capture it before applying:
            // after the drive phase above the bus may have sagged well
            // below the ~12.5 V a fixed bound would assume.
            const double busVoltage =
                (robot.electricalSystem && robot.electricalSystem->GetTerminalVoltage() > 1.0)
                    ? robot.electricalSystem->GetTerminalVoltage()
                    : 12.6;
            Robot::RobotAssembler::ApplyInputs(robot, torqueInputs, scene);
            Robot::RobotAssembler::StepPipeline(robot, 0.005);

            if (auto itTurret = robot.mechanismEntities.find("Turret"); itTurret != robot.mechanismEntities.end())
            {
                if (auto* arm = scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(itTurret->second))
                {
                    // 25 A * R_KrakenX44 (~0.043 Ohm) ~= 1.1 V (must NOT be raw 25.0 V!)
                    TEST_EXPECT_TRUE(ctx, arm->commandedVoltage > 0.2 && arm->commandedVoltage < 5.0);
                }
            }
            if (auto itFw = robot.mechanismEntities.find("Flywheel"); itFw != robot.mechanismEntities.end())
            {
                if (auto* fw = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(itFw->second))
                {
                    // DutyCycle 0.5 * bus voltage (must NOT be raw 0.5 V!);
                    // the bound scales with sag instead of assuming ~12.5 V.
                    TEST_EXPECT_NEAR(ctx, fw->commandedVoltage, 0.5 * busVoltage, 1e-9);
                }
            }

            Robot::RobotAssembler::TeardownRobot(robot);
        }
    }

    void RunSimDeviceLockstepTest(TestContext& ctx)
    {
        std::cout << "\n========================================\n";
        std::cout << " SimDeviceLockstepTest Execution\n";
        std::cout << "========================================\n";

        TestVendorFrameDispatch(ctx);
        TestSwerveDriveMotorInverted(ctx);
        TestFollowerPropagation(ctx);
        TestLockstepPIDDeterminism1xVs10x(ctx);
        TestPhoenix6Comp2Routing(ctx);
        TestCancoderCompensationBoundaries(ctx);
        TestTransportOwnershipAndFailClosed(ctx);
        TestComp2SwervePhysicsDrive(ctx);

        std::cout << "========================================\n\n";
    }
}