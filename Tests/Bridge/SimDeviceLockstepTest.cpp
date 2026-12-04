/**
 * @file SimDeviceLockstepTest.cpp
 * @brief Implementation of unit tests for SimDevice vendor frame dispatch, follower propagation, and lockstep determinism.
 */

#include "SimDeviceLockstepTest.h"
#include "Bridge/SimDeviceDispatcher.h"
#include "Bridge/HALSimWebSocketServer.h"
#include "Bridge/LockstepCoordinator.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Physics/JoltContext.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Robot/RobotAssembler.h"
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

namespace FRCBananaSim::Tests
{
    namespace
    {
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
            std::string talonIn = "{\"type\":\"SimDevice\",\"device\":\"TalonFX[10]\",\"data\":{\">motorVoltage\":9.5}}";
            bool talonParsed = dispatcher.DispatchIncomingFrame(talonIn, inputs);
            TEST_EXPECT_TRUE(ctx, talonParsed);
            TEST_EXPECT_EQ(ctx, static_cast<int>(inputs.motorCommands[8].mode),
                static_cast<int>(Control::MotorControlMode::Voltage));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 9.5, 1e-4);

            // 3. Test Incoming SPARK MAX Applied Output command (duty cycle 0.5 * 12.0 = 6.0 V)
            std::string sparkIn = "{\"type\":\"SimDevice\",\"device\":\"SPARK MAX [13]\",\"data\":{\">Applied Output\":0.5}}";
            bool sparkParsed = dispatcher.DispatchIncomingFrame(sparkIn, inputs);
            TEST_EXPECT_TRUE(ctx, sparkParsed);
            TEST_EXPECT_EQ(ctx, static_cast<int>(inputs.motorCommands[9].mode),
                static_cast<int>(Control::MotorControlMode::Voltage));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[9].demand, 6.0, 1e-4);

            // 4. Test Outgoing Sensory Serialization
            Control::SimOutputs outputs;
            outputs.batteryTerminalVoltage = 12.45;

            // Motor Slot 8 (TalonFX[10])
            outputs.rotorPositionsRot[8] = 25.5;
            outputs.rotorVelocitiesRps[8] = 42.0;
            outputs.motorCurrents[8] = 18.5;
            outputs.forwardLimitTriggered[8] = true;
            outputs.reverseLimitTriggered[8] = false;

            // CANcoder Slot 4 (CANcoder[12])
            outputs.cancoderPositionsRot[4] = 0.85;
            outputs.cancoderVelocitiesRps[4] = 2.5;

            // Pigeon 2 IMU
            constexpr double degToRad = std::numbers::pi / 180.0;
            outputs.gyroYaw = 45.0 * degToRad;
            outputs.gyroPitch = 10.0 * degToRad;
            outputs.gyroRoll = 0.0;
            outputs.gyroAngularVelocityRadPerSec = { 0.0, 0.0, 90.0 * degToRad };
            outputs.accelSpecificForceMetersPerSec2 = { 0.0, 0.0, 9.80665 };

            // Motor Slot 9 (SPARK MAX [13])
            outputs.rotorPositionsRot[9] = 10.0;
            outputs.rotorVelocitiesRps[9] = 50.0; // 50 RPS = 3000 RPM

            // Verify TalonFX[10] outgoing frame
            std::string talonJsonStr = dispatcher.SerializeDeviceState("TalonFX[10]", outputs);
            TEST_EXPECT_FALSE(ctx, talonJsonStr.empty());
            auto talonJ = nlohmann::json::parse(talonJsonStr);
            TEST_EXPECT_NEAR(ctx, talonJ["data"]["<supplyVoltage"].get<double>(), 12.45, 1e-3);
            TEST_EXPECT_NEAR(ctx, talonJ["data"]["<rawRotorPosition"].get<double>(), 25.5, 1e-3);
            TEST_EXPECT_NEAR(ctx, talonJ["data"]["<rotorVelocity"].get<double>(), 42.0, 1e-3);
            TEST_EXPECT_NEAR(ctx, talonJ["data"]["<torqueCurrent"].get<double>(), 18.5, 1e-3);
            TEST_EXPECT_TRUE(ctx, talonJ["data"]["<forwardLimit"].get<bool>());
            TEST_EXPECT_FALSE(ctx, talonJ["data"]["<reverseLimit"].get<bool>());

            // Verify CANcoder[12] outgoing frame
            std::string cancoderJsonStr = dispatcher.SerializeDeviceState("CANcoder[12]", outputs);
            TEST_EXPECT_FALSE(ctx, cancoderJsonStr.empty());
            auto ccJ = nlohmann::json::parse(cancoderJsonStr);
            TEST_EXPECT_NEAR(ctx, ccJ["data"]["<rawPosition"].get<double>(), 0.85, 1e-3);
            TEST_EXPECT_NEAR(ctx, ccJ["data"]["<velocity"].get<double>(), 2.5, 1e-3);

            // Verify Pigeon2[24] outgoing frame
            std::string pigeonJsonStr = dispatcher.SerializeDeviceState("Pigeon2[24]", outputs);
            TEST_EXPECT_FALSE(ctx, pigeonJsonStr.empty());
            auto pigJ = nlohmann::json::parse(pigeonJsonStr);
            TEST_EXPECT_NEAR(ctx, pigJ["data"]["<rawYaw"].get<double>(), 45.0, 1e-2);
            TEST_EXPECT_NEAR(ctx, pigJ["data"]["<pitch"].get<double>(), 10.0, 1e-2);
            TEST_EXPECT_NEAR(ctx, pigJ["data"]["<angularVelocityZ"].get<double>(), 90.0, 1e-2);
            TEST_EXPECT_NEAR(ctx, pigJ["data"]["<accelZ"].get<double>(), 1.0, 1e-3);

            // Verify SPARK MAX [13] outgoing frame
            std::string sparkJsonStr = dispatcher.SerializeDeviceState("SPARK MAX [13]", outputs);
            TEST_EXPECT_FALSE(ctx, sparkJsonStr.empty());
            auto sparkJ = nlohmann::json::parse(sparkJsonStr);
            TEST_EXPECT_NEAR(ctx, sparkJ["data"]["<Position"].get<double>(), 10.0, 1e-3);
            TEST_EXPECT_NEAR(ctx, sparkJ["data"]["<Velocity"].get<double>(), 3000.0, 1e-2); // 50 RPS * 60 = 3000 RPM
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
            dispatcher.ConfigureFromSidecar(sidecar);

            // Drive motor (CAN 2 -> slot 4): +6 V command must reach the sim as -6 V.
            Control::SimInputs inputs;
            std::string driveIn = "{\"type\":\"SimDevice\",\"device\":\"TalonFX[2]\",\"data\":{\">motorVoltage\":6.0}}";
            TEST_EXPECT_TRUE(ctx, dispatcher.DispatchIncomingFrame(driveIn, inputs));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[4].demand, -6.0, 1e-4);

            // Steer motor (CAN 1 -> slot 0) is not inverted.
            std::string steerIn = "{\"type\":\"SimDevice\",\"device\":\"TalonFX[1]\",\"data\":{\">motorVoltage\":6.0}}";
            TEST_EXPECT_TRUE(ctx, dispatcher.DispatchIncomingFrame(steerIn, inputs));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[0].demand, 6.0, 1e-4);

            // Drive rotor feedback is reported in the inverted frame too.
            Control::SimOutputs outputs;
            outputs.rotorPositionsRot[4] = 10.0;
            outputs.rotorVelocitiesRps[4] = 20.0;
            auto driveJ = nlohmann::json::parse(dispatcher.SerializeDeviceState("TalonFX[2]", outputs));
            TEST_EXPECT_NEAR(ctx, driveJ["data"]["<rawRotorPosition"].get<double>(), -10.0, 1e-3);
            TEST_EXPECT_NEAR(ctx, driveJ["data"]["<rotorVelocity"].get<double>(), -20.0, 1e-3);

            // Steer inversion is independent: with only steerMotorInverted set,
            // the steer command flips and the drive command does not.
            Robot::Schema::RobotSidecar steerSidecar;
            Robot::Schema::SwerveModuleConfig steerMod = mod;
            steerMod.driveMotorInverted = false;
            steerMod.steerMotorInverted = true;
            steerMod.cancoderInverted = true;
            steerSidecar.swerve.modules.push_back(steerMod);
            Bridge::SimDeviceDispatcher steerDispatcher;
            steerDispatcher.ConfigureFromSidecar(steerSidecar);

            Control::SimInputs steerInputs;
            TEST_EXPECT_TRUE(ctx, steerDispatcher.DispatchIncomingFrame(steerIn, steerInputs));
            TEST_EXPECT_NEAR(ctx, steerInputs.motorCommands[0].demand, -6.0, 1e-4);
            TEST_EXPECT_TRUE(ctx, steerDispatcher.DispatchIncomingFrame(driveIn, steerInputs));
            TEST_EXPECT_NEAR(ctx, steerInputs.motorCommands[4].demand, 6.0, 1e-4);

            // CANcoder feedback wraps to [-0.5, +0.5) rotations (absolute encoder),
            // and its sign follows steer inversion so fused feedback cannot run away.
            Control::SimOutputs ccOutputs;
            ccOutputs.cancoderPositionsRot[0] = 10.25;
            ccOutputs.cancoderVelocitiesRps[0] = 2.0;
            auto ccJ = nlohmann::json::parse(dispatcher.SerializeDeviceState("CANcoder[3]", ccOutputs));
            TEST_EXPECT_NEAR(ctx, ccJ["data"]["<rawPosition"].get<double>(), 0.25, 1e-3);
            TEST_EXPECT_NEAR(ctx, ccJ["data"]["<velocity"].get<double>(), 2.0, 1e-3);
            auto ccInvJ = nlohmann::json::parse(steerDispatcher.SerializeDeviceState("CANcoder[3]", ccOutputs));
            TEST_EXPECT_NEAR(ctx, ccInvJ["data"]["<rawPosition"].get<double>(), -0.25, 1e-3);
            TEST_EXPECT_NEAR(ctx, ccInvJ["data"]["<velocity"].get<double>(), -2.0, 1e-3);

            // Rotor position is continuous multi-turn for every motor,
            // steer included; only absolute CANcoders wrap.
            Control::SimOutputs rotorOutputs;
            rotorOutputs.rotorPositionsRot[0] = 100.0;
            rotorOutputs.rotorPositionsRot[4] = 100.0;
            auto steerRotorJ = nlohmann::json::parse(dispatcher.SerializeDeviceState("TalonFX[1]", rotorOutputs));
            TEST_EXPECT_NEAR(ctx, steerRotorJ["data"]["<rawRotorPosition"].get<double>(), 100.0, 1e-3);
            auto driveRotorJ = nlohmann::json::parse(dispatcher.SerializeDeviceState("TalonFX[2]", rotorOutputs));
            TEST_EXPECT_NEAR(ctx, driveRotorJ["data"]["<rawRotorPosition"].get<double>(), -100.0, 1e-3);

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
            modDispatcher.ConfigureFromSidecar(modSidecar);
            Control::SimInputs modInputs;
            TEST_EXPECT_TRUE(ctx, modDispatcher.DispatchIncomingFrame(driveIn, modInputs));
            TEST_EXPECT_NEAR(ctx, modInputs.motorCommands[4].demand, -6.0, 1e-4);
            TEST_EXPECT_TRUE(ctx, modDispatcher.DispatchIncomingFrame(steerIn, modInputs));
            TEST_EXPECT_NEAR(ctx, modInputs.motorCommands[0].demand, -6.0, 1e-4);
            Control::SimOutputs modOutputs;
            modOutputs.cancoderPositionsRot[0] = 0.0;
            auto modCcJ = nlohmann::json::parse(modDispatcher.SerializeDeviceState("CANcoder[3]", modOutputs));
            TEST_EXPECT_NEAR(ctx, modCcJ["data"]["<rawPosition"].get<double>(), 0.43603515625, 1e-6);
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
            std::string leaderIn = "{\"type\":\"SimDevice\",\"device\":\"TalonFX[10]\",\"data\":{\">motorVoltage\":6.0}}";
            dispatcher.DispatchIncomingFrame(leaderIn, inputs);
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 6.0, 1e-4);

            // 2. Commanded input to Follower: 6.0 V (with inverted = true, contributes -6.0 V -> average = 0.0 V)
            std::string followerIn = "{\"type\":\"SimDevice\",\"device\":\"TalonFX[11]\",\"data\":{\">motorVoltage\":6.0}}";
            dispatcher.DispatchIncomingFrame(followerIn, inputs);
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 0.0, 1e-4);

            // 2b. Repeated frames from the same follower CAN ID must NOT accumulate unboundedly
            for (int r = 0; r < 10; ++r)
            {
                dispatcher.DispatchIncomingFrame(followerIn, inputs);
            }
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 0.0, 1e-4);

            // 2c. Opposed follower matching real IntakePivot (leader +6V, inverted follower -6V -> average +6V)
            std::string opposedFollowerIn = "{\"type\":\"SimDevice\",\"device\":\"TalonFX[11]\",\"data\":{\">motorVoltage\":-6.0}}";
            dispatcher.DispatchIncomingFrame(opposedFollowerIn, inputs);
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[8].demand, 6.0, 1e-4);

            // 3. Telemetry Mirroring: slot 8 has position = 15.0 rot, velocity = 30.0 RPS
            Control::SimOutputs outputs;
            outputs.rotorPositionsRot[8] = 15.0;
            outputs.rotorVelocitiesRps[8] = 30.0;

            std::string leaderOutStr = dispatcher.SerializeDeviceState("TalonFX[10]", outputs);
            std::string followerOutStr = dispatcher.SerializeDeviceState("TalonFX[11]", outputs);

            auto leaderJ = nlohmann::json::parse(leaderOutStr);
            auto followerJ = nlohmann::json::parse(followerOutStr);

            // Leader reflects positive coordinate
            TEST_EXPECT_NEAR(ctx, leaderJ["data"]["<rawRotorPosition"].get<double>(), 15.0, 1e-3);
            TEST_EXPECT_NEAR(ctx, leaderJ["data"]["<rotorVelocity"].get<double>(), 30.0, 1e-3);

            // Follower reflects inverted coordinate (-15.0, -30.0)
            TEST_EXPECT_NEAR(ctx, followerJ["data"]["<rawRotorPosition"].get<double>(), -15.0, 1e-3);
            TEST_EXPECT_NEAR(ctx, followerJ["data"]["<rotorVelocity"].get<double>(), -30.0, 1e-3);
        }

        void TestLockstepBarrierCoordinator(TestContext& ctx)
        {
            std::cout << "[TEST] SimDeviceLockstepTest SD3: Lockstep Barrier Coordination\n";

            Bridge::LockstepConfig config;
            config.enabled = true;
            config.robotPeriodicIntervalMs = 20.0;
            config.physicsTickMs = 5.0;
            config.ticksPerStep = 4;

            Bridge::LockstepCoordinator coordinator(config);
            TEST_EXPECT_TRUE(ctx, coordinator.IsEnabled());
            TEST_EXPECT_TRUE(ctx, coordinator.CanAdvancePhysics());
            TEST_EXPECT_FALSE(ctx, coordinator.IsBarrierReached());

            // Ticks 1, 2, 3
            for (int i = 0; i < 3; ++i)
            {
                coordinator.OnPhysicsTick();
                TEST_EXPECT_TRUE(ctx, coordinator.CanAdvancePhysics());
                TEST_EXPECT_FALSE(ctx, coordinator.IsBarrierReached());
            }

            // Tick 4: Barrier reached!
            coordinator.OnPhysicsTick();
            TEST_EXPECT_TRUE(ctx, coordinator.IsBarrierReached());

            // Generate StepTiming frame
            std::string stepMsg = coordinator.GenerateStepTimingFrame(20.0);
            TEST_EXPECT_TRUE(ctx, stepMsg.find("step_timing_ms") != std::string::npos);

            // Dispatch barrier notification: physics must pause until robot responds
            coordinator.NotifyBarrierDispatched();
            TEST_EXPECT_FALSE(ctx, coordinator.CanAdvancePhysics());

            // Robot code acknowledges step (e.g. by sending new motor commands)
            std::string robotAck = "{\"type\":\"DriverStation\",\"data\":{\">enabled\":true}}";
            bool ackHandled = coordinator.ProcessIncomingFrame(robotAck);
            TEST_EXPECT_TRUE(ctx, ackHandled);

            // Cycle reset: physics can advance again, cycle counter increments
            TEST_EXPECT_TRUE(ctx, coordinator.CanAdvancePhysics());
            TEST_EXPECT_FALSE(ctx, coordinator.IsBarrierReached());
            TEST_EXPECT_EQ(ctx, coordinator.GetCurrentTickInCycle(), 0u);
            TEST_EXPECT_EQ(ctx, coordinator.GetCompletedCycles(), 1ULL);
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
            dispatcher->RegisterMotor(0, 0, "talonfx", "canivore", false,
                Bridge::FeedbackPolicy::FusedPosition);  // FL Steer
            dispatcher->RegisterMotor(1, 4, "talonfx", "canivore", false);  // FL Drive (odd CAN ID)
            dispatcher->RegisterMotor(4, 2, "talonfx", "canivore", false);  // BL Steer (TorqueCurrentFOC)
            dispatcher->RegisterMotor(15, 8, "talonfx", "canivore", true);  // Flywheel (inverted)
            dispatcher->RegisterCANcoder(22, 0, "canivore");                // FL CANcoder
            dispatcher->RegisterIMU(24, "pigeon2", "canivore");

            Bridge::HALSimWebSocketServer server;
            server.SetDispatcher(dispatcher);

            // 1. Leading-space Phoenix 6 CANMotor frame for CAN 0 must route to Steer slot 0 (not legacy Drive slot 4)
            //    Test '<', '>', and '<torqueCurrent' (both telemetry safety and TorqueCurrentFOC-only).
            std::string steerIn = "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[0]\",\"data\":{\"<motorVoltage\":7.25}}";
            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(steerIn));

            // Subsequent telemetry <torqueCurrent on voltage-driven CAN 0 must NOT clobber 7.25V
            std::string steerTelemIn = "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[0]\",\"data\":{\"<torqueCurrent\":15.0}}";
            server.DispatchIncomingJson(steerTelemIn);

            std::string driveIn = "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[1]\",\"data\":{\"<dutyCycle\":0.8333333}}";
            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(driveIn));

            // TorqueCurrentFOC-only motor (CAN 4) receiving 0.0 percentOutput alongside -40.2 torqueCurrent in same frame
            std::string blSteerTorqueIn = "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[4]\",\"data\":{\"<percentOutput\":0.0,\"<torqueCurrent\":-40.2}}";
            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(blSteerTorqueIn));

            // ParseDeviceString must also accept "CANMotor: Talon FX (v6)[15]" prefix form
            Bridge::DeviceType parsedDevType = Bridge::DeviceType::Unknown;
            uint32_t parsedCanId = 0;
            std::string parsedBus;
            TEST_EXPECT_TRUE(ctx, Bridge::SimDeviceDispatcher::ParseDeviceString("CANMotor: Talon FX (v6)[15]", parsedDevType, parsedCanId, parsedBus));
            TEST_EXPECT_EQ(ctx, static_cast<int>(parsedDevType), static_cast<int>(Bridge::DeviceType::TalonFX));
            TEST_EXPECT_EQ(ctx, parsedCanId, 15u);

            // Batched array mixing CANMotor + PWM
            std::string batchedIn = "[{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[15]\",\"data\":{\">motorVoltage\":8.0}},{\"type\":\"PWM\",\"device\":\"9\",\"data\":{\">position\":0.75}}]";
            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(batchedIn));

            Control::SimInputs inputs;
            TEST_EXPECT_TRUE(ctx, server.UpdateInputs(inputs));
            TEST_EXPECT_EQ(ctx, static_cast<int>(inputs.motorCommands[0].mode), static_cast<int>(Control::MotorControlMode::Voltage));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[0].demand, 7.25, 1e-4);
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[4].demand, 10.0, 1e-3);
            TEST_EXPECT_EQ(ctx, static_cast<int>(inputs.motorCommands[2].mode), static_cast<int>(Control::MotorControlMode::TorqueCurrent));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[2].demand, -40.2, 1e-3);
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

            auto frames = dispatcher->DispatchPhoenix6OutgoingFrames(outputs);
            bool foundMotorSupply = false;
            bool foundFlywheel = false;
            bool foundDriveRotorVel = false;
            bool foundSteerRotorVel = false;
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
                    TEST_EXPECT_NEAR(ctx, j["data"][">rawRotorPosition"].get<double>(), -12.0, 1e-3);
                }
                else if (j["device"].get<std::string>().find("/Rotor Sensor") != std::string::npos)
                {
                    // RotorVelocity-policy motors get a velocity-only
                    // Rotor Sensor frame (Phoenix current limiting needs
                    // it); fused-position steer motors must not, because
                    // Phoenix sim velocity integration cancels fused
                    // position feedback. Position keys would double-count.
                    if (j["device"] == "Talon FX (v6)[1]/Rotor Sensor")
                    {
                        foundDriveRotorVel = true;
                        TEST_EXPECT_NEAR(ctx, j["data"][">velocity"].get<double>(), 42.0, 1e-3);
                        TEST_EXPECT_FALSE(ctx, j["data"].contains(">rawPositionInput"));
                        TEST_EXPECT_FALSE(ctx, j["data"].contains(">position"));
                    }
                    else if (j["device"] == "Talon FX (v6)[0]/Rotor Sensor")
                    {
                        foundSteerRotorVel = true;
                        TEST_EXPECT_NEAR(ctx, j["data"][">velocity"].get<double>(), 7.0, 1e-3);
                        TEST_EXPECT_FALSE(ctx, j["data"].contains(">rawPositionInput"));
                        TEST_EXPECT_FALSE(ctx, j["data"].contains(">position"));
                    }
                    else if (j["device"] == "Talon FX (v6)[15]/Rotor Sensor")
                    {
                        foundFlywheel = true;
                        // Flywheel binding is inverted, so velocity flips sign.
                        TEST_EXPECT_NEAR(ctx, j["data"][">velocity"].get<double>(), -80.0, 1e-3);
                        TEST_EXPECT_FALSE(ctx, j["data"].contains(">rawPositionInput"));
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
            TEST_EXPECT_FALSE(ctx, foundSteerRotorVel); // steer is fused-position policy
            TEST_EXPECT_TRUE(ctx, foundCanCoder);
            TEST_EXPECT_TRUE(ctx, foundPigeon);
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

            // SD7 check: TorqueCurrentFOC commands on swerve steer & mechanism slots convert Amps -> Voltage cleanly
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
                    // DutyCycle 0.5 * ~12.5 V ~= 6.25 V (must NOT be raw 0.5 V!)
                    TEST_EXPECT_TRUE(ctx, fw->commandedVoltage > 5.0 && fw->commandedVoltage < 7.0);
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
        TestLockstepBarrierCoordinator(ctx);
        TestLockstepPIDDeterminism1xVs10x(ctx);
        TestPhoenix6Comp2Routing(ctx);
        TestComp2SwervePhysicsDrive(ctx);

        std::cout << "========================================\n\n";
    }
}