/**
 * @file SwerveModelTest.cpp
 * @brief Comprehensive verification suite for analytic swerve kinematics, tire traction, load transfer, and ramps.
 */

#include "SwerveModelTest.h"
#include "Support/TestTerrain.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Drivetrain/Model/TireContactModel.h"
#include "Robot/DeviceSlotMap.h"
#include "Control/SimControlBoundary.h"
#include "Playground/SwerveIk.h"
#include <iostream>
#include <cmath>
#include <algorithm>

namespace FRCBananaSim::Tests
{
    using namespace Robot::Drivetrain::Model;
    using namespace Support;
    using namespace Control;

    void RunSwerveModelTest(TestContext& ctx)
    {
        std::cout << "[RUN ] SwerveModelTest\n";
        constexpr double tolerance = 1e-3;

        // -------------------------------------------------------------
        // T1. Kinematics Consistency & Free Speed Verification
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            FlatCarpetTerrain terrain;
            SwerveDrivetrainModel model(config);

            SimInputs inputs;
            inputs.robotEnabled = true;
            for (int i = 0; i < static_cast<int>(Control::SWERVE_MODULE_COUNT); ++i)
            {
                inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].mode = MotorControlMode::Voltage;
                inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].demand = 0.0; // Straight ahead (0 rad)

                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].mode = MotorControlMode::Voltage;
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].demand = 12.0; // Full 12V forward
            }

            // Simulate 3.0 seconds (600 ticks at 200 Hz) to reach free speed
            constexpr double dt = 0.005;
            for (int tick = 0; tick < 600; ++tick)
            {
                model.Step(dt, inputs, terrain);
            }

            double vx = model.GetChassisState().linearVelocity.x;
            
            // Expected free speed under gear ratio 5.27 and 4" wheel: ~5.8 to 6.1 m/s
            TEST_EXPECT_TRUE(ctx, vx > 5.5 && vx < 6.15);
            TEST_EXPECT_NEAR(ctx, model.GetChassisState().linearVelocity.y, 0.0, 0.05);
            TEST_EXPECT_NEAR(ctx, model.GetChassisState().angularVelocity.z, 0.0, 0.05);
        }

        // -------------------------------------------------------------
        // T2. Low-Friction Traction Acceleration Ceiling (a -> mu * g)
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            config.tire.muStatic = 0.30;
            config.tire.muKinetic = 0.30;
            config.chassis.centerOfMassHeight = 0.0; // Isolate from load transfer

            FlatCarpetTerrain terrain;
            SwerveDrivetrainModel model(config);

            SimInputs inputs;
            inputs.robotEnabled = true;
            for (int i = 0; i < static_cast<int>(Control::SWERVE_MODULE_COUNT); ++i)
            {
                inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].demand = 0.0;
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].demand = 12.0; // Over-driven
            }

            constexpr double dt = 0.005;
            // Step 20 ticks: acceleration must strictly respect mu * g = 0.30 * 9.80665 = 2.94 m/s^2
            double initialVx = model.GetChassisState().linearVelocity.x;
            for (int tick = 0; tick < 20; ++tick)
            {
                model.Step(dt, inputs, terrain);
            }
            double finalVx = model.GetChassisState().linearVelocity.x;
            double measuredAccel = (finalVx - initialVx) / (20 * dt);

            TEST_EXPECT_NEAR(ctx, measuredAccel, 0.30 * 9.80665, 0.25);
        }

        // -------------------------------------------------------------
        // T3. Dynamic Normal Load Transfer under Acceleration
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            config.chassis.centerOfMassHeight = 0.20; // 20 cm CG height
            FlatCarpetTerrain terrain;
            SwerveDrivetrainModel model(config);

            SimInputs inputs;
            inputs.robotEnabled = true;
            for (int i = 0; i < static_cast<int>(Control::SWERVE_MODULE_COUNT); ++i)
            {
                inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].demand = 0.0;
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].demand = 10.0; // Hard launch
            }

            // Plant runs at 1 kHz; at coarser steps the normal-load
            // transient is integration error, not load transfer.
            constexpr double dt = 0.001;
            for (int tick = 0; tick < 100; ++tick)
            {
                model.Step(dt, inputs, terrain);
            }

            double nFL = model.GetModule(0).GetState().contactState.normalForce;
            double nFR = model.GetModule(1).GetState().contactState.normalForce;
            double nBL = model.GetModule(2).GetState().contactState.normalForce;
            double nBR = model.GetModule(3).GetState().contactState.normalForce;

            double frontAxleLoad = nFL + nFR;
            double rearAxleLoad = nBL + nBR;

            // Under positive forward acceleration, rear axle load MUST exceed front axle load
            TEST_EXPECT_TRUE(ctx, rearAxleLoad > frontAxleLoad);
            // Sum of normal forces balances chassis weight (~50 kg * 9.81 m/s^2 = 490.3 N)
            double totalNormal = frontAxleLoad + rearAxleLoad;
            TEST_EXPECT_NEAR(ctx, totalNormal, 50.0 * 9.80665, 25.0);
        }

        // -------------------------------------------------------------
        // T5. Stationary Rest Stability (Zero Creep, Zero Energy Growth)
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            FlatCarpetTerrain terrain;
            SwerveDrivetrainModel model(config);

            SimInputs inputs;
            inputs.robotEnabled = true;
            for (uint32_t i = 0; i < Robot::DeviceSlotMap::SwerveMotorSlotCount(); ++i)
            {
                inputs.motorCommands[i].demand = 0.0;
                inputs.motorCommands[i].neutralMode = NeutralMode::Brake;
            }

            constexpr double dt = 0.005;
            for (int tick = 0; tick < 500; ++tick)
            {
                model.Step(dt, inputs, terrain);
            }

            double speed = glm::length(model.GetChassisState().linearVelocity);
            double angRate = glm::length(model.GetChassisState().angularVelocity);

            TEST_EXPECT_TRUE(ctx, speed < 1e-4);
            TEST_EXPECT_TRUE(ctx, angRate < 1e-4);
            TEST_EXPECT_NEAR(ctx, model.GetChassisState().position.x, 0.0, 1e-4);
            TEST_EXPECT_NEAR(ctx, model.GetChassisState().position.y, 0.0, 1e-4);
        }

        // -------------------------------------------------------------
        // T6. Steer Azimuth Step Response Time Constant
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            FlatCarpetTerrain terrain;
            SwerveDrivetrainModel model(config);

            SimInputs inputs;
            inputs.robotEnabled = true;
            // Step +12V on module 0 steer motor
            inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(0)].mode = MotorControlMode::Voltage;
            inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(0)].demand = 12.0;

            constexpr double dt = 0.005;
            // Run 50 ticks (250 ms)
            for (int tick = 0; tick < 50; ++tick)
            {
                model.Step(dt, inputs, terrain);
            }

            // Continuous steer angle unwrapping check: azimuth spins past pi without discontinuous drop
            double unwrapped = model.GetModule(0).GetState().unwrappedSteerAngle;
            TEST_EXPECT_TRUE(ctx, unwrapped > 3.14159265);
        }

        // -------------------------------------------------------------
        // T9. Closed-Form Battery Sag & Brownout Hysteresis
        // -------------------------------------------------------------
        {
            Actuation::BatteryModel battery = Actuation::BatteryModel::FRCStandard();

            bool isBrownedOut = false;
            // Nominal load (500 W): voltage sags slightly (~11.6 V), no brownout
            double v1 = battery.SolveBusVoltageClosedForm(500.0, isBrownedOut, isBrownedOut);
            TEST_EXPECT_TRUE(ctx, v1 > 11.5);
            TEST_EXPECT_FALSE(ctx, isBrownedOut);

            // Extreme stall load exceeding battery theoretical capacity (1720 W): collapses voltage <= 6.3V
            double v2 = battery.SolveBusVoltageClosedForm(1720.0, isBrownedOut, isBrownedOut);
            TEST_EXPECT_TRUE(ctx, v2 <= 6.3);
            TEST_EXPECT_TRUE(ctx, isBrownedOut);

            // Intermediate load in hysteresis band (1690 W -> ~7.1 V): latch MUST hold brownout active
            double v3 = battery.SolveBusVoltageClosedForm(1690.0, isBrownedOut, isBrownedOut);
            TEST_EXPECT_TRUE(ctx, v3 > 6.3 && v3 < 7.5);
            TEST_EXPECT_TRUE(ctx, isBrownedOut);

            // Light load (500 W -> ~11.6 V): clears recovery threshold (> 7.5V), resetting brownout
            double v4 = battery.SolveBusVoltageClosedForm(500.0, isBrownedOut, isBrownedOut);
            TEST_EXPECT_TRUE(ctx, v4 >= 7.5);
            TEST_EXPECT_FALSE(ctx, isBrownedOut);
        }

        // -------------------------------------------------------------
        // T11. Determinism & Mid-Flight Snapshot Restore
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            FlatCarpetTerrain terrain;
            SwerveDrivetrainModel model1(config);

            SimInputs inputs;
            inputs.robotEnabled = true;
            for (int i = 0; i < static_cast<int>(Control::SWERVE_MODULE_COUNT); ++i)
            {
                inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].demand = 2.0; // Steering turn
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].demand = 8.0; // Driving forward
            }

            constexpr double dt = 0.005;
            for (int tick = 0; tick < 50; ++tick)
            {
                model1.Step(dt, inputs, terrain);
            }

            // Capture snapshot
            DrivetrainSnapshot snapshot = model1.CaptureSnapshot();

            // Run model1 50 more ticks
            for (int tick = 0; tick < 50; ++tick)
            {
                model1.Step(dt, inputs, terrain);
            }

            // Create model2, restore snapshot, and run 50 ticks
            SwerveDrivetrainModel model2(config);
            model2.RestoreSnapshot(snapshot);
            for (int tick = 0; tick < 50; ++tick)
            {
                model2.Step(dt, inputs, terrain);
            }

            // Positions and velocities must match identically
            TEST_EXPECT_NEAR(ctx, model1.GetChassisState().position.x, model2.GetChassisState().position.x, 1e-6);
            TEST_EXPECT_NEAR(ctx, model1.GetChassisState().position.y, model2.GetChassisState().position.y, 1e-6);
            TEST_EXPECT_NEAR(ctx, model1.GetChassisState().linearVelocity.x, model2.GetChassisState().linearVelocity.x, 1e-6);
        }

        // -------------------------------------------------------------
        // T14. Static Ramp Hold with Zero Creep (15 deg Incline)
        // -------------------------------------------------------------
        {
            constexpr double rampAngle = 15.0 * (3.141592653589793 / 180.0); // 15 degrees (~0.2618 rad)
            TiltedRampTerrain ramp(rampAngle);

            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            config.tire.muStatic = 1.20; // mu > tan(15 deg) = 0.268 -> robot MUST hold stationary in brake mode
            SwerveDrivetrainModel model(config);

            // Position chassis aligned on ramp surface at equilibrium
            glm::vec3 rampNormal = glm::vec3(-std::sin(rampAngle), 0.0f, std::cos(rampAngle));
            double staticSag = (config.chassis.mass * 9.80665 * std::cos(rampAngle)) / (4.0 * config.tire.radialStiffness);
            double hPlane = config.chassis.centerOfMassHeight - staticSag;

            model.GetChassisState().position = rampNormal * static_cast<float>(hPlane);
            model.GetChassisState().orientation = glm::angleAxis(static_cast<float>(-rampAngle), glm::vec3(0.0f, 1.0f, 0.0f));

            SimInputs inputs;
            inputs.robotEnabled = true;
            for (uint32_t i = 0; i < Robot::DeviceSlotMap::SwerveMotorSlotCount(); ++i)
            {
                inputs.motorCommands[i].demand = 0.0;
                inputs.motorCommands[i].neutralMode = NeutralMode::Brake;
            }

            constexpr double dt = 0.005;
            for (int tick = 0; tick < 200; ++tick)
            {
                model.Step(dt, inputs, ramp);
            }

            double speed = glm::length(model.GetChassisState().linearVelocity);
            TEST_EXPECT_TRUE(ctx, speed < 0.01); // Zero creep
        }

        // -------------------------------------------------------------
        // T18. Small-Signal Radial Suspension Heave Frequency
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            FlatCarpetTerrain terrain;
            SwerveDrivetrainModel model(config);

            // Perturb chassis vertically by 5 mm
            model.GetChassisState().position.z += 0.005f;

            SimInputs inputs;
            inputs.robotEnabled = false; // Passive damping

            constexpr double dt = 0.001;
            // Run 500 ms to allow viscous damper to settle heave motion
            for (int tick = 0; tick < 500; ++tick)
            {
                model.Step(dt, inputs, terrain);
            }

            double staticSag = (config.chassis.mass * 9.80665) / (4.0 * config.tire.radialStiffness);
            double equilibriumZ = config.chassis.centerOfMassHeight - staticSag;

            TEST_EXPECT_NEAR(ctx, model.GetChassisState().position.z, equilibriumZ, 0.002);
            TEST_EXPECT_NEAR(ctx, model.GetChassisState().linearVelocity.z, 0.0, 0.02);
        }

        // -------------------------------------------------------------
        // T19. Playground Swerve IK (robot-centric, separate from engine)
        // -------------------------------------------------------------
        {
            using namespace Playground;
            const std::array<SwerveIkModuleLocation, 4> locs{{
                { 0.3, 0.3 }, { 0.3, -0.3 }, { -0.3, 0.3 }, { -0.3, -0.3 } }};
            const std::array<double, 4> zeros{ 0.0, 0.0, 0.0, 0.0 };
            constexpr double kPi = 3.14159265358979323846;

            // Pure forward: all modules straight, same speed.
            auto fwd = ComputeSwerveIk({ 3.0, 0.0, 0.0 }, locs, zeros, 5.0);
            for (const auto& st : fwd)
            {
                TEST_EXPECT_NEAR(ctx, st.angleRad, 0.0, 1e-9);
                TEST_EXPECT_NEAR(ctx, st.speedMps, 3.0, 1e-9);
            }

            // Pure strafe left: modules at +90 deg (optimized flip keeps speed +).
            auto left = ComputeSwerveIk({ 0.0, 2.0, 0.0 }, locs, zeros, 5.0);
            for (const auto& st : left)
            {
                TEST_EXPECT_NEAR(ctx, std::abs(st.angleRad), kPi / 2.0, 1e-9);
                TEST_EXPECT_NEAR(ctx, std::abs(st.speedMps), 2.0, 1e-9);
            }

            // Pure CCW rotation: FL module velocity is (-omega*y, +omega*x) =
            // (-0.3, +0.3), optimized to -45 deg with negated speed from 0 deg.
            auto rot = ComputeSwerveIk({ 0.0, 0.0, 1.0 }, locs, zeros, 5.0);
            TEST_EXPECT_NEAR(ctx, rot[0].speedMps, -std::hypot(0.3, 0.3), 1e-9);
            TEST_EXPECT_NEAR(ctx, rot[0].angleRad, -kPi / 4.0, 1e-9);

            // Optimization: target 170 deg from current 0 flips to -10 deg, speed negated.
            const double a170 = 170.0 * kPi / 180.0;
            auto opt = ComputeSwerveIk(
                { std::cos(a170), std::sin(a170), 0.0 }, locs, zeros, 5.0);
            TEST_EXPECT_NEAR(ctx, opt[0].angleRad, -10.0 * kPi / 180.0, 1e-9);
            TEST_EXPECT_NEAR(ctx, opt[0].speedMps, -1.0, 1e-9);

            // Desaturation: combined translation + rotation capped at tier speed.
            auto sat = ComputeSwerveIk({ 5.0, 0.0, 3.0 }, locs, zeros, 5.0);
            double maxSpeed = 0.0;
            for (const auto& st : sat) maxSpeed = std::max(maxSpeed, std::abs(st.speedMps));
            TEST_EXPECT_NEAR(ctx, maxSpeed, 5.0, 1e-9);

            // Idle holds current angles at zero speed.
            const std::array<double, 4> held{ 0.5, -0.5, 1.0, -1.0 };
            auto idle = ComputeSwerveIk({ 0.0, 0.0, 0.0 }, locs, held, 3.0);
            for (size_t i = 0; i < 4; ++i)
            {
                TEST_EXPECT_NEAR(ctx, idle[i].angleRad, held[i], 1e-9);
                TEST_EXPECT_NEAR(ctx, idle[i].speedMps, 0.0, 1e-9);
            }
        }

        // -------------------------------------------------------------
        // T20. Saturated tire slip keeps bristle state bounded.
        // Regression: radial return inverted the damper term into stored
        // deflection, so sustained wheelspin made |z| (and then wheel
        // torque via k*z) explode exponentially.
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            TireContactModel tire(config.tire);
            TireContactState state;
            for (int tick = 0; tick < 2000; ++tick)
            {
                glm::vec2 force = tire.UpdateFrictionAndState(
                    145.0, glm::vec2(-3.0, 1.0), 0.001, state);
                TEST_EXPECT_TRUE(ctx, std::isfinite(force.x) && std::isfinite(force.y));
                TEST_EXPECT_TRUE(ctx,
                    std::abs(state.bristleDeflection.x) <= config.tire.preSlideDisplacement * 1.0001);
                TEST_EXPECT_TRUE(ctx,
                    std::abs(state.bristleDeflection.y) <= config.tire.preSlideDisplacement * 1.0001);
            }
        }


        // -------------------------------------------------------------
        // T21. Pure rotation about an offset composite CG does not drift.
        // Plant position is the composite CG; module locations are
        // relative to the chassis origin. Mixing those reference points
        // made rotation integrate about the wrong center.
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            config.chassis.mass = 59.3;
            config.modules[0].locationOnChassis = { 0.3143f, 0.2508f };
            config.modules[1].locationOnChassis = { 0.3140f, -0.2510f };
            config.modules[2].locationOnChassis = { -0.3140f, 0.2510f };
            config.modules[3].locationOnChassis = { -0.3140f, -0.2510f };
            FlatCarpetTerrain terrain;
            SwerveDrivetrainModel model(config);
            model.SetMassProperties(59.3, config.chassis.inertiaTensor,
                glm::vec3(0.05f, -0.04f, 0.0f));
            const double drives[4] = { 5.0, -5.0, -5.0, -5.0 };
            double targets[4];
            for (int i = 0; i < 4; ++i)
            {
                auto loc = config.modules[i].locationOnChassis -
                    glm::vec2(0.05f, -0.04f);
                double vx = loc.y, vy = -loc.x; // clockwise tangent
                targets[i] = std::atan2(drives[i] < 0 ? -vy : vy,
                    drives[i] < 0 ? -vx : vx);
            }
            SimInputs inputs;
            inputs.robotEnabled = true;
            for (int tick = 0; tick < 4000; ++tick)
            {
                for (int i = 0; i < 4; ++i)
                {
                    double ang = model.GetModule(i).GetState().unwrappedSteerAngle;
                    double err = std::atan2(std::sin(targets[i] - ang),
                        std::cos(targets[i] - ang));
                    double vel = model.GetModule(i).GetState().steerVelocity;
                    double volts = 100.0 * err / 6.283185307179586
                        - 0.5 * vel / 6.283185307179586
                        + (err > 0 ? 0.1 : -0.1);
                    inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].mode =
                        MotorControlMode::Voltage;
                    inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].demand =
                        std::clamp(volts, -12.0, 12.0);
                    inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].mode =
                        MotorControlMode::Voltage;
                    inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].demand =
                        tick > 500 ? drives[i] : 0.0;
                }
                model.Step(0.001, inputs, terrain, 1);
            }
            auto state = model.GetChassisState();
            TEST_EXPECT_TRUE(ctx, std::abs(state.angularVelocity.z) > 3.0);
            TEST_EXPECT_NEAR(ctx, state.position.x, 0.0, 0.05);
            TEST_EXPECT_NEAR(ctx, state.position.y, 0.0, 0.05);
            TEST_EXPECT_TRUE(ctx, glm::length(glm::vec2(state.linearVelocity)) < 0.05);
        }

        // -------------------------------------------------------------
        // T22. Composite CG height drives hub placement. Assembler
        // starts centerOfMassHeight at 0 (origin at ground); when
        // CompositeMass reports the true CG offset, hub lever arms
        // and terrain probes must use that height or contacts sit a
        // CG-height above the ground.
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            config.chassis.mass = 59.3;
            config.chassis.centerOfMassHeight = 0.0;
            FlatCarpetTerrain terrain;
            SwerveDrivetrainModel model(config);
            model.SetMassProperties(59.3, config.chassis.inertiaTensor,
                glm::vec3(0.05f, -0.04f, 0.20f));
            // Production ingest: plant position is the composite CG.
            model.ApplyExternalCorrections(glm::vec3(0.05f, -0.04f, 0.20f),
                glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                glm::vec3(0.0f), glm::vec3(0.0f));
            SimInputs inputs;
            inputs.robotEnabled = true;
            for (int tick = 0; tick < 2000; ++tick)
            {
                model.Step(0.001, inputs, terrain, 1);
            }
            auto state = model.GetChassisState();
            double totalNormal = 0.0;
            for (int i = 0; i < 4; ++i)
            {
                totalNormal += model.GetModule(i).GetState().contactState.normalForce;
            }
            TEST_EXPECT_NEAR(ctx, totalNormal, 59.3 * 9.80665, 25.0);
            TEST_EXPECT_TRUE(ctx, state.position.z > 0.15 && state.position.z < 0.25);
            TEST_EXPECT_TRUE(ctx, glm::length(glm::vec2(state.linearVelocity)) < 0.05);
        }

        // -------------------------------------------------------------
        // T23. Off-Ground Drive Spin (E1) & Coast Stator Current (E2)
        // -------------------------------------------------------------
        {
            class NoContactTerrain final : public ITerrainProvider
            {
            public:
                WheelContactProbe QueryWheelContact(const glm::vec3&, double, double) const override
                {
                    WheelContactProbe p;
                    p.hasContact = false;
                    p.penetrationDepth = 0.0;
                    return p;
                }
            };
            NoContactTerrain airTerrain;
            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            SwerveDrivetrainModel model(config);

            SimInputs inputs;
            inputs.robotEnabled = true;
            for (int i = 0; i < 4; ++i)
            {
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].mode = MotorControlMode::Voltage;
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].demand = 6.0;
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].statorCurrentLimit = 40.0;
            }
            for (int tick = 0; tick < 300; ++tick)
            {
                model.Step(0.001, inputs, airTerrain, 1);
            }
            // Wheel spins up cleanly in air
            TEST_EXPECT_TRUE(ctx, model.GetModule(0).GetState().wheelVelocity > 40.0);
            TEST_EXPECT_TRUE(ctx, model.GetModule(0).GetState().wheelPosition > 5.0);

            // Switch to Disabled + Coast: stator current drops to 0 and wheel coasts down
            for (int i = 0; i < 4; ++i)
            {
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].mode = MotorControlMode::Disabled;
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].neutralMode = NeutralMode::Coast;
            }
            double velBeforeCoast = model.GetModule(0).GetState().wheelVelocity;
            model.Step(0.001, inputs, airTerrain, 1);
            TEST_EXPECT_NEAR(ctx, model.GetModule(0).GetState().driveStatorCurrent, 0.0, 1e-6);
            for (int tick = 0; tick < 200; ++tick)
            {
                model.Step(0.001, inputs, airTerrain, 1);
            }
            TEST_EXPECT_TRUE(ctx, model.GetModule(0).GetState().wheelVelocity < velBeforeCoast);
        }

        // -------------------------------------------------------------
        // T24. Stator Current Readback Obeys statorCurrentLimit (E2)
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            FlatCarpetTerrain terrain;
            SwerveDrivetrainModel model(config);
            SimInputs inputs;
            inputs.robotEnabled = true;
            inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(0)].mode = MotorControlMode::Voltage;
            inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(0)].demand = 12.0;
            inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(0)].statorCurrentLimit = 35.0;
            inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(0)].mode = MotorControlMode::Voltage;
            inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(0)].demand = 12.0;
            inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(0)].statorCurrentLimit = 45.0;

            model.Step(0.001, inputs, terrain, 1);
            TEST_EXPECT_TRUE(ctx, std::abs(model.GetModule(0).GetState().steerStatorCurrent) <= 35.0 + 1e-6);
            TEST_EXPECT_TRUE(ctx, std::abs(model.GetModule(0).GetState().driveStatorCurrent) <= 45.0 + 1e-6);
        }

        // -------------------------------------------------------------
        // T25. Active Rolling Resistance & Drive Friction (E7)
        // -------------------------------------------------------------
        {
            auto runCoastSpeed = [](double crr, double driveCoulomb) -> double
            {
                SwerveDrivetrainConfig cfg = SwerveDrivetrainConfig::CreateMK5nR3Reference();
                cfg.tire.rollingResistance = crr;
                cfg.drive.coulombFrictionTorque = driveCoulomb;
                FlatCarpetTerrain terrain;
                SwerveDrivetrainModel m(cfg);
                SimInputs in;
                in.robotEnabled = true;
                for (int i = 0; i < 4; ++i)
                {
                    in.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].mode = MotorControlMode::Voltage;
                    in.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].demand = 8.0;
                }
                for (int t = 0; t < 400; ++t) m.Step(0.001, in, terrain, 1);
                for (int i = 0; i < 4; ++i)
                {
                    in.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].mode = MotorControlMode::Disabled;
                    in.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].neutralMode = NeutralMode::Coast;
                }
                for (int t = 0; t < 500; ++t) m.Step(0.001, in, terrain, 1);
                return m.GetChassisState().linearVelocity.x;
            };
            double vxNoLoss = runCoastSpeed(0.0, 0.0);
            double vxWithRolling = runCoastSpeed(0.05, 0.0);
            double vxWithBoth = runCoastSpeed(0.05, 0.5);
            TEST_EXPECT_TRUE(ctx, vxWithRolling < vxNoLoss - 0.15);
            TEST_EXPECT_TRUE(ctx, vxWithBoth < vxWithRolling - 0.05);
        }

        // -------------------------------------------------------------
        // T26. 1 kHz vs. 4 kHz Swerve Accuracy Benchmark (Gate 7A #1)
        // -------------------------------------------------------------
        {
            auto runManeuver = [](uint32_t subSteps)
            {
                SwerveDrivetrainConfig cfg = SwerveDrivetrainConfig::CreateMK5nR3Reference();
                FlatCarpetTerrain terrain;
                SwerveDrivetrainModel m(cfg);
                struct Sample { double steerDeg; double steerRateDegS; double speedMps; double battV; };
                std::vector<Sample> trace;
                trace.reserve(2000);
                SimInputs in;
                in.robotEnabled = true;
                double driveSlewV = 0.0;
                for (int tick = 0; tick < 2000; ++tick)
                {
                    double t = tick * 0.001;
                    // Realistic FRC driving + turning + braking + coast-down maneuver:
                    // 0..0.6s: steer 0 deg, ramp drive to +5V
                    // 0.6..1.3s: smooth turn steer to +25 deg while driving +4.5V
                    // 1.3..1.7s: controlled regen brake at -2V (non-skid)
                    // 1.7..2.0s: coast-down (Disabled + Coast)
                    double turnFrac = std::clamp((t - 0.6) / 0.25, 0.0, 1.0);
                    double targetAngle = 0.436332 * turnFrac;
                    double targetDriveV = (t < 0.6) ? 5.0 : ((t < 1.3) ? 4.5 : ((t < 1.7) ? -2.0 : 0.0));
                    double maxStepV = 24.0 * 0.001; // 24 V/s slew rate limit
                    driveSlewV += std::clamp(targetDriveV - driveSlewV, -maxStepV, maxStepV);
                    for (int i = 0; i < 4; ++i)
                    {
                        if (t < 1.7)
                        {
                            double err = targetAngle - m.GetModule(i).GetState().unwrappedSteerAngle;
                            double vel = m.GetModule(i).GetState().steerVelocity;
                            double steerV = std::clamp(12.0 * err - 0.35 * vel, -8.0, 8.0);
                            in.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].mode = MotorControlMode::Voltage;
                            in.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].demand = steerV;
                            in.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].supplyCurrentLimit = 20.0;
                            in.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].mode = MotorControlMode::Voltage;
                            in.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].demand = driveSlewV;
                            in.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].supplyCurrentLimit = 30.0;
                        }
                        else
                        {
                            in.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].mode = MotorControlMode::Disabled;
                            in.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].neutralMode = NeutralMode::Coast;
                            in.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].mode = MotorControlMode::Disabled;
                            in.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].neutralMode = NeutralMode::Coast;
                        }
                    }
                    m.Step(0.001, in, terrain, subSteps);
                    constexpr double radToDeg = 180.0 / 3.14159265358979323846;
                    trace.push_back({
                        m.GetModule(0).GetState().unwrappedSteerAngle * radToDeg,
                        m.GetModule(0).GetState().steerVelocity * radToDeg,
                        glm::length(glm::vec2(m.GetChassisState().linearVelocity)),
                        m.GetBatteryTerminalVoltage()
                    });
                }
                return trace;
            };
            auto trace1k = runManeuver(1); // 1 kHz
            auto trace4k = runManeuver(4); // 4 kHz reference
            double sumSteerSq = 0.0, sumRateSq = 0.0, sumSpeedSq = 0.0, sumBattSq = 0.0;
            bool allFinite = true;
            for (size_t k = 0; k < trace1k.size(); ++k)
            {
                if (!std::isfinite(trace1k[k].steerDeg) || !std::isfinite(trace1k[k].speedMps)) allFinite = false;
                double dS = trace1k[k].steerDeg - trace4k[k].steerDeg;
                double dR = trace1k[k].steerRateDegS - trace4k[k].steerRateDegS;
                double dV = trace1k[k].speedMps - trace4k[k].speedMps;
                double dB = trace1k[k].battV - trace4k[k].battV;
                sumSteerSq += dS * dS;
                sumRateSq += dR * dR;
                sumSpeedSq += dV * dV;
                sumBattSq += dB * dB;
            }
            double steerRms = std::sqrt(sumSteerSq / trace1k.size());
            double rateRms = std::sqrt(sumRateSq / trace1k.size());
            double speedRms = std::sqrt(sumSpeedSq / trace1k.size());
            double battRms = std::sqrt(sumBattSq / trace1k.size());
            std::cout << "  [Benchmark 1kHz vs 4kHz] steerRMS=" << steerRms
                      << " deg, rateRMS=" << rateRms << " deg/s, speedRMS=" << speedRms
                      << " m/s, battRMS=" << battRms << " V\n";
            TEST_EXPECT_TRUE(ctx, allFinite);
            TEST_EXPECT_TRUE(ctx, steerRms <= 0.5);
            TEST_EXPECT_TRUE(ctx, rateRms <= 10.0);
            TEST_EXPECT_TRUE(ctx, speedRms <= 0.02);
            TEST_EXPECT_TRUE(ctx, battRms <= 0.05);
        }

        // -------------------------------------------------------------
        // T27. Steer Scrub Physics (5-Point Convected Brush Model)
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig cfg = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            auto runSteerCase = [&](double normalForce, double rollSpeed, double driveSat)
            {
                SwerveModuleModel mod(cfg.modules[0], cfg.steer, cfg.drive, cfg.tire);
                MotorCommand cmd;
                cmd.mode = MotorControlMode::Voltage;
                cmd.demand = 4.0;
                for (int k = 0; k < 250; ++k)
                {
                    mod.StepSteer(cmd, 12.0, 0.0, 0.001, normalForce, rollSpeed, driveSat);
                }
                return mod.GetState();
            };

            auto stAir = runSteerCase(0.0, 0.0, 0.0);
            auto stStat = runSteerCase(125.0, 0.0, 0.0);
            auto stRoll = runSteerCase(125.0, 4.0, 0.0);
            auto stHighDrive = runSteerCase(125.0, 0.0, 0.90);

            TEST_EXPECT_NEAR(ctx, stAir.lastScrubTorqueNm, 0.0, 1e-12);
            TEST_EXPECT_TRUE(ctx, stStat.lastScrubTorqueNm > 0.3);
            TEST_EXPECT_TRUE(ctx, stStat.steerVelocity < stAir.steerVelocity - 0.2);
            TEST_EXPECT_TRUE(ctx, stRoll.steerVelocity > stStat.steerVelocity);
            TEST_EXPECT_TRUE(ctx, stHighDrive.lastScrubTorqueNm < stStat.lastScrubTorqueNm);
        }

        // -------------------------------------------------------------
        // T28. Steer Scrub Reaction Yaw Torque & Dissipative Conservation
        // -------------------------------------------------------------
        {
            SwerveDrivetrainConfig cfg = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            FlatCarpetTerrain terrain;
            SwerveDrivetrainModel model(cfg);

            SimInputs in;
            in.robotEnabled = true;
            for (int i = 0; i < 4; ++i)
            {
                in.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].mode = MotorControlMode::Voltage;
                in.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].demand = 8.0;
                in.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].mode = MotorControlMode::Disabled;
                in.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].neutralMode = NeutralMode::Coast;
            }
            for (int k = 0; k < 200; ++k)
            {
                model.Step(0.001, in, terrain);
            }
            // Spinning all 4 modules CCW+ on carpet pushes ground CCW+, so reaction yaw torque turns chassis CW-
            TEST_EXPECT_TRUE(ctx, model.GetChassisState().angularVelocity.z < -1e-3);

            // Pure passive scrub dissipation: scrub power P = tau_scrub * omega_rel >= 0 at every step
            // and scrub strictly increases yaw damping compared to zero-scrub reference.
            SwerveDrivetrainConfig noScrubCfg = cfg;
            noScrubCfg.steer.scrubEffectiveRadius = 0.0;

            SwerveDrivetrainModel spinModel(cfg);
            SwerveDrivetrainModel spinNoScrub(noScrubCfg);
            auto snap = spinModel.CaptureSnapshot();
            snap.chassisMotion.angularVelocity = glm::vec3(0.0f, 0.0f, 2.0f);
            spinModel.RestoreSnapshot(snap);
            spinNoScrub.RestoreSnapshot(snap);

            SimInputs brakeIn;
            brakeIn.robotEnabled = true;
            for (int i = 0; i < 4; ++i)
            {
                brakeIn.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].mode = MotorControlMode::Disabled;
                brakeIn.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].neutralMode = NeutralMode::Brake;
                brakeIn.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].mode = MotorControlMode::Disabled;
                brakeIn.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].neutralMode = NeutralMode::Coast;
            }
            double totalScrubWork = 0.0;
            double yawAt10MsScrub = 0.0;
            double yawAt10MsNoScrub = 0.0;
            for (int k = 0; k < 200; ++k)
            {
                spinModel.Step(0.001, brakeIn, terrain);
                spinNoScrub.Step(0.001, brakeIn, terrain);
                const double yawZ = spinModel.GetChassisState().angularVelocity.z;
                for (int i = 0; i < 4; ++i)
                {
                    const auto& ms = spinModel.GetModule(i).GetState();
                    totalScrubWork += ms.lastScrubTorqueNm * (ms.steerVelocity + yawZ) * 0.001;
                }
                if (k == 9)
                {
                    yawAt10MsScrub = yawZ;
                    yawAt10MsNoScrub = spinNoScrub.GetChassisState().angularVelocity.z;
                }
            }
            // Viscoelastic brush starts at zero deflection, so total work = stored elastic + friction heat > 0.
            TEST_EXPECT_TRUE(ctx, totalScrubWork > 0.01);
            // During active spin-down (t = 10 ms, before stop & bristle oscillation), scrub strictly reduces yaw speed.
            TEST_EXPECT_TRUE(ctx, yawAt10MsScrub < yawAt10MsNoScrub);
        }

        // =========================================================================
        // T29: Saturated Combined Slip Direction Parity (Chassis Solver vs Tire Model)
        // =========================================================================
        {
            std::cout << "  -> T29: Saturated combined slip direction parity\n";
            SwerveDrivetrainConfig cfg = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            SwerveDrivetrainModel model(cfg);
            FlatCarpetTerrain terrain;

            // Start chassis moving sideways (+Y = 0.7 m/s) and forward (+X = 0.7 m/s)
            // while wheels point straight along +X and spin fast (+3.0 m/s surface speed),
            // forcing heavy combined longitudinal (sx ~ -2.3 m/s) + lateral (sy = +0.7 m/s) slip.
            auto snap = model.CaptureSnapshot();
            snap.chassisMotion.linearVelocity = glm::vec3(0.7f, 0.7f, 0.0f);
            model.RestoreSnapshot(snap);
            for (int i = 0; i < 4; ++i)
            {
                auto& ms = model.GetModule(i).GetState();
                ms.steerAngle = 0.0;
                ms.wheelVelocity = 3.0 / cfg.tire.wheelRadius;
            }

            SimInputs driveIn;
            driveIn.robotEnabled = true;
            for (int i = 0; i < 4; ++i)
            {
                driveIn.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].mode = MotorControlMode::Voltage;
                driveIn.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)].demand = 0.0;
                driveIn.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].mode = MotorControlMode::Voltage;
                driveIn.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)].demand = 12.0;
            }

            const glm::vec3 vBefore = model.GetChassisState().linearVelocity;
            model.Step(0.001, driveIn, terrain, 1, true);
            const glm::vec3 vAfter = model.GetChassisState().linearVelocity;
            const double ax = (vAfter.x - vBefore.x) / 0.001;
            const double ay = (vAfter.y - vBefore.y) / 0.001;

            // True slip vector is roughly (-2.3, +0.7) -> force ratio |Fx / Fy| should be ~3.0x
            // (previously ~1.1x when SwerveChassisSolver scaled unsaturated Kx against Ky).
            TEST_EXPECT_TRUE(ctx, ax > 0.0);
            TEST_EXPECT_TRUE(ctx, ay < 0.0);
            TEST_EXPECT_TRUE(ctx, (ax / std::abs(ay)) > 2.2);
        }

        std::cout << "[DONE] SwerveModelTest\n";
    }
}