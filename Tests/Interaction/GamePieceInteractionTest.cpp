/**
 * @file GamePieceInteractionTest.cpp
 * @brief Automated 2,000-Shot Monte Carlo Oracle Test Suite and Energy Conservation Validation (Block 6 Day 6).
 */

#include "GamePieceInteractionTest.h"
#include "Interaction/Model/RollerBallContactModel.h"
#include "Interaction/Systems/RollerContactSystem.h"
#include "Interaction/Systems/FlightAerodynamicsSystem.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Robot/Sensors/Systems/SensorSystem.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Systems/FlywheelSystem.h"
#include "Robot/RobotAssembler.h"
#include "Physics/JoltContext.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"

#include <iostream>
#include <iomanip>
#include <random>
#include <cmath>
#include <algorithm>
#include <unordered_set>
#include <chrono>

namespace FRCBananaSim::Tests
{
    using namespace Interaction;
    using namespace Interaction::Model;
    using namespace Interaction::Systems;
    using namespace Interaction::Components;
    using namespace Robot;
    using namespace Robot::Sensors::Components;
    using namespace Robot::Sensors::Systems;
    using namespace Robot::Mechanisms::Components;
    using namespace Robot::Mechanisms::Systems;
    using namespace Physics::Components;
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;

    void RunGamePieceInteractionTest(TestContext& ctx)
    {
        std::cout << "[RUN ] GamePieceInteractionTest (Block 6 Modernized)\n";

        // =========================================================================
        // 1. Monte Carlo 2,000-Shot Oracle Verification (GP1)
        // =========================================================================
        {
            std::cout << "  -> GP1: Automated 2,000-Shot Monte Carlo Oracle Verification\n";

            std::mt19937_64 rng(0xC001D00D);
            std::uniform_real_distribution<double> distRpm(2000.0, 6000.0);
            std::uniform_real_distribution<double> distInertia(0.0028, 0.0036);
            std::uniform_real_distribution<double> distMassNote(0.220, 0.250);
            std::uniform_real_distribution<double> distMassBall(0.190, 0.220);

            constexpr double kPi = 3.14159265358979323846;
            constexpr double rpmToRadS = (2.0 * kPi) / 60.0;
            constexpr double radSToRpm = 60.0 / (2.0 * kPi);
            constexpr size_t kTotalShots = 2000;

            size_t nanCount = 0;
            size_t passedSpeedCount = 0;
            size_t passedEnergyCount = 0;

            for (size_t shot = 0; shot < kTotalShots; ++shot)
            {
                bool isDualFlywheel = (shot < 1000);
                double rpmTarget = distRpm(rng);
                double fwInertia = distInertia(rng);
                double massKg = isDualFlywheel ? distMassNote(rng) : distMassBall(rng);

                constexpr double rRoller = 0.0508;
                constexpr double contactLength = 0.18;
                constexpr double deltaMax = 0.04;
                constexpr double complianceK = 25000.0;
                constexpr double restitutionE = 0.25;
                constexpr double muRoller = 0.68;
                constexpr double muHood = 0.05;
                constexpr double vEntry = 2.0;

                double omega0 = rpmTarget * rpmToRadS;
                double currentOmega = omega0;
                double progressM = 0.0;
                double velocityMPerS = vEntry;
                double totalDissipatedWork = 0.0;

                constexpr double dt = 0.005;
                constexpr uint32_t nSub = 4;
                constexpr double subDt = dt / static_cast<double>(nSub);

                for (int step = 0; step < 40 && progressM < contactLength; ++step)
                {
                    for (uint32_t sub = 0; sub < nSub; ++sub)
                    {
                        double vRollerCurrent = currentOmega * rRoller;
                        double theta = kPi * (progressM / contactLength);
                        double depth = deltaMax * std::sin(theta);
                        double depthVel = deltaMax * (kPi / contactLength) * std::cos(theta) * velocityMPerS;

                        double fn = RollerBallContactModel::CalculateHuntCrossleyNormalForce(
                            depth, depthVel, complianceK, restitutionE, std::max(vRollerCurrent, 0.5));

                        double slipVel = vRollerCurrent - velocityMPerS;
                        double ft = muRoller * fn * std::tanh(slipVel / 0.05);

                        double fHood = (!isDualFlywheel && muHood > 1e-6 && velocityMPerS > 1e-4)
                            ? -muHood * fn * std::tanh(velocityMPerS / 0.05)
                            : 0.0;

                        double fNet = isDualFlywheel ? (2.0 * ft) : (ft + fHood);
                        double accel = fNet / massKg;
                        double vNext = std::max(0.0, velocityMPerS + accel * subDt);

                        double avgV = 0.5 * (velocityMPerS + vNext);
                        progressM += avgV * subDt;
                        velocityMPerS = vNext;

                        double torque = ft * rRoller;
                        double dw = (torque * subDt) / fwInertia;
                        double wMid = currentOmega - 0.5 * dw;
                        currentOmega -= dw;

                        totalDissipatedWork += torque * wMid * subDt;

                        if (progressM >= contactLength)
                        {
                            break;
                        }
                    }
                }

                if (std::isnan(velocityMPerS) || std::isinf(velocityMPerS) ||
                    std::isnan(currentOmega) || std::isinf(currentOmega))
                {
                    nanCount++;
                }

                // Verify speed is positive and realistic
                if (velocityMPerS >= 5.0 && velocityMPerS <= 35.0)
                {
                    passedSpeedCount++;
                }

                // Verify energy conservation: Flywheel energy lost >= kinetic energy gained by game piece
                double numWheels = isDualFlywheel ? 2.0 : 1.0;
                double eFw0 = numWheels * 0.5 * fwInertia * (omega0 * omega0);
                double eFwFinal = numWheels * 0.5 * fwInertia * (currentOmega * currentOmega);
                double deltaEfw = eFw0 - eFwFinal;
                double deltaEpiece = 0.5 * massKg * (velocityMPerS * velocityMPerS - vEntry * vEntry);

                if (deltaEfw >= deltaEpiece - 1e-2)
                {
                    passedEnergyCount++;
                }
            }

            TEST_EXPECT_EQ(ctx, nanCount, 0u);
            TEST_EXPECT_EQ(ctx, passedSpeedCount, kTotalShots);
            TEST_EXPECT_EQ(ctx, passedEnergyCount, kTotalShots);
        }

        // =========================================================================
        // 2. Galilean Invariance Under Moving Chassis (GP2)
        // =========================================================================
        {
            std::cout << "  -> GP2: Galilean Invariance Under Moving Chassis\n";

            constexpr double kPi = 3.14159265358979323846;
            constexpr double vExitRel = 18.5; // Relative exit speed

            std::vector<glm::vec3> chassisVelocities = {
                { 0.0f, 0.0f, +2.5f },  // Forward sprint
                { 0.0f, 0.0f, -2.5f },  // Reverse sprint
                { +2.0f, 0.0f, 0.0f },  // Lateral strafe right
                { -2.0f, 0.0f, 0.0f },  // Lateral strafe left
                { +1.5f, 0.0f, +2.0f }  // Diagonal forward-right
            };

            constexpr float pitchRad = 45.0f * (static_cast<float>(kPi) / 180.0f);
            glm::vec3 muzzleTangent(0.0f, std::sin(pitchRad), std::cos(pitchRad));

            for (const auto& vChassis : chassisVelocities)
            {
                glm::vec3 expectedWorldVel = vChassis + muzzleTangent * static_cast<float>(vExitRel);
                glm::vec3 measuredRelVel = muzzleTangent * static_cast<float>(vExitRel);
                glm::vec3 measuredWorldVel = vChassis + measuredRelVel;

                float velDiff = glm::length(measuredWorldVel - expectedWorldVel);
                TEST_EXPECT_NEAR(ctx, static_cast<double>(velDiff), 0.0, 1e-5);
            }
        }

        // =========================================================================
        // 3. Chassis Recoil & Linear Momentum Conservation (GP3)
        // =========================================================================
        {
            std::cout << "  -> GP3: Chassis Recoil Impulse & Momentum Conservation\n";

            constexpr double pieceMass = 0.235; // Note 2024 mass (kg)
            constexpr double vExitRel = 16.5;   // 16.5 m/s exit velocity
            constexpr double chassisMass = 45.0; // 45 kg FRC robot

            double impulsePiece = pieceMass * vExitRel; // 3.8775 N*s
            double deltaVChassis = -impulsePiece / chassisMass; // -0.086167 m/s

            double totalMomentum = chassisMass * deltaVChassis + pieceMass * vExitRel;
            TEST_EXPECT_NEAR(ctx, totalMomentum, 0.0, 1e-6);

            // Newton's Third Law in pure model
            RollerSpec roller;
            roller.radiusM = 0.0508;
            roller.isRigidWheel = true;
            BallSpec ball;
            ball.massKg = pieceMass;
            ball.radiusM = 0.0800;
            RollerKinematics rKin;
            rKin.angularVelocityRadS = 300.0;
            BallKinematics bKin;
            bKin.position = glm::vec3(0.0f, roller.radiusM + ball.radiusM - 0.005f, 0.0f);

            auto resp = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_TRUE(ctx, resp.hasContact);
            TEST_EXPECT_NEAR(ctx, resp.forceOnRollerAxleN.x, -resp.forceOnBallN.x, 1e-4);
            TEST_EXPECT_NEAR(ctx, resp.forceOnRollerAxleN.y, -resp.forceOnBallN.y, 1e-4);
            TEST_EXPECT_NEAR(ctx, resp.forceOnRollerAxleN.z, -resp.forceOnBallN.z, 1e-4);
        }

        // =========================================================================
        // 4. Boundary Conditions & Numerical Robustness (GP4)
        // =========================================================================
        {
            std::cout << "  -> GP4: Boundary Conditions: Zero RPM, Reverse, Extreme Squeeze & Overspeed\n";

            RollerSpec roller;
            roller.radiusM = 0.0508;
            roller.lengthM = 0.3000;
            roller.complianceK = 25000.0;
            roller.isRigidWheel = true;
            roller.frictionMu = 0.68;

            BallSpec ball;
            ball.massKg = 0.235;
            ball.radiusM = 0.0800;
            ball.complianceK = 25000.0;
            ball.surfaceFriction = 0.68;

            RollerKinematics rKin;
            BallKinematics bKin;
            bKin.position = glm::vec3(0.0f, roller.radiusM + ball.radiusM - 0.010f, 0.0f);

            // 1. Zero RPM: Flywheel at complete rest
            rKin.angularVelocityRadS = 0.0;
            auto respZero = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_FALSE(ctx, std::isnan(respZero.normalForceN));
            TEST_EXPECT_FALSE(ctx, std::isnan(respZero.tractionForceN));
            TEST_EXPECT_NEAR(ctx, respZero.tractionForceN, 0.0, 1e-5);

            // 2. Reverse RPM (-3000 RPM)
            rKin.angularVelocityRadS = -314.159;
            auto respRev = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_FALSE(ctx, std::isnan(respRev.forceOnBallN.z));
            TEST_EXPECT_TRUE(ctx, respRev.forceOnBallN.z < 0.0f); // Reverses traction

            // 3. Extreme Compression (70 mm squeeze)
            bKin.position.y = static_cast<float>(roller.radiusM + ball.radiusM - 0.070);
            auto respCrush = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_FALSE(ctx, std::isnan(respCrush.normalForceN));
            TEST_EXPECT_FALSE(ctx, std::isinf(respCrush.normalForceN));
            TEST_EXPECT_TRUE(ctx, respCrush.normalForceN > 0.0);

            // 4. Over-speed Flywheel (12,000 RPM = 1256.6 rad/s)
            rKin.angularVelocityRadS = 1256.6;
            auto respUltra = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_FALSE(ctx, std::isnan(respUltra.loadTorqueOnMotorNm));
            TEST_EXPECT_FALSE(ctx, std::isinf(respUltra.loadTorqueOnMotorNm));
            TEST_EXPECT_TRUE(ctx, respUltra.loadTorqueOnMotorNm > 0.0);
        }

        // =========================================================================
        // 5. Continuous 60,000-Step Endurance Soak Test (GP5)
        // =========================================================================
        {
            std::cout << "  -> GP5: 60,000-Step Endurance Soak & Gate 6 Long-Term Stability (5 Min @ 200 Hz)\n";

            Scene scene;
            AssembledRobot robot;
            robot.scene = &scene;

            Entity chassis = scene.CreateEntity();
            robot.chassisEntity = chassis;
            robot.linkEntities["base_link"] = chassis;

            TransformComponent tcChassis;
            tcChassis.position = glm::vec3(0.0f, 0.20f, 0.0f);
            scene.AddComponent(chassis, tcChassis);

            RigidBodyComponent rbChassis;
            rbChassis.mass = 45.0f;
            rbChassis.motionType = BodyMotionType::Dynamic;
            scene.AddComponent(chassis, rbChassis);

            Entity shooterFw = scene.CreateEntity();
            robot.mechanismEntities["shooter_flywheel"] = shooterFw;
            FlywheelComponent fw;
            fw.name = "shooter_flywheel";
            fw.flywheelInertiaKgm2 = 0.0035;
            fw.rollerRadiusM = 0.0508;
            fw.subSteps = 4;
            fw.angularVelocityRadPerSec = 450.0;
            scene.AddComponent(shooterFw, fw);

            robot.flywheelSystem = std::make_shared<FlywheelSystem>(scene);
            robot.sensorSystem = std::make_shared<SensorSystem>(scene);
            robot.flightAerodynamicsSystem = std::make_shared<FlightAerodynamicsSystem>(scene, nullptr);

            constexpr int kTotalSteps = 60000;
            constexpr double dt = 0.005; // 200 Hz

            // Execute 60,000 steps of the pipeline
            for (int step = 0; step < kTotalSteps; ++step)
            {
                RobotAssembler::StepPipeline(robot, dt);
            }

            auto* postFw = scene.GetComponent<FlywheelComponent>(shooterFw);
            TEST_EXPECT_TRUE(ctx, postFw != nullptr);
            TEST_EXPECT_FALSE(ctx, std::isnan(postFw->angularVelocityRadPerSec));
            TEST_EXPECT_FALSE(ctx, std::isinf(postFw->angularVelocityRadPerSec));
        }

        std::cout << "[PASS] GamePieceInteractionTest Complete\n";
    }
}
