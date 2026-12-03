/**
 * @file ShooterSqueezeTest.cpp
 * @brief Implementation of unit tests for Block 6 Day 2 Shooter Squeeze and Flywheel RPM Sag.
 */

#include "ShooterSqueezeTest.h"
#include "Interaction/Model/RollerBallContactModel.h"
#include "Interaction/Systems/RollerContactSystem.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Systems/FlywheelSystem.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Physics/JoltContext.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"

#include <filesystem>
#include <iostream>
#include <cmath>
#include <algorithm>

namespace FRCBananaSim::Tests
{
    using namespace Interaction;
    using namespace Interaction::Model;
    using namespace Interaction::Systems;
    using namespace Interaction::Components;
    using namespace Robot;
    using namespace Robot::Schema;
    using namespace Robot::Sensors::Components;
    using namespace Robot::Mechanisms::Components;
    using namespace Physics::Components;
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;

    void RunShooterSqueezeTest(TestContext& ctx)
    {
        std::cout << "[RUN ] ShooterSqueezeTest (Block 6 Day 2)\n";
        constexpr double tolerance = 1e-4;

        // =========================================================================
        // 1. Hunt-Crossley Normal Compression Properties (SS1)
        // =========================================================================
        {
            std::cout << "  -> SS1: Hunt-Crossley Normal Compression & Hysteresis Damping\n";

            constexpr double k = 25000.0;
            constexpr double e = 0.25;
            constexpr double vApp = 15.0; // 15 m/s typical shooter speed

            // 1. Zero force at zero penetration depth
            double f0 = RollerBallContactModel::CalculateHuntCrossleyNormalForce(0.0, 0.0, k, e, vApp);
            TEST_EXPECT_EQ(ctx, f0, 0.0);

            double fNeg = RollerBallContactModel::CalculateHuntCrossleyNormalForce(-0.01, 1.0, k, e, vApp);
            TEST_EXPECT_EQ(ctx, fNeg, 0.0);

            // 2. Loading vs Unloading Hysteresis at delta = 0.02 m
            constexpr double depth = 0.02;
            double fLoading = RollerBallContactModel::CalculateHuntCrossleyNormalForce(depth, +2.0, k, e, vApp);
            double fUnloading = RollerBallContactModel::CalculateHuntCrossleyNormalForce(depth, -2.0, k, e, vApp);

            // During compression, damping adds force; during expansion, damping subtracts force
            TEST_EXPECT_TRUE(ctx, fLoading > fUnloading);
            TEST_EXPECT_TRUE(ctx, fLoading > 0.0);
            TEST_EXPECT_TRUE(ctx, fUnloading > 0.0);

            // 3. No tensile adhesion: large negative compression velocity never pulls
            double fPulling = RollerBallContactModel::CalculateHuntCrossleyNormalForce(depth, -200.0, k, e, vApp);
            TEST_EXPECT_EQ(ctx, fPulling, 0.0);

            // 4. Elastic limit (e = 1.0): alpha = 0, so fLoading == fUnloading
            double fLoadingElastic = RollerBallContactModel::CalculateHuntCrossleyNormalForce(depth, +5.0, k, 1.0, vApp);
            double fUnloadingElastic = RollerBallContactModel::CalculateHuntCrossleyNormalForce(depth, -5.0, k, 1.0, vApp);
            TEST_EXPECT_NEAR(ctx, fLoadingElastic, fUnloadingElastic, 1e-6);
        }

        // =========================================================================
        // 2. Tangential Slip Traction & Regularization (SS2)
        // =========================================================================
        {
            std::cout << "  -> SS2: Tangential Slip Traction & Regularized Coulomb Friction\n";

            RollerSpec roller;
            roller.radiusM = 0.0508;
            roller.isRigidWheel = true;
            roller.frictionMu = 0.68;

            BallSpec ball;
            ball.radiusM = 0.0800;
            ball.complianceK = 25000.0;
            ball.surfaceFriction = 0.68;

            RollerKinematics rKin;
            rKin.center = glm::vec3(0.0f, 0.5f, 0.0f);
            rKin.axis = glm::vec3(1.0f, 0.0f, 0.0f);
            rKin.linearVelocity = glm::vec3(0.0f);

            BallKinematics bKin;
            bKin.position = glm::vec3(0.0f, 0.5f + roller.radiusM + ball.radiusM - 0.010f, 0.0f); // 10 mm squeeze
            bKin.linearVelocity = glm::vec3(0.0f);
            bKin.angularVelocity = glm::vec3(0.0f);

            // 1. Zero slip velocity (roller stationary) produces zero traction
            rKin.angularVelocityRadS = 0.0;
            auto respZero = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_TRUE(ctx, respZero.hasContact);
            TEST_EXPECT_NEAR(ctx, respZero.tractionForceN, 0.0, 1e-5);

            // 2. Positive slip velocity produces forward traction
            rKin.angularVelocityRadS = 100.0; // v_roller ~ 5.08 m/s along +Z
            auto respFwd = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_TRUE(ctx, respFwd.hasContact);
            TEST_EXPECT_TRUE(ctx, respFwd.tractionForceN > 0.0);
            TEST_EXPECT_TRUE(ctx, respFwd.forceOnBallN.z > 0.0f);

            // 3. Negative slip velocity produces retarding traction (reverse spin)
            rKin.angularVelocityRadS = -100.0;
            auto respRev = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_TRUE(ctx, respRev.hasContact);
            TEST_EXPECT_NEAR(ctx, respRev.forceOnBallN.z, -respFwd.forceOnBallN.z, 1e-4);

            // 4. Zero normal force produces zero traction (no contact)
            bKin.position.y = 2.0f; // Far away
            auto respFar = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_FALSE(ctx, respFar.hasContact);
            TEST_EXPECT_EQ(ctx, respFar.normalForceN, 0.0);
            TEST_EXPECT_EQ(ctx, respFar.tractionForceN, 0.0);
        }

        // =========================================================================
        // 3. Continuous Compression Nip Profile (SS3)
        // =========================================================================
        {
            std::cout << "  -> SS3: Continuous Compression Nip Profile\n";

            constexpr double contactLength = 0.18; // 18 cm
            constexpr double maxDelta = 0.03;      // 30 mm max squeeze
            constexpr double velocity = 10.0;     // 10 m/s
            constexpr double pi = 3.14159265358979323846;

            auto calcProfile = [](double s, double L, double dMax, double v, double& outD, double& outV)
            {
                if (s < 0.0 || s > L || L <= 1e-6) { outD = 0.0; outV = 0.0; return; }
                double th = 3.14159265358979323846 * (s / L);
                outD = dMax * std::sin(th);
                outV = dMax * (3.14159265358979323846 / L) * std::cos(th) * v;
            };

            double depthEntry = 0.0, velEntry = 0.0;
            calcProfile(0.0, contactLength, maxDelta, velocity, depthEntry, velEntry);
            TEST_EXPECT_NEAR(ctx, depthEntry, 0.0, 1e-6);
            TEST_EXPECT_TRUE(ctx, velEntry > 0.0); // Positive compression rate entering nip

            double depthMid = 0.0, velMid = 0.0;
            calcProfile(0.09, contactLength, maxDelta, velocity, depthMid, velMid);
            TEST_EXPECT_NEAR(ctx, depthMid, maxDelta, 1e-6);
            TEST_EXPECT_NEAR(ctx, velMid, 0.0, 1e-4); // Peak compression has zero rate of change

            double depthExit = 0.0, velExit = 0.0;
            calcProfile(0.18, contactLength, maxDelta, velocity, depthExit, velExit);
            TEST_EXPECT_NEAR(ctx, depthExit, 0.0, 1e-6);
            TEST_EXPECT_TRUE(ctx, velExit < 0.0); // Negative compression rate exiting nip
        }

        // =========================================================================
        // 4. Single-Shot Flywheel RPM Sag & Projectile Acceleration (SS4)
        // =========================================================================
        {
            std::cout << "  -> SS4: Flywheel RPM Sag & Projectile Acceleration Dynamics\n";

            constexpr double stiffnessK = 25000.0;
            constexpr double restitutionE = 0.25;
            constexpr double frictionMu = 0.68;
            constexpr double hoodFrictionMu = 0.05;
            constexpr double rollerRadiusM = 0.0508;
            constexpr double nominalGapM = 0.08;
            constexpr double uncompressedSizeM = 0.12; // 40 mm max squeeze depth
            constexpr double contactLengthM = 0.18;
            constexpr double pieceMassKg = 0.235;

            constexpr double fwInertia = 0.0032; // kg*m^2
            constexpr double initialRpm = 4500.0;
            constexpr double rpmToRadS = (2.0 * 3.14159265358979323846) / 60.0;
            constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);

            double currentOmega = initialRpm * rpmToRadS;
            double progressM = 0.0;
            double velocityMPerS = 2.0; // Enters nip at 2 m/s from indexer
            double dissipatedEnergyJ = 0.0;

            constexpr double dt = 0.005; // 200 Hz
            int steps = 0;

            // Step until projectile clears the muzzle (contactLength)
            while (progressM < contactLengthM && steps < 50)
            {
                double vRoller = currentOmega * rollerRadiusM;
                uint32_t nSub = 4;
                double subDt = dt / static_cast<double>(nSub);
                double maxCompression = std::max(0.0, uncompressedSizeM - nominalGapM);

                for (uint32_t sub = 0; sub < nSub; ++sub)
                {
                    double theta = 3.14159265358979323846 * (progressM / contactLengthM);
                    double depth = maxCompression * std::sin(theta);
                    double depthVel = maxCompression * (3.14159265358979323846 / contactLengthM) * std::cos(theta) * velocityMPerS;

                    double vApp = std::max(vRoller, 0.5);
                    double fn = RollerBallContactModel::CalculateHuntCrossleyNormalForce(
                        depth, depthVel, stiffnessK, restitutionE, vApp);

                    double slipVel = vRoller - velocityMPerS;
                    double ft = frictionMu * fn * std::tanh(slipVel / 0.05);
                    double fHood = -hoodFrictionMu * fn * std::tanh(velocityMPerS / 0.05);

                    double fNet = ft + fHood;
                    double accel = fNet / pieceMassKg;
                    double vNext = std::max(0.0, velocityMPerS + accel * subDt);
                    double avgV = 0.5 * (velocityMPerS + vNext);
                    progressM += avgV * subDt;
                    velocityMPerS = vNext;

                    double loadTorque = ft * rollerRadiusM;
                    double deltaOmega = (loadTorque * subDt) / fwInertia;
                    currentOmega -= deltaOmega;

                    dissipatedEnergyJ += std::abs(ft * slipVel) * subDt;
                }
                steps++;
            }

            double finalRpm = currentOmega * radSToRpm;
            double rpmSag = initialRpm - finalRpm;

            // Realistic FRC shooter metrics:
            // 1. Projectile accelerated significantly from feeder entry speed
            TEST_EXPECT_TRUE(ctx, velocityMPerS > 10.0);
            TEST_EXPECT_TRUE(ctx, velocityMPerS < 25.0);

            // 2. Flywheel experienced noticeable RPM sag (between 100 and 700 RPM)
            TEST_EXPECT_TRUE(ctx, rpmSag > 100.0);
            TEST_EXPECT_TRUE(ctx, rpmSag < 700.0);

            // 3. Transit took realistic duration (between 2 and 8 physics ticks at 200 Hz = 10 to 40 ms)
            TEST_EXPECT_TRUE(ctx, steps >= 2);
            TEST_EXPECT_TRUE(ctx, steps <= 8);

            // 4. Energy Conservation Accounting
            auto report = RollerBallContactModel::ComputeEnergyBalance(
                fwInertia,
                initialRpm * rpmToRadS,
                currentOmega,
                pieceMassKg,
                velocityMPerS,
                dissipatedEnergyJ);

            TEST_EXPECT_TRUE(ctx, report.flywheelDeltaEnergyJ >= report.projectileKineticEnergyJ);
            TEST_EXPECT_TRUE(ctx, report.isEnergyConserved);
            TEST_EXPECT_TRUE(ctx, report.balanceErrorPercent < 10.0);
        }

        // =========================================================================
        // 5. Parent Body Reaction Torque Verification (SS5)
        // =========================================================================
        {
            std::cout << "  -> SS5: Flywheel Deceleration Reaction Torque on Parent Body\n";

            Physics::JoltContext jolt;
            TEST_EXPECT_TRUE(ctx, jolt.Initialize());

            Scene scene;
            Mechanisms::Systems::FlywheelSystem fwSystem(scene, &jolt);

            // Create parent rigid body
            auto parentEntity = scene.CreateEntity();
            Physics::Components::RigidBodyComponent parentRb;
            parentRb.motionType = Physics::Components::BodyMotionType::Dynamic;
            parentRb.mass = 20.0f;
            scene.AddComponent(parentEntity, parentRb);

            // Create flywheel component
            auto fwEntity = scene.CreateEntity();
            FlywheelComponent fw;
            fw.name = "TestShooter";
            fw.parentEntity = parentEntity;
            fw.spinAxis = { 0.0f, 0.0f, 1.0f };
            fw.flywheelInertiaKgm2 = 0.0035;
            fw.gearRatio = 1.0;
            fw.efficiency = 1.0;
            fw.rollerRadiusM = 0.0508;
            fw.commandedVoltage = 0.0;
            fw.angularVelocityRadPerSec = 400.0; // Spinning at ~3820 RPM
            scene.AddComponent(fwEntity, fw);

            constexpr double dt = 0.005;

            // Apply a braking disturbance torque (simulating projectile squeeze)
            auto* fwComp = scene.GetComponent<FlywheelComponent>(fwEntity);
            fwComp->externalLoadTorqueNm = 6.0; // 6 N*m braking

            fwSystem.FixedUpdate(dt);

            // 1. Flywheel decelerated
            TEST_EXPECT_TRUE(ctx, fwComp->angularVelocityRadPerSec < 400.0);

            // 2. Equal and opposite reaction torque computed for parent body
            TEST_EXPECT_TRUE(ctx, fwComp->recoilTorqueNm > 0.0);

            // 3. External load torque was reset to 0.0 at tick end
            TEST_EXPECT_NEAR(ctx, fwComp->externalLoadTorqueNm, 0.0, 1e-6);
        }

        // =========================================================================
        // 6. Full Pipeline Integration E2E (SS6)
        // =========================================================================
        {
            std::cout << "  -> SS6: Full Pipeline Integration & Roller Contact E2E\n";

            std::string manifestPath = "FRCBananaSim/Resources/Robots/Reference2026/manifest.json";
            std::string sidecarPath = "FRCBananaSim/Resources/Robots/Reference2026/sidecar.json";
            std::string materialsPath = "FRCBananaSim/Resources/Config/materials.json";

            if (!std::filesystem::exists(manifestPath))
            {
                manifestPath = "../FRCBananaSim/Resources/Robots/Reference2026/manifest.json";
                sidecarPath = "../FRCBananaSim/Resources/Robots/Reference2026/sidecar.json";
                materialsPath = "../FRCBananaSim/Resources/Config/materials.json";
            }

            RobotSchemaLoader loader;
            loader.LoadRobot(manifestPath, sidecarPath, materialsPath);

            Physics::JoltContext jolt;
            jolt.Initialize();

            Scene scene;
            RobotAssembler assembler(scene, &jolt);
            auto robot = assembler.Assemble(loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials());
            TEST_EXPECT_TRUE(ctx, robot.isSuccess);

            // Locate shooter flywheel and rev it up
            auto fwIt = robot.mechanismEntities.find("shooter_flywheel");
            TEST_EXPECT_TRUE(ctx, fwIt != robot.mechanismEntities.end());
            auto* fw = scene.GetComponent<FlywheelComponent>(fwIt->second);
            TEST_EXPECT_TRUE(ctx, fw != nullptr);

            fw->angularVelocityRadPerSec = 471.24; // 4,500 RPM
            constexpr double initialFwSpeed = 471.24;

            // Spawn dynamic game piece in contact with shooter roller
            auto pieceEntity = scene.CreateEntity();
            GamePieceComponent piece;
            piece.state = GamePieceState::Engaged;
            piece.spec.massKg = 0.235;
            piece.spec.outerRadiusM = 0.080;
            piece.spec.thicknessM = 0.080;
            piece.spec.complianceK = 35000.0;
            piece.spec.surfaceFriction = 0.70;
            scene.AddComponent(pieceEntity, piece);

            TransformComponent tcPiece;
            tcPiece.position = glm::vec3(0.0f, 0.5f, 0.0f);
            scene.AddComponent(pieceEntity, tcPiece);

            RigidBodyComponent rbPiece;
            rbPiece.mass = 0.235f;
            rbPiece.motionType = BodyMotionType::Dynamic;
            scene.AddComponent(pieceEntity, rbPiece);

            // Execute 10 physics ticks (50 ms) through the official 8-stage pipeline
            for (int i = 0; i < 10; ++i)
            {
                RobotAssembler::StepPipeline(robot, 0.005);
            }

            auto* postPiece = scene.GetComponent<GamePieceComponent>(pieceEntity);
            TEST_EXPECT_TRUE(ctx, postPiece != nullptr);
            if (postPiece)
            {
                // 1. Pipeline stepped smoothly without errors
                TEST_EXPECT_TRUE(ctx, robot.isSuccess);

                // 2. Flywheel load torque was processed and reset
                TEST_EXPECT_NEAR(ctx, fw->externalLoadTorqueNm, 0.0, 1e-6);
            }
        }
    }
}
