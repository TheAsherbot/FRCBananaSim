/**
 * @file IntakeCaptureTest.cpp
 * @brief Implementation of unit tests for Block 6 Intake Series Compliance and Ray-Cast Optical Beam Break.
 */

#include "IntakeCaptureTest.h"
#include "Interaction/Model/RollerBallContactModel.h"
#include "Interaction/Systems/RollerContactSystem.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Robot/Sensors/Systems/SensorSystem.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/RobotAssembler.h"
#include "Physics/JoltContext.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Systems/PhysicsSystem.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"

#include <iostream>
#include <cmath>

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
    using namespace Physics::Components;
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;

    void RunIntakeCaptureTest(TestContext& ctx)
    {
        std::cout << "[RUN ] IntakeCaptureTest (Block 6 Day 4 Rewrite)\n";
        constexpr double tolerance = 1e-4;

        // =========================================================================
        // 1. 3D Geometric Roller-Ball Penetration Dynamics (IC1)
        // =========================================================================
        {
            std::cout << "  -> IC1: 3D Geometric Roller-Ball Penetration & Contact Boundaries\n";

            RollerSpec roller;
            roller.radiusM = 0.0508;
            roller.lengthM = 0.3000;
            roller.isRigidWheel = false; // Intake wheel is compliant
            roller.complianceK = 40000.0;
            roller.frictionMu = 0.85;

            BallSpec ball;
            ball.radiusM = 0.0800;
            ball.complianceK = 35000.0;
            ball.surfaceFriction = 0.70;

            RollerKinematics rKin;
            rKin.center = glm::vec3(0.0f, 0.20f, 0.0f);
            rKin.axis = glm::vec3(1.0f, 0.0f, 0.0f); // Along X
            rKin.linearVelocity = glm::vec3(0.0f);
            rKin.angularVelocityRadS = 200.0;

            BallKinematics bKin;
            bKin.linearVelocity = glm::vec3(0.0f);
            bKin.angularVelocity = glm::vec3(0.0f);

            // 1. Ball penetrating roller by 10 mm
            bKin.position = glm::vec3(0.0f, 0.20f + roller.radiusM + ball.radiusM - 0.010f, 0.0f);
            auto respIn = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_TRUE(ctx, respIn.hasContact);
            TEST_EXPECT_NEAR(ctx, respIn.penetrationM, 0.010, 1e-4);
            TEST_EXPECT_TRUE(ctx, respIn.normalForceN > 0.0);
            TEST_EXPECT_TRUE(ctx, respIn.tractionForceN > 0.0);

            // 2. Ball far outside contact distance (2.0 m away)
            bKin.position = glm::vec3(0.0f, 2.0f, 0.0f);
            auto respOut = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_FALSE(ctx, respOut.hasContact);
            TEST_EXPECT_EQ(ctx, respOut.penetrationM, 0.0);
            TEST_EXPECT_EQ(ctx, respOut.normalForceN, 0.0);

            // 3. Ball off the axial end of roller cylinder (|x| > length / 2)
            bKin.position = glm::vec3(0.25f, 0.20f + roller.radiusM + ball.radiusM - 0.010f, 0.0f); // x = 0.25 > 0.15
            auto respEnd = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_FALSE(ctx, respEnd.hasContact);
        }

        // =========================================================================
        // 2. Series Compliance on Intake vs Rigid Wheel on Flywheel (IC2)
        // =========================================================================
        {
            std::cout << "  -> IC2: Series Compliance: Intake (Series) vs Flywheel (Rigid Wheel)\n";

            constexpr double kBall = 35000.0;
            constexpr double kWheel = 40000.0;

            // 1. Flywheel: rigid wheel -> k_eff = kBall
            double kEffFlywheel = RollerBallContactModel::CalculateEffectiveStiffness(kBall, kWheel, true);
            TEST_EXPECT_NEAR(ctx, kEffFlywheel, kBall, tolerance);

            // 2. Intake: both wheel and game piece compress in series -> 1/k_eff = 1/k_b + 1/k_w
            // k_eff = (35000 * 40000) / (35000 + 40000) = 1400000000 / 75000 = 18666.6667 N/m^1.5
            double kEffIntake = RollerBallContactModel::CalculateEffectiveStiffness(kBall, kWheel, false);
            double kExpectedSeries = (kBall * kWheel) / (kBall + kWheel);
            TEST_EXPECT_NEAR(ctx, kEffIntake, kExpectedSeries, tolerance);
            TEST_EXPECT_TRUE(ctx, kEffIntake < kBall);
            TEST_EXPECT_TRUE(ctx, kEffIntake < kWheel);

            // 3. Normal force under series compliance is softer than rigid wheel at same penetration
            double fnSeries = RollerBallContactModel::CalculateHuntCrossleyNormalForce(0.010, 0.0, kEffIntake, 0.30, 5.0);
            double fnRigid = RollerBallContactModel::CalculateHuntCrossleyNormalForce(0.010, 0.0, kEffFlywheel, 0.30, 5.0);
            TEST_EXPECT_TRUE(ctx, fnSeries > 0.0);
            TEST_EXPECT_TRUE(ctx, fnRigid > fnSeries);
        }

        // =========================================================================
        // 3. Intake Pull Dynamics & Newton's Third Law Axle Reaction (IC3)
        // =========================================================================
        {
            std::cout << "  -> IC3: Intake Pull Dynamics & Newton's Third Law Reaction Force\n";

            RollerSpec roller;
            roller.radiusM = 0.0508;
            roller.lengthM = 0.3000;
            roller.isRigidWheel = false;
            roller.complianceK = 40000.0;
            roller.frictionMu = 0.85;

            BallSpec ball;
            ball.radiusM = 0.0800;
            ball.complianceK = 35000.0;
            ball.surfaceFriction = 0.70;

            RollerKinematics rKin;
            rKin.center = glm::vec3(0.0f, 0.12f, 0.0f);
            rKin.axis = glm::vec3(1.0f, 0.0f, 0.0f);
            rKin.linearVelocity = glm::vec3(0.0f);
            rKin.angularVelocityRadS = 250.0; // Spinning to pull piece along +Z

            BallKinematics bKin;
            bKin.position = glm::vec3(0.0f, 0.12f + roller.radiusM + ball.radiusM - 0.008f, 0.0f);
            bKin.linearVelocity = glm::vec3(0.0f); // Stationary ball on carpet
            bKin.angularVelocity = glm::vec3(0.0f);

            auto resp = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_TRUE(ctx, resp.hasContact);

            // 1. Traction pulls ball along +Z
            TEST_EXPECT_TRUE(ctx, resp.forceOnBallN.z > 0.0f);

            // 2. Newton's Third Law: reaction force on axle bearing is equal and opposite
            TEST_EXPECT_NEAR(ctx, resp.forceOnRollerAxleN.x, -resp.forceOnBallN.x, tolerance);
            TEST_EXPECT_NEAR(ctx, resp.forceOnRollerAxleN.y, -resp.forceOnBallN.y, tolerance);
            TEST_EXPECT_NEAR(ctx, resp.forceOnRollerAxleN.z, -resp.forceOnBallN.z, tolerance);

            // 3. Signed motor load torque opposes roller spin
            TEST_EXPECT_TRUE(ctx, resp.loadTorqueOnMotorNm > 0.0);
            TEST_EXPECT_TRUE(ctx, resp.slipPowerW > 0.0);
        }

        // =========================================================================
        // 4. Ray-Cast Optical Beam Break Occlusion & Debouncing (IC4)
        // =========================================================================
        {
            std::cout << "  -> IC4: Optical Beam-Break Ray Cast & Debounce Timing in Jolt\n";

            Physics::JoltContext jolt;
            TEST_EXPECT_TRUE(ctx, jolt.Initialize());

            Scene scene;
            SensorSystem sensorSys(scene, &jolt);
            Control::SimOutputs outputs;
            sensorSys.SetOutputs(&outputs);

            // 1. Create a parent link (chassis)
            Entity chassis = scene.CreateEntity();
            WorldTransformComponent wtChassis;
            wtChassis.worldPosition = glm::vec3(0.0f, 0.0f, 0.0f);
            wtChassis.worldRotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            scene.AddComponent(chassis, wtChassis);

            RigidBodyComponent rbChassis;
            rbChassis.motionType = BodyMotionType::Static;
            scene.AddComponent(chassis, rbChassis);

            // 2. Create beam break component crossing from x = -0.20 to x = +0.20 at y = 0.15, z = 0.0
            Entity beamEntity = scene.CreateEntity();
            BeamBreakComponent bb;
            bb.name = "intake_throat_sensor";
            bb.parentLink = chassis;
            bb.emitterLocalPosM = glm::vec3(-0.20f, 0.15f, 0.0f);
            bb.receiverLocalPosM = glm::vec3(+0.20f, 0.15f, 0.0f);
            bb.dioChannel = 3;
            bb.debounceTimeS = 0.010; // 10 ms debounce
            bb.normallyClosed = false;
            scene.AddComponent(beamEntity, bb);

            // Step 1: Beam is clear
            sensorSys.FixedUpdate(0.005);
            auto* pbb1 = scene.GetComponent<BeamBreakComponent>(beamEntity);
            TEST_EXPECT_FALSE(ctx, pbb1->isBroken);
            TEST_EXPECT_FALSE(ctx, pbb1->dioState);
            TEST_EXPECT_EQ(ctx, outputs.digitalInputs & (1u << 3), 0u);

            // 3. Spawn a physical rigid body ball blocking the optical laser path at (0, 0.15, 0)
            Entity ballEntity = scene.CreateEntity();
            TransformComponent tcBall;
            tcBall.position = glm::vec3(0.0f, 0.15f, 0.0f);
            scene.AddComponent(ballEntity, tcBall);

            ColliderComponent colBall;
            colBall.shape = ColliderShape::Sphere;
            colBall.radius = 0.080f;
            scene.AddComponent(ballEntity, colBall);

            RigidBodyComponent rbBall;
            rbBall.motionType = BodyMotionType::Dynamic;
            rbBall.mass = 0.235f;
            scene.AddComponent(ballEntity, rbBall);

            Physics::Systems::PhysicsSystem physSys(scene, jolt);
            physSys.RegisterOwnedEntities(scene.GetEntities());
            physSys.FixedUpdate(0.005); // Registers rigid body in Jolt

            // Step 2: Ray-cast detects physical ball occlusion
            sensorSys.FixedUpdate(0.005);
            auto* pbb2 = scene.GetComponent<BeamBreakComponent>(beamEntity);
            TEST_EXPECT_TRUE(ctx, pbb2->isBroken);
            // After 5 ms, debounce of 10 ms has not expired yet -> dioState still false
            TEST_EXPECT_FALSE(ctx, pbb2->dioState);

            // Step 3: Advance past 10 ms debounce threshold
            sensorSys.FixedUpdate(0.006);
            auto* pbb3 = scene.GetComponent<BeamBreakComponent>(beamEntity);
            TEST_EXPECT_TRUE(ctx, pbb3->isBroken);
            TEST_EXPECT_TRUE(ctx, pbb3->dioState);
            TEST_EXPECT_TRUE(ctx, (outputs.digitalInputs & (1u << 3)) != 0); // DIO 3 tripped!
        }

        // =========================================================================
        // 5. Continuous Intake Traction Acceleration (IC5)
        // =========================================================================
        {
            std::cout << "  -> IC5: Continuous Intake Traction Acceleration\n";

            RollerSpec roller;
            roller.radiusM = 0.0508;
            roller.isRigidWheel = false;
            roller.complianceK = 40000.0;
            roller.frictionMu = 0.85;

            BallSpec ball;
            ball.massKg = 0.235;
            ball.radiusM = 0.0800;
            ball.complianceK = 35000.0;
            ball.surfaceFriction = 0.70;

            RollerKinematics rKin;
            rKin.center = glm::vec3(0.0f, 0.12f, 0.0f);
            rKin.axis = glm::vec3(1.0f, 0.0f, 0.0f);
            rKin.angularVelocityRadS = 200.0; // v_roller = 10.16 m/s along +Z

            BallKinematics bKin;
            bKin.position = glm::vec3(0.0f, 0.12f + roller.radiusM + ball.radiusM - 0.006f, 0.0f);
            bKin.linearVelocity = glm::vec3(0.0f); // Starts from rest

            // Intake guide plate / floor constrains ball in Y while roller traction pulls along +Z
            constexpr double dt = 0.005; // 200 Hz
            for (int step = 0; step < 20; ++step)
            {
                auto resp = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
                if (resp.hasContact)
                {
                    // Floor/ramp reacts against normal squeeze; traction accelerates ball along +Z
                    glm::vec3 netForce(0.0f, 0.0f, resp.forceOnBallN.z);
                    glm::vec3 accel = netForce / static_cast<float>(ball.massKg);
                    bKin.linearVelocity += accel * static_cast<float>(dt);
                    bKin.position += bKin.linearVelocity * static_cast<float>(dt);
                }
            }

            // Ball accelerated forward along +Z from intake roller traction
            TEST_EXPECT_TRUE(ctx, bKin.linearVelocity.z > 1.0f);
            TEST_EXPECT_TRUE(ctx, bKin.position.z > 0.02f);
        }

        // =========================================================================
        // 6. High-RPM Centrifugal Wheel Expansion (IC6)
        // =========================================================================
        {
            std::cout << "  -> IC6: Centrifugal Wheel Expansion Curve & Capture Reach\n";

            constexpr double kRpmToRadS = 2.0 * 3.14159265358979323846 / 60.0;
            constexpr double baseR = 0.0508;       // 2.0 in radius (4.0 in diameter)
            constexpr double maxDiamGrowth = 0.0127; // +0.5 in diameter (+0.25 in = 0.00635 m radius)
            constexpr double refRpm = 2000.0;

            // Quadratic curve: 0 at 0 RPM, 25% at 0.5*refRpm, 100% clamped at >= refRpm, symmetric for negative RPM
            TEST_EXPECT_NEAR(ctx, RollerComponent::ComputeEffectiveRadiusM(baseR, maxDiamGrowth, refRpm, 0.0),
                             baseR, 1e-6);
            TEST_EXPECT_NEAR(ctx, RollerComponent::ComputeEffectiveRadiusM(baseR, maxDiamGrowth, refRpm, 1000.0 * kRpmToRadS),
                             baseR + 0.25 * (0.5 * maxDiamGrowth), 1e-6);
            TEST_EXPECT_NEAR(ctx, RollerComponent::ComputeEffectiveRadiusM(baseR, maxDiamGrowth, refRpm, 2000.0 * kRpmToRadS),
                             baseR + 0.5 * maxDiamGrowth, 1e-6);
            TEST_EXPECT_NEAR(ctx, RollerComponent::ComputeEffectiveRadiusM(baseR, maxDiamGrowth, refRpm, -4000.0 * kRpmToRadS),
                             baseR + 0.5 * maxDiamGrowth, 1e-6);

            // End-to-end RollerContactSystem test: a ball placed 3 mm outside the static roller reach
            // receives zero impulse at 0 RPM, and is grabbed & accelerated at >= refRpm.
            auto runExpansionReachProbe = [&](double omegaRadS) -> double
            {
                Physics::JoltContext jolt;
                if (!jolt.Initialize()) return 0.0;
                Scene scene;
                auto phys = std::make_shared<Physics::Systems::PhysicsSystem>(scene, jolt);

                Robot::AssembledRobot robot;
                robot.scene = &scene;
                robot.physicsSystem = phys;
                robot.slotIndex = 0;

                Entity fwEnt = scene.CreateEntity();
                FlywheelComponent fw;
                fw.name = "ExpandIntake";
                fw.flywheelInertiaKgm2 = 0.005;
                fw.angularVelocityRadPerSec = omegaRadS;
                fw.commandedVoltage = (std::abs(omegaRadS) > 1e-3) ? 12.0 : 0.0;
                fw.motorModel = Actuation::DCMotorModel::KrakenX44(3.0, 0.95);
                scene.AddComponent(fwEnt, fw);

                Entity rEnt = scene.CreateEntity();
                RollerComponent rc;
                rc.name = "ExpandRoller";
                rc.driverEntity = fwEnt;
                rc.axisLocal = { 1.0f, 0.0f, 0.0f };
                rc.centerLocalM = { 0.0f, 0.20f, 0.0f };
                rc.radiusM = baseR;
                rc.lengthM = 0.40;
                rc.maxDiameterExpansionM = maxDiamGrowth;
                rc.expansionRefRpm = refRpm;
                rc.rigid = false;
                rc.complianceK = 40000.0;
                rc.frictionMu = 0.85;
                rc.effectiveRadiusM = baseR;
                scene.AddComponent(rEnt, rc);

                Entity ballEnt = scene.CreateEntity();
                const double ballR = 0.075;
                // Gap = baseR + ballR + 0.002 m: out of reach at rest, +4.35 mm squeeze at full expansion!
                const float ballY = static_cast<float>(0.20 + baseR + ballR + 0.002);
                TransformComponent btc;
                btc.position = { 0.0f, ballY, 0.0f };
                scene.AddComponent(ballEnt, btc);
                WorldTransformComponent bwt;
                bwt.worldPosition = btc.position;
                scene.AddComponent(ballEnt, bwt);
                RigidBodyComponent brb;
                brb.motionType = BodyMotionType::Dynamic;
                brb.mass = 0.22f;
                brb.gravityFactor = 0.0f;
                brb.allowSleeping = false;
                scene.AddComponent(ballEnt, brb);
                ColliderComponent bcol;
                bcol.shape = ColliderShape::Sphere;
                bcol.radius = static_cast<float>(ballR);
                scene.AddComponent(ballEnt, bcol);
                GamePieceComponent bgp;
                bgp.spec.name = "Fuel";
                bgp.spec.outerRadiusM = ballR;
                bgp.spec.massKg = 0.22;
                bgp.spec.complianceK = 45000.0;
                bgp.spec.restitutionE = 0.05;
                bgp.spec.surfaceFriction = 0.85;
                scene.AddComponent(ballEnt, bgp);

                phys->RegisterOwnedEntities({ ballEnt });
                phys->FixedUpdate(0.0);
                RollerContactSystem::NotifyPieceLayoutChanged(scene);
                for (int i = 0; i < 6; ++i)
                {
                    RollerContactSystem::BeginTick(scene);
                    RollerContactSystem::UpdateRollerContacts(scene, robot, 0.005);
                    phys->FixedUpdate(0.005);
                    RollerContactSystem::FinalizeAnalyticContacts(scene, robot);
                }
                const auto* finalGp = scene.GetComponent<GamePieceComponent>(ballEnt);
                return finalGp ? static_cast<double>(finalGp->linearVelocity.z) : 0.0;
            };

            const double vzAtRest = runExpansionReachProbe(0.0);
            const double vzAtHighRpm = runExpansionReachProbe(refRpm * kRpmToRadS);
            TEST_EXPECT_NEAR(ctx, vzAtRest, 0.0, 1e-4);
            TEST_EXPECT_TRUE(ctx, vzAtHighRpm > 0.25);
        }

        std::cout << "[PASS] IntakeCaptureTest Complete\n";
    }
}
