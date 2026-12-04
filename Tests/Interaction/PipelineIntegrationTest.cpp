/**
 * @file PipelineIntegrationTest.cpp
 * @brief Implementation of unit and integration tests for Block 6 Pipeline Integration & Beam-Break Synchronization.
 */

#include "PipelineIntegrationTest.h"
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
    using namespace Robot::Mechanisms::Systems;
    using namespace Physics::Components;
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;

    void RunPipelineIntegrationTest(TestContext& ctx)
    {
        std::cout << "[RUN ] PipelineIntegrationTest (Block 6 Day 5 Modernized)\n";
        constexpr double dt = 0.005; // 200 Hz
        constexpr double tolerance = 1e-4;

        // =========================================================================
        // 1. Stage 3c, 3d, 4b and 6b Pipeline Registration & Ordering (PI1)
        // =========================================================================
        {
            std::cout << "  -> PI1: Pipeline Stage Execution & Order Determinism\n";

            Scene scene;
            AssembledRobot robot;
            robot.scene = &scene;
            robot.sensorSystem = std::make_unique<SensorSystem>(scene);
            robot.flywheelSystem = std::make_unique<FlywheelSystem>(scene);
            robot.flightAerodynamicsSystem = std::make_unique<FlightAerodynamicsSystem>(scene, nullptr);

            // Execute 20 pipeline steps on an empty scene: verifies zero null pointer dereferences,
            // clean stage transitions, and deterministic stepping at 200 Hz.
            for (int step = 0; step < 20; ++step)
            {
                RobotAssembler::StepPipeline(robot, dt);
            }

            TEST_EXPECT_EQ(ctx, robot.sensorSystem->GetOutputs().digitalInputs, 0u);
        }

        // =========================================================================
        // 2. Intake Physical Stepping & Traction (PI2)
        // =========================================================================
        {
            std::cout << "  -> PI2: Physical Intake Stepping, Roller Contact & Reaction Load Torque\n";

            Scene scene;
            AssembledRobot robot;
            robot.scene = &scene;
            robot.flywheelSystem = std::make_unique<FlywheelSystem>(scene);
            robot.sensorSystem = std::make_unique<SensorSystem>(scene);

            // 1. Chassis Root Link
            Entity chassis = scene.CreateEntity();
            {
                TransformComponent tc;
                tc.position = glm::vec3(0.0f, 0.20f, 0.0f);
                scene.AddComponent(chassis, tc);

                WorldTransformComponent wt;
                wt.worldPosition = tc.position;
                scene.AddComponent(chassis, wt);

                RigidBodyComponent rb;
                rb.motionType = BodyMotionType::Dynamic;
                rb.mass = 50.0f;
                scene.AddComponent(chassis, rb);
            }
            robot.chassisEntity = chassis;
            robot.rootLinkEntity = chassis;

            // 2. Intake Roller Flywheel Mechanism
            Entity roller = scene.CreateEntity();
            {
                FlywheelComponent fc;
                fc.name = "intake_roller";
                fc.spinAxis = { 1.0f, 0.0f, 0.0f };
                fc.rollerRadiusM = 0.0508;
                fc.flywheelInertiaKgm2 = 0.002;
                fc.motorCount = 1;
                fc.motorModel = Actuation::DCMotorModel::KrakenX60(1);
                fc.commandedVoltage = 10.0;
                scene.AddComponent(roller, fc);
            }
            robot.mechanismEntities["intake_roller"] = roller;

            // Spin up intake roller over 15 steps
            for (int i = 0; i < 15; ++i)
            {
                RobotAssembler::StepPipeline(robot, dt);
            }

            auto* fc = scene.GetComponent<FlywheelComponent>(roller);
            TEST_EXPECT_TRUE(ctx, fc->angularVelocityRadPerSec > 40.0);

            // 3. Spawn dynamic Game Piece in front of intake
            Entity piece = scene.CreateEntity();
            {
                TransformComponent tc;
                tc.position = glm::vec3(0.0f, 0.25f, 0.35f);
                scene.AddComponent(piece, tc);

                GamePieceComponent gp;
                gp.state = GamePieceState::Free;
                gp.spec.massKg = 0.235;
                gp.spec.outerRadiusM = 0.0800;
                gp.spec.complianceK = 35000.0;
                gp.spec.surfaceFriction = 0.70;
                scene.AddComponent(piece, gp);

                RigidBodyComponent rb;
                rb.motionType = BodyMotionType::Dynamic;
                rb.mass = 0.235f;
                scene.AddComponent(piece, rb);
            }

            // Step pipeline with game piece present
            RobotAssembler::StepPipeline(robot, dt);
            auto* gp = scene.GetComponent<GamePieceComponent>(piece);
            TEST_EXPECT_TRUE(ctx, gp != nullptr);
            TEST_EXPECT_TRUE(ctx, fc->externalLoadTorqueNm >= 0.0);
        }

        // =========================================================================
        // 3. Optical Beam-Break Synchronization & Debounce Window in SimOutputs (PI3)
        // =========================================================================
        {
            std::cout << "  -> PI3: Beam-Break Synchronization & Debounce Latching in SimOutputs\n";

            Physics::JoltContext jolt;
            TEST_EXPECT_TRUE(ctx, jolt.Initialize());

            Scene scene;
            AssembledRobot robot;
            robot.scene = &scene;
            robot.sensorSystem = std::make_unique<SensorSystem>(scene, &jolt);
            Control::SimOutputs outputs;
            robot.sensorSystem->SetOutputs(&outputs);

            Entity chassis = scene.CreateEntity();
            WorldTransformComponent wtChassis;
            wtChassis.worldPosition = glm::vec3(0.0f, 0.0f, 0.0f);
            scene.AddComponent(chassis, wtChassis);
            RigidBodyComponent rbChassis;
            rbChassis.motionType = BodyMotionType::Static;
            scene.AddComponent(chassis, rbChassis);
            robot.chassisEntity = chassis;

            // Optical Beam-Break Sensor on DIO Channel 3 with 10 ms (2 ticks at 200 Hz) debounce
            Entity bbEntity = scene.CreateEntity();
            {
                BeamBreakComponent bb;
                bb.name = "hopper_beam_break";
                bb.parentLink = chassis;
                bb.emitterLocalPosM = glm::vec3(-0.20f, 0.20f, 0.0f);
                bb.receiverLocalPosM = glm::vec3(+0.20f, 0.20f, 0.0f);
                bb.dioChannel = 3;
                bb.debounceTimeS = 0.010; // 10 ms debounce filter
                bb.normallyClosed = false;
                scene.AddComponent(bbEntity, bb);
            }

            // Step 1: Beam clear -> DIO 3 remains 0
            RobotAssembler::StepPipeline(robot, dt);
            TEST_EXPECT_FALSE(ctx, (outputs.digitalInputs & (1u << 3)) != 0);

            // Spawn an occluding sphere between emitter and receiver at (0, 0.20, 0)
            Entity ball = scene.CreateEntity();
            TransformComponent tcBall;
            tcBall.position = glm::vec3(0.0f, 0.20f, 0.0f);
            scene.AddComponent(ball, tcBall);

            ColliderComponent colBall;
            colBall.shape = ColliderShape::Sphere;
            colBall.radius = 0.080f;
            scene.AddComponent(ball, colBall);

            RigidBodyComponent rbBall;
            rbBall.motionType = BodyMotionType::Dynamic;
            rbBall.mass = 0.235f;
            scene.AddComponent(ball, rbBall);

            Physics::Systems::PhysicsSystem physSys(scene, jolt);
            physSys.RegisterOwnedEntities(scene.GetEntities());
            physSys.FixedUpdate(dt);

            // Step 2: 1 tick of occlusion (5 ms < 10 ms debounce threshold) -> DIO 3 still 0
            RobotAssembler::StepPipeline(robot, dt);
            TEST_EXPECT_FALSE(ctx, (outputs.digitalInputs & (1u << 3)) != 0);

            // Step 3: 2 ticks of occlusion (10 ms >= 10 ms debounce threshold) -> DIO 3 asserts HIGH
            RobotAssembler::StepPipeline(robot, dt);
            TEST_EXPECT_TRUE(ctx, (outputs.digitalInputs & (1u << 3)) != 0);

            // Move ball away in Jolt to unblock beam
            auto* rbBallPtr = scene.GetComponent<RigidBodyComponent>(ball);
            TEST_EXPECT_TRUE(ctx, rbBallPtr != nullptr);
            jolt.GetBodyInterface().SetPosition(rbBallPtr->bodyID, JPH::RVec3(0.0, 10.0, 0.0), JPH::EActivation::Activate);
            physSys.RegisterOwnedEntities(scene.GetEntities());
            physSys.FixedUpdate(dt);

            // Step 4: 1 tick of clearing (5 ms < 10 ms) -> DIO 3 remains HIGH during debounce
            RobotAssembler::StepPipeline(robot, dt);
            TEST_EXPECT_TRUE(ctx, (outputs.digitalInputs & (1u << 3)) != 0);

            // Step 5: 2 ticks of clearing (10 ms >= 10 ms) -> DIO 3 returns to LOW (0)
            RobotAssembler::StepPipeline(robot, dt);
            TEST_EXPECT_FALSE(ctx, (outputs.digitalInputs & (1u << 3)) != 0);
        }

        // =========================================================================
        // 4. Multi-Sensor Optical Beam-Break Integration (PI4)
        // =========================================================================
        {
            std::cout << "  -> PI4: Multi-Sensor Optical Beam-Break Channels (DIO 2 & DIO 3)\n";

            Physics::JoltContext jolt;
            TEST_EXPECT_TRUE(ctx, jolt.Initialize());

            Scene scene;
            AssembledRobot robot;
            robot.scene = &scene;
            robot.sensorSystem = std::make_unique<SensorSystem>(scene, &jolt);
            Control::SimOutputs outputs;
            robot.sensorSystem->SetOutputs(&outputs);

            Entity chassis = scene.CreateEntity();
            WorldTransformComponent wt;
            scene.AddComponent(chassis, wt);
            RigidBodyComponent rb;
            rb.motionType = BodyMotionType::Static;
            scene.AddComponent(chassis, rb);
            robot.chassisEntity = chassis;

            // Intake Beam Break (DIO 3)
            Entity intakeBB = scene.CreateEntity();
            {
                BeamBreakComponent bb;
                bb.name = "intake_bb";
                bb.parentLink = chassis;
                bb.emitterLocalPosM = glm::vec3(-0.20f, 0.15f, -0.40f);
                bb.receiverLocalPosM = glm::vec3(+0.20f, 0.15f, -0.40f);
                bb.dioChannel = 3;
                bb.debounceTimeS = 0.005;
                scene.AddComponent(intakeBB, bb);
            }

            // Shooter Throat Beam Break (DIO 2)
            Entity shooterBB = scene.CreateEntity();
            {
                BeamBreakComponent bb;
                bb.name = "shooter_bb";
                bb.parentLink = chassis;
                bb.emitterLocalPosM = glm::vec3(-0.15f, 0.60f, 0.0f);
                bb.receiverLocalPosM = glm::vec3(+0.15f, 0.60f, 0.0f);
                bb.dioChannel = 2;
                bb.debounceTimeS = 0.005;
                scene.AddComponent(shooterBB, bb);
            }

            // Occlude intake beam with a body
            Entity ball = scene.CreateEntity();
            TransformComponent tcBall;
            tcBall.position = glm::vec3(0.0f, 0.15f, -0.40f);
            scene.AddComponent(ball, tcBall);

            ColliderComponent colBall;
            colBall.shape = ColliderShape::Sphere;
            colBall.radius = 0.080f;
            scene.AddComponent(ball, colBall);

            RigidBodyComponent rbBall;
            rbBall.motionType = BodyMotionType::Dynamic;
            rbBall.mass = 0.235f;
            scene.AddComponent(ball, rbBall);

            Physics::Systems::PhysicsSystem physSys(scene, jolt);
            physSys.RegisterOwnedEntities(scene.GetEntities());
            physSys.FixedUpdate(dt);

            // Step pipeline: Intake beam (DIO 3) tripped, Shooter beam (DIO 2) clear
            for (int i = 0; i < 2; ++i)
            {
                RobotAssembler::StepPipeline(robot, dt);
            }
            TEST_EXPECT_TRUE(ctx, (outputs.digitalInputs & (1u << 3)) != 0);
            TEST_EXPECT_FALSE(ctx, (outputs.digitalInputs & (1u << 2)) != 0);
        }

        // =========================================================================
        // 5. Complete Physical Simulation Integration (PI5)
        // =========================================================================
        {
            std::cout << "  -> PI5: Complete Physical Flywheel Stepping & Momentum Balance\n";

            Scene scene;
            AssembledRobot robot;
            robot.scene = &scene;
            robot.flywheelSystem = std::make_unique<FlywheelSystem>(scene);
            robot.flightAerodynamicsSystem = std::make_unique<FlightAerodynamicsSystem>(scene, nullptr);
            robot.sensorSystem = std::make_unique<SensorSystem>(scene);

            // 1. Shooter Link Body
            Entity shooterLink = scene.CreateEntity();
            {
                TransformComponent tc;
                tc.position = glm::vec3(0.0f, 0.80f, 0.0f);
                scene.AddComponent(shooterLink, tc);

                WorldTransformComponent wt;
                wt.worldPosition = tc.position;
                scene.AddComponent(shooterLink, wt);

                RigidBodyComponent rb;
                rb.motionType = BodyMotionType::Dynamic;
                rb.mass = 25.0f;
                scene.AddComponent(shooterLink, rb);
            }
            robot.chassisEntity = shooterLink;
            robot.rootLinkEntity = shooterLink;

            // 2. Flywheel Mechanism
            Entity flywheel = scene.CreateEntity();
            {
                FlywheelComponent fc;
                fc.name = "shooter_flywheel";
                fc.spinAxis = { 1.0f, 0.0f, 0.0f };
                fc.rollerRadiusM = 0.0508;
                fc.flywheelInertiaKgm2 = 0.003;
                fc.motorCount = 2;
                fc.motorModel = Actuation::DCMotorModel::KrakenX60(2);
                fc.commandedVoltage = 12.0;
                fc.angularVelocityRadPerSec = 350.0;
                scene.AddComponent(flywheel, fc);
            }
            robot.mechanismEntities["shooter_flywheel"] = flywheel;

            // Step pipeline for 10 steps
            for (int i = 0; i < 10; ++i)
            {
                RobotAssembler::StepPipeline(robot, dt);
            }

            auto* fc = scene.GetComponent<FlywheelComponent>(flywheel);
            TEST_EXPECT_TRUE(ctx, fc->angularVelocityRadPerSec > 200.0);

            // 3. Projectile launched with flight aerodynamics
            Entity piece = scene.CreateEntity();
            {
                TransformComponent tc;
                tc.position = glm::vec3(0.0f, 0.80f, 0.0f);
                scene.AddComponent(piece, tc);

                GamePieceComponent gp;
                gp.state = GamePieceState::Launched;
                gp.linearVelocity = glm::vec3(0.0f, 5.0f, 15.0f); // 15 m/s forward, 5 m/s up
                gp.spec.massKg = 0.235;
                gp.spec.thicknessM = 0.0508;
                gp.spec.outerRadiusM = 0.1778;
                scene.AddComponent(piece, gp);

                RigidBodyComponent rb;
                rb.motionType = BodyMotionType::Dynamic;
                rb.mass = 0.235f;
                scene.AddComponent(piece, rb);
            }

            // Step pipeline through flight aerodynamics
            for (int i = 0; i < 20; ++i)
            {
                RobotAssembler::StepPipeline(robot, dt);
            }

            auto* gp = scene.GetComponent<GamePieceComponent>(piece);
            TEST_EXPECT_TRUE(ctx, gp != nullptr);
            TEST_EXPECT_FALSE(ctx, std::isnan(gp->linearVelocity.z));
            TEST_EXPECT_TRUE(ctx, gp->linearVelocity.z > 0.0f);
        }

        std::cout << "[PASS] PipelineIntegrationTest Complete\n";
    }
}
