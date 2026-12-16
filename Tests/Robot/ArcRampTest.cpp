/**
 * @file ArcRampTest.cpp
 * @brief Test suite validating arced ramp schema serialization, compound discretization, and smooth Jolt physics contact.
 */

#include "ArcRampTest.h"
#include "TestFramework.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Robot/Schema/RobotSidecarSerializer.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/RobotAssembler.h"
#include "Robot/LinkFrame.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Bridge/SimDeviceDispatcher.h"
#include "Physics/JoltContext.h"
#include "Physics/Systems/PhysicsSystem.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/JointComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"

#include <nlohmann/json.hpp>
#include <algorithm>
#include <iostream>
#include <filesystem>
#include <cmath>
#include <vector>

namespace FRCBananaSim::Tests
{
    using namespace Robot::Schema;
    using namespace Physics::Components;
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;

    namespace
    {
        void TestArcRampSerialization(TestContext& ctx)
        {
            std::cout << "  -> TS1: Arc Ramp Schema Serialization & Deserialization\n";

            RobotSidecar originalSidecar;
            originalSidecar.schemaVersion = "1.2.0";

            CollisionOverrideConfig overrideCfg;
            overrideCfg.link = "intake_guide_link";
            overrideCfg.mode = "manual";

            ColliderDefinition arcCol;
            arcCol.name = "polycarb_feeder_arc";
            arcCol.type = "arc_ramp";
            arcCol.originM = { 0.150, 0.000, 0.200 };
            arcCol.rotationQuat = { 1.0, 0.0, 0.0, 0.0 };
            arcCol.radiusM = 0.250;
            arcCol.sweepAngleDeg = 65.0;
            arcCol.startAngleDeg = -20.0;
            arcCol.widthM = 0.420;
            arcCol.thicknessM = 0.00635;
            arcCol.axis = { 0.0, 1.0, 0.0 };
            arcCol.material = "polycarbonate";
            arcCol.roles = { "ball_guide" };
            arcCol.source = "cad_proxy";

            overrideCfg.extra.push_back(arcCol);
            originalSidecar.collisionOverrides.push_back(overrideCfg);

            // Serialize to JSON
            nlohmann::json j = RobotSidecarSerializer::SerializeToJson(originalSidecar);
            TEST_EXPECT_TRUE(ctx, j.contains("collisionOverrides"));

            // Parse back via loader
            RobotSchemaLoader loader;
            bool parseOk = loader.LoadSidecarFromJson(j);
            TEST_EXPECT_TRUE(ctx, parseOk);

            const auto& loadedSidecar = loader.GetSidecar();
            TEST_EXPECT_EQ(ctx, loadedSidecar.collisionOverrides.size(), 1ull);

            if (!loadedSidecar.collisionOverrides.empty())
            {
                const auto& co = loadedSidecar.collisionOverrides[0];
                TEST_EXPECT_EQ(ctx, co.link, std::string("intake_guide_link"));
                TEST_EXPECT_EQ(ctx, co.extra.size(), 1ull);

                if (!co.extra.empty())
                {
                    const auto& col = co.extra[0];
                    TEST_EXPECT_EQ(ctx, col.name, std::string("polycarb_feeder_arc"));
                    TEST_EXPECT_EQ(ctx, col.type, std::string("arc_ramp"));
                    TEST_EXPECT_TRUE(ctx, col.HasRoleFlag("ball_guide"));
                    TEST_EXPECT_NEAR(ctx, col.radiusM, 0.250, 1e-4);
                    TEST_EXPECT_NEAR(ctx, col.sweepAngleDeg, 65.0, 1e-4);
                    TEST_EXPECT_NEAR(ctx, col.startAngleDeg, -20.0, 1e-4);
                    TEST_EXPECT_NEAR(ctx, col.widthM, 0.420, 1e-4);
                    TEST_EXPECT_NEAR(ctx, col.thicknessM, 0.00635, 1e-5);
                    TEST_EXPECT_NEAR(ctx, col.axis.y, 1.0, 1e-4);
                }
            }
        }

        void TestArcRampDiscretizationMath(TestContext& ctx)
        {
            std::cout << "  -> TS2: Arc Ramp Discretization Chord Error Parity\n";

            double radius = 0.250;     // 250 mm radius
            double sweepDeg = 65.0;    // 65 deg sweep
            int numSegments = 16;

            double sweepRad = sweepDeg * (3.14159265358979323846 / 180.0);
            double stepRad = sweepRad / static_cast<double>(numSegments);
            double halfStepRad = stepRad * 0.5;

            // Sagitta chord error: delta = R * (1 - cos(delta_theta / 2))
            double sagittaM = radius * (1.0 - std::cos(halfStepRad));
            double sagittaMm = sagittaM * 1000.0;

            std::cout << "     [Discretization] N=" << numSegments
                      << ", Step=" << (stepRad * 180.0 / 3.14159265358979323846)
                      << " deg, Chord Sagitta Error=" << sagittaMm << " mm\n";

            // With N=16 and 65 deg sweep, sagitta error must be under 0.20 mm (imperceptible to rolling ball)
            TEST_EXPECT_TRUE(ctx, sagittaMm < 0.20);
            TEST_EXPECT_TRUE(ctx, sagittaMm > 0.0);
        }

        void TestArcRampPhysicsRolling(TestContext& ctx)
        {
            std::cout << "  -> TS3: Jolt Physics Arc Ramp Rigid-Body Contact & Rolling\n";

            Physics::JoltContext jolt;
            TEST_EXPECT_TRUE(ctx, jolt.Initialize());

            Scene scene;
            Physics::Systems::PhysicsSystem phys(scene, jolt);

            // 1. Create Static Arc Ramp Entity
            auto rampEntity = scene.CreateEntity();
            TransformComponent rampTrans;
            rampTrans.position = glm::vec3(0.0f, 0.50f, 0.0f);
            scene.AddComponent(rampEntity, rampTrans);

            WorldTransformComponent rampWt;
            rampWt.worldPosition = rampTrans.position;
            scene.AddComponent(rampEntity, rampWt);

            RigidBodyComponent rampRb;
            rampRb.motionType = BodyMotionType::Static;
            scene.AddComponent(rampEntity, rampRb);

            ColliderComponent rampCol;
            rampCol.shape = ColliderShape::ArcRamp;
            rampCol.arcRadius = 0.40f;
            rampCol.arcSweepAngleDeg = 80.0f;
            rampCol.arcStartAngleDeg = 10.0f;
            rampCol.arcWidth = 0.50f;
            rampCol.arcThickness = 0.010f;
            rampCol.arcAxis = glm::vec3(1.0f, 0.0f, 0.0f); // Curved in Y-Z plane
            rampCol.roleFlags = ColliderRoleFlags::BallGuide;
            scene.AddComponent(rampEntity, rampCol);

            // 2. Create Dynamic 6-inch Ball Entity resting on top of the ramp surface
            auto ballEntity = scene.CreateEntity();
            TransformComponent ballTrans;
            // Ramp surface radius is 0.41m, ball radius is 0.0762m => center radius 0.4862m at 10 deg
            float startRad = glm::radians(10.0f);
            float expectedRadius = 0.41f + 0.0762f;
            ballTrans.position = glm::vec3(0.0f, 0.50f + expectedRadius * std::cos(startRad), expectedRadius * std::sin(startRad));
            scene.AddComponent(ballEntity, ballTrans);

            WorldTransformComponent ballWt;
            ballWt.worldPosition = ballTrans.position;
            scene.AddComponent(ballEntity, ballWt);

            RigidBodyComponent ballRb;
            ballRb.motionType = BodyMotionType::Dynamic;
            ballRb.mass = 0.27f;
            scene.AddComponent(ballEntity, ballRb);

            ColliderComponent ballCol;
            ballCol.shape = ColliderShape::Sphere;
            ballCol.radius = 0.0762f; // 6-inch diameter
            scene.AddComponent(ballEntity, ballCol);

            // 3. Step Physics Simulation
            // Initial step to register Jolt bodies
            phys.RegisterOwnedEntities(scene.GetEntities());
            phys.FixedUpdate(0.0);

            auto* pRampRb = scene.GetComponent<RigidBodyComponent>(rampEntity);
            auto* pBallRb = scene.GetComponent<RigidBodyComponent>(ballEntity);
            auto* pBallTrans = scene.GetComponent<TransformComponent>(ballEntity);

            TEST_EXPECT_TRUE(ctx, pRampRb != nullptr && !pRampRb->bodyID.IsInvalid());
            TEST_EXPECT_TRUE(ctx, pBallRb != nullptr && !pBallRb->bodyID.IsInvalid());

            glm::vec3 initialBallPos = pBallTrans->position;
            bool maintainedContactAlongCurve = true;

            // Step 20 frames while ball is rolling along the curved surface
            constexpr double dt = 1.0 / 60.0;
            for (int i = 0; i < 20; ++i)
            {
                phys.RegisterOwnedEntities(scene.GetEntities());
                phys.FixedUpdate(dt);
                glm::vec3 currentPos = pBallTrans->position;
                // Axis is at (0, 0.50, 0). Check radial distance in Y-Z plane from cylinder axis
                float distFromAxis = glm::length(glm::vec2(currentPos.y - 0.50f, currentPos.z));
                // Ideal radius from axis to ball center is R_surface (0.41m) + ball radius (0.0762m) = ~0.4862m
                if (currentPos.y > 0.50f)
                {
                    if (std::abs(distFromAxis - expectedRadius) > 0.04f)
                    {
                        maintainedContactAlongCurve = false;
                    }
                }
            }

            TEST_EXPECT_TRUE(ctx, maintainedContactAlongCurve);

            // Continue stepping up to 60 frames to allow full ramp transit and exit
            for (int i = 20; i < 60; ++i)
            {
                phys.RegisterOwnedEntities(scene.GetEntities());
                phys.FixedUpdate(dt);
            }

            glm::vec3 finalBallPos = pBallTrans->position;

            // The ball must have traversed the full ramp and exited
            float totalDisplacement = glm::length(finalBallPos - initialBallPos);
            TEST_EXPECT_TRUE(ctx, totalDisplacement > 0.50f);

            // Ball velocity must be non-zero and stable (it rolled cleanly under gravity)
            glm::vec3 finalVel = pBallRb->linearVelocity;
            float speed = glm::length(finalVel);
            std::cout << "     [Ball Exit] Displacement=" << totalDisplacement
                      << " m, Final Speed=" << speed << " m/s, Final Y=" << finalBallPos.y << "\n";

            TEST_EXPECT_TRUE(ctx, speed > 1.0f);

            jolt.Shutdown();
        }

        void TestAnalyticOffCenterChannelGaps(TestContext& ctx)
        {
            std::cout << "  -> TS4: 200 Hz Analytic ArcRamp Off-Center Gaps (0\", 0.15\", 0.79\")\n";

            // Verify smooth 200 Hz channel capture across arbitrary center offsets without hardcoded threshold jumps
            const double offsetsM[3] = { 0.0, 0.00381, 0.020066 }; // 0", 0.15", 0.79"
            double exitSpeeds[3] = { 0.0, 0.0, 0.0 };

            for (int c = 0; c < 3; ++c)
            {
                RobotManifest man;
                man.robotName = "OffCenterChannelTest";
                LinkDefinition base;
                base.name = "base_link";
                base.isRoot = true;
                base.massKg = 10.0;
                base.inertiaTensor = { 1.0, 1.0, 1.0, 0.0, 0.0, 0.0 };
                ColliderDefinition hoodArc;
                hoodArc.name = "ChannelArc__ball_guide";
                hoodArc.type = "arc_ramp";
                hoodArc.roles = { "ball_guide" };
                hoodArc.originM = { 0.0, 0.0, 0.40 };
                hoodArc.rotationQuat = { 1.0, 0.0, 0.0, 0.0 };
                hoodArc.axis = { 0.0, 1.0, 0.0 };
                hoodArc.radiusM = 0.1651;
                hoodArc.startAngleDeg = 45.0;
                hoodArc.sweepAngleDeg = 90.0;
                hoodArc.widthM = 0.18;
                hoodArc.thicknessM = 0.01905;
                hoodArc.material = "pla_solid";
                base.colliders.push_back(hoodArc);
                man.links.push_back(base);

                LinkDefinition wheelLink;
                wheelLink.name = "wheel_link";
                wheelLink.massKg = 0.5;
                wheelLink.inertiaTensor = { 0.003, 0.003, 0.003, 0.0, 0.0, 0.0 };
                man.links.push_back(wheelLink);

                JointDefinition fwJoint;
                fwJoint.name = "WheelSpin";
                fwJoint.type = "revolute";
                fwJoint.parentLink = "base_link";
                fwJoint.childLink = "wheel_link";
                fwJoint.originM = { 0.0, 0.0, 0.40 - offsetsM[c] };
                fwJoint.axis = { 0.0, -1.0, 0.0 };
                man.joints.push_back(fwJoint);

                RobotSidecar sc;
                MechanismConfig fw;
                fw.name = "ShooterWheel";
                fw.role = "flywheel";
                fw.parentLink = "base_link";
                fw.targetJoint = "WheelSpin";
                fw.motorPreset = "KrakenX60";
                fw.gearRatio = 1.0;
                fw.flywheelInertiaKgm2 = 0.004;
                fw.rollerRadiusM = 0.03175;
                fw.rollerLengthM = 0.15;
                fw.spinAxis = { 0.0, -1.0, 0.0 };
                ControllerConfig ctrl;
                ctrl.vendor = "CTRE_TalonFX";
                ctrl.canId = 1;
                ctrl.canBus = "rio";
                fw.controllers.push_back(ctrl);
                sc.mechanisms.push_back(fw);

                MaterialLibrary mats;
                if (!mats.LoadFromFile("FRCBananaSim/Resources/Config/materials.json"))
                {
                    mats.LoadFromFile("../FRCBananaSim/Resources/Config/materials.json");
                }

                Physics::JoltContext jolt;
                jolt.Initialize();
                Scene scene;
                scene.SetFixedDeltaTime(0.005);

                Robot::RobotAssembler assembler(scene, &jolt);
                auto robot = assembler.Assemble(man, sc, mats, glm::vec3(0.0f));
                if (robot.physicsSystem) robot.physicsSystem->FixedUpdate(0.0);
                if (auto* rb = scene.GetComponent<RigidBodyComponent>(robot.chassisEntity);
                    rb && !rb->bodyID.IsInvalid())
                {
                    jolt.GetBodyInterface().SetMotionType(rb->bodyID, JPH::EMotionType::Kinematic, JPH::EActivation::DontActivate);
                }

                auto* fwComp = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(robot.mechanismEntities.at("ShooterWheel"));
                Control::SimInputs inputs;
                inputs.robotEnabled = true;
                inputs.motorCommands[fwComp->GetPrimaryMotorSlot()].mode = Control::MotorControlMode::Voltage;
                inputs.motorCommands[fwComp->GetPrimaryMotorSlot()].demand = 12.0;

                // Spin up for 1.0s at 200 Hz
                for (int i = 0; i < 200; ++i)
                {
                    Robot::RobotAssembler::ApplyInputs(robot, inputs, scene);
                    Robot::RobotAssembler::StepPipeline(robot, 0.005);
                }

                // Spawn 6" solid foam ball into channel throat [135 -> 45 deg]
                auto bEnt = scene.CreateEntity();
                TransformComponent tf;
                tf.position = glm::vec3(0.0f, 0.40f - 0.068f, -0.068f);
                scene.AddComponent(bEnt, tf);
                RigidBodyComponent bRb;
                bRb.motionType = BodyMotionType::Dynamic;
                bRb.mass = 0.25f;
                bRb.gravityFactor = 1.0f;
                bRb.allowSleeping = false;
                bRb.linearVelocity = glm::vec3(0.0f, 2.5f, 0.0f);
                scene.AddComponent(bEnt, bRb);
                ColliderComponent bCol;
                bCol.shape = ColliderShape::Sphere;
                bCol.radius = 0.0762f;
                scene.AddComponent(bEnt, bCol);
                Interaction::Components::GamePieceComponent gp;
                gp.state = Interaction::Components::GamePieceState::Free;
                gp.spec.name = "SolidFoamBall";
                gp.spec.outerRadiusM = 0.0762;
                gp.spec.thicknessM = 0.1524;
                gp.spec.massKg = 0.250;
                gp.spec.complianceK = 45000.0;
                gp.spec.restitutionE = 0.35;
                gp.spec.surfaceFriction = 0.85;
                scene.AddComponent(bEnt, gp);

                // Ball was spawned after Assemble, so register it external
                // or CreatePendingBodies will skip it (invalid BodyID).
                if (robot.physicsSystem)
                {
                    robot.physicsSystem->RegisterExternalEntities({ bEnt });
                }

                double maxSpeed = 0.0;
                double maxComp = 0.0;
                for (int step = 0; step < 50; ++step)
                {
                    Robot::RobotAssembler::ApplyInputs(robot, inputs, scene);
                    Robot::RobotAssembler::StepPipeline(robot, 0.005);
                    if (auto* gpc = scene.GetComponent<Interaction::Components::GamePieceComponent>(bEnt))
                    {
                        maxComp = std::max(maxComp, gpc->currentCompressionM);
                    }
                    if (auto* rbc = scene.GetComponent<RigidBodyComponent>(bEnt); rbc && !rbc->bodyID.IsInvalid())
                    {
                        JPH::Vec3 jv = jolt.GetBodyInterface().GetLinearVelocity(rbc->bodyID);
                        double sp = std::hypot(std::hypot(jv.GetX(), jv.GetY()), jv.GetZ());
                        TEST_EXPECT_TRUE(ctx, std::isfinite(sp));
                        maxSpeed = std::max(maxSpeed, sp);
                    }
                }
                exitSpeeds[c] = maxSpeed;
                TEST_EXPECT_TRUE(ctx, maxSpeed > 3.2);
                TEST_EXPECT_TRUE(ctx, maxComp > 0.002);
                jolt.Shutdown();
            }

            std::cout << "     [OffCenter Exit Peak Speeds] 0\"=" << exitSpeeds[0]
                      << " 0.15\"=" << exitSpeeds[1] << " 0.79\"=" << exitSpeeds[2] << " m/s\n";
        }

        void TestComp2AnalyticShooterConsistency(TestContext& ctx)
        {
            std::cout << "  -> TS5: 200 Hz Robot Comp 2 Multi-Shot Consistency, Hood Merge & RPM Sag\n";

            std::string comp2Dir = "FRCBananaSim/Resources/Robots/Robot Comp 2";
            std::string matPath = "FRCBananaSim/Resources/Config/materials.json";
            if (!std::filesystem::exists(comp2Dir))
            {
                comp2Dir = "../FRCBananaSim/Resources/Robots/Robot Comp 2";
                matPath = "../FRCBananaSim/Resources/Config/materials.json";
            }
            if (!std::filesystem::exists(comp2Dir))
            {
                std::cout << "     [SKIP] Robot Comp 2 assets not found.\n";
                return;
            }

            Robot::Schema::RobotSchemaLoader loader;
            bool loaded = loader.LoadRobot(comp2Dir + "/manifest.json", comp2Dir + "/sidecar.json", matPath);
            TEST_EXPECT_TRUE(ctx, loaded);

            auto manifest = loader.GetManifest();
            auto sidecar = loader.GetSidecar();
            // Configure in-memory sidecar joint override (never edits manifest.json or disk sidecar.json)
            auto& hoodOv = sidecar.jointOverrides["hardware_1_HoodPivotJoint"];
            hoodOv.hasLimitOverride = true;
            hoodOv.hasLimits = true;
            hoodOv.lower = 0.0;
            hoodOv.upper = 0.262;
            hoodOv.parentLink = "gear";
            hoodOv.hasOriginOverride = true;
            hoodOv.originM = { 0.070199, -0.076276, 0.044770 };

            for (auto& co : sidecar.collisionOverrides)
            {
                for (auto& c : co.extra)
                {
                    if (c.name.find("Hood") != std::string::npos) c.material = "pla_solid";
                    if (c.name.find("Shooter_") != std::string::npos) c.material = "aluminum_6061";
                }
            }
            for (auto& mo : sidecar.manifestOverrides.links)
            {
                for (auto& c : mo.modifiedColliders)
                {
                    if (c.name.find("Hood") != std::string::npos) c.material = "pla_solid";
                }
            }

            Physics::JoltContext jolt;
            jolt.Initialize();
            Scene scene;
            scene.SetFixedDeltaTime(0.005);

            // Ground plane
            {
                auto g = scene.CreateEntity();
                TransformComponent tf;
                tf.position = glm::vec3(0.0f, -0.05f, 0.0f);
                scene.AddComponent(g, tf);
                RigidBodyComponent rb;
                rb.motionType = BodyMotionType::Static;
                rb.friction = 0.85f;
                rb.restitution = 0.05f;
                scene.AddComponent(g, rb);
                ColliderComponent col;
                col.shape = ColliderShape::Box;
                col.boxHalfExtents = glm::vec3(14.0f, 0.05f, 9.0f);
                col.isGround = true;
                scene.AddComponent(g, col);
            }

            Robot::RobotAssembler assembler(scene, &jolt);
            auto robot = assembler.Assemble(manifest, sidecar, loader.GetMaterials(), glm::vec3(0.0f));
            robot.swerveSystem.reset();
            if (robot.electricalSystem) robot.electricalSystem->SetSwerveSystem(nullptr);
            if (auto* baseRb = scene.GetComponent<RigidBodyComponent>(robot.chassisEntity);
                baseRb && !baseRb->bodyID.IsInvalid())
            {
                jolt.GetBodyInterface().SetMotionType(baseRb->bodyID, JPH::EMotionType::Kinematic, JPH::EActivation::DontActivate);
                jolt.GetBodyInterface().SetLinearVelocity(baseRb->bodyID, JPH::Vec3::sZero());
                jolt.GetBodyInterface().SetAngularVelocity(baseRb->bodyID, JPH::Vec3::sZero());
            }

            Control::SimInputs inputs;
            Control::SimOutputs outputs;
            inputs.robotEnabled = true;
            if (robot.electricalSystem) robot.electricalSystem->SetOutputs(&outputs);
            if (robot.sensorSystem) robot.sensorSystem->SetOutputs(&outputs);
            if (robot.physicsSystem) robot.physicsSystem->FixedUpdate(0.0);
            if (robot.jointKinematicsSystem) robot.jointKinematicsSystem->FixedUpdate(0.0);

            auto fwIt = robot.mechanismEntities.find("Flywheel");
            auto turIt = robot.mechanismEntities.find("Turret");
            auto hoodIt = robot.mechanismEntities.find("Hood");
            TEST_EXPECT_TRUE(ctx, fwIt != robot.mechanismEntities.end());
            TEST_EXPECT_TRUE(ctx, turIt != robot.mechanismEntities.end());
            TEST_EXPECT_TRUE(ctx, hoodIt != robot.mechanismEntities.end());

            auto* fwComp = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(fwIt->second);
            auto* turArm = scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(turIt->second);
            auto* hoodArm = scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(hoodIt->second);
            {
                constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
                double freeRps = (fwComp->motorModel.GetFreeSpeed() / kTwoPi) * std::max(1.0, fwComp->gearRatio);
                auto& fCmd = inputs.motorCommands[fwComp->GetPrimaryMotorSlot()];
                fCmd.mode = Control::MotorControlMode::VelocityVoltage;
                fCmd.demand = (4500.0 / 60.0) * fwComp->gearRatio;
                fCmd.gains = Control::ClosedLoopGains{ 0.15, 0.0, 0.0, 0.15, 12.0 / freeRps, 0.0, 0.0 };

                auto& tCmd = inputs.motorCommands[turArm->GetPrimaryMotorSlot()];
                tCmd.mode = Control::MotorControlMode::PositionVoltage;
                tCmd.demand = (glm::radians(90.0) / kTwoPi) * turArm->gearRatio;
                tCmd.gains = Control::ClosedLoopGains{ 36.0, 0.0, 0.4, 0.0, 0.0, 0.0, 0.0 };
            }
            for (const char* auxName : { "Funnel", "BottomBasket", "FrontIntake", "BackIntake" })
            {
                if (auto it = robot.mechanismEntities.find(auxName); it != robot.mechanismEntities.end())
                {
                    if (auto* auxFw = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(it->second))
                    {
                        inputs.motorCommands[auxFw->GetPrimaryMotorSlot()].mode = Control::MotorControlMode::Voltage;
                        inputs.motorCommands[auxFw->GetPrimaryMotorSlot()].demand = 12.0;
                    }
                }
            }
            if (auto it = robot.mechanismEntities.find("IntakePivot"); it != robot.mechanismEntities.end())
            {
                if (auto* ipArm = scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(it->second))
                {
                    inputs.motorCommands[ipArm->GetPrimaryMotorSlot()].mode = Control::MotorControlMode::Voltage;
                    inputs.motorCommands[ipArm->GetPrimaryMotorSlot()].demand = 4.0;
                }
            }

            auto step200Hz = [&]()
            {
                Control::SimInputs eff = inputs;
                if (robot.dispatcher) robot.dispatcher->StepClosedLoopControllers(eff, outputs, 0.005);
                Robot::RobotAssembler::ApplyInputs(robot, eff, scene);
                Robot::RobotAssembler::StepPipeline(robot, 0.005);
            };

            auto runBurst = [&](double targetHoodDeg, int numShots, std::vector<double>& landXs, std::vector<double>& landZs, double& meanElev, double& minRpmObs)
            {
                if (hoodArm->pwmChannel < Control::MAX_PWM_CHANNELS)
                {
                    inputs.pwmCommands[hoodArm->pwmChannel].isServo = true;
                    inputs.pwmCommands[hoodArm->pwmChannel].position = 0.5 + (targetHoodDeg / 300.0);
                }
                for (int i = 0; i < 1200; ++i) step200Hz();

                double elevSum = 0.0;
                minRpmObs = 99999.0;
                for (int s = 0; s < numShots; ++s)
                {
                    for (int p = 0; p < (s % 3); ++p) step200Hz();
                    auto bEnt = scene.CreateEntity();
                    TransformComponent tf;
                    tf.position = glm::vec3(-0.0004f, 0.305f, -0.2278f);
                    scene.AddComponent(bEnt, tf);
                    RigidBodyComponent bRb;
                    bRb.motionType = BodyMotionType::Dynamic;
                    bRb.mass = 0.25f;
                    bRb.gravityFactor = 1.0f;
                    bRb.linearDamping = 0.01f;
                    bRb.angularDamping = 0.30f;
                    bRb.friction = 0.75f;
                    bRb.restitution = 0.35f;
                    bRb.allowSleeping = false;
                    bRb.linearVelocity = glm::vec3(0.0f, 2.7f, 0.0f);
                    scene.AddComponent(bEnt, bRb);
                    ColliderComponent col;
                    col.shape = ColliderShape::Sphere;
                    col.radius = 0.0762f;
                    scene.AddComponent(bEnt, col);
                    Interaction::Components::GamePieceComponent gp;
                    gp.state = Interaction::Components::GamePieceState::Free;
                    gp.spec.name = "Ball6Inch";
                    gp.spec.outerRadiusM = 0.0762;
                    gp.spec.thicknessM = 0.1524;
                    gp.spec.massKg = 0.250;
                    gp.spec.crossSectionalAreaM2 = 3.141592653589793 * 0.0762 * 0.0762;
                    gp.spec.dragCoefficientCd = 0.47;
                    gp.spec.liftSlopeClAlpha = 0.12;
                    gp.spec.complianceK = 45000.0;
                    gp.spec.restitutionE = 0.35;
                    gp.spec.surfaceFriction = 0.85;
                    scene.AddComponent(bEnt, gp);

                    // Ball was spawned after Assemble, so register it
                    // external or CreatePendingBodies will skip it
                    // (invalid BodyID).
                    if (robot.physicsSystem)
                    {
                        robot.physicsSystem->RegisterExternalEntities({ bEnt });
                    }

                    bool exited = false, landed = false;
                    glm::vec3 landPos(0);
                    for (int step = 0; step < 600; ++step)
                    {
                        step200Hz();
                        auto* rbc = scene.GetComponent<RigidBodyComponent>(bEnt);
                        if (!rbc || rbc->bodyID.IsInvalid()) continue;
                        JPH::RVec3 jp = jolt.GetBodyInterface().GetPosition(rbc->bodyID);
                        JPH::Vec3 jv = jolt.GetBodyInterface().GetLinearVelocity(rbc->bodyID);
                        glm::vec3 pos(jp.GetX(), jp.GetY(), jp.GetZ());
                        glm::vec3 vel(jv.GetX(), jv.GetY(), jv.GetZ());
                        if (!exited && pos.y > 0.30f) minRpmObs = std::min(minRpmObs, fwComp->angularVelocityRpm);
                        if (!exited && pos.y > 0.72f)
                        {
                            exited = true;
                            elevSum += glm::degrees(std::atan2(vel.y, std::hypot(vel.x, vel.z)));
                        }
                        if (exited && !landed && pos.y <= 0.14f && step > 70)
                        {
                            landed = true;
                            landPos = pos;
                            break;
                        }
                    }
                    for (int w = 0; w < 80; ++w) step200Hz();
                    TEST_EXPECT_TRUE(ctx, exited && landed);
                    if (exited && landed)
                    {
                        landXs.push_back(landPos.x);
                        landZs.push_back(landPos.z);
                    }
                    if (robot.physicsSystem) robot.physicsSystem->DestroyBody(bEnt);
                    scene.DestroyEntity(bEnt);
                }
                meanElev = elevSum / static_cast<double>(std::max(1, static_cast<int>(landXs.size())));
            };

            std::vector<double> x15, z15, x0, z0;
            double elev15 = 0.0, elev0 = 0.0, minRpm15 = 0.0, minRpm0 = 0.0;
            runBurst(15.0, 5, x15, z15, elev15, minRpm15);
            TEST_EXPECT_TRUE(ctx, fwComp->angularVelocityRpm > 4450.0);
            runBurst(0.0, 3, x0, z0, elev0, minRpm0);

            auto span = [](const std::vector<double>& v)
            {
                if (v.empty()) return 999.0;
                auto [mn, mx] = std::minmax_element(v.begin(), v.end());
                return *mx - *mn;
            };
            double spreadX15 = span(x15), spreadZ15 = span(z15);
            double spreadX0 = span(x0), spreadZ0 = span(z0);

            std::cout << "     [Comp2 +15 deg] elev=" << elev15 << " minRPM=" << minRpm15
                      << " spreadX=" << spreadX15 << "m spreadZ=" << spreadZ15 << "m\n";
            std::cout << "     [Comp2 0 deg]   elev=" << elev0 << " minRPM=" << minRpm0
                      << " spreadX=" << spreadX0 << "m spreadZ=" << spreadZ0 << "m\n";

            // Spread must be strictly <= 1.0 ft (0.3048 m) in both ground axes at native 200 Hz
            TEST_EXPECT_TRUE(ctx, spreadX15 <= 0.30);
            TEST_EXPECT_TRUE(ctx, spreadZ15 <= 0.30);
            TEST_EXPECT_TRUE(ctx, spreadX0 <= 0.30);
            TEST_EXPECT_TRUE(ctx, spreadZ0 <= 0.30);
            // Live merged Static+Moving hood angle shift must tilt trajectory upward when lowered 15->0 deg
            // (~10 deg net trajectory shift for 15 deg hood pivot travel with calibrated neoprene_black grip)
            TEST_EXPECT_TRUE(ctx, elev0 - elev15 >= 9.0);
            // Physical flywheel energy conservation: RPM must droop noticeably below 4500 during shot
            TEST_EXPECT_TRUE(ctx, minRpm15 < 4480.0);

            jolt.Shutdown();
        }

        void TestComp2TurretClosedLoopSweep(TestContext& ctx)
        {
            std::cout << "  -> TS6: Continuous Turret Angle Controller Across +-180 deg Wrap\n";

            std::string comp2Dir = "FRCBananaSim/Resources/Robots/Robot Comp 2";
            std::string matPath = "FRCBananaSim/Resources/Config/materials.json";
            if (!std::filesystem::exists(comp2Dir))
            {
                comp2Dir = "../FRCBananaSim/Resources/Robots/Robot Comp 2";
                matPath = "../FRCBananaSim/Resources/Config/materials.json";
            }
            if (!std::filesystem::exists(comp2Dir))
            {
                std::cout << "     [SKIP] Robot Comp 2 assets not found.\n";
                return;
            }

            Robot::Schema::RobotSchemaLoader loader;
            TEST_EXPECT_TRUE(ctx, loader.LoadRobot(comp2Dir + "/manifest.json", comp2Dir + "/sidecar.json", matPath));

            Physics::JoltContext jolt;
            jolt.Initialize();
            Scene scene;
            scene.SetFixedDeltaTime(0.005);

            Robot::RobotAssembler assembler(scene, &jolt);
            auto robot = assembler.Assemble(loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), glm::vec3(0.0f));
            robot.swerveSystem.reset();
            if (robot.electricalSystem) robot.electricalSystem->SetSwerveSystem(nullptr);
            if (auto* baseRb = scene.GetComponent<RigidBodyComponent>(robot.chassisEntity);
                baseRb && !baseRb->bodyID.IsInvalid())
            {
                jolt.GetBodyInterface().SetMotionType(baseRb->bodyID, JPH::EMotionType::Kinematic, JPH::EActivation::DontActivate);
            }

            Control::SimInputs inputs;
            Control::SimOutputs outputs;
            inputs.robotEnabled = true;
            if (robot.electricalSystem) robot.electricalSystem->SetOutputs(&outputs);
            if (robot.sensorSystem) robot.sensorSystem->SetOutputs(&outputs);
            if (robot.physicsSystem) robot.physicsSystem->FixedUpdate(0.0);
            if (robot.jointKinematicsSystem) robot.jointKinematicsSystem->FixedUpdate(0.0);

            auto turIt = robot.mechanismEntities.find("Turret");
            TEST_EXPECT_TRUE(ctx, turIt != robot.mechanismEntities.end());
            auto* turArm = scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(turIt->second);
            TEST_EXPECT_TRUE(ctx, turArm != nullptr);
            TEST_EXPECT_TRUE(ctx, turArm->springType == Robot::Mechanisms::Components::ArmSpringType::None);

            constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
            const double targetsDeg[] = { 90.0, 180.0, 225.0, 270.0, 135.0, 90.0 };
            for (double tgtDeg : targetsDeg)
            {
                for (int i = 0; i < 200; ++i)
                {
                    auto& cmd = inputs.motorCommands[turArm->GetPrimaryMotorSlot()];
                    cmd.mode = Control::MotorControlMode::PositionVoltage;
                    cmd.demand = (glm::radians(tgtDeg) / kTwoPi) * turArm->gearRatio;
                    cmd.gains = Control::ClosedLoopGains{ 24.0, 0.0, 1.2, 0.0, 0.0, 0.0, 0.0 };

                    Control::SimInputs eff = inputs;
                    if (robot.dispatcher) robot.dispatcher->StepClosedLoopControllers(eff, outputs, 0.005);
                    Robot::RobotAssembler::ApplyInputs(robot, eff, scene);
                    Robot::RobotAssembler::StepPipeline(robot, 0.005);
                }

                double actualDeg = glm::degrees(turArm->currentAngleRad);
                std::cout << "     [Turret PID] target=" << tgtDeg << " deg -> actual=" << actualDeg << " deg\n";
                TEST_EXPECT_NEAR(ctx, actualDeg, tgtDeg, 2.0);
            }

            jolt.Shutdown();
        }
    }

    void RunArcRampTest(TestContext& ctx)
    {
        std::cout << "[RUN ] ArcRampTest\n";
        TestArcRampSerialization(ctx);
        TestArcRampDiscretizationMath(ctx);
        TestArcRampPhysicsRolling(ctx);
        TestAnalyticOffCenterChannelGaps(ctx);
        TestComp2AnalyticShooterConsistency(ctx);
        TestComp2TurretClosedLoopSweep(ctx);
    }
}
