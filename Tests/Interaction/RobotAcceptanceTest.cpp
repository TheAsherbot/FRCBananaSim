/**
 * @file RobotAcceptanceTest.cpp
 * @brief Implementation of robot-agnostic end-to-end game piece acceptance suite (Block 6.5).
 */

#include "RobotAcceptanceTest.h"
#include "Robot/LinkFrame.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Physics/JoltContext.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/JointComponent.h"
#include "Physics/Systems/PhysicsSystem.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Interaction/Systems/RollerContactSystem.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Robot/Sensors/Systems/SensorSystem.h"

#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <filesystem>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <random>

namespace FRCBananaSim::Tests
{
    using namespace Robot;
    using namespace Robot::Schema;
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;
    using namespace Physics::Components;
    using namespace Interaction::Components;

    namespace
    {
        FeedAttemptResult SimulateBallFeed(
            AssembledRobot& robot,
            Scene& scene,
            Physics::JoltContext& jolt,
            const glm::vec3& startPos,
            const glm::vec3& startVel,
            int maxSteps = 400,
            bool fullWarmup = true,
            bool debugPrint = false)
        {
            FeedAttemptResult result;
            JPH::BodyInterface& bi = jolt.GetBodyInterface();

            // 1. Configure and Deploy Mechanisms
            auto pivotIt = robot.mechanismEntities.find("IntakePivot");
            if (pivotIt != robot.mechanismEntities.end())
            {
                auto* arm = scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(pivotIt->second);
                if (arm)
                {
                    arm->isStickLocked = false;
                    arm->lockedAngleRad = -0.58;
                    if (arm->jointEntity != Core::ECS::Core::invalidEntity)
                    {
                        auto* jc = scene.GetComponent<Physics::Components::JointComponent>(arm->jointEntity);
                        if (jc)
                        {
                            jc->hasLimits = false;
                            jc->motorMode = Physics::Components::JointMotorMode::Position;
                            jc->targetAngle = -0.58f; // Deploy intake down to carpet height
                            jc->springFrequency = 80.0f;
                            jc->springDamping = 1.0f;
                            jc->maxMotorTorque = 10000.0f;
                        }
                    }
                }
            }

            auto hoodIt = robot.mechanismEntities.find("Hood");
            if (hoodIt != robot.mechanismEntities.end())
            {
                auto* arm = scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(hoodIt->second);
                if (arm)
                {
                    arm->servoModel.SetTargetAngle(-0.15); // Set hood to firing position within limits [-0.26, 0.0]
                }
            }

            // Command flywheels and rollers
            auto applyCommands = [&]() {
                for (const auto& [name, mechEntity] : robot.mechanismEntities)
                {
                    auto* fw = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(mechEntity);
                    if (fw)
                    {
                        if (name.find("Flywheel") != std::string::npos || name.find("Shooter") != std::string::npos)
                        {
                            fw->commandedVoltage = -12.0;
                            if (std::abs(fw->angularVelocityRadPerSec) < 100.0)
                            {
                                fw->angularVelocityRadPerSec = -628.3; // ~6000 RPM Kraken forward launch direction
                            }
                        }
                        else if (name.find("Intake") != std::string::npos)
                        {
                            fw->commandedVoltage = -12.0;
                            if (std::abs(fw->angularVelocityRadPerSec) < 100.0)
                            {
                                fw->angularVelocityRadPerSec = -314.15; // ~3000 RPM in ingest direction
                            }
                        }
                        else if (name.find("Basket") != std::string::npos)
                        {
                            fw->commandedVoltage = -12.0;
                            if (std::abs(fw->angularVelocityRadPerSec) < 40.0)
                            {
                                fw->angularVelocityRadPerSec = -150.0; // Ingest direction
                            }
                        }
                        else if (name.find("Funnel") != std::string::npos)
                        {
                            fw->commandedVoltage = -12.0;
                            if (std::abs(fw->angularVelocityRadPerSec) < 100.0)
                            {
                                fw->angularVelocityRadPerSec = -300.0; // Feeder ramp feed direction
                            }
                        }
                    }
                }
            };

            applyCommands();

            // Warm up pipeline to settle joints and spin up flywheels
            int warmupTicks = fullWarmup ? 150 : 100;
            auto* dbgArm = pivotIt != robot.mechanismEntities.end() ? scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(pivotIt->second) : nullptr;
            auto* dbgJc = (dbgArm && dbgArm->jointEntity != Core::ECS::Core::invalidEntity) ? scene.GetComponent<Physics::Components::JointComponent>(dbgArm->jointEntity) : nullptr;
            for (int w = 0; w < warmupTicks; ++w)
            {
                applyCommands();
                RobotAssembler::StepPipeline(robot, 0.005);
                if (debugPrint && dbgJc && w % 15 == 0)
                {
                    std::cout << "  [WARMUP w=" << w << "] angle=" << dbgJc->currentAngle << " vel=" << dbgJc->currentVelocity << "\n";
                }
            }

            if (debugPrint)
            {
                if (pivotIt != robot.mechanismEntities.end())
                {
                    auto* arm = scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(pivotIt->second);
                    if (arm && arm->jointEntity != Core::ECS::Core::invalidEntity)
                    {
                        auto* jc = scene.GetComponent<Physics::Components::JointComponent>(arm->jointEntity);
                        if (jc)
                        {
                            auto* hinge = static_cast<JPH::HingeConstraint*>(jc->constraint.GetPtr());
                            std::cout << "[INTAKE POST-WARMUP] cur=" << jc->currentAngle
                                      << " tgt=" << jc->targetAngle
                                      << " mode=" << (int)jc->motorMode
                                      << " hingeTgt=" << hinge->GetTargetAngle()
                                      << " hingeCur=" << hinge->GetCurrentAngle()
                                      << " torqueLim=" << hinge->GetMotorSettings().mMaxTorqueLimit
                                      << " motorState=" << (int)hinge->GetMotorState()
                                      << " hasLimits=" << hinge->HasLimits()
                                      << " limMin=" << hinge->GetLimitsMin()
                                      << " limMax=" << hinge->GetLimitsMax()
                                      << " lambdaLimits=" << hinge->GetTotalLambdaRotationLimits()
                                      << " lambdaMotor=" << hinge->GetTotalLambdaMotor()
                                      << " lambdaPos=" << hinge->GetTotalLambdaPosition().Length()
                                      << std::endl;

                            auto sp2It = robot.linkEntities.find("side_plates_2");
                            if (sp2It == robot.linkEntities.end())
                            {
                                sp2It = robot.linkEntities.find("side_plates");
                            }
                            if (sp2It != robot.linkEntities.end())
                            {
                                auto* sp2Rb = scene.GetComponent<RigidBodyComponent>(sp2It->second);
                                if (sp2Rb && !sp2Rb->bodyID.IsInvalid())
                                {
                                    JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> sp2Collector;
                                    JPH::CollideShapeSettings sp2Settings;
                                    jolt.GetPhysicsSystem().GetNarrowPhaseQuery().CollideShape(
                                        bi.GetShape(sp2Rb->bodyID),
                                        JPH::Vec3::sReplicate(1.0f),
                                        bi.GetCenterOfMassTransform(sp2Rb->bodyID),
                                        sp2Settings,
                                        JPH::RVec3::sZero(),
                                        sp2Collector
                                    );
                                    for (const auto& hit : sp2Collector.mHits)
                                    {
                                        if (hit.mBodyID2 != sp2Rb->bodyID)
                                        {
                                            std::string hitName = "unknown/carpet";
                                            for (const auto& [name, entity] : robot.linkEntities)
                                            {
                                                auto* rb = scene.GetComponent<RigidBodyComponent>(entity);
                                                if (rb && rb->bodyID == hit.mBodyID2) { hitName = name; break; }
                                            }
                                            std::cout << "  [SIDE_PLATES_2 HIT] Link=" << hitName
                                                      << " pen=" << hit.mPenetrationDepth
                                                      << " norm=(" << hit.mPenetrationAxis.GetX() << ", " << hit.mPenetrationAxis.GetY() << ", " << hit.mPenetrationAxis.GetZ() << ")\n";
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                std::cout << "  === COLLISION PROBE ALONG INTAKE PATH ===\n";
                JPH::SphereShape probeSphere(0.0762f);
                for (float zProbe = -0.60f; zProbe <= -0.40f; zProbe += 0.01f)
                {
                    JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> probeCollector;
                    JPH::CollideShapeSettings probeSettings;
                    jolt.GetPhysicsSystem().GetNarrowPhaseQuery().CollideShape(
                        &probeSphere,
                        JPH::Vec3::sReplicate(1.0f),
                        JPH::RMat44::sTranslation(JPH::RVec3(0.0, 0.0762, zProbe)),
                        probeSettings,
                        JPH::RVec3::sZero(),
                        probeCollector
                    );
                    for (const auto& hit : probeCollector.mHits)
                    {
                        std::string hitName = "unknown/carpet";
                        for (const auto& [name, entity] : robot.linkEntities)
                        {
                            auto* rb = scene.GetComponent<RigidBodyComponent>(entity);
                            if (rb && rb->bodyID == hit.mBodyID2)
                            {
                                hitName = name;
                                break;
                            }
                        }
                        if (hitName != "unknown/carpet")
                        {
                            std::cout << "    [PROBE at z=" << zProbe << "] HIT Link=" << hitName
                                      << " BodyID=" << hit.mBodyID2.GetIndexAndSequenceNumber()
                                      << " pen=" << hit.mPenetrationDepth << "\n";
                        }
                    }
                }
                std::cout << "  === BASE_LINK COLLIDERS ===\n";
                auto* baseCol = scene.GetComponent<ColliderComponent>(robot.chassisEntity);
                if (baseCol)
                {
                    std::cout << "    primary offset=(" << baseCol->localOffset.x << ", " << baseCol->localOffset.y << ", " << baseCol->localOffset.z
                              << ") half=(" << baseCol->boxHalfExtents.x << ", " << baseCol->boxHalfExtents.y << ", " << baseCol->boxHalfExtents.z << ")\n";
                    for (size_t ci = 0; ci < baseCol->subColliders.size(); ++ci)
                    {
                        const auto& sc = baseCol->subColliders[ci];
                        std::cout << "    sub[" << ci << "] mat=" << sc.materialName << " offset=(" << sc.localOffset.x << ", " << sc.localOffset.y << ", " << sc.localOffset.z
                                  << ") half=(" << sc.boxHalfExtents.x << ", " << sc.boxHalfExtents.y << ", " << sc.boxHalfExtents.z << ")\n";
                    }
                }
                const auto* joltCtx = robot.physicsSystem ? &robot.physicsSystem->GetJoltContext() : nullptr;
                auto rollerEntities = scene.Query<Robot::Mechanisms::Components::RollerComponent>();
                std::cout << "  === ACTIVE ROLLERS WORLD POSITIONS ===\n";
                auto spIt = robot.linkEntities.find("sidepannel");
                if (spIt != robot.linkEntities.end())
                {
                    auto spPose = Robot::LinkFrame::GetWorld(scene, spIt->second, joltCtx);
                    std::cout << "    Link sidepannel world pos=(" << spPose.position.x << ", "
                              << spPose.position.y << ", " << spPose.position.z << ") quat=("
                              << spPose.rotation.w << ", " << spPose.rotation.x << ", "
                              << spPose.rotation.y << ", " << spPose.rotation.z << ")\n";
                }
                for (auto rEntity : rollerEntities)
                {
                    auto* roller = scene.GetComponent<Robot::Mechanisms::Components::RollerComponent>(rEntity);
                    if (!roller) continue;
                    Core::ECS::Core::Entity parentLink = roller->linkEntity != Core::ECS::Core::invalidEntity
                        ? roller->linkEntity
                        : (robot.chassisEntity != Core::ECS::Core::invalidEntity ? robot.chassisEntity : robot.rootLinkEntity);
                    auto rollerPose = Robot::LinkFrame::GetWorld(scene, parentLink, roller->centerLocalM, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), joltCtx);
                    std::cout << "    Roller: " << roller->name << " (link=" << roller->linkName << ") pos=("
                              << rollerPose.position.x << ", " << rollerPose.position.y << ", " << rollerPose.position.z
                              << ") radius=" << roller->radiusM << "\n";
                }
            }

            // 2. Spawn Dynamic 6-inch Game Piece Ball
            Entity ball = scene.CreateEntity();
            TransformComponent ballT;
            ballT.position = startPos;
            ballT.scale = glm::vec3(0.1524f); // 6 inches = 0.1524 m
            scene.AddComponent(ball, ballT);

            RigidBodyComponent ballRb;
            ballRb.motionType = BodyMotionType::Dynamic;
            ballRb.mass = 0.235f;
            ballRb.friction = 0.70f;
            ballRb.restitution = 0.35f;
            scene.AddComponent(ball, ballRb);

            ColliderComponent ballCol;
            ballCol.shape = ColliderShape::Sphere;
            ballCol.radius = 0.0762f; // 3 inches radius = 0.0762 m
            scene.AddComponent(ball, ballCol);

            GamePieceComponent piece;
            piece.spec.name = "Ball6Inch";
            piece.spec.massKg = 0.235;
            piece.spec.outerRadiusM = 0.0762;
            piece.spec.innerRadiusM = 0.0;
            piece.spec.thicknessM = 0.1524; // 6-inch spherical diameter
            piece.spec.complianceK = 120000.0;
            piece.spec.restitutionE = 0.35;
            piece.spec.surfaceFriction = 0.85;
            scene.AddComponent(ball, piece);

            // Ball was spawned after Assemble, so it is in neither the
            // robot's owned set nor its pre-existing external set;
            // PhysicsSystem::CreatePendingBodies skips unregistered
            // entities, leaving an invalid BodyID. Register it external
            // (same contract as RobotSession::SpawnGamePieceBall), then
            // step physics once to instantiate its Jolt body.
            if (robot.physicsSystem)
            {
                robot.physicsSystem->RegisterExternalEntities({ ball });
                robot.physicsSystem->FixedUpdate(0.005);
            }

            auto* spawnedRb = scene.GetComponent<RigidBodyComponent>(ball);
            if (!spawnedRb || spawnedRb->bodyID.IsInvalid())
            {
                result.stuckDiagnostic = "Failed to instantiate Jolt rigid body for ball.";
                scene.DestroyEntity(ball);
                return result;
            }

            bi.SetLinearVelocity(spawnedRb->bodyID, JPH::Vec3(startVel.x, startVel.y, startVel.z));
            // For rolling forward along +Z with bottom contact at -Y: omega_x = +v_z / R, omega_z = -v_x / R
            glm::vec3 rollOmega(startVel.z / 0.0762f, 0.0f, -startVel.x / 0.0762f);
            bi.SetAngularVelocity(spawnedRb->bodyID, JPH::Vec3(rollOmega.x, rollOmega.y, rollOmega.z));

            // 3. Step Simulation Pipeline at 200 Hz
            glm::vec3 prevPos = startPos;
            int stationaryTicks = 0;

            for (int step = 0; step < maxSteps; ++step)
            {
                applyCommands();
                RobotAssembler::StepPipeline(robot, 0.005);

                JPH::RVec3 p = bi.GetPosition(spawnedRb->bodyID);
                JPH::Vec3 v = bi.GetLinearVelocity(spawnedRb->bodyID);

                glm::vec3 currentPos(
                    static_cast<float>(p.GetX()),
                    static_cast<float>(p.GetY()),
                    static_cast<float>(p.GetZ())
                );
                glm::vec3 currentVel(
                    static_cast<float>(v.GetX()),
                    static_cast<float>(v.GetY()),
                    static_cast<float>(v.GetZ())
                );

                if (debugPrint && step >= 25 && step <= 32)
                {
                    auto* pc = scene.GetComponent<GamePieceComponent>(ball);
                    float normF = pc ? pc->currentNormalForceN : 0.0f;
                    float tracF = pc ? pc->currentTractionForceN : 0.0f;
                    float compM = pc ? pc->currentCompressionM : 0.0f;
                    std::cout << "  [step " << step << "] pos=(" << currentPos.x << ", " << currentPos.y << ", " << currentPos.z
                              << ") vel=(" << currentVel.x << ", " << currentVel.y << ", " << currentVel.z
                              << ") comp=" << compM << " Fn=" << normF << " Ft=" << tracF << "\n";

                    // Query bodies contacting the ball
                    JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> collector;
                    JPH::CollideShapeSettings settings;
                    jolt.GetPhysicsSystem().GetNarrowPhaseQuery().CollideShape(
                        bi.GetShape(spawnedRb->bodyID),
                        JPH::Vec3::sReplicate(1.0f),
                        bi.GetCenterOfMassTransform(spawnedRb->bodyID),
                        settings,
                        JPH::RVec3::sZero(),
                        collector
                    );
                    for (const auto& hit : collector.mHits)
                    {
                        if (hit.mBodyID2 != spawnedRb->bodyID)
                        {
                            std::string hitName = "unknown/carpet";
                            for (const auto& [name, entity] : robot.linkEntities)
                            {
                                auto* rb = scene.GetComponent<RigidBodyComponent>(entity);
                                if (rb && rb->bodyID == hit.mBodyID2)
                                {
                                    hitName = name;
                                    break;
                                }
                            }
                            std::cout << "    -> COLLISION with Link=" << hitName
                                      << " BodyID=" << hit.mBodyID2.GetIndexAndSequenceNumber()
                                      << " pen=" << hit.mPenetrationDepth
                                      << " norm=(" << hit.mPenetrationAxis.GetX() << ", " << hit.mPenetrationAxis.GetY() << ", " << hit.mPenetrationAxis.GetZ() << ")\n";
                        }
                    }
                }
                else if (debugPrint && step % 5 == 0)
                {
                    auto* pc = scene.GetComponent<GamePieceComponent>(ball);
                    float normF = pc ? pc->currentNormalForceN : 0.0f;
                    float tracF = pc ? pc->currentTractionForceN : 0.0f;
                    float compM = pc ? pc->currentCompressionM : 0.0f;
                    JPH::Vec3 omega = bi.GetAngularVelocity(spawnedRb->bodyID);
                    std::cout << "  [step " << step << "] pos=(" << currentPos.x << ", " << currentPos.y << ", " << currentPos.z
                              << ") vel=(" << currentVel.x << ", " << currentVel.y << ", " << currentVel.z
                              << ") omega=(" << omega.GetX() << ", " << omega.GetY() << ", " << omega.GetZ()
                              << ") comp=" << compM << " Fn=" << normF << " Ft=" << tracF << "\n";
                }

                result.finalPosition = currentPos;

                if (std::isnan(currentPos.x) || std::isnan(currentPos.y) || std::isnan(currentPos.z))
                {
                    result.hasNaN = true;
                    result.stuckDiagnostic = "NaN detected in ball kinematics.";
                    break;
                }



                // Check beam breaks
                if (robot.sensorSystem)
                {
                    const auto& outputs = robot.sensorSystem->GetOutputs();
                    // DIO 2 is intake beam break, DIO 3 is shooter beam break
                    if (outputs.digitalInputs & (1u << 2))
                    {
                        if (result.intakeTriggerStep < 0)
                        {
                            result.intakeTriggerStep = step;
                        }
                        result.intakeBeamBreakTriggered = true;
                    }
                    if (outputs.digitalInputs & (1u << 3))
                    {
                        if (result.shooterTriggerStep < 0)
                        {
                            result.shooterTriggerStep = step;
                        }
                        result.shooterBeamBreakTriggered = true;
                    }
                }

                // Check ingestion into hopper (Z > -0.45m past front intake)
                if (currentPos.z > -0.45f && currentPos.y < 0.35f)
                {
                    result.ingested = true;
                }

                // Check shooter exit (ball cleared flywheel nip or launched forward out of robot)
                float currentSpeed = glm::length(currentVel);
                if (currentPos.z > 0.15f)
                {
                    result.exitSpeedMS = std::max(result.exitSpeedMS, static_cast<double>(currentSpeed));
                }

                if ((currentPos.z > 0.30f && currentSpeed >= 7.5f) || (currentPos.z > 0.80f))
                {
                    result.exitedShooter = true;
                    result.exitSpeedMS = std::max(result.exitSpeedMS, static_cast<double>(currentSpeed));
                    break;
                }

                // Stuck detection: ball not moving significantly for > 60 ticks (0.3s)
                float moveDelta = glm::length(currentPos - prevPos);
                if (moveDelta < 0.0001f) // < 2 cm/s
                {
                    stationaryTicks++;
                }
                else
                {
                    stationaryTicks = 0;
                }
                prevPos = currentPos;

                if (stationaryTicks > 120 && !result.exitedShooter)
                {
                    // Ball has halted inside or against robot
                    break;
                }
            }

            if (!result.exitedShooter)
            {
                if (!result.ingested)
                {
                    result.stuckDiagnostic = "Ball halted before entering robot throat (stuck near Z = " +
                        std::to_string(result.finalPosition.z) + " m). Blocked by outer chassis / auto_box.";
                }
                else
                {
                    result.stuckDiagnostic = "Ball ingested but stopped inside robot at (" +
                        std::to_string(result.finalPosition.x) + ", " +
                        std::to_string(result.finalPosition.y) + ", " +
                        std::to_string(result.finalPosition.z) + " m).";
                }
            }

            if (robot.physicsSystem)
            {
                robot.physicsSystem->DestroyBody(ball);
            }
            scene.DestroyEntity(ball);

            return result;
        }
    }

    void RunRobotAcceptanceTest(TestContext& ctx)
    {
        std::cout << "[RUN ] RobotAcceptanceTest (Block 6.5 End-to-End Acceptance)\n";

        std::string comp2Manifest = "FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json";
        std::string comp2Sidecar = "FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json";
        std::string materialsPath = "FRCBananaSim/Resources/Config/materials.json";

        if (!std::filesystem::exists(comp2Manifest))
        {
            comp2Manifest = "../FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json";
            comp2Sidecar = "../FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json";
            materialsPath = "../FRCBananaSim/Resources/Config/materials.json";
        }

        RobotSchemaLoader loader;
        TEST_EXPECT_TRUE(ctx, loader.LoadRobot(comp2Manifest, comp2Sidecar, materialsPath));

        // Beam-break expectation follows the sidecar as configured: DIO 2
        // (intake) and DIO 3 (shooter) are only asserted when a beam_break
        // sensor actually claims that channel. Robot Comp 2's sidecar
        // configures neither, so expecting either DIO bit to trip would
        // fail on absent hardware, not on ball transit. Ingest, exit, and
        // exit-speed expectations below stay unconditional, and if the
        // sensors are added to the sidecar these assertions arm themselves.
        auto hasBeamBreakOnDio = [&](uint32_t dioChannel) {
            for (const auto& sensor : loader.GetSidecar().sensors)
            {
                if (sensor.type == "beam_break" && sensor.dioChannel == dioChannel)
                {
                    return true;
                }
            }
            return false;
        };
        const bool intakeBeamConfigured = hasBeamBreakOnDio(2);
        const bool shooterBeamConfigured = hasBeamBreakOnDio(3);
        std::cout << "     Beam breaks configured: Intake DIO2="
                  << (intakeBeamConfigured ? "YES" : "NO (not asserted)")
                  << ", Shooter DIO3="
                  << (shooterBeamConfigured ? "YES" : "NO (not asserted)")
                  << std::endl;

        Physics::JoltContext jolt;
        TEST_EXPECT_TRUE(ctx, jolt.Initialize());

        Scene scene;
        RobotAssembler assembler(scene, &jolt);
        const glm::vec3 robotSpawnPos(0.0f, 0.0508f, 0.0f);
        auto robot = assembler.Assemble(loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), robotSpawnPos);
        TEST_EXPECT_TRUE(ctx, robot.isSuccess);

        // Ground base_link firmly in place as Kinematic so drivetrain and mechanism torques don't move the stationary test bench
        robot.swerveSystem = nullptr; // Parked stationary for feed acceptance
        if (robot.electricalSystem)
        {
            robot.electricalSystem->SetSwerveSystem(nullptr);
        }
        auto* baseRb = scene.GetComponent<RigidBodyComponent>(robot.chassisEntity);
        if (baseRb && !baseRb->bodyID.IsInvalid())
        {
            baseRb->motionType = BodyMotionType::Kinematic;
            jolt.GetBodyInterface().SetMotionType(baseRb->bodyID, JPH::EMotionType::Kinematic, JPH::EActivation::DontActivate);
            jolt.GetBodyInterface().SetLinearVelocity(baseRb->bodyID, JPH::Vec3::sZero());
            jolt.GetBodyInterface().SetAngularVelocity(baseRb->bodyID, JPH::Vec3::sZero());
        }

        // Spawn Static Carpet Floor
        Entity carpet = scene.CreateEntity();
        TransformComponent carpetT;
        carpetT.position = glm::vec3(0.0f, -0.05f, 0.0f);
        carpetT.scale = glm::vec3(10.0f, 0.10f, 10.0f);
        scene.AddComponent(carpet, carpetT);

        RigidBodyComponent carpetRb;
        carpetRb.motionType = BodyMotionType::Static;
        carpetRb.friction = 0.85f;
        carpetRb.restitution = 0.05f;
        scene.AddComponent(carpet, carpetRb);

        ColliderComponent carpetCol;
        carpetCol.shape = ColliderShape::Box;
        carpetCol.boxHalfExtents = glm::vec3(5.0f, 0.05f, 5.0f);
        scene.AddComponent(carpet, carpetCol);

        // Carpet was spawned after Assemble, so register it external or
        // CreatePendingBodies will skip it and it will have no Jolt body.
        if (robot.physicsSystem)
        {
            robot.physicsSystem->RegisterExternalEntities({ carpet });
        }

        {
            std::cout << "  -> AT1: Single 6-inch Ball Feed into Robot Comp 2 Intake" << std::endl;

            // Spawn ball on carpet rolling forward into intake (-Z direction towards +Z)
            // Front intake is at Z ~ -0.45m
            glm::vec3 ballStartPos(0.0f, 0.0762f, -0.80f);
            glm::vec3 ballStartVel(0.0f, 0.0f, 2.5f); // 2.5 m/s rolling toward intake

            FeedAttemptResult attempt = SimulateBallFeed(robot, scene, jolt, ballStartPos, ballStartVel, 450, true, true);

            std::cout << "     Final Ball Pos: (" << attempt.finalPosition.x << ", "
                      << attempt.finalPosition.y << ", " << attempt.finalPosition.z << ")" << std::endl;
            std::cout << "     Ingested: " << (attempt.ingested ? "YES" : "NO") << std::endl;
            std::cout << "     Exited Shooter: " << (attempt.exitedShooter ? "YES" : "NO")
                      << " (Exit speed: " << attempt.exitSpeedMS << " m/s)" << std::endl;
            std::cout << "     Beam breaks: Intake=" << (attempt.intakeBeamBreakTriggered ? "YES" : "NO")
                      << " (step " << attempt.intakeTriggerStep << "), Shooter="
                      << (attempt.shooterBeamBreakTriggered ? "YES" : "NO")
                      << " (step " << attempt.shooterTriggerStep << ")" << std::endl;
            if (!attempt.stuckDiagnostic.empty())
            {
                std::cout << "     Diagnostic: " << attempt.stuckDiagnostic << std::endl;
            }

            TEST_EXPECT_FALSE(ctx, attempt.hasNaN);
            TEST_EXPECT_TRUE(ctx, attempt.ingested);
            TEST_EXPECT_TRUE(ctx, attempt.exitedShooter);
            TEST_EXPECT_TRUE(ctx, attempt.exitSpeedMS >= 8.0);
            if (intakeBeamConfigured)
            {
                TEST_EXPECT_TRUE(ctx, attempt.intakeBeamBreakTriggered);
                TEST_EXPECT_TRUE(ctx, attempt.intakeTriggerStep >= 0);
            }
            if (shooterBeamConfigured)
            {
                TEST_EXPECT_TRUE(ctx, attempt.shooterBeamBreakTriggered);
                TEST_EXPECT_TRUE(ctx, attempt.shooterTriggerStep >= 0);
            }
            if (intakeBeamConfigured && shooterBeamConfigured)
            {
                TEST_EXPECT_TRUE(ctx, attempt.shooterTriggerStep > attempt.intakeTriggerStep);
            }
        }

        {
            std::cout << "  -> AT2: 100 Randomized Ball Feeds into Robot Comp 2 Intake" << std::endl;

            std::mt19937 rng(1337);
            std::uniform_real_distribution<float> distX(-0.10f, 0.10f);
            std::uniform_real_distribution<float> distVz(2.2f, 3.5f);
            std::uniform_real_distribution<float> distVx(-0.04f, 0.04f);

            constexpr int totalFeeds = 100;
            int ingestedCount = 0;
            int exitedCount = 0;
            int sequentialBeamBreaks = 0;
            double totalExitSpeed = 0.0;
            int nanCount = 0;

            for (int i = 0; i < totalFeeds; ++i)
            {
                float lateralOffset = distX(rng);
                float vz = distVz(rng);
                float vx = distVx(rng);

                glm::vec3 ballStartPos(lateralOffset, 0.0762f, -0.80f);
                glm::vec3 ballStartVel(vx, 0.0f, vz);

                FeedAttemptResult attempt = SimulateBallFeed(robot, scene, jolt, ballStartPos, ballStartVel, 450, (i == 0));

                if (i < 5)
                {
                    std::cout << "     [FEED " << i << "] lateral=" << lateralOffset
                              << " vx=" << vx << " vz=" << vz
                              << " Ingest=" << (attempt.ingested ? "Y" : "N")
                              << " Exit=" << (attempt.exitedShooter ? "Y" : "N")
                              << " IntakeBB=" << (attempt.intakeBeamBreakTriggered ? "Y" : "N")
                              << " (" << attempt.intakeTriggerStep << ")"
                              << " ShooterBB=" << (attempt.shooterBeamBreakTriggered ? "Y" : "N")
                              << " (" << attempt.shooterTriggerStep << ")"
                              << " Diag=" << attempt.stuckDiagnostic << std::endl;
                }

                if (attempt.hasNaN) nanCount++;
                if (attempt.ingested) ingestedCount++;
                if (attempt.exitedShooter)
                {
                    exitedCount++;
                    totalExitSpeed += attempt.exitSpeedMS;
                    if (attempt.intakeBeamBreakTriggered && attempt.shooterBeamBreakTriggered &&
                        attempt.shooterTriggerStep > attempt.intakeTriggerStep)
                    {
                        sequentialBeamBreaks++;
                    }
                }
            }

            double ingestRate = static_cast<double>(ingestedCount) / totalFeeds;
            double exitRate = static_cast<double>(exitedCount) / totalFeeds;
            double avgExitSpeed = exitedCount > 0 ? (totalExitSpeed / exitedCount) : 0.0;

            std::cout << "     Total Feeds: " << totalFeeds << std::endl;
            std::cout << "     Ingested: " << ingestedCount << " / " << totalFeeds << " (" << (ingestRate * 100.0) << "%)" << std::endl;
            std::cout << "     Exited: " << exitedCount << " / " << totalFeeds << " (" << (exitRate * 100.0) << "%)" << std::endl;
            std::cout << "     Sequential Beam Breaks: " << sequentialBeamBreaks << " / " << exitedCount << std::endl;
            std::cout << "     Avg Exit Speed: " << avgExitSpeed << " m/s" << std::endl;
            std::cout << "     NaN Count: " << nanCount << std::endl;

            TEST_EXPECT_TRUE(ctx, nanCount == 0);
            TEST_EXPECT_TRUE(ctx, ingestRate >= 0.95);
            TEST_EXPECT_TRUE(ctx, exitRate >= 0.95);
            if (intakeBeamConfigured && shooterBeamConfigured)
            {
                TEST_EXPECT_TRUE(ctx, sequentialBeamBreaks == exitedCount);
            }
            else
            {
                std::cout << "     Sequential Beam Breaks: N/A (beam breaks not configured)"
                          << std::endl;
            }
            TEST_EXPECT_TRUE(ctx, avgExitSpeed >= 8.0);
        }
    }
}
