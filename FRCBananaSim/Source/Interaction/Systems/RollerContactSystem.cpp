/**
 * @file RollerContactSystem.cpp
 * @brief Implementation of compliant contact force evaluation and motor torque coupling.
 */

#include "Interaction/Systems/RollerContactSystem.h"
#include <iostream>
#include "Interaction/Model/RollerBallContactModel.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/LinkFrame.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"

#include <Jolt/Physics/Body/BodyInterface.h>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <unordered_set>

namespace FRCBananaSim::Interaction::Systems
{
    using Components::GamePieceComponent;
    using Components::GamePieceState;
    using Robot::Mechanisms::Components::FlywheelComponent;
    using Robot::Mechanisms::Components::RollerComponent;
    using Physics::Components::RigidBodyComponent;
    using Core::ECS::Components::TransformComponent;
    using Core::ECS::Components::WorldTransformComponent;
    using Model::RollerBallContactModel;
    using Model::RollerSpec;
    using Model::BallSpec;
    using Model::RollerKinematics;
    using Model::BallKinematics;

    void RollerContactSystem::UpdateRollerContacts(Core::ECS::Core::Scene& scene, Robot::AssembledRobot& robot, double dt)
    {
        SIM_PROFILE_SCOPE("RollerContactSystem::UpdateRollerContacts");

        if (dt <= 1e-9)
        {
            return;
        }

        JPH::BodyInterface* bi = nullptr;
        if (robot.physicsSystem && robot.physicsSystem->GetJoltContext().IsInitialized())
        {
            bi = &robot.physicsSystem->GetJoltContext().GetBodyInterface();
        }

        if (!bi)
        {
            return;
        }

        auto pieceEntities = scene.Query<GamePieceComponent>();
        if (pieceEntities.empty())
        {
            return;
        }

        // Helper lambda to test a single oriented roller against all active game pieces
        auto testRoller = [&](const std::string& rollerName, const RollerSpec& rollerSpec, const RollerKinematics& rollerKin, JPH::BodyID parentBodyID, FlywheelComponent* fw)
        {
            for (auto pEntity : pieceEntities)
            {
                auto* piece = scene.GetComponent<GamePieceComponent>(pEntity);
                auto* pieceRb = scene.GetComponent<RigidBodyComponent>(pEntity);
                if (!piece)
                {
                    continue;
                }

                JPH::BodyID ballBodyID;
                if (!piece->bodyID.IsInvalid())
                {
                    ballBodyID = piece->bodyID;
                }
                else if (pieceRb && !pieceRb->bodyID.IsInvalid())
                {
                    ballBodyID = pieceRb->bodyID;
                }

                if (ballBodyID.IsInvalid() || !bi->IsAdded(ballBodyID))
                {
                    continue;
                }

                // Query ball kinematics from Jolt body
                JPH::RVec3 jp = bi->GetPosition(ballBodyID);
                JPH::Vec3 jv = bi->GetLinearVelocity(ballBodyID);
                JPH::Vec3 ja = bi->GetAngularVelocity(ballBodyID);
                JPH::Quat jq = bi->GetRotation(ballBodyID);

                Model::ContactResponse resp;
                bool isDisk = (piece->spec.innerRadiusM > 0.01 ||
                               piece->spec.name.find("Note") != std::string::npos ||
                               piece->spec.name.find("Disk") != std::string::npos) &&
                              (piece->spec.name.find("Ball") == std::string::npos &&
                               piece->spec.name.find("Sphere") == std::string::npos);

                if (isDisk)
                {
                    Model::DiskSpec diskSpec;
                    diskSpec.outerRadiusM = piece->spec.outerRadiusM > 0.001 ? piece->spec.outerRadiusM : 0.1778;
                    diskSpec.innerRadiusM = piece->spec.innerRadiusM > 0.001 ? piece->spec.innerRadiusM : 0.1270;
                    diskSpec.thicknessM = piece->spec.thicknessM > 0.001 ? piece->spec.thicknessM : 0.0508;
                    diskSpec.massKg = piece->spec.massKg > 0.001 ? piece->spec.massKg : 0.235;
                    diskSpec.complianceK = piece->spec.complianceK > 1.0 ? piece->spec.complianceK : 35000.0;
                    diskSpec.restitutionE = piece->spec.restitutionE;
                    diskSpec.surfaceFriction = piece->spec.surfaceFriction;

                    Model::DiskKinematics diskKin;
                    diskKin.position = glm::vec3(static_cast<float>(jp.GetX()), static_cast<float>(jp.GetY()), static_cast<float>(jp.GetZ()));
                    glm::quat qDisk(jq.GetW(), jq.GetX(), jq.GetY(), jq.GetZ());
                    diskKin.planeNormal = qDisk * glm::vec3(0.0f, 1.0f, 0.0f);
                    diskKin.linearVelocity = glm::vec3(jv.GetX(), jv.GetY(), jv.GetZ());
                    diskKin.angularVelocity = glm::vec3(ja.GetX(), ja.GetY(), ja.GetZ());

                    resp = RollerBallContactModel::EvaluateDiskContact(rollerSpec, diskSpec, rollerKin, diskKin);
                }
                else
                {
                    BallSpec ballSpec;
                    ballSpec.radiusM = piece->spec.outerRadiusM > 0.001 ? piece->spec.outerRadiusM : 0.080;
                    ballSpec.massKg = piece->spec.massKg > 0.001 ? piece->spec.massKg : 0.235;
                    ballSpec.complianceK = piece->spec.complianceK > 1.0 ? piece->spec.complianceK : 35000.0;
                    ballSpec.restitutionE = piece->spec.restitutionE;
                    ballSpec.surfaceFriction = piece->spec.surfaceFriction;

                    BallKinematics ballKin;
                    ballKin.position = glm::vec3(static_cast<float>(jp.GetX()), static_cast<float>(jp.GetY()), static_cast<float>(jp.GetZ()));
                    ballKin.linearVelocity = glm::vec3(jv.GetX(), jv.GetY(), jv.GetZ());
                    ballKin.angularVelocity = glm::vec3(ja.GetX(), ja.GetY(), ja.GetZ());

                    resp = RollerBallContactModel::EvaluateContact(rollerSpec, ballSpec, rollerKin, ballKin);
                }

                if (resp.hasContact)
                {
                    // Apply contact force and torque directly to game piece in Jolt
                    bi->AddForce(ballBodyID,
                        JPH::Vec3(resp.forceOnBallN.x, resp.forceOnBallN.y, resp.forceOnBallN.z),
                        JPH::RVec3(resp.contactPointWorld.x, resp.contactPointWorld.y, resp.contactPointWorld.z));

                    bi->AddTorque(ballBodyID,
                        JPH::Vec3(resp.torqueOnBallNm.x, resp.torqueOnBallNm.y, resp.torqueOnBallNm.z));

                    bi->ActivateBody(ballBodyID);

                    // Equal-and-opposite reaction force on parent link bearing (only dynamic bodies receive forces in Jolt)
                    if (!parentBodyID.IsInvalid() && bi->GetMotionType(parentBodyID) == JPH::EMotionType::Dynamic)
                    {
                        bi->AddForce(parentBodyID,
                            JPH::Vec3(resp.forceOnRollerAxleN.x, resp.forceOnRollerAxleN.y, resp.forceOnRollerAxleN.z),
                            JPH::RVec3(resp.axleBearingPointWorld.x, resp.axleBearingPointWorld.y, resp.axleBearingPointWorld.z));
                    }

                    // Invert/add signed load torque on motor
                    if (fw)
                    {
                        fw->externalLoadTorqueNm += resp.loadTorqueOnMotorNm;
                    }

                    // Telemetry updates
                    piece->currentCompressionM = resp.penetrationM;
                    piece->currentNormalForceN = resp.normalForceN;
                    piece->currentTractionForceN = resp.tractionForceN;
                    piece->cumulativeWorkJ += resp.slipPowerW * dt;
                }
            }
        };

        const auto* joltCtx = robot.physicsSystem ? &robot.physicsSystem->GetJoltContext() : nullptr;
        std::unordered_set<Core::ECS::Core::Entity> processedFlywheelEntities;

        // 1. Evaluate Declarative Roller Components (Schema v1.1)
        auto rollerEntities = scene.Query<RollerComponent>();
        for (auto rEntity : rollerEntities)
        {
            auto* roller = scene.GetComponent<RollerComponent>(rEntity);
            if (!roller) continue;

            FlywheelComponent* fw = nullptr;
            if (roller->driverEntity != Core::ECS::Core::invalidEntity && scene.IsEntityValid(roller->driverEntity))
            {
                fw = scene.GetComponent<FlywheelComponent>(roller->driverEntity);
                if (fw) processedFlywheelEntities.insert(roller->driverEntity);
            }
            else if (!roller->driverMechanism.empty())
            {
                auto mIt = robot.mechanismEntities.find(roller->driverMechanism);
                if (mIt != robot.mechanismEntities.end() && scene.IsEntityValid(mIt->second))
                {
                    fw = scene.GetComponent<FlywheelComponent>(mIt->second);
                    if (fw) processedFlywheelEntities.insert(mIt->second);
                }
            }

            Core::ECS::Core::Entity parentLink = roller->linkEntity != Core::ECS::Core::invalidEntity
                ? roller->linkEntity
                : (robot.chassisEntity != Core::ECS::Core::invalidEntity ? robot.chassisEntity : robot.rootLinkEntity);

            JPH::BodyID parentBodyID;
            if (parentLink != Core::ECS::Core::invalidEntity)
            {
                auto* parentRb = scene.GetComponent<RigidBodyComponent>(parentLink);
                if (parentRb && !parentRb->bodyID.IsInvalid() && bi->IsAdded(parentRb->bodyID))
                {
                    parentBodyID = parentRb->bodyID;
                }
            }

            auto rollerPose = Robot::LinkFrame::GetWorld(scene, parentLink, roller->centerLocalM, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), joltCtx);
            auto linkBasePose = Robot::LinkFrame::GetWorld(scene, parentLink, joltCtx);

            RollerSpec rollerSpec;
            rollerSpec.radiusM = roller->radiusM > 0.001 ? roller->radiusM : 0.0508;
            rollerSpec.lengthM = roller->lengthM > 0.001 ? roller->lengthM : 0.460;
            rollerSpec.complianceK = roller->complianceK;
            rollerSpec.restitutionE = roller->restitutionE;
            rollerSpec.frictionMu = roller->frictionMu;
            rollerSpec.isRigidWheel = roller->rigid;

            RollerKinematics rollerKin;
            rollerKin.center = rollerPose.position;
            glm::vec3 localAxis = glm::length(roller->axisLocal) > 1e-4f ? glm::normalize(roller->axisLocal) : glm::vec3(1.0f, 0.0f, 0.0f);
            rollerKin.axis = glm::normalize(linkBasePose.rotation * localAxis);
            double baseAngularVelocity = fw ? fw->angularVelocityRadPerSec : roller->angularVelocityRadPerSec;
            rollerKin.angularVelocityRadS = baseAngularVelocity * roller->speedRatio * (roller->inverted ? -1.0 : 1.0);
            rollerKin.linearVelocity = Robot::LinkFrame::GetPointVelocity(scene, parentLink, rollerKin.center, joltCtx);

            testRoller(roller->name, rollerSpec, rollerKin, parentBodyID, fw);
        }

        // 2. Fallback: Evaluate Standalone Flywheel/Intake Mechanisms (Backwards compatibility for tests)
        for (const auto& [mechName, mechEntity] : robot.mechanismEntities)
        {
            if (processedFlywheelEntities.find(mechEntity) != processedFlywheelEntities.end())
            {
                continue;
            }

            auto* fw = scene.GetComponent<FlywheelComponent>(mechEntity);
            if (!fw)
            {
                continue;
            }

            Core::ECS::Core::Entity parentLink = fw->parentEntity != Core::ECS::Core::invalidEntity
                ? fw->parentEntity
                : (robot.chassisEntity != Core::ECS::Core::invalidEntity ? robot.chassisEntity : robot.rootLinkEntity);

            JPH::BodyID parentBodyID;
            if (parentLink != Core::ECS::Core::invalidEntity)
            {
                auto* parentRb = scene.GetComponent<RigidBodyComponent>(parentLink);
                if (parentRb && !parentRb->bodyID.IsInvalid() && bi->IsAdded(parentRb->bodyID))
                {
                    parentBodyID = parentRb->bodyID;
                }
            }

            auto parentBasePose = Robot::LinkFrame::GetWorld(scene, parentLink, joltCtx);
            auto rollerPose = Robot::LinkFrame::GetWorld(scene, parentLink, fw->visualLocalOffset, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), joltCtx);

            RollerSpec rollerSpec;
            rollerSpec.radiusM = fw->rollerRadiusM > 0.001 ? fw->rollerRadiusM : 0.0508;
            rollerSpec.lengthM = fw->rollerLengthM > 0.001 ? fw->rollerLengthM : 0.300;
            rollerSpec.complianceK = fw->rollerComplianceK;
            rollerSpec.restitutionE = fw->rollerRestitutionE;
            rollerSpec.frictionMu = fw->rollerFrictionMu;
            rollerSpec.isRigidWheel = fw->isRigidWheel;

            RollerKinematics rollerKin;
            rollerKin.center = rollerPose.position;
            glm::vec3 localAxis = glm::length(fw->spinAxis) > 1e-4f ? glm::normalize(fw->spinAxis) : glm::vec3(1.0f, 0.0f, 0.0f);
            rollerKin.axis = glm::normalize(parentBasePose.rotation * localAxis);
            rollerKin.angularVelocityRadS = fw->angularVelocityRadPerSec;
            rollerKin.linearVelocity = Robot::LinkFrame::GetPointVelocity(scene, parentLink, rollerKin.center, joltCtx);

            testRoller(mechName, rollerSpec, rollerKin, parentBodyID, fw);
        }
    }
}
