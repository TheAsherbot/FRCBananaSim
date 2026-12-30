/**
 * @file SwerveDriveSystem.cpp
 * @brief Implementation of the 6-DOF swerve drivetrain simulation system adapter.
 */

#include "Robot/Drivetrain/Systems/SwerveDriveSystem.h"
#include "Robot/LinkFrame.h"
#include "Robot/DeviceSlotMap.h"
#include "Robot/Drivetrain/Components/SwerveChassisComponent.h"
#include "Robot/Drivetrain/Components/SwerveModuleComponent.h"
#include "Robot/Mechanisms/Components/CompositeMassComponent.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Actuation/Components/BatteryComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Utils/Log.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyLockInterface.h>
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Robot::Drivetrain::Systems
{
    using namespace Control;
    using namespace Actuation;
    using namespace Actuation::Components;
    using namespace Drivetrain::Model;
    using namespace Drivetrain::Components;
    using namespace Physics::Components;
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;
    using namespace Core::Units::Literals;

    SwerveDriveSystem::SwerveDriveSystem(Scene& scene, Physics::JoltContext* joltContext)
        : ISystem(scene),
        joltContext(joltContext)
    {
        if (joltContext && joltContext->IsInitialized())
        {
            defaultProbe = std::make_unique<SwerveTerrainProbe>(*joltContext);
            activeTerrainProvider = std::shared_ptr<Model::ITerrainProvider>(defaultProbe.get(), [](Model::ITerrainProvider*) {});
        }
    }

    void SwerveDriveSystem::SetInputs(const SimInputs& inputs)
    {
        currentInputs.robotEnabled = inputs.robotEnabled;
        std::copy_n(inputs.motorCommands.data(), Robot::DeviceSlotMap::SwerveMotorSlotCount(),
            currentInputs.motorCommands.data());
        currentInputs.pwmCommands = inputs.pwmCommands;
    }

    const SimOutputs& SwerveDriveSystem::GetOutputs() const
    {
        return currentOutputs;
    }

    SimOutputs& SwerveDriveSystem::GetOutputs()
    {
        return currentOutputs;
    }

    void SwerveDriveSystem::SetCustomTerrainProvider(std::shared_ptr<Model::ITerrainProvider> provider)
    {
        if (provider)
        {
            activeTerrainProvider = provider;
        }
    }

    void SwerveDriveSystem::SetChassisEntity(Entity entity)
    {
        boundChassisEntity = entity;
    }

    Entity SwerveDriveSystem::ResolveChassisEntity() const
    {
        if (boundChassisEntity != invalidEntity &&
            scene.IsEntityValid(boundChassisEntity) &&
            scene.GetComponent<SwerveChassisComponent>(boundChassisEntity) != nullptr)
        {
            return boundChassisEntity;
        }

        auto chasses = scene.Query<SwerveChassisComponent>();
        if (!ownedEntities.empty())
        {
            for (Entity entity : chasses)
            {
                if (ownedEntities.contains(entity))
                {
                    return entity;
                }
            }
            return invalidEntity;
        }
        return chasses.empty() ? invalidEntity : chasses[0];
    }

    Model::SwerveDrivetrainModel* SwerveDriveSystem::GetModel()
    {
        if (!isInitialized)
        {
            InitializeModel();
        }

        Entity chassisEntity = ResolveChassisEntity();
        if (chassisEntity == invalidEntity)
        {
            return nullptr;
        }

        auto* chassis = scene.GetComponent<SwerveChassisComponent>(chassisEntity);
        return chassis ? chassis->drivetrainModel.get() : nullptr;
    }

    void SwerveDriveSystem::ResetPose(const glm::vec3& posNWU, double yawRad)
    {
        velocityDeltaLin = glm::vec3(0.0f);
        velocityDeltaAng = glm::vec3(0.0f);
        lastWrittenMidLinVelNWU = glm::vec3(0.0f);
        lastWrittenMidAngVelNWU = glm::vec3(0.0f);
        outerStartLinVelNWU = glm::vec3(0.0f);
        outerStartAngVelNWU = glm::vec3(0.0f);
        hasWrittenMidVel = false;
        awaitingJoltStep = false;

        Entity chassisEntity = ResolveChassisEntity();
        if (chassisEntity == invalidEntity)
        {
            return;
        }
        auto* chassis = scene.GetComponent<SwerveChassisComponent>(chassisEntity);
        if (!chassis)
        {
            return;
        }

        if (!chassis->drivetrainModel)
        {
            InitializeModel();
        }
        if (!chassis->drivetrainModel)
        {
            return;
        }

        const glm::quat rotNWU = glm::angleAxis(static_cast<float>(yawRad), glm::vec3(0.0f, 0.0f, 1.0f));
        auto* compMass = scene.GetComponent<Mechanisms::Components::CompositeMassComponent>(chassisEntity);
        const glm::vec3 compositeCgNWU = compMass ? compMass->compositeCenterOfMassNWU : glm::vec3(0.0f);
        const glm::vec3 cgPosNWU = posNWU + (glm::mat3_cast(rotNWU) * compositeCgNWU);

        chassis->drivetrainModel->ApplyExternalCorrections(
            cgPosNWU, rotNWU, glm::vec3(0.0f), glm::vec3(0.0f));
        for (uint32_t i = 0; i < 4; ++i)
        {
            auto& st = chassis->drivetrainModel->GetModule(i).GetState();
            st.wheelVelocity = 0.0;
            st.steerVelocity = 0.0;
        }
        chassis->drivetrainModel->PopulateOutputs(currentOutputs);
    }

    void SwerveDriveSystem::InitializeModel()
    {
        Entity chassisEntity = ResolveChassisEntity();
        if (chassisEntity == invalidEntity)
        {
            return;
        }

        auto* chassisComp = scene.GetComponent<SwerveChassisComponent>(chassisEntity);
        auto* chassisTransform = scene.GetComponent<TransformComponent>(chassisEntity);
        auto* chassisRb = scene.GetComponent<RigidBodyComponent>(chassisEntity);

        if (!chassisComp || !chassisTransform || !chassisRb)
        {
            return;
        }
        if (chassisComp->drivetrainModel)
        {
            if (defaultProbe && !chassisRb->bodyID.IsInvalid())
            {
                defaultProbe->SetIgnoredBody(chassisRb->bodyID);
                lastIgnoredBodyID_ = chassisRb->bodyID;
            }
            isInitialized = true;
            return;
        }

        // Create standard MK5n R3 configuration
        SwerveDrivetrainConfig config = SwerveDrivetrainConfig::CreateMK5nR3Reference();
        config.chassis.mass = chassisComp->chassisMass;

        // Ingest initial pose from ECS transform using canonical frame conversion
        glm::vec3 posNWU = Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(chassisTransform->position);
        glm::quat rotNWU = glm::quat(Schema::RobotSchemaLoader::ConvertEngineQuatToNWU(glm::dquat(chassisTransform->rotation)));

        std::shared_ptr<BatteryBus> bus;
        if (chassisComp->batteryEntity != invalidEntity)
        {
            auto* batComp = scene.GetComponent<BatteryComponent>(chassisComp->batteryEntity);
            if (batComp)
            {
                bus = batComp->bus;
            }
        }

        // Plant position is the composite CG (as ResetPose and the
        // per-step Jolt ingestion both assume), not the chassis
        // origin. Seeding it with the origin left plant height one
        // CG-offset (~0.16 m) below the ingested CG height.
        if (auto* compMass = scene.GetComponent<Mechanisms::Components::CompositeMassComponent>(chassisEntity))
        {
            posNWU += glm::mat3_cast(rotNWU) * compMass->compositeCenterOfMassNWU;
        }

        chassisComp->drivetrainModel = std::make_shared<SwerveDrivetrainModel>(config, bus);
        chassisComp->drivetrainModel->GetChassisState().position = posNWU;
        chassisComp->drivetrainModel->GetChassisState().orientation = rotNWU;

        if (defaultProbe && chassisRb)
        {
            defaultProbe->SetIgnoredBody(chassisRb->bodyID);
            lastIgnoredBodyID_ = chassisRb->bodyID;
        }

        hasAnyModuleEntities_ = false;
        for (uint32_t i = 0; i < 4; ++i)
        {
            if (chassisComp->moduleEntities[i] != invalidEntity)
            {
                hasAnyModuleEntities_ = true;
                break;
            }
        }
        moduleEntitiesChecked_ = true;

        isInitialized = true;
    }

    void SwerveDriveSystem::FixedUpdate(double dt)
    {
        FixedUpdate(dt, -1.0);
    }

    void SwerveDriveSystem::FixedUpdate(double dt, double physicsDt)
    {
        SIM_PROFILE_SCOPE("SwerveDriveSystem::FixedUpdate");

        if (!isInitialized)
        {
            InitializeModel();
        }

        Entity chassisEntity = ResolveChassisEntity();
        if (chassisEntity == invalidEntity)
        {
            return;
        }
        auto* chassis = scene.GetComponent<SwerveChassisComponent>(chassisEntity);
        auto* chassisTransform = scene.GetComponent<TransformComponent>(chassisEntity);
        auto* chassisRb = scene.GetComponent<RigidBodyComponent>(chassisEntity);

        if (!chassis || !chassisTransform || !chassisRb || !chassis->drivetrainModel || !activeTerrainProvider)
        {
            return;
        }

        auto* compMass = scene.GetComponent<Mechanisms::Components::CompositeMassComponent>(chassisEntity);
        const bool willStepJolt = (physicsDt < 0.0) || (physicsDt > 0.0);
        const bool refreshTerrainProbe = !awaitingJoltStep;

        // 1. Ingest post-Jolt state ONCE per Jolt step and restore velocity offset: V = v_Jolt + Delta.
        // Across 1 kHz substeps while Jolt has not stepped yet (awaitingJoltStep == true),
        // let the analytic plant integrate continuously without resetting to Jolt's stale pose.
        if (!awaitingJoltStep)
        {
            if (joltContext && joltContext->IsInitialized() && chassisRb && !chassisRb->bodyID.IsInvalid())
            {
                if (defaultProbe && chassisRb->bodyID != lastIgnoredBodyID_)
                {
                    defaultProbe->SetIgnoredBody(chassisRb->bodyID);
                    lastIgnoredBodyID_ = chassisRb->bodyID;
                }

                glm::vec3 posEngine{ 0.0f };
                glm::quat rotEngineQuat{ 1.0f, 0.0f, 0.0f, 0.0f };
                glm::vec3 linVelEngine{ 0.0f };
                glm::vec3 angVelEngine{ 0.0f };
                glm::vec3 bodyComEngine = chassisRb->centerOfMassOffset;

                if (chassisRb->motionType == BodyMotionType::Kinematic ||
                    chassisRb->motionType == BodyMotionType::Static)
                {
                    auto* wt = scene.GetComponent<WorldTransformComponent>(chassisEntity);
                    posEngine = wt ? wt->worldPosition : chassisTransform->position;
                    rotEngineQuat = wt ? wt->worldRotation : chassisTransform->rotation;
                    linVelEngine = chassisRb->linearVelocity;
                    angVelEngine = chassisRb->angularVelocity;
                }
                else
                {
                    const JPH::Body* body = joltContext->GetPhysicsSystem().GetBodyLockInterfaceNoLock().TryGetBody(chassisRb->bodyID);
                    if (body && body->IsInBroadPhase())
                    {
                        const JPH::RVec3 jp = body->GetPosition();
                        const JPH::Quat jq = body->GetRotation();
                        const JPH::Vec3 jv = body->GetLinearVelocity();
                        const JPH::Vec3 ja = body->GetAngularVelocity();
                        const JPH::Vec3 jCom = body->GetShape()->GetCenterOfMass();
                        posEngine = glm::vec3(
                            static_cast<float>(jp.GetX()),
                            static_cast<float>(jp.GetY()),
                            static_cast<float>(jp.GetZ()));
                        rotEngineQuat = glm::quat(jq.GetW(), jq.GetX(), jq.GetY(), jq.GetZ());
                        linVelEngine = glm::vec3(jv.GetX(), jv.GetY(), jv.GetZ());
                        angVelEngine = glm::vec3(ja.GetX(), ja.GetY(), ja.GetZ());
                        bodyComEngine = glm::vec3(jCom.GetX(), jCom.GetY(), jCom.GetZ());
                    }
                    else
                    {
                        auto* wt = scene.GetComponent<WorldTransformComponent>(chassisEntity);
                        posEngine = wt ? wt->worldPosition : chassisTransform->position;
                        rotEngineQuat = wt ? wt->worldRotation : chassisTransform->rotation;
                    }
                }
                glm::dquat rotEngine(rotEngineQuat.w, rotEngineQuat.x, rotEngineQuat.y, rotEngineQuat.z);

                glm::vec3 posNWU = Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(posEngine);
                glm::quat rotNWU = glm::quat(Schema::RobotSchemaLoader::ConvertEngineQuatToNWU(rotEngine));
                glm::vec3 linVelNWU = Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(linVelEngine);
                glm::vec3 angVelNWU = Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(angVelEngine);

                // Reference-point consistency: Jolt GetPosition is the body
                // origin, GetLinearVelocity is the velocity of the Jolt body's
                // own COM, and the plant state is the composite CG. Convert
                // all three to the composite CG before handing to the plant;
                // treating them as one point makes pure rotation integrate
                // about the wrong center and drift in translation.
                const glm::vec3 compositeCgNWU = compMass
                    ? compMass->compositeCenterOfMassNWU : glm::vec3(0.0f);
                const glm::vec3 bodyComNWU = Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(
                    bodyComEngine);
                const glm::mat3 rotMatNWU = glm::mat3_cast(rotNWU);
                posNWU += rotMatNWU * compositeCgNWU;
                linVelNWU += glm::cross(angVelNWU,
                    rotMatNWU * (compositeCgNWU - bodyComNWU));

                // Collision-aware midpoint delta restoration:
                // In free motion, Jolt preserves lastWrittenMid*VelNWU and adding
                // velocityDelta restores exact midpoint integration accuracy.
                // When a Jolt contact/impact altered the body's velocity (imp != 0),
                // strip any component of velocityDelta that pushes back against the
                // collision impulse so stale pre-collision momentum does not leak
                // into walls, obstacles, or other robots.
                if (hasWrittenMidVel)
                {
                    const glm::vec3 impLin = linVelNWU - lastWrittenMidLinVelNWU;
                    const float impLinSq = glm::dot(impLin, impLin);
                    if (impLinSq > 1e-8f)
                    {
                        const glm::vec3 nImp = impLin / std::sqrt(impLinSq);
                        const float opposed = glm::dot(velocityDeltaLin, nImp);
                        if (opposed < 0.0f)
                        {
                            velocityDeltaLin -= opposed * nImp;
                        }
                    }

                    const glm::vec3 impAng = angVelNWU - lastWrittenMidAngVelNWU;
                    const float impAngSq = glm::dot(impAng, impAng);
                    if (impAngSq > 1e-8f)
                    {
                        const glm::vec3 nImpAng = impAng / std::sqrt(impAngSq);
                        const float opposedAng = glm::dot(velocityDeltaAng, nImpAng);
                        if (opposedAng < 0.0f)
                        {
                            velocityDeltaAng -= opposedAng * nImpAng;
                        }
                    }
                }

                // Fold in stored delta to maintain continuous momentum across external collisions
                linVelNWU += velocityDeltaLin;
                angVelNWU += velocityDeltaAng;

                chassis->drivetrainModel->ApplyExternalCorrections(posNWU, rotNWU, linVelNWU, angVelNWU);
            }

            const auto& startState = chassis->drivetrainModel->GetChassisState();
            outerStartLinVelNWU = startState.linearVelocity;
            outerStartAngVelNWU = startState.angularVelocity;
            awaitingJoltStep = true;
        }

        // 2. Advance 6-DOF swerve plant at unified 1 kHz rate
        const uint32_t subSteps = std::max<uint32_t>(1, static_cast<uint32_t>(std::lround(dt * 1000.0)));
        chassis->drivetrainModel->Step(dt, currentInputs, *activeTerrainProvider, subSteps, refreshTerrainProbe);

        // 3 & 4. Compute outer-step midpoint velocity handoff and write to Jolt right before Jolt steps
        if (willStepJolt)
        {
            const auto& finalState = chassis->drivetrainModel->GetChassisState();
            const glm::vec3 midLinVelNWU = 0.5f * (outerStartLinVelNWU + finalState.linearVelocity);
            const glm::vec3 midAngVelNWU = 0.5f * (outerStartAngVelNWU + finalState.angularVelocity);

            velocityDeltaLin = finalState.linearVelocity - midLinVelNWU;
            velocityDeltaAng = finalState.angularVelocity - midAngVelNWU;

            if (joltContext && joltContext->IsInitialized() && chassisRb && !chassisRb->bodyID.IsInvalid())
            {
                JPH::BodyInterface& bodyInterface = joltContext->GetPhysicsSystem().GetBodyInterfaceNoLock();

                // Plant midpoint velocity is at the composite CG; Jolt
                // SetLinearAndAngularVelocity expects the Jolt body COM
                // velocity. Convert between the two reference points using
                // the live Jolt shape COM.
                glm::vec3 bodyComEngine = chassisRb->centerOfMassOffset;
                if (const JPH::Body* body = joltContext->GetPhysicsSystem().GetBodyLockInterfaceNoLock().TryGetBody(chassisRb->bodyID))
                {
                    const JPH::Vec3 jCom = body->GetShape()->GetCenterOfMass();
                    bodyComEngine = glm::vec3(jCom.GetX(), jCom.GetY(), jCom.GetZ());
                }
                const glm::vec3 compositeCgNWU = compMass
                    ? compMass->compositeCenterOfMassNWU : glm::vec3(0.0f);
                const glm::vec3 bodyComNWU = Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(
                    bodyComEngine);
                const glm::mat3 rotMatNWU = glm::mat3_cast(finalState.orientation);
                const glm::vec3 bodyComVelNWU = midLinVelNWU - glm::cross(midAngVelNWU,
                    rotMatNWU * (compositeCgNWU - bodyComNWU));

                // Convert NWU -> Jolt Engine
                glm::vec3 midLinVelEng = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(bodyComVelNWU);
                glm::vec3 midAngVelEng = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(midAngVelNWU);

                if (std::isfinite(midLinVelEng.x) && std::isfinite(midLinVelEng.y) && std::isfinite(midLinVelEng.z) &&
                    std::isfinite(midAngVelEng.x) && std::isfinite(midAngVelEng.y) && std::isfinite(midAngVelEng.z))
                {
                    JPH::Vec3 joltLin(midLinVelEng.x, midLinVelEng.y, midLinVelEng.z);
                    JPH::Vec3 joltAng(midAngVelEng.x, midAngVelEng.y, midAngVelEng.z);
                    bodyInterface.SetLinearAndAngularVelocity(chassisRb->bodyID, joltLin, joltAng);
                    lastWrittenMidLinVelNWU = midLinVelNWU;
                    lastWrittenMidAngVelNWU = midAngVelNWU;
                    hasWrittenMidVel = true;
                }
                else
                {
                    SIM_LOG_ERROR("SwerveDriveSystem: Non-finite velocity encountered in midpoint integration!");
                }
            }

            awaitingJoltStep = false;
        }

        // 5. Populate feedback telemetry
        chassis->drivetrainModel->PopulateOutputs(currentOutputs);


        // Synchronize module telemetry
        if (!moduleEntitiesChecked_)
        {
            hasAnyModuleEntities_ = false;
            for (uint32_t i = 0; i < 4; ++i)
            {
                if (chassis->moduleEntities[i] != invalidEntity)
                {
                    hasAnyModuleEntities_ = true;
                    break;
                }
            }
            moduleEntitiesChecked_ = true;
        }
        if (hasAnyModuleEntities_)
        {
            for (uint32_t i = 0; i < 4; ++i)
            {
                if (chassis->moduleEntities[i] != invalidEntity)
                {
                    auto* mod = scene.GetComponent<SwerveModuleComponent>(chassis->moduleEntities[i]);
                    if (mod)
                    {
                        const auto& modState = chassis->drivetrainModel->GetModule(i).GetState();
                        mod->currentSteerAngle = modState.steerAngle;
                        mod->currentSteerVelocity = modState.steerVelocity;
                        mod->unwrappedSteerAngle = modState.unwrappedSteerAngle;
                        mod->currentWheelPosition = modState.wheelPosition;
                        mod->currentWheelVelocity = modState.wheelVelocity;
                        mod->currentLinearVelocity = modState.wheelVelocity * mod->wheelRadius;
                        mod->distanceTraveled = modState.wheelPosition * mod->wheelRadius;
                    }
                }
            }
        }
    }

    void SwerveDriveSystem::RenderUpdate()
    {
        SIM_PROFILE_SCOPE("SwerveDriveSystem::RenderUpdate");

        Entity chassisEntity = ResolveChassisEntity();
        if (chassisEntity == invalidEntity)
        {
            return;
        }
        auto* chassis = scene.GetComponent<SwerveChassisComponent>(chassisEntity);
        auto* chassisT = scene.GetComponent<TransformComponent>(chassisEntity);
        if (!chassis || !chassisT || !chassis->drivetrainModel)
        {
            return;
        }

        glm::vec3 chassisPos = chassisT->position;
        glm::quat chassisRot = chassisT->rotation;

        for (uint32_t i = 0; i < 4; ++i)
        {
            if (chassis->moduleEntities[i] == invalidEntity)
            {
                continue;
            }

            auto* mod = scene.GetComponent<SwerveModuleComponent>(chassis->moduleEntities[i]);
            if (!mod)
            {
                continue;
            }

            const auto& modState = chassis->drivetrainModel->GetModule(i).GetState();

            // Module local offsets in Jolt frame (+X Left, +Y Up, +Z Forward).
            // chassisPos is the base_link origin at ground level (module
            // pos_m Y = 0; FixedUpdate adds the composite CG offset to it
            // to get the plant CG), so the hub sits one wheel radius
            // above the origin, not a chassis half-height below it.
            float halfSteerH = 0.030f;
            float steerH = 0.060f;
            float airGap = 0.010f;
            float wheelR = static_cast<float>(mod->wheelRadius);

            const float hubLocalY = wheelR;
            const float steerLocalY = hubLocalY + wheelR + steerH + airGap - halfSteerH;
            glm::vec3 localSteerOffset(mod->moduleLocation.x, steerLocalY, mod->moduleLocation.y);
            glm::vec3 localWheelOffset(mod->moduleLocation.x, hubLocalY, mod->moduleLocation.y);

            glm::vec3 worldSteerPos = chassisPos + chassisRot * localSteerOffset;
            // NWU steer CCW+ is rotation about engine -Y.
            glm::quat localSteerRot = glm::angleAxis(static_cast<float>(-modState.steerAngle), glm::vec3(0.0f, 1.0f, 0.0f));
            glm::quat worldSteerRot = chassisRot * localSteerRot;

            glm::vec3 worldWheelPos = chassisPos + chassisRot * localWheelOffset;
            glm::quat localWheelRot = localSteerRot * glm::angleAxis(static_cast<float>(-modState.wheelPosition), glm::vec3(1.0f, 0.0f, 0.0f));
            glm::quat worldWheelRot = chassisRot * localWheelRot;

            // 1. Update steer housing visual transform
            if (mod->steerEntity != invalidEntity)
            {
                auto* steerT = scene.GetComponent<TransformComponent>(mod->steerEntity);
                auto* steerWt = scene.GetComponent<WorldTransformComponent>(mod->steerEntity);
                if (steerT)
                {
                    steerT->position = worldSteerPos;
                    steerT->rotation = worldSteerRot;
                }
                if (steerWt)
                {
                    steerWt->worldPosition = worldSteerPos;
                    steerWt->worldRotation = worldSteerRot;
                }
            }

            // 2. Update wheel visual transform
            if (mod->wheelEntity != invalidEntity)
            {
                auto* wheelT = scene.GetComponent<TransformComponent>(mod->wheelEntity);
                auto* wheelWt = scene.GetComponent<WorldTransformComponent>(mod->wheelEntity);
                if (wheelT)
                {
                    wheelT->position = worldWheelPos;
                    wheelT->rotation = worldWheelRot;
                }
                if (wheelWt)
                {
                    wheelWt->worldPosition = worldWheelPos;
                    wheelWt->worldRotation = worldWheelRot;
                }
            }
        }
    }
}