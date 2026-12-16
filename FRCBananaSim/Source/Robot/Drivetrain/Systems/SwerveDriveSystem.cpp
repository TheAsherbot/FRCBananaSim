/**
 * @file SwerveDriveSystem.cpp
 * @brief Implementation of the 6-DOF swerve drivetrain simulation system adapter.
 */

#include "Robot/Drivetrain/Systems/SwerveDriveSystem.h"
#include "Robot/LinkFrame.h"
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
#include <Jolt/Physics/Body/BodyInterface.h>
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
        currentInputs = inputs;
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

        if (!chassisComp || !chassisTransform || !chassisRb || chassisComp->drivetrainModel)
        {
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

        chassisComp->drivetrainModel = std::make_shared<SwerveDrivetrainModel>(config, bus);
        chassisComp->drivetrainModel->GetChassisState().position = posNWU;
        chassisComp->drivetrainModel->GetChassisState().orientation = rotNWU;

        if (defaultProbe && chassisRb)
        {
            defaultProbe->SetIgnoredBody(chassisRb->bodyID);
        }

        isInitialized = true;
    }

    void SwerveDriveSystem::FixedUpdate(double dt)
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
        auto* collider = scene.GetComponent<ColliderComponent>(chassisEntity);

        // 1. Ingest post-Jolt state and restore velocity offset: V = v_Jolt + Delta
        if (joltContext && joltContext->IsInitialized() && chassisRb && !chassisRb->bodyID.IsInvalid())
        {
            JPH::BodyInterface& bodyInterface = joltContext->GetBodyInterface();

            if (defaultProbe)
            {
                defaultProbe->SetIgnoredBody(chassisRb->bodyID);
            }

            LinkTransform linkPose = LinkFrame::GetWorld(scene, chassisEntity, joltContext);
            glm::vec3 posEngine = linkPose.position;
            glm::dquat rotEngine(linkPose.rotation.w, linkPose.rotation.x, linkPose.rotation.y, linkPose.rotation.z);
            glm::vec3 linVelEngine = linkPose.linearVelocity;
            glm::vec3 angVelEngine = linkPose.angularVelocity;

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
                chassisRb->centerOfMassOffset);
            const glm::mat3 rotMatNWU = glm::mat3_cast(rotNWU);
            posNWU += rotMatNWU * compositeCgNWU;
            linVelNWU += glm::cross(angVelNWU,
                rotMatNWU * (compositeCgNWU - bodyComNWU));

            // Fold in stored delta to maintain continuous momentum across external collisions
            linVelNWU += velocityDeltaLin;
            angVelNWU += velocityDeltaAng;

            // Pose authority split: the plant owns ride height and
            // pitch/roll (wheel terrain probes + gravity + tire normal
            // springs integrate them), Jolt owns horizontal/yaw position
            // correction and all contact velocity impulses. Ingesting
            // Jolt's vertical/pitch position correction let light game
            // pieces wedge under the intake/frame and ratchet the
            // chassis up/pitched a penetration-depth at a time: the
            // velocity-prescribed chassis generates penetration driving
            // into a ball pile, Jolt's position solver (not a force
            // limit) lifts/pitches the 66 kg chassis out of it, the
            // plant ingests that pose, wheels unload, drive dies --
            // beached on balls at 30-40 degrees. Height/tilt now only
            // change through plant integration of ingested velocity
            // impulses against gravity and wheel normals, so a ball
            // pile can slow/stop/hop the robot but cannot teleport it
            // up the wedge. Terrain height/pitch still arrive through
            // the per-wheel terrain probes in the plant step.
            const auto& plantState = chassis->drivetrainModel->GetChassisState();
            posNWU.z = plantState.position.z;
            auto yawOf = [](const glm::quat& q) {
                const glm::vec3 fwd = q * glm::vec3(1.0f, 0.0f, 0.0f);
                return std::atan2(fwd.y, fwd.x);
            };
            const glm::quat yawJolt = glm::angleAxis(yawOf(rotNWU), glm::vec3(0.0f, 0.0f, 1.0f));
            const glm::quat yawPlant = glm::angleAxis(yawOf(plantState.orientation), glm::vec3(0.0f, 0.0f, 1.0f));
            const glm::quat tiltPlant = glm::inverse(yawPlant) * plantState.orientation;
            rotNWU = glm::normalize(yawJolt * tiltPlant);

            chassis->drivetrainModel->ApplyExternalCorrections(posNWU, rotNWU, linVelNWU, angVelNWU);
        }

        // 2. Advance 6-DOF swerve plant at unified 1 kHz rate
        const uint32_t subSteps = std::max<uint32_t>(1, static_cast<uint32_t>(std::lround(dt * 1000.0)));
        chassis->drivetrainModel->Step(dt, currentInputs, *activeTerrainProvider, subSteps);

        // 3. Compute midpoint velocity handoff for symplectic integration in Jolt: V_bar = (V + V') / 2
        glm::vec3 midLinVelNWU{ 0.0f };
        glm::vec3 midAngVelNWU{ 0.0f };
        chassis->drivetrainModel->GetMidpointVelocities(midLinVelNWU, midAngVelNWU);

        const auto& finalState = chassis->drivetrainModel->GetChassisState();
        velocityDeltaLin = finalState.linearVelocity - midLinVelNWU;
        velocityDeltaAng = finalState.angularVelocity - midAngVelNWU;

        // 4. Write midpoint velocities to Jolt rigid body with strict finiteness validation
        if (joltContext && joltContext->IsInitialized() && chassisRb && !chassisRb->bodyID.IsInvalid())
        {
            JPH::BodyInterface& bodyInterface = joltContext->GetBodyInterface();

            // Plant midpoint velocity is at the composite CG; Jolt
            // SetLinearAndAngularVelocity expects the Jolt body COM
            // velocity. Convert between the two reference points.
            const glm::vec3 compositeCgNWU = compMass
                ? compMass->compositeCenterOfMassNWU : glm::vec3(0.0f);
            const glm::vec3 bodyComNWU = Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(
                chassisRb->centerOfMassOffset);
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

                // Keep the Jolt body at the plant pose (see pose
                // authority split at ingestion): contact geometry must
                // sit at plant ride height/tilt, not at wherever the
                // last Jolt position correction left it, or balls keep
                // contacting a sunken/pitched ghost of the robot and
                // the rendered chassis sits lower than the plant.
                // Plant position is the composite CG; body origin is
                // CG - R * compositeCg.
                const glm::vec3 originNWU = finalState.position -
                    (rotMatNWU * compositeCgNWU);
                const glm::vec3 originEng =
                    Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(originNWU);
                const glm::dquat rotEngD = Schema::RobotSchemaLoader::ConvertNWUQuatToEngine(
                    glm::dquat(finalState.orientation.w, finalState.orientation.x,
                               finalState.orientation.y, finalState.orientation.z));
                const glm::quat rotEng = glm::normalize(glm::quat(rotEngD));
                bodyInterface.SetPositionAndRotation(chassisRb->bodyID,
                    JPH::RVec3(originEng.x, originEng.y, originEng.z),
                    JPH::Quat(rotEng.x, rotEng.y, rotEng.z, rotEng.w),
                    JPH::EActivation::Activate);
            }
            else
            {
                SIM_LOG_ERROR("SwerveDriveSystem: Non-finite velocity encountered in midpoint integration!");
            }
        }

        // 5. Populate feedback telemetry
        chassis->drivetrainModel->PopulateOutputs(currentOutputs);


        // Synchronize module telemetry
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