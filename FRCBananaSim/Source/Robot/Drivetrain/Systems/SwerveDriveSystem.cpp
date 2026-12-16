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
        // Next ingestion snaps to the (teleported) Jolt pose; the
        // rate clamp below is for continuous contact correction,
        // not for reference/teleport discontinuities. Also covers
        // spawn, where composite CG is not yet computed here.
        poseIngestionPrimed = false;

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

            // Rate-limit ingested vertical / pitch-roll POSITION
            // correction (velocity ingestion above stays full).
            // Driving into a ball pile generates ~10 mm penetration
            // per 5 ms Jolt step; Jolt's position solver resolves it
            // by lifting/pitching the chassis out of the wedge --
            // position correction is not force-limited, so ingesting
            // it wholesale ratchets the robot up the pile until the
            // wheels unload (beached at 30-40 deg). Real height/tilt
            // change arrives through ingested velocity impulses
            // integrated against gravity/wheel normals; position
            // correction beyond a slow convergence rate is solver
            // teleport, not physics. Clamp rates: vertical 0.05 m/s
            // (gravity alone moves the chassis 0.5*g*dt^2 = 0.12 mm
            // per Jolt step; 0.25 mm/step convergence still settles
            // spawn/bump offsets in well under a second), tilt
            // 0.10 rad/s (~0.03 deg/step, vs ~2 deg/step wedge
            // ratchet). Yaw and horizontal correction are unclamped
            // (wall/bumper positional response must stay crisp), and
            // the Jolt body itself is never teleported -- plant pose
            // simply converges to it at the clamped rate.
            if (!poseIngestionPrimed)
            {
                // First ingestion after Initialize/ResetPose: snap.
                // Plant pose was seeded with composite CG still zero
                // (CompositeMassSystem runs later in the pipeline),
                // so plant height is chassis-origin height while
                // posNWU is CG height. Rate-clamping that gap holds
                // the plant one CG height low; the tire model then
                // sees hub penetration equal to the CG height
                // (~0.2 m at 120 kN/m per wheel) and launches the
                // robot (log: vz 6 m/s, Y to 2.0 m, zero balls).
                // CompositeMassSystem (stage 5) runs before this
                // (stage 6), so CG is valid by now.
                poseIngestionPrimed = true;
            }
            else
            {
                const auto& plantState = chassis->drivetrainModel->GetChassisState();
                const double maxDz = 0.05 * dt;
                posNWU.z = plantState.position.z + static_cast<float>(
                    std::clamp(static_cast<double>(posNWU.z - plantState.position.z),
                               -maxDz, maxDz));
                // World-frame orientation delta, split yaw vs tilt.
                glm::quat qDelta = glm::normalize(
                    rotNWU * glm::inverse(plantState.orientation));
                if (qDelta.w < 0.0f) qDelta = -qDelta;
                const glm::vec3 fwd = qDelta * glm::vec3(1.0f, 0.0f, 0.0f);
                const glm::quat yawDelta = glm::angleAxis(
                    std::atan2(fwd.y, fwd.x), glm::vec3(0.0f, 0.0f, 1.0f));
                glm::quat tiltDelta = glm::normalize(qDelta * glm::inverse(yawDelta));
                if (tiltDelta.w < 0.0f) tiltDelta = -tiltDelta;
                const double tiltAngle = 2.0 * std::acos(
                    std::clamp(static_cast<double>(tiltDelta.w), -1.0, 1.0));
                const double maxTilt = 0.10 * dt;
                if (tiltAngle > maxTilt && tiltAngle > 1e-9)
                {
                    tiltDelta = glm::normalize(glm::slerp(
                        glm::quat(1.0f, 0.0f, 0.0f, 0.0f), tiltDelta,
                        static_cast<float>(maxTilt / tiltAngle)));
                }
                rotNWU = glm::normalize(tiltDelta * yawDelta * plantState.orientation);

                // Cap ingested vertical / tilt VELOCITY delta too.
                // The Jolt chassis has no wheels (support is the
                // plant's terrain probes), so its resting equilibrium
                // on a ball pile is meaningless: wedge contacts under
                // the frame delivered dv_y ~ +0.04 m/s every 5 ms
                // step in Asher's log, cancelling gravity, holding
                // the plant at zero tire penetration and unloading
                // the wheels (normal sum 580 -> 60 N, beached at
                // pitch -15 deg despite 4 V command). A ball-mass
                // impulse on a ~66 kg robot is ~0.007 m/s per ball
                // at 2 m/s closing; 0.01 m/s/step still lets piles
                // slow/hop the robot, gravity/tire springs own the
                // rest. Tilt dang cap likewise (log mean -0.015,
                // spikes -0.29 rad/s/step). Horizontal/yaw full.
                const float maxDvz = 0.01f;
                linVelNWU.z = plantState.linearVelocity.z + std::clamp(
                    linVelNWU.z - plantState.linearVelocity.z, -maxDvz, maxDvz);
                const float maxDangTilt = 0.02f;
                angVelNWU.x = plantState.angularVelocity.x + std::clamp(
                    angVelNWU.x - plantState.angularVelocity.x, -maxDangTilt, maxDangTilt);
                angVelNWU.y = plantState.angularVelocity.y + std::clamp(
                    angVelNWU.y - plantState.angularVelocity.y, -maxDangTilt, maxDangTilt);
            }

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
                // Sync ONLY height/tilt of the Jolt body to the plant
                // before the Jolt step: plant owns height/tilt (wheel
                // terrain probes are the only support; the Jolt body
                // has no wheels), contacts own impulses. Without this
                // the body rests pitched/raised on a ball pile and
                // plant pose converges to it at the clamp rate until
                // wheels unload. Horizontal position and yaw stay
                // Jolt-authoritative: syncing them too (60473ad)
                // double-integrated translation -- plant Step advances
                // pose by v*dt, sync teleported the body there, Jolt
                // integrated v*dt again, ingestion read the extra
                // displacement back as plant pose -- so the robot ran
                // up to ~2x commanded speed, and the teleport dragged
                // the compound through balls with no swept contact
                // (log: balls_inside 73, chassis dv spikes 2.8 m/s,
                // 3.0 m/s at ~0 V after pile ejection). CG reference
                // is the primed composite CG, origin = CG - R*cg.
                //
                // Velocity-consistent, capped -- NOT a teleport.
                // Teleporting height/tilt (f13e396) recreated the
                // wedge penetration the Jolt solver had just resolved
                // by lifting/pitching the body out of the pile
                // (5-10 mm per 5 ms step at pile speeds); the solver
                // then ejected the light trapped balls at pen/dt =
                // 1.4-2.8 m/s ("balls go flying outside the robot",
                // harness-reproduced). Instead add a capped sync
                // velocity to the prescribed midpoint velocity
                // (MoveKinematic equivalent for height/tilt): the
                // body converges to plant height/tilt through the
                // solver, balls see an honest surface velocity of at
                // most 0.30 m/s vertical / 0.60 rad/s tilt (~0.27 m/s
                // at the frame edge), and ejection is bounded by
                // (1+restitution) x that. Ingestion caps above keep
                // the sync velocity out of the plant state.
                glm::vec3 syncVelNWU(0.0f);
                glm::vec3 syncAngVelNWU(0.0f);
                if (poseIngestionPrimed && dt > 1e-9)
                {
                    const glm::vec3 plantOriginNWU = finalState.position -
                        rotMatNWU * compositeCgNWU;
                    const JPH::RVec3 joltOriginEng =
                        bodyInterface.GetPosition(chassisRb->bodyID);
                    const JPH::Quat joltRotEng =
                        bodyInterface.GetRotation(chassisRb->bodyID);
                    const glm::vec3 joltOriginNWU =
                        Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(
                            glm::vec3(static_cast<float>(joltOriginEng.GetX()),
                                      static_cast<float>(joltOriginEng.GetY()),
                                      static_cast<float>(joltOriginEng.GetZ())));
                    const glm::quat joltRotNWU = glm::quat(
                        Schema::RobotSchemaLoader::ConvertEngineQuatToNWU(
                            glm::dquat(joltRotEng.GetW(), joltRotEng.GetX(),
                                       joltRotEng.GetY(), joltRotEng.GetZ())));
                    auto yawOf = [](const glm::quat& q)
                    {
                        const glm::vec3 fwd = q * glm::vec3(1.0f, 0.0f, 0.0f);
                        return glm::angleAxis(std::atan2(fwd.y, fwd.x),
                                              glm::vec3(0.0f, 0.0f, 1.0f));
                    };
                    const glm::quat plantTilt = glm::normalize(
                        finalState.orientation *
                        glm::inverse(yawOf(finalState.orientation)));
                    const glm::quat joltTilt = glm::normalize(
                        joltRotNWU * glm::inverse(yawOf(joltRotNWU)));
                    const double heightErr = static_cast<double>(
                        plantOriginNWU.z - joltOriginNWU.z);
                    syncVelNWU.z = static_cast<float>(std::clamp(
                        heightErr / dt, -0.30, 0.30));
                    glm::quat tiltErr = glm::normalize(
                        plantTilt * glm::inverse(joltTilt));
                    if (tiltErr.w < 0.0f) tiltErr = -tiltErr;
                    const double tiltAngle = 2.0 * std::acos(std::clamp(
                        static_cast<double>(tiltErr.w), -1.0, 1.0));
                    const double sinHalf = std::sin(tiltAngle * 0.5);
                    if (tiltAngle > 1e-9 && sinHalf > 1e-9)
                    {
                        const glm::vec3 axis = glm::vec3(
                            tiltErr.x, tiltErr.y, tiltErr.z) /
                            static_cast<float>(sinHalf);
                        syncAngVelNWU = axis * static_cast<float>(
                            std::min(tiltAngle / dt, 0.60));
                    }
                }
                midLinVelEng += Schema::RobotSchemaLoader::
                    ConvertNWUVectorToEngine(syncVelNWU);
                midAngVelEng += Schema::RobotSchemaLoader::
                    ConvertNWUVectorToEngine(syncAngVelNWU);
                JPH::Vec3 joltLin(midLinVelEng.x, midLinVelEng.y, midLinVelEng.z);
                JPH::Vec3 joltAng(midAngVelEng.x, midAngVelEng.y, midAngVelEng.z);
                bodyInterface.SetLinearAndAngularVelocity(chassisRb->bodyID, joltLin, joltAng);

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