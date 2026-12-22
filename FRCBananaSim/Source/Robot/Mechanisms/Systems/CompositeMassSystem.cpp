/**
 * @file CompositeMassSystem.cpp
 * @brief Implementation of composite mass aggregation and Parallel Axis Theorem inertia calculations.
 */

#include "Robot/Mechanisms/Systems/CompositeMassSystem.h"
#include "Robot/LinkFrame.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"

#include <glm/gtc/quaternion.hpp>
#include <Jolt/Physics/Body/AllowedDOFs.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Body/MassProperties.h>
#include <algorithm>

namespace FRCBananaSim::Robot::Mechanisms::Systems
{
    using namespace Components;
    using Physics::Components::RigidBodyComponent;
    using Core::ECS::Components::TransformComponent;
    using Core::ECS::Components::WorldTransformComponent;
    using Core::ECS::Core::invalidEntity;
    using Robot::Schema::RobotSchemaLoader;

    CompositeMassSystem::CompositeMassSystem(Core::ECS::Core::Scene& scene,
        Robot::Drivetrain::Model::SwerveDrivetrainModel* swerveModel,
        Physics::JoltContext* jolt)
        : ISystem(scene),
        swerveModel(swerveModel),
        joltContext(jolt)
    {}

    CompositeMassSystem::~CompositeMassSystem()
    {}

    void CompositeMassSystem::SetSwerveModel(Robot::Drivetrain::Model::SwerveDrivetrainModel* model)
    {
        if (swerveModel != model)
        {
            for (auto& c : assemblyCaches_) c.valid = false;
        }
        swerveModel = model;
    }

    void CompositeMassSystem::RefreshCompCacheIfNeeded()
    {
        const std::size_t count = scene.GetComponentCount<CompositeMassComponent>();
        if (!compCacheDirty_ && count == cachedCompCount_)
        {
            return;
        }
        cachedCompCount_ = count;
        ownedComponents_.clear();
        if (!ownedEntities_.empty())
        {
            for (Core::ECS::Core::Entity entity : ownedEntities_)
            {
                if (scene.GetComponent<CompositeMassComponent>(entity))
                {
                    ownedComponents_.push_back(entity);
                }
            }
        }
        else
        {
            scene.Each<CompositeMassComponent>([&](Core::ECS::Core::Entity entity, CompositeMassComponent&)
            {
                if (IsEntityOwned(entity))
                {
                    ownedComponents_.push_back(entity);
                }
            });
        }
        compCacheDirty_ = false;
    }

    void CompositeMassSystem::FixedUpdate(double dt)
    {
        SIM_PROFILE_SCOPE("CompositeMassSystem::FixedUpdate");

        if (dt <= 1e-7)
        {
            return;
        }

        RefreshCompCacheIfNeeded();

        for (Core::ECS::Core::Entity entity : ownedComponents_)
        {
            if (auto* comp = scene.GetComponent<CompositeMassComponent>(entity))
            {
                UpdateAssembly(*comp);
            }
        }
    }

    void CompositeMassSystem::UpdateAssembly(CompositeMassComponent& comp)
    {
        if (comp.chassisEntity == invalidEntity)
        {
            return;
        }

        auto* chassisRb = scene.GetComponent<RigidBodyComponent>(comp.chassisEntity);
        if (!chassisRb)
        {
            return;
        }

        // Read chassis pose via lock-free Jolt BodyInterface (when Dynamic) or ECS transform.
        glm::vec3 chassisPos{ 0.0f };
        glm::quat chassisRot{ 1.0f, 0.0f, 0.0f, 0.0f };
        const bool joltReady = (joltContext && joltContext->IsInitialized());
        const bool chassisEcsIsTruth =
            chassisRb->motionType == Physics::Components::BodyMotionType::Kinematic ||
            chassisRb->motionType == Physics::Components::BodyMotionType::Static;
        bool gotChassisPose = false;
        if (!chassisEcsIsTruth && joltReady && !chassisRb->bodyID.IsInvalid())
        {
            const JPH::BodyInterface& bi = joltContext->GetPhysicsSystem().GetBodyInterfaceNoLock();
            if (bi.IsAdded(chassisRb->bodyID))
            {
                JPH::RVec3 p = bi.GetPosition(chassisRb->bodyID);
                JPH::Quat q = bi.GetRotation(chassisRb->bodyID);
                chassisPos = glm::vec3(static_cast<float>(p.GetX()), static_cast<float>(p.GetY()), static_cast<float>(p.GetZ()));
                chassisRot = glm::quat(q.GetW(), q.GetX(), q.GetY(), q.GetZ());
                gotChassisPose = true;
            }
        }
        if (!gotChassisPose)
        {
            if (const auto* wt = scene.GetComponent<WorldTransformComponent>(comp.chassisEntity))
            {
                chassisPos = wt->worldPosition;
                chassisRot = wt->worldRotation;
            }
            else if (const auto* tc = scene.GetComponent<TransformComponent>(comp.chassisEntity))
            {
                chassisPos = tc->position;
                chassisRot = tc->rotation;
            }
        }

        const glm::quat chassisRotNorm = glm::normalize(chassisRot);
        const glm::quat chassisRotInvQuat = glm::conjugate(chassisRotNorm);

        // Read Stage 3c ECS poses for Kinematic mechanism links (authoritative at current time t,
        // avoiding the t - dt lag from reading Jolt kinematic bodies prior to PushKinematicTransforms).
        linkPosesScratch_.clear();
        if (linkPosesScratch_.capacity() < comp.mechanismLinks.size())
        {
            linkPosesScratch_.reserve(comp.mechanismLinks.size());
        }

        for (auto linkEntity : comp.mechanismLinks)
        {
            if (linkEntity == invalidEntity)
            {
                continue;
            }

            auto* linkRb = scene.GetComponent<RigidBodyComponent>(linkEntity);
            if (!linkRb)
            {
                continue;
            }

            glm::vec3 linkPos{ 0.0f };
            glm::quat linkRot{ 1.0f, 0.0f, 0.0f, 0.0f };
            const bool linkIsDynamic = (linkRb->motionType == Physics::Components::BodyMotionType::Dynamic);
            bool gotLinkPose = false;
            if (linkIsDynamic && joltReady && !linkRb->bodyID.IsInvalid())
            {
                const JPH::BodyInterface& bi = joltContext->GetPhysicsSystem().GetBodyInterfaceNoLock();
                if (bi.IsAdded(linkRb->bodyID))
                {
                    JPH::RVec3 p = bi.GetPosition(linkRb->bodyID);
                    JPH::Quat q = bi.GetRotation(linkRb->bodyID);
                    linkPos = glm::vec3(static_cast<float>(p.GetX()), static_cast<float>(p.GetY()), static_cast<float>(p.GetZ()));
                    linkRot = glm::quat(q.GetW(), q.GetX(), q.GetY(), q.GetZ());
                    gotLinkPose = true;
                }
            }
            if (!gotLinkPose)
            {
                if (const auto* linkWt = scene.GetComponent<WorldTransformComponent>(linkEntity))
                {
                    linkPos = linkWt->worldPosition;
                    linkRot = linkWt->worldRotation;
                }
                else if (const auto* linkT = scene.GetComponent<TransformComponent>(linkEntity))
                {
                    linkPos = linkT->position;
                    linkRot = linkT->rotation;
                }
            }

            LinkKinPose pose;
            pose.entity = linkEntity;
            pose.mass = static_cast<double>(linkRb->mass);
            pose.relPos = chassisRotInvQuat * (linkPos - chassisPos);
            pose.relRot = glm::normalize(chassisRotInvQuat * glm::normalize(linkRot));
            pose.comOffset = linkRb->centerOfMassOffset;
            pose.localInertia = linkRb->hasCustomInertia ? linkRb->inertiaTensor : glm::mat3(0.05f * static_cast<float>(pose.mass));
            linkPosesScratch_.push_back(pose);
        }

        // Dirty-gate: skip Parallel Axis matrix math and SetMassProperties when no link moved in chassis frame.
        AssemblyRelCache* cache = nullptr;
        for (auto& c : assemblyCaches_)
        {
            if (c.chassisEntity == comp.chassisEntity)
            {
                cache = &c;
                break;
            }
        }
        if (!cache)
        {
            assemblyCaches_.push_back(AssemblyRelCache{});
            cache = &assemblyCaches_.back();
            cache->chassisEntity = comp.chassisEntity;
        }

        const double chassisMassClamped = std::max(static_cast<double>(chassisRb->mass), 0.1);
        const bool joltSyncReady = !joltReady || chassisRb->bodyID.IsInvalid() ||
            (comp.appliedJoltMassKg > 0.0 && cache->chassisBodyID == chassisRb->bodyID);
        if (cache->valid &&
            joltSyncReady &&
            cache->swerveModel == swerveModel &&
            cache->chassisMass == chassisMassClamped &&
            cache->chassisComOffset == chassisRb->centerOfMassOffset &&
            cache->relPositions.size() == linkPosesScratch_.size())
        {
            bool unchanged = true;
            for (size_t i = 0; i < linkPosesScratch_.size(); ++i)
            {
                const glm::vec3 dPos = linkPosesScratch_[i].relPos - cache->relPositions[i];
                const float qDot = std::abs(glm::dot(linkPosesScratch_[i].relRot, cache->relRotations[i]));
                if (linkPosesScratch_[i].mass != cache->linkMasses[i] ||
                    glm::dot(dPos, dPos) > 1e-10f ||
                    qDot < (1.0f - 1e-6f))
                {
                    unchanged = false;
                    break;
                }
            }
            if (unchanged)
            {
                return;
            }
        }

        cache->chassisBodyID = chassisRb->bodyID;
        cache->swerveModel = swerveModel;
        cache->chassisMass = chassisMassClamped;
        cache->chassisComOffset = chassisRb->centerOfMassOffset;
        cache->relPositions.resize(linkPosesScratch_.size());
        cache->relRotations.resize(linkPosesScratch_.size());
        cache->linkMasses.resize(linkPosesScratch_.size());
        for (size_t i = 0; i < linkPosesScratch_.size(); ++i)
        {
            cache->relPositions[i] = linkPosesScratch_[i].relPos;
            cache->relRotations[i] = linkPosesScratch_[i].relRot;
            cache->linkMasses[i] = linkPosesScratch_[i].mass;
        }
        cache->valid = true;

        // 1. Accumulate Total Mass and First Moment of Mass (Center of Mass in Chassis Frame)
        double totalMass = chassisMassClamped;
        glm::dvec3 firstMoment = totalMass * glm::dvec3(chassisRb->centerOfMassOffset);

        contributionsScratch_.clear();
        if (contributionsScratch_.capacity() < linkPosesScratch_.size() + 1)
        {
            contributionsScratch_.reserve(linkPosesScratch_.size() + 1);
        }

        // Add chassis link contribution (link 0)
        LinkContribution chassisContrib;
        chassisContrib.mass = chassisRb->mass;
        chassisContrib.posRelChassis = chassisRb->centerOfMassOffset;
        chassisContrib.rotRelChassis = glm::mat3(1.0f);
        chassisContrib.localInertia = chassisRb->hasCustomInertia ? chassisRb->inertiaTensor : glm::mat3(1.0f);
        contributionsScratch_.push_back(chassisContrib);

        for (const auto& lp : linkPosesScratch_)
        {
            const glm::mat3 relRot = glm::mat3_cast(lp.relRot);
            LinkContribution contrib;
            contrib.mass = lp.mass;
            contrib.posRelChassis = lp.relPos + relRot * lp.comOffset;
            contrib.rotRelChassis = relRot;
            contrib.localInertia = lp.localInertia;

            contributionsScratch_.push_back(contrib);

            totalMass += contrib.mass;
            firstMoment += static_cast<double>(contrib.mass) * glm::dvec3(contrib.posRelChassis);
        }

        glm::vec3 compositeCgEngine = glm::vec3(firstMoment / totalMass);

        // 2. Parallel Axis Theorem: Sum Rotated Link Inertias and Stepping Tensors
        glm::dmat3 compositeInertiaEngine(0.0);

        for (const auto& item : contributionsScratch_)
        {
            // Rotated local inertia about link's own COM
            glm::dmat3 rMat = glm::dmat3(item.rotRelChassis);
            glm::dmat3 iRotated = rMat * glm::dmat3(item.localInertia) * glm::transpose(rMat);

            // Lever arm from composite CG to link COM
            glm::dvec3 d = glm::dvec3(item.posRelChassis - compositeCgEngine);

            // Parallel Axis offset tensor: Delta I = m * (||d||^2 * I_3 - d (x) d)
            double dSq = glm::dot(d, d);
            glm::dmat3 iParallel(
                item.mass * (dSq - d.x * d.x), -item.mass * d.x * d.y, -item.mass * d.x * d.z,
                -item.mass * d.x * d.y, item.mass * (dSq - d.y * d.y), -item.mass * d.y * d.z,
                -item.mass * d.x * d.z, -item.mass * d.y * d.z, item.mass * (dSq - d.z * d.z)
            );

            compositeInertiaEngine += iRotated + iParallel;
        }

        // Store Engine frame results
        comp.totalMassKg = totalMass;
        comp.compositeCenterOfMassEngine = compositeCgEngine;
        comp.compositeInertiaTensorEngine = glm::mat3(compositeInertiaEngine);

        // Convert Engine frame results to WPILib NWU frame for drivetrain solver handoff
        comp.compositeCenterOfMassNWU = RobotSchemaLoader::ConvertEngineVectorToNWU(compositeCgEngine);
        comp.compositeInertiaTensorNWU = glm::mat3(RobotSchemaLoader::ConvertEngineInertiaToNWU(compositeInertiaEngine));

        // 3. Update Swerve Model if registered
        if (swerveModel)
        {
            swerveModel->SetMassProperties(comp.totalMassKg, comp.compositeInertiaTensorNWU, comp.compositeCenterOfMassNWU);
        }

        // 4. Keep the Jolt chassis body momentum-consistent with the
        // plant. The body is created with only the root link's mass and
        // inertia, but contact impulses on it (balls, field, other
        // robots) are ingested into the plant as velocity changes of the
        // whole robot. With root-link-only mass, every ball impulse was
        // amplified by compositeMass/rootMass (and yaw inertia was
        // understated by even more), so balls trapped inside the robot
        // could spin it up far beyond what their momentum allows. Push
        // the composite mass and the composite inertia re-expressed
        // about the body's own shape COM (root link COM offset).
        if (joltContext && joltContext->IsInitialized() &&
            !chassisRb->bodyID.IsInvalid() && comp.totalMassKg > 0.0)
        {
            const glm::dmat3 inertiaAboutBodyCom = InertiaAboutPoint(
                glm::dmat3(comp.compositeInertiaTensorEngine), comp.totalMassKg,
                glm::dvec3(compositeCgEngine),
                glm::dvec3(chassisRb->centerOfMassOffset));
            const glm::mat3 inertiaF(inertiaAboutBodyCom);
            bool changed = std::abs(comp.appliedJoltMassKg - comp.totalMassKg) > 1e-4;
            for (int c = 0; c < 3 && !changed; ++c)
                for (int r = 0; r < 3; ++r)
                    if (std::abs(comp.appliedJoltInertiaEngine[c][r] - inertiaF[c][r]) > 1e-4)
                        changed = true;
            if (changed)
            {
                JPH::BodyLockWrite lock(
                    joltContext->GetPhysicsSystem().GetBodyLockInterface(),
                    chassisRb->bodyID);
                if (lock.Succeeded() &&
                    lock.GetBody().GetMotionType() == JPH::EMotionType::Dynamic)
                {
                    JPH::MassProperties props;
                    props.mMass = static_cast<float>(comp.totalMassKg);
                    JPH::Mat44 inertia = JPH::Mat44::sZero();
                    for (int row = 0; row < 3; ++row)
                        for (int col = 0; col < 3; ++col)
                            inertia(row, col) = inertiaF[col][row];
                    props.mInertia = inertia;
                    lock.GetBody().GetMotionProperties()->SetMassProperties(
                        JPH::EAllowedDOFs::All, props);
                    comp.appliedJoltMassKg = comp.totalMassKg;
                    comp.appliedJoltInertiaEngine = inertiaF;
                }
            }
        }
    }
}