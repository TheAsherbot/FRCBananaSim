/**
 * @file PhysicsSystem.cpp
 * @brief Implementation of the Jolt-backed physics simulation system with compound colliders, decoupled CoM, and inertia overrides.
 */

#include "Physics/Systems/PhysicsSystem.h"
#include "Physics/JoltContext.h"
#include "Physics/PhysicsConfig.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Utils/Log.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyLockInterface.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>

namespace FRCBananaSim::Physics::Systems
{
    using namespace Components;
    using Core::ECS::Components::TransformComponent;
    using Core::ECS::Components::WorldTransformComponent;

    namespace
    {
        /**
         * @brief Helper to allocate a primitive or convex hull Jolt shape settings object with sub-shape role user data.
         */
        JPH::RefConst<JPH::ShapeSettings> CreatePrimitiveShapeSettings(
            ColliderShape shape,
            const glm::vec3& boxHalfExtents,
            float radius,
            float halfHeight,
            const std::vector<glm::vec3>& hullPoints,
            uint32_t roleFlags)
        {
            JPH::Ref<JPH::ShapeSettings> settings;
            switch (shape)
            {
            case ColliderShape::Box:
                settings = new JPH::BoxShapeSettings(JPH::Vec3(boxHalfExtents.x, boxHalfExtents.y, boxHalfExtents.z));
                break;
            case ColliderShape::Sphere:
                settings = new JPH::SphereShapeSettings(radius);
                break;
            case ColliderShape::Cylinder:
                settings = new JPH::CylinderShapeSettings(halfHeight, radius);
                break;
            case ColliderShape::Capsule:
                settings = new JPH::CapsuleShapeSettings(halfHeight, radius);
                break;
            case ColliderShape::ConvexHull:
            {
                if (hullPoints.empty())
                {
                    settings = new JPH::BoxShapeSettings(JPH::Vec3(boxHalfExtents.x, boxHalfExtents.y, boxHalfExtents.z));
                }
                else
                {
                    JPH::Array<JPH::Vec3> points;
                    points.reserve(hullPoints.size());
                    for (const auto& pt : hullPoints)
                    {
                        points.push_back(JPH::Vec3(pt.x, pt.y, pt.z));
                    }
                    settings = new JPH::ConvexHullShapeSettings(points.data(), static_cast<int>(points.size()), JPH::cDefaultConvexRadius);
                }
                break;
            }
            default:
                settings = new JPH::BoxShapeSettings(JPH::Vec3(boxHalfExtents.x, boxHalfExtents.y, boxHalfExtents.z));
                break;
            }

            if (settings)
            {
                settings->mUserData = PackSubShapeUserData(roleFlags);
            }
            return settings;
        }

        /**
         * @brief Adds an analytic arced ramp discretized into N smooth tangential boxes to a Jolt compound shape.
         */
        void AddArcRampToCompound(
            JPH::Ref<JPH::StaticCompoundShapeSettings>& compoundSettings,
            float radius,
            float sweepAngleDeg,
            float startAngleDeg,
            float width,
            float thickness,
            const glm::vec3& inAxis,
            const glm::vec3& localOffset,
            const glm::quat& localRotation,
            uint32_t roleFlags,
            int numSegments = 16)
        {
            if (radius <= 1e-4f || sweepAngleDeg <= 1e-4f || width <= 1e-4f)
            {
                return;
            }

            int N = std::max(8, std::min(32, numSegments));
            float sweepRad = glm::radians(sweepAngleDeg);
            float startRad = glm::radians(startAngleDeg);
            float stepRad = sweepRad / static_cast<float>(N);

            glm::vec3 axis = glm::length(inAxis) > 1e-5f ? glm::normalize(inAxis) : glm::vec3(0.0f, 1.0f, 0.0f);

            // Construct orthonormal vectors u, v perpendicular to axis
            glm::vec3 ref = (std::abs(axis.x) < 0.9f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 u = glm::normalize(ref - glm::dot(ref, axis) * axis);
            glm::vec3 v = glm::cross(axis, u);

            float midRadius = radius + thickness * 0.5f;
            float chordHalf = (midRadius + thickness * 0.5f) * std::tan(stepRad * 0.5f) * 1.02f;
            float halfWidth = width * 0.5f;
            float halfThick = thickness * 0.5f;

            for (int k = 0; k < N; ++k)
            {
                float theta = startRad + (static_cast<float>(k) + 0.5f) * stepRad;
                glm::vec3 r_k = std::cos(theta) * u + std::sin(theta) * v;
                glm::vec3 t_k = -std::sin(theta) * u + std::cos(theta) * v;

                glm::vec3 p_local = midRadius * r_k;

                // Segment rotation matrix with columns [t_k, axis, r_k]
                glm::mat3 rotMat(t_k, axis, r_k);
                glm::quat q_seg = glm::quat_cast(rotMat);

                glm::vec3 finalPos = localOffset + (localRotation * p_local);
                glm::quat finalRot = localRotation * q_seg;

                const uint64_t packedUserData = PackSubShapeUserData(roleFlags | ColliderRoleFlags::AnalyticArcRamp);
                auto segSettings = new JPH::BoxShapeSettings(JPH::Vec3(chordHalf, halfWidth, halfThick));
                segSettings->mUserData = packedUserData;

                compoundSettings->AddShape(
                    JPH::Vec3(finalPos.x, finalPos.y, finalPos.z),
                    JPH::Quat(finalRot.x, finalRot.y, finalRot.z, finalRot.w),
                    segSettings,
                    static_cast<uint32_t>(packedUserData));
            }
        }
    }

    PhysicsSystem::PhysicsSystem(Core::ECS::Core::Scene& scene, JoltContext& context)
        : ISystem(scene),
        joltContext(context)
    {
        // Allocate collision group filter table with 256 sub-groups to accommodate complex multi-link assemblies
        constexpr uint32_t kNumSubGroups = 256;
        groupFilterTable = new JPH::GroupFilterTable(kNumSubGroups);

        // Disable internal collisions between sub-groups of the same group
        for (uint32_t i = 0; i < kNumSubGroups; ++i)
        {
            for (uint32_t j = i + 1; j < kNumSubGroups; ++j)
            {
                groupFilterTable->DisableCollision(i, j);
            }
        }
    }

    PhysicsSystem::~PhysicsSystem()
    {
        if (joltContext.IsInitialized() && joltContext.GetPhysicsSystemPtr() != nullptr)
        {
            const auto& lockInterface = joltContext.GetPhysicsSystem().GetBodyLockInterfaceNoLock();
            JPH::BodyInterface& bodyInterface = joltContext.GetBodyInterface();
            for (const auto& created : createdBodies)
            {
                const auto entity = created.entity;
                const auto bodyID = created.bodyID;
                // Bodies belonging to entities that are still alive (e.g. the
                // ground, created by whichever PhysicsSystem stepped first)
                // must survive this system: destroying them leaves the entity
                // marked isCreated with a dead body that is never recreated.
                if (scene.IsEntityValid(entity) &&
                    scene.GetEntityGeneration(entity) == created.generation)
                {
                    const auto* rigidBody = scene.GetComponent<RigidBodyComponent>(entity);
                    if (rigidBody && rigidBody->isCreated && rigidBody->bodyID == bodyID)
                    {
                        continue;
                    }
                }
                if (!bodyID.IsInvalid())
                {
                    if (lockInterface.TryGetBody(bodyID) != nullptr)
                    {
                        if (bodyInterface.IsAdded(bodyID))
                        {
                            bodyInterface.RemoveBody(bodyID);
                        }
                        bodyInterface.DestroyBody(bodyID);
                    }
                }
            }
        }
        createdBodies.clear();
    }

    JPH::GroupFilterTable* PhysicsSystem::GetGroupFilterTable() const
    {

        return groupFilterTable.GetPtr();
    }

    void PhysicsSystem::FixedUpdate(double dt)
    {
        SIM_PROFILE_SCOPE("PhysicsSystem::FixedUpdate");

        if (!joltContext.IsInitialized())
        {
            return;
        }

        // 1. Instantiate physics bodies for any newly added RigidBody components
        CreatePendingBodies();

        // 2. Push transforms from ECS into Jolt kinematic bodies
        PushKinematicTransforms();

        // 3. Step the physical world
        joltContext.Step(static_cast<float>(dt));

        // 4. Synchronize simulated poses back to ECS transforms
        PullSimulatedTransforms();
    }

    void PhysicsSystem::DestroyBody(Core::ECS::Core::Entity entity)
    {
        auto* rigidBody = scene.GetComponent<RigidBodyComponent>(entity);
        if (!rigidBody || !rigidBody->isCreated || rigidBody->bodyID.IsInvalid())
        {
            return;
        }

        JPH::BodyID id = rigidBody->bodyID;
        if (joltContext.IsInitialized())
        {
            if (joltContext.GetPhysicsSystem().GetBodyLockInterfaceNoLock().TryGetBody(id) != nullptr)
            {
                JPH::BodyInterface& bodyInterface = joltContext.GetBodyInterface();
                if (bodyInterface.IsAdded(id))
                {
                    bodyInterface.RemoveBody(id);
                }
                bodyInterface.DestroyBody(id);
            }
        }

        auto it = std::find_if(createdBodies.begin(), createdBodies.end(),
            [id](const auto& entry) { return entry.bodyID == id; });
        if (it != createdBodies.end())
        {
            createdBodies.erase(it);
        }

        rigidBody->isCreated = false;
        rigidBody->bodyID = JPH::BodyID();
    }

    void PhysicsSystem::CreatePendingBodies()
    {
        JPH::BodyInterface& bodyInterface = joltContext.GetBodyInterface();
        auto entities = scene.Query<RigidBodyComponent, TransformComponent>();

        for (auto entity : entities)
        {
            if (ownershipRegistered && !ownedEntities.contains(entity) && !externalEntities.contains(entity)) continue;
            auto* rigidBody = scene.GetComponent<RigidBodyComponent>(entity);
            if (!rigidBody || rigidBody->isCreated)
            {
                continue;
            }

            auto* transform = scene.GetComponent<TransformComponent>(entity);
            auto* collider = scene.GetComponent<ColliderComponent>(entity);

            // Create collision shape
            JPH::RefConst<JPH::Shape> shape;

            if (collider)
            {
                bool hasArcRamp = (collider->shape == ColliderShape::ArcRamp);
                for (const auto& sub : collider->subColliders)
                {
                    if (sub.shape == ColliderShape::ArcRamp) hasArcRamp = true;
                }

                if (collider->IsCompound() || hasArcRamp)
                {
                    JPH::Ref<JPH::StaticCompoundShapeSettings> compoundSettings = new JPH::StaticCompoundShapeSettings();

                    const uint32_t primaryFlags = collider->GetEffectiveRoleFlags();
                    if (collider->shape == ColliderShape::ArcRamp)
                    {
                        AddArcRampToCompound(compoundSettings,
                            collider->arcRadius, collider->arcSweepAngleDeg, collider->arcStartAngleDeg,
                            collider->arcWidth, collider->arcThickness, collider->arcAxis,
                            collider->localOffset, collider->localRotation, primaryFlags);
                    }
                    else
                    {
                        auto primarySettings = CreatePrimitiveShapeSettings(
                            collider->shape, collider->boxHalfExtents, collider->radius, collider->halfHeight, collider->hullPoints, primaryFlags);
                        compoundSettings->AddShape(
                            JPH::Vec3(collider->localOffset.x, collider->localOffset.y, collider->localOffset.z),
                            JPH::Quat(collider->localRotation.x, collider->localRotation.y, collider->localRotation.z, collider->localRotation.w),
                            primarySettings,
                            static_cast<uint32_t>(PackSubShapeUserData(primaryFlags)));
                    }

                    for (const auto& sub : collider->subColliders)
                    {
                        const uint32_t subFlags = sub.GetEffectiveRoleFlags();
                        if (sub.shape == ColliderShape::ArcRamp)
                        {
                            AddArcRampToCompound(compoundSettings,
                                sub.arcRadius, sub.arcSweepAngleDeg, sub.arcStartAngleDeg,
                                sub.arcWidth, sub.arcThickness, sub.arcAxis,
                                sub.localOffset, sub.localRotation, subFlags);
                        }
                        else
                        {
                            auto subSettings = CreatePrimitiveShapeSettings(
                                sub.shape, sub.boxHalfExtents, sub.radius, sub.halfHeight, sub.hullPoints, subFlags);
                            compoundSettings->AddShape(
                                JPH::Vec3(sub.localOffset.x, sub.localOffset.y, sub.localOffset.z),
                                JPH::Quat(sub.localRotation.x, sub.localRotation.y, sub.localRotation.z, sub.localRotation.w),
                                subSettings,
                                static_cast<uint32_t>(PackSubShapeUserData(subFlags)));
                        }
                    }

                    auto result = compoundSettings->Create();
                    if (result.IsValid())
                    {
                        shape = result.Get();
                    }
                }
                else if (rigidBody->hasCustomCenterOfMass || collider->shape == ColliderShape::ConvexHull)
                {
                    // Single shape with custom CoM or ConvexHull: wrap with compound shape so localOffset/localRotation is anchored to link frame
                    const uint32_t primaryFlags = collider->GetEffectiveRoleFlags();
                    JPH::Ref<JPH::StaticCompoundShapeSettings> compoundSettings = new JPH::StaticCompoundShapeSettings();
                    auto primarySettings = CreatePrimitiveShapeSettings(
                        collider->shape, collider->boxHalfExtents, collider->radius, collider->halfHeight, collider->hullPoints, primaryFlags);
                    compoundSettings->AddShape(
                        JPH::Vec3(collider->localOffset.x, collider->localOffset.y, collider->localOffset.z),
                        JPH::Quat(collider->localRotation.x, collider->localRotation.y, collider->localRotation.z, collider->localRotation.w),
                        primarySettings,
                        static_cast<uint32_t>(PackSubShapeUserData(primaryFlags)));

                    auto result = compoundSettings->Create();
                    if (result.IsValid())
                    {
                        shape = result.Get();
                    }
                }
                else
                {
                    // Legacy single shape without custom CoM
                    auto shapeSettings = CreatePrimitiveShapeSettings(
                        collider->shape, collider->boxHalfExtents, collider->radius, collider->halfHeight, collider->hullPoints, collider->GetEffectiveRoleFlags());
                    auto result = shapeSettings->Create();
                    if (result.IsValid())
                    {
                        shape = result.Get();
                    }
                }
            }
            else
            {
                // Fallback shape: if entity is a sensor (e.g. non-colliding mechanical linkage or dummy body),
                // use a tiny proxy sphere to avoid phantom collision bounds.
                if (rigidBody->isSensor)
                {
                    JPH::SphereShapeSettings shapeSettings(0.005f);
                    auto result = shapeSettings.Create();
                    if (result.IsValid())
                    {
                        shape = result.Get();
                    }
                }
                else
                {
                    // Fallback default box scaled to transform extents
                    JPH::BoxShapeSettings shapeSettings(JPH::Vec3(
                        transform->scale.x * 0.5f,
                        transform->scale.y * 0.5f,
                        transform->scale.z * 0.5f
                    ));
                    auto result = shapeSettings.Create();
                    if (result.IsValid())
                    {
                        shape = result.Get();
                    }
                }
            }

            if (!shape)
            {
                SIM_LOG_ERROR("Failed to construct Jolt collision shape for Entity " << entity);
                continue;
            }

            // Apply Decoupled Center of Mass if specified
            if (rigidBody->hasCustomCenterOfMass)
            {
                JPH::Vec3 targetCOM(
                    rigidBody->centerOfMassOffset.x,
                    rigidBody->centerOfMassOffset.y,
                    rigidBody->centerOfMassOffset.z
                );
                JPH::Vec3 currentCOM = shape->GetCenterOfMass();
                JPH::Vec3 comShift = targetCOM - currentCOM;
                JPH::OffsetCenterOfMassShapeSettings comSettings(comShift, shape);
                auto comResult = comSettings.Create();
                if (comResult.IsValid())
                {
                    shape = comResult.Get();
                }
                else
                {
                    SIM_LOG_ERROR("Failed to offset center of mass for Entity " << entity);
                }
            }

            // Map motion type
            JPH::EMotionType motionType = JPH::EMotionType::Dynamic;
            switch (rigidBody->motionType)
            {
            case BodyMotionType::Static:    motionType = JPH::EMotionType::Static; break;
            case BodyMotionType::Kinematic: motionType = JPH::EMotionType::Kinematic; break;
            case BodyMotionType::Dynamic:   motionType = JPH::EMotionType::Dynamic; break;
            }

            // Assign collision layer
            JPH::ObjectLayer layer = ObjectLayers::Moving;
            if (rigidBody->isSensor)
            {
                layer = ObjectLayers::Sensor;
            }
            else if (scene.GetComponent<Interaction::Components::GamePieceComponent>(entity) != nullptr)
            {
                layer = ObjectLayers::GamePiece;
            }
            else if (motionType == JPH::EMotionType::Static)
            {
                layer = (collider && collider->isGround) ? ObjectLayers::Ground : ObjectLayers::NonMoving;
            }

            // Determine spawn position:
            // For legacy non-compound bodies without custom CoM, apply local offset to spawn transform.
            // For compound, convex hull, or custom CoM bodies, the body origin aligns directly with entity transform.
            glm::vec3 spawnPos = transform->position;
            glm::quat spawnRot = transform->rotation;
            if (collider && !collider->IsCompound() && !rigidBody->hasCustomCenterOfMass && collider->shape != ColliderShape::ConvexHull)
            {
                spawnPos += spawnRot * collider->localOffset;
                spawnRot = spawnRot * collider->localRotation;
            }

            JPH::RVec3 joltPos(spawnPos.x, spawnPos.y, spawnPos.z);
            JPH::Quat joltRot(spawnRot.x, spawnRot.y, spawnRot.z, spawnRot.w);

            JPH::BodyCreationSettings bodySettings(shape, joltPos, joltRot, motionType, layer);
            bodySettings.mFriction = rigidBody->friction;
            bodySettings.mRestitution = rigidBody->restitution;
            bodySettings.mLinearDamping = rigidBody->linearDamping;
            bodySettings.mAngularDamping = rigidBody->angularDamping;
            bodySettings.mMaxAngularVelocity = rigidBody->maxAngularVelocity;
            bodySettings.mGravityFactor = rigidBody->gravityFactor;
            bodySettings.mAllowSleeping = rigidBody->allowSleeping;
            bodySettings.mAllowDynamicOrKinematic = true;
            bodySettings.mIsSensor = rigidBody->isSensor;

            // Configure Jolt collision group filtering
            if (rigidBody->collisionGroupID != 0)
            {
                bodySettings.mCollisionGroup.SetGroupFilter(groupFilterTable);
                bodySettings.mCollisionGroup.SetGroupID(rigidBody->collisionGroupID);
                bodySettings.mCollisionGroup.SetSubGroupID(rigidBody->collisionSubGroupID);
            }

            if (motionType == JPH::EMotionType::Dynamic)
            {
                if (rigidBody->hasCustomInertia)
                {
                    bodySettings.mOverrideMassProperties = JPH::EOverrideMassProperties::MassAndInertiaProvided;
                    bodySettings.mMassPropertiesOverride.mMass = rigidBody->mass;

                    JPH::Mat44 joltInertia = JPH::Mat44::sZero();
                    for (int row = 0; row < 3; ++row)
                    {
                        for (int col = 0; col < 3; ++col)
                        {
                            joltInertia(row, col) = static_cast<float>(rigidBody->inertiaTensor[col][row]);
                        }
                    }
                    bodySettings.mMassPropertiesOverride.mInertia = joltInertia;
                }
                else
                {
                    bodySettings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
                    bodySettings.mMassPropertiesOverride.mMass = rigidBody->mass;
                }

                bodySettings.mLinearVelocity = JPH::Vec3(
                    rigidBody->linearVelocity.x,
                    rigidBody->linearVelocity.y,
                    rigidBody->linearVelocity.z
                );
                bodySettings.mAngularVelocity = JPH::Vec3(
                    rigidBody->angularVelocity.x,
                    rigidBody->angularVelocity.y,
                    rigidBody->angularVelocity.z
                );
            }

            JPH::Body* body = bodyInterface.CreateBody(bodySettings);
            if (!body)
            {
                SIM_LOG_ERROR("Failed to allocate Jolt body for Entity " << entity);
                continue;
            }

            rigidBody->bodyID = body->GetID();
            auto* piece = scene.GetComponent<Interaction::Components::GamePieceComponent>(entity);
            if (piece)
            {
                piece->bodyID = rigidBody->bodyID;
            }
            bodyInterface.AddBody(rigidBody->bodyID, JPH::EActivation::Activate);
            rigidBody->isCreated = true;
            createdBodies.push_back({entity, scene.GetEntityGeneration(entity), rigidBody->bodyID});
        }
    }

    void PhysicsSystem::PushKinematicTransforms()
    {
        JPH::BodyInterface& bodyInterface = joltContext.GetBodyInterface();
        auto entities = scene.Query<RigidBodyComponent, TransformComponent>();

        for (auto entity : entities)
        {
            auto* rigidBody = scene.GetComponent<RigidBodyComponent>(entity);
            if (!rigidBody || !rigidBody->isCreated || rigidBody->motionType != BodyMotionType::Kinematic)
            {
                continue;
            }

            auto* transform = scene.GetComponent<TransformComponent>(entity);
            auto* collider = scene.GetComponent<ColliderComponent>(entity);

            glm::vec3 pos = transform->position;
            glm::quat rot = transform->rotation;
            if (collider && !collider->IsCompound() && !rigidBody->hasCustomCenterOfMass && collider->shape != ColliderShape::ConvexHull)
            {
                pos += rot * collider->localOffset;
                rot = rot * collider->localRotation;
            }

            JPH::RVec3 joltPos(pos.x, pos.y, pos.z);
            JPH::Quat joltRot(rot.x, rot.y, rot.z, rot.w);

            bodyInterface.SetPositionAndRotation(rigidBody->bodyID, joltPos, joltRot, JPH::EActivation::Activate);
        }
    }

    void PhysicsSystem::PullSimulatedTransforms()
    {
        const JPH::BodyLockInterface& lockInterface = joltContext.GetPhysicsSystem().GetBodyLockInterfaceNoLock();
        auto entities = scene.Query<RigidBodyComponent, TransformComponent>();

        for (auto entity : entities)
        {
            auto* rigidBody = scene.GetComponent<RigidBodyComponent>(entity);
            if (!rigidBody || !rigidBody->isCreated || rigidBody->motionType != BodyMotionType::Dynamic)
            {
                continue;
            }

            const JPH::Body* body = lockInterface.TryGetBody(rigidBody->bodyID);
            if (!body)
            {
                continue;
            }

            auto* transform = scene.GetComponent<TransformComponent>(entity);
            auto* collider = scene.GetComponent<ColliderComponent>(entity);

            JPH::RVec3 joltPos = body->GetPosition();
            JPH::Quat joltRot = body->GetRotation();

            glm::vec3 worldPos(
                static_cast<float>(joltPos.GetX()),
                static_cast<float>(joltPos.GetY()),
                static_cast<float>(joltPos.GetZ())
            );
            glm::quat worldRot(
                joltRot.GetW(),
                joltRot.GetX(),
                joltRot.GetY(),
                joltRot.GetZ()
            );

            // Invert collider local offset if present on legacy non-compound body without custom CoM
            if (collider && !collider->IsCompound() && !rigidBody->hasCustomCenterOfMass && collider->shape != ColliderShape::ConvexHull)
            {
                worldRot = worldRot * glm::inverse(collider->localRotation);
                worldPos -= worldRot * collider->localOffset;
            }

            transform->position = worldPos;
            transform->rotation = worldRot;

            auto* wt = scene.GetComponent<WorldTransformComponent>(entity);
            if (wt)
            {
                wt->worldPosition = worldPos;
                wt->worldRotation = worldRot;
            }

            JPH::Vec3 linearVel = body->GetLinearVelocity();
            JPH::Vec3 angularVel = body->GetAngularVelocity();

            rigidBody->linearVelocity = glm::vec3(linearVel.GetX(), linearVel.GetY(), linearVel.GetZ());
            rigidBody->angularVelocity = glm::vec3(angularVel.GetX(), angularVel.GetY(), angularVel.GetZ());
        }
    }
}
