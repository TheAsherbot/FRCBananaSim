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
#include "Robot/RobotOwnershipComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Telemetry/SliceProfileStats.h"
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
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>

#include <algorithm>
#include <cstring>
#include <unordered_map>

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
            uint32_t roleFlags,
            uint16_t subShapeTag = 0)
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
                settings->mUserData = PackSubShapeUserData(roleFlags, subShapeTag);
            }
            return settings;
        }

        /**
         * @brief Adds an analytic arced ramp discretized into N smooth tangential boxes to a Jolt compound shape.
         */
        void AddArcRampToCompound(
            JPH::CompoundShapeSettings* compoundSettings,
            float radius,
            float sweepAngleDeg,
            float startAngleDeg,
            float width,
            float thickness,
            const glm::vec3& inAxis,
            const glm::vec3& localOffset,
            const glm::quat& localRotation,
            uint32_t roleFlags,
            uint16_t subShapeTag = 0,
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

                const uint64_t packedUserData = PackSubShapeUserData(roleFlags | ColliderRoleFlags::AnalyticArcRamp, subShapeTag);
                auto segSettings = new JPH::BoxShapeSettings(JPH::Vec3(chordHalf, halfWidth, halfThick));
                segSettings->mUserData = packedUserData;

                compoundSettings->AddShape(
                    JPH::Vec3(finalPos.x, finalPos.y, finalPos.z),
                    JPH::Quat(finalRot.x, finalRot.y, finalRot.z, finalRot.w),
                    segSettings,
                    static_cast<uint32_t>(packedUserData));
            }
        }

        uint16_t LookupMaterialTag(
            const std::vector<std::pair<std::string, uint16_t>>* materialTags,
            const std::string& matName,
            uint16_t fallbackTag)
        {
            if (fallbackTag != 0 || !materialTags || matName.empty())
            {
                return fallbackTag;
            }
            for (const auto& kv : *materialTags)
            {
                if (kv.first == matName)
                {
                    return kv.second;
                }
            }
            return 0u;
        }

        void PopulateCompoundShapeSettings(
            JPH::CompoundShapeSettings* compoundSettings,
            const ColliderComponent& collider,
            uint32_t extraRoleFlags,
            uint16_t subShapeTag,
            const std::vector<std::pair<std::string, uint16_t>>* materialTags = nullptr)
        {
            const uint32_t primaryFlags = collider.GetEffectiveRoleFlags() | extraRoleFlags;
            const uint16_t primaryTag = LookupMaterialTag(materialTags, collider.materialName, subShapeTag);
            if (collider.shape == ColliderShape::ArcRamp)
            {
                AddArcRampToCompound(compoundSettings,
                    collider.arcRadius, collider.arcSweepAngleDeg, collider.arcStartAngleDeg,
                    collider.arcWidth, collider.arcThickness, collider.arcAxis,
                    collider.localOffset, collider.localRotation, primaryFlags, primaryTag);
            }
            else
            {
                auto primarySettings = CreatePrimitiveShapeSettings(
                    collider.shape, collider.boxHalfExtents, collider.radius, collider.halfHeight,
                    collider.hullPoints, primaryFlags, primaryTag);
                compoundSettings->AddShape(
                    JPH::Vec3(collider.localOffset.x, collider.localOffset.y, collider.localOffset.z),
                    JPH::Quat(collider.localRotation.x, collider.localRotation.y, collider.localRotation.z, collider.localRotation.w),
                    primarySettings,
                    static_cast<uint32_t>(PackSubShapeUserData(primaryFlags, primaryTag)));
            }

            for (const auto& sub : collider.subColliders)
            {
                const uint32_t subFlags = sub.GetEffectiveRoleFlags() | extraRoleFlags;
                const uint16_t subTag = LookupMaterialTag(materialTags, sub.materialName, subShapeTag);
                if (sub.shape == ColliderShape::ArcRamp)
                {
                    AddArcRampToCompound(compoundSettings,
                        sub.arcRadius, sub.arcSweepAngleDeg, sub.arcStartAngleDeg,
                        sub.arcWidth, sub.arcThickness, sub.arcAxis,
                        sub.localOffset, sub.localRotation, subFlags, subTag);
                }
                else
                {
                    auto subSettings = CreatePrimitiveShapeSettings(
                        sub.shape, sub.boxHalfExtents, sub.radius, sub.halfHeight,
                        sub.hullPoints, subFlags, subTag);
                    compoundSettings->AddShape(
                        JPH::Vec3(sub.localOffset.x, sub.localOffset.y, sub.localOffset.z),
                        JPH::Quat(sub.localRotation.x, sub.localRotation.y, sub.localRotation.z, sub.localRotation.w),
                        subSettings,
                        static_cast<uint32_t>(PackSubShapeUserData(subFlags, subTag)));
                }
            }
        }

        JPH::MutableCompoundShape* UnwrapMutableCompoundShape(const JPH::Shape* rootShape)
        {
            const JPH::Shape* inner = rootShape;
            if (inner && inner->GetSubType() == JPH::EShapeSubType::OffsetCenterOfMass)
            {
                inner = static_cast<const JPH::OffsetCenterOfMassShape*>(inner)->GetInnerShape();
            }
            if (inner && inner->GetSubType() == JPH::EShapeSubType::MutableCompound)
            {
                return const_cast<JPH::MutableCompoundShape*>(static_cast<const JPH::MutableCompoundShape*>(inner));
            }
            return nullptr;
        }

        // FNV-1a 64-bit hash helpers for zero-allocation collider shape caching.
        inline uint64_t HashBytes(uint64_t h, const void* data, size_t size)
        {
            const auto* bytes = static_cast<const uint8_t*>(data);
            for (size_t i = 0; i < size; ++i)
            {
                h ^= static_cast<uint64_t>(bytes[i]);
                h *= 1099511628211ULL;
            }
            return h;
        }

        inline uint64_t HashFloat(uint64_t h, float v)
        {
            // Normalize -0.0f to +0.0f so bit patterns match arithmetic equality.
            float normalized = (v == 0.0f) ? 0.0f : v;
            uint32_t bits = 0;
            std::memcpy(&bits, &normalized, sizeof(bits));
            return HashBytes(h, &bits, sizeof(bits));
        }

        inline uint64_t HashVec3(uint64_t h, const glm::vec3& v)
        {
            h = HashFloat(h, v.x);
            h = HashFloat(h, v.y);
            return HashFloat(h, v.z);
        }

        inline uint64_t HashQuat(uint64_t h, const glm::quat& q)
        {
            h = HashFloat(h, q.x);
            h = HashFloat(h, q.y);
            h = HashFloat(h, q.z);
            return HashFloat(h, q.w);
        }

        template <typename PrimT>
        uint64_t HashPrimitiveFields(uint64_t h, const PrimT& p)
        {
            const uint8_t s = static_cast<uint8_t>(p.shape);
            h = HashBytes(h, &s, sizeof(s));
            const uint32_t rf = p.GetEffectiveRoleFlags();
            h = HashBytes(h, &rf, sizeof(rf));
            h = HashVec3(h, p.localOffset);
            h = HashQuat(h, p.localRotation);
            switch (p.shape)
            {
            case ColliderShape::Box:
                h = HashVec3(h, p.boxHalfExtents);
                break;
            case ColliderShape::Sphere:
                h = HashFloat(h, p.radius);
                break;
            case ColliderShape::Cylinder:
            case ColliderShape::Capsule:
                h = HashFloat(h, p.radius);
                h = HashFloat(h, p.halfHeight);
                break;
            case ColliderShape::ConvexHull:
            {
                const uint32_t n = static_cast<uint32_t>(p.hullPoints.size());
                h = HashBytes(h, &n, sizeof(n));
                for (const auto& pt : p.hullPoints) h = HashVec3(h, pt);
                break;
            }
            case ColliderShape::ArcRamp:
                h = HashFloat(h, p.arcRadius);
                h = HashFloat(h, p.arcSweepAngleDeg);
                h = HashFloat(h, p.arcStartAngleDeg);
                h = HashFloat(h, p.arcWidth);
                h = HashFloat(h, p.arcThickness);
                h = HashVec3(h, p.arcAxis);
                break;
            }
            return h;
        }

        uint64_t ComputeColliderShapeHash(
            const ColliderComponent& c,
            bool hasCustomCom,
            const glm::vec3& comOffset)
        {
            uint64_t h = 14695981039346656037ULL;
            h = HashPrimitiveFields(h, c);
            const uint32_t subCount = static_cast<uint32_t>(c.subColliders.size());
            h = HashBytes(h, &subCount, sizeof(subCount));
            for (const auto& sub : c.subColliders) h = HashPrimitiveFields(h, sub);
            const uint8_t comFlag = hasCustomCom ? 1 : 0;
            h = HashBytes(h, &comFlag, sizeof(comFlag));
            if (hasCustomCom) h = HashVec3(h, comOffset);
            return h;
        }

        struct CachedPrimitiveKey
        {
            ColliderShape shape{ ColliderShape::Box };
            glm::vec3 boxHalfExtents{ 0.5f, 0.5f, 0.5f };
            float radius{ 0.5f };
            float halfHeight{ 0.5f };
            std::vector<glm::vec3> hullPoints;
            glm::vec3 localOffset{ 0.0f };
            glm::quat localRotation{ 1.0f, 0.0f, 0.0f, 0.0f };
            uint32_t roleFlags{ 0 };
            float arcRadius{ 0.0f };
            float arcSweepAngleDeg{ 0.0f };
            float arcStartAngleDeg{ 0.0f };
            float arcWidth{ 0.0f };
            float arcThickness{ 0.00635f };
            glm::vec3 arcAxis{ 0.0f, 1.0f, 0.0f };

            template <typename PrimT>
            bool Matches(const PrimT& p) const
            {
                if (shape != p.shape || roleFlags != p.GetEffectiveRoleFlags() ||
                    localOffset != p.localOffset || localRotation != p.localRotation)
                {
                    return false;
                }
                switch (shape)
                {
                case ColliderShape::Box:      return boxHalfExtents == p.boxHalfExtents;
                case ColliderShape::Sphere:   return radius == p.radius;
                case ColliderShape::Cylinder:
                case ColliderShape::Capsule:  return radius == p.radius && halfHeight == p.halfHeight;
                case ColliderShape::ConvexHull: return hullPoints == p.hullPoints;
                case ColliderShape::ArcRamp:
                    return arcRadius == p.arcRadius && arcSweepAngleDeg == p.arcSweepAngleDeg &&
                           arcStartAngleDeg == p.arcStartAngleDeg && arcWidth == p.arcWidth &&
                           arcThickness == p.arcThickness && arcAxis == p.arcAxis;
                }
                return false;
            }

            template <typename PrimT>
            static CachedPrimitiveKey From(const PrimT& p)
            {
                CachedPrimitiveKey k;
                k.shape = p.shape;
                k.boxHalfExtents = p.boxHalfExtents;
                k.radius = p.radius;
                k.halfHeight = p.halfHeight;
                k.hullPoints = p.hullPoints;
                k.localOffset = p.localOffset;
                k.localRotation = p.localRotation;
                k.roleFlags = p.GetEffectiveRoleFlags();
                k.arcRadius = p.arcRadius;
                k.arcSweepAngleDeg = p.arcSweepAngleDeg;
                k.arcStartAngleDeg = p.arcStartAngleDeg;
                k.arcWidth = p.arcWidth;
                k.arcThickness = p.arcThickness;
                k.arcAxis = p.arcAxis;
                return k;
            }
        };

        struct CachedShapeEntry
        {
            CachedPrimitiveKey primary;
            std::vector<CachedPrimitiveKey> subs;
            bool hasCustomCom{ false };
            glm::vec3 comOffset{ 0.0f };
            JPH::RefConst<JPH::Shape> shape;

            bool Matches(const ColliderComponent& c, bool hasCom, const glm::vec3& com) const
            {
                if (hasCustomCom != hasCom) return false;
                if (hasCom && comOffset != com) return false;
                if (subs.size() != c.subColliders.size()) return false;
                if (!primary.Matches(c)) return false;
                for (size_t i = 0; i < subs.size(); ++i)
                {
                    if (!subs[i].Matches(c.subColliders[i])) return false;
                }
                return true;
            }
        };
    }

    struct PhysicsSystem::ShapeCache
    {
        std::unordered_map<uint64_t, std::vector<size_t>> buckets;
        std::vector<CachedShapeEntry> entries;
    };

    PhysicsSystem::PhysicsSystem(Core::ECS::Core::Scene& scene, JoltContext& context)
        : ISystem(scene),
        joltContext(context),
        shapeCache_(std::make_unique<ShapeCache>())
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
                    joltContext.UnregisterBodyMaterial(bodyID);
                    joltContext.UnregisterBodyDebugInfo(bodyID);
                    joltContext.UnregisterBodySubShapeOverrides(bodyID);
                    joltContext.UnregisterGamePieceProps(bodyID);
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
        // Release cached JPH::RefConst<JPH::Shape> entries while JoltContext is still alive.
        shapeCache_.reset();
    }

    JPH::GroupFilterTable* PhysicsSystem::GetGroupFilterTable() const
    {

        return groupFilterTable.GetPtr();
    }

    void PhysicsSystem::CreateBodiesNow()
    {
        if (joltContext.IsInitialized())
        {
            CreatePendingBodies();
        }
    }

    void PhysicsSystem::FixedUpdate(double dt)
    {
        SIM_PROFILE_SCOPE("PhysicsSystem::FixedUpdate");

        if (!joltContext.IsInitialized())
        {
            return;
        }

        const bool prof = Telemetry::SliceProfiler::IsEnabled();
        auto& profStats = Telemetry::SliceProfiler::Mutable();

        // 1. Instantiate physics bodies for any newly added RigidBody components
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.physicsCreateBodiesNs);
            CreatePendingBodies();
        }

        // 2. Push transforms from ECS into Jolt kinematic bodies
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.physicsPushKinematicNs);
            PushKinematicTransforms(dt);
        }

        // 2b. Enable speed-gated LinearCast CCD on fast or roller-engaged game pieces
        SyncGamePieceCcd();

        // 3. Step the physical world
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.joltStepNs);
            joltContext.Step(static_cast<float>(dt));
        }

        // 4. Synchronize simulated poses back to ECS transforms
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.physicsPullSimulatedNs);
            PullSimulatedTransforms();
        }
    }

    JPH::RefConst<JPH::Shape> PhysicsSystem::BuildEntityColliderShape(
        Core::ECS::Core::Entity entity,
        uint32_t extraRoleFlags,
        uint16_t subShapeTag) const
    {
        const auto* collider = scene.GetComponent<ColliderComponent>(entity);
        if (!collider)
        {
            return nullptr;
        }
        JPH::Ref<JPH::StaticCompoundShapeSettings> compoundSettings = new JPH::StaticCompoundShapeSettings();
        PopulateCompoundShapeSettings(compoundSettings.GetPtr(), *collider, extraRoleFlags, subShapeTag);
        auto result = compoundSettings->Create();
        return result.IsValid() ? result.Get() : nullptr;
    }

    uint32_t PhysicsSystem::AddMutableCompoundSubShape(
        JPH::BodyID bodyID,
        const glm::vec3& localPos,
        const glm::quat& localRot,
        const JPH::Shape* subShape)
    {
        if (!joltContext.IsInitialized() || bodyID.IsInvalid() || subShape == nullptr)
        {
            return UINT32_MAX;
        }
        JPH::Vec3 prevCOM = JPH::Vec3::sZero();
        uint32_t newIdx = UINT32_MAX;
        {
            JPH::BodyLockWrite lock(joltContext.GetPhysicsSystem().GetBodyLockInterface(), bodyID);
            if (!lock.Succeeded()) return UINT32_MAX;
            JPH::Body& body = lock.GetBody();
            prevCOM = body.GetShape()->GetCenterOfMass();
            JPH::MutableCompoundShape* mc = UnwrapMutableCompoundShape(body.GetShape());
            if (!mc) return UINT32_MAX;
            newIdx = mc->AddShape(
                JPH::Vec3(localPos.x, localPos.y, localPos.z),
                JPH::Quat(localRot.x, localRot.y, localRot.z, localRot.w),
                subShape);
        }
        joltContext.GetBodyInterface().NotifyShapeChanged(bodyID, prevCOM, false, JPH::EActivation::DontActivate);
        return newIdx;
    }

    void PhysicsSystem::UpdateMutableCompoundSubShapes(
        JPH::BodyID bodyID,
        const std::vector<MutableSubShapePoseUpdate>& updates)
    {
        if (!joltContext.IsInitialized() || bodyID.IsInvalid() || updates.empty())
        {
            return;
        }
        JPH::Vec3 prevCOM = JPH::Vec3::sZero();
        bool changedAny = false;
        {
            JPH::BodyLockWrite lock(joltContext.GetPhysicsSystem().GetBodyLockInterface(), bodyID);
            if (!lock.Succeeded()) return;
            JPH::Body& body = lock.GetBody();
            prevCOM = body.GetShape()->GetCenterOfMass();
            JPH::MutableCompoundShape* mc = UnwrapMutableCompoundShape(body.GetShape());
            if (!mc) return;
            const uint32_t count = mc->GetNumSubShapes();
            for (const auto& u : updates)
            {
                if (u.subShapeIndex < count)
                {
                    mc->ModifyShape(
                        u.subShapeIndex,
                        JPH::Vec3(u.localPos.x, u.localPos.y, u.localPos.z),
                        JPH::Quat(u.localRot.x, u.localRot.y, u.localRot.z, u.localRot.w));
                    changedAny = true;
                }
            }
        }
        if (changedAny)
        {
            joltContext.GetBodyInterface().NotifyShapeChanged(bodyID, prevCOM, false, JPH::EActivation::DontActivate);
        }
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
            joltContext.UnregisterBodyMaterial(id);
            joltContext.UnregisterBodyDebugInfo(id);
            joltContext.UnregisterBodySubShapeOverrides(id);
            joltContext.UnregisterGamePieceProps(id);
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
        bodyScanDirty_ = true;
    }

    void PhysicsSystem::CreatePendingBodies()
    {
        const size_t currentRbCount = scene.GetComponentCount<RigidBodyComponent>();
        if (!bodyScanDirty_ && currentRbCount == lastCheckedRbCount_)
        {
            return;
        }
        bodyScanDirty_ = false;
        lastCheckedRbCount_ = currentRbCount;
        kinematicEntities_.clear();

        JPH::BodyInterface& bodyInterface = joltContext.GetPhysicsSystem().GetBodyInterfaceNoLock();
        std::vector<JPH::BodyID> batchActivate;
        std::vector<JPH::BodyID> batchDontActivate;
        scene.Each<RigidBodyComponent, TransformComponent>(
            [&](Core::ECS::Core::Entity entity, RigidBodyComponent& rbRef, TransformComponent& tRef)
        {
            auto* rigidBody = &rbRef;
            if (!IsManagedEntity(entity))
            {
                return;
            }
            if (rigidBody->isCreated)
            {
                if (rigidBody->motionType == BodyMotionType::Kinematic)
                {
                    kinematicEntities_.push_back(entity);
                }
                return;
            }

            auto* transform = &tRef;
            auto* collider = scene.GetComponent<ColliderComponent>(entity);
            auto* piece = scene.GetComponent<Interaction::Components::GamePieceComponent>(entity);

            std::string effMat = rigidBody->materialName;
            if (effMat.empty() && collider && collider->isGround)
            {
                effMat = "bilinear_carpet";
            }
            else if (effMat.empty() && piece != nullptr)
            {
                effMat = "game_piece_foam";
            }

            // Collect per-subcollider material overrides (e.g. virtual bumpers with
            // "bumper_fabric" on base_link) into reserved sub-shape tags 1..63.
            std::vector<std::pair<std::string, uint16_t>> subMaterialTags;
            if (collider)
            {
                auto registerSubMat = [&](const std::string& matName)
                {
                    if (matName.empty() || matName == effMat || subMaterialTags.size() >= 63) return;
                    for (const auto& kv : subMaterialTags)
                    {
                        if (kv.first == matName) return;
                    }
                    subMaterialTags.emplace_back(matName, static_cast<uint16_t>(subMaterialTags.size() + 1));
                };
                registerSubMat(collider->materialName);
                for (const auto& sub : collider->subColliders)
                {
                    registerSubMat(sub.materialName);
                }
            }

            // Create (or reuse) immutable collision shape
            JPH::RefConst<JPH::Shape> shape;
            const bool canShareShape = (collider != nullptr) && !rigidBody->useMutableCompound &&
                subMaterialTags.empty() && (shapeCache_ != nullptr);
            uint64_t shapeHash = 0;
            bool cacheHit = false;
            if (canShareShape)
            {
                const glm::vec3 comKey = rigidBody->hasCustomCenterOfMass
                    ? rigidBody->centerOfMassOffset
                    : glm::vec3(0.0f);
                shapeHash = ComputeColliderShapeHash(*collider, rigidBody->hasCustomCenterOfMass, comKey);
                auto it = shapeCache_->buckets.find(shapeHash);
                if (it != shapeCache_->buckets.end())
                {
                    for (size_t idx : it->second)
                    {
                        if (shapeCache_->entries[idx].Matches(*collider, rigidBody->hasCustomCenterOfMass, comKey))
                        {
                            shape = shapeCache_->entries[idx].shape;
                            cacheHit = true;
                            break;
                        }
                    }
                }
            }

            if (!cacheHit)
            {
                if (collider)
                {
                    JPH::Ref<JPH::CompoundShapeSettings> compoundSettings;
                    if (rigidBody->useMutableCompound)
                    {
                        compoundSettings = new JPH::MutableCompoundShapeSettings();
                    }
                    else
                    {
                        compoundSettings = new JPH::StaticCompoundShapeSettings();
                    }
                    PopulateCompoundShapeSettings(
                        compoundSettings.GetPtr(), *collider, 0u, 0u,
                        subMaterialTags.empty() ? nullptr : &subMaterialTags);

                    auto result = compoundSettings->Create();
                    if (result.IsValid())
                    {
                        shape = result.Get();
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
                    return;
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

                if (canShareShape && shape)
                {
                    CachedShapeEntry entry;
                    entry.primary = CachedPrimitiveKey::From(*collider);
                    entry.subs.reserve(collider->subColliders.size());
                    for (const auto& sub : collider->subColliders)
                    {
                        entry.subs.push_back(CachedPrimitiveKey::From(sub));
                    }
                    entry.hasCustomCom = rigidBody->hasCustomCenterOfMass;
                    entry.comOffset = rigidBody->hasCustomCenterOfMass
                        ? rigidBody->centerOfMassOffset
                        : glm::vec3(0.0f);
                    entry.shape = shape;
                    const size_t newIdx = shapeCache_->entries.size();
                    shapeCache_->entries.push_back(std::move(entry));
                    shapeCache_->buckets[shapeHash].push_back(newIdx);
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
            if (rigidBody->isKinematicTracker)
            {
                layer = ObjectLayers::KinematicTracker;
            }
            else if (rigidBody->isSensor)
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

            // Body origin is always the entity transform; collider
            // local offsets live inside the compound shape.
            glm::vec3 spawnPos = transform->position;
            glm::quat spawnRot = transform->rotation;

            JPH::RVec3 joltPos(spawnPos.x, spawnPos.y, spawnPos.z);
            JPH::Quat joltRot(spawnRot.x, spawnRot.y, spawnRot.z, spawnRot.w);

            JPH::BodyCreationSettings bodySettings(shape, joltPos, joltRot, motionType, layer);
            bodySettings.mUserData = static_cast<JPH::uint64>(entity) + 1ULL;
            bodySettings.mFriction = rigidBody->friction;
            bodySettings.mRestitution = rigidBody->restitution;
            bodySettings.mLinearDamping = rigidBody->linearDamping;
            bodySettings.mAngularDamping = rigidBody->angularDamping;
            bodySettings.mMaxAngularVelocity = rigidBody->maxAngularVelocity;
            bodySettings.mGravityFactor = rigidBody->gravityFactor;
            bodySettings.mAllowSleeping = rigidBody->allowSleeping;
            bodySettings.mMotionQuality = rigidBody->useCCD ? JPH::EMotionQuality::LinearCast : JPH::EMotionQuality::Discrete;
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
                return;
            }

            rigidBody->bodyID = body->GetID();
            rigidBody->appliedUseCCD = rigidBody->useCCD;
            if (piece)
            {
                piece->bodyID = rigidBody->bodyID;
                if (piece->spec.complianceK > 0.0)
                {
                    joltContext.RegisterGamePieceProps(
                        rigidBody->bodyID,
                        static_cast<float>(piece->spec.complianceK),
                        static_cast<float>(std::clamp(piece->spec.restitutionE, 0.0, 1.0)));
                }
            }
            if (!effMat.empty())
            {
                rigidBody->materialName = effMat;
                joltContext.RegisterBodyMaterial(rigidBody->bodyID, effMat);
            }
            {
                // Contact diagnostics identity (kind/slot/name).
                ContactDiag::BodyDebugInfo debugInfo;
                debugInfo.kind = rigidBody->debugKind;
                debugInfo.name = rigidBody->debugName;
                if (const auto* ownership =
                        scene.GetComponent<Robot::RobotOwnershipComponent>(entity))
                    debugInfo.robotSlot =
                        static_cast<int>(ownership->slotIndex);
                else if (rigidBody->collisionGroupID >= 1)
                    debugInfo.robotSlot =
                        static_cast<int>(rigidBody->collisionGroupID) - 1;
                if (piece != nullptr)
                {
                    debugInfo.kind = ContactDiag::BodyKind::GamePiece;
                    if (debugInfo.name.empty())
                        debugInfo.name = "piece_" + std::to_string(entity);
                }
                else if (collider && collider->isGround)
                {
                    debugInfo.kind = ContactDiag::BodyKind::Ground;
                    if (debugInfo.name.empty()) debugInfo.name = "ground";
                }
                else if (debugInfo.kind == ContactDiag::BodyKind::Unknown &&
                         rigidBody->motionType == BodyMotionType::Static)
                {
                    debugInfo.kind = ContactDiag::BodyKind::Field;
                    if (debugInfo.name.empty())
                        debugInfo.name = "static_" + std::to_string(entity);
                }
                joltContext.RegisterBodyDebugInfo(rigidBody->bodyID, debugInfo);
                for (const auto& kv : subMaterialTags)
                {
                    SubShapeOverride ov;
                    ov.kind = debugInfo.kind;
                    ov.robotSlot = debugInfo.robotSlot;
                    ov.name = debugInfo.name;
                    ov.materialName = kv.first;
                    joltContext.RegisterSubShapeOverride(rigidBody->bodyID, kv.second, ov);
                }
            }
            // Explicitly marked resting field pieces spawn asleep so
            // hundreds of grid-packed balls don't jitter on load;
            // mid-air dynamic bodies still spawn awake to fall under gravity.
            bool spawnAsleep = rigidBody->spawnAsleep &&
                rigidBody->allowSleeping &&
                rigidBody->motionType == BodyMotionType::Dynamic &&
                glm::length(rigidBody->linearVelocity) < 1e-6f;
            if (spawnAsleep)
            {
                batchDontActivate.push_back(rigidBody->bodyID);
            }
            else
            {
                batchActivate.push_back(rigidBody->bodyID);
            }
            rigidBody->appliedUseCCD = rigidBody->useCCD;
            rigidBody->syncedSleepingPose = spawnAsleep;
            rigidBody->isCreated = true;
            if (rigidBody->motionType == BodyMotionType::Kinematic)
            {
                kinematicEntities_.push_back(entity);
            }
            createdBodies.push_back({entity, scene.GetEntityGeneration(entity), rigidBody->bodyID});
        });

        auto addBatch = [&](std::vector<JPH::BodyID>& ids, JPH::EActivation activation)
        {
            if (ids.empty()) return;
            if (ids.size() == 1)
            {
                bodyInterface.AddBody(ids[0], activation);
                return;
            }
            JPH::BodyInterface::AddState state =
                bodyInterface.AddBodiesPrepare(ids.data(), static_cast<int>(ids.size()));
            bodyInterface.AddBodiesFinalize(ids.data(), static_cast<int>(ids.size()), state, activation);
        };
        addBatch(batchDontActivate, JPH::EActivation::DontActivate);
        addBatch(batchActivate, JPH::EActivation::Activate);
    }

    void PhysicsSystem::PushKinematicTransforms(double dt)
    {
        if (kinematicEntities_.empty())
        {
            return;
        }
        JPH::BodyInterface& bodyInterface = joltContext.GetPhysicsSystem().GetBodyInterfaceNoLock();

        for (Core::ECS::Core::Entity entity : kinematicEntities_)
        {
            if (!scene.IsEntityValid(entity) || !IsManagedEntity(entity))
            {
                continue;
            }
            auto* rigidBody = scene.GetComponent<RigidBodyComponent>(entity);
            auto* transform = scene.GetComponent<TransformComponent>(entity);
            if (!rigidBody || !transform || !rigidBody->isCreated ||
                rigidBody->motionType != BodyMotionType::Kinematic)
            {
                continue;
            }

            const glm::vec3 pos = transform->position;
            const glm::quat rot = transform->rotation;

            JPH::RVec3 joltPos(pos.x, pos.y, pos.z);
            JPH::Quat joltRot(rot.x, rot.y, rot.z, rot.w);

            // MoveKinematic (not teleport) so the kinematic collider carries
            // the mechanism's velocity into contacts with game pieces.
            if (dt > 1e-7)
            {
                bodyInterface.MoveKinematic(rigidBody->bodyID, joltPos, joltRot, static_cast<float>(dt));
            }
            else
            {
                bodyInterface.SetPositionAndRotation(rigidBody->bodyID, joltPos, joltRot, JPH::EActivation::Activate);
            }
        }
    }

    void PhysicsSystem::SyncGamePieceCcd()
    {
        JPH::PhysicsSystem& joltPs = joltContext.GetPhysicsSystem();
        const uint32_t numActive = joltPs.GetNumActiveBodies(JPH::EBodyType::RigidBody);
        if (numActive == 0) return;

        const JPH::BodyLockInterface& lockInterface = joltPs.GetBodyLockInterfaceNoLock();
        JPH::BodyInterface& bodyInterface = joltPs.GetBodyInterfaceNoLock();
        const JPH::BodyID* activeIds = joltPs.GetActiveBodiesUnsafe(JPH::EBodyType::RigidBody);

        // Hysteresis thresholds: turn on LinearCast above 2.0 m/s (or during active roller contact),
        // and turn off below 1.5 m/s so resting/slow pieces stay cheap.
        constexpr float kEnableSpeedSq = 4.0f;
        constexpr float kDisableSpeedSq = 2.25f;

        for (uint32_t i = 0; i < numActive; ++i)
        {
            const JPH::Body* body = lockInterface.TryGetBody(activeIds[i]);
            if (!body || !body->IsDynamic()) continue;
            const uint64_t ud = body->GetUserData();
            if (ud == 0) continue;
            const Core::ECS::Core::Entity entity = static_cast<Core::ECS::Core::Entity>(ud - 1ULL);
            if (!scene.IsEntityValid(entity) || !IsManagedEntity(entity)) continue;

            const auto* gp = scene.GetComponent<Interaction::Components::GamePieceComponent>(entity);
            if (!gp || gp->customSolverManaged) continue;
            auto* rb = scene.GetComponent<RigidBodyComponent>(entity);
            if (!rb || !rb->isCreated || rb->motionType != BodyMotionType::Dynamic) continue;

            const JPH::Vec3 v = body->GetLinearVelocity();
            const float speedSq = v.LengthSq();
            const bool wantCcd = gp->hasAnalyticChannelState
                || (rb->appliedUseCCD ? (speedSq >= kDisableSpeedSq) : (speedSq >= kEnableSpeedSq));
            rb->useCCD = wantCcd;
            if (rb->appliedUseCCD != wantCcd)
            {
                bodyInterface.SetMotionQuality(
                    rb->bodyID,
                    wantCcd ? JPH::EMotionQuality::LinearCast : JPH::EMotionQuality::Discrete);
                rb->appliedUseCCD = wantCcd;
            }
        }
    }

    void PhysicsSystem::PullSimulatedTransforms()
    {
        JPH::PhysicsSystem& joltPs = joltContext.GetPhysicsSystem();
        const JPH::BodyLockInterface& lockInterface = joltPs.GetBodyLockInterfaceNoLock();

        auto syncBodyToEcs = [&](Core::ECS::Core::Entity entity, RigidBodyComponent* rigidBody, const JPH::Body* body)
        {
            const JPH::RVec3 joltPos = body->GetPosition();
            const JPH::Quat joltRot = body->GetRotation();

            const glm::vec3 worldPos(
                static_cast<float>(joltPos.GetX()),
                static_cast<float>(joltPos.GetY()),
                static_cast<float>(joltPos.GetZ())
            );
            const glm::quat worldRot(
                joltRot.GetW(),
                joltRot.GetX(),
                joltRot.GetY(),
                joltRot.GetZ()
            );

            if (auto* transform = scene.GetComponent<TransformComponent>(entity))
            {
                transform->position = worldPos;
                transform->rotation = worldRot;
            }

            if (auto* wt = scene.GetComponent<WorldTransformComponent>(entity))
            {
                wt->worldPosition = worldPos;
                wt->worldRotation = worldRot;
            }

            const JPH::Vec3 linearVel = body->GetLinearVelocity();
            const JPH::Vec3 angularVel = body->GetAngularVelocity();

            rigidBody->linearVelocity = glm::vec3(linearVel.GetX(), linearVel.GetY(), linearVel.GetZ());
            rigidBody->angularVelocity = glm::vec3(angularVel.GetX(), angularVel.GetY(), angularVel.GetZ());
        };

        const uint32_t numActive = joltPs.GetNumActiveBodies(JPH::EBodyType::RigidBody);
        if (numActive <= 32)
        {
            const JPH::BodyID* activeIds = joltPs.GetActiveBodiesUnsafe(JPH::EBodyType::RigidBody);
            for (uint32_t i = 0; i < numActive; ++i)
            {
                const JPH::Body* body = lockInterface.TryGetBody(activeIds[i]);
                if (!body) continue;
                const uint64_t ud = body->GetUserData();
                if (ud == 0) continue;
                const Core::ECS::Core::Entity entity = static_cast<Core::ECS::Core::Entity>(ud - 1ULL);
                if (!scene.IsEntityValid(entity) || !IsManagedEntity(entity)) continue;
                auto* rigidBody = scene.GetComponent<RigidBodyComponent>(entity);
                if (!rigidBody || !rigidBody->isCreated || rigidBody->motionType != BodyMotionType::Dynamic)
                    continue;
                rigidBody->syncedSleepingPose = false;
                syncBodyToEcs(entity, rigidBody, body);
            }
            for (const JPH::BodyID& deactId : joltContext.LastDeactivatedBodies())
            {
                const JPH::Body* body = lockInterface.TryGetBody(deactId);
                if (!body || body->IsActive()) continue;
                const uint64_t ud = body->GetUserData();
                if (ud == 0) continue;
                const Core::ECS::Core::Entity entity = static_cast<Core::ECS::Core::Entity>(ud - 1ULL);
                if (!scene.IsEntityValid(entity) || !IsManagedEntity(entity)) continue;
                auto* rigidBody = scene.GetComponent<RigidBodyComponent>(entity);
                if (!rigidBody || !rigidBody->isCreated || rigidBody->motionType != BodyMotionType::Dynamic)
                    continue;
                rigidBody->syncedSleepingPose = true;
                syncBodyToEcs(entity, rigidBody, body);
            }
            return;
        }

        scene.Each<RigidBodyComponent>(
            [&](Core::ECS::Core::Entity entity, RigidBodyComponent& rbRef)
        {
            if (!IsManagedEntity(entity)) return;
            auto* rigidBody = &rbRef;
            if (!rigidBody->isCreated || rigidBody->motionType != BodyMotionType::Dynamic)
            {
                return;
            }

            const JPH::Body* body = lockInterface.TryGetBody(rigidBody->bodyID);
            if (!body)
            {
                return;
            }
            if (!body->IsActive())
            {
                if (rigidBody->syncedSleepingPose)
                {
                    return;
                }
                rigidBody->syncedSleepingPose = true;
            }
            else
            {
                rigidBody->syncedSleepingPose = false;
            }

            syncBodyToEcs(entity, rigidBody, body);
        });
    }
}
