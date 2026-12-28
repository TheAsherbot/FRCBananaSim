/**
 * @file PhysicsSystem.h
 * @brief ECS system managing rigid body lifecycles, transform synchronization, and 200 Hz Jolt stepping.
 */

#pragma once

#include "Core/ECS/Core/System.h"
#include "Core/ECS/Core/Entity.h"
#include "Physics/JoltContext.h"

#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <glm/vec3.hpp>
#include <glm/gtc/quaternion.hpp>
#include <cstdint>
#include <memory>
#include <utility>
#include <unordered_set>
#include <vector>

namespace FRCBananaSim::Physics::Systems
{
    /**
     * @class PhysicsSystem
     * @brief Fixed-step physics execution system binding ECS entities to Jolt bodies.
     */
    class PhysicsSystem : public Core::ECS::Core::ISystem
    {
    public:
        /**
         * @brief Constructs the physics system.
         * @param scene Reference to the governing ECS scene.
         * @param context Reference to the initialized JoltContext.
         */
        PhysicsSystem(Core::ECS::Core::Scene& scene, JoltContext& context);

        /**
         * @brief Virtual destructor. Cleans up all spawned Jolt bodies.
         */
        virtual ~PhysicsSystem() override;

        /**
         * @brief Advances the physics simulation at the fixed timestep (200 Hz).
         * @param dt Fixed delta time in seconds.
         */
        virtual void FixedUpdate(double dt) override;

        /**
         * @brief Destroys and cleans up the Jolt rigid body attached to an entity.
         * @param entity The entity whose physical body should be deallocated.
         */
        void DestroyBody(Core::ECS::Core::Entity entity);
        /** Restrict body creation/destruction to these entities. */
        void RegisterOwnedEntities(const std::vector<Core::ECS::Core::Entity>& entities)
        {
            Core::ECS::Core::Entity maxEntity = 0;
            for (auto e : entities)
            {
                if (e > maxEntity) maxEntity = e;
            }
            if (maxEntity >= ownedMask.size())
            {
                ownedMask.resize(static_cast<std::size_t>(maxEntity) + 1, 0);
            }
            for (auto entity : entities)
            {
                ownedMask[entity] = 1;
            }
            bodyScanDirty_ = true;
        }
        /** Remove entities from the owned set (e.g. after tearing down one robot slot). */
        void UnregisterOwnedEntities(const std::vector<Core::ECS::Core::Entity>& entities)
        {
            for (auto entity : entities)
            {
                if (entity < ownedMask.size())
                {
                    ownedMask[entity] = 0;
                }
            }
            bodyScanDirty_ = true;
        }
        /** Pre-existing scene entities (e.g. ground) whose bodies this system
         * may create but must never destroy. */
        void RegisterExternalEntities(const std::vector<Core::ECS::Core::Entity>& entities)
        {
            Core::ECS::Core::Entity maxEntity = 0;
            for (auto e : entities)
            {
                if (e > maxEntity) maxEntity = e;
            }
            if (maxEntity >= externalMask.size())
            {
                externalMask.resize(static_cast<std::size_t>(maxEntity) + 1, 0);
            }
            for (auto entity : entities)
            {
                externalMask[entity] = 1;
            }
            bodyScanDirty_ = true;
        }
        void UnregisterExternalEntities(const std::vector<Core::ECS::Core::Entity>& entities)
        {
            for (auto entity : entities)
            {
                if (entity < externalMask.size())
                {
                    externalMask[entity] = 0;
                }
            }
            bodyScanDirty_ = true;
        }
        /** Create Jolt bodies immediately for any newly registered pending entities without stepping Jolt. */
        void CreateBodiesNow();

        /**
         * @brief Retrieves the shared collision group filter table.
         * @return Raw pointer to JPH::GroupFilterTable.
         */
        JPH::GroupFilterTable* GetGroupFilterTable() const;

        /**
         * @brief Retrieves the underlying Jolt physics context.
         * @return Reference to JoltContext.
         */
        JoltContext& GetJoltContext() { return joltContext; }
        const JoltContext& GetJoltContext() const { return joltContext; }

        struct MutableSubShapePoseUpdate
        {
            uint32_t subShapeIndex = 0;
            glm::vec3 localPos{ 0.0f };
            glm::quat localRot{ 1.0f, 0.0f, 0.0f, 0.0f };
        };

        /** Build a compound Jolt shape from an entity's ColliderComponent without creating a Body. */
        JPH::RefConst<JPH::Shape> BuildEntityColliderShape(
            Core::ECS::Core::Entity entity,
            uint32_t extraRoleFlags = 0,
            uint16_t subShapeTag = 0) const;

        /** Appends a child sub-shape to a MutableCompoundShape-backed body and notifies broadphase. */
        uint32_t AddMutableCompoundSubShape(
            JPH::BodyID bodyID,
            const glm::vec3& localPos,
            const glm::quat& localRot,
            const JPH::Shape* subShape);

        /** Updates local poses of attached sub-shapes in a MutableCompoundShape without changing mass properties. */
        void UpdateMutableCompoundSubShapes(
            JPH::BodyID bodyID,
            const std::vector<MutableSubShapePoseUpdate>& updates);

    private:
        /**
         * @brief Creates a Jolt body for any entity containing a RigidBodyComponent not yet initialized.
         */
        void CreatePendingBodies();

        /**
         * @brief Synchronizes kinematic entity transforms from ECS into Jolt bodies.
         */
        void PushKinematicTransforms(double dt);

        /**
         * @brief Enables LinearCast CCD for fast or roller-engaged dynamic game pieces before stepping Jolt.
         */
        void SyncGamePieceCcd();

        /**
         * @brief Synchronizes dynamic Jolt body poses and velocities back into ECS components.
         */
        void PullSimulatedTransforms();

        bool IsManagedEntity(Core::ECS::Core::Entity entity) const
        {
            return (entity < ownedMask.size() && ownedMask[entity] != 0) ||
                   (entity < externalMask.size() && externalMask[entity] != 0);
        }

        JoltContext& joltContext;
        struct CreatedBody { Core::ECS::Core::Entity entity; std::uint32_t generation; JPH::BodyID bodyID; };
        std::vector<CreatedBody> createdBodies;
        std::vector<std::uint8_t> ownedMask;
        std::vector<std::uint8_t> externalMask;
        std::vector<Core::ECS::Core::Entity> kinematicEntities_;
        bool bodyScanDirty_ = true;
        size_t lastCheckedRbCount_ = SIZE_MAX;
        JPH::Ref<JPH::GroupFilterTable> groupFilterTable;
        struct ShapeCache;
        std::unique_ptr<ShapeCache> shapeCache_;
    };
}