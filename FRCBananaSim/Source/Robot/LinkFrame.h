/**
 * @file LinkFrame.h
 * @brief Authoritative single source of truth for robot link CAD-frame world transforms and velocities.
 */

#pragma once

#include "Core/ECS/Core/Scene.h"
#include "Physics/JoltContext.h"
#include <glm/vec3.hpp>
#include <glm/gtc/quaternion.hpp>

namespace FRCBananaSim::Robot
{
    /**
     * @struct LinkTransform
     * @brief Authoritative 6-DOF world pose and spatial velocities of a link in CAD frame (NWU).
     */
    struct LinkTransform
    {
        glm::vec3 position{ 0.0f };
        glm::quat rotation{ 1.0f, 0.0f, 0.0f, 0.0f };
        glm::vec3 linearVelocity{ 0.0f };
        glm::vec3 angularVelocity{ 0.0f };
    };

    /**
     * @class LinkFrame
     * @brief Static utility providing authoritative world transforms for robot links, mechanisms,
     *        sensors, and driven rollers across physics, control, and rendering subsystems.
     */
    class LinkFrame
    {
    public:
        /**
         * @brief Computes the authoritative world pose and velocity of linkEntity in the CAD frame.
         * @param scene The active ECS scene.
         * @param linkEntity The entity representing the link.
         * @param joltContext Pointer to active JoltContext (optional, queries rigid body if present).
         * @return LinkTransform containing position, orientation, and spatial velocities in world NWU space.
         */
        static LinkTransform GetWorld(
            const Core::ECS::Core::Scene& scene,
            Core::ECS::Core::Entity linkEntity,
            const Physics::JoltContext* joltContext = nullptr);

        /**
         * @brief Computes the world pose and velocity of a local point offset in link CAD space.
         * @param scene The active ECS scene.
         * @param linkEntity The entity representing the link.
         * @param localOffset Translation offset in link local CAD coordinates.
         * @param joltContext Pointer to active JoltContext.
         * @return LinkTransform evaluated at the local offset.
         */
        static LinkTransform GetWorld(
            const Core::ECS::Core::Scene& scene,
            Core::ECS::Core::Entity linkEntity,
            const glm::vec3& localOffset,
            const Physics::JoltContext* joltContext);

        /**
         * @brief Computes the world pose and velocity of a local point and orientation offset in link CAD space.
         * @param scene The active ECS scene.
         * @param linkEntity The entity representing the link.
         * @param localOffset Translation offset in link local CAD coordinates.
         * @param localRotation Orientation offset in link local CAD coordinates.
         * @param joltContext Pointer to active JoltContext.
         * @return LinkTransform evaluated at the local offset.
         */
        static LinkTransform GetWorld(
            const Core::ECS::Core::Scene& scene,
            Core::ECS::Core::Entity linkEntity,
            const glm::vec3& localOffset,
            const glm::quat& localRotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
            const Physics::JoltContext* joltContext = nullptr);

        /**
         * @brief Evaluates the linear velocity at an arbitrary world-space point on the link.
         * @param scene The active ECS scene.
         * @param linkEntity The entity representing the link.
         * @param worldPoint Point in world space.
         * @param joltContext Pointer to active JoltContext.
         * @return Linear velocity vector in m/s at worldPoint.
         */
        static glm::vec3 GetPointVelocity(
            const Core::ECS::Core::Scene& scene,
            Core::ECS::Core::Entity linkEntity,
            const glm::vec3& worldPoint,
            const Physics::JoltContext* joltContext = nullptr);

        /**
         * @brief Converts a desired CAD link world transform into the corresponding Jolt body position and rotation.
         * @param scene The active ECS scene.
         * @param linkEntity The entity representing the link.
         * @param linkWorldPos Desired link origin position in world space.
         * @param linkWorldRot Desired link orientation in world space.
         * @param outBodyPos Resulting Jolt body position.
         * @param outBodyRot Resulting Jolt body orientation.
         */
        static void ToBodyPose(
            const Core::ECS::Core::Scene& scene,
            Core::ECS::Core::Entity linkEntity,
            const glm::vec3& linkWorldPos,
            const glm::quat& linkWorldRot,
            glm::vec3& outBodyPos,
            glm::quat& outBodyRot);

        /**
         * @brief Converts a desired CAD link linear and angular velocity into Jolt body linear velocity.
         * @param scene The active ECS scene.
         * @param linkEntity The entity representing the link.
         * @param linkLinVel Desired link origin linear velocity.
         * @param linkAngVel Link angular velocity.
         * @return Jolt body linear velocity vector.
         */
        static glm::vec3 ToBodyLinearVelocity(
            const Core::ECS::Core::Scene& scene,
            Core::ECS::Core::Entity linkEntity,
            const glm::vec3& linkLinVel,
            const glm::vec3& linkAngVel);
    };
}
