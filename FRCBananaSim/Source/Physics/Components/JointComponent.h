/**
 * @file JointComponent.h
 * @brief Pure kinematic joint definition between two robot links.
 *
 * Mechanism motion is simulated by the ODE plant models
 * (Robot/Mechanisms/Model/MechanismPlantModels) in the mechanism systems.
 * This component only describes the joint geometry (parent/child, anchor,
 * axis, limits) and mirrors the authoritative mechanism state
 * (currentPosition/currentAngle/currentVelocity) so sensors, encoders, and
 * forward kinematics can read it. There is no Jolt constraint: link poses
 * are computed by JointKinematicsSystem from mechanism state, and the
 * links' Jolt bodies are kinematic colliders pushed to those poses.
 */

#pragma once

#include "Core/ECS/Core/Entity.h"

#include <glm/vec3.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cstdint>

namespace FRCBananaSim::Physics::Components
{
    /**
     * @enum JointType
     * @brief Mechanical degrees of freedom for the joint.
     */
    enum class JointType : uint8_t
    {
        Hinge = 0,  ///< 1 rotational degree of freedom (arm, wrist, turret).
        Slider = 1, ///< 1 translational degree of freedom (elevator stage).
        Fixed = 2   ///< 0 degrees of freedom (rigid mounting).
    };

    /**
     * @struct JointComponent
     * @brief Kinematic joint geometry plus mirrored mechanism state.
     *
     * Anchors/axes are stored in world space at spawn (rest) pose.
     * JointKinematicsSystem captures the rest parent/child poses on first
     * use (or the assembler fills them in) and evaluates
     *   childWorld = parentWorld * parentRest^-1 * jointMotion(q) * childRest
     * where jointMotion rotates about (restAnchorWorld, restAxisWorld) for a
     * hinge and translates along restAxisWorld for a slider.
     */
    struct JointComponent
    {
        JointType type = JointType::Hinge;

        Core::ECS::Core::Entity parentEntity = Core::ECS::Core::invalidEntity; ///< Parent link (or invalidEntity for world).
        Core::ECS::Core::Entity childEntity = Core::ECS::Core::invalidEntity;  ///< Child link driven through this joint.

        // Anchor points and axes in world space at spawn (rest) pose.
        glm::vec3 parentAnchor{ 0.0f, 0.0f, 0.0f };
        glm::vec3 childAnchor{ 0.0f, 0.0f, 0.0f };
        glm::vec3 parentAxis{ 0.0f, 1.0f, 0.0f };
        glm::vec3 childAxis{ 0.0f, 1.0f, 0.0f };
        glm::vec3 parentNormal{ 1.0f, 0.0f, 0.0f };
        glm::vec3 childNormal{ 1.0f, 0.0f, 0.0f };

        // Travel limits (rad for Hinge, meters for Slider). Enforced by the
        // ODE plant models as hard stops, not by a constraint solver.
        bool hasLimits = false;
        float minLimit = -3.14159265f;
        float maxLimit = 3.14159265f;

        /// Loop-closure joints (four-bar coupler) do not drive FK; the
        /// follower/coupler poses come from their tree joints and closure
        /// error is measured, not solved.
        bool isLoopClosure = false;

        // Mirrored mechanism state, written by the mechanism systems from
        // their ODE plant state each tick. Read by sensors/encoders/FK.
        float currentPosition = 0.0f;   ///< Joint coordinate q (rad hinge, m slider).
        float currentAngle = 0.0f;      ///< Hinge alias of currentPosition.
        float unwrappedAngle = 0.0f;    ///< Continuous multi-turn hinge angle.
        float currentVelocity = 0.0f;   ///< dq/dt (rad/s hinge, m/s slider).

        // Rest-pose capture for forward kinematics.
        bool restCaptured = false;
        glm::vec3 restParentPosition{ 0.0f, 0.0f, 0.0f };
        glm::quat restParentRotation{ 1.0f, 0.0f, 0.0f, 0.0f };
        glm::vec3 restChildPosition{ 0.0f, 0.0f, 0.0f };
        glm::quat restChildRotation{ 1.0f, 0.0f, 0.0f, 0.0f };
        glm::vec3 restAnchorWorld{ 0.0f, 0.0f, 0.0f };
        glm::vec3 restAxisWorld{ 0.0f, 1.0f, 0.0f };
        float restPosition = 0.0f; ///< Joint coordinate at rest capture; FK uses q - restPosition.

        /** Sets anchor/axis from world-space spawn coordinates. */
        void SetWorldSpace(const glm::vec3& worldPivot, const glm::vec3& worldAxis);

        /** Sets a slider anchor/axis and travel limits from world-space spawn coordinates. */
        void SetWorldSpaceSlider(const glm::vec3& worldAnchor, const glm::vec3& worldSliderAxis,
            float minTravelM, float maxTravelM);

        /** Writes mechanism state into the mirrored joint fields. */
        void SetState(double position, double velocity)
        {
            currentPosition = static_cast<float>(position);
            currentAngle = static_cast<float>(position);
            unwrappedAngle = static_cast<float>(position);
            currentVelocity = static_cast<float>(velocity);
        }
    };
}
