/**
 * @file JointKinematicsSystem.cpp
 * @brief Forward kinematics: link pose = parent pose composed with the
 * joint motion from authoritative ODE mechanism state.
 */

#include "Physics/Systems/JointKinematicsSystem.h"
#include "Physics/Components/JointComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <unordered_map>
#include <unordered_set>

namespace FRCBananaSim::Physics::Components
{
    void JointComponent::SetWorldSpace(const glm::vec3& worldPivot, const glm::vec3& worldAxis)
    {
        parentAnchor = worldPivot;
        childAnchor = worldPivot;
        parentAxis = glm::length(worldAxis) > 1e-6f ? glm::normalize(worldAxis) : glm::vec3(0.0f, 1.0f, 0.0f);
        childAxis = parentAxis;

        glm::vec3 refVector = (std::abs(parentAxis.y) < 0.9f)
            ? glm::vec3(0.0f, 1.0f, 0.0f)
            : glm::vec3(0.0f, 0.0f, 1.0f);
        parentNormal = glm::normalize(refVector - parentAxis * glm::dot(parentAxis, refVector));
        childNormal = parentNormal;
    }

    void JointComponent::SetWorldSpaceSlider(const glm::vec3& worldAnchor, const glm::vec3& worldSliderAxis,
        float minTravelM, float maxTravelM)
    {
        type = JointType::Slider;
        SetWorldSpace(worldAnchor, worldSliderAxis);
        hasLimits = true;
        minLimit = minTravelM;
        maxLimit = maxTravelM;
    }
}

namespace FRCBananaSim::Physics::Systems
{
    using Components::JointComponent;
    using Components::JointType;
    using Components::RigidBodyComponent;
    using Components::BodyMotionType;
    using Core::ECS::Components::TransformComponent;
    using Core::ECS::Components::WorldTransformComponent;
    using Core::ECS::Core::Entity;
    using Core::ECS::Core::invalidEntity;

    namespace
    {
        glm::mat4 PoseMatrix(const glm::vec3& pos, const glm::quat& rot)
        {
            glm::mat4 m = glm::mat4_cast(glm::normalize(rot));
            m[3] = glm::vec4(pos, 1.0f);
            return m;
        }
    }

    JointKinematicsSystem::JointKinematicsSystem(Core::ECS::Core::Scene& scene)
        : ISystem(scene)
    {}

    JointKinematicsSystem::~JointKinematicsSystem() = default;

    void JointKinematicsSystem::FixedUpdate(double /*dt*/)
    {
        SIM_PROFILE_SCOPE("JointKinematicsSystem::FixedUpdate");

        struct PendingJoint
        {
            Entity jointEntity;
            JointComponent* joint;
        };
        std::vector<PendingJoint> pending;
        std::unordered_set<Entity> childEntities;

        for (auto entity : scene.Query<JointComponent>())
        {
            if (!ownedEntities.empty() && !ownedEntities.contains(entity))
            {
                continue;
            }
            auto* joint = scene.GetComponent<JointComponent>(entity);
            if (!joint || joint->isLoopClosure || joint->childEntity == invalidEntity)
            {
                continue;
            }
            if (!scene.GetComponent<TransformComponent>(joint->childEntity))
            {
                continue;
            }
            pending.push_back({ entity, joint });
            childEntities.insert(joint->childEntity);
        }

        // Capture rest poses once, at spawn state (q = restPosition).
        for (auto& p : pending)
        {
            JointComponent& joint = *p.joint;
            if (joint.restCaptured)
            {
                continue;
            }
            auto* childT = scene.GetComponent<TransformComponent>(joint.childEntity);
            auto* parentT = joint.parentEntity != invalidEntity
                ? scene.GetComponent<TransformComponent>(joint.parentEntity) : nullptr;
            joint.restChildPosition = childT->position;
            joint.restChildRotation = childT->rotation;
            joint.restParentPosition = parentT ? parentT->position : glm::vec3(0.0f);
            joint.restParentRotation = parentT ? parentT->rotation : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            joint.restAnchorWorld = joint.parentAnchor;
            joint.restAxisWorld = glm::length(joint.parentAxis) > 1e-6f
                ? glm::normalize(joint.parentAxis) : glm::vec3(0.0f, 1.0f, 0.0f);
            joint.restPosition = joint.currentPosition;
            joint.restCaptured = true;
        }

        // Resolve in tree order: a joint is ready once its parent link is not
        // itself waiting on another joint this tick.
        std::unordered_set<Entity> resolvedChildren;
        for (size_t pass = 0; pass <= pending.size(); ++pass)
        {
            bool progressed = false;
            for (auto& p : pending)
            {
                JointComponent& joint = *p.joint;
                if (resolvedChildren.contains(joint.childEntity))
                {
                    continue;
                }
                const bool parentPending = joint.parentEntity != invalidEntity &&
                    childEntities.contains(joint.parentEntity) &&
                    !resolvedChildren.contains(joint.parentEntity);
                if (parentPending)
                {
                    continue;
                }

                auto* childT = scene.GetComponent<TransformComponent>(joint.childEntity);
                auto* parentT = joint.parentEntity != invalidEntity
                    ? scene.GetComponent<TransformComponent>(joint.parentEntity) : nullptr;
                const glm::vec3 parentPos = parentT ? parentT->position : glm::vec3(0.0f);
                const glm::quat parentRot = parentT ? parentT->rotation : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);

                const float q = joint.currentPosition - joint.restPosition;
                glm::mat4 motion(1.0f);
                if (joint.type == JointType::Hinge && std::abs(q) > 1e-9f)
                {
                    motion = glm::translate(glm::mat4(1.0f), joint.restAnchorWorld) *
                             glm::mat4_cast(glm::angleAxis(q, joint.restAxisWorld)) *
                             glm::translate(glm::mat4(1.0f), -joint.restAnchorWorld);
                }
                else if (joint.type == JointType::Slider && std::abs(q) > 1e-9f)
                {
                    motion = glm::translate(glm::mat4(1.0f), joint.restAxisWorld * q);
                }

                const glm::mat4 childWorld =
                    PoseMatrix(parentPos, parentRot) *
                    glm::inverse(PoseMatrix(joint.restParentPosition, joint.restParentRotation)) *
                    motion *
                    PoseMatrix(joint.restChildPosition, joint.restChildRotation);

                const glm::vec3 childPos(childWorld[3]);
                const glm::quat childRot = glm::normalize(glm::quat_cast(glm::mat3(childWorld)));
                childT->position = childPos;
                childT->rotation = childRot;
                if (auto* wt = scene.GetComponent<WorldTransformComponent>(joint.childEntity))
                {
                    wt->worldPosition = childPos;
                    wt->worldRotation = childRot;
                }

                // Link velocity from parent motion plus joint rate, for
                // roller/sensor point-velocity queries. The Jolt body is a
                // kinematic collider pushed to this pose by PhysicsSystem.
                if (auto* rb = scene.GetComponent<RigidBodyComponent>(joint.childEntity))
                {
                    rb->motionType = BodyMotionType::Kinematic;
                    glm::vec3 parentLinVel(0.0f);
                    glm::vec3 parentAngVel(0.0f);
                    if (joint.parentEntity != invalidEntity)
                    {
                        if (auto* parentRb = scene.GetComponent<RigidBodyComponent>(joint.parentEntity))
                        {
                            parentLinVel = parentRb->linearVelocity;
                            parentAngVel = parentRb->angularVelocity;
                        }
                    }
                    const glm::quat parentDeltaRot =
                        glm::normalize(parentRot * glm::inverse(joint.restParentRotation));
                    const glm::vec3 axisWorld = parentDeltaRot * joint.restAxisWorld;
                    const glm::vec3 anchorWorld = parentPos +
                        parentDeltaRot * (joint.restAnchorWorld - joint.restParentPosition);
                    const float dq = joint.currentVelocity;

                    glm::vec3 linVel = parentLinVel + glm::cross(parentAngVel, childPos - parentPos);
                    glm::vec3 angVel = parentAngVel;
                    if (joint.type == JointType::Hinge)
                    {
                        angVel += axisWorld * dq;
                        linVel += glm::cross(axisWorld * dq, childPos - anchorWorld);
                    }
                    else if (joint.type == JointType::Slider)
                    {
                        linVel += axisWorld * dq;
                    }
                    rb->linearVelocity = linVel;
                    rb->angularVelocity = angVel;
                }

                resolvedChildren.insert(joint.childEntity);
                progressed = true;
            }
            if (!progressed)
            {
                break;
            }
        }
    }
}
