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

#include <cmath>
#include <glm/gtc/quaternion.hpp>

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

    JointKinematicsSystem::JointKinematicsSystem(Core::ECS::Core::Scene& scene)
        : ISystem(scene)
    {}

    JointKinematicsSystem::~JointKinematicsSystem() = default;

    void JointKinematicsSystem::BuildTopologicalCache()
    {
        orderedJoints_.clear();
        pendingScratch_.clear();
        Entity maxChildEntity = 0;

        auto considerJoint = [&](Entity entity, JointComponent& joint)
        {
            if (joint.isLoopClosure || joint.childEntity == invalidEntity)
            {
                return;
            }
            if (!scene.GetComponent<TransformComponent>(joint.childEntity))
            {
                return;
            }
            pendingScratch_.push_back({ entity, &joint });
            if (joint.childEntity > maxChildEntity)
            {
                maxChildEntity = joint.childEntity;
            }
        };

        if (!ownedEntities_.empty())
        {
            for (Entity entity : ownedEntities_)
            {
                if (auto* joint = scene.GetComponent<JointComponent>(entity))
                {
                    considerJoint(entity, *joint);
                }
            }
        }
        else
        {
            scene.Each<JointComponent>([&](Entity entity, JointComponent& joint)
            {
                if (!IsEntityOwned(entity))
                {
                    return;
                }
                considerJoint(entity, joint);
            });
        }

        const std::size_t maskSize = static_cast<std::size_t>(maxChildEntity) + 1;
        childMask_.assign(maskSize, 0);
        resolvedMask_.assign(maskSize, 0);
        for (const auto& p : pendingScratch_)
        {
            childMask_[p.joint->childEntity] = 1;
        }

        // Capture rest poses once, at spawn state (q = restPosition).
        for (auto& p : pendingScratch_)
        {
            JointComponent& joint = *p.joint;
            if (!joint.restCaptured)
            {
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
        }

        orderedJoints_.reserve(pendingScratch_.size());
        for (size_t pass = 0; pass <= pendingScratch_.size(); ++pass)
        {
            bool progressed = false;
            for (auto& p : pendingScratch_)
            {
                JointComponent& joint = *p.joint;
                if (resolvedMask_[joint.childEntity] != 0)
                {
                    continue;
                }
                const bool parentPending = joint.parentEntity != invalidEntity &&
                    joint.parentEntity < childMask_.size() &&
                    childMask_[joint.parentEntity] != 0 &&
                    resolvedMask_[joint.parentEntity] == 0;
                if (parentPending)
                {
                    continue;
                }

                const glm::quat rParentNorm = glm::normalize(joint.restParentRotation);
                const glm::quat rParentInv = glm::inverse(rParentNorm);
                const glm::quat rChildNorm = glm::normalize(joint.restChildRotation);
                const glm::vec3 axisNorm = glm::length(joint.restAxisWorld) > 1e-6f
                    ? glm::normalize(joint.restAxisWorld) : glm::vec3(0.0f, 1.0f, 0.0f);

                OrderedJointEntry entry;
                entry.jointEntity = p.jointEntity;
                entry.childEntity = joint.childEntity;
                entry.parentEntity = joint.parentEntity;
                entry.restParentRelChildPos = rParentInv * (joint.restChildPosition - joint.restParentPosition);
                entry.restParentRelChildRot = glm::normalize(rParentInv * rChildNorm);
                entry.restLocalAnchor = rParentInv * (joint.restAnchorWorld - joint.restParentPosition);
                entry.restLocalAxis = rParentInv * axisNorm;
                orderedJoints_.push_back(entry);

                resolvedMask_[joint.childEntity] = 1;
                progressed = true;
            }
            if (!progressed)
            {
                break;
            }
        }

        cachedJointComponentCount_ = scene.GetComponentCount<JointComponent>();
        topoCacheValid_ = true;
    }

    void JointKinematicsSystem::FixedUpdate(double /*dt*/)
    {
        SIM_PROFILE_SCOPE("JointKinematicsSystem::FixedUpdate");

        const std::size_t currentJointCount = scene.GetComponentCount<JointComponent>();
        if (!topoCacheValid_ || currentJointCount != cachedJointComponentCount_)
        {
            BuildTopologicalCache();
        }

        for (size_t idx = 0; idx < orderedJoints_.size(); ++idx)
        {
            OrderedJointEntry& oj = orderedJoints_[idx];
            JointComponent* jointPtr = scene.GetComponent<JointComponent>(oj.jointEntity);
            if (!jointPtr || jointPtr->isLoopClosure || jointPtr->childEntity != oj.childEntity ||
                jointPtr->parentEntity != oj.parentEntity)
            {
                BuildTopologicalCache();
                break;
            }
            JointComponent& joint = *jointPtr;
            if (!joint.restCaptured)
            {
                BuildTopologicalCache();
                break;
            }
        }

        for (const auto& oj : orderedJoints_)
        {
            JointComponent* jointPtr = scene.GetComponent<JointComponent>(oj.jointEntity);
            auto* childT = scene.GetComponent<TransformComponent>(oj.childEntity);
            if (!jointPtr || !childT)
            {
                continue;
            }
            const JointComponent& joint = *jointPtr;

            auto* parentT = (oj.parentEntity != invalidEntity)
                ? scene.GetComponent<TransformComponent>(oj.parentEntity) : nullptr;
            const glm::vec3 parentPos = parentT ? parentT->position : glm::vec3(0.0f);
            const glm::quat parentRotNorm = parentT
                ? glm::normalize(parentT->rotation)
                : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);

            const float q = joint.currentPosition - joint.restPosition;
            glm::vec3 localChildPos = oj.restParentRelChildPos;
            glm::quat localChildRot = oj.restParentRelChildRot;
            if (joint.type == JointType::Hinge && std::abs(q) > 1e-9f)
            {
                const glm::quat qRot = glm::angleAxis(q, oj.restLocalAxis);
                localChildRot = qRot * localChildRot;
                localChildPos = oj.restLocalAnchor + (qRot * (localChildPos - oj.restLocalAnchor));
            }
            else if (joint.type == JointType::Slider && std::abs(q) > 1e-9f)
            {
                localChildPos += oj.restLocalAxis * q;
            }

            const glm::vec3 childPos = parentPos + (parentRotNorm * localChildPos);
            const glm::quat childRot = glm::normalize(parentRotNorm * localChildRot);
            childT->position = childPos;
            childT->rotation = childRot;
            if (auto* wt = scene.GetComponent<WorldTransformComponent>(oj.childEntity))
            {
                wt->worldPosition = childPos;
                wt->worldRotation = childRot;
            }

            // Link velocity from parent motion plus joint rate, for
            // roller/sensor point-velocity queries. The Jolt body is a
            // kinematic collider pushed to this pose by PhysicsSystem.
            if (auto* rb = scene.GetComponent<RigidBodyComponent>(oj.childEntity))
            {
                rb->motionType = BodyMotionType::Kinematic;
                glm::vec3 parentLinVel(0.0f);
                glm::vec3 parentAngVel(0.0f);
                if (oj.parentEntity != invalidEntity)
                {
                    if (auto* parentRb = scene.GetComponent<RigidBodyComponent>(oj.parentEntity))
                    {
                        parentLinVel = parentRb->linearVelocity;
                        parentAngVel = parentRb->angularVelocity;
                    }
                }
                const float dq = joint.currentVelocity;
                glm::vec3 linVel = parentLinVel + glm::cross(parentAngVel, childPos - parentPos);
                glm::vec3 angVel = parentAngVel;
                if (joint.type == JointType::Hinge && std::abs(dq) > 1e-9f)
                {
                    const glm::vec3 axisWorld = parentRotNorm * oj.restLocalAxis;
                    const glm::vec3 anchorWorld = parentPos + (parentRotNorm * oj.restLocalAnchor);
                    angVel += axisWorld * dq;
                    linVel += glm::cross(axisWorld * dq, childPos - anchorWorld);
                }
                else if (joint.type == JointType::Slider && std::abs(dq) > 1e-9f)
                {
                    const glm::vec3 axisWorld = parentRotNorm * oj.restLocalAxis;
                    linVel += axisWorld * dq;
                }
                rb->linearVelocity = linVel;
                rb->angularVelocity = angVel;
            }
        }
    }
}
