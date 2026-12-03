/**
 * @file LinkFrame.cpp
 * @brief Implementation of authoritative robot link CAD-frame world transform queries.
 */

#include "Robot/LinkFrame.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Core/ECS/Components/TransformComponent.h"

#include <Jolt/Physics/Body/BodyInterface.h>
#include <glm/gtc/quaternion.hpp>

namespace FRCBananaSim::Robot
{
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;
    using namespace Physics::Components;

    LinkTransform LinkFrame::GetWorld(
        const Scene& scene,
        Entity linkEntity,
        const Physics::JoltContext* joltContext)
    {
        LinkTransform result;

        if (linkEntity == invalidEntity || !scene.IsEntityValid(linkEntity))
        {
            return result;
        }

        auto* rb = scene.GetComponent<RigidBodyComponent>(linkEntity);
        auto* col = scene.GetComponent<ColliderComponent>(linkEntity);

        if (rb && !rb->bodyID.IsInvalid() && joltContext && joltContext->IsInitialized())
        {
            const JPH::BodyInterface& bi = joltContext->GetBodyInterface();
            if (bi.IsAdded(rb->bodyID))
            {
                JPH::RVec3 jp = bi.GetPosition(rb->bodyID);
                JPH::Quat jq = bi.GetRotation(rb->bodyID);
                JPH::Vec3 jv = bi.GetLinearVelocity(rb->bodyID);
                JPH::Vec3 ja = bi.GetAngularVelocity(rb->bodyID);

                result.position = glm::vec3(
                    static_cast<float>(jp.GetX()),
                    static_cast<float>(jp.GetY()),
                    static_cast<float>(jp.GetZ()));
                result.rotation = glm::quat(jq.GetW(), jq.GetX(), jq.GetY(), jq.GetZ());
                result.linearVelocity = glm::vec3(jv.GetX(), jv.GetY(), jv.GetZ());
                result.angularVelocity = glm::vec3(ja.GetX(), ja.GetY(), ja.GetZ());

                // For legacy single primitive bodies without custom CoM, Jolt body was centered on collider.
                // Invert collider local offset and rotation to recover the CAD link frame origin.
                if (col && !col->IsCompound() && !rb->hasCustomCenterOfMass)
                {
                    result.rotation = glm::normalize(result.rotation * glm::inverse(col->localRotation));
                    glm::vec3 worldOffset = result.rotation * col->localOffset;
                    result.position -= worldOffset;
                    result.linearVelocity -= glm::cross(result.angularVelocity, worldOffset);
                }

                return result;
            }
        }

        // Fallback to ECS transform components
        auto* wt = scene.GetComponent<WorldTransformComponent>(linkEntity);
        auto* tc = scene.GetComponent<TransformComponent>(linkEntity);

        if (wt)
        {
            result.position = wt->worldPosition;
            result.rotation = wt->worldRotation;
        }
        else if (tc)
        {
            result.position = tc->position;
            result.rotation = tc->rotation;
        }

        return result;
    }

    LinkTransform LinkFrame::GetWorld(
        const Scene& scene,
        Entity linkEntity,
        const glm::vec3& localOffset,
        const Physics::JoltContext* joltContext)
    {
        return GetWorld(scene, linkEntity, localOffset, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), joltContext);
    }

    LinkTransform LinkFrame::GetWorld(
        const Scene& scene,
        Entity linkEntity,
        const glm::vec3& localOffset,
        const glm::quat& localRotation,
        const Physics::JoltContext* joltContext)
    {
        LinkTransform link = GetWorld(scene, linkEntity, joltContext);
        LinkTransform result;

        result.position = link.position + (link.rotation * localOffset);
        result.rotation = glm::normalize(link.rotation * localRotation);
        result.linearVelocity = link.linearVelocity + glm::cross(link.angularVelocity, link.rotation * localOffset);
        result.angularVelocity = link.angularVelocity;

        return result;
    }

    glm::vec3 LinkFrame::GetPointVelocity(
        const Scene& scene,
        Entity linkEntity,
        const glm::vec3& worldPoint,
        const Physics::JoltContext* joltContext)
    {
        if (linkEntity == invalidEntity || !scene.IsEntityValid(linkEntity))
        {
            return glm::vec3(0.0f);
        }

        auto* rb = scene.GetComponent<RigidBodyComponent>(linkEntity);
        if (rb && !rb->bodyID.IsInvalid() && joltContext && joltContext->IsInitialized())
        {
            const JPH::BodyInterface& bi = joltContext->GetBodyInterface();
            if (bi.IsAdded(rb->bodyID))
            {
                JPH::Vec3 pv = bi.GetPointVelocity(rb->bodyID, JPH::RVec3(worldPoint.x, worldPoint.y, worldPoint.z));
                return glm::vec3(pv.GetX(), pv.GetY(), pv.GetZ());
            }
        }

        LinkTransform link = GetWorld(scene, linkEntity, joltContext);
        return link.linearVelocity + glm::cross(link.angularVelocity, worldPoint - link.position);
    }

    void LinkFrame::ToBodyPose(
        const Scene& scene,
        Entity linkEntity,
        const glm::vec3& linkWorldPos,
        const glm::quat& linkWorldRot,
        glm::vec3& outBodyPos,
        glm::quat& outBodyRot)
    {
        outBodyPos = linkWorldPos;
        outBodyRot = linkWorldRot;

        if (linkEntity == invalidEntity || !scene.IsEntityValid(linkEntity))
        {
            return;
        }

        auto* rb = scene.GetComponent<RigidBodyComponent>(linkEntity);
        auto* col = scene.GetComponent<ColliderComponent>(linkEntity);

        if (col && !col->IsCompound() && (!rb || !rb->hasCustomCenterOfMass))
        {
            outBodyPos += linkWorldRot * col->localOffset;
            outBodyRot = glm::normalize(linkWorldRot * col->localRotation);
        }
    }

    glm::vec3 LinkFrame::ToBodyLinearVelocity(
        const Scene& scene,
        Entity linkEntity,
        const glm::vec3& linkLinVel,
        const glm::vec3& linkAngVel)
    {
        if (linkEntity == invalidEntity || !scene.IsEntityValid(linkEntity))
        {
            return linkLinVel;
        }

        auto* rb = scene.GetComponent<RigidBodyComponent>(linkEntity);
        auto* col = scene.GetComponent<ColliderComponent>(linkEntity);

        if (col && !col->IsCompound() && (!rb || !rb->hasCustomCenterOfMass))
        {
            auto* tc = scene.GetComponent<TransformComponent>(linkEntity);
            glm::quat rot = tc ? tc->rotation : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            glm::vec3 worldOffset = rot * col->localOffset;
            return linkLinVel + glm::cross(linkAngVel, worldOffset);
        }

        return linkLinVel;
    }
}
