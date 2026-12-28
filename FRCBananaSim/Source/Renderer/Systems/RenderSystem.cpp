/**
 * @file RenderSystem.cpp
 * @brief Implementation of the ECS render system pass feeding Block 9 Renderer frame passes.
 */

#include "Renderer/Systems/RenderSystem.h"
#include "Renderer/Renderer.h"
#include "Renderer/Components/MeshComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/HierarchyComponent.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Telemetry/SliceProfileStats.h"

#include <glm/gtc/matrix_transform.hpp>

#include <cmath>

namespace FRCBananaSim::Renderer::Systems
{
    using Core::ECS::Scene;
    using Core::ECS::Entity;
    using Core::ECS::Components::HierarchyComponent;
    using Core::ECS::Components::WorldTransformComponent;
    using Physics::Components::RigidBodyComponent;
    using Components::MeshComponent;
    using Components::PrimitiveShape;

    namespace
    {
        void ResolveEntityVelocity(
            Scene& scene,
            Entity e,
            const WorldTransformComponent& wt,
            glm::vec3& outLinVel,
            glm::vec3& outAngVel)
        {
            Entity cur = e;
            for (int depth = 0; depth < 8 && cur != Core::ECS::invalidEntity; ++depth)
            {
                if (auto* rb = scene.GetComponent<RigidBodyComponent>(cur))
                {
                    if (glm::dot(rb->linearVelocity, rb->linearVelocity) > 1e-10f
                        || glm::dot(rb->angularVelocity, rb->angularVelocity) > 1e-10f)
                    {
                        glm::vec3 rbPos = wt.worldPosition;
                        if (cur != e)
                        {
                            if (auto* pwt = scene.GetComponent<WorldTransformComponent>(cur))
                            {
                                rbPos = pwt->worldPosition;
                            }
                        }
                        outLinVel = rb->linearVelocity + glm::cross(rb->angularVelocity, wt.worldPosition - rbPos);
                        outAngVel = rb->angularVelocity;
                    }
                    return;
                }
                auto* hc = scene.GetComponent<HierarchyComponent>(cur);
                if (!hc) break;
                cur = hc->parent;
            }
        }
    } // namespace

    RenderSystem::RenderSystem(Scene& scene, Renderer& renderer)
        : ISystem(scene)
        , renderer(renderer)
    {}

    void RenderSystem::BuildSubmission(RenderFrameSubmission& submission)
    {
        for (auto& bucket : opaqueBuckets_) bucket.clear();
        for (auto& bucket : translucentBuckets_) bucket.clear();
        opaqueGlbs_.clear();
        translucentGlbs_.clear();

        auto buildInstance = [](
            const MeshComponent& mesh,
            const WorldTransformComponent& wt,
            const glm::vec3& linVel,
            const glm::vec3& angVel) -> PrimitiveInstance
        {
            const glm::mat3 rotMat = glm::mat3_cast(wt.worldRotation);
            const glm::vec3& s = wt.worldScale;
            PrimitiveInstance inst;
            inst.model[0] = glm::vec4(rotMat[0] * s.x, 0.0f);
            inst.model[1] = glm::vec4(rotMat[1] * s.y, 0.0f);
            inst.model[2] = glm::vec4(rotMat[2] * s.z, 0.0f);
            inst.model[3] = glm::vec4(wt.worldPosition, 1.0f);

            const glm::vec3 invS(
                std::abs(s.x) > 1e-6f ? (1.0f / s.x) : 1.0f,
                std::abs(s.y) > 1e-6f ? (1.0f / s.y) : 1.0f,
                std::abs(s.z) > 1e-6f ? (1.0f / s.z) : 1.0f);
            inst.normalMatrix[0] = rotMat[0] * invS.x;
            inst.normalMatrix[1] = rotMat[1] * invS.y;
            inst.normalMatrix[2] = rotMat[2] * invS.z;
            inst.color = glm::vec4(mesh.color, mesh.alpha);
            inst.linearVelocity = linVel;
            inst.angularVelocity = angVel;
            return inst;
        };

        scene.Each<MeshComponent, WorldTransformComponent>(
            [&](Entity e, MeshComponent& mesh, WorldTransformComponent& wt)
        {
            if (mesh.alpha <= 0.001f)
            {
                return;
            }
            glm::vec3 linVel(0.0f);
            glm::vec3 angVel(0.0f);
            ResolveEntityVelocity(scene, e, wt, linVel, angVel);

            if (mesh.shape == PrimitiveShape::GlbMesh)
            {
                if (mesh.alpha < 0.999f)
                {
                    translucentGlbs_.push_back({ mesh, wt, linVel, angVel });
                }
                else
                {
                    opaqueGlbs_.push_back({ mesh, wt, linVel, angVel });
                }
                return;
            }

            const size_t shapeIdx = static_cast<size_t>(mesh.shape);
            if (shapeIdx >= opaqueBuckets_.size())
            {
                return;
            }

            PrimitiveInstance inst = buildInstance(mesh, wt, linVel, angVel);
            if (mesh.alpha < 0.999f)
            {
                translucentBuckets_[shapeIdx].push_back(inst);
            }
            else
            {
                opaqueBuckets_[shapeIdx].push_back(inst);
            }
        });

        submission.opaquePrimitives.clear();
        submission.translucentPrimitives.clear();
        submission.opaqueGlbs.clear();
        submission.translucentGlbs.clear();
        submission.extraTriangles = extraTriangles_;
        submission.aprilTagQuads = aprilTagQuads_;
        for (size_t i = 0; i < opaqueBuckets_.size(); ++i)
        {
            if (!opaqueBuckets_[i].empty())
            {
                submission.opaquePrimitives.push_back({
                    static_cast<PrimitiveShape>(i),
                    opaqueBuckets_[i].data(),
                    opaqueBuckets_[i].size()
                });
            }
            if (!translucentBuckets_[i].empty())
            {
                submission.translucentPrimitives.push_back({
                    static_cast<PrimitiveShape>(i),
                    translucentBuckets_[i].data(),
                    translucentBuckets_[i].size()
                });
            }
        }
        for (const auto& entry : opaqueGlbs_)
        {
            submission.opaqueGlbs.push_back({
                entry.mesh.glbAssetPath,
                entry.mesh.assetScopeKey,
                entry.transform.worldPosition,
                entry.transform.worldRotation,
                entry.transform.worldScale,
                glm::vec4(entry.mesh.color, entry.mesh.alpha),
                entry.linearVelocity,
                entry.angularVelocity
            });
        }
        submission.extraTriangles = extraTriangles_;
        submission.aprilTagQuads = aprilTagQuads_;
        for (const auto& entry : translucentGlbs_)
        {
            submission.translucentGlbs.push_back({
                entry.mesh.glbAssetPath,
                entry.mesh.assetScopeKey,
                entry.transform.worldPosition,
                entry.transform.worldRotation,
                entry.transform.worldScale,
                glm::vec4(entry.mesh.color, entry.mesh.alpha),
                entry.linearVelocity,
                entry.angularVelocity
            });
        }
    }

    void RenderSystem::RenderUpdate()
    {
        SIM_PROFILE_SCOPE("RenderSystem::RenderUpdate");
        const bool prof = Telemetry::SliceProfiler::IsFrameEnabled();
        auto& profStats = Telemetry::SliceProfiler::Mutable();
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.renderBuildSubmission1Ns);
            BuildSubmission(lastSubmission_);
        }
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.renderSceneFrameNs);
            renderer.RenderSceneFrame(lastSubmission_);
        }
    }
}
