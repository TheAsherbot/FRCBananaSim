/**
 * @file RenderSystem.cpp
 * @brief Implementation of the ECS render system pass feeding Block 9 Renderer frame passes.
 */

#include "Renderer/Systems/RenderSystem.h"
#include "Renderer/Renderer.h"
#include "Renderer/Components/MeshComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"

#include <glm/gtc/matrix_transform.hpp>

#include <cmath>

namespace FRCBananaSim::Renderer::Systems
{
    using Core::ECS::Scene;
    using Core::ECS::Entity;
    using Core::ECS::Components::WorldTransformComponent;
    using Components::MeshComponent;
    using Components::PrimitiveShape;

    RenderSystem::RenderSystem(Scene& scene, Renderer& renderer)
        : ISystem(scene)
        , renderer(renderer)
    {}

    void RenderSystem::RenderUpdate()
    {
        SIM_PROFILE_SCOPE("RenderSystem::RenderUpdate");

        for (auto& bucket : opaqueBuckets_) bucket.clear();
        for (auto& bucket : translucentBuckets_) bucket.clear();
        opaqueGlbs_.clear();
        translucentGlbs_.clear();

        auto buildInstance = [](const MeshComponent& mesh, const WorldTransformComponent& wt) -> PrimitiveInstance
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
            return inst;
        };

        scene.Each<MeshComponent, WorldTransformComponent>(
            [&](Entity, MeshComponent& mesh, WorldTransformComponent& wt)
        {
            if (mesh.alpha <= 0.001f)
            {
                return;
            }
            if (mesh.shape == PrimitiveShape::GlbMesh)
            {
                if (mesh.alpha < 0.999f)
                {
                    translucentGlbs_.push_back({ mesh, wt });
                }
                else
                {
                    opaqueGlbs_.push_back({ mesh, wt });
                }
                return;
            }

            const size_t shapeIdx = static_cast<size_t>(mesh.shape);
            if (shapeIdx >= opaqueBuckets_.size())
            {
                return;
            }

            PrimitiveInstance inst = buildInstance(mesh, wt);
            if (mesh.alpha < 0.999f)
            {
                translucentBuckets_[shapeIdx].push_back(inst);
            }
            else
            {
                opaqueBuckets_[shapeIdx].push_back(inst);
            }
        });

        RenderFrameSubmission submission;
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
                glm::vec4(entry.mesh.color, entry.mesh.alpha)
            });
        }
        for (const auto& entry : translucentGlbs_)
        {
            submission.translucentGlbs.push_back({
                entry.mesh.glbAssetPath,
                entry.mesh.assetScopeKey,
                entry.transform.worldPosition,
                entry.transform.worldRotation,
                entry.transform.worldScale,
                glm::vec4(entry.mesh.color, entry.mesh.alpha)
            });
        }

        renderer.RenderSceneFrame(submission);
    }
}
