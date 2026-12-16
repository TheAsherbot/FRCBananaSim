/**
 * @file RenderSystem.cpp
 * @brief Implementation of the ECS render system pass.
 */

#include "Renderer/Systems/RenderSystem.h"
#include "Renderer/Renderer.h"
#include "Renderer/Components/MeshComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"

#include <glm/gtc/matrix_transform.hpp>

namespace FRCBananaSim::Renderer::Systems
{
    using Core::ECS::Scene;
    using Core::ECS::Entity;
    using Core::ECS::Components::WorldTransformComponent;
    using Components::MeshComponent;
    using Components::PrimitiveShape;

    RenderSystem::RenderSystem(Scene& scene, Renderer& renderer)
        : ISystem(scene),
        renderer(renderer)
    {}

    void RenderSystem::RenderUpdate()
    {
        SIM_PROFILE_SCOPE("RenderSystem::RenderUpdate");

        for (auto& bucket : opaqueBuckets_) bucket.clear();
        opaqueGlbs_.clear();
        translucentMeshes_.clear();

        scene.Each<MeshComponent, WorldTransformComponent>(
            [&](Entity, MeshComponent& mesh, WorldTransformComponent& wt)
        {
            if (mesh.alpha <= 0.001f)
            {
                return;
            }
            if (mesh.alpha < 0.999f)
            {
                translucentMeshes_.push_back({ mesh, wt });
                return;
            }
            if (mesh.shape == PrimitiveShape::GlbMesh)
            {
                opaqueGlbs_.push_back({ mesh, wt });
                return;
            }

            const size_t shapeIdx = static_cast<size_t>(mesh.shape);
            if (shapeIdx >= opaqueBuckets_.size())
            {
                return;
            }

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
            opaqueBuckets_[shapeIdx].push_back(inst);
        });

        // Pass 1: Render all opaque primitives via GPU instancing (1 draw call per shape)
        for (size_t i = 0; i < opaqueBuckets_.size(); ++i)
        {
            if (!opaqueBuckets_[i].empty())
            {
                renderer.DrawPrimitiveInstanced(
                    static_cast<PrimitiveShape>(i),
                    opaqueBuckets_[i].data(),
                    opaqueBuckets_[i].size(),
                    true);
            }
        }

        for (const auto& entry : opaqueGlbs_)
        {
            renderer.DrawMesh(entry.mesh, entry.transform);
        }

        // Pass 2: Render transparent / translucent meshes with depth writes disabled
        for (const auto& entry : translucentMeshes_)
        {
            renderer.DrawMesh(entry.mesh, entry.transform);
        }
    }
}