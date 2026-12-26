/**
 * @file RenderSystem.h
 * @brief ECS system dispatching batched primitive and GLB draw calls through the Block 9 HDR/shadow/PBR pipeline.
 */

#pragma once

#include "Core/ECS/Core/System.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Renderer/Renderer.h"

#include <array>
#include <vector>

namespace FRCBananaSim::Renderer::Systems
{
    /**
     * @class RenderSystem
     * @brief Traverses visible entities and coordinates shadow, HDR PBR, and translucent passes with the Renderer.
     */
    class RenderSystem : public Core::ECS::ISystem
    {
    public:
        RenderSystem(Core::ECS::Core::Scene& scene, Renderer& renderer);

        void RenderUpdate() override;

        /** Builds the current frame's RenderFrameSubmission (including entity velocities and extra triangles). */
        void BuildSubmission(RenderFrameSubmission& outSubmission);

        /** Returns the most recent submission built by RenderUpdate(). */
        const RenderFrameSubmission& GetLastSubmission() const { return lastSubmission_; }

        /** Optional pointer to caller-managed extra triangles (indicator lights, nets) rendered inside the HDR/camera passes. */
        void SetExtraTriangles(const std::vector<SceneTriangleBatch>* tris) { extraTriangles_ = tris; }

        /** Optional pointer to caller-managed PBR AprilTag boards rendered inside the PBR/camera passes. */
        void SetAprilTagQuads(const std::vector<AprilTagQuadSubmission>* quads) { aprilTagQuads_ = quads; }

    private:
        Renderer& renderer;
        struct DrawEntry
        {
            Components::MeshComponent mesh;
            Core::ECS::Components::WorldTransformComponent transform;
            glm::vec3 linearVelocity{ 0.0f };
            glm::vec3 angularVelocity{ 0.0f };
        };
        std::array<std::vector<PrimitiveInstance>, 7> opaqueBuckets_;
        std::array<std::vector<PrimitiveInstance>, 7> translucentBuckets_;
        std::vector<DrawEntry> opaqueGlbs_;
        std::vector<DrawEntry> translucentGlbs_;
        const std::vector<SceneTriangleBatch>* extraTriangles_ = nullptr;
        const std::vector<AprilTagQuadSubmission>* aprilTagQuads_ = nullptr;
        RenderFrameSubmission lastSubmission_;
    };
}
