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

    private:
        Renderer& renderer;
        struct DrawEntry
        {
            Components::MeshComponent mesh;
            Core::ECS::Components::WorldTransformComponent transform;
        };
        std::array<std::vector<PrimitiveInstance>, 5> opaqueBuckets_;
        std::array<std::vector<PrimitiveInstance>, 5> translucentBuckets_;
        std::vector<DrawEntry> opaqueGlbs_;
        std::vector<DrawEntry> translucentGlbs_;
    };
}
