/**
 * @file RenderSystem.h
 * @brief ECS system dispatching draw calls for entities with mesh and transform components.
 */

#pragma once

#include "Core/ECS/Core/System.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Renderer/Renderer.h"
#include <array>
#include <vector>

namespace FRCBananaSim::Renderer
{
    class Renderer;
}

namespace FRCBananaSim::Renderer::Systems
{
    /**
     * @class RenderSystem
     * @brief Traverses visible entities and coordinates frame drawing with the Renderer.
     */
    class RenderSystem : public Core::ECS::ISystem
    {
    public:
        /**
         * @brief Constructs the RenderSystem bound to an active Scene and Renderer.
         * @param scene Reference to the parent ECS Scene.
         * @param renderer Reference to the hardware Renderer.
         */
        RenderSystem(Core::ECS::Core::Scene& scene, Renderer& renderer);

        /**
         * @brief Queries renderable entities, submits meshes, and flushes debug line draws.
         */
        void RenderUpdate() override;

    private:
        Renderer& renderer;
        struct DrawEntry {
            Components::MeshComponent mesh;
            Core::ECS::Components::WorldTransformComponent transform;
        };
        std::array<std::vector<PrimitiveInstance>, 5> opaqueBuckets_;
        std::vector<DrawEntry> opaqueGlbs_;
        std::vector<DrawEntry> translucentMeshes_;
    };
}