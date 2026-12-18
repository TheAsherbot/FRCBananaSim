/**
 * @file FieldVisualBuilder.h
 * @brief Shared ECS visual builder for FRC FieldManifest packs (GLB, indicators, and collider primitives).
 */

#pragma once

#include <filesystem>
#include <utility>
#include <vector>

#include <glm/gtc/quaternion.hpp>

#include "Core/ECS/Core/Entity.h"

namespace FRCBananaSim::Core::ECS::Core
{
    class Scene;
}

namespace FRCBananaSim::Field
{
    struct Collider;
    struct FieldManifest;
}

namespace FRCBananaSim::Renderer
{
    class Renderer;

    /**
     * @brief Computes the Engine-frame orientation of a field collider from yaw/pitch/roll degrees.
     */
    glm::quat FieldColliderEngineRotation(const Field::Collider& c);

    /**
     * @brief Sets the visual alpha of all ground-tagged collider meshes in a Scene.
     */
    void SetGroundVisualAlpha(Core::ECS::Core::Scene& scene, float alpha);

    /**
     * @brief Rebuilds field visual entities (visual GLB, indicator lights, or fallback collider primitives)
     * in @p scene for @p manifest located under @p packDir.
     */
    void BuildFieldVisuals(
        Core::ECS::Core::Scene& scene,
        Renderer& renderer,
        const Field::FieldManifest& manifest,
        const std::filesystem::path& packDir,
        bool hideSolidMeshes,
        std::vector<Core::ECS::Core::Entity>& outVisualEntities,
        bool& outHasGlb,
        std::vector<std::pair<Core::ECS::Core::Entity, int>>& outIndicators);
}
