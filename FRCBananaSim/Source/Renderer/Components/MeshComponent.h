/**
 * @file MeshComponent.h
 * @brief Visual mesh primitive representation and rendering properties.
 *
 * Defines the geometric appearance and base surface color of an entity.
 */

#pragma once

#include <glm/glm.hpp>
#include <string>

namespace FRCBananaSim::Renderer::Components
{
    /**
     * @enum PrimitiveShape
     * @brief Visual primitive shapes supported by the built-in Renderer.
     *
     * Kept separate from ColliderShape to avoid coupling rendering representation
     * with physical collision volumes (e.g., visual-only ground planes).
     */
    enum class PrimitiveShape
    {
        Cube,      ///< Unit cube centered at origin.
        Sphere,    ///< UV sphere centered at origin.
        Plane,     ///< Unit quad on the XZ plane facing +Y.
        Cylinder,  ///< Unit cylinder along vertical Y-axis (steer housing).
        CylinderX, ///< Unit cylinder along horizontal X-axis (wheel).
        Cone,      ///< Unit cone along vertical Y-axis (base at -0.5, apex at +0.5).
        Torus,     ///< Unit torus/ring in XZ plane (outer diam 1.0, Y height 1.0).
        GlbMesh    ///< Binary glTF model at glbAssetPath.
    };

    /**
     * @struct MeshComponent
     * @brief Visual mesh descriptor attached to renderable entities.
     *
     * Dimensions and extents are driven directly by TransformComponent::scale.
     */
    struct MeshComponent
    {
        PrimitiveShape shape{ PrimitiveShape::Cube }; ///< The geometric primitive to draw.
        glm::vec3 color{ 1.0f, 1.0f, 1.0f };          ///< Diffuse surface color multiplier (RGB).
        float alpha{ 1.0f };                          ///< Opacity (1.0 = solid, < 1.0 = translucent).
        std::string glbAssetPath;                     ///< For PrimitiveShape::GlbMesh.
        std::string assetScopeKey;                    ///< Optional scope key for material overrides (e.g. "field" / "robot:base_link").
        std::string materialHint;                     ///< Optional material/role hint for smart PBR inference on primitives.
    };
}
