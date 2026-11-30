/**
 * @file ColliderComponent.h
 * @brief Component specifying geometric collision bounds and local offsets for entities.
 */

#pragma once

#include <glm/vec3.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cstdint>
#include <vector>
#include <string>
#include <string_view>

namespace FRCBananaSim::Physics::Components
{
    /**
     * @enum ColliderShape
     * @brief Geometric primitive shapes supported for physics collision.
     */
    enum class ColliderShape : uint8_t
    {
        Box = 0,        ///< Rectangular cuboid defined by half-extents.
        Sphere = 1,     ///< Sphere defined by radius.
        Cylinder = 2,   ///< Cylinder aligned along local Y-axis defined by half-height and radius.
        Capsule = 3,    ///< Capsule aligned along local Y-axis defined by half-height and radius.
        ConvexHull = 4, ///< Convex hull defined by a set of 3D vertex points.
        ArcRamp = 5     ///< Curved circular arc ramp defined by radius, sweep/start angle, width, and thickness.
    };

    /**
     * @enum ColliderRole
     * @brief Sub-shape semantic role for role-aware collision filtering (e.g. ball-guide vs ignore-ball).
     */
    enum class ColliderRole : uint8_t
    {
        Structure = 0,     ///< General robot structure; ball collides.
        BallGuide = 1,     ///< Ball guide ramp or funnel; ball collides with guide material.
        RollerHousing = 2, ///< Roller mount / housing structure.
        IgnoreBall = 3,    ///< External brackets, internal mechanisms, bumper fabric interior that should not collide with ball.
        Bumper = 4         ///< Robot bumper perimeter.
    };

    inline const char* ColliderRoleToString(ColliderRole role)
    {
        switch (role)
        {
        case ColliderRole::Structure: return "structure";
        case ColliderRole::BallGuide: return "ball_guide";
        case ColliderRole::RollerHousing: return "roller_housing";
        case ColliderRole::IgnoreBall: return "ignore_ball";
        case ColliderRole::Bumper: return "bumper";
        default: return "structure";
        }
    }

    inline ColliderRole StringToColliderRole(std::string_view str)
    {
        if (str == "ball_guide") return ColliderRole::BallGuide;
        if (str == "roller_housing") return ColliderRole::RollerHousing;
        if (str == "ignore_ball") return ColliderRole::IgnoreBall;
        if (str == "bumper") return ColliderRole::Bumper;
        return ColliderRole::Structure;
    }

    /**
     * @struct ColliderPrimitive
     * @brief Individual collision sub-shape descriptor used in compound collision structures.
     */
    struct ColliderPrimitive
    {
        ColliderShape shape{ ColliderShape::Box };             ///< Primitive collision type.
        glm::vec3 boxHalfExtents{ 0.5f, 0.5f, 0.5f };          ///< Half-extents for Box shape in meters.
        float radius{ 0.5f };                                  ///< Radius for Sphere, Cylinder, and Capsule in meters.
        float halfHeight{ 0.5f };                              ///< Half-height for Cylinder and Capsule in meters.
        std::vector<glm::vec3> hullPoints;                     ///< Vertex cloud for ConvexHull shape in meters.
        glm::vec3 localOffset{ 0.0f, 0.0f, 0.0f };             ///< Translation relative to entity TransformComponent.
        glm::quat localRotation{ 1.0f, 0.0f, 0.0f, 0.0f };     ///< Orientation relative to entity TransformComponent.
        ColliderRole role{ ColliderRole::Structure };          ///< Semantic collision role.
        std::string materialName;                              ///< Material identifier (falls back to link material if empty).

        // Arc ramp parameters (used when shape == ArcRamp)
        float arcRadius{ 0.0f };
        float arcSweepAngleDeg{ 0.0f };
        float arcStartAngleDeg{ 0.0f };
        float arcWidth{ 0.0f };
        float arcThickness{ 0.00635f };
        glm::vec3 arcAxis{ 0.0f, 1.0f, 0.0f };
    };

    /**
     * @struct ColliderComponent
     * @brief Collision geometry definition attached to an ECS entity.
     */
    struct ColliderComponent
    {
        ColliderShape shape{ ColliderShape::Box };             ///< Primary primitive collision type.
        glm::vec3 boxHalfExtents{ 0.5f, 0.5f, 0.5f };          ///< Half-extents for Box shape in meters.
        float radius{ 0.5f };                                  ///< Radius for Sphere, Cylinder, and Capsule in meters.
        float halfHeight{ 0.5f };                              ///< Half-height for Cylinder and Capsule in meters.
        std::vector<glm::vec3> hullPoints;                     ///< Vertex cloud for ConvexHull shape in meters.
        glm::vec3 localOffset{ 0.0f, 0.0f, 0.0f };             ///< Translation relative to entity TransformComponent.
        glm::quat localRotation{ 1.0f, 0.0f, 0.0f, 0.0f };     ///< Orientation relative to entity TransformComponent.
        ColliderRole role{ ColliderRole::Structure };          ///< Semantic collision role.
        std::string materialName;                              ///< Material identifier (falls back to link material if empty).

        // Arc ramp parameters (used when shape == ArcRamp)
        float arcRadius{ 0.0f };
        float arcSweepAngleDeg{ 0.0f };
        float arcStartAngleDeg{ 0.0f };
        float arcWidth{ 0.0f };
        float arcThickness{ 0.00635f };
        glm::vec3 arcAxis{ 0.0f, 1.0f, 0.0f };

        std::vector<ColliderPrimitive> subColliders;           ///< Additional sub-colliders forming a compound collision shape.

        /**
         * @brief Queries whether this collider contains multiple compound primitives.
         * @return True if subColliders contains one or more elements.
         */
        bool IsCompound() const
        {
            return !subColliders.empty();
        }
    };
}
