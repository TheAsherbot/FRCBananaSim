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

    namespace ColliderRoleFlags
    {
        inline constexpr uint32_t None          = 0;
        inline constexpr uint32_t Structure     = 1u << 0;
        inline constexpr uint32_t BallGuide     = 1u << 1;
        inline constexpr uint32_t RollerHousing = 1u << 2;
        inline constexpr uint32_t IgnoreBall    = 1u << 3;
        inline constexpr uint32_t Bumper        = 1u << 4;
        inline constexpr uint32_t IgnoreGround    = 1u << 5;
        inline constexpr uint32_t IgnoreField     = 1u << 6;
        inline constexpr uint32_t AnalyticArcRamp = 1u << 7; ///< Internal engine bitflag: Jolt boxes bypassed for GamePieces in favor of exact curved ArcRamp solver.
        inline constexpr uint32_t IgnoreOtherRobot = 1u << 8; ///< Subshape ignores dynamic bodies on ObjectLayers::Moving (bumper-to-bumper robot collisions remain on chassis/bumper links).
    }

    inline uint32_t StringToColliderRoleFlag(std::string_view str)
    {
        if (str == "structure")      return ColliderRoleFlags::Structure;
        if (str == "ball_guide")     return ColliderRoleFlags::BallGuide;
        if (str == "roller_housing") return ColliderRoleFlags::RollerHousing;
        if (str == "ignore_ball")    return ColliderRoleFlags::IgnoreBall;
        if (str == "bumper")         return ColliderRoleFlags::Bumper;
        if (str == "ignore_ground") return ColliderRoleFlags::IgnoreGround;
        if (str == "ignore_field")  return ColliderRoleFlags::IgnoreField;
        return ColliderRoleFlags::None;
    }

    inline uint64_t PackSubShapeUserData(uint32_t roleFlags, uint16_t subShapeTag = 0)
    {
        return static_cast<uint64_t>(roleFlags) | (static_cast<uint64_t>(subShapeTag) << 32);
    }

    inline uint32_t UnpackSubShapeRoleFlags(uint64_t userData)
    {
        return static_cast<uint32_t>(userData & 0xFFFFFFFFULL);
    }

    inline uint16_t UnpackSubShapeTag(uint64_t userData)
    {
        return static_cast<uint16_t>((userData >> 32) & 0xFFFFULL);
    }

    inline bool UnpackSubShapeIgnoreGround(uint64_t userData)
    {
        return (UnpackSubShapeRoleFlags(userData) & ColliderRoleFlags::IgnoreGround) != 0u;
    }

    inline bool UnpackSubShapeIgnoreField(uint64_t userData)
    {
        return (UnpackSubShapeRoleFlags(userData) & ColliderRoleFlags::IgnoreField) != 0u;
    }

    inline bool UnpackSubShapeIgnoreOtherRobot(uint64_t userData)
    {
        return (UnpackSubShapeRoleFlags(userData) & ColliderRoleFlags::IgnoreOtherRobot) != 0u;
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
        uint32_t roleFlags{ ColliderRoleFlags::Structure };    ///< Combinable role/collision bitmask.
        std::string materialName;                              ///< Material identifier (falls back to link material if empty).

        // Arc ramp parameters (used when shape == ArcRamp)
        float arcRadius{ 0.0f };
        float arcSweepAngleDeg{ 0.0f };
        float arcStartAngleDeg{ 0.0f };
        float arcWidth{ 0.0f };
        float arcThickness{ 0.00635f };
        glm::vec3 arcAxis{ 0.0f, 1.0f, 0.0f };
        float arcFriction{ -1.0f };       ///< Optional resolved material friction for analytic solver (<0 inherits RigidBody).
        float arcRestitution{ -1.0f };    ///< Optional resolved material restitution for analytic solver (<0 inherits RigidBody).

        uint32_t GetEffectiveRoleFlags() const
        {
            return roleFlags;
        }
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
        uint32_t roleFlags{ ColliderRoleFlags::Structure };    ///< Combinable role/collision bitmask.
        bool isGround{ false };                                ///< Marks static floor/ground bodies so Jolt routes them to ObjectLayers::Ground.
        std::string materialName;                              ///< Material identifier (falls back to link material if empty).

        // Arc ramp parameters (used when shape == ArcRamp)
        float arcRadius{ 0.0f };
        float arcSweepAngleDeg{ 0.0f };
        float arcStartAngleDeg{ 0.0f };
        float arcWidth{ 0.0f };
        float arcThickness{ 0.00635f };
        glm::vec3 arcAxis{ 0.0f, 1.0f, 0.0f };
        float arcFriction{ -1.0f };       ///< Optional resolved material friction for analytic solver (<0 inherits RigidBody).
        float arcRestitution{ -1.0f };    ///< Optional resolved material restitution for analytic solver (<0 inherits RigidBody).

        std::vector<ColliderPrimitive> subColliders;           ///< Additional sub-colliders forming a compound collision shape.

        uint32_t GetEffectiveRoleFlags() const
        {
            return roleFlags;
        }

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
