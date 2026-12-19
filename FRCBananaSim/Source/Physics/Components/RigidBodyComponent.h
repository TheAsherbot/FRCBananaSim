/**
 * @file RigidBodyComponent.h
 * @brief Component representing a Jolt rigid body with physical material, kinematic properties, and inertia overrides.
 */

#pragma once

#include "Physics/PhysicsConfig.h"
#include "Physics/ContactDiagnostics.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <glm/vec3.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/mat3x3.hpp>

#include <cstdint>
#include <ostream>
#include <string>

namespace FRCBananaSim::Physics::Components
{
    /**
     * @enum BodyMotionType
     * @brief Simulation behavior classification for rigid bodies.
     */
    enum class BodyMotionType : uint8_t
    {
        Static = 0,    ///< Immovable geometry (e.g. floor, fixed obstacles).
        Kinematic = 1, ///< Controlled programmatically (e.g. driven mechanisms, animation).
        Dynamic = 2    ///< Fully simulated by Jolt forces, gravity, and contacts.
    };

    inline std::ostream& operator<<(std::ostream& os, const BodyMotionType& type)
    {
        switch (type)
        {
        case BodyMotionType::Static: return os << "Static";
        case BodyMotionType::Kinematic: return os << "Kinematic";
        case BodyMotionType::Dynamic: return os << "Dynamic";
        default: return os << "Unknown";
        }
    }

    /**
     * @struct RigidBodyComponent
     * @brief Physical properties and runtime Jolt body handle bound to an ECS entity.
     */
    struct RigidBodyComponent
    {
        JPH::BodyID bodyID;                                                       ///< Jolt handle. Default constructed as invalid.
        BodyMotionType motionType{ BodyMotionType::Dynamic };                     ///< Motion behavior.
        float mass{ 1.0f };                                                       ///< Mass in kilograms (used for Dynamic bodies).
        float friction{ 0.7f };                                                   ///< Coulomb friction coefficient.
        float restitution{ 0.1f };                                                ///< Coefficient of restitution (bounciness).
        std::string materialName;                                                 ///< MaterialLibrary identifier for pairwise contact lookup.
        float linearDamping{ PhysicsConfig::defaultLinearDamping };               ///< Linear drag (strictly 0.0 per project rules).
        float angularDamping{ PhysicsConfig::defaultAngularDamping };             ///< Angular drag (strictly 0.0 per project rules).
        float maxAngularVelocity{ 2000.0f };                                      ///< Max angular velocity in rad/s (~19,000 RPM).
        float gravityFactor{ 1.0f };                                              ///< Gravity acceleration multiplier (0.0 for analytic drivetrain chassis).
        bool allowSleeping{ true };
        bool spawnAsleep{ false };                                                ///< Spawn inactive in Jolt when initially at rest on the field.
        bool useCCD{ false }; ///< Speed-gated LinearCast CCD (game pieces).                                               ///< Whether Jolt can put the body to sleep when stationary (false for chassis).
        bool appliedUseCCD{ false }; ///< Cached last motion-quality state pushed to Jolt.
        bool syncedSleepingPose{ false }; ///< True once a sleeping body's pose/vel has been pulled to ECS.
        bool hasCustomInertia{ false };                                           ///< Whether custom rotational inertia tensor override is provided.
        glm::mat3 inertiaTensor{ 1.0f };                                          ///< Custom 3x3 rotational inertia tensor in local body frame (kg*m^2).
        bool hasCustomCenterOfMass{ false };                                      ///< Whether custom center-of-mass offset override is provided.
        glm::vec3 centerOfMassOffset{ 0.0f, 0.0f, 0.0f };                         ///< Custom CoM translation in local body frame (m).
        glm::vec3 linearVelocity{ 0.0f, 0.0f, 0.0f };                             ///< Current linear velocity in m/s.
        glm::vec3 angularVelocity{ 0.0f, 0.0f, 0.0f };                            ///< Current rotational velocity in rad/s.
        uint32_t collisionGroupID{ 0 };                                           ///< Collision group ID (0 = default/invalid group, >=1 = robot group).
        uint32_t collisionSubGroupID{ 0 };                                        ///< Sub-group ID within collision group.
        bool isSensor{ false };                                                   ///< If true, triggers contact events without impulse.
        bool isKinematicTracker{ false };                                         ///< Non-colliding kinematic FK tracker (collision shape attached to chassis).
        bool useMutableCompound{ false };                                         ///< True to wrap entity colliders in MutableCompoundShape (chassis + attached links/nets).
        ContactDiag::BodyKind debugKind{ ContactDiag::BodyKind::Unknown }; ///< Diagnostics identity (contact logging).
        std::string debugName;                                              ///< Diagnostics name (link/net/collider).
        glm::vec3 lastKinematicPos{ 0.0f }; ///< Last pose pushed to Jolt (kinematic bodies).
        glm::quat lastKinematicRot{ 1.0f, 0.0f, 0.0f, 0.0f };
        bool kinematicPosePushed{ false };  ///< lastKinematic* are valid.
        bool kinematicStationary{ false };  ///< Last push already zeroed kinematic velocity.
        bool isCreated{ false };                                                  ///< Tracks whether the Jolt body has been allocated.
    };
}
