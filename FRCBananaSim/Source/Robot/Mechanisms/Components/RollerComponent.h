/**
 * @file RollerComponent.h
 * @brief Declarative ECS component representing a physical driven roller or flywheel contact cylinder.
 */

#pragma once

#include "Core/ECS/Core/Entity.h"
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <glm/vec3.hpp>
#include <string>

namespace FRCBananaSim::Robot::Mechanisms::Components
{
    /**
     * @struct RollerComponent
     * @brief Declarative specification and runtime state of a rotating cylindrical roller.
     *
     * Evaluated by RollerContactSystem to apply compliant Hunt-Crossley normal squeeze,
     * Coulomb traction, and signed motor load reactions without hardcoded CAD link names.
     */
    struct RollerComponent
    {
        std::string name;                                        ///< Unique roller identifier (e.g. "IntakeGreen", "FlywheelMain").
        std::string linkName;                                    ///< Manifest link name where this roller is mechanically mounted.
        Core::ECS::Core::Entity linkEntity = Core::ECS::Core::invalidEntity; ///< ECS entity handle for the parent link.

        std::string driverMechanism;                             ///< Mechanism name driving this roller (e.g. "FrontIntake", "Flywheel").
        Core::ECS::Core::Entity driverEntity = Core::ECS::Core::invalidEntity; ///< ECS entity handle for the driving mechanism.

        // Local Geometry in Link Frame (NWU engine coordinates)
        glm::vec3 axisLocal = { 1.0f, 0.0f, 0.0f };              ///< Normalized unit vector along the roller cylinder axis.
        glm::vec3 centerLocalM = { 0.0f, 0.0f, 0.0f };           ///< Center point of the roller cylinder in link-local coordinates (m).
        double radiusM = 0.0508;                                 ///< Outer radius of the cylinder (m).
        double lengthM = 0.4600;                                 ///< Axial length of the cylinder (m).

        // Surface Material & Compliance
        std::string surfaceMaterial = "silicone_green";          ///< Material specification ("silicone_green", "neoprene", etc.).
        bool rigid = false;                                      ///< True for rigid flywheel/roller (inf stiffness), false for compliant.
        double complianceK = 25000.0;                            ///< Surface stiffness (N/m^1.5).
        double restitutionE = 0.20;                              ///< Material coefficient of restitution (0.0 to 1.0).
        double frictionMu = 0.85;                                ///< Coulomb surface friction coefficient.
        bool isPairResolvedFriction = false;                     ///< True when frictionMu already reflects MaterialLibrary pair lookup against game_piece_foam.

        // Jolt Collider Reference (Design B CCD support)
        JPH::BodyID bodyID;                                      ///< Jolt body ID if this roller has an independent rigid body or subshape.

        // Runtime Kinematics
        double angularVelocityRadPerSec = 0.0;                   ///< Current instantaneous spin speed omega_R (rad/s).
        double speedRatio = 1.0;                                 ///< Gear/pulley speed multiplier relative to driving motor.
        bool inverted = false;                                   ///< Reverse rotation relative to driving motor.
    };
}
