/**
 * @file RollerComponent.h
 * @brief Declarative ECS component representing a physical driven roller or flywheel contact cylinder.
 */

#pragma once

#include "Core/ECS/Core/Entity.h"
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <glm/vec3.hpp>
#include <algorithm>
#include <cmath>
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
        double radiusM = 0.0508;                                 ///< Static outer radius of the cylinder (m).
        double lengthM = 0.4600;                                 ///< Axial length of the cylinder (m).
        double maxDiameterExpansionM = 0.0;                      ///< Max centrifugal diameter growth (m) at >= expansionRefRpm.
        double expansionRefRpm = 1500.0;                         ///< Roller shaft RPM where max expansion is reached.
        double coreRadiusM = 0.0;                                ///< Solid inner hub radius (m); 0 = auto (~45% of radiusM).
        double effectiveRadiusM = 0.0508;                        ///< Live expanded radius = radiusM + centrifugal growth (m).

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

        /**
         * @brief Computes live roller outer radius under quadratic centrifugal expansion (Δr ∝ ω²), clamped at maxDiameterExpansionM/2.
         */
        static double ComputeEffectiveRadiusM(
            double baseRadiusM, double maxDiamExpansionM, double refRpm, double omegaRadS)
        {
            if (maxDiamExpansionM <= 1e-6 || refRpm <= 1.0)
            {
                return baseRadiusM;
            }
            constexpr double kRpmToRadS = 2.0 * 3.14159265358979323846 / 60.0;
            const double refOmega = refRpm * kRpmToRadS;
            const double ratio = std::abs(omegaRadS) / refOmega;
            const double frac = std::min(1.0, ratio * ratio);
            return baseRadiusM + 0.5 * maxDiamExpansionM * frac;
        }

        /**
         * @brief Computes solid inner hub/core radius for impenetrable core collision inside compliant or rigid rollers.
         */
        static double ComputeEffectiveCoreRadiusM(
            double baseRadiusM, double explicitCoreRadiusM, bool isRigid)
        {
            if (explicitCoreRadiusM > 1e-4)
            {
                return std::min(explicitCoreRadiusM, std::max(0.004, baseRadiusM - 0.002));
            }
            if (isRigid)
            {
                return baseRadiusM;
            }
            return std::clamp(
                0.45 * baseRadiusM,
                std::min(0.008, baseRadiusM * 0.75),
                std::max(0.004, baseRadiusM - 0.004));
        }
    };
}
