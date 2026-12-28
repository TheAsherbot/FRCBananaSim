/**
 * @file RollerContactSystem.h
 * @brief Robot-local system calculating physical compliant contact forces between driven rollers and game pieces.
 */

#pragma once

#include "Core/ECS/Core/Scene.h"
#include "Robot/RobotAssembler.h"

namespace FRCBananaSim::Interaction::Systems
{
    /**
     * @class RollerContactSystem
     * @brief Computes physical contact between mechanism rollers (intakes, flywheels, indexers) and game pieces.
     *
     * Evaluates compliant Hunt-Crossley normal squeeze, 2D tangential friction traction,
     * signed motor load torque coupling, and Newton's Third Law axle reaction forces.
     */
    class RollerContactSystem
    {
    public:
        /**
         * @brief Resets per-tick game-piece contact telemetry once per world substep before evaluating robots.
         */
        static void BeginTick(Core::ECS::Core::Scene& scene);

        /**
         * @brief Invalidates cached scene-level piece layout state (e.g. when toggling solver mode).
         */
        static void NotifyPieceLayoutChanged(Core::ECS::Core::Scene& scene);

        /**
         * @brief Evaluates all active roller contacts and applies physical forces/torques in Jolt.
         * @param scene ECS scene containing robot mechanisms and game pieces.
         * @param robot Assembled robot data.
         * @param dt Physics timestep duration (s).
         */
        static void UpdateRollerContacts(Core::ECS::Core::Scene& scene, Robot::AssembledRobot& robot, double dt);

        /**
         * @brief Restores exact end-of-step planar tangent velocity & spin after Jolt advances curved-channel balls,
         *        preserving any orthogonal sideplate or ball-to-ball collisions resolved by Jolt.
         */
        static void FinalizeAnalyticContacts(Core::ECS::Core::Scene& scene, Robot::AssembledRobot& robot);
    };
}
