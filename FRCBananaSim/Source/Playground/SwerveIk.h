/**
 * @file SwerveIk.h
 * @brief Playground-only robot-centric swerve inverse kinematics.
 *
 * Deliberately kept out of the engine: the drivetrain plant only accepts
 * per-motor demands, so this helper converts a desired chassis velocity
 * (vx, vy, omega) into per-module steer angles and wheel speeds for
 * keyboard driving in the playground.
 */

#pragma once

#include "Control/SimControlBoundary.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace FRCBananaSim::Playground
{
    struct SwerveIkChassisSpeeds
    {
        double vxMps = 0.0;     ///< Robot-centric forward velocity (+X fwd, NWU).
        double vyMps = 0.0;     ///< Robot-centric left velocity (+Y left, NWU).
        double omegaRadPerSec = 0.0; ///< Yaw rate, CCW positive.
    };

    struct SwerveIkModuleLocation
    {
        double xM = 0.0; ///< Forward offset from chassis center (m).
        double yM = 0.0; ///< Left offset from chassis center (m).
    };

    struct SwerveIkModuleState
    {
        double angleRad = 0.0;  ///< Steer azimuth, wrapped to [-pi, +pi].
        double speedMps = 0.0;  ///< Wheel rolling speed (signed after optimization).
    };

    inline double WrapAnglePi(double angleRad)
    {
        constexpr double kPi = 3.14159265358979323846;
        constexpr double kTwoPi = 2.0 * kPi;
        double wrapped = std::fmod(angleRad + kPi, kTwoPi);
        if (wrapped < 0.0)
        {
            wrapped += kTwoPi;
        }
        return wrapped - kPi;
    }

    /**
     * @brief Computes module states for a robot-centric chassis velocity.
     *
     * Applies module optimization (flip drive direction instead of steering
     * more than 90 degrees from the current angle) and desaturates wheel
     * speeds proportionally so none exceeds maxSpeedMps. With zero commanded
     * motion, modules hold their current angles at zero speed.
     */
    inline std::array<SwerveIkModuleState, Control::SWERVE_MODULE_COUNT> ComputeSwerveIk(
        const SwerveIkChassisSpeeds& speeds,
        const std::array<SwerveIkModuleLocation, Control::SWERVE_MODULE_COUNT>& locations,
        const std::array<double, Control::SWERVE_MODULE_COUNT>& currentAnglesRad,
        double maxSpeedMps)
    {
        constexpr double kPi = 3.14159265358979323846;
        std::array<SwerveIkModuleState, Control::SWERVE_MODULE_COUNT> states{};

        const bool idle = std::abs(speeds.vxMps) < 1e-9 &&
            std::abs(speeds.vyMps) < 1e-9 &&
            std::abs(speeds.omegaRadPerSec) < 1e-9;
        if (idle)
        {
            for (size_t i = 0; i < states.size(); ++i)
            {
                states[i].angleRad = WrapAnglePi(currentAnglesRad[i]);
                states[i].speedMps = 0.0;
            }
            return states;
        }

        double maxAbsSpeed = 0.0;
        for (size_t i = 0; i < states.size(); ++i)
        {
            // v_module = v_chassis + omega x r_module
            const double moduleVx = speeds.vxMps - speeds.omegaRadPerSec * locations[i].yM;
            const double moduleVy = speeds.vyMps + speeds.omegaRadPerSec * locations[i].xM;

            double angle = std::atan2(moduleVy, moduleVx);
            double speed = std::hypot(moduleVx, moduleVy);

            // Optimize: never steer more than 90 degrees from current heading.
            if (std::abs(WrapAnglePi(angle - currentAnglesRad[i])) > kPi / 2.0)
            {
                angle = WrapAnglePi(angle + kPi);
                speed = -speed;
            }

            states[i].angleRad = angle;
            states[i].speedMps = speed;
            maxAbsSpeed = std::max(maxAbsSpeed, std::abs(speed));
        }

        if (maxSpeedMps > 1e-9 && maxAbsSpeed > maxSpeedMps)
        {
            const double scale = maxSpeedMps / maxAbsSpeed;
            for (auto& state : states)
            {
                state.speedMps *= scale;
            }
        }

        return states;
    }
}
