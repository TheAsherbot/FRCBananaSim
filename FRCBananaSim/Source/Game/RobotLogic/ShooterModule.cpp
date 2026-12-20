#include "Game/RobotLogic/ShooterModule.h"
#include <cmath>

namespace FRCBananaSim::Game::RobotLogic
{
    void ShooterModule::Apply(const Command& cmd, double dtS,
                              const Control::SimOutputs& outputs,
                              Control::SimInputs& inputs)
    {
        m_status.hasFlywheel = flywheel.present;
        m_status.hasHood = hood.present;
        m_status.hasFeed = !feedRollers.empty();

        // --- Hood ---
        if (hood.present)
        {
            const double target = ClampToLimits(hood, cmd.targetHoodJointRad);
            static constexpr Control::ClosedLoopGains kHoodGains{
                24.0, 0.0, 1.2, 0.0, 0.0, 0.0, 0.0 };
            CommandJointPosition(hood, target, kHoodGains, inputs);
            if (m_hoodEstRad > 1e8) m_hoodEstRad = target;
            const double maxStep =
                config.hoodServoSlewRadPerSecEstimate * dtS;
            m_hoodEstRad += Clamp(target - m_hoodEstRad,
                                  -maxStep, maxStep);
            m_status.hoodSettled = hood.isServo
                ? (std::abs(m_hoodEstRad - target) <=
                   config.hoodAtTargetTolRad)
                : (std::abs(JointAngleRad(hood, outputs) - target) <=
                   config.hoodAtTargetTolRad);
        }
        else
        {
            m_status.hoodSettled = true; // fixed hood: nothing to settle
        }

        // --- Flywheel ---
        double targetJointRadPerSec = 0.0;
        if (flywheel.present && cmd.spinUp && flywheel.rollerRadiusM > 1e-4 &&
            cmd.targetExitSpeedMps > 0.0)
        {
            const double surfaceMps =
                cmd.targetExitSpeedMps / config.exitSpeedRatioEstimate;
            targetJointRadPerSec = config.flywheelDirectionSignEstimate *
                surfaceMps / flywheel.rollerRadiusM;
        }
        m_status.targetFlywheelJointRadPerSec = targetJointRadPerSec;
        m_status.actualFlywheelJointRadPerSec =
            JointVelocityRadPerSec(flywheel, outputs);

        if (flywheel.present && cmd.spinUp && targetJointRadPerSec != 0.0)
        {
            // Velocity gains (V per rotor RPS): kV from the Kraken
            // X44 free speed 7758 rpm = 129 rotor RPS at 12 V, so
            // kV = 12/129 = 0.093. The old kV 0.11 (110 RPS) drove
            // the wheel to ~110% of target in sim, outside the
            // at-speed window, so feeding stopped ~0.4 s after it
            // started and never resumed (reproduced 2026-12-19).
            static constexpr Control::ClosedLoopGains kFlywheelGains{
                0.20, 0.0, 0.0, 0.10, 0.093, 0.0, 0.0 };
            CommandJointVelocity(flywheel, targetJointRadPerSec,
                                 kFlywheelGains, inputs);
        }
        // Idle: leave flywheel/feed demands untouched. The caller
        // rebuilds SimInputs each step (default = disabled/brake), and
        // not touching them lets a roller shared with the intake keep
        // the intake module's demand when not shooting.

        const double targetMag = std::abs(targetJointRadPerSec);
        const double actualMag =
            std::abs(m_status.actualFlywheelJointRadPerSec);
        const bool signOk = targetJointRadPerSec == 0.0 ||
            (m_status.actualFlywheelJointRadPerSec * targetJointRadPerSec > 0.0);
        m_status.flywheelAtSpeed = flywheel.present && cmd.spinUp &&
            targetMag > 1.0 && signOk &&
            actualMag >= config.atSpeedFraction * targetMag &&
            actualMag <= config.atSpeedOvershoot * targetMag;

        // --- Feed: no lock. Space = shoot, regardless of aim,
        // flywheel speed, or hood position (Asher, 2026-12-19). ---
        m_status.feeding = cmd.feedRequested && m_status.hasFeed;
        // Same X44 kV as the flywheel (see above).
        static constexpr Control::ClosedLoopGains kFeedGains{
            0.15, 0.0, 0.0, 0.10, 0.093, 0.0, 0.0 };
        for (const auto& roller : feedRollers)
        {
            // Not shooting (Space released): the funnel runs
            // BACKWARDS (reverse of feed direction, Asher
            // 2026-12-19) so balls back away from the shooter
            // instead of creeping into it. The bottom basket is
            // shared with the intake, so its demand stays untouched
            // here and the intake module keeps control of it.
            if (!cmd.feedRequested)
            {
                if (roller.name.find("unnel") != std::string::npos &&
                    roller.rollerRadiusM > 1e-4)
                {
                    const double jointRadPerSec = -roller.directionSign *
                        config.feedDirectionSignEstimate *
                        config.feedSurfaceSpeedMpsEstimate /
                        roller.rollerRadiusM;
                    CommandJointVelocity(roller, jointRadPerSec,
                                         kFeedGains, inputs);
                }
                continue;
            }
            if (!m_status.feeding || roller.rollerRadiusM <= 1e-4)
            {
                CommandDisabled(roller, inputs);
                continue;
            }
            // Indexer (basket) runs faster than the funnel roller so
            // balls are pushed into the funnel entry instead of
            // stalling at its mouth, where the funnel surface tangent
            // points up/forward until the ball center reaches funnel
            // center height. Estimate ratio.
            const double speedScale =
                (roller.name.find("asket") != std::string::npos)
                    ? config.indexerSpeedScaleEstimate : 1.0;
            const double jointRadPerSec = roller.directionSign *
                config.feedDirectionSignEstimate *
                config.feedSurfaceSpeedMpsEstimate * speedScale /
                roller.rollerRadiusM;
            CommandJointVelocity(roller, jointRadPerSec, kFeedGains, inputs);
        }
    }
}
