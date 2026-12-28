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
            if (hood.isServo)
            {
                if (!m_simHoodInitialized)
                {
                    m_simHoodInitialized = true;
                    m_simHoodJointRad = ClampToLimits(hood, target);
                }
                const double maxDelta = std::max(0.0, dtS) *
                    std::max(0.1, config.hoodServoSlewRadPerSecEstimate);
                const double diff = target - m_simHoodJointRad;
                if (std::abs(diff) <= maxDelta) m_simHoodJointRad = target;
                else m_simHoodJointRad += std::copysign(maxDelta, diff);
                m_status.targetHoodJointRad = target;
                m_status.actualHoodJointRad = m_simHoodJointRad;
                m_status.hoodSettled = std::abs(target - m_simHoodJointRad) <= config.hoodAtTargetTolRad;
            }
            else
            {
                const double act = JointAngleRad(hood, outputs);
                m_status.targetHoodJointRad = target;
                m_status.actualHoodJointRad = act;
                m_status.hoodSettled = std::abs(act - target) <= config.hoodAtTargetTolRad;
            }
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
            // Kraken X44 free speed 7758 rpm = 129 rotor RPS at 12V -> kV = 0.093.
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

        // --- Feed ---
        // Space held feeds when cmd.feedRequested && cmd.turretOnTarget.
        m_status.feeding = cmd.feedRequested && cmd.turretOnTarget && m_status.hasFeed;
        static constexpr Control::ClosedLoopGains kFeedGains{
            0.15, 0.0, 0.0, 0.10, 0.093, 0.0, 0.0 };
        for (const auto& roller : feedRollers)
        {
            if (!cmd.feedRequested)
            {
                // Reverse the funnel gently while not shooting so balls back
                // away from the spinning flywheel instead of creeping into it.
                // Leave shared BottomBasket untouched for IntakeModule.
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
