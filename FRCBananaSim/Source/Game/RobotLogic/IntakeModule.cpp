#include "Game/RobotLogic/IntakeModule.h"
#include <cmath>

namespace FRCBananaSim::Game::RobotLogic
{
    void IntakeModule::Apply(bool intakeHeld, bool liftPressed,
                             const Control::SimOutputs& outputs,
                             Control::SimInputs& inputs)
    {
        // E toggles up/down (edge from GameInput); Shift always
        // redeploys. Hold-to-lift read as broken: a tap during a
        // slow frame could pass between polls, and releasing E
        // left the pivot wherever it was with no way back down
        // except Shift.
        if (liftPressed) m_deployedTarget = !m_deployedTarget;
        else if (intakeHeld) m_deployedTarget = true;
        const bool liftHeld = liftPressed;

        m_status.hasPivot = pivot.present;
        m_status.hasRollers = !rollers.empty();
        m_status.deployedTarget = m_deployedTarget;
        m_status.rollersRunning = intakeHeld && !liftHeld && m_status.hasRollers;

        if (pivot.present)
        {
            const double deployed = config.deployedAtLowerLimitEstimate
                ? pivot.minJointRad : pivot.maxJointRad;
            const double stowed = config.deployedAtLowerLimitEstimate
                ? pivot.maxJointRad : pivot.minJointRad;
            const double target = ClampToLimits(pivot,
                m_deployedTarget ? deployed : stowed);
            // Gains in plant closed-loop units (V per rotor rotation).
            // Estimate, same family as Playground turret gains.
            static constexpr Control::ClosedLoopGains kPivotGains{
                18.0, 0.0, 0.8, 0.0, 0.0, 0.0, 0.0 };
            CommandJointPosition(pivot, target, kPivotGains, inputs);
            m_status.pivotAtTarget = pivot.isServo ||
                std::abs(JointAngleRad(pivot, outputs) - target) <=
                    config.pivotAtTargetTolRad;
        }
        else
        {
            m_status.pivotAtTarget = true; // fixed intake: nothing to move
        }

        // Rollers only run deployed: running them stowed just spins balls
        // against the frame. (Interlock, not a physics workaround.)
        const bool runRollers = m_status.rollersRunning && m_deployedTarget;
        static constexpr Control::ClosedLoopGains kRollerGains{
            0.08, 0.0, 0.0, 0.10, 0.11, 0.0, 0.0 };
        for (const auto& roller : rollers)
        {
            // Idle (neither Shift nor E): leave roller demands untouched
            // so a roller shared with the shooter feed keeps the shooter
            // module's demand. Caller rebuilds SimInputs each step, so
            // untouched still means disabled when nobody commands it.
            if (!intakeHeld && !liftHeld) continue;
            if (!runRollers || roller.rollerRadiusM <= 1e-4)
            {
                CommandDisabled(roller, inputs);
                continue;
            }
            const double jointRadPerSec = roller.directionSign *
                config.rollerDirectionSignEstimate *
                config.intakeSurfaceSpeedMpsEstimate / roller.rollerRadiusM;
            CommandJointVelocity(roller, jointRadPerSec, kRollerGains, inputs);
        }
    }
}
