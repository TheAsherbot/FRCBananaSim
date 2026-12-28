#pragma once
#include "Game/RobotLogic/RobotLogicTypes.h"

namespace FRCBananaSim::Game::RobotLogic
{
    // Ported intake logic: pivot deploy/stow + intake rollers.
    // Shift = deploy + run rollers, E = lift (stow, rollers off).
    // Neither held: pivot holds its last target, rollers off.
    class IntakeModule
    {
    public:
        struct Config
        {
            // Roller surface speed while intaking (m/s). Estimate: tuned
            // feel value, not measured on the real robot.
            double intakeSurfaceSpeedMpsEstimate = 4.0;
            // +1 = positive joint velocity intakes (roller axis +Y NWU,
            // bottom surface moving into the robot). Estimate: flip here
            // if the Windows build shows rollers ejecting instead.
            double rollerDirectionSignEstimate = 1.0;
            // True when the deployed pose is the pivot's lower hard stop
            // (CAD rest pose) and stowed is the upper stop. Estimate:
            // flip here if E/Shift move the intake the wrong way.
            bool deployedAtLowerLimitEstimate = true;
            double pivotAtTargetTolRad = 0.06;
        };
        struct Status
        {
            bool hasPivot = false;
            bool hasRollers = false;
            bool deployedTarget = true;
            bool pivotAtTarget = false;
            bool rollersRunning = false;
        };

        Config config;
        MechanismBinding pivot;                 // may be absent (fixed intake)
        std::vector<MechanismBinding> rollers;  // intake-role rollers

        void Reset()
        {
            m_deployedTarget = true;
            m_prevLiftHeld = false;
            m_status = Status{};
        }

        void Apply(bool intakeHeld, bool liftHeld,
                   const Control::SimOutputs& outputs,
                   Control::SimInputs& inputs);
        const Status& GetStatus() const { return m_status; }

    private:
        Status m_status;
        bool m_deployedTarget = true; // start deployed so Shift/LT just works
        bool m_prevLiftHeld = false;
    };
}
