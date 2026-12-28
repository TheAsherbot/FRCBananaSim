#pragma once
#include "Game/RobotLogic/RobotLogicTypes.h"

namespace FRCBananaSim::Game::RobotLogic
{
    // Ported shooter logic: flywheel spin-up, hood angle, feed rollers.
    // Interlock (real, not duct tape): feed rollers run only when the
    // flywheel is at speed AND the hood has settled AND the caller says
    // the turret is on target. Space held = spin up + aim; balls feed
    // only when every interlock is green.
    class ShooterModule
    {
    public:
        struct Config
        {
            // Ball exit speed / flywheel surface speed for a single
            // flywheel + hood squeeze. Estimate: measure on the real
            // robot (or in Main shot records) and set here; AutoAim
            // solves exit speed, this converts it to flywheel speed.
            double exitSpeedRatioEstimate = 0.85;
            // Flywheel spin sign that shoots forward. Estimate: -1 for a
            // top flywheel over the ball (axis +Y NWU). Flip here if
            // shots eject backward on the Windows build.
            double flywheelDirectionSignEstimate = -1.0;
            // Feed roller surface speed + direction (same convention as
            // IntakeModule rollers). Estimates.
            double feedSurfaceSpeedMpsEstimate = 3.0;
            double feedDirectionSignEstimate = 1.0;
            double atSpeedFraction = 0.97;   // within 3% below target
            double atSpeedOvershoot = 1.06;  // and not wildly over
            // Servo hood has no position feedback in the plant outputs;
            // treat it as settled this long after the target stops
            // moving. Estimate from a goBILDA torque servo's slew.
            double hoodServoSettleS_Estimate = 0.25;
            double hoodAtTargetTolRad = 0.02;
        };
        struct Command
        {
            bool spinUp = false;
            bool feedRequested = false;  // driver holding shoot
            bool turretOnTarget = false; // from TurretModule/AutoAim
            double targetExitSpeedMps = 0.0;
            double targetHoodJointRad = 0.0;
        };
        struct Status
        {
            bool hasFlywheel = false;
            bool hasHood = false;
            bool hasFeed = false;
            bool flywheelAtSpeed = false;
            bool hoodSettled = false;
            bool feeding = false;
            double targetFlywheelJointRadPerSec = 0.0;
            double actualFlywheelJointRadPerSec = 0.0;
            double targetHoodJointRad = 0.0;
            double actualHoodJointRad = 0.0;
        };

        Config config;
        MechanismBinding flywheel;
        MechanismBinding hood;                  // servo or motor arm
        std::vector<MechanismBinding> feedRollers;

        void Reset()
        {
            m_simHoodInitialized = false;
            m_simHoodJointRad = 0.0;
            m_status = Status{};
        }

        void Apply(const Command& cmd, double dtS,
                   const Control::SimOutputs& outputs,
                   Control::SimInputs& inputs);
        const Status& GetStatus() const { return m_status; }

    private:
        Status m_status;
        bool m_simHoodInitialized = false;
        double m_simHoodJointRad = 0.0;
    };
}
