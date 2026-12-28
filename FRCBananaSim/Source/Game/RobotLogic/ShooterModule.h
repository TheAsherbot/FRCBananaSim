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
            // flywheel + stationary hood squeeze (theoretically ~0.5 for
            // rolling contact; measured ~0.44-0.46 on Robot Comp 2 in Jolt).
            double exitSpeedRatioEstimate = 0.45;
            // Flywheel spin sign that launches balls upward along the hood
            // and out the front (+Y right-hand spin in Robot Comp 2 Jolt).
            double flywheelDirectionSignEstimate = 1.0;
            // Feed roller surface speed + direction (same convention as
            // IntakeModule rollers). Estimates.
            double feedSurfaceSpeedMpsEstimate = 4.0;
            double feedDirectionSignEstimate = 1.0;
            double indexerSpeedScaleEstimate = 1.5;
            double atSpeedFraction = 0.72;   // start feeding at 72% speed so flywheel reaches full speed during feed transit
            double atSpeedOvershoot = 1.10;  // and not wildly over
            // Servo hood has no position feedback in the plant outputs;
            // slew an internal estimate toward the target instead of resetting
            // a still-timer on every 25 Hz auto-aim update while driving.
            double hoodServoSlewRadPerSecEstimate = 4.0;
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
