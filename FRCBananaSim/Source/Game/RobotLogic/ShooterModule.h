#pragma once
#include "Game/RobotLogic/RobotLogicTypes.h"

namespace FRCBananaSim::Game::RobotLogic
{
    // Ported shooter logic: flywheel spin-up, hood angle, feed rollers.
    // NO shooter lock (Asher, 2026-12-19): Space held feeds/shoots
    // no matter where the turret is aiming, whether the flywheel is
    // at speed, or whether the hood has settled. At-speed/settled
    // remain status readouts only.
    class ShooterModule
    {
    public:
        struct Config
        {
            // Ball exit speed / flywheel surface speed for a single
            // flywheel + hood squeeze. Estimate: measure on the real
            // robot (or in Main shot records) and set here; AutoAim
            // solves exit speed, this converts it to flywheel speed.
            // 0.85 was far too optimistic: shots fell well short on
            // Asher's build (2026-12-20) even with the wheel at
            // demand. A single wheel + passive hood slips a lot --
            // the ball only gets part of the surface speed during
            // the short squeeze contact, and less Magnus spin than
            // the solver assumes. 0.60 is the typical single-wheel
            // FRC range (0.55-0.65) and raises surface demand by
            // 0.85/0.60 = 1.42x; range scales ~speed^2, so the old
            // value landed at roughly half the solved range.
            double exitSpeedRatioEstimate = 0.45;
            // Flywheel spin sign that shoots forward. +1 (Asher,
            // 2026-12-19: -1 ran the wheel backwards on his build).
            double flywheelDirectionSignEstimate = 1.0;
            // Feed roller surface speed + direction (same convention as
            // IntakeModule rollers). Estimates.
            double feedSurfaceSpeedMpsEstimate = 4.0;
            double feedDirectionSignEstimate = 1.0;
            // Basket/indexer surface speed relative to funnel roller.
            double indexerSpeedScaleEstimate = 1.5;
            double atSpeedFraction = 0.97;   // within 3% below target
            double atSpeedOvershoot = 1.06;  // and not wildly over
            // Servo hood has no position feedback in the plant
            // outputs; estimate its position by slewing toward the
            // target at this rate and call it settled within
            // hoodAtTargetTolRad. (The old target-still timer reset
            // on every 25 Hz aim solve while driving, so the feed
            // interlock never went green on the move and balls
            // jammed at the funnel.) Estimate from a goBILDA torque
            // servo's slew.
            double hoodServoSlewRadPerSecEstimate = 4.0;
            double hoodAtTargetTolRad = 0.02;
        };
        struct Command
        {
            bool spinUp = false;
            bool feedRequested = false;  // driver holding shoot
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
        };

        Config config;
        MechanismBinding flywheel;
        MechanismBinding hood;                  // servo or motor arm
        std::vector<MechanismBinding> feedRollers;

        void Apply(const Command& cmd, double dtS,
                   const Control::SimOutputs& outputs,
                   Control::SimInputs& inputs);
        const Status& GetStatus() const { return m_status; }

    private:
        Status m_status;
        double m_hoodEstRad = 1e9; // 1e9 = uninitialized
    };
}
