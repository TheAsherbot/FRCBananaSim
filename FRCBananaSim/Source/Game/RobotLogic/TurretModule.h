#pragma once
#include "Game/RobotLogic/RobotLogicTypes.h"

namespace FRCBananaSim::Game::RobotLogic
{
    // Ported turret logic with real 180-degree hard stops.
    // Azimuth convention: robot-relative, 0 = robot forward, CCW positive.
    // The joint limits come from the plant (sidecar override); on Robot
    // Comp 2 they are [90deg, 270deg]. WHICH SIDE SHOOTS: the WHEEL
    // side, not the hood side. The sweep is left-BACK-right
    // (Asher, 2026-12-19, repeated): azimuth at center of travel
    // is pi (wheel straight BACK, opposite the intake front),
    // stops at wheel straight left/right. Spawn is back-to-hub
    // so the wheel faces the hub at center. (The brief center=0
    // flip put the stops in the front hemisphere -- 180deg off.)
    // Range checks work
    // in azimuth-relative-to-center space (wrap-safe).
    // A target outside the stops is reported out of range and clamped
    // to the nearest stop.
    class TurretModule
    {
    public:
        struct Config
        {
            // Azimuth the WHEEL side points at the center of joint
            // travel. Comp 2: pi (straight back; intake is front).
            double azimuthAtJointCenterRadEstimate = kPi;
            // +1 = increasing joint angle rotates CCW (wheel left ->
            // back -> right over the Comp 2 [90deg, 270deg] stops); -1 if
            // the manifest joint axis points down. GameApp sets
            // this from the assembled joint's real axis sign --
            // the default is only for robots with no joint data.
            double directionSignEstimate = 1.0;
            double onTargetTolRad = 0.026; // ~1.5 deg
        };
        struct Status
        {
            bool present = false;
            bool targetInRange = false;
            bool onTarget = false;
            double targetAzimuthRad = 0.0;
            double currentAzimuthRad = 0.0;
            // Unwrapped reachable interval (Comp 2: [pi/2, 3pi/2],
            // i.e. wheel left through back to right).
            double minAzimuthRad = kPi / 2.0;
            double maxAzimuthRad = 3.0 * kPi / 2.0;
        };

        Config config;
        MechanismBinding turret;

        // Azimuth range the hard stops actually allow. Min/Max are
        // unwrapped about the center azimuth (may exceed pi); use
        // Center/HalfRange for wrap-safe range checks.
        double MinAzimuthRad() const;
        double MaxAzimuthRad() const;
        double CenterAzimuthRad() const;
        double HalfRangeRad() const;
        double JointForAzimuth(double azimuthRad) const;
        double AzimuthForJoint(double jointRad) const;

        // Command an azimuth target. Returns true iff inside the stops.
        bool Apply(double targetAzimuthRad,
                   const Control::SimOutputs& outputs,
                   Control::SimInputs& inputs);
        const Status& GetStatus() const { return m_status; }

    private:
        Status m_status;
        double JointCenterRad() const;
    };
}
