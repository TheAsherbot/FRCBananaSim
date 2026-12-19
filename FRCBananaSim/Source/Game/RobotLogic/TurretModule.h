#pragma once
#include "Game/RobotLogic/RobotLogicTypes.h"

namespace FRCBananaSim::Game::RobotLogic
{
    // Ported turret logic with real 180-degree hard stops.
    // Azimuth convention: robot-relative, 0 = robot forward, CCW positive.
    // The joint limits come from the plant (sidecar override); on Robot
    // Comp 2 they are [90deg, 270deg]. WHICH SIDE SHOOTS: the WHEEL
    // side, not the hood side (Asher, 2026-12-19: turret tracked the
    // hub with the hood facing it -- wrong by 180deg). Sidecar
    // geometry agrees: Flywheel mountOffset_m x = +0.227 (NWU +x =
    // robot front, intake side) relative to the gear/turret link,
    // while the static hood arc sits at x = +0.070 -- the wheel is
    // the front-most part of the shooter at joint center. So the
    // azimuth at the center of travel is 0 (wheel straight FRONT),
    // joint 90 = wheel straight right, 270 = wheel straight left
    // (directionSign +1); the hood faces opposite. Range checks work
    // in azimuth-relative-to-center space (wrap-safe).
    // A target outside the stops is reported out of range and clamped
    // to the nearest stop.
    class TurretModule
    {
    public:
        struct Config
        {
            // Azimuth the WHEEL side points at the center of joint
            // travel. Comp 2: 0 (straight front; hood faces back).
            // Was pi -- that aimed the hood at the hub.
            double azimuthAtJointCenterRadEstimate = 0.0;
            // +1 = increasing joint angle rotates CCW (wheel right ->
            // front -> left over the Comp 2 [90deg, 270deg] stops); -1 if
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
            // Unwrapped reachable interval (Comp 2: [-pi/2, pi/2],
            // i.e. wheel right through front to left).
            double minAzimuthRad = -kPi / 2.0;
            double maxAzimuthRad = kPi / 2.0;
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
