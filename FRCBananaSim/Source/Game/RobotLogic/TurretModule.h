#pragma once
#include "Game/RobotLogic/RobotLogicTypes.h"

namespace FRCBananaSim::Game::RobotLogic
{
    // Ported turret logic with real 180-degree hard stops.
    // Azimuth convention: robot-relative, 0 = robot forward, CCW positive.
    // The joint limits come from the plant (sidecar override); on Robot
    // Comp 2 they are [90deg, 270deg]: joint 90 = straight left,
    // 180 = straight front, 270 = straight right (Asher, 2026-12-19).
    // Increasing joint angle therefore rotates clockwise viewed from
    // above (azimuth CCW-positive decreases), hence directionSign -1.
    // A target outside the stops is reported out of range and clamped to
    // the nearest stop -- never wrapped around the back.
    class TurretModule
    {
    public:
        struct Config
        {
            // Joint angle that points the shooter at robot forward.
            // Estimate: center of the hard stops. Set from the real
            // robot's turret zero when measured.
            double jointAtForwardRadEstimate = -1.0; // <0 = use limit center
            // -1 = increasing joint angle rotates CW (left -> front ->
            // right over the Comp 2 [90deg, 270deg] stops).
            double directionSignEstimate = -1.0;
            double onTargetTolRad = 0.026; // ~1.5 deg
        };
        struct Status
        {
            bool present = false;
            bool targetInRange = false;
            bool onTarget = false;
            double targetAzimuthRad = 0.0;
            double currentAzimuthRad = 0.0;
            double minAzimuthRad = -kPi / 2.0;
            double maxAzimuthRad = kPi / 2.0;
        };

        Config config;
        MechanismBinding turret;

        // Azimuth range the hard stops actually allow.
        double MinAzimuthRad() const;
        double MaxAzimuthRad() const;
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
