#pragma once
#include "Game/RobotLogic/RobotLogicTypes.h"

namespace FRCBananaSim::Game::RobotLogic
{
    // Ported turret logic with real 180-degree hard stops.
    // Azimuth convention: robot-relative, 0 = robot forward, CCW positive.
    // The joint limits come from the plant (sidecar override); on Robot
    // Comp 2 they are [90deg, 270deg], i.e. azimuth [-90deg, +90deg].
    // A target outside the stops is reported out of range and clamped to
    // the nearest stop -- never wrapped around the back.
    class TurretModule
    {
    public:
        struct Config
        {
            // Joint angle that points the shooter at robot forward.
            // Estimate: <0 uses CAD rest pose clamp(0, min, max) matching
            // RobotAssembler::restPosition. Set explicitly if measured otherwise.
            double jointAtForwardRadEstimate = -1.0;
            // +1 = increasing joint angle rotates CCW (toward robot left).
            // Estimate: flip here if aim mirrors on the Windows build.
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
