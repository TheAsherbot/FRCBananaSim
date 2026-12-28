#pragma once
#include "Game/RobotLogic/RobotLogicTypes.h"

namespace FRCBananaSim::Game::RobotLogic
{
    // Ported turret logic with real hard stops.
    // Azimuth convention: robot-relative, 0 = robot forward, CCW positive.
    // CAD joint 0 points robot forward; on Robot Comp 2 the joint limits are
    // [90deg, 270deg], so the turret sweeps 90deg (left) -> 180deg (back) ->
    // 270deg (right) CCW. Targets outside the stops are out of range and clamped
    // to the nearest stop -- never wrapped through a forbidden zone.
    class TurretModule
    {
    public:
        struct Config
        {
            // Joint angle that points the shooter at robot forward.
            // Estimate: <0 uses CAD joint zero (0.0 rad, matching
            // RobotAssembler restPosition). Set explicitly if measured otherwise.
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
