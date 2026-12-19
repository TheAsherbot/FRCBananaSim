#pragma once
#include "Control/SimControlBoundary.h"
#include "Game/GameInput.h"
#include "Robot/Schema/RobotSidecar.h"
namespace FRCBananaSim::Game::RobotLogic
{
    // Ported drive logic (no duct tape): field/robot-centric transform +
    // Playground swerve IK -> per-motor demands on the sim plant.
    class DriveModule
    {
    public:
        bool fieldCentric = true; // Q5: field-centric is the default
        double maxSpeedMps = 4.5;
        double maxOmegaRadPerSec = 3.141592653589793;
        // headingRad: robot yaw in field frame (gyro). Fills steer/drive
        // motor commands in inputs; leaves mechanism slots untouched.
        void Apply(const GameActions& a, double headingRad,
                   const Robot::Schema::RobotSidecar& sidecar,
                   const Control::SimOutputs& outputs,
                   Control::SimInputs& inputs) const;
    };
}
