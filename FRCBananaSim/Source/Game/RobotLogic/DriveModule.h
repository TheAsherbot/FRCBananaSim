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
        // NWU heading "forward" (W) points along in field-centric
        // mode. 0 = blue-to-red (blue driver station view); the game
        // sets it from the active camera so W always drives away
        // from the camera, including the red-to-blue follow view.
        double fieldReferenceYawRad = 0.0;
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
