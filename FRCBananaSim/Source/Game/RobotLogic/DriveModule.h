#pragma once
#include "Control/SimControlBoundary.h"
#include "Game/GameInput.h"
#include "Robot/Schema/RobotSidecar.h"
namespace FRCBananaSim::Game::RobotLogic
{
    // Ported drive logic (no duct tape): field/robot-centric transform +
    // command slew limiting + Playground swerve IK -> per-motor
    // demands on the sim plant.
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
        // Commanded-acceleration limit (slew rate), the same limiter
        // season code puts on driver inputs. Keyboard input is binary,
        // so without it the velocity demand steps 0 -> 4.5 m/s in one
        // 200 Hz plant step: the wheels break traction on launch and
        // the velocity loop brake-slams when the key is released --
        // exactly what stops the robot dead on the bump crest, where
        // the bumper rails already interfere with the ridge and only
        // momentum carries it over. 6 m/s^2 stays inside the plant
        // traction budget on the bump slope (kinetic mu 1.10 * g =
        // 10.8 m/s^2, minus slope gravity 2.6 m/s^2) and reaches full
        // speed in 0.75 s. Estimate: tuned feel value.
        double maxAccelMps2 = 6.0;
        double maxAngularAccelRadPerSec2 = 12.0;
        struct ActualMotion
        {
            double vxNwuMps = 0.0;
            double vyNwuMps = 0.0;
            double omegaRadPerSec = 0.0;
        };

        // headingRad: robot yaw in field frame (gyro). dt is the plant
        // step the command will be held for. When actualMotion is provided,
        // releasing or reversing after a wall stop drops stale slewed command
        // momentum immediately to the robot's real velocity so the robot
        // never keeps driving into the wall. Fills steer/drive motor
        // commands in inputs; leaves mechanism slots untouched.
        void Apply(const GameActions& a, double headingRad,
                   const Robot::Schema::RobotSidecar& sidecar,
                   const Control::SimOutputs& outputs,
                   Control::SimInputs& inputs, double dt,
                   const ActualMotion* actualMotion = nullptr);
        // Zero the slewed command (match restart / teleport).
        void Reset();
    private:
        // Slewed chassis command in the input frame (before the
        // field/robot-centric transform), so toggling frames or
        // cameras mid-drive does not jump the command.
        double m_cmdVx = 0.0;
        double m_cmdVy = 0.0;
        double m_cmdOmega = 0.0;
    };
}
