/**
 * @file VrGamepadDriver.h
 * @brief Converts standard Xbox / Android Bluetooth gamepad axes & buttons into FRC swerve
 *        and mechanism Control::SimInputs for PC-free offline driving on Standalone Meta Quest.
 */

#pragma once

#include "Control/SimControlBoundary.h"
#include "Robot/DeviceSlotMap.h"

#include <glm/vec2.hpp>

namespace FRCBananaSim::VR
{
    struct VrGamepadState
    {
        bool connected = false;
        float leftX = 0.0f;       ///< [-1..+1] Strafe right (+) / left (-)
        float leftY = 0.0f;       ///< [-1..+1] Forward (+) / reverse (-)
        float rightX = 0.0f;      ///< [-1..+1] Rotate CW (+) / CCW (-)
        float rightY = 0.0f;      ///< [-1..+1] Auxiliary mechanism axis
        float leftTrigger = 0.0f; ///< [0..1] Intake rollers
        float rightTrigger = 0.0f;///< [0..1] Shooter / flywheel spin-up
        bool buttonA = false;     ///< Mechanism toggle / preset 1
        bool buttonB = false;     ///< Mechanism toggle / preset 2
        bool buttonX = false;     ///< X-lock wheels / brake
        bool buttonY = false;     ///< Field-oriented heading rezero
        bool leftBumper = false;  ///< Slow-mode precision scale
        bool rightBumper = false; ///< Boost / feeder engage
    };

    struct VrGamepadDriveConfig
    {
        double maxDriveVolts = 11.5;
        double slowModeScale = 0.40;
        double deadband = 0.08;
        double steerKpVoltsPerRad = 6.5;
        double wheelBaseXM = 0.56;
        double trackWidthYM = 0.56;
        bool fieldOriented = true;
    };

    /**
     * @class VrGamepadDriver
     * @brief Closed-loop swerve steer + drive + mechanism voltage generator for standalone offline driving.
     */
    class VrGamepadDriver
    {
    public:
        /// Populates SimInputs from gamepad state and current robot encoder/gyro SimOutputs.
        static void BuildSwerveSimInputs(
            const VrGamepadState& pad,
            const Control::SimOutputs& outputs,
            const VrGamepadDriveConfig& cfg,
            double fieldYawZeroRad,
            Control::SimInputs& outInputs);
    };
}
