/**
 * @file VrGamepadDriver.cpp
 * @brief Swerve kinematics + closed-loop steer P controller + mechanism voltage mapping for Bluetooth gamepads.
 */

#include "VR/VrGamepadDriver.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace FRCBananaSim::VR
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;

        double ApplyDeadband(double v, double db)
        {
            if (std::abs(v) <= db) return 0.0;
            const double sign = (v >= 0.0) ? 1.0 : -1.0;
            return sign * ((std::abs(v) - db) / std::max(1e-4, 1.0 - db));
        }

        double WrapAngleRad(double a)
        {
            while (a > kPi) a -= 2.0 * kPi;
            while (a < -kPi) a += 2.0 * kPi;
            return a;
        }
    } // namespace

    void VrGamepadDriver::BuildSwerveSimInputs(
        const VrGamepadState& pad,
        const Control::SimOutputs& outputs,
        const VrGamepadDriveConfig& cfg,
        double fieldYawZeroRad,
        Control::SimInputs& outInputs)
    {
        Control::ClearMotorDemands(outInputs);
        if (!pad.connected) return;

        outInputs.robotEnabled = true;
        outInputs.dsAttached = true;
        outInputs.isAutonomous = false;
        outInputs.testMode = false;
        outInputs.eStopped = false;

        const double scale = pad.leftBumper ? cfg.slowModeScale : 1.0;
        // WPILib NWU: +vx forward, +vy left, +omega CCW
        const double fwdIn = ApplyDeadband(pad.leftY, cfg.deadband) * scale;
        const double leftIn = ApplyDeadband(-pad.leftX, cfg.deadband) * scale;
        const double omegaIn = ApplyDeadband(-pad.rightX, cfg.deadband) * scale;

        double vx = fwdIn;
        double vy = leftIn;
        if (cfg.fieldOriented)
        {
            const double yaw = outputs.gyroYaw - fieldYawZeroRad;
            const double c = std::cos(yaw);
            const double s = std::sin(yaw);
            vx = fwdIn * c + leftIn * s;
            vy = -fwdIn * s + leftIn * c;
        }

        // Module coordinates in NWU: FL (+x,+y), FR (+x,-y), BL (-x,+y), BR (-x,-y)
        const double hx = cfg.wheelBaseXM * 0.5;
        const double hy = cfg.trackWidthYM * 0.5;
        const std::array<std::pair<double, double>, 4> modPos = {{
            { +hx, +hy }, { +hx, -hy }, { -hx, +hy }, { -hx, -hy }
        }};

        std::array<double, 4> speeds{};
        std::array<double, 4> targetAngles{};
        double maxSpeed = 1.0;
        const bool anyMotion = (std::abs(vx) > 1e-4 || std::abs(vy) > 1e-4 || std::abs(omegaIn) > 1e-4);

        for (size_t i = 0; i < 4; ++i)
        {
            if (pad.buttonX)
            {
                // X-lock defensive stance
                speeds[i] = 0.0;
                targetAngles[i] = std::atan2(modPos[i].second, modPos[i].first);
            }
            else if (anyMotion)
            {
                const double mvx = vx - omegaIn * modPos[i].second;
                const double mvy = vy + omegaIn * modPos[i].first;
                speeds[i] = std::hypot(mvx, mvy);
                targetAngles[i] = std::atan2(mvy, mvx);
                maxSpeed = std::max(maxSpeed, speeds[i]);
            }
            else
            {
                speeds[i] = 0.0;
                targetAngles[i] = outputs.encoderPositions[Robot::DeviceSlotMap::SteerSlot(static_cast<uint32_t>(i))];
            }
        }

        for (uint32_t i = 0; i < 4; ++i)
        {
            const uint32_t steerSlot = Robot::DeviceSlotMap::SteerSlot(i);
            const uint32_t driveSlot = Robot::DeviceSlotMap::DriveSlot(i);
            const double curAngle = outputs.encoderPositions[steerSlot];
            double err = WrapAngleRad(targetAngles[i] - curAngle);
            double driveSign = 1.0;
            // Shortest-path steer optimization (> 90 deg flips wheel direction)
            if (std::abs(err) > kPi * 0.5)
            {
                err = WrapAngleRad(err + kPi);
                driveSign = -1.0;
            }

            const double steerV = std::clamp(err * cfg.steerKpVoltsPerRad, -12.0, 12.0);
            const double driveV = std::clamp(
                driveSign * (speeds[i] / maxSpeed) * cfg.maxDriveVolts * std::cos(err),
                -12.0, 12.0);

            outInputs.motorCommands[steerSlot].mode = Control::MotorControlMode::Voltage;
            outInputs.motorCommands[steerSlot].demand = steerV;
            outInputs.motorCommands[steerSlot].neutralMode = Control::NeutralMode::Brake;

            outInputs.motorCommands[driveSlot].mode = Control::MotorControlMode::Voltage;
            outInputs.motorCommands[driveSlot].demand = driveV;
            outInputs.motorCommands[driveSlot].neutralMode = Control::NeutralMode::Brake;
        }

        // Auxiliary mechanism slots [8..11] mapped cleanly for offline practice:
        // Slot 8: Intake / feeder rollers (LT), Slot 9: Flywheel / shooter (RT),
        // Slot 10: Secondary feeder/conveyor (RB), Slot 11: Arm/pivot jog (Right Stick Y)
        auto setAux = [&](size_t slot, double volts)
        {
            if (slot >= Control::MAX_MOTOR_SLOTS) return;
            outInputs.motorCommands[slot].mode = Control::MotorControlMode::Voltage;
            outInputs.motorCommands[slot].demand = std::clamp(volts, -12.0, 12.0);
            outInputs.motorCommands[slot].neutralMode = Control::NeutralMode::Brake;
        };
        if (pad.leftTrigger > 0.05f) setAux(8, pad.leftTrigger * 10.0);
        if (pad.rightTrigger > 0.05f) setAux(9, pad.rightTrigger * 11.5);
        if (pad.rightBumper) setAux(10, 9.0);
        const double auxAxis = ApplyDeadband(pad.rightY, cfg.deadband);
        if (std::abs(auxAxis) > 1e-4) setAux(11, auxAxis * 6.0);
    }
}
