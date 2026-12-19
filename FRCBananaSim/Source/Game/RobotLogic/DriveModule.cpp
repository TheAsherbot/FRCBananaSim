#include "Game/RobotLogic/DriveModule.h"
#include "Playground/SwerveIk.h"
#include "Robot/DeviceSlotMap.h"
#include <algorithm>
#include <cmath>
namespace FRCBananaSim::Game::RobotLogic
{
    void DriveModule::Reset()
    {
        m_cmdVx = 0.0;
        m_cmdVy = 0.0;
        m_cmdOmega = 0.0;
    }

    void DriveModule::Apply(const GameActions& a, double headingRad,
                            const Robot::Schema::RobotSidecar& sidecar,
                            const Control::SimOutputs& outputs,
                            Control::SimInputs& inputs, double dt)
    {
        if (sidecar.swerve.modules.size() != Control::SWERVE_MODULE_COUNT) return;
        double vx = a.driveForward * maxSpeedMps;
        double vy = a.driveLeft * maxSpeedMps;
        const double mag = std::hypot(vx, vy);
        if (mag > maxSpeedMps) { vx *= maxSpeedMps / mag; vy *= maxSpeedMps / mag; }
        // Slew-limit the commanded velocity vector (and yaw rate)
        // toward the driver demand; see maxAccelMps2. A non-positive
        // dt means no time passes, so the command holds.
        if (dt > 0.0)
        {
            const double dvx = vx - m_cmdVx;
            const double dvy = vy - m_cmdVy;
            const double dv = std::hypot(dvx, dvy);
            const double maxDv = maxAccelMps2 * dt;
            if (dv > maxDv && dv > 0.0)
            {
                m_cmdVx += dvx * (maxDv / dv);
                m_cmdVy += dvy * (maxDv / dv);
            }
            else
            {
                m_cmdVx = vx;
                m_cmdVy = vy;
            }
            const double targetOmega = a.rotate * maxOmegaRadPerSec;
            const double maxDomega = maxAngularAccelRadPerSec2 * dt;
            m_cmdOmega += std::clamp(targetOmega - m_cmdOmega,
                                     -maxDomega, maxDomega);
        }
        vx = m_cmdVx;
        vy = m_cmdVy;
        if (fieldCentric)
        {
            // Input is in the reference frame (forward =
            // fieldReferenceYawRad in the field frame); rotating by
            // -(heading - reference) takes it straight to robot frame.
            const double rel = headingRad - fieldReferenceYawRad;
            const double c = std::cos(rel), s = std::sin(rel);
            const double rvx = c * vx + s * vy;
            const double rvy = -s * vx + c * vy;
            vx = rvx; vy = rvy;
        }
        const double omega = m_cmdOmega;
        std::array<Playground::SwerveIkModuleLocation, Control::SWERVE_MODULE_COUNT> locations{};
        std::array<double, Control::SWERVE_MODULE_COUNT> currentAngles{};
        for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
        {
            auto loc = Robot::Schema::ModuleLocationNWU(sidecar.swerve.modules[i].posM);
            locations[i] = { loc.x, loc.y };
            currentAngles[i] = outputs.encoderPositions[Robot::DeviceSlotMap::SteerSlot(i)];
        }
        const auto states = Playground::ComputeSwerveIk(
            Playground::SwerveIkChassisSpeeds{ vx, vy, omega }, locations, currentAngles, maxSpeedMps);
        constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
        static constexpr Control::ClosedLoopGains kSteerGains{ 6.0, 0.0, 0.05, 0.1, 0.0, 0.0, 0.0 };
        static constexpr Control::ClosedLoopGains kDriveGains{ 0.05, 0.0, 0.0, 0.1, 0.12, 0.0, 0.0 };
        for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
        {
            const double current = currentAngles[i];
            const double target = current + Playground::WrapAnglePi(states[i].angleRad - current);
            auto& steer = inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)];
            steer.mode = Control::MotorControlMode::PositionVoltage;
            steer.demand = (target / kTwoPi) * sidecar.swerve.steerGearRatio;
            steer.gains = kSteerGains;
            steer.neutralMode = Control::NeutralMode::Brake;
            auto& drive = inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)];
            drive.mode = Control::MotorControlMode::VelocityVoltage;
            drive.demand = (states[i].speedMps / sidecar.swerve.wheelRadiusM / kTwoPi)
                * sidecar.swerve.driveGearRatio;
            drive.gains = kDriveGains;
            drive.neutralMode = Control::NeutralMode::Brake;
        }
    }
}
