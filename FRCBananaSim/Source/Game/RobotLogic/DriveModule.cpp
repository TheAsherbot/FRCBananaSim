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
                            Control::SimInputs& inputs, double dt,
                            const ActualMotion* actualMotion)
    {
        if (sidecar.swerve.modules.size() != Control::SWERVE_MODULE_COUNT) return;
        double vx = a.driveForward * maxSpeedMps;
        double vy = a.driveLeft * maxSpeedMps;
        const double mag = std::hypot(vx, vy);
        if (mag > maxSpeedMps) { vx *= maxSpeedMps / mag; vy *= maxSpeedMps / mag; }
        const double targetOmega = a.rotate * maxOmegaRadPerSec;

        // If a collision (wall/obstacle) stopped the robot while m_cmd was
        // slewed up, do not hold phantom slew momentum into the wall when the
        // driver releases, reverses, or turns away. On open carpet, actual
        // velocity tracks m_cmd closely so coast-down remains smooth.
        if (actualMotion != nullptr)
        {
            const double actRefYaw = fieldCentric ? fieldReferenceYawRad : headingRad;
            const double cRef = std::cos(actRefYaw), sRef = std::sin(actRefYaw);
            const double actVx = cRef * actualMotion->vxNwuMps + sRef * actualMotion->vyNwuMps;
            const double actVy = -sRef * actualMotion->vxNwuMps + cRef * actualMotion->vyNwuMps;

            const double cmdMag = std::hypot(m_cmdVx, m_cmdVy);
            if (cmdMag > 0.25)
            {
                const double ux = m_cmdVx / cmdMag;
                const double uy = m_cmdVy / cmdMag;
                const double targetProj = vx * ux + vy * uy;
                const double actProj = actVx * ux + actVy * uy;
                if (targetProj < cmdMag)
                {
                    const double margin = (targetProj > 1e-6 || actProj > 0.35) ? 0.35 : 0.0;
                    const double allowedProj = std::max(targetProj, std::max(0.0, actProj) + margin);
                    if (cmdMag > allowedProj)
                    {
                        const double drop = cmdMag - allowedProj;
                        m_cmdVx -= ux * drop;
                        m_cmdVy -= uy * drop;
                    }
                }
            }

            if (std::abs(m_cmdOmega) > 0.15)
            {
                const double sgn = (m_cmdOmega > 0.0) ? 1.0 : -1.0;
                const double magOmega = m_cmdOmega * sgn;
                const double targetProjW = targetOmega * sgn;
                const double actProjW = actualMotion->omegaRadPerSec * sgn;
                if (targetProjW < magOmega)
                {
                    const double marginW = (targetProjW > 1e-6 || actProjW > 0.25) ? 0.25 : 0.0;
                    const double allowedW = std::max(targetProjW, std::max(0.0, actProjW) + marginW);
                    if (magOmega > allowedW)
                    {
                        m_cmdOmega = sgn * allowedW;
                    }
                }
            }
        }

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
