#include "Game/RobotLogic/TurretModule.h"
#include <cmath>

namespace FRCBananaSim::Game::RobotLogic
{
    double TurretModule::JointCenterRad() const
    {
        if (config.jointAtForwardRadEstimate >= 0.0)
            return config.jointAtForwardRadEstimate;
        // CAD rest pose (facing +X forward) corresponds to joint angle 0 rad
        // (matching RobotAssembler jc.restPosition = 0), so e.g. [90, 270 deg]
        // maps directly to [90, 270 deg] CCW azimuth.
        return 0.0;
    }
    double TurretModule::JointForAzimuth(double azimuthRad) const
    {
        return JointCenterRad() + config.directionSignEstimate * azimuthRad;
    }
    double TurretModule::AzimuthForJoint(double jointRad) const
    {
        return config.directionSignEstimate * (jointRad - JointCenterRad());
    }
    double TurretModule::MinAzimuthRad() const
    {
        if (!turret.present || !turret.hasLimits) return -kPi / 2.0;
        const double a = AzimuthForJoint(turret.minJointRad);
        const double b = AzimuthForJoint(turret.maxJointRad);
        return a < b ? a : b;
    }
    double TurretModule::MaxAzimuthRad() const
    {
        if (!turret.present || !turret.hasLimits) return kPi / 2.0;
        const double a = AzimuthForJoint(turret.minJointRad);
        const double b = AzimuthForJoint(turret.maxJointRad);
        return a > b ? a : b;
    }

    bool TurretModule::Apply(double targetAzimuthRad,
                             const Control::SimOutputs& outputs,
                             Control::SimInputs& inputs)
    {
        m_status.present = turret.present;
        m_status.minAzimuthRad = MinAzimuthRad();
        m_status.maxAzimuthRad = MaxAzimuthRad();
        double wrapped = WrapPi(targetAzimuthRad);
        if (wrapped < m_status.minAzimuthRad && wrapped + kTwoPi <= m_status.maxAzimuthRad)
            wrapped += kTwoPi;
        else if (wrapped > m_status.maxAzimuthRad && wrapped - kTwoPi >= m_status.minAzimuthRad)
            wrapped -= kTwoPi;
        m_status.targetAzimuthRad = wrapped;
        m_status.targetInRange =
            m_status.targetAzimuthRad >= m_status.minAzimuthRad &&
            m_status.targetAzimuthRad <= m_status.maxAzimuthRad;

        if (!turret.present)
        {
            // No turret on this robot: the chassis itself must face the
            // target. Honest fixed-shooter behavior, no fake aiming.
            m_status.currentAzimuthRad = 0.0;
            m_status.onTarget = std::abs(m_status.targetAzimuthRad) <=
                config.onTargetTolRad;
            return m_status.onTarget;
        }

        const double clampedAzimuth = Clamp(m_status.targetAzimuthRad,
            m_status.minAzimuthRad, m_status.maxAzimuthRad);
        const double jointTarget = ClampToLimits(turret,
            JointForAzimuth(clampedAzimuth));
        // Playground turret gains (V per rotor rotation), proven family.
        static constexpr Control::ClosedLoopGains kTurretGains{
            24.0, 0.0, 1.2, 0.0, 0.0, 0.0, 0.0 };
        CommandJointPosition(turret, jointTarget, kTurretGains, inputs);

        m_status.currentAzimuthRad =
            AzimuthForJoint(JointAngleRad(turret, outputs));
        m_status.onTarget = m_status.targetInRange &&
            std::abs(WrapPi(m_status.currentAzimuthRad -
                            m_status.targetAzimuthRad)) <=
                config.onTargetTolRad;
        return m_status.targetInRange;
    }
}
