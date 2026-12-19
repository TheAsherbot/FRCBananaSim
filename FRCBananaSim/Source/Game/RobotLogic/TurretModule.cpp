#include "Game/RobotLogic/TurretModule.h"
#include <cmath>

namespace FRCBananaSim::Game::RobotLogic
{
    double TurretModule::JointCenterRad() const
    {
        if (turret.hasLimits)
            return 0.5 * (turret.minJointRad + turret.maxJointRad);
        return kPi;
    }
    double TurretModule::CenterAzimuthRad() const
    {
        return config.azimuthAtJointCenterRadEstimate;
    }
    double TurretModule::HalfRangeRad() const
    {
        if (!turret.present || !turret.hasLimits) return kPi / 2.0;
        return 0.5 * std::abs(turret.maxJointRad - turret.minJointRad);
    }
    double TurretModule::JointForAzimuth(double azimuthRad) const
    {
        // Relative-to-center so azimuths near the center (front,
        // wheel side) map to the middle of travel, not to a stop.
        const double rel = WrapPi(azimuthRad - CenterAzimuthRad());
        return JointCenterRad() + config.directionSignEstimate * rel;
    }
    double TurretModule::AzimuthForJoint(double jointRad) const
    {
        return WrapPi(CenterAzimuthRad() +
            config.directionSignEstimate * (jointRad - JointCenterRad()));
    }
    double TurretModule::MinAzimuthRad() const
    {
        return CenterAzimuthRad() - HalfRangeRad();
    }
    double TurretModule::MaxAzimuthRad() const
    {
        return CenterAzimuthRad() + HalfRangeRad();
    }

    bool TurretModule::Apply(double targetAzimuthRad,
                             const Control::SimOutputs& outputs,
                             Control::SimInputs& inputs)
    {
        m_status.present = turret.present;
        m_status.minAzimuthRad = MinAzimuthRad();
        m_status.maxAzimuthRad = MaxAzimuthRad();
        m_status.targetAzimuthRad = WrapPi(targetAzimuthRad);
        // Wrap-safe range check: reachable set is center +/- half
        // range (Comp 2: front +/- 90deg = right..left, wheel side).
        const double targetRel =
            WrapPi(m_status.targetAzimuthRad - CenterAzimuthRad());
        m_status.targetInRange =
            std::abs(targetRel) <= HalfRangeRad();

        if (!turret.present)
        {
            // No turret on this robot: the chassis itself must face the
            // target. Honest fixed-shooter behavior, no fake aiming.
            m_status.currentAzimuthRad = 0.0;
            m_status.onTarget = std::abs(m_status.targetAzimuthRad) <=
                config.onTargetTolRad;
            return m_status.onTarget;
        }

        const double clampedRel = Clamp(targetRel,
            -HalfRangeRad(), HalfRangeRad());
        const double jointTarget = ClampToLimits(turret,
            JointCenterRad() +
                config.directionSignEstimate * clampedRel);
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
