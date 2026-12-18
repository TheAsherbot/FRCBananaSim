/**
 * @file ReplayRunner.cpp
 * @brief Deterministic 1 kHz zero-order-hold simulation replay and RMS metric evaluators.
 */

#include "Calibration/ReplayRunner.h"
#include "Calibration/ReplayStreams.h"
#include "Robot/DeviceSlotMap.h"

#include <algorithm>
#include <cmath>
#include <glm/gtc/quaternion.hpp>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
        constexpr double kPi = 3.14159265358979323846;

        double WrapAngleDiffRad(double a, double b)
        {
            double d = a - b;
            while (d > kPi) d -= 2.0 * kPi;
            while (d < -kPi) d += 2.0 * kPi;
            return d;
        }

        bool IsZeroPlaceholderSample(const CalibrationLogSample& s)
        {
            if (std::abs(s.chassisX_m) > 1e-12 || std::abs(s.chassisY_m) > 1e-12 ||
                std::abs(s.chassisYawRad) > 1e-12 || std::abs(s.chassisVxMps) > 1e-12 ||
                std::abs(s.chassisVyMps) > 1e-12 || std::abs(s.chassisOmegaRadps) > 1e-12 ||
                std::abs(s.totalCurrentA) > 1e-12 ||
                std::abs(s.mechPosSI) > 1e-12 || std::abs(s.mechVelSI) > 1e-12 ||
                std::abs(s.mechCurrentA) > 1e-12 || std::abs(s.mechCmd.demand) > 1e-12 ||
                std::abs(s.mechPosBSI) > 1e-12 || std::abs(s.mechVelBSI) > 1e-12 ||
                std::abs(s.mechCurrentBA) > 1e-12 || std::abs(s.mechCmdB.demand) > 1e-12)
            {
                return false;
            }
            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
            {
                if (std::abs(s.steerPosRad[m]) > 1e-12 || std::abs(s.steerVelRadps[m]) > 1e-12 ||
                    std::abs(s.steerCurrentA[m]) > 1e-12 || std::abs(s.steerCmds[m].demand) > 1e-12 ||
                    std::abs(s.drivePosRad[m]) > 1e-12 || std::abs(s.driveVelRadps[m]) > 1e-12 ||
                    std::abs(s.driveCurrentA[m]) > 1e-12 || std::abs(s.driveCmds[m].demand) > 1e-12)
                {
                    return false;
                }
            }
            return true;
        }

        bool HasInitialStateJump(const CalibrationLogSample& prev, const CalibrationLogSample& next)
        {
            if (std::abs(next.chassisX_m - prev.chassisX_m) > 0.05 ||
                std::abs(next.chassisY_m - prev.chassisY_m) > 0.05 ||
                std::abs(WrapAngleDiffRad(next.chassisYawRad, prev.chassisYawRad)) > 0.05 ||
                std::abs(next.mechPosSI - prev.mechPosSI) > 0.05 ||
                std::abs(next.mechPosBSI - prev.mechPosBSI) > 0.05)
            {
                return true;
            }
            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
            {
                if (std::abs(next.steerPosRad[m] - prev.steerPosRad[m]) > 0.05 ||
                    std::abs(next.drivePosRad[m] - prev.drivePosRad[m]) > 0.05)
                {
                    return true;
                }
            }
            return false;
        }
    }

    size_t ReplayRunner::FindFirstValidSampleIndex(
        const CalibrationLogBundle& bundle,
        size_t startIdx,
        size_t endIdx)
    {
        const size_t n = bundle.samples.size();
        const size_t lo = std::min(startIdx, n);
        const size_t hi = std::min(endIdx, n);
        if (lo >= hi) return lo;

        size_t idx = lo;
        while (idx + 1 < hi && IsZeroPlaceholderSample(bundle.samples[idx]))
        {
            if (IsZeroPlaceholderSample(bundle.samples[idx + 1]) ||
                HasInitialStateJump(bundle.samples[idx], bundle.samples[idx + 1]))
            {
                ++idx;
            }
            else
            {
                break;
            }
        }
        return idx;
    }

    bool ReplayRunner::DetectSteerVelocityScaleMismatch(
        const CalibrationLogBundle& bundle,
        double* outMedianRatio)
    {
        if (outMedianRatio) *outMedianRatio = 1.0;
        const size_t n = bundle.samples.size();
        if (n < 4) return false;
        const size_t firstValid = FindFirstValidSampleIndex(bundle, 0, n);
        if (firstValid + 2 >= n) return false;

        std::vector<double> ratios;
        size_t activePosMoving = 0;
        double maxLoggedAbsVel = 0.0;
        for (size_t k = firstValid + 1; k + 1 < n; ++k)
        {
            const double dt = bundle.samples[k + 1].timestampS - bundle.samples[k - 1].timestampS;
            if (dt <= 1e-4) continue;
            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
            {
                if ((bundle.activeModuleMask & (1u << m)) == 0u) continue;
                const double dTheta = WrapAngleDiffRad(
                    bundle.samples[k + 1].steerPosRad[m],
                    bundle.samples[k - 1].steerPosRad[m]);
                const double dThetaDt = dTheta / dt;
                const double loggedVel = bundle.samples[k].steerVelRadps[m];
                maxLoggedAbsVel = std::max(maxLoggedAbsVel, std::abs(loggedVel));
                if (std::abs(dThetaDt) > 1.0)
                {
                    ++activePosMoving;
                    if (std::abs(loggedVel) > 0.02)
                    {
                        ratios.push_back(dThetaDt / loggedVel);
                    }
                }
            }
        }

        if (activePosMoving >= 5 && maxLoggedAbsVel < 0.02)
        {
            if (outMedianRatio) *outMedianRatio = 0.0;
            return true;
        }
        if (ratios.size() < 5) return false;

        std::nth_element(ratios.begin(), ratios.begin() + ratios.size() / 2, ratios.end());
        const double medianRatio = ratios[ratios.size() / 2];
        if (outMedianRatio) *outMedianRatio = medianRatio;
        return (medianRatio < 0.5 || medianRatio > 2.0);
    }

    double ReplayRunner::GetConsistentSteerVelRadps(
        const CalibrationLogBundle& bundle,
        size_t idx,
        uint32_t mod,
        bool scaleMismatch,
        double detectedScaleRatio,
        size_t firstValidIdx)
    {
        if (idx >= bundle.samples.size() || mod >= Control::SWERVE_MODULE_COUNT) return 0.0;
        if (!scaleMismatch)
        {
            return bundle.samples[idx].steerVelRadps[mod];
        }
        if (std::abs(detectedScaleRatio) > 1e-6)
        {
            return bundle.samples[idx].steerVelRadps[mod] * detectedScaleRatio;
        }
        const size_t n = bundle.samples.size();
        const size_t lo = std::min(firstValidIdx, n - 1);
        if (idx == lo) return 0.0;
        const size_t iPrev = (idx > lo) ? (idx - 1) : idx;
        const size_t iNext = (idx + 1 < n) ? (idx + 1) : idx;
        const double dt = bundle.samples[iNext].timestampS - bundle.samples[iPrev].timestampS;
        if (dt <= 1e-6) return 0.0;
        const double dTheta = WrapAngleDiffRad(
            bundle.samples[iNext].steerPosRad[mod],
            bundle.samples[iPrev].steerPosRad[mod]);
        return dTheta / dt;
    }

    Robot::Drivetrain::Model::WheelContactProbe FlatCarpetTerrainProvider::QueryWheelContact(
        const glm::vec3& hubPosition, double wheelRadius, double /*wheelWidth*/) const
    {
        Robot::Drivetrain::Model::WheelContactProbe probe;
        probe.surfaceNormal = glm::vec3(0.0f, 0.0f, 1.0f);
        const double bottomZ = static_cast<double>(hubPosition.z) - wheelRadius;
        if (bottomZ < elevationZ_)
        {
            probe.hasContact = true;
            probe.penetrationDepth = elevationZ_ - bottomZ;
            probe.contactPoint = glm::vec3(hubPosition.x, hubPosition.y, static_cast<float>(elevationZ_));
        }
        return probe;
    }

    Robot::Drivetrain::Model::WheelContactProbe AirNoContactTerrainProvider::QueryWheelContact(
        const glm::vec3& /*hubPosition*/, double /*wheelRadius*/, double /*wheelWidth*/) const
    {
        return Robot::Drivetrain::Model::WheelContactProbe{};
    }

    ReplayResult ReplayRunner::ReplayBattery(
        const Actuation::BatteryModel& battery,
        const CalibrationLogBundle& bundle,
        size_t startIdx,
        size_t endIdx)
    {
        ReplayResult res;
        if (bundle.samples.empty()) return res;

        const size_t n = bundle.samples.size();
        const size_t lo = std::min(startIdx, n);
        const size_t hi = std::min(endIdx, n);
        if (lo >= hi) return res;

        res.predicted.reserve(hi - lo);
        BatteryReplayStream stream;
        stream.Reset(battery, bundle.samples[lo]);
        res.predicted.push_back(stream.CurrentPoint(bundle.samples[lo].timestampS));

        for (size_t k = lo; k + 1 < hi; ++k)
        {
            const double dtInterval = std::max(0.0, bundle.samples[k + 1].timestampS - bundle.samples[k].timestampS);
            res.predicted.push_back(stream.Advance(bundle.samples[k], dtInterval, bundle.samples[k + 1].timestampS));
        }

        res.metrics = ComputeRms(bundle, res.predicted, lo, hi);
        return res;
    }

    ReplayResult ReplayRunner::ReplaySwerve(
        const Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfg,
        const Actuation::BatteryModel& battery,
        const CalibrationLogBundle& bundle,
        bool onGround,
        const Robot::Drivetrain::Model::ITerrainProvider* terrain,
        size_t startIdx,
        size_t endIdx)
    {
        ReplayResult res;
        if (bundle.samples.empty()) return res;

        const size_t n = bundle.samples.size();
        const size_t lo = std::min(startIdx, n);
        const size_t hi = std::min(endIdx, n);
        if (lo >= hi) return res;

        const size_t seedIdx = FindFirstValidSampleIndex(bundle, lo, hi);
        SwerveReplayStream stream;
        stream.Reset(cfg, battery, bundle, seedIdx, onGround, terrain);

        res.predicted.reserve(hi - lo);
        for (size_t k = lo; k <= seedIdx; ++k)
        {
            res.predicted.push_back(stream.CurrentPoint(bundle.samples[k].timestampS));
        }

        for (size_t k = seedIdx; k + 1 < hi; ++k)
        {
            const auto& sk = bundle.samples[k];
            const double dt = std::max(0.0, bundle.samples[k + 1].timestampS - sk.timestampS);
            res.predicted.push_back(stream.Advance(sk, dt, bundle.samples[k + 1].timestampS));
        }

        res.metrics = ComputeRms(bundle, res.predicted, lo, hi);
        return res;
    }

    ReplayRmsMetrics ReplayRunner::ComputeRms(
        const CalibrationLogBundle& bundle,
        const std::vector<ReplayPredictedPoint>& predicted,
        size_t startIdx,
        size_t endIdx)
    {
        ReplayRmsMetrics m;
        const size_t n = bundle.samples.size();
        const size_t lo = std::min(startIdx, n);
        const size_t hi = std::min(endIdx, n);
        const size_t count = std::min(hi - lo, predicted.size());
        if (count == 0) return m;

        const size_t firstValid = FindFirstValidSampleIndex(bundle, lo, hi);
        const size_t skipLeading = (firstValid > lo) ? (firstValid - lo) : 0;
        const size_t evalStart = std::min(skipLeading, count);
        const size_t evalCount = (count > evalStart) ? (count - evalStart) : 0;
        if (evalCount == 0) return m;

        double steerVelScaleRatio = 1.0;
        const bool steerVelMismatch = DetectSteerVelocityScaleMismatch(bundle, &steerVelScaleRatio);

        double sumBattSq = 0.0;
        double sumSteerPosSq = 0.0;
        double sumSteerVelSq = 0.0;
        double sumDriveVelSq = 0.0;
        double sumSpeedSq = 0.0;
        double sumYawRateSq = 0.0;
        double sumMechPosSq = 0.0;
        double sumMechVelSq = 0.0;
        double sumMechBPosSq = 0.0;
        double sumMechBVelSq = 0.0;
        size_t modSamples = 0;

        for (size_t idx = evalStart; idx < count; ++idx)
        {
            const size_t sampleIdx = lo + idx;
            const auto& ref = bundle.samples[sampleIdx];
            const auto& pred = predicted[idx];

            const double dvBatt = pred.batteryVoltageV - ref.batteryVoltageV;
            sumBattSq += dvBatt * dvBatt;

            const double dvx = pred.chassisVxMps - ref.chassisVxMps;
            const double dvy = pred.chassisVyMps - ref.chassisVyMps;
            sumSpeedSq += 0.5 * (dvx * dvx + dvy * dvy);

            const double dwz = (pred.chassisOmegaRadps - ref.chassisOmegaRadps) * kRadToDeg;
            sumYawRateSq += dwz * dwz;

            const double dmp = pred.mechPosSI - ref.mechPosSI;
            const double dmv = pred.mechVelSI - ref.mechVelSI;
            sumMechPosSq += dmp * dmp;
            sumMechVelSq += dmv * dmv;

            const double dmbp = pred.mechPosBSI - ref.mechPosBSI;
            const double dmbv = pred.mechVelBSI - ref.mechVelBSI;
            sumMechBPosSq += dmbp * dmbp;
            sumMechBVelSq += dmbv * dmbv;

            for (uint32_t mod = 0; mod < Control::SWERVE_MODULE_COUNT; ++mod)
            {
                if ((bundle.activeModuleMask & (1u << mod)) == 0u) continue;
                const double refSteerVel = GetConsistentSteerVelRadps(bundle, sampleIdx, mod, steerVelMismatch, steerVelScaleRatio, firstValid);
                const double dPosDeg = WrapAngleDiffRad(pred.steerPosRad[mod], ref.steerPosRad[mod]) * kRadToDeg;
                const double dVelDegps = (pred.steerVelRadps[mod] - refSteerVel) * kRadToDeg;
                const double dDriveVel = pred.driveVelRadps[mod] - ref.driveVelRadps[mod];
                sumSteerPosSq += dPosDeg * dPosDeg;
                sumSteerVelSq += dVelDegps * dVelDegps;
                sumDriveVelSq += dDriveVel * dDriveVel;
                ++modSamples;
            }
        }

        const double invCount = 1.0 / static_cast<double>(evalCount);
        const double invMod = (modSamples > 0) ? (1.0 / static_cast<double>(modSamples)) : 1.0;

        m.sampleCount = evalCount;
        m.batteryVoltageRmsV = std::sqrt(sumBattSq * invCount);
        m.chassisSpeedRmsMps = std::sqrt(sumSpeedSq * invCount);
        m.chassisYawRateRmsDegps = std::sqrt(sumYawRateSq * invCount);
        m.mechPosRmsSI = std::sqrt(sumMechPosSq * invCount);
        m.mechVelRmsSI = std::sqrt(sumMechVelSq * invCount);
        m.mechBPosRmsSI = std::sqrt(sumMechBPosSq * invCount);
        m.mechBVelRmsSI = std::sqrt(sumMechBVelSq * invCount);
        m.steerPosRmsDeg = std::sqrt(sumSteerPosSq * invMod);
        m.steerVelRmsDegps = std::sqrt(sumSteerVelSq * invMod);
        m.driveVelRmsRadps = std::sqrt(sumDriveVelSq * invMod);
        return m;
    }

    namespace
    {
        template <typename ParamsT>
        ReplayResult RunMechanismStreamReplay(
            const ParamsT& params,
            const Actuation::BatteryModel& battery,
            const CalibrationLogBundle& bundle,
            size_t startIdx,
            size_t endIdx)
        {
            ReplayResult res;
            if (bundle.samples.empty()) return res;

            const size_t n = bundle.samples.size();
            const size_t lo = std::min(startIdx, n);
            const size_t hi = std::min(endIdx, n);
            if (lo >= hi) return res;

            const size_t seedIdx = ReplayRunner::FindFirstValidSampleIndex(bundle, lo, hi);
            MechanismReplayStream stream;
            stream.Reset(params, battery, bundle.samples[seedIdx]);

            res.predicted.reserve(hi - lo);
            for (size_t k = lo; k <= seedIdx; ++k)
            {
                res.predicted.push_back(
                    stream.CurrentPoint(bundle.samples[k].timestampS, bundle.samples[seedIdx].batteryVoltageV));
            }

            for (size_t k = seedIdx; k + 1 < hi; ++k)
            {
                const auto& sk = bundle.samples[k];
                const double dt = std::max(0.0, bundle.samples[k + 1].timestampS - sk.timestampS);
                res.predicted.push_back(stream.Advance(sk, dt, bundle.samples[k + 1].timestampS));
            }

            res.metrics = ReplayRunner::ComputeRms(bundle, res.predicted, lo, hi);
            return res;
        }
    }

    ReplayResult ReplayRunner::ReplayFlywheel(
        const Robot::Mechanisms::Model::FlywheelPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogBundle& bundle,
        size_t startIdx,
        size_t endIdx)
    {
        return RunMechanismStreamReplay(params, battery, bundle, startIdx, endIdx);
    }

    ReplayResult ReplayRunner::ReplayArm(
        const Robot::Mechanisms::Model::ArmPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogBundle& bundle,
        size_t startIdx,
        size_t endIdx)
    {
        return RunMechanismStreamReplay(params, battery, bundle, startIdx, endIdx);
    }

    ReplayResult ReplayRunner::ReplayElevator(
        const Robot::Mechanisms::Model::ElevatorPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogBundle& bundle,
        size_t startIdx,
        size_t endIdx)
    {
        return RunMechanismStreamReplay(params, battery, bundle, startIdx, endIdx);
    }

    ReplayResult ReplayRunner::ReplayDifferential(
        const Robot::Mechanisms::Model::DifferentialPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogBundle& bundle,
        size_t startIdx,
        size_t endIdx)
    {
        return RunMechanismStreamReplay(params, battery, bundle, startIdx, endIdx);
    }

    ReplayResult ReplayRunner::ReplayCoupled(
        const Robot::Mechanisms::Model::CoupledPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogBundle& bundle,
        size_t startIdx,
        size_t endIdx)
    {
        return RunMechanismStreamReplay(params, battery, bundle, startIdx, endIdx);
    }
}
