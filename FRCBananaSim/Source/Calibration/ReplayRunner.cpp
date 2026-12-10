/**
 * @file ReplayRunner.cpp
 * @brief Deterministic 1 kHz zero-order-hold simulation replay and RMS metric evaluators.
 */

#include "Calibration/ReplayRunner.h"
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

        double QuatYawRad(const glm::quat& q)
        {
            const double siny = 2.0 * (static_cast<double>(q.w) * q.z + static_cast<double>(q.x) * q.y);
            const double cosy = 1.0 - 2.0 * (static_cast<double>(q.y) * q.y + static_cast<double>(q.z) * q.z);
            return std::atan2(siny, cosy);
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

        ReplayPredictedPoint CaptureSwervePoint(
            double timestampS,
            const Robot::Drivetrain::Model::SwerveDrivetrainModel& model)
        {
            ReplayPredictedPoint pt;
            pt.timestampS = timestampS;
            pt.batteryVoltageV = model.GetBatteryTerminalVoltage();
            const auto& cs = model.GetChassisState();
            pt.chassisX_m = cs.position.x;
            pt.chassisY_m = cs.position.y;
            pt.chassisYawRad = QuatYawRad(cs.orientation);
            // Bundle chassisVx/Vy are robot-frame (CTRE ChassisSpeeds);
            // model linearVelocity is world-frame. Convert to robot frame
            // or speed residuals compare opposite signs at yaw ~180 deg.
            {
                const double cy = std::cos(pt.chassisYawRad);
                const double sy = std::sin(pt.chassisYawRad);
                pt.chassisVxMps = cy * cs.linearVelocity.x + sy * cs.linearVelocity.y;
                pt.chassisVyMps = -sy * cs.linearVelocity.x + cy * cs.linearVelocity.y;
            }
            pt.chassisOmegaRadps = cs.angularVelocity.z;

            for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
            {
                const auto& mod = model.GetModule(i);
                const auto& ms = mod.GetState();
                const double driveRatio = std::max(1e-6, mod.GetDriveMotor().GetGearRatio());
                const double cEff = (mod.GetDriveParams().actuatorType == Robot::Drivetrain::Model::ModuleActuatorType::DCMotor &&
                                     std::abs(mod.GetSteerParams().coupleRatio) > 1e-6)
                    ? ((mod.GetPlacement().driveMotorInverted ? -1.0 : 1.0) * mod.GetSteerParams().coupleRatio)
                    : 0.0;
                const double coupleToWheel = cEff / driveRatio;
                pt.steerPosRad[i] = ms.unwrappedSteerAngle;
                pt.steerVelRadps[i] = ms.steerVelocity;
                pt.steerCurrentA[i] = ms.steerStatorCurrent;
                pt.drivePosRad[i] = ms.wheelPosition + coupleToWheel * ms.unwrappedSteerAngle;
                pt.driveVelRadps[i] = ms.wheelVelocity + coupleToWheel * ms.steerVelocity;
                pt.driveCurrentA[i] = ms.driveStatorCurrent;
            }
            return pt;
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
        constexpr double kBatteryTauS = 0.015;
        double filteredV = battery.CalculateTerminalVoltage(bundle.samples[lo].totalCurrentA);

        ReplayPredictedPoint p0;
        p0.timestampS = bundle.samples[lo].timestampS;
        p0.batteryVoltageV = filteredV;
        res.predicted.push_back(p0);

        for (size_t k = lo; k + 1 < hi; ++k)
        {
            const double curA = bundle.samples[k].totalCurrentA;
            const double dtInterval = std::max(0.0, bundle.samples[k + 1].timestampS - bundle.samples[k].timestampS);
            const double targetV = battery.CalculateTerminalVoltage(curA);
            double remaining = dtInterval;
            while (remaining > 1e-9)
            {
                const double subDt = std::min(0.001, remaining);
                const double alpha = 1.0 - std::exp(-subDt / kBatteryTauS);
                filteredV += alpha * (targetV - filteredV);
                remaining -= subDt;
            }
            ReplayPredictedPoint pk;
            pk.timestampS = bundle.samples[k + 1].timestampS;
            pk.batteryVoltageV = filteredV;
            res.predicted.push_back(pk);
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

        FlatCarpetTerrainProvider defaultCarpet;
        AirNoContactTerrainProvider defaultAir;
        const Robot::Drivetrain::Model::ITerrainProvider& effTerrain =
            terrain ? *terrain : (onGround ? static_cast<const Robot::Drivetrain::Model::ITerrainProvider&>(defaultCarpet)
                                           : static_cast<const Robot::Drivetrain::Model::ITerrainProvider&>(defaultAir));

        Robot::Drivetrain::Model::SwerveDrivetrainModel model(cfg, battery);

        // Seed initial chassis pose & twist from the first valid sample.
        // Leading placeholder samples (all-zero before first hardware populate)
        // are skipped when seeding and not integrated across.
        const size_t seedIdx = FindFirstValidSampleIndex(bundle, lo, hi);
        double steerVelScaleRatio = 1.0;
        const bool steerVelMismatch = DetectSteerVelocityScaleMismatch(bundle, &steerVelScaleRatio);
        const auto& s0 = bundle.samples[seedIdx];
        const glm::vec3 curPos = model.GetChassisState().position;
        const glm::quat initRot = glm::angleAxis(static_cast<float>(s0.chassisYawRad), glm::vec3(0.0f, 0.0f, 1.0f));
        model.ApplyExternalCorrections(
            glm::vec3(static_cast<float>(s0.chassisX_m), static_cast<float>(s0.chassisY_m), curPos.z),
            initRot,
            // Seed velocity: bundle is robot-frame, model wants world.
            glm::vec3(
                static_cast<float>(std::cos(s0.chassisYawRad) * s0.chassisVxMps -
                                   std::sin(s0.chassisYawRad) * s0.chassisVyMps),
                static_cast<float>(std::sin(s0.chassisYawRad) * s0.chassisVxMps +
                                   std::cos(s0.chassisYawRad) * s0.chassisVyMps),
                0.0f),
            glm::vec3(0.0f, 0.0f, static_cast<float>(s0.chassisOmegaRadps)));

        // Seed module steer/wheel state from the first valid logged sample.
        {
            auto snap = model.CaptureSnapshot();
            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
            {
                auto& ms = snap.moduleStates[m];
                const auto& mod = model.GetModule(m);
                const double driveRatio = std::max(1e-6, mod.GetDriveMotor().GetGearRatio());
                const double cEff = (mod.GetDriveParams().actuatorType == Robot::Drivetrain::Model::ModuleActuatorType::DCMotor &&
                                     std::abs(mod.GetSteerParams().coupleRatio) > 1e-6)
                    ? ((mod.GetPlacement().driveMotorInverted ? -1.0 : 1.0) * mod.GetSteerParams().coupleRatio)
                    : 0.0;
                const double coupleToWheel = cEff / driveRatio;

                const double raw = s0.steerPosRad[m];
                double wrapped = std::fmod(raw + 3.141592653589793, 6.283185307179586);
                if (wrapped < 0.0) wrapped += 6.283185307179586;
                wrapped -= 3.141592653589793;
                ms.steerAngle = wrapped;
                ms.lastSteerAngle = wrapped;
                ms.unwrappedSteerAngle = raw;
                ms.steerVelocity = GetConsistentSteerVelRadps(bundle, seedIdx, m, steerVelMismatch, steerVelScaleRatio, seedIdx);
                ms.wheelPosition = s0.drivePosRad[m] - coupleToWheel * raw;
                ms.wheelVelocity = s0.driveVelRadps[m] - coupleToWheel * ms.steerVelocity;
                ms.linearVelocity = ms.wheelVelocity * cfg.tire.wheelRadius;
            }
            model.RestoreSnapshot(snap);
        }

        res.predicted.reserve(hi - lo);
        // Fill any skipped leading placeholder indices with the seeded state at their timestamps,
        // then start integrating from seedIdx so indices stay 1:1 aligned with bundle.samples[lo..hi).
        for (size_t k = lo; k <= seedIdx; ++k)
        {
            res.predicted.push_back(CaptureSwervePoint(bundle.samples[k].timestampS, model));
        }

        Control::SimInputs inputs;
        inputs.robotEnabled = true;

        for (size_t k = seedIdx; k + 1 < hi; ++k)
        {
            const auto& sk = bundle.samples[k];
            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
            {
                inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)] = sk.steerCmds[m];
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)] = sk.driveCmds[m];
                // Bundle logs agent-default 60/60 A limits; real Phoenix
                // limits may differ, so cap replay torque at cfg limits when set.
                if (cfg.steer.statorCurrentLimitA > 0.0)
                    inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].statorCurrentLimit =
                        cfg.steer.statorCurrentLimitA;
                if (cfg.drive.statorCurrentLimitA > 0.0)
                    inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].statorCurrentLimit =
                        cfg.drive.statorCurrentLimitA;
            }

            double remaining = std::max(0.0, bundle.samples[k + 1].timestampS - sk.timestampS);
            while (remaining > 1e-7)
            {
                const double subDt = std::min(0.001, remaining);
                model.Step(subDt, inputs, effTerrain, 1);
                // Standalone replay has no ElectricalSystem; update the
                // model's bus from its own supply current each step.
                model.GetBatteryBus()->Update(subDt, model.GetTotalSupplyCurrent());
                remaining -= subDt;
            }

            res.predicted.push_back(CaptureSwervePoint(bundle.samples[k + 1].timestampS, model));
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
        template <typename StateT, typename StepFn, typename ReadFn>
        ReplayResult ReplayMechanismGeneric(
            const Actuation::BatteryModel& battery,
            const CalibrationLogBundle& bundle,
            size_t startIdx,
            size_t endIdx,
            StateT state,
            StepFn&& stepFn,
            ReadFn&& readFn)
        {
            ReplayResult res;
            if (bundle.samples.empty()) return res;

            const size_t n = bundle.samples.size();
            const size_t lo = std::min(startIdx, n);
            const size_t hi = std::min(endIdx, n);
            if (lo >= hi) return res;

            const size_t seedIdx = ReplayRunner::FindFirstValidSampleIndex(bundle, lo, hi);
            res.predicted.reserve(hi - lo);
            for (size_t k = lo; k <= seedIdx; ++k)
            {
                ReplayPredictedPoint pk;
                pk.timestampS = bundle.samples[k].timestampS;
                pk.batteryVoltageV = bundle.samples[seedIdx].batteryVoltageV;
                readFn(state, pk);
                res.predicted.push_back(pk);
            }

            for (size_t k = seedIdx; k + 1 < hi; ++k)
            {
                const auto& sk = bundle.samples[k];
                const double busV = battery.CalculateTerminalVoltage(sk.totalCurrentA);
                double remaining = std::max(0.0, bundle.samples[k + 1].timestampS - sk.timestampS);
                while (remaining > 1e-7)
                {
                    const double subDt = std::min(0.001, remaining);
                    stepFn(state, sk, busV, subDt);
                    remaining -= subDt;
                }
                ReplayPredictedPoint pk;
                pk.timestampS = bundle.samples[k + 1].timestampS;
                pk.batteryVoltageV = busV;
                readFn(state, pk);
                res.predicted.push_back(pk);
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
        Robot::Mechanisms::Model::FlywheelPlantState state;
        const size_t seedIdx = FindFirstValidSampleIndex(bundle, startIdx, endIdx);
        if (!bundle.samples.empty() && seedIdx < bundle.samples.size())
        {
            state.angularPositionRad = bundle.samples[seedIdx].mechPosSI;
            state.angularVelocityRadps = bundle.samples[seedIdx].mechVelSI;
        }
        return ReplayMechanismGeneric(
            battery, bundle, startIdx, endIdx, state,
            [&](Robot::Mechanisms::Model::FlywheelPlantState& st, const CalibrationLogSample& sk, double vBus, double dt)
            {
                Robot::Mechanisms::Model::FlywheelPlantModel::Step(params, st, sk.mechCmd, vBus, dt);
            },
            [](const Robot::Mechanisms::Model::FlywheelPlantState& st, ReplayPredictedPoint& pt)
            {
                pt.mechPosSI = st.angularPositionRad;
                pt.mechVelSI = st.angularVelocityRadps;
                pt.mechCurrentA = st.statorCurrentA;
            });
    }

    ReplayResult ReplayRunner::ReplayArm(
        const Robot::Mechanisms::Model::ArmPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogBundle& bundle,
        size_t startIdx,
        size_t endIdx)
    {
        Robot::Mechanisms::Model::ArmPlantState state;
        const size_t seedIdx = FindFirstValidSampleIndex(bundle, startIdx, endIdx);
        if (!bundle.samples.empty() && seedIdx < bundle.samples.size())
        {
            state.angleRad = bundle.samples[seedIdx].mechPosSI;
            state.angularVelocityRadps = bundle.samples[seedIdx].mechVelSI;
        }
        return ReplayMechanismGeneric(
            battery, bundle, startIdx, endIdx, state,
            [&](Robot::Mechanisms::Model::ArmPlantState& st, const CalibrationLogSample& sk, double vBus, double dt)
            {
                Robot::Mechanisms::Model::ArmPlantModel::Step(params, st, sk.mechCmd, vBus, dt);
            },
            [](const Robot::Mechanisms::Model::ArmPlantState& st, ReplayPredictedPoint& pt)
            {
                pt.mechPosSI = st.angleRad;
                pt.mechVelSI = st.angularVelocityRadps;
                pt.mechCurrentA = st.statorCurrentA;
            });
    }

    ReplayResult ReplayRunner::ReplayElevator(
        const Robot::Mechanisms::Model::ElevatorPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogBundle& bundle,
        size_t startIdx,
        size_t endIdx)
    {
        Robot::Mechanisms::Model::ElevatorPlantState state;
        const size_t seedIdx = FindFirstValidSampleIndex(bundle, startIdx, endIdx);
        if (!bundle.samples.empty() && seedIdx < bundle.samples.size())
        {
            state.positionM = bundle.samples[seedIdx].mechPosSI;
            state.velocityMps = bundle.samples[seedIdx].mechVelSI;
        }
        return ReplayMechanismGeneric(
            battery, bundle, startIdx, endIdx, state,
            [&](Robot::Mechanisms::Model::ElevatorPlantState& st, const CalibrationLogSample& sk, double vBus, double dt)
            {
                Robot::Mechanisms::Model::ElevatorPlantModel::Step(params, st, sk.mechCmd, vBus, dt);
            },
            [](const Robot::Mechanisms::Model::ElevatorPlantState& st, ReplayPredictedPoint& pt)
            {
                pt.mechPosSI = st.positionM;
                pt.mechVelSI = st.velocityMps;
                pt.mechCurrentA = st.statorCurrentA;
            });
    }

    ReplayResult ReplayRunner::ReplayDifferential(
        const Robot::Mechanisms::Model::DifferentialPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogBundle& bundle,
        size_t startIdx,
        size_t endIdx)
    {
        Robot::Mechanisms::Model::DifferentialPlantState state;
        const size_t seedIdx = FindFirstValidSampleIndex(bundle, startIdx, endIdx);
        if (!bundle.samples.empty() && seedIdx < bundle.samples.size())
        {
            state.posARad = bundle.samples[seedIdx].mechPosSI;
            state.velARadps = bundle.samples[seedIdx].mechVelSI;
            state.posBRad = bundle.samples[seedIdx].mechPosBSI;
            state.velBRadps = bundle.samples[seedIdx].mechVelBSI;
        }
        return ReplayMechanismGeneric(
            battery, bundle, startIdx, endIdx, state,
            [&](Robot::Mechanisms::Model::DifferentialPlantState& st, const CalibrationLogSample& sk, double vBus, double dt)
            {
                Robot::Mechanisms::Model::DifferentialPlantModel::Step(params, st, sk.mechCmd, sk.mechCmdB, vBus, dt);
            },
            [](const Robot::Mechanisms::Model::DifferentialPlantState& st, ReplayPredictedPoint& pt)
            {
                pt.mechPosSI = st.posARad;
                pt.mechVelSI = st.velARadps;
                pt.mechCurrentA = st.currentAA;
                pt.mechPosBSI = st.posBRad;
                pt.mechVelBSI = st.velBRadps;
                pt.mechCurrentBA = st.currentBA;
            });
    }

    ReplayResult ReplayRunner::ReplayCoupled(
        const Robot::Mechanisms::Model::CoupledPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogBundle& bundle,
        size_t startIdx,
        size_t endIdx)
    {
        Robot::Mechanisms::Model::CoupledPlantState state;
        const size_t seedIdx = FindFirstValidSampleIndex(bundle, startIdx, endIdx);
        if (!bundle.samples.empty() && seedIdx < bundle.samples.size())
        {
            state.posASI = bundle.samples[seedIdx].mechPosSI;
            state.velASI = bundle.samples[seedIdx].mechVelSI;
            state.posBSI = bundle.samples[seedIdx].mechPosBSI;
            state.velBSI = bundle.samples[seedIdx].mechVelBSI;
        }
        return ReplayMechanismGeneric(
            battery, bundle, startIdx, endIdx, state,
            [&](Robot::Mechanisms::Model::CoupledPlantState& st, const CalibrationLogSample& sk, double vBus, double dt)
            {
                Robot::Mechanisms::Model::CoupledPlantModel::Step(params, st, sk.mechCmd, sk.mechCmdB, vBus, dt);
            },
            [](const Robot::Mechanisms::Model::CoupledPlantState& st, ReplayPredictedPoint& pt)
            {
                pt.mechPosSI = st.posASI;
                pt.mechVelSI = st.velASI;
                pt.mechCurrentA = st.currentAA;
                pt.mechPosBSI = st.posBSI;
                pt.mechVelBSI = st.velBSI;
                pt.mechCurrentBA = st.currentBA;
            });
    }
}
