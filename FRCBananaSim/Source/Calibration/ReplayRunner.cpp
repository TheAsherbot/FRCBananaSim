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
                const auto& ms = model.GetModule(i).GetState();
                pt.steerPosRad[i] = ms.unwrappedSteerAngle;
                pt.steerVelRadps[i] = ms.steerVelocity;
                pt.steerCurrentA[i] = ms.steerStatorCurrent;
                pt.drivePosRad[i] = ms.wheelPosition;
                pt.driveVelRadps[i] = ms.wheelVelocity;
                pt.driveCurrentA[i] = ms.driveStatorCurrent;
            }
            return pt;
        }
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
        // Bundle sample 0 is all-zero (recorded before the first hardware
        // populate); seeding from it starts modules at 0 rad and yaw 0
        // while the real robot starts at its actual angles/heading, so
        // logged drive volts then rotate the replay robot in place.
        size_t seedIdx = lo;
        while (seedIdx + 1 < hi)
        {
            const auto& cand = bundle.samples[seedIdx];
            bool valid = cand.chassisX_m != 0.0 || cand.chassisY_m != 0.0 ||
                         cand.chassisYawRad != 0.0;
            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT && !valid; ++m)
                valid = cand.steerPosRad[m] != 0.0 || cand.drivePosRad[m] != 0.0;
            if (valid) break;
            ++seedIdx;
        }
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

        // Seed module steer/wheel state from the first logged sample.
        // Without this the replay starts every module at 0 rad while the
        // real robot starts at its logged angles, so drive forces point
        // the wrong way and the replay chassis barely translates.
        {
            auto snap = model.CaptureSnapshot();
            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
            {
                auto& ms = snap.moduleStates[m];
                const double raw = s0.steerPosRad[m];
                double wrapped = std::fmod(raw + 3.141592653589793, 6.283185307179586);
                if (wrapped < 0.0) wrapped += 6.283185307179586;
                wrapped -= 3.141592653589793;
                ms.steerAngle = wrapped;
                ms.lastSteerAngle = wrapped;
                ms.unwrappedSteerAngle = raw;
                ms.steerVelocity = s0.steerVelRadps[m];
                ms.wheelPosition = s0.drivePosRad[m];
                ms.wheelVelocity = s0.driveVelRadps[m];
            }
            model.RestoreSnapshot(snap);
        }

        res.predicted.reserve(hi - lo);
        res.predicted.push_back(CaptureSwervePoint(s0.timestampS, model));

        Control::SimInputs inputs;
        inputs.robotEnabled = true;

        for (size_t k = lo; k + 1 < hi; ++k)
        {
            const auto& sk = bundle.samples[k];
            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
            {
                inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)] = sk.steerCmds[m];
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)] = sk.driveCmds[m];
                // Bundle logs agent-default 60/60 A limits; real Phoenix
                // limits are lower, so cap replay torque at cfg limits.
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

        for (size_t idx = 0; idx < count; ++idx)
        {
            const auto& ref = bundle.samples[lo + idx];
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
                const double dPosDeg = WrapAngleDiffRad(pred.steerPosRad[mod], ref.steerPosRad[mod]) * kRadToDeg;
                const double dVelDegps = (pred.steerVelRadps[mod] - ref.steerVelRadps[mod]) * kRadToDeg;
                const double dDriveVel = pred.driveVelRadps[mod] - ref.driveVelRadps[mod];
                sumSteerPosSq += dPosDeg * dPosDeg;
                sumSteerVelSq += dVelDegps * dVelDegps;
                sumDriveVelSq += dDriveVel * dDriveVel;
                ++modSamples;
            }
        }

        const double invCount = 1.0 / static_cast<double>(count);
        const double invMod = (modSamples > 0) ? (1.0 / static_cast<double>(modSamples)) : 1.0;

        m.sampleCount = count;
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

            res.predicted.reserve(hi - lo);
            const auto& s0 = bundle.samples[lo];
            ReplayPredictedPoint p0;
            p0.timestampS = s0.timestampS;
            p0.batteryVoltageV = s0.batteryVoltageV;
            readFn(state, p0);
            res.predicted.push_back(p0);

            for (size_t k = lo; k + 1 < hi; ++k)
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
        if (!bundle.samples.empty() && startIdx < bundle.samples.size())
        {
            state.angularPositionRad = bundle.samples[startIdx].mechPosSI;
            state.angularVelocityRadps = bundle.samples[startIdx].mechVelSI;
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
        if (!bundle.samples.empty() && startIdx < bundle.samples.size())
        {
            state.angleRad = bundle.samples[startIdx].mechPosSI;
            state.angularVelocityRadps = bundle.samples[startIdx].mechVelSI;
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
        if (!bundle.samples.empty() && startIdx < bundle.samples.size())
        {
            state.positionM = bundle.samples[startIdx].mechPosSI;
            state.velocityMps = bundle.samples[startIdx].mechVelSI;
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
        if (!bundle.samples.empty() && startIdx < bundle.samples.size())
        {
            state.posARad = bundle.samples[startIdx].mechPosSI;
            state.velARadps = bundle.samples[startIdx].mechVelSI;
            state.posBRad = bundle.samples[startIdx].mechPosBSI;
            state.velBRadps = bundle.samples[startIdx].mechVelBSI;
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
        if (!bundle.samples.empty() && startIdx < bundle.samples.size())
        {
            state.posASI = bundle.samples[startIdx].mechPosSI;
            state.velASI = bundle.samples[startIdx].mechVelSI;
            state.posBSI = bundle.samples[startIdx].mechPosBSI;
            state.velBSI = bundle.samples[startIdx].mechVelBSI;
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
