/**
 * @file ReplayStreams.cpp
 * @brief Stateful 1 kHz ZOH replay streams for battery, mechanisms, and swerve drivetrain.
 */

#include "Calibration/ReplayStreams.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/quaternion.hpp>

#include "Robot/DeviceSlotMap.h"

namespace FRCBananaSim::Calibration
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;
        constexpr double kTwoPi = 2.0 * kPi;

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

    // -------------------------------------------------------------------------
    // BatteryReplayStream
    // -------------------------------------------------------------------------

    void BatteryReplayStream::Reset(const Actuation::BatteryModel& battery, const CalibrationLogSample& seed)
    {
        battery_ = battery;
        filteredV_ = battery_.CalculateTerminalVoltage(seed.totalCurrentA);
        initialized_ = true;
    }

    ReplayPredictedPoint BatteryReplayStream::CurrentPoint(double timestampS) const
    {
        ReplayPredictedPoint pt;
        pt.timestampS = timestampS;
        pt.batteryVoltageV = filteredV_;
        return pt;
    }

    ReplayPredictedPoint BatteryReplayStream::Advance(
        const CalibrationLogSample& k,
        double dtToNextS,
        double nextTimestampS)
    {
        constexpr double kBatteryTauS = 0.015;
        const double targetV = battery_.CalculateTerminalVoltage(k.totalCurrentA);
        double remaining = std::max(0.0, dtToNextS);
        while (remaining > 1e-9)
        {
            const double subDt = std::min(0.001, remaining);
            const double alpha = 1.0 - std::exp(-subDt / kBatteryTauS);
            filteredV_ += alpha * (targetV - filteredV_);
            remaining -= subDt;
        }
        return CurrentPoint(nextTimestampS);
    }

    // -------------------------------------------------------------------------
    // MechanismReplayStream
    // -------------------------------------------------------------------------

    void MechanismReplayStream::Reset(
        const Robot::Mechanisms::Model::FlywheelPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogSample& seed)
    {
        kind_ = Kind::Flywheel;
        battery_ = battery;
        params_ = params;
        Robot::Mechanisms::Model::FlywheelPlantState st;
        st.angularPositionRad = seed.mechPosSI;
        st.angularVelocityRadps = seed.mechVelSI;
        state_ = st;
    }

    void MechanismReplayStream::Reset(
        const Robot::Mechanisms::Model::ArmPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogSample& seed)
    {
        kind_ = Kind::Arm;
        battery_ = battery;
        params_ = params;
        Robot::Mechanisms::Model::ArmPlantState st;
        st.angleRad = seed.mechPosSI;
        st.angularVelocityRadps = seed.mechVelSI;
        state_ = st;
    }

    void MechanismReplayStream::Reset(
        const Robot::Mechanisms::Model::ElevatorPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogSample& seed)
    {
        kind_ = Kind::Elevator;
        battery_ = battery;
        params_ = params;
        Robot::Mechanisms::Model::ElevatorPlantState st;
        st.positionM = seed.mechPosSI;
        st.velocityMps = seed.mechVelSI;
        state_ = st;
    }

    void MechanismReplayStream::Reset(
        const Robot::Mechanisms::Model::DifferentialPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogSample& seed)
    {
        kind_ = Kind::Differential;
        battery_ = battery;
        params_ = params;
        Robot::Mechanisms::Model::DifferentialPlantState st;
        st.posARad = seed.mechPosSI;
        st.velARadps = seed.mechVelSI;
        st.posBRad = seed.mechPosBSI;
        st.velBRadps = seed.mechVelBSI;
        state_ = st;
    }

    void MechanismReplayStream::Reset(
        const Robot::Mechanisms::Model::CoupledPlantParams& params,
        const Actuation::BatteryModel& battery,
        const CalibrationLogSample& seed)
    {
        kind_ = Kind::Coupled;
        battery_ = battery;
        params_ = params;
        Robot::Mechanisms::Model::CoupledPlantState st;
        st.posASI = seed.mechPosSI;
        st.velASI = seed.mechVelSI;
        st.posBSI = seed.mechPosBSI;
        st.velBSI = seed.mechVelBSI;
        state_ = st;
    }

    void MechanismReplayStream::ReadStateIntoPoint(ReplayPredictedPoint& pt) const
    {
        switch (kind_)
        {
        case Kind::Flywheel:
        {
            const auto& st = std::get<Robot::Mechanisms::Model::FlywheelPlantState>(state_);
            pt.mechPosSI = st.angularPositionRad;
            pt.mechVelSI = st.angularVelocityRadps;
            pt.mechCurrentA = st.statorCurrentA;
            break;
        }
        case Kind::Arm:
        {
            const auto& st = std::get<Robot::Mechanisms::Model::ArmPlantState>(state_);
            pt.mechPosSI = st.angleRad;
            pt.mechVelSI = st.angularVelocityRadps;
            pt.mechCurrentA = st.statorCurrentA;
            break;
        }
        case Kind::Elevator:
        {
            const auto& st = std::get<Robot::Mechanisms::Model::ElevatorPlantState>(state_);
            pt.mechPosSI = st.positionM;
            pt.mechVelSI = st.velocityMps;
            pt.mechCurrentA = st.statorCurrentA;
            break;
        }
        case Kind::Differential:
        {
            const auto& st = std::get<Robot::Mechanisms::Model::DifferentialPlantState>(state_);
            pt.mechPosSI = st.posARad;
            pt.mechVelSI = st.velARadps;
            pt.mechCurrentA = st.currentAA;
            pt.mechPosBSI = st.posBRad;
            pt.mechVelBSI = st.velBRadps;
            pt.mechCurrentBA = st.currentBA;
            break;
        }
        case Kind::Coupled:
        {
            const auto& st = std::get<Robot::Mechanisms::Model::CoupledPlantState>(state_);
            pt.mechPosSI = st.posASI;
            pt.mechVelSI = st.velASI;
            pt.mechCurrentA = st.currentAA;
            pt.mechPosBSI = st.posBSI;
            pt.mechVelBSI = st.velBSI;
            pt.mechCurrentBA = st.currentBA;
            break;
        }
        default:
            break;
        }
    }

    ReplayPredictedPoint MechanismReplayStream::CurrentPoint(double timestampS, double batteryVoltageV) const
    {
        ReplayPredictedPoint pt;
        pt.timestampS = timestampS;
        pt.batteryVoltageV = batteryVoltageV;
        ReadStateIntoPoint(pt);
        return pt;
    }

    ReplayPredictedPoint MechanismReplayStream::Advance(
        const CalibrationLogSample& sk,
        double dtToNextS,
        double nextTimestampS)
    {
        const double busV = battery_.CalculateTerminalVoltage(sk.totalCurrentA);
        double remaining = std::max(0.0, dtToNextS);
        while (remaining > 1e-7)
        {
            const double subDt = std::min(0.001, remaining);
            switch (kind_)
            {
            case Kind::Flywheel:
                Robot::Mechanisms::Model::FlywheelPlantModel::Step(
                    std::get<Robot::Mechanisms::Model::FlywheelPlantParams>(params_),
                    std::get<Robot::Mechanisms::Model::FlywheelPlantState>(state_),
                    sk.mechCmd, busV, subDt);
                break;
            case Kind::Arm:
                Robot::Mechanisms::Model::ArmPlantModel::Step(
                    std::get<Robot::Mechanisms::Model::ArmPlantParams>(params_),
                    std::get<Robot::Mechanisms::Model::ArmPlantState>(state_),
                    sk.mechCmd, busV, subDt);
                break;
            case Kind::Elevator:
                Robot::Mechanisms::Model::ElevatorPlantModel::Step(
                    std::get<Robot::Mechanisms::Model::ElevatorPlantParams>(params_),
                    std::get<Robot::Mechanisms::Model::ElevatorPlantState>(state_),
                    sk.mechCmd, busV, subDt);
                break;
            case Kind::Differential:
                Robot::Mechanisms::Model::DifferentialPlantModel::Step(
                    std::get<Robot::Mechanisms::Model::DifferentialPlantParams>(params_),
                    std::get<Robot::Mechanisms::Model::DifferentialPlantState>(state_),
                    sk.mechCmd, sk.mechCmdB, busV, subDt);
                break;
            case Kind::Coupled:
                Robot::Mechanisms::Model::CoupledPlantModel::Step(
                    std::get<Robot::Mechanisms::Model::CoupledPlantParams>(params_),
                    std::get<Robot::Mechanisms::Model::CoupledPlantState>(state_),
                    sk.mechCmd, sk.mechCmdB, busV, subDt);
                break;
            default:
                break;
            }
            remaining -= subDt;
        }
        return CurrentPoint(nextTimestampS, busV);
    }

    const Robot::Mechanisms::Model::FlywheelPlantState* MechanismReplayStream::FlywheelState() const
    {
        return std::get_if<Robot::Mechanisms::Model::FlywheelPlantState>(&state_);
    }

    const Robot::Mechanisms::Model::ArmPlantState* MechanismReplayStream::ArmState() const
    {
        return std::get_if<Robot::Mechanisms::Model::ArmPlantState>(&state_);
    }

    const Robot::Mechanisms::Model::ElevatorPlantState* MechanismReplayStream::ElevatorState() const
    {
        return std::get_if<Robot::Mechanisms::Model::ElevatorPlantState>(&state_);
    }

    const Robot::Mechanisms::Model::DifferentialPlantState* MechanismReplayStream::DifferentialState() const
    {
        return std::get_if<Robot::Mechanisms::Model::DifferentialPlantState>(&state_);
    }

    const Robot::Mechanisms::Model::CoupledPlantState* MechanismReplayStream::CoupledState() const
    {
        return std::get_if<Robot::Mechanisms::Model::CoupledPlantState>(&state_);
    }

    // -------------------------------------------------------------------------
    // SwerveReplayStream
    // -------------------------------------------------------------------------

    void SwerveReplayStream::Reset(
        const Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfg,
        const Actuation::BatteryModel& battery,
        const CalibrationLogSample& seed,
        const std::array<double, Control::SWERVE_MODULE_COUNT>* overrideSteerVelRadps,
        bool onGround,
        const Robot::Drivetrain::Model::ITerrainProvider* terrain)
    {
        cfg_ = cfg;
        effTerrain_ = terrain ? terrain
            : (onGround ? static_cast<const Robot::Drivetrain::Model::ITerrainProvider*>(&defaultCarpet_)
                        : static_cast<const Robot::Drivetrain::Model::ITerrainProvider*>(&defaultAir_));

        model_ = std::make_unique<Robot::Drivetrain::Model::SwerveDrivetrainModel>(cfg_, battery);

        const glm::vec3 curPos = model_->GetChassisState().position;
        const glm::quat initRot = glm::angleAxis(static_cast<float>(seed.chassisYawRad), glm::vec3(0.0f, 0.0f, 1.0f));
        model_->ApplyExternalCorrections(
            glm::vec3(static_cast<float>(seed.chassisX_m), static_cast<float>(seed.chassisY_m), curPos.z),
            initRot,
            glm::vec3(
                static_cast<float>(std::cos(seed.chassisYawRad) * seed.chassisVxMps -
                                   std::sin(seed.chassisYawRad) * seed.chassisVyMps),
                static_cast<float>(std::sin(seed.chassisYawRad) * seed.chassisVxMps +
                                   std::cos(seed.chassisYawRad) * seed.chassisVyMps),
                0.0f),
            glm::vec3(0.0f, 0.0f, static_cast<float>(seed.chassisOmegaRadps)));

        auto snap = model_->CaptureSnapshot();
        for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
        {
            auto& ms = snap.moduleStates[m];
            const auto& mod = model_->GetModule(m);
            const double driveRatio = std::max(1e-6, mod.GetDriveMotor().GetGearRatio());
            const double cEff = (mod.GetDriveParams().actuatorType == Robot::Drivetrain::Model::ModuleActuatorType::DCMotor &&
                                 std::abs(mod.GetSteerParams().coupleRatio) > 1e-6)
                ? ((mod.GetPlacement().driveMotorInverted ? -1.0 : 1.0) * mod.GetSteerParams().coupleRatio)
                : 0.0;
            const double coupleToWheel = cEff / driveRatio;

            const double raw = seed.steerPosRad[m];
            double wrapped = std::fmod(raw + kPi, kTwoPi);
            if (wrapped < 0.0) wrapped += kTwoPi;
            wrapped -= kPi;
            ms.steerAngle = wrapped;
            ms.lastSteerAngle = wrapped;
            ms.unwrappedSteerAngle = raw;
            ms.steerVelocity = overrideSteerVelRadps ? (*overrideSteerVelRadps)[m] : seed.steerVelRadps[m];
            ms.wheelPosition = seed.drivePosRad[m] - coupleToWheel * raw;
            ms.wheelVelocity = seed.driveVelRadps[m] - coupleToWheel * ms.steerVelocity;
            ms.linearVelocity = ms.wheelVelocity * cfg_.tire.wheelRadius;
        }
        model_->RestoreSnapshot(snap);
    }

    void SwerveReplayStream::Reset(
        const Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfg,
        const Actuation::BatteryModel& battery,
        const CalibrationLogBundle& bundle,
        size_t seedIdx,
        bool onGround,
        const Robot::Drivetrain::Model::ITerrainProvider* terrain)
    {
        double steerVelScaleRatio = 1.0;
        const bool steerVelMismatch = ReplayRunner::DetectSteerVelocityScaleMismatch(bundle, &steerVelScaleRatio);
        std::array<double, Control::SWERVE_MODULE_COUNT> steerVels{};
        for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
        {
            steerVels[m] = ReplayRunner::GetConsistentSteerVelRadps(
                bundle, seedIdx, m, steerVelMismatch, steerVelScaleRatio, seedIdx);
        }
        Reset(cfg, battery, bundle.samples[seedIdx], &steerVels, onGround, terrain);
    }

    ReplayPredictedPoint SwerveReplayStream::CurrentPoint(double timestampS) const
    {
        if (!model_) return ReplayPredictedPoint{ timestampS };
        return CaptureSwervePoint(timestampS, *model_);
    }

    ReplayPredictedPoint SwerveReplayStream::Advance(
        const CalibrationLogSample& sk,
        double dtToNextS,
        double nextTimestampS)
    {
        if (!model_) return ReplayPredictedPoint{ nextTimestampS };

        Control::SimInputs inputs;
        inputs.robotEnabled = true;
        for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
        {
            inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)] = sk.steerCmds[m];
            inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)] = sk.driveCmds[m];
            if (cfg_.steer.statorCurrentLimitA > 0.0)
                inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].statorCurrentLimit =
                    cfg_.steer.statorCurrentLimitA;
            if (cfg_.drive.statorCurrentLimitA > 0.0)
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].statorCurrentLimit =
                    cfg_.drive.statorCurrentLimitA;
        }

        double remaining = std::max(0.0, dtToNextS);
        while (remaining > 1e-7)
        {
            const double subDt = std::min(0.001, remaining);
            model_->Step(subDt, inputs, *effTerrain_, 1);
            model_->GetBatteryBus()->Update(subDt, model_->GetTotalSupplyCurrent());
            remaining -= subDt;
        }

        return CaptureSwervePoint(nextTimestampS, *model_);
    }
}
