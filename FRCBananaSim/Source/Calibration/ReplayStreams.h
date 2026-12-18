/**
 * @file ReplayStreams.h
 * @brief Stateful 1 kHz ZOH replay streams shared by batch ReplayRunner fitting and live CalibrationConfigurator preview.
 */

#pragma once

#include <array>
#include <memory>
#include <variant>

#include "Actuation/BatteryModel.h"
#include "Calibration/ReplayRunner.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Mechanisms/Model/MechanismPlantModels.h"

namespace FRCBananaSim::Calibration
{
    /**
     * @class BatteryReplayStream
     * @brief Stateful 1 kHz ZOH battery terminal-voltage filter stream matching ReplayRunner::ReplayBattery.
     */
    class BatteryReplayStream
    {
    public:
        void Reset(const Actuation::BatteryModel& battery, const CalibrationLogSample& seed);
        ReplayPredictedPoint CurrentPoint(double timestampS) const;
        ReplayPredictedPoint Advance(const CalibrationLogSample& k, double dtToNextS, double nextTimestampS);
        double VoltageV() const { return filteredV_; }

    private:
        Actuation::BatteryModel battery_;
        double filteredV_ = 12.6;
        bool initialized_ = false;
    };

    /**
     * @class MechanismReplayStream
     * @brief Stateful 1 kHz ZOH replay stream for Flywheel, Arm, Elevator, Differential, and Coupled plant models.
     */
    class MechanismReplayStream
    {
    public:
        enum class Kind
        {
            None = 0,
            Flywheel,
            Arm,
            Elevator,
            Differential,
            Coupled
        };

        void Reset(const Robot::Mechanisms::Model::FlywheelPlantParams& params,
                   const Actuation::BatteryModel& battery,
                   const CalibrationLogSample& seed);
        void Reset(const Robot::Mechanisms::Model::ArmPlantParams& params,
                   const Actuation::BatteryModel& battery,
                   const CalibrationLogSample& seed);
        void Reset(const Robot::Mechanisms::Model::ElevatorPlantParams& params,
                   const Actuation::BatteryModel& battery,
                   const CalibrationLogSample& seed);
        void Reset(const Robot::Mechanisms::Model::DifferentialPlantParams& params,
                   const Actuation::BatteryModel& battery,
                   const CalibrationLogSample& seed);
        void Reset(const Robot::Mechanisms::Model::CoupledPlantParams& params,
                   const Actuation::BatteryModel& battery,
                   const CalibrationLogSample& seed);

        ReplayPredictedPoint CurrentPoint(double timestampS, double batteryVoltageV) const;
        ReplayPredictedPoint Advance(const CalibrationLogSample& k, double dtToNextS, double nextTimestampS);

        Kind GetKind() const { return kind_; }
        bool IsInitialized() const { return kind_ != Kind::None; }

        const Robot::Mechanisms::Model::FlywheelPlantState* FlywheelState() const;
        const Robot::Mechanisms::Model::ArmPlantState* ArmState() const;
        const Robot::Mechanisms::Model::ElevatorPlantState* ElevatorState() const;
        const Robot::Mechanisms::Model::DifferentialPlantState* DifferentialState() const;
        const Robot::Mechanisms::Model::CoupledPlantState* CoupledState() const;

    private:
        using ParamsVariant = std::variant<
            std::monostate,
            Robot::Mechanisms::Model::FlywheelPlantParams,
            Robot::Mechanisms::Model::ArmPlantParams,
            Robot::Mechanisms::Model::ElevatorPlantParams,
            Robot::Mechanisms::Model::DifferentialPlantParams,
            Robot::Mechanisms::Model::CoupledPlantParams>;

        using StateVariant = std::variant<
            std::monostate,
            Robot::Mechanisms::Model::FlywheelPlantState,
            Robot::Mechanisms::Model::ArmPlantState,
            Robot::Mechanisms::Model::ElevatorPlantState,
            Robot::Mechanisms::Model::DifferentialPlantState,
            Robot::Mechanisms::Model::CoupledPlantState>;

        void ReadStateIntoPoint(ReplayPredictedPoint& pt) const;

        Kind kind_ = Kind::None;
        Actuation::BatteryModel battery_;
        ParamsVariant params_;
        StateVariant state_;
    };

    /**
     * @class SwerveReplayStream
     * @brief Stateful 1 kHz ZOH replay stream wrapping SwerveDrivetrainModel + BatteryBus.
     */
    class SwerveReplayStream
    {
    public:
        void Reset(const Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfg,
                   const Actuation::BatteryModel& battery,
                   const CalibrationLogSample& seed,
                   const std::array<double, Control::SWERVE_MODULE_COUNT>* overrideSteerVelRadps = nullptr,
                   bool onGround = true,
                   const Robot::Drivetrain::Model::ITerrainProvider* terrain = nullptr);

        void Reset(const Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfg,
                   const Actuation::BatteryModel& battery,
                   const CalibrationLogBundle& bundle,
                   size_t seedIdx,
                   bool onGround = true,
                   const Robot::Drivetrain::Model::ITerrainProvider* terrain = nullptr);

        ReplayPredictedPoint CurrentPoint(double timestampS) const;
        ReplayPredictedPoint Advance(const CalibrationLogSample& k, double dtToNextS, double nextTimestampS);

        const Robot::Drivetrain::Model::SwerveDrivetrainModel* Model() const { return model_.get(); }

    private:
        Robot::Drivetrain::Model::SwerveDrivetrainConfig cfg_;
        FlatCarpetTerrainProvider defaultCarpet_;
        AirNoContactTerrainProvider defaultAir_;
        const Robot::Drivetrain::Model::ITerrainProvider* effTerrain_ = nullptr;
        std::unique_ptr<Robot::Drivetrain::Model::SwerveDrivetrainModel> model_;
    };
}
