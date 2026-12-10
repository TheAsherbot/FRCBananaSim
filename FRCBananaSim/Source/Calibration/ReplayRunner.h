/**
 * @file ReplayRunner.h
 * @brief Headless 1 kHz zero-order-hold (ZOH) deterministic simulation replay for calibration and side-by-side comparison.
 */

#pragma once

#include "Actuation/BatteryModel.h"
#include "Calibration/LogBundleImporter.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Drivetrain/Model/TerrainProvider.h"
#include "Robot/Mechanisms/Model/MechanismPlantModels.h"

#include <array>
#include <limits>
#include <vector>

namespace FRCBananaSim::Calibration
{
    /**
     * @class FlatCarpetTerrainProvider
     * @brief Jolt-free analytic horizontal carpet plane at z = elevationZ for headless replay.
     */
    class FlatCarpetTerrainProvider final : public Robot::Drivetrain::Model::ITerrainProvider
    {
    public:
        explicit FlatCarpetTerrainProvider(double groundElevationZ = 0.0) : elevationZ_(groundElevationZ) {}

        Robot::Drivetrain::Model::WheelContactProbe QueryWheelContact(
            const glm::vec3& hubPosition, double wheelRadius, double wheelWidth) const override;

    private:
        double elevationZ_ = 0.0;
    };

    /**
     * @class AirNoContactTerrainProvider
     * @brief Jolt-free off-ground (wheelstand) terrain returning zero ground contact.
     */
    class AirNoContactTerrainProvider final : public Robot::Drivetrain::Model::ITerrainProvider
    {
    public:
        Robot::Drivetrain::Model::WheelContactProbe QueryWheelContact(
            const glm::vec3& hubPosition, double wheelRadius, double wheelWidth) const override;
    };

    struct ReplayPredictedPoint
    {
        double timestampS = 0.0;
        double batteryVoltageV = 12.6;
        std::array<double, Control::SWERVE_MODULE_COUNT> steerPosRad{};
        std::array<double, Control::SWERVE_MODULE_COUNT> steerVelRadps{};
        std::array<double, Control::SWERVE_MODULE_COUNT> steerCurrentA{};
        std::array<double, Control::SWERVE_MODULE_COUNT> drivePosRad{};
        std::array<double, Control::SWERVE_MODULE_COUNT> driveVelRadps{};
        std::array<double, Control::SWERVE_MODULE_COUNT> driveCurrentA{};
        double chassisX_m = 0.0;
        double chassisY_m = 0.0;
        double chassisYawRad = 0.0;
        double chassisVxMps = 0.0;
        double chassisVyMps = 0.0;
        double chassisOmegaRadps = 0.0;
        double mechPosSI = 0.0;
        double mechVelSI = 0.0;
        double mechCurrentA = 0.0;
        double mechPosBSI = 0.0;
        double mechVelBSI = 0.0;
        double mechCurrentBA = 0.0;
    };

    struct ReplayRmsMetrics
    {
        double batteryVoltageRmsV = 0.0;
        double steerPosRmsDeg = 0.0;
        double steerVelRmsDegps = 0.0;
        double driveVelRmsRadps = 0.0;
        double chassisSpeedRmsMps = 0.0;
        double chassisYawRateRmsDegps = 0.0;
        double mechPosRmsSI = 0.0;
        double mechVelRmsSI = 0.0;
        double mechBPosRmsSI = 0.0;
        double mechBVelRmsSI = 0.0;
        size_t sampleCount = 0;
    };

    struct ReplayResult
    {
        std::vector<ReplayPredictedPoint> predicted;
        ReplayRmsMetrics metrics;
    };

    /**
     * @class ReplayRunner
     * @brief Evaluates plant models at fixed 1 kHz (dt = 0.001 s) with zero-order hold on logged commands,
     *        sampling predictions at exact logged timestamps and reporting full vs holdout RMS metrics.
     */
    class ReplayRunner
    {
    public:
        static constexpr size_t kNoLimit = std::numeric_limits<size_t>::max();

        /**
         * @brief Runs 1 kHz filtered battery terminal voltage replay driven by logged total current.
         */
        static ReplayResult ReplayBattery(
            const Actuation::BatteryModel& battery,
            const CalibrationLogBundle& bundle,
            size_t startIdx = 0,
            size_t endIdx = kNoLimit);

        /**
         * @brief Runs 1 kHz headless SwerveDrivetrainModel replay using ZOH module commands.
         * @param terrain Optional custom terrain; nullptr selects FlatCarpetTerrainProvider or AirNoContactTerrainProvider.
         * @param onGround Used when terrain == nullptr: true -> carpet, false -> air wheelstand.
         */
        static ReplayResult ReplaySwerve(
            const Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfg,
            const Actuation::BatteryModel& battery,
            const CalibrationLogBundle& bundle,
            bool onGround = true,
            const Robot::Drivetrain::Model::ITerrainProvider* terrain = nullptr,
            size_t startIdx = 0,
            size_t endIdx = kNoLimit);

        /**
         * @brief Computes RMS error metrics comparing predicted trajectory against bundle[startIdx, endIdx).
         */
        static ReplayRmsMetrics ComputeRms(
            const CalibrationLogBundle& bundle,
            const std::vector<ReplayPredictedPoint>& predicted,
            size_t startIdx = 0,
            size_t endIdx = kNoLimit);

        /**
         * @brief Finds the first valid sample index in [startIdx, endIdx), skipping leading all-zero
         *        placeholder sample(s) recorded before hardware state was populated.
         */
        static size_t FindFirstValidSampleIndex(
            const CalibrationLogBundle& bundle,
            size_t startIdx = 0,
            size_t endIdx = kNoLimit);

        /**
         * @brief Detects whether logged steerVelRadps is scale-mismatched against d(steerPosRad)/dt
         *        (for example, double-divided by steerGearRatio on CTRE FusedCANcoder modules).
         */
        static bool DetectSteerVelocityScaleMismatch(
            const CalibrationLogBundle& bundle,
            double* outMedianRatio = nullptr);

        /**
         * @brief Returns steer velocity (rad/s) for sample idx / module mod.
         *        When scaleMismatch is true and detectedScaleRatio is non-zero, rescales
         *        logged steerVelRadps by detectedScaleRatio; when logged velocity is missing
         *        (ratio == 0), falls back to finite-difference d(steerPosRad)/dt.
         */
        static double GetConsistentSteerVelRadps(
            const CalibrationLogBundle& bundle,
            size_t idx,
            uint32_t mod,
            bool scaleMismatch,
            double detectedScaleRatio = 1.0,
            size_t firstValidIdx = 0);

        static ReplayResult ReplayFlywheel(
            const Robot::Mechanisms::Model::FlywheelPlantParams& params,
            const Actuation::BatteryModel& battery,
            const CalibrationLogBundle& bundle,
            size_t startIdx = 0,
            size_t endIdx = kNoLimit);

        static ReplayResult ReplayArm(
            const Robot::Mechanisms::Model::ArmPlantParams& params,
            const Actuation::BatteryModel& battery,
            const CalibrationLogBundle& bundle,
            size_t startIdx = 0,
            size_t endIdx = kNoLimit);

        static ReplayResult ReplayElevator(
            const Robot::Mechanisms::Model::ElevatorPlantParams& params,
            const Actuation::BatteryModel& battery,
            const CalibrationLogBundle& bundle,
            size_t startIdx = 0,
            size_t endIdx = kNoLimit);

        static ReplayResult ReplayDifferential(
            const Robot::Mechanisms::Model::DifferentialPlantParams& params,
            const Actuation::BatteryModel& battery,
            const CalibrationLogBundle& bundle,
            size_t startIdx = 0,
            size_t endIdx = kNoLimit);

        static ReplayResult ReplayCoupled(
            const Robot::Mechanisms::Model::CoupledPlantParams& params,
            const Actuation::BatteryModel& battery,
            const CalibrationLogBundle& bundle,
            size_t startIdx = 0,
            size_t endIdx = kNoLimit);
    };
}
