/**
 * @file StagedCalibrator.h
 * @brief Bounded MAP Levenberg-Marquardt optimizer with Huber loss, Jacobi SVD/eigendecomposition posterior uncertainty,
 *        and staged battery + swerve system identification pipelines.
 */

#pragma once

#include "Calibration/CalibrationOverlay.h"
#include "Calibration/CalibrationParameterRegistry.h"
#include "Calibration/LogBundleImporter.h"
#include "Calibration/ReplayRunner.h"

#include <functional>
#include <string>
#include <vector>

namespace FRCBananaSim::Calibration
{
    struct ParameterFitResult
    {
        std::string key;
        std::string unit;
        double valueSI = 0.0;
        double posteriorSigmaSI = 0.0;
        double priorStdSI = 1.0;
        bool identifiable = false;  ///< True if posterior sigma meaningfully shrinks below prior sigma
        double informationRatio = 0.0; ///< 1.0 - (posteriorSigma / priorStd)
    };

    struct RunFitBreakdown
    {
        std::string runId;
        ReplayRmsMetrics beforeRms;
        ReplayRmsMetrics afterRms;
        double beforePrimaryRms = 0.0;
        double afterPrimaryRms = 0.0;
    };

    struct FitReport
    {
        bool converged = false;
        int iterations = 0;
        double initialCost = 0.0;
        double finalCost = 0.0;
        double conditionNumber = 1.0;
        ReplayRmsMetrics beforeTrainRms;
        ReplayRmsMetrics afterTrainRms;
        ReplayRmsMetrics beforeHoldoutRms;
        ReplayRmsMetrics afterHoldoutRms;
        std::vector<ParameterFitResult> parameters;
        std::vector<RunFitBreakdown> runBreakdowns;
        size_t runCount = 0;
        double perRunPrimaryRmsMin = 0.0;
        double perRunPrimaryRmsMax = 0.0;
        double perRunPrimaryRmsStdDev = 0.0;
        std::vector<std::string> warnings;
        SubsystemCalibration toSubsystemCalibration;
    };

    struct SolverOptions
    {
        int maxIterations = 60;
        double initialLambda = 1e-2;
        double costRelTol = 1e-8;
        double stepTol = 1e-6;
        double huberDelta = 3.0;          ///< Huber threshold in weighted residual units
        double priorWeight = 1e-3;        ///< Weak MAP prior anchor to keep unexcited directions bounded
        double finiteDiffRelEps = 2e-3;
    };

    /**
     * @class BoundedLMOptimizer
     * @brief General damped Gauss-Newton / Levenberg-Marquardt solver over CalibrationParameterRegistry bounds & priors.
     */
    class BoundedLMOptimizer
    {
    public:
        using ResidualFn = std::function<std::vector<double>(const std::vector<double>& paramsSI)>;

        static FitReport Solve(
            const std::vector<CalibratedParamSpec>& activeSpecs,
            const std::vector<double>& initialParamsSI,
            const ResidualFn& residualFn,
            const SolverOptions& opts = SolverOptions{});
    };

    struct SwerveDatasetEntry
    {
        CalibrationLogBundle bundle;
        bool onGround = true;
    };

    /**
     * @class StagedCalibrator
     * @brief Staged identification pipelines producing CalibrationOverlay-ready fits and holdout RMS metrics.
     */
    class StagedCalibrator
    {
    public:
        /**
         * @brief Stage 1: Identifies electrical.openCircuitVoltageV, electrical.internalResistanceOhm,
         *        and electrical.quiescentCurrentA (optional) against battery load logs.
         */
        static FitReport FitBattery(
            const Robot::Schema::ElectricalConfig& baseElectrical,
            const CalibrationLogBundle& bundle,
            const CalibrationSourceHashes& currentHashes,
            const SolverOptions& opts = SolverOptions{});

        static FitReport FitBattery(
            const Robot::Schema::ElectricalConfig& baseElectrical,
            const std::vector<CalibrationLogBundle>& bundles,
            const CalibrationSourceHashes& currentHashes,
            const SolverOptions& opts = SolverOptions{});

        /**
         * @brief Stage 2: Identifies swerve steer friction, inertia, and 5-point contact-patch scrub parameters
         *        from one or more steer excitation bundles (air wheelstand and/or carpet scrub).
         */
        static FitReport FitSwerveSteerAndScrub(
            const Robot::Drivetrain::Model::SwerveDrivetrainConfig& baseCfg,
            const Actuation::BatteryModel& battery,
            const std::vector<SwerveDatasetEntry>& datasets,
            const std::vector<std::string>& paramKeysToFit,
            const CalibrationSourceHashes& currentHashes,
            const SolverOptions& opts = SolverOptions{});

        /**
         * @brief Stage 3: Identifies swerve drive axle friction, rolling resistance, and tire friction coefficients
         *        from drive/traction/coast/turning logs.
         */
        static FitReport FitSwerveDriveAndTire(
            const Robot::Drivetrain::Model::SwerveDrivetrainConfig& baseCfg,
            const Actuation::BatteryModel& battery,
            const std::vector<SwerveDatasetEntry>& datasets,
            const std::vector<std::string>& paramKeysToFit,
            const CalibrationSourceHashes& currentHashes,
            const SolverOptions& opts = SolverOptions{});

        /**
         * @brief Joint Steer + Drive + Tire identification for combined driving-and-steering logs
         *        (e.g. swerve_steer_step with active driving or full_swerve), solving coaxial coupling,
         *        tire traction, and steer friction self-consistently.
         */
        static FitReport FitSwerveJoint(
            const Robot::Drivetrain::Model::SwerveDrivetrainConfig& baseCfg,
            const Actuation::BatteryModel& battery,
            const std::vector<SwerveDatasetEntry>& datasets,
            const std::vector<std::string>& paramKeysToFit,
            const CalibrationSourceHashes& currentHashes,
            const SolverOptions& opts = SolverOptions{});

        /**
         * @brief Stage 4a: Identifies Flywheel inertia, Coulomb friction, and viscous damping.
         */
        static FitReport FitFlywheel(
            const std::string& mechanismName,
            const Robot::Mechanisms::Model::FlywheelPlantParams& baseParams,
            const Actuation::BatteryModel& battery,
            const std::vector<CalibrationLogBundle>& bundles,
            const std::vector<std::string>& paramKeysToFit,
            const CalibrationSourceHashes& currentHashes,
            const SolverOptions& opts = SolverOptions{});

        /**
         * @brief Stage 4b: Identifies Arm/Hood/Wrist inertia, gravity peak/offset, spring assist, and friction.
         */
        static FitReport FitArm(
            const std::string& mechanismName,
            const Robot::Mechanisms::Model::ArmPlantParams& baseParams,
            const Actuation::BatteryModel& battery,
            const std::vector<CalibrationLogBundle>& bundles,
            const std::vector<std::string>& paramKeysToFit,
            const CalibrationSourceHashes& currentHashes,
            const SolverOptions& opts = SolverOptions{});

        /**
         * @brief Stage 4c: Identifies Elevator effective mass, friction, damping, drum radius, and gravity scale.
         */
        static FitReport FitElevator(
            const std::string& mechanismName,
            const Robot::Mechanisms::Model::ElevatorPlantParams& baseParams,
            const Actuation::BatteryModel& battery,
            const std::vector<CalibrationLogBundle>& bundles,
            const std::vector<std::string>& paramKeysToFit,
            const CalibrationSourceHashes& currentHashes,
            const SolverOptions& opts = SolverOptions{});

        /**
         * @brief Stage 4d: Identifies 2-DOF differential mechanism inertias, frictions, dampings, and cross-axis coupling.
         */
        static FitReport FitDifferential(
            const std::string& mechanismName,
            const Robot::Mechanisms::Model::DifferentialPlantParams& baseParams,
            const Actuation::BatteryModel& battery,
            const std::vector<CalibrationLogBundle>& bundles,
            const std::vector<std::string>& paramKeysToFit,
            const CalibrationSourceHashes& currentHashes,
            const SolverOptions& opts = SolverOptions{});

        /**
         * @brief Stage 4e: Identifies coaxial / coupled transmission parameters (bearing drag, viscous shear, load friction, damping).
         */
        static FitReport FitCoupled(
            const std::string& couplingName,
            const Robot::Mechanisms::Model::CoupledPlantParams& baseParams,
            const Actuation::BatteryModel& battery,
            const std::vector<CalibrationLogBundle>& bundles,
            const std::vector<std::string>& paramKeysToFit,
            const CalibrationSourceHashes& currentHashes,
            const SolverOptions& opts = SolverOptions{});
    };
}
