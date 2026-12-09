/**
 * @file MechanismPlantModels.h
 * @brief Jolt-free deterministic 1 kHz (dt = 0.001 s) physical plant models for Flywheel, Arm/Hood, and Elevator mechanisms.
 *
 * Shared by runtime ECS systems, offline calibration replay/fitters, and Block 7B split-view playback.
 */

#pragma once

#include "Actuation/DCMotorModel.h"
#include "Control/SimControlBoundary.h"

#include <cstdint>

namespace FRCBananaSim::Robot::Mechanisms::Model
{
    // =========================================================================
    // 1. Flywheel Plant Model
    // =========================================================================
    struct FlywheelPlantParams
    {
        Actuation::DCMotorModel motor = Actuation::DCMotorModel::KrakenX60(1.0, 1.0);
        double gearRatio = 1.0;
        double efficiency = 1.0;
        uint32_t motorCount = 1;
        double flywheelInertiaKgm2 = 0.0035;
        double rollerInertiaKgm2 = 0.0;
        double rollerRatio = 1.0;
        double coulombFrictionNm = 0.05;
        double viscousDampingNms = 0.002;
        double statorCurrentLimitA = 60.0;
    };

    struct FlywheelPlantState
    {
        double angularPositionRad = 0.0;
        double angularVelocityRadps = 0.0;
        double statorCurrentA = 0.0;
        double deliveredTorqueNm = 0.0;
        double totalInertiaKgm2 = 0.0035;
    };

    class FlywheelPlantModel
    {
    public:
        static void Step(
            const FlywheelPlantParams& params,
            FlywheelPlantState& state,
            const Control::MotorCommand& cmd,
            double busVoltage,
            double dt,
            double externalLoadTorqueNm = 0.0);
    };

    // =========================================================================
    // 2. Arm / Hood / Pivot Plant Model
    // =========================================================================
    struct ArmPlantParams
    {
        Actuation::DCMotorModel motor = Actuation::DCMotorModel::KrakenX60(1.0, 1.0);
        double gearRatio = 50.0;
        double efficiency = 0.90;
        uint32_t motorCount = 1;
        double effectiveInertiaKgm2 = 0.35;  ///< Total rotational inertia at output joint (incl. reflected rotor)
        double gravityTorquePeakNm = 0.0;    ///< m * g * r_com at horizontal (Nm)
        double comAngleOffsetRad = 0.0;      ///< Phase offset in gravity torque = -tau_g * cos(theta + offset)
        double coulombFrictionNm = 0.10;
        double viscousDampingNms = 0.02;
        double springStiffnessNmPerRad = 0.0;
        double springZeroAngleRad = 0.0;
        double constantSpringPreloadNm = 0.0;
        bool useGasStrutCosine = false;
        double minAngleRad = -1e9;
        double maxAngleRad = 1e9;
        double statorCurrentLimitA = 60.0;
    };

    struct ArmPlantState
    {
        double angleRad = 0.0;
        double angularVelocityRadps = 0.0;
        double statorCurrentA = 0.0;
        double appliedTorqueNm = 0.0;
    };

    class ArmPlantModel
    {
    public:
        static void Step(
            const ArmPlantParams& params,
            ArmPlantState& state,
            const Control::MotorCommand& cmd,
            double busVoltage,
            double dt,
            double externalTorqueNm = 0.0);
    };

    // =========================================================================
    // 3. Linear Elevator Plant Model
    // =========================================================================
    struct ElevatorPlantParams
    {
        Actuation::DCMotorModel motor = Actuation::DCMotorModel::KrakenX60(1.0, 1.0);
        double gearRatio = 10.0;
        double efficiency = 0.90;
        uint32_t motorCount = 1;
        double drumRadiusM = 0.025;
        double effectiveMassKg = 6.0;        ///< Total linear lumped effective mass (carriage/cascade + reflected rotor)
        double gravityMassKg = 6.0;          ///< Gravity-contributing mass sum (for cascade: sum k * m_k)
        double gravityScale = 1.0;           ///< Dimensionless gravity multiplier (1.0 vertical)
        double staticFrictionN = 4.0;
        double viscousDampingNspm = 8.0;
        double springPreloadForceN = 0.0;
        double minPositionM = 0.0;
        double maxPositionM = 2.0;
        double statorCurrentLimitA = 60.0;
    };

    struct ElevatorPlantState
    {
        double positionM = 0.0;
        double velocityMps = 0.0;
        double statorCurrentA = 0.0;
        double appliedForceN = 0.0;
        bool isStickLocked = false;
    };

    class ElevatorPlantModel
    {
    public:
        static void Step(
            const ElevatorPlantParams& params,
            ElevatorPlantState& state,
            const Control::MotorCommand& cmd,
            double busVoltage,
            double dt,
            double externalForceN = 0.0);
    };

    // =========================================================================
    // 4. 2-DOF Coupled Differential Plant Model
    // =========================================================================
    struct DifferentialPlantParams
    {
        Actuation::DCMotorModel motorA = Actuation::DCMotorModel::KrakenX60(1.0, 1.0);
        Actuation::DCMotorModel motorB = Actuation::DCMotorModel::KrakenX60(1.0, 1.0);
        double gearRatioA = 50.0;
        double gearRatioB = 50.0;
        double efficiency = 0.90;
        uint32_t motorCountA = 1;
        uint32_t motorCountB = 1;
        bool useCustomMatrix = false;
        /// T_mq rows: [omega_mA; omega_mB] = t_mq * [dqA; dqB]. Default is symmetric bevel if useCustomMatrix == false.
        double tMq00 = 50.0;
        double tMq01 = 50.0;
        double tMq10 = 50.0;
        double tMq11 = -50.0;
        double inertiaAKgM2 = 0.08;
        double inertiaBKgM2 = 0.03;
        double coulombFrictionANm = 0.25;
        double coulombFrictionBNm = 0.20;
        double viscousDampingANms = 0.05;
        double viscousDampingBNms = 0.04;
        double backlashRad = 0.0; ///< Output free play; output link lags drive coordinate by up to backlash/2 per axis
        double crossAxisFrictionCoupling = 0.0;
        double crossAxisViscousDragNmsPerRad = 0.0;
        double meshEfficiencyLoss = 0.0;
        double gravityTorquePeakANm = 0.0;
        double gravityTorquePeakBNm = 0.0;
        double minAngleARad = -1e9;
        double maxAngleARad = 1e9;
        double minAngleBRad = -1e9;
        double maxAngleBRad = 1e9;
        double statorCurrentLimitA = 60.0;
        double statorCurrentLimitB = 60.0;
    };

    struct DifferentialPlantState
    {
        double drivePosARad = 0.0; ///< Internal drive-side coordinate (before backlash)
        double drivePosBRad = 0.0;
        double lashOffsetARad = 0.0; ///< Current backlash offset, within +/- backlashRad/2
        double lashOffsetBRad = 0.0;
        bool lashInitialized = false;
        double posARad = 0.0; ///< Output link position (drive coordinate + lash offset)
        double velARadps = 0.0;
        double currentAA = 0.0;
        double posBRad = 0.0;
        double velBRadps = 0.0;
        double currentBA = 0.0;
    };

    class DifferentialPlantModel
    {
    public:
        static void Step(
            const DifferentialPlantParams& params,
            DifferentialPlantState& state,
            const Control::MotorCommand& cmdA,
            const Control::MotorCommand& cmdB,
            double busVoltage,
            double dt,
            double externalJointTorqueANm = 0.0,
            double externalJointTorqueBNm = 0.0);
    };

    // =========================================================================
    // 5. Coupled / Coaxial Mechanism Plant Model
    // =========================================================================
    struct CoupledPlantParams
    {
        Actuation::DCMotorModel motorA = Actuation::DCMotorModel::KrakenX60(1.0, 1.0);
        Actuation::DCMotorModel motorB = Actuation::DCMotorModel::KrakenX44(1.0, 1.0);
        double gearRatioA = 2.0;
        double gearRatioB = 2.0;
        double efficiencyA = 0.92;
        double efficiencyB = 0.92;
        double inertiaAKgM2 = 0.015;
        double inertiaBKgM2 = 0.010;
        double coulombFrictionANm = 0.08;
        double coulombFrictionBNm = 0.06;
        double viscousDampingANms = 0.01;
        double viscousDampingBNms = 0.01;
        double transmissionEfficiency = 0.95;
        double couplingDampingNmsPerRad = 0.0;
        double coaxialBearingDragNm = 0.0;
        double coaxialViscousCouplingNmsPerRad = 0.0;
        double loadTransferFrictionCoeff = 0.0;
        double backlashRad = 0.0; ///< Transmission deadband: no link torque until |ratio*qA - qB| exceeds backlash/2
        double kinematicRatio = 0.0; ///< Non-zero locks/springs axis B toward ratio * axis A; 0 = coaxial free shafts
        double couplingStiffnessNmPerRad = 150.0;
        double statorCurrentLimitA = 60.0;
        double statorCurrentLimitB = 40.0;
    };

    struct CoupledPlantState
    {
        double posASI = 0.0;
        double velASI = 0.0;
        double currentAA = 0.0;
        double posBSI = 0.0;
        double velBSI = 0.0;
        double currentBA = 0.0;
    };

    class CoupledPlantModel
    {
    public:
        static void Step(
            const CoupledPlantParams& params,
            CoupledPlantState& state,
            const Control::MotorCommand& cmdA,
            const Control::MotorCommand& cmdB,
            double busVoltage,
            double dt);
    };
}
