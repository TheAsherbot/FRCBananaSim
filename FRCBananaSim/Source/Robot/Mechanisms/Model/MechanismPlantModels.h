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
            double dt);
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
            double dt);
    };
}
