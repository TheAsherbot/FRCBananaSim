/**
 * @file MechanismPlantModels.cpp
 * @brief Deterministic 1 kHz Jolt-free ODE implementations for Flywheel, Arm/Hood, and Elevator mechanisms.
 */

#include "Robot/Mechanisms/Model/MechanismPlantModels.h"

#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Robot::Mechanisms::Model
{
    namespace
    {
        Actuation::DCMotorModel BuildScaledMotor(
            const Actuation::DCMotorModel& baseMotor,
            double gearRatio,
            double efficiency,
            uint32_t motorCount)
        {
            Actuation::DCMotorModel m(
                baseMotor.GetNominalVoltage(),
                baseMotor.GetStallTorque(),
                baseMotor.GetStallCurrent(),
                baseMotor.GetFreeSpeed(),
                baseMotor.GetFreeCurrent(),
                baseMotor.GetRotorInertia(),
                gearRatio,
                efficiency);
            return m.WithMotorCount(std::max<uint32_t>(1u, motorCount));
        }

        double ComputeCommandVoltage(
            const Control::MotorCommand& cmd,
            const Actuation::DCMotorModel& scaledMotor,
            double mechanismVel,
            double busVoltage,
            bool& outBrakeMode)
        {
            const double vBus = std::max(0.0, busVoltage);
            outBrakeMode = (cmd.neutralMode == Control::NeutralMode::Brake);
            switch (cmd.mode)
            {
            case Control::MotorControlMode::Voltage:
                return std::clamp(cmd.demand, -vBus, vBus);
            case Control::MotorControlMode::DutyCycle:
                return std::clamp(cmd.demand, -1.0, 1.0) * vBus;
            case Control::MotorControlMode::TorqueCurrent:
            {
                const double r = scaledMotor.GetResistance();
                const double ke = scaledMotor.GetBackEmfConstantKe();
                const double motorRadps = mechanismVel * scaledMotor.GetGearRatio();
                return std::clamp(cmd.demand * r + ke * motorRadps, -vBus, vBus);
            }
            case Control::MotorControlMode::Disabled:
            default:
                return 0.0;
            }
        }

        uint32_t Compute1kHzSubSteps(double dt)
        {
            return static_cast<uint32_t>(std::clamp<long>(std::lround(dt * 1000.0), 1L, 32L));
        }
    }

    // =========================================================================
    // FlywheelPlantModel
    // =========================================================================
    void FlywheelPlantModel::Step(
        const FlywheelPlantParams& params,
        FlywheelPlantState& state,
        const Control::MotorCommand& cmd,
        double busVoltage,
        double dt,
        double externalLoadTorqueNm)
    {
        if (dt <= 1e-9) return;

        const Actuation::DCMotorModel motor = BuildScaledMotor(
            params.motor, params.gearRatio, params.efficiency, params.motorCount);
        const double reflectedRotor = motor.GetRotorInertia() * params.gearRatio * params.gearRatio;
        const double rollerReflected = params.rollerInertiaKgm2 * params.rollerRatio * params.rollerRatio;
        const double jTotal = std::max(params.flywheelInertiaKgm2 + rollerReflected + reflectedRotor, 1e-6);
        state.totalInertiaKgm2 = jTotal;

        const double limitA = std::min(params.statorCurrentLimitA, cmd.statorCurrentLimit);
        const uint32_t nSub = Compute1kHzSubSteps(dt);
        const double subDt = dt / static_cast<double>(nSub);

        double omega = state.angularVelocityRadps;
        double theta = state.angularPositionRad;
        double appliedV = 0.0;
        double tauDelivered = 0.0;

        for (uint32_t s = 0; s < nSub; ++s)
        {
            bool brakeMode = true;
            appliedV = ComputeCommandVoltage(cmd, motor, omega, busVoltage, brakeMode);
            auto affine = motor.CalculateAffineTorqueTerms(appliedV);
            const double dRot = (brakeMode || std::abs(appliedV) > 1e-3) ? affine.electricalDamping : 0.0;
            const auto clamped = motor.ApplyStatorCurrentLimit({ affine.stallTorqueCommanded, dRot }, omega, limitA);

            const double elecDenom = 1.0 + ((dRot * subDt) / jTotal);
            const double tauMotor = (clamped.stallTorqueCommanded - (dRot * omega)) / elecDenom;
            tauDelivered = tauMotor;

            const double viscDenom = 1.0 + ((std::max(0.0, params.viscousDampingNms) * subDt) / jTotal);
            const double netTorque = tauMotor - externalLoadTorqueNm;
            omega = (omega + ((netTorque * subDt) / jTotal)) / viscDenom;

            if (params.coulombFrictionNm > 1e-7)
            {
                const double dvCoulomb = (params.coulombFrictionNm * subDt) / jTotal;
                if (std::abs(omega) <= dvCoulomb)
                {
                    omega = 0.0;
                }
                else
                {
                    omega -= (omega > 0.0 ? 1.0 : -1.0) * dvCoulomb;
                }
            }
            theta += omega * subDt;
        }

        state.angularVelocityRadps = omega;
        state.angularPositionRad = theta;
        state.deliveredTorqueNm = tauDelivered;
        if (cmd.mode == Control::MotorControlMode::Disabled && cmd.neutralMode == Control::NeutralMode::Coast)
        {
            state.statorCurrentA = 0.0;
        }
        else
        {
            state.statorCurrentA = Actuation::DCMotorModel::ClampStatorCurrent(
                motor.CalculateCurrent(appliedV, omega), limitA);
        }
    }

    // =========================================================================
    // ArmPlantModel
    // =========================================================================
    void ArmPlantModel::Step(
        const ArmPlantParams& params,
        ArmPlantState& state,
        const Control::MotorCommand& cmd,
        double busVoltage,
        double dt)
    {
        if (dt <= 1e-9) return;

        const Actuation::DCMotorModel motor = BuildScaledMotor(
            params.motor, params.gearRatio, params.efficiency, params.motorCount);
        const double jEff = std::max(params.effectiveInertiaKgm2, 1e-5);
        const double limitA = std::min(params.statorCurrentLimitA, cmd.statorCurrentLimit);

        const uint32_t nSub = Compute1kHzSubSteps(dt);
        const double subDt = dt / static_cast<double>(nSub);

        double theta = state.angleRad;
        double omega = state.angularVelocityRadps;
        double appliedV = 0.0;
        double lastTorque = 0.0;

        for (uint32_t s = 0; s < nSub; ++s)
        {
            bool brakeMode = true;
            appliedV = ComputeCommandVoltage(cmd, motor, omega, busVoltage, brakeMode);
            auto affine = motor.CalculateAffineTorqueTerms(appliedV);
            const double dElec = (brakeMode || std::abs(appliedV) > 1e-3) ? affine.electricalDamping : 0.0;
            const auto clamped = motor.ApplyStatorCurrentLimit({ affine.stallTorqueCommanded, dElec }, omega, limitA);

            const double tauGrav = -params.gravityTorquePeakNm * std::cos(theta + params.comAngleOffsetRad);
            const double tauSpring = params.useGasStrutCosine
                ? (params.constantSpringPreloadNm * std::cos(theta - params.springZeroAngleRad))
                : (params.constantSpringPreloadNm + params.springStiffnessNmPerRad * (params.springZeroAngleRad - theta));

            const double dTotal = std::max(0.0, dElec + params.viscousDampingNms);
            const double denom = (jEff / subDt) + dTotal;
            const double tauDrive = clamped.stallTorqueCommanded + tauGrav + tauSpring;
            const double freeOmega = ((jEff * omega / subDt) + tauDrive) / denom;

            if (std::abs(freeOmega) * denom <= params.coulombFrictionNm)
            {
                omega = 0.0;
            }
            else
            {
                const double sgn = (freeOmega > 0.0) ? 1.0 : -1.0;
                omega = freeOmega - (sgn * params.coulombFrictionNm / denom);
            }

            const double nextTheta = theta + omega * subDt;
            if (nextTheta <= params.minAngleRad)
            {
                theta = params.minAngleRad;
                if (omega < 0.0) omega = 0.0;
            }
            else if (nextTheta >= params.maxAngleRad)
            {
                theta = params.maxAngleRad;
                if (omega > 0.0) omega = 0.0;
            }
            else
            {
                theta = nextTheta;
            }

            lastTorque = clamped.stallTorqueCommanded - (dElec * omega);
        }

        state.angleRad = theta;
        state.angularVelocityRadps = omega;
        state.appliedTorqueNm = lastTorque;
        if (cmd.mode == Control::MotorControlMode::Disabled && cmd.neutralMode == Control::NeutralMode::Coast)
        {
            state.statorCurrentA = 0.0;
        }
        else
        {
            state.statorCurrentA = Actuation::DCMotorModel::ClampStatorCurrent(
                motor.CalculateCurrent(appliedV, omega), limitA);
        }
    }

    // =========================================================================
    // ElevatorPlantModel
    // =========================================================================
    void ElevatorPlantModel::Step(
        const ElevatorPlantParams& params,
        ElevatorPlantState& state,
        const Control::MotorCommand& cmd,
        double busVoltage,
        double dt)
    {
        if (dt <= 1e-9) return;

        const Actuation::DCMotorModel motor = BuildScaledMotor(
            params.motor, params.gearRatio, params.efficiency, params.motorCount);
        const double rDrum = std::max(params.drumRadiusM, 1e-4);
        const double mEff = std::max(params.effectiveMassKg, 0.1);
        const double fGrav = -params.gravityMassKg * 9.80665 * params.gravityScale;
        const double limitA = std::min(params.statorCurrentLimitA, cmd.statorCurrentLimit);

        const uint32_t nSub = Compute1kHzSubSteps(dt);
        const double subDt = dt / static_cast<double>(nSub);

        double x = state.positionM;
        double v = state.velocityMps;
        double appliedV = 0.0;
        double lastForce = 0.0;

        for (uint32_t s = 0; s < nSub; ++s)
        {
            bool brakeMode = true;
            appliedV = ComputeCommandVoltage(cmd, motor, v / rDrum, busVoltage, brakeMode);
            auto affine = motor.CalculateAffineTorqueTerms(appliedV);
            const double dElecRot = (brakeMode || std::abs(appliedV) > 1e-3) ? affine.electricalDamping : 0.0;
            const auto clamped = motor.ApplyStatorCurrentLimit({ affine.stallTorqueCommanded, dElecRot }, v / rDrum, limitA);

            const double fCmd = clamped.stallTorqueCommanded / rDrum;
            const double dLin = (dElecRot / (rDrum * rDrum)) + std::max(0.0, params.viscousDampingNspm);
            const double denom = (mEff / subDt) + dLin;
            const double fConstant = fCmd + params.springPreloadForceN + fGrav;
            const double freeV = ((mEff * v / subDt) + fConstant) / denom;

            if (std::abs(freeV) * denom <= params.staticFrictionN)
            {
                v = 0.0;
                state.isStickLocked = true;
            }
            else
            {
                state.isStickLocked = false;
                const double sgn = (freeV > 0.0) ? 1.0 : -1.0;
                v = freeV - (sgn * params.staticFrictionN / denom);
            }

            const double nextX = x + v * subDt;
            if (nextX <= params.minPositionM)
            {
                x = params.minPositionM;
                if (v < 0.0) v = 0.0;
            }
            else if (nextX >= params.maxPositionM)
            {
                x = params.maxPositionM;
                if (v > 0.0) v = 0.0;
            }
            else
            {
                x = nextX;
            }
            lastForce = fCmd - (dElecRot / (rDrum * rDrum)) * v;
        }

        state.positionM = x;
        state.velocityMps = v;
        state.appliedForceN = lastForce;
        if (cmd.mode == Control::MotorControlMode::Disabled && cmd.neutralMode == Control::NeutralMode::Coast)
        {
            state.statorCurrentA = 0.0;
        }
        else
        {
            state.statorCurrentA = Actuation::DCMotorModel::ClampStatorCurrent(
                motor.CalculateCurrent(appliedV, v / rDrum), limitA);
        }
    }
}
