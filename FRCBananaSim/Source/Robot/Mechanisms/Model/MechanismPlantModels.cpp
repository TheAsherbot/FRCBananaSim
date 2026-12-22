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
            const uint32_t n = std::max<uint32_t>(1u, motorCount);
            if (baseMotor.GetGearRatio() == gearRatio &&
                baseMotor.GetGearboxEfficiency() == efficiency)
            {
                return (n <= 1u) ? baseMotor : baseMotor.WithMotorCount(n);
            }
            if (n <= 1u)
            {
                return Actuation::DCMotorModel(
                    baseMotor.GetNominalVoltage(),
                    baseMotor.GetStallTorque(),
                    baseMotor.GetStallCurrent(),
                    baseMotor.GetFreeSpeed(),
                    baseMotor.GetFreeCurrent(),
                    baseMotor.GetRotorInertia(),
                    gearRatio,
                    efficiency);
            }
            const double nf = static_cast<double>(n);
            return Actuation::DCMotorModel(
                baseMotor.GetNominalVoltage(),
                baseMotor.GetStallTorque() * nf,
                baseMotor.GetStallCurrent() * nf,
                baseMotor.GetFreeSpeed(),
                baseMotor.GetFreeCurrent() * nf,
                baseMotor.GetRotorInertia() * nf,
                gearRatio,
                efficiency);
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

            // ApplyStatorCurrentLimit folds back-EMF into the intercept
            // and zeroes the damping slope when limited; re-adding the
            // unclamped damping would double-count it and cap speed at
            // roughly torqueLimit / D instead of the current limit.
            const double dClamped = clamped.electricalDamping;
            const double elecDenom = 1.0 + ((dClamped * subDt) / jTotal);
            const double tauMotor = (clamped.stallTorqueCommanded - (dClamped * omega)) / elecDenom;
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
        double dt,
        double externalTorqueNm)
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

            const double tauGrav = (params.gravityTorquePeakNm == 0.0)
                ? 0.0
                : (-params.gravityTorquePeakNm * std::cos(theta + params.comAngleOffsetRad));
            const double tauSpring = params.useGasStrutCosine
                ? (params.constantSpringPreloadNm * std::cos(theta - params.springZeroAngleRad))
                : (params.constantSpringPreloadNm + params.springStiffnessNmPerRad * (params.springZeroAngleRad - theta));

            const double dTotal = std::max(0.0, clamped.electricalDamping + params.viscousDampingNms);
            const double denom = (jEff / subDt) + dTotal;
            const double tauDrive = clamped.stallTorqueCommanded + tauGrav + tauSpring + externalTorqueNm;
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

            lastTorque = clamped.stallTorqueCommanded - (clamped.electricalDamping * omega);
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
        double dt,
        double externalForceN)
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
            const double dLin = (clamped.electricalDamping / (rDrum * rDrum)) + std::max(0.0, params.viscousDampingNspm);
            const double denom = (mEff / subDt) + dLin;
            const double fConstant = fCmd + params.springPreloadForceN + fGrav + externalForceN;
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
            lastForce = fCmd - (clamped.electricalDamping / (rDrum * rDrum)) * v;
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

    // =========================================================================
    // DifferentialPlantModel (1 kHz 2-DOF Coupled Semi-Implicit Integration)
    // =========================================================================
    void DifferentialPlantModel::Step(
        const DifferentialPlantParams& params,
        DifferentialPlantState& state,
        const Control::MotorCommand& cmdA,
        const Control::MotorCommand& cmdB,
        double busVoltage,
        double dt,
        double externalJointTorqueANm,
        double externalJointTorqueBNm)
    {
        if (dt <= 1e-9) return;

        const uint32_t nSub = std::max<uint32_t>(1, static_cast<uint32_t>(std::ceil(dt / 0.001)));
        const double subDt = dt / static_cast<double>(nSub);

        const double gp = std::max(1e-4, params.gearRatioA);
        const double gr = std::max(1e-4, params.gearRatioB);
        const double t00 = params.useCustomMatrix ? params.tMq00 : gp;
        const double t01 = params.useCustomMatrix ? params.tMq01 : gr;
        const double t10 = params.useCustomMatrix ? params.tMq10 : gp;
        const double t11 = params.useCustomMatrix ? params.tMq11 : -gr;

        const double jRotA = params.motorA.GetRotorInertia() * std::max<uint32_t>(1u, params.motorCountA);
        const double jRotB = params.motorB.GetRotorInertia() * std::max<uint32_t>(1u, params.motorCountB);
        const double M00 = std::max(1e-4, params.inertiaAKgM2) + (t00 * t00 * jRotA + t10 * t10 * jRotB);
        const double M01 = t00 * t01 * jRotA + t10 * t11 * jRotB;
        const double M11 = std::max(1e-4, params.inertiaBKgM2) + (t01 * t01 * jRotA + t11 * t11 * jRotB);

        const double eff = std::clamp(params.efficiency * (1.0 - std::clamp(params.meshEfficiencyLoss, 0.0, 0.5)), 0.1, 1.0);
        const double limitA = std::min(params.statorCurrentLimitA, cmdA.statorCurrentLimit);
        const double limitB = std::min(params.statorCurrentLimitB, cmdB.statorCurrentLimit);

        if (!state.lashInitialized)
        {
            state.drivePosARad = state.posARad;
            state.drivePosBRad = state.posBRad;
            state.lashOffsetARad = 0.0;
            state.lashOffsetBRad = 0.0;
            state.lashInitialized = true;
        }
        double qA = state.drivePosARad, qB = state.drivePosBRad;
        double dqA = state.velARadps, dqB = state.velBRadps;
        double appVA = 0.0, appVB = 0.0;

        for (uint32_t s = 0; s < nSub; ++s)
        {
            const double wmA = t00 * dqA + t01 * dqB;
            const double wmB = t10 * dqA + t11 * dqB;

            bool brakeA = true, brakeB = true;
            appVA = ComputeCommandVoltage(cmdA, params.motorA, wmA, busVoltage, brakeA);
            appVB = ComputeCommandVoltage(cmdB, params.motorB, wmB, busVoltage, brakeB);

            auto affA = params.motorA.CalculateAffineTorqueTerms(appVA);
            auto affB = params.motorB.CalculateAffineTorqueTerms(appVB);
            affA.stallTorqueCommanded *= std::max<uint32_t>(1u, params.motorCountA);
            affA.electricalDamping *= std::max<uint32_t>(1u, params.motorCountA);
            affB.stallTorqueCommanded *= std::max<uint32_t>(1u, params.motorCountB);
            affB.electricalDamping *= std::max<uint32_t>(1u, params.motorCountB);
            affA = params.motorA.ApplyStatorCurrentLimit(affA, wmA, limitA);
            affB = params.motorB.ApplyStatorCurrentLimit(affB, wmB, limitB);

            const double dMA = (brakeA || std::abs(appVA) > 1e-3) ? affA.electricalDamping : 0.0;
            const double dMB = (brakeB || std::abs(appVB) > 1e-3) ? affB.electricalDamping : 0.0;

            const double d00 = t00 * dMA * t00 + t10 * dMB * t10 + std::max(0.0, params.viscousDampingANms);
            const double d01 = t00 * dMA * t01 + t10 * dMB * t11 + params.crossAxisViscousDragNmsPerRad;
            const double d10 = d01;
            const double d11 = t01 * dMA * t01 + t11 * dMB * t11 + std::max(0.0, params.viscousDampingBNms);

            const double tauCmdA = (t00 * affA.stallTorqueCommanded + t10 * affB.stallTorqueCommanded) * eff;
            const double tauCmdB = (t01 * affA.stallTorqueCommanded + t11 * affB.stallTorqueCommanded) * eff;
            const double tauGravA = (params.gravityTorquePeakANm == 0.0)
                ? 0.0
                : (-params.gravityTorquePeakANm * std::cos(qA));
            const double tauGravB = (params.gravityTorquePeakBNm == 0.0)
                ? 0.0
                : (-params.gravityTorquePeakBNm * std::cos(qB));

            double tauDriveA = tauCmdA + tauGravA + externalJointTorqueANm - (d00 * dqA + d01 * dqB);
            double tauDriveB = tauCmdB + tauGravB + externalJointTorqueBNm - (d10 * dqA + d11 * dqB);

            const double cross = std::clamp(params.crossAxisFrictionCoupling, 0.0, 1.0);
            const double fcA = params.coulombFrictionANm + cross * std::abs(tauDriveB);
            const double fcB = params.coulombFrictionBNm + cross * std::abs(tauDriveA);

            if (fcA > 1e-6)
            {
                if (std::abs(dqA) < 1e-3 && std::abs(tauDriveA) <= fcA) tauDriveA = 0.0;
                else tauDriveA -= ((dqA >= 0.0) ? 1.0 : -1.0) * fcA;
            }
            if (fcB > 1e-6)
            {
                if (std::abs(dqB) < 1e-3 && std::abs(tauDriveB) <= fcB) tauDriveB = 0.0;
                else tauDriveB -= ((dqB >= 0.0) ? 1.0 : -1.0) * fcB;
            }

            const double a00 = M00 + subDt * d00;
            const double a01 = M01 + subDt * d01;
            const double a10 = M01 + subDt * d10;
            const double a11 = M11 + subDt * d11;
            const double det = a00 * a11 - a01 * a10;
            if (std::abs(det) > 1e-12)
            {
                const double invDet = 1.0 / det;
                dqA += invDet * ( a11 * subDt * tauDriveA - a01 * subDt * tauDriveB);
                dqB += invDet * (-a10 * subDt * tauDriveA + a00 * subDt * tauDriveB);
            }

            qA += dqA * subDt;
            qB += dqB * subDt;
            if (qA <= params.minAngleARad) { qA = params.minAngleARad; if (dqA < 0.0) dqA = 0.0; }
            else if (qA >= params.maxAngleARad) { qA = params.maxAngleARad; if (dqA > 0.0) dqA = 0.0; }
            if (qB <= params.minAngleBRad) { qB = params.minAngleBRad; if (dqB < 0.0) dqB = 0.0; }
            else if (qB >= params.maxAngleBRad) { qB = params.maxAngleBRad; if (dqB > 0.0) dqB = 0.0; }
        }

        const double wmAFinal = t00 * dqA + t01 * dqB;
        const double wmBFinal = t10 * dqA + t11 * dqB;
        // Backlash: the output link sits within +/- backlash/2 of the drive
        // coordinate. Moving one way seats it on that flank (lagging by
        // backlash/2); reversing must traverse the full free play before the
        // output follows, so the offset slews at the drive speed.
        const double halfLash = 0.5 * std::max(0.0, params.backlashRad);
        auto slewLash = [&](double offset, double dq) {
            if (halfLash <= 0.0 || std::abs(dq) <= 1e-9) return offset;
            const double target = (dq > 0.0 ? -halfLash : halfLash);
            const double maxStep = std::abs(dq) * dt;
            return offset + std::clamp(target - offset, -maxStep, maxStep);
        };
        state.lashOffsetARad = slewLash(state.lashOffsetARad, dqA);
        state.lashOffsetBRad = slewLash(state.lashOffsetBRad, dqB);
        state.drivePosARad = qA;
        state.drivePosBRad = qB;
        state.posARad = qA + state.lashOffsetARad;
        state.velARadps = dqA;
        state.posBRad = qB + state.lashOffsetBRad;
        state.velBRadps = dqB;
        state.currentAA = (cmdA.mode == Control::MotorControlMode::Disabled && cmdA.neutralMode == Control::NeutralMode::Coast)
            ? 0.0
            : Actuation::DCMotorModel::ClampStatorCurrent(params.motorA.CalculateCurrent(appVA, wmAFinal), limitA);
        state.currentBA = (cmdB.mode == Control::MotorControlMode::Disabled && cmdB.neutralMode == Control::NeutralMode::Coast)
            ? 0.0
            : Actuation::DCMotorModel::ClampStatorCurrent(params.motorB.CalculateCurrent(appVB, wmBFinal), limitB);
    }

    // =========================================================================
    // CoupledPlantModel (1 kHz Coaxial / Linked Axis Coupling)
    // =========================================================================
    void CoupledPlantModel::Step(
        const CoupledPlantParams& params,
        CoupledPlantState& state,
        const Control::MotorCommand& cmdA,
        const Control::MotorCommand& cmdB,
        double busVoltage,
        double dt)
    {
        if (dt <= 1e-9) return;

        const uint32_t nSub = std::max<uint32_t>(1, static_cast<uint32_t>(std::ceil(dt / 0.001)));
        const double subDt = dt / static_cast<double>(nSub);

        const Actuation::DCMotorModel motA = BuildScaledMotor(params.motorA, params.gearRatioA, params.efficiencyA, 1u);
        const Actuation::DCMotorModel motB = BuildScaledMotor(params.motorB, params.gearRatioB, params.efficiencyB, 1u);
        const double jA = std::max(params.inertiaAKgM2, 1e-4) + motA.GetRotorInertia();
        const double jB = std::max(params.inertiaBKgM2, 1e-4) + motB.GetRotorInertia();
        const double limA = std::min(params.statorCurrentLimitA, cmdA.statorCurrentLimit);
        const double limB = std::min(params.statorCurrentLimitB, cmdB.statorCurrentLimit);

        double qA = state.posASI, qB = state.posBSI;
        double wA = state.velASI, wB = state.velBSI;
        double appVA = 0.0, appVB = 0.0;

        for (uint32_t s = 0; s < nSub; ++s)
        {
            bool brkA = true, brkB = true;
            appVA = ComputeCommandVoltage(cmdA, motA, wA, busVoltage, brkA);
            appVB = ComputeCommandVoltage(cmdB, motB, wB, busVoltage, brkB);

            auto affA = motA.ApplyStatorCurrentLimit(
                motA.CalculateAffineTorqueTerms(appVA), wA, limA);
            auto affB = motB.ApplyStatorCurrentLimit(
                motB.CalculateAffineTorqueTerms(appVB), wB, limB);

            const double dEA = (brkA || std::abs(appVA) > 1e-3) ? affA.electricalDamping : 0.0;
            const double dEB = (brkB || std::abs(appVB) > 1e-3) ? affB.electricalDamping : 0.0;

            const double relW = wA - wB;
            const double coaxVisc = params.coaxialViscousCouplingNmsPerRad * relW;
            const double coaxBear = (params.coaxialBearingDragNm > 1e-6 && std::abs(relW) > 1e-3)
                ? (params.coaxialBearingDragNm * (relW > 0.0 ? 1.0 : -1.0))
                : 0.0;

            double linkTauA = 0.0, linkTauB = 0.0;
            if (std::abs(params.kinematicRatio) > 1e-6)
            {
                const double rawPosErr = params.kinematicRatio * qA - qB;
                // Backlash deadband: inside the free play the transmission
                // carries no torque; past it, only the excess deflection
                // beyond backlash/2 loads the coupling spring.
                const double halfLash = 0.5 * std::max(0.0, params.backlashRad);
                const double posErr = (std::abs(rawPosErr) <= halfLash)
                    ? 0.0
                    : rawPosErr - std::copysign(halfLash, rawPosErr);
                const double velErr = params.kinematicRatio * wA - wB;
                const double txTau = (params.couplingStiffnessNmPerRad * posErr +
                                      params.couplingDampingNmsPerRad * velErr) *
                                     std::clamp(params.transmissionEfficiency, 0.1, 1.0);
                linkTauB += txTau;
                linkTauA -= params.kinematicRatio * txTau;
            }

            const double loadFric = params.loadTransferFrictionCoeff * std::abs(affA.stallTorqueCommanded);

            auto solveAxis = [&](double w, double j, double dE, double vis, double coul, double tauRaw) -> double {
                const double denom = (j / subDt) + std::max(0.0, dE + vis);
                const double freeW = ((j * w / subDt) + tauRaw) / denom;
                if (coul > 1e-6)
                {
                    if (std::abs(freeW) * denom <= coul) return 0.0;
                    return freeW - ((freeW > 0.0 ? 1.0 : -1.0) * coul / denom);
                }
                return freeW;
            };

            wA = solveAxis(wA, jA, dEA, params.viscousDampingANms, params.coulombFrictionANm + loadFric,
                           affA.stallTorqueCommanded - coaxVisc - coaxBear + linkTauA);
            wB = solveAxis(wB, jB, dEB, params.viscousDampingBNms, params.coulombFrictionBNm + loadFric,
                           affB.stallTorqueCommanded + coaxVisc + coaxBear + linkTauB);
            qA += wA * subDt;
            qB += wB * subDt;
        }

        state.posASI = qA;
        state.velASI = wA;
        state.posBSI = qB;
        state.velBSI = wB;
        state.currentAA = (cmdA.mode == Control::MotorControlMode::Disabled && cmdA.neutralMode == Control::NeutralMode::Coast)
            ? 0.0
            : Actuation::DCMotorModel::ClampStatorCurrent(motA.CalculateCurrent(appVA, wA), limA);
        state.currentBA = (cmdB.mode == Control::MotorControlMode::Disabled && cmdB.neutralMode == Control::NeutralMode::Coast)
            ? 0.0
            : Actuation::DCMotorModel::ClampStatorCurrent(motB.CalculateCurrent(appVB, wB), limB);
    }
}
