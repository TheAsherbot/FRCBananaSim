/**

 * @file SwerveModuleModel.cpp

 * @brief Implementation of individual swerve module electromechanics and contact force evaluation.

 */



#include "Robot/Drivetrain/Model/SwerveModuleModel.h"

#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Robot::Drivetrain::Model
{
    namespace
    {
        inline double ApplyVoltageDeadband(double v, double deadbandV)
        {
            if (deadbandV <= 1e-9) return v;
            if (std::abs(v) <= deadbandV) return 0.0;
            return (v > 0.0) ? (v - deadbandV) : (v + deadbandV);
        }

        /**
         * @brief Integrates steer angular velocity coupled to 5-point convected brush contact-patch scrub.
         * Point 0 sits at patch center (zero yaw lever arm); points 1..4 sit at (+/-rx, 0), (0, +/-ry).
         */
        void SolveSteerWithScrubBrush(
            double prevSteerVel,
            double tauCmd,
            double jEff,
            double totalDamping,
            double tauCoulomb,
            double chassisYawRate,
            double deltaTime,
            double normalForce,
            double rollingSpeedMps,
            double driveTractionRatio,
            const SteerModuleParams& steerParams,
            const TireContactModel& tireModel,
            std::array<glm::dvec2, 5>& ioDeflection,
            double& outNewVel,
            double& outScrubTorque,
            double precomputedLoadFactor = -1.0)
        {
            if (normalForce <= 1e-3 || steerParams.scrubEffectiveRadius <= 1e-6)
            {
                ioDeflection.fill(glm::dvec2(0.0));
                outScrubTorque = 0.0;
                const double denom = (jEff / deltaTime) + totalDamping;
                const double freeVel = ((jEff * prevSteerVel / deltaTime) + tauCmd) / denom;
                if (std::abs(freeVel) * denom <= tauCoulomb)
                {
                    outNewVel = 0.0;
                }
                else
                {
                    const double sgn = (freeVel > 0.0) ? 1.0 : -1.0;
                    outNewVel = freeVel - (sgn * tauCoulomb / denom);
                }
                return;
            }

            const double rx = steerParams.scrubEffectiveRadius;
            const double ry = std::min(0.45 * std::max(0.005, tireModel.GetParams().wheelWidth), 1.1 * rx);
            constexpr double kOuterPointWeight = 0.20;

            const double decay = (std::abs(rollingSpeedMps) <= 1e-9)
                ? 1.0
                : std::exp(-std::abs(rollingSpeedMps) * deltaTime / std::max(1e-4, 2.0 * rx));
            std::array<glm::dvec2, 4> baseZ;
            for (int p = 0; p < 4; ++p)
            {
                baseZ[p] = ioDeflection[p + 1] * decay;
            }

            const double driveSat = std::clamp(std::abs(driveTractionRatio), 0.0, 0.98);
            const double orthoBudget = (driveSat == 0.0) ? 1.0 : std::sqrt(std::max(0.0, 1.0 - driveSat * driveSat));
            const double loadFactor = (precomputedLoadFactor >= 0.0)
                ? precomputedLoadFactor
                : tireModel.ComputeLoadFactor(normalForce);
            const double muKinetic = tireModel.CalculateEffectiveFrictionWithLoadFactor(1e6, loadFactor);
            const double staticRatio = std::max(0.1, steerParams.scrubStaticToKineticRatio);
            const double z0 = std::max(1e-5, tireModel.GetParams().preSlideDisplacement);
            const double invVStribeck = 1.0 / std::max(1e-4, tireModel.GetParams().stribeckVelocity);

            const double baseFMax = std::max(1e-6, muKinetic * normalForce * kOuterPointWeight);
            const double kBase = baseFMax / z0;
            const double baseFMaxOrtho = baseFMax * orthoBudget;
            auto evalAxisFMax = [&](double vMag) -> double
            {
                if (vMag <= 1e-12)
                {
                    return std::max(1e-6, baseFMaxOrtho * staticRatio);
                }
                const double sr = vMag * invVStribeck;
                const double srSq = sr * sr;
                const double expTerm = (srSq > 64.0) ? 0.0 : std::exp(-srSq);
                const double muFactor = 1.0 + (staticRatio - 1.0) * expTerm;
                return std::max(1e-6, baseFMaxOrtho * muFactor);
            };

            const double rxSq = rx * rx;
            const double rySq = ry * ry;
            double lastFMaxOmega = -1.0;
            double lastFMaxX = 0.0;
            double lastFMaxY = 0.0;
            auto getFMaxPair = [&](double omegaRel, double& outFMaxX, double& outFMaxY)
            {
                const double absOmega = std::abs(omegaRel);
                if (absOmega != lastFMaxOmega)
                {
                    lastFMaxOmega = absOmega;
                    lastFMaxX = evalAxisFMax(absOmega * rx);
                    lastFMaxY = evalAxisFMax(absOmega * ry);
                }
                outFMaxX = lastFMaxX;
                outFMaxY = lastFMaxY;
            };

            auto evalLinearizedScrub = [&](double omegaRelEst, double& outTau0, double& outKrot)
            {
                outTau0 = 0.0;
                outKrot = 0.0;
                double fMaxX = 0.0;
                double fMaxY = 0.0;
                getFMaxPair(omegaRelEst, fMaxX, fMaxY);
                const double fMaxXSq = fMaxX * fMaxX;
                const double fMaxYSq = fMaxY * fMaxY;
                const double vyPos = omegaRelEst * rx;
                const double vxPos = -omegaRelEst * ry;

                // Points 0, 1: (+/-rx, 0) where vx = 0, vy = +/-omegaRelEst*rx
                for (int sgnIdx = 0; sgnIdx < 2; ++sgnIdx)
                {
                    const double px = (sgnIdx == 0) ? +rx : -rx;
                    const double vy = (sgnIdx == 0) ? +vyPos : -vyPos;
                    const double fxTrial = -kBase * baseZ[sgnIdx].x;
                    const double fyTrial = -kBase * (baseZ[sgnIdx].y + deltaTime * vy);
                    const double fSq = fxTrial * fxTrial + fyTrial * fyTrial;
                    if (fSq <= fMaxXSq)
                    {
                        outTau0 += kBase * (px * baseZ[sgnIdx].y);
                        outKrot += kBase * deltaTime * rxSq;
                    }
                    else
                    {
                        const double scale = fMaxX / std::sqrt(fSq);
                        outTau0 += -(px * (fyTrial * scale));
                    }
                }
                // Points 2, 3: (0, +/-ry) where vy = 0, vx = -/+omegaRelEst*ry
                for (int sgnIdx = 0; sgnIdx < 2; ++sgnIdx)
                {
                    const double py = (sgnIdx == 0) ? +ry : -ry;
                    const double vx = (sgnIdx == 0) ? +vxPos : -vxPos;
                    const double fxTrial = -kBase * (baseZ[2 + sgnIdx].x + deltaTime * vx);
                    const double fyTrial = -kBase * baseZ[2 + sgnIdx].y;
                    const double fSq = fxTrial * fxTrial + fyTrial * fyTrial;
                    if (fSq <= fMaxYSq)
                    {
                        outTau0 += kBase * (-py * baseZ[2 + sgnIdx].x);
                        outKrot += kBase * deltaTime * rySq;
                    }
                    else
                    {
                        const double scale = fMaxY / std::sqrt(fSq);
                        outTau0 += -(-py * (fxTrial * scale));
                    }
                }
            };

            double omegaSteer = prevSteerVel;
            for (int pass = 0; pass < 2; ++pass)
            {
                const double omegaBefore = omegaSteer;
                double tau0 = 0.0;
                double kRot = 0.0;
                evalLinearizedScrub(omegaSteer + chassisYawRate, tau0, kRot);
                const double denom = (jEff / deltaTime) + totalDamping + kRot;
                const double freeVel = ((jEff * prevSteerVel / deltaTime) + tauCmd - tau0 - (kRot * chassisYawRate)) / denom;
                if (std::abs(freeVel) * denom <= tauCoulomb)
                {
                    omegaSteer = 0.0;
                }
                else
                {
                    const double sgn = (freeVel > 0.0) ? 1.0 : -1.0;
                    omegaSteer = freeVel - (sgn * tauCoulomb / denom);
                }
                if (omegaSteer == omegaBefore)
                {
                    break;
                }
            }

            outNewVel = omegaSteer;
            const double omegaRelFinal = omegaSteer + chassisYawRate;
            ioDeflection[0] = glm::dvec2(0.0);
            outScrubTorque = 0.0;
            {
                double fMaxX = 0.0;
                double fMaxY = 0.0;
                getFMaxPair(omegaRelFinal, fMaxX, fMaxY);
                const double fMaxXSq = fMaxX * fMaxX;
                const double fMaxYSq = fMaxY * fMaxY;
                const double vyPos = omegaRelFinal * rx;
                const double vxPos = -omegaRelFinal * ry;
                const double invKBase = 1.0 / kBase;

                for (int sgnIdx = 0; sgnIdx < 2; ++sgnIdx)
                {
                    const double px = (sgnIdx == 0) ? +rx : -rx;
                    const double vy = (sgnIdx == 0) ? +vyPos : -vyPos;
                    double zx = baseZ[sgnIdx].x;
                    double zy = baseZ[sgnIdx].y + deltaTime * vy;
                    double fx = -kBase * zx;
                    double fy = -kBase * zy;
                    const double fSq = fx * fx + fy * fy;
                    if (fSq > fMaxXSq)
                    {
                        const double scale = fMaxX / std::sqrt(fSq);
                        fx *= scale;
                        fy *= scale;
                        zx = -fx * invKBase;
                        zy = -fy * invKBase;
                    }
                    ioDeflection[sgnIdx + 1] = glm::dvec2(zx, zy);
                    outScrubTorque += -(px * fy);
                }
                for (int sgnIdx = 0; sgnIdx < 2; ++sgnIdx)
                {
                    const double py = (sgnIdx == 0) ? +ry : -ry;
                    const double vx = (sgnIdx == 0) ? +vxPos : -vxPos;
                    double zx = baseZ[2 + sgnIdx].x + deltaTime * vx;
                    double zy = baseZ[2 + sgnIdx].y;
                    double fx = -kBase * zx;
                    double fy = -kBase * zy;
                    const double fSq = fx * fx + fy * fy;
                    if (fSq > fMaxYSq)
                    {
                        const double scale = fMaxY / std::sqrt(fSq);
                        fx *= scale;
                        fy *= scale;
                        zx = -fx * invKBase;
                        zy = -fy * invKBase;
                    }
                    ioDeflection[2 + sgnIdx + 1] = glm::dvec2(zx, zy);
                    outScrubTorque += -(-py * fx);
                }
            }
        }
    }

    SwerveModuleModel::SwerveModuleModel(const ModulePlacement& placement, const SteerModuleParams& steerParams,

        const DriveModuleParams& driveParams, const TireParams& tireParams)

        : placement(placement),

        steerParams(steerParams),

        driveParams(driveParams),

        tireModel(tireParams)

    {}



    SwerveModuleModel::SwerveModuleModel()

        : placement(ModulePlacement{}),

        steerParams(SteerModuleParams{}),

        driveParams(DriveModuleParams{}),

        tireModel(TireParams{})

    {}



    void SwerveModuleModel::StepSteer(const Control::MotorCommand& steerCommand, double busVoltage,
        double chassisYawRate, double deltaTime,
        double normalForce, double rollingSpeedMps, double driveTractionRatio,
        const Control::MotorCommand* driveCommand,
        double precomputedLoadFactor)
    {
        if (deltaTime <= 1e-7)
        {
            return;
        }

        if (steerParams.actuatorType == ModuleActuatorType::Servo)
        {
            if (steerCommand.mode == Control::MotorControlMode::DutyCycle)
            {
                steerParams.servo.SetTargetNormalized(0.5 + 0.5 * std::clamp(steerCommand.demand, -1.0, 1.0));
            }
            else if (steerCommand.mode != Control::MotorControlMode::Disabled)
            {
                steerParams.servo.SetTargetAngle(steerCommand.demand);
            }

            double jEff = steerParams.steerHousingInertia;
            double tauServo = steerParams.servo.CalculateTorque(state.steerAngle, state.steerVelocity, jEff, deltaTime);
            state.steerStatorCurrent = steerParams.servo.CalculateCurrent(state.steerVelocity);

            const double prevSteerVel = state.steerVelocity;
            double newSteerVel = prevSteerVel;
            double scrubTorque = 0.0;
            SolveSteerWithScrubBrush(
                prevSteerVel, tauServo, jEff, steerParams.viscousDamping, steerParams.coulombFrictionTorque,
                chassisYawRate, deltaTime, normalForce, rollingSpeedMps, driveTractionRatio,
                steerParams, tireModel, state.scrubPatchDeflection, newSteerVel, scrubTorque, precomputedLoadFactor);
            state.steerVelocity = newSteerVel;
            state.lastScrubTorqueNm = scrubTorque;
            state.steerAppliedTorque = tauServo - (steerParams.viscousDamping * state.steerVelocity) - scrubTorque;

            state.steerAngle += 0.5 * (prevSteerVel + state.steerVelocity) * deltaTime;

            constexpr double pi = 3.14159265358979323846;
            while (state.steerAngle > pi) state.steerAngle -= 2.0 * pi;
            while (state.steerAngle < -pi) state.steerAngle += 2.0 * pi;

            double deltaAngle = state.steerAngle - state.lastSteerAngle;
            while (deltaAngle > pi) deltaAngle -= 2.0 * pi;
            while (deltaAngle < -pi) deltaAngle += 2.0 * pi;
            state.unwrappedSteerAngle += deltaAngle;
            state.lastSteerAngle = state.steerAngle;
            return;
        }



        // 1. Determine commanded motor voltage

        double appliedVolts = 0.0;

        switch (steerCommand.mode)

        {

        case Control::MotorControlMode::Voltage:

            appliedVolts = std::clamp(steerCommand.demand, -busVoltage, busVoltage);

            break;

        case Control::MotorControlMode::DutyCycle:

            appliedVolts = std::clamp(steerCommand.demand, -1.0, 1.0) * busVoltage;

            break;

        case Control::MotorControlMode::TorqueCurrent:

        {

            double r = steerParams.motor.GetResistance();

            double ke = steerParams.motor.GetBackEmfConstantKe();

            double motorRadps = state.steerVelocity * steerParams.motor.GetGearRatio();

            appliedVolts = std::clamp(steerCommand.demand * r + ke * motorRadps, -busVoltage, busVoltage);

            break;

        }

        case Control::MotorControlMode::Disabled:

            appliedVolts = 0.0;

            break;

        }

        if (steerCommand.mode == Control::MotorControlMode::Voltage ||
            steerCommand.mode == Control::MotorControlMode::DutyCycle)
        {
            appliedVolts = ApplyVoltageDeadband(appliedVolts, steerParams.voltageDeadbandV);
        }

        // 2. Compute affine motor torque terms: tau = tau0 - D * omega

        Actuation::AffineMotorTorque affine = steerParams.motor.CalculateAffineTorqueTerms(appliedVolts);

        affine = steerParams.motor.ApplyStatorCurrentLimit(affine, state.steerVelocity, steerCommand.statorCurrentLimit);



        if (steerCommand.mode == Control::MotorControlMode::Disabled &&

            steerCommand.neutralMode == Control::NeutralMode::Coast)

        {

            affine.electricalDamping = 0.0;
            affine.stallTorqueCommanded = 0.0;

        }



        // 3. Total effective inertia at azimuth shaft: J_eff = J_housing + J_rotor * G^2 (+ J_drive_rotor * C^2)

        const double cSign = placement.driveMotorInverted ? -1.0 : 1.0;
        const double cEff = (driveParams.actuatorType == ModuleActuatorType::DCMotor && std::abs(steerParams.coupleRatio) > 1e-6)
            ? (cSign * steerParams.coupleRatio)
            : 0.0;

        double jEff = steerParams.steerHousingInertia +

            (steerParams.motor.GetRotorInertia() * steerParams.motor.GetGearRatio() * steerParams.motor.GetGearRatio()) +
            (driveParams.motor.GetRotorInertia() * cEff * cEff);

        // Coaxial bevel gear reaction torque from drive motor:
        //   omega_drive_rotor = G_d * wheelVel + cEff * steerVel
        //   tau_steer_from_drive = cEff * eta_d * kT_d * I_drive
        double tauCouple0 = 0.0;
        double dCouple = 0.0;
        if (std::abs(cEff) > 1e-6)
        {
            const Control::MotorCommand defaultDriveCmd{};
            const Control::MotorCommand& dCmd = driveCommand ? *driveCommand : defaultDriveCmd;
            const bool driveCoastOff =
                (dCmd.mode == Control::MotorControlMode::Disabled && dCmd.neutralMode == Control::NeutralMode::Coast);
            if (!driveCoastOff)
            {
                const auto& dm = driveParams.motor;
                const double rD = dm.GetResistance();
                const double keD = dm.GetBackEmfConstantKe();
                const double ktD = dm.GetTorqueConstantKt();
                const double gD = dm.GetGearRatio();
                const double etaD = dm.GetGearboxEfficiency();

                double driveAppV = 0.0;
                switch (dCmd.mode)
                {
                case Control::MotorControlMode::Voltage:
                    driveAppV = std::clamp(dCmd.demand, -busVoltage, busVoltage);
                    break;
                case Control::MotorControlMode::DutyCycle:
                    driveAppV = std::clamp(dCmd.demand, -1.0, 1.0) * busVoltage;
                    break;
                case Control::MotorControlMode::TorqueCurrent:
                {
                    const double rotorVel = state.wheelVelocity * gD + cEff * state.steerVelocity;
                    driveAppV = std::clamp(dCmd.demand * rD + keD * rotorVel, -busVoltage, busVoltage);
                    break;
                }
                case Control::MotorControlMode::Disabled:
                default:
                    driveAppV = 0.0;
                    break;
                }

                if (dCmd.mode == Control::MotorControlMode::Voltage ||
                    dCmd.mode == Control::MotorControlMode::DutyCycle)
                {
                    driveAppV = ApplyVoltageDeadband(driveAppV, driveParams.voltageDeadbandV);
                }

                if (rD > 1e-9)
                {
                    const double vWheelFree = driveAppV - keD * gD * state.wheelVelocity;
                    const double iNat = (vWheelFree - keD * cEff * state.steerVelocity) / rD;
                    const double iClamped = Actuation::DCMotorModel::ClampStatorCurrent(
                        std::clamp(iNat, -dm.GetStallCurrent(), dm.GetStallCurrent()),
                        dCmd.statorCurrentLimit);
                    if (std::abs(iNat - iClamped) > 1e-6)
                    {
                        tauCouple0 = cEff * etaD * ktD * iClamped;
                        dCouple = 0.0;
                    }
                    else
                    {
                        tauCouple0 = cEff * etaD * (ktD / rD) * vWheelFree;
                        dCouple = (cEff * cEff * etaD * ktD * keD) / rD;
                    }
                }
            }
        }

        // 4. Solve steer azimuth + 5-point contact-patch scrub with 1D Coulomb bearing friction
        double totalDamping = affine.electricalDamping + steerParams.viscousDamping + dCouple;
        const double previousSteerVelocity = state.steerVelocity;
        double newSteerVel = previousSteerVelocity;
        double scrubTorque = 0.0;
        SolveSteerWithScrubBrush(
            previousSteerVelocity, affine.stallTorqueCommanded + tauCouple0, jEff, totalDamping,
            steerParams.coulombFrictionTorque, chassisYawRate, deltaTime,
            normalForce, rollingSpeedMps, driveTractionRatio,
            steerParams, tireModel, state.scrubPatchDeflection, newSteerVel, scrubTorque, precomputedLoadFactor);
        state.steerVelocity = newSteerVel;
        state.lastScrubTorqueNm = scrubTorque;
        state.steerAppliedTorque = affine.stallTorqueCommanded + tauCouple0 - ((affine.electricalDamping + dCouple) * state.steerVelocity) - scrubTorque;

        // 6. Integrate azimuth angle (trapezoidal for O(dt^2) step accuracy)
        state.steerAngle += 0.5 * (previousSteerVelocity + state.steerVelocity) * deltaTime;



        constexpr double pi = 3.14159265358979323846;

        while (state.steerAngle > pi)

        {

            state.steerAngle -= 2.0 * pi;

        }

        while (state.steerAngle < -pi)

        {

            state.steerAngle += 2.0 * pi;

        }



        // 7. Continuous unwrapped angle tracking

        double deltaAngle = state.steerAngle - state.lastSteerAngle;

        while (deltaAngle > pi)

        {

            deltaAngle -= 2.0 * pi;

        }

        while (deltaAngle < -pi)

        {

            deltaAngle += 2.0 * pi;

        }

        state.unwrappedSteerAngle += deltaAngle;

        state.lastSteerAngle = state.steerAngle;

        if (steerCommand.mode == Control::MotorControlMode::Disabled &&
            steerCommand.neutralMode == Control::NeutralMode::Coast)
        {
            state.steerStatorCurrent = 0.0;
        }
        else
        {
            state.steerStatorCurrent = Actuation::DCMotorModel::ClampStatorCurrent(
                steerParams.motor.CalculateCurrent(appliedVolts, state.steerVelocity),
                steerCommand.statorCurrentLimit);
        }

    }



    ResolvedDriveMotorStep SwerveModuleModel::ResolveDriveMotorStep(const Control::MotorCommand& driveCommand, double busVoltage) const
    {
        ResolvedDriveMotorStep out{};
        const Actuation::DCMotorModel& driveMotor = (driveParams.actuatorType == ModuleActuatorType::Servo)
            ? driveParams.servo.GetInternalMotor()
            : driveParams.motor;
        double effectiveBusVolts = (driveParams.actuatorType == ModuleActuatorType::Servo)
            ? driveParams.servo.GetSupplyVoltage()
            : busVoltage;

        const double cEff = (driveParams.actuatorType == ModuleActuatorType::DCMotor && std::abs(steerParams.coupleRatio) > 1e-6)
            ? ((placement.driveMotorInverted ? -1.0 : 1.0) * steerParams.coupleRatio)
            : 0.0;
        const double coupledEmfV = driveMotor.GetBackEmfConstantKe() * cEff * state.steerVelocity;

        double appliedVolts = 0.0;
        switch (driveCommand.mode)
        {
        case Control::MotorControlMode::Voltage:
            appliedVolts = std::clamp(driveCommand.demand, -effectiveBusVolts, effectiveBusVolts);
            break;
        case Control::MotorControlMode::DutyCycle:
            appliedVolts = std::clamp(driveCommand.demand, -1.0, 1.0) * effectiveBusVolts;
            break;
        case Control::MotorControlMode::TorqueCurrent:
        {
            double r = driveMotor.GetResistance();
            double ke = driveMotor.GetBackEmfConstantKe();
            double motorRadps = state.wheelVelocity * driveMotor.GetGearRatio() + cEff * state.steerVelocity;
            appliedVolts = std::clamp(driveCommand.demand * r + ke * motorRadps, -effectiveBusVolts, effectiveBusVolts);
            break;
        }
        case Control::MotorControlMode::Disabled:
            appliedVolts = 0.0;
            break;
        }

        if (driveCommand.mode == Control::MotorControlMode::Voltage ||
            driveCommand.mode == Control::MotorControlMode::DutyCycle)
        {
            appliedVolts = ApplyVoltageDeadband(appliedVolts, driveParams.voltageDeadbandV);
        }

        const double netVolts = appliedVolts - coupledEmfV;
        Actuation::AffineMotorTorque affine = driveMotor.CalculateAffineTorqueTerms(netVolts);
        affine = driveMotor.ApplyStatorCurrentLimit(affine, state.wheelVelocity, driveCommand.statorCurrentLimit);

        if (driveCommand.mode == Control::MotorControlMode::Disabled &&
            driveCommand.neutralMode == Control::NeutralMode::Coast)
        {
            affine.electricalDamping = 0.0;
            affine.stallTorqueCommanded = 0.0;
            out.isCoast = true;
        }

        out.affine = affine;
        out.netAppliedVolts = netVolts;
        out.coupledEmfV = coupledEmfV;
        out.jAxle = tireModel.GetParams().wheelAxleInertia +
            (driveMotor.GetRotorInertia() * driveMotor.GetGearRatio() * driveMotor.GetGearRatio());
        out.valid = true;
        return out;
    }

    EffectiveTireStiffness SwerveModuleModel::ComputeTangentialStiffness(const Control::MotorCommand& driveCommand,
        double busVoltage, double normalForce, double deltaTime,
        ResolvedDriveMotorStep* outResolvedDrive, double precomputedLoadFactor) const
    {
        ResolvedDriveMotorStep resolved = ResolveDriveMotorStep(driveCommand, busVoltage);
        if (outResolvedDrive)
        {
            *outResolvedDrive = resolved;
        }

        if (normalForce <= 1e-3 || deltaTime <= 1e-7)
        {
            return EffectiveTireStiffness{};
        }

        const double muStatic = (precomputedLoadFactor >= 0.0)
            ? tireModel.CalculateEffectiveFrictionWithLoadFactor(0.0, precomputedLoadFactor)
            : tireModel.CalculateEffectiveFrictionCoefficient(0.0, normalForce);

        // Locked axle stick check: when motor demand is zero and neutral mode is Brake at near-zero velocity
        if (std::abs(driveCommand.demand) < 1e-4 && driveCommand.neutralMode == Control::NeutralMode::Brake &&
            std::abs(state.wheelVelocity) < 0.05 && std::abs(resolved.coupledEmfV) < 0.05)
        {
            return tireModel.CalculateLockedTangentialStiffnessWithMu(normalForce, muStatic,
                state.contactState.bristleDeflection, deltaTime);
        }

        double totalDriveDamping = resolved.affine.electricalDamping + std::max(0.0, driveParams.viscousDamping);
        double tauRolling = std::max(0.0, tireModel.GetParams().rollingResistance) * normalForce * tireModel.GetParams().wheelRadius;
        double tauCoulombDrive = std::max(0.0, driveParams.coulombFrictionTorque) + tauRolling;

        double effectiveStallTorque = resolved.affine.stallTorqueCommanded;
        if (std::abs(state.wheelVelocity) > 1e-3)
        {
            effectiveStallTorque -= (state.wheelVelocity > 0.0 ? 1.0 : -1.0) * tauCoulombDrive;
        }
        else if (std::abs(resolved.affine.stallTorqueCommanded) <= tauCoulombDrive)
        {
            return tireModel.CalculateLockedTangentialStiffnessWithMu(normalForce, muStatic,
                state.contactState.bristleDeflection, deltaTime);
        }
        else
        {
            effectiveStallTorque -= (resolved.affine.stallTorqueCommanded > 0.0 ? 1.0 : -1.0) * tauCoulombDrive;
        }

        return tireModel.CalculateEffectiveTangentialStiffnessWithMu(normalForce, muStatic,
            resolved.jAxle, totalDriveDamping, effectiveStallTorque,
            state.wheelVelocity, state.contactState.bristleDeflection, deltaTime);
    }



    glm::vec3 SwerveModuleModel::FinalizeDriveStep(const Control::MotorCommand& driveCommand, double busVoltage,
        double normalForce, const glm::vec3& groundPatchVelocity,
        const glm::vec3& surfaceNormal, const glm::vec3& wheelHeadingWorld, double deltaTime,
        const ResolvedDriveMotorStep* cachedDrive,
        const glm::vec3* precomputedEx,
        const glm::vec3* precomputedEy,
        double precomputedLoadFactor)
    {
        if (deltaTime <= 1e-7)
        {
            return glm::vec3(0.0f);
        }

        // 1. Orthogonalize rolling axis along terrain surface normal in world NWU
        glm::vec3 eX;
        glm::vec3 eY;
        if (precomputedEx && precomputedEy)
        {
            eX = *precomputedEx;
            eY = *precomputedEy;
        }
        else
        {
            eX = wheelHeadingWorld - surfaceNormal * glm::dot(wheelHeadingWorld, surfaceNormal);
            float lenEx = glm::length(eX);
            if (lenEx > 1e-5f)
            {
                eX /= lenEx;
            }
            else
            {
                eX = glm::vec3(1.0f, 0.0f, 0.0f);
            }
            eY = glm::cross(surfaceNormal, eX);
        }

        // 2. Project chassis contact velocity onto terrain tangent frame
        double patchUx = glm::dot(groundPatchVelocity, eX);
        double patchUy = glm::dot(groundPatchVelocity, eY);

        const Actuation::DCMotorModel& driveMotor = (driveParams.actuatorType == ModuleActuatorType::Servo)
            ? driveParams.servo.GetInternalMotor()
            : driveParams.motor;

        double coupledEmfV = 0.0;
        if (cachedDrive && cachedDrive->valid)
        {
            coupledEmfV = cachedDrive->coupledEmfV;
        }
        else
        {
            const double cEff = (driveParams.actuatorType == ModuleActuatorType::DCMotor && std::abs(steerParams.coupleRatio) > 1e-6)
                ? ((placement.driveMotorInverted ? -1.0 : 1.0) * steerParams.coupleRatio)
                : 0.0;
            coupledEmfV = driveMotor.GetBackEmfConstantKe() * cEff * state.steerVelocity;
        }

        // 3. Locked axle stick check (grounded and near-stationary contact patch only;
        // do not hard-lock wheelVelocity=0 when the chassis is actively moving across the ground).
        bool isAxleStick = false;
        if (normalForce > 1e-3 &&
            std::abs(driveCommand.demand) < 1e-4 && driveCommand.neutralMode == Control::NeutralMode::Brake &&
            std::abs(coupledEmfV) < 0.05 &&
            ((std::abs(state.wheelVelocity) < 0.05 && std::abs(patchUx) < 0.05) ||
             (std::abs(patchUx) < 0.02 && std::abs(state.wheelVelocity) < 0.15)))
        {
            isAxleStick = true;
        }

        const TireParams& tp = tireModel.GetParams();
        double r = tp.wheelRadius;
        const bool isGrounded = (normalForce > 1e-3);
        const double loadFactor = isGrounded
            ? ((precomputedLoadFactor >= 0.0) ? precomputedLoadFactor : tireModel.ComputeLoadFactor(normalForce))
            : 1.0;

        if (isAxleStick)
        {
            state.wheelVelocity = 0.0;
            state.linearVelocity = 0.0;

            glm::vec2 slipVel(patchUx, patchUy);
            glm::vec2 fTangential = tireModel.UpdateFrictionAndStateWithPrecomputed(
                normalForce, loadFactor, slipVel, deltaTime, state.contactState);

            state.driveAppliedTorque = -r * fTangential.x;
            state.driveStatorCurrent = 0.0;

            return (eX * static_cast<float>(fTangential.x)) +
                (eY * static_cast<float>(fTangential.y)) +
                (surfaceNormal * static_cast<float>(normalForce));
        }

        // 4. Commanded motor terms (reuse pre-solved step from ComputeTangentialStiffness when available)
        const ResolvedDriveMotorStep resolved = (cachedDrive && cachedDrive->valid)
            ? *cachedDrive
            : ResolveDriveMotorStep(driveCommand, busVoltage);
        const Actuation::AffineMotorTorque& affine = resolved.affine;
        const double jAxle = resolved.jAxle;

        double mu = isGrounded ? tireModel.CalculateEffectiveFrictionWithLoadFactor(0.0, loadFactor) : 0.0;
        double kBristle = isGrounded
            ? (mu * normalForce) / std::max(1e-5, tp.preSlideDisplacement)
            : 0.0;
        const double effectiveQuarterMass = std::max(0.5, tp.effectiveQuarterMass);
        constexpr double bristleZeta = 0.707;
        double cBristle = 2.0 * bristleZeta * std::sqrt(kBristle * effectiveQuarterMass);
        double kEff = (kBristle * deltaTime) + cBristle;

        double totalDriveDamping = affine.electricalDamping + std::max(0.0, driveParams.viscousDamping);
        double tauRolling = isGrounded
            ? (std::max(0.0, tp.rollingResistance) * normalForce * r)
            : 0.0;
        double tauCoulombDrive = std::max(0.0, driveParams.coulombFrictionTorque) + tauRolling;

        // 5. Implicit wheel axle velocity update with 1D Coulomb + rolling-resistance projection
        double lambda = (jAxle / deltaTime) + totalDriveDamping + (r * r * kEff);
        double numA = (jAxle * state.wheelVelocity / deltaTime) + affine.stallTorqueCommanded + (kBristle * r * state.contactState.bristleDeflection.x);
        double freeWheelVelocity = (numA / lambda) + ((r * kEff / lambda) * patchUx);

        const double previousWheelVelocity = state.wheelVelocity;
        if (std::abs(freeWheelVelocity) * lambda <= tauCoulombDrive)
        {
            state.wheelVelocity = 0.0;
        }
        else
        {
            double sign = (freeWheelVelocity > 0.0) ? 1.0 : -1.0;
            state.wheelVelocity = freeWheelVelocity - (sign * tauCoulombDrive / lambda);
        }

        // 6. Update friction forces and bristle state via radial return
        // plasticity. One force everywhere: the implicit wheel solve
        // above uses the unsaturated trial force; when the contact
        // saturates, re-solve the wheel equation with the capped
        // longitudinal force so wheel axle, chassis solver, and bristle
        // state integrate the same force (no phantom braking torque).
        const auto savedContactState = state.contactState;
        glm::vec2 fTangential(0.0f);
        double rawSlipSpeed = 0.0;
        for (int iteration = 0; iteration < 4; ++iteration)
        {
            state.contactState = savedContactState;
            glm::vec2 slipVel(patchUx - (r * state.wheelVelocity), patchUy);
            fTangential = tireModel.UpdateFrictionAndStateWithPrecomputed(
                normalForce, loadFactor, slipVel, deltaTime, state.contactState, &rawSlipSpeed);
            if (iteration < 3 && state.contactState.saturationRatio > 1.0)
            {
                // Exact directional derivative df_x/d(omega) of radial-return friction
                // f_x = -mu*N * s_x / |s| is mu*N * r * s_y^2 / |s|^3 (zero in pure longitudinal slip).
                const double slipSpeed = std::max(0.05, rawSlipSpeed);
                const double muSlip = tireModel.CalculateEffectiveFrictionWithLoadFactor(slipSpeed, loadFactor);
                const double sy = static_cast<double>(slipVel.y);
                const double kSlide = (muSlip * normalForce * sy * sy) / (slipSpeed * slipSpeed * slipSpeed);
                const double satDenom = (jAxle / deltaTime) + totalDriveDamping + (r * r * kSlide);
                const double fIntercept = fTangential.x - (kSlide * r * state.wheelVelocity);
                const double satFreeVel =
                    ((jAxle * previousWheelVelocity / deltaTime) +
                     affine.stallTorqueCommanded - (r * fIntercept)) / satDenom;
                double nextWheelVel = 0.0;
                if (std::abs(satFreeVel) * satDenom > tauCoulombDrive)
                {
                    double sign = (satFreeVel > 0.0) ? 1.0 : -1.0;
                    nextWheelVel = satFreeVel - (sign * tauCoulombDrive / satDenom);
                }
                if (std::abs(nextWheelVel - state.wheelVelocity) < 1e-4)
                {
                    state.wheelVelocity = nextWheelVel;
                    break;
                }
                state.wheelVelocity = nextWheelVel;
            }
            else
            {
                break;
            }
        }

        state.driveAppliedTorque = affine.stallTorqueCommanded - (affine.electricalDamping * state.wheelVelocity) - (r * fTangential.x);
        state.wheelPosition += 0.5 * (previousWheelVelocity + state.wheelVelocity) * deltaTime;
        state.linearVelocity = state.wheelVelocity * r;
        state.distanceTraveled += state.linearVelocity * deltaTime;

        if (resolved.isCoast)
        {
            state.driveStatorCurrent = 0.0;
        }
        else
        {
            state.driveStatorCurrent = Actuation::DCMotorModel::ClampStatorCurrent(
                driveMotor.CalculateCurrent(resolved.netAppliedVolts, state.wheelVelocity),
                driveCommand.statorCurrentLimit);
        }

        // 7. Total 3D force delivered to chassis in world NWU coordinates
        return (eX * static_cast<float>(fTangential.x)) +
            (eY * static_cast<float>(fTangential.y)) +
            (surfaceNormal * static_cast<float>(normalForce));
    }



    const SwerveModuleState& SwerveModuleModel::GetState() const { return state; }

    SwerveModuleState& SwerveModuleModel::GetState() { return state; }

    const ModulePlacement& SwerveModuleModel::GetPlacement() const { return placement; }
    ModulePlacement& SwerveModuleModel::GetPlacement() { return placement; }

    const Actuation::DCMotorModel& SwerveModuleModel::GetDriveMotor() const { return (driveParams.actuatorType == ModuleActuatorType::Servo) ? driveParams.servo.GetInternalMotor() : driveParams.motor; }

    const Actuation::DCMotorModel& SwerveModuleModel::GetSteerMotor() const { return (steerParams.actuatorType == ModuleActuatorType::Servo) ? steerParams.servo.GetInternalMotor() : steerParams.motor; }

}