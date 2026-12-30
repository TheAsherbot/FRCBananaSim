/**

 * @file SwerveDrivetrainModel.cpp

 * @brief Implementation of top-level swerve drivetrain simulation facade.

 */



#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/DeviceSlotMap.h"

#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"

#include <glm/gtc/quaternion.hpp>

#include <algorithm>

#include <cmath>



namespace FRCBananaSim::Robot::Drivetrain::Model

{

    SwerveDrivetrainModel::SwerveDrivetrainModel(const SwerveDrivetrainConfig& config,
        std::shared_ptr<Actuation::BatteryBus> bus)
        : config(config),
        batteryBus(bus ? std::move(bus) : std::make_shared<Actuation::BatteryBus>()),

        chassisSolver(config.chassis)

    {
        this->config.tire.referenceNormalLoad = (std::max(1.0, this->config.chassis.mass) * 9.80665) / 4.0;
        this->config.tire.effectiveQuarterMass = std::max(0.5, this->config.chassis.mass / 4.0);

        for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)

        {

            modules[i] = SwerveModuleModel(this->config.modules[i], this->config.steer, this->config.drive, this->config.tire);

        }



        // Initialize at exact static equilibrium sag to prevent artificial launch heave

        double staticSag = (config.chassis.mass * 9.80665) / (static_cast<double>(Control::SWERVE_MODULE_COUNT) * config.tire.radialStiffness);

        chassisMotion.position = glm::vec3(0.0f, 0.0f, static_cast<float>(config.chassis.centerOfMassHeight - staticSag));

    }



    SwerveDrivetrainModel::SwerveDrivetrainModel(const SwerveDrivetrainConfig& config,
        const Actuation::BatteryModel& battery)
        : SwerveDrivetrainModel(config, std::make_shared<Actuation::BatteryBus>(battery))
    {
    }

    void SwerveDrivetrainModel::Step(double tickDeltaTime, const Control::SimInputs& inputs,
        const ITerrainProvider& terrain, uint32_t subSteps, bool refreshTerrainProbe)

    {

        SIM_PROFILE_SCOPE("SwerveDrivetrainModel::Step");



        if (tickDeltaTime <= 1e-7)

        {

            return;

        }

        if (subSteps == 0)
        {
            subSteps = std::max<uint32_t>(1, static_cast<uint32_t>(std::lround(tickDeltaTime * 1000.0)));
        }



        previousLinearVel = chassisMotion.linearVelocity;

        previousAngularVel = chassisMotion.angularVelocity;



        double subDt = tickDeltaTime / static_cast<double>(subSteps);

        for (uint32_t step = 0; step < subSteps; ++step)

        {

            // 1. Compute realistic active motor electrical supply current through buck PWM duty cycle

            // Resolve active commands (mapping PWM commands for servos when configured)

            std::array<Control::MotorCommand, Control::SWERVE_MODULE_COUNT> steerCmds;

            std::array<Control::MotorCommand, Control::SWERVE_MODULE_COUNT> driveCmds;

            for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)

            {

                steerCmds[i] = inputs.motorCommands[DeviceSlotMap::SteerSlot(i)];

                if (modules[i].GetSteerParams().actuatorType == ModuleActuatorType::Servo)
                {
                    uint32_t pChan = modules[i].GetSteerParams().pwmChannel;
                    if (pChan == 0 && modules[i].GetPlacement().steerPwmChannel != 0)
                    {
                        pChan = modules[i].GetPlacement().steerPwmChannel;
                    }
                    if (pChan < Control::MAX_PWM_CHANNELS && inputs.pwmCommands[pChan].isServo)
                    {
                        steerCmds[i].mode = Control::MotorControlMode::DutyCycle;
                        steerCmds[i].demand = (inputs.pwmCommands[pChan].position - 0.5) * 2.0;
                    }
                }

                driveCmds[i] = inputs.motorCommands[DeviceSlotMap::DriveSlot(i)];
                if (modules[i].GetDriveParams().actuatorType == ModuleActuatorType::Servo)
                {
                    uint32_t pChan = modules[i].GetDriveParams().pwmChannel;
                    if (pChan == 0 && modules[i].GetPlacement().drivePwmChannel != 0)
                    {
                        pChan = modules[i].GetPlacement().drivePwmChannel;
                    }
                    if (pChan == 0 && inputs.pwmCommands[DeviceSlotMap::DriveSlot(i)].isServo)
                    {
                        pChan = DeviceSlotMap::DriveSlot(i);
                    }
                    if (pChan < Control::MAX_PWM_CHANNELS && inputs.pwmCommands[pChan].isServo)
                    {
                        driveCmds[i].mode = Control::MotorControlMode::DutyCycle;
                        driveCmds[i].demand = inputs.pwmCommands[pChan].speed;
                    }
                }

            }



            double totalSupplyCurrent = 0.0;
            // Single shared battery: voltage/brownout are owned and updated
            // by ElectricalSystem (full robot) or the replay caller
            // (standalone); the drivetrain only reads them and reports its
            // supply current. Constant across this step's substeps.
            const double terminalVoltage = batteryBus->TerminalVoltage();
            const bool isBrownedOutState = batteryBus->IsBrownedOut();

            if (!inputs.robotEnabled || isBrownedOutState)
            {
                for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
                {
                    steerCmds[i].mode = Control::MotorControlMode::Disabled;
                    steerCmds[i].demand = 0.0;
                    driveCmds[i].mode = Control::MotorControlMode::Disabled;
                    driveCmds[i].demand = 0.0;
                }
            }

            if (inputs.robotEnabled && !isBrownedOutState)

            {

                auto resolveModuleVolts = [&](const Control::MotorCommand& cmd,
                    const Actuation::DCMotorModel& motor, double mechVelRadPerSec, double voltageDeadbandV) -> double
                {
                    double v = 0.0;
                    switch (cmd.mode)
                    {
                    case Control::MotorControlMode::Voltage:
                        v = std::clamp(cmd.demand, -terminalVoltage, terminalVoltage);
                        break;
                    case Control::MotorControlMode::DutyCycle:
                        v = std::clamp(cmd.demand, -1.0, 1.0) * terminalVoltage;
                        break;
                    case Control::MotorControlMode::TorqueCurrent:
                    {
                        double r = motor.GetResistance();
                        double ke = motor.GetBackEmfConstantKe();
                        double motorRadps = mechVelRadPerSec * motor.GetGearRatio();
                        double amps = Actuation::DCMotorModel::ClampStatorCurrent(cmd.demand, cmd.statorCurrentLimit);
                        return std::clamp(amps * r + ke * motorRadps, -terminalVoltage, terminalVoltage);
                    }
                    case Control::MotorControlMode::Disabled:
                    default:
                        return 0.0;
                    }
                    if (voltageDeadbandV > 1e-9)
                    {
                        if (std::abs(v) <= voltageDeadbandV) v = 0.0;
                        else v = (v > 0.0) ? (v - voltageDeadbandV) : (v + voltageDeadbandV);
                    }
                    return v;
                };

                for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)

                {

                    if (modules[i].GetSteerParams().actuatorType != ModuleActuatorType::Servo &&
                        !(steerCmds[i].mode == Control::MotorControlMode::Disabled &&
                          steerCmds[i].neutralMode == Control::NeutralMode::Coast))

                    {

                        double steerAppliedVolts = resolveModuleVolts(
                            steerCmds[i], modules[i].GetSteerMotor(), modules[i].GetState().steerVelocity,
                            modules[i].GetSteerParams().voltageDeadbandV);

                        double steerCurrent = modules[i].GetSteerMotor().CalculateCurrent(

                            steerAppliedVolts, modules[i].GetState().steerVelocity);

                        steerCurrent = std::abs(Actuation::DCMotorModel::ClampStatorCurrent(
                            steerCurrent, steerCmds[i].statorCurrentLimit));

                        double steerBackEmf = modules[i].GetSteerMotor().GetBackEmfConstantKe() *

                            (modules[i].GetState().steerVelocity * modules[i].GetSteerMotor().GetGearRatio());

                        double steerVw = std::min(std::abs(steerAppliedVolts),

                            steerCurrent * modules[i].GetSteerMotor().GetResistance() + std::abs(steerBackEmf));

                        double steerDuty = std::clamp(steerVw / std::max(1.0, terminalVoltage), 0.0, 1.0);

                        totalSupplyCurrent += std::min(steerCmds[i].supplyCurrentLimit, steerDuty * steerCurrent);

                    }



                    if (modules[i].GetDriveParams().actuatorType != ModuleActuatorType::Servo &&
                        !(driveCmds[i].mode == Control::MotorControlMode::Disabled &&
                          driveCmds[i].neutralMode == Control::NeutralMode::Coast))

                    {

                        const double cEff = (std::abs(modules[i].GetSteerParams().coupleRatio) > 1e-6)
                            ? ((modules[i].GetPlacement().driveMotorInverted ? -1.0 : 1.0) * modules[i].GetSteerParams().coupleRatio)
                            : 0.0;
                        const double gD = std::max(1e-6, modules[i].GetDriveMotor().GetGearRatio());
                        const double effWheelVel = modules[i].GetState().wheelVelocity + (cEff / gD) * modules[i].GetState().steerVelocity;

                        double driveAppliedVolts = resolveModuleVolts(
                            driveCmds[i], modules[i].GetDriveMotor(), effWheelVel,
                            modules[i].GetDriveParams().voltageDeadbandV);

                        double driveCurrent = modules[i].GetDriveMotor().CalculateCurrent(

                            driveAppliedVolts, effWheelVel);

                        driveCurrent = std::abs(Actuation::DCMotorModel::ClampStatorCurrent(
                            driveCurrent, driveCmds[i].statorCurrentLimit));

                        double driveBackEmf = modules[i].GetDriveMotor().GetBackEmfConstantKe() *

                            (effWheelVel * modules[i].GetDriveMotor().GetGearRatio());

                        double driveVw = std::min(std::abs(driveAppliedVolts),

                            driveCurrent * modules[i].GetDriveMotor().GetResistance() + std::abs(driveBackEmf));

                        double driveDuty = std::clamp(driveVw / std::max(1.0, terminalVoltage), 0.0, 1.0);

                        totalSupplyCurrent += std::min(driveCmds[i].supplyCurrentLimit, driveDuty * driveCurrent);

                    }

                }

            }



            totalDrivetrainSupplyCurrent = totalSupplyCurrent;






            // 2. Query ground terrain contact geometry and normal loads before steer scrub
            glm::mat3 rotMatrix = glm::mat3_cast(chassisMotion.orientation);
            std::array<SolverWheelContact, Control::SWERVE_MODULE_COUNT> wheelContacts;
            std::array<double, Control::SWERVE_MODULE_COUNT> preSolveNormalForces{ 0.0, 0.0, 0.0, 0.0 };
            std::array<double, Control::SWERVE_MODULE_COUNT> curbDampScales{ 1.0, 1.0, 1.0, 1.0 };

            for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
            {
                glm::vec2 modLoc = config.modules[i].locationOnChassis;

                glm::vec3 localHubPos(modLoc.x - config.chassis.centerOfMassOffset.x,
                    modLoc.y - config.chassis.centerOfMassOffset.y,
                    -config.chassis.centerOfMassHeight + config.tire.wheelRadius);

                glm::vec3 worldHubPos = chassisMotion.position + (rotMatrix * localHubPos);

                WheelContactProbe probe;
                if (!terrainProbeCacheValid_ || (step == 0 && refreshTerrainProbe) || !cachedTerrainProbes_[i].hasContact)
                {
                    const glm::quat wheelOrientation = chassisMotion.orientation *
                        glm::angleAxis(static_cast<float>(modules[i].GetState().steerAngle), glm::vec3(0.0f, 0.0f, 1.0f));
                    probe = terrain.QueryWheelContactOriented(
                        worldHubPos, config.tire.wheelRadius, config.tire.wheelWidth, wheelOrientation);
                    cachedTerrainProbes_[i] = probe;
                    cachedTerrainHubPositions_[i] = worldHubPos;
                }
                else
                {
                    probe = cachedTerrainProbes_[i];
                    glm::vec3 deltaHub = worldHubPos - cachedTerrainHubPositions_[i];
                    double normalDisp = static_cast<double>(glm::dot(deltaHub, probe.surfaceNormal));
                    probe.penetrationDepth -= normalDisp;
                    probe.hasContact = (probe.penetrationDepth > 0.0);
                    probe.contactPoint = worldHubPos - probe.surfaceNormal *
                        static_cast<float>(config.tire.wheelRadius - std::max(0.0, probe.penetrationDepth));
                }

                wheelContacts[i].contactPoint = probe.contactPoint;
                wheelContacts[i].surfaceNormal = probe.surfaceNormal;
                wheelContacts[i].penetrationDepth = probe.penetrationDepth;
                wheelContacts[i].hasContact = probe.hasContact;
                wheelContacts[i].springStiffnessKt = config.tire.radialStiffness;
                if (i + 1 == Control::SWERVE_MODULE_COUNT)
                {
                    terrainProbeCacheValid_ = true;
                }

                const double curbDampScale = std::clamp(
                    (static_cast<double>(probe.surfaceNormal.z) - 0.35) / 0.50, 0.15, 1.0);
                curbDampScales[i] = curbDampScale;
                const double effectiveRadialDamping = config.tire.radialDamping * curbDampScale;

                if (probe.hasContact)
                {
                    const glm::vec3 r = probe.contactPoint - chassisMotion.position;
                    const glm::vec3 patchVelPrev = chassisMotion.linearVelocity + glm::cross(chassisMotion.angularVelocity, r);
                    preSolveNormalForces[i] = std::max(0.0,
                        (config.tire.radialStiffness * probe.penetrationDepth) -
                        (effectiveRadialDamping * static_cast<double>(glm::dot(patchVelPrev, probe.surfaceNormal))));
                }
            }

            // 3. Step steer azimuth heading ODEs coupled with ground contact-patch scrub,
            // then finalize contact frame & drive stiffness with updated azimuth angle.
            double totalScrubYawTorque = 0.0;
            std::array<ResolvedDriveMotorStep, Control::SWERVE_MODULE_COUNT> resolvedDrives;
            std::array<double, Control::SWERVE_MODULE_COUNT> preSolveLoadFactors{ 1.0, 1.0, 1.0, 1.0 };
            for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
            {
                const bool isGroundedPre = (preSolveNormalForces[i] > 1e-3);
                const double loadFactor = isGroundedPre
                    ? modules[i].GetTireModel().ComputeLoadFactor(preSolveNormalForces[i])
                    : 1.0;
                preSolveLoadFactors[i] = loadFactor;

                modules[i].StepSteer(
                    steerCmds[i], terminalVoltage,
                    chassisMotion.angularVelocity.z, subDt,
                    preSolveNormalForces[i],
                    std::abs(modules[i].GetState().linearVelocity),
                    modules[i].GetState().contactState.saturationRatio,
                    &driveCmds[i],
                    loadFactor);
                totalScrubYawTorque -= modules[i].GetState().lastScrubTorqueNm;

                const double steerAngle = modules[i].GetState().steerAngle;
                if (!cachedSteerCosSinValid_[i] || cachedSteerAngles_[i] != steerAngle)
                {
                    cachedSteerAngles_[i] = steerAngle;
                    cachedSteerCos_[i] = std::cos(steerAngle);
                    cachedSteerSin_[i] = std::sin(steerAngle);
                    cachedSteerCosSinValid_[i] = true;
                }
                glm::vec3 localHeading(cachedSteerCos_[i], cachedSteerSin_[i], 0.0f);
                wheelContacts[i].wheelHeading = rotMatrix * localHeading;

                if (wheelContacts[i].hasContact)
                {
                    // Precompute contact tangent basis once for both SolveStep and FinalizeDriveStep.
                    glm::vec3 eX = wheelContacts[i].wheelHeading -
                        (wheelContacts[i].surfaceNormal * glm::dot(wheelContacts[i].wheelHeading, wheelContacts[i].surfaceNormal));
                    const float lenEx = glm::length(eX);
                    if (lenEx > 1e-5f)
                    {
                        eX /= lenEx;
                    }
                    else
                    {
                        eX = glm::vec3(1.0f, 0.0f, 0.0f);
                    }
                    wheelContacts[i].tangentX = eX;
                    wheelContacts[i].tangentY = glm::cross(wheelContacts[i].surfaceNormal, eX);
                    wheelContacts[i].hasTangentBasis = true;

                    const double effectiveMu = modules[i].GetTireModel()
                        .CalculateEffectiveFrictionWithLoadFactor(
                            modules[i].GetState().contactState.saturationRatio * 0.08,
                            loadFactor);
                    wheelContacts[i].muX = effectiveMu;
                    wheelContacts[i].muY = effectiveMu * config.tire.lateralFrictionRatio;
                    wheelContacts[i].normalStiffnessKn = (config.tire.radialStiffness * subDt) +
                        (config.tire.radialDamping * curbDampScales[i]);
                    wheelContacts[i].tangentialStiffness = modules[i].ComputeTangentialStiffness(
                        driveCmds[i], terminalVoltage,
                        preSolveNormalForces[i], subDt,
                        &resolvedDrives[i], loadFactor);
                }
            }

            // 4. Solve 6-DOF implicit equations of motion with scrub yaw reaction conservation
            glm::vec3 newLinVel{ 0.0f };
            glm::vec3 newAngVel{ 0.0f };

            chassisSolver.SolveStep(chassisMotion, wheelContacts, subDt, newLinVel, newAngVel, totalScrubYawTorque, &rotMatrix);

            chassisMotion.linearVelocity = newLinVel;
            chassisMotion.angularVelocity = newAngVel;

            // 5. Finalize module drive steps and update wheel bristle states
            double sumCurrents = 0.0;
            for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
            {
                if (wheelContacts[i].hasContact)
                {
                    glm::vec3 r = wheelContacts[i].contactPoint - chassisMotion.position;
                    glm::vec3 patchVel = chassisMotion.linearVelocity + glm::cross(chassisMotion.angularVelocity, r);

                    const double un = static_cast<double>(glm::dot(patchVel, wheelContacts[i].surfaceNormal));
                    double normalForce = (config.tire.radialStiffness * wheelContacts[i].penetrationDepth) -
                        (wheelContacts[i].normalStiffnessKn * un);
                    normalForce = std::max(0.0, normalForce);

                    const double reusedLoadFactor = (std::abs(normalForce - preSolveNormalForces[i]) == 0.0)
                        ? preSolveLoadFactors[i]
                        : -1.0;

                    modules[i].FinalizeDriveStep(driveCmds[i], terminalVoltage,
                        normalForce, patchVel, wheelContacts[i].surfaceNormal,
                        wheelContacts[i].wheelHeading, subDt, &resolvedDrives[i],
                        &wheelContacts[i].tangentX, &wheelContacts[i].tangentY, reusedLoadFactor);
                }
                else
                {
                    // Off-ground free-spinning wheel update (no ground contact force)
                    modules[i].FinalizeDriveStep(driveCmds[i], terminalVoltage,
                        0.0, glm::vec3(0.0f), wheelContacts[i].surfaceNormal,
                        wheelContacts[i].wheelHeading, subDt);
                }

                sumCurrents += modules[i].GetState().steerStatorCurrent + modules[i].GetState().driveStatorCurrent;
            }







            // 6. Integrate orientation and world position

            glm::vec3 angVel = chassisMotion.angularVelocity;

            double angRate = glm::length(angVel);

            if (angRate > 1e-6)

            {

                glm::quat deltaRot = glm::angleAxis(static_cast<float>(angRate * subDt), angVel / static_cast<float>(angRate));

                chassisMotion.orientation = glm::normalize(deltaRot * chassisMotion.orientation);

            }



            chassisMotion.position += chassisMotion.linearVelocity * static_cast<float>(subDt);

        }



        // Energy ledger accounting

        double m = config.chassis.mass;

        double speedSq = glm::dot(chassisMotion.linearVelocity, chassisMotion.linearVelocity);

        energyLedger.kineticEnergyJoules = 0.5 * m * speedSq;

        energyLedger.potentialEnergyJoules = m * 9.80665 * chassisMotion.position.z;

    }



    void SwerveDrivetrainModel::PopulateOutputs(Control::SimOutputs& outOutputs) const

    {

        constexpr double kInvTwoPi = 1.0 / 6.28318530717958647692;

        for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)

        {

            const auto& modState = modules[i].GetState();
            const double steerRatio = modules[i].GetSteerMotor().GetGearRatio();
            const double driveRatio = modules[i].GetDriveMotor().GetGearRatio();
            const double cEff = (modules[i].GetDriveParams().actuatorType == ModuleActuatorType::DCMotor &&
                                 std::abs(modules[i].GetSteerParams().coupleRatio) > 1e-6)
                ? ((modules[i].GetPlacement().driveMotorInverted ? -1.0 : 1.0) * modules[i].GetSteerParams().coupleRatio)
                : 0.0;

            outOutputs.encoderPositions[DeviceSlotMap::SteerSlot(i)] = modState.unwrappedSteerAngle;

            outOutputs.encoderVelocities[DeviceSlotMap::SteerSlot(i)] = modState.steerVelocity;

            outOutputs.rotorPositionsRot[DeviceSlotMap::SteerSlot(i)] = (modState.unwrappedSteerAngle * kInvTwoPi) * steerRatio;

            outOutputs.rotorVelocitiesRps[DeviceSlotMap::SteerSlot(i)] = (modState.steerVelocity * kInvTwoPi) * steerRatio;

            outOutputs.motorCurrents[DeviceSlotMap::SteerSlot(i)] = modState.steerStatorCurrent;



            outOutputs.encoderPositions[DeviceSlotMap::DriveSlot(i)] = modState.wheelPosition;

            outOutputs.encoderVelocities[DeviceSlotMap::DriveSlot(i)] = modState.wheelVelocity;

            outOutputs.rotorPositionsRot[DeviceSlotMap::DriveSlot(i)] =
                ((modState.wheelPosition * driveRatio) + (cEff * modState.unwrappedSteerAngle)) * kInvTwoPi;

            outOutputs.rotorVelocitiesRps[DeviceSlotMap::DriveSlot(i)] =
                ((modState.wheelVelocity * driveRatio) + (cEff * modState.steerVelocity)) * kInvTwoPi;

            outOutputs.motorCurrents[DeviceSlotMap::DriveSlot(i)] = modState.driveStatorCurrent;



            outOutputs.cancoderPositionsRot[DeviceSlotMap::CancoderSlot(i)] = modState.unwrappedSteerAngle * kInvTwoPi;

            outOutputs.cancoderVelocitiesRps[DeviceSlotMap::CancoderSlot(i)] = modState.steerVelocity * kInvTwoPi;

        }



        // No gyro writes here: SensorSystem's primary IMU is the single
        // gyro/accel producer, fed this plant's orientation/angular
        // velocity/linear accel. Writing yaw/pitch/roll/rate here as well
        // left accel/quaternion describing a different (Jolt) pose.

        outOutputs.batteryTerminalVoltage = batteryBus->TerminalVoltage();

        outOutputs.totalBusCurrent = batteryBus->TotalCurrentA();

        outOutputs.isBrownedOut = batteryBus->IsBrownedOut();

    }



    void SwerveDrivetrainModel::GetMidpointVelocities(glm::vec3& outMidpointLinearVel, glm::vec3& outMidpointAngularVel) const

    {

        outMidpointLinearVel = 0.5f * (previousLinearVel + chassisMotion.linearVelocity);

        outMidpointAngularVel = 0.5f * (previousAngularVel + chassisMotion.angularVelocity);

    }

    

    void SwerveDrivetrainModel::SetMassProperties(double totalMass, const glm::mat3& inertiaTensor, const glm::vec3& cgOffset)

    {

        config.chassis.mass = std::max(totalMass, 1.0);

        config.chassis.inertiaTensor = inertiaTensor;

        config.chassis.centerOfMassOffset = cgOffset;

        // Hub height is measured from the CG: localHubPos.z =
        // -centerOfMassHeight + wheelRadius. The CG offset z is the
        // composite CG height above the chassis origin (ground), so
        // the two must describe the same point or every contact lever
        // arm and terrain probe is offset by the CG height.
        config.chassis.centerOfMassHeight = cgOffset.z;

        config.tire.referenceNormalLoad = (config.chassis.mass * 9.80665) / 4.0;
        config.tire.effectiveQuarterMass = std::max(0.5, config.chassis.mass / 4.0);
        for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
        {
            modules[i].GetTireModel().SetMassReference(
                config.tire.referenceNormalLoad,
                config.tire.effectiveQuarterMass);
        }

        chassisSolver.SetChassisParams(config.chassis);

    }



    void SwerveDrivetrainModel::ApplyExternalCorrections(const glm::vec3& correctedPosition,

        const glm::quat& correctedOrientation,

        const glm::vec3& correctedLinearVel,

        const glm::vec3& correctedAngularVel)

    {

        chassisMotion.position = correctedPosition;

        chassisMotion.orientation = correctedOrientation;

        chassisMotion.linearVelocity = correctedLinearVel;

        chassisMotion.angularVelocity = correctedAngularVel;
        terrainProbeCacheValid_ = false;
    }



    DrivetrainSnapshot SwerveDrivetrainModel::CaptureSnapshot() const

    {

        DrivetrainSnapshot snap;

        snap.chassisMotion = chassisMotion;

        for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)

        {

            snap.moduleStates[i] = modules[i].GetState();

        }

        snap.batteryTerminalVoltage = batteryBus->TerminalVoltage();

        snap.isBrownedOut = batteryBus->IsBrownedOut();

        snap.cumulativeEnergyJoules = energyLedger.batteryEnergyDrawnJoules;

        return snap;

    }



    void SwerveDrivetrainModel::RestoreSnapshot(const DrivetrainSnapshot& snapshot)

    {

        chassisMotion = snapshot.chassisMotion;

        for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)

        {

            modules[i].GetState() = snapshot.moduleStates[i];

        }

        batteryBus->RestoreState(snapshot.batteryTerminalVoltage, snapshot.isBrownedOut);

        energyLedger.batteryEnergyDrawnJoules = snapshot.cumulativeEnergyJoules;
        terrainProbeCacheValid_ = false;
        cachedSteerCosSinValid_.fill(false);
    }



    const ChassisMotionState& SwerveDrivetrainModel::GetChassisState() const { return chassisMotion; }

    ChassisMotionState& SwerveDrivetrainModel::GetChassisState() { return chassisMotion; }

    const SwerveModuleModel& SwerveDrivetrainModel::GetModule(uint32_t index) const { return modules[index]; }

    SwerveModuleModel& SwerveDrivetrainModel::GetModule(uint32_t index) { return modules[index]; }

    const DrivetrainEnergyLedger& SwerveDrivetrainModel::GetEnergyLedger() const { return energyLedger; }

    double SwerveDrivetrainModel::GetBatteryTerminalVoltage() const { return batteryBus->TerminalVoltage(); }

    bool SwerveDrivetrainModel::IsBrownedOut() const { return batteryBus->IsBrownedOut(); }

    double SwerveDrivetrainModel::GetTotalSupplyCurrent() const { return totalDrivetrainSupplyCurrent; }


}