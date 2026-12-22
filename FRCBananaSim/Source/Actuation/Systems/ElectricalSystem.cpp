/**

 * @file ElectricalSystem.cpp

 * @brief Implementation of bus current aggregation, internal resistance sag, regulated servo rail, and brownout tripping.

 */



#include "Actuation/Systems/ElectricalSystem.h"

#include "Actuation/Components/ServoComponent.h"

#include "Robot/Mechanisms/Components/ElevatorComponent.h"

#include "Robot/Mechanisms/Components/ArmComponent.h"

#include "Robot/Mechanisms/Components/FlywheelComponent.h"

#include "Robot/Mechanisms/Components/DifferentialComponent.h"

#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"



#include <algorithm>

#include <cmath>



namespace FRCBananaSim::Actuation::Systems

{

    ElectricalSystem::ElectricalSystem(Core::ECS::Core::Scene& scene,

        FRCBananaSim::Robot::Drivetrain::Systems::SwerveDriveSystem* swerveSystem)

        : ISystem(scene),

        swerveSystem(swerveSystem),

        externalOutputs(nullptr),

        currentTotalCurrent(1.5),

        regulatedRailNominalVoltage(6.0),

        regulatedRailCurrentLimit(2.2),

        regulatedRailEfficiency(0.88),

        currentRegulatedRailVoltage(6.0),

        currentRegulatedRailCurrent(0.0),

        isRegulatedRailBrownedOutState(false)

    {}



    ElectricalSystem::~ElectricalSystem()

    {}



    void ElectricalSystem::SetSwerveSystem(FRCBananaSim::Robot::Drivetrain::Systems::SwerveDriveSystem* system)

    {

        swerveSystem = system;

    }



    void ElectricalSystem::SetOutputs(Control::SimOutputs* outputs)

    {

        externalOutputs = outputs;

    }



    double ElectricalSystem::GetTerminalVoltage() const

    {

        return batteryBus->TerminalVoltage();

    }



    double ElectricalSystem::GetTotalCurrent() const

    {

        return currentTotalCurrent;

    }



    bool ElectricalSystem::IsBrownedOut() const

    {

        return batteryBus->IsBrownedOut();

    }



    void ElectricalSystem::SetBatteryBus(std::shared_ptr<BatteryBus> bus)
    {
        if (bus) batteryBus = std::move(bus);
    }



    void ElectricalSystem::SetRegulatedRail(double nominalVolts, double currentLimitA, double efficiency)

    {

        regulatedRailNominalVoltage = std::max(0.0, nominalVolts);

        regulatedRailCurrentLimit = std::max(0.0, currentLimitA);

        regulatedRailEfficiency = std::clamp(efficiency, 0.1, 1.0);

        currentRegulatedRailVoltage = regulatedRailNominalVoltage;

    }



    double ElectricalSystem::GetRegulatedRailVoltage() const

    {

        return currentRegulatedRailVoltage;

    }



    double ElectricalSystem::GetRegulatedRailCurrent() const

    {

        return currentRegulatedRailCurrent;

    }



    bool ElectricalSystem::IsRegulatedRailBrownedOut() const

    {

        return isRegulatedRailBrownedOutState;

    }



    void ElectricalSystem::FixedUpdate(double dt)

    {

        SIM_PROFILE_SCOPE("ElectricalSystem::FixedUpdate");



        if (dt <= 1e-7)

        {

            return;

        }



        double totalAmps = 0.0; // motor+servo supply only; bus model adds quiescent
        const double currentTerminalVoltage = batteryBus->TerminalVoltage();



        // 1. Swerve Drivetrain Supply Current Aggregation
        auto* swerveModel = swerveSystem ? swerveSystem->GetModel() : nullptr;
        if (swerveModel)
        {
            totalAmps += swerveModel->GetTotalSupplyCurrent();
        }



        double totalServoAmps = 0.0;
        bool hasAnyServo = false;
        bool hasServoElev = false;
        bool hasServoArm = false;
        bool hasServoDiff = false;

        const bool useOwnedCache = !ownedEntities_.empty();
        if (useOwnedCache && cacheDirty_)
        {
            cachedElevators_.clear();
            cachedArms_.clear();
            cachedFlywheels_.clear();
            cachedDiffs_.clear();
            cachedServos_.clear();
            for (auto e : ownedEntities_)
            {
                if (scene.GetComponent<Robot::Mechanisms::Components::ElevatorComponent>(e)) cachedElevators_.push_back(e);
                if (scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(e)) cachedArms_.push_back(e);
                if (scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(e)) cachedFlywheels_.push_back(e);
                if (scene.GetComponent<Robot::Mechanisms::Components::DifferentialComponent>(e)) cachedDiffs_.push_back(e);
                if (scene.GetComponent<Actuation::Components::ServoComponent>(e)) cachedServos_.push_back(e);
                if (cachedBatteryEntity_ == Core::ECS::Core::invalidEntity &&
                    scene.GetComponent<Components::BatteryComponent>(e))
                {
                    cachedBatteryEntity_ = e;
                }
            }
            cacheDirty_ = false;
        }

        auto processElevator = [&](Robot::Mechanisms::Components::ElevatorComponent& elevator)
        {
            if (elevator.actuatorType == Robot::Mechanisms::Components::ActuatorType::Servo)
            {
                totalServoAmps += std::abs(elevator.statorCurrentA);
                hasServoElev = true;
            }
            else
            {
                const double invCount = 1.0 / static_cast<double>(std::max<uint32_t>(1u, elevator.motorCount));
                const double rScaled = elevator.motorModel.GetResistance() * invCount;
                const double ke = elevator.motorModel.GetBackEmfConstantKe();
                double rDrum = std::max(elevator.drumRadiusM, 1e-4);
                double omegaRotor = (elevator.stages.empty() ? 0.0 : (elevator.stages[0].currentVelocityMps / rDrum)) * elevator.gearRatio;
                double statorI = std::abs(elevator.statorCurrentA);
                double vWinding = std::min(std::abs(elevator.appliedVoltage),
                    (statorI * rScaled) + std::abs(ke * omegaRotor));
                double duty = std::clamp(vWinding / std::max(1.0, currentTerminalVoltage), 0.0, 1.0);
                double supply = std::min(elevator.supplyCurrentLimitA, duty * statorI);
                totalAmps += supply;
            }
        };
        auto processArm = [&](Robot::Mechanisms::Components::ArmComponent& arm)
        {
            if (arm.actuatorType == Robot::Mechanisms::Components::ActuatorType::Servo)
            {
                totalServoAmps += std::abs(arm.statorCurrentA);
                hasServoArm = true;
            }
            else
            {
                const double invCount = 1.0 / static_cast<double>(std::max<uint32_t>(1u, arm.motorCount));
                const double rScaled = arm.motorModel.GetResistance() * invCount;
                const double ke = arm.motorModel.GetBackEmfConstantKe();
                double omegaRotor = arm.currentVelocityRadPerSec * arm.gearRatio;
                double statorI = std::abs(arm.statorCurrentA);
                double vWinding = std::min(std::abs(arm.appliedVoltage),
                    (statorI * rScaled) + std::abs(ke * omegaRotor));
                double duty = std::clamp(vWinding / std::max(1.0, currentTerminalVoltage), 0.0, 1.0);
                double supply = std::min(arm.supplyCurrentLimitA, duty * statorI);
                totalAmps += supply;
            }
        };
        auto processFlywheel = [&](Robot::Mechanisms::Components::FlywheelComponent& flywheel)
        {
            const double invCount = 1.0 / static_cast<double>(std::max<uint32_t>(1u, flywheel.motorCount));
            const double rScaled = flywheel.motorModel.GetResistance() * invCount;
            const double ke = flywheel.motorModel.GetBackEmfConstantKe();
            double omegaRotor = flywheel.angularVelocityRadPerSec * flywheel.gearRatio;
            double statorI = std::abs(flywheel.statorCurrentA);
            double vWinding = std::min(std::abs(flywheel.appliedVoltage),
                (statorI * rScaled) + std::abs(ke * omegaRotor));
            double duty = std::clamp(vWinding / std::max(1.0, currentTerminalVoltage), 0.0, 1.0);
            double supply = std::min(flywheel.supplyCurrentLimitA, duty * statorI);
            totalAmps += supply;
        };
        auto processDiff = [&](Robot::Mechanisms::Components::DifferentialComponent& diff)
        {
            if (diff.actuatorType == Robot::Mechanisms::Components::ActuatorType::Servo)
            {
                totalServoAmps += std::abs(diff.motorStatorCurrentsA.x) + std::abs(diff.motorStatorCurrentsA.y);
                hasServoDiff = true;
                return;
            }
            double vBus = std::max(1.0, currentTerminalVoltage);
            const double invCountA = 1.0 / static_cast<double>(std::max<uint32_t>(1u, diff.motorCountA));
            const double rScaledA = diff.motorModelA.GetResistance() * invCountA;
            const double keA = diff.motorModelA.GetBackEmfConstantKe();
            double omegaA = diff.motorRotorSpeedsRadS.x;
            double statorIA = std::abs(diff.motorStatorCurrentsA.x);
            double vWindingA = std::min(std::abs(diff.commandedVoltageA),
                (statorIA * rScaledA) + std::abs(keA * omegaA));
            double dutyA = std::clamp(vWindingA / vBus, 0.0, 1.0);
            double supplyA = std::min(diff.supplyCurrentLimitA, dutyA * statorIA);
            totalAmps += supplyA;

            const double invCountB = 1.0 / static_cast<double>(std::max<uint32_t>(1u, diff.motorCountB));
            const double rScaledB = diff.motorModelB.GetResistance() * invCountB;
            const double keB = diff.motorModelB.GetBackEmfConstantKe();
            double omegaB = diff.motorRotorSpeedsRadS.y;
            double statorIB = std::abs(diff.motorStatorCurrentsA.y);
            double vWindingB = std::min(std::abs(diff.commandedVoltageB),
                (statorIB * rScaledB) + std::abs(keB * omegaB));
            double dutyB = std::clamp(vWindingB / vBus, 0.0, 1.0);
            double supplyB = std::min(diff.supplyCurrentLimitB, dutyB * statorIB);
            totalAmps += supplyB;
        };
        auto processServo = [&](Actuation::Components::ServoComponent& servo)
        {
            totalServoAmps += std::abs(servo.currentDraw);
            hasAnyServo = true;
        };

        if (useOwnedCache)
        {
            for (auto e : cachedElevators_)
                if (auto* p = scene.GetComponent<Robot::Mechanisms::Components::ElevatorComponent>(e)) processElevator(*p);
            for (auto e : cachedArms_)
                if (auto* p = scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(e)) processArm(*p);
            for (auto e : cachedFlywheels_)
                if (auto* p = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(e)) processFlywheel(*p);
            for (auto e : cachedDiffs_)
                if (auto* p = scene.GetComponent<Robot::Mechanisms::Components::DifferentialComponent>(e)) processDiff(*p);
            for (auto e : cachedServos_)
                if (auto* p = scene.GetComponent<Actuation::Components::ServoComponent>(e)) processServo(*p);
        }
        else
        {
            scene.Each<Robot::Mechanisms::Components::ElevatorComponent>(
                [&](Core::ECS::Core::Entity entity, Robot::Mechanisms::Components::ElevatorComponent& elevator)
            {
                if (!IsEntityOwned(entity)) return;
                processElevator(elevator);
            });
            scene.Each<Robot::Mechanisms::Components::ArmComponent>(
                [&](Core::ECS::Core::Entity entity, Robot::Mechanisms::Components::ArmComponent& arm)
            {
                if (!IsEntityOwned(entity)) return;
                processArm(arm);
            });
            scene.Each<Robot::Mechanisms::Components::FlywheelComponent>(
                [&](Core::ECS::Core::Entity entity, Robot::Mechanisms::Components::FlywheelComponent& flywheel)
            {
                if (!IsEntityOwned(entity)) return;
                processFlywheel(flywheel);
            });
            scene.Each<Robot::Mechanisms::Components::DifferentialComponent>(
                [&](Core::ECS::Core::Entity entity, Robot::Mechanisms::Components::DifferentialComponent& diff)
            {
                if (!IsEntityOwned(entity)) return;
                processDiff(diff);
            });
            scene.Each<Actuation::Components::ServoComponent>(
                [&](Core::ECS::Core::Entity entity, Actuation::Components::ServoComponent& servo)
            {
                if (!IsEntityOwned(entity)) return;
                processServo(servo);
            });
        }

        // Aggregate current from swerve modules using servo steering or drive
        bool hasServoSwerve = false;
        if (swerveModel)
        {
            for (uint32_t i = 0; i < 4; ++i)
            {
                const auto& mod = swerveModel->GetModule(i);
                if (mod.GetSteerParams().actuatorType == Robot::Drivetrain::Model::ModuleActuatorType::Servo)
                {
                    totalServoAmps += std::abs(mod.GetState().steerStatorCurrent);
                    hasServoSwerve = true;
                }
                if (mod.GetDriveParams().actuatorType == Robot::Drivetrain::Model::ModuleActuatorType::Servo)
                {
                    totalServoAmps += std::abs(mod.GetState().driveStatorCurrent);
                    hasServoSwerve = true;
                }
            }
        }



        currentRegulatedRailCurrent = totalServoAmps;

        if (totalServoAmps > regulatedRailCurrentLimit && regulatedRailCurrentLimit > 0.0)

        {

            // Output voltage droops under overload (thermal foldback / current limiting)

            currentRegulatedRailVoltage = regulatedRailNominalVoltage * (regulatedRailCurrentLimit / totalServoAmps);

            isRegulatedRailBrownedOutState = true;

        }

        else

        {

            currentRegulatedRailVoltage = regulatedRailNominalVoltage;

            isRegulatedRailBrownedOutState = false;

        }



        // Update supply rail voltage on all active servos and mechanisms (only re-scanning when present)
        if (hasAnyServo)
        {
            if (useOwnedCache)
            {
                for (auto e : cachedServos_)
                    if (auto* servo = scene.GetComponent<Actuation::Components::ServoComponent>(e))
                        servo->servoModel.SetSupplyVoltage(currentRegulatedRailVoltage);
            }
            else
            {
                scene.Each<Actuation::Components::ServoComponent>(
                    [&](Core::ECS::Core::Entity entity, Actuation::Components::ServoComponent& servo)
                {
                    if (!IsEntityOwned(entity)) return;
                    servo.servoModel.SetSupplyVoltage(currentRegulatedRailVoltage);
                });
            }
        }

        if (hasServoElev)
        {
            if (useOwnedCache)
            {
                for (auto e : cachedElevators_)
                    if (auto* elev = scene.GetComponent<Robot::Mechanisms::Components::ElevatorComponent>(e))
                        if (elev->actuatorType == Robot::Mechanisms::Components::ActuatorType::Servo)
                            elev->servoModel.SetSupplyVoltage(currentRegulatedRailVoltage);
            }
            else
            {
                scene.Each<Robot::Mechanisms::Components::ElevatorComponent>(
                    [&](Core::ECS::Core::Entity entity, Robot::Mechanisms::Components::ElevatorComponent& elev)
                {
                    if (!IsEntityOwned(entity)) return;
                    if (elev.actuatorType == Robot::Mechanisms::Components::ActuatorType::Servo)
                    {
                        elev.servoModel.SetSupplyVoltage(currentRegulatedRailVoltage);
                    }
                });
            }
        }

        if (hasServoArm)
        {
            if (useOwnedCache)
            {
                for (auto e : cachedArms_)
                    if (auto* arm = scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(e))
                        if (arm->actuatorType == Robot::Mechanisms::Components::ActuatorType::Servo)
                            arm->servoModel.SetSupplyVoltage(currentRegulatedRailVoltage);
            }
            else
            {
                scene.Each<Robot::Mechanisms::Components::ArmComponent>(
                    [&](Core::ECS::Core::Entity entity, Robot::Mechanisms::Components::ArmComponent& arm)
                {
                    if (!IsEntityOwned(entity)) return;
                    if (arm.actuatorType == Robot::Mechanisms::Components::ActuatorType::Servo)
                    {
                        arm.servoModel.SetSupplyVoltage(currentRegulatedRailVoltage);
                    }
                });
            }
        }

        if (hasServoDiff)
        {
            if (useOwnedCache)
            {
                for (auto e : cachedDiffs_)
                    if (auto* diff = scene.GetComponent<Robot::Mechanisms::Components::DifferentialComponent>(e))
                        if (diff->actuatorType == Robot::Mechanisms::Components::ActuatorType::Servo)
                        {
                            diff->servoModelA.SetSupplyVoltage(currentRegulatedRailVoltage);
                            diff->servoModelB.SetSupplyVoltage(currentRegulatedRailVoltage);
                        }
            }
            else
            {
                scene.Each<Robot::Mechanisms::Components::DifferentialComponent>(
                    [&](Core::ECS::Core::Entity entity, Robot::Mechanisms::Components::DifferentialComponent& diff)
                {
                    if (!IsEntityOwned(entity)) return;
                    if (diff.actuatorType == Robot::Mechanisms::Components::ActuatorType::Servo)
                    {
                        diff.servoModelA.SetSupplyVoltage(currentRegulatedRailVoltage);
                        diff.servoModelB.SetSupplyVoltage(currentRegulatedRailVoltage);
                    }
                });
            }
        }

        if (hasServoSwerve && swerveModel)
        {
            for (uint32_t i = 0; i < 4; ++i)
            {
                auto& mod = swerveModel->GetModule(i);
                if (mod.GetSteerParams().actuatorType == Robot::Drivetrain::Model::ModuleActuatorType::Servo)
                {
                    mod.GetSteerParams().servo.SetSupplyVoltage(currentRegulatedRailVoltage);
                }
                if (mod.GetDriveParams().actuatorType == Robot::Drivetrain::Model::ModuleActuatorType::Servo)
                {
                    mod.GetDriveParams().servo.SetSupplyVoltage(currentRegulatedRailVoltage);
                }
            }
        }



        // Reflect buck regulator power onto the 12V battery bus: P_rail = V_rail * I_rail, P_12V = P_rail / eta

        double pRail = currentRegulatedRailVoltage * currentRegulatedRailCurrent;

        double p12V = pRail / std::max(0.1, regulatedRailEfficiency);

        double iBusServo = p12V / std::max(1.0, currentTerminalVoltage);

        totalAmps += iBusServo;



        // 5. Single battery update: this system owns the bus and is its
        // only writer. Swerve/mechanisms read this voltage next pipeline
        // step, so load changes couple with one step (1 ms) of latency in
        // both directions rather than each subsystem sagging separately.
        if (cachedBatteryEntity_ != Core::ECS::Core::invalidEntity && scene.IsEntityValid(cachedBatteryEntity_))
        {
            if (auto* battery = scene.GetComponent<Components::BatteryComponent>(cachedBatteryEntity_))
            {
                if (battery->bus && battery->bus != batteryBus)
                    batteryBus = battery->bus;
            }
            else
            {
                cachedBatteryEntity_ = Core::ECS::Core::invalidEntity;
            }
        }
        if (cachedBatteryEntity_ == Core::ECS::Core::invalidEntity && !useOwnedCache)
        {
            scene.Each<Components::BatteryComponent>(
                [&](Core::ECS::Core::Entity entity, Components::BatteryComponent& battery)
            {
                if (cachedBatteryEntity_ != Core::ECS::Core::invalidEntity || !IsEntityOwned(entity)) return;
                if (battery.bus && battery.bus != batteryBus)
                    batteryBus = battery.bus;
                cachedBatteryEntity_ = entity;
            });
        }
        batteryBus->Update(dt, totalAmps);

        currentTotalCurrent = batteryBus->TotalCurrentA();



        // 6. Update SimOutputs

        if (externalOutputs)

        {

            externalOutputs->batteryTerminalVoltage = batteryBus->TerminalVoltage();

            externalOutputs->totalBusCurrent = currentTotalCurrent;

            externalOutputs->isBrownedOut = batteryBus->IsBrownedOut();

            externalOutputs->regulatedRailVoltageV = currentRegulatedRailVoltage;

            externalOutputs->regulatedRailCurrentA = currentRegulatedRailCurrent;

            externalOutputs->isRegulatedRailBrownedOut = isRegulatedRailBrownedOutState;

        }

    }

}

