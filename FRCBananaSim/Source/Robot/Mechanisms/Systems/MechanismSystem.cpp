/**
 * @file MechanismSystem.cpp
 * @brief Arm/pivot dynamics via the shared ODE plant model, four-bar
 * follower tracking, and power couplings.
 *
 * The arm plant state is the single source of truth for joint angle and
 * velocity. JointComponent fields mirror it for sensors/FK; link visuals
 * are placed by JointKinematicsSystem. No Jolt constraint drives an arm.
 */

#include "Robot/Mechanisms/Systems/MechanismSystem.h"
#include "Robot/LinkFrame.h"
#include "Physics/Components/JointComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace FRCBananaSim::Robot::Mechanisms::Systems
{
    using namespace Components;
    using Physics::Components::JointComponent;
    using Core::ECS::Core::invalidEntity;

    MechanismSystem::MechanismSystem(Core::ECS::Core::Scene& scene)
        : ISystem(scene)
    {}

    MechanismSystem::~MechanismSystem() = default;

    void MechanismSystem::FixedUpdate(double dt)
    {
        SIM_PROFILE_SCOPE("MechanismSystem::FixedUpdate");

        if (dt <= 1e-7)
        {
            return;
        }

        if (!ownedEntities_.empty())
        {
            if (cacheDirty_)
            {
                cachedArms_.clear();
                cachedFourBars_.clear();
                cachedCouplings_.clear();
                for (auto e : ownedEntities_)
                {
                    if (scene.GetComponent<ArmComponent>(e)) cachedArms_.push_back(e);
                    if (scene.GetComponent<FourBarComponent>(e)) cachedFourBars_.push_back(e);
                    if (scene.GetComponent<CouplingComponent>(e)) cachedCouplings_.push_back(e);
                }
                cacheDirty_ = false;
            }
            for (auto e : cachedArms_)
            {
                if (auto* arm = scene.GetComponent<ArmComponent>(e)) UpdateArm(*arm, dt);
            }
            for (auto e : cachedFourBars_)
            {
                if (auto* fourBar = scene.GetComponent<FourBarComponent>(e)) UpdateFourBar(*fourBar);
            }
            for (auto e : cachedCouplings_)
            {
                if (auto* coupling = scene.GetComponent<CouplingComponent>(e)) UpdateCoupling(*coupling, dt);
            }
            return;
        }

        // 1. Articulated arms (ODE plant step per arm)
        scene.Each<ArmComponent>([&](Core::ECS::Core::Entity entity, ArmComponent& arm)
        {
            if (!IsEntityOwned(entity)) return;
            UpdateArm(arm, dt);
        });

        // 2. Four-bar follower tracks the crank joint state
        scene.Each<FourBarComponent>([&](Core::ECS::Core::Entity entity, FourBarComponent& fourBar)
        {
            if (!IsEntityOwned(entity)) return;
            UpdateFourBar(fourBar);
        });

        // 3. Power couplings: kinematic ratio drive for unactuated slaves,
        // coaxial drag torque for independently actuated slaves.
        scene.Each<CouplingComponent>([&](Core::ECS::Core::Entity entity, CouplingComponent& coupling)
        {
            if (!IsEntityOwned(entity)) return;
            UpdateCoupling(coupling, dt);
        });
    }

    void MechanismSystem::UpdateArm(ArmComponent& arm, double dt)
    {
        auto* jointComp = arm.jointEntity != invalidEntity
            ? scene.GetComponent<JointComponent>(arm.jointEntity) : nullptr;

        // Reflected rotor inertia and lumped effective inertia (total at the
        // output joint, matching ArmPlantParams::effectiveInertiaKgm2).
        arm.reflectedRotorInertiaKgm2 =
            arm.motorModel.GetRotorInertia() * arm.motorCount * arm.gearRatio * arm.gearRatio;
        if (arm.lumpedEffectiveInertiaKgm2 <= 1e-4)
        {
            const double linkInertia =
                arm.linkMassKg * arm.centerOfMassDistanceM * arm.centerOfMassDistanceM +
                (0.05 * arm.linkMassKg);
            arm.lumpedEffectiveInertiaKgm2 = arm.reflectedRotorInertiaKgm2 + linkInertia;
        }
        arm.lumpedEffectiveInertiaKgm2 = std::max(arm.lumpedEffectiveInertiaKgm2, 0.005);

        if (!arm.plantStateInitialized)
        {
            arm.plantState.angleRad = jointComp ? jointComp->currentAngle : arm.currentAngleRad;
            arm.plantState.angularVelocityRadps =
                jointComp ? jointComp->currentVelocity : arm.currentVelocityRadPerSec;
            arm.plantStateInitialized = true;
        }

        Model::ArmPlantParams params;
        params.motor = arm.motorModel;
        params.gearRatio = arm.gearRatio;
        params.efficiency = arm.efficiency;
        params.motorCount = arm.motorCount;
        params.effectiveInertiaKgm2 = arm.lumpedEffectiveInertiaKgm2;
        params.gravityTorquePeakNm = arm.gravityTorquePeakNmOverride >= 0.0
            ? arm.gravityTorquePeakNmOverride
            : arm.linkMassKg * 9.80665 * arm.centerOfMassDistanceM;
        params.comAngleOffsetRad = arm.comAngleOffsetRad;
        params.coulombFrictionNm = arm.coulombFrictionNm;
        params.viscousDampingNms = arm.viscousDampingNms;
        params.minAngleRad = arm.minAngleRad;
        params.maxAngleRad = arm.maxAngleRad;
        params.statorCurrentLimitA = arm.statorCurrentLimitA;
        switch (arm.springType)
        {
        case ArmSpringType::ConstantTorque:
            params.constantSpringPreloadNm = arm.springPreloadTorqueNm;
            break;
        case ArmSpringType::TorsionalSpring:
            // Plant: preload + stiffness * (zeroAngle - theta)
            params.constantSpringPreloadNm = arm.springPreloadTorqueNm;
            params.springStiffnessNmPerRad = arm.torsionalSpringRateNmPerRad;
            params.springZeroAngleRad = arm.springRestAngleRad;
            break;
        case ArmSpringType::GasStrut:
            // Plant: preload * cos(theta - zeroAngle)
            params.useGasStrutCosine = true;
            params.constantSpringPreloadNm = arm.springPreloadTorqueNm;
            params.springZeroAngleRad = arm.springRestAngleRad;
            break;
        default:
            break;
        }
        if (jointComp && jointComp->hasLimits)
        {
            params.minAngleRad = std::max(params.minAngleRad, static_cast<double>(jointComp->minLimit));
            params.maxAngleRad = std::min(params.maxAngleRad, static_cast<double>(jointComp->maxLimit));
        }

        Control::MotorCommand cmd;
        double externalTorqueNm = arm.externalTorqueNm;
        arm.externalTorqueNm = 0.0;

        if (arm.actuatorType == ActuatorType::Servo)
        {
            const double theta = arm.plantState.angleRad;
            const double omega = arm.plantState.angularVelocityRadps;
            externalTorqueNm += arm.servoModel.CalculateTorque(
                theta, omega, arm.lumpedEffectiveInertiaKgm2, dt);
            arm.statorCurrentA = arm.servoModel.CalculateCurrent(omega);
            cmd.mode = Control::MotorControlMode::Disabled;
            cmd.neutralMode = Control::NeutralMode::Coast;
            cmd.statorCurrentLimit = arm.statorCurrentLimitA;
            Model::ArmPlantModel::Step(params, arm.plantState, cmd, 12.6, dt, externalTorqueNm);
            arm.appliedTorqueNm = externalTorqueNm;
            arm.appliedVoltage = 0.0;
        }
        else
        {
            const double appliedV = arm.commandedVoltage;
            cmd.mode = (std::abs(appliedV) > 1e-6 || arm.brakeMode)
                ? Control::MotorControlMode::Voltage
                : Control::MotorControlMode::Disabled;
            cmd.demand = appliedV;
            cmd.neutralMode = arm.brakeMode ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
            cmd.statorCurrentLimit = arm.statorCurrentLimitA;
            Model::ArmPlantModel::Step(
                params, arm.plantState, cmd, std::max(12.6, std::abs(appliedV)), dt, externalTorqueNm);
            arm.appliedTorqueNm = arm.plantState.appliedTorqueNm;
            arm.appliedVoltage = appliedV;
            arm.statorCurrentA = arm.plantState.statorCurrentA;
        }

        arm.currentAngleRad = arm.plantState.angleRad;
        arm.currentVelocityRadPerSec = arm.plantState.angularVelocityRadps;
        arm.isStickLocked = arm.plantState.angularVelocityRadps == 0.0 &&
            std::abs(arm.commandedVoltage) < 1e-3;
        if (arm.isStickLocked)
        {
            arm.lockedAngleRad = arm.plantState.angleRad;
        }
        if (jointComp)
        {
            jointComp->SetState(arm.plantState.angleRad, arm.plantState.angularVelocityRadps);
        }
    }

    void MechanismSystem::UpdateFourBar(FourBarComponent& fourBar)
    {
        // Parallelogram four-bar: follower tracks the crank, and the
        // coupler (child of the crank) counter-rotates by the same amount
        // so its absolute orientation stays at the rest pose. Driving only
        // the follower leaves the coupler rotating with the crank, which
        // opens the loop by ~2 * couplerAnchor * sin(crank/2).
        if (fourBar.crankJoint != invalidEntity)
        {
            auto* crankJc = scene.GetComponent<JointComponent>(fourBar.crankJoint);
            if (crankJc)
            {
                const double crankDelta = crankJc->restCaptured
                    ? static_cast<double>(crankJc->currentAngle - crankJc->restPosition)
                    : static_cast<double>(crankJc->currentAngle);
                if (fourBar.followerJoint != invalidEntity)
                {
                    if (auto* followerJc = scene.GetComponent<JointComponent>(fourBar.followerJoint))
                    {
                        const double followerRest = followerJc->restCaptured
                            ? followerJc->restPosition : 0.0;
                        followerJc->SetState(followerRest + crankDelta,
                            crankJc->currentVelocity);
                    }
                }
                if (fourBar.couplerJoint != invalidEntity)
                {
                    if (auto* couplerJc = scene.GetComponent<JointComponent>(fourBar.couplerJoint))
                    {
                        const double couplerRest = couplerJc->restCaptured
                            ? couplerJc->restPosition : 0.0;
                        couplerJc->SetState(couplerRest - crankDelta,
                            -crankJc->currentVelocity);
                    }
                }
            }
        }

        if (fourBar.closureJoint == invalidEntity)
        {
            return;
        }
        // Measure live distance between loop closure anchors from FK poses.
        glm::vec3 worldPoint1{ 0.0f };
        glm::vec3 worldPoint2{ 0.0f };
        if (fourBar.followerEntity != invalidEntity)
        {
            worldPoint1 = LinkFrame::GetWorld(scene, fourBar.followerEntity, fourBar.closureParentAnchor, nullptr).position;
        }
        if (fourBar.couplerEntity != invalidEntity)
        {
            worldPoint2 = LinkFrame::GetWorld(scene, fourBar.couplerEntity, fourBar.closureChildAnchor, nullptr).position;
        }
        fourBar.loopClosureErrorM = glm::length(worldPoint1 - worldPoint2);
    }

    void MechanismSystem::UpdateCoupling(CouplingComponent& coupling, double /*dt*/)
    {
        if (coupling.masterJoint == invalidEntity || coupling.slaveJoint == invalidEntity)
        {
            return;
        }
        auto* masterJoint = scene.GetComponent<JointComponent>(coupling.masterJoint);
        auto* slaveJoint = scene.GetComponent<JointComponent>(coupling.slaveJoint);
        if (!masterJoint || !slaveJoint)
        {
            return;
        }

        // Independently actuated slave (own ArmComponent): the coupling only
        // transfers coaxial bearing/viscous drag as external torque into the
        // slave and master arm plants on their next steps.
        ArmComponent* slaveArm = nullptr;
        ArmComponent* masterArm = nullptr;
        if (!ownedEntities_.empty())
        {
            for (auto armEntity : cachedArms_)
            {
                if (auto* armComp = scene.GetComponent<ArmComponent>(armEntity))
                {
                    if (armComp->jointEntity == coupling.slaveJoint) slaveArm = armComp;
                    if (armComp->jointEntity == coupling.masterJoint) masterArm = armComp;
                }
            }
        }
        else
        {
            scene.Each<ArmComponent>([&](Core::ECS::Core::Entity armEntity, ArmComponent& armComp)
            {
                if (!IsEntityOwned(armEntity)) return;
                if (armComp.jointEntity == coupling.slaveJoint)
                {
                    slaveArm = &armComp;
                }
                if (armComp.jointEntity == coupling.masterJoint)
                {
                    masterArm = &armComp;
                }
            });
        }

        const double sign = coupling.inverted ? -1.0 : 1.0;
        const double ratio = coupling.ratio;

        if (slaveArm)
        {
            const double relOmega =
                static_cast<double>(masterJoint->currentVelocity) - slaveJoint->currentVelocity;
            double tauCoax = coupling.coaxialViscousCouplingNmsPerRad * relOmega;
            if (coupling.coaxialBearingDragNm > 1e-6 && std::abs(relOmega) > 1e-4)
            {
                tauCoax += (relOmega > 0.0 ? 1.0 : -1.0) * coupling.coaxialBearingDragNm;
            }
            slaveArm->externalTorqueNm += tauCoax;
            if (masterArm)
            {
                masterArm->externalTorqueNm -= tauCoax;
            }
            coupling.transmittedTorque = tauCoax;
            return;
        }

        // Unactuated slave: rigid transmission. Slave state is the master
        // state through the ratio, with backlash as a deadband window the
        // slave rests inside until the master drives it to an edge.
        const double targetSlave = sign * ratio * masterJoint->currentAngle;
        const double halfBacklash = 0.5 * std::max(0.0, coupling.backlashRad);
        double slavePos = slaveJoint->currentAngle;
        if (targetSlave > slavePos + halfBacklash)
        {
            slavePos = targetSlave - halfBacklash;
        }
        else if (targetSlave < slavePos - halfBacklash)
        {
            slavePos = targetSlave + halfBacklash;
        }
        const bool engaged = std::abs(targetSlave - slavePos) >= halfBacklash - 1e-9;
        const double slaveVel = engaged ? sign * ratio * masterJoint->currentVelocity : 0.0;
        slaveJoint->SetState(slavePos, slaveVel);
        coupling.accumulatedBacklash = std::clamp(
            targetSlave - slavePos, -halfBacklash, halfBacklash);
        coupling.transmittedTorque = 0.0;
    }
}
