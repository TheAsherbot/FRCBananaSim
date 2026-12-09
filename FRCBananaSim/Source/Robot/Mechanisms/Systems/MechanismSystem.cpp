/**
 * @file MechanismSystem.cpp
 * @brief Implementation of articulated arm semi-implicit torques, four-bar loop closure, and power couplings.
 */

#include "Robot/Mechanisms/Systems/MechanismSystem.h"
#include "Robot/LinkFrame.h"
#include "Physics/Components/JointComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Core/ECS/Core/Scene.h"

#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace FRCBananaSim::Robot::Mechanisms::Systems
{
    using namespace Components;
    using Physics::Components::JointComponent;
    using Physics::Components::JointMotorMode;
    using Physics::Components::RigidBodyComponent;
    using Core::ECS::Components::WorldTransformComponent;
    using Core::ECS::Components::TransformComponent;
    using Core::ECS::Core::invalidEntity;

    MechanismSystem::MechanismSystem(Core::ECS::Core::Scene& scene, Physics::JoltContext* jolt)
        : ISystem(scene),
        joltContext(jolt)
    {}

    MechanismSystem::~MechanismSystem()
    {}

    void MechanismSystem::FixedUpdate(double dt)
    {
        SIM_PROFILE_SCOPE("MechanismSystem::FixedUpdate");

        if (dt <= 1e-7)
        {
            return;
        }

        // 1. Track joints driven by dedicated mechanisms and update articulated arms
        std::unordered_set<Core::ECS::Core::Entity> drivenJoints;
        auto armEntities = scene.Query<ArmComponent>();
        for (auto entity : armEntities)
        {
            auto* arm = scene.GetComponent<ArmComponent>(entity);
            if (arm)
            {
                if (arm->jointEntity != invalidEntity)
                {
                    drivenJoints.insert(arm->jointEntity);
                }
                UpdateArm(*arm, dt);
            }
        }

        // 2. Closed-Loop Four-Bar Linkage Tracking
        auto fourBarEntities = scene.Query<FourBarComponent>();
        for (auto entity : fourBarEntities)
        {
            auto* fourBar = scene.GetComponent<FourBarComponent>(entity);
            if (fourBar)
            {
                if (fourBar->crankJoint != invalidEntity) drivenJoints.insert(fourBar->crankJoint);
                if (fourBar->followerJoint != invalidEntity) drivenJoints.insert(fourBar->followerJoint);
                UpdateFourBar(*fourBar);
            }
        }

        // 3. Reset un-driven coupling joint torques once per tick before accumulating chained couplings
        auto couplingEntities = scene.Query<CouplingComponent>();
        auto clearUndrivenTorque = [&](Core::ECS::Core::Entity jEntity)
        {
            if (jEntity == invalidEntity || drivenJoints.count(jEntity) != 0)
            {
                return;
            }
            if (auto* jc = scene.GetComponent<JointComponent>(jEntity))
            {
                if (jc->motorMode == JointMotorMode::Torque || jc->motorMode == JointMotorMode::Off)
                {
                    jc->appliedTorque = 0.0f;
                }
            }
        };
        for (auto entity : couplingEntities)
        {
            if (auto* coupling = scene.GetComponent<CouplingComponent>(entity))
            {
                clearUndrivenTorque(coupling->masterJoint);
                clearUndrivenTorque(coupling->slaveJoint);
            }
        }

        // 4. Power Coupling Transmission Dispatch
        for (auto entity : couplingEntities)
        {
            auto* coupling = scene.GetComponent<CouplingComponent>(entity);
            if (coupling)
            {
                UpdateCoupling(*coupling, dt);
            }
        }
    }

    void MechanismSystem::UpdateArm(ArmComponent& arm, double dt)
    {
        auto* jointComp = scene.GetComponent<JointComponent>(arm.jointEntity);
        if (!jointComp)
        {
            return;
        }

        // 1. Motor Scaling & Reflected Rotor Inertia
        Actuation::DCMotorModel baseMotor = arm.motorModel;
        Actuation::DCMotorModel motor(
            baseMotor.GetNominalVoltage(),
            baseMotor.GetStallTorque(),
            baseMotor.GetStallCurrent(),
            baseMotor.GetFreeSpeed(),
            baseMotor.GetFreeCurrent(),
            baseMotor.GetRotorInertia(),
            arm.gearRatio,
            arm.efficiency
        );
        motor = motor.WithMotorCount(arm.motorCount);

        double gRatio = arm.gearRatio;
        arm.reflectedRotorInertiaKgm2 = motor.GetRotorInertia() * gRatio * gRatio;

        // If lumped effective inertia has not been set, estimate from link mass and COM
        if (arm.lumpedEffectiveInertiaKgm2 <= 1e-4)
        {
            double linkInertia = arm.linkMassKg * arm.centerOfMassDistanceM * arm.centerOfMassDistanceM + (0.05 * arm.linkMassKg);
            arm.lumpedEffectiveInertiaKgm2 = arm.reflectedRotorInertiaKgm2 + linkInertia;
        }
        arm.lumpedEffectiveInertiaKgm2 = std::max(arm.lumpedEffectiveInertiaKgm2, 0.005);

        // 2. Read Live Continuous Unwrapped Angular Kinematics
        double theta = jointComp->hasPrevWrappedAngle
            ? static_cast<double>(jointComp->unwrappedAngle)
            : static_cast<double>(jointComp->currentAngle);
        double omega = jointComp->currentVelocity;
        arm.currentAngleRad = theta;
        arm.currentVelocityRadPerSec = omega;
        // 2b. External Position Servo or Joint Override
        if (jointComp->motorMode == JointMotorMode::Position && std::abs(arm.commandedVoltage) < 1e-3)
        {
            if (std::abs(jointComp->targetAngle - static_cast<float>(arm.lockedAngleRad)) > 1e-4f)
            {
                arm.isStickLocked = false;
                arm.lockedAngleRad = jointComp->targetAngle;
            }
            if (!arm.isStickLocked)
            {
                arm.lockedAngleRad = jointComp->targetAngle;
                return;
            }
        }

        // 2c. Servo Actuation Branch
        if (arm.actuatorType == Components::ActuatorType::Servo)
        {
            double effInertia = std::max(arm.lumpedEffectiveInertiaKgm2, 0.005);
            double tauServo = arm.servoModel.CalculateTorque(theta, omega, effInertia, dt);
            arm.statorCurrentA = arm.servoModel.CalculateCurrent(omega);

            double tauGrav = 0.0;
            if (arm.gravityTorquePeakNmOverride >= 0.0)
            {
                tauGrav = -arm.gravityTorquePeakNmOverride * std::cos(theta + arm.comAngleOffsetRad);
            }
            else if (arm.linkMassKg > 0.0 && arm.centerOfMassDistanceM > 0.0)
            {
                tauGrav = -arm.linkMassKg * 9.80665 * arm.centerOfMassDistanceM * std::cos(theta + arm.comAngleOffsetRad);
            }

            bool joltGravActive = true;
            if (arm.linkEntity != invalidEntity)
            {
                auto* armRb = scene.GetComponent<RigidBodyComponent>(arm.linkEntity);
                if (armRb && armRb->gravityFactor == 0.0f)
                {
                    joltGravActive = false;
                }
            }

            double tauSpring = 0.0;
            switch (arm.springType)
            {
            case ArmSpringType::ConstantTorque:
                tauSpring = arm.springPreloadTorqueNm;
                break;
            case ArmSpringType::TorsionalSpring:
                tauSpring = arm.springPreloadTorqueNm - arm.torsionalSpringRateNmPerRad * (theta - arm.springRestAngleRad);
                break;
            case ArmSpringType::GasStrut:
                tauSpring = arm.springPreloadTorqueNm * std::cos(theta - arm.springRestAngleRad);
                break;
            default:
                break;
            }

            double tauDelivered = tauServo + tauSpring + (joltGravActive ? 0.0 : tauGrav);
            arm.appliedTorqueNm = tauDelivered;

            jointComp->appliedTorque = static_cast<float>(tauDelivered);
            jointComp->motorMode = JointMotorMode::Torque;
            return;
        }

        // 3. Commanded Torque & Electrical Back-EMF Damping
        double appliedV = arm.commandedVoltage;
        auto affine = motor.CalculateAffineTorqueTerms(appliedV);
        affine = motor.ApplyStatorCurrentLimit(affine, omega, arm.statorCurrentLimitA);
        double tauCmd = affine.stallTorqueCommanded;

        double dRot = arm.brakeMode ? affine.electricalDamping : 0.0;
        double dTotal = dRot + arm.viscousDampingNms;

        // 4. Counterbalance Torque
        double tauSpring = 0.0;
        switch (arm.springType)
        {
        case ArmSpringType::ConstantTorque:
            tauSpring = arm.springPreloadTorqueNm;
            break;
        case ArmSpringType::TorsionalSpring:
            tauSpring = arm.springPreloadTorqueNm - arm.torsionalSpringRateNmPerRad * (theta - arm.springRestAngleRad);
            break;
        case ArmSpringType::GasStrut:
            tauSpring = arm.springPreloadTorqueNm * std::cos(theta - arm.springRestAngleRad);
            break;
        default:
            break;
        }

        // 5. Gravity Torque Calculation
        double tauGrav = 0.0;
        if (arm.gravityTorquePeakNmOverride >= 0.0)
        {
            tauGrav = -arm.gravityTorquePeakNmOverride * std::cos(theta + arm.comAngleOffsetRad);
        }
        else if (arm.linkMassKg > 0.0 && arm.centerOfMassDistanceM > 0.0)
        {
            // Vertical plane gravity torque: tau_g = -m * g * L_cg * cos(theta + offset)
            tauGrav = -arm.linkMassKg * 9.80665 * arm.centerOfMassDistanceM * std::cos(theta + arm.comAngleOffsetRad);
        }

        // 6. Semi-Implicit Rotational Torque Formulation:
        // tau^{t+dt} = (tau_cmd + tau_spring + tau_grav - D_total * omega) / (1 + (D_total * dt) / J_eff) - tau_grav
        bool joltGravActive = true;
        if (arm.linkEntity != invalidEntity)
        {
            auto* armRb = scene.GetComponent<RigidBodyComponent>(arm.linkEntity);
            if (armRb && armRb->gravityFactor == 0.0f)
            {
                joltGravActive = false;
            }
        }
        double joltGravTerm = joltGravActive ? tauGrav : 0.0;

        double denominator = 1.0 + ((dTotal * dt) / arm.lumpedEffectiveInertiaKgm2);
        double tauNetConstant = tauCmd + tauSpring + tauGrav;
        double tauSemi = (tauNetConstant - (dTotal * omega)) / denominator - joltGravTerm;


        // 8. 1D Coulomb Friction & Static Stick Latch
        double tauCoulomb = arm.coulombFrictionNm;
        double tauHolding = tauSemi + joltGravTerm;
        double tauDelivered = 0.0;
        double dOmegaCoulomb = (arm.lumpedEffectiveInertiaKgm2 > 1e-6) ? ((tauCoulomb / arm.lumpedEffectiveInertiaKgm2) * dt) : 0.0;
        double omegaCapture = std::max(1e-3, dOmegaCoulomb);

        if (tauCoulomb > 1e-6 && std::abs(appliedV) < 1e-3 && (arm.isStickLocked || std::abs(omega) <= omegaCapture))
        {
            if (std::abs(tauNetConstant) <= tauCoulomb)
            {
                // Static Stick Regime: Latch position once to eliminate floating walk
                if (!arm.isStickLocked)
                {
                    arm.isStickLocked = true;
                    arm.lockedAngleRad = std::clamp(theta, arm.minAngleRad, arm.maxAngleRad);
                }

                tauDelivered = -joltGravTerm; // Balance static gravity exactly
                omega = 0.0;

                jointComp->targetAngle = static_cast<float>(arm.lockedAngleRad);
                jointComp->targetPosition = jointComp->targetAngle;
                jointComp->motorMode = JointMotorMode::Position;
                jointComp->springFrequency = static_cast<float>(std::min(40.0, 0.2 / dt));
                jointComp->springDamping = 1.0f;
                jointComp->maxMotorTorque = 50000.0f;
                jointComp->appliedTorque = static_cast<float>(tauDelivered);
                jointComp->currentVelocity = 0.0f;
            }
            else
            {
                arm.isStickLocked = false;
                double sign = (tauHolding > 0.0) ? 1.0 : -1.0;
                tauDelivered = tauSemi - (tauCoulomb * sign);

                jointComp->appliedTorque = static_cast<float>(tauDelivered);
                jointComp->motorMode = JointMotorMode::Torque;
            }
        }
        else
        {
            arm.isStickLocked = false;
            double sign = (omega > 1e-4) ? 1.0 : ((omega < -1e-4) ? -1.0 : ((tauHolding > 0.0) ? 1.0 : -1.0));
            double maxArrestTorque = (std::abs(omega) > 1e-4 && dt > 1e-9) ? ((std::abs(omega) * arm.lumpedEffectiveInertiaKgm2) / dt) : tauCoulomb;
            double tauFriction = std::min(tauCoulomb, maxArrestTorque);
            tauDelivered = tauSemi - (tauFriction * sign);

            jointComp->appliedTorque = static_cast<float>(tauDelivered);
            jointComp->motorMode = JointMotorMode::Torque;
        }

        arm.appliedTorqueNm = tauDelivered;
        arm.appliedVoltage = appliedV;

        // 9. Electrical Telemetry Feedback
        double rawCurrent = motor.CalculateCurrent(appliedV, omega);
        arm.statorCurrentA = Actuation::DCMotorModel::ClampStatorCurrent(rawCurrent, arm.statorCurrentLimitA);
    }

    void MechanismSystem::UpdateFourBar(FourBarComponent& fourBar)
    {
        if (fourBar.crankJoint != invalidEntity && fourBar.followerJoint != invalidEntity)
        {
            auto* crankJc = scene.GetComponent<JointComponent>(fourBar.crankJoint);
            auto* followerJc = scene.GetComponent<JointComponent>(fourBar.followerJoint);
            if (crankJc && followerJc)
            {
                if (crankJc->motorMode == JointMotorMode::Position)
                {
                    followerJc->targetAngle = crankJc->targetAngle;
                    followerJc->targetPosition = crankJc->targetAngle;
                    followerJc->motorMode = JointMotorMode::Position;
                    followerJc->springFrequency = std::min(crankJc->springFrequency, 40.0f);
                    followerJc->springDamping = crankJc->springDamping;
                    followerJc->maxMotorTorque = crankJc->maxMotorTorque;
                    followerJc->appliedTorque = 0.0f;
                }
                else
                {
                    float angleErr = crankJc->currentAngle - followerJc->currentAngle;
                    float velErr = crankJc->currentVelocity - followerJc->currentVelocity;
                    followerJc->motorMode = JointMotorMode::Torque;
                    followerJc->appliedTorque = (crankJc->appliedTorque * 0.8f) + (angleErr * 150.0f) + (velErr * 8.0f);
                }
            }
        }

        if (fourBar.closureJoint == invalidEntity)
        {
            return;
        }

        auto* jointComp = scene.GetComponent<JointComponent>(fourBar.closureJoint);
        if (!jointComp)
        {
            return;
        }

        // Measure live distance between loop closure anchors
        glm::vec3 worldPoint1{ 0.0f };
        glm::vec3 worldPoint2{ 0.0f };

        if (fourBar.followerEntity != invalidEntity)
        {
            worldPoint1 = LinkFrame::GetWorld(scene, fourBar.followerEntity, fourBar.closureParentAnchor, joltContext).position;
        }

        if (fourBar.couplerEntity != invalidEntity)
        {
            worldPoint2 = LinkFrame::GetWorld(scene, fourBar.couplerEntity, fourBar.closureChildAnchor, joltContext).position;
        }

        fourBar.loopClosureErrorM = glm::length(worldPoint1 - worldPoint2);
    }

    void MechanismSystem::UpdateCoupling(CouplingComponent& coupling, double dt)
    {
        if (coupling.masterJoint == invalidEntity || coupling.slaveJoint == invalidEntity)
        {
            return;
        }

        auto* masterJointComp = scene.GetComponent<JointComponent>(coupling.masterJoint);
        auto* slaveJointComp = scene.GetComponent<JointComponent>(coupling.slaveJoint);
        if (!masterJointComp || !slaveJointComp)
        {
            return;
        }

        // If the slave joint has its own dedicated motorized ArmComponent (e.g., an independently
        // actuated coaxial wrist motor), do not fight the motor with a rigid coupling spring,
        // but still transfer coaxial bearing/viscous shear coupling when configured.
        bool slaveHasIndependentArm = false;
        auto armEntities = scene.Query<ArmComponent>();
        for (auto armEntity : armEntities)
        {
            auto* armComp = scene.GetComponent<ArmComponent>(armEntity);
            if (armComp && armComp->jointEntity == coupling.slaveJoint)
            {
                slaveHasIndependentArm = true;
                break;
            }
        }

        double omegaMaster = masterJointComp->currentVelocity;
        double omegaSlave = slaveJointComp->currentVelocity;
        if (slaveHasIndependentArm)
        {
            const double relOmega = omegaMaster - omegaSlave;
            double tauCoax = coupling.coaxialViscousCouplingNmsPerRad * relOmega;
            if (coupling.coaxialBearingDragNm > 1e-6 && std::abs(relOmega) > 1e-4)
            {
                tauCoax += (relOmega > 0.0 ? 1.0 : -1.0) * coupling.coaxialBearingDragNm;
            }
            if (std::abs(tauCoax) > 1e-7)
            {
                if (slaveJointComp->motorMode == JointMotorMode::Off)
                {
                    slaveJointComp->motorMode = JointMotorMode::Torque;
                    slaveJointComp->appliedTorque = 0.0f;
                }
                slaveJointComp->appliedTorque += static_cast<float>(tauCoax);
                if (masterJointComp->motorMode == JointMotorMode::Off)
                {
                    masterJointComp->motorMode = JointMotorMode::Torque;
                    masterJointComp->appliedTorque = 0.0f;
                }
                masterJointComp->appliedTorque -= static_cast<float>(tauCoax);
            }
            coupling.transmittedTorque = tauCoax;
            return;
        }

        if (masterJointComp->motorMode == JointMotorMode::Position &&
            slaveJointComp->motorMode == JointMotorMode::Position)
        {
            coupling.transmittedTorque = 0.0;
            return;
        }

        double thetaMaster = masterJointComp->hasPrevWrappedAngle
            ? masterJointComp->unwrappedAngle
            : masterJointComp->currentAngle;

        double thetaSlave = slaveJointComp->hasPrevWrappedAngle
            ? slaveJointComp->unwrappedAngle
            : slaveJointComp->currentAngle;

        double s = coupling.inverted ? -1.0 : 1.0;
        double targetThetaSlave = s * coupling.ratio * thetaMaster;
        double targetOmegaSlave = s * coupling.ratio * omegaMaster;

        double error = targetThetaSlave - thetaSlave;

        // Apply deadband play window for mechanical backlash
        double effectiveError = 0.0;
        double halfBacklash = 0.5 * std::max(0.0, coupling.backlashRad);

        if (std::abs(error) > halfBacklash)
        {
            effectiveError = (error > 0.0) ? (error - halfBacklash) : (error + halfBacklash);
        }

        auto computeJointAxisInertia = [&](const JointComponent* jc) -> double
        {
            if (!jc || jc->childEntity == invalidEntity)
            {
                return 0.01;
            }
            const auto* rb = scene.GetComponent<RigidBodyComponent>(jc->childEntity);
            if (!rb)
            {
                return 0.01;
            }

            if (joltContext && joltContext->IsInitialized() && !rb->bodyID.IsInvalid())
            {
                JPH::BodyLockRead lock(joltContext->GetPhysicsSystem().GetBodyLockInterface(), rb->bodyID);
                if (lock.Succeeded())
                {
                    const JPH::Body& body = lock.GetBody();
                    if (body.IsDynamic())
                    {
                        const JPH::MotionProperties* mp = body.GetMotionProperties();
                        const float invMass = mp->GetInverseMass();
                        const double mass = (invMass > 1e-9f) ? (1.0 / static_cast<double>(invMass)) : static_cast<double>(rb->mass);
                        const JPH::Vec3 invI = mp->GetInverseInertiaDiagonal();
                        const double ix = (invI.GetX() > 1e-9f) ? (1.0 / static_cast<double>(invI.GetX())) : 1e6;
                        const double iy = (invI.GetY() > 1e-9f) ? (1.0 / static_cast<double>(invI.GetY())) : 1e6;
                        const double iz = (invI.GetZ() > 1e-9f) ? (1.0 / static_cast<double>(invI.GetZ())) : 1e6;

                        JPH::Vec3 axisLocal(jc->childAxis.x, jc->childAxis.y, jc->childAxis.z);
                        JPH::Vec3 pivotLocal(jc->childAnchor.x, jc->childAnchor.y, jc->childAnchor.z);
                        if (jc->isCreated && jc->constraint && jc->type == Physics::Components::JointType::Hinge)
                        {
                            const auto* hinge = static_cast<const JPH::HingeConstraint*>(jc->constraint.GetPtr());
                            axisLocal = hinge->GetLocalSpaceHingeAxis2();
                            pivotLocal = hinge->GetLocalSpacePoint2();
                        }
                        if (axisLocal.LengthSq() > 1e-8f)
                        {
                            axisLocal = axisLocal.Normalized();
                        }
                        else
                        {
                            axisLocal = JPH::Vec3(0.0f, 1.0f, 0.0f);
                        }

                        const JPH::Vec3 axisPrincipal = mp->GetInertiaRotation().Conjugated() * axisLocal;
                        const double iCom =
                            axisPrincipal.GetX() * axisPrincipal.GetX() * ix +
                            axisPrincipal.GetY() * axisPrincipal.GetY() * iy +
                            axisPrincipal.GetZ() * axisPrincipal.GetZ() * iz;

                        const JPH::Vec3 dPerp = pivotLocal - axisLocal * pivotLocal.Dot(axisLocal);
                        const double iPivot = iCom + mass * static_cast<double>(dPerp.LengthSq());
                        return std::max(1e-6, iPivot);
                    }
                }
            }

            if (rb->hasCustomInertia)
            {
                glm::vec3 a = glm::length(jc->childAxis) > 1e-4f ? glm::normalize(jc->childAxis) : glm::vec3(0.0f, 1.0f, 0.0f);
                double iCom = static_cast<double>(glm::dot(a, rb->inertiaTensor * a));
                return std::max(1e-6, iCom);
            }
            return std::max(1e-6, static_cast<double>(rb->mass) * 0.005);
        };

        const double slaveInertia = computeJointAxisInertia(slaveJointComp);
        const double masterInertia = computeJointAxisInertia(masterJointComp);
        const double eff = std::clamp(coupling.efficiency, 0.1, 1.0);
        const double safeRatio = (std::abs(coupling.ratio) > 1e-6) ? coupling.ratio : 1.0;

        // Effective two-body reduced inertia seen across the coupling (treat position/velocity-held master as grounded)
        double invEffectiveInertia = 1.0 / slaveInertia;
        const bool masterRigidHeld =
            (masterJointComp->motorMode == JointMotorMode::Position ||
             masterJointComp->motorMode == JointMotorMode::Velocity);
        if (!masterRigidHeld)
        {
            invEffectiveInertia += (safeRatio * safeRatio) / (eff * masterInertia);
        }
        const double effectiveInertia = std::max(1e-6, 1.0 / invEffectiveInertia);

        // Critically damped coupling within discrete explicit torque stability limit (omega_n * dt <= 0.25)
        double maxOmegaN = 0.25 / dt;
        double targetOmegaN = std::min(35.0, maxOmegaN);
        double kStiff = std::min(coupling.couplingStiffness, effectiveInertia * targetOmegaN * targetOmegaN);
        double cDamp = std::min(coupling.couplingDamping, 2.0 * effectiveInertia * targetOmegaN);

        // Semi-implicit penalty torque formulation scaled by true reduced inertia
        double denominator = 1.0 + ((cDamp * dt) / effectiveInertia);
        double tauCouple = ((kStiff * effectiveError) + cDamp * (targetOmegaSlave - omegaSlave)) / denominator;

        // Clamp transmission torque to prevent physical explosion
        double maxTorqueClamp = 150.0; // N*m
        tauCouple = std::clamp(tauCouple, -maxTorqueClamp, maxTorqueClamp);

        // Deliver torque to slave joint
        if (slaveJointComp->motorMode == JointMotorMode::Off)
        {
            slaveJointComp->motorMode = JointMotorMode::Torque;
            slaveJointComp->appliedTorque = 0.0f;
        }
        slaveJointComp->appliedTorque += static_cast<float>(tauCouple);

        // Apply Newton's third law reaction torque to master joint with transmission efficiency
        // plus load-dependent friction and coaxial inter-shaft drag.
        const double loadLoss = coupling.loadTransferFrictionCoeff * std::abs(tauCouple);
        const double relOmega = omegaMaster - omegaSlave;
        const double coaxDrag = coupling.coaxialViscousCouplingNmsPerRad * relOmega +
            ((coupling.coaxialBearingDragNm > 1e-6 && std::abs(relOmega) > 1e-4)
                ? (relOmega > 0.0 ? 1.0 : -1.0) * coupling.coaxialBearingDragNm
                : 0.0);

        if (std::abs(loadLoss) > 1e-7 && std::abs(omegaSlave) > 1e-4)
        {
            slaveJointComp->appliedTorque -= static_cast<float>((omegaSlave > 0.0 ? 1.0 : -1.0) * loadLoss);
        }
        slaveJointComp->appliedTorque += static_cast<float>(coaxDrag);

        double tauReaction = -s * (1.0 / (safeRatio * eff)) * tauCouple - coaxDrag;

        if (!masterRigidHeld)
        {
            if (masterJointComp->motorMode == JointMotorMode::Off)
            {
                masterJointComp->motorMode = JointMotorMode::Torque;
                masterJointComp->appliedTorque = 0.0f;
            }
            masterJointComp->appliedTorque += static_cast<float>(tauReaction);
        }

        coupling.transmittedTorque = tauCouple;
    }
}
