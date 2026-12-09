/**
 * @file ElevatorSystem.cpp
 * @brief Implementation of linear elevator semi-implicit actuation, Coulomb stick projection, and rigging.
 */

#include "Robot/Mechanisms/Systems/ElevatorSystem.h"
#include "Physics/Components/JointComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"

#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Robot::Mechanisms::Systems
{
    using namespace Components;
    using Physics::Components::JointComponent;
    using Physics::Components::JointMotorMode;
    using Physics::Components::JointType;
    using Core::ECS::Core::invalidEntity;

    ElevatorSystem::ElevatorSystem(Core::ECS::Core::Scene& scene, Physics::JoltContext* jolt)
        : ISystem(scene),
        joltContext(jolt)
    {}

    ElevatorSystem::~ElevatorSystem()
    {}

    void ElevatorSystem::FixedUpdate(double dt)
    {
        SIM_PROFILE_SCOPE("ElevatorSystem::FixedUpdate");

        if (dt <= 1e-7)
        {
            return;
        }

        auto entities = scene.Query<ElevatorComponent>();
        for (auto entity : entities)
        {
            auto* elevator = scene.GetComponent<ElevatorComponent>(entity);
            if (elevator)
            {
                UpdateElevator(*elevator, dt);
            }
        }
    }

    void ElevatorSystem::UpdateElevator(ElevatorComponent& elevator, double dt)
    {
        if (elevator.stages.empty())
        {
            return;
        }

        // 1. Multi-Motor Scaling & Reflected Linear Mass Computation
        Actuation::DCMotorModel baseMotor = elevator.motorModel;
        Actuation::DCMotorModel motor(
            baseMotor.GetNominalVoltage(),
            baseMotor.GetStallTorque(),
            baseMotor.GetStallCurrent(),
            baseMotor.GetFreeSpeed(),
            baseMotor.GetFreeCurrent(),
            baseMotor.GetRotorInertia(),
            elevator.gearRatio,
            elevator.efficiency
        );
        motor = motor.WithMotorCount(elevator.motorCount);

        double rDrum = std::max(elevator.drumRadiusM, 1e-4);
        double gRatio = elevator.gearRatio;

        // m_reflected = N * J_rotor * (G / r_drum)^2
        elevator.reflectedLinearMassKg = motor.GetRotorInertia() * (gRatio / rDrum) * (gRatio / rDrum);

        // 2. Lumped Effective Mass and Gravity Load Determination
        double effectiveGravityLoadN = 0.0;

        if (elevator.riggingMode == ElevatorRiggingMode::Cascade)
        {
            // Cascade Rigging: M_eff = m_reflected + sum(k^2 * m_k), F_grav = sum(k * m_k * g)
            double effSum = 0.0;
            double gravSum = 0.0;
            for (size_t k = 0; k < elevator.stages.size(); ++k)
            {
                double multiplier = static_cast<double>(k + 1);
                effSum += multiplier * multiplier * elevator.stages[k].stageMassKg;
                gravSum += multiplier * elevator.stages[k].stageMassKg;
            }
            elevator.lumpedEffectiveMassKg = elevator.reflectedLinearMassKg + effSum;
            effectiveGravityLoadN = -gravSum * 9.80665;
        }
        else // SingleStage or Continuous
        {
            double stageMass = elevator.stages[0].stageMassKg;
            for (size_t k = 1; k < elevator.stages.size(); ++k)
            {
                stageMass += elevator.stages[k].stageMassKg;
            }
            elevator.lumpedEffectiveMassKg = elevator.reflectedLinearMassKg + stageMass;
            effectiveGravityLoadN = -stageMass * 9.80665;
        }

        if (elevator.effectiveMassOverrideKg > 0.0)
        {
            elevator.lumpedEffectiveMassKg = elevator.effectiveMassOverrideKg;
        }
        effectiveGravityLoadN *= std::max(0.0, elevator.gravityScale);

        elevator.lumpedEffectiveMassKg = std::max(elevator.lumpedEffectiveMassKg, 0.1);

        // 3. Read Current Kinematics of Primary Stage (Stage 1)
        auto* stage1Joint = scene.GetComponent<JointComponent>(elevator.stages[0].jointEntity);
        if (!stage1Joint)
        {
            return;
        }

        double x1 = stage1Joint->currentPosition;
        double v1 = stage1Joint->currentVelocity;
        elevator.stages[0].currentPositionM = x1;
        elevator.stages[0].currentVelocityMps = v1;

        // 3b. Servo Actuation Branch
        if (elevator.actuatorType == ActuatorType::Servo)
        {
            double G = std::max(elevator.gearRatio, 1e-4);
            double thetaServo = (x1 / rDrum) * G;
            double omegaServo = (v1 / rDrum) * G;
            double effInertia = std::max(elevator.lumpedEffectiveMassKg * (rDrum / G) * (rDrum / G), 0.0001);

            double tauServo = elevator.servoModel.CalculateTorque(thetaServo, omegaServo, effInertia, dt);
            elevator.statorCurrentA = elevator.servoModel.CalculateCurrent(omegaServo);

            double fServo = (tauServo * G * elevator.efficiency) / rDrum;
            double dLin = elevator.viscousDampingNspm;

            bool joltGravActive = true;
            if (elevator.stages[0].stageEntity != invalidEntity)
            {
                auto* stageRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(elevator.stages[0].stageEntity);
                if (stageRb && stageRb->gravityFactor == 0.0f)
                {
                    joltGravActive = false;
                }
            }

            double fDelivered = fServo + elevator.springPreloadForceN + (joltGravActive ? 0.0 : effectiveGravityLoadN) - (dLin * v1);
            elevator.appliedLinearForceN = fDelivered;

            stage1Joint->appliedForce = static_cast<float>(fDelivered);
            stage1Joint->targetVelocity = 0.0f;
            stage1Joint->motorMode = JointMotorMode::Torque;

            if (elevator.riggingMode == ElevatorRiggingMode::Cascade)
            {
                double a1 = (fDelivered + effectiveGravityLoadN) / elevator.lumpedEffectiveMassKg;
                double predV = v1 + a1 * dt;
                ProcessCascadeRigging(elevator, x1, v1, predV);
            }
            else if (elevator.riggingMode == ElevatorRiggingMode::Continuous)
            {
                ProcessContinuousRigging(elevator, fDelivered);
            }
            else
            {
                elevator.totalCarriageHeightM = x1;
                elevator.totalCarriageVelocityMps = v1;
            }

            return;
        }

        // 4. Commanded Force and Back-EMF Linear Damping
        double appliedV = elevator.commandedVoltage;
        auto affine = motor.CalculateAffineTorqueTerms(appliedV);
        affine = motor.ApplyStatorCurrentLimit(affine, v1 / rDrum, elevator.statorCurrentLimitA);

        // F_cmd = tau_cmd / r_drum
        double fCmd = affine.stallTorqueCommanded / rDrum;

        // D_lin = (k_t * k_e * G^2 * eta) / (R * r_drum^2) = D_rot / r_drum^2
        double dLin = elevator.brakeMode ? (affine.electricalDamping / (rDrum * rDrum)) : 0.0;
        double dTotal = dLin + elevator.viscousDampingNspm;

        // 5. Semi-Implicit Linear Actuation Force Formulation:
        // F^{t+dt} = (F_cmd + F_spring + F_grav - D_total * v1) / (1 + (D_total * dt) / M_eff) - F_grav
        bool joltGravActive = true;
        if (elevator.stages[0].stageEntity != invalidEntity)
        {
            auto* stageRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(elevator.stages[0].stageEntity);
            if (stageRb && stageRb->gravityFactor == 0.0f)
            {
                joltGravActive = false;
            }
        }
        double joltGravTerm = joltGravActive ? effectiveGravityLoadN : 0.0;

        double denominator = 1.0 + ((dTotal * dt) / elevator.lumpedEffectiveMassKg);
        double fNetConstant = fCmd + elevator.springPreloadForceN + effectiveGravityLoadN;
        double fSemiImplicit = (fNetConstant - (dTotal * v1)) / denominator - joltGravTerm;


        // 7. 1D Coulomb Friction & Static Stick Projection (Zero-Creep Holding)
        double fCoulomb = elevator.coulombFrictionN;
        double fHoldingExt = fSemiImplicit + joltGravTerm;
        double fDelivered = 0.0;
        bool isStickLocked = false;
        double dvCoulomb = (elevator.lumpedEffectiveMassKg > 1e-6) ? ((fCoulomb / elevator.lumpedEffectiveMassKg) * dt) : 0.0;
        double vCapture = std::max(1e-3, dvCoulomb);

        if (fCoulomb > 1e-6 && std::abs(appliedV) < 1e-3 && (elevator.isStickLocked || std::abs(v1) <= vCapture))
        {
            // Static stick regime: lock slider position with Coulomb holding force to prevent numerical creep
            if (std::abs(fNetConstant) <= fCoulomb)
            {
                if (!elevator.isStickLocked)
                {
                    elevator.isStickLocked = true;
                    elevator.lockedPositionM = x1;
                }

                fDelivered = -joltGravTerm;
                v1 = 0.0;
                stage1Joint->currentVelocity = 0.0f;
                stage1Joint->targetPosition = static_cast<float>(elevator.lockedPositionM);
                stage1Joint->targetVelocity = 0.0f;
                stage1Joint->motorMode = JointMotorMode::Position;
                stage1Joint->springFrequency = 100.0f; // Firm stiffness prevents drift
                stage1Joint->springDamping = 1.0f;
                stage1Joint->maxMotorForce = joltGravActive ? static_cast<float>(fCoulomb) : 50000.0f;
                stage1Joint->appliedForce = static_cast<float>(-joltGravTerm); // Counterbalance feedforward
                isStickLocked = true;
            }
            else
            {
                elevator.isStickLocked = false;
                // Breakaway: Coulomb friction opposes impending motion
                double sign = (fHoldingExt > 0.0) ? 1.0 : -1.0;
                fDelivered = fSemiImplicit - (fCoulomb * sign);
            }
        }
        else
        {
            elevator.isStickLocked = false;
            // Dynamic sliding: Coulomb friction opposes instantaneous velocity direction without reversing sign in one step
            double sign = (v1 > 1e-5) ? 1.0 : ((v1 < -1e-5) ? -1.0 : ((fHoldingExt > 0.0) ? 1.0 : -1.0));
            double maxArrestForce = (std::abs(v1) > 1e-5 && dt > 1e-9) ? ((std::abs(v1) * elevator.lumpedEffectiveMassKg) / dt) : fCoulomb;
            double fFriction = std::min(fCoulomb, maxArrestForce);
            fDelivered = fSemiImplicit - (fFriction * sign);
        }

        elevator.appliedLinearForceN = fDelivered;
        elevator.appliedVoltage = appliedV;

        // 8. Deliver Force to Stage 1 Slider Constraint (if not position-locked in static stick)
        if (!isStickLocked)
        {
            stage1Joint->appliedForce = static_cast<float>(fDelivered);
            stage1Joint->targetVelocity = 0.0f;
            stage1Joint->motorMode = JointMotorMode::Torque;
        }

        // 9. Rigging Dispatch
        if (elevator.riggingMode == ElevatorRiggingMode::Cascade)
        {
            double a1 = (fDelivered + effectiveGravityLoadN) / elevator.lumpedEffectiveMassKg;
            double predV = v1 + a1 * dt;
            ProcessCascadeRigging(elevator, x1, v1, predV);
        }
        else if (elevator.riggingMode == ElevatorRiggingMode::Continuous)
        {
            ProcessContinuousRigging(elevator, fDelivered);
        }
        else // SingleStage
        {
            elevator.totalCarriageHeightM = x1;
            elevator.totalCarriageVelocityMps = v1;
        }

        // 10. Electrical Telemetry Feedback
        double omegaDrum = v1 / rDrum;
        double rawCurrent = motor.CalculateCurrent(appliedV, omegaDrum);
        elevator.statorCurrentA = Actuation::DCMotorModel::ClampStatorCurrent(rawCurrent, elevator.statorCurrentLimitA);
    }

    void ElevatorSystem::ProcessCascadeRigging(ElevatorComponent& elevator, double x1, double v1, double predV)
    {
        // Cascade Rigging: each stage k relative to stage k-1 is locked to x1 with forward-predicted velocity
        for (size_t k = 1; k < elevator.stages.size(); ++k)
        {
            auto* stageJoint = scene.GetComponent<JointComponent>(elevator.stages[k].jointEntity);
            if (stageJoint)
            {
                // Lock pose to current stage 1 displacement and drive velocity to match Stage 1 forward step
                stageJoint->targetPosition = static_cast<float>(x1);
                stageJoint->targetVelocity = static_cast<float>(predV);
                stageJoint->motorMode = JointMotorMode::Position;
                stageJoint->springFrequency = 100.0f;
                stageJoint->springDamping = 1.0f;
                stageJoint->maxMotorForce = 50000.0f;
            }

            elevator.stages[k].currentPositionM = x1;
            elevator.stages[k].currentVelocityMps = v1;
        }

        double stageCount = static_cast<double>(elevator.stages.size());
        elevator.totalCarriageHeightM = stageCount * x1;
        elevator.totalCarriageVelocityMps = stageCount * v1;
    }

    void ElevatorSystem::ProcessContinuousRigging(ElevatorComponent& elevator, double netLinearForce)
    {
        double upwardTension = std::max(0.0, netLinearForce);
        double totalHeight = 0.0;
        double totalVel = 0.0;

        // In continuous rigging, cable tension acts sequentially on the lowest un-extended stage
        bool tensionConsumed = false;

        for (size_t k = 0; k < elevator.stages.size(); ++k)
        {
            auto* stageJoint = scene.GetComponent<JointComponent>(elevator.stages[k].jointEntity);
            if (!stageJoint)
            {
                continue;
            }

            double stagePos = stageJoint->currentPosition;
            double stageLimit = elevator.stages[k].maxTravelM;

            if (!tensionConsumed && (stageLimit <= 0.0 || stagePos < stageLimit - 0.005))
            {
                // This stage is actively lifting under cable tension
                stageJoint->appliedForce = static_cast<float>(upwardTension);
                stageJoint->targetVelocity = 0.0f;
                stageJoint->motorMode = JointMotorMode::Torque;
                tensionConsumed = true;
            }
            else if (!tensionConsumed)
            {
                // Stage is fully extended: continuous cable holds it firmly against top hard stop
                stageJoint->targetPosition = static_cast<float>(stageLimit);
                stageJoint->targetVelocity = 0.0f;
                stageJoint->motorMode = JointMotorMode::Position;
                stageJoint->springFrequency = 100.0f;
                stageJoint->springDamping = 1.0f;
                stageJoint->maxMotorForce = 50000.0f;
                stageJoint->appliedForce = 0.0f;
            }
            else
            {
                // Stage is waiting its turn: continuous cable holds it down firmly at bottom stop
                stageJoint->targetPosition = 0.0f;
                stageJoint->targetVelocity = 0.0f;
                stageJoint->motorMode = JointMotorMode::Position;
                stageJoint->springFrequency = 100.0f;
                stageJoint->springDamping = 1.0f;
                stageJoint->maxMotorForce = 50000.0f;
                stageJoint->appliedForce = 0.0f;
            }

            elevator.stages[k].currentPositionM = stagePos;
            elevator.stages[k].currentVelocityMps = stageJoint->currentVelocity;
            totalHeight += stagePos;
            totalVel += stageJoint->currentVelocity;
        }

        elevator.totalCarriageHeightM = totalHeight;
        elevator.totalCarriageVelocityMps = totalVel;
    }
}