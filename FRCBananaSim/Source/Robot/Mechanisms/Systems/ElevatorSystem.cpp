/**
 * @file ElevatorSystem.cpp
 * @brief Elevator dynamics via the shared ODE plant model and rigging
 * distribution from plant state. No Jolt slider drives a stage.
 */

#include "Robot/Mechanisms/Systems/ElevatorSystem.h"
#include "Physics/Components/JointComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"

#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Robot::Mechanisms::Systems
{
    using namespace Components;
    using Physics::Components::JointComponent;
    using Core::ECS::Core::invalidEntity;

    ElevatorSystem::ElevatorSystem(Core::ECS::Core::Scene& scene)
        : ISystem(scene)
    {}

    ElevatorSystem::~ElevatorSystem() = default;

    void ElevatorSystem::FixedUpdate(double dt)
    {
        SIM_PROFILE_SCOPE("ElevatorSystem::FixedUpdate");

        if (dt <= 1e-7)
        {
            return;
        }

        if (!ownedEntities_.empty())
        {
            if (cacheDirty_)
            {
                cachedElevators_.clear();
                for (auto e : ownedEntities_)
                {
                    if (scene.GetComponent<ElevatorComponent>(e))
                    {
                        cachedElevators_.push_back(e);
                    }
                }
                cacheDirty_ = false;
            }
            for (auto e : cachedElevators_)
            {
                if (auto* elevator = scene.GetComponent<ElevatorComponent>(e))
                {
                    UpdateElevator(*elevator, dt);
                }
            }
            return;
        }

        scene.Each<ElevatorComponent>([&](Core::ECS::Core::Entity entity, ElevatorComponent& elevator)
        {
            if (!IsEntityOwned(entity)) return;
            UpdateElevator(elevator, dt);
        });
    }

    void ElevatorSystem::UpdateElevator(ElevatorComponent& elevator, double dt)
    {
        if (elevator.stages.empty())
        {
            return;
        }

        const double rDrum = std::max(elevator.drumRadiusM, 1e-4);
        const double gRatio = elevator.gearRatio;
        elevator.reflectedLinearMassKg =
            elevator.motorModel.GetRotorInertia() * elevator.motorCount *
            (gRatio / rDrum) * (gRatio / rDrum);

        // Effective mass / gravity mass in the plant coordinate.
        // Cascade plant coordinate is stage-1 displacement x1 (stage k sits
        // at k*x1 relative to base): M = sum(k^2 m_k), gravity sum(k m_k).
        // Single/continuous plant coordinate is total carriage height.
        double gravityMassKg = 0.0;
        if (elevator.riggingMode == ElevatorRiggingMode::Cascade)
        {
            double effSum = 0.0;
            for (size_t k = 0; k < elevator.stages.size(); ++k)
            {
                const double multiplier = static_cast<double>(k + 1);
                effSum += multiplier * multiplier * elevator.stages[k].stageMassKg;
                gravityMassKg += multiplier * elevator.stages[k].stageMassKg;
            }
            elevator.lumpedEffectiveMassKg = elevator.reflectedLinearMassKg + effSum;
        }
        else
        {
            double stageMass = 0.0;
            for (const auto& stage : elevator.stages)
            {
                stageMass += stage.stageMassKg;
            }
            elevator.lumpedEffectiveMassKg = elevator.reflectedLinearMassKg + stageMass;
            gravityMassKg = stageMass;
        }
        if (elevator.effectiveMassOverrideKg > 0.0)
        {
            elevator.lumpedEffectiveMassKg = elevator.effectiveMassOverrideKg;
        }
        elevator.lumpedEffectiveMassKg = std::max(elevator.lumpedEffectiveMassKg, 0.1);

        if (!elevator.plantStateInitialized)
        {
            double x0 = 0.0;
            double v0 = 0.0;
            if (auto* stage1Joint = scene.GetComponent<JointComponent>(elevator.stages[0].jointEntity))
            {
                x0 = stage1Joint->currentPosition;
                v0 = stage1Joint->currentVelocity;
            }
            if (elevator.riggingMode != ElevatorRiggingMode::Cascade)
            {
                // Plant coordinate is total carriage height. Prefer an
                // explicitly seeded total; otherwise derive it from the
                // per-stage positions (single stage: stage 0; continuous:
                // sum of stage displacements) so a carriage spawned at
                // height does not snap to the lower stop on first step.
                double stageSum = 0.0;
                double stageVel = 0.0;
                for (const auto& stage : elevator.stages)
                {
                    stageSum += stage.currentPositionM;
                    stageVel += stage.currentVelocityMps;
                }
                x0 = elevator.totalCarriageHeightM != 0.0
                    ? elevator.totalCarriageHeightM : stageSum;
                v0 = elevator.totalCarriageVelocityMps != 0.0
                    ? elevator.totalCarriageVelocityMps : stageVel;
            }
            elevator.plantState.positionM = x0;
            elevator.plantState.velocityMps = v0;
            elevator.plantStateInitialized = true;
        }

        Model::ElevatorPlantParams params;
        params.motor = elevator.motorModel;
        params.gearRatio = elevator.gearRatio;
        params.efficiency = elevator.efficiency;
        params.motorCount = elevator.motorCount;
        params.drumRadiusM = rDrum;
        params.effectiveMassKg = elevator.lumpedEffectiveMassKg;
        params.gravityMassKg = gravityMassKg;
        params.gravityScale = std::max(0.0, elevator.gravityScale);
        params.staticFrictionN = elevator.coulombFrictionN;
        params.viscousDampingNspm = elevator.viscousDampingNspm;
        params.springPreloadForceN = elevator.springPreloadForceN;
        params.statorCurrentLimitA = elevator.statorCurrentLimitA;
        if (elevator.riggingMode == ElevatorRiggingMode::Cascade)
        {
            const double stageCount = static_cast<double>(elevator.stages.size());
            params.minPositionM = elevator.minHeightM / stageCount;
            params.maxPositionM = elevator.maxHeightM / stageCount;
        }
        else
        {
            params.minPositionM = elevator.minHeightM;
            params.maxPositionM = elevator.maxHeightM;
        }

        Control::MotorCommand cmd;
        double externalForceN = 0.0;
        if (elevator.actuatorType == ActuatorType::Servo)
        {
            const double x = elevator.plantState.positionM;
            const double v = elevator.plantState.velocityMps;
            const double thetaServo = (x / rDrum) * gRatio;
            const double omegaServo = (v / rDrum) * gRatio;
            const double effInertia = std::max(
                elevator.lumpedEffectiveMassKg * (rDrum / gRatio) * (rDrum / gRatio), 0.0001);
            const double tauServo = elevator.servoModel.CalculateTorque(
                thetaServo, omegaServo, effInertia, dt);
            elevator.statorCurrentA = elevator.servoModel.CalculateCurrent(omegaServo);
            externalForceN = (tauServo * gRatio * elevator.efficiency) / rDrum;
            cmd.mode = Control::MotorControlMode::Disabled;
            cmd.neutralMode = Control::NeutralMode::Coast;
            cmd.statorCurrentLimit = elevator.statorCurrentLimitA;
            Model::ElevatorPlantModel::Step(params, elevator.plantState, cmd, 12.6, dt, externalForceN);
            elevator.appliedLinearForceN = externalForceN;
            elevator.appliedVoltage = 0.0;
        }
        else
        {
            const double appliedV = elevator.commandedVoltage;
            cmd.mode = (std::abs(appliedV) > 1e-6 || elevator.brakeMode)
                ? Control::MotorControlMode::Voltage
                : Control::MotorControlMode::Disabled;
            cmd.demand = appliedV;
            cmd.neutralMode = elevator.brakeMode ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
            cmd.statorCurrentLimit = elevator.statorCurrentLimitA;
            Model::ElevatorPlantModel::Step(
                params, elevator.plantState, cmd, std::max(12.6, std::abs(appliedV)), dt);
            elevator.appliedLinearForceN = elevator.plantState.appliedForceN;
            elevator.appliedVoltage = appliedV;
            elevator.statorCurrentA = elevator.plantState.statorCurrentA;
        }

        elevator.isStickLocked = elevator.plantState.isStickLocked;
        if (elevator.isStickLocked)
        {
            elevator.lockedPositionM = elevator.plantState.positionM;
        }

        // Distribute plant state to stages and mirror into joint state for
        // sensors/FK. Stage joint coordinate is displacement relative to
        // the parent stage.
        const double x = elevator.plantState.positionM;
        const double v = elevator.plantState.velocityMps;
        if (elevator.riggingMode == ElevatorRiggingMode::Cascade)
        {
            for (auto& stage : elevator.stages)
            {
                stage.currentPositionM = x;
                stage.currentVelocityMps = v;
                if (auto* joint = scene.GetComponent<JointComponent>(stage.jointEntity))
                {
                    joint->SetState(x, v);
                }
            }
            const double stageCount = static_cast<double>(elevator.stages.size());
            elevator.totalCarriageHeightM = stageCount * x;
            elevator.totalCarriageVelocityMps = stageCount * v;
        }
        else if (elevator.riggingMode == ElevatorRiggingMode::Continuous)
        {
            // Stages lift sequentially: lowest un-extended stage takes the
            // remaining travel until it reaches its limit.
            double remaining = x;
            double totalVel = 0.0;
            bool movingStageFound = false;
            for (auto& stage : elevator.stages)
            {
                const double limit = stage.maxTravelM > 0.0
                    ? stage.maxTravelM
                    : elevator.maxHeightM;
                const double stagePos = std::clamp(remaining, 0.0, limit);
                const bool isMovingStage = !movingStageFound &&
                    remaining > 0.0 && remaining < limit;
                stage.currentPositionM = stagePos;
                stage.currentVelocityMps = isMovingStage ? v : 0.0;
                if (isMovingStage)
                {
                    movingStageFound = true;
                    totalVel = v;
                }
                if (auto* joint = scene.GetComponent<JointComponent>(stage.jointEntity))
                {
                    joint->SetState(stagePos, stage.currentVelocityMps);
                }
                remaining -= stagePos;
            }
            elevator.totalCarriageHeightM = x;
            elevator.totalCarriageVelocityMps = totalVel;
        }
        else
        {
            auto& stage = elevator.stages[0];
            stage.currentPositionM = x;
            stage.currentVelocityMps = v;
            if (auto* joint = scene.GetComponent<JointComponent>(stage.jointEntity))
            {
                joint->SetState(x, v);
            }
            elevator.totalCarriageHeightM = x;
            elevator.totalCarriageVelocityMps = v;
        }
    }
}
