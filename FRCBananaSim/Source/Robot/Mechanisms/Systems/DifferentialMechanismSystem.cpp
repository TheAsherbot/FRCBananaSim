/**
 * @file DifferentialMechanismSystem.cpp
 * @brief 2-DOF differential dynamics via the shared ODE plant model.
 * Plant state is the single source of truth for both axes; joint fields
 * mirror it for sensors/FK. No Jolt velocity motor drives a differential.
 */

#include "Robot/Mechanisms/Systems/DifferentialMechanismSystem.h"
#include "Physics/Components/JointComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Core/ECS/Core/Scene.h"

#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Robot::Mechanisms::Systems
{
    using namespace Components;
    using Physics::Components::JointComponent;
    using Physics::Components::RigidBodyComponent;
    using Core::ECS::Core::invalidEntity;

    DifferentialMechanismSystem::DifferentialMechanismSystem(Core::ECS::Core::Scene& scene)
        : ISystem(scene)
    {}

    DifferentialMechanismSystem::~DifferentialMechanismSystem() = default;

    void DifferentialMechanismSystem::ConfigureSymmetricBevel(DifferentialComponent& diff,
        double gearRatioPitch, double gearRatioRoll, bool invertRoll)
    {
        diff.differentialType = DifferentialType::SymmetricBevel;

        const double gp = std::max(1e-4, gearRatioPitch);
        const double gr = std::max(1e-4, gearRatioRoll);
        const double rollSign = invertRoll ? -1.0 : 1.0;

        // T_mq: [omega_mA, omega_mB]^T = T_mq * [dq_pitch, dq_roll]^T
        diff.t_mq[0][0] = gp;
        diff.t_mq[1][0] = rollSign * gr;
        diff.t_mq[0][1] = gp;
        diff.t_mq[1][1] = -rollSign * gr;

        diff.t_qm[0][0] = 0.5 / gp;
        diff.t_qm[1][0] = 0.5 / gp;
        diff.t_qm[0][1] = 0.5 * rollSign / gr;
        diff.t_qm[1][1] = -0.5 * rollSign / gr;

        RecalculateReflectedInertia(diff);
    }

    void DifferentialMechanismSystem::ConfigureCustomMatrix(DifferentialComponent& diff,
        const glm::dmat2& matrixMq)
    {
        diff.differentialType = DifferentialType::CustomMatrix;
        diff.t_mq = matrixMq;

        const double det = (diff.t_mq[0][0] * diff.t_mq[1][1]) - (diff.t_mq[0][1] * diff.t_mq[1][0]);
        if (std::abs(det) > 1e-9)
        {
            diff.t_qm = (1.0 / det) * glm::dmat2(
                diff.t_mq[1][1], -diff.t_mq[0][1],
                -diff.t_mq[1][0], diff.t_mq[0][0]);
        }
        else
        {
            diff.t_qm = glm::dmat2(1.0);
        }

        RecalculateReflectedInertia(diff);
    }

    void DifferentialMechanismSystem::RecalculateReflectedInertia(DifferentialComponent& diff)
    {
        const double jRotorA = diff.motorModelA.GetRotorInertia() * diff.motorCountA;
        const double jRotorB = diff.motorModelB.GetRotorInertia() * diff.motorCountB;
        const glm::dmat2 jRotorMat = glm::dmat2(jRotorA, 0.0, 0.0, jRotorB);

        // M_reflected = T_mq^T * J_rotor * T_mq
        diff.reflectedInertia = glm::transpose(diff.t_mq) * jRotorMat * diff.t_mq;
        diff.effectiveInertia = glm::dmat2(0.0);
    }

    void DifferentialMechanismSystem::FixedUpdate(double dt)
    {
        SIM_PROFILE_SCOPE("DifferentialMechanismSystem::FixedUpdate");

        if (dt <= 1e-7)
        {
            return;
        }

        if (!ownedEntities_.empty())
        {
            if (cacheDirty_)
            {
                cachedDiffs_.clear();
                for (auto e : ownedEntities_)
                {
                    if (scene.GetComponent<DifferentialComponent>(e))
                    {
                        cachedDiffs_.push_back(e);
                    }
                }
                cacheDirty_ = false;
            }
            for (auto e : cachedDiffs_)
            {
                if (auto* diff = scene.GetComponent<DifferentialComponent>(e))
                {
                    UpdateDifferential(*diff, dt);
                }
            }
            return;
        }

        scene.Each<DifferentialComponent>([&](Core::ECS::Core::Entity entity, DifferentialComponent& diff)
        {
            if (!IsEntityOwned(entity)) return;
            UpdateDifferential(diff, dt);
        });
    }

    void DifferentialMechanismSystem::UpdateDifferential(DifferentialComponent& diff, double dt)
    {
        SIM_PROFILE_SCOPE("DifferentialMechanismSystem::UpdateDifferential");

        auto* jointCompA = diff.jointEntityA != invalidEntity
            ? scene.GetComponent<JointComponent>(diff.jointEntityA) : nullptr;
        auto* jointCompB = diff.jointEntityB != invalidEntity
            ? scene.GetComponent<JointComponent>(diff.jointEntityB) : nullptr;

        if (!diff.plantStateInitialized)
        {
            diff.plantState.posARad = jointCompA ? jointCompA->currentAngle : diff.jointPositionsRad.x;
            diff.plantState.velARadps = jointCompA ? jointCompA->currentVelocity : diff.jointVelocitiesRadS.x;
            diff.plantState.posBRad = jointCompB ? jointCompB->currentAngle : diff.jointPositionsRad.y;
            diff.plantState.velBRadps = jointCompB ? jointCompB->currentVelocity : diff.jointVelocitiesRadS.y;
            diff.plantStateInitialized = true;
        }

        if (std::abs(diff.effectiveInertia[0][0]) < 1e-6)
        {
            RecalculateReflectedInertia(diff);
        }

        // Link inertia only: the plant adds reflected rotor inertia through
        // T_mq itself. customInertia overrides were effective (total)
        // values, so subtract the reflected diagonal back out.
        double linkInertiaA = 0.05;
        double linkInertiaB = 0.02;
        if (auto* rbA = scene.GetComponent<RigidBodyComponent>(diff.linkEntityA);
            rbA && rbA->mass > 0.0f)
        {
            linkInertiaA = std::max(0.01, static_cast<double>(rbA->mass) * 0.03);
        }
        if (auto* rbB = scene.GetComponent<RigidBodyComponent>(diff.linkEntityB);
            rbB && rbB->mass > 0.0f)
        {
            linkInertiaB = std::max(0.005, static_cast<double>(rbB->mass) * 0.02);
        }
        if (diff.customInertiaA > 1e-5)
        {
            linkInertiaA = std::max(1e-4, diff.customInertiaA - diff.reflectedInertia[0][0]);
        }
        if (diff.customInertiaB > 1e-5)
        {
            linkInertiaB = std::max(1e-4, diff.customInertiaB - diff.reflectedInertia[1][1]);
        }
        diff.effectiveInertia = diff.reflectedInertia;
        diff.effectiveInertia[0][0] += linkInertiaA;
        diff.effectiveInertia[1][1] += linkInertiaB;

        Model::DifferentialPlantParams params;
        params.motorA = diff.motorModelA;
        params.motorB = diff.motorModelB;
        params.motorCountA = diff.motorCountA;
        params.motorCountB = diff.motorCountB;
        params.efficiency = diff.efficiency;
        params.useCustomMatrix = true;
        params.tMq00 = diff.t_mq[0][0];
        params.tMq01 = diff.t_mq[1][0];
        params.tMq10 = diff.t_mq[0][1];
        params.tMq11 = diff.t_mq[1][1];
        params.inertiaAKgM2 = linkInertiaA;
        params.inertiaBKgM2 = linkInertiaB;
        params.coulombFrictionANm = diff.coulombFrictionNm.x;
        params.coulombFrictionBNm = diff.coulombFrictionNm.y;
        params.viscousDampingANms = std::max(0.01, diff.viscousDampingNms.x);
        params.viscousDampingBNms = std::max(0.01, diff.viscousDampingNms.y);
        params.crossAxisFrictionCoupling = diff.crossAxisFrictionCoupling;
        params.crossAxisViscousDragNmsPerRad = diff.crossAxisViscousDragNmsPerRad;
        params.meshEfficiencyLoss = diff.meshEfficiencyLoss;
        params.statorCurrentLimitA = diff.statorCurrentLimitA;
        params.statorCurrentLimitB = diff.statorCurrentLimitB;
        if (jointCompA && jointCompA->hasLimits)
        {
            params.minAngleARad = jointCompA->minLimit;
            params.maxAngleARad = jointCompA->maxLimit;
        }
        if (jointCompB && jointCompB->hasLimits)
        {
            params.minAngleBRad = jointCompB->minLimit;
            params.maxAngleBRad = jointCompB->maxLimit;
        }

        Control::MotorCommand cmdA;
        Control::MotorCommand cmdB;
        double externalTorqueA = 0.0;
        double externalTorqueB = 0.0;

        if (diff.actuatorType == ActuatorType::Servo)
        {
            const glm::dvec2 jointPos = { diff.plantState.posARad, diff.plantState.posBRad };
            const glm::dvec2 jointVel = { diff.plantState.velARadps, diff.plantState.velBRadps };
            const glm::dvec2 motorPos = diff.t_mq * jointPos;
            const glm::dvec2 motorVel = diff.t_mq * jointVel;
            const double tauMotorA = diff.servoModelA.CalculateTorque(
                motorPos.x, motorVel.x, diff.effectiveInertia[0][0], dt);
            const double tauMotorB = diff.servoModelB.CalculateTorque(
                motorPos.y, motorVel.y, diff.effectiveInertia[1][1], dt);
            diff.motorStatorCurrentsA.x = diff.servoModelA.CalculateCurrent(motorVel.x);
            diff.motorStatorCurrentsA.y = diff.servoModelB.CalculateCurrent(motorVel.y);
            const glm::dvec2 tauJoint = glm::transpose(diff.t_mq) * glm::dvec2(tauMotorA, tauMotorB);
            externalTorqueA = tauJoint.x;
            externalTorqueB = tauJoint.y;
            cmdA.mode = Control::MotorControlMode::Disabled;
            cmdA.neutralMode = Control::NeutralMode::Coast;
            cmdA.statorCurrentLimit = diff.statorCurrentLimitA;
            cmdB.mode = Control::MotorControlMode::Disabled;
            cmdB.neutralMode = Control::NeutralMode::Coast;
            cmdB.statorCurrentLimit = diff.statorCurrentLimitB;
        }
        else
        {
            cmdA.mode = (std::abs(diff.commandedVoltageA) > 1e-6 || diff.brakeModeA)
                ? Control::MotorControlMode::Voltage : Control::MotorControlMode::Disabled;
            cmdA.demand = diff.commandedVoltageA;
            cmdA.neutralMode = diff.brakeModeA ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
            cmdA.statorCurrentLimit = diff.statorCurrentLimitA;
            cmdB.mode = (std::abs(diff.commandedVoltageB) > 1e-6 || diff.brakeModeB)
                ? Control::MotorControlMode::Voltage : Control::MotorControlMode::Disabled;
            cmdB.demand = diff.commandedVoltageB;
            cmdB.neutralMode = diff.brakeModeB ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
            cmdB.statorCurrentLimit = diff.statorCurrentLimitB;
        }

        const glm::dvec2 prevVel = { diff.plantState.velARadps, diff.plantState.velBRadps };
        Model::DifferentialPlantModel::Step(
            params, diff.plantState, cmdA, cmdB,
            std::max({ 12.6, std::abs(diff.commandedVoltageA), std::abs(diff.commandedVoltageB) }),
            dt, externalTorqueA, externalTorqueB);

        diff.jointPositionsRad = { diff.plantState.posARad, diff.plantState.posBRad };
        diff.jointVelocitiesRadS = { diff.plantState.velARadps, diff.plantState.velBRadps };
        diff.motorRotorAnglesRad = diff.t_mq * diff.jointPositionsRad;
        diff.motorRotorSpeedsRadS = diff.t_mq * diff.jointVelocitiesRadS;
        diff.deliveredJointTorquesNm =
            (diff.effectiveInertia * (diff.jointVelocitiesRadS - prevVel)) / dt;
        if (diff.actuatorType != ActuatorType::Servo)
        {
            diff.motorStatorCurrentsA.x = diff.plantState.currentAA;
            diff.motorStatorCurrentsA.y = diff.plantState.currentBA;
        }

        if (jointCompA)
        {
            jointCompA->SetState(diff.plantState.posARad, diff.plantState.velARadps);
        }
        if (jointCompB)
        {
            jointCompB->SetState(diff.plantState.posBRad, diff.plantState.velBRadps);
        }
    }
}
