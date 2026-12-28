/**
 * @file FlywheelSystem.cpp
 * @brief Implementation of 1D semi-implicit flywheel integration, Newton's third law recoil, and visual sync.
 */

#include "Robot/Mechanisms/Systems/FlywheelSystem.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/Mechanisms/Model/MechanismPlantModels.h"
#include "Robot/LinkFrame.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Components/HierarchyComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Core/ECS/Core/Scene.h"

#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Robot::Mechanisms::Systems
{
    using namespace Components;
    using Physics::Components::RigidBodyComponent;
    using Physics::Components::ColliderComponent;
    using Core::ECS::Components::TransformComponent;
    using Core::ECS::Components::WorldTransformComponent;
    using Core::ECS::Components::HierarchyComponent;
    using Core::ECS::Core::invalidEntity;

    FlywheelSystem::FlywheelSystem(Core::ECS::Core::Scene& scene, Physics::JoltContext* jolt)
        : ISystem(scene),
        joltContext(jolt)
    {}

    FlywheelSystem::~FlywheelSystem()
    {}

    void FlywheelSystem::RefreshFlywheelCacheIfNeeded()
    {
        const std::size_t count = scene.GetComponentCount<FlywheelComponent>();
        if (!flywheelCacheDirty && count == cachedFlywheelCount)
        {
            return;
        }
        cachedFlywheelCount = count;
        ownedFlywheels.clear();
        if (!ownedEntities_.empty())
        {
            for (Core::ECS::Core::Entity entity : ownedEntities_)
            {
                if (scene.GetComponent<FlywheelComponent>(entity))
                {
                    ownedFlywheels.push_back(entity);
                }
            }
        }
        else
        {
            scene.Each<FlywheelComponent>([&](Core::ECS::Core::Entity entity, FlywheelComponent&)
            {
                if (IsEntityOwned(entity))
                {
                    ownedFlywheels.push_back(entity);
                }
            });
        }
        flywheelCacheDirty = false;
    }

    void FlywheelSystem::FixedUpdate(double dt)
    {
        FixedUpdate(dt, true, true);
    }

    void FlywheelSystem::FixedUpdate(double dt, bool syncVisual, bool applyRecoilToJolt)
    {
        SIM_PROFILE_SCOPE("FlywheelSystem::FixedUpdate");

        if (dt <= 1e-7)
        {
            return;
        }

        RefreshFlywheelCacheIfNeeded();

        for (Core::ECS::Core::Entity entity : ownedFlywheels)
        {
            if (auto* flywheel = scene.GetComponent<FlywheelComponent>(entity))
            {
                UpdateFlywheel(*flywheel, dt, syncVisual, applyRecoilToJolt);
            }
        }
    }

    void FlywheelSystem::RenderUpdate()
    {
        SIM_PROFILE_SCOPE("FlywheelSystem::RenderUpdate");

        scene.Each<FlywheelComponent>([&](Core::ECS::Core::Entity entity, FlywheelComponent& flywheel)
        {
            if (!IsEntityOwned(entity) || flywheel.visualEntity == invalidEntity)
            {
                return;
            }

            // Rotate visual mesh about spin axis by accumulated angular position and apply radial centrifugal expansion
            glm::vec3 axis = glm::normalize(flywheel.spinAxis);
            glm::quat spinQuat = glm::angleAxis(static_cast<float>(flywheel.angularPositionRad), axis);

            auto computeExpandedScale = [&](const glm::vec3& baseScale) -> glm::vec3
            {
                if (flywheel.maxDiameterExpansionM <= 1e-6) return baseScale;
                const double baseR = (flywheel.rollerRadiusM > 1e-4) ? flywheel.rollerRadiusM : 0.0508;
                const double effR = RollerComponent::ComputeEffectiveRadiusM(
                    baseR, flywheel.maxDiameterExpansionM, flywheel.expansionRefRpm, flywheel.angularVelocityRadPerSec);
                const float radialScale = static_cast<float>(effR / baseR);
                const glm::vec3 radMask(
                    std::clamp(1.0f - axis.x * axis.x, 0.0f, 1.0f),
                    std::clamp(1.0f - axis.y * axis.y, 0.0f, 1.0f),
                    std::clamp(1.0f - axis.z * axis.z, 0.0f, 1.0f));
                return baseScale * (glm::vec3(1.0f) + (radialScale - 1.0f) * radMask);
            };

            if (flywheel.parentEntity != invalidEntity)
            {
                auto linkPose = LinkFrame::GetWorld(scene, flywheel.parentEntity, joltContext);
                glm::vec3 worldPos = linkPose.position + (linkPose.rotation * flywheel.visualLocalOffset);
                glm::quat worldRot = glm::normalize(linkPose.rotation * spinQuat);

                glm::vec3 targetScale(1.0f);
                auto* t = scene.GetComponent<TransformComponent>(flywheel.visualEntity);
                if (t)
                {
                    if (!flywheel.hasVisualBaseScale)
                    {
                        flywheel.visualBaseScale = t->scale;
                        flywheel.hasVisualBaseScale = true;
                    }
                    targetScale = computeExpandedScale(flywheel.visualBaseScale);
                    t->position = worldPos;
                    t->rotation = worldRot;
                    t->scale = targetScale;
                }

                    auto* wt = scene.GetComponent<WorldTransformComponent>(flywheel.visualEntity);
                    if (wt)
                    {
                        wt->worldPosition = worldPos;
                        wt->worldRotation = worldRot;
                        if (t) wt->worldScale = targetScale;
                    }

                    auto* h = scene.GetComponent<HierarchyComponent>(flywheel.visualEntity);
                    if (h)
                    {
                        for (auto child : h->children)
                        {
                            auto* ct = scene.GetComponent<TransformComponent>(child);
                            auto* cwt = scene.GetComponent<WorldTransformComponent>(child);
                            if (ct && cwt)
                            {
                                cwt->worldPosition = worldPos + (worldRot * (targetScale * ct->position));
                                cwt->worldRotation = glm::normalize(worldRot * ct->rotation);
                                cwt->worldScale = targetScale * ct->scale;
                            }
                        }
                    }
            }
            else
            {
                auto* t = scene.GetComponent<TransformComponent>(flywheel.visualEntity);
                glm::vec3 targetScale(1.0f);
                if (t)
                {
                    if (!flywheel.hasVisualBaseScale)
                    {
                        flywheel.visualBaseScale = t->scale;
                        flywheel.hasVisualBaseScale = true;
                    }
                    targetScale = computeExpandedScale(flywheel.visualBaseScale);
                    t->rotation = spinQuat;
                    t->scale = targetScale;
                }

                auto* wt = scene.GetComponent<WorldTransformComponent>(flywheel.visualEntity);
                if (wt)
                {
                    wt->worldRotation = spinQuat;
                    if (t) wt->worldScale = targetScale;
                }
            }
        });
    }

    void FlywheelSystem::UpdateFlywheel(FlywheelComponent& flywheel, double dt, bool syncVisual, bool applyRecoilToJolt)
    {
        Model::FlywheelPlantParams params;
        params.motor = flywheel.motorModel;
        params.gearRatio = flywheel.gearRatio;
        params.efficiency = flywheel.efficiency;
        params.motorCount = flywheel.motorCount;
        params.flywheelInertiaKgm2 = flywheel.flywheelInertiaKgm2;
        params.rollerInertiaKgm2 = flywheel.rollerInertiaKgm2;
        params.rollerRatio = flywheel.rollerRatio;
        params.coulombFrictionNm = flywheel.coulombFrictionNm;
        params.viscousDampingNms = flywheel.viscousDampingNms;
        params.statorCurrentLimitA = flywheel.statorCurrentLimitA;

        Model::FlywheelPlantState st;
        st.angularPositionRad = flywheel.angularPositionRad;
        st.angularVelocityRadps = flywheel.angularVelocityRadPerSec;

        Control::MotorCommand cmd;
        cmd.mode = (std::abs(flywheel.commandedVoltage) > 1e-6 || !flywheel.brakeMode)
            ? (std::abs(flywheel.commandedVoltage) > 1e-6 ? Control::MotorControlMode::Voltage : Control::MotorControlMode::Disabled)
            : Control::MotorControlMode::Voltage;
        cmd.demand = flywheel.commandedVoltage;
        cmd.neutralMode = flywheel.brakeMode ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
        cmd.statorCurrentLimit = flywheel.statorCurrentLimitA;

        const double initialOmega = flywheel.angularVelocityRadPerSec;
        Model::FlywheelPlantModel::Step(
            params, st, cmd, std::max(12.6, std::abs(flywheel.commandedVoltage)), dt, flywheel.externalLoadTorqueNm);

        flywheel.reflectedRotorInertiaKgm2 =
            flywheel.motorModel.GetRotorInertia() * flywheel.motorCount * flywheel.gearRatio * flywheel.gearRatio;
        flywheel.totalRotationalInertiaKgm2 = st.totalInertiaKgm2;

        // 5. State & Telemetry Updates
        flywheel.angularVelocityRadPerSec = st.angularVelocityRadps;
        constexpr double radPerSecToRpm = 60.0 / (2.0 * 3.14159265358979323846);
        flywheel.angularVelocityRpm = st.angularVelocityRadps * radPerSecToRpm;
        flywheel.angularPositionRad = st.angularPositionRad;
        flywheel.appliedVoltage = flywheel.commandedVoltage;
        flywheel.motorTorqueNm = st.deliveredTorqueNm;
        flywheel.statorCurrentA = st.statorCurrentA;

        // 6. Newton's Third Law Recoil Torque Applied to Parent Rigid Body
        // Accumulate across 1 kHz substeps and apply average torque once per 200 Hz Jolt step
        // so the parent body receives 1x physical impulse instead of 5x (Jolt clears torque at 200 Hz).
        const double deltaOmega = st.angularVelocityRadps - initialOmega;
        const double accelTorque = st.totalInertiaKgm2 * (deltaOmega / dt);
        const double recoilTorque = -accelTorque;
        flywheel.recoilTorqueNm = recoilTorque;
        flywheel.pendingRecoilImpulseNmS += recoilTorque * dt;
        flywheel.pendingRecoilDtS += dt;

        const bool joltReady = (joltContext && joltContext->IsInitialized());
        if (applyRecoilToJolt)
        {
            const double joltRecoilTorqueNm = (flywheel.pendingRecoilDtS > 1e-9)
                ? (flywheel.pendingRecoilImpulseNmS / flywheel.pendingRecoilDtS)
                : recoilTorque;
            flywheel.pendingRecoilImpulseNmS = 0.0;
            flywheel.pendingRecoilDtS = 0.0;

            if (flywheel.parentEntity != invalidEntity && joltReady && std::abs(joltRecoilTorqueNm) > 1e-4)
            {
                auto* parentRb = scene.GetComponent<RigidBodyComponent>(flywheel.parentEntity);
                if (parentRb && !parentRb->bodyID.IsInvalid() &&
                    parentRb->motionType == Physics::Components::BodyMotionType::Dynamic)
                {
                    JPH::BodyInterface& bi = joltContext->GetPhysicsSystem().GetBodyInterfaceNoLock();
                    if (bi.IsAdded(parentRb->bodyID))
                    {
                        JPH::RMat44 com = bi.GetCenterOfMassTransform(parentRb->bodyID);

                        // Transform spin axis from parent local space to world space
                        glm::vec3 localAxis = glm::normalize(flywheel.spinAxis);
                        JPH::Vec3 worldAxis = com.Multiply3x3(JPH::Vec3(localAxis.x, localAxis.y, localAxis.z)).Normalized();
                        JPH::Vec3 recoilTorqueVec = worldAxis * static_cast<float>(joltRecoilTorqueNm);

                        bi.AddTorque(parentRb->bodyID, recoilTorqueVec);
                        bi.ActivateBody(parentRb->bodyID);
                    }
                }
            }
        }

        // 7. Synchronize Visual Link Pose with Parent Body (only needed at 200 Hz before Jolt step)
        if (syncVisual && flywheel.visualEntity != invalidEntity && flywheel.parentEntity != invalidEntity)
        {
            glm::vec3 parentPos(0.0f);
            glm::quat parentRot(1.0f, 0.0f, 0.0f, 0.0f);
            auto* parentRb = scene.GetComponent<RigidBodyComponent>(flywheel.parentEntity);
            const bool ecsIsTruth = !parentRb ||
                parentRb->motionType == Physics::Components::BodyMotionType::Kinematic ||
                parentRb->motionType == Physics::Components::BodyMotionType::Static;

            if (!ecsIsTruth && parentRb && !parentRb->bodyID.IsInvalid() && joltReady)
            {
                const JPH::BodyInterface& bi = joltContext->GetPhysicsSystem().GetBodyInterfaceNoLock();
                if (bi.IsAdded(parentRb->bodyID))
                {
                    JPH::RVec3 jp = bi.GetPosition(parentRb->bodyID);
                    JPH::Quat jq = bi.GetRotation(parentRb->bodyID);
                    parentPos = glm::vec3(static_cast<float>(jp.GetX()), static_cast<float>(jp.GetY()), static_cast<float>(jp.GetZ()));
                    parentRot = glm::quat(jq.GetW(), jq.GetX(), jq.GetY(), jq.GetZ());
                }
            }
            else if (auto* wt = scene.GetComponent<WorldTransformComponent>(flywheel.parentEntity))
            {
                parentPos = wt->worldPosition;
                parentRot = wt->worldRotation;
            }
            else if (auto* pt = scene.GetComponent<TransformComponent>(flywheel.parentEntity))
            {
                parentPos = pt->position;
                parentRot = pt->rotation;
            }

            {
                glm::vec3 axis = glm::normalize(flywheel.spinAxis);
                glm::quat spinQuat = glm::angleAxis(static_cast<float>(flywheel.angularPositionRad), axis);
                glm::vec3 worldPos = parentPos + (parentRot * flywheel.visualLocalOffset);
                glm::quat worldRot = glm::normalize(parentRot * spinQuat);

                auto* t = scene.GetComponent<TransformComponent>(flywheel.visualEntity);
                if (t)
                {
                    t->position = worldPos;
                    t->rotation = worldRot;
                }

                auto* wt = scene.GetComponent<WorldTransformComponent>(flywheel.visualEntity);
                if (wt)
                {
                    wt->worldPosition = worldPos;
                    wt->worldRotation = worldRot;
                }

                if (joltReady)
                {
                    auto* visRb = scene.GetComponent<RigidBodyComponent>(flywheel.visualEntity);
                    if (visRb && !visRb->bodyID.IsInvalid())
                    {
                        JPH::BodyInterface& bi = joltContext->GetPhysicsSystem().GetBodyInterfaceNoLock();
                        bi.SetPositionAndRotation(
                            visRb->bodyID,
                            JPH::RVec3(worldPos.x, worldPos.y, worldPos.z),
                            JPH::Quat(worldRot.x, worldRot.y, worldRot.z, worldRot.w),
                            JPH::EActivation::DontActivate
                        );
                        bi.SetLinearAndAngularVelocity(visRb->bodyID, JPH::Vec3::sZero(), JPH::Vec3::sZero());
                    }
                }
            }
        }

        // 8. Latch telemetry snapshot and consume external load duration across substeps
        flywheel.lastExternalLoadTorqueNm = flywheel.externalLoadTorqueNm;
        if (flywheel.externalLoadRemainingS > dt + 1e-9)
        {
            flywheel.externalLoadRemainingS -= dt;
        }
        else
        {
            flywheel.externalLoadRemainingS = 0.0;
            flywheel.externalLoadTorqueNm = 0.0;
        }
    }
}