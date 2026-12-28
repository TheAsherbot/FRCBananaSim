/**
 * @file SensorSystem.cpp
 * @brief Implementation of sensor pipeline populating SimOutputs at 200 Hz.
 */

#include "Robot/Sensors/Systems/SensorSystem.h"
#include "Physics/CustomBallSolver.h"
#include "Robot/LinkFrame.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/DifferentialComponent.h" 
#include "Physics/Components/JointComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Drivetrain/Components/SwerveChassisComponent.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Telemetry/SliceProfileStats.h"

#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Body/BodyFilter.h>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace FRCBananaSim::Robot::Sensors::Systems
{
    SensorSystem::SensorSystem(Core::ECS::Core::Scene& scene, Physics::JoltContext* jolt)
        : ISystem(scene),
        joltContext(jolt),
        externalOutputs(nullptr),
        currentOutputs()
    {}

    SensorSystem::~SensorSystem()
    {}

    void SensorSystem::SetOutputs(Control::SimOutputs* outputs)
    {
        externalOutputs = outputs;
        nonMotorOutputsClearedOnce = false;
    }

    const Control::SimOutputs& SensorSystem::GetOutputs() const
    {
        return (externalOutputs != nullptr) ? *externalOutputs : currentOutputs;
    }

    Control::SimOutputs& SensorSystem::GetOutputs()
    {
        return (externalOutputs != nullptr) ? *externalOutputs : currentOutputs;
    }

    void SensorSystem::ResetPose(const glm::dquat& chassisOrientationNWU, bool rezeroGyro)
    {
        hasPreviousChassisVelocity = false;
        previousChassisVelocity = glm::vec3(0.0f);
        hasPreviousPlantLinearVelocity = false;
        previousPlantLinearVelocityNWU = glm::dvec3(0.0);

        Control::SimOutputs& out = (externalOutputs != nullptr) ? *externalOutputs : currentOutputs;
        scene.Each<Components::IMUComponent>([&](Core::ECS::Core::Entity entity, Components::IMUComponent& imu)
        {
            if (!IsEntityOwned(entity)) return;
            imu.model.Reset(chassisOrientationNWU, rezeroGyro);
            if (imu.isPrimary)
            {
                out.gyroYaw = imu.model.GetYawRad();
                out.gyroPitch = imu.model.GetPitchRad();
                out.gyroRoll = imu.model.GetRollRad();
                out.gyroYawRate = imu.model.GetYawRateRadPerSec();
                out.accelSpecificForceMetersPerSec2 = imu.model.GetSpecificForceMetersPerSec2();
            }
        });
    }

    void SensorSystem::FixedUpdate(double dt)
    {
        FixedUpdate(dt, true);
    }

    void SensorSystem::RefreshSensorEntityCacheIfNeeded()
    {
        const std::size_t elevCount = scene.GetComponentCount<Mechanisms::Components::ElevatorComponent>();
        const std::size_t armCount = scene.GetComponentCount<Mechanisms::Components::ArmComponent>();
        const std::size_t flyCount = scene.GetComponentCount<Mechanisms::Components::FlywheelComponent>();
        const std::size_t diffCount = scene.GetComponentCount<Robot::Mechanisms::Components::DifferentialComponent>();
        const std::size_t encCount = scene.GetComponentCount<Components::EncoderComponent>();
        const std::size_t imuCount = scene.GetComponentCount<Components::IMUComponent>();
        const std::size_t limCount = scene.GetComponentCount<Components::LimitSwitchComponent>();
        const std::size_t beamCount = scene.GetComponentCount<Components::BeamBreakComponent>();
        const std::size_t anaCount = scene.GetComponentCount<Components::AnalogInputComponent>();

        if (!sensorCacheDirty &&
            elevCount == cachedElevatorCount &&
            armCount == cachedArmCount &&
            flyCount == cachedFlywheelCount &&
            diffCount == cachedDiffCount &&
            encCount == cachedEncoderCount &&
            imuCount == cachedIMUCount &&
            limCount == cachedLimitCount &&
            beamCount == cachedBeamCount &&
            anaCount == cachedAnalogCount)
        {
            return;
        }

        cachedElevatorCount = elevCount;
        cachedArmCount = armCount;
        cachedFlywheelCount = flyCount;
        cachedDiffCount = diffCount;
        cachedEncoderCount = encCount;
        cachedIMUCount = imuCount;
        cachedLimitCount = limCount;
        cachedBeamCount = beamCount;
        cachedAnalogCount = anaCount;

        auto collect = [&]<typename CompT>(std::vector<Core::ECS::Core::Entity>& dst)
        {
            dst.clear();
            if (!ownedEntities_.empty())
            {
                for (Core::ECS::Core::Entity e : ownedEntities_)
                {
                    if (scene.GetComponent<CompT>(e)) dst.push_back(e);
                }
            }
            else
            {
                scene.Each<CompT>([&](Core::ECS::Core::Entity e, CompT&)
                {
                    if (IsEntityOwned(e)) dst.push_back(e);
                });
            }
        };

        collect.template operator()<Mechanisms::Components::ElevatorComponent>(ownedElevators);
        collect.template operator()<Mechanisms::Components::ArmComponent>(ownedArms);
        collect.template operator()<Mechanisms::Components::FlywheelComponent>(ownedFlywheels);
        collect.template operator()<Robot::Mechanisms::Components::DifferentialComponent>(ownedDiffs);
        collect.template operator()<Components::EncoderComponent>(ownedEncoders);
        collect.template operator()<Components::IMUComponent>(ownedIMUs);
        collect.template operator()<Components::LimitSwitchComponent>(ownedLimits);
        collect.template operator()<Components::BeamBreakComponent>(ownedBeams);
        collect.template operator()<Components::AnalogInputComponent>(ownedAnalogs);
        collect.template operator()<Drivetrain::Components::SwerveChassisComponent>(ownedChassis);

        sensorCacheDirty = false;
        nonMotorOutputsClearedOnce = false;
    }

    void SensorSystem::FixedUpdate(double dt, bool allowRayQueries)
    {
        SIM_PROFILE_SCOPE("SensorSystem::FixedUpdate");

        if (dt <= 1e-7)
        {
            return;
        }

        RefreshSensorEntityCacheIfNeeded();

        Control::SimOutputs& out = (externalOutputs != nullptr) ? *externalOutputs : currentOutputs;
        // Reset active producer arrays so removed/stale producers cannot persist.
        const bool hasMotorSlots = !ownedElevators.empty() || !ownedArms.empty() ||
            !ownedFlywheels.empty() || !ownedDiffs.empty() || !ownedEncoders.empty();
        if (hasMotorSlots || !nonMotorOutputsClearedOnce)
        {
            out.encoderPositions.fill(0.0);
            out.encoderVelocities.fill(0.0);
            out.rotorPositionsRot.fill(0.0);
            out.rotorVelocitiesRps.fill(0.0);
            out.motorCurrents.fill(0.0);
        }
        if (!ownedEncoders.empty() || !nonMotorOutputsClearedOnce)
        {
            out.cancoderPositionsRot.fill(0.0);
            out.cancoderVelocitiesRps.fill(0.0);
            out.dutyCyclePositionsRot.fill(0.0);
        }
        if (!ownedLimits.empty() || !ownedBeams.empty() || !nonMotorOutputsClearedOnce)
        {
            out.forwardLimitTriggered.fill(false);
            out.reverseLimitTriggered.fill(false);
            out.digitalInputs = 0;
        }
        if (!ownedAnalogs.empty() || !nonMotorOutputsClearedOnce)
        {
            out.analogInputs.fill(0.0);
        }
        if (ownedIMUs.empty() && !nonMotorOutputsClearedOnce)
        {
            out.gyroYaw = out.gyroPitch = out.gyroRoll = out.gyroYawRate = 0.0;
            out.accelSpecificForceMetersPerSec2 = {0.0, 0.0, 0.0};
        }
        nonMotorOutputsClearedOnce = true;

        // 1. Process Elevators -> Motor Slots Feedback
        for (Core::ECS::Core::Entity entity : ownedElevators)
        {
            auto* elevatorPtr = scene.GetComponent<Mechanisms::Components::ElevatorComponent>(entity);
            if (!elevatorPtr) continue;
            auto& elevator = *elevatorPtr;

            double drumCircumference = 2.0 * std::numbers::pi * elevator.drumRadiusM;
            double drumRevs = (drumCircumference > 1e-6) ? (elevator.totalCarriageHeightM / drumCircumference) : 0.0;
            double drumRps = (drumCircumference > 1e-6) ? (elevator.totalCarriageVelocityMps / drumCircumference) : 0.0;
            double perMotorCurrent = elevator.statorCurrentA / static_cast<double>(std::max(1u, elevator.motorCount));

            for (uint32_t slot : elevator.motorSlots)
            {
                if (slot < Control::MAX_MOTOR_SLOTS)
                {
                    out.encoderPositions[slot] = elevator.totalCarriageHeightM;
                    out.encoderVelocities[slot] = elevator.totalCarriageVelocityMps;
                    out.rotorPositionsRot[slot] = drumRevs * elevator.gearRatio;
                    out.rotorVelocitiesRps[slot] = drumRps * elevator.gearRatio;
                    out.motorCurrents[slot] = perMotorCurrent;
                }
            }
        }

        // 2. Process Arms -> Motor Slots Feedback
        for (Core::ECS::Core::Entity entity : ownedArms)
        {
            auto* armPtr = scene.GetComponent<Mechanisms::Components::ArmComponent>(entity);
            if (!armPtr) continue;
            auto& arm = *armPtr;

            constexpr double invTwoPi = 1.0 / (2.0 * std::numbers::pi);
            double rotorRot = arm.currentAngleRad * invTwoPi * arm.gearRatio;
            double rotorRps = arm.currentVelocityRadPerSec * invTwoPi * arm.gearRatio;
            double perMotorCurrent = arm.statorCurrentA / static_cast<double>(std::max(1u, arm.motorCount));

            for (uint32_t slot : arm.motorSlots)
            {
                if (slot < Control::MAX_MOTOR_SLOTS)
                {
                    out.encoderPositions[slot] = arm.currentAngleRad;
                    out.encoderVelocities[slot] = arm.currentVelocityRadPerSec;
                    out.rotorPositionsRot[slot] = rotorRot;
                    out.rotorVelocitiesRps[slot] = rotorRps;
                    out.motorCurrents[slot] = perMotorCurrent;
                }
            }
        }

        // 3. Process Flywheels -> Motor Slots Feedback
        for (Core::ECS::Core::Entity entity : ownedFlywheels)
        {
            auto* flywheelPtr = scene.GetComponent<Mechanisms::Components::FlywheelComponent>(entity);
            if (!flywheelPtr) continue;
            auto& flywheel = *flywheelPtr;

            constexpr double invTwoPi = 1.0 / (2.0 * std::numbers::pi);
            double rotorRot = flywheel.angularPositionRad * invTwoPi * flywheel.gearRatio;
            double rotorRps = flywheel.angularVelocityRadPerSec * invTwoPi * flywheel.gearRatio;
            double perMotorCurrent = flywheel.statorCurrentA / static_cast<double>(std::max(1u, flywheel.motorCount));

            for (uint32_t slot : flywheel.motorSlots)
            {
                if (slot < Control::MAX_MOTOR_SLOTS)
                {
                    out.encoderPositions[slot] = flywheel.angularPositionRad;
                    out.encoderVelocities[slot] = flywheel.angularVelocityRadPerSec;
                    out.rotorPositionsRot[slot] = rotorRot;
                    out.rotorVelocitiesRps[slot] = rotorRps;
                    out.motorCurrents[slot] = perMotorCurrent;
                }
            }
        }

        // 3b. Process Differential Mechanism Rotors & Joint Coordinates
        for (Core::ECS::Core::Entity entity : ownedDiffs)
        {
            auto* diffPtr = scene.GetComponent<Robot::Mechanisms::Components::DifferentialComponent>(entity);
            if (!diffPtr) continue;
            auto& diff = *diffPtr;

            constexpr double invTwoPi = 1.0 / (2.0 * std::numbers::pi);

            // Motor A (Pitch Joint Angle & Motor A Rotor)
            if (diff.motorSlotA < Control::MAX_MOTOR_SLOTS)
            {
                out.encoderPositions[diff.motorSlotA] = diff.jointPositionsRad.x;
                out.encoderVelocities[diff.motorSlotA] = diff.jointVelocitiesRadS.x;
                out.rotorPositionsRot[diff.motorSlotA] = diff.motorRotorAnglesRad.x * invTwoPi;
                out.rotorVelocitiesRps[diff.motorSlotA] = diff.motorRotorSpeedsRadS.x * invTwoPi;
                out.motorCurrents[diff.motorSlotA] = diff.motorStatorCurrentsA.x;
            }

            // Motor B (Roll Joint Angle & Motor B Rotor)
            if (diff.motorSlotB < Control::MAX_MOTOR_SLOTS)
            {
                out.encoderPositions[diff.motorSlotB] = diff.jointPositionsRad.y;
                out.encoderVelocities[diff.motorSlotB] = diff.jointVelocitiesRadS.y;
                out.rotorPositionsRot[diff.motorSlotB] = diff.motorRotorAnglesRad.y * invTwoPi;
                out.rotorVelocitiesRps[diff.motorSlotB] = diff.motorRotorSpeedsRadS.y * invTwoPi;
                out.motorCurrents[diff.motorSlotB] = diff.motorStatorCurrentsA.y;
            }
        }

        // 4. Process Standalone Encoders & CANcoders
        for (Core::ECS::Core::Entity entity : ownedEncoders)
        {
            auto* encPtr = scene.GetComponent<Components::EncoderComponent>(entity);
            if (!encPtr) continue;
            auto& enc = *encPtr;

            double jointPos = 0.0;
            double jointVel = 0.0;
            if (enc.targetJoint != Core::ECS::Core::invalidEntity)
            {
                auto* joint = scene.GetComponent<Physics::Components::JointComponent>(enc.targetJoint);
                if (joint)
                {
                    jointPos = joint->currentPosition;
                    jointVel = joint->currentVelocity;
                }
            }

            enc.model.Update(jointPos, jointVel, dt);

            if (enc.bindingType == Components::EncoderBindingType::CANcoder)
            {
                if (enc.slot < Control::MAX_CANCODER_SLOTS)
                {
                    out.cancoderPositionsRot[enc.slot] = enc.model.GetPositionRotations();
                    out.cancoderVelocitiesRps[enc.slot] = enc.model.GetVelocityRps();
                }
            }
            else if (enc.bindingType == Components::EncoderBindingType::MotorRotor)
            {
                if (enc.slot < Control::MAX_MOTOR_SLOTS)
                {
                    out.rotorPositionsRot[enc.slot] = enc.model.GetPositionRotations();
                    out.rotorVelocitiesRps[enc.slot] = enc.model.GetVelocityRps();
                }
            }
            else if (enc.bindingType == Components::EncoderBindingType::DutyCycle)
            {
                // Duty-cycle encoders report absolute position in [0, 1) rotations.
                const double posRot = enc.model.GetPositionRotations();
                const double wrappedRot = posRot - std::floor(posRot);
                if (enc.slot < Control::MAX_DUTY_CYCLE_ENCODERS)
                {
                    out.dutyCyclePositionsRot[enc.slot] = wrappedRot;
                }
            }
        }

        // 5. Process 6-Axis IMUs (Pigeon 2 / navX)
        if (!ownedIMUs.empty())
        {
            bool hasPlantFeed = false;
            glm::dvec3 plantBodyAngularVelocityNWU(0.0);
            glm::dvec3 plantWorldLinearAccelNWU(0.0);
            glm::dquat plantOrientationNWU(1.0, 0.0, 0.0, 0.0);
            auto feedFromChassis = [&](Core::ECS::Core::Entity chassisEntity, const Drivetrain::Components::SwerveChassisComponent& chassis)
            {
                if (hasPlantFeed || !IsEntityOwned(chassisEntity) || !chassis.drivetrainModel) return;
                const auto& motion = chassis.drivetrainModel->GetChassisState();
                plantOrientationNWU = glm::normalize(glm::dquat(
                    motion.orientation.w, motion.orientation.x,
                    motion.orientation.y, motion.orientation.z));
                plantBodyAngularVelocityNWU =
                    glm::transpose(glm::mat3_cast(plantOrientationNWU)) *
                    glm::dvec3(motion.angularVelocity);
                const glm::dvec3 plantLinearVelocityNWU(motion.linearVelocity);
                if (hasPreviousPlantLinearVelocity)
                {
                    plantWorldLinearAccelNWU =
                        (plantLinearVelocityNWU - previousPlantLinearVelocityNWU) / dt;
                }
                previousPlantLinearVelocityNWU = plantLinearVelocityNWU;
                hasPreviousPlantLinearVelocity = true;
                hasPlantFeed = true;
            };
            if (boundChassisEntity != Core::ECS::Core::invalidEntity)
            {
                if (const auto* chassis = scene.GetComponent<Drivetrain::Components::SwerveChassisComponent>(boundChassisEntity))
                {
                    feedFromChassis(boundChassisEntity, *chassis);
                }
            }
            else if (!ownedEntities_.empty())
            {
                for (Core::ECS::Core::Entity chassisEntity : ownedChassis)
                {
                    if (const auto* chassis = scene.GetComponent<Drivetrain::Components::SwerveChassisComponent>(chassisEntity))
                    {
                        feedFromChassis(chassisEntity, *chassis);
                    }
                }
            }
            else
            {
                scene.Each<Drivetrain::Components::SwerveChassisComponent>(
                    [&](Core::ECS::Core::Entity chassisEntity, const Drivetrain::Components::SwerveChassisComponent& chassis)
                {
                    feedFromChassis(chassisEntity, chassis);
                });
            }
            if (!hasPlantFeed) hasPreviousPlantLinearVelocity = false;

            for (Core::ECS::Core::Entity entity : ownedIMUs)
            {
                auto* imuPtr = scene.GetComponent<Components::IMUComponent>(entity);
                if (!imuPtr) continue;
                auto& imu = *imuPtr;

                if (imu.useKinematicOverride)
                {
                    imu.model.Update(imu.overrideAngularVelocityNWU,
                        imu.overrideLinearAccelNWU,
                        imu.overrideOrientationNWU,
                        dt);
                }
                else if (hasPlantFeed)
                {
                    imu.model.Update(plantBodyAngularVelocityNWU,
                        plantWorldLinearAccelNWU,
                        plantOrientationNWU,
                        dt);
                }
                else
                {
                    glm::dvec3 angularVelNWU(0.0);
                    glm::dvec3 linearAccelNWU(0.0);
                    glm::dquat orientationNWU(1.0, 0.0, 0.0, 0.0);

                    if (imu.parentChassis != Core::ECS::Core::invalidEntity && joltContext && joltContext->IsInitialized())
                    {
                        auto* rb = scene.GetComponent<Physics::Components::RigidBodyComponent>(imu.parentChassis);
                        if (rb && !rb->bodyID.IsInvalid())
                        {
                            const JPH::BodyInterface& bi = joltContext->GetPhysicsSystem().GetBodyInterfaceNoLock();
                            JPH::Vec3 joltAngVel = bi.GetAngularVelocity(rb->bodyID);
                            JPH::Vec3 joltLinVel = bi.GetLinearVelocity(rb->bodyID);
                            JPH::Quat joltRot = bi.GetRotation(rb->bodyID);

                            glm::vec3 engineAngVel(joltAngVel.GetX(), joltAngVel.GetY(), joltAngVel.GetZ());
                            glm::vec3 engineLinVel(joltLinVel.GetX(), joltLinVel.GetY(), joltLinVel.GetZ());
                            glm::quat engineRot(joltRot.GetW(), joltRot.GetX(), joltRot.GetY(), joltRot.GetZ());

                            glm::vec3 engineLinAccel(0.0f);
                            if (hasPreviousChassisVelocity)
                            {
                                engineLinAccel = (engineLinVel - previousChassisVelocity) / static_cast<float>(dt);
                            }
                            previousChassisVelocity = engineLinVel;
                            hasPreviousChassisVelocity = true;

                            orientationNWU = Schema::RobotSchemaLoader::ConvertEngineQuatToNWU(engineRot);
                            angularVelNWU = glm::transpose(glm::mat3_cast(orientationNWU)) *
                                glm::dvec3(Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(engineAngVel));
                            linearAccelNWU = Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(engineLinAccel);
                        }
                    }

                    imu.model.Update(angularVelNWU, linearAccelNWU, orientationNWU, dt);
                }

                if (!imu.isPrimary) continue;
                out.gyroYaw = imu.model.GetYawRad();
                out.gyroPitch = imu.model.GetPitchRad();
                out.gyroRoll = imu.model.GetRollRad();
                out.gyroYawRate = imu.model.GetYawRateRadPerSec();
                out.accelSpecificForceMetersPerSec2 = imu.model.GetSpecificForceMetersPerSec2();
            }
        }
        else
        {
            hasPreviousPlantLinearVelocity = false;
        }

        // 6. Process Limit Switches
        for (Core::ECS::Core::Entity entity : ownedLimits)
        {
            auto* limitPtr = scene.GetComponent<Components::LimitSwitchComponent>(entity);
            if (!limitPtr) continue;
            auto& limit = *limitPtr;

            double jointPos = 0.0;
            if (limit.targetJoint != Core::ECS::Core::invalidEntity)
            {
                auto* joint = scene.GetComponent<Physics::Components::JointComponent>(limit.targetJoint);
                if (joint)
                {
                    jointPos = joint->currentPosition;
                }
            }

            // Hysteresis trip band evaluation
            if (limit.isTriggered)
            {
                if (jointPos < (limit.triggerMin - limit.hysteresis) || jointPos >(limit.triggerMax + limit.hysteresis))
                {
                    limit.isTriggered = false;
                }
            }
            else
            {
                if (jointPos >= limit.triggerMin && jointPos <= limit.triggerMax)
                {
                    limit.isTriggered = true;
                }
            }

            limit.dioState = limit.normallyClosed ? !limit.isTriggered : limit.isTriggered;

            if (limit.dioChannel < Control::MAX_DIO_CHANNELS)
            {
                if (limit.dioState)
                {
                    out.digitalInputs |= (1u << limit.dioChannel);
                }
                else
                {
                    out.digitalInputs &= ~(1u << limit.dioChannel);
                }
            }

            if (limit.attachToMotorSlot && *limit.attachToMotorSlot < Control::MAX_MOTOR_SLOTS)
            {
                if (limit.direction == Components::LimitSwitchDirection::Forward)
                {
                    out.forwardLimitTriggered[*limit.attachToMotorSlot] = limit.isTriggered;
                }
                else if (limit.direction == Components::LimitSwitchDirection::Reverse)
                {
                    out.reverseLimitTriggered[*limit.attachToMotorSlot] = limit.isTriggered;
                }
            }
        }

        // 7. Process Beam Breaks
        for (Core::ECS::Core::Entity entity : ownedBeams)
        {
            auto* beamPtr = scene.GetComponent<Components::BeamBreakComponent>(entity);
            if (!beamPtr) continue;
            auto& beam = *beamPtr;

            bool isBroken = beam.isBroken;

            // A. Physical Optical Ray Cast in Jolt Physics (200 Hz when allowRayQueries is true)
            if (allowRayQueries && joltContext && joltContext->IsInitialized())
            {
                if (beamFilterDirty || cachedBeamFilterParent != beam.parentLink)
                {
                    cachedBeamFilter.Clear();
                    if (beam.parentLink != Core::ECS::Core::invalidEntity)
                    {
                        auto* rb = scene.GetComponent<Physics::Components::RigidBodyComponent>(beam.parentLink);
                        if (rb && !rb->bodyID.IsInvalid() && joltContext->GetPhysicsSystem().GetBodyInterfaceNoLock().IsAdded(rb->bodyID))
                        {
                            cachedBeamFilter.IgnoreBody(rb->bodyID);
                        }
                    }
                    for (auto linkEnt : mRobotLinks)
                    {
                        auto* rbLink = scene.GetComponent<Physics::Components::RigidBodyComponent>(linkEnt);
                        if (rbLink && !rbLink->bodyID.IsInvalid())
                        {
                            cachedBeamFilter.IgnoreBody(rbLink->bodyID);
                        }
                    }
                    cachedBeamFilterParent = beam.parentLink;
                    beamFilterDirty = false;
                }

                auto pEmitter = Robot::LinkFrame::GetWorld(scene, beam.parentLink, beam.emitterLocalPosM, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), joltContext).position;
                auto pReceiver = Robot::LinkFrame::GetWorld(scene, beam.parentLink, beam.receiverLocalPosM, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), joltContext).position;
                glm::vec3 rayDir = pReceiver - pEmitter;
                float rayLen = glm::length(rayDir);

                if (rayLen > 1e-4f)
                {
                    JPH::RRayCast ray(JPH::RVec3(pEmitter.x, pEmitter.y, pEmitter.z),
                                      JPH::Vec3(rayDir.x, rayDir.y, rayDir.z));
                    JPH::RayCastResult hit;

                    bool isOccluded = false;
                    {
                        const bool prof = Telemetry::SliceProfiler::IsEnabled();
                        auto& profStats = Telemetry::SliceProfiler::Mutable();
                        if (prof) ++profStats.beamBreakRaycastCalls;
                        Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.beamBreakRaycastNs);
                        isOccluded = joltContext->GetPhysicsSystem().GetNarrowPhaseQueryNoLock().CastRay(ray, hit, {}, {}, cachedBeamFilter);
                    }
                    isBroken = (isOccluded && hit.mFraction <= 1.0f);
                    if (!isBroken && customBallSolver)
                    {
                        isBroken = customBallSolver->RaycastAny(pEmitter, rayDir / rayLen, rayLen);
                    }
                }
            }

            beam.isBroken = isBroken;

            bool physicalActive = beam.normallyClosed ? !beam.isBroken : beam.isBroken;

            if (physicalActive != beam.dioState)
            {
                beam.debounceTimerS += dt;
                if (beam.debounceTimerS >= beam.debounceTimeS)
                {
                    beam.dioState = physicalActive;
                    beam.debounceTimerS = 0.0;
                }
            }
            else
            {
                beam.debounceTimerS = 0.0;
            }

            if (beam.dioChannel < Control::MAX_DIO_CHANNELS)
            {
                if (beam.dioState)
                {
                    out.digitalInputs |= (1u << beam.dioChannel);
                }
                else
                {
                    out.digitalInputs &= ~(1u << beam.dioChannel);
                }
            }
        }

        // 8. Process Analog Inputs
        for (Core::ECS::Core::Entity entity : ownedAnalogs)
        {
            auto* analogPtr = scene.GetComponent<Components::AnalogInputComponent>(entity);
            if (!analogPtr) continue;
            auto& analog = *analogPtr;

            if (analog.mode == Components::AnalogInputMode::JointPosition)
            {
                double jointPos = 0.0;
                if (analog.targetJoint != Core::ECS::Core::invalidEntity)
                {
                    auto* joint = scene.GetComponent<Physics::Components::JointComponent>(analog.targetJoint);
                    if (joint)
                    {
                        jointPos = joint->currentPosition;
                    }
                }

                double span = analog.maxInputValue - analog.minInputValue;
                double t = (std::abs(span) > 1e-9) ? std::clamp((jointPos - analog.minInputValue) / span, 0.0, 1.0) : 0.0;
                analog.voltage = std::clamp(analog.minVoltage + t * (analog.maxVoltage - analog.minVoltage), 0.0, 5.0);
            }
            else if (analog.mode == Components::AnalogInputMode::CustomVoltage)
            {
                analog.voltage = std::clamp(analog.voltage, 0.0, 5.0);
            }

            if (analog.analogChannel < Control::MAX_ANALOG_INPUTS)
            {
                out.analogInputs[analog.analogChannel] = analog.voltage;
            }
        }
    }
}