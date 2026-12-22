/**
 * @file SensorSystem.h
 * @brief FixedUpdate system evaluating sensor models, joint telemetry, limit switches, and DIO/Analog states.
 */

#pragma once

#include "Core/ECS/Core/System.h"
#include "Core/ECS/Core/Scene.h"
#include "Control/SimControlBoundary.h"
#include "Robot/Sensors/Components/IMUComponent.h"
#include "Robot/Sensors/Components/EncoderComponent.h"
#include "Robot/Sensors/Components/LimitSwitchComponent.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Robot/Sensors/Components/AnalogInputComponent.h"
#include "Physics/JoltContext.h"
#include <Jolt/Physics/Body/BodyFilter.h>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace FRCBananaSim::Physics
{
    class CustomBallSolver;
}

namespace FRCBananaSim::Robot::Sensors::Systems
{
    /**
     * @class SensorSystem
     * @brief Stage 8 fixed-timestep system populating SimOutputs from physical joints, IMUs, and contact sensors.
     */
    class SensorSystem : public Core::ECS::Core::ISystem
    {
    public:
        /**
         * @brief Constructs the sensor pipeline system.
         * @param scene Reference to governing ECS scene.
         * @param jolt Optional pointer to JoltContext for rigid-body chassis telemetry.
         */
        SensorSystem(Core::ECS::Core::Scene& scene, Physics::JoltContext* jolt = nullptr);

        /**
         * @brief Virtual destructor.
         */
        virtual ~SensorSystem() override;

        /**
         * @brief Reads post-step joint telemetry and sensor volumes, writes directly to SimOutputs.
         * @param dt Timestep duration in seconds.
         */
        virtual void FixedUpdate(double dt) override;
        void FixedUpdate(double dt, bool allowRayQueries);

        /**
         * @brief Sets external SimOutputs destination. If nullptr, internal buffer is used.
         * @param outputs Pointer to target SimOutputs struct.
         */
        void SetOutputs(Control::SimOutputs* outputs);

        /**
         * @brief Gets current simulation feedback outputs.
         * @return Const reference to SimOutputs.
         */
        const Control::SimOutputs& GetOutputs() const;

        /**
         * @brief Gets mutable reference to current simulation feedback outputs.
         * @return Mutable reference to SimOutputs.
         */
        Control::SimOutputs& GetOutputs();

        /**
         * @brief Registers a robot link entity to be excluded from optical beam-break raycasts (prevent self-occlusion).
         * @param linkEntity ECS entity handle of the robot link.
         */
        void AddRobotLink(Core::ECS::Core::Entity linkEntity)
        {
            mRobotLinks.push_back(linkEntity);
            beamFilterDirty = true;
        }

        /** Restricts sensor evaluation to entities owned by this robot. */
        void RegisterOwnedEntities(const std::vector<Core::ECS::Core::Entity>& entities)
        {
            Core::ECS::Core::Entity maxEntity = 0;
            for (auto e : entities)
            {
                if (e > maxEntity) maxEntity = e;
            }
            if (maxEntity >= ownedMask.size())
            {
                ownedMask.resize(static_cast<std::size_t>(maxEntity) + 1, 0);
            }
            for (auto e : entities)
            {
                if (ownedMask[e] == 0)
                {
                    ownedMask[e] = 1;
                    ownedEntities_.push_back(e);
                }
            }
            sensorCacheDirty = true;
        }

        /** Binds this sensor system to its owning robot's chassis entity. */
        void SetChassisEntity(Core::ECS::Core::Entity entity) { boundChassisEntity = entity; }

        /** Resets owned IMU models and velocity finite-difference state after teleportation. */
        void ResetPose(const glm::dquat& chassisOrientationNWU, bool rezeroGyro);

        /** Optional Level 3 custom ball solver hook so BeamBreak raycasts detect non-Jolt custom spheres. */
        void SetCustomBallSolver(const Physics::CustomBallSolver* solver) { customBallSolver = solver; }

    private:
        bool IsEntityOwned(Core::ECS::Core::Entity entity) const
        {
            return ownedMask.empty() || (entity < ownedMask.size() && ownedMask[entity] != 0);
        }

        Physics::JoltContext* joltContext = nullptr;
        const Physics::CustomBallSolver* customBallSolver = nullptr;
        Control::SimOutputs* externalOutputs = nullptr;
        Control::SimOutputs currentOutputs;

        Core::ECS::Core::Entity boundChassisEntity = Core::ECS::Core::invalidEntity;
        std::vector<std::uint8_t> ownedMask;
        std::vector<Core::ECS::Core::Entity> mRobotLinks;

        glm::vec3 previousChassisVelocity = { 0.0f, 0.0f, 0.0f };
        bool hasPreviousChassisVelocity = false;

        // Previous swerve-plant linear velocity (world NWU) for IMU accel
        // finite differencing when the plant feeds the primary IMU.
        glm::dvec3 previousPlantLinearVelocityNWU = { 0.0, 0.0, 0.0 };
        bool hasPreviousPlantLinearVelocity = false;

        void RefreshSensorEntityCacheIfNeeded();

        bool sensorCacheDirty = true;
        bool nonMotorOutputsClearedOnce = false;
        std::size_t cachedElevatorCount = 0;
        std::size_t cachedArmCount = 0;
        std::size_t cachedFlywheelCount = 0;
        std::size_t cachedDiffCount = 0;
        std::size_t cachedEncoderCount = 0;
        std::size_t cachedIMUCount = 0;
        std::size_t cachedLimitCount = 0;
        std::size_t cachedBeamCount = 0;
        std::size_t cachedAnalogCount = 0;

        std::vector<Core::ECS::Core::Entity> ownedElevators;
        std::vector<Core::ECS::Core::Entity> ownedArms;
        std::vector<Core::ECS::Core::Entity> ownedFlywheels;
        std::vector<Core::ECS::Core::Entity> ownedDiffs;
        std::vector<Core::ECS::Core::Entity> ownedEncoders;
        std::vector<Core::ECS::Core::Entity> ownedIMUs;
        std::vector<Core::ECS::Core::Entity> ownedLimits;
        std::vector<Core::ECS::Core::Entity> ownedBeams;
        std::vector<Core::ECS::Core::Entity> ownedAnalogs;
        std::vector<Core::ECS::Core::Entity> ownedChassis;
        std::vector<Core::ECS::Core::Entity> ownedEntities_;

        bool beamFilterDirty = true;
        Core::ECS::Core::Entity cachedBeamFilterParent = Core::ECS::Core::invalidEntity;
        JPH::IgnoreMultipleBodiesFilter cachedBeamFilter;
    };
}