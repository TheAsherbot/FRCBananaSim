/**
 * @file SwerveDriveSystem.h
 * @brief ECS system adapting the pure mathematical 6-DOF swerve drivetrain model to Jolt physics and visual scene trees.
 */

#pragma once

#include "Core/ECS/Core/System.h"
#include "Core/ECS/Core/Entity.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Drivetrain/Systems/SwerveTerrainProbe.h"
#include "Control/SimControlBoundary.h"
#include "Physics/JoltContext.h"
#include <memory>
#include <unordered_set>
#include <vector>

namespace FRCBananaSim::Robot::Drivetrain::Systems
{
    /**
     * @class SwerveDriveSystem
     * @brief Bridges control inputs, Jolt body state, closed-form swerve dynamics, and visual transforms.
     */
    class SwerveDriveSystem : public Core::ECS::Core::ISystem
    {
    public:
        /**
         * @brief Constructs the swerve drive system adapter.
         * @param scene ECS scene containing the robot entities.
         * @param joltContext Optional pointer to Jolt physics context for terrain queries and body sync.
         */
        explicit SwerveDriveSystem(Core::ECS::Core::Scene& scene,
            Physics::JoltContext* joltContext = nullptr);

        /**
         * @brief Sets incoming motor commands and enabled state.
         * @param inputs Incoming SimInputs.
         */
        void SetInputs(const Control::SimInputs& inputs);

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
         * @brief Executes drivetrain integration at dt, ingesting from Jolt once per Jolt step
         *        and writing the outer-step midpoint velocity when Jolt is about to step.
         * @param dt Plant timestep duration in seconds (e.g. 0.001 s at 1 kHz, or 0.005 s at 200 Hz).
         */
        void FixedUpdate(double dt) override;

        /**
         * @brief Coupled substep variant where Jolt steps only when physicsDt > 0 (or < 0 for every call).
         */
        void FixedUpdate(double dt, double physicsDt);

        /**
         * @brief Updates visual transforms of steer housings and wheels for rendering.
         */
        void RenderUpdate() override;

        /**
         * @brief Overrides terrain provider (used for headless unit testing with analytic planes or ramps).
         * @param provider Shared pointer to ITerrainProvider.
         */
        void SetCustomTerrainProvider(std::shared_ptr<Model::ITerrainProvider> provider);

        /**
         * @brief Gets access to the underlying pure simulation model.
         * @return Pointer to SwerveDrivetrainModel, or nullptr if not initialized.
         */
        Model::SwerveDrivetrainModel* GetModel();

        /**
         * @brief Binds this system to a specific robot's chassis entity for multi-robot isolation.
         */
        void SetChassisEntity(Core::ECS::Core::Entity entity);

        /**
         * @brief Restricts fallback chassis discovery to entities owned by this robot.
         */
        void RegisterOwnedEntities(const std::vector<Core::ECS::Core::Entity>& entities)
        {
            ownedEntities.insert(entities.begin(), entities.end());
        }

        /**
         * @brief Resets plant pose/velocities and midpoint velocity handoff deltas.
         */
        void ResetPose(const glm::vec3& posNWU, double yawRad);

        /** Midpoint-handoff velocity delta (plant final - midpoint, NWU).
         * Diagnostics: separates plant-commanded motion from contact dv. */
        glm::vec3 GetVelocityDeltaLinNWU() const { return velocityDeltaLin; }
        glm::vec3 GetVelocityDeltaAngNWU() const { return velocityDeltaAng; }

    private:
        Core::ECS::Core::Entity ResolveChassisEntity() const;

        Physics::JoltContext* joltContext = nullptr;
        std::unique_ptr<SwerveTerrainProbe> defaultProbe;
        std::shared_ptr<Model::ITerrainProvider> activeTerrainProvider;
        Core::ECS::Core::Entity boundChassisEntity = Core::ECS::Core::invalidEntity;
        std::unordered_set<Core::ECS::Core::Entity> ownedEntities;

        Control::SimInputs currentInputs;
        Control::SimOutputs currentOutputs;

        // Midpoint velocity error correction vector between Jolt and model (NWU)
        glm::vec3 velocityDeltaLin{ 0.0f };
        glm::vec3 velocityDeltaAng{ 0.0f };
        glm::vec3 lastWrittenMidLinVelNWU{ 0.0f };
        glm::vec3 lastWrittenMidAngVelNWU{ 0.0f };
        glm::vec3 outerStartLinVelNWU{ 0.0f };
        glm::vec3 outerStartAngVelNWU{ 0.0f };
        bool hasWrittenMidVel = false;
        bool awaitingJoltStep = false;
        bool isInitialized = false;
        bool hasAnyModuleEntities_ = true;
        bool moduleEntitiesChecked_ = false;
        JPH::BodyID lastIgnoredBodyID_;

        void InitializeModel();
    };
}