/**
 * @file DifferentialMechanismSystem.h
 * @brief Standalone physics system solving 2-DOF coupled differential dynamics.
 */

#pragma once

#include "Core/ECS/Core/System.h"
#include "Core/ECS/Core/Entity.h"
#include "Robot/Mechanisms/Components/DifferentialComponent.h"
#include <glm/mat2x2.hpp>
#include <glm/vec2.hpp>
#include <cstdint>
#include <vector>

namespace FRCBananaSim::Robot::Mechanisms::Systems
{
    /**
     * @class DifferentialMechanismSystem
     * @brief Fixed-step physics system calculating semi-implicit 2x2 coupled motor torques and back-EMF damping.
     */
    class DifferentialMechanismSystem : public Core::ECS::Core::ISystem
    {
    public:
        explicit DifferentialMechanismSystem(Core::ECS::Core::Scene& scene);

        /**
         * @brief Virtual destructor.
         */
        virtual ~DifferentialMechanismSystem() override;

        /**
         * @brief Advances differential dynamics across fixed timestep dt.
         * @param dt Timestep duration in seconds.
         */
        virtual void FixedUpdate(double dt) override;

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
            cacheDirty_ = true;
        }

        /**
         * @brief Configures symmetric bevel differential matrices (pitch/roll) on a component.
         * @param diff Mutable reference to DifferentialComponent.
         * @param gearRatioPitch Reduction from motor shaft to pitch axis.
         * @param gearRatioRoll Reduction from motor shaft to roll axis.
         * @param invertRoll Inverts roll direction if true.
         */
        static void ConfigureSymmetricBevel(Components::DifferentialComponent& diff,
            double gearRatioPitch, double gearRatioRoll, bool invertRoll = false);

        /**
         * @brief Configures custom 2x2 forward transformation matrix on a component.
         * @param diff Mutable reference to DifferentialComponent.
         * @param matrixMq Matrix mapping [dq1, dq2] to [omega_mA, omega_mB].
         */
        static void ConfigureCustomMatrix(Components::DifferentialComponent& diff,
            const glm::dmat2& matrixMq);

        /**
         * @brief Recalculates reflected rotor inertia matrix based on component motor models.
         * @param diff Mutable reference to DifferentialComponent.
         */
        static void RecalculateReflectedInertia(Components::DifferentialComponent& diff);

    private:
        /**
         * @brief Evaluates coupled semi-implicit torques, damping, and Coulomb friction for a single differential mechanism.
         * @param diff Mutable reference to DifferentialComponent.
         * @param dt Timestep duration in seconds.
         */
        void UpdateDifferential(Components::DifferentialComponent& diff, double dt);

        bool IsEntityOwned(Core::ECS::Core::Entity entity) const
        {
            return ownedMask.empty() || (entity < ownedMask.size() && ownedMask[entity] != 0);
        }

        std::vector<std::uint8_t> ownedMask;
        std::vector<Core::ECS::Core::Entity> ownedEntities_;
        std::vector<Core::ECS::Core::Entity> cachedDiffs_;
        bool cacheDirty_ = true;


    };
}