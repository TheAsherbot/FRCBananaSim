/**
 * @file MechanismSystem.h
 * @brief System driving articulated arm dynamics, four-bar loop tracking, and power couplings.
 */

#pragma once

#include "Core/ECS/Core/System.h"
#include "Core/ECS/Core/Entity.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/FourBarComponent.h"
#include "Robot/Mechanisms/Components/CouplingComponent.h"
#include <unordered_set>
#include <vector>

namespace FRCBananaSim::Robot::Mechanisms::Systems
{
    /**
     * @class MechanismSystem
     * @brief Fixed-step physics system calculating semi-implicit arm torques, 4-bar drift, and power transmissions.
     */
    class MechanismSystem : public Core::ECS::Core::ISystem
    {
    public:
        explicit MechanismSystem(Core::ECS::Core::Scene& scene);

        /**
         * @brief Virtual destructor.
         */
        virtual ~MechanismSystem() override;

        /**
         * @brief Advances arm dynamics, four-bar loop checks, and power transmissions across fixed timestep dt.
         * @param dt Timestep duration in seconds.
         */
        virtual void FixedUpdate(double dt) override;

        void RegisterOwnedEntities(const std::vector<Core::ECS::Core::Entity>& entities)
        {
            ownedEntities.insert(entities.begin(), entities.end());
        }

    private:
        std::unordered_set<Core::ECS::Core::Entity> ownedEntities;
        /**
         * @brief Evaluates semi-implicit motor torques, Coulomb stick, and limits for a single arm instance.
         * @param arm Mutable reference to ArmComponent.
         * @param dt Timestep duration in seconds.
         */
        void UpdateArm(Components::ArmComponent& arm, double dt);

        /**
         * @brief Evaluates loop closure drift and constraint integrity for a planar four-bar linkage.
         * @param fourBar Mutable reference to FourBarComponent.
         */
        void UpdateFourBar(Components::FourBarComponent& fourBar);

        /**
         * @brief Enforces velocity ratio, efficiency, and backlash deadband across a mechanical power coupling.
         * @param coupling Mutable reference to CouplingComponent.
         * @param dt Timestep duration in seconds.
         */
        void UpdateCoupling(Components::CouplingComponent& coupling, double dt);

    };
}