/**
 * @file ElevatorSystem.h
 * @brief FixedUpdate system solving linear semi-implicit motor forces, Coulomb friction stick, and rigging.
 */

#pragma once

#include "Core/ECS/Core/System.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"

namespace FRCBananaSim::Robot::Mechanisms::Systems
{
    /**
     * @class ElevatorSystem
     * @brief Fixed-step physics system driving linear elevator actuation and multi-stage rigging.
     */
    class ElevatorSystem : public Core::ECS::Core::ISystem
    {
    public:
        explicit ElevatorSystem(Core::ECS::Core::Scene& scene);

        /**
         * @brief Virtual destructor.
         */
        virtual ~ElevatorSystem() override;

        /**
         * @brief Advances elevator dynamics across fixed timestep dt.
         * @param dt Timestep duration in seconds.
         */
        virtual void FixedUpdate(double dt) override;

    private:
        /**
         * @brief Solves actuation forces and updates multi-stage rigging for a single elevator instance.
         * @param elevator Mutable reference to ElevatorComponent.
         * @param dt Timestep duration in seconds.
         */
        void UpdateElevator(Components::ElevatorComponent& elevator, double dt);


    };
}