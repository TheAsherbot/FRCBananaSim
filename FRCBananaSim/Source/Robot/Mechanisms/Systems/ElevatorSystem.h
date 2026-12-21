/**
 * @file ElevatorSystem.h
 * @brief FixedUpdate system solving linear semi-implicit motor forces, Coulomb friction stick, and rigging.
 */

#pragma once

#include "Core/ECS/Core/System.h"
#include "Core/ECS/Core/Entity.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"
#include <cstdint>
#include <vector>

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
                ownedMask[e] = 1;
            }
        }

    private:
        bool IsEntityOwned(Core::ECS::Core::Entity entity) const
        {
            return ownedMask.empty() || (entity < ownedMask.size() && ownedMask[entity] != 0);
        }

        void UpdateElevator(Components::ElevatorComponent& elevator, double dt);

        std::vector<std::uint8_t> ownedMask;


    };
}