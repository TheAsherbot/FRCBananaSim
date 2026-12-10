/**
 * @file JointKinematicsSystem.h
 * @brief Forward kinematics for mechanism links from ODE mechanism state.
 *
 * Mechanism motion is simulated by the ODE plant models in the mechanism
 * systems; this system only places link transforms (visuals and kinematic
 * Jolt colliders) where the mechanism state says they are. No Jolt
 * constraint drives a mechanism.
 */

#pragma once

#include "Core/ECS/Core/System.h"
#include "Core/ECS/Core/Entity.h"

#include <unordered_set>
#include <vector>

namespace FRCBananaSim::Physics::Systems
{
    class JointKinematicsSystem : public Core::ECS::Core::ISystem
    {
    public:
        explicit JointKinematicsSystem(Core::ECS::Core::Scene& scene);
        virtual ~JointKinematicsSystem() override;

        /** Recomputes every jointed link pose from current joint state. */
        virtual void FixedUpdate(double dt) override;

        void RegisterOwnedEntities(const std::vector<Core::ECS::Core::Entity>& entities)
        {
            ownedEntities.insert(entities.begin(), entities.end());
        }

    private:
        std::unordered_set<Core::ECS::Core::Entity> ownedEntities;
    };
}
