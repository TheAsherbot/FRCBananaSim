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

#include "Physics/Components/JointComponent.h"

#include <cstdint>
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
            Core::ECS::Core::Entity maxEntity = 0;
            for (auto e : entities)
            {
                if (e > maxEntity) maxEntity = e;
            }
            if (maxEntity >= ownedMask_.size())
            {
                ownedMask_.resize(static_cast<std::size_t>(maxEntity) + 1, 0);
            }
            for (auto e : entities)
            {
                ownedMask_[e] = 1;
            }
        }

    private:
        bool IsEntityOwned(Core::ECS::Core::Entity entity) const
        {
            return ownedMask_.empty() || (entity < ownedMask_.size() && ownedMask_[entity] != 0);
        }

        struct PendingJoint
        {
            Core::ECS::Core::Entity jointEntity;
            Components::JointComponent* joint;
        };

        std::vector<std::uint8_t> ownedMask_;
        std::vector<PendingJoint> pendingScratch_;
        std::vector<std::uint8_t> childMask_;
        std::vector<std::uint8_t> resolvedMask_;
    };
}
