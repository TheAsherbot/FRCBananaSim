/**
 * @file FlywheelSystem.h
 * @brief System driving 1D high-RPM flywheel dynamics, chassis recoil, and visual render synchronization.
 */

#pragma once

#include "Core/ECS/Core/System.h"
#include "Core/ECS/Core/Entity.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Physics/JoltContext.h"
#include <cstdint>
#include <vector>

namespace FRCBananaSim::Robot::Mechanisms::Systems
{
    /**
     * @class FlywheelSystem
     * @brief FixedUpdate and RenderUpdate system sub-stepping 1D semi-implicit flywheel ODEs and applying recoil.
     */
    class FlywheelSystem : public Core::ECS::Core::ISystem
    {
    public:
        /**
         * @brief Constructs the flywheel simulation system.
         * @param scene Reference to the governing ECS scene.
         * @param jolt Optional pointer to JoltContext for applying recoil torque to parent rigid bodies.
         */
        FlywheelSystem(Core::ECS::Core::Scene& scene, Physics::JoltContext* jolt = nullptr);

        /**
         * @brief Virtual destructor.
         */
        virtual ~FlywheelSystem() override;

        /**
         * @brief Advances flywheel rotational ODEs across fixed timestep dt using sub-steps and applies recoil.
         * @param dt Timestep duration in seconds (typically 0.005 s).
         */
        virtual void FixedUpdate(double dt) override;
        void FixedUpdate(double dt, bool syncVisual, bool applyRecoilToJolt = true);

        /**
         * @brief Synchronizes flywheel visual rotation quaternion in RenderUpdate.
         */
        virtual void RenderUpdate() override;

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
            flywheelCacheDirty = true;
        }

    private:
        bool IsEntityOwned(Core::ECS::Core::Entity entity) const
        {
            return ownedMask.empty() || (entity < ownedMask.size() && ownedMask[entity] != 0);
        }

        void RefreshFlywheelCacheIfNeeded();

        std::vector<std::uint8_t> ownedMask;
        std::vector<Core::ECS::Core::Entity> ownedEntities_;
        std::vector<Core::ECS::Core::Entity> ownedFlywheels;
        std::size_t cachedFlywheelCount = 0;
        bool flywheelCacheDirty = true;

        void UpdateFlywheel(Components::FlywheelComponent& flywheel, double dt, bool syncVisual, bool applyRecoilToJolt);

        Physics::JoltContext* joltContext;
    };
}