/**
 * @file BatteryComponent.h
 * @brief ECS component holding the robot's single shared battery bus.
 */

#pragma once

#include "Actuation/BatteryBus.h"

#include <memory>

namespace FRCBananaSim::Actuation::Components
{
    /**
     * @struct BatteryComponent
     * @brief Singleton-style robot component: the one BatteryBus shared by
     * ElectricalSystem (owner/writer), swerve, and mechanisms (readers).
     */
    struct BatteryComponent
    {
        std::shared_ptr<BatteryBus> bus = std::make_shared<BatteryBus>();
    };
}
