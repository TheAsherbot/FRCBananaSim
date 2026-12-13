/**
 * @file RobotOwnershipComponent.h
 * @brief ECS tag component identifying which robot slot owns an assembled entity.
 */

#pragma once

#include <cstdint>

namespace FRCBananaSim::Robot
{
    /**
     * @struct RobotOwnershipComponent
     * @brief Attached to every ECS entity created by RobotAssembler for a given robot slot.
     */
    struct RobotOwnershipComponent
    {
        uint32_t slotIndex = 0; ///< Owning robot slot index [0..5].
    };
}
