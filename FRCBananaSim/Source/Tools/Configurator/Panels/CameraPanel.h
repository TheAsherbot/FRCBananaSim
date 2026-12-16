/**
 * @file CameraPanel.h
 * @brief Subsystem inspector panel for onboard cameras, optics calibration, SystemCore USB streams, and pipelines.
 */

#pragma once

#include <string>

namespace FRCBananaSim::Tools::Configurator
{
    class ConfiguratorState;

    /**
     * @class CameraPanel
     * @brief Editor for sidecar.cameras[] covering dedicated Limelights, SystemCore USB cameras, and driver USB webcams.
     */
    class CameraPanel
    {
    public:
        CameraPanel() = default;

        /**
         * @brief Renders the Cameras & Vision configuration panel.
         * @param state Active configurator state.
         */
        void Render(ConfiguratorState& state);

    private:
        char calibPathBuf_[260]{ "" };
        std::string calibStatus_;
        bool preserveWorldOnRelink_{ true };
        int newPipeIdx_{ 1 };
    };
}
