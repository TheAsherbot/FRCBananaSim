/**
 * @file NetPanel.h
 * @brief Inspector panel for nets / flexible covers stretched between
 * ordered anchor stations on robot links.
 */

#pragma once

namespace FRCBananaSim::Tools::Configurator
{
    class ConfiguratorState;

    /**
     * @class NetPanel
     * @brief Edits sidecar.nets: add/remove nets and stations, pick anchor
     * links, and tune segment count, thickness, sag, and material. Anchor
     * points are edited in link-local robot frame (X right, Y up, Z front)
     * and stored as link-local NWU, matching the sensor panel convention.
     */
    class NetPanel
    {
    public:
        NetPanel() = default;

        /**
         * @brief Renders the net configuration form in the active ImGui window.
         * @param state Active configurator document state.
         */
        void Render(ConfiguratorState& state);
    };
}
