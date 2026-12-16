/**
 * @file VisualStudioPanel.h
 * @brief Two-tier ImGui Visual & Lighting Studio UI (Quick Setup with tooltips, Materials & Overrides, Expert & Individual Light pop-out).
 */

#pragma once

#include "Renderer/Renderer.h"

#include <string>

namespace FRCBananaSim::Renderer::UI
{
    class VisualStudioPanel
    {
    public:
        VisualStudioPanel() = default;

        bool IsStudioOpen() const { return studioOpen_; }
        void SetStudioOpen(bool open) { studioOpen_ = open; }
        bool IsIndividualLightsOpen() const { return individualLightsOpen_; }
        void SetIndividualLightsOpen(bool open) { individualLightsOpen_ = open; }

        /**
         * @brief Renders the compact top ImGui Main Menu Bar (View -> Visual & Lighting Studio, Presets, Quality Pill).
         */
        void DrawMainMenuBar(Renderer& renderer, bool* limelightStudioOpen = nullptr);

        /**
         * @brief Renders the main Visual & Lighting Studio window and optional Individual Light Editor pop-out.
         * @param outRobotGlbToggleChanged Set to true if the user toggled "Render Robot CAD GLBs".
         */
        void Draw(
            Renderer& renderer,
            const std::string& activeFieldKey,
            const std::string& activeRobotKey,
            bool* outRobotGlbToggleChanged = nullptr);

    private:
        void DrawQuickSetupTab(Renderer& renderer, bool* outRobotGlbToggleChanged);
        void DrawMaterialsTab(Renderer& renderer, const std::string& activeFieldKey, const std::string& activeRobotKey);
        void DrawExpertDiagnosticsTab(Renderer& renderer);
        void DrawIndividualLightsWindow(Renderer& renderer);

        bool studioOpen_ = false;
        bool individualLightsOpen_ = false;
        std::string selectedMaterialKey_;
        std::string statusBanner_;
        double statusBannerTimer_ = 0.0;
        char hdrPathBuf_[512]{};
        bool hdrBufInitialized_ = false;
    };
}
