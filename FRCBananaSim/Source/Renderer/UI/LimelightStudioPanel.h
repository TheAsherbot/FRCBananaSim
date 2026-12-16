/**
 * @file LimelightStudioPanel.h
 * @brief ImGui UI panel for Block 10 simulated Limelight cameras, optics/distortion/blur controls, live camera feed, and NT4 status.
 */

#pragma once

#include "Bridge/LimelightNT4Server.h"
#include "Renderer/CameraOptics.h"
#include "Renderer/Renderer.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace FRCBananaSim::Renderer::UI
{
    class LimelightStudioPanel
    {
    public:
        LimelightStudioPanel() = default;

        bool IsOpen() const { return open_; }
        void SetOpen(bool open) { open_ = open; }
        bool* OpenPtr() { return &open_; }

        void Draw(
            Renderer& renderer,
            CameraSystemStore& store,
            Bridge::LimelightNT4Publisher& nt4Publisher,
            const std::unordered_map<std::string, Bridge::LimelightMeasurement>& latestMeasurements,
            const std::vector<std::string>& availableRobotLinks,
            bool* outNt4ConfigChanged = nullptr);

    private:
        bool open_ = false;
        int selectedCamIdx_ = 0;
        bool showOverlay_ = true;
        char calibPathBuf_[512]{};
        char newCamNameBuf_[64] = "limelight-2";
        std::string statusBanner_;
        double statusTimer_ = 0.0;
    };
}
