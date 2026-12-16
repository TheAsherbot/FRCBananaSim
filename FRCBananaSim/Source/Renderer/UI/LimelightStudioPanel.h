/**
 * @file LimelightStudioPanel.h
 * @brief Dockable Camera & Vision Preview ImGui window (live GPU feed, overlays, SystemCore CPU load, NT4 & Web UI controls).
 */

#pragma once

#include "Renderer/CameraOptics.h"
#include "Renderer/Renderer.h"
#include "Vision/LimelightHttpServer.h"
#include "Vision/LimelightNT4Bridge.h"
#include "Vision/LimelightProfileStore.h"
#include "Vision/VisionSystem.h"

#include <filesystem>
#include <string>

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
            Vision::VisionSystem& visionSystem,
            Vision::LimelightProfileStore& profileStore,
            const std::filesystem::path& profileStorePath,
            const std::string& robotKey,
            Vision::LimelightNT4Bridge& nt4Bridge,
            const Vision::LimelightHttpServer& httpServer,
            bool& ioNt4ServerMode,
            std::string& ioNt4Host,
            uint16_t& ioNt4Port,
            bool& ioOcclusionRaycast,
            bool* outNt4ConfigChanged = nullptr);

    private:
        bool open_ = false;
        int selectedCamIdx_ = 0;
        bool showOverlay_ = true;
        bool showRawDistorted_ = true;
        char nt4HostBuf_[128]{ "127.0.0.1" };
        bool nt4BufSynced_ = false;
        std::string statusBanner_;
    };
}
