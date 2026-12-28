/**
 * @file LimelightStudioPanel.h
 * @brief Dockable 3-tab Limelight Vision Studio: Live Preview & GT Error, Pipeline & Latency Tuning
 *        (with Binary HSV Mask Preview & ONNX), and ImPlot Validation & Stress Suite.
 */

#pragma once

#include "Renderer/CameraOptics.h"
#include "Renderer/Renderer.h"
#include "Vision/LimelightHttpServer.h"
#include "Vision/LimelightNT4Bridge.h"
#include "Vision/LimelightProfileStore.h"
#include "Vision/VisionSystem.h"
#include "Vision/VisionValidationRunner.h"

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace FRCBananaSim::Renderer::UI
{
    class LimelightStudioPanel
    {
    public:
        LimelightStudioPanel() = default;
        ~LimelightStudioPanel();

        bool IsOpen() const { return open_; }
        void SetOpen(bool open) { open_ = open; }
        bool* OpenPtr() { return &open_; }

        bool ShowGhostRobotPose() const { return showGhostPose_; }
        int SelectedCameraIndex() const { return selectedCamIdx_; }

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
            Vision::VisionPipelineMode& ioVisionMode,
            Vision::VisionThreadingMode& ioThreadingMode,
            bool* outNt4ConfigChanged = nullptr);

    private:
        void UploadDebugMaskTexture(const std::vector<uint8_t>& rgba, int width, int height);
        void ReleaseDebugMaskTexture();

        bool open_ = false;
        int selectedCamIdx_ = 0;
        bool showOverlay_ = true;
        bool showGhostPose_ = true;
        bool showBinaryMaskPreview_ = false;
        char nt4HostBuf_[128]{ "127.0.0.1" };
        bool nt4BufSynced_ = false;
        std::string statusBanner_;

        uint32_t maskTexId_ = 0;
        int maskTexW_ = 0;
        int maskTexH_ = 0;

        char onnxModelBuf_[384]{ "" };
        char onnxLabelsBuf_[384]{ "" };
        int syncedPipeSlot_ = -1;
        int syncedCamForBuf_ = -1;

        std::vector<Vision::ValidationSweepReport> validationReports_;
        int selectedReportIdx_ = 0;
        std::string validationExportStatus_;
    };
}
