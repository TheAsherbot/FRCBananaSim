/**
 * @file VrSession.h
 * @brief Cross-platform OpenXR session manager (Windows OpenGL PCVR + Android OpenGL ES 3.2 Standalone Quest).
 */

#pragma once

#include "VR/VrTypes.h"

#include <array>
#include <cstdint>
#include <memory>
#include <string>

namespace FRCBananaSim::VR
{
    struct VrSessionInitDesc
    {
        std::string appName = "FRCBananaSim";
        float resolutionScale = 0.85f; ///< Scale applied to recommended per-eye swapchain size [0.5 .. 1.25].
        int hudQuadWidth = 1280;
        int hudQuadHeight = 800;
        // Android-only handles (ignored on Windows PCVR):
        void* androidVm = nullptr;
        void* androidActivity = nullptr;
        void* androidEglConfig = nullptr;
    };

    class VrSession
    {
    public:
        VrSession();
        ~VrSession();

        VrSession(const VrSession&) = delete;
        VrSession& operator=(const VrSession&) = delete;

        static bool IsOpenXrCompiledIn();

        /// Initializes OpenXR instance, HMD system, GL/GLES session, eye swapchains, HUD quad swapchain, and Touch actions.
        bool Initialize(const VrSessionInitDesc& desc = VrSessionInitDesc{});
        void Shutdown();

        bool IsActive() const;
        bool IsSessionRunning() const;
        bool IsFocused() const;
        bool ShouldRenderFrame() const;

        /// Polls OpenXR runtime lifecycle events (headset put on/taken off, exit request).
        /// Returns false if the runtime requested session exit.
        bool PollEvents();

        /// Calls xrWaitFrame + xrBeginFrame. Use as Engine::SetFramePacingCallback when VR is active.
        bool WaitAndBeginFrame();

        /// Locates stereo eyes + head + Touch controllers at predictedDisplayTime and builds world-space eye views.
        bool LocateViewsAndControllers(
            const VrStageAnchor& anchor,
            float nearPlane,
            float farPlane,
            std::array<VrEyeView, 2>& outEyes,
            glm::mat4& outCyclopeanView,
            float& outUnionFovDeg,
            float& outUnionAspect);

        /// Acquires the next swapchain FBO for eyeIdx (0 = left, 1 = right).
        bool AcquireEyeSwapchainFbo(int eyeIdx, uint32_t& outFbo, int& outWidth, int& outHeight, bool& outIsSrgb);
        void ReleaseEyeSwapchain(int eyeIdx);

        /// Acquires the HUD quad swapchain FBO (Solo-HUD mode only).
        bool AcquireHudQuadFbo(uint32_t& outFbo, int& outWidth, int& outHeight);
        void ReleaseHudQuad();

        /// Submits the stereo projection layer (and optionally the HUD quad layer) via xrEndFrame.
        void EndFrame(bool submitHudQuadLayer, const VrHudQuadTransform& hudQuad);

        const VrPose& GetLastHeadPoseStage() const;
        const VrControllerState& GetRightController() const;
        const VrControllerState& GetLeftController() const;
        const VrFrameTelemetry& GetTelemetry() const;
        const std::string& GetLastError() const;

    private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };
}
