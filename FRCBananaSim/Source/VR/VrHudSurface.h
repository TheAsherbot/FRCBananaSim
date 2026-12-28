/**
 * @file VrHudSurface.h
 * @brief Dedicated offscreen Dear ImGui context + Touch controller laser-pointer interaction
 *        for the Solo-HUD virtual Driver Station quad layer in VR.
 */

#pragma once

#include "VR/VrTypes.h"

#include <cstdint>
#include <functional>

struct ImGuiContext;

namespace FRCBananaSim::VR
{
    struct VrHudRayHit
    {
        bool hit = false;
        glm::vec2 uv{ 0.5f, 0.5f };        ///< [0..1] in ImGui coordinates (0,0 top-left).
        glm::vec3 hitPosStage{ 0.0f };
        float distanceM = 0.0f;
    };

    class VrHudSurface
    {
    public:
        VrHudSurface() = default;
        ~VrHudSurface();

        VrHudSurface(const VrHudSurface&) = delete;
        VrHudSurface& operator=(const VrHudSurface&) = delete;

        bool Initialize(int width = 1280, int height = 800);
        void Shutdown();
        bool IsInitialized() const { return vrImGuiCtx_ != nullptr; }

        /// Computes ray-quad intersection in OpenXR Stage space for laser-pointer clicking.
        static VrHudRayHit IntersectAimRayWithQuad(
            const VrPose& aimPoseStage,
            const VrHudQuadTransform& quad);

        /// Renders Dear ImGui UI (via buildUiFn) into targetFbo using the isolated VR ImGui context,
        /// restoring the caller's previous ImGuiContext* automatically.
        void RenderHudQuad(
            uint32_t targetFbo,
            int width,
            int height,
            float dtSeconds,
            const VrControllerState& controller,
            const VrHudQuadTransform& quad,
            const std::function<void()>& buildUiFn);

        const VrHudRayHit& LastRayHit() const { return lastHit_; }

    private:
        ImGuiContext* vrImGuiCtx_ = nullptr;
        int width_ = 1280;
        int height_ = 800;
        VrHudRayHit lastHit_{};
    };
}
