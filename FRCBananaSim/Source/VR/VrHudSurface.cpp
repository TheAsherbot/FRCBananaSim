/**
 * @file VrHudSurface.cpp
 * @brief Isolated Dear ImGui context rendering into the OpenXR HUD quad swapchain with laser-pointer input.
 */

#include "VR/VrHudSurface.h"
#include "Renderer/GlApi.h"

#include <imgui/imgui.h>
#include <imgui/backend/imgui_impl_opengl3.h>

#include <algorithm>
#include <cmath>

namespace FRCBananaSim::VR
{
    VrHudSurface::~VrHudSurface()
    {
        Shutdown();
    }

    bool VrHudSurface::Initialize(int width, int height)
    {
        Shutdown();
        width_ = std::max(320, width);
        height_ = std::max(240, height);

        ImGuiContext* prevCtx = ImGui::GetCurrentContext();
        vrImGuiCtx_ = ImGui::CreateContext();
        ImGui::SetCurrentContext(vrImGuiCtx_);

        ImGuiIO& io = ImGui::GetIO();
        io.DisplaySize = ImVec2(static_cast<float>(width_), static_cast<float>(height_));
        io.FontGlobalScale = 1.35f; // Slightly larger for crisp VR legibility at 0.85 m distance
        ImGui::StyleColorsDark();
        ImGuiStyle& style = ImGui::GetStyle();
        style.WindowRounding = 8.0f;
        style.FrameRounding = 5.0f;
        style.WindowBorderSize = 1.5f;
        style.Colors[ImGuiCol_WindowBg] = ImVec4(0.06f, 0.07f, 0.10f, 0.92f);

#if FRCBANANASIM_USE_GLES
        const bool ok = ImGui_ImplOpenGL3_Init("#version 300 es");
#else
        const bool ok = ImGui_ImplOpenGL3_Init("#version 330 core");
#endif
        ImGui::SetCurrentContext(prevCtx);
        if (!ok)
        {
            Shutdown();
            return false;
        }
        return true;
    }

    void VrHudSurface::Shutdown()
    {
        if (!vrImGuiCtx_) return;
        ImGuiContext* prevCtx = ImGui::GetCurrentContext();
        ImGui::SetCurrentContext(vrImGuiCtx_);
        ImGui_ImplOpenGL3_Shutdown();
        ImGui::DestroyContext(vrImGuiCtx_);
        vrImGuiCtx_ = nullptr;
        ImGui::SetCurrentContext(prevCtx != vrImGuiCtx_ ? prevCtx : nullptr);
    }

    VrHudRayHit VrHudSurface::IntersectAimRayWithQuad(
        const VrPose& aimPoseStage,
        const VrHudQuadTransform& quad)
    {
        VrHudRayHit res{};
        const glm::vec3 rayOrigin = aimPoseStage.position;
        const glm::vec3 rayDir = glm::normalize(aimPoseStage.orientation * glm::vec3(0.0f, 0.0f, -1.0f));

        // Quad local frame: +X right, +Y up, +Z front normal (facing the driver).
        const glm::vec3 quadNormal = glm::normalize(quad.rotInStage * glm::vec3(0.0f, 0.0f, 1.0f));
        const float denom = glm::dot(rayDir, quadNormal);
        if (std::abs(denom) < 1e-5f) return res;

        const float t = glm::dot(quad.posInStage - rayOrigin, quadNormal) / denom;
        if (t <= 0.02f || t > 5.0f) return res;

        const glm::vec3 hitPos = rayOrigin + rayDir * t;
        const glm::vec3 local = glm::inverse(quad.rotInStage) * (hitPos - quad.posInStage);

        const float halfW = 0.5f * std::max(0.05f, quad.sizeMeters.x);
        const float halfH = 0.5f * std::max(0.05f, quad.sizeMeters.y);
        if (std::abs(local.x) > halfW || std::abs(local.y) > halfH) return res;

        res.hit = true;
        res.distanceM = t;
        res.hitPosStage = hitPos;
        res.uv.x = (local.x / quad.sizeMeters.x) + 0.5f;
        res.uv.y = 0.5f - (local.y / quad.sizeMeters.y); // ImGui Y=0 at top
        return res;
    }

    void VrHudSurface::RenderHudQuad(
        uint32_t targetFbo,
        int width,
        int height,
        float dtSeconds,
        const VrControllerState& controller,
        const VrHudQuadTransform& quad,
        const std::function<void()>& buildUiFn)
    {
        if (!vrImGuiCtx_ || targetFbo == 0) return;

        ImGuiContext* prevCtx = ImGui::GetCurrentContext();
        ImGui::SetCurrentContext(vrImGuiCtx_);

        ImGuiIO& io = ImGui::GetIO();
        io.DisplaySize = ImVec2(static_cast<float>(width), static_cast<float>(height));
        io.DeltaTime = std::clamp(dtSeconds, 1.0f / 240.0f, 0.1f);

        lastHit_ = (controller.active && controller.aimPoseValid)
            ? IntersectAimRayWithQuad(controller.aimPoseStage, quad)
            : VrHudRayHit{};

        if (lastHit_.hit)
        {
            io.AddMousePosEvent(lastHit_.uv.x * static_cast<float>(width),
                                lastHit_.uv.y * static_cast<float>(height));
            io.AddMouseButtonEvent(0, controller.triggerPressed);
            if (std::abs(controller.thumbstick.y) > 0.2f)
            {
                io.AddMouseWheelEvent(0.0f, controller.thumbstick.y * dtSeconds * 6.0f);
            }
            io.MouseDrawCursor = true;
        }
        else
        {
            io.AddMouseButtonEvent(0, false);
            io.MouseDrawCursor = false;
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui::NewFrame();

        if (buildUiFn)
        {
            buildUiFn();
        }

        ImGui::Render();

        GLint prevFbo = 0;
        GLint prevVp[4]{};
        glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFbo);
        glGetIntegerv(GL_VIEWPORT, prevVp);

        glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(targetFbo));
        glViewport(0, 0, width, height);
        glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(prevFbo));
        glViewport(prevVp[0], prevVp[1], prevVp[2], prevVp[3]);

        ImGui::SetCurrentContext(prevCtx);
    }
}
