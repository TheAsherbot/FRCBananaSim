/**
 * @file ShadowSystem.h
 * @brief Multi-mode GPU shadow backend (CSM, Multi-Spot Atlas, Point Cubemaps, Hybrid, Hard/PCF/Poisson/PCSS/VSM).
 */

#pragma once

#include "Renderer/ArenaLightingRig.h"
#include "Renderer/RenderSettings.h"
#include "Renderer/ShaderLibrary.h"

#include "Renderer/GlApi.h"
#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include <array>
#include <functional>
#include <vector>

namespace FRCBananaSim::Renderer
{
    struct ShadowRenderPassInfo
    {
        glm::mat4 lightViewProj{ 1.0f };
        glm::vec3 lightPos{ 0.0f };
        float lightFar = 32.0f;
        bool linearDistance = false;
        bool vsmMoments = false;
    };

    class ShadowSystem
    {
    public:
        static constexpr int kMaxCsmCascades = 4;
        static constexpr int kMaxSpotShadows = 16;
        static constexpr int kMaxPointShadows = 4;

        ShadowSystem() = default;
        ~ShadowSystem();

        ShadowSystem(const ShadowSystem&) = delete;
        ShadowSystem& operator=(const ShadowSystem&) = delete;

        bool Initialize();
        void Shutdown();

        /**
         * @brief Computes shadow matrices, assigns shadow slots to lights, and invokes drawSceneFn for each active shadow pass.
         */
        void RenderShadows(
            const ShadowSettings& settings,
            const glm::mat4& cameraView,
            float cameraFovDeg,
            float cameraAspect,
            float cameraNear,
            const glm::vec3& keyLightDir,
            const std::vector<ArenaLight>& lights,
            ShaderLibrary& shaders,
            const std::function<void(const ShadowRenderPassInfo&, GLuint shadowProgInstanced, GLuint shadowProgStatic)>& drawSceneFn);

        /**
         * @brief Binds shadow textures (units 10..15) and uploads shadow matrices/params using cached uniform locations.
         */
        void BindForPbrPass(const PbrUniformLocs& loc, const ShadowSettings& settings) const;

        int GetLightShadowSlot(int lightIndex) const;
        int GetLastPassCount() const { return lastPassCount_; }

    private:
        void EnsureResources(const ShadowSettings& settings);
        void DestroyResources();
        void ComputeCsmMatrices(
            const ShadowSettings& settings,
            const glm::mat4& cameraView,
            float cameraFovDeg,
            float cameraAspect,
            float cameraNear,
            const glm::vec3& keyLightDir);
        void BlurVsmTexture2D(GLuint targetTex, GLuint scratchTex, int texW, int texH, const glm::vec4& rect, ShaderLibrary& shaders);

        GLuint shadowFbo_ = 0;
        GLuint dummyQuadVao_ = 0;

        // CSM resources
        GLuint csmDepthArray_ = 0;
        GLuint csmVsmArray_ = 0;
        GLuint csmVsmScratch_ = 0;
        int csmRes_ = 0;
        int csmLayers_ = 0;

        // Spot atlas resources
        GLuint spotDepthAtlas_ = 0;
        GLuint spotVsmAtlas_ = 0;
        GLuint spotVsmScratch_ = 0;
        int spotRes_ = 0;

        // Point cubemap resources (4 individual cubemaps for GL 3.3 Core compatibility)
        std::array<GLuint, kMaxPointShadows> pointCubemaps_{};
        GLuint pointDepthRbo_ = 0;
        int pointRes_ = 0;

        bool allocatedVsm_ = false;
        ShadowProjectionMode allocatedProj_ = ShadowProjectionMode::Off;

        // Per-frame computed state
        int activeCsmCount_ = 0;
        std::array<glm::mat4, kMaxCsmCascades> csmMatrices_{};
        glm::vec4 csmSplits_{ 6.0f, 14.0f, 26.0f, 40.0f };
        float csmTexelSize_ = 1.0f / 2048.0f;

        int activeSpotCount_ = 0;
        std::array<glm::mat4, kMaxSpotShadows> spotMatrices_{};
        std::array<glm::vec4, kMaxSpotShadows> spotAtlasRects_{};
        float spotAtlasTexelSize_ = 1.0f / 2048.0f;

        int activePointCount_ = 0;
        std::array<glm::vec4, kMaxPointShadows> pointPosRange_{};

        std::array<int, 24> lightShadowSlot_{};
        int lastPassCount_ = 0;
    };
}
