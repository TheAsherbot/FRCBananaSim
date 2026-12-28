/**
 * @file IblEnvironment.h
 * @brief Live procedural FRC arena HDR cubemap, optional .hdr equirectangular loader, and split-sum IBL precomputation.
 */

#pragma once

#include "Renderer/ArenaLightingRig.h"
#include "Renderer/RenderSettings.h"
#include "Renderer/ShaderLibrary.h"

#include "Renderer/GlApi.h"
#include <glm/mat4x4.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace FRCBananaSim::Renderer
{
    class IblEnvironment
    {
    public:
        IblEnvironment() = default;
        ~IblEnvironment();

        IblEnvironment(const IblEnvironment&) = delete;
        IblEnvironment& operator=(const IblEnvironment&) = delete;

        bool Initialize(ShaderLibrary& shaders);
        void Shutdown();

        /**
         * @brief Rebuilds the HDR environment, irradiance, and prefilter cubemaps only if settings or lights changed.
         */
        void UpdateIfDirty(const IblSettings& ibl, const std::vector<ArenaLight>& lights, ShaderLibrary& shaders);

        /**
         * @brief Forces an environment rebuild on next update.
         */
        void MarkDirty() { hasEnv_ = false; }

        /**
         * @brief Binds uIrradianceMap (7), uPrefilterMap (8), and uBrdfLut (9).
         */
        void BindForPbrPass() const;

        /**
         * @brief Renders the HDR skybox backdrop into the currently bound HDR FBO.
         */
        void RenderSkybox(const glm::mat4& view, const glm::mat4& proj, const IblSettings& ibl, ShaderLibrary& shaders) const;

        /**
         * @brief Renders the HDR skybox backdrop and screen-space motion vectors (MRT attachment 1).
         */
        void RenderSkyboxWithVelocity(
            const glm::mat4& view,
            const glm::mat4& prevView,
            const glm::mat4& proj,
            const IblSettings& ibl,
            ShaderLibrary& shaders) const;

        GLuint GetEnvCubemap() const { return envCubemap_; }
        GLuint GetIrradianceCubemap() const { return irradianceCubemap_; }
        GLuint GetPrefilterCubemap() const { return prefilterCubemap_; }
        GLuint GetBrdfLut() const { return brdfLut_; }

    private:
        uint64_t ComputeStateSignature(const IblSettings& ibl, const std::vector<ArenaLight>& lights) const;
        void RenderBrdfLut(ShaderLibrary& shaders);
        void RebuildEnvironmentCubemap(const IblSettings& ibl, const std::vector<ArenaLight>& lights, ShaderLibrary& shaders);
        void ConvolveIrradianceAndPrefilter(ShaderLibrary& shaders);

        GLuint captureFbo_ = 0;
        GLuint captureRbo_ = 0;
        GLuint cubeVao_ = 0;
        GLuint cubeVbo_ = 0;
        GLuint quadVao_ = 0;

        GLuint envCubemap_ = 0;
        GLuint irradianceCubemap_ = 0;
        GLuint prefilterCubemap_ = 0;
        GLuint brdfLut_ = 0;
        GLuint customHdrTex_ = 0;
        std::string loadedCustomHdrPath_;

        bool hasEnv_ = false;
        uint64_t lastSignature_ = 0;
    };
}
