/**
 * @file ShaderLibrary.h
 * @brief GLSL 3.30 Core shader compilation, permutation caching, and uniform binding management.
 */

#pragma once

#include "Renderer/RenderSettings.h"

#include <glad/glad.h>

#include <cstdint>
#include <string>
#include <unordered_map>

namespace FRCBananaSim::Renderer
{
    struct PbrShaderKey
    {
        RenderFidelityTier tier = RenderFidelityTier::High;
        ShadowProjectionMode shadowProj = ShadowProjectionMode::HybridCsmPlusSpotAtlas;
        ShadowFilterMode shadowFilter = ShadowFilterMode::RotatedPoisson;
        bool instanced = true;

        bool operator==(const PbrShaderKey& o) const
        {
            return tier == o.tier
                && shadowProj == o.shadowProj
                && shadowFilter == o.shadowFilter
                && instanced == o.instanced;
        }
    };

    struct PbrShaderKeyHash
    {
        size_t operator()(const PbrShaderKey& k) const
        {
            size_t h = static_cast<size_t>(k.tier);
            h = (h * 31u) + static_cast<size_t>(k.shadowProj);
            h = (h * 31u) + static_cast<size_t>(k.shadowFilter);
            h = (h * 31u) + (k.instanced ? 1u : 0u);
            return h;
        }
    };

    class ShaderLibrary
    {
    public:
        ShaderLibrary() = default;
        ~ShaderLibrary();

        ShaderLibrary(const ShaderLibrary&) = delete;
        ShaderLibrary& operator=(const ShaderLibrary&) = delete;

        /**
         * @brief Initializes shared utility programs (shadow depth, VSM blur, IBL precompute, skybox, HDR post-process, debug lines).
         */
        bool InitializeCoreShaders();

        /**
         * @brief Releases all compiled GL shader programs.
         */
        void Shutdown();

        /**
         * @brief Returns (compiling and caching on first use) a PBR forward shader program for the requested permutation.
         */
        GLuint GetPbrProgram(const PbrShaderKey& key);

        /**
         * @brief Returns a depth/moments shadow pass shader program.
         */
        GLuint GetShadowDepthProgram(bool instanced, bool vsmMoments, bool linearDistance);

        GLuint GetVsmBlurProgram() const { return vsmBlurProgram_; }
        GLuint GetArenaEnvProgram() const { return arenaEnvProgram_; }
        GLuint GetEquirectToCubeProgram() const { return equirectToCubeProgram_; }
        GLuint GetIrradianceConvProgram() const { return irradianceConvProgram_; }
        GLuint GetPrefilterEnvProgram() const { return prefilterEnvProgram_; }
        GLuint GetBrdfLutProgram() const { return brdfLutProgram_; }
        GLuint GetSkyboxProgram() const { return skyboxProgram_; }
        GLuint GetBloomExtractProgram() const { return bloomExtractProgram_; }
        GLuint GetBloomBlurProgram() const { return bloomBlurProgram_; }
        GLuint GetPostCompositeProgram() const { return postCompositeProgram_; }
        GLuint GetDebugLineProgram() const { return debugLineProgram_; }

        size_t CachedPbrProgramCount() const { return pbrCache_.size(); }
        const std::string& LastError() const { return lastError_; }

        /**
         * @brief Compiles all (tier x shadowProj x shadowFilter) permutations for verification.
         */
        bool PrecompileAllPbrPermutations(bool instancedOnly = true);

    private:
        GLuint CompileProgram(const std::string& vertSrc, const std::string& fragSrc, const char* label);
        void BindStandardPbrSamplers(GLuint prog);

        std::unordered_map<PbrShaderKey, GLuint, PbrShaderKeyHash> pbrCache_;
        GLuint shadowPrograms_[2][2][2]{}; // [instanced][vsm][linearDist]
        GLuint vsmBlurProgram_ = 0;
        GLuint arenaEnvProgram_ = 0;
        GLuint equirectToCubeProgram_ = 0;
        GLuint irradianceConvProgram_ = 0;
        GLuint prefilterEnvProgram_ = 0;
        GLuint brdfLutProgram_ = 0;
        GLuint skyboxProgram_ = 0;
        GLuint bloomExtractProgram_ = 0;
        GLuint bloomBlurProgram_ = 0;
        GLuint postCompositeProgram_ = 0;
        GLuint debugLineProgram_ = 0;

        std::string lastError_;
    };
}
