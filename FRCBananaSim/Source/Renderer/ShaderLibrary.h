/**
 * @file ShaderLibrary.h
 * @brief GLSL 3.30 Core shader compilation, permutation caching, and cached uniform locations.
 */

#pragma once

#include "Renderer/RenderSettings.h"

#include "Renderer/GlApi.h"

#include <cstdint>
#include <string>
#include <unordered_map>

namespace FRCBananaSim::Renderer
{
    struct PbrShaderKey
    {
        RenderFidelityTier tier = RenderFidelityTier::LowLegacy;
        ShadowProjectionMode shadowProj = ShadowProjectionMode::Off;
        ShadowFilterMode shadowFilter = ShadowFilterMode::Hard;
        bool instanced = true;
        bool writeVelocity = false;

        bool operator==(const PbrShaderKey& o) const
        {
            return tier == o.tier
                && shadowProj == o.shadowProj
                && shadowFilter == o.shadowFilter
                && instanced == o.instanced
                && writeVelocity == o.writeVelocity;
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
            h = (h * 31u) + (k.writeVelocity ? 2u : 0u);
            return h;
        }
    };

    struct PbrUniformLocs
    {
        GLint uModel = -1;
        GLint uPrevModel = -1;
        GLint uNormalMat = -1;
        GLint uColorTint = -1;
        GLint uViewProj = -1;
        GLint uPrevViewProj = -1;
        GLint uHasPrevModels = -1;
        GLint uView = -1;
        GLint uCamPos = -1;
        GLint uTimeS = -1;

        GLint uBaseColorFactor = -1;
        GLint uMetallicFactor = -1;
        GLint uRoughnessFactor = -1;
        GLint uEmissiveFactor = -1;
        GLint uEmissiveStrength = -1;
        GLint uClearcoatFactor = -1;
        GLint uClearcoatRoughnessFactor = -1;
        GLint uIor = -1;
        GLint uSpecularFactor = -1;
        GLint uSpecularColorFactor = -1;
        GLint uNormalScale = -1;
        GLint uOcclusionStrength = -1;
        GLint uAlphaCutoff = -1;
        GLint uAlphaMode = -1;
        GLint uUnlit = -1;
        GLint uDoubleSided = -1;
        GLint uWearCategory = -1;
        GLint uScratchMultiplier = -1;
        GLint uCarpetWeaveStrength = -1;
        GLint uAllianceLink = -1;

        GLint uHasBaseColorMap = -1;
        GLint uHasMetRoughMap = -1;
        GLint uHasNormalMap = -1;
        GLint uHasOcclusionMap = -1;
        GLint uHasEmissiveMap = -1;
        GLint uHasClearcoatMap = -1;
        GLint uHasClearcoatNormalMap = -1;
        GLint uBaseColorTransform = -1;

        GLint uLightCount = -1;
        GLint uLightPosRange = -1;
        GLint uLightDirCosOut = -1;
        GLint uLightColorInt = -1;
        GLint uLightCosInRadSlot = -1;
        GLint uKeyDir = -1;
        GLint uKeyColor = -1;

        GLint uAllianceEmissiveMode = -1;
        GLint uMatchActiveColor = -1;
        GLint uAllianceCustomColor = -1;
        GLint uAllianceEmissiveStrength = -1;
        GLint uAlliancePulse = -1;

        GLint uWearIntensity = -1;
        GLint uScratchScale = -1;
        GLint uScuffScale = -1;
        GLint uWearMask = -1;
        GLint uDiagnosticMode = -1;
        GLint uIblEnabled = -1;
        GLint uIblIntensity = -1;

        GLint uCsmCount = -1;
        GLint uCsmMatrices = -1;
        GLint uCsmSplits = -1;
        GLint uCsmTexelSize = -1;
        GLint uSpotCount = -1;
        GLint uSpotMatrices = -1;
        GLint uSpotAtlasRects = -1;
        GLint uSpotAtlasTexelSize = -1;
        GLint uPointCount = -1;
        GLint uPointPosRange = -1;
        GLint uShadowBias = -1;
        GLint uShadowNormalBias = -1;
        GLint uPcssLightSizeScale = -1;
        GLint uVsmBleedReduction = -1;
    };

    struct CommonUniformLocs
    {
        // vsmBlur
        GLint vsmSourceTex = -1;
        GLint vsmTileRect = -1;
        GLint vsmTexelOffset = -1;

        // skybox & skyboxVel
        GLint skyboxRotViewProj = -1;
        GLint skyboxExposure = -1;
        GLint skyboxEnvMap = -1;
        GLint skyboxVelRotViewProj = -1;
        GLint skyboxVelPrevRotViewProj = -1;
        GLint skyboxVelExposure = -1;
        GLint skyboxVelEnvMap = -1;

        // sceneTri & sceneTriVel
        GLint sceneTriViewProj = -1;
        GLint sceneTriVelViewProj = -1;
        GLint sceneTriVelPrevViewProj = -1;

        // debugLine
        GLint debugLineView = -1;
        GLint debugLineProjection = -1;

        // bloomExtract & bloomBlur
        GLint bloomExtractHdrColor = -1;
        GLint bloomExtractThreshold = -1;
        GLint bloomBlurSource = -1;
        GLint bloomBlurTexelOffset = -1;

        // postComposite
        GLint postHdrColor = -1;
        GLint postBloomColor = -1;
        GLint postToneMapMode = -1;
        GLint postExposure = -1;
        GLint postBloomIntensity = -1;
        GLint postGamma = -1;

        // velTile & velNeighborMax
        GLint velTileVelocityTex = -1;
        GLint velTileInputSize = -1;
        GLint velNbTileTex = -1;
        GLint velNbTileSize = -1;

        // cameraOptics
        GLint optHdrColor = -1;
        GLint optVelocityTex = -1;
        GLint optBloomColor = -1;
        GLint optVelMaxTex = -1;
        GLint optResolution = -1;
        GLint optOverscanSize = -1;
        GLint optFocal = -1;
        GLint optPrincipal = -1;
        GLint optOverscanPrincipal = -1;
        GLint optDistK123 = -1;
        GLint optDistP12 = -1;
        GLint optEnableDistortion = -1;
        GLint optEnableMotionBlur = -1;
        GLint optMotionBlurSamples = -1;
        GLint optRollingShutterEnabled = -1;
        GLint optRollingShutterReadoutMs = -1;
        GLint optExposureMs = -1;
        GLint optAutoNormalizeExposure = -1;
        GLint optReferenceExposureMs = -1;
        GLint optExposureCompEv = -1;
        GLint optGainDb = -1;
        GLint optBlackLevel = -1;
        GLint optShotNoiseStrength = -1;
        GLint optSensorNoiseStdDev = -1;
        GLint optMonochromeNoise = -1;
        GLint optNoiseSeed = -1;
        GLint optToneMapMode = -1;
        GLint optBloomIntensity = -1;
        GLint optGamma = -1;

        // lumaFlip
        GLint lumaSourceTex = -1;
    };

    struct ShadowUniformLocs
    {
        GLint uModel = -1;
        GLint uLightViewProj = -1;
        GLint uLightPos = -1;
        GLint uLightFar = -1;
        GLint uAlphaMode = -1;
        GLint uAlphaCutoff = -1;
        GLint uBaseAlpha = -1;
        GLint uBaseColorMap = -1;
        GLint uHasBaseColorMap = -1;
    };

    class ShaderLibrary
    {
    public:
        ShaderLibrary() = default;
        ~ShaderLibrary();

        ShaderLibrary(const ShaderLibrary&) = delete;
        ShaderLibrary& operator=(const ShaderLibrary&) = delete;

        bool InitializeCoreShaders();
        void Shutdown();

        GLuint GetPbrProgram(const PbrShaderKey& key);
        const PbrUniformLocs& GetPbrUniformLocs(GLuint prog) const;

        GLuint GetShadowDepthProgram(bool instanced, bool vsmMoments, bool linearDistance);
        const ShadowUniformLocs& GetShadowUniformLocs(GLuint prog) const;

        GLuint GetVsmBlurProgram() const { return vsmBlurProgram_; }
        GLuint GetArenaEnvProgram() const { return arenaEnvProgram_; }
        GLuint GetEquirectToCubeProgram() const { return equirectToCubeProgram_; }
        GLuint GetIrradianceConvProgram() const { return irradianceConvProgram_; }
        GLuint GetPrefilterEnvProgram() const { return prefilterEnvProgram_; }
        GLuint GetBrdfLutProgram() const { return brdfLutProgram_; }
        GLuint GetSkyboxProgram(bool writeVelocity = false) const { return writeVelocity ? skyboxVelProgram_ : skyboxProgram_; }
        GLuint GetSceneTriProgram(bool writeVelocity = false) const { return writeVelocity ? sceneTriVelProgram_ : sceneTriProgram_; }
        GLuint GetCameraOpticsProgram() const { return cameraOpticsProgram_; }
        GLuint GetVelTileProgram() const { return velTileProgram_; }
        GLuint GetVelNeighborMaxProgram() const { return velNeighborMaxProgram_; }
        GLuint GetBloomExtractProgram() const { return bloomExtractProgram_; }
        GLuint GetBloomBlurProgram() const { return bloomBlurProgram_; }
        GLuint GetPostCompositeProgram() const { return postCompositeProgram_; }
        GLuint GetDebugLineProgram() const { return debugLineProgram_; }
        GLuint GetLumaFlipProgram() const { return lumaFlipProgram_; }
        const CommonUniformLocs& GetCommonUniformLocs() const { return commonUniforms_; }

        size_t CachedPbrProgramCount() const { return pbrCache_.size(); }
        const std::string& LastError() const { return lastError_; }

        bool PrecompileAllPbrPermutations(bool instancedOnly = true);

    private:
        GLuint CompileProgram(const std::string& vertSrc, const std::string& fragSrc, const char* label);
        void BindStandardPbrSamplers(GLuint prog);
        void CachePbrUniforms(GLuint prog);
        void CacheShadowUniforms(GLuint prog);

        std::unordered_map<PbrShaderKey, GLuint, PbrShaderKeyHash> pbrCache_;
        std::unordered_map<GLuint, PbrUniformLocs> pbrUniformCache_;
        std::unordered_map<GLuint, ShadowUniformLocs> shadowUniformCache_;
        GLuint shadowPrograms_[2][2][2]{};
        GLuint vsmBlurProgram_ = 0;
        GLuint arenaEnvProgram_ = 0;
        GLuint equirectToCubeProgram_ = 0;
        GLuint irradianceConvProgram_ = 0;
        GLuint prefilterEnvProgram_ = 0;
        GLuint brdfLutProgram_ = 0;
        GLuint skyboxProgram_ = 0;
        GLuint skyboxVelProgram_ = 0;
        GLuint sceneTriProgram_ = 0;
        GLuint sceneTriVelProgram_ = 0;
        GLuint cameraOpticsProgram_ = 0;
        GLuint velTileProgram_ = 0;
        GLuint velNeighborMaxProgram_ = 0;
        GLuint bloomExtractProgram_ = 0;
        GLuint bloomBlurProgram_ = 0;
        GLuint postCompositeProgram_ = 0;
        GLuint debugLineProgram_ = 0;
        GLuint lumaFlipProgram_ = 0;
        CommonUniformLocs commonUniforms_{};

        std::string lastError_;
    };
}
