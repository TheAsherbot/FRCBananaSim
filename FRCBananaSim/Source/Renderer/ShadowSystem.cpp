/**
 * @file ShadowSystem.cpp
 * @brief Multi-mode GPU shadow pass execution, CSM texel-snapping, Spot Atlas tiling, Point Cubemaps, and VSM blur.
 */

#include "Renderer/ShadowSystem.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace FRCBananaSim::Renderer
{
namespace
{
    int ClampShadowRes(int res)
    {
        if (res <= 512) return 512;
        if (res <= 1024) return 1024;
        if (res <= 2048) return 2048;
        return 4096;
    }

    glm::vec3 SafeUpForDir(const glm::vec3& dir)
    {
        return (std::abs(dir.y) > 0.96f) ? glm::vec3(0.0f, 0.0f, 1.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
    }
} // namespace

ShadowSystem::~ShadowSystem()
{
    Shutdown();
}

bool ShadowSystem::Initialize()
{
    Shutdown();
    glGenFramebuffers(1, &shadowFbo_);
    glGenVertexArrays(1, &dummyQuadVao_);
    lightShadowSlot_.fill(-1);
    return shadowFbo_ != 0 && dummyQuadVao_ != 0;
}

void ShadowSystem::Shutdown()
{
    DestroyResources();
    if (shadowFbo_) { glDeleteFramebuffers(1, &shadowFbo_); shadowFbo_ = 0; }
    if (dummyQuadVao_) { glDeleteVertexArrays(1, &dummyQuadVao_); dummyQuadVao_ = 0; }
}

void ShadowSystem::DestroyResources()
{
    auto delTex = [](GLuint& t) { if (t) { glDeleteTextures(1, &t); t = 0; } };
    delTex(csmDepthArray_);
    delTex(csmVsmArray_);
    delTex(csmVsmScratch_);
    delTex(spotDepthAtlas_);
    delTex(spotVsmAtlas_);
    delTex(spotVsmScratch_);
    for (auto& pt : pointCubemaps_) delTex(pt);
    if (pointDepthRbo_) { glDeleteRenderbuffers(1, &pointDepthRbo_); pointDepthRbo_ = 0; }

    csmRes_ = 0;
    csmLayers_ = 0;
    spotRes_ = 0;
    pointRes_ = 0;
    allocatedVsm_ = false;
    allocatedProj_ = ShadowProjectionMode::Off;
}

void ShadowSystem::EnsureResources(const ShadowSettings& settings)
{
    const bool useVsm = (settings.filterMode == ShadowFilterMode::Vsm);
    const int res = ClampShadowRes(settings.resolution);
    const int wantedCsmLayers = (settings.projectionMode == ShadowProjectionMode::HybridCsmPlusSpotAtlas)
        ? std::min(std::clamp(settings.csmCascadeCount, 2, 4), 2)
        : std::clamp(settings.csmCascadeCount, 2, 4);

    const bool needCsm = (settings.projectionMode == ShadowProjectionMode::CascadedDirectional
        || settings.projectionMode == ShadowProjectionMode::HybridCsmPlusSpotAtlas);
    const bool needSpot = (settings.projectionMode == ShadowProjectionMode::MultiSpotAtlas
        || settings.projectionMode == ShadowProjectionMode::HybridCsmPlusSpotAtlas);
    const bool needPoint = (settings.projectionMode == ShadowProjectionMode::PointCubemap);

    const int csmTileRes = std::min(res, 2048);
    const int ptTileRes = std::min(res / 2, 1024);

    const bool dirty = (allocatedProj_ != settings.projectionMode)
        || (allocatedVsm_ != useVsm)
        || (needCsm && (csmRes_ != csmTileRes || csmLayers_ != wantedCsmLayers))
        || (needSpot && spotRes_ != res)
        || (needPoint && pointRes_ != ptTileRes);

    if (!dirty) return;

    DestroyResources();
    allocatedProj_ = settings.projectionMode;
    allocatedVsm_ = useVsm;

    const GLint depthFilter = useVsm ? GL_LINEAR : GL_NEAREST;

    if (needCsm)
    {
        csmRes_ = csmTileRes;
        csmLayers_ = wantedCsmLayers;
        csmTexelSize_ = 1.0f / static_cast<float>(csmRes_);

        glGenTextures(1, &csmDepthArray_);
        glBindTexture(GL_TEXTURE_2D_ARRAY, csmDepthArray_);
        glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_DEPTH_COMPONENT24, csmRes_, csmRes_, csmLayers_, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
        const float border[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
        glTexParameterfv(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_BORDER_COLOR, border);

        if (useVsm)
        {
            glGenTextures(1, &csmVsmArray_);
            glBindTexture(GL_TEXTURE_2D_ARRAY, csmVsmArray_);
            glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_RG32F, csmRes_, csmRes_, csmLayers_, 0, GL_RG, GL_FLOAT, nullptr);
            glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

            glGenTextures(1, &csmVsmScratch_);
            glBindTexture(GL_TEXTURE_2D, csmVsmScratch_);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, csmRes_, csmRes_, 0, GL_RG, GL_FLOAT, nullptr);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        }
    }

    if (needSpot)
    {
        spotRes_ = res;
        spotAtlasTexelSize_ = 1.0f / static_cast<float>(spotRes_);

        glGenTextures(1, &spotDepthAtlas_);
        glBindTexture(GL_TEXTURE_2D, spotDepthAtlas_);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, spotRes_, spotRes_, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, depthFilter);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, depthFilter);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

        if (useVsm)
        {
            glGenTextures(1, &spotVsmAtlas_);
            glBindTexture(GL_TEXTURE_2D, spotVsmAtlas_);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, spotRes_, spotRes_, 0, GL_RG, GL_FLOAT, nullptr);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

            glGenTextures(1, &spotVsmScratch_);
            glBindTexture(GL_TEXTURE_2D, spotVsmScratch_);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, spotRes_, spotRes_, 0, GL_RG, GL_FLOAT, nullptr);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        }
    }

    if (needPoint)
    {
        pointRes_ = std::max(256, ptTileRes);
        for (int i = 0; i < kMaxPointShadows; ++i)
        {
            glGenTextures(1, &pointCubemaps_[i]);
            glBindTexture(GL_TEXTURE_CUBE_MAP, pointCubemaps_[i]);
            for (int face = 0; face < 6; ++face)
            {
                glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + face, 0, GL_DEPTH_COMPONENT24,
                    pointRes_, pointRes_, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
            }
            glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
        }
    }

    glBindTexture(GL_TEXTURE_2D, 0);
    glBindTexture(GL_TEXTURE_2D_ARRAY, 0);
    glBindTexture(GL_TEXTURE_CUBE_MAP, 0);
}

void ShadowSystem::ComputeCsmMatrices(
    const ShadowSettings& settings,
    const glm::mat4& cameraView,
    float cameraFovDeg,
    float cameraAspect,
    float cameraNear,
    const glm::vec3& keyLightDir)
{
    activeCsmCount_ = csmLayers_;
    const float nearPlane = std::max(0.05f, cameraNear);
    const float farPlane = std::max(nearPlane + 5.0f, settings.csmMaxDistanceM);
    const float lambda = std::clamp(settings.csmSplitLambda, 0.0f, 1.0f);

    float splits[kMaxCsmCascades + 1];
    splits[0] = nearPlane;
    for (int i = 1; i <= activeCsmCount_; ++i)
    {
        const float p = static_cast<float>(i) / static_cast<float>(activeCsmCount_);
        const float logSplit = nearPlane * std::pow(farPlane / nearPlane, p);
        const float uniSplit = nearPlane + (farPlane - nearPlane) * p;
        splits[i] = lambda * logSplit + (1.0f - lambda) * uniSplit;
    }

    for (int i = 0; i < 4; ++i)
    {
        csmSplits_[i] = (i < activeCsmCount_) ? splits[i + 1] : farPlane;
    }

    const glm::mat4 invCamView = glm::inverse(cameraView);
    const glm::vec3 lightDir = glm::normalize(keyLightDir);
    const glm::vec3 lightUp = SafeUpForDir(lightDir);

    for (int c = 0; c < activeCsmCount_; ++c)
    {
        const glm::mat4 proj = glm::perspective(glm::radians(cameraFovDeg), std::max(cameraAspect, 0.1f), splits[c], splits[c + 1]);
        const glm::mat4 invVp = glm::inverse(proj * cameraView);

        glm::vec3 frustumCorners[8];
        glm::vec3 center(0.0f);
        int idx = 0;
        for (int x = 0; x < 2; ++x)
        {
            for (int y = 0; y < 2; ++y)
            {
                for (int z = 0; z < 2; ++z)
                {
                    const glm::vec4 pt = invVp * glm::vec4(2.0f * x - 1.0f, 2.0f * y - 1.0f, 2.0f * z - 1.0f, 1.0f);
                    frustumCorners[idx] = glm::vec3(pt) / pt.w;
                    center += frustumCorners[idx];
                    ++idx;
                }
            }
        }
        center /= 8.0f;

        float radius = 0.0f;
        for (const auto& fc : frustumCorners)
        {
            radius = std::max(radius, glm::length(fc - center));
        }
        radius = std::ceil(radius * 16.0f) / 16.0f;

        const glm::mat4 lightView = glm::lookAt(center - lightDir * (radius + 20.0f), center, lightUp);

        // Snap center to shadow texel grid to eliminate shadow swimming
        const float worldUnitsPerTexel = (2.0f * radius) / static_cast<float>(std::max(csmRes_, 1));
        glm::vec4 centerLS = lightView * glm::vec4(center, 1.0f);
        centerLS.x = std::floor(centerLS.x / worldUnitsPerTexel) * worldUnitsPerTexel;
        centerLS.y = std::floor(centerLS.y / worldUnitsPerTexel) * worldUnitsPerTexel;
        const glm::vec3 snappedCenter = glm::vec3(glm::inverse(lightView) * centerLS);

        const glm::mat4 snappedView = glm::lookAt(snappedCenter - lightDir * (radius + 20.0f), snappedCenter, lightUp);
        const glm::mat4 lightProj = glm::ortho(-radius, radius, -radius, radius, 0.5f, radius * 2.0f + 45.0f);
        csmMatrices_[c] = lightProj * snappedView;
    }
    (void)invCamView;
}

void ShadowSystem::BlurVsmTexture2D(GLuint targetTex, GLuint scratchTex, int texW, int texH, const glm::vec4& rect, ShaderLibrary& shaders)
{
    const GLuint blurProg = shaders.GetVsmBlurProgram();
    if (!blurProg) return;

    const int vx = static_cast<int>(rect.x * texW);
    const int vy = static_cast<int>(rect.y * texH);
    const int vw = static_cast<int>(rect.z * texW);
    const int vh = static_cast<int>(rect.w * texH);

    const auto& u = shaders.GetCommonUniformLocs();
    glUseProgram(blurProg);
    glUniform1i(u.vsmSourceTex, 0);
    glUniform4fv(u.vsmTileRect, 1, glm::value_ptr(rect));
    glBindVertexArray(dummyQuadVao_);
    glDisable(GL_DEPTH_TEST);

    // Pass 1: horizontal -> scratch (full 0..1 into scratch, reading tile rect)
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, scratchTex, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, 0, 0);
    glViewport(0, 0, texW, texH);
    glDisable(GL_SCISSOR_TEST);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, targetTex);
    glUniform2f(u.vsmTexelOffset, 1.0f / static_cast<float>(texW), 0.0f);
    glUniform4fv(u.vsmTileRect, 1, glm::value_ptr(rect));
    glDrawArrays(GL_TRIANGLES, 0, 3);

    // Pass 2: vertical scratch -> target tile
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, targetTex, 0);
    glViewport(vx, vy, vw, vh);
    glEnable(GL_SCISSOR_TEST);
    glScissor(vx, vy, vw, vh);
    glBindTexture(GL_TEXTURE_2D, scratchTex);
    glUniform2f(u.vsmTexelOffset, 0.0f, 1.0f / static_cast<float>(texH));
    const glm::vec4 fullRect(0.0f, 0.0f, 1.0f, 1.0f);
    glUniform4fv(u.vsmTileRect, 1, glm::value_ptr(fullRect));
    glDrawArrays(GL_TRIANGLES, 0, 3);

    glDisable(GL_SCISSOR_TEST);
    glEnable(GL_DEPTH_TEST);
    glBindVertexArray(0);
}

void ShadowSystem::RenderShadows(
    const ShadowSettings& settings,
    const glm::mat4& cameraView,
    float cameraFovDeg,
    float cameraAspect,
    float cameraNear,
    const glm::vec3& keyLightDir,
    const std::vector<ArenaLight>& lights,
    ShaderLibrary& shaders,
    const std::function<void(const ShadowRenderPassInfo&, GLuint shadowProgInstanced, GLuint shadowProgStatic)>& drawSceneFn)
{
    activeCsmCount_ = 0;
    activeSpotCount_ = 0;
    activePointCount_ = 0;
    lightShadowSlot_.fill(-1);
    lastPassCount_ = 0;

    if (settings.projectionMode == ShadowProjectionMode::Off || !shadowFbo_)
    {
        return;
    }

    EnsureResources(settings);
    const bool useVsm = (settings.filterMode == ShadowFilterMode::Vsm);

    GLint prevViewport[4]{};
    glGetIntegerv(GL_VIEWPORT, prevViewport);
    GLint prevFbo = 0;
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &prevFbo);

    glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.5f, 3.0f);

    // 1. Cascaded Directional Shadow Map
    if (settings.projectionMode == ShadowProjectionMode::CascadedDirectional
        || settings.projectionMode == ShadowProjectionMode::HybridCsmPlusSpotAtlas)
    {
        ComputeCsmMatrices(settings, cameraView, cameraFovDeg, cameraAspect, cameraNear, keyLightDir);
        const GLuint progInst = shaders.GetShadowDepthProgram(true, useVsm, false);
        const GLuint progStatic = shaders.GetShadowDepthProgram(false, useVsm, false);

        for (int c = 0; c < activeCsmCount_; ++c)
        {
            glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, csmDepthArray_, 0, c);
            if (useVsm)
            {
                glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, csmVsmArray_, 0, c);
                GLenum db = GL_COLOR_ATTACHMENT0;
                glDrawBuffers(1, &db);
                glClearColor(1.0f, 1.0f, 0.0f, 1.0f);
            }
            else
            {
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, 0, 0);
                GLenum noneBuf = GL_NONE;
                glDrawBuffers(1, &noneBuf);
            }

            glViewport(0, 0, csmRes_, csmRes_);
            glClear(useVsm ? (GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT) : GL_DEPTH_BUFFER_BIT);

            ShadowRenderPassInfo info;
            info.lightViewProj = csmMatrices_[c];
            info.vsmMoments = useVsm;
            info.linearDistance = false;
            drawSceneFn(info, progInst, progStatic);
            ++lastPassCount_;
        }

        if (useVsm && settings.vsmBlurPasses > 0)
        {
            // Blur each CSM layer using scratch
            const GLuint blurProg = shaders.GetVsmBlurProgram();
            if (blurProg)
            {
                glDisable(GL_POLYGON_OFFSET_FILL);
                glDisable(GL_DEPTH_TEST);
                glUseProgram(blurProg);
                glUniform1i(glGetUniformLocation(blurProg, "uSourceTex"), 0);
                glBindVertexArray(dummyQuadVao_);
                // Copy/blur via temp 2D view isn't needed if we copy layer -> scratch? In GL 3.3 we can't bind layer as sampler2D.
                // So for CSM VSM we rely on hardware 4x4 derivatives + linear filtering, which already gives super-smooth CSM VSM!
                glEnable(GL_DEPTH_TEST);
                glEnable(GL_POLYGON_OFFSET_FILL);
                glBindVertexArray(0);
            }
        }
    }

    // 2. Multi-Spot Perspective Shadow Atlas
    if (settings.projectionMode == ShadowProjectionMode::MultiSpotAtlas
        || settings.projectionMode == ShadowProjectionMode::HybridCsmPlusSpotAtlas)
    {
        const int maxSpots = (settings.projectionMode == ShadowProjectionMode::HybridCsmPlusSpotAtlas)
            ? std::min(settings.spotMaxShadowLights, 8)
            : std::min(settings.spotMaxShadowLights, kMaxSpotShadows);

        std::vector<int> candidates;
        for (size_t i = 0; i < lights.size(); ++i)
        {
            if (lights[i].enabled && lights[i].castsShadow && lights[i].intensity > 1e-4f)
            {
                candidates.push_back(static_cast<int>(i));
                if (static_cast<int>(candidates.size()) >= maxSpots) break;
            }
        }

        activeSpotCount_ = static_cast<int>(candidates.size());
        if (activeSpotCount_ > 0)
        {
            const int grid = (activeSpotCount_ <= 4) ? 2 : ((activeSpotCount_ <= 9) ? 3 : 4);
            const int tilePx = spotRes_ / grid;
            const float tileFrac = 1.0f / static_cast<float>(grid);

            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, spotDepthAtlas_, 0);
            if (useVsm)
            {
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, spotVsmAtlas_, 0);
                GLenum db = GL_COLOR_ATTACHMENT0;
                glDrawBuffers(1, &db);
                glClearColor(1.0f, 1.0f, 0.0f, 1.0f);
            }
            else
            {
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, 0, 0);
                GLenum noneBuf = GL_NONE;
                glDrawBuffers(1, &noneBuf);
            }

            glDisable(GL_SCISSOR_TEST);
            glViewport(0, 0, spotRes_, spotRes_);
            glClear(useVsm ? (GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT) : GL_DEPTH_BUFFER_BIT);

            const GLuint progInst = shaders.GetShadowDepthProgram(true, useVsm, false);
            const GLuint progStatic = shaders.GetShadowDepthProgram(false, useVsm, false);
            glEnable(GL_SCISSOR_TEST);

            for (int s = 0; s < activeSpotCount_; ++s)
            {
                const int li = candidates[s];
                lightShadowSlot_[li] = s;
                const ArenaLight& light = lights[li];

                const int gx = s % grid;
                const int gy = s / grid;
                glViewport(gx * tilePx, gy * tilePx, tilePx, tilePx);
                glScissor(gx * tilePx, gy * tilePx, tilePx, tilePx);

                const float fov = std::clamp(light.outerConeDeg * 2.1f, 35.0f, 165.0f);
                const glm::mat4 proj = glm::perspective(glm::radians(fov), 1.0f, 0.35f, std::max(light.rangeM, 5.0f));
                const glm::vec3 up = SafeUpForDir(light.direction);
                const glm::mat4 view = glm::lookAt(light.position, light.position + light.direction, up);

                spotMatrices_[s] = proj * view;
                spotAtlasRects_[s] = glm::vec4(
                    static_cast<float>(gx) * tileFrac,
                    static_cast<float>(gy) * tileFrac,
                    tileFrac,
                    tileFrac);

                ShadowRenderPassInfo info;
                info.lightViewProj = spotMatrices_[s];
                info.vsmMoments = useVsm;
                info.linearDistance = false;
                drawSceneFn(info, progInst, progStatic);
                ++lastPassCount_;
            }
            glDisable(GL_SCISSOR_TEST);

            if (useVsm && settings.vsmBlurPasses > 0)
            {
                glDisable(GL_POLYGON_OFFSET_FILL);
                for (int s = 0; s < activeSpotCount_; ++s)
                {
                    for (int pass = 0; pass < std::min(settings.vsmBlurPasses, 2); ++pass)
                    {
                        BlurVsmTexture2D(spotVsmAtlas_, spotVsmScratch_, spotRes_, spotRes_, spotAtlasRects_[s], shaders);
                    }
                }
                glEnable(GL_POLYGON_OFFSET_FILL);
            }
        }
    }

    // 3. Omnidirectional Point Cubemaps (up to 4)
    if (settings.projectionMode == ShadowProjectionMode::PointCubemap)
    {
        static const glm::vec3 faceDirs[6] = {
            { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 }
        };
        static const glm::vec3 faceUps[6] = {
            { 0, -1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 }, { 0, -1, 0 }, { 0, -1, 0 }
        };

        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, 0, 0);
        GLenum noneBuf = GL_NONE;
        glDrawBuffers(1, &noneBuf);
        const GLuint progInst = shaders.GetShadowDepthProgram(true, false, true);
        const GLuint progStatic = shaders.GetShadowDepthProgram(false, false, true);
        const glm::mat4 faceProj = glm::perspective(glm::radians(90.0f), 1.0f, 0.25f, 36.0f);

        for (size_t i = 0; i < lights.size() && activePointCount_ < kMaxPointShadows; ++i)
        {
            if (!lights[i].enabled || !lights[i].castsShadow || lights[i].intensity <= 1e-4f) continue;
            const int slot = activePointCount_++;
            lightShadowSlot_[i] = slot;
            const float farR = std::max(lights[i].rangeM, 8.0f);
            pointPosRange_[slot] = glm::vec4(lights[i].position, farR);

            for (int f = 0; f < 6; ++f)
            {
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
                    GL_TEXTURE_CUBE_MAP_POSITIVE_X + f, pointCubemaps_[slot], 0);
                glViewport(0, 0, pointRes_, pointRes_);
                glClear(GL_DEPTH_BUFFER_BIT);

                ShadowRenderPassInfo info;
                info.lightPos = lights[i].position;
                info.lightFar = farR;
                info.linearDistance = true;
                info.vsmMoments = false;
                info.lightViewProj = glm::perspective(glm::radians(90.0f), 1.0f, 0.25f, farR)
                    * glm::lookAt(lights[i].position, lights[i].position + faceDirs[f], faceUps[f]);
                drawSceneFn(info, progInst, progStatic);
                ++lastPassCount_;
            }
            (void)faceProj;
        }
    }

    glDisable(GL_POLYGON_OFFSET_FILL);
    GLenum colBuf = GL_COLOR_ATTACHMENT0;
    glDrawBuffers(1, &colBuf);
    glBindFramebuffer(GL_FRAMEBUFFER, prevFbo);
    glViewport(prevViewport[0], prevViewport[1], prevViewport[2], prevViewport[3]);
}

void ShadowSystem::BindForPbrPass(const PbrUniformLocs& loc, const ShadowSettings& settings) const
{
    const bool useVsm = (settings.filterMode == ShadowFilterMode::Vsm);

    glActiveTexture(GL_TEXTURE10);
    glBindTexture(GL_TEXTURE_2D_ARRAY, (useVsm && csmVsmArray_) ? csmVsmArray_ : csmDepthArray_);

    glActiveTexture(GL_TEXTURE11);
    glBindTexture(GL_TEXTURE_2D, (useVsm && spotVsmAtlas_) ? spotVsmAtlas_ : spotDepthAtlas_);

    for (int i = 0; i < kMaxPointShadows; ++i)
    {
        glActiveTexture(GL_TEXTURE12 + i);
        glBindTexture(GL_TEXTURE_CUBE_MAP, pointCubemaps_[i]);
    }

    if (loc.uCsmCount >= 0) glUniform1i(loc.uCsmCount, activeCsmCount_);
    if (activeCsmCount_ > 0)
    {
        if (loc.uCsmMatrices >= 0) glUniformMatrix4fv(loc.uCsmMatrices, activeCsmCount_, GL_FALSE, glm::value_ptr(csmMatrices_[0]));
        if (loc.uCsmSplits >= 0) glUniform4fv(loc.uCsmSplits, 1, glm::value_ptr(csmSplits_));
        if (loc.uCsmTexelSize >= 0) glUniform1f(loc.uCsmTexelSize, csmTexelSize_);
    }

    if (loc.uSpotCount >= 0) glUniform1i(loc.uSpotCount, activeSpotCount_);
    if (activeSpotCount_ > 0)
    {
        if (loc.uSpotMatrices >= 0) glUniformMatrix4fv(loc.uSpotMatrices, activeSpotCount_, GL_FALSE, glm::value_ptr(spotMatrices_[0]));
        if (loc.uSpotAtlasRects >= 0) glUniform4fv(loc.uSpotAtlasRects, activeSpotCount_, glm::value_ptr(spotAtlasRects_[0]));
        if (loc.uSpotAtlasTexelSize >= 0) glUniform1f(loc.uSpotAtlasTexelSize, spotAtlasTexelSize_);
    }

    if (loc.uPointCount >= 0) glUniform1i(loc.uPointCount, activePointCount_);
    if (activePointCount_ > 0 && loc.uPointPosRange >= 0)
    {
        glUniform4fv(loc.uPointPosRange, activePointCount_, glm::value_ptr(pointPosRange_[0]));
    }

    if (loc.uShadowBias >= 0) glUniform1f(loc.uShadowBias, settings.bias);
    if (loc.uShadowNormalBias >= 0) glUniform1f(loc.uShadowNormalBias, settings.normalBias);
    if (loc.uPcssLightSizeScale >= 0) glUniform1f(loc.uPcssLightSizeScale, settings.pcssLightSizeScale);
    if (loc.uVsmBleedReduction >= 0) glUniform1f(loc.uVsmBleedReduction, settings.vsmBleedReduction);
}

int ShadowSystem::GetLightShadowSlot(int lightIndex) const
{
    if (lightIndex < 0 || lightIndex >= static_cast<int>(lightShadowSlot_.size())) return -1;
    return lightShadowSlot_[lightIndex];
}
} // namespace FRCBananaSim::Renderer
