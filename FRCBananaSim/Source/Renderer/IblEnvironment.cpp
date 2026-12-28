/**
 * @file IblEnvironment.cpp
 * @brief Implementation of live procedural arena IBL, .hdr loading, irradiance/GGX prefiltering, and BRDF LUT.
 */

#include "Renderer/IblEnvironment.h"
#include "Utils/Log.h"

#include "stb/stb_image.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <array>
#include <cstring>
#include <vector>

namespace FRCBananaSim::Renderer
{
namespace
{
    constexpr int kEnvRes = 128;
    constexpr int kIrradianceRes = 32;
    constexpr int kPrefilterRes = 128;
    constexpr int kBrdfLutRes = 256;

    const float kCubeVertices[] = {
        -1.0f,  1.0f, -1.0f, -1.0f, -1.0f, -1.0f,  1.0f, -1.0f, -1.0f,
         1.0f, -1.0f, -1.0f,  1.0f,  1.0f, -1.0f, -1.0f,  1.0f, -1.0f,
        -1.0f, -1.0f,  1.0f, -1.0f, -1.0f, -1.0f, -1.0f,  1.0f, -1.0f,
        -1.0f,  1.0f, -1.0f, -1.0f,  1.0f,  1.0f, -1.0f, -1.0f,  1.0f,
         1.0f, -1.0f, -1.0f,  1.0f, -1.0f,  1.0f,  1.0f,  1.0f,  1.0f,
         1.0f,  1.0f,  1.0f,  1.0f,  1.0f, -1.0f,  1.0f, -1.0f, -1.0f,
        -1.0f, -1.0f,  1.0f, -1.0f,  1.0f,  1.0f,  1.0f,  1.0f,  1.0f,
         1.0f,  1.0f,  1.0f,  1.0f, -1.0f,  1.0f, -1.0f, -1.0f,  1.0f,
        -1.0f,  1.0f, -1.0f,  1.0f,  1.0f, -1.0f,  1.0f,  1.0f,  1.0f,
         1.0f,  1.0f,  1.0f, -1.0f,  1.0f,  1.0f, -1.0f,  1.0f, -1.0f,
        -1.0f, -1.0f, -1.0f, -1.0f, -1.0f,  1.0f,  1.0f, -1.0f, -1.0f,
         1.0f, -1.0f, -1.0f, -1.0f, -1.0f,  1.0f,  1.0f, -1.0f,  1.0f
    };

    const std::array<glm::mat4, 6>& CaptureViews()
    {
        static const std::array<glm::mat4, 6> kViews = {
            glm::lookAt(glm::vec3(0), glm::vec3( 1, 0, 0), glm::vec3(0, -1, 0)),
            glm::lookAt(glm::vec3(0), glm::vec3(-1, 0, 0), glm::vec3(0, -1, 0)),
            glm::lookAt(glm::vec3(0), glm::vec3( 0, 1, 0), glm::vec3(0,  0, 1)),
            glm::lookAt(glm::vec3(0), glm::vec3( 0,-1, 0), glm::vec3(0,  0,-1)),
            glm::lookAt(glm::vec3(0), glm::vec3( 0, 0, 1), glm::vec3(0, -1, 0)),
            glm::lookAt(glm::vec3(0), glm::vec3( 0, 0,-1), glm::vec3(0, -1, 0))
        };
        return kViews;
    }

    uint64_t HashFloat(uint64_t h, float f)
    {
        uint32_t bits = 0;
        std::memcpy(&bits, &f, 4);
        return (h * 1099511628211ull) ^ static_cast<uint64_t>(bits);
    }
} // namespace

IblEnvironment::~IblEnvironment()
{
    Shutdown();
}

bool IblEnvironment::Initialize(ShaderLibrary& shaders)
{
    Shutdown();

#if !FRCBANANASIM_USE_GLES
    glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
#endif

    glGenFramebuffers(1, &captureFbo_);
    glGenRenderbuffers(1, &captureRbo_);
    glGenVertexArrays(1, &quadVao_);

    glGenVertexArrays(1, &cubeVao_);
    glGenBuffers(1, &cubeVbo_);
    glBindVertexArray(cubeVao_);
    glBindBuffer(GL_ARRAY_BUFFER, cubeVbo_);
    glBufferData(GL_ARRAY_BUFFER, sizeof(kCubeVertices), kCubeVertices, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
    glBindVertexArray(0);

    auto allocCubemap = [](GLuint& tex, int size, bool mipmapped)
    {
        const std::vector<float> zeroPixels(static_cast<size_t>(size) * static_cast<size_t>(size) * 4u, 0.0f);
        glGenTextures(1, &tex);
        glBindTexture(GL_TEXTURE_CUBE_MAP, tex);
        for (int i = 0; i < 6; ++i)
        {
            glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, 0, GL_RGBA16F, size, size, 0, GL_RGBA, GL_FLOAT, zeroPixels.data());
        }
        glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, mipmapped ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
        glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        if (mipmapped) glGenerateMipmap(GL_TEXTURE_CUBE_MAP);
    };

    allocCubemap(envCubemap_, kEnvRes, true);
    allocCubemap(irradianceCubemap_, kIrradianceRes, false);
    allocCubemap(prefilterCubemap_, kPrefilterRes, true);

    glGenTextures(1, &brdfLut_);
    glBindTexture(GL_TEXTURE_2D, brdfLut_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RG16F, kBrdfLutRes, kBrdfLutRes, 0, GL_RG, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glBindTexture(GL_TEXTURE_2D, 0);
    glBindTexture(GL_TEXTURE_CUBE_MAP, 0);

    RenderBrdfLut(shaders);
    return captureFbo_ != 0 && envCubemap_ != 0 && irradianceCubemap_ != 0 && prefilterCubemap_ != 0 && brdfLut_ != 0;
}

void IblEnvironment::Shutdown()
{
    auto delTex = [](GLuint& t) { if (t) { glDeleteTextures(1, &t); t = 0; } };
    delTex(envCubemap_);
    delTex(irradianceCubemap_);
    delTex(prefilterCubemap_);
    delTex(brdfLut_);
    delTex(customHdrTex_);
    loadedCustomHdrPath_.clear();
    if (cubeVao_) { glDeleteVertexArrays(1, &cubeVao_); cubeVao_ = 0; }
    if (cubeVbo_) { glDeleteBuffers(1, &cubeVbo_); cubeVbo_ = 0; }
    if (quadVao_) { glDeleteVertexArrays(1, &quadVao_); quadVao_ = 0; }
    if (captureRbo_) { glDeleteRenderbuffers(1, &captureRbo_); captureRbo_ = 0; }
    if (captureFbo_) { glDeleteFramebuffers(1, &captureFbo_); captureFbo_ = 0; }
    hasEnv_ = false;
}

uint64_t IblEnvironment::ComputeStateSignature(const IblSettings& ibl, const std::vector<ArenaLight>& lights) const
{
    uint64_t h = 14695981039346656037ull;
    h = (h * 1099511628211ull) ^ static_cast<uint64_t>(ibl.enabled ? 1 : 0);
    h = (h * 1099511628211ull) ^ static_cast<uint64_t>(ibl.useCustomHdr ? 1 : 0);
    h = (h * 1099511628211ull) ^ static_cast<uint64_t>(ibl.backdropStyle);
    for (char c : ibl.customHdrPath) h = (h * 1099511628211ull) ^ static_cast<uint8_t>(c);
    h = HashFloat(h, ibl.floorBounceTint.x);
    h = HashFloat(h, ibl.floorBounceTint.y);
    h = HashFloat(h, ibl.floorBounceTint.z);
    h = HashFloat(h, ibl.backdropExposure);
    h = (h * 1099511628211ull) ^ static_cast<uint64_t>(lights.size());
    for (const auto& l : lights)
    {
        h = (h * 1099511628211ull) ^ static_cast<uint64_t>(l.enabled ? 1 : 0);
        h = HashFloat(h, l.position.x);
        h = HashFloat(h, l.position.y);
        h = HashFloat(h, l.position.z);
        h = HashFloat(h, l.color.r);
        h = HashFloat(h, l.color.g);
        h = HashFloat(h, l.color.b);
        h = HashFloat(h, l.intensity);
        h = HashFloat(h, l.virtualEmitterRadiusM);
    }
    return h;
}

void IblEnvironment::RenderBrdfLut(ShaderLibrary& shaders)
{
    const GLuint prog = shaders.GetBrdfLutProgram();
    if (!prog) return;

    GLint prevVp[4]{}, prevFbo = 0;
    glGetIntegerv(GL_VIEWPORT, prevVp);
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &prevFbo);

    glBindFramebuffer(GL_FRAMEBUFFER, captureFbo_);
    glBindRenderbuffer(GL_RENDERBUFFER, captureRbo_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, kBrdfLutRes, kBrdfLutRes);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, captureRbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, brdfLut_, 0);
    GLenum db = GL_COLOR_ATTACHMENT0;
    glDrawBuffers(1, &db);

    glViewport(0, 0, kBrdfLutRes, kBrdfLutRes);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glUseProgram(prog);
    glBindVertexArray(quadVao_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glBindVertexArray(0);
    glEnable(GL_DEPTH_TEST);

    glBindFramebuffer(GL_FRAMEBUFFER, prevFbo);
    glViewport(prevVp[0], prevVp[1], prevVp[2], prevVp[3]);
}

void IblEnvironment::UpdateIfDirty(const IblSettings& ibl, const std::vector<ArenaLight>& lights, ShaderLibrary& shaders)
{
    const uint64_t sig = ComputeStateSignature(ibl, lights);
    if (hasEnv_ && sig == lastSignature_) return;

    GLint prevVp[4]{}, prevFbo = 0;
    glGetIntegerv(GL_VIEWPORT, prevVp);
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &prevFbo);

    RebuildEnvironmentCubemap(ibl, lights, shaders);
    if (ibl.enabled)
    {
        ConvolveIrradianceAndPrefilter(shaders);
    }

    glBindFramebuffer(GL_FRAMEBUFFER, prevFbo);
    glViewport(prevVp[0], prevVp[1], prevVp[2], prevVp[3]);

    lastSignature_ = sig;
    hasEnv_ = true;
}

void IblEnvironment::RebuildEnvironmentCubemap(const IblSettings& ibl, const std::vector<ArenaLight>& lights, ShaderLibrary& shaders)
{
    bool useEquirect = false;
    if ((ibl.useCustomHdr || ibl.backdropStyle == SkyboxBackdropStyle::CustomHdr) && !ibl.customHdrPath.empty())
    {
        if (loadedCustomHdrPath_ != ibl.customHdrPath)
        {
            if (customHdrTex_) { glDeleteTextures(1, &customHdrTex_); customHdrTex_ = 0; }
            int w = 0, h = 0, ch = 0;
            stbi_set_flip_vertically_on_load(1);
            float* data = stbi_loadf(ibl.customHdrPath.c_str(), &w, &h, &ch, 3);
            stbi_set_flip_vertically_on_load(0);
            if (data && w > 0 && h > 0)
            {
                glGenTextures(1, &customHdrTex_);
                glBindTexture(GL_TEXTURE_2D, customHdrTex_);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB16F, w, h, 0, GL_RGB, GL_FLOAT, data);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                glBindTexture(GL_TEXTURE_2D, 0);
                stbi_image_free(data);
                loadedCustomHdrPath_ = ibl.customHdrPath;
            }
            else
            {
                SIM_LOG_WARN("Failed to load custom HDR map: " << ibl.customHdrPath);
                if (data) stbi_image_free(data);
                loadedCustomHdrPath_.clear();
            }
        }
        useEquirect = (customHdrTex_ != 0);
    }

    const glm::mat4 captureProj = glm::perspective(glm::radians(90.0f), 1.0f, 0.1f, 10.0f);
    const auto& views = CaptureViews();

    glBindFramebuffer(GL_FRAMEBUFFER, captureFbo_);
    glBindRenderbuffer(GL_RENDERBUFFER, captureRbo_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, kEnvRes, kEnvRes);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, captureRbo_);
    GLenum db = GL_COLOR_ATTACHMENT0;
    glDrawBuffers(1, &db);

    glViewport(0, 0, kEnvRes, kEnvRes);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);

    if (useEquirect)
    {
        const GLuint prog = shaders.GetEquirectToCubeProgram();
        glUseProgram(prog);
        glUniform1i(glGetUniformLocation(prog, "uEquirectMap"), 0);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, customHdrTex_);

        glBindVertexArray(cubeVao_);
        for (int i = 0; i < 6; ++i)
        {
            const glm::mat4 vp = captureProj * views[i];
            glUniformMatrix4fv(glGetUniformLocation(prog, "uViewProj"), 1, GL_FALSE, glm::value_ptr(vp));
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, envCubemap_, 0);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            glDrawArrays(GL_TRIANGLES, 0, 36);
        }
    }
    else
    {
        const GLuint prog = shaders.GetArenaEnvProgram();
        glUseProgram(prog);

        glm::vec4 posRange[24]{};
        glm::vec4 colorInt[24]{};
        glm::vec4 cosInRadSlot[24]{};
        int activeCount = 0;
        for (const auto& l : lights)
        {
            if (!l.enabled || activeCount >= 24) continue;
            posRange[activeCount] = glm::vec4(l.position, l.rangeM);
            colorInt[activeCount] = glm::vec4(l.color, l.intensity);
            cosInRadSlot[activeCount] = glm::vec4(0.0f, l.virtualEmitterRadiusM, 0.0f, 1.0f);
            ++activeCount;
        }
        glUniform1i(glGetUniformLocation(prog, "uLightCount"), activeCount);
        if (activeCount > 0)
        {
            glUniform4fv(glGetUniformLocation(prog, "uLightPosRange"), activeCount, glm::value_ptr(posRange[0]));
            glUniform4fv(glGetUniformLocation(prog, "uLightColorInt"), activeCount, glm::value_ptr(colorInt[0]));
            glUniform4fv(glGetUniformLocation(prog, "uLightCosInRadSlot"), activeCount, glm::value_ptr(cosInRadSlot[0]));
        }
        glUniform3fv(glGetUniformLocation(prog, "uFloorBounceTint"), 1, glm::value_ptr(ibl.floorBounceTint));
        glUniform1f(glGetUniformLocation(prog, "uBackdropExposure"), std::max(ibl.backdropExposure, 0.1f));
        const int styleInt = (ibl.backdropStyle == SkyboxBackdropStyle::DarkStudio) ? 1
            : ((ibl.backdropStyle == SkyboxBackdropStyle::SolidSlate) ? 2 : 0);
        glUniform1i(glGetUniformLocation(prog, "uBackdropStyle"), styleInt);

        glBindVertexArray(cubeVao_);
        for (int i = 0; i < 6; ++i)
        {
            const glm::mat4 vp = captureProj * views[i];
            glUniformMatrix4fv(glGetUniformLocation(prog, "uViewProj"), 1, GL_FALSE, glm::value_ptr(vp));
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, envCubemap_, 0);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            glDrawArrays(GL_TRIANGLES, 0, 36);
        }
    }

    glBindVertexArray(0);
    glEnable(GL_DEPTH_TEST);
    glBindTexture(GL_TEXTURE_CUBE_MAP, envCubemap_);
    glGenerateMipmap(GL_TEXTURE_CUBE_MAP);
    glBindTexture(GL_TEXTURE_CUBE_MAP, 0);
}

void IblEnvironment::ConvolveIrradianceAndPrefilter(ShaderLibrary& shaders)
{
    const glm::mat4 captureProj = glm::perspective(glm::radians(90.0f), 1.0f, 0.1f, 10.0f);
    const auto& views = CaptureViews();

    glBindFramebuffer(GL_FRAMEBUFFER, captureFbo_);
    GLenum db = GL_COLOR_ATTACHMENT0;
    glDrawBuffers(1, &db);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);

    // 1. Diffuse Irradiance Convolution
    {
        const GLuint prog = shaders.GetIrradianceConvProgram();
        glUseProgram(prog);
        glUniform1i(glGetUniformLocation(prog, "uEnvMap"), 0);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_CUBE_MAP, envCubemap_);

        glBindRenderbuffer(GL_RENDERBUFFER, captureRbo_);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, kIrradianceRes, kIrradianceRes);
        glViewport(0, 0, kIrradianceRes, kIrradianceRes);

        glBindVertexArray(cubeVao_);
        for (int i = 0; i < 6; ++i)
        {
            const glm::mat4 vp = captureProj * views[i];
            glUniformMatrix4fv(glGetUniformLocation(prog, "uViewProj"), 1, GL_FALSE, glm::value_ptr(vp));
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, irradianceCubemap_, 0);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            glDrawArrays(GL_TRIANGLES, 0, 36);
        }
    }

    // 2. Specular GGX Prefilter Mips
    {
        const GLuint prog = shaders.GetPrefilterEnvProgram();
        glUseProgram(prog);
        glUniform1i(glGetUniformLocation(prog, "uEnvMap"), 0);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_CUBE_MAP, envCubemap_);

        const unsigned int maxMipLevels = 5;
        glBindVertexArray(cubeVao_);
        for (unsigned int mip = 0; mip < maxMipLevels; ++mip)
        {
            const unsigned int mipSize = static_cast<unsigned int>(kPrefilterRes >> mip);
            glBindRenderbuffer(GL_RENDERBUFFER, captureRbo_);
            glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, mipSize, mipSize);
            glViewport(0, 0, mipSize, mipSize);

            const float roughness = static_cast<float>(mip) / static_cast<float>(maxMipLevels - 1);
            glUniform1f(glGetUniformLocation(prog, "uRoughness"), roughness);

            for (int i = 0; i < 6; ++i)
            {
                const glm::mat4 vp = captureProj * views[i];
                glUniformMatrix4fv(glGetUniformLocation(prog, "uViewProj"), 1, GL_FALSE, glm::value_ptr(vp));
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                    GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, prefilterCubemap_, static_cast<GLint>(mip));
                glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
                glDrawArrays(GL_TRIANGLES, 0, 36);
            }
        }
    }

    glBindVertexArray(0);
    glEnable(GL_DEPTH_TEST);
    glBindTexture(GL_TEXTURE_CUBE_MAP, 0);
}

void IblEnvironment::BindForPbrPass() const
{
    glActiveTexture(GL_TEXTURE7);
    glBindTexture(GL_TEXTURE_CUBE_MAP, irradianceCubemap_);
    glActiveTexture(GL_TEXTURE8);
    glBindTexture(GL_TEXTURE_CUBE_MAP, prefilterCubemap_);
    glActiveTexture(GL_TEXTURE9);
    glBindTexture(GL_TEXTURE_2D, brdfLut_);
}

void IblEnvironment::RenderSkybox(const glm::mat4& view, const glm::mat4& proj, const IblSettings& ibl, ShaderLibrary& shaders) const
{
    const GLuint prog = shaders.GetSkyboxProgram(false);
    if (!prog || !envCubemap_) return;

    const glm::mat4 rotView = glm::mat4(glm::mat3(view));
    const glm::mat4 rotViewProj = proj * rotView;

    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);

    const auto& loc = shaders.GetCommonUniformLocs();
    glUseProgram(prog);
    glUniformMatrix4fv(loc.skyboxRotViewProj, 1, GL_FALSE, glm::value_ptr(rotViewProj));
    glUniform1f(loc.skyboxExposure, std::max(ibl.backdropExposure, 0.05f));
    glUniform1i(loc.skyboxEnvMap, 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_CUBE_MAP, envCubemap_);

    glBindVertexArray(cubeVao_);
    glDrawArrays(GL_TRIANGLES, 0, 36);
    glBindVertexArray(0);

    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
}

void IblEnvironment::RenderSkyboxWithVelocity(
    const glm::mat4& view,
    const glm::mat4& prevView,
    const glm::mat4& proj,
    const IblSettings& ibl,
    ShaderLibrary& shaders) const
{
    const GLuint prog = shaders.GetSkyboxProgram(true);
    if (!prog || !envCubemap_) return;

    const glm::mat4 rotView = glm::mat4(glm::mat3(view));
    const glm::mat4 prevRotView = glm::mat4(glm::mat3(prevView));
    const glm::mat4 rotViewProj = proj * rotView;
    const glm::mat4 prevRotViewProj = proj * prevRotView;

    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);

    const auto& loc = shaders.GetCommonUniformLocs();
    glUseProgram(prog);
    glUniformMatrix4fv(loc.skyboxVelRotViewProj, 1, GL_FALSE, glm::value_ptr(rotViewProj));
    glUniformMatrix4fv(loc.skyboxVelPrevRotViewProj, 1, GL_FALSE, glm::value_ptr(prevRotViewProj));
    glUniform1f(loc.skyboxVelExposure, std::max(ibl.backdropExposure, 0.05f));
    glUniform1i(loc.skyboxVelEnvMap, 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_CUBE_MAP, envCubemap_);

    glBindVertexArray(cubeVao_);
    glDrawArrays(GL_TRIANGLES, 0, 36);
    glBindVertexArray(0);

    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
}
} // namespace FRCBananaSim::Renderer
