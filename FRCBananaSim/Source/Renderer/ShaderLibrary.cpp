/**
 * @file ShaderLibrary.cpp
 * @brief GLSL 3.30 Core shader source generation, permutation compilation, and sampler setup.
 */

#include "Renderer/ShaderLibrary.h"
#include "Utils/Log.h"

#include <sstream>

namespace FRCBananaSim::Renderer
{
namespace
{
    const char* kFullscreenQuadVert = R"(
#version 330 core
out vec2 vUv;
void main()
{
    vec2 pos = vec2((gl_VertexID == 1) ? 3.0 : -1.0, (gl_VertexID == 2) ? 3.0 : -1.0);
    vUv = pos * 0.5 + 0.5;
    gl_Position = vec4(pos, 0.0, 1.0);
}
)";

    const char* kCubemapPassVert = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
out vec3 vLocalPos;
uniform mat4 uViewProj;
void main()
{
    vLocalPos = aPos;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
)";

    const char* kVsmBlurFrag = R"(
#version 330 core
in vec2 vUv;
out vec4 FragColor;
uniform sampler2D uSourceTex;
uniform vec2 uTexelOffset;
uniform vec4 uTileRect; // uMin, vMin, uScale, vScale
void main()
{
    vec2 uv = uTileRect.xy + vUv * uTileRect.zw;
    vec2 lo = uTileRect.xy + uTexelOffset * 0.5;
    vec2 hi = uTileRect.xy + uTileRect.zw - uTexelOffset * 0.5;
    const float w[5] = float[5](0.227027, 0.1945946, 0.1216216, 0.054054, 0.016216);
    vec2 sum = texture(uSourceTex, clamp(uv, lo, hi)).rg * w[0];
    for (int i = 1; i < 5; ++i)
    {
        vec2 off = uTexelOffset * float(i);
        sum += texture(uSourceTex, clamp(uv + off, lo, hi)).rg * w[i];
        sum += texture(uSourceTex, clamp(uv - off, lo, hi)).rg * w[i];
    }
    FragColor = vec4(sum, 0.0, 1.0);
}
)";

    const char* kArenaEnvFrag = R"(
#version 330 core
in vec3 vLocalPos;
out vec4 FragColor;

uniform int uLightCount;
uniform vec4 uLightPosRange[24];
uniform vec4 uLightColorInt[24];
uniform vec4 uLightCosInRadSlot[24];
uniform vec3 uFloorBounceTint;
uniform float uBackdropExposure;
uniform int uBackdropStyle; // 0=ProceduralArena, 1=DarkStudio, 2=SolidSlate

void main()
{
    vec3 dir = normalize(vLocalPos);
    if (uBackdropStyle == 2)
    {
        vec3 col = mix(vec3(0.05, 0.06, 0.08), vec3(0.11, 0.13, 0.16), clamp(dir.y * 0.5 + 0.5, 0.0, 1.0));
        FragColor = vec4(col * uBackdropExposure, 1.0);
        return;
    }

    vec3 col = vec3(0.0);
    if (dir.y >= 0.0)
    {
        float zenith = pow(clamp(dir.y, 0.0, 1.0), 0.7);
        vec3 roofCol = (uBackdropStyle == 1) ? vec3(0.025, 0.028, 0.035) : vec3(0.04, 0.045, 0.055);
        vec3 wallCol = (uBackdropStyle == 1) ? vec3(0.05, 0.055, 0.068) : vec3(0.08, 0.09, 0.11);
        col = mix(wallCol, roofCol, zenith);

        // Subtle arena ceiling truss beams
        if (uBackdropStyle == 0 && dir.y > 0.15)
        {
            vec2 roofProj = dir.xz / max(dir.y, 0.15);
            float gx = abs(fract(roofProj.x * 0.35 + 0.5) - 0.5);
            float gz = abs(fract(roofProj.y * 0.35 + 0.5) - 0.5);
            float truss = 1.0 - smoothstep(0.02, 0.06, min(gx, gz));
            col = mix(col, vec3(0.02, 0.022, 0.026), truss * 0.65);
        }
    }
    else
    {
        float nadir = clamp(-dir.y, 0.0, 1.0);
        col = mix(vec3(0.06, 0.07, 0.085), uFloorBounceTint, pow(nadir, 0.6));
    }

    // Glowing overhead arena fixtures matching ArenaLightingRig
    for (int i = 0; i < 24; ++i)
    {
        if (i >= uLightCount) break;
        vec3 lpos = uLightPosRange[i].xyz;
        vec3 ldir = normalize(lpos);
        float d = dot(dir, ldir);
        float rad = max(uLightCosInRadSlot[i].y, 0.18);
        float angRadius = clamp(rad / max(length(lpos), 2.0), 0.015, 0.18);
        float core = smoothstep(cos(angRadius * 1.4), cos(angRadius * 0.35), d);
        float halo = pow(max(d, 0.0), 28.0) * 0.25;
        float glow = core * 5.5 + halo;
        col += uLightColorInt[i].rgb * (glow * clamp(uLightColorInt[i].w * 0.012, 0.2, 4.0));
    }

    FragColor = vec4(col * uBackdropExposure, 1.0);
}
)";

    const char* kEquirectToCubeFrag = R"(
#version 330 core
in vec3 vLocalPos;
out vec4 FragColor;
uniform sampler2D uEquirectMap;
const vec2 invAtan = vec2(0.15915494, 0.31830989);
void main()
{
    vec3 v = normalize(vLocalPos);
    vec2 uv = vec2(atan(v.z, v.x), asin(clamp(v.y, -1.0, 1.0)));
    uv *= invAtan;
    uv += 0.5;
    vec3 col = clamp(texture(uEquirectMap, uv).rgb, vec3(0.0), vec3(64.0));
    FragColor = vec4(col, 1.0);
}
)";

    const char* kIrradianceConvFrag = R"(
#version 330 core
in vec3 vLocalPos;
out vec4 FragColor;
uniform samplerCube uEnvMap;
const float PI = 3.14159265359;
void main()
{
    vec3 N = normalize(vLocalPos);
    vec3 up = abs(N.y) < 0.999 ? vec3(0.0, 1.0, 0.0) : vec3(0.0, 0.0, 1.0);
    vec3 right = normalize(cross(up, N));
    up = normalize(cross(N, right));

    vec3 irradiance = vec3(0.0);
    float sampleDelta = 0.085;
    float nrSamples = 0.0;
    for (float phi = 0.0; phi < 2.0 * PI; phi += sampleDelta)
    {
        for (float theta = 0.0; theta < 0.5 * PI; theta += sampleDelta)
        {
            vec3 tangentSample = vec3(sin(theta) * cos(phi), sin(theta) * sin(phi), cos(theta));
            vec3 sampleVec = tangentSample.x * right + tangentSample.y * up + tangentSample.z * N;
            irradiance += texture(uEnvMap, sampleVec).rgb * cos(theta) * sin(theta);
            nrSamples += 1.0;
        }
    }
    irradiance = PI * irradiance * (1.0 / max(nrSamples, 1.0));
    FragColor = vec4(irradiance, 1.0);
}
)";

    const char* kPrefilterEnvFrag = R"(
#version 330 core
in vec3 vLocalPos;
out vec4 FragColor;
uniform samplerCube uEnvMap;
uniform float uRoughness;
const float PI = 3.14159265359;

float RadicalInverseVdC(uint bits)
{
    bits = (bits << 16u) | (bits >> 16u);
    bits = ((bits & 0x55555555u) << 1u) | ((bits & 0xAAAAAAAAu) >> 1u);
    bits = ((bits & 0x33333333u) << 2u) | ((bits & 0xCCCCCCCCu) >> 2u);
    bits = ((bits & 0x0F0F0F0Fu) << 4u) | ((bits & 0xF0F0F0F0u) >> 4u);
    bits = ((bits & 0x00FF00FFu) << 8u) | ((bits & 0xFF00FF00u) >> 8u);
    return float(bits) * 2.3283064365386963e-10;
}
vec2 Hammersley(uint i, uint N) { return vec2(float(i) / float(N), RadicalInverseVdC(i)); }
vec3 ImportanceSampleGGX(vec2 Xi, vec3 N, float roughness)
{
    float a = roughness * roughness;
    float phi = 2.0 * PI * Xi.x;
    float cosTheta = sqrt((1.0 - Xi.y) / (1.0 + (a * a - 1.0) * Xi.y));
    float sinTheta = sqrt(max(1.0 - cosTheta * cosTheta, 0.0));
    vec3 H = vec3(cos(phi) * sinTheta, sin(phi) * sinTheta, cosTheta);
    vec3 up = abs(N.z) < 0.999 ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0);
    vec3 tangent = normalize(cross(up, N));
    vec3 bitangent = cross(N, tangent);
    return normalize(tangent * H.x + bitangent * H.y + N * H.z);
}
void main()
{
    vec3 N = normalize(vLocalPos);
    vec3 V = N;
    const uint SAMPLE_COUNT = 128u;
    vec3 prefilteredColor = vec3(0.0);
    float totalWeight = 0.0;
    for (uint i = 0u; i < SAMPLE_COUNT; ++i)
    {
        vec2 Xi = Hammersley(i, SAMPLE_COUNT);
        vec3 H = ImportanceSampleGGX(Xi, N, max(uRoughness, 0.02));
        vec3 L = normalize(2.0 * dot(V, H) * H - V);
        float NdotL = max(dot(N, L), 0.0);
        if (NdotL > 0.0)
        {
            prefilteredColor += texture(uEnvMap, L).rgb * NdotL;
            totalWeight += NdotL;
        }
    }
    FragColor = vec4(prefilteredColor / max(totalWeight, 1e-4), 1.0);
}
)";

    const char* kBrdfLutFrag = R"(
#version 330 core
in vec2 vUv;
out vec4 FragColor;
const float PI = 3.14159265359;

float RadicalInverseVdC(uint bits)
{
    bits = (bits << 16u) | (bits >> 16u);
    bits = ((bits & 0x55555555u) << 1u) | ((bits & 0xAAAAAAAAu) >> 1u);
    bits = ((bits & 0x33333333u) << 2u) | ((bits & 0xCCCCCCCCu) >> 2u);
    bits = ((bits & 0x0F0F0F0Fu) << 4u) | ((bits & 0xF0F0F0F0u) >> 4u);
    bits = ((bits & 0x00FF00FFu) << 8u) | ((bits & 0xFF00FF00u) >> 8u);
    return float(bits) * 2.3283064365386963e-10;
}
vec2 Hammersley(uint i, uint N) { return vec2(float(i) / float(N), RadicalInverseVdC(i)); }
vec3 ImportanceSampleGGX(vec2 Xi, vec3 N, float roughness)
{
    float a = roughness * roughness;
    float phi = 2.0 * PI * Xi.x;
    float cosTheta = sqrt((1.0 - Xi.y) / (1.0 + (a * a - 1.0) * Xi.y));
    float sinTheta = sqrt(max(1.0 - cosTheta * cosTheta, 0.0));
    return vec3(cos(phi) * sinTheta, sin(phi) * sinTheta, cosTheta);
}
float GeometrySchlickGGX(float NdotV, float roughness)
{
    float a = roughness;
    float k = (a * a) * 0.5;
    return NdotV / (NdotV * (1.0 - k) + k);
}
float GeometrySmith(float NdotV, float NdotL, float roughness)
{
    return GeometrySchlickGGX(NdotV, roughness) * GeometrySchlickGGX(NdotL, roughness);
}
void main()
{
    float NdotV = max(vUv.x, 1e-4);
    float roughness = max(vUv.y, 0.02);
    vec3 V = vec3(sqrt(max(1.0 - NdotV * NdotV, 0.0)), 0.0, NdotV);
    vec3 N = vec3(0.0, 0.0, 1.0);
    float A = 0.0;
    float B = 0.0;
    const uint SAMPLE_COUNT = 256u;
    for (uint i = 0u; i < SAMPLE_COUNT; ++i)
    {
        vec2 Xi = Hammersley(i, SAMPLE_COUNT);
        vec3 H = ImportanceSampleGGX(Xi, N, roughness);
        vec3 L = normalize(2.0 * dot(V, H) * H - V);
        float NdotL = max(L.z, 0.0);
        float NdotH = max(H.z, 0.0);
        float VdotH = max(dot(V, H), 0.0);
        if (NdotL > 0.0)
        {
            float G = GeometrySmith(NdotV, NdotL, roughness);
            float G_Vis = (G * VdotH) / max(NdotH * NdotV, 1e-5);
            float Fc = pow(1.0 - VdotH, 5.0);
            A += (1.0 - Fc) * G_Vis;
            B += Fc * G_Vis;
        }
    }
    FragColor = vec4(A / float(SAMPLE_COUNT), B / float(SAMPLE_COUNT), 0.0, 1.0);
}
)";

    const char* kSkyboxVert = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
out vec3 vDir;
uniform mat4 uRotViewProj;
void main()
{
    vDir = aPos;
    vec4 pos = uRotViewProj * vec4(aPos, 1.0);
    gl_Position = pos.xyww;
}
)";

    const char* kSkyboxFrag = R"(
#version 330 core
in vec3 vDir;
out vec4 FragColor;
uniform samplerCube uEnvMap;
uniform float uExposure;
void main()
{
    vec3 env = textureLod(uEnvMap, normalize(vDir), 0.0).rgb * uExposure;
    FragColor = vec4(env, 1.0);
}
)";

    const char* kSkyboxVelVert = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
out vec3 vDir;
out vec4 vClipCurr;
out vec4 vClipPrev;
uniform mat4 uRotViewProj;
uniform mat4 uPrevRotViewProj;
void main()
{
    vDir = aPos;
    vec4 pos = uRotViewProj * vec4(aPos, 1.0);
    vClipCurr = pos.xyww;
    vec4 pPrev = uPrevRotViewProj * vec4(aPos, 1.0);
    vClipPrev = pPrev.xyww;
    gl_Position = pos.xyww;
}
)";

    const char* kSkyboxVelFrag = R"(
#version 330 core
in vec3 vDir;
in vec4 vClipCurr;
in vec4 vClipPrev;
layout (location = 0) out vec4 FragColor;
layout (location = 1) out vec2 OutVelocity;
uniform samplerCube uEnvMap;
uniform float uExposure;
void main()
{
    vec3 env = textureLod(uEnvMap, normalize(vDir), 0.0).rgb * uExposure;
    FragColor = vec4(env, 1.0);
    if (vClipCurr.w > 1e-4 && vClipPrev.w > 1e-4)
    {
        vec2 ndcC = vClipCurr.xy / vClipCurr.w;
        vec2 ndcP = vClipPrev.xy / vClipPrev.w;
        OutVelocity = clamp((ndcC - ndcP) * 0.5, vec2(-0.5), vec2(0.5));
    }
    else
    {
        OutVelocity = vec2(0.0);
    }
}
)";

    const char* kSceneTriVert = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aColor;
uniform mat4 uViewProj;
out vec3 vColor;
void main()
{
    vColor = aColor;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
)";

    const char* kSceneTriFrag = R"(
#version 330 core
in vec3 vColor;
out vec4 FragColor;
void main()
{
    FragColor = vec4(vColor, 1.0);
}
)";

    const char* kSceneTriVelVert = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aColor;
uniform mat4 uViewProj;
uniform mat4 uPrevViewProj;
out vec3 vColor;
out vec4 vClipCurr;
out vec4 vClipPrev;
void main()
{
    vColor = aColor;
    vec4 wp = vec4(aPos, 1.0);
    vClipCurr = uViewProj * wp;
    vClipPrev = uPrevViewProj * wp;
    gl_Position = vClipCurr;
}
)";

    const char* kSceneTriVelFrag = R"(
#version 330 core
in vec3 vColor;
in vec4 vClipCurr;
in vec4 vClipPrev;
layout (location = 0) out vec4 FragColor;
layout (location = 1) out vec2 OutVelocity;
void main()
{
    FragColor = vec4(vColor, 1.0);
    if (vClipCurr.w > 1e-4 && vClipPrev.w > 1e-4)
    {
        vec2 ndcC = vClipCurr.xy / vClipCurr.w;
        vec2 ndcP = vClipPrev.xy / vClipPrev.w;
        OutVelocity = clamp((ndcC - ndcP) * 0.5, vec2(-0.5), vec2(0.5));
    }
    else
    {
        OutVelocity = vec2(0.0);
    }
}
)";

    const char* kVelTileFrag = R"(
#version 330 core
out vec2 OutVel;
uniform sampler2D uVelocityTex;
uniform ivec2 uInputSize;
void main()
{
    ivec2 tile = ivec2(gl_FragCoord.xy);
    ivec2 base = tile * 16;
    vec2 best = vec2(0.0);
    float bestLen2 = 0.0;
    for (int dy = 0; dy < 16; ++dy)
    {
        int py = min(base.y + dy, uInputSize.y - 1);
        for (int dx = 0; dx < 16; ++dx)
        {
            int px = min(base.x + dx, uInputSize.x - 1);
            vec2 v = texelFetch(uVelocityTex, ivec2(px, py), 0).rg;
            float l2 = dot(v, v);
            if (l2 > bestLen2) { bestLen2 = l2; best = v; }
        }
    }
    OutVel = best;
}
)";

    const char* kVelNeighborMaxFrag = R"(
#version 330 core
out vec2 OutVel;
uniform sampler2D uVelTileTex;
uniform ivec2 uTileSize;
void main()
{
    ivec2 tile = ivec2(gl_FragCoord.xy);
    vec2 best = vec2(0.0);
    float bestLen2 = 0.0;
    for (int dy = -4; dy <= 4; ++dy)
    {
        for (int dx = -4; dx <= 4; ++dx)
        {
            ivec2 tc = clamp(tile + ivec2(dx, dy), ivec2(0), uTileSize - ivec2(1));
            vec2 v = texelFetch(uVelTileTex, tc, 0).rg;
            float l2 = dot(v, v);
            if (l2 > bestLen2) { bestLen2 = l2; best = v; }
        }
    }
    OutVel = best;
}
)";

    const char* kCameraOpticsFrag = R"(
#version 330 core
in vec2 vUv;
out vec4 FragColor;

uniform sampler2D uHdrColor;
uniform sampler2D uVelocityTex;
uniform sampler2D uBloomColor;
uniform sampler2D uVelMaxTex;

uniform vec2 uResolution;
uniform vec2 uOverscanSize;
uniform vec2 uFocal;
uniform vec2 uPrincipal;
uniform vec2 uOverscanPrincipal;
uniform vec3 uDistK123;
uniform vec2 uDistP12;

uniform int uEnableDistortion;
uniform int uEnableMotionBlur;
uniform int uMotionBlurSamples;
uniform int uRollingShutterEnabled;
uniform float uRollingShutterReadoutMs;
uniform float uExposureMs;
uniform int uAutoNormalizeExposure;
uniform float uReferenceExposureMs;
uniform float uExposureCompEv;
uniform float uGainDb;
uniform float uBlackLevel;
uniform float uShotNoiseStrength;
uniform float uSensorNoiseStdDev;
uniform int uMonochromeNoise;
uniform float uNoiseSeed;
uniform int uToneMapMode;
uniform float uBloomIntensity;
uniform float uGamma;

float CamHash12(vec2 p)
{
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

float CamGauss(vec2 px, float seed)
{
    float u1 = CamHash12(px + vec2(seed * 17.3, seed * 31.7));
    float u2 = CamHash12(px * 1.37 + vec2(seed * 53.1, seed * 11.9));
    return (u1 + u2 - 1.0) * 1.41421356;
}

vec3 CamToneAces(vec3 x)
{
    const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

vec3 CamToneAgX(vec3 col)
{
    const mat3 agxMat = mat3(
        0.84247906, 0.04232824, 0.04237565,
        0.07843360, 0.87846864, 0.07843360,
        0.07922375, 0.07916613, 0.87914297);
    const mat3 invAgxMat = mat3(
         1.19687900, -0.05289685, -0.05297163,
        -0.09802088,  1.15190313, -0.09804345,
        -0.09902974, -0.09896118,  1.15107367);
    vec3 val = max(agxMat * col, vec3(1e-6));
    val = clamp((log2(val) - (-12.47393)) / (4.026069 - (-12.47393)), 0.0, 1.0);
    vec3 x2 = val * val;
    vec3 x4 = x2 * x2;
    val = 15.5 * x4 * x2 - 40.14 * x4 * val + 31.96 * x4 - 6.868 * x2 * val + 0.4298 * x2 + 0.1191 * val - 0.00232;
    val = invAgxMat * val;
    return clamp(pow(max(val, vec3(0.0)), vec3(2.2)), 0.0, 1.0);
}

vec3 CamToneNeutral(vec3 x)
{
    const float A = 0.15, B = 0.50, C = 0.10, D = 0.20, E = 0.02, F = 0.30;
    vec3 num = ((x * (A * x + C * B) + D * E) / (x * (A * x + B) + D * F)) - E / F;
    float w = 11.2;
    float denom = ((w * (A * w + C * B) + D * E) / (w * (A * w + B) + D * F)) - E / F;
    return clamp(num / denom, 0.0, 1.0);
}

void main()
{
    vec2 uvSrc = vUv;
    float uPx = vUv.x * uResolution.x;
    float vPx = (1.0 - vUv.y) * uResolution.y;

    if (uEnableDistortion != 0)
    {
        vec2 xd = (vec2(uPx, vPx) - uPrincipal) / max(uFocal, vec2(1.0));
        vec2 x = xd;
        for (int i = 0; i < 8; ++i)
        {
            float r2 = dot(x, x);
            float r4 = r2 * r2;
            float r6 = r4 * r2;
            float radial = 1.0 + uDistK123.x * r2 + uDistK123.y * r4 + uDistK123.z * r6;
            vec2 tang = vec2(
                2.0 * uDistP12.x * x.x * x.y + uDistP12.y * (r2 + 2.0 * x.x * x.x),
                uDistP12.x * (r2 + 2.0 * x.y * x.y) + 2.0 * uDistP12.y * x.x * x.y);
            x = (xd - tang) / max(radial, 0.1);
        }
        float uOs = uFocal.x * x.x + uOverscanPrincipal.x;
        float vOs = uFocal.y * x.y + uOverscanPrincipal.y;
        uvSrc = vec2(uOs / max(uOverscanSize.x, 1.0), 1.0 - vOs / max(uOverscanSize.y, 1.0));
    }
    else if (any(notEqual(uOverscanSize, uResolution)))
    {
        float uOs = uPx + (uOverscanPrincipal.x - uPrincipal.x);
        float vOs = vPx + (uOverscanPrincipal.y - uPrincipal.y);
        uvSrc = vec2(uOs / max(uOverscanSize.x, 1.0), 1.0 - vOs / max(uOverscanSize.y, 1.0));
    }

    vec2 uvClamped = clamp(uvSrc, vec2(0.0), vec2(1.0));
    vec2 velCenter = texture(uVelocityTex, uvClamped).rg;
    vec2 velMax = texture(uVelMaxTex, uvClamped).rg;

    vec2 sampleCenter = uvClamped;
    if (uRollingShutterEnabled != 0 && uExposureMs > 0.01 && dot(velMax, velMax) > 1e-8)
    {
        float rowNorm = (1.0 - vUv.y) - 0.5;
        vec2 shiftedUv = clamp(sampleCenter + velMax * (rowNorm * (uRollingShutterReadoutMs / uExposureMs)), vec2(0.0), vec2(1.0));
        vec2 velShifted = texture(uVelocityTex, shiftedUv).rg;
        if (dot(velCenter, velCenter) > 1e-8 || dot(velShifted, velShifted) > 1e-8)
        {
            sampleCenter = shiftedUv;
        }
    }

    vec3 centerHdr = texture(uHdrColor, sampleCenter).rgb;
    vec2 velSample = texture(uVelocityTex, sampleCenter).rg;
    vec2 velBlurMax = texture(uVelMaxTex, sampleCenter).rg;
    vec2 blurVec = (dot(velBlurMax, velBlurMax) > dot(velSample, velSample)) ? velBlurMax : velSample;

    vec3 hdr = vec3(0.0);
    if (uEnableMotionBlur != 0 && uMotionBlurSamples > 1 && dot(blurVec, blurVec) > 1e-8)
    {
        int n = clamp(uMotionBlurSamples, 2, 32);
        float blurPxLen = length(blurVec * uOverscanSize);
        float centerVelPx = length(velSample * uOverscanSize);
        for (int i = 0; i < 32; ++i)
        {
            if (i >= n) break;
            float t = (float(i) + 0.5) / float(n) - 0.5;
            vec2 tapUv = clamp(sampleCenter + blurVec * t, vec2(0.0), vec2(1.0));
            float distPx = abs(t) * blurPxLen;
            float tapVelPx = length(texture(uVelocityTex, tapUv).rg * uOverscanSize);
            bool contrib = (distPx <= 0.5 * centerVelPx + 0.75) || (distPx <= 0.5 * tapVelPx + 0.75);
            hdr += contrib ? texture(uHdrColor, tapUv).rgb : centerHdr;
        }
        hdr /= float(n);
    }
    else
    {
        hdr = centerHdr;
    }

    hdr += texture(uBloomColor, sampleCenter).rgb * uBloomIntensity;

    float gainLin = pow(10.0, uGainDb / 20.0);
    float expScale = (uAutoNormalizeExposure != 0)
        ? 1.0
        : (max(uExposureMs, 0.01) / max(uReferenceExposureMs, 0.01));
    hdr *= expScale * exp2(uExposureCompEv) * gainLin;

    vec3 mapped = hdr;
    if (uToneMapMode == 0) mapped = CamToneAces(hdr);
    else if (uToneMapMode == 1) mapped = CamToneAgX(hdr);
    else if (uToneMapMode == 2) mapped = hdr / (hdr + vec3(1.0));
    else if (uToneMapMode == 3) mapped = CamToneNeutral(hdr);
    else mapped = clamp(hdr, 0.0, 1.0);

    if (uSensorNoiseStdDev > 0.0 || uShotNoiseStrength > 0.0)
    {
        vec3 nVec;
        if (uMonochromeNoise != 0)
        {
            float g = CamGauss(gl_FragCoord.xy, uNoiseSeed);
            nVec = vec3(g);
        }
        else
        {
            nVec = vec3(
                CamGauss(gl_FragCoord.xy, uNoiseSeed + 1.13),
                CamGauss(gl_FragCoord.xy, uNoiseSeed + 7.41),
                CamGauss(gl_FragCoord.xy, uNoiseSeed + 13.79));
        }
        vec3 shotSigma = sqrt(max(mapped, vec3(0.0))) * uShotNoiseStrength * sqrt(gainLin);
        float readSigma = uSensorNoiseStdDev * gainLin;
        mapped = clamp(mapped + nVec * (shotSigma + vec3(readSigma)), 0.0, 1.0);
    }

    vec3 srgb = pow(max(mapped, vec3(0.0)), vec3(1.0 / max(uGamma, 1.0)));
    srgb = clamp(srgb + vec3(uBlackLevel), 0.0, 1.0);
    FragColor = vec4(srgb, 1.0);
}
)";

    const char* kBloomExtractFrag = R"(
#version 330 core
in vec2 vUv;
out vec4 FragColor;
uniform sampler2D uHdrColor;
uniform float uThreshold;
void main()
{
    vec3 c = texture(uHdrColor, vUv).rgb;
    float lum = dot(c, vec3(0.2126, 0.7152, 0.0722));
    float soft = clamp((lum - uThreshold) / max(lum, 1e-4), 0.0, 1.0);
    FragColor = vec4(c * soft, 1.0);
}
)";

    const char* kBloomBlurFrag = R"(
#version 330 core
in vec2 vUv;
out vec4 FragColor;
uniform sampler2D uSource;
uniform vec2 uTexelOffset;
void main()
{
    const float w[5] = float[5](0.227027, 0.1945946, 0.1216216, 0.054054, 0.016216);
    vec3 sum = texture(uSource, vUv).rgb * w[0];
    for (int i = 1; i < 5; ++i)
    {
        vec2 off = uTexelOffset * float(i);
        sum += texture(uSource, vUv + off).rgb * w[i];
        sum += texture(uSource, vUv - off).rgb * w[i];
    }
    FragColor = vec4(sum, 1.0);
}
)";

    const char* kPostCompositeFrag = R"(
#version 330 core
in vec2 vUv;
out vec4 FragColor;
uniform sampler2D uHdrColor;
uniform sampler2D uBloomColor;
uniform int uToneMapMode; // 0=ACES, 1=AgX, 2=Reinhard, 3=Neutral, 4=LinearOff
uniform float uExposure;
uniform float uBloomIntensity;
uniform float uGamma;

vec3 ToneAces(vec3 x)
{
    const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

vec3 ToneAgX(vec3 col)
{
    const mat3 agxMat = mat3(
        0.84247906, 0.04232824, 0.04237565,
        0.07843360, 0.87846864, 0.07843360,
        0.07922375, 0.07916613, 0.87914297);
    const mat3 invAgxMat = mat3(
         1.19687900, -0.05289685, -0.05297163,
        -0.09802088,  1.15190313, -0.09804345,
        -0.09902974, -0.09896118,  1.15107367);
    vec3 val = max(agxMat * col, vec3(1e-6));
    val = clamp((log2(val) - (-12.47393)) / (4.026069 - (-12.47393)), 0.0, 1.0);
    vec3 x2 = val * val;
    vec3 x4 = x2 * x2;
    val = 15.5 * x4 * x2 - 40.14 * x4 * val + 31.96 * x4 - 6.868 * x2 * val + 0.4298 * x2 + 0.1191 * val - 0.00232;
    val = invAgxMat * val;
    return clamp(pow(max(val, vec3(0.0)), vec3(2.2)), 0.0, 1.0);
}

vec3 ToneNeutral(vec3 x)
{
    const float A = 0.15, B = 0.50, C = 0.10, D = 0.20, E = 0.02, F = 0.30;
    vec3 num = ((x * (A * x + C * B) + D * E) / (x * (A * x + B) + D * F)) - E / F;
    float w = 11.2;
    float denom = ((w * (A * w + C * B) + D * E) / (w * (A * w + B) + D * F)) - E / F;
    return clamp(num / denom, 0.0, 1.0);
}

void main()
{
    vec3 hdr = texture(uHdrColor, vUv).rgb + texture(uBloomColor, vUv).rgb * uBloomIntensity;
    hdr *= exp2(uExposure);

    vec3 mapped = hdr;
    if (uToneMapMode == 0) mapped = ToneAces(hdr);
    else if (uToneMapMode == 1) mapped = ToneAgX(hdr);
    else if (uToneMapMode == 2) mapped = hdr / (hdr + vec3(1.0));
    else if (uToneMapMode == 3) mapped = ToneNeutral(hdr);
    else mapped = clamp(hdr, 0.0, 1.0);

    vec3 srgb = pow(max(mapped, vec3(0.0)), vec3(1.0 / max(uGamma, 1.0)));
    FragColor = vec4(srgb, 1.0);
}
)";

    const char* kDebugLineVert = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aColor;
uniform mat4 uView;
uniform mat4 uProjection;
out vec3 vColor;
void main()
{
    vColor = aColor;
    gl_Position = uProjection * uView * vec4(aPos, 1.0);
}
)";

    const char* kDebugLineFrag = R"(
#version 330 core
in vec3 vColor;
out vec4 FragColor;
void main()
{
    FragColor = vec4(vColor, 1.0);
}
)";

    const char* kLumaFlipFrag = R"(
#version 330 core
in vec2 vUv;
out float FragLuma;
uniform sampler2D uSourceTex;
void main()
{
    vec3 rgb = texture(uSourceTex, vec2(vUv.x, 1.0 - vUv.y)).rgb;
    FragLuma = dot(rgb, vec3(77.0 / 256.0, 150.0 / 256.0, 29.0 / 256.0));
}
)";

    // Shadow depth shaders
    std::string BuildShadowVert(bool instanced)
    {
        std::ostringstream ss;
        ss << "#version 330 core\n"
           << "layout (location = 0) in vec3 aPos;\n"
           << "layout (location = 2) in vec2 aUv0;\n";
        if (instanced)
        {
            ss << "layout (location = 6) in mat4 iModel;\n";
        }
        else
        {
            ss << "uniform mat4 uModel;\n";
        }
        ss << "uniform mat4 uLightViewProj;\n"
           << "out vec3 vWorldPos;\n"
           << "out vec2 vUv0;\n"
           << "void main()\n{\n"
           << "    mat4 M = " << (instanced ? "iModel" : "uModel") << ";\n"
           << "    vec4 wp = M * vec4(aPos, 1.0);\n"
           << "    vWorldPos = wp.xyz;\n"
           << "    vUv0 = aUv0;\n"
           << "    gl_Position = uLightViewProj * wp;\n"
           << "}\n";
        return ss.str();
    }

    std::string BuildShadowFrag(bool vsmMoments, bool linearDistance)
    {
        std::ostringstream ss;
        ss << "#version 330 core\n"
           << "in vec3 vWorldPos;\n"
           << "in vec2 vUv0;\n"
           << "uniform vec3 uLightPos;\n"
           << "uniform float uLightFar;\n"
           << "uniform sampler2D uBaseColorMap;\n"
           << "uniform int uHasBaseColorMap;\n"
           << "uniform int uAlphaMode;\n"
           << "uniform float uAlphaCutoff;\n"
           << "uniform float uBaseAlpha;\n";
        if (vsmMoments)
        {
            ss << "out vec4 FragMoments;\n";
        }
        ss << "void main()\n{\n"
           << "    if (uAlphaMode == 1)\n"
           << "    {\n"
           << "        float a = uBaseAlpha;\n"
           << "        if (uHasBaseColorMap != 0) a *= texture(uBaseColorMap, vUv0).a;\n"
           << "        if (a < uAlphaCutoff) discard;\n"
           << "    }\n";
        if (linearDistance)
        {
            ss << "    float d = length(vWorldPos - uLightPos) / max(uLightFar, 0.1);\n"
               << "    gl_FragDepth = clamp(d, 0.0, 1.0);\n";
            if (vsmMoments)
            {
                ss << "    float z = gl_FragDepth;\n"
                   << "    FragMoments = vec4(z, z * z, 0.0, 1.0);\n";
            }
        }
        else if (vsmMoments)
        {
            ss << "    float z = gl_FragCoord.z;\n"
               << "    float dx = dFdx(z); float dy = dFdy(z);\n"
               << "    FragMoments = vec4(z, z * z + 0.25 * (dx * dx + dy * dy), 0.0, 1.0);\n";
        }
        ss << "}\n";
        return ss.str();
    }

    std::string BuildPbrVert(const PbrShaderKey& key)
    {
        std::ostringstream ss;
        ss << "#version 330 core\n";
        if (key.writeVelocity)
        {
            ss << "#define WRITE_VELOCITY 1\n";
        }
        ss << "layout (location = 0) in vec3 aPos;\n"
           << "layout (location = 1) in vec3 aNormal;\n"
           << "layout (location = 2) in vec2 aUv0;\n"
           << "layout (location = 3) in vec2 aUv1;\n"
           << "layout (location = 4) in vec4 aTangent;\n"
           << "layout (location = 5) in vec4 aColor0;\n";
        if (key.instanced)
        {
            ss << "layout (location = 6) in mat4 iModel;\n"
               << "layout (location = 10) in mat3 iNormalMat;\n"
               << "layout (location = 13) in vec4 iColorTint;\n";
            if (key.writeVelocity)
            {
                ss << "layout (std140) uniform PrevModelBlock { mat4 uPrevModels[256]; };\n"
                   << "uniform int uHasPrevModels;\n";
            }
        }
        else
        {
            ss << "uniform mat4 uModel;\n"
               << "uniform mat3 uNormalMat;\n"
               << "uniform vec4 uColorTint;\n";
            if (key.writeVelocity)
            {
                ss << "uniform mat4 uPrevModel;\n";
            }
        }
        ss << "uniform mat4 uViewProj;\n";
        if (key.writeVelocity)
        {
            ss << "uniform mat4 uPrevViewProj;\n"
               << "out vec4 vClipCurr;\n"
               << "out vec4 vClipPrev;\n";
        }
        ss << "out vec3 vWorldPos;\n"
           << "out vec3 vLocalPos;\n"
           << "out vec3 vNormal;\n"
           << "out vec3 vTangent;\n"
           << "out float vBitangentSign;\n"
           << "out vec2 vUv0;\n"
           << "out vec2 vUv1;\n"
           << "out vec4 vColor0;\n"
           << "out vec4 vInstanceTint;\n"
           << "void main()\n{\n"
           << "    mat4 M = " << (key.instanced ? "iModel" : "uModel") << ";\n"
           << "    mat3 NMat = " << (key.instanced ? "iNormalMat" : "uNormalMat") << ";\n"
           << "    vInstanceTint = " << (key.instanced ? "iColorTint" : "uColorTint") << ";\n"
           << "    vec4 wp = M * vec4(aPos, 1.0);\n"
           << "    vWorldPos = wp.xyz;\n"
           << "    vLocalPos = aPos;\n"
           << "    vNormal = normalize(NMat * aNormal);\n"
           << "    vTangent = normalize(NMat * aTangent.xyz);\n"
           << "    vBitangentSign = aTangent.w;\n"
           << "    vUv0 = aUv0;\n"
           << "    vUv1 = aUv1;\n"
           << "    vColor0 = aColor0;\n"
           << "    gl_Position = uViewProj * wp;\n";
        if (key.writeVelocity)
        {
            if (key.instanced)
            {
                ss << "    mat4 prevM = (uHasPrevModels != 0 && gl_InstanceID < 256) ? uPrevModels[gl_InstanceID] : M;\n";
            }
            else
            {
                ss << "    mat4 prevM = uPrevModel;\n";
            }
            ss << "    vClipCurr = gl_Position;\n"
               << "    vClipPrev = uPrevViewProj * (prevM * vec4(aPos, 1.0));\n";
        }
        ss << "}\n";
        return ss.str();
    }

    const char* kPbrFragHeader = R"(
in vec3 vWorldPos;
in vec3 vLocalPos;
in vec3 vNormal;
in vec3 vTangent;
in float vBitangentSign;
in vec2 vUv0;
in vec2 vUv1;
in vec4 vColor0;
in vec4 vInstanceTint;

#if defined(WRITE_VELOCITY)
in vec4 vClipCurr;
in vec4 vClipPrev;
layout (location = 0) out vec4 FragColor;
layout (location = 1) out vec2 OutVelocity;
vec2 ComputeScreenVelocity()
{
    if (vClipCurr.w <= 1e-4 || vClipPrev.w <= 1e-4) return vec2(0.0);
    vec2 ndcC = vClipCurr.xy / vClipCurr.w;
    vec2 ndcP = vClipPrev.xy / vClipPrev.w;
    return clamp((ndcC - ndcP) * 0.5, vec2(-0.5), vec2(0.5));
}
#define EMIT_OUTPUT(col) do { FragColor = (col); OutVelocity = ComputeScreenVelocity(); } while(false)
#else
out vec4 FragColor;
#define EMIT_OUTPUT(col) do { FragColor = (col); } while(false)
#endif

const float PI = 3.14159265359;

uniform sampler2D uBaseColorMap;
uniform sampler2D uMetallicRoughnessMap;
uniform sampler2D uNormalMap;
uniform sampler2D uOcclusionMap;
uniform sampler2D uEmissiveMap;
uniform sampler2D uClearcoatMap;
uniform sampler2D uClearcoatNormalMap;
uniform samplerCube uIrradianceMap;
uniform samplerCube uPrefilterMap;
uniform sampler2D uBrdfLut;
uniform sampler2DArray uCsmShadowMap;
uniform sampler2D uSpotShadowAtlas;
uniform samplerCube uPointShadowMap0;
uniform samplerCube uPointShadowMap1;
uniform samplerCube uPointShadowMap2;
uniform samplerCube uPointShadowMap3;

uniform mat4 uView;
uniform vec3 uCamPos;
uniform float uTimeS;

uniform vec4 uBaseColorFactor;
uniform float uMetallicFactor;
uniform float uRoughnessFactor;
uniform vec3 uEmissiveFactor;
uniform float uEmissiveStrength;
uniform float uClearcoatFactor;
uniform float uClearcoatRoughnessFactor;
uniform float uIor;
uniform float uSpecularFactor;
uniform vec3 uSpecularColorFactor;
uniform float uNormalScale;
uniform float uOcclusionStrength;
uniform float uAlphaCutoff;
uniform int uAlphaMode;
uniform int uUnlit;
uniform int uDoubleSided;
uniform int uWearCategory; // 0=None,1=Plastic,2=Metal,3=Carpet,4=Matte
uniform float uScratchMultiplier;
uniform float uCarpetWeaveStrength;
uniform int uAllianceLink; // 0=None,1=MatchSync,2=Red,3=Blue

uniform int uHasBaseColorMap;
uniform int uHasMetRoughMap;
uniform int uHasNormalMap;
uniform int uHasOcclusionMap;
uniform int uHasEmissiveMap;
uniform int uHasClearcoatMap;
uniform int uHasClearcoatNormalMap;
uniform vec4 uBaseColorTransform; // offX, offY, scaleX, scaleY

uniform int uLightCount;
uniform vec4 uLightPosRange[24];
uniform vec4 uLightDirCosOut[24];
uniform vec4 uLightColorInt[24];
uniform vec4 uLightCosInRadSlot[24]; // x=cosInner, y=emitterRadius, z=shadowSlot, w=castsShadow
uniform vec3 uKeyDir;
uniform vec3 uKeyColor;

uniform int uAllianceEmissiveMode;
uniform vec3 uMatchActiveColor;
uniform vec3 uAllianceCustomColor;
uniform float uAllianceEmissiveStrength;
uniform float uAlliancePulse;

uniform float uWearIntensity;
uniform float uScratchScale;
uniform float uScuffScale;
uniform vec3 uWearMask; // x=polycarb, y=metals, z=field
uniform int uDiagnosticMode;
uniform int uIblEnabled;
uniform float uIblIntensity;

uniform int uCsmCount;
uniform mat4 uCsmMatrices[4];
uniform vec4 uCsmSplits;
uniform float uCsmTexelSize;
uniform int uSpotCount;
uniform mat4 uSpotMatrices[16];
uniform vec4 uSpotAtlasRects[16];
uniform float uSpotAtlasTexelSize;
uniform int uPointCount;
uniform vec4 uPointPosRange[4];
uniform float uShadowBias;
uniform float uShadowNormalBias;
uniform float uPcssLightSizeScale;
uniform float uVsmBleedReduction;
)";

    const char* kPbrFragNoiseAndWear = R"(
float Hash31(vec3 p)
{
    p = fract(p * 0.1031);
    p += dot(p, p.yzx + 33.33);
    return fract((p.x + p.y) * p.z);
}

float ValueNoise3D(vec3 p)
{
    vec3 i = floor(p);
    vec3 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float n000 = Hash31(i + vec3(0,0,0));
    float n100 = Hash31(i + vec3(1,0,0));
    float n010 = Hash31(i + vec3(0,1,0));
    float n110 = Hash31(i + vec3(1,1,0));
    float n001 = Hash31(i + vec3(0,0,1));
    float n101 = Hash31(i + vec3(1,0,1));
    float n011 = Hash31(i + vec3(0,1,1));
    float n111 = Hash31(i + vec3(1,1,1));
    float nx00 = mix(n000, n100, f.x);
    float nx10 = mix(n010, n110, f.x);
    float nx01 = mix(n001, n101, f.x);
    float nx11 = mix(n011, n111, f.x);
    float nxy0 = mix(nx00, nx10, f.y);
    float nxy1 = mix(nx01, nx11, f.y);
    return mix(nxy0, nxy1, f.z);
}

float EvaluateScratchSignal(vec3 pos, vec3 nrm, float scratchScale, float scuffScale)
{
    // Directional anisotropic streaks across 3 axes for tri-planar UV-free wear
    vec3 p1 = pos * vec3(scratchScale * 2.4, scratchScale * 0.35, scratchScale * 0.9);
    vec3 p2 = pos * vec3(scratchScale * 0.4, scratchScale * 2.2, scratchScale * 1.1) + vec3(7.3, 2.1, 4.7);
    float s1 = pow(1.0 - abs(ValueNoise3D(p1) * 2.0 - 1.0), 4.0);
    float s2 = pow(1.0 - abs(ValueNoise3D(p2) * 2.0 - 1.0), 4.0);
    float scuff = smoothstep(0.42, 0.85, ValueNoise3D(pos * scuffScale));
    float streaks = max(s1, s2) * 0.75 + scuff * 0.45;
    return clamp(streaks, 0.0, 1.0);
}
)";

    const char* kPbrFragShadowHelpers = R"(
const vec2 kPoisson16[16] = vec2[16](
    vec2(-0.94201624, -0.39906216), vec2( 0.94558609, -0.76890725),
    vec2(-0.09418410, -0.92938870), vec2( 0.34495938,  0.29387760),
    vec2(-0.91588581,  0.45771432), vec2(-0.81544232, -0.87912464),
    vec2(-0.38277543,  0.27676845), vec2( 0.97484398,  0.75648379),
    vec2( 0.44323325, -0.97511554), vec2( 0.53742981, -0.47373420),
    vec2(-0.26496911, -0.41893023), vec2( 0.79197514,  0.19090188),
    vec2(-0.24188840,  0.99706507), vec2(-0.81409955,  0.91437590),
    vec2( 0.19984126,  0.78641367), vec2( 0.14383161, -0.14100790)
);

float InterleavedGradientNoise(vec2 pixel)
{
    vec3 magic = vec3(0.06711056, 0.00583715, 52.9829189);
    return fract(magic.z * fract(dot(pixel, magic.xy)));
}

float EvalVsmChebyshev(vec2 moments, float cmpDepth, float bleedRed)
{
    if (cmpDepth <= moments.x) return 1.0;
    float variance = max(moments.y - moments.x * moments.x, 0.000015);
    float d = cmpDepth - moments.x;
    float pMax = variance / (variance + d * d);
    return clamp((pMax - bleedRed) / max(1.0 - bleedRed, 0.001), 0.0, 1.0);
}

float SampleCsmShadow(vec3 worldPos, vec3 geomNormal, vec3 lightDir)
{
#if defined(SHADOW_PROJ_CSM) || defined(SHADOW_PROJ_HYBRID)
    if (uCsmCount <= 0) return 1.0;
    float viewDepth = -(uView * vec4(worldPos, 1.0)).z;
    int layer = uCsmCount - 1;
    for (int i = 0; i < 4; ++i)
    {
        if (i >= uCsmCount) break;
        if (viewDepth < uCsmSplits[i]) { layer = i; break; }
    }

    vec3 biasedPos = worldPos + geomNormal * (uShadowNormalBias * float(layer + 1));
    vec4 sc = uCsmMatrices[layer] * vec4(biasedPos, 1.0);
    vec3 proj = sc.xyz / max(sc.w, 1e-5);
    proj = proj * 0.5 + 0.5;
    if (proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0 || proj.z > 1.0) return 1.0;

    float bias = uShadowBias * (1.0 + 1.5 * (1.0 - max(dot(geomNormal, -lightDir), 0.0)));
    float cmp = proj.z - bias;

#if defined(SHADOW_FILTER_VSM)
    vec2 mom = texture(uCsmShadowMap, vec3(proj.xy, float(layer))).rg;
    return EvalVsmChebyshev(mom, cmp, uVsmBleedReduction);
#elif defined(SHADOW_FILTER_HARD)
    return (cmp <= texture(uCsmShadowMap, vec3(proj.xy, float(layer))).r) ? 1.0 : 0.0;
#elif defined(SHADOW_FILTER_PCF3)
    float sum = 0.0;
    for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
            sum += (cmp <= texture(uCsmShadowMap, vec3(proj.xy + vec2(x, y) * uCsmTexelSize, float(layer))).r) ? 1.0 : 0.0;
    return sum / 9.0;
#elif defined(SHADOW_FILTER_PCF5)
    float sum = 0.0;
    for (int x = -2; x <= 2; ++x)
        for (int y = -2; y <= 2; ++y)
            sum += (cmp <= texture(uCsmShadowMap, vec3(proj.xy + vec2(x, y) * uCsmTexelSize, float(layer))).r) ? 1.0 : 0.0;
    return sum / 25.0;
#elif defined(SHADOW_FILTER_POISSON)
    float ang = InterleavedGradientNoise(gl_FragCoord.xy) * 6.2831853;
    float s = sin(ang), c = cos(ang);
    mat2 rot = mat2(c, -s, s, c);
    float sum = 0.0;
    float radius = 2.2 * uCsmTexelSize;
    for (int i = 0; i < 8; ++i)
        sum += (cmp <= texture(uCsmShadowMap, vec3(proj.xy + (rot * kPoisson16[i * 2]) * radius, float(layer))).r) ? 1.0 : 0.0;
    return sum / 8.0;
#else // PCSS
    float ang = InterleavedGradientNoise(gl_FragCoord.xy) * 6.2831853;
    float s = sin(ang), c = cos(ang);
    mat2 rot = mat2(c, -s, s, c);
    float blockerSum = 0.0;
    int blockers = 0;
    float searchRadius = 8.0 * uPcssLightSizeScale * uCsmTexelSize;
    for (int i = 0; i < 6; ++i)
    {
        float d = texture(uCsmShadowMap, vec3(proj.xy + (rot * kPoisson16[i * 2]) * searchRadius, float(layer))).r;
        if (d < cmp) { blockerSum += d; ++blockers; }
    }
    if (blockers == 0) return 1.0;
    float avgBlocker = blockerSum / float(blockers);
    float penumbra = clamp((cmp - avgBlocker) / max(avgBlocker, 0.05), 0.0005, 0.06);
    float filterR = clamp(penumbra * 45.0 * uPcssLightSizeScale, 1.2, 12.0) * uCsmTexelSize;
    float sum = 0.0;
    for (int i = 0; i < 8; ++i)
        sum += (cmp <= texture(uCsmShadowMap, vec3(proj.xy + (rot * kPoisson16[i * 2 + 1]) * filterR, float(layer))).r) ? 1.0 : 0.0;
    return sum / 8.0;
#endif
#else
    return 1.0;
#endif
}

float SampleSpotShadow(int slot, vec3 worldPos, vec3 geomNormal, vec3 lightDir, float emitterRadius)
{
#if defined(SHADOW_PROJ_SPOT) || defined(SHADOW_PROJ_HYBRID)
    if (slot < 0 || slot >= uSpotCount || slot >= 16) return 1.0;
    vec3 biasedPos = worldPos + geomNormal * uShadowNormalBias;
    vec4 sc = uSpotMatrices[slot] * vec4(biasedPos, 1.0);
    if (sc.w <= 0.001) return 1.0;
    vec3 proj = sc.xyz / sc.w;
    proj = proj * 0.5 + 0.5;
    if (proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0 || proj.z > 1.0) return 1.0;

    vec4 rect = uSpotAtlasRects[slot];
    vec2 lo = rect.xy + vec2(uSpotAtlasTexelSize);
    vec2 hi = rect.xy + rect.zw - vec2(uSpotAtlasTexelSize);
    vec2 atlasUv = clamp(rect.xy + proj.xy * rect.zw, lo, hi);
    float bias = uShadowBias * (1.0 + 1.5 * (1.0 - max(dot(geomNormal, -lightDir), 0.0)));
    float cmp = proj.z - bias;

#if defined(SHADOW_FILTER_VSM)
    vec2 mom = texture(uSpotShadowAtlas, atlasUv).rg;
    return EvalVsmChebyshev(mom, cmp, uVsmBleedReduction);
#elif defined(SHADOW_FILTER_HARD)
    return (cmp <= texture(uSpotShadowAtlas, atlasUv).r) ? 1.0 : 0.0;
#elif defined(SHADOW_FILTER_PCF3)
    float sum = 0.0;
    for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
            sum += (cmp <= texture(uSpotShadowAtlas, clamp(atlasUv + vec2(x, y) * uSpotAtlasTexelSize, lo, hi)).r) ? 1.0 : 0.0;
    return sum / 9.0;
#elif defined(SHADOW_FILTER_PCF5)
    float sum = 0.0;
    for (int x = -2; x <= 2; ++x)
        for (int y = -2; y <= 2; ++y)
            sum += (cmp <= texture(uSpotShadowAtlas, clamp(atlasUv + vec2(x, y) * uSpotAtlasTexelSize, lo, hi)).r) ? 1.0 : 0.0;
    return sum / 25.0;
#elif defined(SHADOW_FILTER_POISSON)
    float ang = InterleavedGradientNoise(gl_FragCoord.xy) * 6.2831853;
    float s = sin(ang), c = cos(ang);
    mat2 rot = mat2(c, -s, s, c);
    float sum = 0.0;
    float r = 2.0 * uSpotAtlasTexelSize;
    for (int i = 0; i < 8; ++i)
        sum += (cmp <= texture(uSpotShadowAtlas, clamp(atlasUv + (rot * kPoisson16[i * 2]) * r, lo, hi)).r) ? 1.0 : 0.0;
    return sum / 8.0;
#else // PCSS
    float ang = InterleavedGradientNoise(gl_FragCoord.xy) * 6.2831853;
    float s = sin(ang), c = cos(ang);
    mat2 rot = mat2(c, -s, s, c);
    float blockerSum = 0.0;
    int blockers = 0;
    float lightUvRadius = clamp(emitterRadius * 0.035 * uPcssLightSizeScale, 0.002, 0.025) * rect.z;
    for (int i = 0; i < 6; ++i)
    {
        float d = texture(uSpotShadowAtlas, clamp(atlasUv + (rot * kPoisson16[i * 2]) * lightUvRadius, lo, hi)).r;
        if (d < cmp) { blockerSum += d; ++blockers; }
    }
    if (blockers == 0) return 1.0;
    float avgBlocker = blockerSum / float(blockers);
    float penumbra = (cmp - avgBlocker) / max(avgBlocker, 0.05);
    float filterR = clamp(penumbra * lightUvRadius * 4.5, 1.5 * uSpotAtlasTexelSize, lightUvRadius * 1.8);
    float sum = 0.0;
    for (int i = 0; i < 8; ++i)
        sum += (cmp <= texture(uSpotShadowAtlas, clamp(atlasUv + (rot * kPoisson16[i * 2 + 1]) * filterR, lo, hi)).r) ? 1.0 : 0.0;
    return sum / 8.0;
#endif
#else
    return 1.0;
#endif
}

float SamplePointCube(int slot, vec3 dir)
{
    if (slot == 0) return texture(uPointShadowMap0, dir).r;
    if (slot == 1) return texture(uPointShadowMap1, dir).r;
    if (slot == 2) return texture(uPointShadowMap2, dir).r;
    return texture(uPointShadowMap3, dir).r;
}

float SamplePointShadow(int slot, vec3 worldPos, vec3 geomNormal)
{
#if defined(SHADOW_PROJ_POINT)
    if (slot < 0 || slot >= uPointCount || slot >= 4) return 1.0;
    vec3 fragToLight = (worldPos + geomNormal * uShadowNormalBias) - uPointPosRange[slot].xyz;
    float curDist = length(fragToLight) / max(uPointPosRange[slot].w, 0.1);
    if (curDist >= 1.0) return 1.0;
    float bias = uShadowBias * 1.5;
    float cmp = curDist - bias;
#if defined(SHADOW_FILTER_HARD)
    return (cmp <= SamplePointCube(slot, fragToLight)) ? 1.0 : 0.0;
#else
    const vec3 offsets[8] = vec3[8](
        vec3( 1, 1, 1), vec3(-1, 1, 1), vec3( 1,-1, 1), vec3(-1,-1, 1),
        vec3( 1, 1,-1), vec3(-1, 1,-1), vec3( 1,-1,-1), vec3(-1,-1,-1));
    float radius = 0.015 * uPcssLightSizeScale;
    float sum = 0.0;
    for (int i = 0; i < 8; ++i)
        sum += (cmp <= SamplePointCube(slot, fragToLight + offsets[i] * radius)) ? 1.0 : 0.0;
    return sum / 8.0;
#endif
#else
    return 1.0;
#endif
}
)";

    const char* kPbrFragMain = R"(
float DistributionGGX(vec3 N, vec3 H, float roughness)
{
    float a = roughness * roughness;
    float a2 = a * a;
    float NdotH = max(dot(N, H), 0.0);
    float denom = (NdotH * NdotH) * (a2 - 1.0) + 1.0;
    return a2 / max(PI * denom * denom, 1e-6);
}

float GeometrySchlickGGX(float NdotV, float roughness)
{
    float r = (roughness + 1.0);
    float k = (r * r) / 8.0;
    return NdotV / max(NdotV * (1.0 - k) + k, 1e-6);
}

float GeometrySmith(vec3 N, vec3 V, vec3 L, float roughness)
{
    return GeometrySchlickGGX(max(dot(N, V), 0.0), roughness)
         * GeometrySchlickGGX(max(dot(N, L), 0.0), roughness);
}

vec3 FresnelSchlick(float cosTheta, vec3 F0)
{
    return F0 + (1.0 - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

vec3 FresnelSchlickRoughness(float cosTheta, vec3 F0, float roughness)
{
    return F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

vec2 TransformUv(vec2 uv, vec4 xform)
{
    return uv * xform.zw + xform.xy;
}

vec3 ResolveAllianceOverrideColor()
{
    if (uAllianceLink == 2) return vec3(1.0, 0.08, 0.08);
    if (uAllianceLink == 3) return vec3(0.08, 0.35, 1.0);
    if (uAllianceEmissiveMode == 1) return vec3(1.0, 0.08, 0.08);
    if (uAllianceEmissiveMode == 2) return vec3(0.08, 0.35, 1.0);
    if (uAllianceEmissiveMode == 3) return uAllianceCustomColor;
    if (uAllianceEmissiveMode == 4)
    {
        float t = uTimeS * 1.4;
        return 0.5 + 0.5 * cos(t + vec3(0.0, 2.094, 4.188));
    }
    return uMatchActiveColor;
}

void main()
{
    vec2 uv0 = TransformUv(vUv0, uBaseColorTransform);

    vec4 baseSample = (uHasBaseColorMap != 0) ? texture(uBaseColorMap, uv0) : vec4(1.0);
    vec4 baseColor = baseSample * uBaseColorFactor * vColor0 * vInstanceTint;

    if (uAlphaMode == 1 && baseColor.a < uAlphaCutoff) discard;
    if (baseColor.a <= 0.001) discard;

    vec3 geomN = normalize(vNormal);
    if (uDoubleSided != 0 && !gl_FrontFacing) geomN = -geomN;

    float metallic = clamp(uMetallicFactor, 0.0, 1.0);
    float roughness = clamp(uRoughnessFactor, 0.04, 1.0);
    if (uHasMetRoughMap != 0)
    {
        vec4 mr = texture(uMetallicRoughnessMap, uv0);
        roughness = clamp(roughness * mr.g, 0.04, 1.0);
        metallic = clamp(metallic * mr.b, 0.0, 1.0);
    }

    vec3 N = geomN;
    vec3 T = normalize(vTangent - geomN * dot(geomN, vTangent));
    vec3 B = cross(geomN, T) * vBitangentSign;
#if defined(TIER_ULTRA) || defined(TIER_HIGH)
    if (uHasNormalMap != 0)
    {
        vec3 nMap = texture(uNormalMap, uv0).xyz * 2.0 - 1.0;
        nMap.xy *= uNormalScale;
        N = normalize(mat3(T, B, geomN) * nMap);
    }
#endif

    float ao = 1.0;
#if defined(TIER_ULTRA) || defined(TIER_HIGH)
    if (uHasOcclusionMap != 0)
    {
        ao = mix(1.0, texture(uOcclusionMap, uv0).r, uOcclusionStrength);
    }
#endif

    float clearcoat = uClearcoatFactor;
    float clearcoatRoughness = clamp(uClearcoatRoughnessFactor, 0.04, 1.0);
#if defined(TIER_ULTRA)
    if (uHasClearcoatMap != 0) clearcoat *= texture(uClearcoatMap, uv0).r;

    // Procedural Match Wear & Scratches (Ultra tier)
    float wearCatMask = 0.0;
    if (uWearCategory == 1) wearCatMask = uWearMask.x;
    else if (uWearCategory == 2) wearCatMask = uWearMask.y;
    else if (uWearCategory == 3 || uWearCategory == 4) wearCatMask = uWearMask.z;

    float effWear = uWearIntensity * uScratchMultiplier * wearCatMask;
    if (effWear > 0.005)
    {
        float scratch = EvaluateScratchSignal(vWorldPos, geomN, uScratchScale, uScuffScale);
        float w = clamp(scratch * effWear, 0.0, 1.0);
        roughness = clamp(mix(roughness, 0.72, w * 0.65), 0.04, 1.0);
        clearcoat = clamp(clearcoat * (1.0 - w * 0.75), 0.0, 1.0);
        clearcoatRoughness = clamp(clearcoatRoughness + w * 0.35, 0.04, 1.0);
        // Micro-scratch tangent normal ripple
        float dS = ValueNoise3D(vWorldPos * uScratchScale * 1.9) - 0.5;
        N = normalize(N + T * (dS * w * 0.14));
    }

    // Subtle procedural carpet weave micro-grain
    if (uCarpetWeaveStrength > 0.01)
    {
        float weave = sin(vWorldPos.x * 180.0) * sin(vWorldPos.z * 180.0);
        baseColor.rgb *= (1.0 + weave * 0.03 * uCarpetWeaveStrength);
        roughness = clamp(roughness + abs(weave) * 0.04, 0.04, 1.0);
    }
#endif

    vec3 emissive = uEmissiveFactor * uEmissiveStrength;
    if (uHasEmissiveMap != 0) emissive *= texture(uEmissiveMap, uv0).rgb;
    if (uAllianceLink != 0)
    {
        if (uAllianceEmissiveMode == 5)
        {
            emissive = vec3(0.0);
        }
        else
        {
            vec3 acol = ResolveAllianceOverrideColor();
            emissive = acol * uAllianceEmissiveStrength * (1.0 + uAlliancePulse);
            baseColor.rgb = mix(baseColor.rgb, acol, 0.65);
        }
    }

    // Diagnostic mode views
#if defined(TIER_DIAGNOSTIC)
    if (uDiagnosticMode == 2) { EMIT_OUTPUT(vec4(pow(baseColor.rgb, vec3(1.0)), baseColor.a)); return; }
    if (uDiagnosticMode == 3) { EMIT_OUTPUT(vec4(N * 0.5 + 0.5, 1.0)); return; }
    if (uDiagnosticMode == 4) { EMIT_OUTPUT(vec4(vec3(roughness), 1.0)); return; }
    if (uDiagnosticMode == 5) { EMIT_OUTPUT(vec4(vec3(metallic), 1.0)); return; }
    if (uDiagnosticMode == 6) { EMIT_OUTPUT(vec4(vec3(ao), 1.0)); return; }
    if (uDiagnosticMode == 7)
    {
        float vd = -(uView * vec4(vWorldPos, 1.0)).z;
        vec3 cascCol = vec3(0.2, 0.9, 0.3);
        if (vd > uCsmSplits.x) cascCol = vec3(0.95, 0.75, 0.15);
        if (vd > uCsmSplits.y) cascCol = vec3(0.95, 0.25, 0.2);
        if (vd > uCsmSplits.z) cascCol = vec3(0.55, 0.25, 0.95);
        float sh = SampleCsmShadow(vWorldPos, geomN, uKeyDir);
        EMIT_OUTPUT(vec4(cascCol * (0.35 + 0.65 * sh), 1.0));
        return;
    }
    // White clay diagnostic Lambert + key shadow
    float clayDiff = max(dot(N, -uKeyDir), 0.0);
    float claySh = SampleCsmShadow(vWorldPos, geomN, uKeyDir);
    vec3 clay = vec3(0.76) * (0.25 + 0.75 * clayDiff * claySh);
    EMIT_OUTPUT(vec4(clay, baseColor.a));
    return;
#endif

    if (uUnlit != 0)
    {
        EMIT_OUTPUT(vec4(baseColor.rgb + emissive, baseColor.a));
        return;
    }

#if defined(TIER_LOW)
    float diffLow = max(dot(N, -uKeyDir), 0.0);
    float shLow = SampleCsmShadow(vWorldPos, geomN, uKeyDir);
    vec3 litLow = baseColor.rgb * (0.32 + 0.68 * diffLow * shLow * uKeyColor) + emissive;
    EMIT_OUTPUT(vec4(litLow, baseColor.a));
    return;
#endif

    vec3 V = normalize(uCamPos - vWorldPos);
    float NdotV = max(dot(N, V), 1e-4);

    // Dielectric F0 from IOR + KHR_materials_specular
    float f0Scalar = pow((uIor - 1.0) / (uIor + 1.0), 2.0);
    vec3 dielectricF0 = min(vec3(f0Scalar) * uSpecularColorFactor * uSpecularFactor, vec3(1.0));
    vec3 F0 = mix(dielectricF0, baseColor.rgb, metallic);

    vec3 Lo = vec3(0.0);
    float keyShadow = 1.0;
#if defined(SHADOW_PROJ_CSM) || defined(SHADOW_PROJ_HYBRID)
    keyShadow = SampleCsmShadow(vWorldPos, geomN, uKeyDir);
#endif

    for (int i = 0; i < 24; ++i)
    {
        if (i >= uLightCount) break;
        vec3 lPos = uLightPosRange[i].xyz;
        float lRange = uLightPosRange[i].w;
        vec3 lAxis = uLightDirCosOut[i].xyz;
        float cosOuter = uLightDirCosOut[i].w;
        vec3 lColor = uLightColorInt[i].rgb;
        float lInt = uLightColorInt[i].w;
        float cosInner = uLightCosInRadSlot[i].x;
        float emitterRadius = uLightCosInRadSlot[i].y;
        int shadowSlot = int(uLightCosInRadSlot[i].z + 0.5);

        vec3 toLight = lPos - vWorldPos;
        float dist = length(toLight);
        if (dist > lRange || dist < 1e-4) continue;
        vec3 L = toLight / dist;

        // Spot cone attenuation
        float cosTheta = dot(-L, lAxis);
        float spotAtten = clamp((cosTheta - cosOuter) / max(cosInner - cosOuter, 1e-4), 0.0, 1.0);
        if (spotAtten <= 0.001) continue;

        float NdotL = max(dot(N, L), 0.0);
        if (NdotL <= 0.0) continue;

        float distRatio = dist / max(lRange, 1.0);
        float window = clamp(1.0 - distRatio * distRatio * distRatio * distRatio, 0.0, 1.0);
        float attenuation = (window * window) / (dist * dist + 1.0);
        vec3 radiance = lColor * (lInt * attenuation * spotAtten);

        float shadow = keyShadow;
#if defined(SHADOW_PROJ_SPOT)
        shadow = (shadowSlot >= 0) ? SampleSpotShadow(shadowSlot, vWorldPos, geomN, -L, emitterRadius) : 1.0;
#elif defined(SHADOW_PROJ_HYBRID)
        if (shadowSlot >= 0)
            shadow = min(keyShadow, SampleSpotShadow(shadowSlot, vWorldPos, geomN, -L, emitterRadius));
#elif defined(SHADOW_PROJ_POINT)
        shadow = (shadowSlot >= 0) ? SamplePointShadow(shadowSlot, vWorldPos, geomN) : 1.0;
#endif

        vec3 H = normalize(V + L);

        float NDF = DistributionGGX(N, H, roughness);
        float G = GeometrySmith(N, V, L, roughness);
        vec3 F = FresnelSchlick(max(dot(H, V), 0.0), F0);

        vec3 specular = (NDF * G * F) / max(4.0 * NdotV * NdotL, 1e-4);
        vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
        vec3 contrib = (kD * baseColor.rgb / PI + specular) * radiance * NdotL * shadow;

#if defined(TIER_ULTRA)
        if (clearcoat > 0.01)
        {
            float ccNDF = DistributionGGX(geomN, H, clearcoatRoughness);
            float ccG = GeometrySmith(geomN, V, L, clearcoatRoughness);
            float ccF = 0.04 + 0.96 * pow(1.0 - max(dot(H, V), 0.0), 5.0);
            float ccSpec = (ccNDF * ccG * ccF) / max(4.0 * max(dot(geomN, V), 1e-4) * max(dot(geomN, L), 1e-4), 1e-4);
            contrib = contrib * (1.0 - clearcoat * ccF) + vec3(ccSpec * clearcoat) * radiance * max(dot(geomN, L), 0.0) * shadow;
        }
#endif
        Lo += contrib;
    }

    // Ambient / IBL
    vec3 ambient = vec3(0.0);
#if defined(TIER_ULTRA) || defined(TIER_HIGH)
    if (uIblEnabled != 0)
    {
        vec3 F_ibl = FresnelSchlickRoughness(NdotV, F0, roughness);
        vec3 kD_ibl = (1.0 - F_ibl) * (1.0 - metallic);
        vec3 irradiance = texture(uIrradianceMap, N).rgb;
        vec3 diffuseIbl = irradiance * baseColor.rgb;

        vec3 R = reflect(-V, N);
        const float MAX_REFLECTION_LOD = 4.0;
        vec3 prefiltered = textureLod(uPrefilterMap, R, roughness * MAX_REFLECTION_LOD).rgb;
        vec2 brdf = texture(uBrdfLut, vec2(NdotV, roughness)).rg;
        vec3 specularIbl = prefiltered * (F_ibl * brdf.x + brdf.y);

        ambient = (kD_ibl * diffuseIbl + specularIbl) * uIblIntensity * ao;

#if defined(TIER_ULTRA)
        if (clearcoat > 0.01)
        {
            float ccNdotV = max(dot(geomN, V), 1e-4);
            vec3 ccR = reflect(-V, geomN);
            vec3 ccPrefiltered = textureLod(uPrefilterMap, ccR, clearcoatRoughness * MAX_REFLECTION_LOD).rgb;
            vec2 ccBrdf = texture(uBrdfLut, vec2(ccNdotV, clearcoatRoughness)).rg;
            float ccF = 0.04 + 0.96 * pow(1.0 - ccNdotV, 5.0);
            ambient = ambient * (1.0 - clearcoat * ccF) + ccPrefiltered * (ccF * ccBrdf.x + ccBrdf.y) * clearcoat * uIblIntensity * ao;
        }
#endif
    }
    else
    {
        ambient = vec3(0.14) * baseColor.rgb * ao;
    }
#else
    // Medium tier: fast hemisphere ambient without cubemap sampling
    float hemi = 0.5 + 0.5 * N.y;
    ambient = mix(vec3(0.08), vec3(0.22), hemi) * baseColor.rgb * ao;
#endif

    vec3 color = ambient + Lo + emissive;
    EMIT_OUTPUT(vec4(color, baseColor.a));
}
)";
} // namespace

ShaderLibrary::~ShaderLibrary()
{
    Shutdown();
}

GLuint ShaderLibrary::CompileProgram(const std::string& vertSrc, const std::string& fragSrc, const char* label)
{
    auto translateForTarget = [](const std::string& src) -> std::string
    {
#if FRCBANANASIM_USE_GLES
        const std::string desktopHdr = "#version 330 core";
        const std::string glesHdr =
            "#version 320 es\n"
            "precision highp float;\n"
            "precision highp int;\n"
            "precision highp sampler2D;\n"
            "precision highp sampler2DArray;\n"
            "precision highp samplerCube;";
        std::string out = src;
        const size_t pos = out.find(desktopHdr);
        if (pos != std::string::npos)
        {
            out.replace(pos, desktopHdr.size(), glesHdr);
        }
        return out;
#else
        return src;
#endif
    };

    const std::string targetVert = translateForTarget(vertSrc);
    const std::string targetFrag = translateForTarget(fragSrc);

    auto compileStage = [&](GLenum type, const std::string& src, const char* stageName) -> GLuint
    {
        GLuint s = glCreateShader(type);
        const char* cstr = src.c_str();
        glShaderSource(s, 1, &cstr, nullptr);
        glCompileShader(s);
        GLint ok = 0;
        glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
        if (!ok)
        {
            char buf[2048];
            glGetShaderInfoLog(s, sizeof(buf), nullptr, buf);
            lastError_ = std::string(label) + " (" + stageName + "): " + buf;
            SIM_LOG_ERROR("Shader compile error [" << lastError_ << "]");
            glDeleteShader(s);
            return 0;
        }
        return s;
    };

    const GLuint vs = compileStage(GL_VERTEX_SHADER, targetVert, "vert");
    if (!vs) return 0;
    const GLuint fs = compileStage(GL_FRAGMENT_SHADER, targetFrag, "frag");
    if (!fs)
    {
        glDeleteShader(vs);
        return 0;
    }

    GLuint prog = glCreateProgram();
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    glLinkProgram(prog);
    glDeleteShader(vs);
    glDeleteShader(fs);

    GLint ok = 0;
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok)
    {
        char buf[2048];
        glGetProgramInfoLog(prog, sizeof(buf), nullptr, buf);
        lastError_ = std::string(label) + " (link): " + buf;
        SIM_LOG_ERROR("Shader link error [" << lastError_ << "]");
        glDeleteProgram(prog);
        return 0;
    }
    return prog;
}

void ShaderLibrary::BindStandardPbrSamplers(GLuint prog)
{
    if (!prog) return;
    glUseProgram(prog);
    auto setUnit = [&](const char* name, int unit)
    {
        const GLint loc = glGetUniformLocation(prog, name);
        if (loc >= 0) glUniform1i(loc, unit);
    };
    setUnit("uBaseColorMap", 0);
    setUnit("uMetallicRoughnessMap", 1);
    setUnit("uNormalMap", 2);
    setUnit("uOcclusionMap", 3);
    setUnit("uEmissiveMap", 4);
    setUnit("uClearcoatMap", 5);
    setUnit("uClearcoatNormalMap", 6);
    setUnit("uIrradianceMap", 7);
    setUnit("uPrefilterMap", 8);
    setUnit("uBrdfLut", 9);
    setUnit("uCsmShadowMap", 10);
    setUnit("uSpotShadowAtlas", 11);
    setUnit("uPointShadowMap0", 12);
    setUnit("uPointShadowMap1", 13);
    setUnit("uPointShadowMap2", 14);
    setUnit("uPointShadowMap3", 15);
    const GLuint prevBlk = glGetUniformBlockIndex(prog, "PrevModelBlock");
    if (prevBlk != GL_INVALID_INDEX)
    {
        glUniformBlockBinding(prog, prevBlk, 0);
    }
}

bool ShaderLibrary::InitializeCoreShaders()
{
    Shutdown();

    vsmBlurProgram_ = CompileProgram(kFullscreenQuadVert, kVsmBlurFrag, "vsm_blur");
    arenaEnvProgram_ = CompileProgram(kCubemapPassVert, kArenaEnvFrag, "arena_env");
    equirectToCubeProgram_ = CompileProgram(kCubemapPassVert, kEquirectToCubeFrag, "equirect_to_cube");
    irradianceConvProgram_ = CompileProgram(kCubemapPassVert, kIrradianceConvFrag, "irradiance_conv");
    prefilterEnvProgram_ = CompileProgram(kCubemapPassVert, kPrefilterEnvFrag, "prefilter_env");
    brdfLutProgram_ = CompileProgram(kFullscreenQuadVert, kBrdfLutFrag, "brdf_lut");
    skyboxProgram_ = CompileProgram(kSkyboxVert, kSkyboxFrag, "skybox");
    skyboxVelProgram_ = CompileProgram(kSkyboxVelVert, kSkyboxVelFrag, "skybox_vel");
    sceneTriProgram_ = CompileProgram(kSceneTriVert, kSceneTriFrag, "scene_tri");
    sceneTriVelProgram_ = CompileProgram(kSceneTriVelVert, kSceneTriVelFrag, "scene_tri_vel");
    cameraOpticsProgram_ = CompileProgram(kFullscreenQuadVert, kCameraOpticsFrag, "camera_optics");
    velTileProgram_ = CompileProgram(kFullscreenQuadVert, kVelTileFrag, "vel_tile");
    velNeighborMaxProgram_ = CompileProgram(kFullscreenQuadVert, kVelNeighborMaxFrag, "vel_neighbor_max");
    bloomExtractProgram_ = CompileProgram(kFullscreenQuadVert, kBloomExtractFrag, "bloom_extract");
    bloomBlurProgram_ = CompileProgram(kFullscreenQuadVert, kBloomBlurFrag, "bloom_blur");
    postCompositeProgram_ = CompileProgram(kFullscreenQuadVert, kPostCompositeFrag, "post_composite");
    debugLineProgram_ = CompileProgram(kDebugLineVert, kDebugLineFrag, "debug_line");
    lumaFlipProgram_ = CompileProgram(kFullscreenQuadVert, kLumaFlipFrag, "luma_flip");

    for (int inst = 0; inst < 2; ++inst)
    {
        for (int vsm = 0; vsm < 2; ++vsm)
        {
            for (int lin = 0; lin < 2; ++lin)
            {
                const std::string vs = BuildShadowVert(inst != 0);
                const std::string fs = BuildShadowFrag(vsm != 0, lin != 0);
                shadowPrograms_[inst][vsm][lin] = CompileProgram(vs, fs, "shadow_depth");
                if (!shadowPrograms_[inst][vsm][lin]) return false;
                CacheShadowUniforms(shadowPrograms_[inst][vsm][lin]);
            }
        }
    }

    if (!(vsmBlurProgram_ && arenaEnvProgram_ && equirectToCubeProgram_
        && irradianceConvProgram_ && prefilterEnvProgram_ && brdfLutProgram_
        && skyboxProgram_ && skyboxVelProgram_ && sceneTriProgram_ && sceneTriVelProgram_
        && cameraOpticsProgram_ && velTileProgram_ && velNeighborMaxProgram_ && bloomExtractProgram_ && bloomBlurProgram_
        && postCompositeProgram_ && debugLineProgram_ && lumaFlipProgram_))
    {
        return false;
    }

    auto& u = commonUniforms_;
    u = CommonUniformLocs{};
    u.vsmSourceTex = glGetUniformLocation(vsmBlurProgram_, "uSourceTex");
    u.vsmTileRect = glGetUniformLocation(vsmBlurProgram_, "uTileRect");
    u.vsmTexelOffset = glGetUniformLocation(vsmBlurProgram_, "uTexelOffset");

    u.skyboxRotViewProj = glGetUniformLocation(skyboxProgram_, "uRotViewProj");
    u.skyboxExposure = glGetUniformLocation(skyboxProgram_, "uExposure");
    u.skyboxEnvMap = glGetUniformLocation(skyboxProgram_, "uEnvMap");
    u.skyboxVelRotViewProj = glGetUniformLocation(skyboxVelProgram_, "uRotViewProj");
    u.skyboxVelPrevRotViewProj = glGetUniformLocation(skyboxVelProgram_, "uPrevRotViewProj");
    u.skyboxVelExposure = glGetUniformLocation(skyboxVelProgram_, "uExposure");
    u.skyboxVelEnvMap = glGetUniformLocation(skyboxVelProgram_, "uEnvMap");

    u.sceneTriViewProj = glGetUniformLocation(sceneTriProgram_, "uViewProj");
    u.sceneTriVelViewProj = glGetUniformLocation(sceneTriVelProgram_, "uViewProj");
    u.sceneTriVelPrevViewProj = glGetUniformLocation(sceneTriVelProgram_, "uPrevViewProj");

    u.debugLineView = glGetUniformLocation(debugLineProgram_, "uView");
    u.debugLineProjection = glGetUniformLocation(debugLineProgram_, "uProjection");

    u.bloomExtractHdrColor = glGetUniformLocation(bloomExtractProgram_, "uHdrColor");
    u.bloomExtractThreshold = glGetUniformLocation(bloomExtractProgram_, "uThreshold");
    u.bloomBlurSource = glGetUniformLocation(bloomBlurProgram_, "uSource");
    u.bloomBlurTexelOffset = glGetUniformLocation(bloomBlurProgram_, "uTexelOffset");

    u.postHdrColor = glGetUniformLocation(postCompositeProgram_, "uHdrColor");
    u.postBloomColor = glGetUniformLocation(postCompositeProgram_, "uBloomColor");
    u.postToneMapMode = glGetUniformLocation(postCompositeProgram_, "uToneMapMode");
    u.postExposure = glGetUniformLocation(postCompositeProgram_, "uExposure");
    u.postBloomIntensity = glGetUniformLocation(postCompositeProgram_, "uBloomIntensity");
    u.postGamma = glGetUniformLocation(postCompositeProgram_, "uGamma");

    u.velTileVelocityTex = glGetUniformLocation(velTileProgram_, "uVelocityTex");
    u.velTileInputSize = glGetUniformLocation(velTileProgram_, "uInputSize");
    u.velNbTileTex = glGetUniformLocation(velNeighborMaxProgram_, "uVelTileTex");
    u.velNbTileSize = glGetUniformLocation(velNeighborMaxProgram_, "uTileSize");

    u.optHdrColor = glGetUniformLocation(cameraOpticsProgram_, "uHdrColor");
    u.optVelocityTex = glGetUniformLocation(cameraOpticsProgram_, "uVelocityTex");
    u.optBloomColor = glGetUniformLocation(cameraOpticsProgram_, "uBloomColor");
    u.optVelMaxTex = glGetUniformLocation(cameraOpticsProgram_, "uVelMaxTex");
    u.optResolution = glGetUniformLocation(cameraOpticsProgram_, "uResolution");
    u.optOverscanSize = glGetUniformLocation(cameraOpticsProgram_, "uOverscanSize");
    u.optFocal = glGetUniformLocation(cameraOpticsProgram_, "uFocal");
    u.optPrincipal = glGetUniformLocation(cameraOpticsProgram_, "uPrincipal");
    u.optOverscanPrincipal = glGetUniformLocation(cameraOpticsProgram_, "uOverscanPrincipal");
    u.optDistK123 = glGetUniformLocation(cameraOpticsProgram_, "uDistK123");
    u.optDistP12 = glGetUniformLocation(cameraOpticsProgram_, "uDistP12");
    u.optEnableDistortion = glGetUniformLocation(cameraOpticsProgram_, "uEnableDistortion");
    u.optEnableMotionBlur = glGetUniformLocation(cameraOpticsProgram_, "uEnableMotionBlur");
    u.optMotionBlurSamples = glGetUniformLocation(cameraOpticsProgram_, "uMotionBlurSamples");
    u.optRollingShutterEnabled = glGetUniformLocation(cameraOpticsProgram_, "uRollingShutterEnabled");
    u.optRollingShutterReadoutMs = glGetUniformLocation(cameraOpticsProgram_, "uRollingShutterReadoutMs");
    u.optExposureMs = glGetUniformLocation(cameraOpticsProgram_, "uExposureMs");
    u.optAutoNormalizeExposure = glGetUniformLocation(cameraOpticsProgram_, "uAutoNormalizeExposure");
    u.optReferenceExposureMs = glGetUniformLocation(cameraOpticsProgram_, "uReferenceExposureMs");
    u.optExposureCompEv = glGetUniformLocation(cameraOpticsProgram_, "uExposureCompEv");
    u.optGainDb = glGetUniformLocation(cameraOpticsProgram_, "uGainDb");
    u.optBlackLevel = glGetUniformLocation(cameraOpticsProgram_, "uBlackLevel");
    u.optShotNoiseStrength = glGetUniformLocation(cameraOpticsProgram_, "uShotNoiseStrength");
    u.optSensorNoiseStdDev = glGetUniformLocation(cameraOpticsProgram_, "uSensorNoiseStdDev");
    u.optMonochromeNoise = glGetUniformLocation(cameraOpticsProgram_, "uMonochromeNoise");
    u.optNoiseSeed = glGetUniformLocation(cameraOpticsProgram_, "uNoiseSeed");
    u.optToneMapMode = glGetUniformLocation(cameraOpticsProgram_, "uToneMapMode");
    u.optBloomIntensity = glGetUniformLocation(cameraOpticsProgram_, "uBloomIntensity");
    u.optGamma = glGetUniformLocation(cameraOpticsProgram_, "uGamma");

    u.lumaSourceTex = glGetUniformLocation(lumaFlipProgram_, "uSourceTex");

    return true;
}

void ShaderLibrary::Shutdown()
{
    for (auto& [k, prog] : pbrCache_)
    {
        if (prog) glDeleteProgram(prog);
    }
    pbrCache_.clear();
    pbrUniformCache_.clear();
    shadowUniformCache_.clear();

    for (int inst = 0; inst < 2; ++inst)
        for (int vsm = 0; vsm < 2; ++vsm)
            for (int lin = 0; lin < 2; ++lin)
                if (shadowPrograms_[inst][vsm][lin])
                {
                    glDeleteProgram(shadowPrograms_[inst][vsm][lin]);
                    shadowPrograms_[inst][vsm][lin] = 0;
                }

    auto del = [](GLuint& p) { if (p) { glDeleteProgram(p); p = 0; } };
    del(vsmBlurProgram_);
    del(arenaEnvProgram_);
    del(equirectToCubeProgram_);
    del(irradianceConvProgram_);
    del(prefilterEnvProgram_);
    del(brdfLutProgram_);
    del(skyboxProgram_);
    del(skyboxVelProgram_);
    del(sceneTriProgram_);
    del(sceneTriVelProgram_);
    del(cameraOpticsProgram_);
    del(velTileProgram_);
    del(velNeighborMaxProgram_);
    del(bloomExtractProgram_);
    del(bloomBlurProgram_);
    del(postCompositeProgram_);
    del(debugLineProgram_);
    del(lumaFlipProgram_);
}

GLuint ShaderLibrary::GetShadowDepthProgram(bool instanced, bool vsmMoments, bool linearDistance)
{
    return shadowPrograms_[instanced ? 1 : 0][vsmMoments ? 1 : 0][linearDistance ? 1 : 0];
}

GLuint ShaderLibrary::GetPbrProgram(const PbrShaderKey& key)
{
    auto it = pbrCache_.find(key);
    if (it != pbrCache_.end()) return it->second;

    std::ostringstream defs;
    defs << "#version 330 core\n";
    if (key.writeVelocity)
    {
        defs << "#define WRITE_VELOCITY 1\n";
    }
    switch (key.tier)
    {
    case RenderFidelityTier::Ultra: defs << "#define TIER_ULTRA 1\n"; break;
    case RenderFidelityTier::High: defs << "#define TIER_HIGH 1\n"; break;
    case RenderFidelityTier::Medium: defs << "#define TIER_MEDIUM 1\n"; break;
    case RenderFidelityTier::LowLegacy: defs << "#define TIER_LOW 1\n"; break;
    case RenderFidelityTier::DiagnosticClay: defs << "#define TIER_DIAGNOSTIC 1\n"; break;
    }

    switch (key.shadowProj)
    {
    case ShadowProjectionMode::Off: defs << "#define SHADOW_PROJ_OFF 1\n"; break;
    case ShadowProjectionMode::CascadedDirectional: defs << "#define SHADOW_PROJ_CSM 1\n"; break;
    case ShadowProjectionMode::MultiSpotAtlas: defs << "#define SHADOW_PROJ_SPOT 1\n"; break;
    case ShadowProjectionMode::PointCubemap: defs << "#define SHADOW_PROJ_POINT 1\n"; break;
    case ShadowProjectionMode::HybridCsmPlusSpotAtlas: defs << "#define SHADOW_PROJ_HYBRID 1\n"; break;
    }

    switch (key.shadowFilter)
    {
    case ShadowFilterMode::Hard: defs << "#define SHADOW_FILTER_HARD 1\n"; break;
    case ShadowFilterMode::Pcf3x3: defs << "#define SHADOW_FILTER_PCF3 1\n"; break;
    case ShadowFilterMode::Pcf5x5: defs << "#define SHADOW_FILTER_PCF5 1\n"; break;
    case ShadowFilterMode::RotatedPoisson: defs << "#define SHADOW_FILTER_POISSON 1\n"; break;
    case ShadowFilterMode::Pcss: defs << "#define SHADOW_FILTER_PCSS 1\n"; break;
    case ShadowFilterMode::Vsm: defs << "#define SHADOW_FILTER_VSM 1\n"; break;
    }

    std::string fragSrc = defs.str();
    fragSrc += kPbrFragHeader;
    fragSrc += kPbrFragNoiseAndWear;
    fragSrc += kPbrFragShadowHelpers;
    fragSrc += kPbrFragMain;

    const std::string vertSrc = BuildPbrVert(key);
    const GLuint prog = CompileProgram(vertSrc, fragSrc, "pbr_main");
    if (prog)
    {
        BindStandardPbrSamplers(prog);
        CachePbrUniforms(prog);
        pbrCache_[key] = prog;
    }
    return prog;
}

void ShaderLibrary::CachePbrUniforms(GLuint prog)
{
    PbrUniformLocs loc{};
    loc.uModel = glGetUniformLocation(prog, "uModel");
    loc.uPrevModel = glGetUniformLocation(prog, "uPrevModel");
    loc.uNormalMat = glGetUniformLocation(prog, "uNormalMat");
    loc.uColorTint = glGetUniformLocation(prog, "uColorTint");
    loc.uViewProj = glGetUniformLocation(prog, "uViewProj");
    loc.uPrevViewProj = glGetUniformLocation(prog, "uPrevViewProj");
    loc.uHasPrevModels = glGetUniformLocation(prog, "uHasPrevModels");
    loc.uView = glGetUniformLocation(prog, "uView");
    loc.uCamPos = glGetUniformLocation(prog, "uCamPos");
    loc.uTimeS = glGetUniformLocation(prog, "uTimeS");

    loc.uBaseColorFactor = glGetUniformLocation(prog, "uBaseColorFactor");
    loc.uMetallicFactor = glGetUniformLocation(prog, "uMetallicFactor");
    loc.uRoughnessFactor = glGetUniformLocation(prog, "uRoughnessFactor");
    loc.uEmissiveFactor = glGetUniformLocation(prog, "uEmissiveFactor");
    loc.uEmissiveStrength = glGetUniformLocation(prog, "uEmissiveStrength");
    loc.uClearcoatFactor = glGetUniformLocation(prog, "uClearcoatFactor");
    loc.uClearcoatRoughnessFactor = glGetUniformLocation(prog, "uClearcoatRoughnessFactor");
    loc.uIor = glGetUniformLocation(prog, "uIor");
    loc.uSpecularFactor = glGetUniformLocation(prog, "uSpecularFactor");
    loc.uSpecularColorFactor = glGetUniformLocation(prog, "uSpecularColorFactor");
    loc.uNormalScale = glGetUniformLocation(prog, "uNormalScale");
    loc.uOcclusionStrength = glGetUniformLocation(prog, "uOcclusionStrength");
    loc.uAlphaCutoff = glGetUniformLocation(prog, "uAlphaCutoff");
    loc.uAlphaMode = glGetUniformLocation(prog, "uAlphaMode");
    loc.uUnlit = glGetUniformLocation(prog, "uUnlit");
    loc.uDoubleSided = glGetUniformLocation(prog, "uDoubleSided");
    loc.uWearCategory = glGetUniformLocation(prog, "uWearCategory");
    loc.uScratchMultiplier = glGetUniformLocation(prog, "uScratchMultiplier");
    loc.uCarpetWeaveStrength = glGetUniformLocation(prog, "uCarpetWeaveStrength");
    loc.uAllianceLink = glGetUniformLocation(prog, "uAllianceLink");

    loc.uHasBaseColorMap = glGetUniformLocation(prog, "uHasBaseColorMap");
    loc.uHasMetRoughMap = glGetUniformLocation(prog, "uHasMetRoughMap");
    loc.uHasNormalMap = glGetUniformLocation(prog, "uHasNormalMap");
    loc.uHasOcclusionMap = glGetUniformLocation(prog, "uHasOcclusionMap");
    loc.uHasEmissiveMap = glGetUniformLocation(prog, "uHasEmissiveMap");
    loc.uHasClearcoatMap = glGetUniformLocation(prog, "uHasClearcoatMap");
    loc.uHasClearcoatNormalMap = glGetUniformLocation(prog, "uHasClearcoatNormalMap");
    loc.uBaseColorTransform = glGetUniformLocation(prog, "uBaseColorTransform");

    loc.uLightCount = glGetUniformLocation(prog, "uLightCount");
    loc.uLightPosRange = glGetUniformLocation(prog, "uLightPosRange");
    loc.uLightDirCosOut = glGetUniformLocation(prog, "uLightDirCosOut");
    loc.uLightColorInt = glGetUniformLocation(prog, "uLightColorInt");
    loc.uLightCosInRadSlot = glGetUniformLocation(prog, "uLightCosInRadSlot");
    loc.uKeyDir = glGetUniformLocation(prog, "uKeyDir");
    loc.uKeyColor = glGetUniformLocation(prog, "uKeyColor");

    loc.uAllianceEmissiveMode = glGetUniformLocation(prog, "uAllianceEmissiveMode");
    loc.uMatchActiveColor = glGetUniformLocation(prog, "uMatchActiveColor");
    loc.uAllianceCustomColor = glGetUniformLocation(prog, "uAllianceCustomColor");
    loc.uAllianceEmissiveStrength = glGetUniformLocation(prog, "uAllianceEmissiveStrength");
    loc.uAlliancePulse = glGetUniformLocation(prog, "uAlliancePulse");

    loc.uWearIntensity = glGetUniformLocation(prog, "uWearIntensity");
    loc.uScratchScale = glGetUniformLocation(prog, "uScratchScale");
    loc.uScuffScale = glGetUniformLocation(prog, "uScuffScale");
    loc.uWearMask = glGetUniformLocation(prog, "uWearMask");
    loc.uDiagnosticMode = glGetUniformLocation(prog, "uDiagnosticMode");
    loc.uIblEnabled = glGetUniformLocation(prog, "uIblEnabled");
    loc.uIblIntensity = glGetUniformLocation(prog, "uIblIntensity");

    loc.uCsmCount = glGetUniformLocation(prog, "uCsmCount");
    loc.uCsmMatrices = glGetUniformLocation(prog, "uCsmMatrices");
    loc.uCsmSplits = glGetUniformLocation(prog, "uCsmSplits");
    loc.uCsmTexelSize = glGetUniformLocation(prog, "uCsmTexelSize");
    loc.uSpotCount = glGetUniformLocation(prog, "uSpotCount");
    loc.uSpotMatrices = glGetUniformLocation(prog, "uSpotMatrices");
    loc.uSpotAtlasRects = glGetUniformLocation(prog, "uSpotAtlasRects");
    loc.uSpotAtlasTexelSize = glGetUniformLocation(prog, "uSpotAtlasTexelSize");
    loc.uPointCount = glGetUniformLocation(prog, "uPointCount");
    loc.uPointPosRange = glGetUniformLocation(prog, "uPointPosRange");
    loc.uShadowBias = glGetUniformLocation(prog, "uShadowBias");
    loc.uShadowNormalBias = glGetUniformLocation(prog, "uShadowNormalBias");
    loc.uPcssLightSizeScale = glGetUniformLocation(prog, "uPcssLightSizeScale");
    loc.uVsmBleedReduction = glGetUniformLocation(prog, "uVsmBleedReduction");
    pbrUniformCache_[prog] = loc;
}

void ShaderLibrary::CacheShadowUniforms(GLuint prog)
{
    ShadowUniformLocs loc{};
    loc.uModel = glGetUniformLocation(prog, "uModel");
    loc.uLightViewProj = glGetUniformLocation(prog, "uLightViewProj");
    loc.uLightPos = glGetUniformLocation(prog, "uLightPos");
    loc.uLightFar = glGetUniformLocation(prog, "uLightFar");
    loc.uAlphaMode = glGetUniformLocation(prog, "uAlphaMode");
    loc.uAlphaCutoff = glGetUniformLocation(prog, "uAlphaCutoff");
    loc.uBaseAlpha = glGetUniformLocation(prog, "uBaseAlpha");
    loc.uBaseColorMap = glGetUniformLocation(prog, "uBaseColorMap");
    loc.uHasBaseColorMap = glGetUniformLocation(prog, "uHasBaseColorMap");
    shadowUniformCache_[prog] = loc;
}

const PbrUniformLocs& ShaderLibrary::GetPbrUniformLocs(GLuint prog) const
{
    static const PbrUniformLocs kEmpty{};
    auto it = pbrUniformCache_.find(prog);
    return (it != pbrUniformCache_.end()) ? it->second : kEmpty;
}

const ShadowUniformLocs& ShaderLibrary::GetShadowUniformLocs(GLuint prog) const
{
    static const ShadowUniformLocs kEmpty{};
    auto it = shadowUniformCache_.find(prog);
    return (it != shadowUniformCache_.end()) ? it->second : kEmpty;
}

bool ShaderLibrary::PrecompileAllPbrPermutations(bool instancedOnly)
{
    for (int t = 0; t <= 4; ++t)
    {
        for (int p = 0; p <= 4; ++p)
        {
            for (int f = 0; f <= 5; ++f)
            {
                PbrShaderKey key;
                key.tier = static_cast<RenderFidelityTier>(t);
                key.shadowProj = static_cast<ShadowProjectionMode>(p);
                key.shadowFilter = static_cast<ShadowFilterMode>(f);
                key.instanced = true;
                if (!GetPbrProgram(key)) return false;
                if (!instancedOnly)
                {
                    key.instanced = false;
                    if (!GetPbrProgram(key)) return false;
                }
            }
        }
    }
    return true;
}
} // namespace FRCBananaSim::Renderer
