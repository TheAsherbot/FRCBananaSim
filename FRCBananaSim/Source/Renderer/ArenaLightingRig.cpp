/**
 * @file ArenaLightingRig.cpp
 * @brief Implementation of parametric FRC venue lighting synthesis and Kelvin color science.
 */

#include "Renderer/ArenaLightingRig.h"

#include <glm/geometric.hpp>
#include <glm/vec2.hpp>

#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Renderer
{
namespace
{
    struct FixtureProfile
    {
        float innerHalfAngleDeg;
        float outerHalfAngleDeg;
        float baseIntensity;
        float emitterRadiusM;
        float rangeMultiplier;
    };

    FixtureProfile GetFixtureProfile(FixtureType type)
    {
        switch (type)
        {
        case FixtureType::UfoHighBay:
            return { 36.0f, 52.5f, 145.0f, 0.28f, 2.8f };
        case FixtureType::LinearHighBay:
            return { 44.0f, 60.0f, 130.0f, 0.65f, 3.0f };
        case FixtureType::StadiumNarrowSpot:
            return { 16.0f, 25.0f, 235.0f, 0.20f, 3.4f };
        case FixtureType::PerimeterTruss:
            return { 26.0f, 37.5f, 165.0f, 0.32f, 3.2f };
        case FixtureType::SkylightPanel:
            return { 58.0f, 75.0f, 120.0f, 1.10f, 3.4f };
        }
        return { 36.0f, 52.5f, 145.0f, 0.28f, 2.8f };
    }

    glm::vec3 SafeNormalize(const glm::vec3& v, const glm::vec3& fallback)
    {
        const float len2 = glm::dot(v, v);
        if (!std::isfinite(len2) || len2 < 1e-8f) return fallback;
        return v / std::sqrt(len2);
    }
} // namespace

glm::vec3 ArenaLightingRig::SrgbToLinear(const glm::vec3& srgb)
{
    return glm::vec3(
        std::pow(std::clamp(srgb.r, 0.0f, 1.0f), 2.2f),
        std::pow(std::clamp(srgb.g, 0.0f, 1.0f), 2.2f),
        std::pow(std::clamp(srgb.b, 0.0f, 1.0f), 2.2f));
}

glm::vec3 ArenaLightingRig::KelvinToLinearRgb(float kelvin, float criTint)
{
    const float k = std::clamp(kelvin, 2000.0f, 10000.0f) / 100.0f;
    float r = 255.0f, g = 255.0f, b = 255.0f;

    if (k <= 66.0f)
    {
        r = 255.0f;
        g = 99.4708025861f * std::log(k) - 161.1195681661f;
        if (k <= 19.0f)
        {
            b = 0.0f;
        }
        else
        {
            b = 138.5177312231f * std::log(k - 10.0f) - 305.0447927307f;
        }
    }
    else
    {
        r = 329.698727446f * std::pow(k - 60.0f, -0.1332047592f);
        g = 288.1221695283f * std::pow(k - 60.0f, -0.0755148492f);
        b = 255.0f;
    }

    glm::vec3 srgb(
        std::clamp(r / 255.0f, 0.0f, 1.0f),
        std::clamp(g / 255.0f, 0.0f, 1.0f),
        std::clamp(b / 255.0f, 0.0f, 1.0f));

    if (std::abs(criTint) > 1e-4f)
    {
        srgb.g = std::clamp(srgb.g * (1.0f + 0.08f * criTint), 0.0f, 1.0f);
    }

    const float maxC = std::max({ srgb.r, srgb.g, srgb.b, 1e-4f });
    srgb /= maxC;
    return SrgbToLinear(srgb);
}

std::vector<ArenaLight> ArenaLightingRig::GenerateArenaLights(const ArenaRigParams& params)
{
    const int count = std::clamp(params.lightCount, 1, 24);
    const float h = std::clamp(params.ceilingHeightM, 3.0f, 24.0f);
    // Engine coordinates: X = arena width (8.21m), Y = up, Z = arena length (16.54m)
    const float halfW = std::clamp(params.arenaWidthM, 4.0f, 24.0f) * 0.5f;
    const float halfL = std::clamp(params.arenaLengthM, 6.0f, 36.0f) * 0.5f;

    const FixtureProfile prof = GetFixtureProfile(params.fixtureType);
    const glm::vec3 baseColor = params.useCustomRgb
        ? SrgbToLinear(params.customRgb)
        : KelvinToLinearRgb(params.kelvin, params.criTint);

    // Scale intensity modestly with ceiling height and inversely with sqrt(count) so
    // switching from 4 to 24 lights keeps overall exposure consistent.
    const float heightFactor = (h / 10.0f) * (h / 10.0f);
    const float countNorm = 3.2f / std::sqrt(static_cast<float>(count));
    const float perLightIntensity = prof.baseIntensity * std::clamp(heightFactor, 0.35f, 3.2f)
        * std::clamp(countNorm, 0.45f, 2.2f) * std::max(0.0f, params.masterIntensity);

    std::vector<std::pair<glm::vec3, glm::vec3>> posAim(count);

    switch (params.arrangement)
    {
    case RigArrangement::UniformGrid:
    {
        const float targetAspect = (halfL / std::max(halfW, 0.1f));
        int bestCols = 1;
        int bestRows = count;
        float bestErr = 1e9f;
        for (int c = 1; c <= count; ++c)
        {
            const int r = (count + c - 1) / c;
            const float aspect = static_cast<float>(r) / static_cast<float>(c);
            const int emptySlots = c * r - count;
            const float err = std::abs(aspect - targetAspect) + 0.35f * static_cast<float>(emptySlots);
            if (err < bestErr)
            {
                bestErr = err;
                bestCols = c;
                bestRows = r;
            }
        }

        int idx = 0;
        for (int r = 0; r < bestRows && idx < count; ++r)
        {
            const int colsInRow = (r == bestRows - 1) ? (count - idx) : bestCols;
            const float tz = (bestRows == 1) ? 0.0f : (-1.0f + 2.0f * (static_cast<float>(r) + 0.5f) / static_cast<float>(bestRows) - 0.0f);
            const float z = (bestRows == 1) ? 0.0f : (tz * halfL * 0.88f);
            for (int c = 0; c < colsInRow && idx < count; ++c)
            {
                const float tx = (colsInRow == 1) ? 0.0f : (-1.0f + 2.0f * (static_cast<float>(c) + 0.5f) / static_cast<float>(colsInRow));
                const float x = (colsInRow == 1) ? 0.0f : (tx * halfW * 0.82f);
                posAim[idx++] = { glm::vec3(x, h, z), glm::vec3(x * 0.72f, 0.0f, z * 0.85f) };
            }
        }
        break;
    }

    case RigArrangement::ParallelTrussRows:
    {
        const int rows = (count >= 12) ? 3 : 2;
        const float xOffsets3[3] = { -halfW * 0.58f, 0.0f, halfW * 0.58f };
        const float xOffsets2[2] = { -halfW * 0.52f, halfW * 0.52f };
        int idx = 0;
        for (int r = 0; r < rows && idx < count; ++r)
        {
            const int remainingRows = rows - r;
            const int nInRow = (count - idx + remainingRows - 1) / remainingRows;
            const float x = (rows == 3) ? xOffsets3[r] : xOffsets2[r];
            for (int k = 0; k < nInRow && idx < count; ++k)
            {
                const float u = (nInRow == 1) ? 0.0f : (-1.0f + 2.0f * static_cast<float>(k) / static_cast<float>(nInRow - 1));
                const float z = u * halfL * 0.80f;
                posAim[idx++] = { glm::vec3(x, h, z), glm::vec3(x * 0.35f, 0.0f, z * 0.90f) };
            }
        }
        break;
    }

    case RigArrangement::PerimeterRing:
    {
        const float rx = halfW * 0.96f;
        const float rz = halfL * 0.94f;
        const float perim = 4.0f * (rx + rz);
        for (int i = 0; i < count; ++i)
        {
            float d = (static_cast<float>(i) + 0.5f) / static_cast<float>(count) * perim;
            glm::vec3 pos(0.0f, h, 0.0f);
            if (d < 2.0f * rx)
            {
                pos = glm::vec3(-rx + d, h, -rz);
            }
            else if ((d -= 2.0f * rx) < 2.0f * rz)
            {
                pos = glm::vec3(rx, h, -rz + d);
            }
            else if ((d -= 2.0f * rz) < 2.0f * rx)
            {
                pos = glm::vec3(rx - d, h, rz);
            }
            else
            {
                d -= 2.0f * rx;
                pos = glm::vec3(-rx, h, rz - d);
            }
            const glm::vec3 aim(pos.x * 0.20f, 0.0f, pos.z * 0.45f);
            posAim[i] = { pos, aim };
        }
        break;
    }

    case RigArrangement::ChampionshipCluster:
    {
        const int corners = std::min(4, count);
        const glm::vec2 cornerSign[4] = { { -1, -1 }, { 1, -1 }, { 1, 1 }, { -1, 1 } };
        for (int c = 0; c < corners; ++c)
        {
            const float x = cornerSign[c].x * halfW * 0.88f;
            const float z = cornerSign[c].y * halfL * 0.88f;
            posAim[c] = { glm::vec3(x, h, z), glm::vec3(x * 0.35f, 0.0f, z * 0.45f) };
        }
        const int centerCount = count - corners;
        if (centerCount > 0)
        {
            const int cols = (centerCount >= 6) ? 2 : 1;
            const int rows = (centerCount + cols - 1) / cols;
            int idx = corners;
            for (int r = 0; r < rows && idx < count; ++r)
            {
                const int colsInRow = (r == rows - 1) ? (count - idx) : cols;
                const float z = (rows == 1) ? 0.0f : ((-1.0f + 2.0f * static_cast<float>(r) / static_cast<float>(rows - 1)) * halfL * 0.42f);
                for (int c = 0; c < colsInRow && idx < count; ++c)
                {
                    const float x = (colsInRow == 1) ? 0.0f : ((-1.0f + 2.0f * static_cast<float>(c) / static_cast<float>(colsInRow - 1)) * halfW * 0.35f);
                    posAim[idx++] = { glm::vec3(x, h, z), glm::vec3(x * 0.55f, 0.0f, z * 0.70f) };
                }
            }
        }
        break;
    }

    case RigArrangement::SingleOverheadKey:
    {
        for (int i = 0; i < count; ++i)
        {
            const float jitter = static_cast<float>(i) * 0.8f;
            posAim[i] = {
                glm::vec3(-halfW * 0.45f + jitter, h, -halfL * 0.25f),
                glm::vec3(0.0f, 0.0f, 0.0f)
            };
        }
        break;
    }
    }

    std::vector<ArenaLight> lights;
    lights.reserve(count);
    for (int i = 0; i < count; ++i)
    {
        ArenaLight l;
        l.index = i;
        l.fixtureType = params.fixtureType;
        l.position = posAim[i].first;
        l.aimTarget = posAim[i].second;
        l.color = baseColor;
        l.intensity = perLightIntensity;
        l.rangeM = std::max(14.0f, h * prof.rangeMultiplier);
        l.innerConeDeg = std::clamp(prof.innerHalfAngleDeg * params.beamSpreadScale, 6.0f, 78.0f);
        l.outerConeDeg = std::clamp(prof.outerHalfAngleDeg * params.beamSpreadScale, l.innerConeDeg + 4.0f, 86.0f);
        l.virtualEmitterRadiusM = prof.emitterRadiusM;
        l.castsShadow = true;
        l.enabled = true;

        for (const auto& ov : params.individualOverrides)
        {
            if (ov.index == i)
            {
                l.enabled = ov.enabled;
                l.castsShadow = ov.castsShadow;
                l.position += ov.posOffset;
                l.aimTarget += ov.aimOffset;
                if (ov.hasColorOverride) l.color = SrgbToLinear(ov.colorOverride);
                l.intensity *= std::max(0.0f, ov.intensityScale);
                break;
            }
        }

        l.direction = SafeNormalize(l.aimTarget - l.position, glm::vec3(0.0f, -1.0f, 0.0f));
        lights.push_back(l);
    }

    return lights;
}

void ArenaLightingRig::ComputePrimaryKeyDirection(const std::vector<ArenaLight>& lights, glm::vec3& outDirToScene, glm::vec3& outColor)
{
    glm::vec3 weightedDir(0.0f);
    glm::vec3 weightedColor(0.0f);
    float totalWeight = 0.0f;

    for (const auto& l : lights)
    {
        if (!l.enabled || l.intensity <= 1e-4f) continue;
        weightedDir += l.direction * l.intensity;
        weightedColor += l.color * l.intensity;
        totalWeight += l.intensity;
    }

    if (totalWeight > 1e-4f)
    {
        // Slightly tilt straight-down grids so directional shadows show crisp side relief
        glm::vec3 dir = weightedDir / totalWeight;
        if (std::hypot(dir.x, dir.z) < 0.15f)
        {
            dir = SafeNormalize(dir + glm::vec3(-0.26f, 0.0f, -0.20f), glm::vec3(-0.26f, -0.94f, -0.20f));
        }
        else
        {
            dir = SafeNormalize(dir, glm::vec3(-0.26f, -0.94f, -0.20f));
        }
        outDirToScene = dir;
        outColor = weightedColor / totalWeight;
    }
    else
    {
        outDirToScene = glm::normalize(glm::vec3(-0.30f, -1.0f, -0.22f));
        outColor = glm::vec3(1.0f);
    }
}
} // namespace FRCBananaSim::Renderer
