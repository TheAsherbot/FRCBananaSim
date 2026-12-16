/**
 * @file ArenaLightingRig.h
 * @brief Parametric FRC venue lighting synthesizer (Kelvin math, ceiling layouts, fixture profiles, and per-light overrides).
 */

#pragma once

#include "Renderer/RenderSettings.h"

#include <glm/vec3.hpp>

#include <vector>

namespace FRCBananaSim::Renderer
{
    struct ArenaLight
    {
        int index = 0;
        bool enabled = true;
        bool castsShadow = true;

        glm::vec3 position{ 0.0f, 11.0f, 0.0f };
        glm::vec3 direction{ 0.0f, -1.0f, 0.0f };
        glm::vec3 aimTarget{ 0.0f, 0.0f, 0.0f };

        glm::vec3 color{ 1.0f, 1.0f, 1.0f }; // Linear RGB
        float intensity = 120.0f;
        float rangeM = 32.0f;

        float innerConeDeg = 40.0f;
        float outerConeDeg = 52.5f;
        float virtualEmitterRadiusM = 0.25f;
        FixtureType fixtureType = FixtureType::UfoHighBay;
    };

    class ArenaLightingRig
    {
    public:
        /**
         * @brief Converts correlated color temperature (2200K-8000K) to normalized linear RGB.
         */
        static glm::vec3 KelvinToLinearRgb(float kelvin, float criTint = 0.0f);

        /**
         * @brief Converts sRGB color in [0,1] to linear RGB.
         */
        static glm::vec3 SrgbToLinear(const glm::vec3& srgb);

        /**
         * @brief Synthesizes an overhead FRC arena lighting rig from parametric settings and per-light overrides.
         */
        static std::vector<ArenaLight> GenerateArenaLights(const ArenaRigParams& params);

        /**
         * @brief Computes a dominant directional key light vector & color for Cascaded Shadow Maps / LowLegacy fallback.
         */
        static void ComputePrimaryKeyDirection(const std::vector<ArenaLight>& lights, glm::vec3& outDirToScene, glm::vec3& outColor);
    };
}
