/**
 * @file ColorContourSolver.h
 * @brief 100% pixel-space RGB->HSV thresholding, morphological erosion/dilation, connected-component
 *        contour extraction, filtering/sorting, and optional binary mask preview output.
 */

#pragma once

#include "Renderer/CameraOptics.h"
#include "Robot/Schema/RobotSidecar.h"

#include <glm/vec2.hpp>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace FRCBananaSim::Vision
{
    struct ColorContourBlob
    {
        int id = 0;
        int pixelCount = 0;
        int perimeterPx = 0;
        int minX = 0;
        int minY = 0;
        int maxX = 0;
        int maxY = 0;
        double centroidX = 0.0;
        double centroidY = 0.0;
        double aspectRatio = 1.0;
        double fullness = 1.0;
        double circularity = 0.0; // 4 * pi * area / perimeter^2
        double taPct = 0.0;
        double txDeg = 0.0;
        double tyDeg = 0.0;
        double txncDeg = 0.0;
        double tyncDeg = 0.0;
        std::array<glm::dvec2, 4> cornersPx{};
    };

    struct ColorContourOutput
    {
        bool valid = false;
        std::vector<ColorContourBlob> blobs;
        std::vector<uint8_t> debugMaskRgba; // optional RGBA8 top-to-bottom binary mask for Studio preview
        int maskWidth = 0;
        int maskHeight = 0;
        double computeMs = 0.0;
    };

    class ColorContourSolver
    {
    public:
        /**
         * @brief Runs pure-pixel HSV thresholding, morphology, 8-connected components, and contour filtering.
         */
        static ColorContourOutput Solve(
            const uint8_t* rgbaTopToBottom,
            int width,
            int height,
            const Renderer::CameraIntrinsics& intrinsics,
            const Robot::Schema::VisionPipelineConfig& pipe,
            const std::array<double, 4>& cropRect,
            bool generateDebugMask = false);
    };
}
