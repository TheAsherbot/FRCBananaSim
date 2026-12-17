/**
 * @file OnnxObjectDetector.h
 * @brief Pixel-only ONNX Runtime C++ CPU detector/classifier for user-supplied .onnx + labels.txt,
 *        with a pure-pixel HSV + circularity/contour fallback when no .onnx file is attached.
 */

#pragma once

#include "Renderer/CameraOptics.h"
#include "Robot/Schema/RobotSidecar.h"

#include <glm/vec2.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace FRCBananaSim::Vision
{
    struct ObjectDetectionPixel
    {
        int classId = 0;
        std::string className;
        double confidence = 1.0;
        double txDeg = 0.0;
        double tyDeg = 0.0;
        double txncDeg = 0.0;
        double tyncDeg = 0.0;
        double taPct = 0.0;
        std::array<glm::dvec2, 4> cornersPx{};
    };

    struct ObjectDetectOutput
    {
        bool valid = false;
        bool usedOnnx = false;
        std::string statusMessage;
        std::vector<ObjectDetectionPixel> detections;
        std::vector<uint8_t> debugMaskRgba;
        int maskWidth = 0;
        int maskHeight = 0;
        double computeMs = 0.0;
    };

    class OnnxObjectDetector
    {
    public:
        OnnxObjectDetector();
        ~OnnxObjectDetector();

        OnnxObjectDetector(const OnnxObjectDetector&) = delete;
        OnnxObjectDetector& operator=(const OnnxObjectDetector&) = delete;
        OnnxObjectDetector(OnnxObjectDetector&&) noexcept;
        OnnxObjectDetector& operator=(OnnxObjectDetector&&) noexcept;

        /**
         * @brief Runs pure-pixel object detection or classification.
         *        Uses ONNX Runtime C++ when pipe.modelPath is non-empty and loads cleanly;
         *        otherwise runs pure-pixel HSV + circularity/solidity contour fallback.
         */
        ObjectDetectOutput Detect(
            const uint8_t* rgbaTopToBottom,
            int width,
            int height,
            const Renderer::CameraIntrinsics& intrinsics,
            const Robot::Schema::VisionPipelineConfig& pipe,
            const std::array<double, 4>& cropRect,
            bool generateDebugMask = false);

        static bool IsOnnxRuntimeAvailable();

    private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };
}
