/**
 * @file VisionTypes.h
 * @brief Shared vision result, telemetry, and captured frame data structures.
 */

#pragma once

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace FRCBananaSim::Vision
{
    enum class VisionPipelineMode
    {
        FastAnalytical = 0, // Zero GL render, zero detector, zero occlusion raycast (100% precision)
        HybridRaycast  = 1, // Zero GL render, zero detector, Jolt occlusion raycast per tag/piece
        VisionOnly     = 2  // Async GL offscreen render + PBO readback + real AprilTag/Color/ONNX
    };

    inline const char* ToString(VisionPipelineMode mode)
    {
        switch (mode)
        {
        case VisionPipelineMode::FastAnalytical: return "fast";
        case VisionPipelineMode::HybridRaycast:  return "hybrid";
        default:                                 return "vision";
        }
    }

    enum class VisionThreadingMode
    {
        Multithreaded  = 0, // Background VisionSystem worker + apriltag nthreads=2 (default)
        MainThreadOnly = 1  // Async GPU submit + non-blocking PBO collect + main-thread pixel solve (0 worker threads)
    };

    inline const char* ToString(VisionThreadingMode mode)
    {
        switch (mode)
        {
        case VisionThreadingMode::MainThreadOnly: return "main-thread";
        default:                                  return "multithreaded";
        }
    }

    using OcclusionRayFn = std::function<bool(const glm::vec3& originEngine, const glm::vec3& targetEngine)>;

    struct LiveGamePiece
    {
        std::string typeId = "fuel";
        glm::vec3 worldPosEngine{ 0.0f };
        double diameterM = 0.15;
    };

    struct VisionOverlayBox
    {
        std::string label;
        std::string kind = "apriltag"; // "apriltag", "detector", "color", "classifier"
        int id = -1;
        std::array<glm::dvec2, 4> cornersPx{};
        double tx = 0.0;
        double ty = 0.0;
        double ta = 0.0;
        double distM = 0.0;
        double confidence = 1.0;
    };

    struct CapturedCameraFrame
    {
        int width = 0;
        int height = 0;
        double captureSimTimeS = 0.0;
        double pboReadbackMs = 0.0;
        const uint8_t* rgbaTopToBottom = nullptr;
        const uint8_t* grayTopToBottom = nullptr;
        size_t rgbaSizeBytes = 0;
        size_t graySizeBytes = 0;
        bool generateDebugMask = false;
    };

    struct LimelightVisionResult
    {
        bool valid = false;
        double tv = 0.0;
        double tx = 0.0;
        double ty = 0.0;
        double txnc = 0.0;
        double tync = 0.0;
        double ta = 0.0;
        double tid = -1.0;
        std::string tclass;
        double cl = 6.0;
        double tl = 4.0;
        uint64_t hb = 0;
        int activePipeline = 0;
        std::string activePipelineType = "apriltag";

        std::vector<double> t2d;           // 17 doubles
        std::vector<double> tcornxy;       // 2 * 4 * N pixel corners
        std::vector<double> rawfiducials;  // 7 * N: id, txnc, tync, ta, distToCam, distToRobot, ambiguity
        std::vector<double> rawdetections; // 12 * N: classId, txnc, tync, ta, x0..y3
        std::vector<double> botpose;       // 11 doubles
        std::vector<double> botpose_wpiblue;     // 11 doubles
        std::vector<double> botpose_wpired;      // 11 doubles
        std::vector<double> botpose_orb;         // 11 doubles
        std::vector<double> botpose_orb_wpiblue; // 11 doubles
        std::vector<double> botpose_orb_wpired;  // 11 doubles
        std::vector<double> stddevs;             // 12 doubles (MT1[6] + MT2[6])
        std::vector<double> camerapose_robotspace;  // 6 doubles
        std::vector<double> camerapose_targetspace; // 6 doubles
        std::vector<double> targetpose_cameraspace; // 6 doubles
        std::vector<double> targetpose_robotspace;  // 6 doubles
        std::vector<double> botpose_targetspace;    // 6 doubles

        std::string jsonDump;
        std::vector<VisionOverlayBox> overlays;

        // Block 11 post-solve diagnostics (NEVER read by any solver!)
        bool hasGtError = false;
        double gtMt1ErrorPosM = 0.0;
        double gtMt1ErrorYawDeg = 0.0;
        double gtMt2ErrorPosM = 0.0;
        double gtMt2ErrorYawDeg = 0.0;
        double captureSimTimeS = 0.0;
        double publishSimTimeS = 0.0;
        double jitterSampleMs = 0.0;
        uint64_t droppedFramesTotal = 0;
        double actualPublishFps = 0.0;
    };

    struct SystemCoreCpuStats
    {
        int activeSystemCoreCameras = 0;
        double totalCpuLoadPct = 0.0;
        double latencyPenaltyMs = 0.0;
        double fpsScale = 1.0;
    };
}
