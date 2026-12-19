/**
 * @file LimelightFetch.h
 * @brief Auto-fetch calibration data from a real Limelight over its REST API (:5807):
 *        lens calibration (/cal-file -> /cal-eeprom -> /cal-default), sampled pipeline
 *        FPS + capture/pipeline latency (/results + /status), and active-pipeline
 *        exposure/gain (/pipeline-atindex). Results land in the calibrated.json overlay
 *        (cameras.<name>.*); the sidecar is never written.
 */

#pragma once

#include "Renderer/CameraOptics.h"

#include <atomic>
#include <functional>
#include <string>
#include <vector>

namespace FRCBananaSim::Calibration
{
    struct LimelightFetchedCalibration
    {
        // Lens intrinsics (from /cal-file, /cal-eeprom, or /cal-default)
        bool hasIntrinsics = false;
        std::string calSource; // "cal-file (custom)", "cal-eeprom (custom)", "cal-default (factory)"
        Renderer::CameraIntrinsics intrinsics{};

        // Sampled pipeline throughput + latency
        bool hasFps = false;
        double fps = 0.0;
        int fpsSamples = 0;
        bool hasLatency = false;
        double captureLatencyMs = 0.0;  // cl
        double pipelineLatencyMs = 0.0; // tl
        int latencySamples = 0;

        // Active pipeline exposure/gain
        bool hasExposure = false;
        double exposureTimeMs = 0.0;
        bool hasGain = false;
        double gain = 1.0; // multiplier (sidecar optics convention)
        std::string pipelineName;
        int pipelineIndex = -1;

        std::vector<std::string> warnings;
    };

    struct LimelightResultsSample
    {
        bool hasCl = false;
        double clMs = 0.0;
        bool hasTl = false;
        double tlMs = 0.0;
        bool hasFps = false;
        double fps = 0.0;
        bool hasHeartbeat = false;
        double heartbeat = 0.0;
        int pipelineIndex = -1;
    };

    /** Defensive parse of a Limelight /results JSON dump (cl/tl/hb/fps, several spellings/nestings). */
    bool ParseLimelightResultsJson(const std::string& jsonText, LimelightResultsSample& out);
    /** Defensive parse of a Limelight /status JSON object (fps + pipeline index spellings). */
    bool ParseLimelightStatusJson(const std::string& jsonText, LimelightResultsSample& out);
    /** Defensive parse of a Limelight pipeline JSON (exposure ticks/ms + gain spellings, nested or flat). */
    bool ParseLimelightPipelineJson(const std::string& jsonText, LimelightFetchedCalibration& out);
    /** Parse /BananaCal/LimelightReport JSON from season-code template (fps/cl/tl/host/table). */
    bool ParseLimelightNtReportJson(const std::string& jsonText, LimelightFetchedCalibration& out,
                                    std::string* outHost = nullptr, std::string* outTable = nullptr);

    struct LimelightFetchOptions
    {
        int port = 5807;
        double sampleSeconds = 10.0;
        int requestTimeoutMs = 2500;
        // (status text, 0..1 progress); called from the fetching thread.
        std::function<void(const std::string&, double)> progress;
        const std::atomic<bool>* cancel = nullptr;
    };

    /**
     * @brief Fetches all four calibration groups from a real Limelight at host:5807.
     *        Partial success is reported via warnings; returns false only when the
     *        camera is unreachable / nothing at all could be fetched.
     */
    bool FetchLimelightCalibration(
        const std::string& host,
        const LimelightFetchOptions& options,
        LimelightFetchedCalibration& out,
        std::string* outError = nullptr);

    /** Minimal HTTP/1.1 GET (Winsock on Windows, POSIX sockets elsewhere). Exposed for tests/tools. */
    bool LimelightHttpGet(
        const std::string& host,
        int port,
        const std::string& path,
        int timeoutMs,
        std::string& outBody,
        int& outStatus,
        std::string* outError = nullptr,
        const std::atomic<bool>* cancel = nullptr);
}
