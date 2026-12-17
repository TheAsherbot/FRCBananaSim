/**
 * @file LatencyRingBuffer.h
 * @brief Per-camera timestamped latency ring buffer with deterministic jitter, frame drops,
 *        and hardware-accurate pipeline FPS cap enforcement.
 */

#pragma once

#include "Vision/VisionTypes.h"

#include <cstdint>
#include <deque>

namespace FRCBananaSim::Vision
{
    struct LatencyModelConfig
    {
        double extraCaptureDelayMs = 2.0;
        double extraPipelineDelayMs = 14.0;
        double latencyJitterMs = 2.5;
        double frameDropPct = 0.0;
        double effectiveFpsCap = 30.0;
        uint32_t seedBase = 0xB11CA3u;
    };

    struct TimestampedVisionPacket
    {
        double captureSimTimeS = 0.0;
        double pboReadbackMs = 0.0;
        double pipelineComputeMs = 0.0;
        double jitterSampleMs = 0.0;
        double targetPublishSimTimeS = 0.0;
        LimelightVisionResult result;
    };

    class LatencyRingBuffer
    {
    public:
        static constexpr size_t kMaxCapacity = 32;

        void Reset(uint32_t seedBase = 0xB11CA3u);

        /**
         * @brief Enqueues a freshly solved pixel frame stamped at exact physics shutter time.
         *        Applies deterministic drop %, jitter sample, and stamps cl/tl/botpose[6]/t2d[2].
         * @return True if queued, false if dropped by frameDropPct or rate coalescing.
         */
        bool PushFrame(
            LimelightVisionResult result,
            double captureSimTimeS,
            double pboReadbackMs,
            double pipelineComputeMs,
            double systemCorePenaltyMs,
            const LatencyModelConfig& cfg);

        /**
         * @brief Pops the newest packet whose targetPublishSimTimeS <= currentSimTimeS,
         *        enforcing the effectiveFpsCap minimum publish interval (coalescing older frames).
         */
        bool PopReadyResult(
            double currentSimTimeS,
            double effectiveFpsCap,
            LimelightVisionResult& outResult);

        size_t PendingCount() const { return queue_.size(); }
        uint64_t TotalDroppedCount() const { return droppedCount_; }
        uint64_t TotalPublishedCount() const { return publishedCount_; }
        double ActualPublishFps() const { return actualPublishFps_; }

    private:
        std::deque<TimestampedVisionPacket> queue_;
        uint64_t sequence_ = 0;
        uint64_t droppedCount_ = 0;
        uint64_t publishedCount_ = 0;
        double lastPublishSimTimeS_ = -1e9;
        double actualPublishFps_ = 0.0;
        uint32_t seedBase_ = 0xB11CA3u;
    };
}
