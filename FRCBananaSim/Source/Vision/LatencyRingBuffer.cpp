/**
 * @file LatencyRingBuffer.cpp
 * @brief Timestamped ring buffer modeling shutter-to-publish latency, jitter, drops, and pipeline FPS cap.
 */

#include "Vision/LatencyRingBuffer.h"

#include <algorithm>
#include <cmath>
#include <random>

namespace FRCBananaSim::Vision
{
    void LatencyRingBuffer::Reset(uint32_t seedBase)
    {
        queue_.clear();
        sequence_ = 0;
        droppedCount_ = 0;
        publishedCount_ = 0;
        lastPublishSimTimeS_ = -1e9;
        actualPublishFps_ = 0.0;
        seedBase_ = seedBase;
    }

    bool LatencyRingBuffer::PushFrame(
        LimelightVisionResult result,
        double captureSimTimeS,
        double pboReadbackMs,
        double pipelineComputeMs,
        double systemCorePenaltyMs,
        const LatencyModelConfig& cfg)
    {
        const uint64_t seq = ++sequence_;
        std::mt19937_64 rng(static_cast<uint64_t>(cfg.seedBase) * 6364136223846793005ULL + seq * 1442695040888963407ULL);

        if (cfg.frameDropPct > 0.0)
        {
            std::uniform_real_distribution<double> dropDist(0.0, 100.0);
            if (dropDist(rng) < std::clamp(cfg.frameDropPct, 0.0, 100.0))
            {
                ++droppedCount_;
                return false;
            }
        }

        double jitterMs = 0.0;
        if (std::isfinite(cfg.latencyJitterMs) && cfg.latencyJitterMs > 0.0)
        {
            std::normal_distribution<double> gauss(0.0, 0.5 * cfg.latencyJitterMs);
            jitterMs = std::clamp(gauss(rng), -cfg.latencyJitterMs, cfg.latencyJitterMs);
        }

        const double clMs = std::max(0.0, pboReadbackMs + cfg.extraCaptureDelayMs);
        const double tlMs = std::max(0.0, pipelineComputeMs + cfg.extraPipelineDelayMs + systemCorePenaltyMs + jitterMs);
        const double totalMs = clMs + tlMs;

        result.cl = clMs;
        result.tl = tlMs;
        result.captureSimTimeS = captureSimTimeS;
        result.jitterSampleMs = jitterMs;
        result.droppedFramesTotal = droppedCount_;

        if (result.t2d.size() >= 3) result.t2d[2] = totalMs;
        if (result.botpose.size() >= 7) result.botpose[6] = totalMs;
        if (result.botpose_wpiblue.size() >= 7) result.botpose_wpiblue[6] = totalMs;
        if (result.botpose_wpired.size() >= 7) result.botpose_wpired[6] = totalMs;
        if (result.botpose_orb.size() >= 7) result.botpose_orb[6] = totalMs;
        if (result.botpose_orb_wpiblue.size() >= 7) result.botpose_orb_wpiblue[6] = totalMs;
        if (result.botpose_orb_wpired.size() >= 7) result.botpose_orb_wpired[6] = totalMs;

        TimestampedVisionPacket pkt;
        pkt.captureSimTimeS = captureSimTimeS;
        pkt.pboReadbackMs = pboReadbackMs;
        pkt.pipelineComputeMs = pipelineComputeMs;
        pkt.jitterSampleMs = jitterMs;
        pkt.targetPublishSimTimeS = captureSimTimeS + totalMs * 0.001;
        pkt.result = std::move(result);

        if (queue_.size() >= kMaxCapacity)
        {
            queue_.pop_front();
            ++droppedCount_;
        }
        queue_.push_back(std::move(pkt));
        return true;
    }

    bool LatencyRingBuffer::PopReadyResult(
        double currentSimTimeS,
        double effectiveFpsCap,
        LimelightVisionResult& outResult)
    {
        if (queue_.empty()) return false;

        const double minPeriodS = 1.0 / std::max(1.0, effectiveFpsCap);
        const double timeSinceLastPublish = currentSimTimeS - lastPublishSimTimeS_;

        // Count how many packets have arrived at or before currentSimTimeS
        size_t readyCount = 0;
        for (const auto& pkt : queue_)
        {
            if (pkt.targetPublishSimTimeS <= currentSimTimeS + 1e-9)
            {
                ++readyCount;
            }
            else
            {
                break;
            }
        }
        if (readyCount == 0) return false;

        // Enforce pipeline FPS output cap: do not emit faster than 1 / effectiveFpsCap.
        // Coalesce stale ready frames when another frame is ready later.
        if (publishedCount_ > 0 && timeSinceLastPublish + 1e-6 < minPeriodS)
        {
            while (queue_.size() > 1 && readyCount > 1)
            {
                queue_.pop_front();
                --readyCount;
                ++droppedCount_;
            }
            return false;
        }

        // Pop the newest ready packet, coalescing older backlogged ready frames
        TimestampedVisionPacket chosen;
        for (size_t i = 0; i < readyCount; ++i)
        {
            if (i + 1 < readyCount)
            {
                ++droppedCount_;
            }
            else
            {
                chosen = std::move(queue_.front());
            }
            queue_.pop_front();
        }

        if (publishedCount_ > 0 && timeSinceLastPublish > 1e-4)
        {
            const double instFps = 1.0 / timeSinceLastPublish;
            actualPublishFps_ = (actualPublishFps_ <= 0.0)
                ? instFps
                : (0.8 * actualPublishFps_ + 0.2 * instFps);
        }
        else if (publishedCount_ == 0)
        {
            actualPublishFps_ = effectiveFpsCap;
        }

        lastPublishSimTimeS_ = currentSimTimeS;
        ++publishedCount_;

        chosen.result.publishSimTimeS = currentSimTimeS;
        chosen.result.droppedFramesTotal = droppedCount_;
        chosen.result.actualPublishFps = actualPublishFps_;
        outResult = std::move(chosen.result);
        return true;
    }
}
