#pragma once
// Analytical Limelight (plan Q8): no rendering, no pixel detection, no NT.
// True robot pose + sidecar camera mount -> visible AprilTags (FOV/range/
// facing) -> botpose estimate with modeled latency (ring buffer) and
// noise, handed directly to auto-aim in-process.
//
// Provenance: latency comes from the sidecar camera optics
// (extraPipelineDelayMs + exposure) -- that is configuration, not a
// measurement of the real camera. Noise sigmas are labeled estimates.
// The estimate is never presented as measured truth; when no tag is
// visible the result is tv=0 / invalid, honestly.
#include "Game/RobotLogic/RobotLogicTypes.h"
#include <cstdint>
#include <deque>
#include <random>
#include <vector>

namespace FRCBananaSim::Game
{
    struct AnalyticalTag
    {
        int id = 0;
        RobotLogic::Vec3 posNwu;
        double yawDeg = 0.0; // tag facing yaw (normal direction), NWU
    };

    class AnalyticalLimelight
    {
    public:
        struct Config
        {
            // Camera mount in robot frame (NWU: x fwd, y left, z up),
            // from the sidecar. Yaw/pitch of the optical axis relative
            // to robot forward, derived from mountRotationQuat.
            RobotLogic::Vec3 mountOffsetRobotM;
            double mountYawRad = 0.0;
            double mountPitchRad = 0.0;
            double horizontalFovDeg = 62.5;
            double verticalFovDeg = 48.9;
            double frameRateHz = 90.0;      // sidecar targetFps (config)
            double latencyS = 0.022;        // optics delay+exposure (config)
            double latencyJitterS = 0.003;  // optics jitter (config)
            double maxTagRangeM_Estimate = 12.0;
            double minTagRangeM_Estimate = 0.3;
            // Botpose noise model (estimates, not measured): sigma grows
            // with distance to the nearest visible tag, shrinks with
            // more tags. Yaw sigma similar.
            double posNoiseBaseM_Estimate = 0.008;
            double posNoisePerMeter_Estimate = 0.004;
            double yawNoiseBaseDeg_Estimate = 0.25;
            double yawNoisePerMeterDeg_Estimate = 0.08;
            uint32_t rngSeed = 0xB10C10u; // deterministic noise
        };
        struct Estimate
        {
            bool valid = false;       // tv
            RobotLogic::Vec3 botposeNwu; // estimated robot position
            double botposeYawRad = 0.0;  // estimated robot yaw
            double txDeg = 0.0;  // best tag horizontal offset (Limelight sign:
                                 // positive = target right of crosshair)
            double tyDeg = 0.0;  // best tag vertical offset (positive = up)
            int bestTagId = -1;
            int visibleTagCount = 0;
            double captureTimeS = 0.0;
            double latencyS = 0.0; // modeled latency applied to this frame
        };

        Config config;
        std::vector<AnalyticalTag> tags;

        // Feed the true pose every sim step; returns the latest matured
        // estimate (capture + latency <= now), holding between frames.
        Estimate Update(double nowS, const RobotLogic::Vec3& truePosNwu,
                        double trueYawRad);
        void Reset();

    private:
        struct PoseSample
        {
            double timeS;
            RobotLogic::Vec3 posNwu;
            double yawRad;
        };
        struct PendingFrame
        {
            double readyTimeS;
            Estimate estimate;
        };
        std::deque<PoseSample> m_history;
        std::deque<PendingFrame> m_pending;
        Estimate m_latest;
        double m_nextCaptureS = 0.0;
        std::mt19937 m_rng{ 0xB10C10u };
        bool m_rngSeeded = false;

        Estimate Capture(double captureTimeS, const PoseSample& truePose);
    };
}
