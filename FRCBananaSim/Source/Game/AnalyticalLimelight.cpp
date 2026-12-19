#include "Game/AnalyticalLimelight.h"
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Game
{
    using RobotLogic::Clamp;
    using RobotLogic::Vec3;
    using RobotLogic::WrapPi;
    using RobotLogic::kPi;

    void AnalyticalLimelight::Reset()
    {
        m_history.clear();
        m_pending.clear();
        m_latest = Estimate{};
        m_nextCaptureS = 0.0;
        m_rng.seed(config.rngSeed);
        m_rngSeeded = true;
    }

    AnalyticalLimelight::Estimate AnalyticalLimelight::Capture(
        double captureTimeS, const PoseSample& truePose)
    {
        Estimate est;
        est.captureTimeS = captureTimeS;
        const Config& c = config;

        // Camera world pose from robot pose + mount (planar robot yaw;
        // the game robot stays upright on the field).
        const double cy = std::cos(truePose.yawRad);
        const double sy = std::sin(truePose.yawRad);
        const Vec3 camPos{
            truePose.posNwu.x + cy * c.mountOffsetRobotM.x -
                sy * c.mountOffsetRobotM.y,
            truePose.posNwu.y + sy * c.mountOffsetRobotM.x +
                cy * c.mountOffsetRobotM.y,
            truePose.posNwu.z + c.mountOffsetRobotM.z };
        const double camYaw = truePose.yawRad + c.mountYawRad;
        const double camPitch = c.mountPitchRad;
        const Vec3 camFwd{
            std::cos(camPitch) * std::cos(camYaw),
            std::cos(camPitch) * std::sin(camYaw),
            std::sin(camPitch) };

        const double halfHFov = c.horizontalFovDeg * 0.5 * kPi / 180.0;
        const double halfVFov = c.verticalFovDeg * 0.5 * kPi / 180.0;
        double bestDist = 1e9;
        for (const auto& tag : tags)
        {
            const Vec3 toTag{ tag.posNwu.x - camPos.x,
                              tag.posNwu.y - camPos.y,
                              tag.posNwu.z - camPos.z };
            const double dist = std::sqrt(toTag.x * toTag.x +
                                          toTag.y * toTag.y +
                                          toTag.z * toTag.z);
            if (dist < c.minTagRangeM_Estimate ||
                dist > c.maxTagRangeM_Estimate)
                continue;
            // Tag must face the camera (same facing gate as the engine's
            // analytical solver: dot(normal, toCamera) > 0.08).
            const double tagYaw = tag.yawDeg * kPi / 180.0;
            const Vec3 tagNormal{ std::cos(tagYaw), std::sin(tagYaw), 0.0 };
            const double facing = -(tagNormal.x * toTag.x +
                                    tagNormal.y * toTag.y) / dist;
            if (facing <= 0.08) continue;
            // Bearing/elevation relative to the optical axis.
            const double bearing = WrapPi(std::atan2(toTag.y, toTag.x) - camYaw);
            const double elev = std::atan2(toTag.z,
                std::hypot(toTag.x, toTag.y)) - camPitch;
            if (std::abs(bearing) > halfHFov || std::abs(elev) > halfVFov)
                continue;
            (void)camFwd;
            ++est.visibleTagCount;
            if (dist < bestDist)
            {
                bestDist = dist;
                est.bestTagId = tag.id;
                // Limelight tx: positive when target is right of center.
                est.txDeg = -bearing * 180.0 / kPi;
                est.tyDeg = elev * 180.0 / kPi;
            }
        }

        if (est.visibleTagCount == 0)
        {
            est.valid = false; // tv=0, honestly
            return est;
        }

        // Botpose estimate = true pose at capture + modeled noise.
        // (Latency is applied by the ring buffer in Update, so the
        // estimate the caller sees is this pose, delivered late.)
        std::normal_distribution<double> gauss(0.0, 1.0);
        const double tagFactor = 1.0 / std::sqrt(
            static_cast<double>(est.visibleTagCount));
        const double posSigma = (c.posNoiseBaseM_Estimate +
            c.posNoisePerMeter_Estimate * bestDist) * tagFactor;
        const double yawSigmaDeg = (c.yawNoiseBaseDeg_Estimate +
            c.yawNoisePerMeterDeg_Estimate * bestDist) * tagFactor;
        est.valid = true;
        est.botposeNwu = Vec3{
            truePose.posNwu.x + gauss(m_rng) * posSigma,
            truePose.posNwu.y + gauss(m_rng) * posSigma,
            truePose.posNwu.z };
        est.botposeYawRad = truePose.yawRad +
            gauss(m_rng) * yawSigmaDeg * kPi / 180.0;
        return est;
    }

    AnalyticalLimelight::Estimate AnalyticalLimelight::Update(
        double nowS, const Vec3& truePosNwu, double trueYawRad)
    {
        if (!m_rngSeeded) Reset();
        m_history.push_back(PoseSample{ nowS, truePosNwu, trueYawRad });
        // Keep ~1 s of history; captures only need the latest sample.
        while (m_history.size() > 2 &&
               m_history.front().timeS < nowS - 1.0)
            m_history.pop_front();

        const double framePeriodS = config.frameRateHz > 1.0
            ? 1.0 / config.frameRateHz : 1.0 / 90.0;
        if (nowS >= m_nextCaptureS)
        {
            // Capture at the scheduled time using the newest true pose
            // at or before it (history is fed every sim step).
            const double captureTimeS = std::max(m_nextCaptureS, 0.0);
            PoseSample sample = m_history.back();
            for (const auto& s : m_history)
            {
                if (s.timeS <= captureTimeS + 1e-9) sample = s;
                else break;
            }
            Estimate est = Capture(captureTimeS, sample);
            std::normal_distribution<double> gauss(0.0, 1.0);
            const double jitter = gauss(m_rng) * config.latencyJitterS;
            est.latencyS = std::max(0.0, config.latencyS + jitter);
            m_pending.push_back(PendingFrame{
                captureTimeS + est.latencyS, est });
            m_nextCaptureS = captureTimeS + framePeriodS;
            if (m_nextCaptureS < nowS) m_nextCaptureS = nowS + framePeriodS;
        }

        while (!m_pending.empty() && m_pending.front().readyTimeS <= nowS)
        {
            m_latest = m_pending.front().estimate;
            m_pending.pop_front();
        }
        return m_latest;
    }
}
