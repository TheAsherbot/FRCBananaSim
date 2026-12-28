/**
 * @file HeadlessEnvironment.h
 * @brief Block 8C-1: headless lockstep drive + environment selection.
 *
 * Header-only on purpose: FRCBananaSimHeadless (CMake-only target)
 * and FRCBananaSim_Tests share the exact option parsing, generic
 * field-pack environment transform, seeded pose jitter, and the
 * 20 ms lockstep slice driver, so the test exercises the same code
 * the runner ships. Nothing here is linked into Main (VS project).
 *
 * Lockstep contract: the robot-code clock is paused by the
 * halsim_bananasim extension (BANANASIM_LOCKSTEP=1). Per 20 ms
 * robot-loop slice the sim pulses simStepRequestSeq, the extension
 * steps the robot clock, publishes fresh motor commands, and acks;
 * only then does the sim advance physics by that slice. Speed
 * (1..20x) only changes wall-clock pacing between slices, never
 * the slice size or step order, so results are deterministic
 * across speeds. Every wait is bounded: a missing ack is a clear
 * failure, never a silent hang.
 *
 * Environment fractions are derived from the loaded field pack
 * (its length, colliders, spawns/grids, spawners) — no season,
 * field size, or piece count is hardcoded anywhere here.
 */
#pragma once

#include "Field/FieldSchema.h"
#include "Headless/PacingWaiter.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace FRCBananaSim::Headless
{
    inline constexpr double kRobotLoopSliceS = 0.020; ///< One robot loop (20 ms).
    inline constexpr double kMinSpeedX = 1.0;
    inline constexpr double kMaxSpeedX = 20.0;

    enum class FieldExtent { None, Quarter, Half, Full };
    enum class BallCount { None, Few, Half, Full };
    enum class LimelightMode { None, Analytical, Hybrid, Full };
    enum class MatchPhase { Auto, Teleop, Full };
    enum class BatteryMode { Fresh, Sagging };

    struct EnvironmentOptions
    {
        bool lockstep = false;
        double speedX = 1.0;
        std::string shmName;              ///< Empty = slot default.
        uint16_t wsPort = 0;              ///< 0 = slot default (3300+slot).
        uint16_t nt4Port = 5810;
        double exitAfterSimS = 0.0;       ///< 0 = unset (phase/--seconds decides).
        bool hasPose = false;
        double poseXM = 0.0, poseYM = 0.0, poseHeadingDeg = 0.0;
        FieldExtent fieldExtent = FieldExtent::Full;
        BallCount balls = BallCount::Full;
        // Fail-closed default: no vision unless explicitly selected.
        // Analytical is opt-in only (--limelight analytical or the
        // legacy --allow-analytical-vision-headless flag).
        LimelightMode limelight = LimelightMode::None;
        int robotsPerWorker = 1;          ///< 1 or 6.
        bool mechanisms = true;
        MatchPhase phase = MatchPhase::Full;
        bool phaseExplicit = false;
        double poseJitterPosM = 0.0;      ///< Uniform +/- position jitter (m).
        double poseJitterHeadingDeg = 0.0;
        uint64_t seed = 2352;             ///< Jitter/noise seed; always printed.
        BatteryMode battery = BatteryMode::Fresh;
        bool sensorNoise = false;
        double sensorNoiseScale = 1.0; ///< 0..2
        int lockstepAckTimeoutMs = 5000;
        double lockstepConnectTimeoutS = 30.0;
    };

    inline const char* ToString(FieldExtent v)
    {
        switch (v) { case FieldExtent::None: return "none"; case FieldExtent::Quarter: return "quarter";
                     case FieldExtent::Half: return "half"; default: return "full"; }
    }
    inline const char* ToString(BallCount v)
    {
        switch (v) { case BallCount::None: return "none"; case BallCount::Few: return "few";
                     case BallCount::Half: return "half"; default: return "full"; }
    }
    inline const char* ToString(LimelightMode v)
    {
        switch (v)
        {
        case LimelightMode::None:       return "none";
        case LimelightMode::Analytical: return "analytical";
        case LimelightMode::Hybrid:     return "hybrid";
        default:                        return "full";
        }
    }
    inline const char* ToString(MatchPhase v)
    {
        switch (v) { case MatchPhase::Auto: return "auto";
                     case MatchPhase::Teleop: return "teleop"; default: return "full"; }
    }
    inline const char* ToString(BatteryMode v)
    {
        return v == BatteryMode::Sagging ? "sagging" : "fresh";
    }

    inline bool ParseFieldExtent(const std::string& s, FieldExtent& out)
    {
        if (s == "none") out = FieldExtent::None;
        else if (s == "quarter") out = FieldExtent::Quarter;
        else if (s == "half") out = FieldExtent::Half;
        else if (s == "full") out = FieldExtent::Full;
        else return false;
        return true;
    }
    inline bool ParseBallCount(const std::string& s, BallCount& out)
    {
        if (s == "none") out = BallCount::None;
        else if (s == "few") out = BallCount::Few;
        else if (s == "half") out = BallCount::Half;
        else if (s == "full") out = BallCount::Full;
        else return false;
        return true;
    }
    inline bool ParseLimelightMode(const std::string& s, LimelightMode& out)
    {
        if (s == "none") out = LimelightMode::None;
        else if (s == "analytical" || s == "fast") out = LimelightMode::Analytical;
        else if (s == "hybrid") out = LimelightMode::Hybrid;
        else if (s == "full" || s == "vision" || s == "vision-only") out = LimelightMode::Full;
        else return false;
        return true;
    }
    inline bool ParseMatchPhase(const std::string& s, MatchPhase& out)
    {
        if (s == "auto") out = MatchPhase::Auto;
        else if (s == "teleop") out = MatchPhase::Teleop;
        else if (s == "full") out = MatchPhase::Full;
        else return false;
        return true;
    }
    inline bool ParseBatteryMode(const std::string& s, BatteryMode& out)
    {
        if (s == "fresh") out = BatteryMode::Fresh;
        else if (s == "sagging") out = BatteryMode::Sagging;
        else return false;
        return true;
    }
    inline bool ParseOnOff(const std::string& s, bool& out)
    {
        if (s == "on") out = true;
        else if (s == "off") out = false;
        else return false;
        return true;
    }

    /// Strict validation: out-of-range values are errors, never
    /// silently clamped or ignored.
    inline bool ValidateEnvironmentOptions(const EnvironmentOptions& o, std::string& error)
    {
        if (!std::isfinite(o.speedX) || o.speedX < kMinSpeedX || o.speedX > kMaxSpeedX)
        {
            error = "--speed must be within 1..20 (got " + std::to_string(o.speedX) + ")";
            return false;
        }
        if (o.robotsPerWorker != 1 && o.robotsPerWorker != 6)
        {
            error = "--robots-per-worker must be 1 or 6 (got " +
                    std::to_string(o.robotsPerWorker) + ")";
            return false;
        }
        if (o.exitAfterSimS < 0.0 || !std::isfinite(o.exitAfterSimS))
        {
            error = "--exit-after-sim-s must be > 0";
            return false;
        }
        if (o.poseJitterPosM < 0.0 || o.poseJitterHeadingDeg < 0.0 ||
            !std::isfinite(o.poseJitterPosM) || !std::isfinite(o.poseJitterHeadingDeg))
        {
            error = "--pose-jitter values must be >= 0";
            return false;
        }
        if (o.lockstepAckTimeoutMs <= 0)
        {
            error = "--lockstep-ack-timeout-ms must be > 0";
            return false;
        }
        if (o.lockstepConnectTimeoutS <= 0.0)
        {
            error = "--lockstep-connect-timeout-s must be > 0";
            return false;
        }
        if (o.limelight == LimelightMode::Full)
        {
            // Pixel vision renders camera frames on a GL context;
            // the headless worker has none. Fail visibly instead of
            // silently running without the selected vision.
            error = "--limelight full/vision (Block 11 pixel vision) needs a GL renderer and "
                    "cannot run in FRCBananaSimHeadless; use --limelight fast|analytical or "
                    "--limelight hybrid for headless workers, or Main/watched member for vision only";
            return false;
        }
        return true;
    }

    /// Fraction of the pack's placed pieces each BallCount keeps.
    /// Few = 1/8 of the pack total (cheap drive/intake testing).
    inline double BallFraction(BallCount v)
    {
        switch (v)
        {
        case BallCount::None: return 0.0;
        case BallCount::Few: return 0.125;
        case BallCount::Half: return 0.5;
        default: return 1.0;
        }
    }

    /// Fraction of field length (Blue-origin side) each extent
    /// keeps; full width always, so kept area = fraction of pack.
    inline double FieldExtentFraction(FieldExtent v)
    {
        switch (v)
        {
        case FieldExtent::None: return 0.0;
        case FieldExtent::Quarter: return 0.25;
        case FieldExtent::Half: return 0.5;
        default: return 1.0;
        }
    }

    struct EnvironmentReport
    {
        size_t collidersBefore = 0, collidersAfter = 0;
        size_t piecesBefore = 0, piecesAfter = 0;
        size_t spawnersBefore = 0, spawnersAfter = 0;
        bool fieldLoaded = false;
    };

    /**
     * @brief Apply field-extent + ball-count selection to a loaded
     *        pack manifest (in memory only; field.json untouched).
     *
     * Extent rule (generic, any season): keep colliders/zones/
     * spawners/grids/spawns/start-zones/lights/stations whose
     * center x (Blue-origin NWU) lies within the kept fraction of
     * the pack's own fieldLengthM. Half = the Blue half, quarter =
     * Blue quarter-length strip. FieldExtent::None is handled by
     * the caller (no field load at all).
     *
     * Ball rule: expand spawn grids to individual spawns, keep an
     * evenly spaced deterministic subset of the pack's placed
     * pieces, scale spawner stock/capacity by the same fraction
     * (none disables spawners), and zero piece-type intended
     * counts so PieceManager cannot top pieces back up.
     */
    inline EnvironmentReport ApplyEnvironmentToManifest(Field::FieldManifest& m,
                                                        const EnvironmentOptions& o)
    {
        EnvironmentReport rep;
        rep.fieldLoaded = true;
        rep.collidersBefore = m.colliders.size();
        rep.spawnersBefore = m.pieceSpawners.size();

        const double extentFrac = FieldExtentFraction(o.fieldExtent);
        if (extentFrac < 1.0)
        {
            const double xMax = m.fieldLengthM * extentFrac;
            auto keepX = [&](double x) { return x <= xMax; };
            auto eraseIf = [](auto& vec, auto pred)
            {
                vec.erase(std::remove_if(vec.begin(), vec.end(), pred), vec.end());
            };
            eraseIf(m.colliders, [&](const Field::Collider& c) { return !keepX(c.centerM.x); });
            eraseIf(m.scoringZones, [&](const Field::ScoringZone& z) { return !keepX(z.centerM.x); });
            eraseIf(m.pieceSpawners, [&](const Field::PieceSpawner& s) { return !keepX(s.positionM.x); });
            eraseIf(m.spawnGrids, [&](const Field::SpawnGrid& g) { return !keepX(g.positionM.x); });
            eraseIf(m.pieceSpawns, [&](const Field::PieceSpawn& s) { return !keepX(s.positionM.x); });
            eraseIf(m.startZones, [&](const Field::StartZone& z) { return !keepX(z.centerM.x); });
            eraseIf(m.indicatorLights, [&](const Field::IndicatorLight& l) { return !keepX(l.centerM.x); });
            for (auto it = m.allianceStations.begin(); it != m.allianceStations.end();)
            {
                if (!keepX(it->second.xM)) it = m.allianceStations.erase(it);
                else ++it;
            }
        }
        rep.collidersAfter = m.colliders.size();
        rep.spawnersAfter = m.pieceSpawners.size();

        // Placed piece total from the pack itself (spawns + grids +
        // count-only types PieceManager would lay out).
        size_t placed = m.pieceSpawns.size();
        for (const auto& g : m.spawnGrids)
            placed += static_cast<size_t>(std::max(0, g.countX) * std::max(0, g.countY));
        for (const auto& t : m.pieceTypes)
        {
            if (t.count <= 0) continue;
            bool hasSpawn = false;
            for (const auto& s : m.pieceSpawns) hasSpawn |= (s.typeId == t.id);
            for (const auto& g : m.spawnGrids) hasSpawn |= (g.typeId == t.id);
            if (!hasSpawn) placed += static_cast<size_t>(t.count);
        }
        rep.piecesBefore = placed;

        const double ballFrac = BallFraction(o.balls);
        if (ballFrac < 1.0)
        {
            // Expand grids so the subset is evenly spaced across
            // the whole layout, not whole grids kept/dropped.
            std::vector<Field::PieceSpawn> all = m.pieceSpawns;
            for (const auto& g : m.spawnGrids)
                for (const auto& pos : Field::ExpandSpawnGrid(g))
                    all.push_back(Field::PieceSpawn{g.typeId, pos, g.name});
            m.spawnGrids.clear();

            const size_t keep = ballFrac <= 0.0
                ? 0
                : std::max<size_t>(all.empty() ? 0 : 1,
                      static_cast<size_t>(std::llround(
                          static_cast<double>(all.size()) * ballFrac)));
            std::vector<Field::PieceSpawn> subset;
            subset.reserve(keep);
            for (size_t i = 0; i < keep; ++i)
            {
                // Even stride through the pack layout (deterministic).
                const size_t idx = (i * all.size()) / keep;
                subset.push_back(all[idx]);
            }
            m.pieceSpawns = std::move(subset);
            rep.piecesAfter = m.pieceSpawns.size();

            for (auto& sp : m.pieceSpawners)
            {
                if (ballFrac <= 0.0)
                {
                    sp.enabled = false;
                    sp.startingStock = 0;
                }
                else
                {
                    sp.startingStock = static_cast<int>(std::llround(
                        static_cast<double>(sp.startingStock) * ballFrac));
                    if (sp.capacity > 0)
                        sp.capacity = std::max(1, static_cast<int>(std::llround(
                            static_cast<double>(sp.capacity) * ballFrac)));
                }
            }
            // Selected count is authoritative: no count top-up.
            for (auto& t : m.pieceTypes) t.count = 0;
        }
        else
        {
            rep.piecesAfter = placed;
        }
        return rep;
    }

    struct PoseJitter
    {
        double dxM = 0.0, dyM = 0.0, dHeadingDeg = 0.0;
    };

    /// Deterministic per-worker/per-robot jitter from the printed
    /// seed: same seed + robot index reproduces the exact pose.
    inline PoseJitter ComputePoseJitter(const EnvironmentOptions& o, int robotIndex)
    {
        PoseJitter j;
        if (o.poseJitterPosM <= 0.0 && o.poseJitterHeadingDeg <= 0.0) return j;
        std::mt19937_64 rng(o.seed + 0x9E3779B97F4A7C15ULL *
                                       static_cast<uint64_t>(robotIndex + 1));
        std::uniform_real_distribution<double> pos(-o.poseJitterPosM, o.poseJitterPosM);
        std::uniform_real_distribution<double> head(-o.poseJitterHeadingDeg,
                                                    o.poseJitterHeadingDeg);
        j.dxM = pos(rng);
        j.dyM = pos(rng);
        j.dHeadingDeg = head(rng);
        return j;
    }

    /// Phase duration from the pack's own match timing.
    inline double PhaseDurationS(const Field::MatchTiming& t, MatchPhase phase)
    {
        switch (phase)
        {
        case MatchPhase::Auto: return t.autoDurationS;
        case MatchPhase::Teleop: return t.teleopDurationS;
        default: return t.autoDurationS + t.postAutoGraceS + t.teleopDurationS;
        }
    }

    struct LockstepTelemetry
    {
        double simTimeS = 0.0;
        double wallTimeS = 0.0;
        double cpuMsPerStep = 0.0;     ///< Sim compute per 20 ms slice.
        double ackWaitMsPerStep = 0.0; ///< Robot-code ack wait per slice.
        uint64_t slices = 0;
        double AchievedSpeedX() const
        {
            return wallTimeS > 1e-9 ? simTimeS / wallTimeS : 0.0;
        }
    };

    /**
     * @brief Drive fixed 20 ms slices with optional lockstep pulse.
     *
     * @param pulseLockstep Called once per slice before stepping;
     *        must pulse every robot's StepLockstepSync and return
     *        false (with error set) on ack timeout / no client.
     *        Pass an empty function for free-running pacing.
     * @param stepSlice Advances the sim exactly kRobotLoopSliceS.
     * @param onSlice Optional per-slice hook (telemetry/phase).
     * Pacing waits on an absolute deadline schedule
     * (start + n * slice/speedX) via PacingWaiter, so a small
     * wake overshoot is absorbed by the next slice instead of
     * accumulating, and Windows timer-tick granularity cannot
     * collapse achieved speed. If compute overruns a whole
     * budget the schedule resyncs to now (no burst catch-up) and
     * achieved speed simply reports lower — slice size and order
     * never change, so determinism holds at any speed.
     */
    inline bool RunSlices(double durationSimS, double speedX,
                          const std::function<bool(std::string&)>& pulseLockstep,
                          const std::function<void()>& stepSlice,
                          const std::function<void(const LockstepTelemetry&)>& onSlice,
                          LockstepTelemetry& telemetry, std::string& error)
    {
        const uint64_t totalSlices = static_cast<uint64_t>(
            std::max(1LL, std::llround(durationSimS / kRobotLoopSliceS)));
        const auto wallStart = std::chrono::steady_clock::now();
        double cpuMsTotal = 0.0, ackMsTotal = 0.0;
        PacingWaiter pacer;
        const auto sliceBudget = speedX > 0.0
            ? std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                  std::chrono::duration<double>(kRobotLoopSliceS / speedX))
            : std::chrono::steady_clock::duration::zero();
        auto nextDeadline = wallStart + sliceBudget;

        for (uint64_t slice = 0; slice < totalSlices; ++slice)
        {
            if (pulseLockstep)
            {
                const auto ackStart = std::chrono::steady_clock::now();
                if (!pulseLockstep(error))
                {
                    telemetry.simTimeS = static_cast<double>(slice) * kRobotLoopSliceS;
                    telemetry.wallTimeS = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - wallStart).count();
                    telemetry.slices = slice;
                    return false;
                }
                ackMsTotal += std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - ackStart).count();
            }
            const auto cpuStart = std::chrono::steady_clock::now();
            stepSlice();
            cpuMsTotal += std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - cpuStart).count();

            telemetry.slices = slice + 1;
            telemetry.simTimeS = static_cast<double>(slice + 1) * kRobotLoopSliceS;
            telemetry.wallTimeS = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - wallStart).count();
            telemetry.cpuMsPerStep = cpuMsTotal / static_cast<double>(slice + 1);
            telemetry.ackWaitMsPerStep = ackMsTotal / static_cast<double>(slice + 1);
            if (onSlice) onSlice(telemetry);

            // Pace to requested speed; never wait past the end.
            if (slice + 1 < totalSlices && speedX > 0.0)
            {
                pacer.WaitUntil(nextDeadline);
                nextDeadline += sliceBudget;
                const auto now = std::chrono::steady_clock::now();
                if (nextDeadline < now)
                    nextDeadline = now + sliceBudget; // overrun: resync
            }
        }
        telemetry.wallTimeS = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - wallStart).count();
        return true;
    }
}
