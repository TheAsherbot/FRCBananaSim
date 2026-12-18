/**
 * @file FitGates.cpp
 * @brief Excitation/saturation/gap gates + FPGA-time interpolation.
 */

#include "Recording/FitGates.h"

#include "Recording/UnitConversion.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace FRCBananaSim::Recording
{
    namespace
    {
        // Gate thresholds; see FitGates.h for the rationale.
        constexpr size_t kMinFrames = 20;
        constexpr double kMinDurationS = 0.5;
        constexpr double kAppliedVRangeMin = 1.0;
        constexpr double kCmdDemandRangeMin = 0.05;
        constexpr double kSaturationFractionMax = 0.70;
        constexpr double kVoltageSaturationV = 11.8;
        constexpr double kCurrentPlateauMinPeakA = 20.0;
        constexpr double kGapFractionMax = 0.02;
        constexpr uint32_t kSingleGapMaxFrames = 25;
        constexpr double kNanPositionFractionMax = 0.20;

        std::string Fmt(const char* format, double a, double b = 0.0)
        {
            char buf[256];
            std::snprintf(buf, sizeof(buf), format, a, b);
            return buf;
        }

        float ValueAt(const Frame& frame, int channelIdx)
        {
            if (channelIdx < 0 || static_cast<size_t>(channelIdx) >= frame.values.size())
            {
                return std::numeric_limits<float>::quiet_NaN();
            }
            return frame.values[static_cast<size_t>(channelIdx)];
        }

        struct ChannelStats
        {
            bool anyFinite = false;
            double minV = 0.0, maxV = 0.0;
            size_t finiteCount = 0;
            double Range() const { return anyFinite ? maxV - minV : 0.0; }
        };

        ChannelStats Stats(const Recording& rec, int channelIdx)
        {
            ChannelStats stats;
            for (const Frame& f : rec.frames)
            {
                const float v = ValueAt(f, channelIdx);
                if (!std::isfinite(v)) continue;
                if (!stats.anyFinite)
                {
                    stats.anyFinite = true;
                    stats.minV = stats.maxV = v;
                }
                else
                {
                    stats.minV = std::min(stats.minV, static_cast<double>(v));
                    stats.maxV = std::max(stats.maxV, static_cast<double>(v));
                }
                ++stats.finiteCount;
            }
            return stats;
        }

        // Fraction of finite samples with |value| >= threshold.
        double FractionAbsAtLeast(const Recording& rec, int channelIdx, double threshold)
        {
            size_t finite = 0, hits = 0;
            for (const Frame& f : rec.frames)
            {
                const float v = ValueAt(f, channelIdx);
                if (!std::isfinite(v)) continue;
                ++finite;
                if (std::abs(v) >= threshold) ++hits;
            }
            return finite > 0 ? static_cast<double>(hits) / static_cast<double>(finite) : 0.0;
        }

        struct AxisGateChannels
        {
            int appliedV = -1, cmdDemand = -1, pos = -1, vel = -1, statorA = -1;
        };

        AxisGateChannels ResolveAxis(const RecordingSchema& schema, const std::string& mech,
                                     const std::vector<std::string>& prefixes)
        {
            AxisGateChannels axis;
            auto resolve = [&](const char* field) {
                for (const auto& p : prefixes)
                {
                    const int idx = schema.ChannelIndex(mech, p + field);
                    if (idx >= 0) return idx;
                }
                return -1;
            };
            axis.appliedV = resolve("appliedV");
            axis.cmdDemand = resolve("cmdDemand");
            axis.pos = resolve("pos");
            axis.vel = resolve("vel");
            axis.statorA = resolve("statorA");
            return axis;
        }
    }

    FitGateResult EvaluateFitGates(const Recording& recording, const std::string& mechanismName)
    {
        FitGateResult result;
        auto fail = [&result](std::string reason) { result.reasons.push_back(std::move(reason)); };

        const MechanismChannels* mech = nullptr;
        for (const auto& m : recording.schema.mechanisms)
        {
            if (m.name == mechanismName) { mech = &m; break; }
        }
        if (mech == nullptr)
        {
            fail("mechanism '" + mechanismName + "' is not in the recording schema");
            return result;
        }
        if (recording.frames.size() < kMinFrames)
        {
            fail("only " + std::to_string(recording.frames.size()) + " frames (need >= " +
                 std::to_string(kMinFrames) + ")");
        }
        const double duration = recording.frames.size() >= 2
                                    ? recording.frames.back().fpgaTimeS - recording.frames.front().fpgaTimeS
                                    : 0.0;
        if (duration < kMinDurationS)
        {
            fail(Fmt("recording spans %.3f s (need >= %.3f s)", duration, kMinDurationS));
        }

        // --- Gaps -------------------------------------------------------
        if (!recording.frames.empty())
        {
            const uint32_t firstSeq = recording.frames.front().seq;
            const uint32_t lastSeq = recording.frames.back().seq;
            const double span = lastSeq >= firstSeq
                                    ? static_cast<double>(lastSeq - firstSeq + 1)
                                    : 0.0;
            uint64_t dropped = 0;
            for (const GapSpan& gap : recording.gaps)
            {
                if (gap.toSeq < firstSeq || gap.fromSeq > lastSeq) continue;
                const uint32_t lo = std::max(gap.fromSeq, firstSeq);
                const uint32_t hi = std::min(gap.toSeq, lastSeq);
                const uint32_t len = hi - lo + 1;
                dropped += len;
                if (len > kSingleGapMaxFrames)
                {
                    fail("gap of " + std::to_string(len) + " frames at seq " +
                         std::to_string(gap.fromSeq) + " (" + gap.reason + ")");
                }
            }
            if (span > 0 && static_cast<double>(dropped) / span > kGapFractionMax)
            {
                fail(Fmt("dropped %.1f%% of frames in gaps (max %.1f%%)",
                         100.0 * static_cast<double>(dropped) / span, 100.0 * kGapFractionMax));
            }

            // Timestamp jumps (unrecorded drops / pauses).
            std::vector<double> dts;
            for (size_t i = 1; i < recording.frames.size(); ++i)
            {
                dts.push_back(recording.frames[i].fpgaTimeS - recording.frames[i - 1].fpgaTimeS);
            }
            if (!dts.empty())
            {
                std::vector<double> sorted = dts;
                std::sort(sorted.begin(), sorted.end());
                const double medianDt = sorted[sorted.size() / 2];
                for (double dt : dts)
                {
                    if (dt > 0.1 && dt > 5.0 * medianDt)
                    {
                        fail(Fmt("timestamp jump of %.3f s (median dt %.3f s)", dt, medianDt));
                        break;
                    }
                }
            }
        }

        // --- Excitation + saturation ------------------------------------
        const std::string& kind = mech->kind;
        if (kind == "battery" || mechanismName == "Battery")
        {
            int totalAIdx = recording.schema.ChannelIndex(mechanismName, "totalCurrent");
            if (totalAIdx < 0) totalAIdx = recording.schema.ChannelIndex(mechanismName, "totalA");
            const ChannelStats totalA = Stats(recording, totalAIdx);
            if (totalA.Range() < 10.0)
            {
                fail(Fmt("battery excitation too low: total current range %.2f A (need >= 10 A)", totalA.Range()));
            }
        }
        else
        {
            std::vector<AxisGateChannels> axes;
            if (kind == "swerve")
            {
                for (const char* mod : { "FL", "FR", "BL", "BR" })
                {
                    std::string lower = mod;
                    for (char& c : lower) c = static_cast<char>(c - 'A' + 'a');
                    axes.push_back(ResolveAxis(recording.schema, mechanismName,
                                               { std::string(mod) + ".steer.", lower + ".steer." }));
                    axes.push_back(ResolveAxis(recording.schema, mechanismName,
                                               { std::string(mod) + ".drive.", lower + ".drive." }));
                }
            }
            else if (kind == "differential" || kind == "coupling")
            {
                axes.push_back(ResolveAxis(recording.schema, mechanismName, { "A.", "a.", "axisA.", "mechA." }));
                axes.push_back(ResolveAxis(recording.schema, mechanismName, { "B.", "b.", "axisB.", "mechB." }));
            }
            else
            {
                axes.push_back(ResolveAxis(recording.schema, mechanismName, { "" }));
            }

            double posFloor = 0.05, velFloor = 0.5;
            if (kind == "elevator") { posFloor = 0.05; velFloor = 0.05; }
            if (kind == "flywheel") { posFloor = 1e30; velFloor = 5.0; } // Position is meaningless.
            if (kind == "swerve") { posFloor = 0.1; velFloor = 1.0; }

            bool moved = false, driven = false;
            double bestPosRange = 0.0, bestVelRange = 0.0, bestInputRange = 0.0;
            for (const AxisGateChannels& axis : axes)
            {
                const ChannelStats pos = Stats(recording, axis.pos);
                const ChannelStats vel = Stats(recording, axis.vel);
                bestPosRange = std::max(bestPosRange, pos.Range());
                bestVelRange = std::max(bestVelRange, vel.Range());
                if (pos.Range() > posFloor || vel.Range() > velFloor) moved = true;

                const ChannelStats applied = Stats(recording, axis.appliedV);
                if (applied.anyFinite)
                {
                    bestInputRange = std::max(bestInputRange, applied.Range());
                    if (applied.Range() > kAppliedVRangeMin) driven = true;
                }
                else
                {
                    const ChannelStats demand = Stats(recording, axis.cmdDemand);
                    bestInputRange = std::max(bestInputRange, demand.Range());
                    if (demand.Range() > kCmdDemandRangeMin) driven = true;
                }

                // Saturation proxies, per axis.
                const double voltSat = FractionAbsAtLeast(recording, axis.appliedV, kVoltageSaturationV);
                if (voltSat > kSaturationFractionMax)
                {
                    fail(Fmt("voltage saturated %.0f%% of samples (|appliedV| >= %.1f V)",
                             100.0 * voltSat, kVoltageSaturationV));
                }
                const ChannelStats stator = Stats(recording, axis.statorA);
                const double peak = std::max(std::abs(stator.minV), std::abs(stator.maxV));
                if (stator.anyFinite && peak > kCurrentPlateauMinPeakA)
                {
                    const double plateau = FractionAbsAtLeast(recording, axis.statorA, 0.98 * peak);
                    if (plateau > kSaturationFractionMax)
                    {
                        fail(Fmt("current at limit plateau %.0f%% of samples (peak %.1f A)",
                                 100.0 * plateau, peak));
                    }
                }

                // Missing position data.
                if (axis.pos >= 0 && !recording.frames.empty())
                {
                    const double nanFraction = 1.0 - static_cast<double>(pos.finiteCount) /
                                                         static_cast<double>(recording.frames.size());
                    if (nanFraction > kNanPositionFractionMax && axes.size() == 1)
                    {
                        fail(Fmt("position missing (NaN) in %.0f%% of samples", 100.0 * nanFraction));
                    }
                }
            }
            if (!moved)
            {
                fail(Fmt("insufficient excitation: position range %.4f, velocity range %.4f",
                         bestPosRange, bestVelRange));
            }
            if (!driven)
            {
                fail(Fmt("insufficient drive: input range %.3f", bestInputRange));
            }
        }

        result.pass = result.reasons.empty();
        return result;
    }

    double InterpolateChannel(const Recording& recording, int channelIdx, double fpgaTimeS)
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        if (channelIdx < 0 || recording.frames.empty()) return nan;

        // Nearest finite sample at or before t, and at or after t. Binary
        // search for the bracket, then scan outward past NaN samples.
        const auto& frames = recording.frames;
        size_t hi = static_cast<size_t>(
            std::lower_bound(frames.begin(), frames.end(), fpgaTimeS,
                             [](const Frame& f, double t) { return f.fpgaTimeS < t; }) -
            frames.begin());

        long before = -1, after = -1;
        for (long i = static_cast<long>(hi) - 1; i >= 0; --i)
        {
            if (std::isfinite(ValueAt(frames[static_cast<size_t>(i)], channelIdx))) { before = i; break; }
        }
        for (size_t i = hi; i < frames.size(); ++i)
        {
            if (std::isfinite(ValueAt(frames[i], channelIdx))) { after = static_cast<long>(i); break; }
        }
        if (before < 0 && after < 0) return nan;
        if (before < 0) return ValueAt(frames[static_cast<size_t>(after)], channelIdx);
        if (after < 0) return ValueAt(frames[static_cast<size_t>(before)], channelIdx);

        const Frame& a = frames[static_cast<size_t>(before)];
        const Frame& b = frames[static_cast<size_t>(after)];
        const double va = ValueAt(a, channelIdx);
        const double vb = ValueAt(b, channelIdx);
        if (b.fpgaTimeS <= a.fpgaTimeS) return va;
        const double alpha = (fpgaTimeS - a.fpgaTimeS) / (b.fpgaTimeS - a.fpgaTimeS);
        return va + alpha * (vb - va);
    }

    bool InterpolatePose(const Recording& recording, double fpgaTimeS, std::array<double, 6>& outPose)
    {
        if (recording.schema.ChannelIndex("Pose", "x") < 0) return false;
        const auto& keys = RecordingSchema::PoseChannelKeys();
        for (size_t i = 0; i < keys.size(); ++i)
        {
            outPose[i] = InterpolateChannel(
                recording, recording.schema.ChannelIndex("Pose", keys[i]), fpgaTimeS);
        }
        return true;
    }

    FitGateResult EvaluateFitGates(const Recording& recording, const std::string& mechanismName,
                                   const Robot::Schema::RobotSidecar& sidecar)
    {
        UnitConversionResult converted = ConvertMotorUnitsToSI(recording, sidecar, mechanismName);
        if (!converted.Ok())
        {
            FitGateResult result;
            result.pass = false;
            result.reasons = converted.errors;
            return result;
        }
        return EvaluateFitGates(converted.recording, mechanismName);
    }
}
