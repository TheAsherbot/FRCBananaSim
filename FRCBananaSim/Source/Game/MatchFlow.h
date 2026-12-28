#pragma once
#include "Field/FieldSchema.h"
#include <algorithm>
#include <cmath>
#include <string>

namespace FRCBananaSim::Game::MatchFlow
{
    // Pure match-flow helpers over the field pack timeline. The clock,
    // phase, and scoring themselves live in Field::MatchController /
    // Field::ScoringEngine (driven by SimulationWorld::Step); these
    // helpers only read the same timeline the HUD and the driver-input
    // gate need, so they can be harness-tested without a window.

    // Total match length: the timeline segments are authoritative
    // (auto + grace + teleop fields can disagree with them in a pack).
    inline double TotalDurationS(const Field::MatchTiming& timing)
    {
        double total = 0.0;
        for (const auto& seg : timing.segments)
            total = std::max(total, seg.endS);
        if (total > 0.0) return total;
        return timing.autoDurationS + timing.postAutoGraceS +
               timing.teleopDurationS;
    }

    inline const Field::TimelineSegment* SegmentAt(
        const Field::MatchTiming& timing, double matchElapsedS)
    {
        for (const auto& seg : timing.segments)
            if (matchElapsedS >= seg.startS && matchElapsedS < seg.endS)
                return &seg;
        return nullptr;
    }

    inline bool IsFinished(const Field::MatchTiming& timing,
                           double matchElapsedS)
    {
        const double total = TotalDurationS(timing);
        return total > 0.0 && matchElapsedS >= total;
    }

    // HUD phase label: the segment name ("Shift 1", "End Game") when
    // the pack names its segments, else the segment phase.
    inline std::string PhaseLabel(const Field::MatchTiming& timing,
                                  double matchElapsedS)
    {
        if (timing.segments.empty()) return "Practice";
        if (IsFinished(timing, matchElapsedS)) return "Finished";
        if (const auto* seg = SegmentAt(timing, matchElapsedS))
            return seg->name.empty() ? seg->phase : seg->name;
        // Timeline gap between segments: name the next segment.
        for (const auto& seg : timing.segments)
            if (matchElapsedS < seg.startS)
                return seg.name.empty() ? seg.phase : seg.name;
        return "Finished";
    }

    // Seconds left in the current segment (the shift timer). -1 when
    // the pack has no timeline; 0 once finished.
    inline double ShiftRemainingS(const Field::MatchTiming& timing,
                                  double matchElapsedS)
    {
        if (timing.segments.empty()) return -1.0;
        if (IsFinished(timing, matchElapsedS)) return 0.0;
        if (const auto* seg = SegmentAt(timing, matchElapsedS))
            return std::max(0.0, seg->endS - matchElapsedS);
        for (const auto& seg : timing.segments)
            if (matchElapsedS < seg.startS)
                return std::max(0.0, seg.endS - matchElapsedS);
        return 0.0;
    }

    inline bool IsAutonomous(const Field::MatchTiming& timing,
                             double matchElapsedS)
    {
        const auto* seg = SegmentAt(timing, matchElapsedS);
        return seg && seg->phase == "Auto";
    }

    inline bool IsAutoGrace(const Field::MatchTiming& timing,
                            double matchElapsedS)
    {
        const auto* seg = SegmentAt(timing, matchElapsedS);
        return seg && seg->phase == "AutoGrace";
    }

    // Driver input gate: the robot sits still through Auto and the
    // 5s AutoGrace period while scored balls settle; control opens at
    // Transition Shift / Teleop and locks out once the match ends.
    inline bool DriverControlAllowed(const Field::MatchTiming& timing,
                                     double matchElapsedS)
    {
        if (timing.segments.empty()) return true; // free practice
        if (IsFinished(timing, matchElapsedS)) return false;
        return !IsAutonomous(timing, matchElapsedS) &&
               !IsAutoGrace(timing, matchElapsedS);
    }

    // Pre-match countdown, ticked with frame dt while the world and
    // the match clock stay frozen.
    struct Countdown
    {
        double remainingS = 0.0;
        void Start(double seconds = 3.0) { remainingS = seconds; }
        bool Active() const { return remainingS > 0.0; }
        // Returns true on the tick the countdown reaches zero.
        bool Update(double dtS)
        {
            if (remainingS <= 0.0) return false;
            remainingS -= dtS;
            return remainingS <= 0.0;
        }
        int DisplaySeconds() const
        {
            return std::max(1, static_cast<int>(std::ceil(remainingS)));
        }
    };
}
