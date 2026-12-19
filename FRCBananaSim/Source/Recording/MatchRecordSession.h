/**
 * @file MatchRecordSession.h
 * @brief MatchRecorder record gating + segmentation (BananaSimRecorder P3).
 *
 * Pure logic, no NT / GL, so it is unit-testable with injected time:
 *
 *  - Gate (Q12): frames are appended only while `recordButtonOn && robotAlive`.
 *    Frames that arrive while the gate is closed are never stored; if a
 *    recording is open their seqs become a `paused` gap.
 *  - Segmentation: if no recordable frame arrives for > splitGapS (desktop
 *    wall time), or two consecutive recordable frames are > splitGapS apart
 *    in robot FPGA sample time, or the schema (hash/boot) changes, the open
 *    recording is finalized. The next recordable frame opens a new recording
 *    with the same base name and a `_partN` suffix.
 *  - Short gaps (<= splitGapS) stay in the same recording. Seqs missing while
 *    the gate was open are requested from the robot's rolling buffer
 *    (TakeBackfillRequests); anything still missing after backfillTimeoutS
 *    (or at finalize) becomes a `dropped` gap.
 */

#pragma once

#include "Recording/RecordingTypes.h"

#include <cstdint>
#include <deque>
#include <string>
#include <utility>
#include <vector>

namespace FRCBananaSim::Recording
{
    struct MatchRecordConfig
    {
        double splitGapS = 1.0;          ///< Gap that ends a recording (plan: > 1.0 s).
        double backfillRetryS = 0.3;     ///< Re-request a still-missing span after this.
        double backfillTimeoutS = 1.5;   ///< Give up and mark `dropped` after this.
        uint32_t maxBackfillSpan = 1000; ///< Larger seq holes are marked dropped at once.
    };

    /// FMS / match identity used to name recordings.
    struct MatchContext
    {
        std::string event;
        std::string matchType; ///< e.g. "Qualification" / "Q" / "Practice"
        int matchNumber = 0;
        std::string alliance;

        bool HasMatch() const { return !event.empty() && matchNumber > 0; }
        bool SameMatch(const MatchContext& o) const
        {
            return event == o.event && matchType == o.matchType && matchNumber == o.matchNumber;
        }
    };

    /// A finalized match recording plus the folder name it should be saved as.
    struct FinishedMatchRecording
    {
        Recording recording;
        std::string folderName; ///< e.g. "CMPTX_Q12_20261219_130501Z_part2"
    };

    class MatchRecordSession
    {
    public:
        explicit MatchRecordSession(MatchRecordConfig cfg = {});

        /// Current robot schema. A hash/boot change finalizes the open recording.
        void SetSchema(const RecordingSchema& schema);

        /// Robot<->desktop clock offset stored in new recordings.
        void SetClockOffset(double offsetS) { m_clockOffsetS = offsetS; }

        /// Robot folder / field pack stamped into recordings opened from now on.
        void SetRecordingMeta(const std::string& robotDir, const std::string& fieldPack);

        /// Override the UTC stamp source (tests). Default: system clock.
        void SetUtcNowOverride(std::string compactUtc) { m_utcOverride = std::move(compactUtc); }

        /// One tick. `frames` are everything drained from the stream client
        /// since the last tick (live and backfill, any order).
        void Update(double nowS,
                    bool recordButtonOn,
                    bool robotAlive,
                    const std::vector<Frame>& frames,
                    const MatchContext& match);

        /// Robot timeline markers; kept if they fall inside the open recording.
        void AddEvents(const std::vector<EventMarker>& events);

        /// Finalize the open recording now (e.g. app shutdown / disconnect).
        void FinalizeNow(const std::string& reason);

        /// Seq ranges [from, to] (inclusive) to request from the rolling buffer.
        std::vector<std::pair<uint32_t, uint32_t>> TakeBackfillRequests();

        /// Pops one finalized recording; false when none are pending.
        bool TakeFinished(FinishedMatchRecording& out);

        bool IsGateOpen() const { return m_gateOpen; }
        bool HasOpenRecording() const { return m_open; }
        const Recording& Current() const { return m_current; }
        const std::string& CurrentFolderName() const { return m_currentFolder; }
        size_t PendingBackfillSeqCount() const;
        int CurrentPart() const { return m_part; }

        /// Forget the base name so the next recording starts a new `_part1` series.
        void ResetSeries() { m_baseName.clear(); m_part = 0; }

        static std::string SanitizeForPath(const std::string& s);
        static std::string BuildBaseName(const MatchContext& match, const std::string& compactUtc);
        static std::string UtcCompactNow();
        static std::string UtcIsoNow();

    private:
        struct PendingSpan
        {
            uint32_t fromSeq = 0;
            uint32_t toSeq = 0;
            double firstRequestS = 0.0;
            double lastRequestS = -1e9;
            bool requested = false;
        };

        void OpenRecording(const Frame& first, const MatchContext& match);
        void AppendLive(const Frame& f, double nowS);
        bool TryFillBackfill(const Frame& f);
        void MarkPaused(uint32_t seq);
        void AddGap(uint32_t fromSeq, uint32_t toSeq, const std::string& reason);
        void ExpirePending(double nowS);
        void Finalize(const std::string& reason);
        void InsertSorted(const Frame& f);

        MatchRecordConfig m_cfg;
        RecordingSchema m_schema;
        bool m_hasSchema = false;
        double m_clockOffsetS = 0.0;
        std::string m_robotDir;
        std::string m_fieldPack;
        std::string m_utcOverride;

        bool m_gateOpen = false;
        bool m_open = false;
        Recording m_current;
        std::string m_currentFolder;
        std::string m_baseName;
        MatchContext m_baseMatch;
        int m_part = 0;

        uint32_t m_lastSeq = 0;         ///< Highest seq seen in the open recording (live or paused).
        double m_lastFrameFpgaS = 0.0;  ///< Sample time of the newest appended frame.
        double m_lastRecordableS = 0.0; ///< Desktop wall time of the last appended frame.

        bool m_pausedOpen = false;
        uint32_t m_pausedFrom = 0;
        uint32_t m_pausedTo = 0;

        std::vector<PendingSpan> m_pending;
        std::vector<std::pair<uint32_t, uint32_t>> m_requestsOut;
        std::deque<FinishedMatchRecording> m_finished;
    };
}
