/**
 * @file MatchRecordSession.cpp
 * @brief MatchRecorder record gating + segmentation (see header).
 */

#include "Recording/MatchRecordSession.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <ctime>

namespace FRCBananaSim::Recording
{
    namespace
    {
        /// Signed distance from a to b in u32 seq space (wrap-safe within a recording).
        int64_t SeqDiff(uint32_t a, uint32_t b)
        {
            return static_cast<int64_t>(static_cast<int32_t>(b - a));
        }

        std::tm UtcTmNow()
        {
            const std::time_t t = std::time(nullptr);
            std::tm tm{};
#ifdef _WIN32
            gmtime_s(&tm, &t);
#else
            gmtime_r(&t, &tm);
#endif
            return tm;
        }
    } // namespace

    MatchRecordSession::MatchRecordSession(MatchRecordConfig cfg)
        : m_cfg(cfg)
    {
    }

    // ------------------------------------------------------------------
    // naming helpers
    // ------------------------------------------------------------------

    std::string MatchRecordSession::SanitizeForPath(const std::string& s)
    {
        std::string out;
        for (char c : s)
        {
            const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                            (c >= '0' && c <= '9') || c == '_' || c == '-';
            out += ok ? c : '_';
        }
        if (out.size() > 48) out.resize(48);
        return out;
    }

    std::string MatchRecordSession::BuildBaseName(const MatchContext& match, const std::string& compactUtc)
    {
        if (!match.HasMatch())
        {
            return "practice_" + compactUtc;
        }
        char typeChar = 'M';
        if (!match.matchType.empty())
        {
            typeChar = static_cast<char>(std::toupper(static_cast<unsigned char>(match.matchType.front())));
        }
        std::string event = SanitizeForPath(match.event);
        if (event.empty()) event = "event";
        return event + "_" + std::string(1, typeChar) + std::to_string(match.matchNumber) + "_" + compactUtc;
    }

    std::string MatchRecordSession::UtcCompactNow()
    {
        const std::tm tm = UtcTmNow();
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02dZ",
                      tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                      tm.tm_hour, tm.tm_min, tm.tm_sec);
        return buf;
    }

    std::string MatchRecordSession::UtcIsoNow()
    {
        const std::tm tm = UtcTmNow();
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ",
                      tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                      tm.tm_hour, tm.tm_min, tm.tm_sec);
        return buf;
    }

    // ------------------------------------------------------------------
    // configuration
    // ------------------------------------------------------------------

    void MatchRecordSession::SetSchema(const RecordingSchema& schema)
    {
        if (m_hasSchema && (schema.hash != m_schema.hash || schema.bootId != m_schema.bootId))
        {
            if (m_open)
            {
                Finalize("schema-change");
            }
        }
        m_schema = schema;
        m_hasSchema = true;
    }

    void MatchRecordSession::SetRecordingMeta(const std::string& robotDir, const std::string& fieldPack)
    {
        m_robotDir = robotDir;
        m_fieldPack = fieldPack;
    }

    // ------------------------------------------------------------------
    // tick
    // ------------------------------------------------------------------

    void MatchRecordSession::Update(double nowS,
                                    bool recordButtonOn,
                                    bool robotAlive,
                                    const std::vector<Frame>& frames,
                                    const MatchContext& match)
    {
        m_gateOpen = recordButtonOn && robotAlive && m_hasSchema;

        for (const Frame& f : frames)
        {
            if (m_hasSchema && f.values.size() != m_schema.ChannelCount())
            {
                continue; // frame from a different schema; never mixed into a recording
            }

            if (m_open && SeqDiff(m_lastSeq, f.seq) <= 0)
            {
                // Older than (or equal to) the newest seq we have seen: only
                // accepted when it fills a span we are back-filling.
                TryFillBackfill(f);
                continue;
            }

            if (!m_gateOpen)
            {
                if (m_open)
                {
                    MarkPaused(f.seq);
                }
                continue; // Q12: never recorded while Record is off or Update() is not alive
            }

            if (m_open)
            {
                if (f.fpgaTimeS - m_lastFrameFpgaS > m_cfg.splitGapS)
                {
                    Finalize("match-gap");
                }
                else if (!match.SameMatch(m_baseMatch))
                {
                    Finalize("match-change");
                    ResetSeries();
                }
            }

            if (!m_open)
            {
                OpenRecording(f, match);
                m_lastRecordableS = nowS;
            }
            else
            {
                AppendLive(f, nowS);
            }
        }

        ExpirePending(nowS);

        if (m_open && nowS - m_lastRecordableS > m_cfg.splitGapS)
        {
            Finalize("match-gap");
        }
    }

    void MatchRecordSession::OpenRecording(const Frame& first, const MatchContext& match)
    {
        if (m_baseName.empty() || !match.SameMatch(m_baseMatch))
        {
            const std::string utc = m_utcOverride.empty() ? UtcCompactNow() : m_utcOverride;
            m_baseName = BuildBaseName(match, utc);
            m_baseMatch = match;
            m_part = 0;
        }
        ++m_part;
        m_currentFolder = (m_part == 1) ? m_baseName : (m_baseName + "_part" + std::to_string(m_part));

        m_current = Recording{};
        m_current.schema = m_schema;
        m_current.label = m_currentFolder;
        m_current.source = "match";
        m_current.robotDir = m_robotDir;
        m_current.fieldPack = m_fieldPack;
        m_current.recordedAtUtc = UtcIsoNow();
        m_current.bundleVerified = false;
        m_current.clockOffsetS = m_clockOffsetS;
        m_current.frames.push_back(first);

        m_open = true;
        m_lastSeq = first.seq;
        m_lastFrameFpgaS = first.fpgaTimeS;
        m_pausedOpen = false;
        m_pending.clear();
    }

    void MatchRecordSession::AppendLive(const Frame& f, double nowS)
    {
        if (m_pausedOpen)
        {
            AddGap(m_pausedFrom, m_pausedTo, "paused");
            m_pausedOpen = false;
        }

        const int64_t d = SeqDiff(m_lastSeq, f.seq);
        if (d > 1)
        {
            const uint32_t from = m_lastSeq + 1u;
            const uint32_t to = f.seq - 1u;
            if (static_cast<uint64_t>(d - 1) > m_cfg.maxBackfillSpan)
            {
                AddGap(from, to, "dropped");
            }
            else
            {
                PendingSpan span;
                span.fromSeq = from;
                span.toSeq = to;
                span.firstRequestS = nowS;
                m_pending.push_back(span);
            }
        }

        m_current.frames.push_back(f);
        m_lastSeq = f.seq;
        m_lastFrameFpgaS = f.fpgaTimeS;
        m_lastRecordableS = nowS;
    }

    bool MatchRecordSession::TryFillBackfill(const Frame& f)
    {
        for (size_t i = 0; i < m_pending.size(); ++i)
        {
            PendingSpan& span = m_pending[i];
            if (SeqDiff(span.fromSeq, f.seq) < 0 || SeqDiff(f.seq, span.toSeq) < 0)
            {
                continue;
            }
            InsertSorted(f);
            if (span.fromSeq == span.toSeq)
            {
                m_pending.erase(m_pending.begin() + static_cast<std::ptrdiff_t>(i));
            }
            else if (f.seq == span.fromSeq)
            {
                ++span.fromSeq;
            }
            else if (f.seq == span.toSeq)
            {
                --span.toSeq;
            }
            else
            {
                PendingSpan tail = span;
                tail.fromSeq = f.seq + 1u;
                span.toSeq = f.seq - 1u;
                m_pending.insert(m_pending.begin() + static_cast<std::ptrdiff_t>(i) + 1, tail);
            }
            return true;
        }
        return false;
    }

    void MatchRecordSession::InsertSorted(const Frame& f)
    {
        auto& frames = m_current.frames;
        const uint32_t base = frames.empty() ? f.seq : frames.front().seq;
        auto it = std::lower_bound(frames.begin(), frames.end(), f.seq,
            [base](const Frame& a, uint32_t seq) { return SeqDiff(base, a.seq) < SeqDiff(base, seq); });
        if (it != frames.end() && it->seq == f.seq)
        {
            return;
        }
        frames.insert(it, f);
    }

    void MatchRecordSession::MarkPaused(uint32_t seq)
    {
        if (SeqDiff(m_lastSeq, seq) <= 0)
        {
            return;
        }
        if (!m_pausedOpen)
        {
            m_pausedOpen = true;
            m_pausedFrom = m_lastSeq + 1u;
        }
        m_pausedTo = seq;
        m_lastSeq = seq;
    }

    void MatchRecordSession::AddGap(uint32_t fromSeq, uint32_t toSeq, const std::string& reason)
    {
        if (SeqDiff(fromSeq, toSeq) < 0)
        {
            return;
        }
        GapSpan gap;
        gap.fromSeq = fromSeq;
        gap.toSeq = toSeq;
        gap.reason = reason;
        m_current.gaps.push_back(gap);
    }

    void MatchRecordSession::ExpirePending(double nowS)
    {
        for (size_t i = 0; i < m_pending.size();)
        {
            PendingSpan& span = m_pending[i];
            if (!span.requested)
            {
                span.requested = true;
                span.firstRequestS = nowS;
                span.lastRequestS = nowS;
                m_requestsOut.emplace_back(span.fromSeq, span.toSeq);
            }
            else if (nowS - span.firstRequestS > m_cfg.backfillTimeoutS)
            {
                AddGap(span.fromSeq, span.toSeq, "dropped");
                m_pending.erase(m_pending.begin() + static_cast<std::ptrdiff_t>(i));
                continue;
            }
            else if (nowS - span.lastRequestS > m_cfg.backfillRetryS)
            {
                span.lastRequestS = nowS;
                m_requestsOut.emplace_back(span.fromSeq, span.toSeq);
            }
            ++i;
        }
    }

    void MatchRecordSession::AddEvents(const std::vector<EventMarker>& events)
    {
        if (!m_open || m_current.frames.empty())
        {
            return;
        }
        const double t0 = m_current.frames.front().fpgaTimeS;
        for (const EventMarker& e : events)
        {
            if (e.fpgaTimeS < t0)
            {
                continue;
            }
            const bool dup = std::any_of(m_current.events.begin(), m_current.events.end(),
                [&](const EventMarker& x) { return x.fpgaTimeS == e.fpgaTimeS && x.text == e.text; });
            if (!dup)
            {
                m_current.events.push_back(e);
            }
        }
    }

    void MatchRecordSession::FinalizeNow(const std::string& reason)
    {
        if (m_open)
        {
            Finalize(reason);
        }
    }

    void MatchRecordSession::Finalize(const std::string& reason)
    {
        for (const PendingSpan& span : m_pending)
        {
            AddGap(span.fromSeq, span.toSeq, "dropped");
        }
        m_pending.clear();
        m_pausedOpen = false; // a trailing pause is just the end of the recording

        if (!m_current.frames.empty())
        {
            const uint32_t base = m_current.frames.front().seq;
            std::sort(m_current.gaps.begin(), m_current.gaps.end(),
                [base](const GapSpan& a, const GapSpan& b) { return SeqDiff(base, a.fromSeq) < SeqDiff(base, b.fromSeq); });
            std::sort(m_current.events.begin(), m_current.events.end(),
                [](const EventMarker& a, const EventMarker& b) { return a.fpgaTimeS < b.fpgaTimeS; });
        }
        m_current.finalizedBy = reason;

        FinishedMatchRecording done;
        done.recording = std::move(m_current);
        done.folderName = m_currentFolder;
        m_finished.push_back(std::move(done));

        m_current = Recording{};
        m_open = false;
    }

    // ------------------------------------------------------------------
    // outputs
    // ------------------------------------------------------------------

    std::vector<std::pair<uint32_t, uint32_t>> MatchRecordSession::TakeBackfillRequests()
    {
        std::vector<std::pair<uint32_t, uint32_t>> out;
        out.swap(m_requestsOut);
        return out;
    }

    bool MatchRecordSession::TakeFinished(FinishedMatchRecording& out)
    {
        if (m_finished.empty())
        {
            return false;
        }
        out = std::move(m_finished.front());
        m_finished.pop_front();
        return true;
    }

    size_t MatchRecordSession::PendingBackfillSeqCount() const
    {
        size_t n = 0;
        for (const PendingSpan& s : m_pending)
        {
            n += static_cast<size_t>(SeqDiff(s.fromSeq, s.toSeq) + 1);
        }
        return n;
    }
}
