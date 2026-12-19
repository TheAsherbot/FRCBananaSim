#include "Calibration/BananaSimStreamClient.h"

#include "Recording/FrameCodec.h"

#include <networktables/NetworkTableInstance.h>
#include <networktables/RawTopic.h>
#include <networktables/StringTopic.h>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <deque>
#include <limits>
#include <thread>
#include <unordered_map>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        // ------------------------------------------------------------------
        // Slice-B Recording API adapters. Every call into Recording/ goes
        // through here so signature reconciliation at integration time is a
        // one-place edit. Assumed contract (namespace FRCBananaSim::Recording):
        //   bool ParseSchemaJson(const std::string&, RecordingSchema&, std::string*);
        //   bool DecodeFrames(const uint8_t*, size_t, const RecordingSchema&,
        //                     std::vector<Frame>&, std::string*); // schema-hash reject
        // ------------------------------------------------------------------
        bool ParseSchema(const std::string& json, Recording::RecordingSchema& out, std::string* err)
        {
            return Recording::ParseSchemaJson(json, out, err);
        }

        bool DecodeFrameBatch(
            const Recording::RecordingSchema& schema,
            const uint8_t* data,
            size_t size,
            std::vector<Recording::Frame>& out,
            std::string* err)
        {
            return Recording::DecodeFrames(data, size, schema, out, err);
        }

        double SteadyNowS()
        {
            return std::chrono::duration<double>(
                       std::chrono::steady_clock::now().time_since_epoch())
                .count();
        }

        std::string UtcNowIso()
        {
            const std::time_t t = std::time(nullptr);
            std::tm tm{};
#ifdef _WIN32
            gmtime_s(&tm, &t);
#else
            gmtime_r(&t, &tm);
#endif
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ",
                          tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                          tm.tm_hour, tm.tm_min, tm.tm_sec);
            return buf;
        }

        // Seq ordering within one recording, wrap-safe for spans < 2^31.
        bool SeqLess(uint32_t a, uint32_t b)
        {
            return static_cast<int32_t>(a - b) < 0;
        }

        void SortFrames(std::vector<Recording::Frame>& frames)
        {
            std::sort(frames.begin(), frames.end(),
                      [](const Recording::Frame& a, const Recording::Frame& b) {
                          return SeqLess(a.seq, b.seq);
                      });
        }

        // Insert or replace by seq (backfill/bundle copies win over live).
        void MergeFrame(Recording::Recording& rec, const Recording::Frame& frame)
        {
            for (auto& existing : rec.frames)
            {
                if (existing.seq == frame.seq)
                {
                    existing = frame;
                    return;
                }
            }
            rec.frames.push_back(frame);
        }

        std::vector<Recording::GapSpan> ComputeGaps(
            const std::vector<Recording::Frame>& sortedFrames,
            bool hasBounds,
            uint32_t firstSeq,
            uint32_t lastSeq)
        {
            std::vector<Recording::GapSpan> gaps;
            if (sortedFrames.empty())
            {
                if (hasBounds && !SeqLess(lastSeq, firstSeq))
                {
                    gaps.push_back({firstSeq, lastSeq, "dropped"});
                }
                return gaps;
            }
            if (hasBounds && SeqLess(firstSeq, sortedFrames.front().seq))
            {
                gaps.push_back({firstSeq, sortedFrames.front().seq - 1, "dropped"});
            }
            for (size_t i = 1; i < sortedFrames.size(); ++i)
            {
                const int64_t diff = static_cast<int32_t>(
                    sortedFrames[i].seq - sortedFrames[i - 1].seq);
                if (diff > 1)
                {
                    gaps.push_back({sortedFrames[i - 1].seq + 1,
                                    sortedFrames[i].seq - 1,
                                    "dropped"});
                }
            }
            if (hasBounds && SeqLess(sortedFrames.back().seq, lastSeq))
            {
                gaps.push_back({sortedFrames.back().seq + 1, lastSeq, "dropped"});
            }
            return gaps;
        }

        std::string ToLower(std::string s)
        {
            for (char& c : s)
            {
                c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            }
            return s;
        }

        bool ParseStateJson(const std::string& text, BananaSimStreamState& out)
        {
            auto j = nlohmann::json::parse(text.begin(), text.end(), nullptr, false);
            if (j.is_discarded() || !j.is_object())
            {
                return false;
            }
            out = BananaSimStreamState{};
            out.hasState = true;
            out.aliveCounter = j.value("aliveCounter", uint64_t{0});
            out.mode = j.value("mode", std::string{});
            out.enabled = j.value("enabled", false);
            out.robotTimeS = j.value("robotTimeS", j.value("fpgaTimeS", -1.0));
            out.bufferFirstSeq = j.value("bufferFirstSeq", uint32_t{0});
            if (j.contains("softLimitFlags") && j["softLimitFlags"].is_array())
            {
                for (const auto& f : j["softLimitFlags"])
                {
                    if (f.is_string()) out.softLimitFlags.push_back(f.get<std::string>());
                }
            }
            bool fmsEnabledExplicit = false;
            bool fmsEnabledValue = false;
            if (j.contains("fms") && j["fms"].is_object())
            {
                const auto& fms = j["fms"];
                out.fmsConnected = fms.value("connected", false);
                if (fms.contains("enabled") && fms["enabled"].is_boolean())
                {
                    fmsEnabledExplicit = true;
                    fmsEnabledValue = fms["enabled"].get<bool>();
                    // An explicit enabled=true implies FMS is connected.
                    if (fmsEnabledValue) out.fmsConnected = true;
                }
                out.fmsEvent = fms.value("event", std::string{});
                out.fmsMatchType = fms.value("matchType", std::string{});
                out.fmsMatchNumber = fms.value("matchNumber", fms.value("matchNum", 0));
                out.fmsAlliance = fms.value("alliance", std::string{});
            }
            // FMS-enabled = transfers must not run. Prefer the robot's
            // explicit flag; otherwise FMS-connected while enabled.
            out.fmsEnabled = fmsEnabledExplicit
                                 ? fmsEnabledValue
                                 : (out.fmsConnected && out.enabled);
            if (j.contains("recording") && j["recording"].is_object())
            {
                const auto& r = j["recording"];
                const std::string st = ToLower(r.value("state", std::string{"IDLE"}));
                if (st == "recording")
                {
                    out.recordingState = BananaSimStreamState::RecordingState::Recording;
                }
                else if (st == "ready")
                {
                    out.recordingState = BananaSimStreamState::RecordingState::Ready;
                }
                else
                {
                    out.recordingState = BananaSimStreamState::RecordingState::Idle;
                }
                out.recordingId = r.value("id", r.value("recordingId", uint32_t{0}));
                out.recordingLabel = r.value("label", std::string{});
                if (r.contains("active") && r["active"].is_array())
                {
                    for (const auto& a : r["active"])
                    {
                        if (a.is_string()) out.activeMechanisms.push_back(a.get<std::string>());
                    }
                }
                if (r.contains("firstSeq") && r["firstSeq"].is_number_unsigned())
                    out.firstSeq = r["firstSeq"].get<uint32_t>();
                if (r.contains("lastSeq") && r["lastSeq"].is_number_unsigned())
                    out.lastSeq = r["lastSeq"].get<uint32_t>();
                if (r.contains("events") && r["events"].is_array())
                {
                    for (const auto& ej : r["events"])
                    {
                        if (!ej.is_object()) continue;
                        Recording::EventMarker ev;
                        ev.fpgaTimeS = ej.value("fpgaTimeS", 0.0);
                        ev.text = ej.value("text", std::string{});
                        out.events.push_back(std::move(ev));
                    }
                }
                out.bundleAvailable = r.value("bundleAvailable", false);
                out.bundleAcked = r.value("bundleAcked", false);
            }
            return true;
        }

        // Bundle payload interpretation. The verified payload is either a
        // binary FrameCodec stream or JSON {schema?, label?, active?,
        // events?, frames:[{seq,recordingId,fpgaTimeS,matchTimeS,flags,
        // values[]}]}. Anything else is reported, never guessed at.
        bool ParseBundlePayload(
            const std::string& payload,
            const Recording::RecordingSchema& schema,
            std::vector<Recording::Frame>& outFrames,
            std::vector<Recording::EventMarker>& outEvents,
            std::string* outError)
        {
            outFrames.clear();
            outEvents.clear();
            // Recorder bundle: "BSB1" | u32 schemaJsonLen | schemaJson |
            // u32 metaJsonLen | metaJson | binary frames (FrameCodec stream).
            if (payload.size() >= 8 && payload.compare(0, 4, "BSB1") == 0)
            {
                auto readU32 = [&payload](size_t off) {
                    return static_cast<uint32_t>(static_cast<uint8_t>(payload[off])) |
                           (static_cast<uint32_t>(static_cast<uint8_t>(payload[off + 1])) << 8) |
                           (static_cast<uint32_t>(static_cast<uint8_t>(payload[off + 2])) << 16) |
                           (static_cast<uint32_t>(static_cast<uint8_t>(payload[off + 3])) << 24);
                };
                const uint32_t schemaLen = readU32(4);
                size_t off = 8 + static_cast<size_t>(schemaLen);
                if (off + 4 > payload.size())
                {
                    if (outError) *outError = "Bundle BSB1 header truncated (schema).";
                    return false;
                }
                Recording::RecordingSchema bundleSchema;
                std::string schemaErr;
                if (ParseSchema(payload.substr(8, schemaLen), bundleSchema, &schemaErr) &&
                    bundleSchema.hash != schema.hash)
                {
                    if (outError)
                    {
                        *outError = "Bundle schema hash does not match the live schema; "
                                    "keeping the live copy unverified.";
                    }
                    return false;
                }
                const uint32_t metaLen = readU32(off);
                off += 4;
                if (off + metaLen > payload.size())
                {
                    if (outError) *outError = "Bundle BSB1 header truncated (meta).";
                    return false;
                }
                auto meta = nlohmann::json::parse(
                    payload.begin() + off, payload.begin() + off + metaLen,
                    nullptr, false);
                if (!meta.is_discarded() && meta.is_object() &&
                    meta.contains("events") && meta["events"].is_array())
                {
                    for (const auto& ej : meta["events"])
                    {
                        if (!ej.is_object()) continue;
                        Recording::EventMarker ev;
                        ev.fpgaTimeS = ej.value("fpgaTimeS", 0.0);
                        ev.text = ej.value("text", std::string{});
                        outEvents.push_back(std::move(ev));
                    }
                }
                off += metaLen;
                if (off >= payload.size())
                {
                    return true; // zero-frame recording; SHA already verified
                }
                return DecodeFrameBatch(
                    schema,
                    reinterpret_cast<const uint8_t*>(payload.data()) + off,
                    payload.size() - off,
                    outFrames,
                    outError);
            }
            if (payload.size() >= 2 &&
                static_cast<uint8_t>(payload[0]) == 0x5E &&
                static_cast<uint8_t>(payload[1]) == 0xBA)
            {
                return DecodeFrameBatch(
                    schema,
                    reinterpret_cast<const uint8_t*>(payload.data()),
                    payload.size(),
                    outFrames,
                    outError);
            }
            auto j = nlohmann::json::parse(payload.begin(), payload.end(), nullptr, false);
            if (j.is_discarded() || !j.is_object() || !j.contains("frames") ||
                !j["frames"].is_array())
            {
                if (outError)
                {
                    *outError =
                        "Bundle payload verified by SHA-256 but is neither a binary "
                        "frame stream nor JSON with a frames[] array; keeping the "
                        "live copy unverified.";
                }
                return false;
            }
            if (j.contains("schema") && j["schema"].is_object())
            {
                Recording::RecordingSchema bundleSchema;
                std::string schemaErr;
                if (ParseSchema(j["schema"].dump(), bundleSchema, &schemaErr) &&
                    bundleSchema.hash != schema.hash)
                {
                    if (outError)
                    {
                        *outError = "Bundle schema hash does not match the live schema; "
                                    "keeping the live copy unverified.";
                    }
                    return false;
                }
            }
            for (const auto& fj : j["frames"])
            {
                if (!fj.is_object()) continue;
                Recording::Frame f;
                f.seq = fj.value("seq", uint32_t{0});
                f.recordingId = fj.value("recordingId", uint32_t{0});
                f.fpgaTimeS = fj.value("fpgaTimeS", 0.0);
                f.matchTimeS = fj.value("matchTimeS", 0.0);
                f.flags = static_cast<uint8_t>(fj.value("flags", 0));
                if (fj.contains("values") && fj["values"].is_array())
                {
                    for (const auto& v : fj["values"])
                    {
                        f.values.push_back(v.is_number()
                                               ? static_cast<float>(v.get<double>())
                                               : std::numeric_limits<float>::quiet_NaN());
                    }
                }
                outFrames.push_back(std::move(f));
            }
            if (j.contains("events") && j["events"].is_array())
            {
                for (const auto& ej : j["events"])
                {
                    if (!ej.is_object()) continue;
                    Recording::EventMarker ev;
                    ev.fpgaTimeS = ej.value("fpgaTimeS", 0.0);
                    ev.text = ej.value("text", std::string{});
                    outEvents.push_back(std::move(ev));
                }
            }
            if (outFrames.empty())
            {
                if (outError) *outError = "Bundle JSON contained no frames; keeping the live copy unverified.";
                return false;
            }
            return true;
        }

        nt::PubSubOptions StreamOptions(unsigned int depth)
        {
            nt::PubSubOptions opts;
            opts.pollStorage = depth;
            opts.periodic = 0.005;
            opts.sendAll = true;
            opts.keepDuplicates = true;
            return opts;
        }

        /** @brief NT4 adapter: queues in via Inject*, requests out. */
        class NtTransport final : public BananaSimStreamClient::ITransport
        {
        public:
            NtTransport(std::string clientId, const std::string& host,
                        unsigned int teamNumber, bool useTeam, unsigned int port4)
            {
                m_inst = nt::NetworkTableInstance::Create();
                m_inst.StartClient4(clientId);
                if (useTeam)
                {
                    m_inst.SetServerTeam(teamNumber, port4);
                }
                else
                {
                    m_inst.SetServer(host, port4);
                }
                m_requestPub = m_inst.GetStringTopic(TOPIC_BANANASIM_REQUEST)
                                   .Publish(StreamOptions(64));
                m_protoSub = m_inst.GetStringTopic(TOPIC_BANANASIM_PROTOCOL_VERSION)
                                 .Subscribe("", StreamOptions(4));
                m_schemaSub = m_inst.GetStringTopic(TOPIC_BANANASIM_SCHEMA)
                                  .Subscribe("", StreamOptions(4));
                m_stateSub = m_inst.GetStringTopic(TOPIC_BANANASIM_STATE)
                                 .Subscribe("", StreamOptions(64));
                m_framesSub = m_inst.GetRawTopic(TOPIC_BANANASIM_FRAMES)
                                  .Subscribe("raw", {}, StreamOptions(1024));
                m_backfillSub = m_inst.GetRawTopic(TOPIC_BANANASIM_BACKFILL)
                                    .Subscribe("raw", {}, StreamOptions(1024));
                m_metaSub = m_inst.GetStringTopic(TOPIC_BANANASIM_TRANSFER_META)
                                .Subscribe("", StreamOptions(16));
                m_chunkSub = m_inst.GetRawTopic(TOPIC_BANANASIM_TRANSFER_CHUNK)
                                 .Subscribe("raw", {}, StreamOptions(512));
            }

            ~NtTransport() override { Close(); }

            bool PublishRequest(const std::string& requestJson) override
            {
                if (!m_inst) return false;
                m_requestPub.Set(requestJson);
                m_inst.Flush();
                return true;
            }

            bool IsConnected() const override
            {
                return m_inst && m_inst.IsConnected();
            }

            void Pump(BananaSimStreamClient& client) override
            {
                if (!m_inst) return;
                // Retained topics: forward on change (Get also covers the
                // retained value delivered at subscribe time).
                const std::string proto = m_protoSub.Get("");
                if (!proto.empty() && proto != m_lastProto)
                {
                    m_lastProto = proto;
                    client.InjectProtocolVersion(proto);
                }
                const std::string schema = m_schemaSub.Get("");
                if (!schema.empty() && schema != m_lastSchema)
                {
                    m_lastSchema = schema;
                    client.InjectSchemaJson(schema);
                }
                for (const auto& s : m_stateSub.ReadQueue())
                {
                    client.InjectStateJson(s.value);
                }
                const std::string state = m_stateSub.Get("");
                if (!state.empty() && state != m_lastState)
                {
                    m_lastState = state;
                    client.InjectStateJson(state);
                }
                for (const auto& f : m_framesSub.ReadQueue())
                {
                    client.InjectFramesRaw(f.value.data(), f.value.size());
                }
                for (const auto& f : m_backfillSub.ReadQueue())
                {
                    client.InjectBackfillRaw(f.value.data(), f.value.size());
                }
                for (const auto& m : m_metaSub.ReadQueue())
                {
                    client.InjectTransferMetaJson(m.value);
                }
                const std::string meta = m_metaSub.Get("");
                if (!meta.empty() && meta != m_lastMeta)
                {
                    m_lastMeta = meta;
                    client.InjectTransferMetaJson(meta);
                }
                for (const auto& c : m_chunkSub.ReadQueue())
                {
                    client.InjectTransferChunkRaw(c.value.data(), c.value.size());
                }
            }

            void Close() override
            {
                m_requestPub = {};
                m_protoSub = {};
                m_schemaSub = {};
                m_stateSub = {};
                m_framesSub = {};
                m_backfillSub = {};
                m_metaSub = {};
                m_chunkSub = {};
                if (m_inst)
                {
                    m_inst.StopClient();
                    nt::NetworkTableInstance::Destroy(m_inst);
                    m_inst = {};
                }
            }

        private:
            nt::NetworkTableInstance m_inst;
            nt::StringPublisher m_requestPub;
            nt::StringSubscriber m_protoSub;
            nt::StringSubscriber m_schemaSub;
            nt::StringSubscriber m_stateSub;
            nt::RawSubscriber m_framesSub;
            nt::RawSubscriber m_backfillSub;
            nt::StringSubscriber m_metaSub;
            nt::RawSubscriber m_chunkSub;
            std::string m_lastProto;
            std::string m_lastSchema;
            std::string m_lastState;
            std::string m_lastMeta;
        };
    } // namespace

    BananaSimStreamClient::BananaSimStreamClient(std::string clientId)
        : m_clientId(std::move(clientId))
    {
    }

    BananaSimStreamClient::~BananaSimStreamClient()
    {
        Disconnect();
    }

    void BananaSimStreamClient::SetCallbacks(
        RecordingStartedFn onStarted, RecordingFinishedFn onFinished)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_onStarted = std::move(onStarted);
        m_onFinished = std::move(onFinished);
    }

    double BananaSimStreamClient::NowS() const
    {
        return m_nowFn ? m_nowFn() : SteadyNowS();
    }

    void BananaSimStreamClient::SetNowFnForTest(std::function<double()> nowFn)
    {
        m_nowFn = std::move(nowFn);
    }

    void BananaSimStreamClient::SetPollHookForTest(std::function<void()> hook)
    {
        m_pollHook = std::move(hook);
    }

    void BananaSimStreamClient::AttachTransport(std::unique_ptr<ITransport> transport)
    {
        Disconnect();
        m_transport = std::move(transport);
    }

    void BananaSimStreamClient::ConnectToHost(const std::string& host, unsigned int port4)
    {
        Disconnect();
        m_transport = std::make_unique<NtTransport>(m_clientId, host, 0, false, port4);
    }

    void BananaSimStreamClient::ConnectToTeam(unsigned int teamNumber, unsigned int port4)
    {
        Disconnect();
        m_transport = std::make_unique<NtTransport>(m_clientId, "", teamNumber, true, port4);
    }

    void BananaSimStreamClient::Disconnect()
    {
        std::vector<Recording::Recording> finished;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_hasLiveRecording)
            {
                // Never leave a live recording dangling: finalize from the
                // frames we have, unverified, and say why.
                FinalizeLiveRecordingLocked("desktop-disconnect", finished);
            }
            m_bundleStatus = BundleDownloadStatus::Idle;
            m_reassembler.Clear();
            m_hasAliveCounter = false;
        }
        if (m_transport)
        {
            m_transport->Close();
            m_transport.reset();
        }
        FireCallbacks({}, finished);
    }

    bool BananaSimStreamClient::IsConnected() const
    {
        return m_transport && m_transport->IsConnected();
    }

    void BananaSimStreamClient::Poll()
    {
        if (m_transport)
        {
            m_transport->Pump(*this);
        }
        std::vector<Recording::Recording> finished;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            // Crash finalize: robot code died mid-test. aliveCounter stalls
            // while State still says RECORDING; after 2 s the desktop owns
            // the recording (unverified, still fittable).
            if (m_hasLiveRecording &&
                m_state.recordingState == BananaSimStreamState::RecordingState::Recording &&
                m_hasAliveCounter &&
                (NowS() - m_lastAliveAdvanceS) > 2.0)
            {
                SetLastErrorLocked(
                    "Robot aliveCounter stalled >2 s during RECORDING; recording "
                    "finalized from live frames (bundle unverified).");
                FinalizeLiveRecordingLocked("desktop-timeout", finished);
            }
        }
        FireCallbacks({}, finished);
    }

    void BananaSimStreamClient::FireCallbacks(
        const std::vector<Recording::Recording>& started,
        const std::vector<Recording::Recording>& finished)
    {
        RecordingStartedFn onStarted;
        RecordingFinishedFn onFinished;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            onStarted = m_onStarted;
            onFinished = m_onFinished;
        }
        if (onStarted)
        {
            for (const auto& rec : started) onStarted(rec);
        }
        if (onFinished)
        {
            for (const auto& rec : finished) onFinished(rec);
        }
    }

    void BananaSimStreamClient::SetLastErrorLocked(std::string error)
    {
        m_lastError = std::move(error);
    }

    void BananaSimStreamClient::UpdateClockOffsetLocked(double robotTimeS, double arrivalDesktopS)
    {
        // Recording::clockOffsetS is (desktop - robot FPGA). A candidate is
        // biased high by transit delay, so the minimum over recent samples
        // is the least-biased estimate available without a request/response
        // round trip. Stored as an estimate, labeled as one.
        const double candidate = arrivalDesktopS - robotTimeS;
        if (!m_hasClockOffset || candidate < m_clockOffsetS ||
            candidate > m_clockOffsetS + 5.0 /* robot clock reset (reboot) */)
        {
            m_clockOffsetS = candidate;
            m_hasClockOffset = true;
        }
        else
        {
            // Slow decay toward fresh candidates so a stale minimum-latency
            // sample does not pin the estimate forever.
            m_clockOffsetS = std::min(candidate, m_clockOffsetS + 0.0005);
        }
    }

    void BananaSimStreamClient::InjectProtocolVersion(const std::string& version)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_protocolVersion = version;
        if (!version.empty() && version.rfind("3.", 0) != 0)
        {
            SetLastErrorLocked("Robot speaks /BananaSim protocol '" + version +
                               "', this configurator expects 3.x.");
        }
    }

    void BananaSimStreamClient::InjectSchemaJson(const std::string& schemaJson)
    {
        Recording::RecordingSchema schema;
        std::string err;
        if (!ParseSchema(schemaJson, schema, &err))
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            SetLastErrorLocked("Schema parse failed: " + err);
            return;
        }
        std::vector<Recording::Recording> finished;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            const bool identityChanged =
                m_hasSchema &&
                (schema.hash != m_schema.hash || schema.bootId != m_schema.bootId);
            if (identityChanged && m_hasLiveRecording)
            {
                // Schema is keyed by hash + bootId: a retained schema from a
                // previous boot/code version never matches new frames, and a
                // live recording under the old identity can never complete.
                SetLastErrorLocked(
                    "Schema identity changed mid-recording (robot reboot or new "
                    "code); previous recording finalized unverified.");
                FinalizeLiveRecordingLocked("desktop-timeout", finished);
            }
            if (identityChanged)
            {
                m_hasClockOffset = false; // FPGA clock resets with the boot.
                m_bundleStatus = BundleDownloadStatus::Idle;
                m_reassembler.Clear();
            }
            m_schema = std::move(schema);
            m_hasSchema = true;
            if (m_hasLiveRecording && m_liveRecording.schema.hash == 0)
            {
                m_liveRecording.schema = m_schema;
            }
        }
        FireCallbacks({}, finished);
    }

    void BananaSimStreamClient::FinalizeLiveRecordingLocked(
        const std::string& finalizedBy,
        std::vector<Recording::Recording>& finishedToFire)
    {
        if (!m_hasLiveRecording) return;
        SortFrames(m_liveRecording.frames);
        const bool hasBounds =
            m_state.hasState && m_state.recordingId != 0 &&
            (m_state.firstSeq != 0 || m_state.lastSeq != 0);
        m_liveRecording.gaps = ComputeGaps(
            m_liveRecording.frames, hasBounds, m_state.firstSeq, m_state.lastSeq);
        m_liveRecording.bundleVerified = false;
        m_liveRecording.finalizedBy = finalizedBy;
        if (m_hasClockOffset)
        {
            m_liveRecording.clockOffsetS = m_clockOffsetS;
        }
        m_lastFinished = m_liveRecording;
        m_hasLastFinished = true;
        m_lastFinishedId = m_liveRecordingId;
        finishedToFire.push_back(m_liveRecording);
        m_hasLiveRecording = false;
        m_liveRecordingId = 0;
        m_liveRecording = Recording::Recording{};
    }

    void BananaSimStreamClient::InjectStateJson(const std::string& stateJson)
    {
        BananaSimStreamState state;
        if (!ParseStateJson(stateJson, state))
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            SetLastErrorLocked("State JSON parse failed.");
            return;
        }
        const double now = NowS();
        std::vector<Recording::Recording> started;
        std::vector<Recording::Recording> finished;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!m_hasAliveCounter || state.aliveCounter != m_lastAliveCounter)
            {
                m_lastAliveCounter = state.aliveCounter;
                m_lastAliveAdvanceS = now;
                m_hasAliveCounter = true;
            }
            if (state.robotTimeS >= 0.0)
            {
                UpdateClockOffsetLocked(state.robotTimeS, now);
            }
            m_state = state;

            using RS = BananaSimStreamState::RecordingState;
            if (state.recordingState == RS::Recording && state.recordingId != 0)
            {
                if (m_hasLiveRecording && m_liveRecordingId != state.recordingId)
                {
                    // Previous test ended without a READY we saw.
                    FinalizeLiveRecordingLocked("robot", finished);
                }
                if (!m_hasLiveRecording)
                {
                    m_liveRecording = Recording::Recording{};
                    m_liveRecording.schema = m_schema;
                    m_liveRecording.label = state.recordingLabel;
                    m_liveRecording.source = "calibration";
                    m_liveRecording.active = state.activeMechanisms;
                    m_liveRecording.recordedAtUtc = UtcNowIso();
                    m_liveRecording.events = state.events;
                    if (m_hasClockOffset)
                    {
                        m_liveRecording.clockOffsetS = m_clockOffsetS;
                    }
                    m_liveRecordingId = state.recordingId;
                    m_hasLiveRecording = true;
                    started.push_back(m_liveRecording);
                }
                else
                {
                    // Label/active are set in TestInit and may land after the
                    // first RECORDING state; keep the freshest copy.
                    if (!state.recordingLabel.empty())
                    {
                        m_liveRecording.label = state.recordingLabel;
                    }
                    if (!state.activeMechanisms.empty())
                    {
                        m_liveRecording.active = state.activeMechanisms;
                    }
                    if (!state.events.empty())
                    {
                        m_liveRecording.events = state.events;
                    }
                }
            }
            else if (state.recordingState == RS::Ready && m_hasLiveRecording &&
                     m_liveRecordingId == state.recordingId)
            {
                if (!state.recordingLabel.empty())
                {
                    m_liveRecording.label = state.recordingLabel;
                }
                if (!state.activeMechanisms.empty())
                {
                    m_liveRecording.active = state.activeMechanisms;
                }
                FinalizeLiveRecordingLocked("robot", finished);
            }
            else if (state.recordingState == RS::Idle && m_hasLiveRecording)
            {
                FinalizeLiveRecordingLocked("robot", finished);
            }
        }
        FireCallbacks(started, finished);
    }

    void BananaSimStreamClient::InjectFramesRaw(const uint8_t* data, size_t size)
    {
        HandleFramesRaw(data, size, false);
    }

    void BananaSimStreamClient::InjectBackfillRaw(const uint8_t* data, size_t size)
    {
        HandleFramesRaw(data, size, true);
    }

    void BananaSimStreamClient::HandleFramesRaw(const uint8_t* data, size_t size, bool /*isBackfill*/)
    {
        if (!data || size == 0) return;
        Recording::RecordingSchema schema;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!m_hasSchema)
            {
                ++m_rejectedFrameBatches;
                SetLastErrorLocked("Frames received before any schema; dropped.");
                return;
            }
            schema = m_schema;
        }
        std::vector<Recording::Frame> frames;
        std::string err;
        if (!DecodeFrameBatch(schema, data, size, frames, &err))
        {
            // Schema-hash mismatch (stale retained schema / other boot) or a
            // malformed batch: reject the whole batch, never partially apply.
            std::lock_guard<std::mutex> lock(m_mutex);
            ++m_rejectedFrameBatches;
            SetLastErrorLocked("Frame batch rejected: " + err);
            return;
        }
        const double now = NowS();
        std::lock_guard<std::mutex> lock(m_mutex);
        for (const auto& frame : frames)
        {
            UpdateClockOffsetLocked(frame.fpgaTimeS, now);
            m_drainQueue.push_back(frame);
            if (frame.recordingId != 0)
            {
                if (m_hasLiveRecording && frame.recordingId == m_liveRecordingId)
                {
                    MergeFrame(m_liveRecording, frame);
                }
                else if (m_hasLastFinished && frame.recordingId == m_lastFinishedId)
                {
                    // Backfill landing after READY merges into the retained
                    // copy the bundle download will return.
                    MergeFrame(m_lastFinished, frame);
                    SortFrames(m_lastFinished.frames);
                    m_lastFinished.gaps = ComputeGaps(
                        m_lastFinished.frames, false, 0, 0);
                }
            }
        }
        if (m_hasLiveRecording)
        {
            SortFrames(m_liveRecording.frames);
        }
    }

    void BananaSimStreamClient::InjectTransferMetaJson(const std::string& metaJson)
    {
        BundleTransferMeta meta;
        std::string err;
        if (!BundleMetaFromJsonString(metaJson, meta, &err))
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            SetLastErrorLocked("Transfer meta rejected: " + err);
            return;
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        m_pendingMeta = meta;
        m_hasPendingMeta = true;
        if (m_bundleStatus == BundleDownloadStatus::WaitingMeta ||
            m_bundleStatus == BundleDownloadStatus::Receiving)
        {
            if (meta.recordingId == 0 || meta.recordingId == m_bundleRecordingId)
            {
                const bool sameBundle = m_reassembler.HasMeta() &&
                                        m_reassembler.GetMeta().bundleSeq == meta.bundleSeq &&
                                        m_reassembler.GetMeta().sha256 == meta.sha256;
                if (!sameBundle)
                {
                    m_reassembler.Reset(meta);
                }
                m_bundleStatus = m_reassembler.IsComplete()
                                     ? BundleDownloadStatus::Complete
                                     : BundleDownloadStatus::Receiving;
            }
        }
    }

    void BananaSimStreamClient::InjectTransferChunkRaw(const uint8_t* data, size_t size)
    {
        ChunkFrame frame;
        std::string err;
        if (!DecodeChunkFrame(data, size, frame, &err))
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            SetLastErrorLocked("Transfer chunk rejected: " + err);
            return;
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_bundleStatus != BundleDownloadStatus::Receiving &&
            m_bundleStatus != BundleDownloadStatus::WaitingMeta)
        {
            return; // Unsolicited chunk; nothing is downloading.
        }
        if (!m_reassembler.HasMeta())
        {
            return; // Meta has not landed yet; whole-bundle retry recovers.
        }
        if (m_reassembler.AcceptChunk(frame, &err) && m_reassembler.IsComplete())
        {
            m_bundleStatus = BundleDownloadStatus::Complete;
        }
    }

    bool BananaSimStreamClient::HasSchema() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_hasSchema;
    }

    Recording::RecordingSchema BananaSimStreamClient::GetSchema() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_schema;
    }

    BananaSimStreamState BananaSimStreamClient::GetState() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_state;
    }

    bool BananaSimStreamClient::IsRobotAlive() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_hasAliveCounter && (NowS() - m_lastAliveAdvanceS) <= 0.5;
    }

    bool BananaSimStreamClient::IsFmsEnabled() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_state.hasState && m_state.fmsEnabled;
    }

    bool BananaSimStreamClient::HasClockOffset() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_hasClockOffset;
    }

    double BananaSimStreamClient::GetClockOffsetS() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_clockOffsetS;
    }

    std::string BananaSimStreamClient::GetLastError() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_lastError;
    }

    uint64_t BananaSimStreamClient::GetRejectedFrameBatchCount() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_rejectedFrameBatches;
    }

    std::vector<Recording::Frame> BananaSimStreamClient::DrainFrames()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        std::vector<Recording::Frame> out;
        out.swap(m_drainQueue);
        return out;
    }

    bool BananaSimStreamClient::HasLiveRecording() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_hasLiveRecording;
    }

    bool BananaSimStreamClient::GetLiveRecording(Recording::Recording& out) const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_hasLiveRecording)
        {
            out = m_liveRecording;
            return true;
        }
        if (m_hasLastFinished)
        {
            out = m_lastFinished;
            return true;
        }
        return false;
    }

    std::vector<Recording::GapSpan> BananaSimStreamClient::GetCurrentGaps() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_hasLiveRecording)
        {
            const bool hasBounds = m_state.hasState &&
                                   (m_state.firstSeq != 0 || m_state.lastSeq != 0);
            return ComputeGaps(m_liveRecording.frames, hasBounds,
                               m_state.firstSeq, m_state.lastSeq);
        }
        if (m_hasLastFinished)
        {
            return m_lastFinished.gaps;
        }
        return {};
    }

    bool BananaSimStreamClient::SendRequestJson(const std::string& json, std::string* outError)
    {
        if (!m_transport)
        {
            if (outError) *outError = "Not connected to a robot.";
            return false;
        }
        if (!m_transport->PublishRequest(json))
        {
            if (outError) *outError = "Failed to publish /BananaSim/Request.";
            return false;
        }
        return true;
    }

    bool BananaSimStreamClient::RequestBackfill(
        const std::vector<std::pair<uint32_t, uint32_t>>& ranges,
        uint32_t recordingId,
        std::string* outError)
    {
        if (ranges.empty())
        {
            return true; // Nothing missing; sending nothing is correct.
        }
        uint64_t reqId = 0;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_state.hasState && m_state.fmsEnabled)
            {
                if (outError)
                {
                    *outError = "FMS-enabled: backfill requests are not sent at an event.";
                }
                return false;
            }
            reqId = m_nextReqId++;
        }
        nlohmann::json j;
        j["reqId"] = reqId;
        j["type"] = "BACKFILL";
        j["recordingId"] = recordingId;
        j["ranges"] = nlohmann::json::array();
        for (const auto& [from, to] : ranges)
        {
            j["ranges"].push_back({{"fromSeq", from}, {"toSeq", to}});
        }
        // Top-level first range too, for robots that read the flat shape.
        j["fromSeq"] = ranges.front().first;
        j["toSeq"] = ranges.front().second;
        return SendRequestJson(j.dump(), outError);
    }

    bool BananaSimStreamClient::RequestRollingBackfill(
        const std::vector<std::pair<uint32_t, uint32_t>>& ranges,
        std::string* outError)
    {
        if (ranges.empty())
        {
            return true;
        }
        uint64_t reqId = 0;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_state.hasState && m_state.fmsEnabled)
            {
                if (outError)
                {
                    *outError = "FMS-enabled: backfill requests are not sent at an event.";
                }
                return false;
            }
            reqId = m_nextReqId++;
        }
        nlohmann::json j;
        j["reqId"] = reqId;
        j["type"] = "BACKFILL_ROLLING";
        j["recordingId"] = 0;
        j["ranges"] = nlohmann::json::array();
        for (const auto& [from, to] : ranges)
        {
            j["ranges"].push_back({{"fromSeq", from}, {"toSeq", to}});
        }
        return SendRequestJson(j.dump(), outError);
    }

    bool BananaSimStreamClient::StartBundleDownload(
        uint32_t recordingId, std::string* outError)
    {
        uint64_t reqId = 0;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_state.hasState && m_state.fmsEnabled)
            {
                if (outError)
                {
                    *outError = "FMS-enabled: bundle requests are not sent at an event.";
                }
                return false;
            }
            reqId = m_nextReqId++;
            const bool sameDownload =
                (m_bundleStatus == BundleDownloadStatus::WaitingMeta ||
                 m_bundleStatus == BundleDownloadStatus::Receiving) &&
                m_bundleRecordingId == recordingId;
            if (!sameDownload)
            {
                m_reassembler.Clear();
                m_bundleRecordingId = recordingId;
                // Retained Meta may have arrived before the request.
                if (m_hasPendingMeta &&
                    (m_pendingMeta.recordingId == 0 ||
                     m_pendingMeta.recordingId == recordingId))
                {
                    m_reassembler.Reset(m_pendingMeta);
                    m_bundleStatus = BundleDownloadStatus::Receiving;
                }
                else
                {
                    m_bundleStatus = BundleDownloadStatus::WaitingMeta;
                }
            }
            // Same-download re-call = whole-bundle retry for missing chunks;
            // the reassembler keeps chunks it already has.
        }
        nlohmann::json j;
        j["reqId"] = reqId;
        j["type"] = "REQUEST_BUNDLE";
        j["recordingId"] = recordingId;
        if (!SendRequestJson(j.dump(), outError))
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_bundleStatus = BundleDownloadStatus::Failed;
            return false;
        }
        return true;
    }

    BananaSimStreamClient::BundleDownloadStatus
    BananaSimStreamClient::GetBundleDownloadStatus() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_bundleStatus;
    }

    uint32_t BananaSimStreamClient::GetBundleChunksReceived() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_reassembler.GetReceivedChunkCount();
    }

    uint32_t BananaSimStreamClient::GetBundleChunksTotal() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_reassembler.HasMeta() ? m_reassembler.GetMeta().numChunks : 0;
    }

    bool BananaSimStreamClient::TakeDownloadedBundle(
        Recording::Recording& out, std::string* outError)
    {
        std::string payload;
        BundleTransferMeta meta;
        Recording::Recording base;
        bool haveBase = false;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_hasLastFinished && m_lastFinishedId == m_bundleRecordingId)
            {
                base = m_lastFinished;
                haveBase = true;
            }
            else if (m_hasLiveRecording && m_liveRecordingId == m_bundleRecordingId)
            {
                base = m_liveRecording;
                haveBase = true;
            }
            if (m_bundleStatus != BundleDownloadStatus::Complete)
            {
                if (outError)
                {
                    *outError = "Bundle download is not complete; returning the "
                                "live copy unverified.";
                }
                if (haveBase)
                {
                    SortFrames(base.frames);
                    base.bundleVerified = false;
                    out = std::move(base);
                }
                return false;
            }
            std::string verifyErr;
            if (!m_reassembler.VerifyAndAssemble(payload, &verifyErr))
            {
                if (outError) *outError = verifyErr;
                m_bundleStatus = BundleDownloadStatus::Failed;
                if (haveBase)
                {
                    SortFrames(base.frames);
                    base.bundleVerified = false;
                    out = std::move(base);
                }
                return false;
            }
            meta = m_reassembler.GetMeta();
        }

        Recording::RecordingSchema schema;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            schema = m_schema;
        }
        std::vector<Recording::Frame> bundleFrames;
        std::vector<Recording::EventMarker> bundleEvents;
        std::string parseErr;
        if (!ParseBundlePayload(payload, schema, bundleFrames, bundleEvents, &parseErr))
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_bundleStatus = BundleDownloadStatus::Failed;
            SetLastErrorLocked(parseErr);
            if (outError) *outError = parseErr;
            if (haveBase)
            {
                SortFrames(base.frames);
                base.bundleVerified = false;
                out = std::move(base);
            }
            return false;
        }

        if (!haveBase)
        {
            base = Recording::Recording{};
            base.schema = schema;
            base.source = "calibration";
            base.recordedAtUtc = UtcNowIso();
        }
        // Bundle wins on mismatch. When the bundle demonstrably covers the
        // whole recording (frame count matches the meta sample count), it
        // replaces the live copy outright; otherwise merge by seq.
        if (meta.sampleCount != 0 && bundleFrames.size() == meta.sampleCount)
        {
            base.frames = bundleFrames;
        }
        else
        {
            for (const auto& frame : bundleFrames)
            {
                MergeFrame(base, frame);
            }
        }
        if (!bundleEvents.empty())
        {
            base.events = bundleEvents;
        }
        SortFrames(base.frames);
        base.gaps = ComputeGaps(base.frames, false, 0, 0);
        base.bundleVerified = true;
        base.finalizedBy = "bundle";
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_hasClockOffset)
            {
                base.clockOffsetS = m_clockOffsetS;
            }
            if (meta.truncated)
            {
                SetLastErrorLocked(
                    "Bundle verified but truncated: the robot ring buffer had "
                    "evicted some frames; remaining gaps stay marked dropped.");
            }
            m_lastFinished = base;
            m_hasLastFinished = true;
            m_lastFinishedId = m_bundleRecordingId;
            m_bundleStatus = BundleDownloadStatus::Idle;
            m_reassembler.Clear();
        }
        out = base;

        // ACK only after verification passes, and not while FMS-enabled
        // (the robot simply keeps the bundle available; nothing is lost).
        if (!IsFmsEnabled())
        {
            uint64_t reqId = 0;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                reqId = m_nextReqId++;
            }
            nlohmann::json ack;
            ack["reqId"] = reqId;
            ack["type"] = "BUNDLE_ACK";
            ack["recordingId"] = meta.recordingId != 0 ? meta.recordingId
                                                       : m_bundleRecordingId;
            ack["bundleId"] = meta.bundleId;
            ack["sha256"] = meta.sha256;
            ack["sampleCount"] = meta.sampleCount;
            std::string ackErr;
            SendRequestJson(ack.dump(), &ackErr); // best effort
        }
        return true;
    }

    bool BananaSimStreamClient::DownloadBundleBlocking(
        uint32_t recordingId,
        int timeoutMs,
        int maxRetries,
        Recording::Recording& out,
        std::string* outError)
    {
        if (!StartBundleDownload(recordingId, outError))
        {
            // FMS gate or not connected: still hand back the live copy.
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_hasLastFinished && m_lastFinishedId == recordingId)
            {
                out = m_lastFinished;
                out.bundleVerified = false;
            }
            else if (m_hasLiveRecording && m_liveRecordingId == recordingId)
            {
                out = m_liveRecording;
                out.bundleVerified = false;
            }
            return false;
        }
        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        int retries = 0;
        auto lastProgress = std::chrono::steady_clock::now();
        uint32_t lastReceived = GetBundleChunksReceived();
        while (std::chrono::steady_clock::now() < deadline)
        {
            Poll();
            if (m_pollHook) m_pollHook();
            if (GetBundleDownloadStatus() == BundleDownloadStatus::Complete)
            {
                return TakeDownloadedBundle(out, outError);
            }
            const uint32_t received = GetBundleChunksReceived();
            if (received != lastReceived)
            {
                lastReceived = received;
                lastProgress = std::chrono::steady_clock::now();
            }
            else if (std::chrono::duration_cast<std::chrono::milliseconds>(
                         std::chrono::steady_clock::now() - lastProgress)
                             .count() >= 400 &&
                     retries < maxRetries)
            {
                ++retries;
                lastProgress = std::chrono::steady_clock::now();
                std::string retryErr;
                if (!StartBundleDownload(recordingId, &retryErr))
                {
                    if (outError) *outError = retryErr;
                    break;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        if (outError && outError->empty())
        {
            *outError = "Bundle download timed out; returning the live copy unverified.";
        }
        return TakeDownloadedBundle(out, outError);
    }
}
