/**
 * @file BananaSimStreamClient.h
 * @brief Desktop client for the /BananaSim v3 recorder stream (BananaSimRecorder P1).
 *
 * Passive listener: subscribes Schema/State/Frames/Backfill/Transfer and
 * publishes only Request (BACKFILL / REQUEST_BUNDLE / BUNDLE_ACK). It never
 * commands the robot, and it never sends backfill/bundle requests while the
 * robot reports FMS-enabled (the robot ignores them then anyway; not sending
 * keeps event bandwidth at zero for transfers).
 *
 * Threading: Poll() (and Connect/Disconnect) run on the caller's thread and
 * are the only places NT objects are touched. DrainFrames() and the const
 * accessors are thread-safe. Recording callbacks fire from Poll()/Disconnect()
 * on the caller's thread, never while holding the internal mutex.
 *
 * Transport seam: all inbound payloads enter through the Inject* methods and
 * outbound requests leave through ITransport. The NT4 transport is a thin
 * adapter over those; tests drive the same core with a fake transport because
 * the vendored ntcore is a Windows .lib and cannot link on Linux.
 */

#pragma once

#include "Calibration/ChunkTransfer.h"
#include "Recording/RecordingTypes.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace FRCBananaSim::Calibration
{
    inline constexpr const char* BANANASIM_PROTOCOL_VERSION = "3.0.0";
    inline constexpr const char* TOPIC_BANANASIM_PROTOCOL_VERSION = "/BananaSim/ProtocolVersion";
    inline constexpr const char* TOPIC_BANANASIM_SCHEMA = "/BananaSim/Schema";
    inline constexpr const char* TOPIC_BANANASIM_FRAMES = "/BananaSim/Frames";
    inline constexpr const char* TOPIC_BANANASIM_STATE = "/BananaSim/State";
    inline constexpr const char* TOPIC_BANANASIM_REQUEST = "/BananaSim/Request";
    inline constexpr const char* TOPIC_BANANASIM_BACKFILL = "/BananaSim/Backfill";
    inline constexpr const char* TOPIC_BANANASIM_TRANSFER_META = "/BananaSim/Transfer/Meta";
    inline constexpr const char* TOPIC_BANANASIM_TRANSFER_CHUNK = "/BananaSim/Transfer/Chunk";

    /** @brief Parsed /BananaSim/State (retained JSON, on change + 2 Hz). */
    struct BananaSimStreamState
    {
        enum class RecordingState
        {
            Idle = 0,
            Recording,
            Ready
        };

        bool hasState = false;
        uint64_t aliveCounter = 0;
        std::string mode;        ///< e.g. "disabled" / "test" / "auto" / "teleop" (robot's spelling)
        bool enabled = false;
        double robotTimeS = -1.0; ///< Robot FPGA time when State was built, -1 if not published.

        bool fmsConnected = false;
        bool fmsEnabled = false;  ///< FMS connected AND robot enabled (or explicit fms.enabled from robot).
        std::string fmsEvent;
        std::string fmsMatchType;
        int fmsMatchNumber = 0;
        std::string fmsAlliance;

        RecordingState recordingState = RecordingState::Idle;
        uint32_t recordingId = 0;
        std::string recordingLabel;
        std::vector<std::string> activeMechanisms;
        uint32_t firstSeq = 0;
        uint32_t lastSeq = 0;
        bool bundleAvailable = false;
        bool bundleAcked = false;
        uint32_t bufferFirstSeq = 0;
        std::vector<std::string> softLimitFlags;
        std::vector<Recording::EventMarker> events;
    };

    class BananaSimStreamClient
    {
    public:
        /** @brief Outbound request channel. NT4 in production, fake in tests. */
        struct ITransport
        {
            virtual ~ITransport() = default;
            virtual bool PublishRequest(const std::string& requestJson) = 0;
            virtual bool IsConnected() const = 0;
            /** @brief Drain inbound NT queues into the client (NT4 only; fake is a no-op). */
            virtual void Pump(BananaSimStreamClient& /*client*/) {}
            virtual void Close() {}
        };

        using RecordingStartedFn = std::function<void(const Recording::Recording&)>;
        using RecordingFinishedFn = std::function<void(const Recording::Recording&)>;

        enum class BundleDownloadStatus
        {
            Idle = 0,
            WaitingMeta,  ///< REQUEST_BUNDLE sent, no matching Meta yet.
            Receiving,    ///< Meta known, chunks still missing.
            Complete,     ///< All chunks in; call TakeDownloadedBundle to verify.
            Failed
        };

        explicit BananaSimStreamClient(std::string clientId = "CalibrationConfigurator");
        ~BananaSimStreamClient();

        BananaSimStreamClient(const BananaSimStreamClient&) = delete;
        BananaSimStreamClient& operator=(const BananaSimStreamClient&) = delete;

        void SetCallbacks(RecordingStartedFn onStarted, RecordingFinishedFn onFinished);

        // ---- connection (NT4) ----
        void ConnectToHost(const std::string& host, unsigned int port4 = 5810);
        void ConnectToTeam(unsigned int teamNumber, unsigned int port4 = 5810);
        void Disconnect();
        bool IsConnected() const;

        /** @brief Drain NT queues, advance lifecycle (alive/crash finalize). Call every UI tick. */
        void Poll();

        // ---- transport seam (tests; Poll() uses the same entry points) ----
        void AttachTransport(std::unique_ptr<ITransport> transport);
        void InjectProtocolVersion(const std::string& version);
        void InjectSchemaJson(const std::string& schemaJson);
        void InjectStateJson(const std::string& stateJson);
        void InjectFramesRaw(const uint8_t* data, size_t size);
        void InjectBackfillRaw(const uint8_t* data, size_t size);
        void InjectTransferMetaJson(const std::string& metaJson);
        void InjectTransferChunkRaw(const uint8_t* data, size_t size);
        /** @brief Override the desktop steady clock (seconds). Tests only. */
        void SetNowFnForTest(std::function<double()> nowFn);
        /** @brief Called inside blocking waits so tests can pump a fake robot. */
        void SetPollHookForTest(std::function<void()> hook);

        // ---- observed robot state ----
        const std::string& GetProtocolVersion() const { return m_protocolVersion; }
        bool HasSchema() const;
        Recording::RecordingSchema GetSchema() const;
        BananaSimStreamState GetState() const;
        /** @brief aliveCounter advanced within the last 0.5 s. */
        bool IsRobotAlive() const;
        bool IsFmsEnabled() const;
        /** @brief Estimated desktop-steady minus robot-FPGA offset (seconds),
         *  matching Recording::clockOffsetS.
         *  An estimate from State/frame arrival, never a measurement. */
        bool HasClockOffset() const;
        double GetClockOffsetS() const;
        std::string GetLastError() const;
        uint64_t GetRejectedFrameBatchCount() const;

        // ---- frames / live recording ----
        /** @brief Thread-safe: frames received since the last drain (live + backfill). */
        std::vector<Recording::Frame> DrainFrames();
        bool HasLiveRecording() const;
        /** @brief Snapshot of the in-progress (or just-finished, pre-bundle) recording. */
        bool GetLiveRecording(Recording::Recording& out) const;
        /** @brief Missing seq spans inside the live/last recording, as currently known. */
        std::vector<Recording::GapSpan> GetCurrentGaps() const;

        // ---- requests (all FMS-gated) ----
        /**
         * @brief Ask the robot to re-send frame ranges from its ring buffer.
         * @return false without sending anything while FMS-enabled.
         */
        bool RequestBackfill(
            const std::vector<std::pair<uint32_t, uint32_t>>& ranges,
            uint32_t recordingId,
            std::string* outError = nullptr);

        /// MatchRecorder short-gap recovery: asks the robot for frames from
        /// its rolling ring buffer by seq (any recordingId, including 0).
        /// The robot only serves its newest 1000 seqs, rate-limited, and
        /// never while FMS-enabled. Returned frames arrive via DrainFrames().
        bool RequestRollingBackfill(
            const std::vector<std::pair<uint32_t, uint32_t>>& ranges,
            std::string* outError = nullptr);

        /**
         * @brief Start a final-bundle download for a recording (non-blocking;
         *        progress arrives via Poll()). Re-calling while Receiving
         *        re-requests the whole bundle, which is how missing chunks
         *        are recovered (the reassembler keeps what it already has).
         * @return false without sending anything while FMS-enabled.
         */
        bool StartBundleDownload(uint32_t recordingId, std::string* outError = nullptr);
        BundleDownloadStatus GetBundleDownloadStatus() const;
        uint32_t GetBundleChunksReceived() const;
        uint32_t GetBundleChunksTotal() const;
        /**
         * @brief Verify SHA-256, merge bundle frames over the live copy
         *        (bundle wins on mismatch), send BUNDLE_ACK, and return the
         *        finalized recording with bundleVerified=true.
         *        On any failure the live copy is returned unverified with the
         *        reason in outError; a bundle is never marked verified on a
         *        guess.
         */
        bool TakeDownloadedBundle(Recording::Recording& out, std::string* outError = nullptr);

        /**
         * @brief Blocking convenience wrapper (Poll loop + whole-bundle
         *        retries) for headless callers. The configurator uses the
         *        non-blocking state machine so its UI stays live.
         */
        bool DownloadBundleBlocking(
            uint32_t recordingId,
            int timeoutMs,
            int maxRetries,
            Recording::Recording& out,
            std::string* outError = nullptr);

    private:
        double NowS() const;
        bool SendRequestJson(const std::string& json, std::string* outError);
        void HandleFramesRaw(const uint8_t* data, size_t size, bool isBackfill);
        void FinalizeLiveRecordingLocked(
            const std::string& finalizedBy,
            std::vector<Recording::Recording>& finishedToFire);
        void FireCallbacks(
            const std::vector<Recording::Recording>& started,
            const std::vector<Recording::Recording>& finished);
        void UpdateClockOffsetLocked(double robotTimeS, double arrivalDesktopS);
        void SetLastErrorLocked(std::string error);

        std::string m_clientId;
        std::unique_ptr<ITransport> m_transport;
        std::function<double()> m_nowFn;
        std::function<void()> m_pollHook;

        mutable std::mutex m_mutex;
        RecordingStartedFn m_onStarted;
        RecordingFinishedFn m_onFinished;

        std::string m_protocolVersion;
        bool m_hasSchema = false;
        Recording::RecordingSchema m_schema{};
        BananaSimStreamState m_state{};
        std::string m_lastError;
        uint64_t m_rejectedFrameBatches = 0;
        uint64_t m_nextReqId = 1;

        double m_lastAliveAdvanceS = -1e18;
        uint64_t m_lastAliveCounter = 0;
        bool m_hasAliveCounter = false;
        bool m_hasClockOffset = false;
        double m_clockOffsetS = 0.0;

        std::vector<Recording::Frame> m_drainQueue;
        bool m_hasLiveRecording = false;
        uint32_t m_liveRecordingId = 0;
        Recording::Recording m_liveRecording{};
        // Most recent finished recording, retained so backfill/bundle frames
        // arriving after READY still merge into the copy DownloadBundle returns.
        bool m_hasLastFinished = false;
        uint32_t m_lastFinishedId = 0;
        Recording::Recording m_lastFinished{};

        BundleDownloadStatus m_bundleStatus = BundleDownloadStatus::Idle;
        uint32_t m_bundleRecordingId = 0;
        ChunkReassembler m_reassembler;
        // Retained Transfer/Meta can arrive before a download is requested.
        bool m_hasPendingMeta = false;
        BundleTransferMeta m_pendingMeta{};
    };
}
