/**
 * @file NT4CalibrationBridge.h
 * @brief WPILib NT4 server host and client bridge for RobotCalibrationSupervisor and CalibrationConfigurator.
 */

#pragma once

#include "Calibration/RobotCalibrationSupervisor.h"

#include <networktables/NetworkTableInstance.h>
#include <networktables/RawTopic.h>
#include <networktables/StringTopic.h>

#include <cstdint>
#include <deque>
#include <map>
#include <string>
#include <vector>

namespace FRCBananaSim::Calibration
{
    /**
     * @class RobotNT4CalibrationHost
     * @brief Wraps RobotCalibrationSupervisor over NT4 topics (/BananaCal/*).
     */
    class RobotNT4CalibrationHost
    {
    public:
        explicit RobotNT4CalibrationHost(RobotCalibrationSupervisor& supervisor);
        ~RobotNT4CalibrationHost();

        RobotNT4CalibrationHost(const RobotNT4CalibrationHost&) = delete;
        RobotNT4CalibrationHost& operator=(const RobotNT4CalibrationHost&) = delete;

        bool StartServer(const std::string& listenAddress = "", unsigned int port4 = nt::NetworkTableInstance::kDefaultPort4);
        void AttachInstance(nt::NetworkTableInstance existingInstance);
        void Stop();

        CalibrationCommandOutput PollAndStep(double nowS, const CalibrationHardwareState& hw);
        void PublishStatusNow(double nowS);
        bool IsServerRunning() const { return m_running; }

    private:
        void InitPubSub();

        RobotCalibrationSupervisor& m_supervisor;
        nt::NetworkTableInstance m_inst;
        bool m_ownsInstance = false;
        bool m_running = false;

        nt::StringPublisher m_protoVerPub;
        nt::StringPublisher m_statusPub;
        nt::StringPublisher m_responsePub;
        nt::StringPublisher m_telemetryPub;
        nt::StringPublisher m_transferMetaPub;
        nt::RawPublisher m_transferChunkPub;

        nt::StringSubscriber m_commandSub;
        nt::StringSubscriber m_heartbeatSub;
        NT_Listener m_connListener = 0;

        double m_lastStatusPubS = -1e9;
        SupervisorState m_lastPubState = SupervisorState::Idle;
    };

    /**
     * @class CalibrationNT4Client
     * @brief Desktop/tool NT4 client speaking the /BananaCal protocol with reliable retry chunk transfer and BUNDLE_ACK.
     */
    class CalibrationNT4Client
    {
    public:
        explicit CalibrationNT4Client(std::string clientId = "CalibrationConfigurator");
        ~CalibrationNT4Client();

        CalibrationNT4Client(const CalibrationNT4Client&) = delete;
        CalibrationNT4Client& operator=(const CalibrationNT4Client&) = delete;

        void ConnectToHost(const std::string& host, unsigned int port4 = nt::NetworkTableInstance::kDefaultPort4);
        void ConnectToTeam(unsigned int teamNumber, unsigned int port4 = nt::NetworkTableInstance::kDefaultPort4);
        void Disconnect();

        bool IsConnected() const;
        void Poll();

        uint64_t SendCommand(
            const std::string& type,
            const std::string& actionId = "",
            const std::string& argsJson = "{}",
            const std::string& bundleId = "",
            const std::vector<uint32_t>& chunkIndices = {},
            const std::string& sha256 = "",
            uint64_t sampleCount = 0);

        void SendHeartbeat();

        bool WaitForResponse(uint64_t cmdId, int timeoutMs, ProtocolResponse& outResp);

        bool RequestActionsBlocking(int timeoutMs, std::vector<CalibrationActionSpec>& outActions, std::string* outError = nullptr);
        bool RunPreflightBlocking(
            const std::string& actionId,
            const std::string& argsJson,
            int timeoutMs,
            PreflightReport& outReport,
            std::string* outError = nullptr);
        bool StartActionBlocking(
            const std::string& actionId,
            const std::string& argsJson,
            int timeoutMs,
            std::string* outError = nullptr);
        bool AbortActionBlocking(int timeoutMs, std::string* outError = nullptr);

        /**
         * @brief Downloads the latest bundle using chunked NT4 frames, retries missing chunks,
         *        verifies SHA-256 + sample count, and sends BUNDLE_ACK only after verification passes.
         */
        bool DownloadBundleWithRetriesBlocking(
            int timeoutMs,
            int maxRetries,
            CalibrationLogBundle& outBundle,
            std::string* outError = nullptr);

        void NewSession();
        const std::string& GetClientId() const { return m_clientId; }
        const std::string& GetSessionId() const { return m_sessionId; }
        const std::string& GetServerProtocolVersion() const { return m_serverProtoVer; }
        const SupervisorStatus& GetLatestStatus() const { return m_latestStatus; }
        bool HasStatus() const { return m_hasStatus; }
        const std::string& GetLimelightReportJson() const { return m_limelightReportJson; }

        void DrainLiveSamples(std::vector<CalibrationLogSample>& outSamples);
        uint32_t GetDownloadTotalChunks() const { return m_reassembler.GetMeta().numChunks; }
        uint32_t GetDownloadReceivedChunks() const { return m_reassembler.GetReceivedChunkCount(); }

        /**
         * @brief Test hook allowing deterministic simulation of dropped/reordered chunk indices on receive.
         */
        void InjectReceiveChunkDropOnce(uint32_t chunkIndex);

    private:
        void InitPubSub();

        std::string m_clientId;
        std::string m_sessionId;
        uint64_t m_nextCmdId = 1;
        uint64_t m_nextHeartbeatSeq = 1;

        nt::NetworkTableInstance m_inst;
        bool m_active = false;

        nt::StringPublisher m_commandPub;
        nt::StringPublisher m_heartbeatPub;

        nt::StringSubscriber m_protoVerSub;
        nt::StringSubscriber m_statusSub;
        nt::StringSubscriber m_responseSub;
        nt::StringSubscriber m_telemetrySub;
        nt::StringSubscriber m_transferMetaSub;
        nt::RawSubscriber m_transferChunkSub;
        nt::StringSubscriber m_limelightReportSub;

        std::string m_serverProtoVer;
        std::string m_limelightReportJson;
        SupervisorStatus m_latestStatus{};
        bool m_hasStatus = false;

        std::map<uint64_t, ProtocolResponse> m_responses;
        std::deque<CalibrationLogSample> m_liveSamples;
        BundleTransferMeta m_latestMeta{};
        bool m_hasMeta = false;
        ChunkReassembler m_reassembler;
        std::vector<uint32_t> m_dropChunkOnceQueue;
    };
}
