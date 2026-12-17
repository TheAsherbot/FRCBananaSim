#include "Calibration/NT4CalibrationBridge.h"

#include <algorithm>
#include <chrono>
#include <thread>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        nt::PubSubOptions StreamOptions(unsigned int depth = 256)
        {
            nt::PubSubOptions opts;
            opts.pollStorage = depth;
            opts.periodic = 0.005;
            opts.sendAll = true;
            opts.keepDuplicates = true;
            return opts;
        }
    } // namespace

    RobotNT4CalibrationHost::RobotNT4CalibrationHost(RobotCalibrationSupervisor& supervisor)
        : m_supervisor(supervisor)
    {
    }

    RobotNT4CalibrationHost::~RobotNT4CalibrationHost()
    {
        Stop();
    }

    bool RobotNT4CalibrationHost::StartServer(const std::string& listenAddress, unsigned int port4)
    {
        Stop();
        m_inst = nt::NetworkTableInstance::Create();
        m_ownsInstance = true;
        m_inst.StartServer("", listenAddress.c_str(), 0, port4);
        InitPubSub();
        m_running = true;
        PublishStatusNow(0.0);
        return true;
    }

    void RobotNT4CalibrationHost::AttachInstance(nt::NetworkTableInstance existingInstance)
    {
        Stop();
        m_inst = existingInstance;
        m_ownsInstance = false;
        InitPubSub();
        m_running = true;
        PublishStatusNow(0.0);
    }

    void RobotNT4CalibrationHost::Stop()
    {
        if (!m_running)
        {
            return;
        }
        m_running = false;
        if (m_connListener != 0 && m_inst)
        {
            nt::RemoveListener(m_connListener);
            m_connListener = 0;
        }
        m_protoVerPub = {};
        m_statusPub = {};
        m_responsePub = {};
        m_telemetryPub = {};
        m_transferMetaPub = {};
        m_transferChunkPub = {};
        m_commandSub = {};
        m_heartbeatSub = {};

        if (m_ownsInstance && m_inst)
        {
            m_inst.StopServer();
            nt::NetworkTableInstance::Destroy(m_inst);
            m_inst = {};
        }
        m_ownsInstance = false;
    }

    void RobotNT4CalibrationHost::InitPubSub()
    {
        const auto streamOpts = StreamOptions(256);

        auto protoTopic = m_inst.GetStringTopic(TOPIC_CAL_PROTOCOL_VERSION);
        m_protoVerPub = protoTopic.Publish();
        protoTopic.SetRetained(true);
        m_protoVerPub.Set(CAL_PROTOCOL_VERSION);

        auto statusTopic = m_inst.GetStringTopic(TOPIC_CAL_STATUS);
        m_statusPub = statusTopic.Publish(StreamOptions(32));
        statusTopic.SetRetained(true);

        m_responsePub = m_inst.GetStringTopic(TOPIC_CAL_RESPONSE).Publish(StreamOptions(128));
        m_telemetryPub = m_inst.GetStringTopic(TOPIC_CAL_TELEMETRY_SAMPLE).Publish(StreamOptions(256));

        auto metaTopic = m_inst.GetStringTopic(TOPIC_CAL_TRANSFER_META);
        m_transferMetaPub = metaTopic.Publish(StreamOptions(32));
        metaTopic.SetRetained(true);

        m_transferChunkPub = m_inst.GetRawTopic(TOPIC_CAL_TRANSFER_CHUNK).Publish("raw", StreamOptions(512));

        m_commandSub = m_inst.GetStringTopic(TOPIC_CAL_COMMAND).Subscribe("", streamOpts);
        m_heartbeatSub = m_inst.GetStringTopic(TOPIC_CAL_HEARTBEAT).Subscribe("", streamOpts);

        m_connListener = m_inst.AddConnectionListener(false, [this](const nt::Event& ev) {
            if (ev.Is(nt::EventFlags::kDisconnected))
            {
                if (const auto* conn = ev.GetConnectionInfo())
                {
                    m_supervisor.HandleClientDisconnect(conn->remote_id);
                }
            }
        });
    }

    void RobotNT4CalibrationHost::PublishStatusNow(double nowS)
    {
        if (!m_running)
        {
            return;
        }
        const SupervisorStatus st = m_supervisor.GetStatus(nowS);
        m_statusPub.Set(CalibrationProtocolCodec::StatusToJsonString(st));
        m_lastStatusPubS = nowS;
        m_lastPubState = st.state;
        if (st.bundleAvailable && m_supervisor.HasBundle())
        {
            m_transferMetaPub.Set(CalibrationProtocolCodec::BundleMetaToJsonString(m_supervisor.GetLastBundleMeta()));
        }
    }

    CalibrationCommandOutput RobotNT4CalibrationHost::PollAndStep(double nowS, const CalibrationHardwareState& hw)
    {
        if (!m_running)
        {
            return CalibrationCommandOutput{};
        }

        // 1. Drain heartbeats
        for (const auto& hbSample : m_heartbeatSub.ReadQueue())
        {
            HeartbeatMessage hb;
            if (CalibrationProtocolCodec::HeartbeatFromJsonString(hbSample.value, hb))
            {
                m_supervisor.HandleHeartbeat(hb, nowS);
            }
        }

        // 2. Drain commands
        for (const auto& cmdSample : m_commandSub.ReadQueue())
        {
            ProtocolCommand cmd;
            if (!CalibrationProtocolCodec::CommandFromJsonString(cmdSample.value, cmd))
            {
                continue;
            }
            std::vector<std::vector<uint8_t>> chunksToSend;
            const ProtocolResponse resp = m_supervisor.HandleCommand(cmd, nowS, hw, chunksToSend);

            if (cmd.type == "REQUEST_BUNDLE_INFO" && resp.ok && m_supervisor.HasBundle())
            {
                m_transferMetaPub.Set(CalibrationProtocolCodec::BundleMetaToJsonString(m_supervisor.GetLastBundleMeta()));
            }
            if (!chunksToSend.empty())
            {
                if (m_supervisor.HasBundle())
                {
                    m_transferMetaPub.Set(CalibrationProtocolCodec::BundleMetaToJsonString(m_supervisor.GetLastBundleMeta()));
                }
                for (const auto& frame : chunksToSend)
                {
                    m_transferChunkPub.Set(frame);
                }
            }
            m_responsePub.Set(CalibrationProtocolCodec::ResponseToJsonString(resp));
            PublishStatusNow(nowS);
            m_inst.Flush();
        }

        // 3. Step supervisor & optionally emit live telemetry
        bool emitLive = false;
        CalibrationLogSample liveSample{};
        const CalibrationCommandOutput out = m_supervisor.Step(nowS, hw, &emitLive, &liveSample);
        if (emitLive)
        {
            m_telemetryPub.Set(CalibrationProtocolCodec::SampleToJsonString(liveSample));
        }

        const SupervisorStatus st = m_supervisor.GetStatus(nowS);
        if (st.state != m_lastPubState || (nowS - m_lastStatusPubS) >= 0.05)
        {
            PublishStatusNow(nowS);
            m_inst.Flush();
        }

        return out;
    }

    CalibrationNT4Client::CalibrationNT4Client(std::string clientId)
        : m_clientId(std::move(clientId))
    {
        NewSession();
    }

    CalibrationNT4Client::~CalibrationNT4Client()
    {
        Disconnect();
    }

    void CalibrationNT4Client::NewSession()
    {
        const auto nowTicks = std::chrono::steady_clock::now().time_since_epoch().count();
        m_sessionId = m_clientId + "_" + std::to_string(nowTicks);
    }

    void CalibrationNT4Client::ConnectToHost(const std::string& host, unsigned int port4)
    {
        Disconnect();
        m_inst = nt::NetworkTableInstance::Create();
        m_inst.StartClient4(m_clientId);
        m_inst.SetServer(host, port4);
        InitPubSub();
        m_active = true;
    }

    void CalibrationNT4Client::ConnectToTeam(unsigned int teamNumber, unsigned int port4)
    {
        Disconnect();
        m_inst = nt::NetworkTableInstance::Create();
        m_inst.StartClient4(m_clientId);
        m_inst.SetServerTeam(teamNumber, port4);
        InitPubSub();
        m_active = true;
    }

    void CalibrationNT4Client::Disconnect()
    {
        if (!m_active)
        {
            return;
        }
        m_active = false;
        m_commandPub = {};
        m_heartbeatPub = {};
        m_protoVerSub = {};
        m_statusSub = {};
        m_responseSub = {};
        m_telemetrySub = {};
        m_transferMetaSub = {};
        m_transferChunkSub = {};
        m_limelightReportSub = {};
        m_limelightReportJson.clear();

        if (m_inst)
        {
            m_inst.StopClient();
            nt::NetworkTableInstance::Destroy(m_inst);
            m_inst = {};
        }
        m_hasStatus = false;
        m_hasMeta = false;
        m_responses.clear();
        m_liveSamples.clear();
    }

    void CalibrationNT4Client::InitPubSub()
    {
        m_commandPub = m_inst.GetStringTopic(TOPIC_CAL_COMMAND).Publish(StreamOptions(128));
        m_heartbeatPub = m_inst.GetStringTopic(TOPIC_CAL_HEARTBEAT).Publish(StreamOptions(64));

        m_protoVerSub = m_inst.GetStringTopic(TOPIC_CAL_PROTOCOL_VERSION).Subscribe("", StreamOptions(16));
        m_statusSub = m_inst.GetStringTopic(TOPIC_CAL_STATUS).Subscribe("", StreamOptions(64));
        m_responseSub = m_inst.GetStringTopic(TOPIC_CAL_RESPONSE).Subscribe("", StreamOptions(128));
        m_telemetrySub = m_inst.GetStringTopic(TOPIC_CAL_TELEMETRY_SAMPLE).Subscribe("", StreamOptions(512));
        m_transferMetaSub = m_inst.GetStringTopic(TOPIC_CAL_TRANSFER_META).Subscribe("", StreamOptions(32));
        m_transferChunkSub = m_inst.GetRawTopic(TOPIC_CAL_TRANSFER_CHUNK).Subscribe("raw", {}, StreamOptions(512));
        m_limelightReportSub = m_inst.GetStringTopic(TOPIC_CAL_LIMELIGHT_REPORT).Subscribe("", StreamOptions(16));
    }

    bool CalibrationNT4Client::IsConnected() const
    {
        return m_active && m_inst && m_inst.IsConnected();
    }

    void CalibrationNT4Client::Poll()
    {
        if (!m_active || !m_inst)
        {
            return;
        }

        const std::string llReport = m_limelightReportSub.Get("");
        if (!llReport.empty()) m_limelightReportJson = llReport;
        const std::string ver = m_protoVerSub.Get("");
        if (!ver.empty())
        {
            m_serverProtoVer = ver;
        }

        for (const auto& s : m_statusSub.ReadQueue())
        {
            SupervisorStatus st;
            if (CalibrationProtocolCodec::StatusFromJsonString(s.value, st))
            {
                m_latestStatus = std::move(st);
                m_hasStatus = true;
            }
        }

        for (const auto& r : m_responseSub.ReadQueue())
        {
            ProtocolResponse resp;
            if (CalibrationProtocolCodec::ResponseFromJsonString(r.value, resp))
            {
                m_responses[resp.cmdId] = std::move(resp);
            }
        }

        for (const auto& t : m_telemetrySub.ReadQueue())
        {
            CalibrationLogSample sample;
            if (CalibrationProtocolCodec::SampleFromJsonString(t.value, sample))
            {
                if (m_liveSamples.size() > 20000)
                {
                    m_liveSamples.pop_front();
                }
                m_liveSamples.push_back(std::move(sample));
            }
        }

        for (const auto& m : m_transferMetaSub.ReadQueue())
        {
            BundleTransferMeta meta;
            if (CalibrationProtocolCodec::BundleMetaFromJsonString(m.value, meta))
            {
                if (!m_hasMeta || meta.bundleSeq != m_latestMeta.bundleSeq)
                {
                    m_latestMeta = meta;
                    m_hasMeta = true;
                    m_reassembler.Reset(meta);
                }
            }
        }

        for (const auto& c : m_transferChunkSub.ReadQueue())
        {
            ChunkFrame frame;
            if (CalibrationProtocolCodec::DecodeChunkFrame(c.value.data(), c.value.size(), frame))
            {
                auto dropIt = std::find(m_dropChunkOnceQueue.begin(), m_dropChunkOnceQueue.end(), frame.chunkIndex);
                if (dropIt != m_dropChunkOnceQueue.end())
                {
                    m_dropChunkOnceQueue.erase(dropIt);
                    continue; // Simulated dropped packet once
                }
                m_reassembler.AcceptChunk(frame);
            }
        }
    }

    uint64_t CalibrationNT4Client::SendCommand(
        const std::string& type,
        const std::string& actionId,
        const std::string& argsJson,
        const std::string& bundleId,
        const std::vector<uint32_t>& chunkIndices,
        const std::string& sha256,
        uint64_t sampleCount)
    {
        if (!m_active)
        {
            return 0;
        }
        ProtocolCommand cmd;
        cmd.cmdId = m_nextCmdId++;
        cmd.type = type;
        cmd.clientId = m_clientId;
        cmd.sessionId = m_sessionId;
        cmd.actionId = actionId;
        cmd.argsJson = argsJson.empty() ? "{}" : argsJson;
        cmd.bundleId = bundleId;
        cmd.chunkIndices = chunkIndices;
        cmd.sha256 = sha256;
        cmd.sampleCount = sampleCount;

        m_commandPub.Set(CalibrationProtocolCodec::CommandToJsonString(cmd));
        m_inst.Flush();
        return cmd.cmdId;
    }

    void CalibrationNT4Client::SendHeartbeat()
    {
        if (!m_active)
        {
            return;
        }
        HeartbeatMessage hb;
        hb.clientId = m_clientId;
        hb.sessionId = m_sessionId;
        hb.seq = m_nextHeartbeatSeq++;
        m_heartbeatPub.Set(CalibrationProtocolCodec::HeartbeatToJsonString(hb));
        m_inst.Flush();
    }

    bool CalibrationNT4Client::WaitForResponse(uint64_t cmdId, int timeoutMs, ProtocolResponse& outResp)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        while (std::chrono::steady_clock::now() < deadline)
        {
            Poll();
            auto it = m_responses.find(cmdId);
            if (it != m_responses.end())
            {
                outResp = std::move(it->second);
                m_responses.erase(it);
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return false;
    }

    bool CalibrationNT4Client::RequestActionsBlocking(
        int timeoutMs,
        std::vector<CalibrationActionSpec>& outActions,
        std::string* outError)
    {
        const uint64_t cmdId = SendCommand("LIST_ACTIONS");
        ProtocolResponse resp;
        if (!WaitForResponse(cmdId, timeoutMs, resp))
        {
            if (outError) *outError = "Timed out waiting for LIST_ACTIONS response.";
            return false;
        }
        if (!resp.ok)
        {
            if (outError) *outError = resp.error;
            return false;
        }
        return CalibrationProtocolCodec::ActionsFromJsonString(resp.payloadJson, outActions, outError);
    }

    bool CalibrationNT4Client::RunPreflightBlocking(
        const std::string& actionId,
        const std::string& argsJson,
        int timeoutMs,
        PreflightReport& outReport,
        std::string* outError)
    {
        const uint64_t cmdId = SendCommand("PREFLIGHT_CHECK", actionId, argsJson);
        ProtocolResponse resp;
        if (!WaitForResponse(cmdId, timeoutMs, resp))
        {
            if (outError) *outError = "Timed out waiting for PREFLIGHT_CHECK response.";
            return false;
        }
        CalibrationProtocolCodec::PreflightFromJsonString(resp.payloadJson, outReport);
        if (!resp.ok)
        {
            if (outError) *outError = resp.error;
            return false;
        }
        return true;
    }

    bool CalibrationNT4Client::StartActionBlocking(
        const std::string& actionId,
        const std::string& argsJson,
        int timeoutMs,
        std::string* outError)
    {
        const uint64_t cmdId = SendCommand("START_ACTION", actionId, argsJson);
        ProtocolResponse resp;
        if (!WaitForResponse(cmdId, timeoutMs, resp))
        {
            if (outError) *outError = "Timed out waiting for START_ACTION response.";
            return false;
        }
        if (!resp.ok)
        {
            if (outError) *outError = resp.error;
            return false;
        }
        return true;
    }

    bool CalibrationNT4Client::AbortActionBlocking(int timeoutMs, std::string* outError)
    {
        const uint64_t cmdId = SendCommand("ABORT");
        ProtocolResponse resp;
        if (!WaitForResponse(cmdId, timeoutMs, resp))
        {
            if (outError) *outError = "Timed out waiting for ABORT response.";
            return false;
        }
        if (!resp.ok)
        {
            if (outError) *outError = resp.error;
            return false;
        }
        return true;
    }

    bool CalibrationNT4Client::DownloadBundleWithRetriesBlocking(
        int timeoutMs,
        int maxRetries,
        CalibrationLogBundle& outBundle,
        std::string* outError)
    {
        const uint64_t infoCmd = SendCommand("REQUEST_BUNDLE_INFO");
        ProtocolResponse infoResp;
        if (!WaitForResponse(infoCmd, timeoutMs, infoResp) || !infoResp.ok)
        {
            if (outError) *outError = infoResp.error.empty() ? "Failed to fetch bundle metadata." : infoResp.error;
            return false;
        }

        BundleTransferMeta meta;
        if (!CalibrationProtocolCodec::BundleMetaFromJsonString(infoResp.payloadJson, meta, outError))
        {
            return false;
        }
        m_latestMeta = meta;
        m_hasMeta = true;
        m_reassembler.Reset(meta);

        // Request initial full set, then retry only missing indices
        std::vector<uint32_t> toRequest;
        for (int attempt = 0; attempt <= maxRetries; ++attempt)
        {
            const uint64_t reqCmd = SendCommand("REQUEST_CHUNKS", "", "{}", meta.bundleId, toRequest);
            ProtocolResponse reqResp;
            if (!WaitForResponse(reqCmd, timeoutMs, reqResp) || !reqResp.ok)
            {
                if (outError) *outError = reqResp.error.empty() ? "REQUEST_CHUNKS failed." : reqResp.error;
                return false;
            }

            const auto waitDeadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(std::min(timeoutMs, 1000));
            auto lastProgress = std::chrono::steady_clock::now();
            uint32_t lastReceived = m_reassembler.GetReceivedChunkCount();
            while (!m_reassembler.IsComplete() && std::chrono::steady_clock::now() < waitDeadline)
            {
                Poll();
                const uint32_t curReceived = m_reassembler.GetReceivedChunkCount();
                if (curReceived != lastReceived)
                {
                    lastReceived = curReceived;
                    lastProgress = std::chrono::steady_clock::now();
                }
                else if (curReceived > 0 &&
                         std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now() - lastProgress).count() >= 120)
                {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            if (m_reassembler.IsComplete())
            {
                break;
            }
            toRequest = m_reassembler.GetMissingChunks();
            if (toRequest.empty())
            {
                break;
            }
        }

        std::string verifyErr;
        if (!m_reassembler.VerifyAndAssembleBundle(outBundle, &verifyErr))
        {
            if (outError) *outError = verifyErr;
            return false;
        }

        // Send verified BUNDLE_ACK
        const uint64_t ackCmd = SendCommand(
            "BUNDLE_ACK",
            "",
            "{}",
            meta.bundleId,
            {},
            meta.sha256,
            meta.sampleCount);
        ProtocolResponse ackResp;
        if (!WaitForResponse(ackCmd, timeoutMs, ackResp) || !ackResp.ok)
        {
            if (outError) *outError = ackResp.error.empty() ? "Robot rejected BUNDLE_ACK." : ackResp.error;
            return false;
        }
        return true;
    }

    void CalibrationNT4Client::DrainLiveSamples(std::vector<CalibrationLogSample>& outSamples)
    {
        outSamples.clear();
        while (!m_liveSamples.empty())
        {
            outSamples.push_back(std::move(m_liveSamples.front()));
            m_liveSamples.pop_front();
        }
    }

    void CalibrationNT4Client::InjectReceiveChunkDropOnce(uint32_t chunkIndex)
    {
        m_dropChunkOnceQueue.push_back(chunkIndex);
    }
}
