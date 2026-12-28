/**
 * @file NetworkHalBridge.cpp
 * @brief Cross-platform UDP binary HALSim bridge (Protocol v4 over Wi-Fi/LAN) for Standalone Quest & remote VR PCs.
 */

#include "Bridge/NetworkHalBridge.h"
#include "Bridge/SimDeviceDispatcher.h"
#include "Utils/Log.h"

#include <chrono>
#include <cstddef>
#include <cstring>

#if defined(_WIN32)
    #define WIN32_LEAN_AND_MEAN
    #define NOMINMAX
    #include <winsock2.h>
    #include <ws2tcpip.h>
    using NetHalSockLen = int;
    inline void CloseNetHalSock(uintptr_t s) { if (s != ~0ULL) closesocket(static_cast<SOCKET>(s)); }
#else
    #include <arpa/inet.h>
    #include <netinet/in.h>
    #include <sys/socket.h>
    #include <unistd.h>
    using NetHalSockLen = socklen_t;
    inline void CloseNetHalSock(uintptr_t s) { if (s != ~0ULL) close(static_cast<int>(s)); }
#endif

namespace FRCBananaSim::Bridge
{
    namespace
    {
        uint64_t NowNs()
        {
            return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
        }

        void EnsureNetHalSockets()
        {
#if defined(_WIN32)
            static bool ok = []() {
                WSADATA wsa{};
                WSAStartup(MAKEWORD(2, 2), &wsa);
                return true;
            }();
            (void)ok;
#endif
        }
    } // namespace

    namespace NetHal
    {
        std::vector<uint8_t> EncodeCommandPacket(uint64_t seq, const Shared::CommandFrame& frame)
        {
            const uint32_t entryCount = (frame.count <= Shared::kMaxDevices) ? frame.count : 0u;
            const size_t bodyBytes = offsetof(Shared::CommandFrame, entries)
                + static_cast<size_t>(entryCount) * sizeof(Shared::CommandEntry);
            std::vector<uint8_t> out(sizeof(WireHeader) + bodyBytes);
            WireHeader hdr{};
            hdr.magic = kMagic;
            hdr.version = kVersion;
            hdr.type = static_cast<uint8_t>(PacketType::CommandFrame);
            hdr.seq = seq;
            std::memcpy(out.data(), &hdr, sizeof(hdr));
            std::memcpy(out.data() + sizeof(hdr), &frame, bodyBytes);
            return out;
        }

        bool DecodeCommandPacket(const uint8_t* data, size_t len, uint64_t& outSeq, Shared::CommandFrame& outFrame)
        {
            constexpr size_t kMinBody = offsetof(Shared::CommandFrame, entries);
            if (!data || len < sizeof(WireHeader) + kMinBody) return false;
            WireHeader hdr{};
            std::memcpy(&hdr, data, sizeof(hdr));
            if (hdr.magic != kMagic || hdr.version != kVersion ||
                hdr.type != static_cast<uint8_t>(PacketType::CommandFrame))
            {
                return false;
            }
            Shared::CommandFrame tmp{};
            std::memcpy(&tmp, data + sizeof(hdr), kMinBody);
            if (tmp.count > Shared::kMaxDevices) return false;
            const size_t entryBytes = static_cast<size_t>(tmp.count) * sizeof(Shared::CommandEntry);
            if (len < sizeof(hdr) + kMinBody + entryBytes) return false;
            if (entryBytes > 0)
            {
                std::memcpy(tmp.entries, data + sizeof(hdr) + kMinBody, entryBytes);
            }
            outSeq = hdr.seq;
            outFrame = tmp;
            return true;
        }

        std::vector<uint8_t> EncodeFeedbackPacket(uint64_t seq, const Shared::FeedbackFrame& frame)
        {
            const uint32_t entryCount = (frame.count <= Shared::kMaxDevices) ? frame.count : 0u;
            const size_t bodyBytes = offsetof(Shared::FeedbackFrame, entries)
                + static_cast<size_t>(entryCount) * sizeof(Shared::FeedbackEntry);
            std::vector<uint8_t> out(sizeof(WireHeader) + bodyBytes);
            WireHeader hdr{};
            hdr.magic = kMagic;
            hdr.version = kVersion;
            hdr.type = static_cast<uint8_t>(PacketType::FeedbackFrame);
            hdr.seq = seq;
            std::memcpy(out.data(), &hdr, sizeof(hdr));
            std::memcpy(out.data() + sizeof(hdr), &frame, bodyBytes);
            return out;
        }

        bool DecodeFeedbackPacket(const uint8_t* data, size_t len, uint64_t& outSeq, Shared::FeedbackFrame& outFrame)
        {
            constexpr size_t kMinBody = offsetof(Shared::FeedbackFrame, entries);
            if (!data || len < sizeof(WireHeader) + kMinBody) return false;
            WireHeader hdr{};
            std::memcpy(&hdr, data, sizeof(hdr));
            if (hdr.magic != kMagic || hdr.version != kVersion ||
                hdr.type != static_cast<uint8_t>(PacketType::FeedbackFrame))
            {
                return false;
            }
            Shared::FeedbackFrame tmp{};
            std::memcpy(&tmp, data + sizeof(hdr), kMinBody);
            if (tmp.count > Shared::kMaxDevices) return false;
            const size_t entryBytes = static_cast<size_t>(tmp.count) * sizeof(Shared::FeedbackEntry);
            if (len < sizeof(hdr) + kMinBody + entryBytes) return false;
            if (entryBytes > 0)
            {
                std::memcpy(tmp.entries, data + sizeof(hdr) + kMinBody, entryBytes);
            }
            outSeq = hdr.seq;
            outFrame = tmp;
            return true;
        }
    } // namespace NetHal

    NetworkHalBridge::NetworkHalBridge(uint16_t listenPort)
        : port_(listenPort)
    {}

    NetworkHalBridge::~NetworkHalBridge()
    {
        Stop();
    }

    bool NetworkHalBridge::Start()
    {
        if (running_.load()) return true;
        EnsureNetHalSockets();

        auto s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
#if defined(_WIN32)
        if (s == INVALID_SOCKET) return false;
        DWORD tvMs = 50;
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&tvMs), sizeof(tvMs));
        socket_.store(static_cast<uintptr_t>(s));
#else
        if (s < 0) return false;
        timeval tv{ 0, 50000 };
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        socket_.store(static_cast<uintptr_t>(s));
#endif
        int reuse = 1;
        setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = INADDR_ANY;
        addr.sin_port = htons(port_);
        if (bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0)
        {
            CloseNetHalSock(socket_.exchange(~0ULL));
            return false;
        }

        running_.store(true);
        recvThread_ = std::thread(&NetworkHalBridge::RecvLoop, this);
        SIM_LOG_INFO("NetworkHalBridge listening for wireless halsim_bananasim on UDP :" << port_);
        return true;
    }

    void NetworkHalBridge::Stop()
    {
        running_.store(false);
        if (recvThread_.joinable()) recvThread_.join();
        CloseNetHalSock(socket_.exchange(~0ULL));

        if (wasConnected_.exchange(false))
            ++sessionEpoch_;
        dsFlags_ = 0;
        if (dispatcher_ && dispatcher_->ActiveTransport() == Transport::SharedMemory)
            dispatcher_->SetActiveTransport(Transport::None);
    }

    bool NetworkHalBridge::IsClientConnectedAt(uint64_t nowNs) const
    {
        const uint64_t last = lastClientPacketNs_.load(std::memory_order_acquire);
        // Slightly more forgiving than local SHM (500 ms) to absorb brief Wi-Fi jitter
        const bool connected = (last != 0 && nowNs >= last && (nowNs - last) < 500'000'000ULL);
        if (wasConnected_.exchange(connected) != connected)
            ++sessionEpoch_;
        return connected;
    }

    bool NetworkHalBridge::IsClientConnected() const
    {
        return IsClientConnectedAt(NowNs());
    }

    std::string NetworkHalBridge::PeerAddress() const
    {
        std::lock_guard<std::mutex> lk(stateMutex_);
        return peerAddress_;
    }

    bool NetworkHalBridge::UpdateInputs(Control::SimInputs& inputs)
    {
        if (!running_.load() || !dispatcher_) return false;
        const uint64_t nowNs = NowNs();
        const bool connected = IsClientConnectedAt(nowNs);
        if (sessionEpoch_.load() != lastEpochSeen_)
        {
            lastEpochSeen_ = sessionEpoch_.load();
            consumedCommandSeq_ = 0;
            if (!connected) dsFlags_ = 0;
        }
        if (!connected)
        {
            if (dispatcher_->ActiveTransport() == Transport::SharedMemory)
                dispatcher_->SetActiveTransport(Transport::None);
            return false;
        }

        Shared::CommandFrame cmdCopy{};
        bool fresh = false;
        {
            std::lock_guard<std::mutex> lk(stateMutex_);
            if (hasCommand_ && latestCommandSeq_ != consumedCommandSeq_)
            {
                cmdCopy = latestCommand_;
                consumedCommandSeq_ = latestCommandSeq_;
                fresh = true;
            }
        }
        dispatcher_->SetActiveTransport(Transport::SharedMemory);
        if (!fresh) return true;

        dsFlags_ = cmdCopy.dsFlags;
        matchTime_ = cmdCopy.matchTime;
        allianceStation_ = cmdCopy.allianceStation <= 5
            ? static_cast<Control::AllianceStation>(cmdCopy.allianceStation)
            : Control::AllianceStation::Unknown;
        matchType_ = cmdCopy.matchType <= 3
            ? static_cast<Control::MatchType>(cmdCopy.matchType)
            : Control::MatchType::None;
        gameSpecificMessage_.assign(cmdCopy.gameSpecificMessage,
            strnlen(cmdCopy.gameSpecificMessage, sizeof(cmdCopy.gameSpecificMessage)));

        inputs.testMode = TestMode();
        inputs.eStopped = EStopped();
        inputs.dsAttached = DriverStationAttached();
        inputs.fmsAttached = (dsFlags_ & Shared::kDsFmsAttached) != 0;
        inputs.matchTimeValid = MatchTimeValid();
        if (inputs.matchTimeValid) inputs.matchTime = matchTime_;
        inputs.allianceStation = allianceStation_;
        inputs.matchType = matchType_;
        inputs.gameSpecificMessage = gameSpecificMessage_;

        return dispatcher_->ApplySharedCommands(cmdCopy, inputs);
    }

    void NetworkHalBridge::SendOutputs(const Control::SimOutputs& outputs)
    {
        const uintptr_t s = socket_.load();
        if (!running_.load() || !dispatcher_ || s == ~0ULL) return;
        if (!IsClientConnectedAt(NowNs())) return;

        uint32_t ipNet = 0;
        uint16_t portNet = 0;
        {
            std::lock_guard<std::mutex> lk(stateMutex_);
            ipNet = peerIpv4Net_;
            portNet = peerPortNet_;
        }
        if (ipNet == 0 || portNet == 0) return;

        dispatcher_->BuildSharedFeedback(outputs, feedbackScratch_);
        const auto bytes = NetHal::EncodeFeedbackPacket(++feedbackSeq_, feedbackScratch_);

        sockaddr_in dst{};
        dst.sin_family = AF_INET;
        dst.sin_addr.s_addr = ipNet;
        dst.sin_port = portNet;
#if defined(_WIN32)
        sendto(static_cast<SOCKET>(s), reinterpret_cast<const char*>(bytes.data()),
            static_cast<int>(bytes.size()), 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
#else
        sendto(static_cast<int>(s), bytes.data(), bytes.size(), 0,
            reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
#endif
    }

    void NetworkHalBridge::RecvLoop()
    {
        std::vector<uint8_t> buf(32768);
        while (running_.load())
        {
            const uintptr_t s = socket_.load();
            if (s == ~0ULL) break;
            sockaddr_in from{};
            NetHalSockLen fromLen = sizeof(from);
#if defined(_WIN32)
            const int n = recvfrom(static_cast<SOCKET>(s), reinterpret_cast<char*>(buf.data()),
                static_cast<int>(buf.size()), 0, reinterpret_cast<sockaddr*>(&from), &fromLen);
#else
            const ssize_t n = recvfrom(static_cast<int>(s), buf.data(), buf.size(), 0,
                reinterpret_cast<sockaddr*>(&from), &fromLen);
#endif
            if (n <= 0) continue;

            uint64_t seq = 0;
            Shared::CommandFrame cmd{};
            if (NetHal::DecodeCommandPacket(buf.data(), static_cast<size_t>(n), seq, cmd))
            {
                char ipStr[INET_ADDRSTRLEN]{};
                inet_ntop(AF_INET, &from.sin_addr, ipStr, sizeof(ipStr));
                {
                    std::lock_guard<std::mutex> lk(stateMutex_);
                    if (!hasCommand_ || seq >= latestCommandSeq_)
                    {
                        latestCommand_ = cmd;
                        latestCommandSeq_ = seq;
                        hasCommand_ = true;
                    }
                    peerIpv4Net_ = from.sin_addr.s_addr;
                    peerPortNet_ = from.sin_port;
                    peerAddress_ = ipStr;
                }
                lastClientPacketNs_.store(NowNs(), std::memory_order_release);
            }
        }
    }
}
