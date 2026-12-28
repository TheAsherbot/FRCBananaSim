/**
 * @file VrClientSession.cpp
 * @brief Cross-platform Standalone Quest LAN client communicating with PC VrHostServer.
 */

#include "VR/VrClientSession.h"

#include <chrono>
#include <cstring>

#if defined(_WIN32)
    #define WIN32_LEAN_AND_MEAN
    #define NOMINMAX
    #include <winsock2.h>
    #include <ws2tcpip.h>
    using SockLenT = int;
    inline void CloseClientSock(uintptr_t s) { if (s != ~0ULL) closesocket(static_cast<SOCKET>(s)); }
#else
    #include <arpa/inet.h>
    #include <netinet/in.h>
    #include <sys/socket.h>
    #include <unistd.h>
    using SockLenT = socklen_t;
    inline void CloseClientSock(uintptr_t s) { if (s != ~0ULL) close(static_cast<int>(s)); }
#endif

namespace FRCBananaSim::VR::Net
{
    namespace
    {
        void EnsureClientSockets()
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

        bool SendAllClient(uintptr_t sock, const void* data, size_t len)
        {
            const auto* p = static_cast<const char*>(data);
            size_t sent = 0;
            while (sent < len)
            {
#if defined(_WIN32)
                const int n = send(static_cast<SOCKET>(sock), p + sent, static_cast<int>(len - sent), 0);
#else
                const ssize_t n = send(static_cast<int>(sock), p + sent, len - sent, 0);
#endif
                if (n <= 0) return false;
                sent += static_cast<size_t>(n);
            }
            return true;
        }

        bool RecvAllClient(uintptr_t sock, void* dst, size_t len)
        {
            auto* p = static_cast<char*>(dst);
            size_t got = 0;
            while (got < len)
            {
#if defined(_WIN32)
                const int n = recv(static_cast<SOCKET>(sock), p + got, static_cast<int>(len - got), 0);
#else
                const ssize_t n = recv(static_cast<int>(sock), p + got, len - got, 0);
#endif
                if (n <= 0) return false;
                got += static_cast<size_t>(n);
            }
            return true;
        }

        bool SendTcpFrame(uintptr_t sock, TcpMsgType type, const void* data, uint32_t len)
        {
            uint8_t hdr[5]{};
            hdr[0] = static_cast<uint8_t>(type);
            std::memcpy(hdr + 1, &len, 4);
            if (!SendAllClient(sock, hdr, sizeof(hdr))) return false;
            return len == 0 ? true : SendAllClient(sock, data, len);
        }

        bool RecvTcpFrame(uintptr_t sock, TcpMsgType& outType, std::vector<uint8_t>& outPayload)
        {
            uint8_t hdr[5]{};
            if (!RecvAllClient(sock, hdr, sizeof(hdr))) return false;
            outType = static_cast<TcpMsgType>(hdr[0]);
            uint32_t len = 0;
            std::memcpy(&len, hdr + 1, 4);
            if (len > 128u * 1024u * 1024u) return false;
            outPayload.resize(len);
            if (len > 0 && !RecvAllClient(sock, outPayload.data(), len)) return false;
            return true;
        }
    } // namespace

    VrClientSession::~VrClientSession()
    {
        Disconnect();
    }

    bool VrClientSession::DiscoverHost(DiscoveredHost& outHost, uint16_t udpPort, int timeoutMs)
    {
        EnsureClientSockets();
        auto s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
#if defined(_WIN32)
        if (s == INVALID_SOCKET) return false;
        DWORD tvMs = static_cast<DWORD>(std::max(50, timeoutMs));
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&tvMs), sizeof(tvMs));
#else
        if (s < 0) return false;
        timeval tv{ timeoutMs / 1000, (timeoutMs % 1000) * 1000 };
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
#endif
        int bcast = 1;
        setsockopt(s, SOL_SOCKET, SO_BROADCAST, reinterpret_cast<const char*>(&bcast), sizeof(bcast));

        sockaddr_in dst{};
        dst.sin_family = AF_INET;
        dst.sin_addr.s_addr = INADDR_BROADCAST;
        dst.sin_port = htons(udpPort);

        const char* probe = "BSVR_DISCOVER";
#if defined(_WIN32)
        sendto(s, probe, static_cast<int>(std::strlen(probe)), 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
#else
        sendto(s, probe, std::strlen(probe), 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
#endif

        char buf[512]{};
        sockaddr_in from{};
        SockLenT fromLen = sizeof(from);
#if defined(_WIN32)
        const int n = recvfrom(s, buf, sizeof(buf) - 1, 0, reinterpret_cast<sockaddr*>(&from), &fromLen);
        closesocket(s);
#else
        const ssize_t n = recvfrom(s, buf, sizeof(buf) - 1, 0, reinterpret_cast<sockaddr*>(&from), &fromLen);
        close(s);
#endif
        if (n <= 0) return false;
        buf[n] = '\0';
        const std::string reply(buf);
        if (reply.rfind("BSVR_HOST|", 0) != 0) return false;

        char ipStr[INET_ADDRSTRLEN]{};
        inet_ntop(AF_INET, &from.sin_addr, ipStr, sizeof(ipStr));
        outHost.ip = ipStr;

        const size_t p1 = reply.find('|', 10);
        const size_t p2 = (p1 != std::string::npos) ? reply.find('|', p1 + 1) : std::string::npos;
        if (p1 != std::string::npos)
        {
            outHost.tcpPort = static_cast<uint16_t>(std::stoi(reply.substr(10, p1 - 10)));
            if (p2 != std::string::npos)
            {
                outHost.fieldName = reply.substr(p1 + 1, p2 - (p1 + 1));
                outHost.robotName = reply.substr(p2 + 1);
            }
        }
        return true;
    }

    bool VrClientSession::Connect(const std::string& hostIp, uint16_t udpPort, uint16_t tcpPort)
    {
        Disconnect();
        EnsureClientSockets();

        hostIp_ = hostIp;
        udpPort_ = udpPort;
        tcpPort_ = tcpPort;

        // 1. Connect TCP for SessionManifest + controls
        {
            auto s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
#if defined(_WIN32)
            if (s == INVALID_SOCKET) return false;
            DWORD timeoutMs = 2000;
            setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));
            tcpSocket_.store(static_cast<uintptr_t>(s));
#else
            if (s < 0) return false;
            timeval tv{ 2, 0 };
            setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            tcpSocket_.store(static_cast<uintptr_t>(s));
#endif
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_port = htons(tcpPort_);
            if (inet_pton(AF_INET, hostIp_.c_str(), &addr.sin_addr) != 1 ||
                connect(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0)
            {
                Disconnect();
                return false;
            }

            if (!SendTcpFrame(tcpSocket_.load(), TcpMsgType::Hello, nullptr, 0))
            {
                Disconnect();
                return false;
            }
            TcpMsgType replyType{};
            std::vector<uint8_t> payload;
            if (!RecvTcpFrame(tcpSocket_.load(), replyType, payload) || replyType != TcpMsgType::SessionManifest)
            {
                Disconnect();
                return false;
            }
            SessionManifestPacket man{};
            if (!DecodeSessionManifest(payload.data(), payload.size(), man))
            {
                Disconnect();
                return false;
            }
            {
                std::lock_guard<std::mutex> lk(dataMutex_);
                manifest_ = std::move(man);
            }
            hasManifest_.store(true);
        }

        // 2. Open UDP socket and subscribe to 90 Hz world deltas
        {
            auto s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
#if defined(_WIN32)
            if (s == INVALID_SOCKET) { Disconnect(); return false; }
            DWORD timeoutMs = 50;
            setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));
            udpSocket_.store(static_cast<uintptr_t>(s));
#else
            if (s < 0) { Disconnect(); return false; }
            timeval tv{ 0, 50000 };
            setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            udpSocket_.store(static_cast<uintptr_t>(s));
#endif
            sockaddr_in local{};
            local.sin_family = AF_INET;
            local.sin_addr.s_addr = INADDR_ANY;
            local.sin_port = 0;
            bind(s, reinterpret_cast<sockaddr*>(&local), sizeof(local));
        }

        connected_.store(true);
        udpThread_ = std::thread(&VrClientSession::UdpRecvLoop, this);
        return true;
    }

    void VrClientSession::Disconnect()
    {
        connected_.store(false);
        hasManifest_.store(false);
        // Join UDP thread before closing socket handles (UDP socket uses 50 ms SO_RCVTIMEO).
        if (udpThread_.joinable()) udpThread_.join();
        CloseClientSock(udpSocket_.exchange(~0ULL));
        {
            std::lock_guard<std::mutex> lk(tcpMutex_);
            CloseClientSock(tcpSocket_.exchange(~0ULL));
        }
    }

    SessionManifestPacket VrClientSession::GetManifest() const
    {
        std::lock_guard<std::mutex> lk(dataMutex_);
        return manifest_;
    }

    bool VrClientSession::GetLatestWorldDelta(WorldDeltaPacket& outDelta) const
    {
        std::lock_guard<std::mutex> lk(dataMutex_);
        if (!hasDelta_) return false;
        outDelta = latestDelta_;
        return true;
    }

    bool VrClientSession::FetchAsset(const std::string& logicalId, std::vector<uint8_t>& outBytes)
    {
        std::lock_guard<std::mutex> lk(tcpMutex_);
        const uintptr_t tSock = tcpSocket_.load();
        if (!connected_.load() || tSock == ~0ULL) return false;
        if (!SendTcpFrame(tSock, TcpMsgType::AssetRequest,
                logicalId.data(), static_cast<uint32_t>(logicalId.size())))
        {
            return false;
        }
        TcpMsgType type{};
        return RecvTcpFrame(tSock, type, outBytes) && type == TcpMsgType::AssetChunk;
    }

    bool VrClientSession::SendControl(const ClientControlPacket& cmd)
    {
        const std::vector<uint8_t> encoded = EncodeClientControl(cmd);
        std::lock_guard<std::mutex> lk(tcpMutex_);
        const uintptr_t tSock = tcpSocket_.load();
        if (!connected_.load() || tSock == ~0ULL) return false;
        return SendTcpFrame(tSock, TcpMsgType::ClientControl,
            encoded.data(), static_cast<uint32_t>(encoded.size()));
    }

    void VrClientSession::UdpRecvLoop()
    {
        sockaddr_in hostAddr{};
        hostAddr.sin_family = AF_INET;
        hostAddr.sin_port = htons(udpPort_);
        inet_pton(AF_INET, hostIp_.c_str(), &hostAddr.sin_addr);

        auto nextSub = std::chrono::steady_clock::now();
        std::vector<uint8_t> buf(65536);

        while (connected_.load())
        {
            const uintptr_t uSock = udpSocket_.load();
            if (uSock == ~0ULL) break;
            const auto now = std::chrono::steady_clock::now();
            if (now >= nextSub)
            {
                const char* sub = "BSVR_SUB";
#if defined(_WIN32)
                sendto(static_cast<SOCKET>(uSock), sub, static_cast<int>(std::strlen(sub)), 0,
                    reinterpret_cast<const sockaddr*>(&hostAddr), sizeof(hostAddr));
#else
                sendto(static_cast<int>(uSock), sub, std::strlen(sub), 0,
                    reinterpret_cast<const sockaddr*>(&hostAddr), sizeof(hostAddr));
#endif
                nextSub = now + std::chrono::seconds(2);
            }

            sockaddr_in from{};
            SockLenT fromLen = sizeof(from);
#if defined(_WIN32)
            const int n = recvfrom(static_cast<SOCKET>(uSock),
                reinterpret_cast<char*>(buf.data()), static_cast<int>(buf.size()), 0,
                reinterpret_cast<sockaddr*>(&from), &fromLen);
#else
            const ssize_t n = recvfrom(static_cast<int>(uSock),
                buf.data(), buf.size(), 0,
                reinterpret_cast<sockaddr*>(&from), &fromLen);
#endif
            if (n <= 0) continue;

            WorldDeltaPacket pkt{};
            if (DecodeWorldDelta(buf.data(), static_cast<size_t>(n), pkt))
            {
                std::lock_guard<std::mutex> lk(dataMutex_);
                if (!hasDelta_ || pkt.seq >= latestDelta_.seq)
                {
                    latestDelta_ = std::move(pkt);
                    hasDelta_ = true;
                }
            }
        }
    }
}
