/**
 * @file VrHostServer.cpp
 * @brief Cross-platform UDP/TCP LAN host server for Standalone Meta Quest clients.
 */

#include "VR/VrHostServer.h"
#include "Utils/Log.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <fstream>

#if defined(_WIN32)
    #define WIN32_LEAN_AND_MEAN
    #define NOMINMAX
    #include <winsock2.h>
    #include <ws2tcpip.h>
    using SockLenT = int;
    inline void CloseSock(uintptr_t s) { if (s != ~0ULL) closesocket(static_cast<SOCKET>(s)); }
#else
    #include <arpa/inet.h>
    #include <netinet/in.h>
    #include <sys/socket.h>
    #include <unistd.h>
    using SockLenT = socklen_t;
    inline void CloseSock(uintptr_t s) { if (s != ~0ULL) close(static_cast<int>(s)); }
#endif

namespace FRCBananaSim::VR::Net
{
    namespace
    {
        double NowMonotonicS()
        {
            return std::chrono::duration<double>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
        }

        void EnsureSocketsInit()
        {
#if defined(_WIN32)
            static bool initialized = []() {
                WSADATA wsa{};
                WSAStartup(MAKEWORD(2, 2), &wsa);
                return true;
            }();
            (void)initialized;
#endif
        }

        bool SendAll(uintptr_t sock, const void* data, size_t len)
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

        bool RecvAll(uintptr_t sock, void* dst, size_t len, const std::atomic<bool>& running)
        {
            auto* p = static_cast<char*>(dst);
            size_t got = 0;
            while (got < len)
            {
                if (!running.load()) return false;
#if defined(_WIN32)
                const int n = recv(static_cast<SOCKET>(sock), p + got, static_cast<int>(len - got), 0);
                if (n < 0)
                {
                    if (WSAGetLastError() == WSAETIMEDOUT) continue;
                    return false;
                }
#else
                const ssize_t n = recv(static_cast<int>(sock), p + got, len - got, 0);
                if (n < 0)
                {
                    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
                    return false;
                }
#endif
                if (n == 0) return false;
                got += static_cast<size_t>(n);
            }
            return true;
        }

        bool SendFramedTcp(uintptr_t sock, TcpMsgType type, const std::vector<uint8_t>& payload)
        {
            uint8_t hdr[5]{};
            hdr[0] = static_cast<uint8_t>(type);
            const uint32_t sz = static_cast<uint32_t>(payload.size());
            std::memcpy(hdr + 1, &sz, 4);
            if (!SendAll(sock, hdr, sizeof(hdr))) return false;
            return payload.empty() ? true : SendAll(sock, payload.data(), payload.size());
        }
    } // namespace

    VrHostServer::VrHostServer(const VrHostConfig& cfg)
        : config_(cfg)
    {}

    VrHostServer::~VrHostServer()
    {
        Stop();
    }

    bool VrHostServer::Start()
    {
        if (running_.load()) return true;
        EnsureSocketsInit();

        // 1. UDP socket (discovery + delta broadcast)
        {
            auto s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
#if defined(_WIN32)
            if (s == INVALID_SOCKET) return false;
            udpSocket_.store(static_cast<uintptr_t>(s));
            DWORD timeoutMs = 50;
            setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));
#else
            if (s < 0) return false;
            udpSocket_.store(static_cast<uintptr_t>(s));
            timeval tv{ 0, 50000 };
            setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
#endif
            int reuse = 1;
            setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = INADDR_ANY;
            addr.sin_port = htons(config_.udpPort);
            if (bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0)
            {
                CloseSock(udpSocket_.exchange(~0ULL));
                return false;
            }
        }

        // 2. TCP listen socket (manifest, asset sync, reliable control)
        {
            auto s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
#if defined(_WIN32)
            if (s == INVALID_SOCKET) { Stop(); return false; }
            tcpListenSocket_.store(static_cast<uintptr_t>(s));
#else
            if (s < 0) { Stop(); return false; }
            tcpListenSocket_.store(static_cast<uintptr_t>(s));
#endif
            int reuse = 1;
            setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = INADDR_ANY;
            addr.sin_port = htons(config_.tcpPort);
            if (bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 || listen(s, 4) != 0)
            {
                Stop();
                return false;
            }
        }

        running_.store(true);
        udpThread_ = std::thread(&VrHostServer::UdpLoop, this);
        tcpThread_ = std::thread(&VrHostServer::TcpLoop, this);
        SIM_LOG_INFO("VrHostServer listening on UDP :" << config_.udpPort << " / TCP :" << config_.tcpPort);
        return true;
    }

    void VrHostServer::Stop()
    {
        running_.store(false);

        // Join all worker threads BEFORE closing socket handles so no thread is ever
        // inside recvfrom/select/recv when closesocket() executes (prevents Windows STATUS_INVALID_HANDLE).
        if (udpThread_.joinable()) udpThread_.join();
        if (tcpThread_.joinable()) tcpThread_.join();

        std::vector<std::thread> toJoin;
        {
            std::lock_guard<std::mutex> lk(tcpClientsMutex_);
            toJoin.swap(clientThreads_);
        }
        for (auto& t : toJoin)
        {
            if (t.joinable()) t.join();
        }
        {
            std::lock_guard<std::mutex> lk(tcpClientsMutex_);
            for (uintptr_t cs : activeClientSockets_)
            {
                CloseSock(cs);
            }
            activeClientSockets_.clear();
        }

        CloseSock(udpSocket_.exchange(~0ULL));
        CloseSock(tcpListenSocket_.exchange(~0ULL));
    }

    void VrHostServer::SetSessionManifest(const SessionManifestPacket& manifest)
    {
        std::lock_guard<std::mutex> lk(manifestMutex_);
        manifest_ = manifest;
        encodedManifest_ = EncodeSessionManifest(manifest_);
    }

    void VrHostServer::RegisterAssetFile(const std::string& logicalId, const std::string& absoluteDiskPath)
    {
        std::lock_guard<std::mutex> lk(manifestMutex_);
        assetPaths_[logicalId] = absoluteDiskPath;
    }

    void VrHostServer::BroadcastWorldDelta(const WorldDeltaPacket& delta)
    {
        const uintptr_t uSock = udpSocket_.load();
        if (!running_.load() || uSock == ~0ULL) return;
        std::vector<UdpPeer> peersCopy;
        {
            const double now = NowMonotonicS();
            std::lock_guard<std::mutex> lk(peersMutex_);
            udpPeers_.erase(
                std::remove_if(udpPeers_.begin(), udpPeers_.end(),
                    [now](const UdpPeer& p) { return (now - p.lastSeenS) > 10.0; }),
                udpPeers_.end());
            peersCopy = udpPeers_;
        }
        if (peersCopy.empty()) return;

        const std::vector<uint8_t> encoded = EncodeWorldDelta(delta);
        for (const auto& peer : peersCopy)
        {
            sockaddr_in dst{};
            dst.sin_family = AF_INET;
            dst.sin_addr.s_addr = peer.ipv4NetworkOrder;
            dst.sin_port = peer.portNetworkOrder;
#if defined(_WIN32)
            const int n = sendto(static_cast<SOCKET>(uSock),
                reinterpret_cast<const char*>(encoded.data()),
                static_cast<int>(encoded.size()), 0,
                reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
#else
            const ssize_t n = sendto(static_cast<int>(uSock),
                encoded.data(), encoded.size(), 0,
                reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
#endif
            if (n > 0)
            {
                deltasSent_.fetch_add(1, std::memory_order_relaxed);
                bytesSent_.fetch_add(static_cast<uint64_t>(n), std::memory_order_relaxed);
            }
        }
    }

    bool VrHostServer::PopClientControl(ClientControlPacket& outCmd)
    {
        std::lock_guard<std::mutex> lk(controlMutex_);
        if (pendingControls_.empty()) return false;
        outCmd = pendingControls_.front();
        pendingControls_.pop();
        return true;
    }

    VrHostStats VrHostServer::GetStats() const
    {
        VrHostStats st{};
        st.running = running_.load();
        st.deltasSent = deltasSent_.load();
        st.bytesSent = bytesSent_.load();
        st.controlsReceived = controlsReceived_.load();
        {
            std::lock_guard<std::mutex> lk(peersMutex_);
            st.connectedClients = static_cast<uint32_t>(udpPeers_.size());
            st.lastClientAddress = lastClientAddr_;
        }
        return st;
    }

    void VrHostServer::UdpLoop()
    {
        uint8_t buf[1024]{};
        while (running_.load())
        {
            const uintptr_t uSock = udpSocket_.load();
            if (uSock == ~0ULL) break;
            sockaddr_in from{};
            SockLenT fromLen = sizeof(from);
#if defined(_WIN32)
            const int n = recvfrom(static_cast<SOCKET>(uSock),
                reinterpret_cast<char*>(buf), sizeof(buf), 0,
                reinterpret_cast<sockaddr*>(&from), &fromLen);
#else
            const ssize_t n = recvfrom(static_cast<int>(uSock),
                buf, sizeof(buf), 0,
                reinterpret_cast<sockaddr*>(&from), &fromLen);
#endif
            if (n <= 0) continue;

            const std::string_view msg(reinterpret_cast<const char*>(buf), static_cast<size_t>(n));
            if (msg.rfind("BSVR_DISCOVER", 0) == 0 || msg.rfind("BSVR_SUB", 0) == 0)
            {
                char ipStr[INET_ADDRSTRLEN]{};
                inet_ntop(AF_INET, &from.sin_addr, ipStr, sizeof(ipStr));
                const double now = NowMonotonicS();
                {
                    std::lock_guard<std::mutex> lk(peersMutex_);
                    lastClientAddr_ = ipStr;
                    bool found = false;
                    for (auto& p : udpPeers_)
                    {
                        if (p.ipv4NetworkOrder == from.sin_addr.s_addr && p.portNetworkOrder == from.sin_port)
                        {
                            p.lastSeenS = now;
                            found = true;
                            break;
                        }
                    }
                    if (!found)
                    {
                        udpPeers_.push_back(UdpPeer{ from.sin_addr.s_addr, from.sin_port, now });
                    }
                }

                if (msg.rfind("BSVR_DISCOVER", 0) == 0)
                {
                    std::string fieldName, robotName;
                    {
                        std::lock_guard<std::mutex> lk(manifestMutex_);
                        fieldName = manifest_.fieldSeasonName;
                        robotName = manifest_.robotDisplayName;
                    }
                    const std::string reply = "BSVR_HOST|" + std::to_string(config_.tcpPort)
                        + "|" + fieldName + "|" + robotName;
#if defined(_WIN32)
                    sendto(static_cast<SOCKET>(uSock), reply.data(), static_cast<int>(reply.size()), 0,
                        reinterpret_cast<const sockaddr*>(&from), sizeof(from));
#else
                    sendto(static_cast<int>(uSock), reply.data(), reply.size(), 0,
                        reinterpret_cast<const sockaddr*>(&from), sizeof(from));
#endif
                }
            }
            else
            {
                ClientControlPacket cmd{};
                if (DecodeClientControl(buf, static_cast<size_t>(n), cmd))
                {
                    std::lock_guard<std::mutex> lk(controlMutex_);
                    pendingControls_.push(cmd);
                    controlsReceived_.fetch_add(1, std::memory_order_relaxed);
                }
            }
        }
    }

    void VrHostServer::TcpLoop()
    {
        while (running_.load())
        {
            const uintptr_t lSock = tcpListenSocket_.load();
            if (lSock == ~0ULL) break;
            fd_set readSet;
            FD_ZERO(&readSet);
#if defined(_WIN32)
            FD_SET(static_cast<SOCKET>(lSock), &readSet);
            const int nfds = 0;
#else
            FD_SET(static_cast<int>(lSock), &readSet);
            const int nfds = static_cast<int>(lSock) + 1;
#endif
            timeval tv{ 0, 50000 };
            const int ready = select(nfds, &readSet, nullptr, nullptr, &tv);
            if (ready <= 0) continue;

            sockaddr_in peer{};
            SockLenT peerLen = sizeof(peer);
#if defined(_WIN32)
            SOCKET c = accept(static_cast<SOCKET>(lSock), reinterpret_cast<sockaddr*>(&peer), &peerLen);
            if (c == INVALID_SOCKET) continue;
            DWORD cliTimeoutMs = 100;
            setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&cliTimeoutMs), sizeof(cliTimeoutMs));
            uintptr_t cs = static_cast<uintptr_t>(c);
#else
            int c = accept(static_cast<int>(lSock), reinterpret_cast<sockaddr*>(&peer), &peerLen);
            if (c < 0) continue;
            timeval cliTv{ 0, 100000 };
            setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &cliTv, sizeof(cliTv));
            uintptr_t cs = static_cast<uintptr_t>(c);
#endif
            char ipStr[INET_ADDRSTRLEN]{};
            inet_ntop(AF_INET, &peer.sin_addr, ipStr, sizeof(ipStr));
            std::lock_guard<std::mutex> lk(tcpClientsMutex_);
            if (!running_.load()) { CloseSock(cs); break; }
            activeClientSockets_.push_back(cs);
            clientThreads_.emplace_back(&VrHostServer::HandleTcpClient, this, cs, std::string(ipStr));
        }
    }

    void VrHostServer::HandleTcpClient(uintptr_t clientSock, std::string peerAddr)
    {
        SIM_LOG_INFO("VrHostServer: Standalone Quest TCP client connected from " << peerAddr);
        while (running_.load())
        {
            uint8_t hdr[5]{};
            if (!RecvAll(clientSock, hdr, sizeof(hdr), running_)) break;
            const auto type = static_cast<TcpMsgType>(hdr[0]);
            uint32_t payloadLen = 0;
            std::memcpy(&payloadLen, hdr + 1, 4);
            if (payloadLen > 16u * 1024u * 1024u) break;

            std::vector<uint8_t> payload(payloadLen);
            if (payloadLen > 0 && !RecvAll(clientSock, payload.data(), payloadLen, running_)) break;

            if (type == TcpMsgType::Hello)
            {
                std::vector<uint8_t> man;
                {
                    std::lock_guard<std::mutex> lk(manifestMutex_);
                    man = encodedManifest_;
                }
                if (!SendFramedTcp(clientSock, TcpMsgType::SessionManifest, man)) break;
            }
            else if (type == TcpMsgType::AssetRequest)
            {
                const std::string logicalId(reinterpret_cast<const char*>(payload.data()), payload.size());
                std::string diskPath;
                {
                    std::lock_guard<std::mutex> lk(manifestMutex_);
                    auto it = assetPaths_.find(logicalId);
                    if (it != assetPaths_.end()) diskPath = it->second;
                }
                std::vector<uint8_t> fileBytes;
                if (!diskPath.empty())
                {
                    std::ifstream in(diskPath, std::ios::binary | std::ios::ate);
                    if (in)
                    {
                        const auto sz = in.tellg();
                        if (sz > 0 && sz < 128LL * 1024 * 1024)
                        {
                            fileBytes.resize(static_cast<size_t>(sz));
                            in.seekg(0);
                            in.read(reinterpret_cast<char*>(fileBytes.data()), sz);
                        }
                    }
                }
                if (!SendFramedTcp(clientSock, TcpMsgType::AssetChunk, fileBytes)) break;
            }
            else if (type == TcpMsgType::ClientControl)
            {
                ClientControlPacket cmd{};
                if (DecodeClientControl(payload.data(), payload.size(), cmd))
                {
                    std::lock_guard<std::mutex> lk(controlMutex_);
                    pendingControls_.push(cmd);
                    controlsReceived_.fetch_add(1, std::memory_order_relaxed);
                }
            }
            else if (type == TcpMsgType::Ping)
            {
                if (!SendFramedTcp(clientSock, TcpMsgType::Ping, {})) break;
            }
        }
        bool shouldClose = false;
        {
            std::lock_guard<std::mutex> lk(tcpClientsMutex_);
            auto it = std::find(activeClientSockets_.begin(), activeClientSockets_.end(), clientSock);
            if (it != activeClientSockets_.end())
            {
                activeClientSockets_.erase(it);
                shouldClose = true;
            }
        }
        if (shouldClose) CloseSock(clientSock);
    }
}
