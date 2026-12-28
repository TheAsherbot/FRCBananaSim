/**
 * @file VrHostServer.h
 * @brief PC-side LAN host server streaming 90 Hz world/DS deltas (UDP) and manifests/controls (TCP)
 *        to Standalone Meta Quest clients while PC runs Jolt physics, HALSim, and FRC Driver Station.
 */

#pragma once

#include "VR/VrNetProtocol.h"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace FRCBananaSim::VR::Net
{
    struct VrHostConfig
    {
        uint16_t udpPort = kDefaultUdpPort;
        uint16_t tcpPort = kDefaultTcpPort;
    };

    struct VrHostStats
    {
        bool running = false;
        uint32_t connectedClients = 0;
        uint64_t deltasSent = 0;
        uint64_t bytesSent = 0;
        uint64_t controlsReceived = 0;
        std::string lastClientAddress;
    };

    class VrHostServer
    {
    public:
        explicit VrHostServer(const VrHostConfig& cfg = VrHostConfig{});
        ~VrHostServer();

        VrHostServer(const VrHostServer&) = delete;
        VrHostServer& operator=(const VrHostServer&) = delete;

        bool Start();
        void Stop();
        bool IsRunning() const { return running_.load(); }

        void SetSessionManifest(const SessionManifestPacket& manifest);
        void RegisterAssetFile(const std::string& logicalId, const std::string& absoluteDiskPath);

        /// Broadcasts a world + Driver Station delta snapshot to all connected Standalone Quest clients.
        void BroadcastWorldDelta(const WorldDeltaPacket& delta);

        /// Pops pending control commands sent from a Standalone Quest client (e.g. Solo-HUD buttons).
        bool PopClientControl(ClientControlPacket& outCmd);

        VrHostStats GetStats() const;

    private:
        struct UdpPeer
        {
            uint32_t ipv4NetworkOrder = 0;
            uint16_t portNetworkOrder = 0;
            double lastSeenS = 0.0;
        };

        void UdpLoop();
        void TcpLoop();
        void HandleTcpClient(uintptr_t clientSock, std::string peerAddr);

        VrHostConfig config_;
        std::atomic<bool> running_{ false };
        std::atomic<uintptr_t> udpSocket_{ ~0ULL };
        std::atomic<uintptr_t> tcpListenSocket_{ ~0ULL };

        std::thread udpThread_;
        std::thread tcpThread_;
        std::mutex tcpClientsMutex_;
        std::vector<uintptr_t> activeClientSockets_;
        std::vector<std::thread> clientThreads_;

        mutable std::mutex manifestMutex_;
        SessionManifestPacket manifest_;
        std::vector<uint8_t> encodedManifest_;
        std::unordered_map<std::string, std::string> assetPaths_;

        mutable std::mutex peersMutex_;
        std::vector<UdpPeer> udpPeers_;
        std::string lastClientAddr_;

        mutable std::mutex controlMutex_;
        std::queue<ClientControlPacket> pendingControls_;

        std::atomic<uint64_t> deltasSent_{ 0 };
        std::atomic<uint64_t> bytesSent_{ 0 };
        std::atomic<uint64_t> controlsReceived_{ 0 };
    };
}
