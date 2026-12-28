/**
 * @file VrClientSession.h
 * @brief Standalone Quest LAN client connecting to a PC VrHostServer (UDP delta subscriber + TCP manifest/controls).
 */

#pragma once

#include "VR/VrNetProtocol.h"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

namespace FRCBananaSim::VR::Net
{
    struct DiscoveredHost
    {
        std::string ip;
        uint16_t tcpPort = kDefaultTcpPort;
        std::string fieldName;
        std::string robotName;
    };

    class VrClientSession
    {
    public:
        VrClientSession() = default;
        ~VrClientSession();

        VrClientSession(const VrClientSession&) = delete;
        VrClientSession& operator=(const VrClientSession&) = delete;

        /// Sends a single LAN UDP discovery broadcast and waits up to timeoutMs for a PC VrHostServer reply.
        static bool DiscoverHost(DiscoveredHost& outHost, uint16_t udpPort = kDefaultUdpPort, int timeoutMs = 400);

        bool Connect(const std::string& hostIp, uint16_t udpPort = kDefaultUdpPort, uint16_t tcpPort = kDefaultTcpPort);
        void Disconnect();

        bool IsConnected() const { return connected_.load(); }
        bool HasManifest() const { return hasManifest_.load(); }
        SessionManifestPacket GetManifest() const;

        /// Copies the latest received WorldDeltaPacket (returns false if none received yet).
        bool GetLatestWorldDelta(WorldDeltaPacket& outDelta) const;

        /// Requests an asset file by logicalId over TCP (for caching .glb / field.json on Quest storage).
        bool FetchAsset(const std::string& logicalId, std::vector<uint8_t>& outBytes);

        /// Sends a reliable control command back to the PC Host (e.g., Solo-HUD Start Match / mode switch).
        bool SendControl(const ClientControlPacket& cmd);

    private:
        void UdpRecvLoop();

        std::atomic<bool> connected_{ false };
        std::atomic<bool> hasManifest_{ false };
        std::string hostIp_;
        uint16_t udpPort_ = kDefaultUdpPort;
        uint16_t tcpPort_ = kDefaultTcpPort;

        std::atomic<uintptr_t> udpSocket_{ ~0ULL };
        std::atomic<uintptr_t> tcpSocket_{ ~0ULL };
        std::mutex tcpMutex_;

        std::thread udpThread_;

        mutable std::mutex dataMutex_;
        SessionManifestPacket manifest_;
        WorldDeltaPacket latestDelta_;
        bool hasDelta_ = false;
    };
}
