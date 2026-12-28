/**
 * @file NetworkHalBridge.h
 * @brief Wireless LAN UDP binary transport carrying SharedMemoryProtocol v4 CommandFrame / FeedbackFrame
 *        between halsim_bananasim.dll (BANANASIM_NET_HOST=<ip[:port]>) and a Standalone Quest or remote VR PC.
 */

#pragma once

#include "Bridge/SharedMemoryProtocol.h"
#include "Control/SimControlBoundary.h"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace FRCBananaSim::Bridge
{
    class SimDeviceDispatcher;

    namespace NetHal
    {
        inline constexpr uint32_t kMagic = 0x424E4834; // "BNH4"
        inline constexpr uint16_t kVersion = Shared::kVersion; // 4
        inline constexpr uint16_t kDefaultPort = 3310;

        enum class PacketType : uint8_t
        {
            CommandFrame = 1,
            FeedbackFrame = 2
        };

        struct WireHeader
        {
            uint32_t magic = kMagic;
            uint16_t version = kVersion;
            uint8_t type = 0;
            uint8_t reserved = 0;
            uint64_t seq = 0;
        };

        std::vector<uint8_t> EncodeCommandPacket(uint64_t seq, const Shared::CommandFrame& frame);
        bool DecodeCommandPacket(const uint8_t* data, size_t len, uint64_t& outSeq, Shared::CommandFrame& outFrame);

        std::vector<uint8_t> EncodeFeedbackPacket(uint64_t seq, const Shared::FeedbackFrame& frame);
        bool DecodeFeedbackPacket(const uint8_t* data, size_t len, uint64_t& outSeq, Shared::FeedbackFrame& outFrame);
    } // namespace NetHal

    /**
     * @class NetworkHalBridge
     * @brief Receives binary v4 CommandFrames over LAN UDP from halsim_bananasim.dll and sends back
     *        FeedbackFrames at simulation rate, matching SharedMemoryBridge's freshness and dispatcher contract.
     */
    class NetworkHalBridge
    {
    public:
        explicit NetworkHalBridge(uint16_t listenPort = NetHal::kDefaultPort);
        ~NetworkHalBridge();

        NetworkHalBridge(const NetworkHalBridge&) = delete;
        NetworkHalBridge& operator=(const NetworkHalBridge&) = delete;

        bool Start();
        void Stop();
        bool IsRunning() const { return running_.load(); }
        bool IsClientConnected() const;
        uint64_t SessionEpoch() const { return sessionEpoch_.load(); }

        void SetDispatcher(std::shared_ptr<SimDeviceDispatcher> dispatcher) { dispatcher_ = std::move(dispatcher); }

        bool UpdateInputs(Control::SimInputs& inputs);
        void SendOutputs(const Control::SimOutputs& outputs);

        bool EStopped() const { return (dsFlags_ & Shared::kDsEStop) != 0; }
        bool DriverStationEnabled() const { return (dsFlags_ & Shared::kDsEnabled) != 0 && !EStopped(); }
        bool Autonomous() const { return (dsFlags_ & Shared::kDsAutonomous) != 0; }
        bool TestMode() const { return (dsFlags_ & Shared::kDsTest) != 0; }
        bool DriverStationAttached() const { return (dsFlags_ & Shared::kDsAttached) != 0; }
        double MatchTime() const { return matchTime_; }
        bool MatchTimeValid() const { return (dsFlags_ & Shared::kDsMatchTimeValid) != 0; }
        Control::AllianceStation GetAllianceStation() const { return allianceStation_; }
        std::string PeerAddress() const;

    private:
        void RecvLoop();
        bool IsClientConnectedAt(uint64_t nowNs) const;

        uint16_t port_ = NetHal::kDefaultPort;
        std::atomic<bool> running_{ false };
        std::atomic<uintptr_t> socket_{ ~0ULL };
        std::thread recvThread_;

        mutable std::mutex stateMutex_;
        Shared::CommandFrame latestCommand_{};
        uint64_t latestCommandSeq_ = 0;
        uint64_t consumedCommandSeq_ = 0;
        bool hasCommand_ = false;
        uint32_t peerIpv4Net_ = 0;
        uint16_t peerPortNet_ = 0;
        std::string peerAddress_;

        std::atomic<uint64_t> lastClientPacketNs_{ 0 };
        mutable std::atomic<bool> wasConnected_{ false };
        mutable std::atomic<uint64_t> sessionEpoch_{ 0 };
        uint64_t lastEpochSeen_ = 0;
        uint64_t feedbackSeq_ = 0;

        uint32_t dsFlags_ = 0;
        double matchTime_ = -1.0;
        Control::AllianceStation allianceStation_ = Control::AllianceStation::Unknown;
        Control::MatchType matchType_ = Control::MatchType::None;
        std::string gameSpecificMessage_;

        Shared::FeedbackFrame feedbackScratch_{};
        std::shared_ptr<SimDeviceDispatcher> dispatcher_;
    };
}
