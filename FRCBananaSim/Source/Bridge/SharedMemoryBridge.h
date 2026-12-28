#pragma once
#include "Bridge/SharedMemoryProtocol.h"
#include "Control/SimControlBoundary.h"
#include <atomic>
#include <memory>
#include <string>
#include <chrono>
namespace FRCBananaSim::Bridge {
class SimDeviceDispatcher;
// Shared-memory transport endpoint. While the extension client is
// live this bridge owns the dispatcher (preempting WebSocket); when
// the client heartbeat goes stale or the bridge stops, ownership is
// released so the WebSocket fallback can claim it. See
// SimDeviceDispatcher::Transport.
class SharedMemoryBridge {
public:
    explicit SharedMemoryBridge(std::string name = Shared::kMappingName);
    ~SharedMemoryBridge();
    SharedMemoryBridge(const SharedMemoryBridge&) = delete;
    SharedMemoryBridge& operator=(const SharedMemoryBridge&) = delete;
    bool Start();
    void Stop();
    bool IsRunning() const { return state_ != nullptr; }
    bool IsClientConnected() const;
    // Monotonic session epoch, incremented whenever the extension
    // client connects or its heartbeat goes stale. Callers holding
    // SimInputs clear retained demands when it changes.
    uint64_t SessionEpoch() const { return sessionEpoch_.load(); }
    void SetDispatcher(std::shared_ptr<SimDeviceDispatcher> dispatcher) { dispatcher_ = std::move(dispatcher); }
    bool UpdateInputs(Control::SimInputs& inputs);
    void SendOutputs(const Control::SimOutputs& outputs);
    // dsFlags bit3 is e-stop (see SharedMemoryProtocol.h); an e-stopped
    // robot is never enabled, matching the WebSocket bridge.
    bool EStopped() const { return (dsFlags_ & Shared::kDsEStop) != 0; }
    bool DriverStationEnabled() const { return (dsFlags_ & Shared::kDsEnabled) != 0 && !EStopped(); }
    bool Autonomous() const { return (dsFlags_ & Shared::kDsAutonomous) != 0; }
    bool TestMode() const { return (dsFlags_ & Shared::kDsTest) != 0; }
    bool DriverStationAttached() const { return (dsFlags_ & Shared::kDsAttached) != 0; }
    double MatchTime() const { return matchTime_; }
    bool MatchTimeValid() const { return (dsFlags_ & Shared::kDsMatchTimeValid) != 0; }
    Control::AllianceStation GetAllianceStation() const { return allianceStation_; }
    bool FmsAttached() const { return (dsFlags_ & Shared::kDsFmsAttached) != 0; }
    Control::MatchType GetMatchType() const { return matchType_; }
    const std::string& GameSpecificMessage() const { return gameSpecificMessage_; }
    bool IsClientLockstepEnabled() const;
    bool StepLockstepSync(uint64_t stepDurationNs, std::chrono::milliseconds timeout);
    // Extension-side loss accounting from the shared state.
    uint64_t ClientDroppedCommands() const;
    uint64_t ClientAmbiguousDevices() const;
    Shared::State* StateForTest() { return state_; }
private:
    bool IsClientConnectedAt(uint64_t nowNs) const;
    std::string name_;
    Shared::State* state_ = nullptr;
    void* mapping_ = nullptr;
    int fd_ = -1;
    bool creator_ = false;
    uint64_t seenCommandSequence_ = 0;
    uint32_t dsFlags_ = 0;
    double matchTime_ = -1.0;
    Control::AllianceStation allianceStation_ = Control::AllianceStation::Unknown;
    Control::MatchType matchType_ = Control::MatchType::None;
    std::string gameSpecificMessage_;
    Shared::CommandFrame commandFrameScratch_{};
    Shared::FeedbackFrame feedbackFrameScratch_{};
    // Mutable: heartbeat transitions are detected in the const
    // IsClientConnected() so PollTransports sees the new epoch
    // before polling fresh commands into cleared inputs.
    mutable std::atomic<bool> wasConnected_{false};
    mutable std::atomic<uint64_t> sessionEpoch_{0};
    uint64_t lastEpochSeen_ = 0;
    std::shared_ptr<SimDeviceDispatcher> dispatcher_;
};
}
