#pragma once
#include "Bridge/SharedMemoryProtocol.h"
#include "Control/SimControlBoundary.h"
#include <memory>
#include <string>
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
    // Extension-side loss accounting from the shared state.
    uint64_t ClientDroppedCommands() const;
    uint64_t ClientAmbiguousDevices() const;
    Shared::State* StateForTest() { return state_; }
private:
    std::string name_;
    Shared::State* state_ = nullptr;
    void* mapping_ = nullptr;
    int fd_ = -1;
    bool creator_ = false;
    uint64_t seenCommandSequence_ = 0;
    uint32_t dsFlags_ = 0;
    std::shared_ptr<SimDeviceDispatcher> dispatcher_;
};
}
