#pragma once
#include "Bridge/SharedMemoryProtocol.h"
#include "Control/SimControlBoundary.h"
#include <memory>
#include <string>
namespace FRCBananaSim::Bridge {
class SimDeviceDispatcher;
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
    bool DriverStationEnabled() const { return (dsFlags_ & 1U) != 0; }
    bool Autonomous() const { return (dsFlags_ & 2U) != 0; }
    bool TestMode() const { return (dsFlags_ & 4U) != 0; }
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
