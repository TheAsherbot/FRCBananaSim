#include "Bridge/SharedMemoryBridge.h"
#include "Bridge/SimDeviceDispatcher.h"
#include "Telemetry/SliceProfileStats.h"
#include <chrono>
#include <cstring>
#include <thread>
#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#endif
namespace FRCBananaSim::Bridge {
namespace {
uint64_t NowNs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}
std::string PosixName(const std::string& name) {
    std::string out = "/";
    for (char c : name) out += (c == '\\' || c == '/') ? '_' : c;
    return out;
}
}
SharedMemoryBridge::SharedMemoryBridge(std::string name) : name_(std::move(name)) {}
SharedMemoryBridge::~SharedMemoryBridge() { Stop(); }
bool SharedMemoryBridge::Start() {
    if (state_) return true;
#if defined(_WIN32)
    mapping_ = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0,
        static_cast<DWORD>(sizeof(Shared::State)), name_.c_str());
    if (!mapping_) return false;
    creator_ = GetLastError() != ERROR_ALREADY_EXISTS;
    state_ = static_cast<Shared::State*>(MapViewOfFile(mapping_, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(Shared::State)));
    if (!state_) { Stop(); return false; }
#else
    std::string posixName = PosixName(name_);
    fd_ = shm_open(posixName.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    creator_ = fd_ >= 0;
    if (fd_ < 0) fd_ = shm_open(posixName.c_str(), O_RDWR, 0600);
    if (fd_ < 0) return false;
    if (creator_ && ftruncate(fd_, sizeof(Shared::State)) != 0) { Stop(); return false; }
    void* mem = mmap(nullptr, sizeof(Shared::State), PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (mem == MAP_FAILED) { Stop(); return false; }
    state_ = static_cast<Shared::State*>(mem);
#endif
    if (creator_ || state_->magic != Shared::kMagic || state_->version != Shared::kVersion ||
        state_->size != sizeof(Shared::State)) {
        new (state_) Shared::State();
    }
    state_->serverHeartbeatNs.store(NowNs(), std::memory_order_release);
    return true;
}
void SharedMemoryBridge::Stop() {
    if (wasConnected_.exchange(false))
        ++sessionEpoch_;
    dsFlags_ = 0;
    // Release dispatcher ownership so the WebSocket fallback can claim
    // it; never reset a dispatcher another transport owns.
    if (dispatcher_ && dispatcher_->ActiveTransport() == Transport::SharedMemory)
        dispatcher_->SetActiveTransport(Transport::None);
#if defined(_WIN32)
    if (state_) UnmapViewOfFile(state_);
    if (mapping_) CloseHandle(mapping_);
    mapping_ = nullptr;
#else
    if (state_) munmap(state_, sizeof(Shared::State));
    if (fd_ >= 0) close(fd_);
    if (creator_) shm_unlink(PosixName(name_).c_str());
    fd_ = -1;
#endif
    state_ = nullptr;
    creator_ = false;
}
bool SharedMemoryBridge::IsClientConnectedAt(uint64_t nowNs) const {
    bool connected = false;
    if (state_) {
        uint64_t heartbeat = state_->clientHeartbeatNs.load(std::memory_order_acquire);
        connected = heartbeat != 0 && nowNs >= heartbeat && nowNs - heartbeat < 250'000'000ULL;
    }
    if (wasConnected_.exchange(connected) != connected)
        ++sessionEpoch_; // new session, or old one went silent
    return connected;
}
bool SharedMemoryBridge::IsClientConnected() const {
    return IsClientConnectedAt(NowNs());
}
uint64_t SharedMemoryBridge::ClientDroppedCommands() const {
    return state_ ? state_->clientDroppedCommands.load(std::memory_order_acquire) : 0;
}
uint64_t SharedMemoryBridge::ClientAmbiguousDevices() const {
    return state_ ? state_->clientAmbiguousDevices.load(std::memory_order_acquire) : 0;
}
bool SharedMemoryBridge::UpdateInputs(Control::SimInputs& inputs) {
    if (!state_ || !dispatcher_) return false;
    const uint64_t nowNs = NowNs();
    state_->serverHeartbeatNs.store(nowNs, std::memory_order_release);
    const bool connected = IsClientConnectedAt(nowNs);
    if (sessionEpoch_.load() != lastEpochSeen_) {
        // New extension session (or the old one went silent): retained
        // demands from the previous session are stale by definition.
        lastEpochSeen_ = sessionEpoch_.load();
        seenCommandSequence_ = 0;
        if (!connected) dsFlags_ = 0;
    }
    if (!connected) {
        // Client gone: release ownership (and retained commands) so
        // the WebSocket fallback may claim the dispatcher.
        if (dispatcher_->ActiveTransport() == Transport::SharedMemory)
            dispatcher_->SetActiveTransport(Transport::None);
        return false;
    }
    // Live client owns the dispatcher; this preempts WebSocket and
    // refreshes the shared lease even between command frames.
    dispatcher_->SetActiveTransport(Transport::SharedMemory);
    const bool prof = Telemetry::SliceProfiler::IsEnabled();
    auto& profStats = Telemetry::SliceProfiler::Mutable();
    {
        Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.shmReadNs);
        if (!Shared::Read(state_->commandSequence, state_->commands, commandFrameScratch_, seenCommandSequence_))
            return true; // connected, no new frame this tick
        dsFlags_ = commandFrameScratch_.dsFlags;
        matchTime_ = commandFrameScratch_.matchTime;
        allianceStation_ = commandFrameScratch_.allianceStation <= 5
            ? static_cast<Control::AllianceStation>(commandFrameScratch_.allianceStation)
            : Control::AllianceStation::Unknown;
        matchType_ = commandFrameScratch_.matchType <= 3 ? static_cast<Control::MatchType>(commandFrameScratch_.matchType)
                                           : Control::MatchType::None;
        gameSpecificMessage_.assign(commandFrameScratch_.gameSpecificMessage,
            strnlen(commandFrameScratch_.gameSpecificMessage, sizeof(commandFrameScratch_.gameSpecificMessage)));
        inputs.testMode = TestMode(); inputs.eStopped = EStopped();
        inputs.dsAttached = DriverStationAttached(); inputs.fmsAttached = FmsAttached();
        inputs.matchTimeValid = MatchTimeValid();
        if (inputs.matchTimeValid) inputs.matchTime = matchTime_;
        inputs.allianceStation = allianceStation_; inputs.matchType = matchType_;
        inputs.gameSpecificMessage = gameSpecificMessage_;
    }
    Telemetry::SliceProfiler::ScopedNs applyScope(prof, profStats.dispatcherApplyCmdsNs);
    return dispatcher_->ApplySharedCommands(commandFrameScratch_, inputs);
}
bool SharedMemoryBridge::IsClientLockstepEnabled() const {
    return state_ && state_->lockstepEnabled.load(std::memory_order_acquire) != 0;
}
bool SharedMemoryBridge::StepLockstepSync(uint64_t stepDurationNs, std::chrono::milliseconds timeout) {
    if (!IsClientLockstepEnabled()) return false;
    state_->simStepDurationNs.store(stepDurationNs, std::memory_order_release);
    uint64_t seq = state_->simStepRequestSeq.fetch_add(1, std::memory_order_acq_rel) + 1;
    auto deadline = std::chrono::steady_clock::now() + timeout;
    while (state_->clientStepAckSeq.load(std::memory_order_acquire) < seq) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::yield();
    }
    return true;
}
void SharedMemoryBridge::SendOutputs(const Control::SimOutputs& outputs) {
    if (!state_ || !dispatcher_) return;
    // Publish only for a live client; a stale/absent extension must
    // not preempt or reset the WebSocket transport.
    const uint64_t nowNs = NowNs();
    if (!IsClientConnectedAt(nowNs)) return;
    state_->serverHeartbeatNs.store(nowNs, std::memory_order_release);
    const bool prof = Telemetry::SliceProfiler::IsEnabled();
    auto& profStats = Telemetry::SliceProfiler::Mutable();
    {
        Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.dispatcherBuildFeedbackNs);
        dispatcher_->BuildSharedFeedback(outputs, feedbackFrameScratch_); // claims/preempts
    }
    {
        Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.shmPublishNs);
        Shared::Publish(state_->feedbackSequence, state_->feedback, feedbackFrameScratch_);
    }
}
}
