#pragma once
// BananaSim shared-memory protocol, version 4. V4 adds full DS state
// (match time, alliance station, FMS, match type, game data) and
// lockstep coordination fields. Stale V3 DLLs fail by heartbeat/
// version mismatch; rebuild/recopy via build_dll.bat.
//
// V2 changes from V1 (no V1 compatibility path; the extension DLL and
// BananaSim are rebuilt and recopied together, and a stale V1 DLL now
// fails visibly by heartbeat absence instead of silently misrouting):
//  - SparkFlex and Pwm are distinct device kinds (V1 folded SparkFlex
//    into SparkMax and had no PWM path at all).
//  - Every entry carries a bus identity string. HALSim SimDevice names
//    do not encode a CAN bus, so the extension writes an empty bus
//    ("unknown") for commands and the dispatcher then requires a
//    unique (kind, id) binding, failing closed on cross-bus duplicates
//    instead of guessing. Feedback entries carry the binding's bus so
//    the extension can detect ambiguous duplicates the same way.
//  - PWM position/speed/pulse fields with presence flags, brake-mode
//    flags actually produced by the extension, and producer drop
//    counters: overflow past kMaxDevices is counted, never silent.
//  - No reserved/unused fields remain.
// V3: kCommandDemandValid distinguishes "device discovered, brake mode
// known, no voltage commanded yet" from an actual 0 V demand. Without
// it a brake-only entry forced 0 V over a live demand. The mapping
// name and version bump make a stale V2 DLL fail by heartbeat absence
// instead of silently never commanding motors; rebuild/recopy the DLL
// (build_dll.bat) together with BananaSim.
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string_view>
namespace FRCBananaSim::Bridge::Shared {
inline constexpr uint32_t kMagic = 0x42414e41; // BANA
inline constexpr uint32_t kVersion = 4;
inline constexpr uint32_t kMaxDevices = 128;
inline constexpr size_t kBusNameBytes = 16; // including NUL; longer names truncate
inline constexpr const char* kMappingName = "Local\\BananaSimSharedStateV4";
enum class DeviceKind : uint32_t {
    Unknown = 0, TalonFX = 1, CANcoder = 2, Pigeon2 = 3, SparkMax = 4,
    NavX = 5, DutyCycleEncoder = 6, SparkFlex = 7, Pwm = 8
};
// CommandEntry.flags bits.
inline constexpr uint32_t kCommandPresent = 1U << 0;
inline constexpr uint32_t kCommandBrakeValid = 1U << 1;
inline constexpr uint32_t kCommandBrake = 1U << 2;
inline constexpr uint32_t kCommandPwmPositionValid = 1U << 3;
inline constexpr uint32_t kCommandPwmSpeedValid = 1U << 4;
inline constexpr uint32_t kCommandPwmPulseValid = 1U << 5;
// Set only after the extension has seen an actual motorVoltage /
// Applied Output value for this entry. A present entry without it
// carries brake state only and must not touch the slot demand.
inline constexpr uint32_t kCommandDemandValid = 1U << 6;
// FeedbackEntry.flags bits.
inline constexpr uint32_t kFeedbackPresent = 1U << 0;
inline constexpr uint32_t kFeedbackForwardLimit = 1U << 1;
inline constexpr uint32_t kFeedbackReverseLimit = 1U << 2;
inline constexpr uint32_t kFeedbackConnected = 1U << 3;
// CommandFrame.dsFlags bits.
inline constexpr uint32_t kDsEnabled = 1U << 0;
inline constexpr uint32_t kDsAutonomous = 1U << 1;
inline constexpr uint32_t kDsTest = 1U << 2;
inline constexpr uint32_t kDsEStop = 1U << 3;
inline constexpr uint32_t kDsAttached = 1U << 4;
inline constexpr uint32_t kDsMatchTimeValid = 1U << 5;
inline constexpr uint32_t kDsFmsAttached = 1U << 6;
inline constexpr uint32_t kDsGameDataValid = 1U << 7;

inline void WriteBus(char (&dst)[kBusNameBytes], std::string_view bus) {
    std::memset(dst, 0, kBusNameBytes);
    const size_t n = bus.size() < kBusNameBytes - 1 ? bus.size() : kBusNameBytes - 1;
    std::memcpy(dst, bus.data(), n);
}
inline std::string_view ReadBus(const char (&src)[kBusNameBytes]) {
    size_t n = 0;
    while (n < kBusNameBytes && src[n] != '\0') ++n;
    return std::string_view(src, n);
}

struct CommandEntry {
    DeviceKind kind = DeviceKind::Unknown;
    uint32_t id = 0; // CAN id, or PWM channel for kind == Pwm
    uint32_t flags = 0;
    char bus[kBusNameBytes]{}; // empty = wire form carries no bus identity
    double motorVoltage = 0.0; // TalonFX device-frame applied volts
    double dutyCycle = 0.0;    // SparkMax/SparkFlex applied output [-1, 1]
    double pwmPosition = 0.5;  // valid when kCommandPwmPositionValid
    double pwmSpeed = 0.0;     // valid when kCommandPwmSpeedValid
    double pwmPulseUs = 1500.0; // valid when kCommandPwmPulseValid
};
struct FeedbackEntry {
    DeviceKind kind = DeviceKind::Unknown;
    uint32_t id = 0;
    uint32_t flags = 0;
    char bus[kBusNameBytes]{};
    double supplyVoltage = 12.6;
    double rawPositionRot = 0.0; // rotor (motor) / raw absolute (CANcoder) / duty-cycle position
    double velocityRps = 0.0;
    double currentA = 0.0;
    double yawDeg = 0.0; // NWU CCW-positive; extension negates for navX
    double pitchDeg = 0.0;
    double rollDeg = 0.0;
    double yawRateDegS = 0.0;
    double accelXG = 0.0;
    double accelYG = 0.0;
    double accelZG = 0.0;
};
struct CommandFrame {
    uint32_t count = 0; // entries in use; > kMaxDevices is malformed, rejected whole
    uint32_t dsFlags = 0;
    uint32_t droppedCount = 0; // producer-side entries dropped for overflow/ambiguity
    double matchTime = -1.0;
    uint8_t allianceStation = 255; // 0..5 Red1..Blue3, 255 unknown
    uint8_t matchType = 0;
    char gameSpecificMessage[16]{};
    CommandEntry entries[kMaxDevices]{};
};
struct FeedbackFrame {
    uint32_t count = 0;
    uint32_t droppedCount = 0; // bindings dropped for overflow past kMaxDevices
    double batteryVoltage = 12.6;
    FeedbackEntry entries[kMaxDevices]{};
};
struct State {
    uint32_t magic = kMagic;
    uint32_t version = kVersion;
    uint32_t size = sizeof(State);
    std::atomic<uint64_t> commandSequence{0};
    std::atomic<uint64_t> feedbackSequence{0};
    std::atomic<uint64_t> clientHeartbeatNs{0};
    std::atomic<uint64_t> serverHeartbeatNs{0};
    // Extension-side loss accounting, readable by BananaSim diagnostics.
    std::atomic<uint64_t> clientDroppedCommands{0};
    std::atomic<uint64_t> clientAmbiguousDevices{0};
    std::atomic<uint32_t> lockstepEnabled{0};
    std::atomic<uint64_t> simStepRequestSeq{0};
    std::atomic<uint64_t> simStepDurationNs{20000000ULL};
    std::atomic<uint64_t> clientStepAckSeq{0};
    CommandFrame commands{};
    FeedbackFrame feedback{};
};
static_assert(std::atomic<uint64_t>::is_always_lock_free);
template <typename Frame>
inline void Publish(std::atomic<uint64_t>& sequence, Frame& slot, const Frame& frame) {
    const size_t entryCount = frame.count <= kMaxDevices ? static_cast<size_t>(frame.count) : 0U;
    const size_t copyBytes = offsetof(Frame, entries) + entryCount * sizeof(frame.entries[0]);
    sequence.fetch_add(1, std::memory_order_acq_rel); // odd: writing
    std::atomic_thread_fence(std::memory_order_release);
    std::memcpy(&slot, &frame, copyBytes);
    std::atomic_thread_fence(std::memory_order_release);
    sequence.fetch_add(1, std::memory_order_release); // even: complete
}
template <typename Frame>
inline bool Read(const std::atomic<uint64_t>& sequence, const Frame& slot, Frame& out, uint64_t& seen) {
    constexpr size_t headerBytes = offsetof(Frame, entries);
    for (int attempt = 0; attempt < 100; ++attempt) {
        uint64_t before = sequence.load(std::memory_order_acquire);
        if (before == seen || (before & 1ULL)) {
            if (before == seen) return false;
            continue;
        }
        std::memcpy(&out, &slot, headerBytes);
        const uint32_t count = out.count;
        if (count > 0 && count <= kMaxDevices) {
            std::memcpy(out.entries, slot.entries,
                static_cast<size_t>(count) * sizeof(out.entries[0]));
        }
        std::atomic_thread_fence(std::memory_order_acquire);
        uint64_t after = sequence.load(std::memory_order_acquire);
        if (before == after) { seen = after; return true; }
    }
    return false;
}
} // namespace
