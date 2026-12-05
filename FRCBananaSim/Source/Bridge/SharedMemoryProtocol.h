#pragma once
#include <atomic>
#include <cstdint>
#include <cstring>
namespace FRCBananaSim::Bridge::Shared {
inline constexpr uint32_t kMagic = 0x42414e41; // BANA
inline constexpr uint32_t kVersion = 1;
inline constexpr uint32_t kMaxDevices = 128;
inline constexpr const char* kMappingName = "Local\\BananaSimSharedStateV1";
enum class DeviceKind : uint32_t { Unknown=0, TalonFX=1, CANcoder=2, Pigeon2=3, SparkMax=4, NavX=5, DutyCycleEncoder=6 };
struct CommandEntry {
    DeviceKind kind = DeviceKind::Unknown;
    uint32_t id = 0;
    uint32_t flags = 0; // bit0 present, bit1 brake mode valid, bit2 brake
    uint32_t reserved = 0;
    double motorVoltage = 0.0;
    double dutyCycle = 0.0;
};
struct FeedbackEntry {
    DeviceKind kind = DeviceKind::Unknown;
    uint32_t id = 0;
    uint32_t flags = 0; // bit0 present, bit1 forward limit, bit2 reverse limit
    uint32_t reserved = 0;
    double supplyVoltage = 12.6;
    double rawPositionRot = 0.0;
    double velocityRps = 0.0;
    double currentA = 0.0;
    double yawDeg = 0.0;
    double pitchDeg = 0.0;
    double rollDeg = 0.0;
    double yawRateDegS = 0.0;
    double accelXG = 0.0;
    double accelYG = 0.0;
    double accelZG = 0.0;
};
struct CommandFrame {
    uint32_t count = 0;
    uint32_t dsFlags = 0; // bit0 enabled bit1 autonomous bit2 test bit3 estop bit4 ds attached
    CommandEntry entries[kMaxDevices]{};
};
struct FeedbackFrame {
    uint32_t count = 0;
    uint32_t reserved = 0;
    double batteryVoltage = 12.6;
    FeedbackEntry entries[kMaxDevices]{};
};
struct State {
    uint32_t magic = kMagic;
    uint32_t version = kVersion;
    uint32_t size = sizeof(State);
    uint32_t reserved = 0;
    std::atomic<uint64_t> commandSequence{0};
    std::atomic<uint64_t> feedbackSequence{0};
    std::atomic<uint64_t> clientHeartbeatNs{0};
    std::atomic<uint64_t> serverHeartbeatNs{0};
    CommandFrame commands{};
    FeedbackFrame feedback{};
};
static_assert(std::atomic<uint64_t>::is_always_lock_free);
template <typename Frame>
inline void Publish(std::atomic<uint64_t>& sequence, Frame& slot, const Frame& frame) {
    sequence.fetch_add(1, std::memory_order_acq_rel); // odd: writing
    std::atomic_thread_fence(std::memory_order_release);
    std::memcpy(&slot, &frame, sizeof(Frame));
    std::atomic_thread_fence(std::memory_order_release);
    sequence.fetch_add(1, std::memory_order_release); // even: complete
}
template <typename Frame>
inline bool Read(const std::atomic<uint64_t>& sequence, const Frame& slot, Frame& out, uint64_t& seen) {
    for (int attempt = 0; attempt < 100; ++attempt) {
        uint64_t before = sequence.load(std::memory_order_acquire);
        if (before == seen || (before & 1ULL)) {
            if (before == seen) return false;
            continue;
        }
        std::memcpy(&out, &slot, sizeof(Frame));
        std::atomic_thread_fence(std::memory_order_acquire);
        uint64_t after = sequence.load(std::memory_order_acquire);
        if (before == after) { seen = after; return true; }
    }
    return false;
}
} // namespace
