// BananaSim HALSim extension shim.
//
// Loaded into the robot-code process by WPILib simulation. It discovers
// vendor SimDevices, copies motor/PWM/brake commands into BananaSim
// shared memory (protocol v4), and writes BananaSim feedback back into
// SimDevice inputs at 1 kHz. It deliberately resolves WPILib HAL
// symbols at runtime so the DLL has no link-time WPILib dependency and
// works for Java and C++ robot code.
//
// Identity: HALSim SimDevice names carry kind + CAN id but no CAN bus,
// so command entries write an empty bus and BananaSim requires a
// unique (kind, id) binding. If two distinct SimDevices claim the same
// kind+id here, or one feedback frame carries duplicate kind+id
// entries on different buses, that device is ambiguous: commands and
// feedback for it are dropped and counted in the shared state instead
// of being guessed. Overflow past the protocol device maximum is
// counted the same way; nothing overwrites another device silently.
#include "Bridge/SharedMemoryProtocol.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#else
#include <arpa/inet.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace {
using namespace FRCBananaSim::Bridge::Shared;
using SimDeviceHandle = int32_t;
using SimValueHandle = int32_t;
// WPILib HAL_ValueType tags.
constexpr int32_t kHalBoolean = 0x01;
constexpr int32_t kHalDouble = 0x02;
constexpr int32_t kHalEnum = 0x04;
constexpr int32_t kHalInt = 0x08;
struct HalValue {
    union { int32_t v_boolean; int32_t v_enum; int32_t v_int; int64_t v_long; double v_double; } data;
    int32_t type;
};
using DeviceCallback = void (*)(const char*, void*, SimDeviceHandle);
using ValueCallback = void (*)(const char*, void*, SimValueHandle, int32_t, const HalValue*);

struct HalApi {
    int32_t (*registerDeviceCreated)(const char*, void*, DeviceCallback, int32_t) = nullptr;
    // Optional: when present, destroyed devices retire their command
    // entry instead of republishing their last demand forever.
    int32_t (*registerDeviceDestroyed)(const char*, void*, DeviceCallback, int32_t) = nullptr;
    int32_t (*registerValueCreated)(SimDeviceHandle, void*, ValueCallback, int32_t) = nullptr;
    int32_t (*registerValueChanged)(SimValueHandle, void*, ValueCallback, int32_t) = nullptr;
    void (*enumerateDevices)(const char*, void*, DeviceCallback) = nullptr;
    void (*enumerateValues)(SimDeviceHandle, void*, ValueCallback) = nullptr;
    void (*setValue)(SimValueHandle, const HalValue*) = nullptr;
    int32_t (*dsEnabled)() = nullptr;
    int32_t (*dsAutonomous)() = nullptr;
    int32_t (*dsTest)() = nullptr;
    int32_t (*dsEStop)() = nullptr;
    int32_t (*dsAttached)() = nullptr;
    double (*dsMatchTime)() = nullptr;
    int32_t (*dsAllianceStation)() = nullptr;
    int32_t (*dsFmsAttached)() = nullptr;
    void (*getMatchInfo)(void*) = nullptr;
    void (*pauseTiming)() = nullptr;
    void (*resumeTiming)() = nullptr;
    void (*stepTiming)(uint64_t) = nullptr;
    int32_t (*isTimingPaused)() = nullptr;
    // Optional PWM polling API (hal/simulation/PWMSim.h). Resolved
    // best-effort: when absent, PWM channels simply never appear in
    // the command frame and CAN devices are unaffected.
    int32_t (*pwmInitialized)(int32_t) = nullptr;
    double (*pwmPosition)(int32_t) = nullptr;
    double (*pwmSpeed)(int32_t) = nullptr;
    int32_t (*pwmValue)(int32_t) = nullptr; // raw pulse width, microseconds
};

HalApi g_hal;
State* g_state = nullptr;
void* g_mapping = nullptr;
int g_fd = -1;
std::atomic<bool> g_running{false};
std::thread g_thread;
std::mutex g_mutex;
CommandFrame g_commands{};
struct BoundValue { SimDeviceHandle device; SimValueHandle value; };
struct ValueDeviceCtx { std::string device; SimDeviceHandle handle = 0; };
std::unordered_map<std::string, std::vector<BoundValue>> g_values; // kind:id:subdevice|value -> handles
std::unordered_map<std::string, std::vector<SimDeviceHandle>> g_devices; // kind:id:subdevice -> handles
std::unordered_set<std::string> g_ambiguous; // kind:id:subdevice ambiguous across simulator buses
uint64_t g_droppedCommands = 0;
uint64_t g_seenFeedback = 0;

// Optional Phase 5 Wireless LAN mode (BANANASIM_NET_HOST=<ip[:port]>, default port 3310).
// Uses the exact same binary wire header as Bridge::NetHal so robot code on a laptop
// can drive a Standalone Meta Quest or remote VR PC over Wi-Fi at 200-500 Hz.
constexpr uint32_t kNetHalMagic = 0x424E4834; // "BNH4"
struct NetHalWireHeader {
    uint32_t magic = kNetHalMagic;
    uint16_t version = kVersion;
    uint8_t type = 0;
    uint8_t reserved = 0;
    uint64_t seq = 0;
};
bool g_netMode = false;
uintptr_t g_netSock = ~0ULL;
sockaddr_in g_netPeer{};
uint64_t g_netCmdSeq = 0;
uint64_t g_netSeenFbSeq = 0;

void SendNetCommandLocked() {
    if (!g_netMode || g_netSock == ~0ULL) return;
    const uint32_t entryCount = g_commands.count <= kMaxDevices ? g_commands.count : 0u;
    const size_t bodyBytes = offsetof(CommandFrame, entries) +
        static_cast<size_t>(entryCount) * sizeof(CommandEntry);
    static thread_local std::vector<uint8_t> pkt;
    pkt.resize(sizeof(NetHalWireHeader) + bodyBytes);
    NetHalWireHeader hdr{};
    hdr.type = 1; // CommandFrame
    hdr.seq = ++g_netCmdSeq;
    std::memcpy(pkt.data(), &hdr, sizeof(hdr));
    std::memcpy(pkt.data() + sizeof(hdr), &g_commands, bodyBytes);
#if defined(_WIN32)
    sendto(static_cast<SOCKET>(g_netSock), reinterpret_cast<const char*>(pkt.data()),
        static_cast<int>(pkt.size()), 0, reinterpret_cast<const sockaddr*>(&g_netPeer), sizeof(g_netPeer));
#else
    sendto(static_cast<int>(g_netSock), pkt.data(), pkt.size(), 0,
        reinterpret_cast<const sockaddr*>(&g_netPeer), sizeof(g_netPeer));
#endif
}

bool PollNetFeedback(FeedbackFrame& out) {
    if (!g_netMode || g_netSock == ~0ULL) return false;
    static thread_local std::vector<uint8_t> buf(32768);
    bool gotAny = false;
    for (int i = 0; i < 8; ++i) {
        sockaddr_in from{};
#if defined(_WIN32)
        int fromLen = sizeof(from);
        int n = recvfrom(static_cast<SOCKET>(g_netSock), reinterpret_cast<char*>(buf.data()),
            static_cast<int>(buf.size()), 0, reinterpret_cast<sockaddr*>(&from), &fromLen);
#else
        socklen_t fromLen = sizeof(from);
        ssize_t n = recvfrom(static_cast<int>(g_netSock), buf.data(), buf.size(), 0,
            reinterpret_cast<sockaddr*>(&from), &fromLen);
#endif
        if (n <= 0) break;
        constexpr size_t kMinBody = offsetof(FeedbackFrame, entries);
        if (static_cast<size_t>(n) < sizeof(NetHalWireHeader) + kMinBody) continue;
        NetHalWireHeader hdr{};
        std::memcpy(&hdr, buf.data(), sizeof(hdr));
        if (hdr.magic != kNetHalMagic || hdr.version != kVersion || hdr.type != 2) continue;
        if (hdr.seq <= g_netSeenFbSeq) continue;
        FeedbackFrame tmp{};
        std::memcpy(&tmp, buf.data() + sizeof(hdr), kMinBody);
        if (tmp.count > kMaxDevices) continue;
        const size_t entryBytes = static_cast<size_t>(tmp.count) * sizeof(FeedbackEntry);
        if (static_cast<size_t>(n) < sizeof(hdr) + kMinBody + entryBytes) continue;
        if (entryBytes > 0) std::memcpy(tmp.entries, buf.data() + sizeof(hdr) + kMinBody, entryBytes);
        g_netSeenFbSeq = hdr.seq;
        out = tmp;
        gotAny = true;
    }
    return gotAny;
}

uint64_t NowNs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}
// Exact canonical SimDevice names only, with their real category
// prefixes ("CANMotor: Talon FX (v6)[0]",
// "CANEncoder:Talon FX (v6)[0]/Rotor Sensor",
// "CANEncoder:CANcoder (v6)[22]", "CANGyro:Pigeon 2 (v6)[24]",
// "DutyCycle:DutyCycleEncoder[0]"); bare forms are the same names
// without the category. No substring guessing. SparkFlex is distinct
// from SparkMax; the navX bracket id is honored as-is.
bool ParseDevice(const std::string& name, DeviceKind& kind, uint32_t& id) {
    std::string_view device(name);
    std::string_view category;
    for (std::string_view known : {"CANMotor:", "CANEncoder:", "CANGyro:", "SimDevice:", "DutyCycle:", "PWM:"}) {
        if (device.starts_with(known)) {
            category = known;
            device.remove_prefix(known.size());
            while (!device.empty() && device.front() == ' ') device.remove_prefix(1);
            break;
        }
    }
    size_t open = device.find('[');
    if (open == std::string_view::npos) return false;
    size_t close = device.find(']', open);
    if (close == std::string_view::npos || close == open + 1) return false;
    uint32_t parsedId = 0;
    for (size_t i = open + 1; i < close; ++i) {
        if (device[i] < '0' || device[i] > '9') return false;
        parsedId = parsedId * 10 + static_cast<uint32_t>(device[i] - '0');
        if (parsedId > 9999) return false;
    }
    std::string_view prefix = device.substr(0, open);
    std::string_view suffix = device.substr(close + 1);
    const bool rotorSensor = (suffix == "/Rotor Sensor");
    if (prefix == "Talon FX (v6)" && (suffix.empty() || rotorSensor)) kind = DeviceKind::TalonFX;
    else if (prefix == "CANcoder (v6)" && suffix.empty()) kind = DeviceKind::CANcoder;
    else if (prefix == "Pigeon 2 (v6)" && suffix.empty()) kind = DeviceKind::Pigeon2;
    else if (prefix == "SPARK MAX " && suffix.empty()) kind = DeviceKind::SparkMax;
    else if (prefix == "SPARK Flex " && suffix.empty()) kind = DeviceKind::SparkFlex;
    else if (prefix == "navX-Sensor" && suffix.empty()) kind = DeviceKind::NavX;
    else if (prefix == "DutyCycleEncoder" && suffix.empty()) kind = DeviceKind::DutyCycleEncoder;
    else if (prefix == "PWM" && suffix.empty()) kind = DeviceKind::Pwm;
    else return false;
    if (category == "CANMotor:" && !(kind == DeviceKind::TalonFX && !rotorSensor)) return false;
    if (category == "CANEncoder:" &&
        !((kind == DeviceKind::TalonFX && rotorSensor) || kind == DeviceKind::CANcoder)) return false;
    if (category == "CANGyro:" && kind != DeviceKind::Pigeon2) return false;
    if (category == "SimDevice:" && kind != DeviceKind::SparkMax &&
        kind != DeviceKind::SparkFlex && kind != DeviceKind::NavX) return false;
    if (category == "DutyCycle:" && kind != DeviceKind::DutyCycleEncoder) return false;
    if (category == "PWM:" && kind != DeviceKind::Pwm) return false;
    id = parsedId;
    return true;
}
std::string DeviceKey(DeviceKind kind, uint32_t id, bool rotorSensor) {
    return std::to_string(static_cast<int>(kind)) + ":" + std::to_string(id) +
           (rotorSensor ? ":rotor" : ":main");
}
std::string ValueKey(DeviceKind kind, uint32_t id, bool rotorSensor, const std::string& value) {
    return DeviceKey(kind, id, rotorSensor) + "|" + value;
}
bool IsAmbiguousLocked(DeviceKind kind, uint32_t id, bool rotorSensor) {
    return g_ambiguous.count(DeviceKey(kind, id, rotorSensor)) != 0;
}
void NoteDroppedLocked() {
    ++g_droppedCommands;
    if (g_state)
        g_state->clientDroppedCommands.store(g_droppedCommands, std::memory_order_release);
}
struct HalMatchInfo { char eventName[64]; int32_t matchType; int32_t matchNumber; int32_t replayNumber; char gameSpecificMessage[64]; };
void PublishCommandsLocked() {
    if (!g_state && !g_netMode) return;
    g_commands.dsFlags =
        (g_hal.dsEnabled && g_hal.dsEnabled() ? kDsEnabled : 0U) |
        (g_hal.dsAutonomous && g_hal.dsAutonomous() ? kDsAutonomous : 0U) |
        (g_hal.dsTest && g_hal.dsTest() ? kDsTest : 0U) |
        (g_hal.dsEStop && g_hal.dsEStop() ? kDsEStop : 0U) |
        (g_hal.dsAttached && g_hal.dsAttached() ? kDsAttached : 0U) |
        (g_hal.dsMatchTime ? kDsMatchTimeValid : 0U) |
        (g_hal.dsFmsAttached && g_hal.dsFmsAttached() ? kDsFmsAttached : 0U);
    g_commands.matchTime = g_hal.dsMatchTime ? g_hal.dsMatchTime() : -1.0;
    if (g_hal.dsAllianceStation) {
        int32_t id = g_hal.dsAllianceStation();
        g_commands.allianceStation = (id >= 1 && id <= 6) ? uint8_t(id - 1) : 255;
    } else g_commands.allianceStation = 255;
    g_commands.matchType = 0; g_commands.gameSpecificMessage[0] = '\0';
    if (g_hal.getMatchInfo) {
        HalMatchInfo info{}; g_hal.getMatchInfo(&info);
        if (info.matchType >= 0 && info.matchType <= 3) g_commands.matchType = uint8_t(info.matchType);
        std::strncpy(g_commands.gameSpecificMessage, info.gameSpecificMessage, 15);
        if (g_commands.gameSpecificMessage[0]) g_commands.dsFlags |= kDsGameDataValid;
    }
    g_commands.droppedCount = static_cast<uint32_t>(g_droppedCommands);
    if (g_netMode) {
        SendNetCommandLocked();
    } else if (g_state) {
        Publish(g_state->commandSequence, g_state->commands, g_commands);
        g_state->clientHeartbeatNs.store(NowNs(), std::memory_order_release);
    }
}
// Returns nullptr on overflow (counted); never overwrites another
// device's entry. Bus stays empty: SimDevice names carry no bus.
CommandEntry* CommandForLocked(DeviceKind kind, uint32_t id) {
    for (uint32_t i = 0; i < g_commands.count; ++i)
        if (g_commands.entries[i].kind == kind && g_commands.entries[i].id == id)
            return &g_commands.entries[i];
    if (g_commands.count >= kMaxDevices) {
        NoteDroppedLocked();
        return nullptr;
    }
    CommandEntry& entry = g_commands.entries[g_commands.count++];
    entry = CommandEntry{};
    entry.kind = kind;
    entry.id = id;
    entry.flags = kCommandPresent;
    return &entry;
}
bool HalValueAsBool(const HalValue* value, bool& out) {
    if (value->type == kHalBoolean) { out = value->data.v_boolean != 0; return true; }
    if (value->type == kHalEnum) { out = value->data.v_enum != 0; return true; }
    if (value->type == kHalInt) { out = value->data.v_int != 0; return true; }
    return false;
}
struct ValueContext { std::string device; std::string value; };
void OnValueChanged(const char* name, void* param, SimValueHandle, int32_t, const HalValue* value) {
    if (!param || !value) return;
    auto* ctx = static_cast<ValueContext*>(param);
    DeviceKind kind; uint32_t id;
    if (!ParseDevice(ctx->device, kind, id)) return;
    const bool rotor = ctx->device.ends_with("/Rotor Sensor");
    if (rotor) return; // rotor sensor carries feedback, not commands
    std::string key = name ? name : ctx->value;
    std::lock_guard<std::mutex> lock(g_mutex);
    if (IsAmbiguousLocked(kind, id, false)) {
        NoteDroppedLocked();
        return;
    }
    const bool isSpark = kind == DeviceKind::SparkMax || kind == DeviceKind::SparkFlex;
    if (value->type == kHalDouble && kind == DeviceKind::TalonFX && key == "motorVoltage") {
        if (CommandEntry* entry = CommandForLocked(kind, id)) {
            entry->motorVoltage = value->data.v_double;
            entry->flags |= kCommandDemandValid;
            PublishCommandsLocked();
        }
    } else if (value->type == kHalDouble && isSpark && key == "Applied Output") {
        if (CommandEntry* entry = CommandForLocked(kind, id)) {
            entry->dutyCycle = value->data.v_double;
            entry->flags |= kCommandDemandValid;
            PublishCommandsLocked();
        }
    } else if (value->type == kHalDouble && kind == DeviceKind::Pwm &&
               (key == "position" || key == "speed" || key == "raw")) {
        if (CommandEntry* entry = CommandForLocked(kind, id)) {
            if (key == "position") {
                entry->pwmPosition = value->data.v_double;
                entry->flags |= kCommandPwmPositionValid;
            } else if (key == "speed") {
                entry->pwmSpeed = value->data.v_double;
                entry->flags |= kCommandPwmSpeedValid;
            } else {
                entry->pwmPulseUs = value->data.v_double;
                entry->flags |= kCommandPwmPulseValid;
            }
            PublishCommandsLocked();
        }
    } else if ((kind == DeviceKind::TalonFX && key == "brakeMode") ||
               (isSpark && key == "Brake Mode")) {
        bool brake = false;
        if (HalValueAsBool(value, brake)) {
            if (CommandEntry* entry = CommandForLocked(kind, id)) {
                entry->flags |= kCommandBrakeValid;
                if (brake) entry->flags |= kCommandBrake;
                else entry->flags &= ~kCommandBrake;
                PublishCommandsLocked();
            }
        }
    }
}
void OnValueCreated(const char* name, void* param, SimValueHandle handle, int32_t, const HalValue*) {
    if (!name || !param) return;
    auto* dev = static_cast<ValueDeviceCtx*>(param);
    DeviceKind kind; uint32_t id;
    if (ParseDevice(dev->device, kind, id)) {
        bool rotor = dev->device.ends_with("/Rotor Sensor");
        std::lock_guard<std::mutex> lock(g_mutex);
        auto& vec = g_values[ValueKey(kind, id, rotor, name)];
        const bool exists = std::any_of(vec.begin(), vec.end(),
            [handle](const BoundValue& bv) { return bv.value == handle; });
        if (!exists)
            vec.push_back(BoundValue{dev->handle, handle});
    }
    auto* ctx = new ValueContext{dev->device, name};
    if (g_hal.registerValueChanged) g_hal.registerValueChanged(handle, ctx, OnValueChanged, 1);
}
void OnDeviceCreated(const char* name, void*, SimDeviceHandle handle) {
    if (!name) return;
    DeviceKind kind; uint32_t id;
    if (!ParseDevice(name, kind, id)) return;
    const bool rotor = std::string_view(name).ends_with("/Rotor Sensor");
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        const std::string key = DeviceKey(kind, id, rotor);
        auto& handles = g_devices[key];
        if (std::find(handles.begin(), handles.end(), handle) != handles.end())
            return; // enumerate + created callback for the same handle
        // Note: Robot code may legitimately construct multiple handles for one physical
        // device (e.g. TunerSwerveDrivetrain's internal Pigeon2 plus an external Pigeon2
        // handle on the same ID). Keep all non-identical handles so feedback broadcasts
        // to every handle rather than silently killing the device.
        handles.push_back(handle);
    }
    auto* devCtx = new ValueDeviceCtx{name, handle};
    if (g_hal.registerValueCreated) g_hal.registerValueCreated(handle, devCtx, OnValueCreated, 1);
    if (g_hal.enumerateValues) g_hal.enumerateValues(handle, devCtx, OnValueCreated);
}
void OnDeviceDestroyed(const char* name, void*, SimDeviceHandle handle) {
    if (!name) return;
    DeviceKind kind; uint32_t id;
    if (!ParseDevice(name, kind, id)) return;
    const bool rotor = std::string_view(name).ends_with("/Rotor Sensor");
    std::lock_guard<std::mutex> lock(g_mutex);
    const std::string key = DeviceKey(kind, id, rotor);
    auto dIt = g_devices.find(key);
    bool stillHasHandles = false;
    if (dIt != g_devices.end()) {
        auto& handles = dIt->second;
        handles.erase(std::remove(handles.begin(), handles.end(), handle), handles.end());
        stillHasHandles = !handles.empty();
        if (!stillHasHandles) g_devices.erase(dIt);
    }
    const std::string valuePrefix = key + "|";
    for (auto it = g_values.begin(); it != g_values.end();) {
        if (it->first.starts_with(valuePrefix)) {
            auto& bvs = it->second;
            bvs.erase(std::remove_if(bvs.begin(), bvs.end(),
                [handle](const BoundValue& bv) { return bv.device == handle; }), bvs.end());
            if (bvs.empty()) { it = g_values.erase(it); continue; }
        }
        ++it;
    }
    if (rotor || stillHasHandles) return; // other handles still active, or subdevice
    for (uint32_t i = 0; i < g_commands.count; ++i) {
        if (g_commands.entries[i].kind == kind && g_commands.entries[i].id == id) {
            g_commands.entries[i] = g_commands.entries[--g_commands.count];
            g_commands.entries[g_commands.count] = CommandEntry{};
            break;
        }
    }
    PublishCommandsLocked(); // snapshot without the retired device
}
std::vector<SimValueHandle> FindValues(DeviceKind kind, uint32_t id, bool rotorSensor, const char* value) {
    std::lock_guard<std::mutex> lock(g_mutex);
    std::vector<SimValueHandle> out;
    auto it = g_values.find(ValueKey(kind, id, rotorSensor, value));
    if (it != g_values.end()) {
        out.reserve(it->second.size());
        for (const auto& bv : it->second) out.push_back(bv.value);
    }
    return out;
}
void SetDouble(DeviceKind kind, uint32_t id, bool rotorSensor, const char* value, double v) {
    if (!g_hal.setValue) return;
    const auto handles = FindValues(kind, id, rotorSensor, value);
    if (handles.empty()) return;
    HalValue out{}; out.type = kHalDouble; out.data.v_double = v;
    for (SimValueHandle handle : handles) g_hal.setValue(handle, &out);
}
void SetBool(DeviceKind kind, uint32_t id, bool rotorSensor, const char* value, bool v) {
    if (!g_hal.setValue) return;
    const auto handles = FindValues(kind, id, rotorSensor, value);
    if (handles.empty()) return;
    HalValue out{}; out.type = kHalBoolean; out.data.v_boolean = v ? 1 : 0;
    for (SimValueHandle handle : handles) g_hal.setValue(handle, &out);
}
void ApplyFeedback(const FeedbackFrame& frame) {
    if (frame.count > kMaxDevices) {
        std::lock_guard<std::mutex> lock(g_mutex);
        NoteDroppedLocked(); // malformed frame rejected whole
        return;
    }
    // Duplicate kind+id entries (same id on multiple buses) cannot be
    // told apart by SimDevice name; skip them instead of guessing.
    std::unordered_map<std::string, uint32_t> seen;
    for (uint32_t i = 0; i < frame.count; ++i) {
        const auto& e = frame.entries[i];
        if (e.flags & kFeedbackPresent)
            ++seen[DeviceKey(e.kind, e.id, false)];
    }
    for (uint32_t i = 0; i < frame.count; ++i) {
        const auto& e = frame.entries[i];
        if (!(e.flags & kFeedbackPresent)) continue;
        {
            std::lock_guard<std::mutex> lock(g_mutex);
            const std::string mainKey = DeviceKey(e.kind, e.id, false);
            if (seen[mainKey] > 1) {
                if (g_ambiguous.insert(mainKey).second && g_state)
                    g_state->clientAmbiguousDevices.fetch_add(1, std::memory_order_acq_rel);
            }
            if (seen[mainKey] > 1 ||
                IsAmbiguousLocked(e.kind, e.id, false) ||
                IsAmbiguousLocked(e.kind, e.id, true)) {
                NoteDroppedLocked();
                continue;
            }
        }
        const bool forwardLimit = (e.flags & kFeedbackForwardLimit) != 0;
        const bool reverseLimit = (e.flags & kFeedbackReverseLimit) != 0;
        if (e.kind == DeviceKind::TalonFX) {
            SetDouble(e.kind, e.id, false, "supplyVoltage", e.supplyVoltage);
            SetBool(e.kind, e.id, false, "forwardLimit", forwardLimit);
            SetBool(e.kind, e.id, false, "reverseLimit", reverseLimit);
            SetDouble(e.kind, e.id, true, "rawPositionInput", e.rawPositionRot);
            SetDouble(e.kind, e.id, true, "velocity", e.velocityRps);
        } else if (e.kind == DeviceKind::CANcoder) {
            SetDouble(e.kind, e.id, false, "supplyVoltage", e.supplyVoltage);
            SetDouble(e.kind, e.id, false, "rawPositionInput", e.rawPositionRot);
            SetDouble(e.kind, e.id, false, "velocity", e.velocityRps);
        } else if (e.kind == DeviceKind::Pigeon2) {
            SetDouble(e.kind, e.id, false, "supplyVoltage", e.supplyVoltage);
            SetDouble(e.kind, e.id, false, "rawYawInput", e.yawDeg);
            SetDouble(e.kind, e.id, false, "pitch", e.pitchDeg);
            SetDouble(e.kind, e.id, false, "roll", e.rollDeg);
            SetDouble(e.kind, e.id, false, "angularVelZ", e.yawRateDegS);
        } else if (e.kind == DeviceKind::SparkMax || e.kind == DeviceKind::SparkFlex) {
            SetDouble(e.kind, e.id, false, "Bus Voltage", e.supplyVoltage);
            SetDouble(e.kind, e.id, false, "Motor Current", e.currentA);
            SetDouble(e.kind, e.id, false, "Position", e.rawPositionRot);
            SetDouble(e.kind, e.id, false, "Velocity", e.velocityRps * 60.0);
            SetBool(e.kind, e.id, false, "Forward Limit Switch", forwardLimit);
            SetBool(e.kind, e.id, false, "Reverse Limit Switch", reverseLimit);
        } else if (e.kind == DeviceKind::NavX) {
            SetBool(e.kind, e.id, false, "Connected", (e.flags & kFeedbackConnected) != 0);
            SetDouble(e.kind, e.id, false, "Yaw", -e.yawDeg);
            SetDouble(e.kind, e.id, false, "Pitch", e.pitchDeg);
            SetDouble(e.kind, e.id, false, "Roll", e.rollDeg);
            SetDouble(e.kind, e.id, false, "Rate", -e.yawRateDegS);
            SetDouble(e.kind, e.id, false, "LinearWorldAccelX", e.accelXG);
            SetDouble(e.kind, e.id, false, "LinearWorldAccelY", e.accelYG);
            SetDouble(e.kind, e.id, false, "LinearWorldAccelZ", e.accelZG);
        } else if (e.kind == DeviceKind::DutyCycleEncoder) {
            SetDouble(e.kind, e.id, false, "Position", e.rawPositionRot);
        }
    }
}
struct PwmSample { bool initialized = false; double position = 0.0; double speed = 0.0; double pulseUs = 0.0; };
// HAL getters are called without g_mutex held so a synchronous value
// callback can never deadlock against OnValueChanged.
void PollPwm(PwmSample (&samples)[16]) {
    if (!g_hal.pwmInitialized || !g_hal.pwmPosition || !g_hal.pwmSpeed || !g_hal.pwmValue)
        return;
    for (int32_t channel = 0; channel < 16; ++channel) {
        if (!g_hal.pwmInitialized(channel)) continue;
        samples[channel].initialized = true;
        samples[channel].position = g_hal.pwmPosition(channel);
        samples[channel].speed = g_hal.pwmSpeed(channel);
        samples[channel].pulseUs = static_cast<double>(g_hal.pwmValue(channel));
    }
}
void ApplyPwmSamplesLocked(const PwmSample (&samples)[16]) {
    for (int32_t channel = 0; channel < 16; ++channel) {
        if (!samples[channel].initialized) continue;
        CommandEntry* entry = CommandForLocked(DeviceKind::Pwm, static_cast<uint32_t>(channel));
        if (!entry) continue;
        entry->pwmPosition = samples[channel].position;
        entry->pwmSpeed = samples[channel].speed;
        entry->pwmPulseUs = samples[channel].pulseUs;
        entry->flags |= kCommandPwmPositionValid | kCommandPwmSpeedValid | kCommandPwmPulseValid;
    }
}
void FeedbackLoop() {
    auto next = std::chrono::steady_clock::now();
    const auto stepInterval = g_netMode ? std::chrono::milliseconds(2) : std::chrono::milliseconds(1);
    while (g_running.load()) {
        next += stepInterval;
        if (g_netMode) {
            FeedbackFrame frame;
            if (PollNetFeedback(frame))
                ApplyFeedback(frame);
            PwmSample pwmSamples[16]{};
            PollPwm(pwmSamples);
            std::lock_guard<std::mutex> lock(g_mutex);
            ApplyPwmSamplesLocked(pwmSamples);
            PublishCommandsLocked(); // 500 Hz wireless UDP command/DS cadence
        } else if (g_state) {
            g_state->clientHeartbeatNs.store(NowNs(), std::memory_order_release);
            FeedbackFrame frame;
            if (Read(g_state->feedbackSequence, g_state->feedback, frame, g_seenFeedback))
                ApplyFeedback(frame);
            PwmSample pwmSamples[16]{};
            PollPwm(pwmSamples);
            std::lock_guard<std::mutex> lock(g_mutex);
            ApplyPwmSamplesLocked(pwmSamples);
            PublishCommandsLocked(); // refresh DS flags/heartbeat at 1 kHz
        }
        std::this_thread::sleep_until(next);
        if (std::chrono::steady_clock::now() > next + std::chrono::milliseconds(5))
            next = std::chrono::steady_clock::now();
    }
}
static std::string EnvVar(const char* name){
#ifdef _MSC_VER
    char* v=nullptr; size_t n=0;
    if(_dupenv_s(&v,&n,name)!=0||!v) return {};
    std::string out=v; free(v); return out;
#else
    const char* v=std::getenv(name); return v?v:"";
#endif
}
std::string ShmName() {
    std::string env = EnvVar("BANANASIM_SHM_NAME");
    return env.empty() ? kMappingName : env;
}
bool LockstepRequested() { return EnvVar("BANANASIM_LOCKSTEP") == "1"; }
uint64_t StepDelta(uint64_t durationNs) {
    std::string u = EnvVar("BANANASIM_STEP_UNIT");
    if (u.empty()) u = "auto";
    if (u == "ns") return durationNs;
    return durationNs / 1000;
}
void LockstepLoop() {
    uint64_t handled = 0;
    while (g_running.load()) {
        if (!g_state) { std::this_thread::sleep_for(std::chrono::milliseconds(1)); continue; }
        g_state->clientHeartbeatNs.store(NowNs(), std::memory_order_release);
        uint64_t seq = g_state->simStepRequestSeq.load(std::memory_order_acquire);
        if (seq <= handled) { std::this_thread::yield(); continue; }
        FeedbackFrame frame;
        if (Read(g_state->feedbackSequence, g_state->feedback, frame, g_seenFeedback)) ApplyFeedback(frame);
        if (g_hal.stepTiming) g_hal.stepTiming(StepDelta(g_state->simStepDurationNs.load()));
        PwmSample pwm[16]{}; PollPwm(pwm);
        { std::lock_guard<std::mutex> lock(g_mutex); ApplyPwmSamplesLocked(pwm); PublishCommandsLocked(); }
        handled = seq;
        g_state->clientStepAckSeq.store(seq, std::memory_order_release);
    }
}
bool OpenNetworkTransport() {
    std::string hostSpec = EnvVar("BANANASIM_NET_HOST");
    if (hostSpec.empty()) return false;
    std::string ip = hostSpec;
    uint16_t port = 3310;
    const size_t colon = hostSpec.rfind(':');
    if (colon != std::string::npos) {
        ip = hostSpec.substr(0, colon);
        int parsed = std::atoi(hostSpec.substr(colon + 1).c_str());
        if (parsed > 0 && parsed <= 65535) port = static_cast<uint16_t>(parsed);
    }
#if defined(_WIN32)
    WSADATA wsa{};
    WSAStartup(MAKEWORD(2, 2), &wsa);
    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == INVALID_SOCKET) return false;
    u_long nonBlocking = 1;
    ioctlsocket(s, FIONBIO, &nonBlocking);
    g_netSock = static_cast<uintptr_t>(s);
#else
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s < 0) return false;
    fcntl(s, F_SETFL, O_NONBLOCK);
    g_netSock = static_cast<uintptr_t>(s);
#endif
    std::memset(&g_netPeer, 0, sizeof(g_netPeer));
    g_netPeer.sin_family = AF_INET;
    g_netPeer.sin_port = htons(port);
    if (inet_pton(AF_INET, ip.c_str(), &g_netPeer.sin_addr) != 1) return false;
    g_netMode = true;
    return true;
}

bool OpenSharedMemory() {
    std::string shmName = ShmName();
#if defined(_WIN32)
    g_mapping = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, shmName.c_str());
    if (!g_mapping) {
        g_mapping = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0,
            static_cast<DWORD>(sizeof(State)), shmName.c_str());
    }
    if (!g_mapping) return false;
    g_state = static_cast<State*>(MapViewOfFile(g_mapping, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(State)));
    if (!g_state) return false;
#else
    std::string name = "/" + shmName;
    for (auto& c : name) if (c == '\\') c = '_';
    g_fd = shm_open(name.c_str(), O_RDWR, 0600);
    bool creator = false;
    if (g_fd < 0) { g_fd = shm_open(name.c_str(), O_CREAT | O_RDWR, 0600); creator = g_fd >= 0; }
    if (g_fd < 0) return false;
    if (creator) ftruncate(g_fd, sizeof(State));
    void* mem = mmap(nullptr, sizeof(State), PROT_READ | PROT_WRITE, MAP_SHARED, g_fd, 0);
    if (mem == MAP_FAILED) return false;
    g_state = static_cast<State*>(mem);
#endif
    if (g_state->magic != kMagic || g_state->version != kVersion || g_state->size != sizeof(State))
        new (g_state) State();
    return true;
}
template <typename T> bool Resolve(T& out, const char* name) {
#if defined(_WIN32)
    HMODULE hal = GetModuleHandleA("wpiHal.dll");
    if (!hal) hal = GetModuleHandleA("wpiHald.dll");
    if (!hal) hal = LoadLibraryA("wpiHal.dll");
    if (!hal) hal = LoadLibraryA("wpiHald.dll");
    if (!hal) hal = GetModuleHandleA("hal.dll");
    if (!hal) hal = GetModuleHandleA("hald.dll");
    if (!hal) hal = LoadLibraryA("hal.dll");
    if (!hal) hal = LoadLibraryA("hald.dll");
    if (!hal) return false;
    out = reinterpret_cast<T>(GetProcAddress(hal, name));
#else
    void* hal = dlopen("libwpiHal.so", RTLD_NOW | RTLD_GLOBAL);
    if (!hal) hal = dlopen("libwpiHald.so", RTLD_NOW | RTLD_GLOBAL);
    if (!hal) hal = dlopen("libhal.so", RTLD_NOW | RTLD_GLOBAL);
    if (!hal) hal = dlopen("libhald.so", RTLD_NOW | RTLD_GLOBAL);
    if (!hal) hal = dlopen(nullptr, RTLD_NOW);
    if (!hal) return false;
    out = reinterpret_cast<T>(dlsym(hal, name));
#endif
    return out != nullptr;
}
bool ResolveHal() {
    bool ok = true;
    ok &= Resolve(g_hal.registerDeviceCreated, "HALSIM_RegisterSimDeviceCreatedCallback");
    ok &= Resolve(g_hal.registerValueCreated, "HALSIM_RegisterSimValueCreatedCallback");
    ok &= Resolve(g_hal.registerValueChanged, "HALSIM_RegisterSimValueChangedCallback");
    ok &= Resolve(g_hal.enumerateDevices, "HALSIM_EnumerateSimDevices");
    ok &= Resolve(g_hal.enumerateValues, "HALSIM_EnumerateSimValues");
    ok &= Resolve(g_hal.setValue, "HAL_SetSimValue");
    Resolve(g_hal.registerDeviceDestroyed, "HALSIM_RegisterSimDeviceDestroyedCallback");
    Resolve(g_hal.dsEnabled, "HALSIM_GetDriverStationEnabled");
    Resolve(g_hal.dsAutonomous, "HALSIM_GetDriverStationAutonomous");
    Resolve(g_hal.dsTest, "HALSIM_GetDriverStationTest");
    Resolve(g_hal.dsEStop, "HALSIM_GetDriverStationEStop");
    Resolve(g_hal.dsAttached, "HALSIM_GetDriverStationDsAttached");
    Resolve(g_hal.dsMatchTime, "HALSIM_GetDriverStationMatchTime");
    Resolve(g_hal.dsAllianceStation, "HALSIM_GetDriverStationAllianceStationId");
    Resolve(g_hal.dsFmsAttached, "HALSIM_GetDriverStationFmsAttached");
    Resolve(g_hal.getMatchInfo, "HALSIM_GetMatchInfo");
    Resolve(g_hal.pauseTiming, "HALSIM_PauseTiming");
    Resolve(g_hal.resumeTiming, "HALSIM_ResumeTiming");
    Resolve(g_hal.stepTiming, "HALSIM_StepTiming");
    Resolve(g_hal.isTimingPaused, "HALSIM_IsTimingPaused");
    Resolve(g_hal.pwmInitialized, "HALSIM_GetPwmInitialized");
    Resolve(g_hal.pwmPosition, "HALSIM_GetPwmPosition");
    Resolve(g_hal.pwmSpeed, "HALSIM_GetPwmSpeed");
    Resolve(g_hal.pwmValue, "HALSIM_GetPwmValue");
    return ok;
}
} // namespace

extern "C" {
#if defined(_WIN32)
__declspec(dllexport)
#endif
int HALSIM_InitExtension(void) {
    const bool transportOk = OpenNetworkTransport() || OpenSharedMemory();
    if (!transportOk || !ResolveHal()) return 1; // non-fatal: robot code still runs
    g_hal.registerDeviceCreated("", nullptr, OnDeviceCreated, 1);
    if (g_hal.registerDeviceDestroyed)
        g_hal.registerDeviceDestroyed("", nullptr, OnDeviceDestroyed, 0);
    g_hal.enumerateDevices("", nullptr, OnDeviceCreated);
    g_running = true;
    if (LockstepRequested() && g_hal.pauseTiming && g_hal.stepTiming) {
        g_hal.pauseTiming();
        g_state->lockstepEnabled.store(1, std::memory_order_release);
        g_thread = std::thread(LockstepLoop);
    } else g_thread = std::thread(FeedbackLoop);
    g_thread.detach();
    return 0;
}
}
