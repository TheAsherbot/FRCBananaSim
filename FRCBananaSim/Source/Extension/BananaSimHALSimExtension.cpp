// BananaSim HALSim extension shim.
//
// Loaded into the robot-code process by WPILib simulation. It discovers
// vendor SimDevices, copies motor commands into BananaSim shared memory,
// and writes BananaSim feedback back into SimDevice inputs at 1 kHz.
// It deliberately resolves WPILib HAL symbols at runtime so the DLL has
// no link-time WPILib dependency and works for Java and C++ robot code.
#include "Bridge/SharedMemoryProtocol.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#else
#include <dlfcn.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#endif

namespace {
using namespace FRCBananaSim::Bridge::Shared;
using SimDeviceHandle = int32_t;
using SimValueHandle = int32_t;
struct HalValue {
    union { int32_t v_boolean; int32_t v_enum; int32_t v_int; int64_t v_long; double v_double; } data;
    int32_t type;
};
using DeviceCallback = void (*)(const char*, void*, SimDeviceHandle);
using ValueCallback = void (*)(const char*, void*, SimValueHandle, int32_t, const HalValue*);

struct HalApi {
    int32_t (*registerDeviceCreated)(const char*, void*, DeviceCallback, int32_t) = nullptr;
    int32_t (*registerValueCreated)(SimDeviceHandle, void*, ValueCallback, int32_t) = nullptr;
    int32_t (*registerValueChanged)(SimValueHandle, void*, ValueCallback, int32_t) = nullptr;
    void (*enumerateDevices)(const char*, void*, DeviceCallback) = nullptr;
    void (*enumerateValues)(SimDeviceHandle, void*, ValueCallback) = nullptr;
    const char* (*deviceName)(SimDeviceHandle) = nullptr;
    void (*getValue)(SimValueHandle, HalValue*) = nullptr;
    void (*setValue)(SimValueHandle, const HalValue*) = nullptr;
    int32_t (*dsEnabled)() = nullptr;
    int32_t (*dsAutonomous)() = nullptr;
    int32_t (*dsTest)() = nullptr;
    int32_t (*dsEStop)() = nullptr;
    int32_t (*dsAttached)() = nullptr;
};

HalApi g_hal;
State* g_state = nullptr;
void* g_mapping = nullptr;
int g_fd = -1;
std::atomic<bool> g_running{false};
std::thread g_thread;
std::mutex g_mutex;
CommandFrame g_commands{};
std::unordered_map<std::string, SimValueHandle> g_values; // device|value -> handle
uint64_t g_seenFeedback = 0;

uint64_t NowNs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}
std::string Lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c){ return std::tolower(c); });
    return s;
}
std::string NormalizeValueName(std::string s) {
    s = Lower(s);
    s.erase(std::remove_if(s.begin(), s.end(), [](char c){ return c==' '||c=='_'||c=='>'||c=='<'; }), s.end());
    return s;
}
bool ParseDevice(const std::string& name, DeviceKind& kind, uint32_t& id) {
    std::string lower = Lower(name);
    if (lower.find("talon fx") != std::string::npos) kind = DeviceKind::TalonFX;
    else if (lower.find("cancoder") != std::string::npos) kind = DeviceKind::CANcoder;
    else if (lower.find("pigeon 2") != std::string::npos) kind = DeviceKind::Pigeon2;
    else if (lower.find("spark max") != std::string::npos || lower.find("spark flex") != std::string::npos) kind = DeviceKind::SparkMax;
    else if (lower.find("navx") != std::string::npos) { kind = DeviceKind::NavX; id = 0; return true; }
    else if (lower.find("dutycycleencoder") != std::string::npos) kind = DeviceKind::DutyCycleEncoder;
    else return false;
    size_t open = name.rfind('['), close = name.rfind(']');
    if (open == std::string::npos || close <= open + 1) return false;
    try { id = static_cast<uint32_t>(std::stoul(name.substr(open + 1, close - open - 1))); }
    catch (...) { return false; }
    return true;
}
void PublishCommandsLocked() {
    if (!g_state) return;
    g_commands.dsFlags =
        (g_hal.dsEnabled && g_hal.dsEnabled() ? 1U : 0U) |
        (g_hal.dsAutonomous && g_hal.dsAutonomous() ? 2U : 0U) |
        (g_hal.dsTest && g_hal.dsTest() ? 4U : 0U) |
        (g_hal.dsEStop && g_hal.dsEStop() ? 8U : 0U) |
        (g_hal.dsAttached && g_hal.dsAttached() ? 16U : 0U);
    Publish(g_state->commandSequence, g_state->commands, g_commands);
    g_state->clientHeartbeatNs.store(NowNs(), std::memory_order_release);
}
CommandEntry& CommandFor(DeviceKind kind, uint32_t id) {
    for (uint32_t i = 0; i < g_commands.count; ++i)
        if (g_commands.entries[i].kind == kind && g_commands.entries[i].id == id)
            return g_commands.entries[i];
    uint32_t index = g_commands.count < kMaxDevices ? g_commands.count++ : kMaxDevices - 1;
    g_commands.entries[index] = CommandEntry{};
    g_commands.entries[index].kind = kind;
    g_commands.entries[index].id = id;
    g_commands.entries[index].flags = 1U;
    return g_commands.entries[index];
}
struct ValueContext { std::string device; std::string value; };
void OnValueChanged(const char* name, void* param, SimValueHandle, int32_t, const HalValue* value) {
    if (!param || !value || value->type != 0x02) return;
    auto* ctx = static_cast<ValueContext*>(param);
    DeviceKind kind; uint32_t id;
    if (!ParseDevice(ctx->device, kind, id)) return;
    std::string key = NormalizeValueName(name ? name : ctx->value);
    std::lock_guard<std::mutex> lock(g_mutex);
    if (kind == DeviceKind::TalonFX && key == "motorvoltage") {
        CommandFor(kind, id).motorVoltage = value->data.v_double;
        PublishCommandsLocked();
    } else if (kind == DeviceKind::SparkMax &&
               (key == "appliedoutput" || key == "dutycycle" || key == "percentoutput")) {
        CommandFor(kind, id).dutyCycle = value->data.v_double;
        PublishCommandsLocked();
    }
}
void OnValueCreated(const char* name, void* param, SimValueHandle handle, int32_t, const HalValue*) {
    if (!name || !param) return;
    auto* device = static_cast<std::string*>(param);
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        g_values[*device + "|" + NormalizeValueName(name)] = handle;
    }
    auto* ctx = new ValueContext{*device, name};
    if (g_hal.registerValueChanged) g_hal.registerValueChanged(handle, ctx, OnValueChanged, 1);
}
void OnDeviceCreated(const char* name, void*, SimDeviceHandle handle) {
    if (!name) return;
    DeviceKind kind; uint32_t id;
    if (!ParseDevice(name, kind, id)) return;
    auto* device = new std::string(name);
    if (g_hal.registerValueCreated) g_hal.registerValueCreated(handle, device, OnValueCreated, 1);
    if (g_hal.enumerateValues) g_hal.enumerateValues(handle, device, OnValueCreated);
}
void SetDouble(const std::string& device, const char* value, double v) {
    SimValueHandle handle = 0;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        auto it = g_values.find(device + "|" + NormalizeValueName(value));
        if (it != g_values.end()) handle = it->second;
    }
    if (!handle || !g_hal.setValue) return;
    HalValue out{}; out.type = 0x02; out.data.v_double = v;
    g_hal.setValue(handle, &out);
}
std::string DeviceNameFor(const FeedbackEntry& e, bool rotorSensor = false) {
    switch (e.kind) {
        case DeviceKind::TalonFX:
            return "Talon FX (v6)[" + std::to_string(e.id) + "]" + (rotorSensor ? "/Rotor Sensor" : "");
        case DeviceKind::CANcoder: return "CANcoder (v6)[" + std::to_string(e.id) + "]";
        case DeviceKind::Pigeon2: return "Pigeon 2 (v6)[" + std::to_string(e.id) + "]";
        case DeviceKind::SparkMax: return "SPARK MAX [" + std::to_string(e.id) + "]";
        case DeviceKind::NavX: return "navX-Sensor[0]";
        case DeviceKind::DutyCycleEncoder: return "DutyCycleEncoder[" + std::to_string(e.id) + "]";
        default: return "";
    }
}
void ApplyFeedback(const FeedbackFrame& frame) {
    const uint32_t count = std::min(frame.count, kMaxDevices);
    for (uint32_t i = 0; i < count; ++i) {
        const auto& e = frame.entries[i];
        if (!(e.flags & 1U)) continue;
        std::string device = DeviceNameFor(e);
        if (e.kind == DeviceKind::TalonFX) {
            SetDouble(device, "supplyVoltage", e.supplyVoltage);
            std::string rotor = DeviceNameFor(e, true);
            SetDouble(rotor, "rawPositionInput", e.rawPositionRot);
            SetDouble(rotor, "velocity", e.velocityRps);
        } else if (e.kind == DeviceKind::CANcoder) {
            SetDouble(device, "supplyVoltage", e.supplyVoltage);
            SetDouble(device, "rawPositionInput", e.rawPositionRot);
            SetDouble(device, "velocity", e.velocityRps);
        } else if (e.kind == DeviceKind::Pigeon2) {
            SetDouble(device, "supplyVoltage", e.supplyVoltage);
            SetDouble(device, "rawYawInput", e.yawDeg);
            SetDouble(device, "pitch", e.pitchDeg);
            SetDouble(device, "roll", e.rollDeg);
            SetDouble(device, "angularVelZ", e.yawRateDegS);
        } else if (e.kind == DeviceKind::SparkMax) {
            SetDouble(device, "Bus Voltage", e.supplyVoltage);
            SetDouble(device, "Motor Current", e.currentA);
            SetDouble(device, "Position", e.rawPositionRot);
            SetDouble(device, "Velocity", e.velocityRps * 60.0);
        } else if (e.kind == DeviceKind::NavX) {
            SetDouble(device, "Yaw", -e.yawDeg);
            SetDouble(device, "Pitch", e.pitchDeg);
            SetDouble(device, "Roll", e.rollDeg);
            SetDouble(device, "Rate", -e.yawRateDegS);
            SetDouble(device, "LinearWorldAccelX", e.accelXG);
            SetDouble(device, "LinearWorldAccelY", e.accelYG);
            SetDouble(device, "LinearWorldAccelZ", e.accelZG);
        } else if (e.kind == DeviceKind::DutyCycleEncoder) {
            SetDouble(device, "Position", e.rawPositionRot);
        }
    }
}
void FeedbackLoop() {
    auto next = std::chrono::steady_clock::now();
    while (g_running.load()) {
        next += std::chrono::milliseconds(1);
        if (g_state) {
            g_state->clientHeartbeatNs.store(NowNs(), std::memory_order_release);
            FeedbackFrame frame;
            if (Read(g_state->feedbackSequence, g_state->feedback, frame, g_seenFeedback))
                ApplyFeedback(frame);
            std::lock_guard<std::mutex> lock(g_mutex);
            PublishCommandsLocked(); // refresh DS flags/heartbeat at 1 kHz
        }
        std::this_thread::sleep_until(next);
        if (std::chrono::steady_clock::now() > next + std::chrono::milliseconds(5))
            next = std::chrono::steady_clock::now();
    }
}
bool OpenSharedMemory() {
#if defined(_WIN32)
    g_mapping = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, kMappingName);
    if (!g_mapping) {
        g_mapping = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0,
            static_cast<DWORD>(sizeof(State)), kMappingName);
    }
    if (!g_mapping) return false;
    g_state = static_cast<State*>(MapViewOfFile(g_mapping, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(State)));
    if (!g_state) return false;
#else
    std::string name = "/Local_BananaSimSharedStateV1";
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
    if (!hal) return false;
    out = reinterpret_cast<T>(GetProcAddress(hal, name));
#else
    void* hal = dlopen("libwpiHal.so", RTLD_NOW | RTLD_GLOBAL);
    if (!hal) hal = dlopen("libwpiHald.so", RTLD_NOW | RTLD_GLOBAL);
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
    Resolve(g_hal.dsEnabled, "HALSIM_GetDriverStationEnabled");
    Resolve(g_hal.dsAutonomous, "HALSIM_GetDriverStationAutonomous");
    Resolve(g_hal.dsTest, "HALSIM_GetDriverStationTest");
    Resolve(g_hal.dsEStop, "HALSIM_GetDriverStationEStop");
    Resolve(g_hal.dsAttached, "HALSIM_GetDriverStationDsAttached");
    return ok;
}
} // namespace

extern "C" {
#if defined(_WIN32)
__declspec(dllexport)
#endif
int HALSIM_InitExtension(void) {
    if (!OpenSharedMemory() || !ResolveHal()) return 1; // non-fatal: robot code still runs
    g_hal.registerDeviceCreated("", nullptr, OnDeviceCreated, 1);
    g_hal.enumerateDevices("", nullptr, OnDeviceCreated);
    g_running = true;
    g_thread = std::thread(FeedbackLoop);
    g_thread.detach();
    return 0;
}
}
