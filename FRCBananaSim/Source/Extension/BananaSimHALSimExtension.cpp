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
#include <chrono>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <string_view>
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
std::unordered_map<std::string, SimValueHandle> g_values; // kind:id:subdevice|value -> handle
uint64_t g_seenFeedback = 0;

uint64_t NowNs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}
// Exact canonical SimDevice names only, with their real category
// prefixes ("CANMotor: Talon FX (v6)[0]",
// "CANEncoder:Talon FX (v6)[0]/Rotor Sensor",
// "CANEncoder:CANcoder (v6)[22]", "CANGyro:Pigeon 2 (v6)[24]",
// "DutyCycle:DutyCycleEncoder[0]"); bare forms are the same names
// without the category. No substring guessing.
bool ParseDevice(const std::string& name, DeviceKind& kind, uint32_t& id) {
    std::string_view device(name);
    std::string_view category;
    for (std::string_view known : {"CANMotor:", "CANEncoder:", "CANGyro:", "SimDevice:", "DutyCycle:"}) {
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
    else if ((prefix == "SPARK MAX " || prefix == "SPARK Flex ") && suffix.empty()) kind = DeviceKind::SparkMax;
    else if (prefix == "navX-Sensor" && suffix.empty() && parsedId == 0) kind = DeviceKind::NavX;
    else if (prefix == "DutyCycleEncoder" && suffix.empty()) kind = DeviceKind::DutyCycleEncoder;
    else return false;
    if (category == "CANMotor:" && !(kind == DeviceKind::TalonFX && !rotorSensor)) return false;
    if (category == "CANEncoder:" &&
        !((kind == DeviceKind::TalonFX && rotorSensor) || kind == DeviceKind::CANcoder)) return false;
    if (category == "CANGyro:" && kind != DeviceKind::Pigeon2) return false;
    if (category == "SimDevice:" && kind != DeviceKind::SparkMax && kind != DeviceKind::NavX) return false;
    if (category == "DutyCycle:" && kind != DeviceKind::DutyCycleEncoder) return false;
    id = parsedId;
    return true;
}
std::string ValueKey(DeviceKind kind, uint32_t id, bool rotorSensor, const std::string& value) {
    return std::to_string(static_cast<int>(kind)) + ":" + std::to_string(id) +
           (rotorSensor ? ":rotor|" : ":main|") + value;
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
    std::string key = name ? name : ctx->value;
    std::lock_guard<std::mutex> lock(g_mutex);
    if (kind == DeviceKind::TalonFX && key == "motorVoltage") {
        CommandFor(kind, id).motorVoltage = value->data.v_double;
        PublishCommandsLocked();
    } else if (kind == DeviceKind::SparkMax && key == "Applied Output") {
        CommandFor(kind, id).dutyCycle = value->data.v_double;
        PublishCommandsLocked();
    }
}
void OnValueCreated(const char* name, void* param, SimValueHandle handle, int32_t, const HalValue*) {
    if (!name || !param) return;
    auto* device = static_cast<std::string*>(param);
    DeviceKind kind; uint32_t id;
    if (ParseDevice(*device, kind, id)) {
        bool rotor = device->ends_with("/Rotor Sensor");
        std::lock_guard<std::mutex> lock(g_mutex);
        g_values[ValueKey(kind, id, rotor, name)] = handle;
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
void SetDouble(DeviceKind kind, uint32_t id, bool rotorSensor, const char* value, double v) {
    SimValueHandle handle = 0;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        auto it = g_values.find(ValueKey(kind, id, rotorSensor, value));
        if (it != g_values.end()) handle = it->second;
    }
    if (!handle || !g_hal.setValue) return;
    HalValue out{}; out.type = 0x02; out.data.v_double = v;
    g_hal.setValue(handle, &out);
}
void ApplyFeedback(const FeedbackFrame& frame) {
    const uint32_t count = std::min(frame.count, kMaxDevices);
    for (uint32_t i = 0; i < count; ++i) {
        const auto& e = frame.entries[i];
        if (!(e.flags & 1U)) continue;
        if (e.kind == DeviceKind::TalonFX) {
            SetDouble(e.kind, e.id, false, "supplyVoltage", e.supplyVoltage);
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
        } else if (e.kind == DeviceKind::SparkMax) {
            SetDouble(e.kind, e.id, false, "Bus Voltage", e.supplyVoltage);
            SetDouble(e.kind, e.id, false, "Motor Current", e.currentA);
            SetDouble(e.kind, e.id, false, "Position", e.rawPositionRot);
            SetDouble(e.kind, e.id, false, "Velocity", e.velocityRps * 60.0);
        } else if (e.kind == DeviceKind::NavX) {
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
