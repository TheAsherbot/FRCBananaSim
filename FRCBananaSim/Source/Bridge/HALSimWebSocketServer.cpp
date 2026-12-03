/**
 * @file HALSimWebSocketServer.cpp
 * @brief Implementation of the WinSock2 RFC 6455 WPILib HALSim bridge server.
 */

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include "Bridge/HALSimWebSocketServer.h"
#include "Bridge/Sha1.h"
#include "Utils/Log.h"

#include <winsock2.h>
#include <ws2tcpip.h>
#include <nlohmann/json.hpp>

#include <glm/glm.hpp>
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>

#pragma comment(lib, "ws2_32.lib")

namespace FRCBananaSim::Bridge
{
    namespace
    {
        constexpr uint64_t kMaxWebSocketPayloadBytes = 16ULL * 1024ULL * 1024ULL; // 16 MiB safety cap

        std::string ToLowerAscii(std::string_view sv)
        {
            std::string out;
            out.reserve(sv.size());
            for (unsigned char c : sv)
            {
                out.push_back(static_cast<char>(std::tolower(c)));
            }
            return out;
        }

        std::string_view TrimAscii(std::string_view sv)
        {
            while (!sv.empty() && (sv.front() == ' ' || sv.front() == '\t' || sv.front() == '\r' || sv.front() == '\n'))
            {
                sv.remove_prefix(1);
            }
            while (!sv.empty() && (sv.back() == ' ' || sv.back() == '\t' || sv.back() == '\r' || sv.back() == '\n'))
            {
                sv.remove_suffix(1);
            }
            return sv;
        }

        std::string NormalizeFieldKey(std::string_view rawKey)
        {
            while (!rawKey.empty() && (rawKey.front() == '<' || rawKey.front() == '>'))
            {
                rawKey.remove_prefix(1);
            }
            std::string out;
            out.reserve(rawKey.size());
            for (unsigned char c : rawKey)
            {
                if (c == ' ' || c == '_' || c == '-')
                {
                    continue;
                }
                out.push_back(static_cast<char>(std::tolower(c)));
            }
            return out;
        }

        std::vector<uint8_t> EncodeControlOrDataFrame(uint8_t firstByte, std::string_view payload)
        {
            std::vector<uint8_t> frame;
            frame.reserve(payload.size() + 10);
            frame.push_back(firstByte);

            size_t len = payload.size();
            if (len <= 125)
            {
                frame.push_back(static_cast<uint8_t>(len));
            }
            else if (len <= 65535)
            {
                frame.push_back(126);
                frame.push_back(static_cast<uint8_t>((len >> 8) & 0xFF));
                frame.push_back(static_cast<uint8_t>(len & 0xFF));
            }
            else
            {
                frame.push_back(127);
                for (int shift = 56; shift >= 0; shift -= 8)
                {
                    frame.push_back(static_cast<uint8_t>((len >> shift) & 0xFF));
                }
            }

            frame.insert(frame.end(), payload.begin(), payload.end());
            return frame;
        }

        /**
         * @brief Reliably transmits an entire buffer on a non-blocking TCP socket without corrupting frame boundaries.
         */
        bool SendAll(SOCKET sock, const uint8_t* data, size_t len, const std::atomic<bool>& isRunning)
        {
            size_t totalSent = 0;
            auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);

            while (totalSent < len && isRunning.load())
            {
                int sent = send(sock, reinterpret_cast<const char*>(data + totalSent),
                    static_cast<int>(len - totalSent), 0);

                if (sent > 0)
                {
                    totalSent += static_cast<size_t>(sent);
                    continue;
                }
                if (sent == 0)
                {
                    return false;
                }

                int err = WSAGetLastError();
                if (err == WSAEWOULDBLOCK)
                {
                    if (std::chrono::steady_clock::now() >= deadline)
                    {
                        return false; // Peer stalled; disconnect cleanly rather than tearing frame boundaries
                    }
                    fd_set writeFds;
                    FD_ZERO(&writeFds);
                    FD_SET(sock, &writeFds);
                    timeval tv = { 0, 10000 }; // 10 ms slice
                    int ready = select(0, nullptr, &writeFds, nullptr, &tv);
                    if (ready < 0)
                    {
                        return false;
                    }
                    continue;
                }
                return false;
            }

            return totalSent == len;
        }

        bool ExtractHttpHeaderCaseInsensitive(std::string_view headersBlock, std::string_view headerNameLower,
            std::string& outValue)
        {
            size_t pos = 0;
            while (pos < headersBlock.size())
            {
                size_t lineEnd = headersBlock.find("\r\n", pos);
                if (lineEnd == std::string_view::npos)
                {
                    lineEnd = headersBlock.size();
                }
                std::string_view line = headersBlock.substr(pos, lineEnd - pos);
                pos = (lineEnd < headersBlock.size()) ? (lineEnd + 2) : headersBlock.size();

                size_t colon = line.find(':');
                if (colon == std::string_view::npos)
                {
                    continue;
                }

                std::string key = ToLowerAscii(TrimAscii(line.substr(0, colon)));
                if (key == headerNameLower)
                {
                    outValue = std::string(TrimAscii(line.substr(colon + 1)));
                    return true;
                }
            }
            return false;
        }

        bool TryJsonValueAsBool(const nlohmann::json& v, bool& outVal)
        {
            if (v.is_boolean())
            {
                outVal = v.get<bool>();
                return true;
            }
            if (v.is_number_integer() || v.is_number_unsigned())
            {
                outVal = (v.get<int64_t>() != 0);
                return true;
            }
            if (v.is_number_float())
            {
                outVal = (std::abs(v.get<double>()) > 1e-6);
                return true;
            }
            return false;
        }

        bool IsMotorLikeDevice(std::string_view lowerType, std::string_view deviceName)
        {
            if (lowerType == "canmotor")
            {
                return true;
            }
            if (lowerType == "simdevice" || lowerType == "simdevices")
            {
                std::string lowerDev = ToLowerAscii(deviceName);
                if (lowerDev.find("/rotor sensor") != std::string::npos ||
                    lowerDev.find("/fwd limit") != std::string::npos ||
                    lowerDev.find("/rev limit") != std::string::npos)
                {
                    return false;
                }
                return lowerDev.find("talon") != std::string::npos ||
                       lowerDev.find("spark") != std::string::npos ||
                       lowerDev.find("kraken") != std::string::npos ||
                       lowerDev.find("falcon") != std::string::npos ||
                       lowerDev.find("victor") != std::string::npos;
            }
            return false;
        }
    }

    struct HALSimWebSocketServer::DeviceRegistry
    {
        std::unordered_set<std::string> discoveredKeys;
        std::unordered_map<std::string, nlohmann::json> mergedPayloads;
        std::string lastDriverStationJson;

        void Clear()
        {
            discoveredKeys.clear();
            mergedPayloads.clear();
            lastDriverStationJson.clear();
        }
    };

    HALSimWebSocketServer::HALSimWebSocketServer(const BridgeConfig& config)
        : config(config),
        isRunning(false),
        isConnected(false),
        dsEnabled(false),
        dsAutonomous(false),
        startTime(std::chrono::steady_clock::now()),
        deviceRegistry(std::make_unique<DeviceRegistry>())
    {}

    HALSimWebSocketServer::~HALSimWebSocketServer()
    {
        Stop();
    }

    void HALSimWebSocketServer::ResetSessionState()
    {
        dsStateReceived = false;
        dsAttached = false;
        dsEnabled = false;
        dsAutonomous = false;
        dsTest = false;
        dsEstop = false;
        dsFmsAttached = false;
        dsUpdatePending = false;
        joystickActive = false;
        motorActivityDetected = false;
        phoenix6Detected = false;
        legacySimDeviceDetected = false;
        dutyCycleEncoderDetected = false;

        {
            std::lock_guard<std::mutex> lock(inputsMutex);
            currentInputs = Control::SimInputs{};
            hasNewInputs = false;
            if (simDispatcher)
            {
                simDispatcher->ResetSessionState();
            }
        }
        {
            std::lock_guard<std::mutex> dLock(devicesMutex);
            if (deviceRegistry)
            {
                deviceRegistry->Clear();
            }
        }
        {
            std::lock_guard<std::mutex> sLock(statsMutex);
            lastDsPacketTime = -1.0;
            lastMotorPacketTime = -1.0;
        }
    }

    bool HALSimWebSocketServer::Start()
    {
        if (isRunning)
        {
            return true;
        }

        WSADATA wsaData;
        int wsaErr = WSAStartup(MAKEWORD(2, 2), &wsaData);
        if (wsaErr != 0)
        {
            SIM_LOG_ERROR("WSAStartup failed with error: " << wsaErr);
            return false;
        }

        SOCKET sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (sock == INVALID_SOCKET)
        {
            SIM_LOG_ERROR("Failed to create bridge listening socket: " << WSAGetLastError());
            WSACleanup();
            return false;
        }

        // Reuse address to avoid bind conflicts during rapid relaunch
        int opt = 1;
        setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&opt), sizeof(opt));

        sockaddr_in serverAddr = {};
        serverAddr.sin_family = AF_INET;
        serverAddr.sin_addr.s_addr = htonl(INADDR_ANY);
        serverAddr.sin_port = htons(config.port);

        if (bind(sock, reinterpret_cast<sockaddr*>(&serverAddr), sizeof(serverAddr)) == SOCKET_ERROR)
        {
            SIM_LOG_ERROR("Failed to bind HALSim socket to port " << config.port << ": " << WSAGetLastError());
            closesocket(sock);
            WSACleanup();
            return false;
        }

        if (listen(sock, 4) == SOCKET_ERROR)
        {
            SIM_LOG_ERROR("Failed to listen on HALSim socket: " << WSAGetLastError());
            closesocket(sock);
            WSACleanup();
            return false;
        }

        startTime = std::chrono::steady_clock::now();
        listenSocket = static_cast<uintptr_t>(sock);
        isRunning = true;
        workerThread = std::thread(&HALSimWebSocketServer::RunServerLoop, this);

        SIM_LOG_INFO("WPILib HALSim WebSocket Server listening on ws://127.0.0.1:"
            << config.port << config.endpoint);
        return true;
    }

    void HALSimWebSocketServer::Stop()
    {
        if (!isRunning)
        {
            return;
        }

        isRunning = false;
        isConnected = false;

        if (listenSocket != ~0ULL)
        {
            closesocket(static_cast<SOCKET>(listenSocket));
            listenSocket = ~0ULL;
        }

        if (workerThread.joinable())
        {
            workerThread.join();
        }

        WSACleanup();
        SIM_LOG_INFO("WPILib HALSim WebSocket Server shut down cleanly.");
    }

    bool HALSimWebSocketServer::IsRunning() const
    {
        return isRunning;
    }

    bool HALSimWebSocketServer::IsClientConnected() const
    {
        return isConnected;
    }

    bool HALSimWebSocketServer::UpdateInputs(Control::SimInputs& outInputs)
    {
        std::lock_guard<std::mutex> lock(inputsMutex);
        if (!hasNewInputs)
        {
            return false;
        }

        outInputs = currentInputs;
        hasNewInputs = false;
        return true;
    }

    void HALSimWebSocketServer::SetDriverStation(bool enabled, bool autonomous)
    {
        dsEnabled = enabled;
        dsAutonomous = autonomous;
        dsStateReceived = true;
        dsAttached = true;
        dsUpdatePending = true;
    }

    bool HALSimWebSocketServer::IsDriverStationEnabled() const
    {
        return dsEnabled.load() && !dsEstop.load();
    }

    bool HALSimWebSocketServer::IsAutonomous() const
    {
        return dsAutonomous.load();
    }

    bool HALSimWebSocketServer::IsTestMode() const
    {
        return dsTest.load();
    }

    bool HALSimWebSocketServer::IsEStopped() const
    {
        return dsEstop.load();
    }

    bool HALSimWebSocketServer::IsDriverStationAttached() const
    {
        return dsAttached.load() || joystickActive.load();
    }

    bool HALSimWebSocketServer::HasReceivedDriverStationState() const
    {
        return dsStateReceived.load();
    }

    bool HALSimWebSocketServer::HasJoystickActivity() const
    {
        return joystickActive.load();
    }

    bool HALSimWebSocketServer::HasMotorActivity() const
    {
        return motorActivityDetected.load();
    }

    BridgeStatistics HALSimWebSocketServer::GetStatistics() const
    {
        std::lock_guard<std::mutex> lock(statsMutex);
        return stats;
    }

    BridgeDiagnosticsSnapshot HALSimWebSocketServer::GetDiagnosticsSnapshot() const
    {
        BridgeDiagnosticsSnapshot snap;
        snap.running = isRunning.load();
        snap.connected = isConnected.load();
        snap.dsStateReceived = dsStateReceived.load();
        snap.dsAttached = IsDriverStationAttached();
        snap.dsEnabled = IsDriverStationEnabled();
        snap.dsAutonomous = dsAutonomous.load();
        snap.dsTest = dsTest.load();
        snap.dsEstop = dsEstop.load();
        snap.dsFmsAttached = dsFmsAttached.load();
        snap.joystickActive = joystickActive.load();
        snap.motorActivityDetected = motorActivityDetected.load();
        snap.phoenix6Detected = phoenix6Detected.load();
        snap.legacySimDeviceDetected = legacySimDeviceDetected.load();

        const double nowSec = std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count();
        {
            std::lock_guard<std::mutex> sLock(statsMutex);
            snap.stats = stats;
            if (stats.packetsReceived > 0)
            {
                snap.secondsSinceLastPacket = std::max(0.0, nowSec - stats.lastPacketTime);
            }
            if (lastDsPacketTime >= 0.0)
            {
                snap.secondsSinceLastDsPacket = std::max(0.0, nowSec - lastDsPacketTime);
            }
            if (lastMotorPacketTime >= 0.0)
            {
                snap.secondsSinceLastMotorPacket = std::max(0.0, nowSec - lastMotorPacketTime);
            }
        }

        std::shared_ptr<SimDeviceDispatcher> disp;
        {
            std::lock_guard<std::mutex> iLock(inputsMutex);
            disp = simDispatcher;
        }

        {
            std::lock_guard<std::mutex> dLock(devicesMutex);
            if (deviceRegistry)
            {
                snap.discoveredDeviceCount = deviceRegistry->discoveredKeys.size();
                snap.lastDriverStationJson = deviceRegistry->lastDriverStationJson;

                for (const auto& [key, payload] : deviceRegistry->mergedPayloads)
                {
                    if (!payload.is_object() || !payload.contains("type") || !payload["type"].is_string())
                    {
                        continue;
                    }
                    std::string typeStr = payload["type"].get<std::string>();
                    std::string lowerType = ToLowerAscii(typeStr);
                    std::string devStr = (payload.contains("device") && payload["device"].is_string())
                        ? payload["device"].get<std::string>()
                        : "";

                    if (!IsMotorLikeDevice(lowerType, devStr))
                    {
                        continue;
                    }

                    MotorDiagnosticEntry entry;
                    entry.deviceName = devStr.empty() ? key : devStr;

                    DeviceType parsedType = DeviceType::Unknown;
                    uint32_t parsedId = 0;
                    std::string parsedBus;
                    if (SimDeviceDispatcher::ParseDeviceString(entry.deviceName, parsedType, parsedId, parsedBus))
                    {
                        entry.canId = static_cast<int>(parsedId);
                        if (disp)
                        {
                            if (const auto* binding = disp->FindMotorBinding(parsedId))
                            {
                                entry.mappedSlot = static_cast<int>(binding->motorSlot);
                            }
                        }
                    }

                    if (payload.contains("data") && payload["data"].is_object())
                    {
                        std::ostringstream oss;
                        bool first = true;
                        for (const auto& [dk, dv] : payload["data"].items())
                        {
                            if (!first) oss << ", ";
                            first = false;
                            oss << dk << "=";
                            if (dv.is_number())
                            {
                                double num = dv.get<double>();
                                char buf[32];
                                std::snprintf(buf, sizeof(buf), "%.3g", num);
                                oss << buf;
                                if (std::abs(num) > 1e-4)
                                {
                                    std::string nk = NormalizeFieldKey(dk);
                                    if (nk != "busvoltage" && nk != "supplyvoltage")
                                    {
                                        entry.hasActiveCommand = true;
                                    }
                                }
                            }
                            else if (dv.is_boolean())
                            {
                                oss << (dv.get<bool>() ? "true" : "false");
                            }
                            else
                            {
                                oss << dv.dump();
                            }
                        }
                        entry.rawKeysSummary = oss.str();
                    }

                    snap.motorDevices.push_back(std::move(entry));
                }
            }
        }

        std::sort(snap.motorDevices.begin(), snap.motorDevices.end(),
            [](const MotorDiagnosticEntry& a, const MotorDiagnosticEntry& b)
            {
                if (a.canId != b.canId) return a.canId < b.canId;
                return a.deviceName < b.deviceName;
            });

        return snap;
    }

    std::vector<uint8_t> HALSimWebSocketServer::EncodeTextFrame(std::string_view text)
    {
        return EncodeControlOrDataFrame(0x81, text); // FIN (0x80) | Text (0x01)
    }

    bool HALSimWebSocketServer::DecodeFrameEx(std::vector<uint8_t>& inOutBuffer,
        std::string& outPayload, uint8_t& outOpcode, bool& outFin, bool& outProtocolError)
    {
        outProtocolError = false;
        outFin = true;

        if (inOutBuffer.size() < 2)
        {
            return false;
        }

        uint8_t b0 = inOutBuffer[0];
        uint8_t b1 = inOutBuffer[1];

        if ((b0 & 0x70) != 0)
        {
            outProtocolError = true; // Unsupported RSV bits (e.g., unnegotiated extension)
            return false;
        }

        outFin = (b0 & 0x80) != 0;
        outOpcode = b0 & 0x0F;
        bool masked = (b1 & 0x80) != 0;
        uint64_t payloadLen = b1 & 0x7F;

        size_t headerSize = 2;

        if (payloadLen == 126)
        {
            if (inOutBuffer.size() < 4)
            {
                return false;
            }
            payloadLen = (static_cast<uint64_t>(inOutBuffer[2]) << 8) | inOutBuffer[3];
            headerSize = 4;
        }
        else if (payloadLen == 127)
        {
            if (inOutBuffer.size() < 10)
            {
                return false;
            }
            payloadLen = 0;
            for (size_t i = 0; i < 8; ++i)
            {
                payloadLen = (payloadLen << 8) | inOutBuffer[2 + i];
            }
            headerSize = 10;
        }

        if (payloadLen > kMaxWebSocketPayloadBytes)
        {
            outProtocolError = true;
            return false;
        }

        uint8_t mask[4] = { 0 };
        if (masked)
        {
            if (inOutBuffer.size() < headerSize + 4)
            {
                return false;
            }
            mask[0] = inOutBuffer[headerSize];
            mask[1] = inOutBuffer[headerSize + 1];
            mask[2] = inOutBuffer[headerSize + 2];
            mask[3] = inOutBuffer[headerSize + 3];
            headerSize += 4;
        }

        if (inOutBuffer.size() < headerSize + payloadLen)
        {
            return false; // Wait for full payload
        }

        outPayload.resize(static_cast<size_t>(payloadLen));
        for (size_t i = 0; i < static_cast<size_t>(payloadLen); ++i)
        {
            uint8_t byteVal = inOutBuffer[headerSize + i];
            if (masked)
            {
                byteVal ^= mask[i % 4];
            }
            outPayload[i] = static_cast<char>(byteVal);
        }

        inOutBuffer.erase(inOutBuffer.begin(), inOutBuffer.begin() + static_cast<ptrdiff_t>(headerSize + payloadLen));
        return true;
    }

    bool HALSimWebSocketServer::DecodeFrame(std::vector<uint8_t>& inOutBuffer,
        std::string& outPayload, uint8_t& outOpcode)
    {
        bool fin = true;
        bool protocolError = false;
        return DecodeFrameEx(inOutBuffer, outPayload, outOpcode, fin, protocolError);
    }

    bool HALSimWebSocketServer::DispatchIncomingJson(std::string_view jsonText)
    {
        nlohmann::json root;
        try
        {
            root = nlohmann::json::parse(jsonText);
        }
        catch (const std::exception& e)
        {
            SIM_LOG_WARN("Failed to parse incoming WebSocket JSON: " << e.what());
            return false;
        }

        // Check if lockstep coordinator acknowledges incoming frame
        if (lockstepCoordinator && lockstepCoordinator->IsEnabled())
        {
            lockstepCoordinator->ProcessIncomingFrame(jsonText);
        }

        const double nowSec = std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count();

        auto recordDeviceInMemory = [this](const nlohmann::json& j, const std::string& type, const std::string& device)
        {
            std::string key = device.empty() ? type : (type + ":" + device);
            if (key.empty()) return;

            std::lock_guard<std::mutex> dLock(devicesMutex);
            if (!deviceRegistry) return;

            deviceRegistry->discoveredKeys.insert(key);
            auto it = deviceRegistry->mergedPayloads.find(key);
            if (it == deviceRegistry->mergedPayloads.end())
            {
                deviceRegistry->mergedPayloads.emplace(key, j);
            }
            else
            {
                auto& merged = it->second;
                if (j.contains("type")) merged["type"] = j["type"];
                if (j.contains("device")) merged["device"] = j["device"];
                const char* dataKey = j.contains("data") ? "data" : (j.contains("values") ? "values" : nullptr);
                if (dataKey && j[dataKey].is_object())
                {
                    if (!merged.contains("data") || !merged["data"].is_object())
                    {
                        merged["data"] = nlohmann::json::object();
                    }
                    for (const auto& [k, v] : j[dataKey].items())
                    {
                        merged["data"][k] = v;
                    }
                }
            }
        };

        auto processSingleMessage = [this, nowSec, &recordDeviceInMemory](const nlohmann::json& j) -> bool
        {
            if (!j.is_object() || !j.contains("type") || !j["type"].is_string())
            {
                return false;
            }

            std::string type = j["type"].get<std::string>();
            std::string lowerType = ToLowerAscii(type);

            // Extract device identifier (string, integer, or keyed under "name")
            std::string device;
            if (j.contains("device"))
            {
                if (j["device"].is_string())
                {
                    device = j["device"].get<std::string>();
                }
                else if (j["device"].is_number())
                {
                    device = std::to_string(j["device"].get<int64_t>());
                }
            }
            else if (j.contains("name") && j["name"].is_string())
            {
                device = j["name"].get<std::string>();
            }

            // Detect client protocol flavor automatically
            if (lowerType == "canmotor" || lowerType == "canencoder" ||
                lowerType == "cangyro" || lowerType == "candio" ||
                device.find("(v6)") != std::string::npos)
            {
                phoenix6Detected = true;
            }
            else if (lowerType == "simdevice" || lowerType == "simdevices")
            {
                if (device.find("TalonFX[") != std::string::npos ||
                    device.find("SPARK") != std::string::npos ||
                    device.find("CANcoder[") != std::string::npos ||
                    device.find("Pigeon2[") != std::string::npos ||
                    device.find("navX") != std::string::npos)
                {
                    legacySimDeviceDetected = true;
                }
            }
            else if (lowerType == "dutycycle")
            {
                dutyCycleEncoderDetected = true;
            }

            recordDeviceInMemory(j, type, device);

            // Extract payload object (under "data" or "values")
            const nlohmann::json* dataPtr = nullptr;
            if (j.contains("data") && j["data"].is_object())
            {
                dataPtr = &j["data"];
            }
            else if (j.contains("values") && j["values"].is_object())
            {
                dataPtr = &j["values"];
            }
            else
            {
                return !device.empty();
            }
            const nlohmann::json& data = *dataPtr;

            // 1. DriverStation
            if (lowerType == "driverstation" || lowerType == "ds")
            {
                bool prevEn = dsEnabled.load();
                bool prevAuto = dsAutonomous.load();
                bool prevTest = dsTest.load();
                bool prevEstop = dsEstop.load();
                bool prevAttached = dsAttached.load();
                bool sawExplicitState = false;
                double matchTimeVal = 0.0;
                bool hasMatchTime = false;

                for (const auto& [rawKey, v] : data.items())
                {
                    std::string nk = NormalizeFieldKey(rawKey);
                    bool bVal = false;
                    if (nk == "enabled" || nk == "isenabled" || nk == "robotenabled")
                    {
                        if (TryJsonValueAsBool(v, bVal)) { dsEnabled = bVal; sawExplicitState = true; }
                    }
                    else if (nk == "autonomous" || nk == "auto" || nk == "isautonomous")
                    {
                        if (TryJsonValueAsBool(v, bVal)) { dsAutonomous = bVal; sawExplicitState = true; }
                    }
                    else if (nk == "test" || nk == "istest")
                    {
                        if (TryJsonValueAsBool(v, bVal)) { dsTest = bVal; sawExplicitState = true; }
                    }
                    else if (nk == "estop" || nk == "emergencystop")
                    {
                        if (TryJsonValueAsBool(v, bVal)) { dsEstop = bVal; sawExplicitState = true; }
                    }
                    else if (nk == "ds" || nk == "dsattached")
                    {
                        if (TryJsonValueAsBool(v, bVal)) { dsAttached = bVal; sawExplicitState = true; }
                    }
                    else if (nk == "fms" || nk == "fmsattached")
                    {
                        if (TryJsonValueAsBool(v, bVal)) { dsFmsAttached = bVal; }
                    }
                    else if (nk == "newdata")
                    {
                        if (TryJsonValueAsBool(v, bVal) && bVal) { dsAttached = true; }
                    }
                    else if (nk == "matchtime" && v.is_number())
                    {
                        matchTimeVal = v.get<double>();
                        hasMatchTime = true;
                    }
                }

                if (sawExplicitState)
                {
                    dsStateReceived = true;
                }

                {
                    std::lock_guard<std::mutex> sLock(statsMutex);
                    stats.driverStationPackets++;
                    lastDsPacketTime = nowSec;
                }
                {
                    std::lock_guard<std::mutex> dLock(devicesMutex);
                    if (deviceRegistry)
                    {
                        auto dsIt = deviceRegistry->mergedPayloads.find("DriverStation");
                        if (dsIt != deviceRegistry->mergedPayloads.end())
                        {
                            deviceRegistry->lastDriverStationJson = dsIt->second.dump();
                        }
                        else
                        {
                            deviceRegistry->lastDriverStationJson = j.dump();
                        }
                    }
                }

                if (dsEnabled.load() != prevEn || dsAutonomous.load() != prevAuto ||
                    dsTest.load() != prevTest || dsEstop.load() != prevEstop ||
                    dsAttached.load() != prevAttached)
                {
                    SIM_LOG_INFO("DriverStation from HALSim client: enabled="
                        << (dsEnabled.load() ? "true" : "false")
                        << ", auto=" << (dsAutonomous.load() ? "true" : "false")
                        << ", test=" << (dsTest.load() ? "true" : "false")
                        << ", estop=" << (dsEstop.load() ? "true" : "false")
                        << ", ds=" << (dsAttached.load() ? "true" : "false"));
                }

                {
                    std::lock_guard<std::mutex> lock(inputsMutex);
                    currentInputs.robotEnabled = dsEnabled.load() && !dsEstop.load();
                    currentInputs.isAutonomous = dsAutonomous.load();
                    if (hasMatchTime)
                    {
                        currentInputs.matchTime = matchTimeVal;
                    }
                    hasNewInputs = true;
                }
                return true;
            }

            // 2. Joystick (tracks real Driver Station presence even when DS state is not forwarded)
            if (lowerType == "joystick")
            {
                bool hasLiveControls = false;
                for (const auto& [rawKey, v] : data.items())
                {
                    std::string nk = NormalizeFieldKey(rawKey);
                    if ((nk == "axes" || nk == "buttons" || nk == "povs") && v.is_array() && !v.empty())
                    {
                        hasLiveControls = true;
                        break;
                    }
                }
                if (hasLiveControls)
                {
                    joystickActive = true;
                    dsAttached = true;
                }
                {
                    std::lock_guard<std::mutex> sLock(statsMutex);
                    stats.joystickPackets++;
                }
                return true;
            }

            // 3. PWM (Servos + Legacy PWM ESCs)
            if (lowerType == "pwm")
            {
                int channel = -1;
                try
                {
                    channel = std::stoi(device);
                }
                catch (...) {}

                if (channel >= 0 && channel < static_cast<int>(Control::MAX_PWM_CHANNELS))
                {
                    bool hasPos = false;
                    double posVal = 0.0;
                    bool hasSpeed = false;
                    double spdVal = 0.0;
                    bool hasPulse = false;
                    double pulseVal = 0.0;
                    bool hasVoltage = false;
                    double voltVal = 0.0;

                    for (const auto& [rawKey, v] : data.items())
                    {
                        if (!v.is_number()) continue;
                        std::string nk = NormalizeFieldKey(rawKey);
                        if (nk == "position") { hasPos = true; posVal = v.get<double>(); }
                        else if (nk == "speed") { hasSpeed = true; spdVal = v.get<double>(); }
                        else if (nk == "raw" || nk == "pulse") { hasPulse = true; pulseVal = v.get<double>(); }
                        else if (nk == "voltage") { hasVoltage = true; voltVal = v.get<double>(); }
                    }

                    {
                        std::lock_guard<std::mutex> sLock(statsMutex);
                        stats.pwmPackets++;
                    }

                    if (!hasPos && !hasSpeed && !hasPulse && !hasVoltage)
                    {
                        // Metadata-only PWM frame (e.g. "<zero_latch": false, "<period_scale": 3)
                        return false;
                    }

                    std::lock_guard<std::mutex> lock(inputsMutex);
                    bool isPositionalServo = false;
                    if (hasPos)
                    {
                        currentInputs.pwmCommands[channel].position = std::clamp(posVal, 0.0, 1.0);
                        currentInputs.pwmCommands[channel].isServo = true;
                        currentInputs.pwmCommands[channel].pulseWidthUs = 1000.0 + currentInputs.pwmCommands[channel].position * 1000.0;
                        isPositionalServo = true;
                    }
                    if (hasSpeed)
                    {
                        currentInputs.pwmCommands[channel].speed = std::clamp(spdVal, -1.0, 1.0);
                        if (!isPositionalServo)
                        {
                            currentInputs.pwmCommands[channel].isServo = false;
                        }
                    }
                    if (hasPulse)
                    {
                        currentInputs.pwmCommands[channel].pulseWidthUs = pulseVal;
                        if (!isPositionalServo && pulseVal >= 400.0 && pulseVal <= 2600.0)
                        {
                            currentInputs.pwmCommands[channel].position = std::clamp((pulseVal - 1000.0) / 1000.0, 0.0, 1.0);
                            currentInputs.pwmCommands[channel].isServo = true;
                            isPositionalServo = true;
                        }
                    }

                    // Legacy PWM ESC fallback on channels 0..7 ONLY when no CAN SimDeviceDispatcher owns motorSlots[0..7]
                    if (!simDispatcher && !isPositionalServo && channel < 8 && (hasSpeed || hasVoltage))
                    {
                        double demand = hasSpeed ? (spdVal * 12.0) : voltVal;
                        currentInputs.motorCommands[channel].mode = Control::MotorControlMode::Voltage;
                        currentInputs.motorCommands[channel].demand = std::clamp(demand, -12.0, 12.0);
                        if (std::abs(demand) > 1e-4)
                        {
                            motorActivityDetected = true;
                        }
                    }

                    hasNewInputs = true;
                    return true;
                }
                return false;
            }

            // 4. CANMotor / SimDevice motor routing
            if (lowerType == "canmotor" || lowerType == "simdevice" || lowerType == "simdevices")
            {
                SimDeviceDispatcher::SimDeviceFrameFields fields;
                fields.numbers.reserve(data.size());
                bool hasNonZeroMotorSignal = false;

                for (const auto& [k, v] : data.items())
                {
                    if (v.is_number())
                    {
                        double val = v.get<double>();
                        fields.numbers.emplace_back(k, val);
                        if (std::isfinite(val))
                        {
                            std::string nk = NormalizeFieldKey(k);
                            if ((nk == "supplycurrent" || nk == "torquecurrent" || nk == "statorcurrent") && std::abs(val) > 0.05)
                            {
                                hasNonZeroMotorSignal = true;
                            }
                            else if ((nk == "percentoutput" || nk == "dutycycle" || nk == "motorvoltage" ||
                                      nk == "voltage" || nk == "appliedoutput" || nk == "motoroutput" ||
                                      nk == "motoroutputlead" || nk == "bridgeoutput" || nk == "output") &&
                                     std::abs(val) > 1e-4)
                            {
                                hasNonZeroMotorSignal = true;
                            }
                        }
                    }
                    else if (v.is_boolean())
                    {
                        fields.booleans.emplace_back(k, v.get<bool>());
                    }
                }

                if (hasNonZeroMotorSignal && IsMotorLikeDevice(lowerType, device))
                {
                    motorActivityDetected = true;
                }

                std::lock_guard<std::mutex> lock(inputsMutex);
                if (simDispatcher)
                {
                    if (simDispatcher->DispatchIncomingFields(type, device, fields, currentInputs))
                    {
                        hasNewInputs = true;
                        {
                            std::lock_guard<std::mutex> sLock(statsMutex);
                            stats.motorPackets++;
                            lastMotorPacketTime = nowSec;
                        }
                        if (lockstepCoordinator && lockstepCoordinator->IsEnabled())
                        {
                            lockstepCoordinator->OnRobotStepAcknowledged();
                        }
                        return true;
                    }
                    if (IsMotorLikeDevice(lowerType, device))
                    {
                        std::lock_guard<std::mutex> sLock(statsMutex);
                        stats.unmatchedMotorPackets++;
                    }
                    return false;
                }
                else
                {
                    // Legacy Reference2026 fallback when no SimDeviceDispatcher is attached
                    DeviceType parsedType = DeviceType::Unknown;
                    uint32_t canId = 0;
                    std::string bus;
                    if (SimDeviceDispatcher::ParseDeviceString(device, parsedType, canId, bus) && canId <= 7)
                    {
                        int targetIdx = (canId % 2 == 1)
                            ? static_cast<int>((canId - 1) / 2)
                            : static_cast<int>(4 + (canId / 2));

                        if (targetIdx >= 0 && targetIdx < 8)
                        {
                            double demand = 0.0;
                            Control::MotorControlMode mode = Control::MotorControlMode::Voltage;
                            bool matched = false;

                            for (const auto& [k, val] : fields.numbers)
                            {
                                std::string nk = NormalizeFieldKey(k);
                                if (nk == "motorvoltage" || nk == "voltage")
                                {
                                    demand = val;
                                    mode = Control::MotorControlMode::Voltage;
                                    matched = true;
                                    break;
                                }
                                if (nk == "percentoutput" || nk == "motoroutputlead" ||
                                    nk == "appliedoutput" || nk == "dutycycle" || nk == "bridgeoutput")
                                {
                                    demand = val * 12.0;
                                    mode = Control::MotorControlMode::Voltage;
                                    matched = true;
                                    break;
                                }
                                if (nk == "torquecurrent")
                                {
                                    demand = val;
                                    mode = Control::MotorControlMode::TorqueCurrent;
                                    matched = true;
                                }
                            }

                            if (matched)
                            {
                                currentInputs.motorCommands[targetIdx].mode = mode;
                                currentInputs.motorCommands[targetIdx].demand = (mode == Control::MotorControlMode::Voltage)
                                    ? std::clamp(demand, -12.0, 12.0)
                                    : demand;
                                hasNewInputs = true;
                                {
                                    std::lock_guard<std::mutex> sLock(statsMutex);
                                    stats.motorPackets++;
                                    lastMotorPacketTime = nowSec;
                                }
                                return true;
                            }
                        }
                    }
                }
            }

            return false;
        };

        if (root.is_array())
        {
            bool anyHandled = false;
            for (const auto& item : root)
            {
                if (processSingleMessage(item))
                {
                    anyHandled = true;
                }
            }
            return anyHandled;
        }
        else if (root.is_object())
        {
            return processSingleMessage(root);
        }

        return false;
    }

    void HALSimWebSocketServer::SendOutputs(const Control::SimOutputs& outputs)
    {
        std::lock_guard<std::mutex> lock(outputsMutex);
        latestOutputs = outputs;
    }

    bool HALSimWebSocketServer::DumpSimDevices(const std::string& filepath) const
    {
        nlohmann::json dump;
        {
            std::lock_guard<std::mutex> lock(devicesMutex);
            dump["deviceCount"] = deviceRegistry ? deviceRegistry->discoveredKeys.size() : 0;
            dump["devices"] = nlohmann::json::array();

            if (deviceRegistry)
            {
                std::vector<std::string> sortedKeys(
                    deviceRegistry->discoveredKeys.begin(),
                    deviceRegistry->discoveredKeys.end());
                std::sort(sortedKeys.begin(), sortedKeys.end());

                for (const auto& key : sortedKeys)
                {
                    nlohmann::json item;
                    item["name"] = key;
                    auto it = deviceRegistry->mergedPayloads.find(key);
                    if (it != deviceRegistry->mergedPayloads.end())
                    {
                        item["payload"] = it->second;
                        item["lastPayload"] = it->second.dump();
                    }
                    dump["devices"].push_back(std::move(item));
                }
            }
        }

        std::filesystem::path p(filepath);
        if (p.has_parent_path())
        {
            std::error_code ec;
            std::filesystem::create_directories(p.parent_path(), ec);
        }

        std::ofstream out(filepath);
        if (!out.is_open())
        {
            SIM_LOG_ERROR("Failed to open file for SimDevice dump: " << filepath);
            return false;
        }
        out << dump.dump(4);
        SIM_LOG_INFO("Dumped " << dump["deviceCount"].get<size_t>() << " SimDevices to: " << filepath);
        return true;
    }

    void HALSimWebSocketServer::SetDispatcher(std::shared_ptr<SimDeviceDispatcher> dispatcher)
    {
        std::lock_guard<std::mutex> lock(inputsMutex);
        simDispatcher = dispatcher;
    }

    std::shared_ptr<SimDeviceDispatcher> HALSimWebSocketServer::GetDispatcher() const
    {
        std::lock_guard<std::mutex> lock(inputsMutex);
        return simDispatcher;
    }

    void HALSimWebSocketServer::SetLockstepCoordinator(std::shared_ptr<LockstepCoordinator> coordinator)
    {
        std::lock_guard<std::mutex> lock(inputsMutex);
        lockstepCoordinator = coordinator;
    }

    std::shared_ptr<LockstepCoordinator> HALSimWebSocketServer::GetLockstepCoordinator() const
    {
        std::lock_guard<std::mutex> lock(inputsMutex);
        return lockstepCoordinator;
    }

    void HALSimWebSocketServer::RunServerLoop()
    {
        SOCKET listenSock = static_cast<SOCKET>(listenSocket);

        while (isRunning)
        {
            fd_set readFds;
            FD_ZERO(&readFds);
            FD_SET(listenSock, &readFds);

            timeval tv = { 0, 50000 }; // 50 ms select timeout
            int activity = select(0, &readFds, nullptr, nullptr, &tv);

            if (activity <= 0 || !FD_ISSET(listenSock, &readFds))
            {
                continue;
            }

            sockaddr_in clientAddr = {};
            int addrLen = sizeof(clientAddr);
            SOCKET clientSock = accept(listenSock, reinterpret_cast<sockaddr*>(&clientAddr), &addrLen);
            if (clientSock == INVALID_SOCKET)
            {
                continue;
            }

            // Configure low-latency non-blocking socket with generous buffers for 600+ device startup bursts
            int noDelay = 1;
            setsockopt(clientSock, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&noDelay), sizeof(noDelay));
            int bufSize = 262144;
            setsockopt(clientSock, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&bufSize), sizeof(bufSize));
            setsockopt(clientSock, SOL_SOCKET, SO_SNDBUF, reinterpret_cast<const char*>(&bufSize), sizeof(bufSize));

            u_long nonBlocking = 1;
            ioctlsocket(clientSock, FIONBIO, &nonBlocking);

            ResetSessionState();

            std::vector<uint8_t> readBuffer;
            readBuffer.reserve(65536);
            bool handshaked = false;
            bool clientAlive = true;

            bool assemblingFragment = false;
            uint8_t fragmentOpcode = 0;
            std::string fragmentBuffer;
            int packetLogCount = 0;

            std::unordered_map<std::string, std::string> lastSentByKey;
            const SimDeviceDispatcher* lastDispatcherPtr = nullptr;

            auto lastPublish = std::chrono::steady_clock::now();
            auto lastFullRefresh = std::chrono::steady_clock::now() - std::chrono::seconds(1);

            auto sendFrameChecked = [&](const std::vector<uint8_t>& frame, bool countStat) -> bool
            {
                if (!SendAll(clientSock, frame.data(), frame.size(), isRunning))
                {
                    clientAlive = false;
                    return false;
                }
                if (countStat)
                {
                    std::lock_guard<std::mutex> sLock(statsMutex);
                    stats.packetsSent++;
                    stats.bytesSent += frame.size();
                }
                return true;
            };

            auto sendTextIfChanged = [&](const std::string& cacheKey, const std::string& jsonStr, bool forceRefresh) -> bool
            {
                auto it = lastSentByKey.find(cacheKey);
                if (!forceRefresh && it != lastSentByKey.end() && it->second == jsonStr)
                {
                    return true;
                }
                std::vector<uint8_t> frame = EncodeTextFrame(jsonStr);
                if (!sendFrameChecked(frame, true))
                {
                    return false;
                }
                lastSentByKey[cacheKey] = jsonStr;
                return true;
            };

            while (isRunning && clientAlive)
            {
                fd_set cFds;
                FD_ZERO(&cFds);
                FD_SET(clientSock, &cFds);

                timeval cTv = { 0, 5000 }; // 5 ms poll slice
                int cAct = select(0, &cFds, nullptr, nullptr, &cTv);

                if (cAct < 0)
                {
                    clientAlive = false;
                    break;
                }

                if (cAct > 0 && FD_ISSET(clientSock, &cFds))
                {
                    // Drain all buffered bytes up to 2 MiB per iteration
                    char tempBuf[32768];
                    size_t drained = 0;
                    while (drained < (2ULL * 1024ULL * 1024ULL))
                    {
                        int bytes = recv(clientSock, tempBuf, sizeof(tempBuf), 0);
                        if (bytes > 0)
                        {
                            readBuffer.insert(readBuffer.end(), tempBuf, tempBuf + bytes);
                            drained += static_cast<size_t>(bytes);
                            std::lock_guard<std::mutex> sLock(statsMutex);
                            stats.bytesReceived += static_cast<uint64_t>(bytes);
                        }
                        else if (bytes == 0)
                        {
                            clientAlive = false;
                            break;
                        }
                        else
                        {
                            int err = WSAGetLastError();
                            if (err == WSAEWOULDBLOCK)
                            {
                                break;
                            }
                            clientAlive = false;
                            break;
                        }
                    }
                }

                if (!clientAlive)
                {
                    break;
                }

                // 1. Process HTTP WebSocket Handshake (case-insensitive RFC 6455)
                if (!handshaked)
                {
                    std::string_view req(reinterpret_cast<const char*>(readBuffer.data()), readBuffer.size());
                    size_t headerEnd = req.find("\r\n\r\n");
                    if (headerEnd != std::string_view::npos)
                    {
                        std::string_view headersBlock = req.substr(0, headerEnd);
                        std::string clientKey;
                        if (ExtractHttpHeaderCaseInsensitive(headersBlock, "sec-websocket-key", clientKey) &&
                            !clientKey.empty())
                        {
                            std::string protocolResponseHeader;
                            std::string clientProto;
                            if (ExtractHttpHeaderCaseInsensitive(headersBlock, "sec-websocket-protocol", clientProto) &&
                                !clientProto.empty())
                            {
                                size_t comma = clientProto.find(',');
                                if (comma != std::string::npos)
                                {
                                    clientProto = std::string(TrimAscii(std::string_view(clientProto).substr(0, comma)));
                                }
                                if (!clientProto.empty())
                                {
                                    protocolResponseHeader = "Sec-WebSocket-Protocol: " + clientProto + "\r\n";
                                }
                            }

                            std::string acceptKey = ComputeWebSocketAcceptKey(clientKey);
                            std::string resp =
                                "HTTP/1.1 101 Switching Protocols\r\n"
                                "Upgrade: websocket\r\n"
                                "Connection: Upgrade\r\n"
                                "Sec-WebSocket-Accept: " + acceptKey + "\r\n" +
                                protocolResponseHeader + "\r\n";

                            if (!SendAll(clientSock, reinterpret_cast<const uint8_t*>(resp.data()), resp.size(), isRunning))
                            {
                                clientAlive = false;
                                break;
                            }

                            readBuffer.erase(readBuffer.begin(), readBuffer.begin() + static_cast<ptrdiff_t>(headerEnd + 4));
                            handshaked = true;
                            isConnected = true;
                            lastPublish = std::chrono::steady_clock::now();
                            SIM_LOG_INFO("WPILib robot code client connected successfully.");

                            std::shared_ptr<LockstepCoordinator> lc;
                            {
                                std::lock_guard<std::mutex> lock(inputsMutex);
                                lc = lockstepCoordinator;
                            }
                            if (lc && lc->IsEnabled())
                            {
                                std::string pauseMsg = lc->GeneratePauseTimingFrame();
                                std::vector<uint8_t> f = EncodeTextFrame(pauseMsg);
                                if (!sendFrameChecked(f, true))
                                {
                                    break;
                                }
                            }
                        }
                        else
                        {
                            SIM_LOG_WARN("Rejected non-WebSocket HTTP request on HALSim port " << config.port);
                            clientAlive = false;
                            break;
                        }
                    }
                    else if (readBuffer.size() > 16384)
                    {
                        clientAlive = false;
                        break;
                    }
                }

                // 2. Process incoming WebSocket frames (runs immediately even if coalesced with HTTP Upgrade)
                if (handshaked && clientAlive)
                {
                    auto dispatchCompleteText = [&](const std::string& textPayload)
                    {
                        if (packetLogCount < 5)
                        {
                            SIM_LOG_INFO("WS Incoming #" << packetLogCount << ": " << textPayload);
                            ++packetLogCount;
                        }
                        DispatchIncomingJson(textPayload);
                        const double nowSec = std::chrono::duration<double>(
                            std::chrono::steady_clock::now() - startTime).count();
                        std::lock_guard<std::mutex> sLock(statsMutex);
                        stats.packetsReceived++;
                        stats.lastPacketTime = nowSec;
                    };

                    std::string payload;
                    uint8_t opcode = 0;
                    bool fin = true;
                    bool protocolError = false;

                    while (clientAlive && DecodeFrameEx(readBuffer, payload, opcode, fin, protocolError))
                    {
                        if (opcode == 0x08) // Close
                        {
                            std::vector<uint8_t> closeFrame = EncodeControlOrDataFrame(0x88, "");
                            SendAll(clientSock, closeFrame.data(), closeFrame.size(), isRunning);
                            clientAlive = false;
                            break;
                        }
                        else if (opcode == 0x09) // Ping -> reply Pong (0x0A)
                        {
                            std::vector<uint8_t> pong = EncodeControlOrDataFrame(0x8A, payload);
                            if (!sendFrameChecked(pong, false))
                            {
                                break;
                            }
                        }
                        else if (opcode == 0x0A) // Pong
                        {
                            continue;
                        }
                        else if (opcode == 0x01 || opcode == 0x02) // Text or Binary data frame
                        {
                            if (fin)
                            {
                                assemblingFragment = false;
                                fragmentBuffer.clear();
                                if (opcode == 0x01)
                                {
                                    dispatchCompleteText(payload);
                                }
                            }
                            else
                            {
                                assemblingFragment = true;
                                fragmentOpcode = opcode;
                                fragmentBuffer = std::move(payload);
                            }
                        }
                        else if (opcode == 0x00) // Continuation frame
                        {
                            if (assemblingFragment)
                            {
                                if (fragmentBuffer.size() + payload.size() > kMaxWebSocketPayloadBytes)
                                {
                                    protocolError = true;
                                    break;
                                }
                                fragmentBuffer.append(payload);
                                if (fin)
                                {
                                    assemblingFragment = false;
                                    if (fragmentOpcode == 0x01)
                                    {
                                        dispatchCompleteText(fragmentBuffer);
                                    }
                                    fragmentBuffer.clear();
                                }
                            }
                        }
                    }

                    if (protocolError)
                    {
                        SIM_LOG_WARN("HALSim WebSocket protocol framing error; closing client session cleanly.");
                        std::vector<uint8_t> closeFrame = EncodeControlOrDataFrame(0x88, "");
                        SendAll(clientSock, closeFrame.data(), closeFrame.size(), isRunning);
                        clientAlive = false;
                        break;
                    }

                    if (!clientAlive)
                    {
                        break;
                    }

                    auto now = std::chrono::steady_clock::now();

                    // 3. Send DriverStation update ONLY when explicitly commanded via SetDriverStation()
                    //    (avoid fighting real FRC Driver Station / WPILib Sim GUI state)
                    if (dsUpdatePending.exchange(false))
                    {
                        nlohmann::json dsMsg = {
                            { "type", "DriverStation" },
                            { "device", "" },
                            { "data", {
                                { ">enabled", dsEnabled.load() },
                                { ">autonomous", dsAutonomous.load() },
                                { ">test", dsTest.load() },
                                { ">estop", dsEstop.load() },
                                { ">ds", true },
                                { ">new_data", true }
                            } }
                        };
                        std::vector<uint8_t> frame = EncodeTextFrame(dsMsg.dump());
                        if (!sendFrameChecked(frame, true))
                        {
                            break;
                        }
                    }

                    // 4. Send Sensory Outputs (change-filtered + 2 Hz refresh, protocol-aware)
                    const double pubInterval = (config.publishRateHz > 0.0) ? (1.0 / config.publishRateHz) : 0.02;
                    double pubElapsed = std::chrono::duration<double>(now - lastPublish).count();
                    if (pubElapsed >= pubInterval)
                    {
                        lastPublish = now;
                        const bool forceRefresh =
                            std::chrono::duration<double>(now - lastFullRefresh).count() >= 0.5;
                        if (forceRefresh)
                        {
                            lastFullRefresh = now;
                        }

                        Control::SimOutputs out;
                        {
                            std::lock_guard<std::mutex> oLock(outputsMutex);
                            out = latestOutputs;
                        }

                        std::shared_ptr<SimDeviceDispatcher> disp;
                        std::shared_ptr<LockstepCoordinator> lc;
                        {
                            std::lock_guard<std::mutex> lock(inputsMutex);
                            disp = simDispatcher;
                            lc = lockstepCoordinator;
                        }

                        if (disp.get() != lastDispatcherPtr)
                        {
                            lastSentByKey.clear();
                            lastDispatcherPtr = disp.get();
                        }

                        // A. Battery Voltage (prevents robot brownout cutoff)
                        nlohmann::json rioMsg = {
                            { "type", "RoboRIO" },
                            { "device", "" },
                            { "data", { { ">vin_voltage", out.batteryTerminalVoltage } } }
                        };
                        if (!sendTextIfChanged("RoboRIO", rioMsg.dump(), forceRefresh))
                        {
                            break;
                        }

                        if (disp)
                        {
                            const bool sendLegacy = legacySimDeviceDetected.load();
                            const bool sendPhoenix6 = phoenix6Detected.load() || !sendLegacy;

                            if (sendLegacy)
                            {
                                auto legacyFrames = disp->DispatchOutgoingFrames(out);
                                for (size_t idx = 0; idx < legacyFrames.size(); ++idx)
                                {
                                    if (!sendTextIfChanged("leg:" + std::to_string(idx), legacyFrames[idx], forceRefresh))
                                    {
                                        break;
                                    }
                                }
                                if (!clientAlive) break;
                            }

                            if (sendPhoenix6)
                            {
                                auto p6Frames = disp->DispatchPhoenix6OutgoingFrames(out);
                                for (size_t idx = 0; idx < p6Frames.size(); ++idx)
                                {
                                    if (!sendTextIfChanged("p6:" + std::to_string(idx), p6Frames[idx], forceRefresh))
                                    {
                                        break;
                                    }
                                }
                                if (!clientAlive) break;
                            }

                            if (dutyCycleEncoderDetected.load())
                            {
                                nlohmann::json dcMsg = {
                                    { "type", "DutyCycle" },
                                    { "device", "DutyCycleEncoder[0]" },
                                    { "data", {
                                        { ">Connected", true },
                                        { ">Position", out.dutyCyclePositionsRot[0] }
                                    } }
                                };
                                if (!sendTextIfChanged("DutyCycle:0", dcMsg.dump(), forceRefresh))
                                {
                                    break;
                                }
                            }
                        }
                        else
                        {
                            // Legacy Reference2026 fallback when no SimDeviceDispatcher is attached
                            nlohmann::json gyroMsg = {
                                { "type", "CANGyro" },
                                { "device", "Pigeon 2 (v6)[24]" },
                                { "data", {
                                    { ">rawYawInput", glm::degrees(out.gyroYaw) },
                                    { ">yaw", glm::degrees(out.gyroYaw) },
                                    { ">pitch", glm::degrees(out.gyroPitch) },
                                    { ">roll", glm::degrees(out.gyroRoll) },
                                    { ">angularVelZ", glm::degrees(out.gyroYawRate) }
                                } }
                            };
                            if (!sendTextIfChanged("fb:gyro", gyroMsg.dump(), forceRefresh)) break;

                            constexpr double k2Pi = 6.28318530717958647692;
                            for (int i = 0; i < 4; ++i)
                            {
                                int cancoderId = 20 + i;
                                double rot = out.encoderPositions[i] / k2Pi;
                                double rps = out.encoderVelocities[i] / k2Pi;

                                nlohmann::json ccMsg = {
                                    { "type", "CANEncoder" },
                                    { "device", "CANcoder (v6)[" + std::to_string(cancoderId) + "]" },
                                    { "data", {
                                        { ">rawPositionInput", rot },
                                        { ">position", rot },
                                        { ">velocity", rps }
                                    } }
                                };
                                if (!sendTextIfChanged("fb:cc:" + std::to_string(i), ccMsg.dump(), forceRefresh)) break;
                            }
                            if (!clientAlive) break;

                            for (int i = 0; i < 4; ++i)
                            {
                                int driveId = i * 2;
                                double driveWheelRot = out.encoderPositions[4 + i] / k2Pi;
                                double driveWheelRps = out.encoderVelocities[4 + i] / k2Pi;
                                nlohmann::json driveMsg = {
                                    { "type", "CANEncoder" },
                                    { "device", "Talon FX (v6)[" + std::to_string(driveId) + "]/Rotor Sensor" },
                                    { "data", {
                                        { ">rawPositionInput", driveWheelRot * 6.12 },
                                        { ">position", driveWheelRot * 6.12 },
                                        { ">velocity", driveWheelRps * 6.12 }
                                    } }
                                };
                                if (!sendTextIfChanged("fb:drv:" + std::to_string(i), driveMsg.dump(), forceRefresh)) break;

                                int steerId = i * 2 + 1;
                                double steerWheelRot = out.encoderPositions[i] / k2Pi;
                                double steerWheelRps = out.encoderVelocities[i] / k2Pi;
                                nlohmann::json steerMsg = {
                                    { "type", "CANEncoder" },
                                    { "device", "Talon FX (v6)[" + std::to_string(steerId) + "]/Rotor Sensor" },
                                    { "data", {
                                        { ">rawPositionInput", steerWheelRot * 21.43 },
                                        { ">position", steerWheelRot * 21.43 },
                                        { ">velocity", steerWheelRps * 21.43 }
                                    } }
                                };
                                if (!sendTextIfChanged("fb:str:" + std::to_string(i), steerMsg.dump(), forceRefresh)) break;
                            }
                            if (!clientAlive) break;
                        }

                        if (lc && lc->IsEnabled() && lc->IsBarrierReached())
                        {
                            std::string stepMsg = lc->GenerateStepTimingFrame(lc->GetPeriodicIntervalMs());
                            std::vector<uint8_t> f = EncodeTextFrame(stepMsg);
                            if (!sendFrameChecked(f, true))
                            {
                                break;
                            }
                            lc->NotifyBarrierDispatched();
                        }
                    }
                }
            }

            closesocket(clientSock);
            isConnected = false;
            ResetSessionState();
            SIM_LOG_INFO("WPILib robot code client disconnected.");
        }
    }
}
