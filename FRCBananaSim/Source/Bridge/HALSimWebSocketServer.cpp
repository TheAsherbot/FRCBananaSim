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

        // HALSim keys are matched exactly, direction prefix included:
        // '<' values are robot-code outputs, '>' values are inputs to
        // robot code. Stripping either prefix would accept the wrong
        // direction silently, so there is no prefix normalization.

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

        bool IsMotorLikeDevice(std::string_view type, std::string_view deviceName)
        {
            // Exact canonical motor devices only; no substring guessing.
            if (deviceName.ends_with("/Rotor Sensor"))
            {
                return false;
            }
            DeviceType parsedType = DeviceType::Unknown;
            uint32_t parsedId = 0;
            std::string parsedBus;
            if (!SimDeviceDispatcher::ParseDeviceString(deviceName, parsedType, parsedId, parsedBus))
            {
                return false;
            }
            return (type == "CANMotor" && parsedType == DeviceType::TalonFX) ||
                   (type == "SimDevice" && (parsedType == DeviceType::SparkMax ||
                                            parsedType == DeviceType::SparkFlex));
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

    std::optional<uint32_t> HALSimWebSocketServer::ParseDutyCycleChannel(
        std::string_view deviceName)
    {
        // Exact forms: "DutyCycleEncoder[<channel>]" and the categorized
        // "DutyCycle:DutyCycleEncoder[<channel>]".
        if (deviceName.starts_with("DutyCycle:"))
        {
            deviceName.remove_prefix(std::string_view("DutyCycle:").size());
        }
        const std::string_view prefix = "DutyCycleEncoder[";
        if (!deviceName.starts_with(prefix) || !deviceName.ends_with("]"))
        {
            return std::nullopt;
        }
        const std::string_view digits =
            deviceName.substr(prefix.size(), deviceName.size() - prefix.size() - 1);
        if (digits.empty())
        {
            return std::nullopt;
        }
        uint32_t value = 0;
        for (char c : digits)
        {
            if (c < '0' || c > '9') return std::nullopt;
            value = value * 10 + static_cast<uint32_t>(c - '0');
            if (value > 9999) return std::nullopt;
        }
        return value;
    }

    void HALSimWebSocketServer::ResetSessionState()
    {
        ++sessionEpoch;
        inputsStale = false;
        lastPacketTimeS = -1.0;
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
        for (auto& detected : dutyCycleDetected) detected = false;

        {
            std::lock_guard<std::mutex> lock(inputsMutex);
            currentInputs = Control::SimInputs{};
            hasNewInputs = false;
            if (simDispatcher)
            {
                // A WebSocket connect/disconnect must not reset the
                // dispatcher while shared memory owns it.
                simDispatcher->ResetSessionStateFor(Transport::WebSocket);
                simDispatcher->SeedInputLimits(currentInputs);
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
            << config.port);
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

        // Wait for RunServerLoop (50 ms select timeout) to exit before closing
        // the listening socket so closesocket never races select() on Windows.
        if (workerThread.joinable())
        {
            workerThread.join();
        }

        if (listenSocket != ~0ULL)
        {
            closesocket(static_cast<SOCKET>(listenSocket));
            listenSocket = ~0ULL;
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
        {
            std::shared_ptr<SimDeviceDispatcher> disp;
            {
                std::lock_guard<std::mutex> lock(inputsMutex);
                disp = simDispatcher;
            }
            if (disp && !disp->TryClaimTransport(Transport::WebSocket))
                return false; // shared memory owns the dispatcher
        }
        // Packet-age watchdog: a connected-but-silent client (hung or
        // paused robot code, dead DS) must not hold its last demands
        // forever. On expiry the retained inputs are zeroed once and
        // handed to the caller; IsInputStale stays set until the next
        // packet so PollTransports keeps the robot disabled.
        const double lastPacket = lastPacketTimeS.load();
        if (isConnected && lastPacket >= 0.0 && !inputsStale.load())
        {
            const double nowSec = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - startTime).count();
            if (nowSec - lastPacket > kInputWatchdogTimeoutS)
            {
                inputsStale = true;
                dsEnabled = false;
                std::lock_guard<std::mutex> lock(inputsMutex);
                Control::ClearMotorDemands(currentInputs);
                if (simDispatcher)
                    simDispatcher->ResetSessionStateFor(Transport::WebSocket);
                hasNewInputs = true;
            }
        }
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
        inputsStale = false;
        lastPacketTimeS = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - startTime).count();
    }

    bool HALSimWebSocketServer::IsDriverStationEnabled() const
    {
        return dsEnabled.load() && !dsEstop.load() && !inputsStale.load();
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
        snap.matchTime = dsMatchTime.load();
        { std::lock_guard<std::mutex> m(dsMetaMutex); snap.allianceStation = dsStation; snap.gameSpecificMessage = dsGameData; }
        snap.joystickActive = joystickActive.load();
        snap.motorActivityDetected = motorActivityDetected.load();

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
                    std::string devStr = (payload.contains("device") && payload["device"].is_string())
                        ? payload["device"].get<std::string>()
                        : "";

                    if (!IsMotorLikeDevice(typeStr, devStr))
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
                            if (const auto binding = disp->FindMotorBinding(parsedId))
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
                                    if (dk != ">Bus Voltage" && dk != ">supplyVoltage")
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
        {
            // While shared memory owns the dispatcher, WebSocket frames
            // (DS, joystick, PWM, motors) route nowhere.
            std::shared_ptr<SimDeviceDispatcher> disp;
            {
                std::lock_guard<std::mutex> lock(inputsMutex);
                disp = simDispatcher;
            }
            if (disp && !disp->TryClaimTransport(Transport::WebSocket))
            {
                std::lock_guard<std::mutex> sLock(statsMutex);
                stats.transportRejectedPackets++;
                return false;
            }
        }
        // Any frame from the owning client refreshes the watchdog.
        inputsStale = false;
        lastPacketTimeS = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - startTime).count();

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
                if (j.contains("data") && j["data"].is_object())
                {
                    if (!merged.contains("data") || !merged["data"].is_object())
                    {
                        merged["data"] = nlohmann::json::object();
                    }
                    for (const auto& [k, v] : j["data"].items())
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

            // Device identifier: exact "device" field (string, or the
            // numeric channel form for PWM/Joystick).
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

            if (type == "DutyCycle")
            {
                if (auto channel = ParseDutyCycleChannel(device);
                    channel.has_value() && *channel < Control::MAX_DUTY_CYCLE_ENCODERS)
                {
                    dutyCycleDetected[*channel] = true;
                }
            }

            recordDeviceInMemory(j, type, device);

            if (!j.contains("data") || !j["data"].is_object())
            {
                return false;
            }
            const nlohmann::json& data = j["data"];

            // 1. DriverStation
            if (type == "DriverStation")
            {
                bool prevEn = dsEnabled.load();
                bool prevAuto = dsAutonomous.load();
                bool prevTest = dsTest.load();
                bool prevEstop = dsEstop.load();
                bool prevAttached = dsAttached.load();
                bool sawExplicitState = false;
                double matchTimeVal = 0.0;
                bool hasMatchTime = false;

                // Exact DriverStation input keys only, '>' prefix
                // included (numeric 0/1 booleans are a real form and
                // stay accepted).
                for (const auto& [rawKey, v] : data.items())
                {
                    const std::string_view key = rawKey;
                    bool bVal = false;
                    if (key == ">enabled")
                    {
                        if (TryJsonValueAsBool(v, bVal)) { dsEnabled = bVal; sawExplicitState = true; }
                    }
                    else if (key == ">autonomous")
                    {
                        if (TryJsonValueAsBool(v, bVal)) { dsAutonomous = bVal; sawExplicitState = true; }
                    }
                    else if (key == ">test")
                    {
                        if (TryJsonValueAsBool(v, bVal)) { dsTest = bVal; sawExplicitState = true; }
                    }
                    else if (key == ">estop")
                    {
                        if (TryJsonValueAsBool(v, bVal)) { dsEstop = bVal; sawExplicitState = true; }
                    }
                    else if (key == ">ds")
                    {
                        if (TryJsonValueAsBool(v, bVal)) { dsAttached = bVal; sawExplicitState = true; }
                    }
                    else if (key == ">fms")
                    {
                        if (TryJsonValueAsBool(v, bVal)) { dsFmsAttached = bVal; }
                    }
                    else if (key == ">new_data")
                    {
                        if (TryJsonValueAsBool(v, bVal) && bVal) { dsAttached = true; }
                    }
                    else if (key == ">station" && v.is_string())
                    { std::lock_guard<std::mutex> m(dsMetaMutex); dsStation = v.get<std::string>(); }
                    else if (key == ">game_data" && v.is_string())
                    { std::lock_guard<std::mutex> m(dsMetaMutex); dsGameData = v.get<std::string>(); }
                    else if (key == ">match_time" && v.is_number())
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
                    currentInputs.testMode = dsTest.load();
                    currentInputs.eStopped = dsEstop.load();
                    currentInputs.dsAttached = dsAttached.load();
                    currentInputs.fmsAttached = dsFmsAttached.load();
                    if (hasMatchTime)
                    {
                        currentInputs.matchTime = matchTimeVal;
                        currentInputs.matchTimeValid = true;
                        dsMatchTime = matchTimeVal;
                    }
                    {
                        std::lock_guard<std::mutex> m(dsMetaMutex);
                        currentInputs.gameSpecificMessage = dsGameData;
                        static const char* names[6] = {"Red1","Red2","Red3","Blue1","Blue2","Blue3"};
                        currentInputs.allianceStation = Control::AllianceStation::Unknown;
                        for (int i = 0; i < 6; ++i)
                            if (dsStation == names[i]) currentInputs.allianceStation = static_cast<Control::AllianceStation>(i);
                    }
                    hasNewInputs = true;
                }
                return true;
            }

            // 2. Joystick (tracks real Driver Station presence even when DS state is not forwarded)
            if (type == "Joystick")
            {
                bool hasLiveControls = false;
                for (const auto& [rawKey, v] : data.items())
                {
                    if ((rawKey == ">axes" || rawKey == ">buttons" || rawKey == ">povs") && v.is_array() && !v.empty())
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

            // 3. PWM (servos and PWM motor controllers). Exact robot
            // output keys; values go through the canonical PWM frame
            // and servo-vs-motor is never inferred from value ranges.
            if (type == "PWM")
            {
                int channel = -1;
                try
                {
                    channel = std::stoi(device);
                }
                catch (...) {}

                if (channel >= 0 && channel < static_cast<int>(Control::MAX_PWM_CHANNELS))
                {
                    CanonicalPwmCommand pwm;
                    pwm.channel = static_cast<uint32_t>(channel);
                    for (const auto& [rawKey, v] : data.items())
                    {
                        if (!v.is_number()) continue;
                        if (rawKey == "<position") { pwm.hasPosition = true; pwm.position = v.get<double>(); }
                        else if (rawKey == "<speed") { pwm.hasSpeed = true; pwm.speed = v.get<double>(); }
                        else if (rawKey == "<raw") { pwm.hasPulseWidth = true; pwm.pulseWidthUs = v.get<double>(); }
                    }

                    {
                        std::lock_guard<std::mutex> sLock(statsMutex);
                        stats.pwmPackets++;
                    }

                    if (!pwm.HasAnyValue())
                    {
                        // Metadata-only PWM frame (e.g. "<zero_latch": false, "<period_scale": 3)
                        return false;
                    }

                    std::lock_guard<std::mutex> lock(inputsMutex);
                    if (!ApplyCanonicalPwmCommand(pwm, currentInputs))
                        return false;
                    hasNewInputs = true;
                    return true;
                }
                return false;
            }

            // 4. CANMotor / SimDevice motor routing
            if (type == "CANMotor" || type == "SimDevice")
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
                            // Exact per-device command/current keys only,
                            // direction prefix included.
                            if (((k == "<supplyCurrent" || k == "<torqueCurrent") &&
                                 std::abs(val) > 0.05) ||
                                ((k == "<motorVoltage" || k == "<Applied Output") &&
                                 std::abs(val) > 1e-4))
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

                if (hasNonZeroMotorSignal && IsMotorLikeDevice(type, device))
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
                        return true;
                    }
                    if (IsMotorLikeDevice(type, device))
                    {
                        std::lock_guard<std::mutex> sLock(statsMutex);
                        stats.unmatchedMotorPackets++;
                    }
                    return false;
                }
                // No dispatcher: motor frames are unmatched (counted above
                // when a dispatcher exists); there is no hardcoded fallback.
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
        {
            std::shared_ptr<SimDeviceDispatcher> disp;
            {
                std::lock_guard<std::mutex> lock(inputsMutex);
                disp = simDispatcher;
            }
            if (disp && !disp->TryClaimTransport(Transport::WebSocket))
                return; // shared memory owns publishing
        }
        std::lock_guard<std::mutex> lock(outputsMutex);
        latestOutputs = outputs;
    }

    void HALSimWebSocketServer::SetDispatcher(std::shared_ptr<SimDeviceDispatcher> dispatcher)
    {
        std::lock_guard<std::mutex> lock(inputsMutex);
        simDispatcher = dispatcher;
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

            auto nextPublish = std::chrono::steady_clock::now();
            std::vector<uint8_t> pendingSend; // coalesced per-iteration sends

            auto sendFrameChecked = [&](const std::vector<uint8_t>& frame, bool countStat) -> bool
            {
                // Coalesce: one send() per loop iteration instead of one
                // per frame (~33 syscalls per publish).
                pendingSend.insert(pendingSend.end(), frame.begin(), frame.end());
                if (countStat)
                {
                    std::lock_guard<std::mutex> sLock(statsMutex);
                    stats.packetsSent++;
                    stats.bytesSent += frame.size();
                }
                return true;
            };

            auto sendText = [&](const std::string& jsonStr) -> bool
            {
                // Publish every frame on every tick: feedback is the
                // periodic heartbeat robot code samples, so unchanged
                // values are sent too rather than change-filtered.
                std::vector<uint8_t> frame = EncodeTextFrame(jsonStr);
                return sendFrameChecked(frame, true);
            };

            while (isRunning && clientAlive)
            {
                fd_set cFds;
                FD_ZERO(&cFds);
                FD_SET(clientSock, &cFds);

                // Wake at the publish deadline, not on a fixed 5 ms grid:
                // poll quantization was adding up to 5 ms phase error to
                // feedback, amplifying the Phoenix fused-steer limit cycle.
                const double toPublish = std::chrono::duration<double>(
                    nextPublish - std::chrono::steady_clock::now()).count();
                const long sliceUs = static_cast<long>(
                    std::clamp(toPublish * 1e6, 0.0, 5000.0));
                timeval cTv = { 0, sliceUs };
                int cAct = select(0, &cFds, nullptr, nullptr, &cTv);

                if (cAct < 0)
                {
                    clientAlive = false;
                    break;
                }

                if (cAct > 0 && FD_ISSET(clientSock, &cFds))
                {
                    // Bound drain per iteration: the robot echoes every
                    // feedback frame, so draining until WOULDBLOCK (up to
                    // 2 MiB) starves the publish step below and feedback
                    // goes stale. Remaining bytes are picked up next loop,
                    // after publish has had its turn.
                    char tempBuf[32768];
                    size_t drained = 0;
                    while (drained < (64ULL * 1024ULL))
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
                            nextPublish = std::chrono::steady_clock::now();
                            SIM_LOG_INFO("WPILib robot code client connected successfully.");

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

                    // Bound frames processed per iteration for the same
                    // reason: publish must interleave with incoming echo
                    // traffic instead of waiting for a full drain.
                    int framesThisIteration = 0;
                    while (clientAlive && framesThisIteration < 512 &&
                           DecodeFrameEx(readBuffer, payload, opcode, fin, protocolError))
                    {
                        ++framesThisIteration;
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

                    // While shared memory owns the dispatcher this
                    // server publishes nothing (no DS update, no sensory
                    // frames); incoming frames are gated the same way
                    // in DispatchIncomingJson.
                    std::shared_ptr<SimDeviceDispatcher> publishDisp;
                    {
                        std::lock_guard<std::mutex> lock(inputsMutex);
                        publishDisp = simDispatcher;
                    }
                    const bool wsOwnsTransport = !publishDisp ||
                        publishDisp->TryClaimTransport(Transport::WebSocket);

                    // 3. Send DriverStation update ONLY when explicitly commanded via SetDriverStation()
                    //    (avoid fighting real FRC Driver Station / WPILib Sim GUI state)
                    if (wsOwnsTransport && dsUpdatePending.exchange(false))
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

                    if (wsOwnsTransport && pendingStepDeltaUs.load() != 0)
                    {
                        uint64_t deltaUs = pendingStepDeltaUs.exchange(0);
                        nlohmann::json stepMsg = {{"type","SimStep"},{"device",""},{"data",{{"deltaUs",deltaUs}}}};
                        if (!sendFrameChecked(EncodeTextFrame(stepMsg.dump()), true)) break;
                    }
                    // 4. Send Sensory Outputs every publish tick
                    const double pubInterval = (config.publishRateHz > 0.0) ? (1.0 / config.publishRateHz) : 0.02;
                    if (wsOwnsTransport && now >= nextPublish)
                    {
                        // Deadline scheduling: phase does not drift late.
                        nextPublish += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                            std::chrono::duration<double>(pubInterval));
                        if (nextPublish < now)
                            nextPublish = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                std::chrono::duration<double>(pubInterval));
                        Control::SimOutputs out;
                        {
                            std::lock_guard<std::mutex> oLock(outputsMutex);
                            out = latestOutputs;
                        }

                        std::shared_ptr<SimDeviceDispatcher> disp = publishDisp;

                        // A. Battery Voltage (prevents robot brownout cutoff)
                        nlohmann::json rioMsg = {
                            { "type", "RoboRIO" },
                            { "device", "" },
                            { "data", { { ">vin_voltage", out.batteryTerminalVoltage } } }
                        };
                        if (!sendText(rioMsg.dump()))
                        {
                            break;
                        }

                        if (disp)
                        {
                            for (const auto& frame : disp->EncodeOutgoingFrames(out))
                            {
                                if (!sendText(frame))
                                    break;
                            }
                            if (!clientAlive) break;
                        }
                        // DutyCycleEncoder is native HALSim, per DIO channel,
                        // independent of dispatcher presence.
                        for (uint32_t channel = 0;
                             channel < Control::MAX_DUTY_CYCLE_ENCODERS; ++channel)
                        {
                            if (!dutyCycleDetected[channel].load()) continue;
                            nlohmann::json dcMsg = {
                                { "type", "DutyCycle" },
                                { "device", "DutyCycleEncoder[" + std::to_string(channel) + "]" },
                                { "data", {
                                    { ">Connected", true },
                                    { ">Position", out.dutyCyclePositionsRot[channel] }
                                } }
                            };
                            if (!sendText(dcMsg.dump()))
                            {
                                break;
                            }
                        }
                        if (!clientAlive) break;

                    }
                }

                if (!pendingSend.empty())
                {
                    if (!SendAll(clientSock, pendingSend.data(), pendingSend.size(), isRunning))
                        clientAlive = false;
                    pendingSend.clear();
                }
            }

            closesocket(clientSock);
            isConnected = false;
            ResetSessionState();
            SIM_LOG_INFO("WPILib robot code client disconnected.");
        }
    }
}
