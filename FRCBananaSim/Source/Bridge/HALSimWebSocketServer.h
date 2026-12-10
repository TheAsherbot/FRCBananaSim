/**
 * @file HALSimWebSocketServer.h
 * @brief Embedded RFC 6455 WebSocket server implementing the WPILib HALSim protocol for live robot code integration.
 */

#pragma once

#include "Control/SimControlBoundary.h"
#include "Bridge/SimDeviceDispatcher.h"
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>
#include <unordered_map>
#include <array>
#include <optional>
#include <unordered_set>

namespace FRCBananaSim::Bridge
{
    /**
     * @struct BridgeConfig
     * @brief Configuration settings for the WPILib HALSim WebSocket server.
     */
    struct BridgeConfig
    {
        uint16_t port = 3300;                ///< TCP listening port (standard: 3300).
        double publishRateHz = 50.0; ///< Sensory update rate broadcast to robot code (Hz), matching the robot loop; 200 Hz froze applied commands in Windows HALSim testing.
    };

    /**
     * @struct BridgeStatistics
     * @brief Live network throughput and packet counters for telemetry display.
     */
    struct BridgeStatistics
    {
        uint64_t packetsReceived = 0;        ///< Total JSON message frames parsed.
        uint64_t packetsSent = 0;            ///< Total JSON message frames broadcast.
        uint64_t bytesReceived = 0;          ///< Total raw network bytes received.
        uint64_t bytesSent = 0;              ///< Total raw network bytes sent.
        double lastPacketTime = 0.0;         ///< Monotonic seconds since server start of last packet receipt.
        uint64_t driverStationPackets = 0;   ///< Total DriverStation frames received.
        uint64_t motorPackets = 0;           ///< Total motor command frames routed to SimInputs.
        uint64_t unmatchedMotorPackets = 0;  ///< CANMotor/SimDevice motor frames with no recognized command key or CAN binding.
        uint64_t pwmPackets = 0;             ///< Total PWM frames received.
        uint64_t joystickPackets = 0;        ///< Total Joystick frames received.
        uint64_t transportRejectedPackets = 0; ///< Frames dropped while shared memory owns the dispatcher.
    };

    /**
     * @struct MotorDiagnosticEntry
     * @brief Live diagnostic snapshot for a discovered CANMotor / SimDevice motor controller.
     */
    struct MotorDiagnosticEntry
    {
        std::string deviceName;
        int canId = -1;
        int mappedSlot = -1;
        std::string rawKeysSummary;
        bool hasActiveCommand = false;
    };

    /**
     * @struct BridgeDiagnosticsSnapshot
     * @brief Thread-safe snapshot of HALSim bridge state for HUD diagnostics.
     */
    struct BridgeDiagnosticsSnapshot
    {
        bool running = false;
        bool connected = false;
        bool dsStateReceived = false;
        bool dsAttached = false;
        bool dsEnabled = false;
        bool dsAutonomous = false;
        bool dsTest = false;
        bool dsEstop = false;
        bool dsFmsAttached = false;
        double matchTime = -1.0;
        std::string allianceStation;
        std::string gameSpecificMessage;
        bool joystickActive = false;
        bool motorActivityDetected = false;
        double secondsSinceLastPacket = -1.0;
        double secondsSinceLastDsPacket = -1.0;
        double secondsSinceLastMotorPacket = -1.0;
        size_t discoveredDeviceCount = 0;
        std::string lastDriverStationJson;
        std::vector<MotorDiagnosticEntry> motorDevices;
        BridgeStatistics stats;
    };

    /**
     * @class HALSimWebSocketServer
     * @brief Listens for incoming WPILib halsim_ws client connections, managing motor demands and sensor returns.
     */
    class HALSimWebSocketServer
    {
    public:
        /**
         * @brief Constructs HALSim WebSocket bridge server.
         * @param config Network port and rate settings.
         */
        explicit HALSimWebSocketServer(const BridgeConfig& config = BridgeConfig{});

        /**
         * @brief Destructor; terminates threads and cleans up network sockets.
         */
        ~HALSimWebSocketServer();

        // Non-copyable
        HALSimWebSocketServer(const HALSimWebSocketServer&) = delete;
        HALSimWebSocketServer& operator=(const HALSimWebSocketServer&) = delete;

        /**
         * @brief Starts the background TCP listener and client dispatch threads.
         * @return True if listening socket was successfully opened.
         */
        bool Start();

        /**
         * @brief Terminates all client sessions and shuts down the listening socket.
         */
        void Stop();

        /**
         * @brief Checks if server is actively listening.
         * @return True if running.
         */
        bool IsRunning() const;

        /**
         * @brief Checks if an active WPILib robot code client is currently connected.
         * @return True if client completed the WebSocket handshake.
         */
        bool IsClientConnected() const;

        /**
         * @brief Retrieves latest motor control inputs received from robot code.
         *        While shared memory owns the dispatcher (see
         *        SimDeviceDispatcher::Transport) this server routes,
         *        publishes, and resets nothing; UpdateInputs,
         *        SendOutputs, and DispatchIncomingJson all fail closed.
         * @param outInputs Mutable reference to SimInputs populated with incoming commands.
         * @return True if new inputs were available and written.
         */
        bool UpdateInputs(Control::SimInputs& outInputs);

        /**
         * @brief Packet-age watchdog: a connected client that has sent
         * nothing for this long is treated as silent, not as holding
         * its last demands forever. HALSim traffic (DS/joystick/motor
         * frames) normally arrives far more often than this.
         */
        static constexpr double kInputWatchdogTimeoutS = 0.5;

        /// True after the watchdog fired and until the next packet.
        bool IsInputStale() const { return inputsStale.load(); }

        /**
         * @brief Monotonic session epoch, incremented on every
         * connect/disconnect reset. Callers holding SimInputs clear
         * retained demands when it changes.
         */
        uint64_t SessionEpoch() const { return sessionEpoch.load(); }

        /**
         * @brief Broadcasts current simulation sensory outputs to connected robot code.
         * @param outputs Live physical state (encoders, IMU yaw/pitch/roll, battery voltage).
         */
        void SendOutputs(const Control::SimOutputs& outputs);

        /**
         * @brief Commands DriverStation enable and mode flags.
         * @param enabled Enable robot operation if true.
         * @param autonomous Autonomous mode if true, Teleop if false.
         */
        void SetDriverStation(bool enabled, bool autonomous = false);

        /**
         * @brief Gets current DriverStation enabled state.
         * @return True if enabled.
         */
        bool IsDriverStationEnabled() const;

        /**
         * @brief Gets current DriverStation mode.
         * @return True if autonomous, false if teleop.
         */
        bool IsAutonomous() const;

        /**
         * @brief Gets whether DriverStation is in Test mode.
         */
        bool IsTestMode() const;

        /**
         * @brief Gets whether DriverStation has E-Stopped the robot.
         */
        bool IsEStopped() const;

        /**
         * @brief Gets whether DriverStation reports attached (or DS heartbeats/joysticks are active).
         */
        bool IsDriverStationAttached() const;

        /**
         * @brief Returns true if an explicit DriverStation state packet (enabled/auto/test/estop/ds) has been received.
         */
        bool HasReceivedDriverStationState() const;

        /**
         * @brief Returns true if Joystick packets with active axes/buttons/povs have been received.
         */
        bool HasJoystickActivity() const;

        /**
         * @brief Retrieves live network statistics.
         * @return BridgeStatistics struct.
         */
        BridgeStatistics GetStatistics() const;

        /**
         * @brief Retrieves a complete, thread-safe snapshot of bridge state and discovered motors for HUD display.
         */
        BridgeDiagnosticsSnapshot GetDiagnosticsSnapshot() const;
        // Queue a SimStep frame for the fallback client (lockstep parity).
        void StepLockstepSync(uint64_t stepDurationNs) { pendingStepDeltaUs = stepDurationNs / 1000; }

        /**
         * @brief Sets custom SimDeviceDispatcher for vendor frame mapping.
         * @param dispatcher Shared pointer to dispatcher.
         */
        void SetDispatcher(std::shared_ptr<SimDeviceDispatcher> dispatcher);

        /**
         * @brief Dispatches raw incoming JSON payload (public for unit testing without live network sockets).
         * @param jsonText Valid JSON message string.
         * @return True if message was recognized and handled.
         */
        bool DispatchIncomingJson(std::string_view jsonText);

        /**
         * @brief Encodes payload into RFC 6455 unmasked server text frame (public for unit testing).
         * @param text Text payload.
         * @return Byte buffer of the encoded WebSocket frame.
         */
        static std::vector<uint8_t> EncodeTextFrame(std::string_view text);

        /**
         * @brief Decodes masked or unmasked RFC 6455 frame from raw buffer (public for unit testing).
         * @param inOutBuffer Raw byte buffer; consumed bytes are removed from front.
         * @param outPayload Extracted text payload.
         * @param outOpcode Extracted opcode.
         * @return True if a complete frame was parsed.
         */
        static bool DecodeFrame(std::vector<uint8_t>& inOutBuffer, std::string& outPayload, uint8_t& outOpcode);

        /**
         * @brief Decodes RFC 6455 frame with FIN bit and protocol-error reporting for fragmentation support.
         */
        static bool DecodeFrameEx(std::vector<uint8_t>& inOutBuffer, std::string& outPayload,
            uint8_t& outOpcode, bool& outFin, bool& outProtocolError);

    private:
        struct DeviceRegistry;

        static std::optional<uint32_t> ParseDutyCycleChannel(std::string_view deviceName);

        void ResetSessionState();

        BridgeConfig config;
        std::atomic<bool> isRunning = false;
        std::atomic<bool> isConnected = false;

        std::atomic<bool> dsStateReceived = false;
        std::atomic<bool> dsAttached = false;
        std::atomic<bool> dsEnabled = false;
        std::atomic<bool> dsAutonomous = false;
        std::atomic<bool> dsTest = false;
        std::atomic<bool> dsEstop = false;
        std::atomic<bool> dsFmsAttached = false;
        std::atomic<double> dsMatchTime{-1.0};
        mutable std::mutex dsMetaMutex;
        std::string dsStation;
        std::string dsGameData;
        std::atomic<uint64_t> pendingStepDeltaUs{0};
        std::atomic<bool> dsUpdatePending = false;
        std::atomic<bool> joystickActive = false;
        std::atomic<bool> motorActivityDetected = false;
        std::atomic<bool> inputsStale = false;
        std::atomic<uint64_t> sessionEpoch = 0;
        std::atomic<double> lastPacketTimeS = -1.0; ///< Seconds since startTime; -1 = none this session.
        std::array<std::atomic<bool>, Control::MAX_DUTY_CYCLE_ENCODERS> dutyCycleDetected{};

        std::chrono::steady_clock::time_point startTime;

        mutable std::mutex inputsMutex;
        Control::SimInputs currentInputs;
        bool hasNewInputs = false;

        mutable std::mutex outputsMutex;
        Control::SimOutputs latestOutputs;

        mutable std::mutex statsMutex;
        BridgeStatistics stats;
        double lastDsPacketTime = -1.0;
        double lastMotorPacketTime = -1.0;

        mutable std::mutex devicesMutex;
        std::unique_ptr<DeviceRegistry> deviceRegistry;

        std::thread workerThread;
        uintptr_t listenSocket = ~0ULL; // INVALID_SOCKET

        std::shared_ptr<SimDeviceDispatcher> simDispatcher;

        void RunServerLoop();
    };
}
