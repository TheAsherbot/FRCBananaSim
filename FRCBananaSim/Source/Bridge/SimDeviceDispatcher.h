/**
 * @file SimDeviceDispatcher.h
 * @brief Dispatcher mapping WPILib SimDevice frames (WebSocket JSON and
 *        shared memory) to SimControlBoundary slots via canonical
 *        per-binding frames, with single-transport ownership.
 */

#pragma once

#include "Control/SimControlBoundary.h"
#include "Control/OnControllerPIDModel.h"
#include "Robot/DeviceSlotMap.h"
#include "Bridge/DeviceFrame.h"
#include "Bridge/SharedMemoryProtocol.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace FRCBananaSim::Bridge
{
    /**
     * @enum DeviceType
     * @brief Recognized vendor SimDevice hardware types. SparkFlex is
     *        distinct from SparkMax end to end (sidecar vendor, wire
     *        device name, shared-memory kind).
     */
    enum class DeviceType : uint8_t
    {
        Unknown = 0,
        TalonFX = 1,
        CANcoder = 2,
        Pigeon2 = 3,
        SparkMax = 4,
        NavX = 5,
        SparkFlex = 6
    };

    /**
     * @enum Transport
     * @brief Which wire transport currently owns the dispatcher.
     *
     * Exactly one transport routes commands, publishes feedback, and
     * resets session state at a time. Shared memory is the precision
     * path and preempts WebSocket whenever its client is live;
     * WebSocket may claim ownership only when no transport owns it or
     * the shared-memory lease has expired (no shared activity for
     * kSharedLeaseTimeout, matching the extension heartbeat timeout).
     * Every ownership change clears retained per-device command
     * contributions so a stale command from the other transport can
     * never leak into the plant.
     */
    enum class Transport : uint8_t
    {
        None = 0,
        WebSocket = 1,
        SharedMemory = 2
    };

    /**
     * @struct MotorBinding
     * @brief Hardware mapping for an individual motor controller.
     */
    struct MotorBinding
    {
        uint32_t canId = 0;
        uint32_t motorSlot = 0;
        DeviceType type = DeviceType::TalonFX;
        std::string canBus = "rio";
        MotorDeviceFrame frame;
        bool isFollower = false;
        uint32_t leaderCanId = 0; ///< Valid when isFollower.
        double statorCurrentLimitA = 60.0;
        double supplyCurrentLimitA = 40.0;
    };

    /**
     * @struct CANcoderBinding
     * @brief Hardware mapping for a standalone CANcoder.
     */
    struct CANcoderBinding
    {
        uint32_t canId = 0;
        uint32_t cancoderSlot = 0;
        std::string canBus = "rio";
        CancoderDeviceFrame frame;
    };

    /**
     * @struct IMUBinding
     * @brief Hardware mapping for an IMU sensor (Pigeon2 or navX). For
     *        navX, canId is the SimDevice bracket id ("navX-Sensor[<id>]",
     *        0 from the slot map) and is honored end to end.
     */
    struct IMUBinding
    {
        uint32_t canId = 0;
        DeviceType type = DeviceType::Pigeon2;
        std::string canBus = "rio";
    };

    /**
     * @struct DispatcherDiagnostics
     * @brief Counters for every fail-closed path; nothing is dropped
     *        silently. lastError describes the most recent rejection.
     */
    struct DispatcherDiagnostics
    {
        uint64_t unknownVendor = 0;
        uint64_t duplicateBinding = 0;
        uint64_t followerLeaderMissing = 0;
        uint64_t ambiguousDevice = 0;   ///< (kind,id) matched multiple buses.
        uint64_t unmatchedCommand = 0;  ///< No binding for a routed command.
        uint64_t malformedSharedFrame = 0;
        uint64_t droppedFeedbackOverflow = 0;
        uint64_t transportRejected = 0; ///< Route/publish/reset from non-owner.
        std::string lastError;
    };

    /**
     * @class SimDeviceDispatcher
     * @brief Serializes SimOutputs and deserializes SimInputs for CTRE,
     *        REV, and Kauai Labs SimDevice frames on both transports.
     *
     * Thread safety: every public method takes the internal mutex, so
     * the WebSocket server thread, the shared-memory bridge (sim
     * thread), and HUD/diagnostic readers may call concurrently.
     * FindMotorBinding returns a copy for the same reason.
     */
    class SimDeviceDispatcher
    {
    public:
        static constexpr std::chrono::milliseconds kSharedLeaseTimeout{250};

        SimDeviceDispatcher();
        ~SimDeviceDispatcher();

        // --- Transport ownership -------------------------------------
        /**
         * @brief Claims ownership for a transport.
         * @return True when the caller owns the dispatcher afterwards.
         * SharedMemory always succeeds (preempting WebSocket).
         * WebSocket succeeds from None/WebSocket, or when the shared
         * lease has expired. None releases ownership (either caller).
         * Ownership changes reset retained command contributions.
         */
        bool SetActiveTransport(Transport transport);
        Transport ActiveTransport() const;
        /**
         * @brief Monotonic session epoch, incremented on every
         * ownership change / session reset. Callers holding SimInputs
         * compare epochs across polls; a change means every retained
         * demand belongs to a dead session and must be cleared
         * (Control::ClearMotorDemands) before new commands apply.
         */
        uint64_t SessionEpoch() const;
        /// True when `transport` may route/publish/reset right now
        /// (claiming ownership first if it is free to take).
        bool TryClaimTransport(Transport transport) { return SetActiveTransport(transport); }
        /// Resets session state only when `transport` owns the
        /// dispatcher; a non-owner reset is counted and ignored.
        void ResetSessionStateFor(Transport transport);

        /**
         * @brief Configures motor, encoder, and IMU slot mappings from
         *        the validated device slot map. Fails closed (returns
         *        false, bindings cleared) on an unknown vendor string,
         *        a duplicate (bus,type,id) binding, or a follower whose
         *        leader is not in the map. Callers must check the result.
         */
        bool ConfigureFromSlotMap(const Robot::DeviceSlotMap& map);
        /** Seed aggregate per-slot current limits from bindings into inputs. */
        void SeedInputLimits(Control::SimInputs& inputs) const;

        /**
         * @brief Registers a motor controller binding manually.
         * @param type Exact token: "talonfx", "sparkmax", or "sparkflex".
         * @return False (nothing registered) on unknown type, duplicate
         *         (bus,type,id), or out-of-range slot.
         */
        bool RegisterMotor(uint32_t canId, uint32_t motorSlot,
            const std::string& type = "talonfx",
            const std::string& bus = "rio",
            bool inverted = false);

        /**
         * @brief Registers a follower referencing a leader CAN ID.
         * @return False when the leader is missing or ambiguous; there
         *         is no slot-0 fallback.
         */
        bool RegisterFollower(uint32_t followerCanId, uint32_t leaderCanId, bool inverted = false);

        /**
         * @brief Registers a standalone CANcoder binding manually.
         * @return False on duplicate (bus,id) or out-of-range slot.
         */
        bool RegisterCANcoder(uint32_t canId, uint32_t cancoderSlot, const std::string& bus = "rio",
            bool inverted = false, double offsetRot = 0.0);

        /**
         * @brief Registers an IMU sensor binding manually.
         * @param type Exact token: "pigeon2" or "navx".
         * @return False on unknown type or duplicate (bus,type,id).
         */
        bool RegisterIMU(uint32_t canId, const std::string& type = "pigeon2", const std::string& bus = "rio");

        /**
         * @struct SimDeviceFrameFields
         * @brief Pre-parsed numeric and boolean fields extracted from a SimDevice / CANMotor JSON object.
         *        Keys keep their exact HALSim direction prefix; only the
         *        exact documented key per device is accepted.
         */
        struct SimDeviceFrameFields
        {
            std::vector<std::pair<std::string_view, double>> numbers;
            std::vector<std::pair<std::string_view, bool>> booleans;
        };

        /**
         * @brief Routes pre-parsed SimDevice / CANMotor fields into SimInputs without re-parsing JSON.
         * @return True if a recognized motor frame was handled. Rejected
         *         (false, counted) while shared memory owns the dispatcher.
         */
        bool DispatchIncomingFields(std::string_view frameType, std::string_view deviceName,
            const SimDeviceFrameFields& fields, Control::SimInputs& inputs);

        /**
         * @brief Applies one canonical motor command (either transport).
         *        The caller must already own the dispatcher.
         */
        bool ApplyCanonicalMotorCommand(const CanonicalMotorCommand& cmd,
            Control::SimInputs& inputs);

        /**
         * @brief Resets per-session runtime command state without
         *        clearing hardware bindings. Unconditional: transport
         *        callers use ResetSessionStateFor instead.
         */
        void ResetSessionState();

        /**
         * @brief Looks up a registered motor binding by CAN ID.
         * @return Copy of the binding, or nullopt when unregistered or
         *         ambiguous across buses/types.
         */
        std::optional<MotorBinding> FindMotorBinding(uint32_t canId) const;

        /**
         * @brief Parses a vendor SimDevice or CANMotor device string into
         *        DeviceType and CAN ID. HALSim names carry no bus, so
         *        outBus is always empty ("unknown"); identity resolution
         *        against bindings happens in the dispatcher.
         */
        static bool ParseDeviceString(std::string_view deviceName, DeviceType& outType,
            uint32_t& outId, std::string& outBus);

        /// Canonical feedback for every binding (both transports encode this).
        CanonicalFeedbackSet BuildCanonicalFeedback(const Control::SimOutputs& outputs) const;

        /**
         * @brief Serializes all registered devices into outgoing
         *        WebSocket JSON frames from the canonical feedback set.
         *        DutyCycleEncoder frames are excluded; the WebSocket
         *        server publishes those per detected channel.
         */
        std::vector<std::string> EncodeOutgoingFrames(const Control::SimOutputs& outputs) const;

        /**
         * @brief Serializes state for an individual device by exact SimDevice name.
         * @return JSON string, or empty when the device is not a
         *         registered binding (IMUs included).
         */
        std::string SerializeDeviceState(const std::string& deviceName, const Control::SimOutputs& outputs) const;

        /**
         * @brief Executes sim-side closed-loop control sub-step for motors in PositionVoltage or VelocityVoltage.
         */
        void StepClosedLoopControllers(Control::SimInputs& inputs, const Control::SimOutputs& outputs, double dt);

        /** Shared-memory transport: same canonical frames as the
            WebSocket path, without JSON serialization. ApplySharedCommands
            claims/preempts ownership; BuildSharedFeedback publishes only
            while shared memory owns the dispatcher. */
        bool ApplySharedCommands(const Shared::CommandFrame& frame, Control::SimInputs& inputs);
        void BuildSharedFeedback(const Control::SimOutputs& outputs, Shared::FeedbackFrame& frame);

        DispatcherDiagnostics GetDiagnostics() const;

    private:
        struct MotorCommandContribution
        {
            bool hasCommand = false;
            Control::MotorControlMode mode = Control::MotorControlMode::Voltage;
            double signedDemand = 0.0;
        };
        struct IndexedMotor
        {
            const std::string* key = nullptr;
            const MotorBinding* binding = nullptr;
        };

        // All *Locked helpers require mutex_ held.
        bool ClaimTransportLocked(Transport transport);
        void ResetSessionStateLocked();
        void SeedInputLimitsLocked(Control::SimInputs& inputs) const;
        // Recompute one slot from retained contributions; zero/disable
        // it when none remain (snapshot retirement).
        void RecomputeSlotLocked(uint32_t slot, Control::SimInputs& inputs, bool seedLimits = true);
        // Resolve a motor command to its indexedMotors_ slot without
        // applying it. countErrors=false for snapshot presence scans.
        int32_t ResolveMotorIndexLocked(DeviceType type, uint32_t canId,
            std::string_view bus, bool countErrors) const;
        bool ApplyCanonicalMotorCommandLocked(const CanonicalMotorCommand& cmd,
            Control::SimInputs& inputs);
        CanonicalFeedbackSet BuildCanonicalFeedbackLocked(const Control::SimOutputs& outputs) const;
        void RebuildSortedBindingsLocked(bool preserveContributions = false);
        void NoteErrorLocked(uint64_t DispatcherDiagnostics::*counter, std::string message) const;

        mutable std::mutex mutex_;
        Transport activeTransport_ = Transport::None;
        uint64_t sessionEpoch_ = 0;
        std::chrono::steady_clock::time_point lastSharedActivity_{};
        mutable DispatcherDiagnostics diagnostics_;

        // Keyed by "bus|type|canId" (DeviceSlotMap identity).
        std::unordered_map<std::string, MotorBinding> motorsByKey;
        std::unordered_map<std::string, CANcoderBinding> cancodersByKey;
        std::vector<IMUBinding> imuBindings;

        // Pre-sorted binding caches & dense command indices maintained on
        // every configuration/registration change.
        static constexpr uint32_t kFastCanIdLimit = 64;
        std::vector<const MotorBinding*> sortedMotors_;
        std::vector<const CANcoderBinding*> sortedCancoders_;
        std::vector<const IMUBinding*> sortedImus_;
        std::vector<IndexedMotor> indexedMotors_;
        std::vector<MotorCommandContribution> motorContributions_;
        std::vector<uint8_t> presentMotorScratch_;
        std::array<std::vector<uint32_t>, Control::MAX_MOTOR_SLOTS> slotMotorIndices_;
        std::array<double, Control::MAX_MOTOR_SLOTS> slotStatorLimitA_{};
        std::array<double, Control::MAX_MOTOR_SLOTS> slotSupplyLimitA_{};
        std::vector<uint32_t> activeLimitSlots_;
        std::array<std::array<int32_t, kFastCanIdLimit>, 3> fastMotorIndexByTypeId_{};
        std::unordered_map<uint64_t, int32_t> overflowMotorIndexByTypeId_;
        std::unordered_map<std::string, uint32_t> motorIndexByKey_;

        std::array<Control::OnControllerPIDModel, Control::MAX_MOTOR_SLOTS> pidControllers;
    };
}
