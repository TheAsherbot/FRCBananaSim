/**
 * @file SimDeviceDispatcher.h
 * @brief Dispatcher mapping incoming and outgoing WPILib SimDevice WebSocket frames to SimControlBoundary slots.
 */

#pragma once

#include "Control/SimControlBoundary.h"
#include "Control/OnControllerPIDModel.h"
#include "Robot/Schema/RobotSidecar.h"

#include <string>
#include <string_view>
#include <vector>
#include <unordered_map>
#include <array>
#include <memory>

namespace FRCBananaSim::Bridge
{
    /**
     * @enum DeviceType
     * @brief Recognized vendor SimDevice hardware types.
     */
    enum class DeviceType : uint8_t
    {
        Unknown = 0,
        TalonFX = 1,
        CANcoder = 2,
        Pigeon2 = 3,
        SparkMax = 4,
        NavX = 5
    };

    /**
     * @struct MotorBinding
     * @brief Hardware mapping for an individual motor controller.
     */
    // Phoenix sim integrates Rotor Sensor >velocity into fused rotor
    // position with the opposite sign to raw-position deltas, cancelling
    // fused position feedback at correct velocity scale (verified in
    // harness: steer runaway at scale 1.0, settles at 0.75/-1.0). Motors
    // closing a Phoenix position loop on fused/remote feedback therefore
    // get raw position only; other motors get velocity so Phoenix current
    // limiting sees back-EMF. Policy is by feedback role, never slot.
    enum class FeedbackPolicy
    {
        RotorVelocity,
        FusedPosition
    };

    struct MotorBinding
    {
        uint32_t canId = 0;
        uint32_t motorSlot = 0;
        DeviceType type = DeviceType::TalonFX;
        std::string canBus = "rio";
        bool inverted = false;
        FeedbackPolicy feedbackPolicy = FeedbackPolicy::RotorVelocity;
        bool isFollower = false;
        uint32_t leaderCanId = 0;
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
        bool inverted = false;
        double offsetRot = 0.0; ///< Subtracted from raw position (robot-code magnet offset).
    };

    /**
     * @struct IMUBinding
     * @brief Hardware mapping for an IMU sensor (Pigeon2 or navX).
     */
    struct IMUBinding
    {
        uint32_t canId = 0;
        DeviceType type = DeviceType::Pigeon2;
        std::string canBus = "rio";
    };

    /**
     * @class SimDeviceDispatcher
     * @brief Serializes SimOutputs and deserializes SimInputs for CTRE, REV, and Kauai Labs SimDevice frames.
     */
    class SimDeviceDispatcher
    {
    public:
        /**
         * @brief Constructs the SimDevice dispatcher.
         */
        SimDeviceDispatcher();

        /**
         * @brief Destructor.
         */
        ~SimDeviceDispatcher();

        /**
         * @brief Configures motor, encoder, and IMU slot mappings from a parsed sidecar.json.
         * @param sidecar Parsed electromechanical sidecar specification.
         */
        void ConfigureFromSidecar(const FRCBananaSim::Robot::Schema::RobotSidecar& sidecar);

        /**
         * @brief Loads custom keymap aliases from a JSON file.
         * @param keymapPath Path to simdevice_keymap.json.
         * @return True if loaded successfully; false if fallback defaults used.
         */
        bool LoadKeymap(const std::string& keymapPath);

        /**
         * @brief Registers a motor controller binding manually.
         * @param canId CAN ID of the motor controller.
         * @param motorSlot SimControlBoundary motor slot index [0..23].
         * @param type Controller type ("talonfx", "sparkmax", "sparkflex").
         * @param bus CAN bus name ("rio", "canivore").
         * @param inverted Inversion flag.
         */
        void RegisterMotor(uint32_t canId, uint32_t motorSlot,
            const std::string& type = "talonfx",
            const std::string& bus = "rio",
            bool inverted = false,
            FeedbackPolicy feedbackPolicy = FeedbackPolicy::RotorVelocity);

        /**
         * @brief Registers a follower motor controller referencing a leader CAN ID.
         * @param followerCanId CAN ID of the follower.
         * @param leaderCanId CAN ID of the leader motor.
         * @param inverted Follower inversion flag relative to leader.
         */
        void RegisterFollower(uint32_t followerCanId, uint32_t leaderCanId, bool inverted = false);

        /**
         * @brief Registers a standalone CANcoder binding manually.
         * @param canId CAN ID of the CANcoder.
         * @param cancoderSlot SimControlBoundary CANcoder slot index [0..11].
         * @param bus CAN bus name ("rio", "canivore").
         */
        void RegisterCANcoder(uint32_t canId, uint32_t cancoderSlot, const std::string& bus = "rio",
            bool inverted = false, double offsetRot = 0.0);

        /**
         * @brief Registers an IMU sensor binding manually.
         * @param canId CAN ID of the IMU (or 0 for navX).
         * @param type Sensor type ("pigeon2" or "navx").
         * @param bus CAN bus name ("rio", "canivore").
         */
        void RegisterIMU(uint32_t canId, const std::string& type = "pigeon2", const std::string& bus = "rio");

        /**
         * @struct SimDeviceFrameFields
         * @brief Pre-parsed numeric and boolean fields extracted from a SimDevice / CANMotor JSON object.
         */
        struct SimDeviceFrameFields
        {
            std::vector<std::pair<std::string_view, double>> numbers;
            std::vector<std::pair<std::string_view, bool>> booleans;
        };

        /**
         * @brief Parses an incoming WebSocket JSON message frame and routes commands to SimInputs.
         * @param jsonStr UTF-8 JSON text received from robot code.
         * @param inputs Mutable reference to SimInputs receiving parsed commands.
         * @return True if message was a recognized SimDevice frame and processed.
         */
        bool DispatchIncomingFrame(std::string_view jsonStr, Control::SimInputs& inputs);

        /**
         * @brief Routes pre-parsed SimDevice / CANMotor fields into SimInputs without re-parsing JSON.
         * @param frameType WebSocket message "type" (e.g. "CANMotor", "SimDevice").
         * @param deviceName WebSocket message "device" (e.g. " Talon FX (v6)[0]").
         * @param fields Pre-extracted numeric and boolean fields from "data".
         * @param inputs Mutable reference to SimInputs receiving parsed commands.
         * @return True if a recognized motor command was applied.
         */
        bool DispatchIncomingFields(std::string_view frameType, std::string_view deviceName,
            const SimDeviceFrameFields& fields, Control::SimInputs& inputs);

        /**
         * @brief Resets per-session runtime command state (voltage/torque mode latches and follower cache)
         *        without clearing hardware bindings configured from sidecar.json.
         */
        void ResetSessionState();

        /**
         * @brief Looks up a registered motor binding by CAN ID (nullptr if unregistered).
         */
        const MotorBinding* FindMotorBinding(uint32_t canId) const;

        /**
         * @brief Parses a vendor SimDevice or CANMotor device string into DeviceType, CAN ID, and bus name.
         */
        static bool ParseDeviceString(std::string_view deviceName, DeviceType& outType,
            uint32_t& outId, std::string& outBus);

        /**
         * @brief Serializes all dirty or active registered devices into outgoing WebSocket JSON frames.
         * @param outputs Sensory feedback from physical simulation.
         * @return Array of JSON strings ready for WebSocket transmission.
         */
        std::vector<std::string> DispatchOutgoingFrames(const Control::SimOutputs& outputs);

        /**
         * @brief Serializes registered CTRE Phoenix 6 devices (Talon FX v6, CANcoder v6, Pigeon 2 v6)
         *        into native HALSim CANEncoder / CANGyro JSON frames.
         * @param outputs Sensory feedback from physical simulation.
         * @return Array of JSON strings ready for WebSocket transmission.
         */
        std::vector<std::string> DispatchPhoenix6OutgoingFrames(const Control::SimOutputs& outputs) const;

        /**
         * @brief Serializes state for an individual device by exact SimDevice name.
         * @param deviceName Formatted device string (e.g. "TalonFX[10]").
         * @param outputs Sensory feedback.
         * @return JSON string, or empty string if device is not registered.
         */
        std::string SerializeDeviceState(const std::string& deviceName, const Control::SimOutputs& outputs) const;

        /**
         * @brief Executes sim-side closed-loop control sub-step for motors in PositionVoltage or VelocityVoltage.
         * @param inputs Current commanded setpoints and gains.
         * @param outputs Current measured rotor feedback.
         * @param dt Sub-step duration in seconds (typically 0.00125 s).
         */
        void StepClosedLoopControllers(Control::SimInputs& inputs, const Control::SimOutputs& outputs, double dt);

        /**
         * @brief Direct access to an on-controller PID instance for a motor slot.
         * @param slot Motor slot [0..23].
         * @return Pointer to OnControllerPIDModel, or nullptr if slot out of bounds.
         */
        Control::OnControllerPIDModel* GetPIDModel(size_t slot);

    private:
        struct MotorCommandContribution
        {
            bool hasCommand = false;
            Control::MotorControlMode mode = Control::MotorControlMode::Voltage;
            double signedDemand = 0.0;
        };

        void ApplySlotContribution(uint32_t canId, const MotorBinding& binding,
            Control::MotorControlMode mode, double signedDemand, Control::SimInputs& inputs);

        std::unordered_map<uint32_t, MotorBinding> motorsByCanId;
        std::unordered_map<uint32_t, bool> motorHasVoltageCommand;
        std::unordered_map<uint32_t, MotorCommandContribution> motorContributionsByCanId;
        std::unordered_map<uint32_t, CANcoderBinding> cancodersByCanId;
        std::vector<IMUBinding> imuBindings;

        std::array<Control::OnControllerPIDModel, Control::MAX_MOTOR_SLOTS> pidControllers;
    };
}