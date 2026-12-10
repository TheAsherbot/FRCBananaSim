/**
 * @file DeviceFrame.h
 * @brief The single physical<->device frame transform plus the canonical
 *        per-binding command/feedback frames both transports feed.
 *
 * SimOutputs fields are physical-frame. Inversion sign, CANcoder
 * offset/wrap, current signing, and limit-switch swapping happen exactly
 * here. The WebSocket (JSON) and shared-memory transports are wire
 * encodings of the canonical frames below; neither re-derives device
 * values on its own.
 */
#pragma once

#include "Control/SimControlBoundary.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace FRCBananaSim::Bridge
{
    struct MotorFeedback
    {
        double rotorPositionRot = 0.0; ///< Continuous multi-turn, device frame.
        double rotorVelocityRps = 0.0;
        double torqueCurrentA = 0.0;   ///< Signed stator current, device frame.
        bool forwardLimit = false;
        bool reverseLimit = false;
    };

    struct MotorDeviceFrame
    {
        bool inverted = false;
        double Sign() const { return inverted ? -1.0 : 1.0; }
        double CommandToPhysical(double deviceDemand) const { return Sign() * deviceDemand; }

        MotorFeedback Feedback(const Control::SimOutputs& out, uint32_t slot) const
        {
            MotorFeedback fb;
            const double s = Sign();
            fb.rotorPositionRot = s * out.rotorPositionsRot[slot];
            fb.rotorVelocityRps = s * out.rotorVelocitiesRps[slot];
            fb.torqueCurrentA = s * out.motorCurrents[slot];
            fb.forwardLimit = inverted ? out.reverseLimitTriggered[slot]
                                       : out.forwardLimitTriggered[slot];
            fb.reverseLimit = inverted ? out.forwardLimitTriggered[slot]
                                       : out.reverseLimitTriggered[slot];
            return fb;
        }
    };

    /**
     * @brief Isolated, explicitly gated model of the Phoenix 6 sim
     *        CANcoder magnet-offset bias.
     *
     * Observed on the Phoenix sim build in use (2026-12-04/05): when the
     * configured magnet offset magnitude exceeds a quarter turn, the
     * device absolute position reports one tick (1/4096 turn) high in
     * the direction of the offset sign. Verified points: offsets of
     * -1786 and -1168 ticks report one tick high; -223 and -537 ticks
     * are exact. The true threshold therefore lies in (537, 1168]
     * ticks; a quarter turn (1024 ticks) is the model threshold and
     * offsets at exactly +/-0.25 turn are treated as unbiased.
     *
     * This is a vendor-sim quirk, not physics, so it is isolated here
     * behind an explicit model selector instead of being folded into
     * the frame math. No Phoenix version is available to BananaSim
     * (sidecar and HALSim carry none), so the gate is this selector:
     * set it to None for a Phoenix build without the bias. The offset
     * is normalized to [-0.5, +0.5) turns before the decision, because
     * a magnet offset is defined modulo one turn; an unnormalized
     * offset such as 1.3 turns must behave exactly like 0.3 turns.
     * Sensor-direction inversion does not change the compensation:
     * the offset and the bias both live in the device frame, after
     * the inversion sign has been applied to the physical position.
     */
    enum class PhoenixCancoderSimModel : uint8_t
    {
        None = 0, ///< No compensation; raw tick is the physical tick.
        OneTickBiasBeyondQuarterTurn = 1 ///< Observed Phoenix sim bias (default).
    };

    struct PhoenixCancoderSimCompensation
    {
        static constexpr double kTicksPerTurn = 4096.0;
        static constexpr double kBiasThresholdRot = 0.25;

        PhoenixCancoderSimModel model =
            PhoenixCancoderSimModel::OneTickBiasBeyondQuarterTurn;

        static double NormalizeOffsetRot(double offsetRot)
        {
            return offsetRot - std::floor(offsetRot + 0.5); // [-0.5, +0.5)
        }

        /// Tick adjustment to add to the raw tick so the device
        /// absolute position lands on the physical tick.
        double RawTickAdjustment(double offsetRot) const
        {
            if (model != PhoenixCancoderSimModel::OneTickBiasBeyondQuarterTurn)
                return 0.0;
            const double offset = NormalizeOffsetRot(offsetRot);
            if (std::abs(offset) <= kBiasThresholdRot)
                return 0.0;
            return offset > 0.0 ? 1.0 : -1.0;
        }
    };

    struct CancoderDeviceFrame
    {
        bool inverted = false;
        double offsetRot = 0.0; ///< Device-frame: raw = wrap(sign*physical - offset).
        PhoenixCancoderSimCompensation phoenixSim;
        double Sign() const { return inverted ? -1.0 : 1.0; }

        static double WrapPosition(double rotations)
        {
            return rotations - std::floor(rotations + 0.5); // [-0.5, +0.5)
        }
        double PositionRot(double physicalRot) const
        {
            // A CANcoder reports absolute position at 4096 ticks per turn.
            // Quantizing here keeps a sub-tick offset representation error
            // (e.g. a float32-truncated sidecar offset) from being rounded
            // up to a full tick by the device, which would otherwise seed
            // fused steer feedback one tick off on only some modules.
            constexpr double ticksPerTurn = PhoenixCancoderSimCompensation::kTicksPerTurn;
            const double offset =
                PhoenixCancoderSimCompensation::NormalizeOffsetRot(offsetRot);
            double wrapped = WrapPosition(Sign() * physicalRot - offset);
            double rawTicks = std::round(wrapped * ticksPerTurn);
            rawTicks += phoenixSim.RawTickAdjustment(offsetRot);
            return WrapPosition(rawTicks / ticksPerTurn);
        }
        double VelocityRps(double physicalRps) const { return Sign() * physicalRps; }
    };

    // ------------------------------------------------------------------
    // Canonical per-binding frames (item: one frame struct per binding,
    // feeding both the WebSocket and shared-memory wire encodings).
    // ------------------------------------------------------------------

    enum class CanonicalDeviceKind : uint8_t
    {
        Unknown = 0,
        TalonFX = 1,
        CANcoder = 2,
        Pigeon2 = 3,
        SparkMax = 4,
        NavX = 5,
        DutyCycleEncoder = 6,
        SparkFlex = 7,
        Pwm = 8
    };

    /// One motor command as decoded from either transport, before the
    /// device-frame sign is applied. `bus` is empty when the wire form
    /// carries no bus identity (HALSim device names never do); the
    /// dispatcher then requires a unique (kind, id) binding.
    struct CanonicalMotorCommand
    {
        CanonicalDeviceKind kind = CanonicalDeviceKind::Unknown;
        uint32_t id = 0;
        std::string bus;
        bool hasVoltageDemand = false;
        double deviceVoltage = 0.0; ///< Device-frame applied volts.
        bool brakeValid = false;
        bool brake = false;
    };

    /// One PWM channel command. Position/speed/pulse are carried with
    /// presence flags and applied verbatim; servo-vs-motor is mechanism
    /// configuration, never inferred from values on the wire.
    struct CanonicalPwmCommand
    {
        uint32_t channel = 0;
        bool hasPosition = false;
        double position = 0.5;
        bool hasSpeed = false;
        double speed = 0.0;
        bool hasPulseWidth = false;
        double pulseWidthUs = 1500.0;

        bool HasAnyValue() const { return hasPosition || hasSpeed || hasPulseWidth; }
    };

    inline bool ApplyCanonicalPwmCommand(const CanonicalPwmCommand& cmd,
        Control::SimInputs& inputs)
    {
        if (cmd.channel >= Control::MAX_PWM_CHANNELS || !cmd.HasAnyValue())
            return false;
        auto& pwm = inputs.pwmCommands[cmd.channel];
        if (cmd.hasPosition && std::isfinite(cmd.position))
            pwm.position = std::clamp(cmd.position, 0.0, 1.0);
        if (cmd.hasSpeed && std::isfinite(cmd.speed))
            pwm.speed = std::clamp(cmd.speed, -1.0, 1.0);
        if (cmd.hasPulseWidth && std::isfinite(cmd.pulseWidthUs))
            pwm.pulseWidthUs = cmd.pulseWidthUs;
        // Deliberately no isServo inference: the wire does not say
        // whether the channel drives a positional servo or a PWM motor
        // controller, and guessing from value ranges misclassifies
        // both. isServo stays whatever mechanism configuration set.
        return true;
    }

    struct CanonicalMotorFeedback
    {
        CanonicalDeviceKind kind = CanonicalDeviceKind::Unknown; // TalonFX/SparkMax/SparkFlex
        uint32_t id = 0;
        std::string bus;
        double supplyVoltage = 12.6;
        double rotorPositionRot = 0.0;
        double rotorVelocityRps = 0.0;
        double currentA = 0.0;
        bool forwardLimit = false;
        bool reverseLimit = false;
    };

    struct CanonicalCancoderFeedback
    {
        uint32_t id = 0;
        std::string bus;
        double supplyVoltage = 12.6;
        double rawPositionRot = 0.0;
        double velocityRps = 0.0;
    };

    struct CanonicalImuFeedback
    {
        CanonicalDeviceKind kind = CanonicalDeviceKind::Unknown; // Pigeon2/NavX
        uint32_t id = 0;
        std::string bus;
        double supplyVoltage = 12.6;
        double yawDeg = 0.0;     ///< NWU CCW-positive; navX wire form negates.
        double pitchDeg = 0.0;
        double rollDeg = 0.0;
        double yawRateDegS = 0.0;
        double accelXG = 0.0;
        double accelYG = 0.0;
        double accelZG = 0.0;
        bool connected = true;
    };

    struct CanonicalDutyCycleFeedback
    {
        uint32_t channel = 0;
        double positionRot = 0.0;
        bool connected = true;
    };

    /// Every binding's feedback for one tick, in deterministic order.
    struct CanonicalFeedbackSet
    {
        double batteryVoltage = 12.6;
        std::vector<CanonicalMotorFeedback> motors;
        std::vector<CanonicalCancoderFeedback> cancoders;
        std::vector<CanonicalImuFeedback> imus;
        std::vector<CanonicalDutyCycleFeedback> dutyCycleEncoders;

        size_t TotalCount() const
        {
            return motors.size() + cancoders.size() + imus.size() +
                dutyCycleEncoders.size();
        }
    };
}
