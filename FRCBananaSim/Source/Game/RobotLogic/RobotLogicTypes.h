#pragma once
// Shared plain-C++ types for the ported robot-logic modules (Game Phase 2).
// No WPILib/Phoenix/season code: modules read SimOutputs and write
// SimInputs demands on the sim plant, exactly like DriveModule.
// NO DUCT TAPE in RobotLogic (plan Q6): real limits/interlocks only;
// anything not measured on the real robot is named *Estimate* and labeled.
#include "Control/SimControlBoundary.h"
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace FRCBananaSim::Game::RobotLogic
{
    inline constexpr double kPi = 3.14159265358979323846;
    inline constexpr double kTwoPi = 2.0 * kPi;
    inline double WrapPi(double a)
    {
        while (a > kPi) a -= kTwoPi;
        while (a <= -kPi) a += kTwoPi;
        return a;
    }
    inline double Clamp(double v, double lo, double hi)
    {
        return v < lo ? lo : (v > hi ? hi : v);
    }

    struct Vec3
    {
        double x = 0.0, y = 0.0, z = 0.0; // NWU field frame unless noted
    };

    // One mechanism as bound from the sidecar + assembled plant by GameApp.
    // The sidecar/plant are the single source for slot, gearing, limits and
    // roller radius; modules never re-type those numbers.
    struct MechanismBinding
    {
        bool present = false;
        std::string name;
        uint32_t motorSlot = 0;      // SimInputs/SimOutputs slot (motor only)
        double gearRatio = 1.0;      // rotor rotations per joint rotation
        bool hasLimits = false;
        double minJointRad = -kPi;   // joint hard stops from the plant
        double maxJointRad = kPi;
        double rollerRadiusM = 0.0;  // 0 = not a roller mechanism
        // Per-roller direction: multiplies the module's surface-speed
        // demand. GameApp sets -1 for the back intake and bottom
        // basket (Asher: those run negative so their surfaces pull
        // balls inward/upward); +1 for front intake and funnel. The
        // game writes plant demands directly, bypassing the
        // dispatcher that applies sidecar controller inversion in
        // Main, so the sign lives on the binding.
        double directionSign = 1.0;
        // Sign of the joint axis vs world up (engine +Y) at rest,
        // read from the assembled plant JointComponent. +1 = joint
        // axis points up (increasing q rotates CCW from above),
        // -1 = axis points down (increasing q rotates CW). The
        // manifest axis direction is authored in CAD and can be
        // either; modules must not guess it.
        double jointAxisUpSign = 1.0;
        bool isServo = false;        // PWM servo instead of a CAN motor
        uint32_t pwmChannel = 0;
        double servoTravelDeg = 300.0;
    };

    // Position demand in rotor rotations (plant closed-loop frame, same
    // convention as Playground manual controls / DriveModule steer).
    inline void CommandJointPosition(const MechanismBinding& b, double jointRad,
                                     const Control::ClosedLoopGains& gains,
                                     Control::SimInputs& inputs)
    {
        if (!b.present) return;
        if (b.isServo)
        {
            if (b.pwmChannel < Control::MAX_PWM_CHANNELS)
            {
                auto& pwm = inputs.pwmCommands[b.pwmChannel];
                pwm.isServo = true;
                // Playground servo convention: norm 0.5 = joint 0 rad.
                pwm.position = Clamp(0.5 + (jointRad * 180.0 / kPi) / b.servoTravelDeg,
                                     0.0, 1.0);
            }
            return;
        }
        if (b.motorSlot >= Control::MAX_MOTOR_SLOTS) return;
        auto& cmd = inputs.motorCommands[b.motorSlot];
        cmd.mode = Control::MotorControlMode::PositionVoltage;
        cmd.demand = (jointRad / kTwoPi) * b.gearRatio;
        cmd.gains = gains;
        cmd.neutralMode = Control::NeutralMode::Brake;
    }

    // Velocity demand in rotor RPS for a joint angular velocity (rad/s).
    inline void CommandJointVelocity(const MechanismBinding& b, double jointRadPerSec,
                                     const Control::ClosedLoopGains& gains,
                                     Control::SimInputs& inputs)
    {
        if (!b.present || b.isServo || b.motorSlot >= Control::MAX_MOTOR_SLOTS) return;
        auto& cmd = inputs.motorCommands[b.motorSlot];
        cmd.mode = Control::MotorControlMode::VelocityVoltage;
        cmd.demand = (jointRadPerSec / kTwoPi) * b.gearRatio;
        cmd.gains = gains;
        cmd.neutralMode = Control::NeutralMode::Brake;
    }

    inline void CommandDisabled(const MechanismBinding& b, Control::SimInputs& inputs)
    {
        if (!b.present) return;
        if (b.isServo)
        {
            // Hold last servo position: a positional servo with no new
            // command keeps its target in the plant; nothing to send.
            return;
        }
        if (b.motorSlot >= Control::MAX_MOTOR_SLOTS) return;
        auto& cmd = inputs.motorCommands[b.motorSlot];
        cmd.mode = Control::MotorControlMode::Voltage;
        cmd.demand = 0.0;
        cmd.neutralMode = Control::NeutralMode::Brake;
    }

    // Joint angle (rad) / velocity (rad/s) feedback from the plant.
    inline double JointAngleRad(const MechanismBinding& b,
                                const Control::SimOutputs& outputs)
    {
        return (b.present && !b.isServo && b.motorSlot < Control::MAX_MOTOR_SLOTS)
            ? outputs.encoderPositions[b.motorSlot] : 0.0;
    }
    inline double JointVelocityRadPerSec(const MechanismBinding& b,
                                         const Control::SimOutputs& outputs)
    {
        return (b.present && !b.isServo && b.motorSlot < Control::MAX_MOTOR_SLOTS)
            ? outputs.encoderVelocities[b.motorSlot] : 0.0;
    }

    // Clamp a joint target inside the real hard stops (small margin so the
    // closed loop is not asked to drive through the stop).
    inline double ClampToLimits(const MechanismBinding& b, double jointRad,
                                double marginRad = 0.02)
    {
        if (!b.hasLimits) return jointRad;
        const double lo = b.minJointRad + marginRad;
        const double hi = b.maxJointRad - marginRad;
        if (hi < lo) return 0.5 * (b.minJointRad + b.maxJointRad);
        return Clamp(jointRad, lo, hi);
    }
}
