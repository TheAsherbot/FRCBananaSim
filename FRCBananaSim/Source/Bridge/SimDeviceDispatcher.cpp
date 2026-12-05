/**
 * @file SimDeviceDispatcher.cpp
 * @brief Implementation of SimDevice frame mapping, JSON serialization, and follower propagation.
 */

#include "Bridge/SimDeviceDispatcher.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <numbers>

namespace FRCBananaSim::Bridge
{
    namespace
    {
        std::string LowerStr(std::string v)
        {
            std::transform(v.begin(), v.end(), v.begin(),
                [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return v;
        }
        std::string DeviceKey(const std::string& bus, DeviceType type, uint32_t id)
        {
            return LowerStr(bus) + "|" + std::to_string(static_cast<int>(type)) +
                "|" + std::to_string(id);
        }
        DeviceType VendorType(const std::string& vendor)
        {
            // Exact sidecar vendor names (plus the exact registration
            // tokens used by tests); no substring guessing.
            return (vendor == "REV_SparkMax" || vendor == "REV_SparkFlex" ||
                    vendor == "sparkmax" || vendor == "sparkflex")
                ? DeviceType::SparkMax : DeviceType::TalonFX;
        }
        // Strip one HALSim direction prefix ('<' output / '>' input);
        // the remaining value name must match exactly.
        std::string_view ExactKey(std::string_view rawKey)
        {
            if (!rawKey.empty() && (rawKey.front() == '<' || rawKey.front() == '>'))
                rawKey.remove_prefix(1);
            return rawKey;
        }
    }

    SimDeviceDispatcher::SimDeviceDispatcher()
        : motorsByKey(),
        cancodersByKey(),
        imuBindings(),
        pidControllers()
    {}

    SimDeviceDispatcher::~SimDeviceDispatcher()
    {}

    bool SimDeviceDispatcher::ConfigureFromSlotMap(const Robot::DeviceSlotMap& map)
    {
        motorsByKey.clear();
        motorContributionsByKey.clear();
        cancodersByKey.clear();
        imuBindings.clear();

        for (const auto& a : map.Controllers())
        {
            MotorBinding binding;
            binding.canId = a.canId;
            binding.motorSlot = a.slot;
            binding.type = VendorType(a.vendor);
            binding.canBus = a.canBus;
            binding.frame.inverted = a.inverted;
            binding.isFollower = a.isFollower;
            binding.statorCurrentLimitA = a.statorCurrentLimitA;
            binding.supplyCurrentLimitA = a.supplyCurrentLimitA;
            const std::string key = DeviceKey(a.canBus, binding.type, a.canId);
            motorsByKey[key] = binding;
        }
        for (const auto& a : map.Cancoders())
        {
            CANcoderBinding binding;
            binding.canId = a.canId;
            binding.cancoderSlot = a.slot;
            binding.canBus = a.canBus;
            binding.frame.inverted = a.inverted;
            binding.frame.offsetRot = a.offsetRot;
            cancodersByKey[DeviceKey(a.canBus, DeviceType::CANcoder, a.canId)] = binding;
        }
        for (const auto& a : map.Imus())
        {
            IMUBinding binding;
            binding.canId = a.canId;
            binding.canBus = a.canBus;
            binding.type = a.isNavX ? DeviceType::NavX : DeviceType::Pigeon2;
            imuBindings.push_back(binding);
        }
        return true;
    }

    void SimDeviceDispatcher::SeedInputLimits(Control::SimInputs& inputs) const
    {
        std::array<double, Control::MAX_MOTOR_SLOTS> stator{};
        std::array<double, Control::MAX_MOTOR_SLOTS> supply{};
        std::array<bool, Control::MAX_MOTOR_SLOTS> seen{};
        for (const auto& [key, binding] : motorsByKey)
        {
            if (binding.motorSlot >= Control::MAX_MOTOR_SLOTS) continue;
            stator[binding.motorSlot] += binding.statorCurrentLimitA;
            supply[binding.motorSlot] += binding.supplyCurrentLimitA;
            seen[binding.motorSlot] = true;
        }
        for (size_t slot = 0; slot < Control::MAX_MOTOR_SLOTS; ++slot)
        {
            if (!seen[slot]) continue;
            inputs.motorCommands[slot].statorCurrentLimit = stator[slot];
            inputs.motorCommands[slot].supplyCurrentLimit = supply[slot];
        }
    }

    void SimDeviceDispatcher::RegisterMotor(uint32_t canId, uint32_t motorSlot,
        const std::string& type, const std::string& bus, bool inverted)
    {
        MotorBinding binding;
        binding.canId = canId;
        binding.motorSlot = motorSlot;
        binding.canBus = bus;
        binding.frame.inverted = inverted;
        binding.type = VendorType(type);
        const std::string key = DeviceKey(bus, binding.type, canId);
        motorsByKey[key] = binding;
    }

    void SimDeviceDispatcher::RegisterFollower(uint32_t followerCanId, uint32_t leaderCanId,
        bool inverted)
    {
        const MotorBinding* leader = FindMotorBinding(leaderCanId);
        MotorBinding binding;
        binding.canId = followerCanId;
        binding.motorSlot = leader ? leader->motorSlot : 0;
        binding.type = leader ? leader->type : DeviceType::TalonFX;
        binding.canBus = leader ? leader->canBus : "rio";
        binding.frame.inverted = inverted;
        binding.isFollower = true;
        if (leader)
        {
            binding.statorCurrentLimitA = leader->statorCurrentLimitA;
            binding.supplyCurrentLimitA = leader->supplyCurrentLimitA;
        }
        const std::string key = DeviceKey(binding.canBus, binding.type, followerCanId);
        motorsByKey[key] = binding;
    }

    void SimDeviceDispatcher::ResetSessionState()
    {
        motorContributionsByKey.clear();
    }

    const MotorBinding* SimDeviceDispatcher::FindMotorBinding(uint32_t canId) const
    {
        const MotorBinding* found = nullptr;
        for (const auto& [key, binding] : motorsByKey)
        {
            if (binding.canId != canId) continue;
            if (found) return nullptr; // ambiguous across buses/types
            found = &binding;
        }
        return found;
    }

    void SimDeviceDispatcher::RegisterCANcoder(uint32_t canId, uint32_t cancoderSlot,
        const std::string& bus, bool inverted, double offsetRot)
    {
        CANcoderBinding binding;
        binding.canId = canId;
        binding.cancoderSlot = cancoderSlot;
        binding.canBus = bus;
        binding.frame.inverted = inverted;
        binding.frame.offsetRot = offsetRot;
        cancodersByKey[DeviceKey(bus, DeviceType::CANcoder, canId)] = binding;
    }

    void SimDeviceDispatcher::RegisterIMU(uint32_t canId, const std::string& type,
        const std::string& bus)
    {
        IMUBinding binding;
        binding.canId = canId;
        binding.canBus = bus;
        binding.type = (type == "navx") ? DeviceType::NavX : DeviceType::Pigeon2;
        imuBindings.push_back(binding);
    }

    namespace
    {
        std::string_view TrimAsciiWhitespace(std::string_view sv)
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
    }

    bool SimDeviceDispatcher::ParseDeviceString(std::string_view deviceName, DeviceType& outType,
        uint32_t& outId, std::string& outBus)
    {
        outType = DeviceType::Unknown;
        outId = 0;
        outBus = "rio";

        deviceName = TrimAsciiWhitespace(deviceName);

        // Optional exact category prefix, as in the real Phoenix/HALSim
        // device names ("CANMotor: Talon FX (v6)[0]",
        // "CANEncoder:Talon FX (v6)[0]/Rotor Sensor",
        // "CANEncoder:CANcoder (v6)[22]", "CANGyro:Pigeon 2 (v6)[24]").
        // The category must match the device that follows it; there is
        // no generic prefix stripping and no bus-colon form.
        std::string_view category;
        for (std::string_view known : {"CANMotor:", "CANEncoder:", "CANGyro:", "SimDevice:"})
        {
            if (deviceName.starts_with(known))
            {
                category = known;
                deviceName = TrimAsciiWhitespace(deviceName.substr(known.size()));
                break;
            }
        }

        const size_t openBracket = deviceName.find('[');
        if (openBracket == std::string_view::npos) return false;
        const size_t closeBracket = deviceName.find(']', openBracket);
        if (closeBracket == std::string_view::npos || closeBracket == openBracket + 1)
            return false;

        uint32_t id = 0;
        for (size_t i = openBracket + 1; i < closeBracket; ++i)
        {
            const char c = deviceName[i];
            if (c < '0' || c > '9') return false;
            id = id * 10 + static_cast<uint32_t>(c - '0');
            if (id > 9999) return false;
        }
        const std::string_view prefix = deviceName.substr(0, openBracket);
        const std::string_view suffix = deviceName.substr(closeBracket + 1);

        DeviceType type = DeviceType::Unknown;
        if (prefix == "Talon FX (v6)" && (suffix.empty() || suffix == "/Rotor Sensor"))
            type = DeviceType::TalonFX;
        else if (prefix == "CANcoder (v6)" && suffix.empty())
            type = DeviceType::CANcoder;
        else if (prefix == "Pigeon 2 (v6)" && suffix.empty())
            type = DeviceType::Pigeon2;
        else if ((prefix == "SPARK MAX " || prefix == "SPARK Flex ") && suffix.empty())
            type = DeviceType::SparkMax;
        else if (prefix == "navX-Sensor" && suffix.empty() && id == 0)
            type = DeviceType::NavX;
        else
            return false;

        const bool rotorSensor = (suffix == "/Rotor Sensor");
        if (category == "CANMotor:" && !(type == DeviceType::TalonFX && !rotorSensor))
            return false;
        if (category == "CANEncoder:" &&
            !((type == DeviceType::TalonFX && rotorSensor) || type == DeviceType::CANcoder))
            return false;
        if (category == "CANGyro:" && type != DeviceType::Pigeon2)
            return false;
        if (category == "SimDevice:" &&
            type != DeviceType::SparkMax && type != DeviceType::NavX)
            return false;

        outType = type;
        outId = id;
        return true;
    }

    void SimDeviceDispatcher::ApplySlotContribution(const std::string& deviceKey, const MotorBinding& binding,
        Control::MotorControlMode mode, double signedDemand, Control::SimInputs& inputs)
    {
        uint32_t slot = binding.motorSlot;
        if (slot >= Control::MAX_MOTOR_SLOTS)
        {
            return;
        }

        motorContributionsByKey[deviceKey] = MotorCommandContribution{ true, mode, signedDemand };

        // Combine all active controllers (leader + followers) assigned to this slot cleanly
        // without unbounded accumulation across repeated frames from the same CAN ID.
        double sumDemand = 0.0;
        int activeCount = 0;
        Control::MotorControlMode resolvedMode = mode;
        bool hasLeaderMode = false;

        for (const auto& [cid, b] : motorsByKey)
        {
            if (b.motorSlot != slot)
            {
                continue;
            }
            auto cIt = motorContributionsByKey.find(cid);
            if (cIt == motorContributionsByKey.end() || !cIt->second.hasCommand)
            {
                continue;
            }
            sumDemand += cIt->second.signedDemand;
            ++activeCount;
            if (!b.isFollower && !hasLeaderMode)
            {
                resolvedMode = cIt->second.mode;
                hasLeaderMode = true;
            }
        }

        if (activeCount > 0)
        {
            double combinedDemand = sumDemand / static_cast<double>(activeCount);
            if (resolvedMode == Control::MotorControlMode::Voltage)
            {
                combinedDemand = std::clamp(combinedDemand, -12.0, 12.0);
            }
            inputs.motorCommands[slot].mode = resolvedMode;
            inputs.motorCommands[slot].demand = combinedDemand;
            SeedInputLimits(inputs);
        }
    }

    bool SimDeviceDispatcher::DispatchIncomingFields(std::string_view frameType, std::string_view deviceName,
        const SimDeviceFrameFields& fields, Control::SimInputs& inputs)
    {
        // Exact HALSim frame types only: Talon commands arrive as
        // CANMotor, Spark commands as SimDevice.
        if (frameType != "CANMotor" && frameType != "SimDevice")
        {
            return false;
        }

        // The Rotor Sensor subdevice carries feedback, not commands.
        if (deviceName.ends_with("/Rotor Sensor"))
        {
            return false;
        }

        DeviceType type = DeviceType::Unknown;
        uint32_t id = 0;
        std::string bus = "rio";
        if (!ParseDeviceString(deviceName, type, id, bus))
        {
            return false;
        }
        if (type == DeviceType::TalonFX && frameType != "CANMotor")
        {
            return false;
        }
        if (type == DeviceType::SparkMax && frameType != "SimDevice")
        {
            return false;
        }
        if (type != DeviceType::TalonFX && type != DeviceType::SparkMax)
        {
            return false;
        }

        // Exact (bus,type,id) first; otherwise unique (type,id) match.
        // Ambiguous cross-bus duplicates without bus identity fail closed.
        std::string deviceKey = DeviceKey(bus, type, id);
        auto it = motorsByKey.find(deviceKey);
        if (it == motorsByKey.end())
        {
            const MotorBinding* unique = nullptr;
            std::string uniqueKey;
            for (const auto& [key, candidate] : motorsByKey)
            {
                if (candidate.type == type && candidate.canId == id)
                {
                    if (unique) return false;
                    unique = &candidate;
                    uniqueKey = key;
                }
            }
            if (!unique) return false;
            deviceKey = uniqueKey;
            it = motorsByKey.find(deviceKey);
        }

        const auto& binding = it->second;
        uint32_t slot = binding.motorSlot;
        if (slot >= Control::MAX_MOTOR_SLOTS)
        {
            return false;
        }

        // Handle neutral/brake mode flags if reported (exact per-device
        // value names: Phoenix camelCase, REV title case).
        for (const auto& [rawKey, bVal] : fields.booleans)
        {
            const std::string_view key = ExactKey(rawKey);
            if ((type == DeviceType::TalonFX && key == "brakeMode") ||
                (type == DeviceType::SparkMax && key == "Brake Mode"))
            {
                inputs.motorCommands[slot].neutralMode = bVal
                    ? Control::NeutralMode::Brake
                    : Control::NeutralMode::Coast;
            }
        }

        // CTRE TalonFX / Phoenix 6 CANMotor input extraction.
        // Phoenix publishes dutyCycle/percentOutput, motorVoltage,
        // torqueCurrent, and supplyCurrent together as derived outputs;
        // none of them identifies the robot-code control request. The
        // simulation contract is motorVoltage (the applied terminal
        // voltage), including for TorqueCurrentFOC requests. A partial
        // frame without motorVoltage therefore carries no new command and
        // must retain the previous contribution.
        if (type == DeviceType::TalonFX)
        {
            bool hasVoltage = false;
            double voltageVal = 0.0;

            for (const auto& [rawKey, numVal] : fields.numbers)
            {
                if (!std::isfinite(numVal)) continue;
                if (ExactKey(rawKey) == "motorVoltage" && !hasVoltage)
                {
                    hasVoltage = true;
                    voltageVal = numVal;
                }
            }

            if (hasVoltage)
            {
                const double signedDemand = std::clamp(
                    binding.frame.CommandToPhysical(voltageVal), -12.0, 12.0);
                ApplySlotContribution(deviceKey, binding,
                    Control::MotorControlMode::Voltage, signedDemand, inputs);
            }
            // A recognized Talon frame containing only derived outputs is
            // still handled; it simply does not replace the command.
            return true;
        }
        // REV SPARK MAX / SPARK Flex input extraction
        else if (type == DeviceType::SparkMax)
        {
            bool hasDuty = false;
            double dutyCycle = 0.0;
            for (const auto& [rawKey, numVal] : fields.numbers)
            {
                if (!std::isfinite(numVal)) continue;
                if (ExactKey(rawKey) == "Applied Output")
                {
                    hasDuty = true;
                    dutyCycle = numVal;
                    break;
                }
            }

            if (hasDuty)
            {
                double voltage = std::clamp(
                    binding.frame.CommandToPhysical(dutyCycle * 12.0), -12.0, 12.0);
                ApplySlotContribution(deviceKey, binding, Control::MotorControlMode::Voltage, voltage, inputs);
                return true;
            }
        }

        return false;
    }

    namespace
    {
        const MotorBinding* FindMotor(const std::unordered_map<std::string, MotorBinding>& motors,
            DeviceType type, uint32_t id)
        {
            const MotorBinding* found = nullptr;
            for (const auto& [key, binding] : motors)
            {
                if (binding.type == type && binding.canId == id)
                {
                    if (found) return nullptr;
                    found = &binding;
                }
            }
            return found;
        }
        const CANcoderBinding* FindCancoder(
            const std::unordered_map<std::string, CANcoderBinding>& cancoders, uint32_t id)
        {
            const CANcoderBinding* found = nullptr;
            for (const auto& [key, binding] : cancoders)
            {
                if (binding.canId == id)
                {
                    if (found) return nullptr;
                    found = &binding;
                }
            }
            return found;
        }
    }

    std::string SimDeviceDispatcher::SerializeDeviceState(const std::string& deviceName,
        const Control::SimOutputs& outputs) const
    {
        DeviceType type = DeviceType::Unknown;
        uint32_t id = 0;
        std::string bus = "rio";
        if (!ParseDeviceString(deviceName, type, id, bus))
            return "";

        nlohmann::json root;
        root["device"] = deviceName;
        nlohmann::json data;
        constexpr double radToDeg = 180.0 / std::numbers::pi;

        if (type == DeviceType::TalonFX || type == DeviceType::SparkMax)
        {
            const MotorBinding* binding = FindMotor(motorsByKey, type, id);
            if (!binding || binding->motorSlot >= Control::MAX_MOTOR_SLOTS)
                return "";
            const MotorFeedback fb = binding->frame.Feedback(outputs, binding->motorSlot);
            if (type == DeviceType::TalonFX &&
                deviceName.ends_with("/Rotor Sensor"))
            {
                // Phoenix's TalonFX SimDevice takes raw rotor position and
                // velocity on the Rotor Sensor subdevice, not on CANMotor.
                // Every Talon gets both, like the real integrated sensor.
                // Robot code must SetMotorType for non-X60 motors in sim:
                // Phoenix defaults to Kraken X60 and its current limiter
                // otherwise accelerates instead of braking.
                root["type"] = "CANEncoder";
                data[">rawPositionInput"] = fb.rotorPositionRot;
                data[">velocity"] = fb.rotorVelocityRps;
            }
            else if (type == DeviceType::TalonFX)
            {
                root["type"] = "CANMotor";
                data[">supplyVoltage"] = outputs.batteryTerminalVoltage;
            }
            else
            {
                // REV SimDevice values are inputs to robot code, so
                // they carry the ">" prefix like every other feedback key.
                root["type"] = "SimDevice";
                data[">Bus Voltage"] = outputs.batteryTerminalVoltage;
                data[">Motor Current"] = fb.torqueCurrentA;
                data[">Position"] = fb.rotorPositionRot;
                data[">Velocity"] = fb.rotorVelocityRps * 60.0; // RPS -> RPM
            }
        }
        else if (type == DeviceType::CANcoder)
        {
            const CANcoderBinding* binding = FindCancoder(cancodersByKey, id);
            if (!binding || binding->cancoderSlot >= Control::MAX_CANCODER_SLOTS)
                return "";
            root["type"] = "CANEncoder";
            data[">supplyVoltage"] = outputs.batteryTerminalVoltage;
            data[">rawPositionInput"] = binding->frame.PositionRot(
                outputs.cancoderPositionsRot[binding->cancoderSlot]);
            data[">velocity"] = binding->frame.VelocityRps(
                outputs.cancoderVelocitiesRps[binding->cancoderSlot]);
        }
        else if (type == DeviceType::Pigeon2)
        {
            root["type"] = "CANGyro";
            data[">supplyVoltage"] = outputs.batteryTerminalVoltage;
            data[">rawYawInput"] = outputs.gyroYaw * radToDeg;
            data[">pitch"] = outputs.gyroPitch * radToDeg;
            data[">roll"] = outputs.gyroRoll * radToDeg;
            data[">angularVelZ"] = outputs.gyroYawRate * radToDeg;
        }
        else if (type == DeviceType::NavX)
        {
            // navX SimDevice variables are capitalized inputs to robot
            // code; linear accel is in g, yaw/rate are CW-positive.
            root["type"] = "SimDevice";
            data[">Connected"] = true;
            data[">Yaw"] = -outputs.gyroYaw * radToDeg;
            data[">Pitch"] = outputs.gyroPitch * radToDeg;
            data[">Roll"] = outputs.gyroRoll * radToDeg;
            data[">Rate"] = -outputs.gyroYawRate * radToDeg;
            data[">LinearWorldAccelX"] = outputs.accelSpecificForceMetersPerSec2.x / 9.80665;
            data[">LinearWorldAccelY"] = outputs.accelSpecificForceMetersPerSec2.y / 9.80665;
            data[">LinearWorldAccelZ"] =
                (outputs.accelSpecificForceMetersPerSec2.z - 9.80665) / 9.80665;
        }
        else
        {
            return "";
        }

        root["data"] = data;
        return root.dump();
    }

    std::vector<std::string> SimDeviceDispatcher::EncodeOutgoingFrames(
        const Control::SimOutputs& outputs) const
    {
        std::vector<std::string> frames;

        // Deterministic order: sort bindings by CAN ID.
        std::vector<const MotorBinding*> motors;
        for (const auto& [key, binding] : motorsByKey) motors.push_back(&binding);
        std::sort(motors.begin(), motors.end(),
            [](const MotorBinding* a, const MotorBinding* b) { return a->canId < b->canId; });
        std::vector<const CANcoderBinding*> cancoders;
        for (const auto& [key, binding] : cancodersByKey) cancoders.push_back(&binding);
        std::sort(cancoders.begin(), cancoders.end(),
            [](const CANcoderBinding* a, const CANcoderBinding* b) { return a->canId < b->canId; });

        for (const MotorBinding* binding : motors)
        {
            if (binding->motorSlot >= Control::MAX_MOTOR_SLOTS) continue;
            if (binding->type == DeviceType::TalonFX)
            {
                const std::string device = " Talon FX (v6)[" + std::to_string(binding->canId) + "]";
                std::string json = SerializeDeviceState(device, outputs);
                if (!json.empty())
                    frames.push_back(std::move(json));
                const std::string rotorDevice =
                    "Talon FX (v6)[" + std::to_string(binding->canId) + "]/Rotor Sensor";
                std::string rotorJson = SerializeDeviceState(rotorDevice, outputs);
                if (!rotorJson.empty())
                    frames.push_back(std::move(rotorJson));
            }
            else
            {
                const std::string device = "SPARK MAX [" + std::to_string(binding->canId) + "]";
                std::string json = SerializeDeviceState(device, outputs);
                if (!json.empty())
                    frames.push_back(std::move(json));
            }
        }

        for (const CANcoderBinding* binding : cancoders)
        {
            if (binding->cancoderSlot >= Control::MAX_CANCODER_SLOTS) continue;
            const std::string device =
                "CANcoder (v6)[" + std::to_string(binding->canId) + "]";
            std::string json = SerializeDeviceState(device, outputs);
            if (!json.empty())
                frames.push_back(std::move(json));
        }

        for (const auto& binding : imuBindings)
        {
            const std::string device = binding.type == DeviceType::NavX
                ? "navX-Sensor[0]"
                : "Pigeon 2 (v6)[" + std::to_string(binding.canId) + "]";
            std::string json = SerializeDeviceState(device, outputs);
            if (!json.empty())
                frames.push_back(std::move(json));
        }
        return frames;
    }


    bool SimDeviceDispatcher::ApplySharedCommands(const Shared::CommandFrame& frame,
        Control::SimInputs& inputs)
    {
        bool applied = false;
        const uint32_t count = std::min(frame.count, Shared::kMaxDevices);
        for (uint32_t i = 0; i < count; ++i)
        {
            const auto& entry = frame.entries[i];
            if (!(entry.flags & 1U)) continue;
            DeviceType type = entry.kind == Shared::DeviceKind::SparkMax
                ? DeviceType::SparkMax : DeviceType::TalonFX;
            if (entry.kind != Shared::DeviceKind::TalonFX &&
                entry.kind != Shared::DeviceKind::SparkMax) continue;
            const MotorBinding* binding = FindMotor(motorsByKey, type, entry.id);
            if (!binding) continue;
            std::string deviceKey;
            for (const auto& [key, candidate] : motorsByKey)
                if (&candidate == binding) deviceKey = key;
            if (entry.flags & 2U)
                inputs.motorCommands[binding->motorSlot].neutralMode =
                    (entry.flags & 4U) ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
            double deviceVoltage = type == DeviceType::SparkMax
                ? entry.dutyCycle * 12.0 : entry.motorVoltage;
            if (!std::isfinite(deviceVoltage)) continue;
            double demand = std::clamp(binding->frame.CommandToPhysical(deviceVoltage), -12.0, 12.0);
            ApplySlotContribution(deviceKey, *binding, Control::MotorControlMode::Voltage, demand, inputs);
            applied = true;
        }
        return applied;
    }

    void SimDeviceDispatcher::BuildSharedFeedback(const Control::SimOutputs& outputs,
        Shared::FeedbackFrame& frame) const
    {
        frame = Shared::FeedbackFrame{};
        frame.batteryVoltage = outputs.batteryTerminalVoltage;
        constexpr double radToDeg = 180.0 / std::numbers::pi;
        auto push = [&](const Shared::FeedbackEntry& entry) {
            if (frame.count < Shared::kMaxDevices) frame.entries[frame.count++] = entry;
        };
        std::vector<const MotorBinding*> motors;
        for (const auto& [key, binding] : motorsByKey) motors.push_back(&binding);
        std::sort(motors.begin(), motors.end(),
            [](const MotorBinding* a, const MotorBinding* b) { return a->canId < b->canId; });
        for (const MotorBinding* binding : motors)
        {
            if (binding->motorSlot >= Control::MAX_MOTOR_SLOTS) continue;
            const MotorFeedback fb = binding->frame.Feedback(outputs, binding->motorSlot);
            Shared::FeedbackEntry entry;
            entry.kind = binding->type == DeviceType::SparkMax
                ? Shared::DeviceKind::SparkMax : Shared::DeviceKind::TalonFX;
            entry.id = binding->canId;
            entry.flags = 1U | (fb.forwardLimit ? 2U : 0U) | (fb.reverseLimit ? 4U : 0U);
            entry.supplyVoltage = outputs.batteryTerminalVoltage;
            entry.rawPositionRot = fb.rotorPositionRot;
            entry.velocityRps = fb.rotorVelocityRps;
            entry.currentA = fb.torqueCurrentA;
            push(entry);
        }
        for (const auto& [key, binding] : cancodersByKey)
        {
            if (binding.cancoderSlot >= Control::MAX_CANCODER_SLOTS) continue;
            Shared::FeedbackEntry entry;
            entry.kind = Shared::DeviceKind::CANcoder;
            entry.id = binding.canId;
            entry.flags = 1U;
            entry.supplyVoltage = outputs.batteryTerminalVoltage;
            entry.rawPositionRot = binding.frame.PositionRot(outputs.cancoderPositionsRot[binding.cancoderSlot]);
            entry.velocityRps = binding.frame.VelocityRps(outputs.cancoderVelocitiesRps[binding.cancoderSlot]);
            push(entry);
        }
        for (const auto& binding : imuBindings)
        {
            Shared::FeedbackEntry entry;
            entry.kind = binding.type == DeviceType::NavX ? Shared::DeviceKind::NavX : Shared::DeviceKind::Pigeon2;
            entry.id = binding.canId;
            entry.flags = 1U;
            entry.supplyVoltage = outputs.batteryTerminalVoltage;
            entry.yawDeg = outputs.gyroYaw * radToDeg;
            entry.pitchDeg = outputs.gyroPitch * radToDeg;
            entry.rollDeg = outputs.gyroRoll * radToDeg;
            entry.yawRateDegS = outputs.gyroYawRate * radToDeg;
            entry.accelXG = outputs.accelSpecificForceMetersPerSec2.x / 9.80665;
            entry.accelYG = outputs.accelSpecificForceMetersPerSec2.y / 9.80665;
            entry.accelZG = (outputs.accelSpecificForceMetersPerSec2.z - 9.80665) / 9.80665;
            push(entry);
        }
        for (uint32_t channel = 0; channel < Control::MAX_DUTY_CYCLE_ENCODERS; ++channel)
        {
            Shared::FeedbackEntry entry;
            entry.kind = Shared::DeviceKind::DutyCycleEncoder;
            entry.id = channel;
            entry.flags = 1U;
            entry.rawPositionRot = outputs.dutyCyclePositionsRot[channel];
            push(entry);
        }
    }

    void SimDeviceDispatcher::StepClosedLoopControllers(Control::SimInputs& inputs,
        const Control::SimOutputs& outputs, double dt)
    {
        for (size_t slot = 0; slot < Control::MAX_MOTOR_SLOTS; ++slot)
        {
            auto& cmd = inputs.motorCommands[slot];
            if (cmd.mode == Control::MotorControlMode::PositionVoltage)
            {
                pidControllers[slot].SetGains(cmd.gains);
                double voltage = pidControllers[slot].Calculate(cmd.demand, outputs.rotorPositionsRot[slot], dt, false);
                cmd.demand = voltage;
                cmd.mode = Control::MotorControlMode::Voltage;
            }
            else if (cmd.mode == Control::MotorControlMode::VelocityVoltage)
            {
                pidControllers[slot].SetGains(cmd.gains);
                double voltage = pidControllers[slot].Calculate(cmd.demand, outputs.rotorVelocitiesRps[slot], dt, true);
                cmd.demand = voltage;
                cmd.mode = Control::MotorControlMode::Voltage;
            }
        }
    }
}
