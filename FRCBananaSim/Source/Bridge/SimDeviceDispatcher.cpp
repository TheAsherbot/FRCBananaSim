/**
 * @file SimDeviceDispatcher.cpp
 * @brief Implementation of SimDevice frame mapping, JSON serialization, and follower propagation.
 */

#include "Bridge/SimDeviceDispatcher.h"
#include <nlohmann/json.hpp>
#include <fstream>
#include <sstream>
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
            return LowerStr(vendor).find("spark") != std::string::npos
                ? DeviceType::SparkMax : DeviceType::TalonFX;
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

    bool SimDeviceDispatcher::ConfigureFromSidecar(
        const FRCBananaSim::Robot::Schema::RobotSidecar& sidecar)
    {
        auto built = Robot::DeviceSlotMap::Build(sidecar);
        if (!built.ok())
        {
            motorsByKey.clear();
            cancodersByKey.clear();
            imuBindings.clear();
            return false; // fail closed: no silent miswiring
        }
        return ConfigureFromSlotMap(*built.map);
    }

    bool SimDeviceDispatcher::ConfigureFromSlotMap(const Robot::DeviceSlotMap& map)
    {
        motorsByKey.clear();
        motorHasVoltageCommand.clear();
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
            binding.feedbackPolicy = a.feedbackPolicy;
            binding.isFollower = a.isFollower;
            binding.leaderCanId = a.leaderCanId;
            binding.statorCurrentLimitA = a.statorCurrentLimitA;
            binding.supplyCurrentLimitA = a.supplyCurrentLimitA;
            const std::string key = DeviceKey(a.canBus, binding.type, a.canId);
            motorsByKey[key] = binding;
            motorHasVoltageCommand[key] = false;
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
        const std::string& type, const std::string& bus, bool inverted,
        FeedbackPolicy feedbackPolicy)
    {
        MotorBinding binding;
        binding.canId = canId;
        binding.motorSlot = motorSlot;
        binding.canBus = bus;
        binding.frame.inverted = inverted;
        binding.feedbackPolicy = feedbackPolicy;
        binding.type = VendorType(type);
        const std::string key = DeviceKey(bus, binding.type, canId);
        motorsByKey[key] = binding;
        motorHasVoltageCommand[key] = false;
    }

    void SimDeviceDispatcher::RegisterFollower(uint32_t followerCanId, uint32_t leaderCanId,
        bool inverted, std::optional<FeedbackPolicy> feedbackPolicy)
    {
        const MotorBinding* leader = FindMotorBinding(leaderCanId);
        MotorBinding binding;
        binding.canId = followerCanId;
        binding.motorSlot = leader ? leader->motorSlot : 0;
        binding.type = leader ? leader->type : DeviceType::TalonFX;
        binding.canBus = leader ? leader->canBus : "rio";
        binding.frame.inverted = inverted;
        binding.isFollower = true;
        binding.leaderCanId = leaderCanId;
        // Followers inherit the leader's feedback policy unless declared.
        binding.feedbackPolicy = feedbackPolicy.value_or(
            leader ? leader->feedbackPolicy : FeedbackPolicy::RotorVelocity);
        if (leader)
        {
            binding.statorCurrentLimitA = leader->statorCurrentLimitA;
            binding.supplyCurrentLimitA = leader->supplyCurrentLimitA;
        }
        const std::string key = DeviceKey(binding.canBus, binding.type, followerCanId);
        motorsByKey[key] = binding;
        motorHasVoltageCommand[key] = false;
    }

    void SimDeviceDispatcher::ResetSessionState()
    {
        for (auto& [key, latched] : motorHasVoltageCommand)
            latched = false;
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
        binding.type = LowerStr(type).find("navx") != std::string::npos
            ? DeviceType::NavX : DeviceType::Pigeon2;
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

        std::string NormalizeSimKey(std::string_view rawKey)
        {
            // Strip leading direction arrows ('<', '>', '<>')
            while (!rawKey.empty() && (rawKey.front() == '<' || rawKey.front() == '>'))
            {
                rawKey.remove_prefix(1);
            }

            std::string normalized;
            normalized.reserve(rawKey.size());
            for (unsigned char c : rawKey)
            {
                if (c == ' ' || c == '_' || c == '-')
                {
                    continue;
                }
                normalized.push_back(static_cast<char>(std::tolower(c)));
            }
            return normalized;
        }
    }

    bool SimDeviceDispatcher::ParseDeviceString(std::string_view deviceName, DeviceType& outType,
        uint32_t& outId, std::string& outBus)
    {
        outType = DeviceType::Unknown;
        outId = 0;
        outBus = "rio";

        deviceName = TrimAsciiWhitespace(deviceName);

        // Strip WPILib SimDevice category prefix if present (e.g., "CANMotor: Talon FX (v6)[12]")
        size_t firstColon = deviceName.find(':');
        if (firstColon != std::string_view::npos)
        {
            std::string_view category = TrimAsciiWhitespace(deviceName.substr(0, firstColon));
            std::string lowerCat(category);
            std::transform(lowerCat.begin(), lowerCat.end(), lowerCat.begin(),
                [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            if (lowerCat == "canmotor" || lowerCat == "canencoder" || lowerCat == "cangyro" ||
                lowerCat == "candio" || lowerCat == "simdevice" || lowerCat == "simdevices")
            {
                deviceName = TrimAsciiWhitespace(deviceName.substr(firstColon + 1));
            }
        }

        size_t openBracket = deviceName.find('[');
        size_t closeBracket = deviceName.find(']', openBracket);

        if (openBracket != std::string_view::npos && closeBracket != std::string_view::npos)
        {
            std::string_view idStr = TrimAsciiWhitespace(deviceName.substr(openBracket + 1, closeBracket - openBracket - 1));
            try
            {
                outId = static_cast<uint32_t>(std::stoul(std::string(idStr)));
            }
            catch (...)
            {
                outId = 0;
            }

            std::string_view prefix = TrimAsciiWhitespace(deviceName.substr(0, openBracket));

            // Check for bus separator ':' e.g. "TalonFX:canivore"
            size_t colon = prefix.find(':');
            if (colon != std::string_view::npos)
            {
                outBus = std::string(TrimAsciiWhitespace(prefix.substr(colon + 1)));
                prefix = TrimAsciiWhitespace(prefix.substr(0, colon));
            }

            std::string lowerPrefix(prefix);
            std::transform(lowerPrefix.begin(), lowerPrefix.end(), lowerPrefix.begin(),
                [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

            if (lowerPrefix.find("talon") != std::string::npos ||
                lowerPrefix.find("kraken") != std::string::npos ||
                lowerPrefix.find("falcon") != std::string::npos ||
                lowerPrefix.find("victor") != std::string::npos)
            {
                outType = DeviceType::TalonFX;
                return true;
            }
            if (lowerPrefix.find("cancoder") != std::string::npos)
            {
                outType = DeviceType::CANcoder;
                return true;
            }
            if (lowerPrefix.find("pigeon") != std::string::npos)
            {
                outType = DeviceType::Pigeon2;
                return true;
            }
            if (lowerPrefix.find("spark") != std::string::npos)
            {
                outType = DeviceType::SparkMax;
                return true;
            }
            if (lowerPrefix.find("navx") != std::string::npos)
            {
                outType = DeviceType::NavX;
                return true;
            }
        }
        else
        {
            std::string lowerDev(deviceName);
            std::transform(lowerDev.begin(), lowerDev.end(), lowerDev.begin(),
                [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            if (lowerDev.find("navx") != std::string::npos)
            {
                outType = DeviceType::NavX;
                outId = 0;
                return true;
            }
        }

        return false;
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
        std::string lowerFrameType(frameType);
        std::transform(lowerFrameType.begin(), lowerFrameType.end(), lowerFrameType.begin(),
            [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (lowerFrameType != "simdevice" && lowerFrameType != "simdevices" && lowerFrameType != "canmotor")
        {
            return false;
        }

        // Ignore sub-devices such as Rotor Sensor / Limit Switches if wrapped in SimDevice
        if (deviceName.find("/Rotor Sensor") != std::string_view::npos ||
            deviceName.find("/Fwd Limit") != std::string_view::npos ||
            deviceName.find("/Rev Limit") != std::string_view::npos)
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

        // Handle neutral/brake mode flags if reported
        for (const auto& [rawKey, bVal] : fields.booleans)
        {
            std::string nk = NormalizeSimKey(rawKey);
            if (nk == "brakemode")
            {
                inputs.motorCommands[slot].neutralMode = bVal
                    ? Control::NeutralMode::Brake
                    : Control::NeutralMode::Coast;
            }
        }

        // CTRE TalonFX / Phoenix 6 CANMotor input extraction
        if (type == DeviceType::TalonFX)
        {
            bool hasVoltage = false;
            double voltageVal = 0.0;
            bool hasDuty = false;
            double dutyVal = 0.0;
            bool hasTorqueCurrent = false;
            double torqueCurrentVal = 0.0;

            for (const auto& [rawKey, numVal] : fields.numbers)
            {
                if (!std::isfinite(numVal)) continue;
                std::string nk = NormalizeSimKey(rawKey);

                // Explicit priority, first present wins per class. Only keys
                // with observed Phoenix/legacy evidence are commands; generic
                // telemetry names (output/speed/statorCurrent...) are not.
                if (nk == "motorvoltage" && !hasVoltage)
                {
                    hasVoltage = true;
                    voltageVal = numVal;
                }
                else if ((nk == "percentoutput" || nk == "dutycycle" ||
                          nk == "motoroutputlead") && !hasDuty)
                {
                    hasDuty = true;
                    dutyVal = numVal;
                }
                else if (nk == "torquecurrent" && !hasTorqueCurrent)
                {
                    hasTorqueCurrent = true;
                    torqueCurrentVal = numVal;
                }
            }

            const bool hasVoltOrDuty = hasVoltage || hasDuty;
            const double voltOrDutyDemand = hasVoltage ? voltageVal : (dutyVal * 12.0);
            const bool latchedVoltage = motorHasVoltageCommand[deviceKey];

            double demand = 0.0;
            Control::MotorControlMode mode = Control::MotorControlMode::Voltage;
            bool hasCommand = false;

            if (hasVoltOrDuty && std::abs(voltOrDutyDemand) > 1e-4)
            {
                demand = voltOrDutyDemand;
                mode = Control::MotorControlMode::Voltage;
                hasCommand = true;
                motorHasVoltageCommand[deviceKey] = true;
            }
            else if (hasTorqueCurrent && std::abs(torqueCurrentVal) > 1e-4 && !latchedVoltage)
            {
                demand = torqueCurrentVal;
                mode = Control::MotorControlMode::TorqueCurrent;
                hasCommand = true;
            }
            else if (hasVoltOrDuty && (latchedVoltage || !hasTorqueCurrent))
            {
                demand = voltOrDutyDemand;
                mode = Control::MotorControlMode::Voltage;
                hasCommand = true;
            }
            else if (hasTorqueCurrent && !latchedVoltage)
            {
                demand = torqueCurrentVal;
                mode = Control::MotorControlMode::TorqueCurrent;
                hasCommand = true;
            }

            if (hasCommand)
            {
                double signedDemand = binding.frame.CommandToPhysical(demand);
                if (mode == Control::MotorControlMode::Voltage)
                    signedDemand = std::clamp(signedDemand, -12.0, 12.0);
                ApplySlotContribution(deviceKey, binding, mode, signedDemand, inputs);
                return true;
            }
        }
        // REV SPARK MAX / SPARK Flex input extraction
        else if (type == DeviceType::SparkMax)
        {
            bool hasDuty = false;
            double dutyCycle = 0.0;
            for (const auto& [rawKey, numVal] : fields.numbers)
            {
                if (!std::isfinite(numVal)) continue;
                std::string nk = NormalizeSimKey(rawKey);
                if (nk == "appliedoutput" || nk == "dutycycle" || nk == "percentoutput")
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

    bool SimDeviceDispatcher::DispatchIncomingFrame(std::string_view jsonStr, Control::SimInputs& inputs)
    {
        try
        {
            auto root = nlohmann::json::parse(jsonStr);
            if (!root.is_object() || !root.contains("type") || !root["type"].is_string() ||
                !root.contains("device") || !root.contains("data"))
            {
                return false;
            }

            std::string deviceName;
            if (root["device"].is_string())
            {
                deviceName = root["device"].get<std::string>();
            }
            else if (root["device"].is_number())
            {
                deviceName = std::to_string(root["device"].get<int64_t>());
            }
            else
            {
                return false;
            }

            const auto& data = root["data"];
            if (!data.is_object())
            {
                return false;
            }

            SimDeviceFrameFields fields;
            fields.numbers.reserve(data.size());
            for (const auto& [k, v] : data.items())
            {
                if (v.is_number())
                {
                    fields.numbers.emplace_back(k, v.get<double>());
                }
                else if (v.is_boolean())
                {
                    fields.booleans.emplace_back(k, v.get<bool>());
                }
            }

            return DispatchIncomingFields(root["type"].get<std::string>(), deviceName, fields, inputs);
        }
        catch (const std::exception&)
        {
            return false;
        }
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
        root["type"] = "SimDevice";
        root["device"] = deviceName;
        nlohmann::json data;
        constexpr double radToDeg = 180.0 / std::numbers::pi;

        if (type == DeviceType::TalonFX || type == DeviceType::SparkMax)
        {
            const MotorBinding* binding = FindMotor(motorsByKey, type, id);
            if (!binding || binding->motorSlot >= Control::MAX_MOTOR_SLOTS)
                return "";
            const MotorFeedback fb = binding->frame.Feedback(outputs, binding->motorSlot);
            if (type == DeviceType::TalonFX)
            {
                data["<supplyVoltage"] = outputs.batteryTerminalVoltage;
                data["<rawRotorPosition"] = fb.rotorPositionRot;
                data["<rotorVelocity"] = fb.rotorVelocityRps;
                data["<torqueCurrent"] = fb.torqueCurrentA;
                data["<forwardLimit"] = fb.forwardLimit;
                data["<reverseLimit"] = fb.reverseLimit;
            }
            else
            {
                data["<Bus Voltage"] = outputs.batteryTerminalVoltage;
                data["<Motor Current"] = fb.torqueCurrentA;
                data["<Position"] = fb.rotorPositionRot;
                data["<Velocity"] = fb.rotorVelocityRps * 60.0; // RPS -> RPM
            }
        }
        else if (type == DeviceType::CANcoder)
        {
            const CANcoderBinding* binding = FindCancoder(cancodersByKey, id);
            if (!binding || binding->cancoderSlot >= Control::MAX_CANCODER_SLOTS)
                return "";
            data["<supplyVoltage"] = outputs.batteryTerminalVoltage;
            data["<rawPosition"] = binding->frame.PositionRot(
                outputs.cancoderPositionsRot[binding->cancoderSlot]);
            data["<velocity"] = binding->frame.VelocityRps(
                outputs.cancoderVelocitiesRps[binding->cancoderSlot]);
        }
        else if (type == DeviceType::Pigeon2)
        {
            data["<supplyVoltage"] = outputs.batteryTerminalVoltage;
            data["<rawYaw"] = outputs.gyroYaw * radToDeg;
            data["<pitch"] = outputs.gyroPitch * radToDeg;
            data["<roll"] = outputs.gyroRoll * radToDeg;
            data["<angularVelocityZ"] = outputs.gyroAngularVelocityRadPerSec.z * radToDeg;
            data["<angularVelocityY"] = outputs.gyroAngularVelocityRadPerSec.y * radToDeg;
            data["<angularVelocityX"] = outputs.gyroAngularVelocityRadPerSec.x * radToDeg;
            data["<accelX"] = outputs.accelSpecificForceMetersPerSec2.x / 9.80665;
            data["<accelY"] = outputs.accelSpecificForceMetersPerSec2.y / 9.80665;
            data["<accelZ"] = outputs.accelSpecificForceMetersPerSec2.z / 9.80665;
        }
        else if (type == DeviceType::NavX)
        {
            data["<yaw"] = -outputs.gyroYaw * radToDeg; // navX CW+ = -yaw_NWU
            data["<pitch"] = outputs.gyroPitch * radToDeg;
            data["<roll"] = outputs.gyroRoll * radToDeg;
            data["<LinearWorldAccelX"] = outputs.accelSpecificForceMetersPerSec2.x;
            data["<LinearWorldAccelY"] = outputs.accelSpecificForceMetersPerSec2.y;
            data["<LinearWorldAccelZ"] = outputs.accelSpecificForceMetersPerSec2.z - 9.80665;
        }
        else
        {
            return "";
        }

        root["data"] = data;
        return root.dump();
    }

    std::vector<OutgoingFrame> SimDeviceDispatcher::EncodeOutgoingFrames(
        const Control::SimOutputs& outputs, CtreProtocol protocol) const
    {
        std::vector<OutgoingFrame> frames;
        constexpr double radToDeg = 180.0 / std::numbers::pi;
        const bool phoenix6 = (protocol != CtreProtocol::LegacySimDevice);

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
            if (phoenix6 && binding->type == DeviceType::TalonFX)
            {
                const MotorFeedback fb = binding->frame.Feedback(outputs, binding->motorSlot);
                const std::string device = " Talon FX (v6)[" + std::to_string(binding->canId) + "]";
                nlohmann::json msg = {
                    { "type", "CANMotor" },
                    { "device", device },
                    { "data", {
                        // Probed 2026-12-04 vs Phoenix harness: only
                        // >supplyVoltage is consumed; >busVoltage ignored.
                        { ">supplyVoltage", outputs.batteryTerminalVoltage },
                        { ">rawRotorPosition", fb.rotorPositionRot }
                    } }
                };
                frames.push_back({ "CANMotor:" + device, msg.dump() });
                if (binding->feedbackPolicy == FeedbackPolicy::RotorVelocity)
                {
                    const std::string rotorDevice =
                        "Talon FX (v6)[" + std::to_string(binding->canId) + "]/Rotor Sensor";
                    nlohmann::json velMsg = {
                        { "type", "CANEncoder" },
                        { "device", rotorDevice },
                        { "data", { { ">velocity", fb.rotorVelocityRps } } }
                    };
                    frames.push_back({ "CANEncoder:" + rotorDevice, velMsg.dump() });
                }
            }
            else
            {
                // Legacy CTRE (protocol latched legacy) and legacy-only vendors
                // (Spark) always use SimDevice encoding.
                const std::string device = binding->type == DeviceType::SparkMax
                    ? "SPARK MAX [" + std::to_string(binding->canId) + "]"
                    : "TalonFX[" + std::to_string(binding->canId) + "]";
                std::string json = SerializeDeviceState(device, outputs);
                if (!json.empty())
                    frames.push_back({ "SimDevice:" + device, std::move(json) });
            }
        }

        for (const CANcoderBinding* binding : cancoders)
        {
            if (binding->cancoderSlot >= Control::MAX_CANCODER_SLOTS) continue;
            if (phoenix6)
            {
                const double posRot = binding->frame.PositionRot(
                    outputs.cancoderPositionsRot[binding->cancoderSlot]);
                const double velRps = binding->frame.VelocityRps(
                    outputs.cancoderVelocitiesRps[binding->cancoderSlot]);
                const std::string device =
                    "CANcoder (v6)[" + std::to_string(binding->canId) + "]";
                // Probed 2026-12-04 vs Phoenix harness: only
                // >rawPositionInput is consumed; >position and
                // >rawPosition are ignored (identical to sending none).
                nlohmann::json msg = {
                    { "type", "CANEncoder" },
                    { "device", device },
                    { "data", {
                        { ">rawPositionInput", posRot },
                        { ">velocity", velRps }
                    } }
                };
                frames.push_back({ "CANEncoder:" + device, msg.dump() });
            }
            else
            {
                const std::string device = "CANcoder[" + std::to_string(binding->canId) + "]";
                std::string json = SerializeDeviceState(device, outputs);
                if (!json.empty())
                    frames.push_back({ "SimDevice:" + device, std::move(json) });
            }
        }

        for (const auto& binding : imuBindings)
        {
            if (phoenix6 && binding.type == DeviceType::Pigeon2)
            {
                const std::string device =
                    "Pigeon 2 (v6)[" + std::to_string(binding.canId) + "]";
                const double yawDeg = outputs.gyroYaw * radToDeg;
                const double yawRateDegS = outputs.gyroYawRate * radToDeg;
                nlohmann::json msg = {
                    { "type", "CANGyro" },
                    { "device", device },
                    { "data", {
                        // Probed 2026-12-04: only >rawYawInput and
                        // >angularVelZ are consumed; >yaw, >rawYaw and
                        // >angularVelocityZ are ignored.
                        { ">rawYawInput", yawDeg },
                        { ">pitch", outputs.gyroPitch * radToDeg },
                        { ">roll", outputs.gyroRoll * radToDeg },
                        { ">angularVelZ", yawRateDegS }
                    } }
                };
                frames.push_back({ "CANGyro:" + device, msg.dump() });
            }
            else
            {
                const std::string device = binding.type == DeviceType::NavX
                    ? "navX-Sensor[0]"
                    : "Pigeon2[" + std::to_string(binding.canId) + "]";
                std::string json = SerializeDeviceState(device, outputs);
                if (!json.empty())
                    frames.push_back({ "SimDevice:" + device, std::move(json) });
            }
        }
        return frames;
    }

    std::vector<std::string> SimDeviceDispatcher::DispatchOutgoingFrames(
        const Control::SimOutputs& outputs)
    {
        std::vector<std::string> frames;
        for (auto& frame : EncodeOutgoingFrames(outputs, CtreProtocol::LegacySimDevice))
            frames.push_back(std::move(frame.json));
        return frames;
    }

    std::vector<std::string> SimDeviceDispatcher::DispatchPhoenix6OutgoingFrames(
        const Control::SimOutputs& outputs) const
    {
        std::vector<std::string> frames;
        for (auto& frame : EncodeOutgoingFrames(outputs, CtreProtocol::Phoenix6))
            frames.push_back(std::move(frame.json));
        return frames;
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

    Control::OnControllerPIDModel* SimDeviceDispatcher::GetPIDModel(size_t slot)
    {
        if (slot < Control::MAX_MOTOR_SLOTS)
        {
            return &pidControllers[slot];
        }
        return nullptr;
    }
}