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
    SimDeviceDispatcher::SimDeviceDispatcher()
        : motorsByCanId(),
        cancodersByCanId(),
        imuBindings(),
        pidControllers()
    {}

    SimDeviceDispatcher::~SimDeviceDispatcher()
    {}

    void SimDeviceDispatcher::ConfigureFromSidecar(const FRCBananaSim::Robot::Schema::RobotSidecar& sidecar)
    {
        motorsByCanId.clear();
        motorHasVoltageCommand.clear();
        motorContributionsByCanId.clear();
        cancodersByCanId.clear();
        imuBindings.clear();

        // 1. Swerve Modules Mapping
        for (size_t i = 0; i < sidecar.swerve.modules.size() && i < 4; ++i)
        {
            const auto& mod = sidecar.swerve.modules[i];

            // Steer Motor -> Motor Slot i. Wrap reported rotor position to one
            // module turn so Phoenix fused feedback cannot accumulate dozens
            // of turns of position error against an absolute steer target.
            const bool steerInverted = sidecar.swerve.steerMotorInverted != mod.steerMotorInverted;
            RegisterMotor(mod.steerCanId, static_cast<uint32_t>(i), "talonfx", mod.canBus,
                steerInverted, sidecar.swerve.steerGearRatio);

            // Drive Motor -> Motor Slot 4 + i (per-module inversion XORs with
            // the global flag, for mirrored right-side modules)
            RegisterMotor(mod.driveCanId, static_cast<uint32_t>(4 + i), "talonfx", mod.canBus,
                sidecar.swerve.driveMotorInverted != mod.driveMotorInverted);

            // CANcoder -> CANcoder Slot i (sign follows steer inversion so fused
            // feedback stays consistent with the flipped steer command/rotor;
            // offset carries the robot code's magnet offset)
            RegisterCANcoder(mod.cancoderId, static_cast<uint32_t>(i), mod.canBus,
                steerInverted, mod.cancoderOffsetRot);
        }

        // 2. Mechanisms Controllers Mapping
        uint32_t nextMechanismSlot = 8;
        for (const auto& mech : sidecar.mechanisms)
        {
            if (mech.role == "differential")
            {
                for (const auto& ctrl : mech.controllers)
                {
                    uint32_t slot = nextMechanismSlot;
                    if (nextMechanismSlot < Control::MAX_MOTOR_SLOTS)
                    {
                        ++nextMechanismSlot;
                    }
                    RegisterMotor(ctrl.canId, slot, ctrl.vendor, ctrl.canBus, ctrl.inverted);
                }
                continue;
            }

            uint32_t mechanismPrimarySlot = nextMechanismSlot;
            bool hasLeader = false;
            uint32_t leaderCanId = 0;

            for (const auto& ctrl : mech.controllers)
            {
                if (ctrl.role == "leader" || !hasLeader)
                {
                    hasLeader = true;
                    leaderCanId = ctrl.canId;
                    RegisterMotor(ctrl.canId, mechanismPrimarySlot, ctrl.vendor, ctrl.canBus, ctrl.inverted);
                }
                else
                {
                    RegisterFollower(ctrl.canId, leaderCanId, ctrl.inverted);
                }
            }

            if (nextMechanismSlot < Control::MAX_MOTOR_SLOTS)
            {
                ++nextMechanismSlot;
            }
        }

        // 3. Sensors Mapping
        for (const auto& sensor : sidecar.sensors)
        {
            if (sensor.type == "cancoder")
            {
                uint32_t slot = static_cast<uint32_t>(cancodersByCanId.size());
                if (slot < Control::MAX_CANCODER_SLOTS)
                {
                    RegisterCANcoder(sensor.canId, slot, sensor.bus);
                }
            }
            else if (sensor.type == "imu_pigeon2")
            {
                RegisterIMU(sensor.canId, "pigeon2", sensor.bus);
            }
            else if (sensor.type == "imu_navx")
            {
                RegisterIMU(0, "navx", sensor.bus);
            }
        }
    }

    bool SimDeviceDispatcher::LoadKeymap(const std::string& keymapPath)
    {
        std::ifstream file(keymapPath);
        if (!file.is_open())
        {
            return false;
        }

        try
        {
            nlohmann::json root = nlohmann::json::parse(file);
            return root.contains("devices");
        }
        catch (const std::exception&)
        {
            return false;
        }
    }

    void SimDeviceDispatcher::RegisterMotor(uint32_t canId, uint32_t motorSlot,
        const std::string& type, const std::string& bus, bool inverted,
        double wrapRotorPeriodRot)
    {
        MotorBinding binding;
        binding.canId = canId;
        binding.motorSlot = motorSlot;
        binding.canBus = bus;
        binding.inverted = inverted;
        binding.wrapRotorPeriodRot = wrapRotorPeriodRot;
        binding.isFollower = false;
        binding.leaderCanId = 0;

        std::string lowerType = type;
        std::transform(lowerType.begin(), lowerType.end(), lowerType.begin(), ::tolower);
        if (lowerType == "sparkmax" || lowerType == "spark_max")
        {
            binding.type = DeviceType::SparkMax;
        }
        else
        {
            binding.type = DeviceType::TalonFX;
        }

        motorsByCanId[canId] = binding;
        motorHasVoltageCommand[canId] = false;
    }

    void SimDeviceDispatcher::RegisterFollower(uint32_t followerCanId, uint32_t leaderCanId, bool inverted)
    {
        auto it = motorsByCanId.find(leaderCanId);
        uint32_t leaderSlot = (it != motorsByCanId.end()) ? it->second.motorSlot : 0;
        DeviceType leaderType = (it != motorsByCanId.end()) ? it->second.type : DeviceType::TalonFX;

        MotorBinding binding;
        binding.canId = followerCanId;
        binding.motorSlot = leaderSlot;
        binding.type = leaderType;
        binding.canBus = (it != motorsByCanId.end()) ? it->second.canBus : "rio";
        binding.inverted = inverted;
        binding.isFollower = true;
        binding.leaderCanId = leaderCanId;

        motorsByCanId[followerCanId] = binding;
        motorHasVoltageCommand[followerCanId] = false;
    }

    void SimDeviceDispatcher::ResetSessionState()
    {
        for (auto& [canId, latched] : motorHasVoltageCommand)
        {
            latched = false;
        }
        motorContributionsByCanId.clear();
    }

    const MotorBinding* SimDeviceDispatcher::FindMotorBinding(uint32_t canId) const
    {
        auto it = motorsByCanId.find(canId);
        if (it == motorsByCanId.end())
        {
            return nullptr;
        }
        return &it->second;
    }

    void SimDeviceDispatcher::RegisterCANcoder(uint32_t canId, uint32_t cancoderSlot, const std::string& bus,
        bool inverted, double offsetRot)
    {
        CANcoderBinding binding;
        binding.canId = canId;
        binding.cancoderSlot = cancoderSlot;
        binding.canBus = bus;
        binding.inverted = inverted;
        binding.offsetRot = offsetRot;
        cancodersByCanId[canId] = binding;
    }

    namespace
    {
        // CANcoders are absolute encoders: report position wrapped to [-0.5, +0.5)
        // rotations, never the unwrapped multi-turn steer angle.
        double WrapCancoderPosition(double rotations)
        {
            return rotations - std::floor(rotations + 0.5);
        }

        double WrapRotorPosition(double rotations, double periodRot)
        {
            if (periodRot <= 0.0)
            {
                return rotations;
            }
            return rotations - periodRot * std::floor(rotations / periodRot + 0.5);
        }
    }

    void SimDeviceDispatcher::RegisterIMU(uint32_t canId, const std::string& type, const std::string& bus)
    {
        IMUBinding binding;
        binding.canId = canId;
        binding.canBus = bus;

        std::string lowerType = type;
        std::transform(lowerType.begin(), lowerType.end(), lowerType.begin(), ::tolower);
        if (lowerType.find("navx") != std::string::npos)
        {
            binding.type = DeviceType::NavX;
        }
        else
        {
            binding.type = DeviceType::Pigeon2;
        }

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

    void SimDeviceDispatcher::ApplySlotContribution(uint32_t canId, const MotorBinding& binding,
        Control::MotorControlMode mode, double signedDemand, Control::SimInputs& inputs)
    {
        uint32_t slot = binding.motorSlot;
        if (slot >= Control::MAX_MOTOR_SLOTS)
        {
            return;
        }

        motorContributionsByCanId[canId] = MotorCommandContribution{ true, mode, signedDemand };

        // Combine all active controllers (leader + followers) assigned to this slot cleanly
        // without unbounded accumulation across repeated frames from the same CAN ID.
        double sumDemand = 0.0;
        int activeCount = 0;
        Control::MotorControlMode resolvedMode = mode;
        bool hasLeaderMode = false;

        for (const auto& [cid, b] : motorsByCanId)
        {
            if (b.motorSlot != slot)
            {
                continue;
            }
            auto cIt = motorContributionsByCanId.find(cid);
            if (cIt == motorContributionsByCanId.end() || !cIt->second.hasCommand)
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

        auto it = motorsByCanId.find(id);
        if (it == motorsByCanId.end())
        {
            return false;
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

                if (nk == "motorvoltage" || nk == "voltage" || nk == "appliedvoltage" ||
                    nk == "outputvoltage" || nk == "busoutputvoltage" || nk == "closedloopvoltage")
                {
                    if (!hasVoltage || std::abs(numVal) > std::abs(voltageVal))
                    {
                        hasVoltage = true;
                        voltageVal = numVal;
                    }
                }
                else if (nk == "percentoutput" || nk == "dutycycle" || nk == "motoroutputlead" ||
                         nk == "motoroutput" || nk == "bridgeoutput" || nk == "appliedoutput" ||
                         nk == "applieddutycycle" || nk == "output" || nk == "speed")
                {
                    if (!hasDuty || std::abs(numVal) > std::abs(dutyVal))
                    {
                        hasDuty = true;
                        dutyVal = numVal;
                    }
                }
                else if (nk == "torquecurrent" || nk == "statorcurrent" ||
                         nk == "motorcurrent" || nk == "outputcurrent")
                {
                    if (!hasTorqueCurrent || std::abs(numVal) > std::abs(torqueCurrentVal))
                    {
                        hasTorqueCurrent = true;
                        torqueCurrentVal = numVal;
                    }
                }
            }

            const bool hasVoltOrDuty = hasVoltage || hasDuty;
            const double voltOrDutyDemand = hasVoltage ? voltageVal : (dutyVal * 12.0);
            const bool latchedVoltage = motorHasVoltageCommand[id];

            double demand = 0.0;
            Control::MotorControlMode mode = Control::MotorControlMode::Voltage;
            bool hasCommand = false;

            if (hasVoltOrDuty && std::abs(voltOrDutyDemand) > 1e-4)
            {
                demand = voltOrDutyDemand;
                mode = Control::MotorControlMode::Voltage;
                hasCommand = true;
                motorHasVoltageCommand[id] = true;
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
                double sign = binding.inverted ? -1.0 : 1.0;
                double signedDemand = (mode == Control::MotorControlMode::Voltage)
                    ? std::clamp(sign * demand, -12.0, 12.0)
                    : (sign * demand);
                ApplySlotContribution(id, binding, mode, signedDemand, inputs);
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
                if (nk == "appliedoutput" || nk == "dutycycle" || nk == "percentoutput" || nk == "output")
                {
                    hasDuty = true;
                    dutyCycle = numVal;
                    break;
                }
            }

            if (hasDuty)
            {
                double sign = binding.inverted ? -1.0 : 1.0;
                double voltage = std::clamp(sign * dutyCycle * 12.0, -12.0, 12.0);
                ApplySlotContribution(id, binding, Control::MotorControlMode::Voltage, voltage, inputs);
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

    std::string SimDeviceDispatcher::SerializeDeviceState(const std::string& deviceName,
        const Control::SimOutputs& outputs) const
    {
        DeviceType type = DeviceType::Unknown;
        uint32_t id = 0;
        std::string bus = "rio";
        if (!ParseDeviceString(deviceName, type, id, bus))
        {
            return "";
        }

        nlohmann::json root;
        root["type"] = "SimDevice";
        root["device"] = deviceName;
        nlohmann::json data;

        if (type == DeviceType::TalonFX)
        {
            auto it = motorsByCanId.find(id);
            if (it == motorsByCanId.end())
            {
                return "";
            }

            const auto& binding = it->second;
            uint32_t slot = binding.motorSlot;
            double sign = binding.inverted ? -1.0 : 1.0;

            data["<supplyVoltage"] = outputs.batteryTerminalVoltage;
            data["<rawRotorPosition"] = WrapRotorPosition(sign * outputs.rotorPositionsRot[slot],
                binding.wrapRotorPeriodRot);
            data["<rotorVelocity"] = sign * outputs.rotorVelocitiesRps[slot];
            data["<rotorAcceleration"] = 0.0;
            data["<torqueCurrent"] = outputs.motorCurrents[slot];
            data["<supplyCurrent"] = outputs.motorSupplyCurrents[slot];
            data["<forwardLimit"] = outputs.forwardLimitTriggered[slot];
            data["<reverseLimit"] = outputs.reverseLimitTriggered[slot];
        }
        else if (type == DeviceType::CANcoder)
        {
            auto it = cancodersByCanId.find(id);
            if (it == cancodersByCanId.end())
            {
                return "";
            }

            uint32_t slot = it->second.cancoderSlot;
            const double sign = it->second.inverted ? -1.0 : 1.0;
            data["<supplyVoltage"] = outputs.batteryTerminalVoltage;
            data["<rawPosition"] = WrapCancoderPosition(sign * outputs.cancoderPositionsRot[slot] - it->second.offsetRot);
            data["<velocity"] = sign * outputs.cancoderVelocitiesRps[slot];
        }
        else if (type == DeviceType::Pigeon2)
        {
            constexpr double radToDeg = 180.0 / std::numbers::pi;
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
        else if (type == DeviceType::SparkMax)
        {
            auto it = motorsByCanId.find(id);
            if (it == motorsByCanId.end())
            {
                return "";
            }

            const auto& binding = it->second;
            uint32_t slot = binding.motorSlot;
            double sign = binding.inverted ? -1.0 : 1.0;

            data["<Bus Voltage"] = outputs.batteryTerminalVoltage;
            data["<Motor Current"] = outputs.motorCurrents[slot];
            data["<Position"] = sign * outputs.rotorPositionsRot[slot];
            data["<Velocity"] = sign * outputs.rotorVelocitiesRps[slot] * 60.0; // RPS -> RPM
        }
        else if (type == DeviceType::NavX)
        {
            constexpr double radToDeg = 180.0 / std::numbers::pi;
            data["<yaw"] = -outputs.gyroYaw * radToDeg; // navX CW+ = -yaw_NWU
            data["<pitch"] = outputs.gyroPitch * radToDeg;
            data["<roll"] = outputs.gyroRoll * radToDeg;
            data["<LinearWorldAccelX"] = outputs.accelSpecificForceMetersPerSec2.x;
            data["<LinearWorldAccelY"] = outputs.accelSpecificForceMetersPerSec2.y;
            data["<LinearWorldAccelZ"] = outputs.accelSpecificForceMetersPerSec2.z - 9.80665;
        }

        root["data"] = data;
        return root.dump();
    }

    std::vector<std::string> SimDeviceDispatcher::DispatchOutgoingFrames(const Control::SimOutputs& outputs)
    {
        std::vector<std::string> frames;
        frames.reserve(motorsByCanId.size() + cancodersByCanId.size() + imuBindings.size());

        // 1. Motor Controllers
        for (const auto& pair : motorsByCanId)
        {
            std::string deviceName;
            if (pair.second.type == DeviceType::SparkMax)
            {
                deviceName = "SPARK MAX [" + std::to_string(pair.first) + "]";
            }
            else
            {
                deviceName = "TalonFX[" + std::to_string(pair.first) + "]";
            }

            std::string jsonStr = SerializeDeviceState(deviceName, outputs);
            if (!jsonStr.empty())
            {
                frames.push_back(std::move(jsonStr));
            }
        }

        // 2. Standalone CANcoders
        for (const auto& pair : cancodersByCanId)
        {
            std::string deviceName = "CANcoder[" + std::to_string(pair.first) + "]";
            std::string jsonStr = SerializeDeviceState(deviceName, outputs);
            if (!jsonStr.empty())
            {
                frames.push_back(std::move(jsonStr));
            }
        }

        // 3. IMUs
        for (const auto& binding : imuBindings)
        {
            std::string deviceName;
            if (binding.type == DeviceType::NavX)
            {
                deviceName = "navX-Sensor[0]";
            }
            else
            {
                deviceName = "Pigeon2[" + std::to_string(binding.canId) + "]";
            }

            std::string jsonStr = SerializeDeviceState(deviceName, outputs);
            if (!jsonStr.empty())
            {
                frames.push_back(std::move(jsonStr));
            }
        }

        return frames;
    }

    std::vector<std::string> SimDeviceDispatcher::DispatchPhoenix6OutgoingFrames(const Control::SimOutputs& outputs) const
    {
        std::vector<std::string> frames;
        frames.reserve(motorsByCanId.size() + cancodersByCanId.size() + imuBindings.size());

        constexpr double radToDeg = 180.0 / std::numbers::pi;

        // 1. Talon FX (v6) Supply Voltage & Rotor Sensors (Swerve + Mechanisms)
        for (const auto& [canId, binding] : motorsByCanId)
        {
            if (binding.type != DeviceType::TalonFX || binding.motorSlot >= Control::MAX_MOTOR_SLOTS)
            {
                continue;
            }
            const double sign = binding.inverted ? -1.0 : 1.0;
            const double posRot = WrapRotorPosition(sign * outputs.rotorPositionsRot[binding.motorSlot],
                binding.wrapRotorPeriodRot);
            const double velRps = sign * outputs.rotorVelocitiesRps[binding.motorSlot];

            nlohmann::json motorSupplyMsg = {
                { "type", "CANMotor" },
                { "device", " Talon FX (v6)[" + std::to_string(canId) + "]" },
                { "data", {
                    { ">supplyVoltage", outputs.batteryTerminalVoltage },
                    { ">busVoltage", outputs.batteryTerminalVoltage },
                    { ">rawRotorPosition", posRot },
                    { ">rotorVelocity", velRps }
                } }
            };
            frames.push_back(motorSupplyMsg.dump());
            // Drive and mechanism motors (slots 4+): Phoenix sim current
            // limiting reads rotor velocity only from the Rotor Sensor
            // subdevice >velocity input; without it Phoenix assumes ~0
            // velocity and caps voltage at current-limit x resistance
            // (~1.5 V on drive, even less on 30 A mechanism motors).
            // Send velocity ONLY: position keys here would double-count
            // against CANMotor >rawRotorPosition and run feedback away.
            // Steer motors (slots 0-3) are excluded: their fused CANcoder
            // loop already works and steer velocity frames caused runaway
            // in harness testing.
            if (binding.motorSlot >= 4)
            {
                nlohmann::json rotorVelMsg = {
                    { "type", "CANEncoder" },
                    { "device", "Talon FX (v6)[" + std::to_string(canId) + "]/Rotor Sensor" },
                    { "data", { { ">velocity", velRps } } }
                };
                frames.push_back(rotorVelMsg.dump());
            }
        }

        // 2. CANcoder (v6) Absolute Encoders
        for (const auto& [canId, binding] : cancodersByCanId)
        {
            if (binding.cancoderSlot >= Control::MAX_CANCODER_SLOTS)
            {
                continue;
            }
            const double sign = binding.inverted ? -1.0 : 1.0;
            const double posRot = WrapCancoderPosition(sign * outputs.cancoderPositionsRot[binding.cancoderSlot] - binding.offsetRot);
            const double velRps = sign * outputs.cancoderVelocitiesRps[binding.cancoderSlot];
            nlohmann::json msg = {
                { "type", "CANEncoder" },
                { "device", "CANcoder (v6)[" + std::to_string(canId) + "]" },
                { "data", {
                    { ">rawPositionInput", posRot },
                    { ">position", posRot },
                    { ">rawPosition", posRot },
                    { ">velocity", velRps }
                } }
            };
            frames.push_back(msg.dump());
        }

        // 3. Pigeon 2 (v6) IMU
        for (const auto& binding : imuBindings)
        {
            if (binding.type != DeviceType::Pigeon2)
            {
                continue;
            }
            const double yawDeg = outputs.gyroYaw * radToDeg;
            const double pitchDeg = outputs.gyroPitch * radToDeg;
            const double rollDeg = outputs.gyroRoll * radToDeg;
            const double yawRateDegS = outputs.gyroYawRate * radToDeg;
            nlohmann::json msg = {
                { "type", "CANGyro" },
                { "device", "Pigeon 2 (v6)[" + std::to_string(binding.canId) + "]" },
                { "data", {
                    { ">rawYawInput", yawDeg },
                    { ">yaw", yawDeg },
                    { ">rawYaw", yawDeg },
                    { ">pitch", pitchDeg },
                    { ">roll", rollDeg },
                    { ">angularVelZ", yawRateDegS },
                    { ">angularVelocityZ", yawRateDegS }
                } }
            };
            frames.push_back(msg.dump());
        }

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