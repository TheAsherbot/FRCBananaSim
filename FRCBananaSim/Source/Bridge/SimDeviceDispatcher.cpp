/**
 * @file SimDeviceDispatcher.cpp
 * @brief Canonical-frame dispatch for both transports: WebSocket JSON
 *        and shared memory decode into the same canonical command
 *        frames and encode from the same canonical feedback set.
 */

#include "Bridge/SimDeviceDispatcher.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <numbers>
#include <utility>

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
        // Exact sidecar vendor names and exact registration tokens only.
        // Anything else (e.g. CTRE_TalonSRX) is unknown and fails closed
        // instead of silently becoming a TalonFX.
        std::optional<DeviceType> VendorType(const std::string& vendor)
        {
            if (vendor == "CTRE_TalonFX" || vendor == "talonfx") return DeviceType::TalonFX;
            if (vendor == "REV_SparkMax" || vendor == "sparkmax") return DeviceType::SparkMax;
            if (vendor == "REV_SparkFlex" || vendor == "sparkflex") return DeviceType::SparkFlex;
            return std::nullopt;
        }
        bool IsSpark(DeviceType type)
        {
            return type == DeviceType::SparkMax || type == DeviceType::SparkFlex;
        }
        CanonicalDeviceKind ToCanonicalKind(DeviceType type)
        {
            switch (type)
            {
                case DeviceType::TalonFX: return CanonicalDeviceKind::TalonFX;
                case DeviceType::CANcoder: return CanonicalDeviceKind::CANcoder;
                case DeviceType::Pigeon2: return CanonicalDeviceKind::Pigeon2;
                case DeviceType::SparkMax: return CanonicalDeviceKind::SparkMax;
                case DeviceType::NavX: return CanonicalDeviceKind::NavX;
                case DeviceType::SparkFlex: return CanonicalDeviceKind::SparkFlex;
                default: return CanonicalDeviceKind::Unknown;
            }
        }
        std::optional<DeviceType> FromCanonicalKind(CanonicalDeviceKind kind)
        {
            switch (kind)
            {
                case CanonicalDeviceKind::TalonFX: return DeviceType::TalonFX;
                case CanonicalDeviceKind::CANcoder: return DeviceType::CANcoder;
                case CanonicalDeviceKind::Pigeon2: return DeviceType::Pigeon2;
                case CanonicalDeviceKind::SparkMax: return DeviceType::SparkMax;
                case CanonicalDeviceKind::NavX: return DeviceType::NavX;
                case CanonicalDeviceKind::SparkFlex: return DeviceType::SparkFlex;
                default: return std::nullopt;
            }
        }
        Shared::DeviceKind ToSharedKind(CanonicalDeviceKind kind)
        {
            switch (kind)
            {
                case CanonicalDeviceKind::TalonFX: return Shared::DeviceKind::TalonFX;
                case CanonicalDeviceKind::CANcoder: return Shared::DeviceKind::CANcoder;
                case CanonicalDeviceKind::Pigeon2: return Shared::DeviceKind::Pigeon2;
                case CanonicalDeviceKind::SparkMax: return Shared::DeviceKind::SparkMax;
                case CanonicalDeviceKind::NavX: return Shared::DeviceKind::NavX;
                case CanonicalDeviceKind::DutyCycleEncoder: return Shared::DeviceKind::DutyCycleEncoder;
                case CanonicalDeviceKind::SparkFlex: return Shared::DeviceKind::SparkFlex;
                case CanonicalDeviceKind::Pwm: return Shared::DeviceKind::Pwm;
                default: return Shared::DeviceKind::Unknown;
            }
        }
        int MotorTypeBucket(DeviceType type)
        {
            if (type == DeviceType::TalonFX) return 0;
            if (type == DeviceType::SparkMax) return 1;
            if (type == DeviceType::SparkFlex) return 2;
            return -1;
        }
        std::string_view TrimAsciiWhitespace(std::string_view sv)
        {
            while (!sv.empty() && (sv.front() == ' ' || sv.front() == '\t' || sv.front() == '\r' || sv.front() == '\n'))
                sv.remove_prefix(1);
            while (!sv.empty() && (sv.back() == ' ' || sv.back() == '\t' || sv.back() == '\r' || sv.back() == '\n'))
                sv.remove_suffix(1);
            return sv;
        }
    }

    SimDeviceDispatcher::SimDeviceDispatcher()
    {
        for (auto& arr : fastMotorIndexByTypeId_)
            arr.fill(-2);
    }
    SimDeviceDispatcher::~SimDeviceDispatcher() = default;

    void SimDeviceDispatcher::NoteErrorLocked(
        uint64_t DispatcherDiagnostics::*counter, std::string message) const
    {
        ++(diagnostics_.*counter);
        if (diagnostics_.lastError != message)
            diagnostics_.lastError = std::move(message);
    }

    // --- Transport ownership ------------------------------------------

    bool SimDeviceDispatcher::ClaimTransportLocked(Transport transport)
    {
        if (transport == Transport::None)
        {
            if (activeTransport_ != Transport::None)
                ResetSessionStateLocked();
            activeTransport_ = Transport::None;
            return true;
        }
        if (transport == Transport::SharedMemory)
        {
            // Precision path preempts WebSocket whenever its client is live.
            if (activeTransport_ != Transport::SharedMemory)
                ResetSessionStateLocked();
            activeTransport_ = Transport::SharedMemory;
            lastSharedActivity_ = std::chrono::steady_clock::now();
            return true;
        }
        // WebSocket: claim only from None/WebSocket, or after the
        // shared-memory lease expires with no shared activity.
        if (activeTransport_ == Transport::SharedMemory &&
            std::chrono::steady_clock::now() - lastSharedActivity_ < kSharedLeaseTimeout)
        {
            NoteErrorLocked(&DispatcherDiagnostics::transportRejected,
                "WebSocket route/publish/reset rejected while shared memory owns the dispatcher");
            return false;
        }
        if (activeTransport_ != Transport::WebSocket)
            ResetSessionStateLocked();
        activeTransport_ = Transport::WebSocket;
        return true;
    }

    bool SimDeviceDispatcher::SetActiveTransport(Transport transport)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return ClaimTransportLocked(transport);
    }

    Transport SimDeviceDispatcher::ActiveTransport() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return activeTransport_;
    }

    void SimDeviceDispatcher::ResetSessionStateFor(Transport transport)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (activeTransport_ != Transport::None && activeTransport_ != transport)
        {
            NoteErrorLocked(&DispatcherDiagnostics::transportRejected,
                "Session reset rejected from non-owning transport");
            return;
        }
        ResetSessionStateLocked();
    }

    void SimDeviceDispatcher::ResetSessionStateLocked()
    {
        std::fill(motorContributions_.begin(), motorContributions_.end(),
            MotorCommandContribution{});
        ++sessionEpoch_;
    }

    uint64_t SimDeviceDispatcher::SessionEpoch() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return sessionEpoch_;
    }

    void SimDeviceDispatcher::ResetSessionState()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ResetSessionStateLocked();
    }

    DispatcherDiagnostics SimDeviceDispatcher::GetDiagnostics() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return diagnostics_;
    }

    // --- Configuration --------------------------------------------------

    bool SimDeviceDispatcher::ConfigureFromSlotMap(const Robot::DeviceSlotMap& map)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        std::unordered_map<std::string, MotorBinding> motors;
        std::unordered_map<std::string, CANcoderBinding> cancoders;
        std::vector<IMUBinding> imus;

        auto fail = [&](uint64_t DispatcherDiagnostics::*counter, const std::string& message) {
            motorsByKey.clear();
            motorContributions_.clear();
            cancodersByKey.clear();
            imuBindings.clear();
            RebuildSortedBindingsLocked(false);
            NoteErrorLocked(counter, message);
            return false;
        };

        for (const auto& a : map.Controllers())
        {
            const auto type = VendorType(a.vendor);
            if (!type)
                return fail(&DispatcherDiagnostics::unknownVendor,
                    "Unknown motor vendor '" + a.vendor + "' for CAN id " +
                    std::to_string(a.canId) + "; refusing to guess a device type");
            if (a.slot >= Control::MAX_MOTOR_SLOTS)
                return fail(&DispatcherDiagnostics::duplicateBinding,
                    "Motor slot out of range for CAN id " + std::to_string(a.canId));
            MotorBinding binding;
            binding.canId = a.canId;
            binding.motorSlot = a.slot;
            binding.type = *type;
            binding.canBus = a.canBus;
            binding.frame.inverted = a.inverted;
            binding.isFollower = a.isFollower;
            binding.leaderCanId = a.leaderCanId;
            binding.statorCurrentLimitA = a.statorCurrentLimitA;
            binding.supplyCurrentLimitA = a.supplyCurrentLimitA;
            const std::string key = DeviceKey(a.canBus, binding.type, a.canId);
            if (!motors.emplace(key, binding).second)
                return fail(&DispatcherDiagnostics::duplicateBinding,
                    "Duplicate motor binding " + key);
        }
        for (const auto& [key, binding] : motors)
        {
            if (!binding.isFollower) continue;
            bool leaderFound = false;
            for (const auto& [leaderKey, leader] : motors)
            {
                if (leader.canId == binding.leaderCanId &&
                    LowerStr(leader.canBus) == LowerStr(binding.canBus) &&
                    leaderKey != key)
                    leaderFound = true;
            }
            if (!leaderFound)
                return fail(&DispatcherDiagnostics::followerLeaderMissing,
                    "Follower CAN id " + std::to_string(binding.canId) +
                    " references missing leader CAN id " +
                    std::to_string(binding.leaderCanId) + " on bus '" + binding.canBus + "'");
        }
        for (const auto& a : map.Cancoders())
        {
            if (a.slot >= Control::MAX_CANCODER_SLOTS)
                return fail(&DispatcherDiagnostics::duplicateBinding,
                    "CANcoder slot out of range for CAN id " + std::to_string(a.canId));
            CANcoderBinding binding;
            binding.canId = a.canId;
            binding.cancoderSlot = a.slot;
            binding.canBus = a.canBus;
            binding.frame.inverted = a.inverted;
            binding.frame.offsetRot = a.offsetRot;
            const std::string key = DeviceKey(a.canBus, DeviceType::CANcoder, a.canId);
            if (!cancoders.emplace(key, binding).second)
                return fail(&DispatcherDiagnostics::duplicateBinding,
                    "Duplicate CANcoder binding " + key);
        }
        for (const auto& a : map.Imus())
        {
            IMUBinding binding;
            binding.canId = a.canId;
            binding.canBus = a.canBus;
            binding.type = a.isNavX ? DeviceType::NavX : DeviceType::Pigeon2;
            for (const auto& existing : imus)
            {
                if (existing.type == binding.type && existing.canId == binding.canId &&
                    LowerStr(existing.canBus) == LowerStr(binding.canBus))
                    return fail(&DispatcherDiagnostics::duplicateBinding,
                        "Duplicate IMU binding for CAN id " + std::to_string(a.canId));
            }
            imus.push_back(binding);
        }

        motorsByKey = std::move(motors);
        cancodersByKey = std::move(cancoders);
        imuBindings = std::move(imus);
        motorContributions_.clear();
        RebuildSortedBindingsLocked(false);
        return true;
    }

    void SimDeviceDispatcher::RebuildSortedBindingsLocked(bool preserveContributions)
    {
        std::unordered_map<const std::string*, MotorCommandContribution> savedContribs;
        if (preserveContributions)
        {
            savedContribs.reserve(indexedMotors_.size());
            for (size_t i = 0; i < indexedMotors_.size() && i < motorContributions_.size(); ++i)
            {
                if (motorContributions_[i].hasCommand)
                    savedContribs.emplace(indexedMotors_[i].key, motorContributions_[i]);
            }
        }

        indexedMotors_.clear();
        indexedMotors_.reserve(motorsByKey.size());
        sortedMotors_.clear();
        sortedMotors_.reserve(motorsByKey.size());
        for (const auto& [key, binding] : motorsByKey)
            indexedMotors_.push_back(IndexedMotor{ &key, &binding });
        std::sort(indexedMotors_.begin(), indexedMotors_.end(),
            [](const IndexedMotor& a, const IndexedMotor& b) {
                if (a.binding->canBus != b.binding->canBus) return a.binding->canBus < b.binding->canBus;
                if (a.binding->type != b.binding->type) return a.binding->type < b.binding->type;
                return a.binding->canId < b.binding->canId;
            });
        for (const auto& im : indexedMotors_)
            sortedMotors_.push_back(im.binding);

        motorContributions_.assign(indexedMotors_.size(), MotorCommandContribution{});
        presentMotorScratch_.assign(indexedMotors_.size(), 0);
        if (preserveContributions && !savedContribs.empty())
        {
            for (size_t i = 0; i < indexedMotors_.size(); ++i)
            {
                auto it = savedContribs.find(indexedMotors_[i].key);
                if (it != savedContribs.end())
                    motorContributions_[i] = it->second;
            }
        }

        for (auto& vec : slotMotorIndices_)
            vec.clear();
        slotStatorLimitA_.fill(0.0);
        slotSupplyLimitA_.fill(0.0);
        activeLimitSlots_.clear();
        std::array<bool, Control::MAX_MOTOR_SLOTS> slotHasLimit{};
        for (auto& arr : fastMotorIndexByTypeId_)
            arr.fill(-2);
        overflowMotorIndexByTypeId_.clear();
        motorIndexByKey_.clear();
        motorIndexByKey_.reserve(indexedMotors_.size());

        for (uint32_t idx = 0; idx < static_cast<uint32_t>(indexedMotors_.size()); ++idx)
        {
            const MotorBinding& b = *indexedMotors_[idx].binding;
            motorIndexByKey_.emplace(*indexedMotors_[idx].key, idx);
            if (b.motorSlot < Control::MAX_MOTOR_SLOTS)
            {
                slotMotorIndices_[b.motorSlot].push_back(idx);
                slotStatorLimitA_[b.motorSlot] += b.statorCurrentLimitA;
                slotSupplyLimitA_[b.motorSlot] += b.supplyCurrentLimitA;
                slotHasLimit[b.motorSlot] = true;
            }
            const int bucket = MotorTypeBucket(b.type);
            if (bucket >= 0)
            {
                if (b.canId < kFastCanIdLimit)
                {
                    int32_t& entry = fastMotorIndexByTypeId_[static_cast<size_t>(bucket)][b.canId];
                    entry = (entry == -2) ? static_cast<int32_t>(idx) : -1;
                }
                else
                {
                    const uint64_t k = (static_cast<uint64_t>(bucket) << 32) | b.canId;
                    auto [it, inserted] = overflowMotorIndexByTypeId_.emplace(k, static_cast<int32_t>(idx));
                    if (!inserted)
                        it->second = -1;
                }
            }
        }
        for (uint32_t slot = 0; slot < Control::MAX_MOTOR_SLOTS; ++slot)
        {
            if (slotHasLimit[slot])
                activeLimitSlots_.push_back(slot);
        }

        sortedCancoders_.clear();
        sortedCancoders_.reserve(cancodersByKey.size());
        for (const auto& [key, binding] : cancodersByKey)
            sortedCancoders_.push_back(&binding);
        std::sort(sortedCancoders_.begin(), sortedCancoders_.end(),
            [](const CANcoderBinding* a, const CANcoderBinding* b) {
                if (a->canBus != b->canBus) return a->canBus < b->canBus;
                return a->canId < b->canId;
            });

        sortedImus_.clear();
        sortedImus_.reserve(imuBindings.size());
        for (const auto& binding : imuBindings)
            sortedImus_.push_back(&binding);
        std::sort(sortedImus_.begin(), sortedImus_.end(),
            [](const IMUBinding* a, const IMUBinding* b) {
                if (a->canBus != b->canBus) return a->canBus < b->canBus;
                if (a->type != b->type) return a->type < b->type;
                return a->canId < b->canId;
            });
    }

    void SimDeviceDispatcher::SeedInputLimitsLocked(Control::SimInputs& inputs) const
    {
        for (uint32_t slot : activeLimitSlots_)
        {
            inputs.motorCommands[slot].statorCurrentLimit = slotStatorLimitA_[slot];
            inputs.motorCommands[slot].supplyCurrentLimit = slotSupplyLimitA_[slot];
        }
    }

    void SimDeviceDispatcher::SeedInputLimits(Control::SimInputs& inputs) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        SeedInputLimitsLocked(inputs);
    }

    bool SimDeviceDispatcher::RegisterMotor(uint32_t canId, uint32_t motorSlot,
        const std::string& type, const std::string& bus, bool inverted)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto deviceType = VendorType(type);
        if (!deviceType)
        {
            NoteErrorLocked(&DispatcherDiagnostics::unknownVendor,
                "Unknown motor type token '" + type + "'");
            return false;
        }
        if (motorSlot >= Control::MAX_MOTOR_SLOTS)
        {
            NoteErrorLocked(&DispatcherDiagnostics::duplicateBinding,
                "Motor slot out of range for CAN id " + std::to_string(canId));
            return false;
        }
        MotorBinding binding;
        binding.canId = canId;
        binding.motorSlot = motorSlot;
        binding.canBus = bus;
        binding.frame.inverted = inverted;
        binding.type = *deviceType;
        const std::string key = DeviceKey(bus, binding.type, canId);
        if (!motorsByKey.emplace(key, binding).second)
        {
            NoteErrorLocked(&DispatcherDiagnostics::duplicateBinding,
                "Duplicate motor binding " + key);
            return false;
        }
        RebuildSortedBindingsLocked(true);
        return true;
    }

    bool SimDeviceDispatcher::RegisterFollower(uint32_t followerCanId, uint32_t leaderCanId,
        bool inverted)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const MotorBinding* leader = nullptr;
        for (const auto& [key, binding] : motorsByKey)
        {
            if (binding.canId != leaderCanId) continue;
            if (leader)
            {
                NoteErrorLocked(&DispatcherDiagnostics::ambiguousDevice,
                    "Follower leader CAN id " + std::to_string(leaderCanId) +
                    " is ambiguous across buses/types");
                return false;
            }
            leader = &binding;
        }
        if (!leader)
        {
            NoteErrorLocked(&DispatcherDiagnostics::followerLeaderMissing,
                "Follower CAN id " + std::to_string(followerCanId) +
                " references missing leader CAN id " + std::to_string(leaderCanId));
            return false;
        }
        MotorBinding binding;
        binding.canId = followerCanId;
        binding.motorSlot = leader->motorSlot;
        binding.type = leader->type;
        binding.canBus = leader->canBus;
        binding.frame.inverted = inverted;
        binding.isFollower = true;
        binding.leaderCanId = leaderCanId;
        binding.statorCurrentLimitA = leader->statorCurrentLimitA;
        binding.supplyCurrentLimitA = leader->supplyCurrentLimitA;
        const std::string key = DeviceKey(binding.canBus, binding.type, followerCanId);
        if (!motorsByKey.emplace(key, binding).second)
        {
            NoteErrorLocked(&DispatcherDiagnostics::duplicateBinding,
                "Duplicate motor binding " + key);
            return false;
        }
        RebuildSortedBindingsLocked(true);
        return true;
    }

    std::optional<MotorBinding> SimDeviceDispatcher::FindMotorBinding(uint32_t canId) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const MotorBinding* found = nullptr;
        for (const auto& [key, binding] : motorsByKey)
        {
            if (binding.canId != canId) continue;
            if (found) return std::nullopt; // ambiguous across buses/types
            found = &binding;
        }
        if (!found) return std::nullopt;
        return *found;
    }

    bool SimDeviceDispatcher::RegisterCANcoder(uint32_t canId, uint32_t cancoderSlot,
        const std::string& bus, bool inverted, double offsetRot)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (cancoderSlot >= Control::MAX_CANCODER_SLOTS)
        {
            NoteErrorLocked(&DispatcherDiagnostics::duplicateBinding,
                "CANcoder slot out of range for CAN id " + std::to_string(canId));
            return false;
        }
        CANcoderBinding binding;
        binding.canId = canId;
        binding.cancoderSlot = cancoderSlot;
        binding.canBus = bus;
        binding.frame.inverted = inverted;
        binding.frame.offsetRot = offsetRot;
        const std::string key = DeviceKey(bus, DeviceType::CANcoder, canId);
        if (!cancodersByKey.emplace(key, binding).second)
        {
            NoteErrorLocked(&DispatcherDiagnostics::duplicateBinding,
                "Duplicate CANcoder binding " + key);
            return false;
        }
        RebuildSortedBindingsLocked(true);
        return true;
    }

    bool SimDeviceDispatcher::RegisterIMU(uint32_t canId, const std::string& type,
        const std::string& bus)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        IMUBinding binding;
        binding.canId = canId;
        binding.canBus = bus;
        if (type == "pigeon2") binding.type = DeviceType::Pigeon2;
        else if (type == "navx") binding.type = DeviceType::NavX;
        else
        {
            NoteErrorLocked(&DispatcherDiagnostics::unknownVendor,
                "Unknown IMU type token '" + type + "'");
            return false;
        }
        for (const auto& existing : imuBindings)
        {
            if (existing.type == binding.type && existing.canId == binding.canId &&
                LowerStr(existing.canBus) == LowerStr(binding.canBus))
            {
                NoteErrorLocked(&DispatcherDiagnostics::duplicateBinding,
                    "Duplicate IMU binding for CAN id " + std::to_string(canId));
                return false;
            }
        }
        imuBindings.push_back(binding);
        RebuildSortedBindingsLocked(true);
        return true;
    }

    // --- Device-name parsing ---------------------------------------------

    bool SimDeviceDispatcher::ParseDeviceString(std::string_view deviceName, DeviceType& outType,
        uint32_t& outId, std::string& outBus)
    {
        outType = DeviceType::Unknown;
        outId = 0;
        outBus.clear(); // HALSim device names carry no bus identity.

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
        else if (prefix == "SPARK MAX " && suffix.empty())
            type = DeviceType::SparkMax;
        else if (prefix == "SPARK Flex " && suffix.empty())
            type = DeviceType::SparkFlex;
        else if (prefix == "navX-Sensor" && suffix.empty())
            type = DeviceType::NavX; // bracket id honored end to end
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
        if (category == "SimDevice:" && !IsSpark(type) && type != DeviceType::NavX)
            return false;

        outType = type;
        outId = id;
        return true;
    }

    // --- Canonical command application ------------------------------------

    void SimDeviceDispatcher::RecomputeSlotLocked(uint32_t slot,
        Control::SimInputs& inputs, bool seedLimits)
    {
        if (slot >= Control::MAX_MOTOR_SLOTS)
            return;

        // Combine all active controllers (leader + followers) assigned to
        // this slot without unbounded accumulation across repeated frames
        // from the same CAN ID.
        double sumDemand = 0.0;
        int activeCount = 0;
        Control::MotorControlMode resolvedMode = Control::MotorControlMode::Voltage;
        bool hasLeaderMode = false;

        for (uint32_t idx : slotMotorIndices_[slot])
        {
            const auto& contrib = motorContributions_[idx];
            if (!contrib.hasCommand)
                continue;
            const MotorBinding& b = *indexedMotors_[idx].binding;
            sumDemand += contrib.signedDemand;
            ++activeCount;
            if (!b.isFollower && !hasLeaderMode)
            {
                resolvedMode = contrib.mode;
                hasLeaderMode = true;
            }
        }

        if (activeCount == 0)
        {
            // No retained contribution: the slot demand is stale by
            // definition and must not survive in caller-held inputs.
            inputs.motorCommands[slot].mode = Control::MotorControlMode::Disabled;
            inputs.motorCommands[slot].demand = 0.0;
            return;
        }
        double combinedDemand = sumDemand / static_cast<double>(activeCount);
        if (resolvedMode == Control::MotorControlMode::Voltage)
            combinedDemand = std::clamp(combinedDemand, -12.0, 12.0);
        inputs.motorCommands[slot].mode = resolvedMode;
        inputs.motorCommands[slot].demand = combinedDemand;
        if (seedLimits)
            SeedInputLimitsLocked(inputs);
    }

    int32_t SimDeviceDispatcher::ResolveMotorIndexLocked(DeviceType type, uint32_t canId,
        std::string_view bus, bool countErrors) const
    {
        const int bucket = MotorTypeBucket(type);
        if (bucket < 0)
        {
            if (countErrors)
                NoteErrorLocked(&DispatcherDiagnostics::unmatchedCommand,
                    "Motor command for non-motor kind");
            return -1;
        }

        // Exact (bus,type,id) when the wire carries a bus; otherwise a
        // unique (type,id) match. Ambiguous cross-bus duplicates
        // without bus identity fail closed.
        int32_t idx = -2;
        if (!bus.empty())
        {
            const std::string key = DeviceKey(std::string(bus), type, canId);
            auto it = motorIndexByKey_.find(key);
            if (it != motorIndexByKey_.end())
                idx = static_cast<int32_t>(it->second);
        }
        else if (canId < kFastCanIdLimit)
        {
            idx = fastMotorIndexByTypeId_[static_cast<size_t>(bucket)][canId];
        }
        else
        {
            const uint64_t k = (static_cast<uint64_t>(bucket) << 32) | canId;
            auto it = overflowMotorIndexByTypeId_.find(k);
            if (it != overflowMotorIndexByTypeId_.end())
                idx = it->second;
        }

        if (idx == -1)
        {
            if (countErrors)
                NoteErrorLocked(&DispatcherDiagnostics::ambiguousDevice,
                    "Motor CAN id " + std::to_string(canId) +
                    " exists on multiple buses and the wire form carries no bus");
            return -1;
        }
        if (idx < 0 || static_cast<size_t>(idx) >= indexedMotors_.size() ||
            indexedMotors_[idx].binding->motorSlot >= Control::MAX_MOTOR_SLOTS)
        {
            if (countErrors)
                NoteErrorLocked(&DispatcherDiagnostics::unmatchedCommand,
                    "No motor binding for CAN id " + std::to_string(canId));
            return -1;
        }
        return idx;
    }

    bool SimDeviceDispatcher::ApplyCanonicalMotorCommandLocked(
        const CanonicalMotorCommand& cmd, Control::SimInputs& inputs)
    {
        const auto type = FromCanonicalKind(cmd.kind);
        const int32_t idx = ResolveMotorIndexLocked(
            type ? *type : DeviceType::Unknown, cmd.id, cmd.bus, true);
        if (idx < 0)
            return false;
        const MotorBinding* binding = indexedMotors_[idx].binding;

        if (cmd.brakeValid)
        {
            inputs.motorCommands[binding->motorSlot].neutralMode = cmd.brake
                ? Control::NeutralMode::Brake
                : Control::NeutralMode::Coast;
        }
        if (cmd.hasVoltageDemand && std::isfinite(cmd.deviceVoltage))
        {
            const double signedDemand = std::clamp(
                binding->frame.CommandToPhysical(cmd.deviceVoltage), -12.0, 12.0);
            motorContributions_[idx] = MotorCommandContribution{
                true, Control::MotorControlMode::Voltage, signedDemand
            };
            RecomputeSlotLocked(binding->motorSlot, inputs, true);
        }
        return true;
    }

    bool SimDeviceDispatcher::ApplyCanonicalMotorCommand(
        const CanonicalMotorCommand& cmd, Control::SimInputs& inputs)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return ApplyCanonicalMotorCommandLocked(cmd, inputs);
    }

    bool SimDeviceDispatcher::DispatchIncomingFields(std::string_view frameType,
        std::string_view deviceName, const SimDeviceFrameFields& fields,
        Control::SimInputs& inputs)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!ClaimTransportLocked(Transport::WebSocket))
            return false;

        // Exact HALSim frame types only: Talon commands arrive as
        // CANMotor, Spark commands as SimDevice.
        if (frameType != "CANMotor" && frameType != "SimDevice")
            return false;
        // The Rotor Sensor subdevice carries feedback, not commands.
        if (deviceName.ends_with("/Rotor Sensor"))
            return false;

        DeviceType type = DeviceType::Unknown;
        uint32_t id = 0;
        std::string bus;
        if (!ParseDeviceString(deviceName, type, id, bus))
            return false;
        if (type == DeviceType::TalonFX && frameType != "CANMotor")
            return false;
        if (IsSpark(type) && frameType != "SimDevice")
            return false;
        if (type != DeviceType::TalonFX && !IsSpark(type))
            return false;

        // Exact HALSim keys including direction prefix: '<' values are
        // robot-code outputs, '>' values are inputs to robot code.
        // Phoenix publishes dutyCycle/percentOutput, motorVoltage,
        // torqueCurrent, and supplyCurrent together as derived outputs;
        // none identifies the control request. The simulation contract
        // is "<motorVoltage" (applied terminal voltage), including for
        // TorqueCurrentFOC. A partial frame without it carries no new
        // command and retains the previous contribution.
        CanonicalMotorCommand cmd;
        cmd.kind = ToCanonicalKind(type);
        cmd.id = id;
        cmd.bus = bus;
        const std::string_view voltageKey =
            type == DeviceType::TalonFX ? "<motorVoltage" : "<Applied Output";
        const std::string_view brakeKey =
            type == DeviceType::TalonFX ? "<brakeMode" : "<Brake Mode";
        for (const auto& [rawKey, numVal] : fields.numbers)
        {
            if (rawKey == voltageKey && !cmd.hasVoltageDemand && std::isfinite(numVal))
            {
                cmd.hasVoltageDemand = true;
                cmd.deviceVoltage = type == DeviceType::TalonFX
                    ? numVal
                    : std::clamp(numVal, -1.0, 1.0) * 12.0;
            }
        }
        for (const auto& [rawKey, bVal] : fields.booleans)
        {
            if (rawKey == brakeKey)
            {
                cmd.brakeValid = true;
                cmd.brake = bVal;
            }
        }

        if (type == DeviceType::TalonFX)
        {
            // A recognized Talon frame containing only derived outputs
            // is still handled; it simply does not replace the command.
            // Binding resolution still runs so unmatched/ambiguous
            // devices are counted instead of silently accepted.
            return ApplyCanonicalMotorCommandLocked(cmd, inputs);
        }
        if (!cmd.hasVoltageDemand && !cmd.brakeValid)
            return false;
        return ApplyCanonicalMotorCommandLocked(cmd, inputs);
    }

    // --- Canonical feedback ------------------------------------------------

    CanonicalFeedbackSet SimDeviceDispatcher::BuildCanonicalFeedbackLocked(
        const Control::SimOutputs& outputs) const
    {
        CanonicalFeedbackSet set;
        set.batteryVoltage = outputs.batteryTerminalVoltage;
        constexpr double radToDeg = 180.0 / std::numbers::pi;

        set.motors.reserve(sortedMotors_.size());
        for (const MotorBinding* binding : sortedMotors_)
        {
            if (binding->motorSlot >= Control::MAX_MOTOR_SLOTS) continue;
            const MotorFeedback fb = binding->frame.Feedback(outputs, binding->motorSlot);
            CanonicalMotorFeedback entry;
            entry.kind = ToCanonicalKind(binding->type);
            entry.id = binding->canId;
            entry.bus = binding->canBus;
            entry.supplyVoltage = outputs.batteryTerminalVoltage;
            entry.rotorPositionRot = fb.rotorPositionRot;
            entry.rotorVelocityRps = fb.rotorVelocityRps;
            entry.currentA = fb.torqueCurrentA;
            entry.forwardLimit = fb.forwardLimit;
            entry.reverseLimit = fb.reverseLimit;
            set.motors.push_back(std::move(entry));
        }

        set.cancoders.reserve(sortedCancoders_.size());
        for (const CANcoderBinding* binding : sortedCancoders_)
        {
            if (binding->cancoderSlot >= Control::MAX_CANCODER_SLOTS) continue;
            CanonicalCancoderFeedback entry;
            entry.id = binding->canId;
            entry.bus = binding->canBus;
            entry.supplyVoltage = outputs.batteryTerminalVoltage;
            entry.rawPositionRot = binding->frame.PositionRot(
                outputs.cancoderPositionsRot[binding->cancoderSlot]);
            entry.velocityRps = binding->frame.VelocityRps(
                outputs.cancoderVelocitiesRps[binding->cancoderSlot]);
            set.cancoders.push_back(std::move(entry));
        }

        set.imus.reserve(sortedImus_.size());
        for (const IMUBinding* binding : sortedImus_)
        {
            CanonicalImuFeedback entry;
            entry.kind = ToCanonicalKind(binding->type);
            entry.id = binding->canId;
            entry.bus = binding->canBus;
            entry.supplyVoltage = outputs.batteryTerminalVoltage;
            entry.yawDeg = outputs.gyroYaw * radToDeg;
            entry.pitchDeg = outputs.gyroPitch * radToDeg;
            entry.rollDeg = outputs.gyroRoll * radToDeg;
            entry.yawRateDegS = outputs.gyroYawRate * radToDeg;
            entry.accelXG = outputs.accelSpecificForceMetersPerSec2.x / 9.80665;
            entry.accelYG = outputs.accelSpecificForceMetersPerSec2.y / 9.80665;
            entry.accelZG = (outputs.accelSpecificForceMetersPerSec2.z - 9.80665) / 9.80665;
            entry.connected = true;
            set.imus.push_back(std::move(entry));
        }

        set.dutyCycleEncoders.reserve(Control::MAX_DUTY_CYCLE_ENCODERS);
        for (uint32_t channel = 0; channel < Control::MAX_DUTY_CYCLE_ENCODERS; ++channel)
        {
            CanonicalDutyCycleFeedback entry;
            entry.channel = channel;
            entry.positionRot = outputs.dutyCyclePositionsRot[channel];
            entry.connected = true;
            set.dutyCycleEncoders.push_back(entry);
        }
        return set;
    }

    CanonicalFeedbackSet SimDeviceDispatcher::BuildCanonicalFeedback(
        const Control::SimOutputs& outputs) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return BuildCanonicalFeedbackLocked(outputs);
    }

    namespace
    {
        std::string MotorDeviceName(const CanonicalMotorFeedback& entry, bool rotorSensor)
        {
            if (entry.kind == CanonicalDeviceKind::TalonFX)
            {
                return rotorSensor
                    ? "Talon FX (v6)[" + std::to_string(entry.id) + "]/Rotor Sensor"
                    : " Talon FX (v6)[" + std::to_string(entry.id) + "]";
            }
            const char* prefix = entry.kind == CanonicalDeviceKind::SparkFlex
                ? "SPARK Flex [" : "SPARK MAX [";
            return prefix + std::to_string(entry.id) + "]";
        }

        std::string MotorFrameJson(const CanonicalMotorFeedback& entry,
            bool rotorSensor, const std::string& deviceName)
        {
            nlohmann::json root;
            root["device"] = deviceName;
            nlohmann::json data;
            if (entry.kind == CanonicalDeviceKind::TalonFX && rotorSensor)
            {
                // Phoenix's TalonFX SimDevice takes raw rotor position
                // and velocity on the Rotor Sensor subdevice, not on
                // CANMotor. Every Talon gets both, like the real
                // integrated sensor. Robot code must SetMotorType for
                // non-X60 motors in sim: Phoenix defaults to Kraken X60
                // and its current limiter otherwise accelerates instead
                // of braking.
                root["type"] = "CANEncoder";
                data[">rawPositionInput"] = entry.rotorPositionRot;
                data[">velocity"] = entry.rotorVelocityRps;
            }
            else if (entry.kind == CanonicalDeviceKind::TalonFX)
            {
                root["type"] = "CANMotor";
                data[">supplyVoltage"] = entry.supplyVoltage;
                data[">forwardLimit"] = entry.forwardLimit;
                data[">reverseLimit"] = entry.reverseLimit;
            }
            else
            {
                // REV SimDevice feedback values are inputs to robot
                // code, so they carry the ">" prefix.
                root["type"] = "SimDevice";
                data[">Bus Voltage"] = entry.supplyVoltage;
                data[">Motor Current"] = entry.currentA;
                data[">Position"] = entry.rotorPositionRot;
                data[">Velocity"] = entry.rotorVelocityRps * 60.0; // RPS -> RPM
                data[">Forward Limit Switch"] = entry.forwardLimit;
                data[">Reverse Limit Switch"] = entry.reverseLimit;
            }
            root["data"] = data;
            return root.dump();
        }

        std::string CancoderFrameJson(const CanonicalCancoderFeedback& entry,
            const std::string& deviceName)
        {
            nlohmann::json root;
            root["type"] = "CANEncoder";
            root["device"] = deviceName;
            root["data"] = {
                { ">supplyVoltage", entry.supplyVoltage },
                { ">rawPositionInput", entry.rawPositionRot },
                { ">velocity", entry.velocityRps }
            };
            return root.dump();
        }

        std::string ImuFrameJson(const CanonicalImuFeedback& entry,
            const std::string& deviceName)
        {
            nlohmann::json root;
            root["device"] = deviceName;
            nlohmann::json data;
            if (entry.kind == CanonicalDeviceKind::Pigeon2)
            {
                root["type"] = "CANGyro";
                data[">supplyVoltage"] = entry.supplyVoltage;
                data[">rawYawInput"] = entry.yawDeg;
                data[">pitch"] = entry.pitchDeg;
                data[">roll"] = entry.rollDeg;
                data[">angularVelZ"] = entry.yawRateDegS;
            }
            else
            {
                // navX SimDevice variables are capitalized inputs to
                // robot code; linear accel is in g, yaw/rate CW-positive.
                root["type"] = "SimDevice";
                data[">Connected"] = entry.connected;
                data[">Yaw"] = -entry.yawDeg;
                data[">Pitch"] = entry.pitchDeg;
                data[">Roll"] = entry.rollDeg;
                data[">Rate"] = -entry.yawRateDegS;
                data[">LinearWorldAccelX"] = entry.accelXG;
                data[">LinearWorldAccelY"] = entry.accelYG;
                data[">LinearWorldAccelZ"] = entry.accelZG;
            }
            root["data"] = data;
            return root.dump();
        }
    }

    std::string SimDeviceDispatcher::SerializeDeviceState(const std::string& deviceName,
        const Control::SimOutputs& outputs) const
    {
        DeviceType type = DeviceType::Unknown;
        uint32_t id = 0;
        std::string bus;
        if (!ParseDeviceString(deviceName, type, id, bus))
            return "";

        std::lock_guard<std::mutex> lock(mutex_);
        const CanonicalFeedbackSet set = BuildCanonicalFeedbackLocked(outputs);
        const CanonicalDeviceKind kind = ToCanonicalKind(type);
        const bool rotorSensor = deviceName.ends_with("/Rotor Sensor");

        if (type == DeviceType::TalonFX || IsSpark(type))
        {
            const CanonicalMotorFeedback* found = nullptr;
            for (const auto& entry : set.motors)
            {
                if (entry.kind != kind || entry.id != id) continue;
                if (found) return ""; // ambiguous across buses; name has no bus
                found = &entry;
            }
            if (!found) return "";
            return MotorFrameJson(*found, rotorSensor, deviceName);
        }
        if (type == DeviceType::CANcoder)
        {
            const CanonicalCancoderFeedback* found = nullptr;
            for (const auto& entry : set.cancoders)
            {
                if (entry.id != id) continue;
                if (found) return "";
                found = &entry;
            }
            if (!found) return "";
            return CancoderFrameJson(*found, deviceName);
        }
        if (type == DeviceType::Pigeon2 || type == DeviceType::NavX)
        {
            const CanonicalImuFeedback* found = nullptr;
            for (const auto& entry : set.imus)
            {
                if (entry.kind != kind || entry.id != id) continue;
                if (found) return "";
                found = &entry;
            }
            if (!found) return "";
            return ImuFrameJson(*found, deviceName);
        }
        return "";
    }

    std::vector<std::string> SimDeviceDispatcher::EncodeOutgoingFrames(
        const Control::SimOutputs& outputs) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const CanonicalFeedbackSet set = BuildCanonicalFeedbackLocked(outputs);
        std::vector<std::string> frames;
        for (const auto& entry : set.motors)
        {
            frames.push_back(MotorFrameJson(entry, false, MotorDeviceName(entry, false)));
            if (entry.kind == CanonicalDeviceKind::TalonFX)
                frames.push_back(MotorFrameJson(entry, true, MotorDeviceName(entry, true)));
        }
        for (const auto& entry : set.cancoders)
        {
            frames.push_back(CancoderFrameJson(entry,
                "CANcoder (v6)[" + std::to_string(entry.id) + "]"));
        }
        for (const auto& entry : set.imus)
        {
            const std::string device = entry.kind == CanonicalDeviceKind::NavX
                ? "navX-Sensor[" + std::to_string(entry.id) + "]"
                : "Pigeon 2 (v6)[" + std::to_string(entry.id) + "]";
            frames.push_back(ImuFrameJson(entry, device));
        }
        return frames;
    }

    // --- Shared-memory transport -------------------------------------------

    bool SimDeviceDispatcher::ApplySharedCommands(const Shared::CommandFrame& frame,
        Control::SimInputs& inputs)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ClaimTransportLocked(Transport::SharedMemory); // preempts WebSocket
        if (frame.count > Shared::kMaxDevices)
        {
            NoteErrorLocked(&DispatcherDiagnostics::malformedSharedFrame,
                "Shared command frame count exceeds protocol maximum; frame rejected whole");
            return false;
        }
        // A shared command frame is a full snapshot (the extension
        // republishes every discovered entry at 1 kHz), so it is
        // authoritative for retirement too: a device absent from this
        // frame has gone away, and its retained contribution and slot
        // demand are cleared instead of driving forever. PWM channels
        // absent from the snapshot are deactivated the same way.
        std::array<int32_t, Shared::kMaxDevices> resolvedMotorIdx{};
        std::array<bool, Control::MAX_MOTOR_SLOTS> dirtySlots{};
        bool anySlotDirty = false;
        bool needSeedLimits = false;
        {
            std::fill(presentMotorScratch_.begin(), presentMotorScratch_.end(), 0);
            std::array<bool, Control::MAX_PWM_CHANNELS> presentPwm{};
            for (uint32_t i = 0; i < frame.count; ++i)
            {
                resolvedMotorIdx[i] = -1;
                const auto& entry = frame.entries[i];
                if (!(entry.flags & Shared::kCommandPresent)) continue;
                if (entry.kind == Shared::DeviceKind::Pwm)
                {
                    if (entry.id < Control::MAX_PWM_CHANNELS)
                        presentPwm[entry.id] = true;
                    continue;
                }
                DeviceType devType = DeviceType::Unknown;
                switch (entry.kind)
                {
                    case Shared::DeviceKind::TalonFX: devType = DeviceType::TalonFX; break;
                    case Shared::DeviceKind::SparkMax: devType = DeviceType::SparkMax; break;
                    case Shared::DeviceKind::SparkFlex: devType = DeviceType::SparkFlex; break;
                    default: continue;
                }
                const int32_t idx = ResolveMotorIndexLocked(
                    devType, entry.id, Shared::ReadBus(entry.bus), false);
                if (idx >= 0)
                {
                    resolvedMotorIdx[i] = idx;
                    presentMotorScratch_[static_cast<size_t>(idx)] = 1;
                }
            }
            for (size_t idx = 0; idx < motorContributions_.size(); ++idx)
            {
                if (!motorContributions_[idx].hasCommand || presentMotorScratch_[idx])
                    continue;
                motorContributions_[idx] = MotorCommandContribution{};
                const uint32_t slot = indexedMotors_[idx].binding->motorSlot;
                if (slot < Control::MAX_MOTOR_SLOTS)
                {
                    dirtySlots[slot] = true;
                    anySlotDirty = true;
                }
            }
            if (anySlotDirty)
            {
                for (uint32_t slot = 0; slot < Control::MAX_MOTOR_SLOTS; ++slot)
                {
                    if (!dirtySlots[slot]) continue;
                    RecomputeSlotLocked(slot, inputs, false);
                    if (inputs.motorCommands[slot].mode != Control::MotorControlMode::Disabled)
                        needSeedLimits = true;
                }
                dirtySlots.fill(false);
                anySlotDirty = false;
            }
            for (size_t channel = 0; channel < Control::MAX_PWM_CHANNELS; ++channel)
            {
                if (!presentPwm[channel])
                {
                    inputs.pwmCommands[channel].isServo = false;
                    inputs.pwmCommands[channel].speed = 0.0;
                }
            }
        }

        bool applied = false;
        for (uint32_t i = 0; i < frame.count; ++i)
        {
            const auto& entry = frame.entries[i];
            if (!(entry.flags & Shared::kCommandPresent)) continue;
            if (entry.kind == Shared::DeviceKind::Pwm)
            {
                CanonicalPwmCommand pwm;
                pwm.channel = entry.id;
                pwm.hasPosition = (entry.flags & Shared::kCommandPwmPositionValid) != 0;
                pwm.position = entry.pwmPosition;
                pwm.hasSpeed = (entry.flags & Shared::kCommandPwmSpeedValid) != 0;
                pwm.speed = entry.pwmSpeed;
                pwm.hasPulseWidth = (entry.flags & Shared::kCommandPwmPulseValid) != 0;
                pwm.pulseWidthUs = entry.pwmPulseUs;
                if (ApplyCanonicalPwmCommand(pwm, inputs))
                    applied = true;
                else
                    NoteErrorLocked(&DispatcherDiagnostics::unmatchedCommand,
                        "Shared PWM command for out-of-range channel " +
                        std::to_string(entry.id));
                continue;
            }
            DeviceType devType = DeviceType::Unknown;
            double deviceVoltage = 0.0;
            switch (entry.kind)
            {
                case Shared::DeviceKind::TalonFX:
                    devType = DeviceType::TalonFX;
                    deviceVoltage = entry.motorVoltage;
                    break;
                case Shared::DeviceKind::SparkMax:
                    devType = DeviceType::SparkMax;
                    deviceVoltage = std::clamp(entry.dutyCycle, -1.0, 1.0) * 12.0;
                    break;
                case Shared::DeviceKind::SparkFlex:
                    devType = DeviceType::SparkFlex;
                    deviceVoltage = std::clamp(entry.dutyCycle, -1.0, 1.0) * 12.0;
                    break;
                default:
                    NoteErrorLocked(&DispatcherDiagnostics::unmatchedCommand,
                        "Shared command entry for non-motor kind " +
                        std::to_string(static_cast<uint32_t>(entry.kind)));
                    continue;
            }
            if (!std::isfinite(deviceVoltage))
            {
                NoteErrorLocked(&DispatcherDiagnostics::unmatchedCommand,
                    "Shared motor command with non-finite demand for CAN id " +
                    std::to_string(entry.id));
                continue;
            }
            const int32_t idx = resolvedMotorIdx[i];
            if (idx < 0)
            {
                (void)ResolveMotorIndexLocked(devType, entry.id, Shared::ReadBus(entry.bus), true);
                continue;
            }
            const MotorBinding* binding = indexedMotors_[static_cast<size_t>(idx)].binding;
            if ((entry.flags & Shared::kCommandBrakeValid) != 0)
            {
                inputs.motorCommands[binding->motorSlot].neutralMode =
                    (entry.flags & Shared::kCommandBrake) != 0
                        ? Control::NeutralMode::Brake
                        : Control::NeutralMode::Coast;
            }
            // Brake-only discovery (no voltage seen yet) must not
            // force 0 V over a live demand.
            if ((entry.flags & Shared::kCommandDemandValid) != 0)
            {
                const double signedDemand = std::clamp(
                    binding->frame.CommandToPhysical(deviceVoltage), -12.0, 12.0);
                motorContributions_[static_cast<size_t>(idx)] = MotorCommandContribution{
                    true, Control::MotorControlMode::Voltage, signedDemand
                };
                dirtySlots[binding->motorSlot] = true;
                anySlotDirty = true;
            }
            applied = true;
        }
        if (anySlotDirty)
        {
            for (uint32_t slot = 0; slot < Control::MAX_MOTOR_SLOTS; ++slot)
            {
                if (!dirtySlots[slot]) continue;
                RecomputeSlotLocked(slot, inputs, false);
                if (inputs.motorCommands[slot].mode != Control::MotorControlMode::Disabled)
                    needSeedLimits = true;
            }
        }
        if (needSeedLimits)
            SeedInputLimitsLocked(inputs);
        return applied;
    }

    void SimDeviceDispatcher::BuildSharedFeedback(const Control::SimOutputs& outputs,
        Shared::FeedbackFrame& frame)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ClaimTransportLocked(Transport::SharedMemory); // preempts WebSocket
        frame.count = 0;
        frame.droppedCount = 0;
        frame.batteryVoltage = outputs.batteryTerminalVoltage;
        constexpr double radToDeg = 180.0 / std::numbers::pi;
        const double invGravity = 1.0 / 9.80665;
        const double yawDeg = outputs.gyroYaw * radToDeg;
        const double pitchDeg = outputs.gyroPitch * radToDeg;
        const double rollDeg = outputs.gyroRoll * radToDeg;
        const double yawRateDegS = outputs.gyroYawRate * radToDeg;
        const double accelXG = outputs.accelSpecificForceMetersPerSec2.x * invGravity;
        const double accelYG = outputs.accelSpecificForceMetersPerSec2.y * invGravity;
        const double accelZG = (outputs.accelSpecificForceMetersPerSec2.z - 9.80665) * invGravity;

        auto nextSlot = [&]() -> Shared::FeedbackEntry* {
            if (frame.count < Shared::kMaxDevices)
            {
                Shared::FeedbackEntry& entry = frame.entries[frame.count++];
                entry = Shared::FeedbackEntry{};
                return &entry;
            }
            ++frame.droppedCount;
            NoteErrorLocked(&DispatcherDiagnostics::droppedFeedbackOverflow,
                "Shared feedback overflow past protocol maximum; entry dropped and counted");
            return nullptr;
        };

        for (const MotorBinding* binding : sortedMotors_)
        {
            if (binding->motorSlot >= Control::MAX_MOTOR_SLOTS) continue;
            Shared::FeedbackEntry* entry = nextSlot();
            if (!entry) continue;
            const MotorFeedback fb = binding->frame.Feedback(outputs, binding->motorSlot);
            entry->kind = ToSharedKind(ToCanonicalKind(binding->type));
            entry->id = binding->canId;
            Shared::WriteBus(entry->bus, binding->canBus);
            entry->flags = Shared::kFeedbackPresent |
                (fb.forwardLimit ? Shared::kFeedbackForwardLimit : 0U) |
                (fb.reverseLimit ? Shared::kFeedbackReverseLimit : 0U);
            entry->supplyVoltage = outputs.batteryTerminalVoltage;
            entry->rawPositionRot = fb.rotorPositionRot;
            entry->velocityRps = fb.rotorVelocityRps;
            entry->currentA = fb.torqueCurrentA;
        }
        for (const CANcoderBinding* binding : sortedCancoders_)
        {
            if (binding->cancoderSlot >= Control::MAX_CANCODER_SLOTS) continue;
            Shared::FeedbackEntry* entry = nextSlot();
            if (!entry) continue;
            entry->kind = Shared::DeviceKind::CANcoder;
            entry->id = binding->canId;
            Shared::WriteBus(entry->bus, binding->canBus);
            entry->flags = Shared::kFeedbackPresent;
            entry->supplyVoltage = outputs.batteryTerminalVoltage;
            entry->rawPositionRot = binding->frame.PositionRot(
                outputs.cancoderPositionsRot[binding->cancoderSlot]);
            entry->velocityRps = binding->frame.VelocityRps(
                outputs.cancoderVelocitiesRps[binding->cancoderSlot]);
        }
        for (const IMUBinding* binding : sortedImus_)
        {
            Shared::FeedbackEntry* entry = nextSlot();
            if (!entry) continue;
            entry->kind = ToSharedKind(ToCanonicalKind(binding->type));
            entry->id = binding->canId;
            Shared::WriteBus(entry->bus, binding->canBus);
            entry->flags = Shared::kFeedbackPresent | Shared::kFeedbackConnected;
            entry->supplyVoltage = outputs.batteryTerminalVoltage;
            entry->yawDeg = yawDeg;
            entry->pitchDeg = pitchDeg;
            entry->rollDeg = rollDeg;
            entry->yawRateDegS = yawRateDegS;
            entry->accelXG = accelXG;
            entry->accelYG = accelYG;
            entry->accelZG = accelZG;
        }
        for (uint32_t channel = 0; channel < Control::MAX_DUTY_CYCLE_ENCODERS; ++channel)
        {
            Shared::FeedbackEntry* entry = nextSlot();
            if (!entry) continue;
            entry->kind = Shared::DeviceKind::DutyCycleEncoder;
            entry->id = channel;
            entry->flags = Shared::kFeedbackPresent | Shared::kFeedbackConnected;
            entry->supplyVoltage = outputs.batteryTerminalVoltage;
            entry->rawPositionRot = outputs.dutyCyclePositionsRot[channel];
        }
    }

    void SimDeviceDispatcher::StepClosedLoopControllers(Control::SimInputs& inputs,
        const Control::SimOutputs& outputs, double dt)
    {
        std::unique_lock<std::mutex> lock(mutex_, std::defer_lock);
        for (size_t slot = 0; slot < Control::MAX_MOTOR_SLOTS; ++slot)
        {
            auto& cmd = inputs.motorCommands[slot];
            if (cmd.mode == Control::MotorControlMode::PositionVoltage)
            {
                if (!lock.owns_lock())
                    lock.lock();
                pidControllers[slot].SetGains(cmd.gains);
                double voltage = pidControllers[slot].Calculate(cmd.demand, outputs.rotorPositionsRot[slot], dt, false);
                cmd.demand = voltage;
                cmd.mode = Control::MotorControlMode::Voltage;
            }
            else if (cmd.mode == Control::MotorControlMode::VelocityVoltage)
            {
                if (!lock.owns_lock())
                    lock.lock();
                pidControllers[slot].SetGains(cmd.gains);
                double voltage = pidControllers[slot].Calculate(cmd.demand, outputs.rotorVelocitiesRps[slot], dt, true);
                cmd.demand = voltage;
                cmd.mode = Control::MotorControlMode::Voltage;
            }
        }
    }
}
