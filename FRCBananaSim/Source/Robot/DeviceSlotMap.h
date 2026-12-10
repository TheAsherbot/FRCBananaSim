/**
 * @file DeviceSlotMap.h
 * @brief Single validated device->slot allocation built once from the sidecar.
 *
 * Assembler, dispatcher, and HALSim all consume this map; nobody re-derives
 * slot numbering. Layout (SimControlBoundary.h): steer [0..3], drive [4..7],
 * mechanisms [8..23] in sidecar order (differential = two consecutive slots,
 * every other mechanism exactly one slot even if servo/no controllers).
 */
#pragma once

#include "Control/SimControlBoundary.h"
#include "Robot/Schema/RobotSidecar.h"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace FRCBananaSim::Robot
{
    struct ControllerAssignment
    {
        uint32_t canId = 0;
        std::string canBus = "rio";
        std::string vendor = "CTRE_TalonFX";
        std::string ownerName;
        uint32_t slot = 0;
        bool inverted = false;
        bool isFollower = false;
        uint32_t leaderCanId = 0;
        double statorCurrentLimitA = 60.0;
        double supplyCurrentLimitA = 40.0;
    };

    struct CancoderAssignment
    {
        uint32_t canId = 0;
        std::string canBus = "rio";
        std::string ownerName;
        uint32_t slot = 0;
        bool inverted = false;
        double offsetRot = 0.0;
        bool standalone = false; ///< Standalone values arrive pre-transformed from EncoderSensorModel.
    };

    struct MechanismAssignment
    {
        size_t mechanismIndex = 0;
        std::string name;
        std::vector<uint32_t> motorSlots; ///< 1, or 2 for differential.
    };

    enum class SensorRoute
    {
        PrimaryImu,
        SecondaryImu,
        StandaloneCancoder,
        DutyCycleEncoder,
        LimitSwitch,
        BeamBreak,
        AnalogInput,
        Unmodeled
    };

    struct SensorAssignment
    {
        size_t sensorIndex = 0;
        std::string name;
        SensorRoute route = SensorRoute::Unmodeled;
        uint32_t slotOrChannel = 0;
        std::optional<uint32_t> attachMotorSlot;
    };

    struct ImuAssignment
    {
        size_t sensorIndex = 0;
        uint32_t canId = 0;
        std::string canBus = "rio";
        bool isNavX = false;
        bool isPrimary = false;
    };

    struct DeviceSlotMapBuildResult;
    class DeviceSlotMap
    {
    public:
        using BuildResult = DeviceSlotMapBuildResult;

        static BuildResult Build(const Schema::RobotSidecar& sidecar);

        // Slot layout helpers: the only place slot arithmetic lives.
        // Callers must use these instead of steer/drive/mechanism literals.
        static constexpr uint32_t SteerSlot(size_t moduleIndex)
        { return static_cast<uint32_t>(moduleIndex); }
        static constexpr uint32_t DriveSlot(size_t moduleIndex)
        { return static_cast<uint32_t>(Control::SWERVE_MODULE_COUNT + moduleIndex); }
        static constexpr uint32_t CancoderSlot(size_t moduleIndex)
        { return static_cast<uint32_t>(moduleIndex); }
        static constexpr uint32_t MechanismBaseSlot()
        { return static_cast<uint32_t>(2 * Control::SWERVE_MODULE_COUNT); }
        static constexpr uint32_t SwerveMotorSlotCount()
        { return MechanismBaseSlot(); }
        static constexpr bool IsSwerveMotorSlot(uint32_t slot)
        { return slot < SwerveMotorSlotCount(); }

        const std::vector<ControllerAssignment>& Controllers() const { return controllers; }
        const std::vector<CancoderAssignment>& Cancoders() const { return cancoders; }
        const std::vector<ImuAssignment>& Imus() const { return imus; }
        size_t SwerveModuleCount() const { return swerveModuleCount; }

        const MechanismAssignment* Mechanism(size_t index) const
        {
            return index < mechanisms.size() ? &mechanisms[index] : nullptr;
        }
        const SensorAssignment* Sensor(size_t index) const
        {
            return index < sensors.size() ? &sensors[index] : nullptr;
        }
        std::optional<uint32_t> MotorSlotForController(uint32_t canId) const
        {
            for (const auto& c : controllers)
                if (c.canId == canId) return c.slot;
            return std::nullopt;
        }

    private:
        std::vector<ControllerAssignment> controllers;
        std::vector<CancoderAssignment> cancoders;
        std::vector<MechanismAssignment> mechanisms;
        std::vector<SensorAssignment> sensors;
        std::vector<ImuAssignment> imus;
        size_t swerveModuleCount = 0;
    };

    struct DeviceSlotMapBuildResult
    {
        std::optional<DeviceSlotMap> map;
        std::vector<std::string> errors;
        std::vector<std::string> warnings;
        bool ok() const { return map.has_value() && errors.empty(); }
    };
}
