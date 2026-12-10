/**
 * @file DeviceSlotMap.cpp
 * @brief Validated single-source device slot allocation. See DeviceSlotMap.h.
 */
#include "Robot/DeviceSlotMap.h"

#include <algorithm>
#include <cctype>
#include <map>
#include <set>

namespace FRCBananaSim::Robot
{
    namespace
    {
        std::string Lower(std::string s)
        {
            std::transform(s.begin(), s.end(), s.begin(),
                [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return s;
        }
        std::string Key(const std::string& bus, const std::string& type, uint32_t id)
        {
            return Lower(bus) + "|" + type + "|" + std::to_string(id);
        }
    }

    DeviceSlotMap::BuildResult DeviceSlotMap::Build(const Schema::RobotSidecar& sidecar)
    {
        BuildResult result;
        DeviceSlotMap map;
        auto& errors = result.errors;
        auto& warnings = result.warnings;

        const auto& modules = sidecar.swerve.modules;
        map.swerveModuleCount = modules.size();
        if (modules.size() > Control::SWERVE_MODULE_COUNT)
        {
            errors.push_back("Swerve module count exceeds slot layout capacity " +
                std::to_string(Control::SWERVE_MODULE_COUNT) + ", got " +
                std::to_string(modules.size()));
        }

        std::set<std::string> deviceKeys;
        auto claimDevice = [&](const std::string& bus, const std::string& type,
            uint32_t id, const std::string& owner) {
            if (!deviceKeys.insert(Key(bus, type, id)).second)
            {
                errors.push_back("Duplicate " + type + " CAN ID " + std::to_string(id) +
                    " on bus '" + bus + "' (" + owner + ")");
            }
        };

        // Phoenix sim defaults every TalonFX to Kraken X60 and exposes no
        // HALSim MotorType key. A non-X60 preset without robot-code
        // SetMotorType makes Phoenix's current limiter accelerate instead
        // of brake, so warn once per preset/role at startup.
        auto warnNonX60 = [&](const std::string& preset, const std::string& role) {
            if (preset.empty() || preset == "KrakenX60" || preset == "KrakenX60FOC" ||
                preset == "Custom")
                return;
            warnings.push_back(role + " uses TalonFX preset '" + preset +
                "': robot code must call GetSimState().SetMotorType(...) in "
                "simulation (Phoenix defaults to Kraken X60).");
        };
        if (!modules.empty())
        {
            warnNonX60(sidecar.swerve.steerMotorPreset, "Swerve steer");
            warnNonX60(sidecar.swerve.driveMotorPreset, "Swerve drive");
        }
        for (const auto& mech : sidecar.mechanisms)
        {
            bool talon = false;
            for (const auto& ctrl : mech.controllers)
                if (Lower(ctrl.vendor).find("spark") == std::string::npos) talon = true;
            if (talon) warnNonX60(mech.motorPreset, "Mechanism '" + mech.name + "'");
        }

        // Swerve slots come from the DeviceSlotMap helpers above.
        for (size_t i = 0; i < modules.size() && i < Control::SWERVE_MODULE_COUNT; ++i)
        {
            const auto& mod = modules[i];
            ControllerAssignment steer;
            steer.canId = mod.steerCanId; steer.canBus = mod.canBus;
            steer.ownerName = mod.name + " steer";
            steer.slot = SteerSlot(i);
            steer.inverted = mod.steerMotorInverted;
            steer.statorCurrentLimitA = sidecar.swerve.steerStatorLimitA;
            steer.supplyCurrentLimitA = sidecar.swerve.steerSupplyLimitA;
            claimDevice(steer.canBus, "motor", steer.canId, steer.ownerName);
            map.controllers.push_back(steer);

            ControllerAssignment drive;
            drive.canId = mod.driveCanId; drive.canBus = mod.canBus;
            drive.ownerName = mod.name + " drive";
            drive.slot = DriveSlot(i);
            drive.inverted = mod.driveMotorInverted;
            drive.statorCurrentLimitA = sidecar.swerve.driveStatorLimitA;
            drive.supplyCurrentLimitA = sidecar.swerve.driveSupplyLimitA;
            claimDevice(drive.canBus, "motor", drive.canId, drive.ownerName);
            map.controllers.push_back(drive);

            CancoderAssignment cc;
            cc.canId = mod.cancoderId; cc.canBus = mod.canBus;
            cc.ownerName = mod.name + " CANcoder";
            cc.slot = CancoderSlot(i);
            cc.inverted = mod.cancoderInverted;
            cc.offsetRot = mod.cancoderOffsetRot;
            claimDevice(cc.canBus, "cancoder", cc.canId, cc.ownerName);
            map.cancoders.push_back(cc);
        }

        // Mechanisms follow the swerve slots, in sidecar order.
        uint32_t nextSlot = MechanismBaseSlot();
        std::set<std::string> mechNames;
        for (size_t mi = 0; mi < sidecar.mechanisms.size(); ++mi)
        {
            const auto& mech = sidecar.mechanisms[mi];
            if (!mech.name.empty() && !mechNames.insert(mech.name).second)
                errors.push_back("Duplicate mechanism name '" + mech.name + "'");

            MechanismAssignment assign;
            assign.mechanismIndex = mi;
            assign.name = mech.name;
            const bool differential = (mech.role == "differential");
            const uint32_t slotCount = differential ? 2 : 1;
            for (uint32_t k = 0; k < slotCount; ++k)
            {
                if (nextSlot >= Control::MAX_MOTOR_SLOTS)
                {
                    errors.push_back("Motor slot overflow at mechanism '" + mech.name +
                        "' (max " + std::to_string(Control::MAX_MOTOR_SLOTS) + ")");
                    assign.motorSlots.push_back(
                        static_cast<uint32_t>(Control::MAX_MOTOR_SLOTS - 1));
                }
                else
                {
                    assign.motorSlots.push_back(nextSlot++);
                }
            }

            if (differential)
            {
                if (mech.controllers.size() > 2)
                    errors.push_back("Differential mechanism '" + mech.name +
                        "' has more than 2 controllers");
                for (size_t ci = 0; ci < mech.controllers.size() && ci < 2; ++ci)
                {
                    const auto& ctrl = mech.controllers[ci];
                    ControllerAssignment a;
                    a.canId = ctrl.canId; a.canBus = ctrl.canBus; a.vendor = ctrl.vendor;
                    a.ownerName = mech.name;
                    a.slot = assign.motorSlots[ci];
                    a.inverted = ctrl.inverted;
                    a.statorCurrentLimitA = ci < mech.statorCurrentLimits.size()
                        ? mech.statorCurrentLimits[ci] : mech.statorCurrentLimitA;
                    a.supplyCurrentLimitA = ci < mech.supplyCurrentLimits.size()
                        ? mech.supplyCurrentLimits[ci] : mech.supplyCurrentLimitA;
                    claimDevice(a.canBus, "motor", a.canId, a.ownerName);
                    map.controllers.push_back(a);
                }
            }
            else
            {
                size_t leaderIdx = mech.controllers.size();
                int explicitLeaders = 0;
                for (size_t ci = 0; ci < mech.controllers.size(); ++ci)
                {
                    if (mech.controllers[ci].role == "leader")
                    {
                        ++explicitLeaders;
                        if (leaderIdx == mech.controllers.size()) leaderIdx = ci;
                    }
                }
                if (explicitLeaders > 1)
                    errors.push_back("Mechanism '" + mech.name + "' has multiple leaders");
                if (leaderIdx == mech.controllers.size() && !mech.controllers.empty())
                    leaderIdx = 0;

                for (size_t ci = 0; ci < mech.controllers.size(); ++ci)
                {
                    const auto& ctrl = mech.controllers[ci];
                    ControllerAssignment a;
                    a.canId = ctrl.canId; a.canBus = ctrl.canBus; a.vendor = ctrl.vendor;
                    a.ownerName = mech.name;
                    a.slot = assign.motorSlots[0];
                    a.inverted = ctrl.inverted;
                    a.isFollower = (ci != leaderIdx);
                    a.leaderCanId = a.isFollower ? mech.controllers[leaderIdx].canId : 0;
                    a.statorCurrentLimitA = mech.statorCurrentLimitA;
                    a.supplyCurrentLimitA = mech.supplyCurrentLimitA;
                    claimDevice(a.canBus, "motor", a.canId, a.ownerName);
                    map.controllers.push_back(a);
                }
            }
            map.mechanisms.push_back(assign);
        }

        // Sensors.
        uint32_t nextCancoderSlot = static_cast<uint32_t>(modules.size());
        std::set<uint32_t> dioClaims;
        std::set<std::string> sensorNames;
        bool havePrimaryImu = false;
        int navxCount = 0;
        for (size_t si = 0; si < sidecar.sensors.size(); ++si)
        {
            const auto& sensor = sidecar.sensors[si];
            if (!sensor.name.empty() && !sensorNames.insert(sensor.name).second)
                errors.push_back("Duplicate sensor name '" + sensor.name + "'");

            SensorAssignment assign;
            assign.sensorIndex = si;
            assign.name = sensor.name;
            const std::string type = Lower(sensor.type);

            auto claimDio = [&](uint32_t channel, const char* what) {
                if (!dioClaims.insert(channel).second)
                    errors.push_back(std::string("DIO channel ") + std::to_string(channel) +
                        " claimed twice (" + what + " '" + sensor.name + "')");
            };

            if (type == "imu_pigeon2" || type == "imu_navx")
            {
                const bool navx = (type == "imu_navx");
                if (navx && ++navxCount > 1)
                    errors.push_back("Multiple navX IMUs are not supported");
                ImuAssignment imu;
                imu.sensorIndex = si;
                imu.canId = navx ? 0 : sensor.canId;
                imu.canBus = sensor.bus;
                imu.isNavX = navx;
                imu.isPrimary = !havePrimaryImu;
                havePrimaryImu = true;
                if (!navx) claimDevice(imu.canBus, "pigeon2", imu.canId, sensor.name);
                if (!imu.isPrimary)
                    warnings.push_back("Secondary IMU '" + sensor.name +
                        "' registered but only the primary IMU produces gyro output");
                assign.route = imu.isPrimary ? SensorRoute::PrimaryImu : SensorRoute::SecondaryImu;
                map.imus.push_back(imu);
            }
            else if (type == "cancoder")
            {
                if (nextCancoderSlot >= Control::MAX_CANCODER_SLOTS)
                {
                    errors.push_back("CANcoder slot overflow at sensor '" + sensor.name + "'");
                    assign.slotOrChannel = static_cast<uint32_t>(Control::MAX_CANCODER_SLOTS - 1);
                }
                else
                {
                    assign.slotOrChannel = nextCancoderSlot++;
                }
                assign.route = SensorRoute::StandaloneCancoder;
                CancoderAssignment cc;
                cc.canId = sensor.canId; cc.canBus = sensor.bus;
                cc.ownerName = sensor.name;
                cc.slot = assign.slotOrChannel;
                cc.standalone = true; // sign/offset applied by EncoderSensorModel
                claimDevice(cc.canBus, "cancoder", cc.canId, cc.ownerName);
                map.cancoders.push_back(cc);
            }
            else if (type == "rev_through_bore")
            {
                // No sidecar shim: the modeled path is exactly one thing --
                // a REV Through Bore in explicit duty_cycle mode on a DIO
                // channel. Anything else (missing/other encoderMode, I2C
                // bus/address, quadrature secondary channel, SPARK data
                // port attach) is a validation error naming the field to
                // fix, never silently reinterpreted.
                std::string mode;
                auto it = sensor.customStringParams.find("encoderMode");
                if (it != sensor.customStringParams.end()) mode = Lower(it->second);
                bool valid = true;
                if (mode != "duty_cycle")
                {
                    errors.push_back("REV Through Bore '" + sensor.name +
                        "' must set customStringParams.encoderMode to 'duty_cycle' (got '" +
                        (mode.empty() ? std::string("<absent>") : mode) +
                        "'); no other encoder mode is modeled");
                    valid = false;
                }
                if (Lower(sensor.bus).find("i2c") != std::string::npos || sensor.i2cAddress != 0)
                {
                    errors.push_back("REV Through Bore '" + sensor.name +
                        "' is duty_cycle on DIO " + std::to_string(sensor.dioChannel) +
                        " but also declares I2C bus/address ('" + sensor.bus + "', " +
                        std::to_string(sensor.i2cAddress) +
                        "); remove the I2C fields from the sidecar");
                    valid = false;
                }
                if (sensor.secondaryDioChannel != 0)
                {
                    errors.push_back("REV Through Bore '" + sensor.name +
                        "' is duty_cycle but declares secondaryDioChannel " +
                        std::to_string(sensor.secondaryDioChannel) +
                        " (quadrature channel B); remove it from the sidecar");
                    valid = false;
                }
                if (sensor.attachToControllerCanId != 0)
                {
                    errors.push_back("REV Through Bore '" + sensor.name +
                        "' declares attachToControllerCanId " +
                        std::to_string(sensor.attachToControllerCanId) +
                        " (SPARK data port), which has no output path; use DIO duty_cycle");
                    valid = false;
                }
                if (sensor.dioChannel >= Control::MAX_DUTY_CYCLE_ENCODERS)
                {
                    errors.push_back("Duty-cycle encoder '" + sensor.name + "' DIO " +
                        std::to_string(sensor.dioChannel) + " exceeds max " +
                        std::to_string(Control::MAX_DUTY_CYCLE_ENCODERS - 1));
                    valid = false;
                }
                if (!valid)
                {
                    assign.route = SensorRoute::Unmodeled;
                }
                else
                {
                    claimDio(sensor.dioChannel, "duty-cycle encoder");
                    assign.route = SensorRoute::DutyCycleEncoder;
                    assign.slotOrChannel = sensor.dioChannel;
                }
            }
            else if (type == "limit_switch" || type == "beam_break")
            {
                if (sensor.dioChannel > 31)
                    errors.push_back("Sensor '" + sensor.name + "' DIO channel > 31");
                claimDio(sensor.dioChannel, type.c_str());
                assign.route = type == "limit_switch" ? SensorRoute::LimitSwitch
                                                       : SensorRoute::BeamBreak;
                assign.slotOrChannel = sensor.dioChannel;
                if (type == "limit_switch" && sensor.attachToControllerCanId != 0)
                {
                    assign.attachMotorSlot = map.MotorSlotForController(
                        sensor.attachToControllerCanId);
                    if (!assign.attachMotorSlot.has_value())
                        errors.push_back("Limit switch '" + sensor.name +
                            "' attaches to unknown controller CAN " +
                            std::to_string(sensor.attachToControllerCanId));
                }
            }
            else if (type == "analog_input")
            {
                if (sensor.analogChannel >= Control::MAX_ANALOG_INPUTS)
                    errors.push_back("Analog sensor '" + sensor.name + "' channel out of range");
                assign.route = SensorRoute::AnalogInput;
                assign.slotOrChannel = sensor.analogChannel;
            }
            else
            {
                assign.route = SensorRoute::Unmodeled;
                warnings.push_back("Sensor '" + sensor.name + "' type '" + sensor.type +
                    "' is unmodeled (no output)");
            }
            map.sensors.push_back(assign);
        }

        if (errors.empty())
            result.map = std::move(map);
        return result;
    }
}
