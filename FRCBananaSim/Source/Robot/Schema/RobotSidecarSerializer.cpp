/**
 * @file RobotSidecarSerializer.cpp
 * @brief Implementation of RobotSidecarSerializer C++ JSON serialization for Schema v1.0.0.
 */

#include "Robot/Schema/RobotSidecarSerializer.h"
#include <fstream>
#include <cmath>
#include <filesystem>

namespace FRCBananaSim::Robot::Schema
{
    /**
     * @brief Serializes a single ColliderDefinition to JSON for collisionOverrides and manifestOverrides.
     */
    static nlohmann::json SerializeColliderDefinition(const ColliderDefinition& col, bool includeOptionalRadius)
    {
        nlohmann::json cj;
        cj["name"] = col.name;
        cj["type"] = col.type;
        cj["origin_m"] = { col.originM.x, col.originM.y, col.originM.z };
        cj["rotation_quat"] = { col.rotationQuat.w, col.rotationQuat.x, col.rotationQuat.y, col.rotationQuat.z };
        cj["dimensions_m"] = { col.dimensionsM.x, col.dimensionsM.y, col.dimensionsM.z };
        cj["material"] = col.material;
        cj["roles"] = col.GetNormalizedFlags();
        cj["source"] = col.source;
        if (col.type == "arc_ramp" || col.type == "cylinder" || col.type == "capsule")
        {
            if (col.type == "arc_ramp")
            {
                cj["radius_m"] = col.radiusM;
                cj["sweep_angle_deg"] = col.sweepAngleDeg;
                cj["start_angle_deg"] = col.startAngleDeg;
                cj["width_m"] = col.widthM;
                cj["thickness_m"] = col.thicknessM;
            }
            else if (includeOptionalRadius && col.radiusM > 0.0)
            {
                cj["radius_m"] = col.radiusM;
            }
            cj["axis"] = { col.axis.x, col.axis.y, col.axis.z };
        }
        else if (includeOptionalRadius && col.type == "sphere" && col.radiusM > 0.0)
        {
            cj["radius_m"] = col.radiusM;
        }
        if (!col.pointsM.empty())
        {
            nlohmann::json ptArray = nlohmann::json::array();
            for (const auto& pt : col.pointsM)
            {
                ptArray.push_back({ pt.x, pt.y, pt.z });
            }
            cj["points_m"] = ptArray;
        }
        return cj;
    }

    nlohmann::json RobotSidecarSerializer::SerializeToJson(const RobotSidecar& sidecar)
    {
        nlohmann::json root;

        root["schemaVersion"] = sidecar.schemaVersion.empty() ? "1.0.0" : sidecar.schemaVersion;
        root["targetManifest"] = sidecar.targetManifest.empty() ? "manifest.json" : sidecar.targetManifest;

        // 1. Electrical Specification
        {
            nlohmann::json el;
            el["openCircuitVoltage_V"] = sidecar.electrical.openCircuitVoltageV;
            el["internalResistance_Ohm"] = sidecar.electrical.internalResistanceOhm;
            el["quiescentCurrent_A"] = sidecar.electrical.quiescentCurrentA;
            el["brownoutWarning_V"] = sidecar.electrical.brownoutWarningV;
            el["brownoutShutoff_V"] = sidecar.electrical.brownoutShutoffV;
            el["brownoutRecovery_V"] = sidecar.electrical.brownoutRecoveryV;
            el["servoRailVoltage_V"] = sidecar.electrical.regulatedRailVoltageV;
            el["servoRailCurrentLimit_A"] = sidecar.electrical.regulatedRailCurrentLimitA;
            el["servoRailBuckEfficiency"] = sidecar.electrical.regulatedRailEfficiency;
            root["electrical"] = el;
        }

        // 2. Swerve Drivetrain Specification
        {
            nlohmann::json sw;
            sw["chassisLink"] = sidecar.swerve.chassisLink;
            sw["driveMotorPreset"] = sidecar.swerve.driveMotorPreset;
            sw["steerMotorPreset"] = sidecar.swerve.steerMotorPreset;
            sw["driveGearRatio"] = sidecar.swerve.driveGearRatio;
            sw["steerGearRatio"] = sidecar.swerve.steerGearRatio;
            sw["driveEfficiency"] = sidecar.swerve.driveEfficiency;
            sw["steerEfficiency"] = sidecar.swerve.steerEfficiency;
            sw["wheelRadius_m"] = sidecar.swerve.wheelRadiusM;
            sw["driveStatorLimit_A"] = sidecar.swerve.driveStatorLimitA;
            sw["driveSupplyLimit_A"] = sidecar.swerve.driveSupplyLimitA;
            sw["steerStatorLimit_A"] = sidecar.swerve.steerStatorLimitA;
            sw["steerSupplyLimit_A"] = sidecar.swerve.steerSupplyLimitA;

            if (sidecar.swerve.driveActuatorType != "motor")
            {
                sw["driveActuatorType"] = sidecar.swerve.driveActuatorType;
            }
            if (sidecar.swerve.steerActuatorType != "motor")
            {
                sw["steerActuatorType"] = sidecar.swerve.steerActuatorType;
            }
            if (!sidecar.swerve.driveServoPreset.empty() && sidecar.swerve.driveActuatorType == "servo")
            {
                sw["driveServoPreset"] = sidecar.swerve.driveServoPreset;
            }
            if (!sidecar.swerve.steerServoPreset.empty() && sidecar.swerve.steerActuatorType == "servo")
            {
                sw["steerServoPreset"] = sidecar.swerve.steerServoPreset;
            }

            if (sidecar.swerve.driveMotorPreset == "Custom")
            {
                nlohmann::json cm;
                cm["nominalVoltage_V"] = sidecar.swerve.customDriveMotor.nominalVoltageV;
                cm["stallTorque_Nm"] = sidecar.swerve.customDriveMotor.stallTorqueNm;
                cm["freeSpeed_rpm"] = sidecar.swerve.customDriveMotor.freeSpeedRpm;
                cm["stallCurrent_A"] = sidecar.swerve.customDriveMotor.stallCurrentA;
                cm["freeCurrent_A"] = sidecar.swerve.customDriveMotor.freeCurrentA;
                sw["customDriveMotor"] = cm;
            }
            if (sidecar.swerve.steerMotorPreset == "Custom")
            {
                nlohmann::json cm;
                cm["nominalVoltage_V"] = sidecar.swerve.customSteerMotor.nominalVoltageV;
                cm["stallTorque_Nm"] = sidecar.swerve.customSteerMotor.stallTorqueNm;
                cm["freeSpeed_rpm"] = sidecar.swerve.customSteerMotor.freeSpeedRpm;
                cm["stallCurrent_A"] = sidecar.swerve.customSteerMotor.stallCurrentA;
                cm["freeCurrent_A"] = sidecar.swerve.customSteerMotor.freeCurrentA;
                sw["customSteerMotor"] = cm;
            }
            if (sidecar.swerve.driveServoPreset == "Custom")
            {
                nlohmann::json cs;
                cs["nominalVoltage_V"] = sidecar.swerve.customDriveServo.nominalVoltageV;
                cs["stallTorque_kgcm"] = sidecar.swerve.customDriveServo.stallTorqueKgCm;
                cs["speed_secPer60Deg"] = sidecar.swerve.customDriveServo.speedSecPer60Deg;
                cs["stallCurrent_A"] = sidecar.swerve.customDriveServo.stallCurrentA;
                cs["freeCurrent_A"] = sidecar.swerve.customDriveServo.freeCurrentA;
                cs["travelRange_deg"] = sidecar.swerve.customDriveServo.travelRangeDeg;
                sw["customDriveServo"] = cs;
            }
            if (sidecar.swerve.steerServoPreset == "Custom")
            {
                nlohmann::json cs;
                cs["nominalVoltage_V"] = sidecar.swerve.customSteerServo.nominalVoltageV;
                cs["stallTorque_kgcm"] = sidecar.swerve.customSteerServo.stallTorqueKgCm;
                cs["speed_secPer60Deg"] = sidecar.swerve.customSteerServo.speedSecPer60Deg;
                cs["stallCurrent_A"] = sidecar.swerve.customSteerServo.stallCurrentA;
                cs["freeCurrent_A"] = sidecar.swerve.customSteerServo.freeCurrentA;
                cs["travelRange_deg"] = sidecar.swerve.customSteerServo.travelRangeDeg;
                sw["customSteerServo"] = cs;
            }

            nlohmann::json modArray = nlohmann::json::array();
            for (const auto& mod : sidecar.swerve.modules)
            {
                nlohmann::json m;
                m["name"] = mod.name;
                m["pos_m"] = { mod.posM.x, mod.posM.y, mod.posM.z };
                m["driveCanId"] = mod.driveCanId;
                m["steerCanId"] = mod.steerCanId;
                m["cancoderId"] = mod.cancoderId;
                m["canBus"] = mod.canBus.empty() ? "rio" : mod.canBus;
                m["driveMotorInverted"] = mod.driveMotorInverted;
                m["steerMotorInverted"] = mod.steerMotorInverted;
                m["cancoderInverted"] = mod.cancoderInverted;
                m["cancoderOffsetRot"] = mod.cancoderOffsetRot;

                if (sidecar.swerve.driveActuatorType == "servo" || mod.drivePwmChannel > 0)
                {
                    m["drivePwmChannel"] = mod.drivePwmChannel;
                }
                if (sidecar.swerve.steerActuatorType == "servo" || mod.steerPwmChannel > 0)
                {
                    m["steerPwmChannel"] = mod.steerPwmChannel;
                }

                modArray.push_back(m);
            }
            sw["modules"] = modArray;
            root["swerve"] = sw;
        }

        // 3. Mechanisms
        {
            nlohmann::json mechArray = nlohmann::json::array();
            for (const auto& mech : sidecar.mechanisms)
            {
                nlohmann::json m;
                m["name"] = mech.name;
                m["role"] = mech.role;

                if (mech.role == "differential")
                {
                    m["targetJoints"] = mech.targetJoints;
                    m["differentialType"] = mech.differentialType;
                    m["gearRatios"] = mech.gearRatios;

                    if (!mech.couplingMatrix.empty())
                    {
                        m["couplingMatrix"] = mech.couplingMatrix;
                    }
                    if (!mech.coulombFrictions.empty())
                    {
                        m["coulombFriction"] = mech.coulombFrictions;
                    }
                    if (!mech.viscousDampings.empty())
                    {
                        m["viscousDamping"] = mech.viscousDampings;
                    }

                    if (!mech.motorPresets.empty())
                    {
                        m["motorPresets"] = mech.motorPresets;
                    }
                    if (!mech.actuatorTypes.empty())
                    {
                        m["actuatorTypes"] = mech.actuatorTypes;
                    }
                    if (!mech.statorCurrentLimits.empty())
                    {
                        m["statorCurrentLimits"] = mech.statorCurrentLimits;
                    }
                    if (!mech.supplyCurrentLimits.empty())
                    {
                        m["supplyCurrentLimits"] = mech.supplyCurrentLimits;
                    }
                    if (mech.customMotors.size() >= 2)
                    {
                        nlohmann::json cmArray = nlohmann::json::array();
                        for (const auto& cm : mech.customMotors)
                        {
                            nlohmann::json cmNode;
                            cmNode["nominalVoltage_V"] = cm.nominalVoltageV;
                            cmNode["stallTorque_Nm"] = cm.stallTorqueNm;
                            cmNode["freeSpeed_rpm"] = cm.freeSpeedRpm;
                            cmNode["stallCurrent_A"] = cm.stallCurrentA;
                            cmNode["freeCurrent_A"] = cm.freeCurrentA;
                            cmArray.push_back(cmNode);
                        }
                        m["customMotors"] = cmArray;
                    }

                    if (mech.actuatorType == "servo" || (!mech.actuatorTypes.empty() && (mech.actuatorTypes[0] == "servo" || (mech.actuatorTypes.size() > 1 && mech.actuatorTypes[1] == "servo"))))
                    {
                        m["actuatorType"] = "servo";
                        nlohmann::json sArray = nlohmann::json::array();
                        for (const auto& sc : mech.servos)
                        {
                            nlohmann::json s;
                            s["preset"] = sc.preset;
                            s["mode"] = sc.mode;
                            s["pwmChannel"] = sc.pwmChannel;
                            s["supplyVoltage_V"] = sc.supplyVoltageV;
                            s["travelRange_deg"] = sc.travelRangeDeg;
                            sArray.push_back(s);
                        }
                        m["servos"] = sArray;
                    }
                }
                else
                {
                    if (!mech.targetJoint.empty())
                    {
                        m["targetJoint"] = mech.targetJoint;
                    }
                    if (!mech.parentLink.empty())
                    {
                        m["parentLink"] = mech.parentLink;
                    }

                    m["gearRatio"] = mech.gearRatio;
                    m["efficiency"] = mech.efficiency;
                    m["coulombFriction"] = mech.coulombFriction;
                    m["viscousDamping"] = mech.viscousDamping;

                    if (mech.role == "elevator")
                    {
                        m["drumRadius_m"] = mech.drumRadiusM;
                        if (mech.springAssist.forceN != 0.0 || !mech.springAssist.type.empty())
                        {
                            nlohmann::json sa;
                            sa["type"] = mech.springAssist.type.empty() ? "constant_force" : mech.springAssist.type;
                            sa["force_N"] = mech.springAssist.forceN;
                            m["springAssist"] = sa;
                        }
                    }
                    else if (mech.role == "flywheel" || mech.role == "intake")
                    {
                        m["flywheelInertia_kgm2"] = mech.flywheelInertiaKgm2;
                        m["rollerRadius_m"] = mech.rollerRadiusM;
                        m["rollerLength_m"] = mech.rollerLengthM;
                        if (mech.maxDiameterExpansionM > 1e-6)
                        {
                            m["maxDiameterExpansion_m"] = mech.maxDiameterExpansionM;
                        }
                        if (mech.expansionRefRpm > 1e-3)
                        {
                            m["expansionRefRpm"] = mech.expansionRefRpm;
                        }
                        m["spinAxis"] = { mech.spinAxis.x, mech.spinAxis.y, mech.spinAxis.z };
                        if (!mech.visualLink.empty())
                        {
                            m["visualLink"] = mech.visualLink;
                        }
                        if (std::abs(mech.mountOffsetM.x) > 1e-6 ||
                            std::abs(mech.mountOffsetM.y) > 1e-6 ||
                            std::abs(mech.mountOffsetM.z) > 1e-6)
                        {
                            m["mountOffset_m"] = { mech.mountOffsetM.x, mech.mountOffsetM.y, mech.mountOffsetM.z };
                        }
                    }

                    if (mech.actuatorType == "servo")
                    {
                        m["actuatorType"] = "servo";
                        nlohmann::json s;
                        s["preset"] = mech.servo.preset;
                        s["mode"] = mech.servo.mode;
                        s["pwmChannel"] = mech.servo.pwmChannel;
                        s["supplyVoltage_V"] = mech.servo.supplyVoltageV;
                        s["travelRange_deg"] = mech.servo.travelRangeDeg;
                        if (mech.servo.preset == "Custom")
                        {
                            nlohmann::json cs;
                            cs["nominalVoltage_V"] = mech.customServo.nominalVoltageV;
                            cs["stallTorque_kgcm"] = mech.customServo.stallTorqueKgCm;
                            cs["speed_secPer60Deg"] = mech.customServo.speedSecPer60Deg;
                            cs["stallCurrent_A"] = mech.customServo.stallCurrentA;
                            cs["freeCurrent_A"] = mech.customServo.freeCurrentA;
                            cs["travelRange_deg"] = mech.customServo.travelRangeDeg;
                            s["customServo"] = cs;
                        }
                        m["servo"] = s;
                    }
                }

                if (mech.actuatorType != "servo")
                {
                    m["motorPreset"] = mech.motorPreset;
                    if (mech.motorPreset == "Custom")
                    {
                        nlohmann::json cm;
                        cm["nominalVoltage_V"] = mech.customMotor.nominalVoltageV;
                        cm["stallTorque_Nm"] = mech.customMotor.stallTorqueNm;
                        cm["freeSpeed_rpm"] = mech.customMotor.freeSpeedRpm;
                        cm["stallCurrent_A"] = mech.customMotor.stallCurrentA;
                        cm["freeCurrent_A"] = mech.customMotor.freeCurrentA;
                        m["customMotor"] = cm;
                    }
                    m["statorCurrentLimit_A"] = mech.statorCurrentLimitA;
                    m["supplyCurrentLimit_A"] = mech.supplyCurrentLimitA;

                    if (!mech.controllers.empty())
                    {
                        nlohmann::json cArray = nlohmann::json::array();
                        for (const auto& ctrl : mech.controllers)
                        {
                            nlohmann::json c;
                            c["vendor"] = ctrl.vendor;
                            c["canId"] = ctrl.canId;
                            c["canBus"] = ctrl.canBus.empty() ? "rio" : ctrl.canBus;
                            c["inverted"] = ctrl.inverted;
                            c["role"] = ctrl.role.empty() ? "leader" : ctrl.role;
                            cArray.push_back(c);
                        }
                        m["controllers"] = cArray;
                    }
                }

                mechArray.push_back(m);
            }
            root["mechanisms"] = mechArray;
        }

        // 4. Couplings
        {
            nlohmann::json coupArray = nlohmann::json::array();
            for (const auto& coup : sidecar.couplings)
            {
                nlohmann::json c;
                c["name"] = coup.name;
                c["type"] = coup.type;

                if (coup.type == "power_coupling")
                {
                    nlohmann::json pc;
                    pc["transmissionType"] = coup.powerCoupling.transmissionType.empty() ? "gear" : coup.powerCoupling.transmissionType;
                    pc["masterJoint"] = coup.powerCoupling.masterJoint;
                    pc["slaveJoint"] = coup.powerCoupling.slaveJoint;
                    pc["ratio"] = coup.powerCoupling.ratio;
                    pc["inverted"] = coup.powerCoupling.inverted;
                    pc["efficiency"] = coup.powerCoupling.efficiency;
                    pc["backlashRad"] = coup.powerCoupling.backlashRad;
                    c["powerCoupling"] = pc;
                }
                else if (coup.type == "elevator_cascade")
                {
                    nlohmann::json csArray = nlohmann::json::array();
                    for (const auto& stage : coup.cascadeStages)
                    {
                        nlohmann::json cs;
                        cs["joint"] = stage.joint;
                        cs["multiplier"] = stage.multiplier;
                        csArray.push_back(cs);
                    }
                    c["cascadeStages"] = csArray;
                }
                else if (coup.type == "four_bar_loop")
                {
                    c["crankJoint"] = coup.fourBar.crankJoint;
                    c["couplerJoint"] = coup.fourBar.couplerJoint;
                    c["followerJoint"] = coup.fourBar.followerJoint;
                    c["closureParentLink"] = coup.fourBar.closureParentLink;
                    c["closureChildLink"] = coup.fourBar.closureChildLink;
                    c["closureParentAnchor_m"] = {
                        coup.fourBar.closureParentAnchorM.x,
                        coup.fourBar.closureParentAnchorM.y,
                        coup.fourBar.closureParentAnchorM.z
                    };
                    c["closureChildAnchor_m"] = {
                        coup.fourBar.closureChildAnchorM.x,
                        coup.fourBar.closureChildAnchorM.y,
                        coup.fourBar.closureChildAnchorM.z
                    };
                    c["closureAxis"] = {
                        coup.fourBar.closureAxis.x,
                        coup.fourBar.closureAxis.y,
                        coup.fourBar.closureAxis.z
                    };
                }

                coupArray.push_back(c);
            }
            root["couplings"] = coupArray;
        }

        // 5. Sensors
        {
            nlohmann::json sensorArray = nlohmann::json::array();
            for (const auto& sensorIn : sidecar.sensors)
            {
                // Serialize a normalized copy: stale fields from a previous
                // REV Through Bore route/mode must not be emitted, while
                // loader/DeviceSlotMap validation of files stays strict.
                SensorConfig sensor = sensorIn;
                sensor.NormalizeRevThroughBoreFields();
                nlohmann::json s;
                s["name"] = sensor.name;
                s["type"] = sensor.type;
                s["bus"] = sensor.bus.empty() ? "rio" : sensor.bus;

                if (sensor.canId > 0 || (sensor.bus != "analog" && sensor.bus != "rio" && sensor.type.find("imu") != std::string::npos) ||
                    sensor.type == "andymark_lidar3" || sensor.type == "laser_can")
                {
                    s["canId"] = sensor.canId;
                }

                bool isRevI2C = (sensor.type == "rev_through_bore" && sensor.bus.find("i2c") != std::string::npos);

                if (sensor.dioChannel > 0 || sensor.type == "limit_switch" || sensor.type == "beam_break" ||
                    (sensor.type == "rev_through_bore" && !isRevI2C && sensor.attachToControllerCanId == 0))
                {
                    s["dioChannel"] = sensor.dioChannel;
                }

                if (sensor.secondaryDioChannel > 0 ||
                    (sensor.type == "rev_through_bore" && !isRevI2C && sensor.attachToControllerCanId == 0 &&
                     sensor.customStringParams.count("encoderMode") &&
                     sensor.customStringParams.at("encoderMode") == "quadrature"))
                {
                    s["secondaryDioChannel"] = sensor.secondaryDioChannel;
                }

                if (sensor.i2cAddress > 0 || sensor.bus.find("i2c") != std::string::npos || sensor.type == "color_sensor")
                {
                    s["i2cAddress"] = sensor.i2cAddress;
                }

                if (sensor.analogChannel > 0 || sensor.bus == "analog" || sensor.type == "analog_input")
                {
                    s["analogChannel"] = sensor.analogChannel;
                }

                if (!sensor.parentLink.empty())
                {
                    s["parentLink"] = sensor.parentLink;
                }

                if (!sensor.targetJoint.empty())
                {
                    s["targetJoint"] = sensor.targetJoint;
                }

                if (glm::length(sensor.emitterM) > 1e-6 || glm::length(sensor.receiverM) > 1e-6)
                {
                    s["emitter_m"] = { sensor.emitterM.x, sensor.emitterM.y, sensor.emitterM.z };
                    s["receiver_m"] = { sensor.receiverM.x, sensor.receiverM.y, sensor.receiverM.z };
                }

                if (sensor.attachToControllerCanId > 0)
                {
                    s["attachToControllerCanId"] = sensor.attachToControllerCanId;
                }

                if (!sensor.limitDirection.empty())
                {
                    s["limitDirection"] = sensor.limitDirection;
                }

                if (sensor.type == "limit_switch" || sensor.type == "beam_break")
                {
                    s["normallyClosed"] = sensor.normallyClosed;
                }

                if (sensor.type == "limit_switch" || sensor.type == "analog_input" ||
                    sensor.type == "andymark_lidar3" || sensor.type == "laser_can")
                {
                    s["triggerMin"] = sensor.triggerMin;
                    s["triggerMax"] = sensor.triggerMax;
                }

                if (sensor.debounceTimeS > 0.0)
                {
                    s["debounceTime_s"] = sensor.debounceTimeS;
                }

                if (sensor.inverted)
                {
                    s["inverted"] = sensor.inverted;
                }

                if (std::abs(sensor.mountOffsetM.x) > 1e-6 ||
                    std::abs(sensor.mountOffsetM.y) > 1e-6 ||
                    std::abs(sensor.mountOffsetM.z) > 1e-6)
                {
                    s["mountOffset_m"] = { sensor.mountOffsetM.x, sensor.mountOffsetM.y, sensor.mountOffsetM.z };
                }

                if (std::abs(sensor.mountRotationQuat.w - 1.0) > 1e-6 ||
                    std::abs(sensor.mountRotationQuat.x) > 1e-6 ||
                    std::abs(sensor.mountRotationQuat.y) > 1e-6 ||
                    std::abs(sensor.mountRotationQuat.z) > 1e-6)
                {
                    s["mountRotation_quat"] = {
                        sensor.mountRotationQuat.w,
                        sensor.mountRotationQuat.x,
                        sensor.mountRotationQuat.y,
                        sensor.mountRotationQuat.z
                    };
                }

                if (sensor.type.find("imu") != std::string::npos)
                {
                    auto put = [&](const char* k, double v){ if (v != 0.0) s[k] = v; };
                    put("gyroWhiteNoiseDensity", sensor.gyroWhiteNoiseDensity);
                    put("gyroBiasInstability", sensor.gyroBiasInstability);
                    if (sensor.gyroBiasCorrelationTimeS != 300.0) s["gyroBiasCorrelationTimeS"] = sensor.gyroBiasCorrelationTimeS;
                    put("gyroInitialBiasStdDev", sensor.gyroInitialBiasStdDev);
                    put("gyroScaleFactorErrorPpm", sensor.gyroScaleFactorErrorPpm);
                    put("accelWhiteNoiseDensity", sensor.accelWhiteNoiseDensity);
                    put("accelBiasStdDev", sensor.accelBiasStdDev);
                    put("accelScaleFactorErrorPpm", sensor.accelScaleFactorErrorPpm);
                }

                if (sensor.type == "cancoder" || sensor.type == "rev_through_bore")
                {
                    s["sensorToMechanismRatio"] = sensor.sensorToMechanismRatio;
                    s["cpr"] = sensor.cpr;
                    s["offset_rad"] = sensor.offsetRad;
                    if (sensor.encoderPositionNoiseStdDevRot != 0.0) s["encoderPositionNoiseStdDevRot"] = sensor.encoderPositionNoiseStdDevRot;
                    if (sensor.encoderVelocityNoiseStdDevRps != 0.0) s["encoderVelocityNoiseStdDevRps"] = sensor.encoderVelocityNoiseStdDevRps;
                }

                if (!sensor.customNumericParams.empty())
                {
                    s["customNumericParams"] = sensor.customNumericParams;
                }

                if (!sensor.customStringParams.empty())
                {
                    s["customStringParams"] = sensor.customStringParams;
                }

                sensorArray.push_back(s);
            }
            root["sensors"] = sensorArray;
        }

        // 6. Mass Reconciliation Specification
        if (sidecar.massReconciliation.enabled)
        {
            nlohmann::json mr;
            mr["linkMassMultiplier"] = sidecar.massReconciliation.linkMassMultiplier;

            nlohmann::json ub;
            ub["targetLink"] = sidecar.massReconciliation.unmodeledBallast.targetLink.empty() ?
                "base_link" : sidecar.massReconciliation.unmodeledBallast.targetLink;
            ub["mass_kg"] = sidecar.massReconciliation.unmodeledBallast.massKg;
            ub["offset_m"] = {
                sidecar.massReconciliation.unmodeledBallast.offsetM.x,
                sidecar.massReconciliation.unmodeledBallast.offsetM.y,
                sidecar.massReconciliation.unmodeledBallast.offsetM.z
            };
            mr["unmodeledBallast"] = ub;

            if (!sidecar.massReconciliation.linkMassOverrides.empty())
            {
                nlohmann::json overridesObj = nlohmann::json::object();
                for (const auto& [linkName, mass] : sidecar.massReconciliation.linkMassOverrides)
                {
                    if (mass > 0.0)
                    {
                        overridesObj[linkName] = mass;
                    }
                }
                if (!overridesObj.empty())
                {
                    mr["linkMassOverrides"] = overridesObj;
                }
            }

            root["massReconciliation"] = mr;
        }

        // 7. Joint Overrides (Hardstop Limits, Compliance Springs, Parenting & Anchor Origin)
        if (!sidecar.jointOverrides.empty())
        {
            nlohmann::json joJson = nlohmann::json::object();
            for (const auto& [jointName, ov] : sidecar.jointOverrides)
            {
                nlohmann::json item = nlohmann::json::object();
                if (ov.hasLimitOverride)
                {
                    item["hasLimits"] = ov.hasLimits;
                    item["lower"] = ov.lower;
                    item["upper"] = ov.upper;
                    item["unit"] = ov.unit;
                }
                if (!ov.parentLink.empty())
                {
                    item["parentLink"] = ov.parentLink;
                }
                if (ov.hasOriginOverride)
                {
                    item["origin_m"] = { ov.originM.x, ov.originM.y, ov.originM.z };
                }
                if (!item.empty())
                {
                    joJson[jointName] = item;
                }
            }
            if (!joJson.empty())
            {
                root["jointOverrides"] = joJson;
            }
        }

        // 8. Bumpers (Parametric Collision Geometry & Mass)
        if (sidecar.bumpers.enabled)
        {
            nlohmann::json bJson;
            bJson["enabled"] = sidecar.bumpers.enabled;
            if (!sidecar.bumpers.targetLink.empty())
            {
                bJson["targetLink"] = sidecar.bumpers.targetLink;
            }
            bJson["shape"] = sidecar.bumpers.shape;
            bJson["length_m"] = sidecar.bumpers.lengthM;
            bJson["width_m"] = sidecar.bumpers.widthM;
            bJson["height_m"] = sidecar.bumpers.heightM;
            bJson["thickness_m"] = sidecar.bumpers.thicknessM;
            bJson["offset_m"] = {
                sidecar.bumpers.offsetM.x,
                sidecar.bumpers.offsetM.y,
                sidecar.bumpers.offsetM.z
            };
            bJson["mass_kg"] = sidecar.bumpers.massKg;
            bJson["material"] = sidecar.bumpers.material;
            bJson["color"] = sidecar.bumpers.color;
            if (sidecar.bumpers.shape == "u_shape")
            {
                bJson["cutoutWidth_m"] = sidecar.bumpers.cutoutWidthM;
            }
            root["bumpers"] = bJson;
        }

        // 9. Rollers (Schema v1.1)
        if (!sidecar.rollers.empty())
        {
            nlohmann::json rArray = nlohmann::json::array();
            for (const auto& r : sidecar.rollers)
            {
                nlohmann::json rJson;
                rJson["name"] = r.name;
                rJson["link"] = r.link;
                rJson["mechanism"] = r.mechanism;
                if (!r.targetJoint.empty())
                {
                    rJson["targetJoint"] = r.targetJoint;
                }
                rJson["axisLocal"] = { r.axisLocal.x, r.axisLocal.y, r.axisLocal.z };
                rJson["centerLocal_m"] = { r.centerLocalM.x, r.centerLocalM.y, r.centerLocalM.z };
                if (std::abs(r.mountOffsetM.x) > 1e-6 || std::abs(r.mountOffsetM.y) > 1e-6 || std::abs(r.mountOffsetM.z) > 1e-6)
                {
                    rJson["mountOffset_m"] = { r.mountOffsetM.x, r.mountOffsetM.y, r.mountOffsetM.z };
                }
                rJson["radius_m"] = r.radiusM;
                rJson["length_m"] = r.lengthM;
                if (r.maxDiameterExpansionM > 1e-6)
                {
                    rJson["maxDiameterExpansion_m"] = r.maxDiameterExpansionM;
                }
                if (r.expansionRefRpm > 1e-3)
                {
                    rJson["expansionRefRpm"] = r.expansionRefRpm;
                }
                if (r.coreRadiusM > 1e-6)
                {
                    rJson["coreRadius_m"] = r.coreRadiusM;
                }
                rJson["surface"] = r.surface;
                rJson["rigid"] = r.rigid;
                rJson["complianceK"] = r.complianceK;
                if (std::abs(r.speedRatio - 1.0) > 1e-4)
                {
                    rJson["speedRatio"] = r.speedRatio;
                }
                if (r.inverted)
                {
                    rJson["inverted"] = true;
                }
                rArray.push_back(rJson);
            }
            root["rollers"] = rArray;
        }

        // 10. Collision Overrides (Schema v1.1)
        if (!sidecar.collisionOverrides.empty())
        {
            nlohmann::json coArray = nlohmann::json::array();
            for (const auto& co : sidecar.collisionOverrides)
            {
                nlohmann::json coJson;
                coJson["link"] = co.link;
                coJson["mode"] = co.mode;
                if (!co.excludeBodies.empty())
                {
                    coJson["excludeBodies"] = co.excludeBodies;
                }
                if (!co.extra.empty())
                {
                    nlohmann::json extraArray = nlohmann::json::array();
                    for (const auto& col : co.extra)
                    {
                        extraArray.push_back(SerializeColliderDefinition(col, false));
                    }
                    coJson["extra"] = extraArray;
                }
                coArray.push_back(coJson);
            }
            root["collisionOverrides"] = coArray;
        }

        // 11. Ball Path (Schema v1.1)
        if (!sidecar.ballPath.waypointsM.empty())
        {
            nlohmann::json bpJson;
            bpJson["pieceSpec"] = sidecar.ballPath.pieceSpec;
            nlohmann::json wpArray = nlohmann::json::array();
            for (const auto& wp : sidecar.ballPath.waypointsM)
            {
                wpArray.push_back({ wp.x, wp.y, wp.z });
            }
            bpJson["waypoints_m"] = wpArray;
            bpJson["expectedBeamBreaks"] = sidecar.ballPath.expectedBeamBreaks;
            bpJson["exitMechanism"] = sidecar.ballPath.exitMechanism;
            root["ballPath"] = bpJson;
        }

        // 12. Manifest Overrides (Schema v1.1)
        if (!sidecar.manifestOverrides.links.empty())
        {
            nlohmann::json moJson;
            nlohmann::json linksArray = nlohmann::json::array();
            for (const auto& lo : sidecar.manifestOverrides.links)
            {
                if (lo.removedColliders.empty() && lo.modifiedColliders.empty())
                {
                    continue;
                }
                nlohmann::json lj;
                lj["name"] = lo.name;
                if (!lo.removedColliders.empty())
                {
                    lj["removedColliders"] = lo.removedColliders;
                }
                if (!lo.modifiedColliders.empty())
                {
                    nlohmann::json mcArray = nlohmann::json::array();
                    for (const auto& col : lo.modifiedColliders)
                    {
                        mcArray.push_back(SerializeColliderDefinition(col, true));
                    }
                    lj["modifiedColliders"] = mcArray;
                }
                linksArray.push_back(lj);
            }
            if (!linksArray.empty())
            {
                moJson["links"] = linksArray;
                root["manifestOverrides"] = moJson;
            }
        }

        // 13. Nets / flexible covers (ordered anchor stations)
        if (!sidecar.nets.empty())
        {
            auto serializeAnchor = [](const NetAnchorConfig& anchor) {
                nlohmann::json aj;
                aj["link"] = anchor.link;
                aj["point_m"] = { anchor.pointM.x, anchor.pointM.y, anchor.pointM.z };
                return aj;
            };
            nlohmann::json netsArray = nlohmann::json::array();
            for (const auto& net : sidecar.nets)
            {
                nlohmann::json nj;
                nj["name"] = net.name;
                nj["enabled"] = net.enabled;
                nj["segmentsPerSpan"] = net.segmentsPerSpan;
                nj["thickness_m"] = net.thicknessM;
                nj["sag_m"] = net.sagM;
                nj["material"] = net.material;
                nlohmann::json stationsArray = nlohmann::json::array();
                for (const auto& station : net.stations)
                {
                    nlohmann::json sj;
                    sj["name"] = station.name;
                    sj["left"] = serializeAnchor(station.left);
                    sj["right"] = serializeAnchor(station.right);
                    stationsArray.push_back(sj);
                }
                nj["stations"] = stationsArray;
                netsArray.push_back(nj);
            }
            root["nets"] = netsArray;
        }

        // 14. Cameras & Vision
        if (!sidecar.cameras.empty())
        {
            nlohmann::json camsArray = nlohmann::json::array();
            for (const auto& cam : sidecar.cameras)
            {
                nlohmann::json cj;
                cj["name"] = cam.name;
                cj["enabled"] = cam.enabled;
                cj["cameraKind"] = cam.cameraKind;
                cj["hardwarePreset"] = cam.hardwarePreset;
                cj["systemcoreUsbPort"] = cam.systemcoreUsbPort;
                cj["ntTableName"] = cam.ntTableName;
                if (!cam.parentLink.empty()) cj["parentLink"] = cam.parentLink;
                cj["mountOffset_m"] = { cam.mountOffsetM.x, cam.mountOffsetM.y, cam.mountOffsetM.z };
                cj["mountRotationQuat"] = { cam.mountRotationQuat.w, cam.mountRotationQuat.x, cam.mountRotationQuat.y, cam.mountRotationQuat.z };
                cj["targetFps"] = cam.targetFps;
                cj["activePipeline"] = cam.activePipeline;

                nlohmann::json ij;
                ij["widthPx"] = cam.intrinsics.widthPx;
                ij["heightPx"] = cam.intrinsics.heightPx;
                ij["fx"] = cam.intrinsics.fx;
                ij["fy"] = cam.intrinsics.fy;
                ij["cx"] = cam.intrinsics.cx;
                ij["cy"] = cam.intrinsics.cy;
                ij["horizontalFovDeg"] = cam.intrinsics.horizontalFovDeg;
                ij["verticalFovDeg"] = cam.intrinsics.verticalFovDeg;
                ij["k1"] = cam.intrinsics.k1;
                ij["k2"] = cam.intrinsics.k2;
                ij["k3"] = cam.intrinsics.k3;
                ij["p1"] = cam.intrinsics.p1;
                ij["p2"] = cam.intrinsics.p2;
                cj["intrinsics"] = ij;

                nlohmann::json oj;
                oj["shutterMode"] = cam.optics.shutterMode;
                oj["rollingShutterReadoutS"] = cam.optics.rollingShutterReadoutS;
                oj["exposureTimeMs"] = cam.optics.exposureTimeMs;
                oj["gain"] = cam.optics.gain;
                oj["blackLevel"] = cam.optics.blackLevel;
                oj["sensorNoiseStdDev"] = cam.optics.sensorNoiseStdDev;
                oj["bloomIntensity"] = cam.optics.bloomIntensity;
                oj["latencyPreset"] = cam.optics.latencyPreset;
                oj["extraPipelineDelayMs"] = cam.optics.extraPipelineDelayMs;
                oj["latencyJitterMs"] = cam.optics.latencyJitterMs;
                oj["frameDropPct"] = cam.optics.frameDropPct;
                cj["optics"] = oj;

                if (!cam.pipelines.empty())
                {
                    nlohmann::json pArray = nlohmann::json::array();
                    for (const auto& pipe : cam.pipelines)
                    {
                        nlohmann::json pj;
                        pj["index"] = pipe.index;
                        pj["name"] = pipe.name;
                        pj["type"] = pipe.type;
                        pj["jsonDumpEnabled"] = pipe.jsonDumpEnabled;
                        pj["tagFamily"] = pipe.tagFamily;
                        pj["decimate"] = pipe.decimate;
                        pj["enableMegaTag2"] = pipe.enableMegaTag2;
                        pj["imuMode"] = pipe.imuMode;
                        if (!pipe.targetClasses.empty()) pj["targetClasses"] = pipe.targetClasses;
                        pj["minAreaPct"] = pipe.minAreaPct;
                        pj["maxAreaPct"] = pipe.maxAreaPct;
                        pj["hsvMin"] = { pipe.hsvMin[0], pipe.hsvMin[1], pipe.hsvMin[2] };
                        pj["hsvMax"] = { pipe.hsvMax[0], pipe.hsvMax[1], pipe.hsvMax[2] };
                        pj["cropRect"] = { pipe.cropRect[0], pipe.cropRect[1], pipe.cropRect[2], pipe.cropRect[3] };
                        if (!pipe.modelPath.empty()) pj["modelPath"] = pipe.modelPath;
                        if (!pipe.labelsPath.empty()) pj["labelsPath"] = pipe.labelsPath;
                        pj["confidenceThreshold"] = pipe.confidenceThreshold;
                        pj["nmsIouThreshold"] = pipe.nmsIouThreshold;
                        pj["erosionSteps"] = pipe.erosionSteps;
                        pj["dilationSteps"] = pipe.dilationSteps;
                        pj["minAspectRatio"] = pipe.minAspectRatio;
                        pj["maxAspectRatio"] = pipe.maxAspectRatio;
                        pj["minFullness"] = pipe.minFullness;
                        pj["sortMode"] = pipe.sortMode;
                        pArray.push_back(pj);
                    }
                    cj["pipelines"] = pArray;
                }
                camsArray.push_back(cj);
            }
            root["cameras"] = camsArray;
        }

        return root;
    }

    std::string RobotSidecarSerializer::SerializeToString(const RobotSidecar& sidecar, int indent)
    {
        nlohmann::json j = SerializeToJson(sidecar);
        return j.dump(indent);
    }

    bool RobotSidecarSerializer::SerializeToFile(const RobotSidecar& sidecar, const std::string& filepath, int indent)
    {
        // Atomic write: serialize to a temp file in the same directory,
        // then rename over the target so a crash cannot truncate it.
        const std::string tempPath = filepath + ".tmp";
        {
            std::ofstream outFile(tempPath, std::ios::trunc);
            if (!outFile.is_open())
            {
                return false;
            }
            outFile << SerializeToString(sidecar, indent) << "\n";
            outFile.flush();
            if (!outFile.good())
            {
                outFile.close();
                std::error_code ec;
                std::filesystem::remove(tempPath, ec);
                return false;
            }
        }
        std::error_code ec;
        std::filesystem::rename(tempPath, filepath, ec);
        if (ec)
        {
            // Windows rename cannot replace an existing file.
            std::filesystem::remove(filepath, ec);
            ec.clear();
            std::filesystem::rename(tempPath, filepath, ec);
        }
        if (ec)
        {
            std::error_code cleanupEc;
            std::filesystem::remove(tempPath, cleanupEc);
            return false;
        }
        return true;
    }
}
