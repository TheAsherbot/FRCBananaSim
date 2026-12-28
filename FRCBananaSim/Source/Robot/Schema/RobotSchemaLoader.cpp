/**
 * @file RobotSchemaLoader.cpp
 * @brief Implementation of RobotSchemaLoader JSON deserialization, validation, and coordinate math.
 */

#include "Robot/Schema/RobotSchemaLoader.h"
#include <nlohmann/json.hpp>
#include <fstream>
#include <filesystem>
#include <iostream>
#include <cmath>
#include <cctype>

namespace FRCBananaSim::Robot::Schema
{
    static glm::dvec3 ParseOptionalVec3(const nlohmann::json& parent, const std::string& key,
        const glm::dvec3& defaultValue = { 0.0, 0.0, 0.0 })
    {
        if (parent.is_object() && parent.contains(key))
        {
            const auto& node = parent[key];
            if (node.is_array() && node.size() >= 3)
            {
                return glm::dvec3(
                    node[0].get<double>(),
                    node[1].get<double>(),
                    node[2].get<double>()
                );
            }
        }
        return defaultValue;
    }

    static glm::dquat ParseOptionalQuat(const nlohmann::json& parent, const std::string& key,
        const glm::dquat& defaultValue = { 1.0, 0.0, 0.0, 0.0 })
    {
        if (parent.is_object() && parent.contains(key))
        {
            const auto& node = parent[key];
            if (node.is_array() && node.size() >= 4)
            {
                return glm::dquat(
                    node[0].get<double>(),
                    node[1].get<double>(),
                    node[2].get<double>(),
                    node[3].get<double>()
                );
            }
        }
        return defaultValue;
    }

    static glm::dvec3 ParseVec3(const nlohmann::json& node, const glm::dvec3& defaultValue = { 0.0, 0.0, 0.0 })
    {
        if (node.is_array() && node.size() >= 3)
        {
            return glm::dvec3(
                node[0].get<double>(),
                node[1].get<double>(),
                node[2].get<double>()
            );
        }
        return defaultValue;
    }

    /**
     * @brief Parses a single collider JSON node from manifest links, extra overrides, or modifiedColliders.
     */
    static ColliderDefinition ParseColliderDefinition(
        const nlohmann::json& cNode,
        const std::string& defaultMaterial,
        const std::string& defaultSource)
    {
        ColliderDefinition col;
        col.name = cNode.value("name", "");
        col.type = cNode.value("type", "box");
        col.originM = ParseOptionalVec3(cNode, "origin_m");
        col.rotationQuat = ParseOptionalQuat(cNode, "rotation_quat");
        col.dimensionsM = ParseOptionalVec3(cNode, "dimensions_m");
        col.material = cNode.value("material", defaultMaterial);
        col.roles.clear();
        if (cNode.contains("roles") && cNode["roles"].is_array())
        {
            for (const auto& rNode : cNode["roles"])
            {
                if (rNode.is_string())
                {
                    col.roles.push_back(rNode.get<std::string>());
                }
            }
        }
        if (col.roles.empty() && !col.name.empty())
        {
            // Support CAD export naming suffixes (e.g. "Turret_Plate__ignore_ball")
            // when explicit "roles" array is omitted or empty in manifest/override JSON.
            static constexpr const char* kRoleSuffixTokens[] = {
                "ball_guide", "roller_housing", "ignore_ball", "ignore_ground", "ignore_field", "bumper"
            };
            for (const char* roleToken : kRoleSuffixTokens)
            {
                const std::string tag = std::string("__") + roleToken;
                size_t pos = 0;
                while ((pos = col.name.find(tag, pos)) != std::string::npos)
                {
                    const size_t end = pos + tag.size();
                    const bool boundaryOk = (end == col.name.size())
                        || !std::isalnum(static_cast<unsigned char>(col.name[end]));
                    if (boundaryOk)
                    {
                        col.roles.push_back(roleToken);
                        break;
                    }
                    pos = end;
                }
            }
        }
        col.source = cNode.value("source", defaultSource);
        col.radiusM = cNode.value("radius_m", 0.0);
        col.sweepAngleDeg = cNode.value("sweep_angle_deg", 0.0);
        col.startAngleDeg = cNode.value("start_angle_deg", 0.0);
        col.widthM = cNode.value("width_m", 0.0);
        col.thicknessM = cNode.value("thickness_m", 0.00635);
        if (cNode.contains("axis") && cNode["axis"].is_array() && cNode["axis"].size() >= 3)
        {
            col.axis = { cNode["axis"][0].get<double>(), cNode["axis"][1].get<double>(), cNode["axis"][2].get<double>() };
        }
        if (cNode.contains("points_m") && cNode["points_m"].is_array())
        {
            for (const auto& ptNode : cNode["points_m"])
            {
                if (ptNode.is_array() && ptNode.size() >= 3)
                {
                    col.pointsM.emplace_back(ptNode[0].get<double>(), ptNode[1].get<double>(), ptNode[2].get<double>());
                }
            }
        }
        col.roles = col.GetNormalizedFlags();
        return col;
    }

    static glm::dquat ParseQuat(const nlohmann::json& node, const glm::dquat& defaultValue = { 1.0, 0.0, 0.0, 0.0 })
    {
        if (node.is_array() && node.size() >= 4)
        {
            return glm::dquat(
                node[0].get<double>(),
                node[1].get<double>(),
                node[2].get<double>(),
                node[3].get<double>()
            );
        }
        return defaultValue;
    }

    RobotSchemaLoader::RobotSchemaLoader()
    {}

    bool RobotSchemaLoader::LoadRobot(const std::string& manifestPath, const std::string& sidecarPath, const std::string& materialsPath, const std::string& calibratedPath)
    {
        ClearDiagnostics();
        calibrationOverlay.Clear();
        baseSourceHashes = Calibration::CalibrationSourceHashes{};

        if (!LoadManifestFromFile(manifestPath))
   
        {
            return false;
        }

        std::filesystem::path mPath(manifestPath);
        std::filesystem::path dir = mPath.has_parent_path() ? mPath.parent_path() : std::filesystem::current_path();

        // Infer sidecar path if omitted
        std::string resolvedSidecar = sidecarPath;
        if (resolvedSidecar.empty())
        {
            std::filesystem::path autoSidecar = dir / "sidecar.json";
            if (std::filesystem::exists(autoSidecar))
            {
                resolvedSidecar = autoSidecar.string();
            }
        }

        if (!resolvedSidecar.empty())
        {
            if (!LoadSidecarFromFile(resolvedSidecar))
            {
                return false;
            }
        }
        else
        {
            warnings.push_back("No sidecar.json specified or found in manifest directory: " + dir.string());
        }

        // Infer materials path if omitted
        std::string resolvedMaterials = materialsPath;
        if (resolvedMaterials.empty())
        {
            std::filesystem::path localMat = dir / "materials.json";
            std::filesystem::path configMat = "FRCBananaSim/Resources/Config/materials.json";

            if (std::filesystem::exists(localMat))
            {
                resolvedMaterials = localMat.string();
            }
            else if (std::filesystem::exists(configMat))
            {
                resolvedMaterials = configMat.string();
            }
        }

        if (!resolvedMaterials.empty())
        {
            LoadMaterialsFromFile(resolvedMaterials);
        }

        // Compute base digests BEFORE applying any calibrated.json overlay
        baseSourceHashes = Calibration::CalibrationOverlay::ComputeSourceHashes(manifest, sidecar, materialLibrary);

        // Optional non-destructive calibration overlay (<manifest_dir>/calibrated.json)
        std::string resolvedCalibrated = calibratedPath;
        if (resolvedCalibrated.empty())
        {
            std::filesystem::path autoCal = dir / "calibrated.json";
            if (std::filesystem::exists(autoCal))
            {
                resolvedCalibrated = autoCal.string();
            }
        }
        if (!resolvedCalibrated.empty())
        {
            std::string calErr;
            if (calibrationOverlay.LoadFromFile(resolvedCalibrated, &calErr))
            {
                for (const auto& st : calibrationOverlay.EvaluateStatuses(baseSourceHashes))
                {
                    if (st.present && st.stale)
                    {
                        warnings.push_back("Calibration for '" + st.subsystem + "' is stale (" + st.message + ") and will be skipped.");
                    }
                }
                calibrationOverlay.ApplyToMaterialLibrary(materialLibrary, baseSourceHashes);
            }
            else
            {
                warnings.push_back("Ignoring unreadable calibrated.json (" + resolvedCalibrated + "): " + calErr);
            }
        }

        return Validate();
    }

    bool RobotSchemaLoader::LoadRobotFromStrings(std::string_view manifestJson, std::string_view sidecarJson, std::string_view materialsJson)
    {
        ClearDiagnostics();
        calibrationOverlay.Clear();
        baseSourceHashes = Calibration::CalibrationSourceHashes{};
        try
        {
            nlohmann::json mJson = nlohmann::json::parse(manifestJson);
            if (!LoadManifestFromJson(mJson))
            {
                return false;
            }

            if (!sidecarJson.empty())
            {
                nlohmann::json sJson = nlohmann::json::parse(sidecarJson);
                if (!LoadSidecarFromJson(sJson))
                {
                    return false;
                }
            }

            if (!materialsJson.empty())
            {
                nlohmann::json matJson = nlohmann::json::parse(materialsJson);
                materialLibrary.LoadFromJson(matJson);
            }

            baseSourceHashes = Calibration::CalibrationOverlay::ComputeSourceHashes(manifest, sidecar, materialLibrary);
            return Validate();
        }
        catch (const std::exception& e)
        {
            errors.push_back(std::string("Exception parsing JSON strings: ") + e.what());
            return false;
        }
    }

    bool RobotSchemaLoader::LoadManifestFromFile(const std::string& filepath)
    {
        std::ifstream file(filepath);
        if (!file.is_open())
        {
            errors.push_back("Failed to open manifest file: " + filepath);
            return false;
        }

        try
        {
            nlohmann::json json;
            file >> json;
            return LoadManifestFromJson(json);
        }
        catch (const std::exception& e)
        {
            errors.push_back("Exception parsing manifest JSON (" + filepath + "): " + e.what());
            return false;
        }
    }

    bool RobotSchemaLoader::LoadManifestFromJson(const nlohmann::json& json)
    {
        manifest = RobotManifest{};

        manifest.schemaVersion = json.value("schemaVersion", "1.0.0");
        manifest.robotName = json.value("robotName", "");
        if (json.contains("units") && json["units"].is_string())
        {
            manifest.units = json["units"].get<std::string>();
        }
        else
        {
            manifest.units = "SI";
        }
        manifest.coordinateSystem = json.value("coordinateSystem", "NWU");

        if (json.contains("massSummary"))
        {
            const auto& ms = json["massSummary"];
            manifest.massSummary.totalMassKg = ms.value("totalMass_kg", 0.0);
            manifest.massSummary.centerOfMassM = ParseOptionalVec3(ms, "centerOfMass_m");
        }

        // Links
        if (json.contains("links") && json["links"].is_array())
        {
            for (const auto& lNode : json["links"])
            {
                LinkDefinition link;
                link.name = lNode.value("name", "");
                link.isRoot = lNode.value("isRoot", false);
                link.massKg = lNode.value("mass_kg", 0.0);
                link.centerOfMassM = ParseOptionalVec3(lNode, "centerOfMass_m");
                link.material = lNode.value("material", "");
                link.visualMesh = lNode.value("visualMesh", "");

                if (lNode.contains("inertiaTensor_kgm2"))
                {
                    const auto& it = lNode["inertiaTensor_kgm2"];
                    link.inertiaTensor.ixx = it.value("ixx", 0.0);
                    link.inertiaTensor.iyy = it.value("iyy", 0.0);
                    link.inertiaTensor.izz = it.value("izz", 0.0);
                    link.inertiaTensor.ixy = it.value("ixy", 0.0);
                    link.inertiaTensor.ixz = it.value("ixz", 0.0);
                    link.inertiaTensor.iyz = it.value("iyz", 0.0);
                }

                // Schema v1.1 Per-body records
                if (lNode.contains("bodies") && lNode["bodies"].is_array())
                {
                    for (const auto& bNode : lNode["bodies"])
                    {
                        BodyDefinition body;
                        body.name = bNode.value("name", "");
                        body.occurrence = bNode.value("occurrence", "");
                        body.material = bNode.value("material", link.material);
                        body.massKg = bNode.value("mass_kg", 0.0);
                        body.meshNode = bNode.value("meshNode", "");
                        body.isProxy = bNode.value("isProxy", false);
                        if (bNode.contains("aabb_m") && bNode["aabb_m"].is_array() && bNode["aabb_m"].size() >= 2)
                        {
                            auto minN = bNode["aabb_m"][0];
                            auto maxN = bNode["aabb_m"][1];
                            if (minN.is_array() && minN.size() >= 3 && maxN.is_array() && maxN.size() >= 3)
                            {
                                body.aabbM.first = { minN[0].get<double>(), minN[1].get<double>(), minN[2].get<double>() };
                                body.aabbM.second = { maxN[0].get<double>(), maxN[1].get<double>(), maxN[2].get<double>() };
                            }
                        }
                        link.bodies.push_back(body);
                    }
                }

                auto parseColliderNode = [&](const nlohmann::json& cNode)
                {
                    link.colliders.push_back(ParseColliderDefinition(cNode, link.material, ""));
                };

                if (lNode.contains("colliders") && lNode["colliders"].is_array())
                {
                    for (const auto& cNode : lNode["colliders"])
                    {
                        parseColliderNode(cNode);
                    }
                }
                else if (lNode.contains("collisionGeometry") && lNode["collisionGeometry"].is_array())
                {
                    for (const auto& cNode : lNode["collisionGeometry"])
                    {
                        parseColliderNode(cNode);
                    }
                }

                manifest.links.push_back(link);
            }
        }

        // Joints
        if (json.contains("joints") && json["joints"].is_array())
        {
            for (const auto& jNode : json["joints"])
            {
                JointDefinition joint;
                joint.name = jNode.value("name", "");
                joint.type = jNode.value("type", "revolute");
                joint.parentLink = jNode.value("parentLink", "");
                joint.childLink = jNode.value("childLink", "");
                joint.originM = ParseOptionalVec3(jNode, "origin_m");
                joint.axis = ParseOptionalVec3(jNode, "axis", glm::dvec3(0.0, 0.0, 1.0));

                if (jNode.contains("limits"))
                {
                    const auto& lim = jNode["limits"];
                    joint.limits.hasLimits = lim.value("hasLimits", false);
                    joint.limits.lower = lim.value("lower", 0.0);
                    joint.limits.upper = lim.value("upper", 0.0);
                    joint.limits.unit = lim.value("unit", "rad");
                }

                manifest.joints.push_back(joint);
            }
        }

        return true;
    }

    bool RobotSchemaLoader::LoadSidecarFromFile(const std::string& filepath)
    {
        std::ifstream file(filepath);
        if (!file.is_open())
        {
            errors.push_back("Failed to open sidecar file: " + filepath);
            return false;
        }

        try
        {
            nlohmann::json json;
            file >> json;
            return LoadSidecarFromJson(json);
        }
        catch (const std::exception& e)
        {
            errors.push_back("Exception parsing sidecar JSON (" + filepath + "): " + e.what());
            return false;
        }
    }

    bool RobotSchemaLoader::LoadSidecarFromJson(const nlohmann::json& json)
    {
        sidecar = RobotSidecar{};

        sidecar.schemaVersion = json.value("schemaVersion", "1.0.0");
        sidecar.targetManifest = json.value("targetManifest", "manifest.json");

        // Electrical
        if (json.contains("electrical"))
        {
            const auto& el = json["electrical"];
            sidecar.electrical.openCircuitVoltageV = el.value("openCircuitVoltage_V", 12.6);
            sidecar.electrical.internalResistanceOhm = el.value("internalResistance_Ohm", 0.023);
            sidecar.electrical.quiescentCurrentA = el.value("quiescentCurrent_A", 1.5);
            sidecar.electrical.brownoutWarningV = el.value("brownoutWarning_V", 6.8);
            sidecar.electrical.brownoutShutoffV = el.value("brownoutShutoff_V", 6.3);
            sidecar.electrical.brownoutRecoveryV = el.value("brownoutRecovery_V", 7.5);
            sidecar.electrical.regulatedRailVoltageV = el.contains("regulatedRailVoltage_V")
                ? el.value("regulatedRailVoltage_V", 6.0)
                : el.value("servoRailVoltage_V", 6.0);
            sidecar.electrical.regulatedRailCurrentLimitA = el.contains("regulatedRailCurrentLimit_A")
                ? el.value("regulatedRailCurrentLimit_A", 2.2)
                : el.value("servoRailCurrentLimit_A", 2.2);
            sidecar.electrical.regulatedRailEfficiency = el.contains("regulatedRailEfficiency")
                ? el.value("regulatedRailEfficiency", 0.88)
                : el.value("servoRailBuckEfficiency", 0.88);
        }

        // Swerve
        if (json.contains("swerve"))
        {
            const auto& sw = json["swerve"];
            sidecar.swerve.chassisLink = sw.value("chassisLink", "base_link");
            sidecar.swerve.driveMotorPreset = sw.value("driveMotorPreset", "KrakenX60");
            sidecar.swerve.steerMotorPreset = sw.value("steerMotorPreset", "KrakenX44");
            sidecar.swerve.driveGearRatio = sw.value("driveGearRatio", 5.27);
            sidecar.swerve.steerGearRatio = sw.value("steerGearRatio", 26.0909);
            sidecar.swerve.driveEfficiency = sw.value("driveEfficiency", 0.96);
            sidecar.swerve.steerEfficiency = sw.value("steerEfficiency", 0.92);
            sidecar.swerve.wheelRadiusM = sw.value("wheelRadius_m", 0.0508);
            sidecar.swerve.driveStatorLimitA = sw.value("driveStatorLimit_A", 60.0);
            sidecar.swerve.driveSupplyLimitA = sw.value("driveSupplyLimit_A", 40.0);
            sidecar.swerve.steerStatorLimitA = sw.value("steerStatorLimit_A", 40.0);
            sidecar.swerve.steerSupplyLimitA = sw.value("steerSupplyLimit_A", 30.0);
            sidecar.swerve.driveActuatorType = sw.value("driveActuatorType", "motor");
            sidecar.swerve.steerActuatorType = sw.value("steerActuatorType", "motor");
            sidecar.swerve.driveServoPreset = sw.value("driveServoPreset", "GoBildaSpeed");
            sidecar.swerve.steerServoPreset = sw.value("steerServoPreset", "GoBildaTorque");
            if (sw.contains("customDriveMotor") && sw["customDriveMotor"].is_object())
            {
                const auto& cm = sw["customDriveMotor"];
                sidecar.swerve.customDriveMotor.nominalVoltageV = cm.value("nominalVoltage_V", 12.0);
                sidecar.swerve.customDriveMotor.stallTorqueNm = cm.value("stallTorque_Nm", 5.0);
                sidecar.swerve.customDriveMotor.freeSpeedRpm = cm.value("freeSpeed_rpm", 6000.0);
                sidecar.swerve.customDriveMotor.stallCurrentA = cm.value("stallCurrent_A", 250.0);
                sidecar.swerve.customDriveMotor.freeCurrentA = cm.value("freeCurrent_A", 2.0);
            }
            if (sw.contains("customSteerMotor") && sw["customSteerMotor"].is_object())
            {
                const auto& cm = sw["customSteerMotor"];
                sidecar.swerve.customSteerMotor.nominalVoltageV = cm.value("nominalVoltage_V", 12.0);
                sidecar.swerve.customSteerMotor.stallTorqueNm = cm.value("stallTorque_Nm", 5.0);
                sidecar.swerve.customSteerMotor.freeSpeedRpm = cm.value("freeSpeed_rpm", 6000.0);
                sidecar.swerve.customSteerMotor.stallCurrentA = cm.value("stallCurrent_A", 250.0);
                sidecar.swerve.customSteerMotor.freeCurrentA = cm.value("freeCurrent_A", 2.0);
            }
            if (sw.contains("customDriveServo") && sw["customDriveServo"].is_object())
            {
                const auto& cs = sw["customDriveServo"];
                sidecar.swerve.customDriveServo.nominalVoltageV = cs.value("nominalVoltage_V", 6.0);
                sidecar.swerve.customDriveServo.stallTorqueKgCm = cs.value("stallTorque_kgcm", 20.0);
                sidecar.swerve.customDriveServo.speedSecPer60Deg = cs.value("speed_secPer60Deg", 0.10);
                sidecar.swerve.customDriveServo.stallCurrentA = cs.value("stallCurrent_A", 2.5);
                sidecar.swerve.customDriveServo.freeCurrentA = cs.value("freeCurrent_A", 0.15);
                sidecar.swerve.customDriveServo.travelRangeDeg = cs.value("travelRange_deg", 300.0);
            }
            if (sw.contains("customSteerServo") && sw["customSteerServo"].is_object())
            {
                const auto& cs = sw["customSteerServo"];
                sidecar.swerve.customSteerServo.nominalVoltageV = cs.value("nominalVoltage_V", 6.0);
                sidecar.swerve.customSteerServo.stallTorqueKgCm = cs.value("stallTorque_kgcm", 20.0);
                sidecar.swerve.customSteerServo.speedSecPer60Deg = cs.value("speed_secPer60Deg", 0.10);
                sidecar.swerve.customSteerServo.stallCurrentA = cs.value("stallCurrent_A", 2.5);
                sidecar.swerve.customSteerServo.freeCurrentA = cs.value("freeCurrent_A", 0.15);
                sidecar.swerve.customSteerServo.travelRangeDeg = cs.value("travelRange_deg", 300.0);
            }

            if (sw.contains("modules") && sw["modules"].is_array())
            {
                for (const auto& mNode : sw["modules"])
                {
                    SwerveModuleConfig mod;
                    mod.name = mNode.value("name", "");
                    mod.posM = ParseOptionalVec3(mNode, "pos_m");
                    mod.driveCanId = mNode.value("driveCanId", 0);
                    mod.steerCanId = mNode.value("steerCanId", 0);
                    mod.cancoderId = mNode.value("cancoderId", 0);
                    mod.canBus = mNode.value("canBus", "rio");
                    mod.drivePwmChannel = mNode.value("drivePwmChannel", 0);
                    mod.steerPwmChannel = mNode.value("steerPwmChannel", 0);
                    mod.driveMotorInverted = mNode.value("driveMotorInverted", false);
                    mod.steerMotorInverted = mNode.value("steerMotorInverted", false);
                    mod.cancoderInverted = mNode.value("cancoderInverted", false);
                    mod.cancoderOffsetRot = mNode.value("cancoderOffsetRot", 0.0);
                    sidecar.swerve.modules.push_back(mod);
                }
            }
        }

        // Mechanisms
                // -------------------------------------------------------------
        // In FRCBananaSim/Source/Robot/Schema/RobotSchemaLoader.cpp (around line 355):
        // -------------------------------------------------------------
        if (json.contains("mechanisms") && json["mechanisms"].is_array())
        {
            for (const auto& mNode : json["mechanisms"])
            {
                MechanismConfig mech;
                mech.name = mNode.value("name", "");
                mech.role = mNode.value("role", "elevator");
                mech.targetJoint = mNode.value("targetJoint", "");
                mech.parentLink = mNode.value("parentLink", "");
                mech.motorPreset = mNode.value("motorPreset", "KrakenX60");
                mech.gearRatio = mNode.value("gearRatio", 1.0);
                mech.efficiency = mNode.value("efficiency", 1.0);
                mech.drumRadiusM = mNode.value("drumRadius_m", 0.0);
                mech.rollerRadiusM = mNode.value("rollerRadius_m", 0.0);
                mech.rollerLengthM = mNode.value("rollerLength_m", 0.0);
                mech.maxDiameterExpansionM = mNode.value("maxDiameterExpansion_m", 0.0);
                mech.expansionRefRpm = mNode.value("expansionRefRpm", 0.0);
                mech.flywheelInertiaKgm2 = mNode.value("flywheelInertia_kgm2", 0.0);
                mech.spinAxis = ParseOptionalVec3(mNode, "spinAxis", glm::dvec3(0.0, 1.0, 0.0));
                mech.visualLink = mNode.value("visualLink", "");
                mech.mountOffsetM = ParseOptionalVec3(mNode, "mountOffset_m", glm::dvec3(0.0, 0.0, 0.0));
                mech.statorCurrentLimitA = mNode.value("statorCurrentLimit_A", 60.0);
                mech.supplyCurrentLimitA = mNode.value("supplyCurrentLimit_A", 40.0);
                if (mNode.contains("coulombFriction") && mNode["coulombFriction"].is_number())
                {
                    mech.coulombFriction = mNode["coulombFriction"].get<double>();
                }
                if (mNode.contains("viscousDamping") && mNode["viscousDamping"].is_number())
                {
                    mech.viscousDamping = mNode["viscousDamping"].get<double>();
                }
                mech.actuatorType = mNode.value("actuatorType", mNode.contains("servo") ? "servo" : "motor");
                if (mNode.contains("customMotor") && mNode["customMotor"].is_object())
                {
                    const auto& cm = mNode["customMotor"];
                    mech.customMotor.nominalVoltageV = cm.value("nominalVoltage_V", 12.0);
                    mech.customMotor.stallTorqueNm = cm.value("stallTorque_Nm", 5.0);
                    mech.customMotor.freeSpeedRpm = cm.value("freeSpeed_rpm", 6000.0);
                    mech.customMotor.stallCurrentA = cm.value("stallCurrent_A", 250.0);
                    mech.customMotor.freeCurrentA = cm.value("freeCurrent_A", 2.0);
                }
                if (mNode.contains("servo") && mNode["servo"].is_object())
                {
                    const auto& sNode = mNode["servo"];
                    mech.servo.preset = sNode.value("preset", "GoBildaTorque");
                    mech.servo.mode = sNode.value("mode", "positional");
                    mech.servo.pwmChannel = sNode.value("pwmChannel", 0);
                    mech.servo.supplyVoltageV = sNode.value("supplyVoltage_V", 6.0);
                    mech.servo.travelRangeDeg = sNode.value("travelRange_deg", 300.0);
                    if (sNode.contains("customServo") && sNode["customServo"].is_object())
                    {
                        const auto& cs = sNode["customServo"];
                        mech.customServo.nominalVoltageV = cs.value("nominalVoltage_V", 6.0);
                        mech.customServo.stallTorqueKgCm = cs.value("stallTorque_kgcm", 20.0);
                        mech.customServo.speedSecPer60Deg = cs.value("speed_secPer60Deg", 0.10);
                        mech.customServo.stallCurrentA = cs.value("stallCurrent_A", 2.5);
                        mech.customServo.freeCurrentA = cs.value("freeCurrent_A", 0.15);
                        mech.customServo.travelRangeDeg = cs.value("travelRange_deg", 300.0);
                    }
                }
                else if (mNode.contains("servoPreset"))
                {
                    mech.servo.preset = mNode.value("servoPreset", "GoBildaTorque");
                    mech.servo.mode = mNode.value("servoMode", "positional");
                    mech.servo.pwmChannel = mNode.value("pwmChannel", 0);
                    mech.servo.supplyVoltageV = mNode.value("supplyVoltage_V", 6.0);
                }
                if (mNode.contains("servos") && mNode["servos"].is_array())
                {
                    for (const auto& sNode : mNode["servos"])
                    {
                        ServoConfig sc;
                        sc.preset = sNode.value("preset", "GoBildaTorque");
                        sc.mode = sNode.value("mode", "positional");
                        sc.pwmChannel = sNode.value("pwmChannel", 0);
                        sc.supplyVoltageV = sNode.value("supplyVoltage_V", 6.0);
                        sc.travelRangeDeg = sNode.value("travelRange_deg", 300.0);
                        mech.servos.push_back(sc);
                    }
                }

                // ==================== [START NEW DIFFERENTIAL PARSING] ====================
                if (mNode.contains("targetJoints") && mNode["targetJoints"].is_array())
                {
                    for (const auto& tj : mNode["targetJoints"])
                    {
                        mech.targetJoints.push_back(tj.get<std::string>());
                    }
                }
                if (mNode.contains("differentialType") && mNode["differentialType"].is_string())
                {
                    mech.differentialType = mNode["differentialType"].get<std::string>();
                }
                if (mNode.contains("gearRatios") && mNode["gearRatios"].is_array())
                {
                    for (const auto& gr : mNode["gearRatios"])
                    {
                        mech.gearRatios.push_back(gr.get<double>());
                    }
                }
                if (mNode.contains("couplingMatrix") && mNode["couplingMatrix"].is_array())
                {
                    for (const auto& row : mNode["couplingMatrix"])
                    {
                        std::vector<double> r;
                        if (row.is_array())
                        {
                            for (const auto& val : row)
                            {
                                r.push_back(val.get<double>());
                            }
                        }
                        mech.couplingMatrix.push_back(r);
                    }
                }
                if (mNode.contains("coulombFriction") && mNode["coulombFriction"].is_array())
                {
                    for (const auto& cf : mNode["coulombFriction"])
                    {
                        mech.coulombFrictions.push_back(cf.get<double>());
                    }
                }
                if (mNode.contains("viscousDamping") && mNode["viscousDamping"].is_array())
                {
                    for (const auto& vd : mNode["viscousDamping"])
                    {
                        mech.viscousDampings.push_back(vd.get<double>());
                    }
                }
                if (mNode.contains("motorPresets") && mNode["motorPresets"].is_array())
                {
                    for (const auto& mp : mNode["motorPresets"])
                    {
                        mech.motorPresets.push_back(mp.get<std::string>());
                    }
                }
                if (mNode.contains("actuatorTypes") && mNode["actuatorTypes"].is_array())
                {
                    for (const auto& at : mNode["actuatorTypes"])
                    {
                        mech.actuatorTypes.push_back(at.get<std::string>());
                    }
                }
                if (mNode.contains("statorCurrentLimits") && mNode["statorCurrentLimits"].is_array())
                {
                    for (const auto& scl : mNode["statorCurrentLimits"])
                    {
                        mech.statorCurrentLimits.push_back(scl.get<double>());
                    }
                }
                if (mNode.contains("supplyCurrentLimits") && mNode["supplyCurrentLimits"].is_array())
                {
                    for (const auto& sucl : mNode["supplyCurrentLimits"])
                    {
                        mech.supplyCurrentLimits.push_back(sucl.get<double>());
                    }
                }
                if (mNode.contains("customMotors") && mNode["customMotors"].is_array())
                {
                    for (const auto& cmNode : mNode["customMotors"])
                    {
                        CustomMotorSpec spec;
                        spec.nominalVoltageV = cmNode.value("nominalVoltage_V", 12.0);
                        spec.stallTorqueNm = cmNode.value("stallTorque_Nm", 4.0);
                        spec.freeSpeedRpm = cmNode.value("freeSpeed_rpm", 6000.0);
                        spec.stallCurrentA = cmNode.value("stallCurrent_A", 120.0);
                        spec.freeCurrentA = cmNode.value("freeCurrent_A", 1.5);
                        mech.customMotors.push_back(spec);
                    }
                }
                // ===================== [END NEW DIFFERENTIAL PARSING] =====================

                if (mNode.contains("springAssist"))
                {
                    const auto& sa = mNode["springAssist"];
                    mech.springAssist.type = sa.value("type", "constant_force");
                    mech.springAssist.forceN = sa.value("force_N", 0.0);
                }

                if (mNode.contains("controllers") && mNode["controllers"].is_array())
                {
                    for (const auto& cNode : mNode["controllers"])
                    {
                        ControllerConfig ctrl;
                        ctrl.vendor = cNode.value("vendor", "CTRE_TalonFX");
                        ctrl.canId = cNode.value("canId", 0);
                        ctrl.canBus = cNode.value("canBus", "rio");
                        ctrl.inverted = cNode.value("inverted", false);
                        ctrl.role = cNode.value("role", "leader");
                        mech.controllers.push_back(ctrl);
                    }
                }

                sidecar.mechanisms.push_back(mech);
            }
        }

        // Couplings
        if (json.contains("couplings") && json["couplings"].is_array())
        {
            for (const auto& cNode : json["couplings"])
            {
                CouplingConfig coup;
                coup.name = cNode.value("name", "");
                coup.type = cNode.value("type", "power_coupling");

                if (coup.type == "power_coupling" && cNode.contains("powerCoupling"))
                {
                    const auto& pc = cNode["powerCoupling"];
                    coup.powerCoupling.transmissionType = pc.value("transmissionType", "gear");
                    coup.powerCoupling.masterJoint = pc.value("masterJoint", "");
                    coup.powerCoupling.slaveJoint = pc.value("slaveJoint", "");
                    coup.powerCoupling.ratio = pc.value("ratio", 1.0);
                    coup.powerCoupling.inverted = pc.value("inverted", false);
                    coup.powerCoupling.efficiency = pc.value("efficiency", 0.95);
                    coup.powerCoupling.backlashRad = pc.value("backlashRad", 0.0);
                }
                else if (coup.type == "elevator_cascade")
                {
                    auto stageArray = cNode.contains("cascadeStages") ? cNode["cascadeStages"] :
                        (cNode.contains("stages") ? cNode["stages"] : nlohmann::json::array());

                    for (const auto& sNode : stageArray)
                    {
                        StageCouplingConfig stage;
                        stage.joint = sNode.value("joint", "");
                        stage.multiplier = sNode.value("multiplier", 1.0);
                        coup.cascadeStages.push_back(stage);
                    }
                }
                else if (coup.type == "four_bar_loop")
                {
                    coup.fourBar.crankJoint = cNode.value("crankJoint", "");
                    coup.fourBar.couplerJoint = cNode.value("couplerJoint", "");
                    coup.fourBar.followerJoint = cNode.value("followerJoint", "");
                    coup.fourBar.closureParentLink = cNode.value("closureParentLink", "");
                    coup.fourBar.closureChildLink = cNode.value("closureChildLink", "");
                    coup.fourBar.closureParentAnchorM = ParseOptionalVec3(cNode, "closureParentAnchor_m");
                    coup.fourBar.closureChildAnchorM = ParseOptionalVec3(cNode, "closureChildAnchor_m");
                    coup.fourBar.closureAxis = ParseOptionalVec3(cNode, "closureAxis", glm::dvec3(0.0, 1.0, 0.0));
                }

                sidecar.couplings.push_back(coup);
            }
        }

        // Sensors
        if (json.contains("sensors") && json["sensors"].is_array())
        {
            for (const auto& sNode : json["sensors"])
            {
                SensorConfig sensor;
                sensor.name = sNode.value("name", "");
                sensor.type = sNode.value("type", "imu_pigeon2");
                sensor.bus = sNode.value("bus", "rio");
                sensor.canId = sNode.value("canId", 0);
                sensor.dioChannel = sNode.value("dioChannel", 0);
                sensor.secondaryDioChannel = sNode.value("secondaryDioChannel", 0);
                sensor.analogChannel = sNode.value("analogChannel", 0);
                sensor.i2cAddress = sNode.value("i2cAddress", 0);
                sensor.attachToControllerCanId = sNode.value("attachToControllerCanId", 0);
                sensor.parentLink = sNode.value("parentLink", "");
                sensor.targetJoint = sNode.value("targetJoint", "");
                sensor.emitterM = ParseOptionalVec3(sNode, "emitter_m");
                sensor.receiverM = ParseOptionalVec3(sNode, "receiver_m");
                sensor.limitDirection = sNode.value("limitDirection", "forward");
                sensor.triggerMin = sNode.value("triggerMin", 0.0);
                sensor.triggerMax = sNode.value("triggerMax", 0.0);
                sensor.normallyClosed = sNode.value("normallyClosed", false);
                sensor.debounceTimeS = sNode.value("debounceTime_s", 0.010);
                sensor.inverted = sNode.value("inverted", false);
                sensor.mountOffsetM = ParseOptionalVec3(sNode, "mountOffset_m");
                sensor.mountRotationQuat = ParseOptionalQuat(sNode, "mountRotation_quat");
                sensor.gyroNoiseStdDevRadS = sNode.value("gyroNoiseStdDev_rad_s", 0.0);
                sensor.gyroBiasRandomWalkRadS2 = sNode.value("gyroBiasRandomWalk_rad_s2", 0.0);
                sensor.accelNoiseStdDevMS2 = sNode.value("accelNoiseStdDev_m_s2", 0.0);
                sensor.gyroWhiteNoiseDensity = sNode.value("gyroWhiteNoiseDensity", sensor.gyroNoiseStdDevRadS);
                sensor.gyroBiasInstability = sNode.value("gyroBiasInstability", 0.0);
                sensor.gyroBiasCorrelationTimeS = sNode.value("gyroBiasCorrelationTimeS", 300.0);
                sensor.gyroInitialBiasStdDev = sNode.value("gyroInitialBiasStdDev", 0.0);
                sensor.gyroScaleFactorErrorPpm = sNode.value("gyroScaleFactorErrorPpm", 0.0);
                sensor.accelWhiteNoiseDensity = sNode.value("accelWhiteNoiseDensity", sensor.accelNoiseStdDevMS2);
                sensor.accelBiasStdDev = sNode.value("accelBiasStdDev", 0.0);
                sensor.accelScaleFactorErrorPpm = sNode.value("accelScaleFactorErrorPpm", 0.0);
                sensor.encoderPositionNoiseStdDevRot = sNode.value("encoderPositionNoiseStdDevRot", 0.0);
                sensor.encoderVelocityNoiseStdDevRps = sNode.value("encoderVelocityNoiseStdDevRps", 0.0);
                sensor.sensorToMechanismRatio = sNode.value("sensorToMechanismRatio", 1.0);
                sensor.cpr = sNode.value("cpr", 4096);
                sensor.offsetRad = sNode.value("offset_rad", 0.0);

                if (sNode.contains("customNumericParams") && sNode["customNumericParams"].is_object())
                {
                    for (auto it = sNode["customNumericParams"].begin(); it != sNode["customNumericParams"].end(); ++it)
                    {
                        if (it.value().is_number())
                        {
                            sensor.customNumericParams[it.key()] = it.value().get<double>();
                        }
                    }
                }

                if (sNode.contains("customStringParams") && sNode["customStringParams"].is_object())
                {
                    for (auto it = sNode["customStringParams"].begin(); it != sNode["customStringParams"].end(); ++it)
                    {
                        if (it.value().is_string())
                        {
                            sensor.customStringParams[it.key()] = it.value().get<std::string>();
                        }
                    }
                }

                sidecar.sensors.push_back(sensor);
            }
        }

        // Mass Reconciliation
        if (json.contains("massReconciliation") && json["massReconciliation"].is_object())
        {
            const auto& mr = json["massReconciliation"];
            sidecar.massReconciliation.enabled = true;
            sidecar.massReconciliation.linkMassMultiplier = mr.value("linkMassMultiplier", 1.0);
            if (mr.contains("unmodeledBallast") && mr["unmodeledBallast"].is_object())
            {
                const auto& ub = mr["unmodeledBallast"];
                sidecar.massReconciliation.unmodeledBallast.targetLink = ub.value("targetLink", "base_link");
                sidecar.massReconciliation.unmodeledBallast.massKg = ub.value("mass_kg", 0.0);
                sidecar.massReconciliation.unmodeledBallast.offsetM = ParseOptionalVec3(ub, "offset_m", glm::dvec3(0.0, 0.0, 0.0));
            }
            if (mr.contains("linkMassOverrides") && mr["linkMassOverrides"].is_object())
            {
                for (auto it = mr["linkMassOverrides"].begin(); it != mr["linkMassOverrides"].end(); ++it)
                {
                    if (it.value().is_number())
                    {
                        sidecar.massReconciliation.linkMassOverrides[it.key()] = it.value().get<double>();
                    }
                }
            }
        }

        // Joint Overrides (Hardstop Limits, Parenting & Anchor Origin)
        if (json.contains("jointOverrides") && json["jointOverrides"].is_object())
        {
            for (auto it = json["jointOverrides"].begin(); it != json["jointOverrides"].end(); ++it)
            {
                if (it.value().is_object())
                {
                    const auto& jo = it.value();
                    JointLimitOverride ov;
                    ov.hasLimitOverride = jo.contains("hasLimits") || jo.contains("lower") ||
                                          jo.contains("upper") || jo.contains("unit");
                    ov.hasLimits = jo.value("hasLimits", true);
                    ov.lower = jo.value("lower", 0.0);
                    ov.upper = jo.value("upper", 0.0);
                    ov.unit = jo.value("unit", "rad");
                    if (jo.contains("parentLink") && jo["parentLink"].is_string())
                    {
                        ov.parentLink = jo["parentLink"].get<std::string>();
                    }
                    if (jo.contains("origin_m") && jo["origin_m"].is_array() && jo["origin_m"].size() >= 3)
                    {
                        ov.hasOriginOverride = true;
                        ov.originM = ParseOptionalVec3(jo, "origin_m", glm::dvec3(0.0));
                    }
                    sidecar.jointOverrides[it.key()] = ov;
                }
            }
        }

        // Bumpers (Parametric Collision Geometry & Mass)
        if (json.contains("bumpers") && json["bumpers"].is_object())
        {
            const auto& bj = json["bumpers"];
            sidecar.bumpers.enabled = bj.value("enabled", false);
            sidecar.bumpers.targetLink = bj.value("targetLink", "");
            sidecar.bumpers.shape = bj.value("shape", "box");
            sidecar.bumpers.lengthM = bj.value("length_m", 0.85);
            sidecar.bumpers.widthM = bj.value("width_m", 0.85);
            sidecar.bumpers.heightM = bj.value("height_m", 0.127);
            sidecar.bumpers.thicknessM = bj.value("thickness_m", 0.0825);
            sidecar.bumpers.offsetM = ParseOptionalVec3(bj, "offset_m", glm::dvec3(0.0, 0.09, 0.0));
            sidecar.bumpers.massKg = bj.value("mass_kg", 6.0);
            sidecar.bumpers.material = bj.value("material", "bumper_fabric");
            sidecar.bumpers.color = bj.value("color", "red");
            sidecar.bumpers.cutoutWidthM = bj.value("cutoutWidth_m", 0.40);
        }

        // Schema v1.1: Rollers
        if (json.contains("rollers") && json["rollers"].is_array())
        {
            for (const auto& rj : json["rollers"])
            {
                RollerConfig r;
                r.name = rj.value("name", "");
                r.link = rj.value("link", "");
                r.mechanism = rj.value("mechanism", "");
                r.targetJoint = rj.value("targetJoint", "");
                r.axisLocal = ParseOptionalVec3(rj, "axisLocal", glm::dvec3(0.0, 0.0, 0.0)); // absent fails explicit-roller validation
                r.centerLocalM = ParseOptionalVec3(rj, "centerLocal_m", glm::dvec3(0.0, 0.0, 0.0));
                r.mountOffsetM = ParseOptionalVec3(rj, "mountOffset_m", r.centerLocalM);
                r.radiusM = rj.value("radius_m", 0.0);
                r.lengthM = rj.value("length_m", 0.0);
                r.maxDiameterExpansionM = rj.value("maxDiameterExpansion_m", 0.0);
                r.expansionRefRpm = rj.value("expansionRefRpm", 0.0);
                r.coreRadiusM = rj.value("coreRadius_m", 0.0);
                r.surface = rj.value("surface", "");
                r.rigid = rj.value("rigid", false);
                r.complianceK = rj.value("complianceK", 0.0);
                r.speedRatio = rj.value("speedRatio", 1.0);
                r.inverted = rj.value("inverted", false);
                sidecar.rollers.push_back(r);
            }
        }

        // Schema v1.1: Collision Overrides
        if (json.contains("collisionOverrides") && json["collisionOverrides"].is_array())
        {
            for (const auto& coj : json["collisionOverrides"])
            {
                CollisionOverrideConfig co;
                co.link = coj.value("link", "");
                co.mode = coj.value("mode", "auto_hulls");
                if (coj.contains("excludeBodies") && coj["excludeBodies"].is_array())
                {
                    for (const auto& eb : coj["excludeBodies"])
                    {
                        if (eb.is_string()) co.excludeBodies.push_back(eb.get<std::string>());
                    }
                }
                if (coj.contains("extra") && coj["extra"].is_array())
                {
                    for (const auto& cNode : coj["extra"])
                    {
                        co.extra.push_back(ParseColliderDefinition(cNode, "aluminum_6061", "manual"));
                    }
                }
                sidecar.collisionOverrides.push_back(co);
            }
        }

        // Schema v1.1: Ball Path
        if (json.contains("ballPath") && json["ballPath"].is_object())
        {
            const auto& bpj = json["ballPath"];
            sidecar.ballPath.pieceSpec = bpj.value("pieceSpec", "Ball6Inch");
            if (bpj.contains("waypoints_m") && bpj["waypoints_m"].is_array())
            {
                for (const auto& wp : bpj["waypoints_m"])
                {
                    if (wp.is_array() && wp.size() >= 3)
                    {
                        sidecar.ballPath.waypointsM.emplace_back(wp[0].get<double>(), wp[1].get<double>(), wp[2].get<double>());
                    }
                }
            }
            if (bpj.contains("expectedBeamBreaks") && bpj["expectedBeamBreaks"].is_array())
            {
                for (const auto& ebb : bpj["expectedBeamBreaks"])
                {
                    if (ebb.is_string()) sidecar.ballPath.expectedBeamBreaks.push_back(ebb.get<std::string>());
                }
            }
            sidecar.ballPath.exitMechanism = bpj.value("exitMechanism", "Flywheel");
        }

        // Schema v1.1: Manifest Overrides (keeps manifest.json untouched)
        if (json.contains("manifestOverrides") && json["manifestOverrides"].is_object())
        {
            const auto& moj = json["manifestOverrides"];
            if (moj.contains("links") && moj["links"].is_array())
            {
                for (const auto& lj : moj["links"])
                {
                    LinkManifestOverride lo;
                    lo.name = lj.value("name", "");
                    if (lj.contains("removedColliders") && lj["removedColliders"].is_array())
                    {
                        for (const auto& rc : lj["removedColliders"])
                        {
                            if (rc.is_string()) lo.removedColliders.push_back(rc.get<std::string>());
                        }
                    }
                    if (lj.contains("modifiedColliders") && lj["modifiedColliders"].is_array())
                    {
                        for (const auto& mcNode : lj["modifiedColliders"])
                        {
                            lo.modifiedColliders.push_back(ParseColliderDefinition(mcNode, "aluminum_6061", "manual"));
                        }
                    }
                    sidecar.manifestOverrides.links.push_back(lo);
                }
            }
        }

        // Nets / flexible covers: ordered anchor stations, each a left/right
        // pair of link-local NWU points. See NetConfig.
        if (json.contains("nets") && json["nets"].is_array())
        {
            auto parseAnchor = [](const nlohmann::json& parent, const char* key) {
                NetAnchorConfig anchor;
                if (parent.is_object() && parent.contains(key) && parent[key].is_object())
                {
                    const auto& aj = parent[key];
                    anchor.link = aj.value("link", "");
                    anchor.pointM = ParseOptionalVec3(aj, "point_m", glm::dvec3(0.0, 0.0, 0.0));
                }
                return anchor;
            };
            for (const auto& nj : json["nets"])
            {
                if (!nj.is_object()) continue;
                NetConfig net;
                net.name = nj.value("name", "");
                net.enabled = nj.value("enabled", true);
                net.segmentsPerSpan = nj.value("segmentsPerSpan", 4);
                net.thicknessM = nj.value("thickness_m", 0.01);
                net.sagM = nj.value("sag_m", 0.0);
                net.material = nj.value("material", "bumper_fabric");
                if (nj.contains("stations") && nj["stations"].is_array())
                {
                    for (const auto& sj : nj["stations"])
                    {
                        if (!sj.is_object()) continue;
                        NetStationConfig station;
                        station.name = sj.value("name", "");
                        station.left = parseAnchor(sj, "left");
                        station.right = parseAnchor(sj, "right");
                        net.stations.push_back(station);
                    }
                }
                sidecar.nets.push_back(net);
            }
        }

        // Cameras & Vision (Block 10)
        if (json.contains("cameras") && json["cameras"].is_array())
        {
            for (const auto& cj : json["cameras"])
            {
                if (!cj.is_object()) continue;
                RobotCameraConfig cam;
                cam.name = cj.value("name", "limelight");
                cam.enabled = cj.value("enabled", true);
                cam.cameraKind = cj.value("cameraKind", "limelight_hw");
                cam.hardwarePreset = cj.value("hardwarePreset", "limelight_3g");
                ApplyCameraHardwarePreset(cam, cam.hardwarePreset);

                cam.systemcoreUsbPort = cj.value("systemcoreUsbPort", -1);
                if (cj.contains("ntTableName") && cj["ntTableName"].is_string())
                {
                    cam.ntTableName = cj["ntTableName"].get<std::string>();
                }
                else if (cam.cameraKind == "systemcore_usb")
                {
                    const int clampedPort = std::clamp(cam.systemcoreUsbPort, 0, 3);
                    cam.ntTableName = "limelightsc" + std::to_string(clampedPort);
                }
                else
                {
                    cam.ntTableName = cam.name.empty() ? "limelight" : cam.name;
                }

                cam.parentLink = cj.value("parentLink", "");
                if (cj.contains("mountOffset_m"))
                    cam.mountOffsetM = ParseOptionalVec3(cj, "mountOffset_m", cam.mountOffsetM);
                else if (cj.contains("mountOffsetM"))
                    cam.mountOffsetM = ParseOptionalVec3(cj, "mountOffsetM", cam.mountOffsetM);

                if (cj.contains("mountRotationQuat"))
                    cam.mountRotationQuat = ParseOptionalQuat(cj, "mountRotationQuat", cam.mountRotationQuat);
                else if (cj.contains("mountRotation_quat"))
                    cam.mountRotationQuat = ParseOptionalQuat(cj, "mountRotation_quat", cam.mountRotationQuat);

                cam.targetFps = cj.value("targetFps", cam.targetFps);
                cam.activePipeline = cj.value("activePipeline", 0);

                if (cj.contains("intrinsics") && cj["intrinsics"].is_object())
                {
                    const auto& ij = cj["intrinsics"];
                    cam.intrinsics.widthPx = ij.value("widthPx", cam.intrinsics.widthPx);
                    cam.intrinsics.heightPx = ij.value("heightPx", cam.intrinsics.heightPx);
                    cam.intrinsics.horizontalFovDeg = ij.value("horizontalFovDeg", cam.intrinsics.horizontalFovDeg);
                    cam.intrinsics.verticalFovDeg = ij.value("verticalFovDeg", cam.intrinsics.verticalFovDeg);
                    cam.intrinsics.fx = ij.value("fx", cam.intrinsics.fx);
                    cam.intrinsics.fy = ij.value("fy", cam.intrinsics.fy);
                    cam.intrinsics.cx = ij.value("cx", cam.intrinsics.cx);
                    cam.intrinsics.cy = ij.value("cy", cam.intrinsics.cy);
                    cam.intrinsics.k1 = ij.value("k1", cam.intrinsics.k1);
                    cam.intrinsics.k2 = ij.value("k2", cam.intrinsics.k2);
                    cam.intrinsics.k3 = ij.value("k3", cam.intrinsics.k3);
                    cam.intrinsics.p1 = ij.value("p1", cam.intrinsics.p1);
                    cam.intrinsics.p2 = ij.value("p2", cam.intrinsics.p2);
                }

                if (cj.contains("optics") && cj["optics"].is_object())
                {
                    const auto& oj = cj["optics"];
                    cam.optics.shutterMode = oj.value("shutterMode", cam.optics.shutterMode);
                    cam.optics.rollingShutterReadoutS = oj.value("rollingShutterReadoutS", cam.optics.rollingShutterReadoutS);
                    cam.optics.exposureTimeMs = oj.value("exposureTimeMs", cam.optics.exposureTimeMs);
                    cam.optics.gain = oj.value("gain", cam.optics.gain);
                    cam.optics.blackLevel = oj.value("blackLevel", cam.optics.blackLevel);
                    cam.optics.sensorNoiseStdDev = oj.value("sensorNoiseStdDev", cam.optics.sensorNoiseStdDev);
                    cam.optics.bloomIntensity = oj.value("bloomIntensity", cam.optics.bloomIntensity);
                    if (oj.contains("latencyPreset"))
                    {
                        ApplyCameraLatencyPreset(cam.optics, oj.value("latencyPreset", cam.optics.latencyPreset), cam.hardwarePreset);
                    }
                    cam.optics.extraPipelineDelayMs = oj.value("extraPipelineDelayMs", cam.optics.extraPipelineDelayMs);
                    cam.optics.latencyJitterMs = oj.value("latencyJitterMs", cam.optics.latencyJitterMs);
                    cam.optics.frameDropPct = oj.value("frameDropPct", cam.optics.frameDropPct);
                }
                // Also support top-level latency fields if present on camera object
                if (cj.contains("latencyPreset"))
                {
                    ApplyCameraLatencyPreset(cam.optics, cj.value("latencyPreset", cam.optics.latencyPreset), cam.hardwarePreset);
                }
                cam.optics.extraPipelineDelayMs = cj.value("extraPipelineDelayMs", cam.optics.extraPipelineDelayMs);
                cam.optics.latencyJitterMs = cj.value("latencyJitterMs", cam.optics.latencyJitterMs);
                cam.optics.frameDropPct = cj.value("frameDropPct", cam.optics.frameDropPct);

                if (cj.contains("pipelines") && cj["pipelines"].is_array())
                {
                    for (const auto& pj : cj["pipelines"])
                    {
                        if (!pj.is_object()) continue;
                        VisionPipelineConfig pipe;
                        pipe.index = pj.value("index", 0);
                        pipe.name = pj.value("name", pipe.name);
                        pipe.type = pj.value("type", pipe.type);
                        pipe.jsonDumpEnabled = pj.value("jsonDumpEnabled", false);
                        pipe.tagFamily = pj.value("tagFamily", pipe.tagFamily);
                        pipe.decimate = pj.value("decimate", 1.0);
                        pipe.enableMegaTag2 = pj.value("enableMegaTag2", true);
                        pipe.imuMode = pj.value("imuMode", 0);
                        if (pj.contains("targetClasses") && pj["targetClasses"].is_array())
                        {
                            for (const auto& tc : pj["targetClasses"])
                            {
                                if (tc.is_string()) pipe.targetClasses.push_back(tc.get<std::string>());
                            }
                        }
                        pipe.minAreaPct = pj.value("minAreaPct", pipe.minAreaPct);
                        pipe.maxAreaPct = pj.value("maxAreaPct", pipe.maxAreaPct);
                        if (pj.contains("hsvMin") && pj["hsvMin"].is_array() && pj["hsvMin"].size() >= 3)
                        {
                            for (int k = 0; k < 3; ++k) pipe.hsvMin[k] = pj["hsvMin"][k].get<double>();
                        }
                        if (pj.contains("hsvMax") && pj["hsvMax"].is_array() && pj["hsvMax"].size() >= 3)
                        {
                            for (int k = 0; k < 3; ++k) pipe.hsvMax[k] = pj["hsvMax"][k].get<double>();
                        }
                        if (pj.contains("cropRect") && pj["cropRect"].is_array() && pj["cropRect"].size() >= 4)
                        {
                            for (int k = 0; k < 4; ++k) pipe.cropRect[k] = pj["cropRect"][k].get<double>();
                        }
                        pipe.modelPath = pj.value("modelPath", pipe.modelPath);
                        pipe.labelsPath = pj.value("labelsPath", pipe.labelsPath);
                        pipe.confidenceThreshold = pj.value("confidenceThreshold", pipe.confidenceThreshold);
                        pipe.nmsIouThreshold = pj.value("nmsIouThreshold", pipe.nmsIouThreshold);
                        pipe.erosionSteps = pj.value("erosionSteps", pipe.erosionSteps);
                        pipe.dilationSteps = pj.value("dilationSteps", pipe.dilationSteps);
                        pipe.minAspectRatio = pj.value("minAspectRatio", pipe.minAspectRatio);
                        pipe.maxAspectRatio = pj.value("maxAspectRatio", pipe.maxAspectRatio);
                        pipe.minFullness = pj.value("minFullness", pipe.minFullness);
                        pipe.sortMode = pj.value("sortMode", pipe.sortMode);
                        cam.pipelines.push_back(pipe);
                    }
                }
                sidecar.cameras.push_back(cam);
            }
        }

        // Declared-roller migration: materialize flywheel/intake mechanism
        // roller geometry (rollerRadius_m/rollerLength_m/spinAxis/
        // mountOffset_m) as explicit sidecar.rollers entries, deduplicated
        // against detailed top-level rollers, so every downstream consumer
        // (assembler, configurator, serializer on save) sees one explicit
        // roller list. See ResolveDeclaredRollers.
        {
            DeclaredRollerResolution declared = ResolveDeclaredRollers(sidecar);
            for (const auto& warning : declared.warnings)
                warnings.push_back(warning);
            if (!declared.generatedNames.empty())
            {
                std::string names;
                for (const auto& name : declared.generatedNames)
                    names += (names.empty() ? "" : ", ") + name;
                warnings.push_back("Materialized declared mechanism roller(s) as explicit "
                    "sidecar.rollers entries: " + names + ". Add a top-level rollers entry "
                    "for a mechanism to customize its surface/compliance.");
                sidecar.rollers = declared.rollers;
            }
        }

        return true;
    }

    bool RobotSchemaLoader::LoadMaterialsFromFile(const std::string& filepath)
    {
        return materialLibrary.LoadFromFile(filepath);
    }

    bool RobotSchemaLoader::Validate()
    {
        bool isValid = true;

        // 1. Schema Version Enforcement
        if (manifest.schemaVersion != "1.0.0" && manifest.schemaVersion != "1.1.0")
        {
            errors.push_back("Unsupported manifest schemaVersion: '" + manifest.schemaVersion + "' (Expected '1.0.0' or '1.1.0')");
            isValid = false;
        }

        if (!sidecar.targetManifest.empty() && sidecar.schemaVersion != "1.0.0" && sidecar.schemaVersion != "1.1.0")
        {
            errors.push_back("Unsupported sidecar schemaVersion: '" + sidecar.schemaVersion + "' (Expected '1.0.0' or '1.1.0')");
            isValid = false;
        }

        // Swerve module count is an explicit product constraint (slot layout
        // in SimControlBoundary.h): exactly four modules, or none.
        if (!sidecar.swerve.modules.empty() &&
            sidecar.swerve.modules.size() != Control::SWERVE_MODULE_COUNT)
        {
            errors.push_back("Swerve module count must be 0 or " +
                std::to_string(Control::SWERVE_MODULE_COUNT) + ", got " +
                std::to_string(sidecar.swerve.modules.size()));
            isValid = false;
        }

        // 2. Link Physical Sanity
        if (manifest.links.empty())
        {
            errors.push_back("Manifest defines no links");
            isValid = false;
        }

        const LinkDefinition* root = manifest.GetRootLink();
        if (!root)
        {
            warnings.push_back("No link has isRoot set to true; defaulting to first link: " + (manifest.links.empty() ? "" : manifest.links[0].name));
        }

        for (const auto& link : manifest.links)
        {
            if (link.massKg <= 1e-6)
            {
                errors.push_back("Link '" + link.name + "' has invalid non-positive mass: " + std::to_string(link.massKg));
                isValid = false;
            }

            if (!link.inertiaTensor.IsPositiveDefinite())
            {
                errors.push_back("Link '" + link.name + "' inertia tensor is not strictly positive-definite");
                isValid = false;
            }

            if (!link.material.empty() && !materialLibrary.HasMaterial(link.material))
            {
                warnings.push_back("Link '" + link.name + "' references unknown material: '" + link.material + "'");
            }

            for (const auto& col : link.colliders)
            {
                if (!col.material.empty() && !materialLibrary.HasMaterial(col.material))
                {
                    warnings.push_back("Collider '" + col.name + "' references unknown material: '" + col.material + "'");
                }
            }
        }

        // 3. Joint Topology
        for (const auto& joint : manifest.joints)
        {
            if (!manifest.FindLink(joint.parentLink))
            {
                errors.push_back("Joint '" + joint.name + "' references missing parentLink: '" + joint.parentLink + "'");
                isValid = false;
            }

            if (!manifest.FindLink(joint.childLink))
            {
                errors.push_back("Joint '" + joint.name + "' references missing childLink: '" + joint.childLink + "'");
                isValid = false;
            }
        }

        // 5. Sidecar Swerve Chassis Link
        if (!sidecar.swerve.chassisLink.empty() && !manifest.FindLink(sidecar.swerve.chassisLink))
        {
            errors.push_back("Swerve config references missing chassisLink: '" + sidecar.swerve.chassisLink + "'");
            isValid = false;
        }

        // 6. Sidecar Mechanisms
        for (const auto& mech : sidecar.mechanisms)
        {
            if (!mech.targetJoint.empty() && !manifest.FindJoint(mech.targetJoint))
            {
                errors.push_back("Mechanism '" + mech.name + "' references missing targetJoint: '" + mech.targetJoint + "'");
                isValid = false;
            }

            for (const auto& tj : mech.targetJoints)
            {
                if (!tj.empty() && !manifest.FindJoint(tj))
                {
                    errors.push_back("Mechanism '" + mech.name + "' references missing targetJoint: '" + tj + "'");
                    isValid = false;
                }
            }

            if (!mech.parentLink.empty() && !manifest.FindLink(mech.parentLink))
            {
                errors.push_back("Mechanism '" + mech.name + "' references missing parentLink: '" + mech.parentLink + "'");
                isValid = false;
            }
        }

        // 7. Sidecar Couplings
        for (const auto& coup : sidecar.couplings)
        {
            if (coup.type == "power_coupling")
            {
                if (!manifest.FindJoint(coup.powerCoupling.masterJoint))
                {
                    errors.push_back("Coupling '" + coup.name + "' references missing masterJoint: '" + coup.powerCoupling.masterJoint + "'");
                    isValid = false;
                }
                if (!manifest.FindJoint(coup.powerCoupling.slaveJoint))
                {
                    errors.push_back("Coupling '" + coup.name + "' references missing slaveJoint: '" + coup.powerCoupling.slaveJoint + "'");
                    isValid = false;
                }
            }
            else if (coup.type == "elevator_cascade")
            {
                for (const auto& stage : coup.cascadeStages)
                {
                    if (!manifest.FindJoint(stage.joint))
                    {
                        errors.push_back("Cascade coupling '" + coup.name + "' references missing stage joint: '" + stage.joint + "'");
                        isValid = false;
                    }
                }
            }
            else if (coup.type == "four_bar_loop")
            {
                if (!manifest.FindJoint(coup.fourBar.crankJoint))
                {
                    errors.push_back("FourBar coupling '" + coup.name + "' references missing crankJoint: '" + coup.fourBar.crankJoint + "'");
                    isValid = false;
                }
                if (!manifest.FindJoint(coup.fourBar.couplerJoint))
                {
                    errors.push_back("FourBar coupling '" + coup.name + "' references missing couplerJoint: '" + coup.fourBar.couplerJoint + "'");
                    isValid = false;
                }
                if (!manifest.FindJoint(coup.fourBar.followerJoint))
                {
                    errors.push_back("FourBar coupling '" + coup.name + "' references missing followerJoint: '" + coup.fourBar.followerJoint + "'");
                    isValid = false;
                }
                if (!manifest.FindLink(coup.fourBar.closureParentLink))
                {
                    errors.push_back("FourBar coupling '" + coup.name + "' references missing closureParentLink: '" + coup.fourBar.closureParentLink + "'");
                    isValid = false;
                }
                if (!manifest.FindLink(coup.fourBar.closureChildLink))
                {
                    errors.push_back("FourBar coupling '" + coup.name + "' references missing closureChildLink: '" + coup.fourBar.closureChildLink + "'");
                    isValid = false;
                }
            }
        }

        // 8. Sidecar Sensors
        for (const auto& sensor : sidecar.sensors)
        {
            if (!sensor.parentLink.empty() && !manifest.FindLink(sensor.parentLink))
            {
                errors.push_back("Sensor '" + sensor.name + "' references missing parentLink: '" + sensor.parentLink + "'");
                isValid = false;
            }
            if (!sensor.targetJoint.empty() && !manifest.FindJoint(sensor.targetJoint))
            {
                errors.push_back("Sensor '" + sensor.name + "' references missing targetJoint: '" + sensor.targetJoint + "'");
                isValid = false;
            }
        }

        // 10. Mass Reconciliation
        if (sidecar.massReconciliation.enabled)
        {
            if (sidecar.massReconciliation.unmodeledBallast.massKg > 0.0)
            {
                if (!sidecar.massReconciliation.unmodeledBallast.targetLink.empty() &&
                    !manifest.FindLink(sidecar.massReconciliation.unmodeledBallast.targetLink))
                {
                    errors.push_back("MassReconciliation unmodeledBallast references missing targetLink: '" +
                        sidecar.massReconciliation.unmodeledBallast.targetLink + "'");
                    isValid = false;
                }
            }
        }

        // 8. Bumpers Target Link Enforcement
        if (sidecar.bumpers.enabled && !sidecar.bumpers.targetLink.empty())
        {
            if (!manifest.FindLink(sidecar.bumpers.targetLink))
            {
                errors.push_back("Bumpers targetLink references missing link: '" + sidecar.bumpers.targetLink + "'");
                isValid = false;
            }
        }

        // 11. Nets / flexible covers
        for (size_t i = 0; i < sidecar.nets.size(); ++i)
        {
            if (!ValidateNetConfig(sidecar.nets[i], manifest, errors))
                isValid = false;
            for (size_t j = i + 1; j < sidecar.nets.size(); ++j)
            {
                if (!sidecar.nets[i].name.empty() &&
                    sidecar.nets[i].name == sidecar.nets[j].name)
                {
                    errors.push_back("Duplicate net name: '" + sidecar.nets[i].name + "'");
                    isValid = false;
                }
            }
        }

        // 12. Cameras & Vision (Block 10)
        if (!ValidateCameraConfigs(sidecar.cameras, manifest, errors))
            isValid = false;

        return isValid;
    }

    const RobotManifest& RobotSchemaLoader::GetManifest() const { return manifest; }
    const RobotSidecar& RobotSchemaLoader::GetSidecar() const { return sidecar; }
    const MaterialLibrary& RobotSchemaLoader::GetMaterials() const { return materialLibrary; }
    MaterialLibrary& RobotSchemaLoader::GetMaterials() { return materialLibrary; }

    bool RobotSchemaLoader::HasErrors() const { return !errors.empty(); }
    bool RobotSchemaLoader::HasWarnings() const { return !warnings.empty(); }
    const std::vector<std::string>& RobotSchemaLoader::GetErrors() const { return errors; }
    const std::vector<std::string>& RobotSchemaLoader::GetWarnings() const { return warnings; }

    void RobotSchemaLoader::ClearDiagnostics()
    {
        errors.clear();
        warnings.clear();
    }

    glm::dmat3 RobotSchemaLoader::GetNWUToEngineMatrix()
    {
        return glm::dmat3(
            0.0, 0.0, 1.0,
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0
        );
    }

    glm::dmat3 RobotSchemaLoader::GetEngineToNWUMatrix()
    {
        return glm::dmat3(
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
            1.0, 0.0, 0.0
        );
    }

    glm::dvec3 RobotSchemaLoader::ConvertNWUVectorToEngine(const glm::dvec3& vNWU)
    {
        return glm::dvec3(vNWU.y, vNWU.z, vNWU.x);
    }

    glm::dvec3 RobotSchemaLoader::ConvertEngineVectorToNWU(const glm::dvec3& vEngine)
    {
        return glm::dvec3(vEngine.z, vEngine.x, vEngine.y);
    }

    glm::vec3 RobotSchemaLoader::ConvertNWUVectorToEngine(const glm::vec3& vNWU)
    {
        return glm::vec3(vNWU.y, vNWU.z, vNWU.x);
    }

    glm::vec3 RobotSchemaLoader::ConvertEngineVectorToNWU(const glm::vec3& vEngine)
    {
        return glm::vec3(vEngine.z, vEngine.x, vEngine.y);
    }

    glm::dmat3 RobotSchemaLoader::ConvertNWUInertiaToEngine(const glm::dmat3& iNWU)
    {
        glm::dmat3 M = GetNWUToEngineMatrix();
        return M * iNWU * glm::transpose(M);
    }

    glm::dmat3 RobotSchemaLoader::ConvertEngineInertiaToNWU(const glm::dmat3& iEngine)
    {
        glm::dmat3 Minv = GetEngineToNWUMatrix();
        return Minv * iEngine * glm::transpose(Minv);
    }

    glm::dquat RobotSchemaLoader::ConvertNWUQuatToEngine(const glm::dquat& qNWU)
    {
        glm::dmat3 M = GetNWUToEngineMatrix();
        glm::dmat3 rNWU = glm::mat3_cast(qNWU);
        glm::dmat3 rEngine = M * rNWU * glm::transpose(M);
        return glm::normalize(glm::quat_cast(rEngine));
    }

    glm::dquat RobotSchemaLoader::ConvertEngineQuatToNWU(const glm::dquat& qEngine)
    {
        glm::dmat3 Minv = GetEngineToNWUMatrix();
        glm::dmat3 rEngine = glm::mat3_cast(qEngine);
        glm::dmat3 rNWU = Minv * rEngine * glm::transpose(Minv);
        return glm::normalize(glm::quat_cast(rNWU));
    }

    // --- Sidecar Configurator Robot Frame (+X Right, +Y Up, +Z Front) ---
    glm::dvec3 RobotSchemaLoader::ConvertNWUToRobotFrame(const glm::dvec3& vNWU)
    {
        // NWU: +X North (Forward), +Y West (Left), +Z Up
        // Robot Frame: +X East (Right), +Y Up, +Z North (Forward)
        // x_Robot = -y_NWU (Right)
        // y_Robot = +z_NWU (Up)
        // z_Robot = +x_NWU (Front)
        return glm::dvec3(-vNWU.y, vNWU.z, vNWU.x);
    }

    glm::vec3 RobotSchemaLoader::ConvertNWUToRobotFrame(const glm::vec3& vNWU)
    {
        return glm::vec3(-vNWU.y, vNWU.z, vNWU.x);
    }

    glm::dvec3 RobotSchemaLoader::ConvertRobotFrameToNWU(const glm::dvec3& vRobot)
    {
        // Inverse:
        // x_NWU = +z_Robot (Forward)
        // y_NWU = -x_Robot (Left)
        // z_NWU = +y_Robot (Up)
        return glm::dvec3(vRobot.z, -vRobot.x, vRobot.y);
    }

    glm::vec3 RobotSchemaLoader::ConvertRobotFrameToNWU(const glm::vec3& vRobot)
    {
        return glm::vec3(vRobot.z, -vRobot.x, vRobot.y);
    }

    glm::dquat RobotSchemaLoader::ConvertNWUQuatToRobotFrame(const glm::dquat& qNWU)
    {
        glm::dmat3 M(0.0);
        M[0] = glm::dvec3( 0.0, 0.0, 1.0); // column 0: x_NWU -> z_Robot
        M[1] = glm::dvec3(-1.0, 0.0, 0.0); // column 1: y_NWU -> -x_Robot
        M[2] = glm::dvec3( 0.0, 1.0, 0.0); // column 2: z_NWU -> y_Robot

        glm::dmat3 rNWU = glm::mat3_cast(qNWU);
        glm::dmat3 rRobot = M * rNWU * glm::transpose(M);
        return glm::normalize(glm::quat_cast(rRobot));
    }

    glm::quat RobotSchemaLoader::ConvertNWUQuatToRobotFrame(const glm::quat& qNWU)
    {
        return glm::quat(ConvertNWUQuatToRobotFrame(glm::dquat(qNWU)));
    }

    glm::dquat RobotSchemaLoader::ConvertRobotFrameQuatToNWU(const glm::dquat& qRobot)
    {
        glm::dmat3 M(0.0);
        M[0] = glm::dvec3( 0.0, 0.0, 1.0); // column 0: x_NWU -> z_Robot
        M[1] = glm::dvec3(-1.0, 0.0, 0.0); // column 1: y_NWU -> -x_Robot
        M[2] = glm::dvec3( 0.0, 1.0, 0.0); // column 2: z_NWU -> y_Robot

        glm::dmat3 rRobot = glm::mat3_cast(qRobot);
        glm::dmat3 rNWU = glm::transpose(M) * rRobot * M;
        return glm::normalize(glm::quat_cast(rNWU));
    }

    glm::quat RobotSchemaLoader::ConvertRobotFrameQuatToNWU(const glm::quat& qRobot)
    {
        return glm::quat(ConvertRobotFrameQuatToNWU(glm::dquat(qRobot)));
    }

    glm::dmat3 RobotSchemaLoader::ConvertRobotFrameInertiaToNWU(const glm::dmat3& iRobot)
    {
        // Robot Frame: [0]=X(Right), [1]=Y(Up), [2]=Z(Front)
        // NWU Frame:   [0]=X(Front), [1]=Y(Left), [2]=Z(Up)
        glm::dmat3 iNWU(0.0);
        iNWU[0][0] = iRobot[2][2];
        iNWU[1][1] = iRobot[0][0];
        iNWU[2][2] = iRobot[1][1];
        iNWU[0][1] = -iRobot[2][0];
        iNWU[1][0] = -iRobot[0][2];
        iNWU[0][2] = iRobot[2][1];
        iNWU[2][0] = iRobot[1][2];
        iNWU[1][2] = -iRobot[0][1];
        iNWU[2][1] = -iRobot[1][0];
        return iNWU;
    }
}

