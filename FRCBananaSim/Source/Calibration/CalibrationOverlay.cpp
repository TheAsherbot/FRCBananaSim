/**
 * @file CalibrationOverlay.cpp
 * @brief Implementation of calibrated.json serialization, canonical per-subsystem SHA-256 invalidation, and overlay application.
 */

#include "Calibration/CalibrationOverlay.h"
#include "Calibration/CalibrationParameterRegistry.h"
#include "Calibration/Sha256.h"
#include "Utils/Log.h"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        nlohmann::json Vec3Json(const glm::dvec3& v)
        {
            return nlohmann::json::array({ v.x, v.y, v.z });
        }

        nlohmann::json QuatJson(const glm::dquat& q)
        {
            return nlohmann::json::array({ q.w, q.x, q.y, q.z });
        }

        nlohmann::json CustomMotorJson(const Robot::Schema::CustomMotorSpec& m)
        {
            return {
                { "nominalVoltageV", m.nominalVoltageV },
                { "stallTorqueNm", m.stallTorqueNm },
                { "freeSpeedRpm", m.freeSpeedRpm },
                { "stallCurrentA", m.stallCurrentA },
                { "freeCurrentA", m.freeCurrentA }
            };
        }

        nlohmann::json CustomServoJson(const Robot::Schema::CustomServoSpec& s)
        {
            return {
                { "nominalVoltageV", s.nominalVoltageV },
                { "stallTorqueKgCm", s.stallTorqueKgCm },
                { "speedSecPer60Deg", s.speedSecPer60Deg },
                { "stallCurrentA", s.stallCurrentA },
                { "freeCurrentA", s.freeCurrentA },
                { "travelRangeDeg", s.travelRangeDeg }
            };
        }

        nlohmann::json LinkSignatureJson(const Robot::Schema::LinkDefinition& link)
        {
            return {
                { "name", link.name },
                { "isRoot", link.isRoot },
                { "massKg", link.massKg },
                { "centerOfMassM", Vec3Json(link.centerOfMassM) },
                { "inertia", {
                    { "ixx", link.inertiaTensor.ixx },
                    { "iyy", link.inertiaTensor.iyy },
                    { "izz", link.inertiaTensor.izz },
                    { "ixy", link.inertiaTensor.ixy },
                    { "ixz", link.inertiaTensor.ixz },
                    { "iyz", link.inertiaTensor.iyz }
                } },
                { "material", link.material }
            };
        }

        nlohmann::json JointSignatureJson(const Robot::Schema::JointDefinition& joint)
        {
            return {
                { "name", joint.name },
                { "type", joint.type },
                { "parentLink", joint.parentLink },
                { "childLink", joint.childLink },
                { "originM", Vec3Json(joint.originM) },
                { "axis", Vec3Json(joint.axis) },
                { "limits", {
                    { "hasLimits", joint.limits.hasLimits },
                    { "lower", joint.limits.lower },
                    { "upper", joint.limits.upper },
                    { "unit", joint.limits.unit }
                } }
            };
        }

        nlohmann::json ElectricalJson(const Robot::Schema::ElectricalConfig& e)
        {
            return {
                { "openCircuitVoltageV", e.openCircuitVoltageV },
                { "internalResistanceOhm", e.internalResistanceOhm },
                { "quiescentCurrentA", e.quiescentCurrentA },
                { "brownoutWarningV", e.brownoutWarningV },
                { "brownoutShutoffV", e.brownoutShutoffV },
                { "brownoutRecoveryV", e.brownoutRecoveryV },
                { "regulatedRailVoltageV", e.regulatedRailVoltageV },
                { "regulatedRailCurrentLimitA", e.regulatedRailCurrentLimitA },
                { "regulatedRailEfficiency", e.regulatedRailEfficiency }
            };
        }

        nlohmann::json MaterialsJson(const Robot::Schema::MaterialLibrary& materials)
        {
            nlohmann::json mats = nlohmann::json::object();
            for (const auto& [name, prop] : materials.GetAllMaterials())
            {
                mats[name] = {
                    { "densityKgM3", prop.densityKgM3 },
                    { "friction", prop.friction },
                    { "restitution", prop.restitution }
                };
            }

            nlohmann::json pairs = nlohmann::json::object();
            for (const auto& [key, pair] : materials.GetAllMaterialPairs())
            {
                pairs[key] = {
                    { "materialA", pair.materialA },
                    { "materialB", pair.materialB },
                    { "staticFriction", pair.staticFriction },
                    { "dynamicFriction", pair.dynamicFriction },
                    { "restitution", pair.restitution },
                    { "rollingResistance", pair.rollingResistance }
                };
            }

            return {
                { "materials", mats },
                { "pairs", pairs }
            };
        }

        nlohmann::json SwerveSubsystemJson(
            const Robot::Schema::RobotManifest& manifest,
            const Robot::Schema::RobotSidecar& sidecar,
            const Robot::Schema::MaterialLibrary& baseMaterials)
        {
            nlohmann::json modules = nlohmann::json::array();
            for (const auto& mod : sidecar.swerve.modules)
            {
                modules.push_back({
                    { "name", mod.name },
                    { "posM", Vec3Json(mod.posM) },
                    { "driveCanId", mod.driveCanId },
                    { "steerCanId", mod.steerCanId },
                    { "cancoderId", mod.cancoderId },
                    { "driveMotorInverted", mod.driveMotorInverted },
                    { "steerMotorInverted", mod.steerMotorInverted }
                });
            }

            nlohmann::json tireCarpet = nlohmann::json::object();
            if (const auto* pair = baseMaterials.GetMaterialPair("tire", "carpet"))
            {
                tireCarpet = {
                    { "staticFriction", pair->staticFriction },
                    { "dynamicFriction", pair->dynamicFriction },
                    { "rollingResistance", pair->rollingResistance }
                };
            }

            nlohmann::json chassisLinkJson = nlohmann::json::object();
            if (const auto* chassisLink = manifest.FindLink(sidecar.swerve.chassisLink))
            {
                chassisLinkJson = LinkSignatureJson(*chassisLink);
            }

            return {
                { "totalMassKg", manifest.massSummary.totalMassKg },
                { "centerOfMassM", Vec3Json(manifest.massSummary.centerOfMassM) },
                { "chassisLink", chassisLinkJson },
                { "swerve", {
                    { "chassisLink", sidecar.swerve.chassisLink },
                    { "driveActuatorType", sidecar.swerve.driveActuatorType },
                    { "steerActuatorType", sidecar.swerve.steerActuatorType },
                    { "driveMotorPreset", sidecar.swerve.driveMotorPreset },
                    { "steerMotorPreset", sidecar.swerve.steerMotorPreset },
                    { "driveServoPreset", sidecar.swerve.driveServoPreset },
                    { "steerServoPreset", sidecar.swerve.steerServoPreset },
                    { "customDriveMotor", CustomMotorJson(sidecar.swerve.customDriveMotor) },
                    { "customSteerMotor", CustomMotorJson(sidecar.swerve.customSteerMotor) },
                    { "customDriveServo", CustomServoJson(sidecar.swerve.customDriveServo) },
                    { "customSteerServo", CustomServoJson(sidecar.swerve.customSteerServo) },
                    { "driveGearRatio", sidecar.swerve.driveGearRatio },
                    { "steerGearRatio", sidecar.swerve.steerGearRatio },
                    { "driveEfficiency", sidecar.swerve.driveEfficiency },
                    { "steerEfficiency", sidecar.swerve.steerEfficiency },
                    { "wheelRadiusM", sidecar.swerve.wheelRadiusM },
                    { "driveStatorLimitA", sidecar.swerve.driveStatorLimitA },
                    { "driveSupplyLimitA", sidecar.swerve.driveSupplyLimitA },
                    { "steerStatorLimitA", sidecar.swerve.steerStatorLimitA },
                    { "steerSupplyLimitA", sidecar.swerve.steerSupplyLimitA },
                    { "modules", modules }
                } },
                { "tireCarpet", tireCarpet }
            };
        }

        nlohmann::json MechanismSubsystemJson(
            const Robot::Schema::RobotManifest& manifest,
            const Robot::Schema::RobotSidecar& sidecar,
            const Robot::Schema::MechanismConfig& mech)
        {
            nlohmann::json jointNode = nlohmann::json::object();
            nlohmann::json childLinkNode = nlohmann::json::object();
            nlohmann::json overrideNode = nlohmann::json::object();

            if (!mech.targetJoint.empty())
            {
                if (const auto* jDef = manifest.FindJoint(mech.targetJoint))
                {
                    jointNode = JointSignatureJson(*jDef);
                    if (const auto* lDef = manifest.FindLink(jDef->childLink))
                    {
                        childLinkNode = LinkSignatureJson(*lDef);
                    }
                }
                if (const auto* ov = sidecar.FindJointOverride(mech.targetJoint))
                {
                    overrideNode = {
                        { "hasLimits", ov->hasLimits },
                        { "lower", ov->lower },
                        { "upper", ov->upper },
                        { "parentLink", ov->parentLink }
                    };
                }
            }

            nlohmann::json couplingsNode = nlohmann::json::array();
            for (const auto& c : sidecar.couplings)
            {
                bool relevant = false;
                if (c.type == "elevator_cascade")
                {
                    for (const auto& st : c.cascadeStages)
                    {
                        if (st.joint == mech.targetJoint) relevant = true;
                    }
                }
                else if (c.type == "four_bar_loop")
                {
                    if (c.fourBar.crankJoint == mech.targetJoint ||
                        c.fourBar.couplerJoint == mech.targetJoint ||
                        c.fourBar.followerJoint == mech.targetJoint)
                    {
                        relevant = true;
                    }
                }
                else if (c.type == "power_coupling")
                {
                    if (c.powerCoupling.masterJoint == mech.targetJoint ||
                        c.powerCoupling.slaveJoint == mech.targetJoint)
                    {
                        relevant = true;
                    }
                }
                if (relevant)
                {
                    nlohmann::json cJson = {
                        { "name", c.name },
                        { "type", c.type },
                    };
                    if (c.type == "elevator_cascade")
                    {
                        nlohmann::json stages = nlohmann::json::array();
                        for (const auto& st : c.cascadeStages)
                        {
                            nlohmann::json stLink = nlohmann::json::object();
                            if (const auto* j = manifest.FindJoint(st.joint))
                            {
                                if (const auto* l = manifest.FindLink(j->childLink))
                                {
                                    stLink = LinkSignatureJson(*l);
                                }
                            }
                            stages.push_back({ { "joint", st.joint }, { "multiplier", st.multiplier }, { "link", stLink } });
                        }
                        cJson["cascadeStages"] = stages;
                    }
                    couplingsNode.push_back(cJson);
                }
            }

            return {
                { "name", mech.name },
                { "role", mech.role },
                { "actuatorType", mech.actuatorType },
                { "targetJoint", mech.targetJoint },
                { "parentLink", mech.parentLink },
                { "motorPreset", mech.motorPreset },
                { "gearRatio", mech.gearRatio },
                { "efficiency", mech.efficiency },
                { "drumRadiusM", mech.drumRadiusM },
                { "flywheelInertiaKgm2", mech.flywheelInertiaKgm2 },
                { "statorCurrentLimitA", mech.statorCurrentLimitA },
                { "supplyCurrentLimitA", mech.supplyCurrentLimitA },
                { "coulombFriction", mech.coulombFriction },
                { "viscousDamping", mech.viscousDamping },
                { "springAssist", { { "type", mech.springAssist.type }, { "forceN", mech.springAssist.forceN } } },
                { "customMotor", CustomMotorJson(mech.customMotor) },
                { "controllerCount", mech.controllers.size() },
                { "joint", jointNode },
                { "childLink", childLinkNode },
                { "jointOverride", overrideNode },
                { "couplings", couplingsNode }
            };
        }
    }

    std::string CalibrationSourceHashes::GetSubsystemHash(std::string_view subsystem) const
    {
        auto it = subsystemHashes.find(std::string(subsystem));
        return (it != subsystemHashes.end()) ? it->second : "";
    }

    CalibrationSourceHashes CalibrationOverlay::ComputeSourceHashes(
        const Robot::Schema::RobotManifest& manifest,
        const Robot::Schema::RobotSidecar& sidecar,
        const Robot::Schema::MaterialLibrary& baseMaterials)
    {
        CalibrationSourceHashes hashes;

        // Whole-manifest canonical signature
        {
            nlohmann::json links = nlohmann::json::array();
            for (const auto& l : manifest.links) links.push_back(LinkSignatureJson(l));
            nlohmann::json joints = nlohmann::json::array();
            for (const auto& j : manifest.joints) joints.push_back(JointSignatureJson(j));
            nlohmann::json mJson = {
                { "schemaVersion", manifest.schemaVersion },
                { "robotName", manifest.robotName },
                { "massSummary", {
                    { "totalMassKg", manifest.massSummary.totalMassKg },
                    { "centerOfMassM", Vec3Json(manifest.massSummary.centerOfMassM) }
                } },
                { "links", links },
                { "joints", joints }
            };
            hashes.manifestSha256 = ComputeCanonicalJsonSha256(mJson);
        }

        // Whole-materials canonical signature
        const nlohmann::json matJson = MaterialsJson(baseMaterials);
        hashes.materialsSha256 = ComputeCanonicalJsonSha256(matJson);
        hashes.subsystemHashes["materials"] = hashes.materialsSha256;

        // Electrical subsystem
        const nlohmann::json elecJson = ElectricalJson(sidecar.electrical);
        hashes.subsystemHashes["electrical"] = ComputeCanonicalJsonSha256(elecJson);

        // Swerve subsystem
        const nlohmann::json swerveJson = SwerveSubsystemJson(manifest, sidecar, baseMaterials);
        hashes.subsystemHashes["swerve"] = ComputeCanonicalJsonSha256(swerveJson);

        // Mechanisms
        nlohmann::json mechsSummary = nlohmann::json::array();
        for (const auto& mech : sidecar.mechanisms)
        {
            const nlohmann::json mSig = MechanismSubsystemJson(manifest, sidecar, mech);
            mechsSummary.push_back(mSig);
            if (!mech.name.empty())
            {
                hashes.subsystemHashes["mechanisms." + mech.name] = ComputeCanonicalJsonSha256(mSig);
            }
        }

        // Couplings (per-coupling hash for staleness checking)
        for (const auto& coup : sidecar.couplings)
        {
            if (coup.name.empty()) continue;
            nlohmann::json cSig = {
                { "name", coup.name },
                { "type", coup.type },
                { "powerCoupling", {
                    { "masterJoint", coup.powerCoupling.masterJoint },
                    { "slaveJoint", coup.powerCoupling.slaveJoint },
                    { "transmissionType", coup.powerCoupling.transmissionType },
                    { "ratio", coup.powerCoupling.ratio },
                    { "inverted", coup.powerCoupling.inverted },
                    { "efficiency", coup.powerCoupling.efficiency },
                    { "backlashRad", coup.powerCoupling.backlashRad }
                } }
            };
            hashes.subsystemHashes["couplings." + coup.name] = ComputeCanonicalJsonSha256(cSig);
        }

        // Rollers (per-roller hash)
        for (const auto& r : sidecar.rollers)
        {
            if (r.name.empty()) continue;
            nlohmann::json rSig = {
                { "name", r.name },
                { "mechanism", r.mechanism },
                { "surface", r.surface },
                { "radiusM", r.radiusM },
                { "lengthM", r.lengthM },
                { "rigid", r.rigid },
                { "complianceK", r.complianceK },
                { "speedRatio", r.speedRatio }
            };
            if (r.maxDiameterExpansionM > 1e-6) rSig["maxDiameterExpansionM"] = r.maxDiameterExpansionM;
            if (r.expansionRefRpm > 1e-3) rSig["expansionRefRpm"] = r.expansionRefRpm;
            if (r.coreRadiusM > 1e-6) rSig["coreRadiusM"] = r.coreRadiusM;
            hashes.subsystemHashes["rollers." + r.name] = ComputeCanonicalJsonSha256(rSig);
        }

        // Vision cameras (per-camera hash including pipeline type, resolution, and decimate so changing them invalidates stale FPS caps)
        for (const auto& cam : sidecar.cameras)
        {
            if (cam.name.empty() || cam.cameraKind == "driver_usb") continue;
            std::string activeType = "apriltag";
            double activeDecimate = 1.0;
            for (const auto& p : cam.pipelines)
            {
                if (p.index == cam.activePipeline)
                {
                    activeType = p.type;
                    activeDecimate = p.decimate;
                    break;
                }
            }
            nlohmann::json camSig = {
                { "name", cam.name },
                { "cameraKind", cam.cameraKind },
                { "hardwarePreset", cam.hardwarePreset },
                { "targetFps", cam.targetFps },
                { "activePipeline", cam.activePipeline },
                { "widthPx", cam.intrinsics.widthPx },
                { "heightPx", cam.intrinsics.heightPx },
                { "activePipelineType", activeType },
                { "activePipelineDecimate", activeDecimate }
            };
            hashes.subsystemHashes["cameras." + cam.name] = ComputeCanonicalJsonSha256(camSig);
        }

        // Whole-sidecar canonical signature (combining electromechanical subsystems + inertia/mass reconciliation)
        nlohmann::json sJson = {
            { "electrical", elecJson },
            { "swerve", swerveJson["swerve"] },
            { "mechanisms", mechsSummary },
            { "massReconciliation", {
                { "enabled", sidecar.massReconciliation.enabled },
                { "linkMassMultiplier", sidecar.massReconciliation.linkMassMultiplier },
                { "ballastTargetLink", sidecar.massReconciliation.unmodeledBallast.targetLink },
                { "ballastMassKg", sidecar.massReconciliation.unmodeledBallast.massKg },
                { "ballastOffsetM", Vec3Json(sidecar.massReconciliation.unmodeledBallast.offsetM) }
            } }
        };
        hashes.sidecarSha256 = ComputeCanonicalJsonSha256(sJson);

        return hashes;
    }

    void CalibrationOverlay::Clear()
    {
        schemaVersion = "2.0.0";
        robotName.clear();
        recordedSourceHashes = CalibrationSourceHashes{};
        subsystems.clear();
    }

    bool CalibrationOverlay::LoadFromFile(const std::string& filepath, std::string* outError)
    {
        std::ifstream file(filepath);
        if (!file.is_open())
        {
            if (outError) *outError = "Failed to open calibration file: " + filepath;
            return false;
        }
        std::ostringstream ss;
        ss << file.rdbuf();
        return LoadFromString(ss.str(), outError);
    }

    bool CalibrationOverlay::LoadFromString(std::string_view jsonText, std::string* outError)
    {
        Clear();
        try
        {
            const nlohmann::json root = nlohmann::json::parse(jsonText);
            if (!root.is_object())
            {
                if (outError) *outError = "calibrated.json root must be a JSON object";
                return false;
            }

            schemaVersion = root.value("schemaVersion", "1.0.0");
            robotName = root.value("robotName", "");

            if (root.contains("sourceHashes") && root["sourceHashes"].is_object())
            {
                const auto& sh = root["sourceHashes"];
                recordedSourceHashes.manifestSha256 = sh.value("manifestSha256", "");
                recordedSourceHashes.sidecarSha256 = sh.value("sidecarSha256", "");
                recordedSourceHashes.materialsSha256 = sh.value("materialsSha256", "");
            }

            if (root.contains("subsystems") && root["subsystems"].is_object())
            {
                const auto& subs = root["subsystems"];
                for (auto it = subs.begin(); it != subs.end(); ++it)
                {
                    if (!it.value().is_object())
                    {
                        continue;
                    }
                    const std::string subName = it.key();
                    const auto& subNode = it.value();

                    SubsystemCalibration sc;
                    sc.enabled = subNode.value("enabled", true);
                    sc.sourceSha256 = subNode.value("sourceSha256", "");
                    sc.calibratedAtUtc = subNode.value("calibratedAtUtc", "");
                    sc.fitMode = subNode.value("fitMode", "");

                    if (subNode.contains("residualRms") && subNode["residualRms"].is_object())
                    {
                        for (auto rIt = subNode["residualRms"].begin(); rIt != subNode["residualRms"].end(); ++rIt)
                        {
                            if (rIt.value().is_number())
                            {
                                sc.residualRms[rIt.key()] = rIt.value().get<double>();
                            }
                        }
                    }

                    if (subNode.contains("parameters") && subNode["parameters"].is_object())
                    {
                        const auto& pObj = subNode["parameters"];
                        for (auto pIt = pObj.begin(); pIt != pObj.end(); ++pIt)
                        {
                            if (!pIt.value().is_object())
                            {
                                continue;
                            }
                            const std::string paramKey = pIt.key();
                            const auto& entryJson = pIt.value();
                            if (!entryJson.contains("value") || !entryJson["value"].is_number())
                            {
                                continue;
                            }

                            CalibratedParamEntry entry;
                            entry.value = entryJson["value"].get<double>();
                            entry.unit = entryJson.value("unit", "");
                            entry.sigma = entryJson.value("sigma", 0.0);

                            std::string convErr;
                            auto siOpt = CalibrationParameterRegistry::ConvertToSI(entry.value, entry.unit, paramKey, &convErr);
                            if (siOpt.has_value())
                            {
                                entry.siValue = *siOpt;
                            }
                            else
                            {
                                SIM_LOG_WARN("CalibrationOverlay: ignoring/clamping parameter '" + paramKey +
                                    "' (" + convErr + ")");
                                // Fallback: convert to SI when unit is recognized, then clamp cleanly
                                double fallbackSI = entry.value;
                                if (!entry.unit.empty() && entry.unit != "dimensionless" && entry.unit != "none" &&
                                    Core::Units::Units::IsValidUnit(entry.unit))
                                {
                                    fallbackSI = Core::Units::Units::ToSI(entry.value, entry.unit);
                                }
                                entry.siValue = CalibrationParameterRegistry::ClampToBounds(paramKey, fallbackSI);
                            }
                            sc.parameters[paramKey] = entry;
                        }
                    }

                    if (subNode.contains("materials") && subNode["materials"].is_array())
                    {
                        for (const auto& mJson : subNode["materials"])
                        {
                            if (!mJson.is_object()) continue;
                            MaterialScalarOverride mo;
                            mo.name = mJson.value("name", "");
                            mo.densityKgM3 = mJson.value("densityKgM3", 2700.0);
                            mo.friction = mJson.value("friction", 0.7);
                            mo.restitution = mJson.value("restitution", 0.0);
                            if (!mo.name.empty())
                            {
                                sc.materialOverrides.push_back(mo);
                            }
                        }
                    }

                    if (subNode.contains("pairs") && subNode["pairs"].is_array())
                    {
                        for (const auto& pJson : subNode["pairs"])
                        {
                            if (!pJson.is_object()) continue;
                            MaterialPairOverride mp;
                            mp.materialA = pJson.value("materialA", "");
                            mp.materialB = pJson.value("materialB", "");
                            mp.staticFriction = pJson.value("staticFriction", 0.7);
                            mp.dynamicFriction = pJson.value("dynamicFriction", 0.6);
                            mp.rollingResistance = pJson.value("rollingResistance", 0.0);
                            mp.restitution = pJson.value("restitution", 0.0);
                            if (!mp.materialA.empty() && !mp.materialB.empty())
                            {
                                sc.materialPairs.push_back(mp);
                            }
                        }
                    }

                    subsystems[subName] = std::move(sc);
                }
            }

            return true;
        }
        catch (const std::exception& e)
        {
            Clear();
            if (outError) *outError = std::string("JSON parse error in calibrated.json: ") + e.what();
            return false;
        }
    }

    std::string CalibrationOverlay::ToJsonString() const
    {
        nlohmann::json root;
        root["schemaVersion"] = schemaVersion;
        root["robotName"] = robotName;
        root["sourceHashes"] = {
            { "manifestSha256", recordedSourceHashes.manifestSha256 },
            { "sidecarSha256", recordedSourceHashes.sidecarSha256 },
            { "materialsSha256", recordedSourceHashes.materialsSha256 }
        };

        nlohmann::json subsJson = nlohmann::json::object();
        std::vector<std::string> subNames;
        subNames.reserve(subsystems.size());
        for (const auto& [name, _] : subsystems) subNames.push_back(name);
        std::sort(subNames.begin(), subNames.end());

        for (const auto& subName : subNames)
        {
            const auto& sc = subsystems.at(subName);
            nlohmann::json scJson;
            scJson["enabled"] = sc.enabled;
            scJson["sourceSha256"] = sc.sourceSha256;
            if (!sc.calibratedAtUtc.empty()) scJson["calibratedAtUtc"] = sc.calibratedAtUtc;
            if (!sc.fitMode.empty()) scJson["fitMode"] = sc.fitMode;

            if (!sc.residualRms.empty())
            {
                nlohmann::json rmsJson = nlohmann::json::object();
                for (const auto& [k, v] : sc.residualRms) rmsJson[k] = v;
                scJson["residualRms"] = rmsJson;
            }

            nlohmann::json paramsJson = nlohmann::json::object();
            std::vector<std::string> pKeys;
            pKeys.reserve(sc.parameters.size());
            for (const auto& [k, _] : sc.parameters) pKeys.push_back(k);
            std::sort(pKeys.begin(), pKeys.end());
            for (const auto& k : pKeys)
            {
                const auto& e = sc.parameters.at(k);
                nlohmann::json pj = {
                    { "value", e.value },
                    { "unit", e.unit },
                    { "sigma", e.sigma }
                };
                paramsJson[k] = pj;
            }
            scJson["parameters"] = paramsJson;

            if (!sc.materialOverrides.empty())
            {
                nlohmann::json matsJson = nlohmann::json::array();
                for (const auto& mo : sc.materialOverrides)
                {
                    matsJson.push_back({
                        { "name", mo.name },
                        { "densityKgM3", mo.densityKgM3 },
                        { "friction", mo.friction },
                        { "restitution", mo.restitution }
                    });
                }
                scJson["materials"] = matsJson;
            }

            if (!sc.materialPairs.empty())
            {
                nlohmann::json pairsJson = nlohmann::json::array();
                for (const auto& mp : sc.materialPairs)
                {
                    pairsJson.push_back({
                        { "materialA", mp.materialA },
                        { "materialB", mp.materialB },
                        { "staticFriction", mp.staticFriction },
                        { "dynamicFriction", mp.dynamicFriction },
                        { "rollingResistance", mp.rollingResistance },
                        { "restitution", mp.restitution }
                    });
                }
                scJson["pairs"] = pairsJson;
            }

            subsJson[subName] = scJson;
        }
        root["subsystems"] = subsJson;
        return root.dump(2);
    }

    bool CalibrationOverlay::SaveToFile(const std::string& filepath, std::string* outError) const
    {
        namespace fs = std::filesystem;
        try
        {
            const fs::path target(filepath);
            std::string filename = target.filename().string();
            std::transform(filename.begin(), filename.end(), filename.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            if (filename != "calibrated.json")
            {
                if (outError) *outError = "Refusing to overwrite non-calibration file: " + filepath +
                                          " (export filename must be calibrated.json)";
                return false;
            }
            if (target.has_parent_path())
            {
                fs::create_directories(target.parent_path());
            }

            const fs::path tmpPath = target.string() + ".tmp";
            {
                std::ofstream out(tmpPath, std::ios::binary | std::ios::trunc);
                if (!out.is_open())
                {
                    if (outError) *outError = "Failed to open temp file for writing: " + tmpPath.string();
                    return false;
                }
                out << ToJsonString() << "\n";
                if (!out.good())
                {
                    if (outError) *outError = "Failed flushing calibration JSON to: " + tmpPath.string();
                    return false;
                }
            }

            std::error_code ec;
            fs::rename(tmpPath, target, ec);
            if (ec)
            {
                fs::remove(target, ec);
                ec.clear();
                fs::rename(tmpPath, target, ec);
                if (ec)
                {
                    fs::remove(tmpPath, ec);
                    if (outError) *outError = "Atomic replace failed for " + filepath + ": " + ec.message();
                    return false;
                }
            }
            return true;
        }
        catch (const std::exception& e)
        {
            if (outError) *outError = std::string("Exception writing calibration file: ") + e.what();
            return false;
        }
    }

    std::vector<SubsystemStatus> CalibrationOverlay::EvaluateStatuses(const CalibrationSourceHashes& currentHashes) const
    {
        std::set<std::string> allNames;
        for (const auto& [name, _] : currentHashes.subsystemHashes) allNames.insert(name);
        for (const auto& [name, _] : subsystems) allNames.insert(name);

        std::vector<SubsystemStatus> out;
        out.reserve(allNames.size());
        for (const auto& name : allNames)
        {
            SubsystemStatus st;
            st.subsystem = name;
            st.currentSha256 = currentHashes.GetSubsystemHash(name);

            auto it = subsystems.find(name);
            if (it == subsystems.end())
            {
                st.present = false;
                st.enabled = false;
                st.stale = false;
                st.message = "Uncalibrated (using sidecar/materials baseline)";
            }
            else
            {
                st.present = true;
                st.enabled = it->second.enabled;
                st.recordedSha256 = it->second.sourceSha256;
                st.stale = (!st.currentSha256.empty() && st.recordedSha256 != st.currentSha256);
                if (st.stale)
                {
                    st.message = "STALE: source manifest/sidecar/materials changed since calibration";
                }
                else if (!st.enabled)
                {
                    st.message = "Disabled by user";
                }
                else
                {
                    st.message = "Valid";
                }
            }
            out.push_back(std::move(st));
        }
        return out;
    }

    bool CalibrationOverlay::IsSubsystemValid(
        std::string_view subsystem,
        const CalibrationSourceHashes& currentHashes,
        bool allowStale,
        std::string* outReason) const
    {
        auto it = subsystems.find(std::string(subsystem));
        if (it == subsystems.end())
        {
            if (outReason) *outReason = "No calibration entry for subsystem";
            return false;
        }
        if (!it->second.enabled)
        {
            if (outReason) *outReason = "Subsystem calibration disabled";
            return false;
        }
        const std::string curHash = currentHashes.GetSubsystemHash(subsystem);
        if (!allowStale && !curHash.empty() && it->second.sourceSha256 != curHash)
        {
            if (outReason) *outReason = "Stale SHA-256 for subsystem '" + std::string(subsystem) + "'";
            return false;
        }
        return true;
    }

    bool CalibrationOverlay::TryGetValidSI(
        std::string_view subsystem,
        std::string_view paramKey,
        const CalibrationSourceHashes& currentHashes,
        double& outSI,
        bool allowStale) const
    {
        if (!IsSubsystemValid(subsystem, currentHashes, allowStale))
        {
            return false;
        }
        const auto& sc = subsystems.at(std::string(subsystem));
        auto pIt = sc.parameters.find(std::string(paramKey));
        if (pIt == sc.parameters.end())
        {
            return false;
        }
        outSI = CalibrationParameterRegistry::ClampToBounds(paramKey, pIt->second.siValue);
        return true;
    }

    void CalibrationOverlay::SetSubsystemCalibration(
        const std::string& subsystem,
        SubsystemCalibration calibration,
        const CalibrationSourceHashes& currentHashes)
    {
        calibration.enabled = true;
        const std::string curHash = currentHashes.GetSubsystemHash(subsystem);
        if (!curHash.empty())
        {
            calibration.sourceSha256 = curHash;
        }
        for (auto& [k, e] : calibration.parameters)
        {
            if (e.unit.empty())
            {
                if (const auto* spec = CalibrationParameterRegistry::FindSpec(k))
                {
                    e.unit = spec->unit;
                }
            }
            if (e.siValue == 0.0 && e.value != 0.0)
            {
                if (auto si = CalibrationParameterRegistry::ConvertToSI(e.value, e.unit, k))
                {
                    e.siValue = *si;
                }
                else
                {
                    e.siValue = CalibrationParameterRegistry::ClampToBounds(k, e.value);
                }
            }
            else
            {
                e.siValue = CalibrationParameterRegistry::ClampToBounds(k, e.siValue);
            }
        }
        recordedSourceHashes.manifestSha256 = currentHashes.manifestSha256;
        recordedSourceHashes.sidecarSha256 = currentHashes.sidecarSha256;
        recordedSourceHashes.materialsSha256 = currentHashes.materialsSha256;
        subsystems[subsystem] = std::move(calibration);
    }

    void CalibrationOverlay::MergeSubsystemCalibration(
        const std::string& subsystem,
        SubsystemCalibration calibration,
        const CalibrationSourceHashes& currentHashes)
    {
        auto it = subsystems.find(subsystem);
        if (it == subsystems.end())
        {
            SetSubsystemCalibration(subsystem, std::move(calibration), currentHashes);
            return;
        }
        SubsystemCalibration merged = it->second;
        merged.enabled = true;
        if (!calibration.fitMode.empty())
        {
            merged.fitMode = calibration.fitMode;
        }
        for (const auto& [k, e] : calibration.parameters)
        {
            merged.parameters[k] = e;
        }
        for (const auto& [k, v] : calibration.residualRms)
        {
            merged.residualRms[k] = v;
        }
        if (!calibration.materialOverrides.empty())
        {
            merged.materialOverrides = calibration.materialOverrides;
        }
        if (!calibration.materialPairs.empty())
        {
            merged.materialPairs = calibration.materialPairs;
        }
        SetSubsystemCalibration(subsystem, std::move(merged), currentHashes);
    }

    bool CalibrationOverlay::SetSubsystemEnabled(const std::string& subsystem, bool enabled)
    {
        auto it = subsystems.find(subsystem);
        if (it == subsystems.end())
        {
            return false;
        }
        it->second.enabled = enabled;
        return true;
    }

    bool CalibrationOverlay::RevertSubsystem(const std::string& subsystem)
    {
        return subsystems.erase(subsystem) > 0;
    }

    Robot::Schema::ElectricalConfig CalibrationOverlay::ResolveElectrical(
        const Robot::Schema::ElectricalConfig& baseSidecar,
        const CalibrationSourceHashes& currentHashes,
        bool allowStale) const
    {
        Robot::Schema::ElectricalConfig result = baseSidecar;
        double v = 0.0;
        if (TryGetValidSI("electrical", "electrical.openCircuitVoltageV", currentHashes, v, allowStale))
            result.openCircuitVoltageV = v;
        if (TryGetValidSI("electrical", "electrical.internalResistanceOhm", currentHashes, v, allowStale))
            result.internalResistanceOhm = v;
        if (TryGetValidSI("electrical", "electrical.quiescentCurrentA", currentHashes, v, allowStale))
            result.quiescentCurrentA = v;
        if (TryGetValidSI("electrical", "electrical.brownoutWarningV", currentHashes, v, allowStale))
            result.brownoutWarningV = v;
        if (TryGetValidSI("electrical", "electrical.brownoutShutoffV", currentHashes, v, allowStale))
            result.brownoutShutoffV = v;
        if (TryGetValidSI("electrical", "electrical.brownoutRecoveryV", currentHashes, v, allowStale))
            result.brownoutRecoveryV = v;
        if (TryGetValidSI("electrical", "electrical.regulatedRailVoltageV", currentHashes, v, allowStale))
            result.regulatedRailVoltageV = v;
        if (TryGetValidSI("electrical", "electrical.regulatedRailCurrentLimitA", currentHashes, v, allowStale))
            result.regulatedRailCurrentLimitA = v;
        if (TryGetValidSI("electrical", "electrical.regulatedRailEfficiency", currentHashes, v, allowStale))
            result.regulatedRailEfficiency = v;
        return result;
    }

    void CalibrationOverlay::ApplyToSwerveConfig(
        Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfg,
        const CalibrationSourceHashes& currentHashes,
        bool allowStale) const
    {
        double v = 0.0;
        if (TryGetValidSI("swerve", "swerve.steer.coulombFrictionTorqueNm", currentHashes, v, allowStale))
            cfg.steer.coulombFrictionTorque = v;
        if (TryGetValidSI("swerve", "swerve.steer.viscousDampingNmsPerRad", currentHashes, v, allowStale))
            cfg.steer.viscousDamping = v;
        if (TryGetValidSI("swerve", "swerve.steer.housingInertiaKgM2", currentHashes, v, allowStale))
            cfg.steer.steerHousingInertia = v;
        if (TryGetValidSI("swerve", "swerve.steer.scrubEffectiveRadiusM", currentHashes, v, allowStale))
            cfg.steer.scrubEffectiveRadius = v;
        if (TryGetValidSI("swerve", "swerve.steer.scrubStaticToKineticRatio", currentHashes, v, allowStale))
            cfg.steer.scrubStaticToKineticRatio = v;
        if (TryGetValidSI("swerve", "swerve.steer.coupleRatio", currentHashes, v, allowStale))
            cfg.steer.coupleRatio = v;
        if (TryGetValidSI("swerve", "swerve.steer.voltageDeadbandV", currentHashes, v, allowStale))
            cfg.steer.voltageDeadbandV = v;
        if (TryGetValidSI("swerve", "swerve.steer.efficiency", currentHashes, v, allowStale))
        {
            cfg.steer.motor = Actuation::DCMotorModel(
                cfg.steer.motor.GetNominalVoltage(),
                cfg.steer.motor.GetStallTorque(),
                cfg.steer.motor.GetStallCurrent(),
                cfg.steer.motor.GetFreeSpeed(),
                cfg.steer.motor.GetFreeCurrent(),
                cfg.steer.motor.GetRotorInertia(),
                cfg.steer.motor.GetGearRatio(),
                v);
        }

        if (TryGetValidSI("swerve", "swerve.drive.coulombFrictionTorqueNm", currentHashes, v, allowStale))
            cfg.drive.coulombFrictionTorque = v;
        if (TryGetValidSI("swerve", "swerve.drive.viscousDampingNmsPerRad", currentHashes, v, allowStale))
            cfg.drive.viscousDamping = v;
        if (TryGetValidSI("swerve", "swerve.drive.voltageDeadbandV", currentHashes, v, allowStale))
            cfg.drive.voltageDeadbandV = v;
        if (TryGetValidSI("swerve", "swerve.drive.efficiency", currentHashes, v, allowStale))
        {
            cfg.drive.motor = Actuation::DCMotorModel(
                cfg.drive.motor.GetNominalVoltage(),
                cfg.drive.motor.GetStallTorque(),
                cfg.drive.motor.GetStallCurrent(),
                cfg.drive.motor.GetFreeSpeed(),
                cfg.drive.motor.GetFreeCurrent(),
                cfg.drive.motor.GetRotorInertia(),
                cfg.drive.motor.GetGearRatio(),
                v);
        }

        if (TryGetValidSI("swerve", "swerve.tire.rollingResistanceCoeff", currentHashes, v, allowStale))
            cfg.tire.rollingResistance = v;
        if (TryGetValidSI("swerve", "swerve.tire.muStatic", currentHashes, v, allowStale))
            cfg.tire.muStatic = v;
        if (TryGetValidSI("swerve", "swerve.tire.muKinetic", currentHashes, v, allowStale))
            cfg.tire.muKinetic = v;
        if (TryGetValidSI("swerve", "swerve.tire.lateralFrictionRatio", currentHashes, v, allowStale))
            cfg.tire.lateralFrictionRatio = v;
        if (TryGetValidSI("swerve", "swerve.tire.wheelRadiusM", currentHashes, v, allowStale))
            cfg.tire.wheelRadius = v;
        if (TryGetValidSI("swerve", "swerve.tire.loadSensitivityBeta", currentHashes, v, allowStale))
            cfg.tire.loadSensitivityBeta = v;
        if (TryGetValidSI("swerve", "swerve.tire.stribeckVelocityMps", currentHashes, v, allowStale))
            cfg.tire.stribeckVelocity = v;

        // Also honor calibrated material pairs if present and valid in materials subsystem
        if (IsSubsystemValid("materials", currentHashes, allowStale))
        {
            const auto& matSub = subsystems.at("materials");
            auto isCarpetName = [](std::string_view n) {
                return n == "carpet" || n == "bilinear_carpet";
            };
            auto isTireName = [](std::string_view n) {
                return n == "tire" || n == "colson_performa" || n == "sds_spike_grip_tread" || n == "wheel_sds_mk5_lumped";
            };
            double tireMu = -1.0, carpetMu = -1.0;
            for (const auto& mo : matSub.materialOverrides)
            {
                if (isTireName(mo.name)) tireMu = mo.friction;
                if (isCarpetName(mo.name)) carpetMu = mo.friction;
            }
            if (tireMu > 0.0 || carpetMu > 0.0)
            {
                const double mu = (tireMu > 0.0 && carpetMu > 0.0)
                    ? std::sqrt(tireMu * carpetMu)
                    : std::max(tireMu, carpetMu);
                cfg.tire.muStatic = mu;
                cfg.tire.muKinetic = mu * 0.9;
            }
            for (const auto& mp : matSub.materialPairs)
            {
                const bool isTireCarpet =
                    (isTireName(mp.materialA) && isCarpetName(mp.materialB)) ||
                    (isTireName(mp.materialB) && isCarpetName(mp.materialA));
                if (isTireCarpet)
                {
                    cfg.tire.muStatic = mp.staticFriction;
                    cfg.tire.muKinetic = mp.dynamicFriction;
                    if (mp.rollingResistance > 0.0)
                    {
                        cfg.tire.rollingResistance = mp.rollingResistance;
                    }
                }
            }
        }
    }

    void CalibrationOverlay::ApplyToMaterialLibrary(
        Robot::Schema::MaterialLibrary& materials,
        const CalibrationSourceHashes& currentHashes,
        bool allowStale) const
    {
        if (!IsSubsystemValid("materials", currentHashes, allowStale))
        {
            return;
        }
        const auto& matSub = subsystems.at("materials");
        for (const auto& mo : matSub.materialOverrides)
        {
            Robot::Schema::MaterialProperties props;
            if (const auto* existing = materials.GetMaterial(mo.name))
            {
                props = *existing;
            }
            else
            {
                props.name = mo.name;
            }
            props.densityKgM3 = mo.densityKgM3;
            props.friction = mo.friction;
            props.restitution = mo.restitution;
            materials.RegisterMaterial(props);
        }
        for (const auto& mp : matSub.materialPairs)
        {
            Robot::Schema::MaterialPairProperties props;
            if (const auto* existing = materials.GetMaterialPair(mp.materialA, mp.materialB))
            {
                props = *existing;
            }
            else
            {
                props.materialA = mp.materialA;
                props.materialB = mp.materialB;
            }
            props.staticFriction = mp.staticFriction;
            props.dynamicFriction = mp.dynamicFriction;
            props.rollingResistance = mp.rollingResistance;
            props.restitution = mp.restitution;
            materials.RegisterMaterialPair(props);
        }
    }
}
