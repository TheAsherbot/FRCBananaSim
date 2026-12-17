/**
 * @file LimelightProfileStore.cpp
 * @brief Implementation of non-destructive Limelight runtime override persistence (limelight_profiles.json).
 */

#include "Vision/LimelightProfileStore.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <fstream>

namespace FRCBananaSim::Vision
{
    std::filesystem::path LimelightProfileStore::ResolveDefaultPath()
    {
        const std::filesystem::path candidates[] = {
            std::filesystem::path("FRCBananaSim/Resources/Config/limelight_profiles.json"),
            std::filesystem::path("Resources/Config/limelight_profiles.json"),
            std::filesystem::path("../FRCBananaSim/Resources/Config/limelight_profiles.json")
        };
        for (const auto& c : candidates)
        {
            if (std::filesystem::exists(c)) return c;
            if (c.has_parent_path() && std::filesystem::exists(c.parent_path())) return c;
        }
        return candidates[0];
    }

    const LimelightCameraOverride* LimelightProfileStore::FindOverride(
        const std::string& robotKey,
        const std::string& cameraName) const
    {
        const std::string rKey = robotKey.empty() ? "default" : robotKey;
        auto rit = overrides_.find(rKey);
        if (rit == overrides_.end()) return nullptr;
        auto cit = rit->second.find(cameraName);
        return (cit != rit->second.end()) ? &cit->second : nullptr;
    }

    void LimelightProfileStore::SetOverride(
        const std::string& robotKey,
        const std::string& cameraName,
        const LimelightCameraOverride& ov)
    {
        const std::string rKey = robotKey.empty() ? "default" : robotKey;
        overrides_[rKey][cameraName] = ov;
    }

    void LimelightProfileStore::ClearOverride(const std::string& robotKey, const std::string& cameraName)
    {
        const std::string rKey = robotKey.empty() ? "default" : robotKey;
        auto rit = overrides_.find(rKey);
        if (rit == overrides_.end()) return;
        rit->second.erase(cameraName);
        if (rit->second.empty()) overrides_.erase(rit);
    }

    void LimelightProfileStore::ApplyToCamera(
        const std::string& robotKey,
        Robot::Schema::RobotCameraConfig& cam) const
    {
        const LimelightCameraOverride* ov = FindOverride(robotKey, cam.name);
        if (!ov) return;

        if (ov->hasActivePipeline) cam.activePipeline = std::clamp(ov->activePipeline, 0, 9);
        if (ov->hasExposureMs) cam.optics.exposureTimeMs = std::clamp(ov->exposureTimeMs, 0.05, 100.0);
        if (ov->hasGain) cam.optics.gain = std::clamp(ov->gain, 0.05, 32.0);
        if (ov->hasBlackLevel) cam.optics.blackLevel = std::clamp(ov->blackLevel, 0.0, 0.5);
        if (ov->hasSensorNoise) cam.optics.sensorNoiseStdDev = std::clamp(ov->sensorNoiseStdDev, 0.0, 0.25);
        if (ov->hasBloom) cam.optics.bloomIntensity = std::clamp(ov->bloomIntensity, 0.0, 2.0);
        if (ov->hasShutter)
        {
            cam.optics.shutterMode = (ov->shutterMode == "rolling") ? "rolling" : "global";
            cam.optics.rollingShutterReadoutS = std::clamp(ov->rollingShutterReadoutS, 0.0, 0.1);
        }
        if (ov->hasLatency)
        {
            cam.optics.latencyPreset = ov->latencyPreset;
            cam.optics.extraPipelineDelayMs = std::clamp(ov->extraPipelineDelayMs, 0.0, 200.0);
            cam.optics.latencyJitterMs = std::clamp(ov->latencyJitterMs, 0.0, 50.0);
            cam.optics.frameDropPct = std::clamp(ov->frameDropPct, 0.0, 95.0);
        }
        if (ov->hasRobotSpacePoseOverride)
        {
            cam.mountOffsetM = ov->mountOffsetM;
            cam.mountRotationQuat = glm::normalize(ov->mountRotationQuat);
        }

        for (const auto& [slot, pipeOv] : ov->pipelineOverrides)
        {
            bool replaced = false;
            for (auto& existing : cam.pipelines)
            {
                if (existing.index == slot)
                {
                    existing = pipeOv;
                    replaced = true;
                    break;
                }
            }
            if (!replaced)
            {
                cam.pipelines.push_back(pipeOv);
            }
        }
    }

    bool LimelightProfileStore::LoadFromFile(const std::filesystem::path& path, std::string* outError)
    {
        if (!std::filesystem::exists(path)) return false;
        try
        {
            std::ifstream ifs(path);
            if (!ifs.is_open())
            {
                if (outError) *outError = "Failed to open " + path.string();
                return false;
            }
            nlohmann::json root;
            ifs >> root;
            overrides_.clear();

            if (!root.is_object() || !root.contains("robots") || !root["robots"].is_object())
            {
                return true;
            }

            for (auto rIt = root["robots"].begin(); rIt != root["robots"].end(); ++rIt)
            {
                if (!rIt.value().is_object()) continue;
                for (auto cIt = rIt.value().begin(); cIt != rIt.value().end(); ++cIt)
                {
                    if (!cIt.value().is_object()) continue;
                    const auto& j = cIt.value();
                    LimelightCameraOverride ov;
                    if (j.contains("activePipeline"))
                    {
                        ov.hasActivePipeline = true;
                        ov.activePipeline = j.value("activePipeline", 0);
                    }
                    if (j.contains("exposureTimeMs"))
                    {
                        ov.hasExposureMs = true;
                        ov.exposureTimeMs = j.value("exposureTimeMs", 4.0);
                    }
                    if (j.contains("gain"))
                    {
                        ov.hasGain = true;
                        ov.gain = j.value("gain", 1.0);
                    }
                    if (j.contains("blackLevel"))
                    {
                        ov.hasBlackLevel = true;
                        ov.blackLevel = j.value("blackLevel", 0.0);
                    }
                    if (j.contains("sensorNoiseStdDev"))
                    {
                        ov.hasSensorNoise = true;
                        ov.sensorNoiseStdDev = j.value("sensorNoiseStdDev", 0.015);
                    }
                    if (j.contains("bloomIntensity"))
                    {
                        ov.hasBloom = true;
                        ov.bloomIntensity = j.value("bloomIntensity", 0.15);
                    }
                    if (j.contains("shutterMode"))
                    {
                        ov.hasShutter = true;
                        ov.shutterMode = j.value("shutterMode", std::string("global"));
                        ov.rollingShutterReadoutS = j.value("rollingShutterReadoutS", 0.0);
                    }
                    if (j.contains("latencyPreset") || j.contains("extraPipelineDelayMs") || j.contains("latencyJitterMs") || j.contains("frameDropPct"))
                    {
                        ov.hasLatency = true;
                        ov.latencyPreset = j.value("latencyPreset", std::string("hardware_typical"));
                        ov.extraPipelineDelayMs = j.value("extraPipelineDelayMs", 14.0);
                        ov.latencyJitterMs = j.value("latencyJitterMs", 2.5);
                        ov.frameDropPct = j.value("frameDropPct", 0.0);
                    }
                    if (j.contains("mountOffset_m") && j["mountOffset_m"].is_array() && j["mountOffset_m"].size() >= 3)
                    {
                        ov.hasRobotSpacePoseOverride = true;
                        ov.mountOffsetM = {
                            j["mountOffset_m"][0].get<double>(),
                            j["mountOffset_m"][1].get<double>(),
                            j["mountOffset_m"][2].get<double>()
                        };
                    }
                    if (j.contains("mountRotationQuat") && j["mountRotationQuat"].is_array() && j["mountRotationQuat"].size() >= 4)
                    {
                        ov.hasRobotSpacePoseOverride = true;
                        ov.mountRotationQuat = glm::dquat(
                            j["mountRotationQuat"][0].get<double>(),
                            j["mountRotationQuat"][1].get<double>(),
                            j["mountRotationQuat"][2].get<double>(),
                            j["mountRotationQuat"][3].get<double>());
                    }
                    if (j.contains("visual") && j["visual"].is_object())
                    {
                        const auto& vj = j["visual"];
                        auto& v = ov.visual;
                        v.has = true;
                        v.tierOverride = std::clamp(vj.value("tierOverride", -1), -1, 4);
                        v.autoNormalizeExposure = vj.value("autoNormalizeExposure", true);
                        v.referenceExposureMs = std::clamp(vj.value("referenceExposureMs", 4.0), 0.05, 100.0);
                        v.exposureCompensationEv = std::clamp(vj.value("exposureCompensationEv", 0.0), -8.0, 8.0);
                        v.shotNoiseStrength = std::clamp(vj.value("shotNoiseStrength", 0.012), 0.0, 0.25);
                        v.monochromeNoise = vj.value("monochromeNoise", false);
                        v.bloomEnabled = vj.value("bloomEnabled", true);
                        v.bloomThreshold = std::clamp(vj.value("bloomThreshold", 1.15), 0.0, 8.0);
                        v.toneMapMode = std::clamp(vj.value("toneMapMode", 0), 0, 4);
                        v.gamma = std::clamp(vj.value("gamma", 2.2), 0.1, 4.0);
                        v.enableDistortion = vj.value("enableDistortion", true);
                        v.enableMotionBlur = vj.value("enableMotionBlur", true);
                        v.motionBlurSamples = std::clamp(vj.value("motionBlurSamples", 12), 1, 64);
                    }
                    if (j.contains("pipelines") && j["pipelines"].is_object())
                    {
                        for (auto pIt = j["pipelines"].begin(); pIt != j["pipelines"].end(); ++pIt)
                        {
                            if (!pIt.value().is_object()) continue;
                            const auto& pj = pIt.value();
                            Robot::Schema::VisionPipelineConfig p;
                            p.index = pj.value("index", 0);
                            p.name = pj.value("name", p.name);
                            p.type = pj.value("type", p.type);
                            p.jsonDumpEnabled = pj.value("jsonDumpEnabled", false);
                            p.tagFamily = pj.value("tagFamily", p.tagFamily);
                            p.decimate = pj.value("decimate", 1.0);
                            p.enableMegaTag2 = pj.value("enableMegaTag2", true);
                            p.imuMode = pj.value("imuMode", 0);
                            p.minAreaPct = pj.value("minAreaPct", p.minAreaPct);
                            p.maxAreaPct = pj.value("maxAreaPct", p.maxAreaPct);
                            if (pj.contains("cropRect") && pj["cropRect"].is_array() && pj["cropRect"].size() >= 4)
                            {
                                for (int k = 0; k < 4; ++k) p.cropRect[k] = pj["cropRect"][k].get<double>();
                            }
                            if (pj.contains("hsvMin") && pj["hsvMin"].is_array() && pj["hsvMin"].size() >= 3)
                            {
                                for (int k = 0; k < 3; ++k) p.hsvMin[k] = pj["hsvMin"][k].get<double>();
                            }
                            if (pj.contains("hsvMax") && pj["hsvMax"].is_array() && pj["hsvMax"].size() >= 3)
                            {
                                for (int k = 0; k < 3; ++k) p.hsvMax[k] = pj["hsvMax"][k].get<double>();
                            }
                            if (pj.contains("targetClasses") && pj["targetClasses"].is_array())
                            {
                                for (const auto& tc : pj["targetClasses"])
                                {
                                    if (tc.is_string()) p.targetClasses.push_back(tc.get<std::string>());
                                }
                            }
                            p.modelPath = pj.value("modelPath", p.modelPath);
                            p.labelsPath = pj.value("labelsPath", p.labelsPath);
                            p.confidenceThreshold = pj.value("confidenceThreshold", p.confidenceThreshold);
                            p.nmsIouThreshold = pj.value("nmsIouThreshold", p.nmsIouThreshold);
                            p.erosionSteps = pj.value("erosionSteps", p.erosionSteps);
                            p.dilationSteps = pj.value("dilationSteps", p.dilationSteps);
                            p.minAspectRatio = pj.value("minAspectRatio", p.minAspectRatio);
                            p.maxAspectRatio = pj.value("maxAspectRatio", p.maxAspectRatio);
                            p.minFullness = pj.value("minFullness", p.minFullness);
                            p.sortMode = pj.value("sortMode", p.sortMode);
                            ov.pipelineOverrides[p.index] = p;
                        }
                    }
                    overrides_[rIt.key()][cIt.key()] = ov;
                }
            }
            return true;
        }
        catch (const std::exception& e)
        {
            if (outError) *outError = std::string("LimelightProfileStore load failed: ") + e.what();
            return false;
        }
    }

    bool LimelightProfileStore::SaveToFile(const std::filesystem::path& path, std::string* outError) const
    {
        try
        {
            if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
            nlohmann::json root;
            root["schemaVersion"] = "1.0.0";
            nlohmann::json robotsJson = nlohmann::json::object();

            for (const auto& [rKey, camMap] : overrides_)
            {
                nlohmann::json rNode = nlohmann::json::object();
                for (const auto& [cName, ov] : camMap)
                {
                    nlohmann::json cNode = nlohmann::json::object();
                    if (ov.hasActivePipeline) cNode["activePipeline"] = ov.activePipeline;
                    if (ov.hasExposureMs) cNode["exposureTimeMs"] = ov.exposureTimeMs;
                    if (ov.hasGain) cNode["gain"] = ov.gain;
                    if (ov.hasBlackLevel) cNode["blackLevel"] = ov.blackLevel;
                    if (ov.hasSensorNoise) cNode["sensorNoiseStdDev"] = ov.sensorNoiseStdDev;
                    if (ov.hasBloom) cNode["bloomIntensity"] = ov.bloomIntensity;
                    if (ov.hasShutter)
                    {
                        cNode["shutterMode"] = ov.shutterMode;
                        cNode["rollingShutterReadoutS"] = ov.rollingShutterReadoutS;
                    }
                    if (ov.hasLatency)
                    {
                        cNode["latencyPreset"] = ov.latencyPreset;
                        cNode["extraPipelineDelayMs"] = ov.extraPipelineDelayMs;
                        cNode["latencyJitterMs"] = ov.latencyJitterMs;
                        cNode["frameDropPct"] = ov.frameDropPct;
                    }
                    if (ov.hasRobotSpacePoseOverride)
                    {
                        cNode["mountOffset_m"] = { ov.mountOffsetM.x, ov.mountOffsetM.y, ov.mountOffsetM.z };
                        cNode["mountRotationQuat"] = {
                            ov.mountRotationQuat.w, ov.mountRotationQuat.x,
                            ov.mountRotationQuat.y, ov.mountRotationQuat.z
                        };
                    }
                    if (ov.visual.has)
                    {
                        const auto& v = ov.visual;
                        cNode["visual"] = {
                            { "tierOverride", v.tierOverride },
                            { "autoNormalizeExposure", v.autoNormalizeExposure },
                            { "referenceExposureMs", v.referenceExposureMs },
                            { "exposureCompensationEv", v.exposureCompensationEv },
                            { "shotNoiseStrength", v.shotNoiseStrength },
                            { "monochromeNoise", v.monochromeNoise },
                            { "bloomEnabled", v.bloomEnabled },
                            { "bloomThreshold", v.bloomThreshold },
                            { "toneMapMode", v.toneMapMode },
                            { "gamma", v.gamma },
                            { "enableDistortion", v.enableDistortion },
                            { "enableMotionBlur", v.enableMotionBlur },
                            { "motionBlurSamples", v.motionBlurSamples }
                        };
                    }
                    if (!ov.pipelineOverrides.empty())
                    {
                        nlohmann::json pipes = nlohmann::json::object();
                        for (const auto& [slot, p] : ov.pipelineOverrides)
                        {
                            nlohmann::json pj;
                            pj["index"] = p.index;
                            pj["name"] = p.name;
                            pj["type"] = p.type;
                            pj["jsonDumpEnabled"] = p.jsonDumpEnabled;
                            pj["tagFamily"] = p.tagFamily;
                            pj["decimate"] = p.decimate;
                            pj["enableMegaTag2"] = p.enableMegaTag2;
                            pj["imuMode"] = p.imuMode;
                            pj["minAreaPct"] = p.minAreaPct;
                            pj["maxAreaPct"] = p.maxAreaPct;
                            pj["cropRect"] = { p.cropRect[0], p.cropRect[1], p.cropRect[2], p.cropRect[3] };
                            pj["hsvMin"] = { p.hsvMin[0], p.hsvMin[1], p.hsvMin[2] };
                            pj["hsvMax"] = { p.hsvMax[0], p.hsvMax[1], p.hsvMax[2] };
                            if (!p.targetClasses.empty()) pj["targetClasses"] = p.targetClasses;
                            if (!p.modelPath.empty()) pj["modelPath"] = p.modelPath;
                            if (!p.labelsPath.empty()) pj["labelsPath"] = p.labelsPath;
                            pj["confidenceThreshold"] = p.confidenceThreshold;
                            pj["nmsIouThreshold"] = p.nmsIouThreshold;
                            pj["erosionSteps"] = p.erosionSteps;
                            pj["dilationSteps"] = p.dilationSteps;
                            pj["minAspectRatio"] = p.minAspectRatio;
                            pj["maxAspectRatio"] = p.maxAspectRatio;
                            pj["minFullness"] = p.minFullness;
                            pj["sortMode"] = p.sortMode;
                            pipes[std::to_string(slot)] = pj;
                        }
                        cNode["pipelines"] = pipes;
                    }
                    rNode[cName] = cNode;
                }
                robotsJson[rKey] = rNode;
            }
            root["robots"] = robotsJson;

            std::ofstream ofs(path);
            if (!ofs.is_open())
            {
                if (outError) *outError = "Could not write " + path.string();
                return false;
            }
            ofs << root.dump(2) << '\n';
            return true;
        }
        catch (const std::exception& e)
        {
            if (outError) *outError = std::string("LimelightProfileStore save failed: ") + e.what();
            return false;
        }
    }
}
