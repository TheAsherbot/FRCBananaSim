/**
 * @file RenderSettings.cpp
 * @brief Implementation of Block 9 render profiles, venue presets, and JSON persistence.
 */

#include "Renderer/RenderSettings.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <fstream>
#include <system_error>

namespace FRCBananaSim::Renderer
{
    namespace
    {
        using json = nlohmann::json;

        json Vec3ToJson(const glm::vec3& v)
        {
            return json::array({ v.x, v.y, v.z });
        }

        json Vec4ToJson(const glm::vec4& v)
        {
            return json::array({ v.x, v.y, v.z, v.w });
        }

        glm::vec3 JsonToVec3(const json& j, const glm::vec3& fallback)
        {
            if (j.is_array() && j.size() >= 3)
            {
                return glm::vec3(
                    j[0].get<float>(),
                    j[1].get<float>(),
                    j[2].get<float>());
            }
            return fallback;
        }

        glm::vec4 JsonToVec4(const json& j, const glm::vec4& fallback)
        {
            if (j.is_array() && j.size() >= 4)
            {
                return glm::vec4(
                    j[0].get<float>(),
                    j[1].get<float>(),
                    j[2].get<float>(),
                    j[3].get<float>());
            }
            return fallback;
        }

        json MaterialOverrideToJson(const MaterialOverrideEntry& e)
        {
            return json{
                { "overrideEnabled", e.overrideEnabled },
                { "baseColorFactor", Vec4ToJson(e.baseColorFactor) },
                { "metallicFactor", e.metallicFactor },
                { "roughnessFactor", e.roughnessFactor },
                { "clearcoatFactor", e.clearcoatFactor },
                { "clearcoatRoughnessFactor", e.clearcoatRoughnessFactor },
                { "emissiveFactor", Vec3ToJson(e.emissiveFactor) },
                { "emissiveStrength", e.emissiveStrength },
                { "alphaFactor", e.alphaFactor },
                { "scratchMultiplier", e.scratchMultiplier },
                { "doubleSided", e.doubleSided },
                { "allianceLink", static_cast<int>(e.allianceLink) }
            };
        }

        MaterialOverrideEntry JsonToMaterialOverride(const json& j)
        {
            MaterialOverrideEntry e;
            e.overrideEnabled = j.value("overrideEnabled", true);
            if (j.contains("baseColorFactor")) e.baseColorFactor = JsonToVec4(j["baseColorFactor"], e.baseColorFactor);
            e.metallicFactor = std::clamp(j.value("metallicFactor", e.metallicFactor), 0.0f, 1.0f);
            e.roughnessFactor = std::clamp(j.value("roughnessFactor", e.roughnessFactor), 0.02f, 1.0f);
            e.clearcoatFactor = std::clamp(j.value("clearcoatFactor", e.clearcoatFactor), 0.0f, 1.0f);
            e.clearcoatRoughnessFactor = std::clamp(j.value("clearcoatRoughnessFactor", e.clearcoatRoughnessFactor), 0.02f, 1.0f);
            if (j.contains("emissiveFactor")) e.emissiveFactor = JsonToVec3(j["emissiveFactor"], e.emissiveFactor);
            e.emissiveStrength = std::clamp(j.value("emissiveStrength", e.emissiveStrength), 0.0f, 20.0f);
            e.alphaFactor = std::clamp(j.value("alphaFactor", e.alphaFactor), 0.0f, 1.0f);
            e.scratchMultiplier = std::clamp(j.value("scratchMultiplier", e.scratchMultiplier), 0.0f, 4.0f);
            e.doubleSided = j.value("doubleSided", e.doubleSided);
            int linkInt = std::clamp(j.value("allianceLink", 0), 0, 3);
            e.allianceLink = static_cast<AllianceLinkType>(linkInt);
            return e;
        }

        json RenderProfileToJson(const RenderProfile& p)
        {
            json overridesJson = json::object();
            for (const auto& [k, v] : p.materialOverrides)
            {
                overridesJson[k] = MaterialOverrideToJson(v);
            }

            json lightOverrides = json::array();
            for (const auto& lo : p.rig.individualOverrides)
            {
                lightOverrides.push_back(json{
                    { "index", lo.index },
                    { "enabled", lo.enabled },
                    { "posOffset", Vec3ToJson(lo.posOffset) },
                    { "aimOffset", Vec3ToJson(lo.aimOffset) },
                    { "hasColorOverride", lo.hasColorOverride },
                    { "colorOverride", Vec3ToJson(lo.colorOverride) },
                    { "intensityScale", lo.intensityScale },
                    { "castsShadow", lo.castsShadow }
                });
            }

            return json{
                { "profileName", p.profileName },
                { "fidelityTier", static_cast<int>(p.fidelityTier) },
                { "diagnosticMode", static_cast<int>(p.diagnosticMode) },
                { "rig", {
                    { "fixtureType", static_cast<int>(p.rig.fixtureType) },
                    { "arrangement", static_cast<int>(p.rig.arrangement) },
                    { "lightCount", p.rig.lightCount },
                    { "ceilingHeightM", p.rig.ceilingHeightM },
                    { "arenaLengthM", p.rig.arenaLengthM },
                    { "arenaWidthM", p.rig.arenaWidthM },
                    { "beamSpreadScale", p.rig.beamSpreadScale },
                    { "kelvin", p.rig.kelvin },
                    { "useCustomRgb", p.rig.useCustomRgb },
                    { "customRgb", Vec3ToJson(p.rig.customRgb) },
                    { "masterIntensity", p.rig.masterIntensity },
                    { "criTint", p.rig.criTint },
                    { "individualOverrides", lightOverrides }
                } },
                { "shadows", {
                    { "projectionMode", static_cast<int>(p.shadows.projectionMode) },
                    { "filterMode", static_cast<int>(p.shadows.filterMode) },
                    { "resolution", p.shadows.resolution },
                    { "csmCascadeCount", p.shadows.csmCascadeCount },
                    { "csmMaxDistanceM", p.shadows.csmMaxDistanceM },
                    { "csmSplitLambda", p.shadows.csmSplitLambda },
                    { "spotMaxShadowLights", p.shadows.spotMaxShadowLights },
                    { "bias", p.shadows.bias },
                    { "normalBias", p.shadows.normalBias },
                    { "pcssLightSizeScale", p.shadows.pcssLightSizeScale },
                    { "vsmBleedReduction", p.shadows.vsmBleedReduction },
                    { "vsmBlurPasses", p.shadows.vsmBlurPasses }
                } },
                { "ibl", {
                    { "enabled", p.ibl.enabled },
                    { "useCustomHdr", p.ibl.useCustomHdr },
                    { "customHdrPath", p.ibl.customHdrPath },
                    { "backdropStyle", static_cast<int>(p.ibl.backdropStyle) },
                    { "intensity", p.ibl.intensity },
                    { "floorBounceTint", Vec3ToJson(p.ibl.floorBounceTint) },
                    { "backdropExposure", p.ibl.backdropExposure }
                } },
                { "wear", {
                    { "preset", static_cast<int>(p.wear.preset) },
                    { "wearIntensity", p.wear.wearIntensity },
                    { "scratchScale", p.wear.scratchScale },
                    { "scuffScale", p.wear.scuffScale },
                    { "applyToPolycarbonate", p.wear.applyToPolycarbonate },
                    { "applyToMetals", p.wear.applyToMetals },
                    { "applyToField", p.wear.applyToField }
                } },
                { "postProcess", {
                    { "toneMapMode", static_cast<int>(p.postProcess.toneMapMode) },
                    { "exposureEv", p.postProcess.exposureEv },
                    { "bloomEnabled", p.postProcess.bloomEnabled },
                    { "bloomThreshold", p.postProcess.bloomThreshold },
                    { "bloomIntensity", p.postProcess.bloomIntensity },
                    { "gamma", p.postProcess.gamma }
                } },
                { "allianceEmissive", {
                    { "mode", static_cast<int>(p.allianceEmissive.mode) },
                    { "customRgb", Vec3ToJson(p.allianceEmissive.customRgb) },
                    { "emissiveStrength", p.allianceEmissive.emissiveStrength },
                    { "pulseSpeedHz", p.allianceEmissive.pulseSpeedHz },
                    { "pulseDepth", p.allianceEmissive.pulseDepth }
                } },
                { "smartPbr", {
                    { "enabled", p.smartPbr.enabled },
                    { "renderRobotGlbMeshes", p.smartPbr.renderRobotGlbMeshes },
                    { "renderBumpersOnGlb", p.smartPbr.renderBumpersOnGlb },
                    { "cullInvisibleHelpers", p.smartPbr.cullInvisibleHelpers },
                    { "doubleSidedFallback", p.smartPbr.doubleSidedFallback },
                    { "forceSmoothNormals", p.smartPbr.forceSmoothNormals }
                } },
                { "materialOverrides", overridesJson }
            };
        }

        RenderProfile JsonToRenderProfile(const json& j, const RenderProfile& defaults)
        {
            RenderProfile p = defaults;
            p.profileName = j.value("profileName", p.profileName);
            p.fidelityTier = static_cast<RenderFidelityTier>(std::clamp(j.value("fidelityTier", static_cast<int>(p.fidelityTier)), 0, 4));
            p.diagnosticMode = static_cast<DiagnosticChannelMode>(std::clamp(j.value("diagnosticMode", static_cast<int>(p.diagnosticMode)), 0, 8));

            if (j.contains("rig") && j["rig"].is_object())
            {
                const auto& r = j["rig"];
                p.rig.fixtureType = static_cast<FixtureType>(std::clamp(r.value("fixtureType", static_cast<int>(p.rig.fixtureType)), 0, 4));
                p.rig.arrangement = static_cast<RigArrangement>(std::clamp(r.value("arrangement", static_cast<int>(p.rig.arrangement)), 0, 4));
                p.rig.lightCount = std::clamp(r.value("lightCount", p.rig.lightCount), 1, 24);
                p.rig.ceilingHeightM = std::clamp(r.value("ceilingHeightM", p.rig.ceilingHeightM), 3.0f, 22.0f);
                p.rig.arenaLengthM = std::clamp(r.value("arenaLengthM", p.rig.arenaLengthM), 6.0f, 30.0f);
                p.rig.arenaWidthM = std::clamp(r.value("arenaWidthM", p.rig.arenaWidthM), 4.0f, 20.0f);
                p.rig.beamSpreadScale = std::clamp(r.value("beamSpreadScale", p.rig.beamSpreadScale), 0.35f, 2.0f);
                p.rig.kelvin = std::clamp(r.value("kelvin", p.rig.kelvin), 2200.0f, 8000.0f);
                p.rig.useCustomRgb = r.value("useCustomRgb", p.rig.useCustomRgb);
                if (r.contains("customRgb")) p.rig.customRgb = JsonToVec3(r["customRgb"], p.rig.customRgb);
                p.rig.masterIntensity = std::clamp(r.value("masterIntensity", p.rig.masterIntensity), 0.0f, 5.0f);
                p.rig.criTint = std::clamp(r.value("criTint", p.rig.criTint), -1.0f, 1.0f);
                p.rig.individualOverrides.clear();
                if (r.contains("individualOverrides") && r["individualOverrides"].is_array())
                {
                    for (const auto& loJ : r["individualOverrides"])
                    {
                        LightIndividualOverride lo;
                        lo.index = loJ.value("index", 0);
                        lo.enabled = loJ.value("enabled", true);
                        if (loJ.contains("posOffset")) lo.posOffset = JsonToVec3(loJ["posOffset"], lo.posOffset);
                        if (loJ.contains("aimOffset")) lo.aimOffset = JsonToVec3(loJ["aimOffset"], lo.aimOffset);
                        lo.hasColorOverride = loJ.value("hasColorOverride", false);
                        if (loJ.contains("colorOverride")) lo.colorOverride = JsonToVec3(loJ["colorOverride"], lo.colorOverride);
                        lo.intensityScale = std::clamp(loJ.value("intensityScale", 1.0f), 0.0f, 4.0f);
                        lo.castsShadow = loJ.value("castsShadow", true);
                        p.rig.individualOverrides.push_back(lo);
                    }
                }
            }

            if (j.contains("shadows") && j["shadows"].is_object())
            {
                const auto& s = j["shadows"];
                p.shadows.projectionMode = static_cast<ShadowProjectionMode>(std::clamp(s.value("projectionMode", static_cast<int>(p.shadows.projectionMode)), 0, 4));
                p.shadows.filterMode = static_cast<ShadowFilterMode>(std::clamp(s.value("filterMode", static_cast<int>(p.shadows.filterMode)), 0, 5));
                p.shadows.resolution = std::clamp(s.value("resolution", p.shadows.resolution), 512, 4096);
                p.shadows.csmCascadeCount = std::clamp(s.value("csmCascadeCount", p.shadows.csmCascadeCount), 2, 4);
                p.shadows.csmMaxDistanceM = std::clamp(s.value("csmMaxDistanceM", p.shadows.csmMaxDistanceM), 10.0f, 80.0f);
                p.shadows.csmSplitLambda = std::clamp(s.value("csmSplitLambda", p.shadows.csmSplitLambda), 0.0f, 1.0f);
                p.shadows.spotMaxShadowLights = std::clamp(s.value("spotMaxShadowLights", p.shadows.spotMaxShadowLights), 1, 16);
                p.shadows.bias = std::clamp(s.value("bias", p.shadows.bias), 0.0f, 0.05f);
                p.shadows.normalBias = std::clamp(s.value("normalBias", p.shadows.normalBias), 0.0f, 0.1f);
                p.shadows.pcssLightSizeScale = std::clamp(s.value("pcssLightSizeScale", p.shadows.pcssLightSizeScale), 0.1f, 4.0f);
                p.shadows.vsmBleedReduction = std::clamp(s.value("vsmBleedReduction", p.shadows.vsmBleedReduction), 0.0f, 0.9f);
                p.shadows.vsmBlurPasses = std::clamp(s.value("vsmBlurPasses", p.shadows.vsmBlurPasses), 0, 4);
            }

            if (j.contains("ibl") && j["ibl"].is_object())
            {
                const auto& ibl = j["ibl"];
                p.ibl.enabled = ibl.value("enabled", p.ibl.enabled);
                p.ibl.useCustomHdr = ibl.value("useCustomHdr", p.ibl.useCustomHdr);
                p.ibl.customHdrPath = ibl.value("customHdrPath", p.ibl.customHdrPath);
                p.ibl.backdropStyle = static_cast<SkyboxBackdropStyle>(std::clamp(ibl.value("backdropStyle", static_cast<int>(p.ibl.backdropStyle)), 0, 3));
                p.ibl.intensity = std::clamp(ibl.value("intensity", p.ibl.intensity), 0.0f, 4.0f);
                if (ibl.contains("floorBounceTint")) p.ibl.floorBounceTint = JsonToVec3(ibl["floorBounceTint"], p.ibl.floorBounceTint);
                p.ibl.backdropExposure = std::clamp(ibl.value("backdropExposure", p.ibl.backdropExposure), 0.0f, 4.0f);
            }

            if (j.contains("wear") && j["wear"].is_object())
            {
                const auto& w = j["wear"];
                p.wear.preset = static_cast<SurfaceWearPreset>(std::clamp(w.value("preset", static_cast<int>(p.wear.preset)), 0, 4));
                p.wear.wearIntensity = std::clamp(w.value("wearIntensity", p.wear.wearIntensity), 0.0f, 1.0f);
                p.wear.scratchScale = std::clamp(w.value("scratchScale", p.wear.scratchScale), 1.0f, 64.0f);
                p.wear.scuffScale = std::clamp(w.value("scuffScale", p.wear.scuffScale), 0.5f, 32.0f);
                p.wear.applyToPolycarbonate = w.value("applyToPolycarbonate", p.wear.applyToPolycarbonate);
                p.wear.applyToMetals = w.value("applyToMetals", p.wear.applyToMetals);
                p.wear.applyToField = w.value("applyToField", p.wear.applyToField);
            }

            if (j.contains("postProcess") && j["postProcess"].is_object())
            {
                const auto& pp = j["postProcess"];
                p.postProcess.toneMapMode = static_cast<ToneMapMode>(std::clamp(pp.value("toneMapMode", static_cast<int>(p.postProcess.toneMapMode)), 0, 4));
                p.postProcess.exposureEv = std::clamp(pp.value("exposureEv", p.postProcess.exposureEv), -5.0f, 5.0f);
                p.postProcess.bloomEnabled = pp.value("bloomEnabled", p.postProcess.bloomEnabled);
                p.postProcess.bloomThreshold = std::clamp(pp.value("bloomThreshold", p.postProcess.bloomThreshold), 0.2f, 5.0f);
                p.postProcess.bloomIntensity = std::clamp(pp.value("bloomIntensity", p.postProcess.bloomIntensity), 0.0f, 1.5f);
                p.postProcess.gamma = std::clamp(pp.value("gamma", p.postProcess.gamma), 1.0f, 3.0f);
            }

            if (j.contains("allianceEmissive") && j["allianceEmissive"].is_object())
            {
                const auto& ae = j["allianceEmissive"];
                p.allianceEmissive.mode = static_cast<AllianceEmissiveMode>(std::clamp(ae.value("mode", static_cast<int>(p.allianceEmissive.mode)), 0, 5));
                if (ae.contains("customRgb")) p.allianceEmissive.customRgb = JsonToVec3(ae["customRgb"], p.allianceEmissive.customRgb);
                p.allianceEmissive.emissiveStrength = std::clamp(ae.value("emissiveStrength", p.allianceEmissive.emissiveStrength), 0.0f, 10.0f);
                p.allianceEmissive.pulseSpeedHz = std::clamp(ae.value("pulseSpeedHz", p.allianceEmissive.pulseSpeedHz), 0.0f, 5.0f);
                p.allianceEmissive.pulseDepth = std::clamp(ae.value("pulseDepth", p.allianceEmissive.pulseDepth), 0.0f, 1.0f);
            }

            if (j.contains("smartPbr") && j["smartPbr"].is_object())
            {
                const auto& sp = j["smartPbr"];
                p.smartPbr.enabled = sp.value("enabled", p.smartPbr.enabled);
                p.smartPbr.renderRobotGlbMeshes = sp.value("renderRobotGlbMeshes", p.smartPbr.renderRobotGlbMeshes);
                p.smartPbr.renderBumpersOnGlb = sp.value("renderBumpersOnGlb", p.smartPbr.renderBumpersOnGlb);
                p.smartPbr.cullInvisibleHelpers = sp.value("cullInvisibleHelpers", p.smartPbr.cullInvisibleHelpers);
                p.smartPbr.doubleSidedFallback = sp.value("doubleSidedFallback", p.smartPbr.doubleSidedFallback);
                p.smartPbr.forceSmoothNormals = sp.value("forceSmoothNormals", p.smartPbr.forceSmoothNormals);
            }

            if (j.contains("materialOverrides") && j["materialOverrides"].is_object())
            {
                for (auto it = j["materialOverrides"].begin(); it != j["materialOverrides"].end(); ++it)
                {
                    if (it.value().is_object())
                    {
                        p.materialOverrides[it.key()] = JsonToMaterialOverride(it.value());
                    }
                }
            }

            return p;
        }
    } // namespace

    void ApplySurfaceWearPreset(SurfaceWearPreset preset, SurfaceWearSettings& wear)
    {
        wear.preset = preset;
        switch (preset)
        {
        case SurfaceWearPreset::FactoryNew:
            wear.wearIntensity = 0.0f;
            wear.scratchScale = 14.0f;
            wear.scuffScale = 3.5f;
            break;
        case SurfaceWearPreset::LightPractice:
            wear.wearIntensity = 0.22f;
            wear.scratchScale = 14.0f;
            wear.scuffScale = 3.5f;
            break;
        case SurfaceWearPreset::RegionalScratched:
            wear.wearIntensity = 0.52f;
            wear.scratchScale = 16.0f;
            wear.scuffScale = 4.5f;
            break;
        case SurfaceWearPreset::ChampionshipWorn:
            wear.wearIntensity = 0.85f;
            wear.scratchScale = 18.0f;
            wear.scuffScale = 6.0f;
            break;
        case SurfaceWearPreset::Custom:
            break;
        }
    }

    void RenderProfileStore::ApplyWearPreset(SurfaceWearPreset preset)
    {
        ApplySurfaceWearPreset(preset, globalProfile.wear);
    }

    void RenderProfileStore::StashActiveProfile()
    {
        if (activePresetName.empty()) return;
        globalProfile.profileName = activePresetName;
        savedProfiles[activePresetName] = globalProfile;
    }

    void RenderProfileStore::SwitchToPreset(VenuePresetId presetId, bool resetToFactory)
    {
        RenderProfile factory = CreateVenuePreset(presetId);
        if (resetToFactory)
        {
            savedProfiles.erase(factory.profileName);
            factory.materialOverrides = globalProfile.materialOverrides;
            activePresetName = factory.profileName;
            globalProfile = factory;
            return;
        }
        StashActiveProfile();
        auto it = savedProfiles.find(factory.profileName);
        if (it != savedProfiles.end())
        {
            globalProfile = it->second;
        }
        else
        {
            factory.materialOverrides = globalProfile.materialOverrides;
            globalProfile = factory;
        }
        activePresetName = globalProfile.profileName = factory.profileName;
    }

    const MaterialOverrideEntry* RenderProfileStore::FindEffectiveMaterialOverride(
        const std::string& materialKey,
        const std::string& fieldKey,
        const std::string& robotKey) const
    {
        if (!robotKey.empty())
        {
            auto rit = robotOverrides.find(robotKey);
            if (rit != robotOverrides.end())
            {
                auto mit = rit->second.find(materialKey);
                if (mit != rit->second.end() && mit->second.overrideEnabled)
                {
                    return &mit->second;
                }
            }
        }
        if (!fieldKey.empty())
        {
            auto fit = fieldOverrides.find(fieldKey);
            if (fit != fieldOverrides.end())
            {
                auto mit = fit->second.find(materialKey);
                if (mit != fit->second.end() && mit->second.overrideEnabled)
                {
                    return &mit->second;
                }
            }
        }
        auto git = globalProfile.materialOverrides.find(materialKey);
        if (git != globalProfile.materialOverrides.end() && git->second.overrideEnabled)
        {
            return &git->second;
        }
        return nullptr;
    }

    RenderProfile CreateVenuePreset(VenuePresetId presetId)
    {
        RenderProfile p;
        switch (presetId)
        {
        case VenuePresetId::ChampionshipArena:
            p.profileName = "Championship Arena";
            p.fidelityTier = RenderFidelityTier::High;
            p.rig.fixtureType = FixtureType::UfoHighBay;
            p.rig.arrangement = RigArrangement::UniformGrid;
            p.rig.lightCount = 6;
            p.rig.ceilingHeightM = 11.0f;
            p.rig.kelvin = 5000.0f;
            p.rig.masterIntensity = 1.05f;
            p.shadows.projectionMode = ShadowProjectionMode::CascadedDirectional;
            p.shadows.filterMode = ShadowFilterMode::RotatedPoisson;
            p.shadows.resolution = 1024;
            p.shadows.csmCascadeCount = 2;
            p.shadows.spotMaxShadowLights = 4;
            p.ibl.enabled = true;
            p.ibl.intensity = 0.95f;
            p.ibl.backdropStyle = SkyboxBackdropStyle::ProceduralArena;
            p.postProcess.toneMapMode = ToneMapMode::AcesFilmic;
            p.postProcess.bloomEnabled = true;
            ApplySurfaceWearPreset(SurfaceWearPreset::LightPractice, p.wear);
            break;

        case VenuePresetId::HighSchoolGymnasium:
            p.profileName = "High School Gymnasium";
            p.fidelityTier = RenderFidelityTier::High;
            p.rig.fixtureType = FixtureType::LinearHighBay;
            p.rig.arrangement = RigArrangement::ParallelTrussRows;
            p.rig.lightCount = 8;
            p.rig.ceilingHeightM = 8.5f;
            p.rig.kelvin = 4000.0f;
            p.rig.masterIntensity = 0.95f;
            p.shadows.projectionMode = ShadowProjectionMode::MultiSpotAtlas;
            p.shadows.filterMode = ShadowFilterMode::Vsm;
            p.shadows.resolution = 1024;
            p.shadows.spotMaxShadowLights = 4;
            p.ibl.enabled = true;
            p.ibl.intensity = 0.85f;
            p.ibl.floorBounceTint = glm::vec3(0.22f, 0.20f, 0.17f);
            p.ibl.backdropStyle = SkyboxBackdropStyle::ProceduralArena;
            p.postProcess.toneMapMode = ToneMapMode::AcesFilmic;
            p.postProcess.bloomEnabled = true;
            ApplySurfaceWearPreset(SurfaceWearPreset::LightPractice, p.wear);
            break;

        case VenuePresetId::TeamMachineShop:
            p.profileName = "Team Machine Shop";
            p.fidelityTier = RenderFidelityTier::High;
            p.rig.fixtureType = FixtureType::LinearHighBay;
            p.rig.arrangement = RigArrangement::ParallelTrussRows;
            p.rig.lightCount = 4;
            p.rig.ceilingHeightM = 4.5f;
            p.rig.kelvin = 3800.0f;
            p.rig.masterIntensity = 0.90f;
            p.shadows.projectionMode = ShadowProjectionMode::MultiSpotAtlas;
            p.shadows.filterMode = ShadowFilterMode::Pcf3x3;
            p.shadows.resolution = 1024;
            p.shadows.spotMaxShadowLights = 4;
            p.ibl.enabled = true;
            p.ibl.intensity = 0.78f;
            p.ibl.floorBounceTint = glm::vec3(0.20f, 0.19f, 0.18f);
            p.ibl.backdropStyle = SkyboxBackdropStyle::DarkStudio;
            p.postProcess.toneMapMode = ToneMapMode::NeutralUncharted2;
            p.postProcess.bloomEnabled = true;
            ApplySurfaceWearPreset(SurfaceWearPreset::RegionalScratched, p.wear);
            break;

        case VenuePresetId::BroadcastStudio:
            p.profileName = "Broadcast Studio";
            p.fidelityTier = RenderFidelityTier::Ultra;
            p.rig.fixtureType = FixtureType::PerimeterTruss;
            p.rig.arrangement = RigArrangement::PerimeterRing;
            p.rig.lightCount = 8;
            p.rig.ceilingHeightM = 10.0f;
            p.rig.kelvin = 5500.0f;
            p.rig.masterIntensity = 1.15f;
            p.shadows.projectionMode = ShadowProjectionMode::HybridCsmPlusSpotAtlas;
            p.shadows.filterMode = ShadowFilterMode::Pcss;
            p.shadows.resolution = 2048;
            p.shadows.csmCascadeCount = 2;
            p.shadows.spotMaxShadowLights = 2;
            p.ibl.enabled = true;
            p.ibl.intensity = 1.15f;
            p.ibl.backdropStyle = SkyboxBackdropStyle::ProceduralArena;
            p.postProcess.toneMapMode = ToneMapMode::AgX;
            p.postProcess.bloomEnabled = true;
            p.postProcess.bloomIntensity = 0.28f;
            ApplySurfaceWearPreset(SurfaceWearPreset::LightPractice, p.wear);
            break;

        case VenuePresetId::RealisticPerformance:
            // Most realistic look within ~1.25x frame time of
            // Performance / Legacy Fast (cost-model estimate, see
            // Tools/render_cost_model.py): High tier PBR + IBL and one
            // CSM shadow (sampled once per fragment, unlike per-light
            // spot shadows) are the realism-per-ms winners; Ultra
            // clearcoat/wear, bloom, and >3 lights push past budget.
            // Tonemap/exposure/Kelvin/intensities are free uniforms.
            p.profileName = "Realistic Performance";
            p.fidelityTier = RenderFidelityTier::High;
            p.rig.fixtureType = FixtureType::UfoHighBay;
            p.rig.arrangement = RigArrangement::UniformGrid;
            p.rig.lightCount = 3;
            p.rig.ceilingHeightM = 10.5f;
            p.rig.beamSpreadScale = 0.9f;
            p.rig.kelvin = 5000.0f;
            p.rig.masterIntensity = 1.10f;
            p.shadows.projectionMode = ShadowProjectionMode::CascadedDirectional;
            p.shadows.filterMode = ShadowFilterMode::RotatedPoisson;
            p.shadows.resolution = 1024;
            p.shadows.csmCascadeCount = 2;
            p.shadows.csmMaxDistanceM = 32.0f;
            p.shadows.csmSplitLambda = 0.70f;
            p.shadows.spotMaxShadowLights = 2;
            p.ibl.enabled = true;
            p.ibl.intensity = 0.90f;
            p.ibl.floorBounceTint = glm::vec3(0.18f, 0.19f, 0.20f);
            p.ibl.backdropStyle = SkyboxBackdropStyle::ProceduralArena;
            p.ibl.backdropExposure = 0.80f;
            p.postProcess.toneMapMode = ToneMapMode::AcesFilmic;
            p.postProcess.exposureEv = 0.10f;
            p.postProcess.bloomEnabled = false;
            p.postProcess.gamma = 2.2f;
            p.allianceEmissive.emissiveStrength = 2.0f;
            p.allianceEmissive.pulseDepth = 0.08f;
            // Inactive below Ultra; set so bumping tier keeps the look.
            ApplySurfaceWearPreset(SurfaceWearPreset::LightPractice, p.wear);
            break;

        case VenuePresetId::PerformanceLegacyFast:
            p.profileName = "Performance / Legacy Fast";
            p.fidelityTier = RenderFidelityTier::LowLegacy;
            p.rig.fixtureType = FixtureType::SkylightPanel;
            p.rig.arrangement = RigArrangement::SingleOverheadKey;
            p.rig.lightCount = 1;
            p.rig.ceilingHeightM = 12.0f;
            p.rig.kelvin = 5000.0f;
            p.rig.masterIntensity = 1.0f;
            p.shadows.projectionMode = ShadowProjectionMode::Off;
            p.shadows.filterMode = ShadowFilterMode::Hard;
            p.shadows.resolution = 1024;
            p.ibl.enabled = false;
            p.ibl.intensity = 0.35f;
            p.ibl.backdropStyle = SkyboxBackdropStyle::SolidSlate;
            p.postProcess.toneMapMode = ToneMapMode::Reinhard;
            p.postProcess.bloomEnabled = false;
            ApplySurfaceWearPreset(SurfaceWearPreset::FactoryNew, p.wear);
            break;
        }
        return p;
    }

    std::filesystem::path ResolveDefaultRenderProfilesPath()
    {
        for (const auto* root : {
            "FRCBananaSim/Resources/Config",
            "Resources/Config",
            "../FRCBananaSim/Resources/Config",
            "../../FRCBananaSim/Resources/Config" })
        {
            std::error_code ec;
            if (std::filesystem::exists(root, ec) && std::filesystem::is_directory(root, ec))
            {
                return std::filesystem::path(root) / "render_profiles.json";
            }
        }
        return std::filesystem::path("FRCBananaSim/Resources/Config/render_profiles.json");
    }

    bool LoadRenderProfileStore(const std::filesystem::path& path, RenderProfileStore& outStore, std::string* outError)
    {
        outStore = RenderProfileStore{};
        outStore.globalProfile = CreateVenuePreset(VenuePresetId::PerformanceLegacyFast);
        outStore.activePresetName = outStore.globalProfile.profileName;

        std::error_code ec;
        if (!std::filesystem::exists(path, ec))
        {
            return false;
        }

        std::ifstream ifs(path);
        if (!ifs)
        {
            if (outError) *outError = "Failed to open render profiles file: " + path.string();
            return false;
        }

        try
        {
            json root;
            ifs >> root;
            outStore.activePresetName = root.value("activePresetName", outStore.activePresetName);
            if (root.contains("savedProfiles") && root["savedProfiles"].is_object())
            {
                for (auto it = root["savedProfiles"].begin(); it != root["savedProfiles"].end(); ++it)
                {
                    if (it.value().is_object())
                    {
                        RenderProfile fallback;
                        fallback.profileName = it.key();
                        outStore.savedProfiles[it.key()] = JsonToRenderProfile(it.value(), fallback);
                        outStore.savedProfiles[it.key()].profileName = it.key();
                    }
                }
            }
            if (root.contains("globalProfile") && root["globalProfile"].is_object())
            {
                outStore.globalProfile = JsonToRenderProfile(root["globalProfile"], outStore.globalProfile);
                // globalProfile is the live copy of the active preset;
                // seed/refresh its saved slot (also migrates old files
                // that have no savedProfiles map).
                outStore.StashActiveProfile();
            }
            else
            {
                auto it = outStore.savedProfiles.find(outStore.activePresetName);
                if (it != outStore.savedProfiles.end()) outStore.globalProfile = it->second;
            }

            auto parseOverrideGroups = [](const json& obj, std::map<std::string, std::map<std::string, MaterialOverrideEntry>>& dst)
            {
                if (!obj.is_object()) return;
                for (auto git = obj.begin(); git != obj.end(); ++git)
                {
                    if (!git.value().is_object()) continue;
                    auto& matMap = dst[git.key()];
                    for (auto mit = git.value().begin(); mit != git.value().end(); ++mit)
                    {
                        if (mit.value().is_object())
                        {
                            matMap[mit.key()] = JsonToMaterialOverride(mit.value());
                        }
                    }
                }
            };

            if (root.contains("fieldOverrides")) parseOverrideGroups(root["fieldOverrides"], outStore.fieldOverrides);
            if (root.contains("robotOverrides")) parseOverrideGroups(root["robotOverrides"], outStore.robotOverrides);
            return true;
        }
        catch (const std::exception& ex)
        {
            if (outError) *outError = std::string("Invalid render_profiles.json: ") + ex.what();
            return false;
        }
    }

    bool SaveRenderProfileStore(const std::filesystem::path& path, const RenderProfileStore& store, std::string* outError)
    {
        std::error_code ec;
        if (path.has_parent_path())
        {
            std::filesystem::create_directories(path.parent_path(), ec);
        }

        json fieldJson = json::object();
        for (const auto& [fieldKey, matMap] : store.fieldOverrides)
        {
            json mObj = json::object();
            for (const auto& [matKey, entry] : matMap)
            {
                mObj[matKey] = MaterialOverrideToJson(entry);
            }
            fieldJson[fieldKey] = std::move(mObj);
        }

        json robotJson = json::object();
        for (const auto& [robotKey, matMap] : store.robotOverrides)
        {
            json mObj = json::object();
            for (const auto& [matKey, entry] : matMap)
            {
                mObj[matKey] = MaterialOverrideToJson(entry);
            }
            robotJson[robotKey] = std::move(mObj);
        }

        std::map<std::string, RenderProfile> effectiveSaved = store.savedProfiles;
        if (!store.activePresetName.empty())
        {
            RenderProfile active = store.globalProfile;
            active.profileName = store.activePresetName;
            effectiveSaved[store.activePresetName] = active;
        }
        json savedJson = json::object();
        for (const auto& [presetName, profile] : effectiveSaved)
        {
            savedJson[presetName] = RenderProfileToJson(profile);
        }

        json root{
            { "schemaVersion", "1.0.0" },
            { "activePresetName", store.activePresetName },
            { "globalProfile", RenderProfileToJson(store.globalProfile) },
            { "savedProfiles", savedJson },
            { "fieldOverrides", fieldJson },
            { "robotOverrides", robotJson }
        };

        std::ofstream ofs(path);
        if (!ofs)
        {
            if (outError) *outError = "Failed to write render profiles file: " + path.string();
            return false;
        }
        ofs << root.dump(2) << '\n';
        return ofs.good();
    }

    const char* ToString(RenderFidelityTier tier)
    {
        switch (tier)
        {
        case RenderFidelityTier::Ultra: return "Ultra (Clearcoat + Wear + Full PBR)";
        case RenderFidelityTier::High: return "High (PBR + IBL + Normal/AO)";
        case RenderFidelityTier::Medium: return "Medium (Direct PBR Only)";
        case RenderFidelityTier::LowLegacy: return "Low / Legacy (Fast Basic Lit)";
        case RenderFidelityTier::DiagnosticClay: return "Diagnostic Clay / Channels";
        }
        return "High";
    }

    const char* ToString(DiagnosticChannelMode mode)
    {
        switch (mode)
        {
        case DiagnosticChannelMode::None: return "None";
        case DiagnosticChannelMode::Clay: return "White Clay";
        case DiagnosticChannelMode::Albedo: return "Albedo";
        case DiagnosticChannelMode::Normals: return "World Normals";
        case DiagnosticChannelMode::Roughness: return "Roughness";
        case DiagnosticChannelMode::Metallic: return "Metallic";
        case DiagnosticChannelMode::AmbientOcclusion: return "Ambient Occlusion";
        case DiagnosticChannelMode::ShadowCascades: return "Shadow Cascades";
        case DiagnosticChannelMode::WireframeOverlay: return "Wireframe Overlay";
        }
        return "None";
    }

    const char* ToString(ShadowProjectionMode mode)
    {
        switch (mode)
        {
        case ShadowProjectionMode::Off: return "Off";
        case ShadowProjectionMode::CascadedDirectional: return "Cascaded (CSM)";
        case ShadowProjectionMode::MultiSpotAtlas: return "Multi-Spot Atlas";
        case ShadowProjectionMode::PointCubemap: return "Point Cubemap";
        case ShadowProjectionMode::HybridCsmPlusSpotAtlas: return "Hybrid CSM + Spot Atlas";
        }
        return "Hybrid CSM + Spot Atlas";
    }

    const char* ToString(ShadowFilterMode mode)
    {
        switch (mode)
        {
        case ShadowFilterMode::Hard: return "Hard";
        case ShadowFilterMode::Pcf3x3: return "PCF 3x3";
        case ShadowFilterMode::Pcf5x5: return "PCF 5x5";
        case ShadowFilterMode::RotatedPoisson: return "Rotated Poisson";
        case ShadowFilterMode::Pcss: return "PCSS (Contact-Hardening)";
        case ShadowFilterMode::Vsm: return "VSM (Ultra-Soft)";
        }
        return "Rotated Poisson";
    }

    const char* ToString(ToneMapMode mode)
    {
        switch (mode)
        {
        case ToneMapMode::AcesFilmic: return "ACES Filmic";
        case ToneMapMode::AgX: return "AgX";
        case ToneMapMode::Reinhard: return "Reinhard";
        case ToneMapMode::NeutralUncharted2: return "Neutral / Uncharted 2";
        case ToneMapMode::LinearOff: return "Linear (Off)";
        }
        return "ACES Filmic";
    }

    const char* ToString(FixtureType type)
    {
        switch (type)
        {
        case FixtureType::UfoHighBay: return "UFO High-Bay (105 deg)";
        case FixtureType::LinearHighBay: return "Linear High-Bay (120 deg)";
        case FixtureType::StadiumNarrowSpot: return "Stadium Narrow Spot (50 deg)";
        case FixtureType::PerimeterTruss: return "Perimeter Truss (75 deg)";
        case FixtureType::SkylightPanel: return "Skylight Panel (150 deg)";
        }
        return "UFO High-Bay";
    }

    const char* ToString(RigArrangement arr)
    {
        switch (arr)
        {
        case RigArrangement::UniformGrid: return "Uniform Grid";
        case RigArrangement::ParallelTrussRows: return "Parallel Truss Rows";
        case RigArrangement::PerimeterRing: return "Perimeter Ring";
        case RigArrangement::ChampionshipCluster: return "Championship Cluster";
        case RigArrangement::SingleOverheadKey: return "Single Overhead Key";
        }
        return "Uniform Grid";
    }

    const char* ToString(SurfaceWearPreset preset)
    {
        switch (preset)
        {
        case SurfaceWearPreset::FactoryNew: return "Brand New";
        case SurfaceWearPreset::LightPractice: return "Light Practice";
        case SurfaceWearPreset::RegionalScratched: return "Regional Scratched";
        case SurfaceWearPreset::ChampionshipWorn: return "Championship Battle-Worn";
        case SurfaceWearPreset::Custom: return "Custom";
        }
        return "Light Practice";
    }

    const char* ToString(AllianceEmissiveMode mode)
    {
        switch (mode)
        {
        case AllianceEmissiveMode::MatchSync: return "Sync to Match";
        case AllianceEmissiveMode::ForceRed: return "Force Red";
        case AllianceEmissiveMode::ForceBlue: return "Force Blue";
        case AllianceEmissiveMode::CustomRgb: return "Custom Color";
        case AllianceEmissiveMode::RainbowCycle: return "Rainbow Cycle";
        case AllianceEmissiveMode::Off: return "Off";
        }
        return "Sync to Match";
    }

    const char* ToString(SkyboxBackdropStyle style)
    {
        switch (style)
        {
        case SkyboxBackdropStyle::ProceduralArena: return "Procedural Arena";
        case SkyboxBackdropStyle::DarkStudio: return "Dark Studio";
        case SkyboxBackdropStyle::SolidSlate: return "Solid Slate";
        case SkyboxBackdropStyle::CustomHdr: return "Custom .hdr";
        }
        return "Procedural Arena";
    }

    const char* ToString(VenuePresetId preset)
    {
        switch (preset)
        {
        case VenuePresetId::ChampionshipArena: return "Championship Arena";
        case VenuePresetId::HighSchoolGymnasium: return "High School Gymnasium";
        case VenuePresetId::TeamMachineShop: return "Team Machine Shop";
        case VenuePresetId::BroadcastStudio: return "Broadcast Studio";
        case VenuePresetId::PerformanceLegacyFast: return "Performance / Legacy Fast";
        case VenuePresetId::RealisticPerformance: return "Realistic Performance";
        }
        return "Championship Arena";
    }
}
