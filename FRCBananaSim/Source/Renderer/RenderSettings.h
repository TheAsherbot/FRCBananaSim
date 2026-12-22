/**
 * @file RenderSettings.h
 * @brief Block 9 rendering configuration, venue presets, and non-destructive profile persistence.
 */

#pragma once

#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include <cstdint>
#include <filesystem>
#include <map>
#include <string>
#include <vector>

namespace FRCBananaSim::Renderer
{
    enum class RenderFidelityTier : int
    {
        Ultra = 0,
        High = 1,
        Medium = 2,
        LowLegacy = 3,
        DiagnosticClay = 4
    };

    enum class DiagnosticChannelMode : int
    {
        None = 0,
        Clay = 1,
        Albedo = 2,
        Normals = 3,
        Roughness = 4,
        Metallic = 5,
        AmbientOcclusion = 6,
        ShadowCascades = 7,
        WireframeOverlay = 8
    };

    enum class ShadowProjectionMode : int
    {
        Off = 0,
        CascadedDirectional = 1,
        MultiSpotAtlas = 2,
        PointCubemap = 3,
        HybridCsmPlusSpotAtlas = 4
    };

    enum class ShadowFilterMode : int
    {
        Hard = 0,
        Pcf3x3 = 1,
        Pcf5x5 = 2,
        RotatedPoisson = 3,
        Pcss = 4,
        Vsm = 5
    };

    enum class ToneMapMode : int
    {
        AcesFilmic = 0,
        AgX = 1,
        Reinhard = 2,
        NeutralUncharted2 = 3,
        LinearOff = 4
    };

    enum class FixtureType : int
    {
        UfoHighBay = 0,
        LinearHighBay = 1,
        StadiumNarrowSpot = 2,
        PerimeterTruss = 3,
        SkylightPanel = 4
    };

    enum class RigArrangement : int
    {
        UniformGrid = 0,
        ParallelTrussRows = 1,
        PerimeterRing = 2,
        ChampionshipCluster = 3,
        SingleOverheadKey = 4
    };

    enum class SurfaceWearPreset : int
    {
        FactoryNew = 0,
        LightPractice = 1,
        RegionalScratched = 2,
        ChampionshipWorn = 3,
        Custom = 4
    };

    enum class AllianceEmissiveMode : int
    {
        MatchSync = 0,
        ForceRed = 1,
        ForceBlue = 2,
        CustomRgb = 3,
        RainbowCycle = 4,
        Off = 5
    };

    enum class SkyboxBackdropStyle : int
    {
        ProceduralArena = 0,
        DarkStudio = 1,
        SolidSlate = 2,
        CustomHdr = 3
    };

    enum class VenuePresetId : int
    {
        ChampionshipArena = 0,
        HighSchoolGymnasium = 1,
        TeamMachineShop = 2,
        BroadcastStudio = 3,
        PerformanceLegacyFast = 4
    };

    enum class AllianceLinkType : int
    {
        None = 0,
        MatchSync = 1,
        ForceRed = 2,
        ForceBlue = 3
    };

    struct LightIndividualOverride
    {
        int index = 0;
        bool enabled = true;
        glm::vec3 posOffset{ 0.0f };
        glm::vec3 aimOffset{ 0.0f };
        bool hasColorOverride = false;
        glm::vec3 colorOverride{ 1.0f };
        float intensityScale = 1.0f;
        bool castsShadow = true;

        bool operator==(const LightIndividualOverride& o) const
        {
            return index == o.index
                && enabled == o.enabled
                && posOffset == o.posOffset
                && aimOffset == o.aimOffset
                && hasColorOverride == o.hasColorOverride
                && colorOverride == o.colorOverride
                && intensityScale == o.intensityScale
                && castsShadow == o.castsShadow;
        }
    };

    struct ArenaRigParams
    {
        FixtureType fixtureType = FixtureType::UfoHighBay;
        RigArrangement arrangement = RigArrangement::UniformGrid;
        int lightCount = 12;
        float ceilingHeightM = 11.0f;
        float arenaLengthM = 16.54f;
        float arenaWidthM = 8.21f;
        float beamSpreadScale = 1.0f;
        float kelvin = 5000.0f;
        bool useCustomRgb = false;
        glm::vec3 customRgb{ 1.0f, 0.98f, 0.95f };
        float masterIntensity = 1.0f;
        float criTint = 0.0f;
        std::vector<LightIndividualOverride> individualOverrides;

        bool operator==(const ArenaRigParams& o) const
        {
            return fixtureType == o.fixtureType
                && arrangement == o.arrangement
                && lightCount == o.lightCount
                && ceilingHeightM == o.ceilingHeightM
                && arenaLengthM == o.arenaLengthM
                && arenaWidthM == o.arenaWidthM
                && beamSpreadScale == o.beamSpreadScale
                && kelvin == o.kelvin
                && useCustomRgb == o.useCustomRgb
                && customRgb == o.customRgb
                && masterIntensity == o.masterIntensity
                && criTint == o.criTint
                && individualOverrides == o.individualOverrides;
        }
    };

    struct ShadowSettings
    {
        ShadowProjectionMode projectionMode = ShadowProjectionMode::Off;
        ShadowFilterMode filterMode = ShadowFilterMode::Hard;
        int resolution = 1024;
        int csmCascadeCount = 2;
        float csmMaxDistanceM = 36.0f;
        float csmSplitLambda = 0.65f;
        int spotMaxShadowLights = 4;
        float bias = 0.0006f;
        float normalBias = 0.015f;
        float pcssLightSizeScale = 1.0f;
        float vsmBleedReduction = 0.25f;
        int vsmBlurPasses = 2;
    };

    struct IblSettings
    {
        bool enabled = false;
        bool useCustomHdr = false;
        std::string customHdrPath;
        SkyboxBackdropStyle backdropStyle = SkyboxBackdropStyle::SolidSlate;
        float intensity = 0.95f;
        glm::vec3 floorBounceTint{ 0.16f, 0.19f, 0.22f };
        float backdropExposure = 0.85f;
    };

    struct SurfaceWearSettings
    {
        SurfaceWearPreset preset = SurfaceWearPreset::FactoryNew;
        float wearIntensity = 0.0f;
        float scratchScale = 14.0f;
        float scuffScale = 3.5f;
        bool applyToPolycarbonate = true;
        bool applyToMetals = true;
        bool applyToField = true;
    };

    struct PostProcessSettings
    {
        ToneMapMode toneMapMode = ToneMapMode::Reinhard;
        float exposureEv = 0.0f;
        bool bloomEnabled = false;
        float bloomThreshold = 1.15f;
        float bloomIntensity = 0.22f;
        float gamma = 2.2f;
    };

    struct AllianceEmissiveSettings
    {
        AllianceEmissiveMode mode = AllianceEmissiveMode::MatchSync;
        glm::vec3 customRgb{ 0.15f, 0.75f, 1.0f };
        float emissiveStrength = 2.4f;
        float pulseSpeedHz = 0.65f;
        float pulseDepth = 0.12f;
    };

    struct SmartPbrSettings
    {
        bool enabled = true;
        bool renderRobotGlbMeshes = true;
        bool renderBumpersOnGlb = true;
        bool cullInvisibleHelpers = true;
        bool doubleSidedFallback = false;
        bool forceSmoothNormals = false;
    };

    struct MaterialOverrideEntry
    {
        bool overrideEnabled = true;
        glm::vec4 baseColorFactor{ 0.7f, 0.7f, 0.7f, 1.0f };
        float metallicFactor = 0.0f;
        float roughnessFactor = 0.5f;
        float clearcoatFactor = 0.0f;
        float clearcoatRoughnessFactor = 0.1f;
        glm::vec3 emissiveFactor{ 0.0f };
        float emissiveStrength = 1.0f;
        float alphaFactor = 1.0f;
        float scratchMultiplier = 1.0f;
        bool doubleSided = false;
        AllianceLinkType allianceLink = AllianceLinkType::None;
    };

    struct RenderProfile
    {
        std::string profileName = "Performance / Legacy Fast";
        RenderFidelityTier fidelityTier = RenderFidelityTier::LowLegacy;
        DiagnosticChannelMode diagnosticMode = DiagnosticChannelMode::None;
        ArenaRigParams rig;
        ShadowSettings shadows;
        IblSettings ibl;
        SurfaceWearSettings wear;
        PostProcessSettings postProcess;
        AllianceEmissiveSettings allianceEmissive;
        SmartPbrSettings smartPbr;
        std::map<std::string, MaterialOverrideEntry> materialOverrides;
    };

    struct RenderProfileStore
    {
        std::string activePresetName = "Performance / Legacy Fast";
        RenderProfile globalProfile;
        // Saved customizations per venue preset, keyed by preset name.
        // globalProfile is the live/active profile; switching presets
        // stashes it here so switching back restores it instead of
        // factory defaults.
        std::map<std::string, RenderProfile> savedProfiles;
        std::map<std::string, std::map<std::string, MaterialOverrideEntry>> fieldOverrides;
        std::map<std::string, std::map<std::string, MaterialOverrideEntry>> robotOverrides;

        void ApplyWearPreset(SurfaceWearPreset preset);
        // Records the live profile under the active preset name.
        void StashActiveProfile();
        // Stashes the live profile, then makes the target preset live:
        // its saved profile if one exists, otherwise factory defaults
        // (inheriting current material overrides). With
        // resetToFactory, discards the target's saved profile and
        // applies factory defaults.
        void SwitchToPreset(VenuePresetId presetId, bool resetToFactory = false);
        const MaterialOverrideEntry* FindEffectiveMaterialOverride(
            const std::string& materialKey,
            const std::string& fieldKey,
            const std::string& robotKey) const;
    };

    /**
     * @brief Constructs a curated Block 9 venue preset with balanced defaults.
     */
    RenderProfile CreateVenuePreset(VenuePresetId presetId);

    /**
     * @brief Applies SurfaceWearPreset defaults to a SurfaceWearSettings struct.
     */
    void ApplySurfaceWearPreset(SurfaceWearPreset preset, SurfaceWearSettings& wear);

    /**
     * @brief Resolves the default path for FRCBananaSim/Resources/Config/render_profiles.json.
     */
    std::filesystem::path ResolveDefaultRenderProfilesPath();

    /**
     * @brief Loads RenderProfileStore from JSON; falls back to Championship Arena (High) if absent/invalid.
     */
    bool LoadRenderProfileStore(const std::filesystem::path& path, RenderProfileStore& outStore, std::string* outError = nullptr);

    /**
     * @brief Saves RenderProfileStore cleanly to JSON (never touches sidecar/manifest/calibrated JSON).
     */
    bool SaveRenderProfileStore(const std::filesystem::path& path, const RenderProfileStore& store, std::string* outError = nullptr);

    const char* ToString(RenderFidelityTier tier);
    const char* ToString(DiagnosticChannelMode mode);
    const char* ToString(ShadowProjectionMode mode);
    const char* ToString(ShadowFilterMode mode);
    const char* ToString(ToneMapMode mode);
    const char* ToString(FixtureType type);
    const char* ToString(RigArrangement arr);
    const char* ToString(SurfaceWearPreset preset);
    const char* ToString(AllianceEmissiveMode mode);
    const char* ToString(SkyboxBackdropStyle style);
    const char* ToString(VenuePresetId preset);
}
