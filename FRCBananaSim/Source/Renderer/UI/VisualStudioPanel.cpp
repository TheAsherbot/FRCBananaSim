/**
 * @file VisualStudioPanel.cpp
 * @brief Implementation of the Block 9 Visual & Lighting Studio ImGui interface.
 */

#include "Renderer/UI/VisualStudioPanel.h"
#include "Renderer/ArenaLightingRig.h"

#include <imgui/imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace FRCBananaSim::Renderer::UI
{
namespace
{
    void HelpTooltip(const char* desc)
    {
        ImGui::SameLine();
        ImGui::TextDisabled("(?)");
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
        {
            ImGui::BeginTooltip();
            ImGui::PushTextWrapPos(ImGui::GetFontSize() * 28.0f);
            ImGui::TextUnformatted(desc);
            ImGui::PopTextWrapPos();
            ImGui::EndTooltip();
        }
    }

    void HoverTooltip(const char* desc)
    {
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayNormal))
        {
            ImGui::BeginTooltip();
            ImGui::PushTextWrapPos(ImGui::GetFontSize() * 28.0f);
            ImGui::TextUnformatted(desc);
            ImGui::PopTextWrapPos();
            ImGui::EndTooltip();
        }
    }

    // Tier gating: controls that have no effect at the current fidelity
    // tier are grayed out (BeginDisabled) and explain themselves on hover.
    // Mapping audited against ShaderLibrary tier ifdefs + Renderer paths:
    //   Ultra only      : wear/scratches, clearcoat (TIER_ULTRA)
    //   High+           : IBL ambient/maps, env rebuild (TIER_ULTRA/HIGH)
    //   Medium+         : PBR light loop, HDR post (tonemap/bloom), spot/
    //                     point shadow sampling, fixture cone/beam (Low and
    //                     Diagnostic only use the derived key light + CSM)
    //   Not Diagnostic  : alliance/emissive/light color (clay ignores them;
    //                     Low basic-lit still applies them)
    //   Not Low         : metallic/roughness (legacyFast never uploads them;
    //                     Diagnostic roughness/metallic channels still show)
    // Everything else (base color, alpha, double-sided, CSM shadows,
    // smart inference, robot GLB, rig layout/key direction, diagnostic
    // channel) has an effect at every tier and stays enabled.
    enum class TierGate { UltraOnly, HighPlus, MediumPlus, NotDiagnostic, NotLow };

    bool GateDisabled(TierGate gate, RenderFidelityTier tier)
    {
        switch (gate)
        {
        case TierGate::UltraOnly: return tier != RenderFidelityTier::Ultra;
        case TierGate::HighPlus:
            return tier != RenderFidelityTier::Ultra && tier != RenderFidelityTier::High;
        case TierGate::MediumPlus:
            return tier == RenderFidelityTier::LowLegacy || tier == RenderFidelityTier::DiagnosticClay;
        case TierGate::NotDiagnostic: return tier == RenderFidelityTier::DiagnosticClay;
        case TierGate::NotLow: return tier == RenderFidelityTier::LowLegacy;
        }
        return false;
    }

    const char* GateReason(TierGate gate)
    {
        switch (gate)
        {
        case TierGate::UltraOnly:
            return "Requires Ultra tier \u2014 raise Fidelity Tier to edit.";
        case TierGate::HighPlus:
            return "Requires High tier or higher \u2014 raise Fidelity Tier to edit.";
        case TierGate::MediumPlus:
            return "Requires Medium tier or higher \u2014 raise Fidelity Tier to edit.";
        case TierGate::NotDiagnostic:
            return "No effect on Diagnostic Clay tier \u2014 change Fidelity Tier to edit.";
        case TierGate::NotLow:
            return "No effect on Low / Legacy tier \u2014 raise Fidelity Tier to Medium or higher to edit.";
        }
        return "";
    }

    // RAII section gate. Disabled items don't report hover by default, so
    // the controls are wrapped in a group and the group's rect is tested
    // with AllowWhenDisabled after EndGroup.
    struct TierGateScope
    {
        bool disabled;
        const char* reason;
        TierGateScope(TierGate gate, RenderFidelityTier tier)
            : disabled(GateDisabled(gate, tier)), reason(GateReason(gate))
        {
            if (disabled) ImGui::BeginDisabled();
            ImGui::BeginGroup();
        }
        ~TierGateScope()
        {
            ImGui::EndGroup();
            if (disabled)
            {
                if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                {
                    ImGui::BeginTooltip();
                    ImGui::TextUnformatted(reason);
                    ImGui::EndTooltip();
                }
                ImGui::EndDisabled();
            }
        }
        TierGateScope(const TierGateScope&) = delete;
        TierGateScope& operator=(const TierGateScope&) = delete;
    };

    ImVec4 LinearToImVec4(const glm::vec3& lin, float a = 1.0f)
    {
        return ImVec4(
            std::pow(std::clamp(lin.r, 0.0f, 1.0f), 1.0f / 2.2f),
            std::pow(std::clamp(lin.g, 0.0f, 1.0f), 1.0f / 2.2f),
            std::pow(std::clamp(lin.b, 0.0f, 1.0f), 1.0f / 2.2f),
            a);
    }

    int ResolutionToIndex(int res)
    {
        if (res <= 512) return 0;
        if (res <= 1024) return 1;
        if (res <= 2048) return 2;
        return 3;
    }

    int IndexToResolution(int idx)
    {
        switch (idx)
        {
        case 0: return 512;
        case 1: return 1024;
        case 2: return 2048;
        default: return 4096;
        }
    }
} // namespace

void VisualStudioPanel::DrawMainMenuBar(Renderer& renderer, bool* limelightStudioOpen)
{
    if (!ImGui::BeginMainMenuBar()) return;

    RenderProfile& profile = renderer.GetRenderSettings();
    RenderProfileStore& store = renderer.GetProfileStore();

    if (ImGui::BeginMenu("View"))
    {
        ImGui::MenuItem("Visual & Lighting Studio", nullptr, &studioOpen_);
        ImGui::MenuItem("Fine-Tune Individual Lights", nullptr, &individualLightsOpen_);
        if (limelightStudioOpen)
        {
            ImGui::MenuItem("Limelight & Camera Optics", nullptr, limelightStudioOpen);
        }
        ImGui::Separator();
        if (ImGui::BeginMenu("Graphics Tier"))
        {
            for (int t = 0; t <= 4; ++t)
            {
                const auto tier = static_cast<RenderFidelityTier>(t);
                const bool selected = (profile.fidelityTier == tier);
                if (ImGui::MenuItem(ToString(tier), nullptr, selected))
                {
                    profile.fidelityTier = tier;
                }
            }
            ImGui::EndMenu();
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Venue Presets"))
    {
        for (int p = 0; p <= 4; ++p)
        {
            const auto pid = static_cast<VenuePresetId>(p);
            const bool selected = (store.activePresetName == ToString(pid));
            if (ImGui::MenuItem(ToString(pid), nullptr, selected))
            {
                renderer.ApplyVenuePreset(pid);
            }
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Save render_profiles.json"))
        {
            std::string err;
            if (renderer.SaveProfileStore(&err))
            {
                statusBanner_ = "Saved render_profiles.json";
            }
            else
            {
                statusBanner_ = "Save error: " + err;
            }
            statusBannerTimer_ = 4.0;
        }
        ImGui::EndMenu();
    }

    // Compact right-hand HUD pills
    const float fps = ImGui::GetIO().Framerate;
    char pillLabel[160];
    std::snprintf(pillLabel, sizeof(pillLabel), "Studio [%s | %.0f FPS]", store.activePresetName.c_str(), fps);
    const float llWidth = limelightStudioOpen ? (ImGui::CalcTextSize("Limelight").x + 18.0f) : 0.0f;
    const float pillWidth = ImGui::CalcTextSize(pillLabel).x + 24.0f + llWidth;
    const float avail = ImGui::GetContentRegionAvail().x;
    if (avail > pillWidth)
    {
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + avail - pillWidth);
    }
    if (limelightStudioOpen)
    {
        if (ImGui::SmallButton("Limelight"))
        {
            *limelightStudioOpen = !*limelightStudioOpen;
        }
        HoverTooltip("Open or close the Limelight & Camera Optics Studio (Distortion, Motion Blur, NT4 Server).");
        ImGui::SameLine();
    }
    if (ImGui::SmallButton(pillLabel))
    {
        studioOpen_ = !studioOpen_;
    }
    HoverTooltip("Open or close the Visual & Lighting Studio (PBR, Arena Lights, Shadows, Materials, Diagnostics).");

    ImGui::EndMainMenuBar();
}

void VisualStudioPanel::Draw(
    Renderer& renderer,
    const std::string& activeFieldKey,
    const std::string& activeRobotKey,
    bool* outRobotGlbToggleChanged)
{
    if (statusBannerTimer_ > 0.0)
    {
        statusBannerTimer_ -= static_cast<double>(ImGui::GetIO().DeltaTime);
    }

    if (studioOpen_)
    {
        ImGui::SetNextWindowPos(ImVec2(590.0f, 32.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(520.0f, 760.0f), ImGuiCond_FirstUseEver);
        if (ImGui::Begin("Visual & Lighting Studio", &studioOpen_))
        {
            if (statusBannerTimer_ > 0.0 && !statusBanner_.empty())
            {
                ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.55f, 1.0f), "%s", statusBanner_.c_str());
                ImGui::Separator();
            }

            if (ImGui::BeginTabBar("VisualStudioTabs"))
            {
                if (ImGui::BeginTabItem("Quick Setup"))
                {
                    DrawQuickSetupTab(renderer, outRobotGlbToggleChanged);
                    ImGui::EndTabItem();
                }
                if (ImGui::BeginTabItem("Materials & Overrides"))
                {
                    DrawMaterialsTab(renderer, activeFieldKey, activeRobotKey);
                    ImGui::EndTabItem();
                }
                if (ImGui::BeginTabItem("Expert & Diagnostics"))
                {
                    DrawExpertDiagnosticsTab(renderer);
                    ImGui::EndTabItem();
                }
                ImGui::EndTabBar();
            }
        }
        ImGui::End();
    }

    if (individualLightsOpen_)
    {
        DrawIndividualLightsWindow(renderer);
    }
}

void VisualStudioPanel::DrawQuickSetupTab(Renderer& renderer, bool* outRobotGlbToggleChanged)
{
    RenderProfileStore& store = renderer.GetProfileStore();
    RenderProfile& profile = store.globalProfile;

    // 1. Venue Presets & Persistence
    ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "VENUE PRESET & PROFILE");
    const char* presetNames[] = {
        "Championship Arena",
        "High School Gymnasium",
        "Team Machine Shop",
        "Broadcast Studio",
        "Performance / Legacy Fast"
    };
    int currentPreset = 0;
    for (int i = 0; i < 5; ++i)
    {
        if (store.activePresetName == presetNames[i]) { currentPreset = i; break; }
    }
    ImGui::SetNextItemWidth(240.0f);
    if (ImGui::Combo("Venue Preset", &currentPreset, presetNames, IM_ARRAYSIZE(presetNames)))
    {
        renderer.ApplyVenuePreset(static_cast<VenuePresetId>(currentPreset));
    }
    HelpTooltip("1-click curated lighting, shadow, IBL, and surface wear setup matching real FRC venues.");

    ImGui::SameLine();
    if (ImGui::Button("Save Profile"))
    {
        std::string err;
        if (renderer.SaveProfileStore(&err))
        {
            statusBanner_ = "Profile saved to render_profiles.json";
        }
        else
        {
            statusBanner_ = "Save failed: " + err;
        }
        statusBannerTimer_ = 4.0;
    }
    HoverTooltip("Saves active lighting, shadows, and material overrides to render_profiles.json (never touches sidecar/manifest/calibrated JSON).");

    ImGui::SameLine();
    if (ImGui::Button("Reset"))
    {
        renderer.ApplyVenuePreset(static_cast<VenuePresetId>(currentPreset), true);
        statusBanner_ = "Reset to preset defaults";
        statusBannerTimer_ = 3.0;
    }

    ImGui::Separator();

    // 2. Graphics & Material Quality
    ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "GRAPHICS & CAD MATERIAL QUALITY");
    const char* tierNames[] = {
        "Ultra (Clearcoat + Scratches + Full PBR)",
        "High (Cook-Torrance PBR + IBL)",
        "Medium (Direct PBR Only)",
        "Low / Legacy (Fast Basic Lit)",
        "Diagnostic Clay"
    };
    int tierIdx = static_cast<int>(profile.fidelityTier);
    if (ImGui::Combo("Fidelity Tier", &tierIdx, tierNames, IM_ARRAYSIZE(tierNames)))
    {
        profile.fidelityTier = static_cast<RenderFidelityTier>(tierIdx);
    }
    HelpTooltip("Scales shader complexity across 5 tiers. Ultra adds clearcoat & match-wear scratches; High gives full PBR+IBL at 60+ FPS; LowLegacy runs fastest.");

    if (ImGui::Checkbox("Smart Onshape PBR Inference", &profile.smartPbr.enabled))
    {
        renderer.RebuildSceneMaterials();
    }
    HelpTooltip("Automatically upgrades textureless Onshape CAD materials (metallic=0, roughness=1) into realistic aluminum, polycarbonate, carpet, rubber, and gaffer tape.");

    if (ImGui::Checkbox("Render Robot CAD GLBs (vs Collider Boxes)", &profile.smartPbr.renderRobotGlbMeshes))
    {
        if (outRobotGlbToggleChanged) *outRobotGlbToggleChanged = true;
    }
    HelpTooltip("Renders each robot link's exported CAD .glb mesh instead of simple physics collider boxes.");

    if (profile.smartPbr.renderRobotGlbMeshes)
    {
        if (ImGui::Checkbox("Render Bumpers on Robot GLB", &profile.smartPbr.renderBumpersOnGlb))
        {
            if (outRobotGlbToggleChanged) *outRobotGlbToggleChanged = true;
        }
        HelpTooltip("Overlays the simulated bumper colliders on top of the robot's CAD .glb meshes for robots without CADed bumpers.");
    }

    if (ImGui::Checkbox("Cull Invisible CAD Helpers (Alpha=0)", &profile.smartPbr.cullInvisibleHelpers))
    {
        renderer.RebuildSceneMaterials();
    }
    HelpTooltip("Skips invisible Onshape bounding-box helper volumes (alpha=0.0) so they waste zero GPU/shadow time.");

    ImGui::Separator();

    // 3. Parametric Overhead Arena Ceiling Lights
    ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "ARENA CEILING LIGHTS (NO MANUAL COORDINATES)");
    const char* fixtureNames[] = {
        "UFO High-Bay (105 deg)",
        "Linear High-Bay (120 deg)",
        "Stadium Narrow Spot (50 deg)",
        "Perimeter Truss (75 deg)",
        "Skylight Panel (150 deg)"
    };
    {
        TierGateScope gate(TierGate::MediumPlus, profile.fidelityTier);
        int fixIdx = static_cast<int>(profile.rig.fixtureType);
        if (ImGui::Combo("Fixture Type", &fixIdx, fixtureNames, IM_ARRAYSIZE(fixtureNames)))
        {
            profile.rig.fixtureType = static_cast<FixtureType>(fixIdx);
        }
        HelpTooltip("Selects realistic FRC venue fixture beam angle, emitter size (for PCSS softness), and light falloff.");
    }

    const char* arrNames[] = {
        "Uniform Grid",
        "Parallel Truss Rows",
        "Perimeter Ring",
        "Championship Cluster",
        "Single Overhead Key"
    };
    int arrIdx = static_cast<int>(profile.rig.arrangement);
    if (ImGui::Combo("Ceiling Arrangement", &arrIdx, arrNames, IM_ARRAYSIZE(arrNames)))
    {
        profile.rig.arrangement = static_cast<RigArrangement>(arrIdx);
    }
    HelpTooltip("Automatically positions overhead lights over the field footprint without placing coordinates manually.");

    ImGui::SliderInt("Number of Lights", &profile.rig.lightCount, 1, 24);
    HelpTooltip("Total ceiling fixtures synthesized across the arena rig (1 to 24).");

    ImGui::SliderFloat("Ceiling Height (m)", &profile.rig.ceilingHeightM, 4.0f, 18.0f, "%.1f m");
    HelpTooltip("Height of the lighting truss above the carpet. Lower trusses give sharper pools of light; higher trusses give even venue illumination.");

    {
        TierGateScope gate(TierGate::MediumPlus, profile.fidelityTier);
        ImGui::SliderFloat("Beam Spread Scale", &profile.rig.beamSpreadScale, 0.4f, 1.8f, "%.2fx");
        HelpTooltip("Narrows (<1.0) or widens (>1.0) the fixture spotlight cone angle.");
    }

    {
    TierGateScope gate(TierGate::NotDiagnostic, profile.fidelityTier);
    ImGui::Checkbox("Custom RGB Light Color", &profile.rig.useCustomRgb);
    HelpTooltip("Override physical Kelvin temperature with an arbitrary RGB light tint.");
    if (!profile.rig.useCustomRgb)
    {
        ImGui::SliderFloat("Color Temp (Kelvin)", &profile.rig.kelvin, 2700.0f, 6500.0f, "%.0f K");
        HelpTooltip("2700K = warm gymnasium tungsten; 4000K = school gym neutral; 5000K-6500K = crisp Championship LED daylight.");
        const glm::vec3 kLin = ArenaLightingRig::KelvinToLinearRgb(profile.rig.kelvin, profile.rig.criTint);
        ImGui::SameLine();
        ImGui::ColorButton("##kelvinPreview", LinearToImVec4(kLin), ImGuiColorEditFlags_NoTooltip, ImVec2(24.0f, 20.0f));
    }
    else
    {
        ImGui::ColorEdit3("Light RGB", &profile.rig.customRgb.x);
    }
    }

    {
        // Uniform dimmer cancels out of the Low/Diagnostic key-light average.
        TierGateScope gate(TierGate::MediumPlus, profile.fidelityTier);
        ImGui::SliderFloat("Brightness / Dimmer", &profile.rig.masterIntensity, 0.1f, 3.0f, "%.2fx");
        HelpTooltip("Global dimmer scaling all synthesized overhead fixtures together.");
    }

    ImGui::Separator();

    // 4. Shadows
    ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "SHADOWS");
    const char* projNames[] = {
        "Off",
        "Cascaded Directional (CSM)",
        "Multi-Spot Atlas",
        "Point Cubemap",
        "Hybrid (CSM + Spot Atlas)"
    };
    int projIdx = static_cast<int>(profile.shadows.projectionMode);
    if (ImGui::Combo("Shadow Mode", &projIdx, projNames, IM_ARRAYSIZE(projNames)))
    {
        profile.shadows.projectionMode = static_cast<ShadowProjectionMode>(projIdx);
    }
    HelpTooltip("CSM: crisp directional key shadows everywhere. Multi-Spot Atlas: true overlapping multi-fixture arena shadows. Hybrid: best of both (moderate GPU cost).");

    const char* filtNames[] = {
        "Hard",
        "PCF 3x3",
        "PCF 5x5",
        "Rotated Poisson",
        "PCSS (Contact-Hardening)",
        "VSM (Ultra-Soft)"
    };
    int filtIdx = static_cast<int>(profile.shadows.filterMode);
    if (ImGui::Combo("Shadow Softness", &filtIdx, filtNames, IM_ARRAYSIZE(filtNames)))
    {
        profile.shadows.filterMode = static_cast<ShadowFilterMode>(filtIdx);
    }
    HelpTooltip("PCSS softens shadows the farther an object is from the floor, just like real overhead gym lights (moderate GPU cost). VSM pre-blurs shadows for ultra-soft edges.");

    const char* resNames[] = { "512", "1024", "2048", "4096" };
    int resIdx = ResolutionToIndex(profile.shadows.resolution);
    if (ImGui::Combo("Shadow Resolution", &resIdx, resNames, IM_ARRAYSIZE(resNames)))
    {
        profile.shadows.resolution = IndexToResolution(resIdx);
    }
    HelpTooltip("Higher shadow map resolution reduces jagged edges at higher VRAM/GPU cost.");

    ImGui::Separator();

    // 5. Match Wear & Scratches
    ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "MATCH WEAR & SCRATCHES (ULTRA TIER)");
    {
    TierGateScope gate(TierGate::UltraOnly, profile.fidelityTier);
    const char* wearNames[] = {
        "Brand New",
        "Light Practice",
        "Regional Scratched",
        "Championship Battle-Worn",
        "Custom"
    };
    int wearIdx = static_cast<int>(profile.wear.preset);
    if (ImGui::Combo("Surface Condition", &wearIdx, wearNames, IM_ARRAYSIZE(wearNames)))
    {
        store.ApplyWearPreset(static_cast<SurfaceWearPreset>(wearIdx));
    }
    HelpTooltip("Adds procedural tri-planar micro-scratches and scuffs on polycarbonate, metals, and field surfaces to break up sterile CG mirror reflections.");

    if (ImGui::SliderFloat("Scratch Intensity", &profile.wear.wearIntensity, 0.0f, 1.0f, "%.2f"))
    {
        profile.wear.preset = SurfaceWearPreset::Custom;
    }
    ImGui::Checkbox("Polycarbonate", &profile.wear.applyToPolycarbonate);
    ImGui::SameLine();
    ImGui::Checkbox("Metals", &profile.wear.applyToMetals);
    ImGui::SameLine();
    ImGui::Checkbox("Field", &profile.wear.applyToField);
    }

    ImGui::Separator();

    // 6. Alliance Emissive Panels
    ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "ALLIANCE EMISSIVE PANELS");
    {
    TierGateScope gate(TierGate::NotDiagnostic, profile.fidelityTier);
    const char* allianceModes[] = {
        "Sync to Match",
        "Force Red",
        "Force Blue",
        "Custom Color",
        "Rainbow Cycle",
        "Off"
    };
    int amIdx = static_cast<int>(profile.allianceEmissive.mode);
    if (ImGui::Combo("Emissive Mode", &amIdx, allianceModes, IM_ARRAYSIZE(allianceModes)))
    {
        profile.allianceEmissive.mode = static_cast<AllianceEmissiveMode>(amIdx);
    }
    HelpTooltip("Controls HDR emissive LED strips and alliance indicators across the field and robot.");

    if (profile.allianceEmissive.mode == AllianceEmissiveMode::CustomRgb)
    {
        ImGui::ColorEdit3("Custom Emissive RGB", &profile.allianceEmissive.customRgb.x);
    }
    ImGui::SliderFloat("Emissive Brightness", &profile.allianceEmissive.emissiveStrength, 0.0f, 8.0f, "%.2f");
    }

    ImGui::Spacing();
    ImGui::Separator();
    if (ImGui::Button("Fine-Tune Individual Lights...", ImVec2(-1.0f, 30.0f)))
    {
        individualLightsOpen_ = true;
    }
    HoverTooltip("Opens a dedicated pop-out window to toggle, nudge, re-aim, or recolor individual ceiling lights (#1..N).");
}

void VisualStudioPanel::DrawMaterialsTab(
    Renderer& renderer,
    const std::string& activeFieldKey,
    const std::string& activeRobotKey)
{
    const auto loadedAssets = renderer.GetLoadedGlbMaterials();
    if (loadedAssets.empty())
    {
        ImGui::TextDisabled("No .glb assets loaded yet.");
        return;
    }

    ImGui::TextWrapped("Non-destructive live PBR tuning. Overrides save strictly to render_profiles.json (never modifying sidecar.json, manifest.json, or calibrated.json).");
    ImGui::Separator();

    const ResolvedMaterial* selectedMat = nullptr;
    for (const auto& asset : loadedAssets)
    {
        if (ImGui::CollapsingHeader((asset.assetLabel + " (" + std::to_string(asset.materials.size()) + " materials)").c_str(), ImGuiTreeNodeFlags_DefaultOpen))
        {
            for (const auto& mat : asset.materials)
            {
                ImGui::PushID(mat.materialKey.c_str());
                const ImVec4 swatch(mat.baseColorFactor.r, mat.baseColorFactor.g, mat.baseColorFactor.b, std::max(0.25f, mat.baseColorFactor.a));
                ImGui::ColorButton("##swatch", swatch, ImGuiColorEditFlags_AlphaPreviewHalf, ImVec2(18.0f, 18.0f));
                ImGui::SameLine();

                const bool isSel = (selectedMaterialKey_ == mat.materialKey);
                char label[256];
                std::snprintf(label, sizeof(label), "%s  %s [%zu nodes]%s",
                    mat.displayName.c_str(),
                    mat.sourceTag.c_str(),
                    mat.nodeUsageCount,
                    mat.hasUserOverride ? " *" : "");
                if (ImGui::Selectable(label, isSel))
                {
                    selectedMaterialKey_ = mat.materialKey;
                }
                if (!mat.sampleNodeName.empty())
                {
                    HoverTooltip(("Sample node: " + mat.sampleNodeName).c_str());
                }
                if (selectedMaterialKey_ == mat.materialKey)
                {
                    selectedMat = &mat;
                }
                ImGui::PopID();
            }
        }
    }

    if (!selectedMat) return;

    ImGui::Separator();
    ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "EDITING: %s", selectedMat->materialKey.c_str());
    if (!selectedMat->sampleNodeName.empty())
    {
        ImGui::TextDisabled("Sample Node: %s", selectedMat->sampleNodeName.c_str());
    }

    RenderProfileStore& store = renderer.GetProfileStore();
    auto& globalMap = store.globalProfile.materialOverrides;

    // Seed an override entry from current resolved state on edit
    MaterialOverrideEntry working;
    if (auto it = globalMap.find(selectedMat->materialKey); it != globalMap.end())
    {
        working = it->second;
    }
    else
    {
        working.baseColorFactor = selectedMat->baseColorFactor;
        working.metallicFactor = selectedMat->metallicFactor;
        working.roughnessFactor = selectedMat->roughnessFactor;
        working.clearcoatFactor = selectedMat->clearcoatFactor;
        working.clearcoatRoughnessFactor = selectedMat->clearcoatRoughnessFactor;
        working.emissiveFactor = selectedMat->emissiveFactor;
        working.emissiveStrength = selectedMat->emissiveStrength;
        working.alphaFactor = 1.0f;
        working.scratchMultiplier = selectedMat->scratchMultiplier;
        working.doubleSided = selectedMat->doubleSided;
        working.allianceLink = selectedMat->allianceLink;
    }

    const RenderFidelityTier tier = store.globalProfile.fidelityTier;
    bool changed = false;
    changed |= ImGui::ColorEdit4("Base Color", &working.baseColorFactor.x);
    {
        TierGateScope gate(TierGate::NotLow, tier);
        changed |= ImGui::SliderFloat("Metallic", &working.metallicFactor, 0.0f, 1.0f);
        changed |= ImGui::SliderFloat("Roughness", &working.roughnessFactor, 0.04f, 1.0f);
    }
    {
        TierGateScope gate(TierGate::UltraOnly, tier);
        changed |= ImGui::SliderFloat("Clearcoat", &working.clearcoatFactor, 0.0f, 1.0f);
        changed |= ImGui::SliderFloat("Clearcoat Roughness", &working.clearcoatRoughnessFactor, 0.04f, 1.0f);
    }
    {
        TierGateScope gate(TierGate::NotDiagnostic, tier);
        changed |= ImGui::ColorEdit3("Emissive Color", &working.emissiveFactor.x);
        changed |= ImGui::SliderFloat("Emissive Strength", &working.emissiveStrength, 0.0f, 10.0f);
    }
    changed |= ImGui::SliderFloat("Alpha Multiplier", &working.alphaFactor, 0.0f, 1.0f);
    {
        TierGateScope gate(TierGate::UltraOnly, tier);
        changed |= ImGui::SliderFloat("Scratch Multiplier", &working.scratchMultiplier, 0.0f, 3.0f);
    }
    changed |= ImGui::Checkbox("Double-Sided", &working.doubleSided);

    {
        TierGateScope gate(TierGate::NotDiagnostic, tier);
        const char* linkNames[] = { "None", "Match Sync", "Force Red", "Force Blue" };
        int linkIdx = static_cast<int>(working.allianceLink);
        if (ImGui::Combo("Alliance Link", &linkIdx, linkNames, IM_ARRAYSIZE(linkNames)))
        {
            working.allianceLink = static_cast<AllianceLinkType>(linkIdx);
            changed = true;
        }
    }

    if (changed)
    {
        working.overrideEnabled = true;
        globalMap[selectedMat->materialKey] = working;
        renderer.RebuildSceneMaterials();
    }

    if (!activeFieldKey.empty())
    {
        if (ImGui::Button("Save as Field Override"))
        {
            working.overrideEnabled = true;
            store.fieldOverrides[activeFieldKey][selectedMat->materialKey] = working;
            globalMap.erase(selectedMat->materialKey);
            renderer.RebuildSceneMaterials();
            std::string err;
            renderer.SaveProfileStore(&err);
            statusBanner_ = "Saved override for field: " + activeFieldKey;
            statusBannerTimer_ = 3.5;
        }
        ImGui::SameLine();
    }
    if (!activeRobotKey.empty())
    {
        if (ImGui::Button("Save as Robot Override"))
        {
            working.overrideEnabled = true;
            store.robotOverrides[activeRobotKey][selectedMat->materialKey] = working;
            globalMap.erase(selectedMat->materialKey);
            renderer.RebuildSceneMaterials();
            std::string err;
            renderer.SaveProfileStore(&err);
            statusBanner_ = "Saved override for robot: " + activeRobotKey;
            statusBannerTimer_ = 3.5;
        }
        ImGui::SameLine();
    }
    if (ImGui::Button("Clear Override"))
    {
        globalMap.erase(selectedMat->materialKey);
        if (!activeFieldKey.empty()) store.fieldOverrides[activeFieldKey].erase(selectedMat->materialKey);
        if (!activeRobotKey.empty()) store.robotOverrides[activeRobotKey].erase(selectedMat->materialKey);
        renderer.RebuildSceneMaterials();
    }
}

void VisualStudioPanel::DrawExpertDiagnosticsTab(Renderer& renderer)
{
    RenderProfile& profile = renderer.GetRenderSettings();

    if (!hdrBufInitialized_)
    {
        std::snprintf(hdrPathBuf_, sizeof(hdrPathBuf_), "%s", profile.ibl.customHdrPath.c_str());
        hdrBufInitialized_ = true;
    }

    if (ImGui::CollapsingHeader("IBL Environment & Skybox", ImGuiTreeNodeFlags_DefaultOpen))
    {
        {
            TierGateScope gate(TierGate::HighPlus, profile.fidelityTier);
            ImGui::Checkbox("Enable IBL Reflections", &profile.ibl.enabled);
            ImGui::SliderFloat("IBL Intensity", &profile.ibl.intensity, 0.0f, 3.0f);
            const char* styles[] = { "Procedural Arena", "Dark Studio", "Solid Slate", "Custom .hdr" };
            int styleIdx = static_cast<int>(profile.ibl.backdropStyle);
            if (ImGui::Combo("Backdrop Style", &styleIdx, styles, IM_ARRAYSIZE(styles)))
            {
                profile.ibl.backdropStyle = static_cast<SkyboxBackdropStyle>(styleIdx);
                profile.ibl.useCustomHdr = (profile.ibl.backdropStyle == SkyboxBackdropStyle::CustomHdr);
            }
        }
        {
            // Skybox is drawn through the HDR pipeline (Medium+), even
            // though the environment itself only rebuilds at High+.
            TierGateScope gate(TierGate::MediumPlus, profile.fidelityTier);
            ImGui::SliderFloat("Backdrop Exposure", &profile.ibl.backdropExposure, 0.1f, 3.0f);
        }
        {
            TierGateScope gate(TierGate::HighPlus, profile.fidelityTier);
            ImGui::ColorEdit3("Floor Bounce Tint", &profile.ibl.floorBounceTint.x);
            ImGui::InputText("Custom .hdr Path", hdrPathBuf_, sizeof(hdrPathBuf_));
            if (ImGui::Button("Apply .hdr Path"))
            {
                profile.ibl.customHdrPath = hdrPathBuf_;
                profile.ibl.useCustomHdr = !profile.ibl.customHdrPath.empty();
                if (profile.ibl.useCustomHdr) profile.ibl.backdropStyle = SkyboxBackdropStyle::CustomHdr;
            }
        }
    }

    if (ImGui::CollapsingHeader("HDR Tone Mapping & Bloom", ImGuiTreeNodeFlags_DefaultOpen))
    {
        TierGateScope gate(TierGate::MediumPlus, profile.fidelityTier);
        const char* toneNames[] = { "ACES Filmic", "AgX", "Reinhard", "Neutral / Uncharted 2", "Linear (Off)" };
        int tmIdx = static_cast<int>(profile.postProcess.toneMapMode);
        if (ImGui::Combo("Tone Map Operator", &tmIdx, toneNames, IM_ARRAYSIZE(toneNames)))
        {
            profile.postProcess.toneMapMode = static_cast<ToneMapMode>(tmIdx);
        }
        ImGui::SliderFloat("Exposure (EV)", &profile.postProcess.exposureEv, -4.0f, 4.0f, "%.2f EV");
        ImGui::SliderFloat("Gamma", &profile.postProcess.gamma, 1.4f, 2.6f, "%.2f");
        ImGui::Checkbox("Enable HDR Bloom", &profile.postProcess.bloomEnabled);
        ImGui::SliderFloat("Bloom Threshold", &profile.postProcess.bloomThreshold, 0.4f, 3.5f);
        ImGui::SliderFloat("Bloom Intensity", &profile.postProcess.bloomIntensity, 0.0f, 1.0f);
    }

    if (ImGui::CollapsingHeader("Shadow Bias, Cascades & Filter Tuning"))
    {
        ImGui::SliderInt("CSM Cascades", &profile.shadows.csmCascadeCount, 2, 4);
        ImGui::SliderFloat("CSM Max Distance (m)", &profile.shadows.csmMaxDistanceM, 12.0f, 60.0f);
        ImGui::SliderFloat("CSM Split Lambda", &profile.shadows.csmSplitLambda, 0.0f, 1.0f);
        {
            TierGateScope gate(TierGate::MediumPlus, profile.fidelityTier);
            ImGui::SliderInt("Max Spot Shadow Lights", &profile.shadows.spotMaxShadowLights, 1, 16);
        }
        ImGui::SliderFloat("Depth Bias", &profile.shadows.bias, 0.00005f, 0.008f, "%.5f");
        ImGui::SliderFloat("Normal Offset Bias", &profile.shadows.normalBias, 0.0f, 0.06f, "%.4f");
        ImGui::SliderFloat("PCSS Emitter Scale", &profile.shadows.pcssLightSizeScale, 0.2f, 3.0f);
        ImGui::SliderFloat("VSM Bleed Reduction", &profile.shadows.vsmBleedReduction, 0.0f, 0.8f);
        ImGui::SliderInt("VSM Blur Passes", &profile.shadows.vsmBlurPasses, 0, 2);
    }

    if (ImGui::CollapsingHeader("Diagnostic Channel & Live GPU Telemetry", ImGuiTreeNodeFlags_DefaultOpen))
    {
        const char* diagNames[] = {
            "None (Normal Render)",
            "White Clay",
            "Albedo",
            "World Normals",
            "Roughness",
            "Metallic",
            "Ambient Occlusion",
            "Shadow Cascades",
            "Wireframe Overlay"
        };
        int dIdx = static_cast<int>(profile.diagnosticMode);
        if (ImGui::Combo("Diagnostic Channel", &dIdx, diagNames, IM_ARRAYSIZE(diagNames)))
        {
            profile.diagnosticMode = static_cast<DiagnosticChannelMode>(dIdx);
        }

        const auto& stats = renderer.GetGpuFrameStats();
        ImGui::Separator();
        ImGui::Text("Draw Calls: %u | Instanced Batches: %u", stats.drawCalls, stats.instancedBatches);
        ImGui::Text("Triangles Submitted: %llu", static_cast<unsigned long long>(stats.trianglesSubmitted));
        ImGui::Text("Shadow Passes: %d | Active Lights: %d | Cached Shaders: %zu",
            stats.shadowPasses, stats.activeLights, stats.cachedPbrShaders);
        ImGui::Text("Pass Timing (CPU submit): Shadow %.2f ms | Main %.2f ms | Post %.2f ms",
            stats.shadowMs, stats.mainPassMs, stats.postMs);
    }
}

void VisualStudioPanel::DrawIndividualLightsWindow(Renderer& renderer)
{
    ImGui::SetNextWindowSize(ImVec2(480.0f, 520.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Fine-Tune Individual Arena Lights", &individualLightsOpen_))
    {
        ImGui::End();
        return;
    }

    RenderProfile& profile = renderer.GetRenderSettings();
    const auto lights = renderer.GetArenaLights();

    ImGui::TextWrapped("Adjust individual overhead fixtures synthesized by the parametric rig. Parametric sliders remain live; deltas merge cleanly.");
    if (ImGui::Button("Reset Fine-Tuning"))
    {
        profile.rig.individualOverrides.clear();
    }
    ImGui::Separator();

    auto findOrCreateOverride = [&](int index) -> LightIndividualOverride&
    {
        for (auto& ov : profile.rig.individualOverrides)
        {
            if (ov.index == index) return ov;
        }
        LightIndividualOverride fresh;
        fresh.index = index;
        profile.rig.individualOverrides.push_back(fresh);
        return profile.rig.individualOverrides.back();
    };

    for (const auto& l : lights)
    {
        ImGui::PushID(l.index);
        char header[96];
        std::snprintf(header, sizeof(header), "Light #%d  (%.1f, %.1f, %.1f m)%s",
            l.index + 1, l.position.x, l.position.y, l.position.z,
            l.enabled ? "" : " [OFF]");
        if (ImGui::TreeNode(header))
        {
            LightIndividualOverride& ov = findOrCreateOverride(l.index);
            ImGui::Checkbox("Enabled", &ov.enabled);
            ImGui::SameLine();
            {
                TierGateScope gate(TierGate::MediumPlus, profile.fidelityTier);
                ImGui::Checkbox("Cast Shadow", &ov.castsShadow);
            }
            ImGui::SliderFloat("Intensity Scale", &ov.intensityScale, 0.0f, 3.0f);
            ImGui::DragFloat3("Position Nudge (m)", &ov.posOffset.x, 0.05f, -6.0f, 6.0f);
            ImGui::DragFloat3("Aim Nudge (m)", &ov.aimOffset.x, 0.05f, -8.0f, 8.0f);
            {
                TierGateScope gate(TierGate::NotDiagnostic, profile.fidelityTier);
                ImGui::Checkbox("Override Color", &ov.hasColorOverride);
                if (ov.hasColorOverride)
                {
                    ImGui::ColorEdit3("Fixture Color", &ov.colorOverride.x);
                }
            }
            ImGui::TreePop();
        }
        ImGui::PopID();
    }

    ImGui::End();
}
} // namespace FRCBananaSim::Renderer::UI
