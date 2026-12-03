#pragma once

#include "Tools/Configurator/ConfiguratorState.h"
#include "Core/Units/Units.h"
#include <imgui/imgui.h>
#include <string>
#include <unordered_map>
#include <cmath>
#include <cctype>
#include <algorithm>
#include <sstream>
#include <cstdio>
#include <cstring>

namespace FRCBananaSim::Tools::Configurator
{
    enum class FieldTargetUnit
    {
        Generic,
        Meters,
        Inches,
        Millimeters,
        Centimeters,
        Feet,
        Kilograms,
        Pounds,
        Radians,
        Degrees,
        NewtonMeters,
        KgCm,
        InchLbs,
        SecondsPer60Deg,
        RPM,
        Amperes,
        Volts,
        Milliseconds,
        Seconds
    };

    /**
     * @brief Detects the native target engineering unit of a field based on its UI label.
     */
    inline FieldTargetUnit DetectTargetUnitFromLabel(const char* label)
    {
        if (!label) return FieldTargetUnit::Generic;
        std::string lbl(label);

        // Strip ## ImGui ID if present
        size_t hashPos = lbl.find("##");
        if (hashPos != std::string::npos)
        {
            lbl = lbl.substr(0, hashPos);
        }

        // Convert to lowercase for matching
        std::string lowerLbl;
        lowerLbl.reserve(lbl.size());
        for (char c : lbl)
        {
            lowerLbl.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
        }

        // Check unit markers inside parentheses or keywords
        if (lowerLbl.find("(s/60") != std::string::npos || lowerLbl.find("s/60 deg") != std::string::npos)
            return FieldTargetUnit::SecondsPer60Deg;
        if (lowerLbl.find("(rpm)") != std::string::npos)
            return FieldTargetUnit::RPM;
        if (lowerLbl.find("(n*m)") != std::string::npos || lowerLbl.find("(nm)") != std::string::npos)
            return FieldTargetUnit::NewtonMeters;
        if (lowerLbl.find("(kg*cm)") != std::string::npos || lowerLbl.find("(kgcm)") != std::string::npos)
            return FieldTargetUnit::KgCm;
        if (lowerLbl.find("(in-lb)") != std::string::npos || lowerLbl.find("(in*lb)") != std::string::npos)
            return FieldTargetUnit::InchLbs;
        if (lowerLbl.find("(rad)") != std::string::npos || lowerLbl.find("(rad / m)") != std::string::npos)
            return FieldTargetUnit::Radians;
        if (lowerLbl.find("(deg)") != std::string::npos)
            return FieldTargetUnit::Degrees;
        if (lowerLbl.find("(mm)") != std::string::npos)
            return FieldTargetUnit::Millimeters;
        if (lowerLbl.find("(cm)") != std::string::npos)
            return FieldTargetUnit::Centimeters;
        if (lowerLbl.find("(in)") != std::string::npos || lowerLbl.find("(inch)") != std::string::npos)
            return FieldTargetUnit::Inches;
        if (lowerLbl.find("(ft)") != std::string::npos)
            return FieldTargetUnit::Feet;
        if (lowerLbl.find("(m)") != std::string::npos)
            return FieldTargetUnit::Meters;
        if (lowerLbl.find("(kg)") != std::string::npos)
            return FieldTargetUnit::Kilograms;
        if (lowerLbl.find("(lbs)") != std::string::npos || lowerLbl.find("(lb)") != std::string::npos)
            return FieldTargetUnit::Pounds;
        if (lowerLbl.find("(ms)") != std::string::npos)
            return FieldTargetUnit::Milliseconds;
        if (lowerLbl.find("(s)") != std::string::npos)
            return FieldTargetUnit::Seconds;
        if (lowerLbl.find("(a)") != std::string::npos)
            return FieldTargetUnit::Amperes;
        if (lowerLbl.find("(v)") != std::string::npos)
            return FieldTargetUnit::Volts;

        return FieldTargetUnit::Generic;
    }

    /**
     * @brief Maps a detected field target unit into its canonical string representation for Units::EvaluateExpression.
     */
    inline std::string GetTargetUnitString(FieldTargetUnit target)
    {
        switch (target)
        {
        case FieldTargetUnit::Meters: return "m";
        case FieldTargetUnit::Inches: return "in";
        case FieldTargetUnit::Millimeters: return "mm";
        case FieldTargetUnit::Centimeters: return "cm";
        case FieldTargetUnit::Feet: return "ft";
        case FieldTargetUnit::Kilograms: return "kg";
        case FieldTargetUnit::Pounds: return "lbs";
        case FieldTargetUnit::Radians: return "rad";
        case FieldTargetUnit::Degrees: return "deg";
        case FieldTargetUnit::NewtonMeters: return "n*m";
        case FieldTargetUnit::KgCm: return "kg-cm";
        case FieldTargetUnit::InchLbs: return "in-lb";
        case FieldTargetUnit::RPM: return "rpm";
        case FieldTargetUnit::Amperes: return "a";
        case FieldTargetUnit::Volts: return "v";
        case FieldTargetUnit::Milliseconds: return "ms";
        case FieldTargetUnit::Seconds: return "s";
        case FieldTargetUnit::SecondsPer60Deg: return "s/60";
        case FieldTargetUnit::Generic:
        default:
            return "";
        }
    }

    inline std::string s_lastUnitError;

    /**
     * @brief Parses a user-typed string with optional mixed physical units, fractions,
     *        constants (pi), and arithmetic (e.g. 1/4rad + 72deg, 0.195m + 2", (12in + 4cm)/2)
     *        and converts it automatically to the field's target unit.
     */
    inline bool ParseUnitExpression(const std::string& inputStr, const char* fieldLabel, float& outVal)
    {
        s_lastUnitError.clear();
        FieldTargetUnit target = DetectTargetUnitFromLabel(fieldLabel);
        std::string targetUnitStr = GetTargetUnitString(target);

        // Special case for bidirectional servo speed <-> RPM inverse conversion (RPM = 10.0 / s_60deg)
        if (target == FieldTargetUnit::RPM)
        {
            std::string lowerInput = inputStr;
            std::transform(lowerInput.begin(), lowerInput.end(), lowerInput.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            size_t s60pos = lowerInput.find("s/60");
            if (s60pos == std::string::npos) s60pos = lowerInput.find("sec/60");
            if (s60pos != std::string::npos)
            {
                std::string numPart = lowerInput.substr(0, s60pos);
                double rawVal = 0.0;
                std::string err;
                if (Core::Units::Units::EvaluateExpression(numPart, "", rawVal, err))
                {
                    if (rawVal > 1e-4)
                    {
                        outVal = static_cast<float>(10.0 / rawVal);
                        return true;
                    }
                }
            }
        }
        else if (target == FieldTargetUnit::SecondsPer60Deg)
        {
            std::string lowerInput = inputStr;
            std::transform(lowerInput.begin(), lowerInput.end(), lowerInput.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            size_t rpmPos = lowerInput.find("rpm");
            if (rpmPos != std::string::npos)
            {
                std::string numPart = lowerInput.substr(0, rpmPos);
                double rpmVal = 0.0;
                std::string err;
                if (Core::Units::Units::EvaluateExpression(numPart, "", rpmVal, err))
                {
                    if (rpmVal > 1e-4)
                    {
                        outVal = static_cast<float>(10.0 / rpmVal);
                        return true;
                    }
                }
            }
        }

        double evaluatedVal = 0.0;
        if (!Core::Units::Units::EvaluateExpression(inputStr, targetUnitStr, evaluatedVal, s_lastUnitError))
        {
            return false;
        }

        outVal = static_cast<float>(evaluatedVal);
        return true;
    }

    struct DirectInputState
    {
        char buffer[256] = { 0 };
        bool isEditing = false;
        bool focusRequested = false;
        std::string lastErrorMessage;
        float errorTooltipTimer = 0.0f;
    };

    /**
     * @brief Unified single-control slider widget with direct keyboard input and automatic unit conversion.
     *        - Single compact widget: no redundant side-by-side duplicate numbers.
     *        - Click & drag with mouse to scrub/slide the value.
     *        - Double-click, Ctrl+Click, or Right-click to edit directly in-place.
     *        - Typing units (e.g. 1/4rad + 72deg, 0.195m + 2", (12in + 4cm)/2, pi/2 rad) automatically parses and converts.
     */
    inline bool SliderWithDirectInput(const char* label, float* val, float vMin, float vMax,
        const char* format = "%.2f", float sliderWidth = 95.0f, float unusedInputWidth = 0.0f)
    {
        static std::unordered_map<ImGuiID, DirectInputState> s_inputStates;
        bool changed = false;

        ImGui::PushID(label);
        ImGuiID widgetId = ImGui::GetID("##UnifiedField");
        auto& state = s_inputStates[widgetId];

        ImGui::BeginGroup();

        if (state.isEditing)
        {
            ImGui::SetNextItemWidth(sliderWidth);
            if (state.focusRequested)
            {
                ImGui::SetKeyboardFocusHere();
                state.focusRequested = false;
            }

            bool enterPressed = ImGui::InputText("##Edit", state.buffer, sizeof(state.buffer),
                ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll);

            if (enterPressed || ImGui::IsItemDeactivatedAfterEdit())
            {
                state.isEditing = false;
                float parsedVal = *val;
                if (ParseUnitExpression(state.buffer, label, parsedVal))
                {
                    if (vMin < vMax)
                    {
                        parsedVal = std::clamp(parsedVal, vMin, vMax);
                    }
                    *val = parsedVal;
                    changed = true;
                    state.lastErrorMessage.clear();
                    state.errorTooltipTimer = 0.0f;
                }
                else
                {
                    state.lastErrorMessage = s_lastUnitError.empty() ? "Invalid unit or expression" : s_lastUnitError;
                    state.errorTooltipTimer = 3.5f;
                }
            }
            else if (ImGui::IsItemDeactivated() || (ImGui::IsItemActive() && ImGui::IsKeyPressed(ImGuiKey_Escape)))
            {
                state.isEditing = false;
            }
        }
        else
        {
            ImGui::SetNextItemWidth(sliderWidth);
            if (ImGui::SliderFloat("##Slider", val, vMin, vMax, format, ImGuiSliderFlags_NoInput))
            {
                changed = true;
            }

            bool doubleClicked = ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(0);
            bool ctrlClicked = (ImGui::IsItemActive() || ImGui::IsItemClicked(0)) && ImGui::GetIO().KeyCtrl;
            bool rightClicked = ImGui::IsItemHovered() && ImGui::IsMouseClicked(1);

            if (doubleClicked || ctrlClicked || rightClicked)
            {
                state.isEditing = true;
                state.focusRequested = true;
                snprintf(state.buffer, sizeof(state.buffer), format, *val);
            }
        }

        // 2. Label Text & Tooltip
        ImGui::SameLine(0.0f, 8.0f);
        const char* hashPos = std::strstr(label, "##");
        if (hashPos)
        {
            ImGui::TextUnformatted(label, hashPos);
        }
        else
        {
            ImGui::TextUnformatted(label);
        }

        ImGui::EndGroup();

        if (state.errorTooltipTimer > 0.0f)
        {
            state.errorTooltipTimer -= ImGui::GetIO().DeltaTime;
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled | ImGuiHoveredFlags_RectOnly) || ImGui::IsItemActive())
            {
                ImGui::BeginTooltip();
                ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.35f, 1.0f), "Calculation Error:");
                ImGui::TextUnformatted(state.lastErrorMessage.c_str());
                ImGui::EndTooltip();
            }
        }
        else if (ImGui::IsItemHovered())
        {
            ImGui::SetTooltip("Tip: Drag to slide, or Double-click / Ctrl+Click / Right-click to type calculations with mixed units\n(e.g. 1/4rad + 72deg, 0.195m + 2\", (12in + 4cm)/2, pi/2 rad)");
        }

        ImGui::PopID();
        return changed;
    }


    /**
     * @brief Renders a rich tooltip explaining motor inversion conventions for CTRE vs REV.
     */
    inline void ShowMotorInvertTooltip(const std::string& vendor, bool inverted)
    {
        ImGui::BeginTooltip();
        ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Motor Inversion Direction:");
        ImGui::Separator();
        ImGui::Text("State: %s", inverted ? "INVERTED (True)" : "NORMAL (False)");
        ImGui::Spacing();
        if (vendor.find("CTRE") != std::string::npos || vendor.find("Talon") != std::string::npos ||
            vendor.find("Kraken") != std::string::npos || vendor.find("Falcon") != std::string::npos)
        {
            ImGui::TextColored(ImVec4(0.4f, 0.8f, 1.0f, 1.0f), "CTRE (Kraken X60, Falcon 500, Talon FX):");
            ImGui::BulletText("Viewpoint: Looking directly at motor face (shaft tip pointing toward you)");
            ImGui::BulletText("Normal (Inv = false): Counter-Clockwise (CCW) is positive");
            ImGui::BulletText("Inverted (Inv = true): Clockwise (CW) is positive");
        }
        else if (vendor.find("REV") != std::string::npos || vendor.find("Spark") != std::string::npos ||
                 vendor.find("SPARK") != std::string::npos || vendor.find("NEO") != std::string::npos)
        {
            ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.2f, 1.0f), "REV (NEO, NEO Vortex, SPARK MAX, SPARK Flex):");
            ImGui::BulletText("Viewpoint: Looking from rear of motor (shaft tip farthest from you)");
            ImGui::BulletText("Normal (Inv = false): CCW looking from back (= CW looking at shaft face)");
            ImGui::BulletText("Inverted (Inv = true): CW looking from back (= CCW looking at shaft face)");
        }
        else
        {
            ImGui::BulletText("CTRE Kraken/Falcon: Normal = CCW looking at shaft tip");
            ImGui::BulletText("REV NEO/Vortex: Normal = CCW looking from rear (CW at shaft tip)");
        }
        ImGui::Separator();
        ImGui::TextDisabled("Note: CTRE and REV define positive shaft rotation opposite to each other!");
        ImGui::EndTooltip();
    }

    /**
     * @brief Renders the general motor inversion reference tooltip for headers and help markers.
     */
    inline void ShowMotorInvertHelpMarker()
    {
        ImGui::TextDisabled("(?)");
        if (ImGui::IsItemHovered())
        {
            ImGui::BeginTooltip();
            ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Motor Inversion Direction Reference:");
            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.4f, 0.8f, 1.0f, 1.0f), "CTRE (Kraken X60, Falcon 500, Talon FX):");
            ImGui::BulletText("Viewpoint: Looking directly at motor face (shaft tip closer to you)");
            ImGui::BulletText("Normal (Inv = false): Counter-Clockwise (CCW) is positive");
            ImGui::BulletText("Inverted (Inv = true): Clockwise (CW) is positive");
            ImGui::Spacing();
            ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.2f, 1.0f), "REV (NEO, NEO Vortex, SPARK MAX, SPARK Flex):");
            ImGui::BulletText("Viewpoint: Looking from rear of motor (shaft tip farthest from you)");
            ImGui::BulletText("Normal (Inv = false): CCW from rear (= CW looking at shaft face)");
            ImGui::BulletText("Inverted (Inv = true): CW from rear (= CCW looking at shaft face)");
            ImGui::Separator();
            ImGui::TextDisabled("Note: CTRE and REV define positive shaft rotation opposite to each other when viewing the shaft face.");
            ImGui::EndTooltip();
        }
    }

    /// Computes CAD rest world positions (NWU) for each link from the manifest joint tree.
    inline std::unordered_map<std::string, glm::dvec3> ComputeManifestLinkWorldPositionsNWU(const Robot::Schema::RobotManifest& manifest)
    {
        std::unordered_map<std::string, glm::dvec3> linkPos;
        std::string rootLink = "base_link";
        for (const auto& l : manifest.links)
        {
            if (l.isRoot)
            {
                rootLink = l.name;
                break;
            }
        }
        linkPos[rootLink] = glm::dvec3(0.0);

        bool expanded = true;
        while (expanded)
        {
            expanded = false;
            for (const auto& j : manifest.joints)
            {
                auto pIt = linkPos.find(j.parentLink);
                if (pIt != linkPos.end() && linkPos.find(j.childLink) == linkPos.end())
                {
                    linkPos[j.childLink] = pIt->second + j.originM;
                    expanded = true;
                }
            }
        }
        for (const auto& l : manifest.links)
        {
            if (linkPos.find(l.name) == linkPos.end())
            {
                linkPos[l.name] = glm::dvec3(0.0);
            }
        }
        return linkPos;
    }

    /**
     * @brief Renders an interactive editor for joint physical hardstops/limits, parenting, and anchor origin overrides.
     */
    inline bool RenderJointLimitEditor(ConfiguratorState& state, const std::string& jointName, const char* idPrefix = "")
    {
        if (jointName.empty())
        {
            ImGui::TextDisabled("No target joint specified.");
            return false;
        }

        const auto* joint = state.manifest.FindJoint(jointName);
        bool isPrismatic = (joint && joint->type == "prismatic");
        const char* defaultUnit = isPrismatic ? "m" : "rad";

        Robot::Schema::JointLimitOverride eff = state.sidecar.GetEffectiveLimits(jointName, state.manifest);
        Robot::Schema::JointLimitOverride* existingOverride = state.sidecar.FindJointOverride(jointName);
        bool hasLimitsOverride = (existingOverride && existingOverride->hasLimitOverride);

        bool modified = false;

        auto pruneEmptyOverride = [&]()
        {
            auto it = state.sidecar.jointOverrides.find(jointName);
            if (it != state.sidecar.jointOverrides.end())
            {
                const auto& ov = it->second;
                if (!ov.hasLimitOverride && ov.parentLink.empty() && !ov.hasOriginOverride)
                {
                    state.sidecar.jointOverrides.erase(it);
                }
            }
        };

        auto commitLimitsOverride = [&](auto&& mutator)
        {
            auto& ov = state.sidecar.jointOverrides[jointName];
            const std::string savedParent = ov.parentLink;
            const bool savedHasOrigin = ov.hasOriginOverride;
            const glm::dvec3 savedOrigin = ov.originM;

            ov = eff;
            ov.hasLimitOverride = true;
            ov.parentLink = savedParent;
            ov.hasOriginOverride = savedHasOrigin;
            ov.originM = savedOrigin;
            mutator(ov);

            state.sidecarVersion++;
            state.RunLinter();
            modified = true;
        };

        auto resetLimitsOnly = [&]()
        {
            if (auto* ov = state.sidecar.FindJointOverride(jointName))
            {
                ov->hasLimitOverride = false;
                pruneEmptyOverride();
                state.sidecarVersion++;
                state.RunLinter();
                eff = state.sidecar.GetEffectiveLimits(jointName, state.manifest);
                existingOverride = state.sidecar.FindJointOverride(jointName);
                hasLimitsOverride = false;
                modified = true;
            }
        };

        ImGui::PushID(idPrefix);
        ImGui::PushID(jointName.c_str());

        ImGui::BeginGroup();

        // Joint Parent Link & Anchor Origin Override (keeps manifest.json completely untouched)
        if (joint)
        {
            static bool preserveWorldPivot = true;
            const std::string currentParentOverride = existingOverride ? existingOverride->parentLink : std::string{};
            const std::string activeParent = !currentParentOverride.empty() ? currentParentOverride : joint->parentLink;
            const bool hasOriginOv = (existingOverride && existingOverride->hasOriginOverride);
            const glm::dvec3 activeOriginNWU = hasOriginOv ? existingOverride->originM : joint->originM;

            ImGui::TextColored(ImVec4(0.4f, 0.85f, 1.0f, 1.0f), "Joint Parent & Anchor Override (Sidecar):");
            if (!currentParentOverride.empty() || hasOriginOv)
            {
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "[Override Active]");
            }

            auto computeOriginInParentFrame = [&](const std::string& targetParentLink) -> glm::dvec3
            {
                auto linkPos = ComputeManifestLinkWorldPositionsNWU(state.manifest);
                glm::dvec3 cadParentPos = linkPos.count(joint->parentLink) ? linkPos[joint->parentLink] : glm::dvec3(0.0);
                glm::dvec3 targetParentPos = linkPos.count(targetParentLink) ? linkPos[targetParentLink] : glm::dvec3(0.0);
                glm::dvec3 cadWorldPivot = cadParentPos + joint->originM;
                return cadWorldPivot - targetParentPos;
            };

            const std::string parentPreview = currentParentOverride.empty()
                ? ("<CAD Default: " + joint->parentLink + ">")
                : (currentParentOverride + " [Override]");
            ImGui::SetNextItemWidth(240.0f);
            if (ImGui::BeginCombo("Parent Link##JointParentCombo", parentPreview.c_str()))
            {
                const std::string cadLabel = "<CAD Default: " + joint->parentLink + ">";
                if (ImGui::Selectable(cadLabel.c_str(), currentParentOverride.empty()))
                {
                    auto& ov = state.sidecar.jointOverrides[jointName];
                    if (auto* prev = state.sidecar.FindJointOverride(jointName); !prev || !prev->hasLimitOverride)
                    {
                        ov = eff;
                        ov.hasLimitOverride = (existingOverride && existingOverride->hasLimitOverride);
                    }
                    ov.parentLink.clear();
                    if (preserveWorldPivot)
                    {
                        ov.hasOriginOverride = false;
                        ov.originM = glm::dvec3(0.0);
                    }
                    pruneEmptyOverride();
                    state.sidecarVersion++;
                    state.RunLinter();
                    modified = true;
                }
                for (const auto& link : state.manifest.links)
                {
                    if (link.name == joint->childLink) continue;
                    bool selected = (currentParentOverride == link.name);
                    if (ImGui::Selectable(link.name.c_str(), selected))
                    {
                        auto& ov = state.sidecar.jointOverrides[jointName];
                        if (!existingOverride || !existingOverride->hasLimitOverride)
                        {
                            ov = eff;
                            ov.hasLimitOverride = (existingOverride && existingOverride->hasLimitOverride);
                        }
                        ov.parentLink = (link.name == joint->parentLink) ? std::string{} : link.name;
                        if (preserveWorldPivot)
                        {
                            if (!ov.parentLink.empty())
                            {
                                ov.hasOriginOverride = true;
                                ov.originM = computeOriginInParentFrame(ov.parentLink);
                            }
                            else
                            {
                                ov.hasOriginOverride = false;
                                ov.originM = glm::dvec3(0.0);
                            }
                        }
                        pruneEmptyOverride();
                        state.sidecarVersion++;
                        state.RunLinter();
                        modified = true;
                    }
                }
                ImGui::EndCombo();
            }

            ImGui::Checkbox("Preserve CAD World Pivot when changing Parent##PreservePivot", &preserveWorldPivot);

            float origArr[3] = {
                static_cast<float>(activeOriginNWU.x),
                static_cast<float>(activeOriginNWU.y),
                static_cast<float>(activeOriginNWU.z)
            };
            ImGui::SetNextItemWidth(240.0f);
            if (ImGui::InputFloat3("Anchor Origin NWU (m)##JointOriginInput", origArr, "%.5f"))
            {
                auto& ov = state.sidecar.jointOverrides[jointName];
                if (!existingOverride || !existingOverride->hasLimitOverride)
                {
                    ov = eff;
                    ov.hasLimitOverride = (existingOverride && existingOverride->hasLimitOverride);
                }
                ov.hasOriginOverride = true;
                ov.originM = glm::dvec3(origArr[0], origArr[1], origArr[2]);
                state.sidecarVersion++;
                state.RunLinter();
                modified = true;
            }
            if (ImGui::SmallButton("Recompute Origin to Keep CAD World Pivot##RecomputePivotBtn"))
            {
                auto& ov = state.sidecar.jointOverrides[jointName];
                if (!existingOverride || !existingOverride->hasLimitOverride)
                {
                    ov = eff;
                    ov.hasLimitOverride = (existingOverride && existingOverride->hasLimitOverride);
                }
                ov.hasOriginOverride = true;
                ov.originM = computeOriginInParentFrame(activeParent);
                state.sidecarVersion++;
                state.RunLinter();
                modified = true;
            }
            if (!currentParentOverride.empty() || hasOriginOv)
            {
                ImGui::SameLine();
                if (ImGui::SmallButton("Reset Parent/Origin##ResetParentBtn"))
                {
                    if (auto* ov = state.sidecar.FindJointOverride(jointName))
                    {
                        ov->parentLink.clear();
                        ov->hasOriginOverride = false;
                        ov->originM = glm::dvec3(0.0);
                        pruneEmptyOverride();
                        state.sidecarVersion++;
                        state.RunLinter();
                        modified = true;
                    }
                }
            }
            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();
        }

        // Header line: Title, Status Badge, and Revert Button
        ImGui::TextColored(ImVec4(0.4f, 0.85f, 1.0f, 1.0f), "Joint Hardstop Limits & Motion Range:");
        ImGui::SameLine();
        if (hasLimitsOverride)
        {
            ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "[Override Active]");
            ImGui::SameLine();
            if (ImGui::SmallButton("Reset to CAD##HeaderReset"))
            {
                resetLimitsOnly();
            }
            if (ImGui::IsItemHovered())
            {
                ImGui::SetTooltip("Reset hardstops to the exact values found in CAD.");
            }
        }
        else
        {
            ImGui::TextDisabled(eff.hasLimits ? "[CAD Defaults]" : "[CAD Unbounded]");
        }

        // Checkbox: Enable Limits
        bool limitsEnabled = eff.hasLimits;
        if (ImGui::Checkbox("Enable Hardstops##LimitsEnabled", &limitsEnabled))
        {
            commitLimitsOverride([&](Robot::Schema::JointLimitOverride& ov)
            {
                ov.hasLimits = limitsEnabled;
                if (ov.unit.empty()) ov.unit = defaultUnit;
                if (limitsEnabled && std::abs(ov.lower - ov.upper) < 1e-6)
                {
                    if (isPrismatic)
                    {
                        ov.lower = 0.0;
                        ov.upper = 1.0;
                    }
                    else
                    {
                        ov.lower = -3.14159;
                        ov.upper = 3.14159;
                    }
                }
            });
        }

        if (limitsEnabled)
        {
            float lowerVal = static_cast<float>(eff.lower);
            float upperVal = static_cast<float>(eff.upper);

            if (isPrismatic)
            {
                // Linear elevator / slider
                float sMin = std::min(-2.0f, std::min(lowerVal, upperVal) - 0.5f);
                float sMax = std::max(5.0f, std::max(lowerVal, upperVal) + 0.5f);

                if (SliderWithDirectInput("Lower Limit (m)##LowerLim", &lowerVal, sMin, sMax, "%.3f m", 90.0f))
                {
                    commitLimitsOverride([&](Robot::Schema::JointLimitOverride& ov)
                    {
                        ov.hasLimits = true;
                        ov.lower = lowerVal;
                        ov.unit = "m";
                    });
                }
                ImGui::SameLine();
                ImGui::TextDisabled("(%.2f in)", lowerVal / 0.0254f);

                if (SliderWithDirectInput("Upper Limit (m)##UpperLim", &upperVal, sMin, sMax, "%.3f m", 90.0f))
                {
                    commitLimitsOverride([&](Robot::Schema::JointLimitOverride& ov)
                    {
                        ov.hasLimits = true;
                        ov.upper = upperVal;
                        ov.unit = "m";
                    });
                }
                ImGui::SameLine();
                ImGui::TextDisabled("(%.2f in)", upperVal / 0.0254f);
            }
            else
            {
                // Angular revolute / continuous joint
                constexpr float kRadToDeg = 180.0f / 3.14159265358979323846f;
                float sMin = std::min(-6.283f, std::min(lowerVal, upperVal) - 1.0f);
                float sMax = std::max(6.283f, std::max(lowerVal, upperVal) + 1.0f);

                if (SliderWithDirectInput("Lower Limit (rad)##LowerLim", &lowerVal, sMin, sMax, "%.3f rad", 90.0f))
                {
                    commitLimitsOverride([&](Robot::Schema::JointLimitOverride& ov)
                    {
                        ov.hasLimits = true;
                        ov.lower = lowerVal;
                        ov.unit = "rad";
                    });
                }
                ImGui::SameLine();
                ImGui::TextDisabled("(%.1f deg)", lowerVal * kRadToDeg);

                if (SliderWithDirectInput("Upper Limit (rad)##UpperLim", &upperVal, sMin, sMax, "%.3f rad", 90.0f))
                {
                    commitLimitsOverride([&](Robot::Schema::JointLimitOverride& ov)
                    {
                        ov.hasLimits = true;
                        ov.upper = upperVal;
                        ov.unit = "rad";
                    });
                }
                ImGui::SameLine();
                ImGui::TextDisabled("(%.1f deg)", upperVal * kRadToDeg);
            }

            if (lowerVal > upperVal)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "Warning: Lower limit cannot exceed upper limit!");
            }

            // CAD Baseline Reference & Prominent Reset Button
            ImGui::Spacing();
            if (joint)
            {
                if (joint->limits.hasLimits)
                {
                    if (isPrismatic)
                    {
                        ImGui::TextColored(ImVec4(0.65f, 0.75f, 0.90f, 1.0f),
                            "CAD Value: [%.3f to %.3f] m (%.2f to %.2f in)",
                            joint->limits.lower, joint->limits.upper,
                            joint->limits.lower / 0.0254, joint->limits.upper / 0.0254);
                    }
                    else
                    {
                        constexpr double kR2D = 180.0 / 3.14159265358979323846;
                        ImGui::TextColored(ImVec4(0.65f, 0.75f, 0.90f, 1.0f),
                            "CAD Value: [%.3f to %.3f] rad (%.1f° to %.1f°)",
                            joint->limits.lower, joint->limits.upper,
                            joint->limits.lower * kR2D, joint->limits.upper * kR2D);
                    }
                }
                else
                {
                    ImGui::TextColored(ImVec4(0.65f, 0.75f, 0.90f, 1.0f),
                        "CAD Value: Continuous / Unbounded (no physical stops in CAD)");
                }

                if (hasLimitsOverride)
                {
                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.45f, 0.75f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.28f, 0.55f, 0.88f, 1.0f));
                    if (ImGui::Button("Reset to CAD Values##ResetLimitsBtn", ImVec2(180.0f, 24.0f)))
                    {
                        resetLimitsOnly();
                    }
                    ImGui::PopStyleColor(2);
                    if (ImGui::IsItemHovered())
                    {
                        ImGui::SetTooltip("Discards custom sidecar overrides and restores the exact joint limits imported from the CAD model.");
                    }
                }
                else
                {
                    ImGui::BeginDisabled();
                    ImGui::Button("Matches CAD Values##ResetLimitsBtnDisabled", ImVec2(180.0f, 24.0f));
                    ImGui::EndDisabled();
                    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                    {
                        ImGui::SetTooltip("Current hardstop limits already match the values defined in the CAD model.");
                    }
                }
            }
            ImGui::Spacing();

            // Compliance Spring (Collapsible)
            if (ImGui::TreeNode("Compliance Spring Hardstop##SpringOpts"))
            {
                ImGui::TextDisabled("Physics limit stop compliance (Jolt physics):");
                float freqVal = static_cast<float>(eff.springFrequencyHz);
                if (SliderWithDirectInput("Spring Freq (Hz)##SpringFreq", &freqVal, 0.0f, 100.0f, "%.1f Hz", 90.0f))
                {
                    commitLimitsOverride([&](Robot::Schema::JointLimitOverride& ov)
                    {
                        ov.springFrequencyHz = freqVal;
                    });
                }

                float dampVal = static_cast<float>(eff.springDampingRatio);
                if (SliderWithDirectInput("Damping Ratio##SpringDamp", &dampVal, 0.0f, 5.0f, "%.2f", 90.0f))
                {
                    commitLimitsOverride([&](Robot::Schema::JointLimitOverride& ov)
                    {
                        ov.springDampingRatio = dampVal;
                    });
                }
                ImGui::TreePop();
            }
        }
        else
        {
            ImGui::TextDisabled("  Joint is continuous / unbounded (no physical hardstops).");
            if (joint && joint->limits.hasLimits)
            {
                ImGui::SameLine();
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.45f, 0.75f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.28f, 0.55f, 0.88f, 1.0f));
                if (ImGui::Button("Reset to CAD Limits##ResetUnboundedToCAD"))
                {
                    resetLimitsOnly();
                }
                ImGui::PopStyleColor(2);
                if (ImGui::IsItemHovered())
                {
                    ImGui::SetTooltip("Restores the original physical hardstops configured in the CAD model.");
                }
            }
            else if (hasLimitsOverride)
            {
                ImGui::SameLine();
                if (ImGui::Button("Reset to CAD Values##ResetUnboundedOverride"))
                {
                    resetLimitsOnly();
                }
            }
        }

        ImGui::EndGroup();

        ImGui::PopID();
        ImGui::PopID();

        return modified;
    }

    /**
     * @brief Conditionally places next item on same line if there is enough remaining width,
     *        otherwise wraps around naturally to the next line.
     * @param neededWidth Estimated width required for next item in pixels.
     * @param spacing Horizontal spacing in pixels (-1 for default style spacing).
     */
    inline void AutoWrapSameLine(float neededWidth, float spacing = -1.0f)
    {
        float avail = ImGui::GetContentRegionAvail().x;
        float effectiveSpacing = (spacing >= 0.0f) ? spacing : ImGui::GetStyle().ItemSpacing.x;
        if (avail >= neededWidth + effectiveSpacing)
        {
            ImGui::SameLine(0.0f, spacing);
        }
    }

    /**
     * @brief Begins a labeled option row, keeping option 1 on the same line if space permits,
     *        or dropping to the next line if space is constrained.
     */
    inline void BeginOptionRow(const char* labelText, float firstItemWidth = 180.0f)
    {
        float avail = ImGui::GetContentRegionAvail().x;
        float labelW = ImGui::CalcTextSize(labelText).x;
        float needed = labelW + ImGui::GetStyle().ItemSpacing.x + firstItemWidth;
        ImGui::Text("%s", labelText);
        if (avail >= needed)
        {
            ImGui::SameLine(0.0f, 8.0f);
        }
    }

    /**
     * @brief Interactive draggable panel splitter separator.
     *        Allows user to drag panels in/out to resize them.
     *        Double-clicking resets the panel dimension to its default position.
     * @param id Unique ImGui string identifier.
     * @param vertical True for vertical splitter (resizing left/right width), False for horizontal splitter (resizing top/bottom height).
     * @param thickness Thickness of splitter bar in pixels (e.g. 5.0f - 6.0f).
     * @param size Pointer to the dimension value being resized.
     * @param minSize Minimum clamped size.
     * @param maxSize Maximum clamped size.
     * @param defaultSize Default position to restore when double-clicked.
     * @param invertDelta True if dragging right/down decreases the size (e.g. right-anchored inspector or bottom-anchored linter).
     * @param length Optional explicit length/height for the splitter (uses GetContentRegionAvail if 0.0f).
     * @return True if size was modified this frame.
     */
    inline bool Splitter(const char* id, bool vertical, float thickness, float* size,
        float minSize, float maxSize, float defaultSize, bool invertDelta = false, float length = 0.0f)
    {
        if (!size) return false;

        ImGuiIO& io = ImGui::GetIO();
        ImDrawList* drawList = ImGui::GetWindowDrawList();

        float availLen = (length > 0.0f) ? length :
            (vertical ? ImGui::GetContentRegionAvail().y : ImGui::GetContentRegionAvail().x);

        ImVec2 sizeVec = vertical ?
            ImVec2(thickness, availLen) :
            ImVec2(availLen, thickness);

        ImGui::InvisibleButton(id, sizeVec);
        bool isHovered = ImGui::IsItemHovered();
        bool isActive = ImGui::IsItemActive();

        if (isHovered || isActive)
        {
            ImGui::SetMouseCursor(vertical ? ImGuiMouseCursor_ResizeEW : ImGuiMouseCursor_ResizeNS);
        }

        bool modified = false;

        // Double-click resets to default position
        if (isHovered && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
        {
            *size = defaultSize;
            modified = true;
        }
        else if (isActive)
        {
            float mouseDelta = vertical ? io.MouseDelta.x : io.MouseDelta.y;
            if (invertDelta) mouseDelta = -mouseDelta;

            if (mouseDelta != 0.0f)
            {
                float newSize = std::clamp(*size + mouseDelta, minSize, maxSize);
                if (newSize != *size)
                {
                    *size = newSize;
                    modified = true;
                }
            }
        }

        // Visual rendering
        ImVec2 pMin = ImGui::GetItemRectMin();
        ImVec2 pMax = ImGui::GetItemRectMax();

        ImU32 col = isActive ? IM_COL32(80, 160, 255, 255) :
            (isHovered ? IM_COL32(65, 130, 220, 220) : IM_COL32(40, 44, 52, 255));
        drawList->AddRectFilled(pMin, pMax, col);

        // Center grip dots
        if (vertical)
        {
            float midY = (pMin.y + pMax.y) * 0.5f;
            float midX = (pMin.x + pMax.x) * 0.5f;
            ImU32 dotCol = isActive ? IM_COL32(255, 255, 255, 240) : (isHovered ? IM_COL32(200, 220, 255, 200) : IM_COL32(90, 95, 110, 180));
            drawList->AddCircleFilled(ImVec2(midX, midY - 10.0f), 1.5f, dotCol);
            drawList->AddCircleFilled(ImVec2(midX, midY),         1.5f, dotCol);
            drawList->AddCircleFilled(ImVec2(midX, midY + 10.0f), 1.5f, dotCol);
        }
        else
        {
            float midX = (pMin.x + pMax.x) * 0.5f;
            float midY = (pMin.y + pMax.y) * 0.5f;
            ImU32 dotCol = isActive ? IM_COL32(255, 255, 255, 240) : (isHovered ? IM_COL32(200, 220, 255, 200) : IM_COL32(90, 95, 110, 180));
            drawList->AddCircleFilled(ImVec2(midX - 10.0f, midY), 1.5f, dotCol);
            drawList->AddCircleFilled(ImVec2(midX,         midY), 1.5f, dotCol);
            drawList->AddCircleFilled(ImVec2(midX + 10.0f, midY), 1.5f, dotCol);
        }

        if (isHovered)
        {
            ImGui::SetTooltip("Drag to resize. Double-click to reset default (%.0f px).", defaultSize);
        }

        return modified;
    }
}
