/**
 * @file DirectInputWidgets.h
 * @brief Shared slider widget with right-click / double-click / Ctrl+Click
 *        direct value entry and unit-expression parsing. Used by the
 *        SidecarConfigurator and MechanismBench so every numeric slider in
 *        both tools accepts typed values the same way.
 */

#pragma once

#include "Core/Units/Units.h"
#include <imgui/imgui.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <unordered_map>

namespace FRCBananaSim::Tools::Widgets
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
        const char* format = "%.2f", float sliderWidth = 95.0f, float unusedInputWidth = 0.0f,
        bool showLabel = true, float typedVMin = 0.0f, float typedVMax = 0.0f)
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
                    // Typed entry may exceed the slider range when the
                    // caller gives a wider typed range (e.g. mount travel
                    // across a whole field, typed further by hand).
                    const float lo = (typedVMin < typedVMax) ? typedVMin : vMin;
                    const float hi = (typedVMin < typedVMax) ? typedVMax : vMax;
                    if (lo < hi)
                    {
                        parsedVal = std::clamp(parsedVal, lo, hi);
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
        if (showLabel) ImGui::SameLine(0.0f, 8.0f);
        if (showLabel)
        {
            const char* hashPos = std::strstr(label, "##");
            if (hashPos)
            {
                ImGui::TextUnformatted(label, hashPos);
            }
            else
            {
                ImGui::TextUnformatted(label);
            }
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
     * @brief Three compact direct-input sliders in a row for an XYZ-style
     *        value, with the label after them. Each component supports the
     *        same right-click typed entry as SliderWithDirectInput.
     */
    inline bool SliderFloat3WithDirectInput(const char* label, float* vals, float vMin, float vMax,
        const char* format = "%.3f", float componentWidth = 72.0f,
        const float* compMins = nullptr, const float* compMaxs = nullptr,
        float typedVMin = 0.0f, float typedVMax = 0.0f)
    {
        bool changed = false;
        ImGui::PushID(label);
        for (int i = 0; i < 3; ++i)
        {
            if (i > 0) ImGui::SameLine(0.0f, 4.0f);
            char compLabel[160];
            snprintf(compLabel, sizeof(compLabel), "%s##comp%d", label, i);
            // Full label (with unit) feeds typed-entry conversion; visible
            // text is drawn once after the three components.
            changed |= SliderWithDirectInput(compLabel, &vals[i],
                compMins ? compMins[i] : vMin, compMaxs ? compMaxs[i] : vMax,
                format, componentWidth, 0.0f, false, typedVMin, typedVMax);
        }
        ImGui::SameLine(0.0f, 8.0f);
        const char* hashPos = std::strstr(label, "##");
        if (hashPos) ImGui::TextUnformatted(label, hashPos);
        else ImGui::TextUnformatted(label);
        ImGui::PopID();
        return changed;
    }

    /**
     * @brief Integer slider with the same direct typed entry.
     */
    inline bool SliderIntWithDirectInput(const char* label, int* val, int vMin, int vMax,
        float sliderWidth = 95.0f)
    {
        float f = static_cast<float>(*val);
        if (SliderWithDirectInput(label, &f, static_cast<float>(vMin), static_cast<float>(vMax), "%.0f", sliderWidth))
        {
            *val = static_cast<int>(std::lround(f));
            return true;
        }
        return false;
    }
}
