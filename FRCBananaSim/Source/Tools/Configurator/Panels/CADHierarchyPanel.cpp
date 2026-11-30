/**
 * @file CADHierarchyPanel.cpp
 * @brief Implementation of the CAD hierarchy tree view panel.
 */

#include "Tools/Configurator/Panels/CADHierarchyPanel.h"
#include "Tools/Configurator/ConfiguratorState.h"

#include <imgui/imgui.h>
#include <string>
#include <algorithm>

namespace FRCBananaSim::Tools::Configurator
{
    void CADHierarchyPanel::Render(ConfiguratorState& state)
    {
        ImGui::TextDisabled("CAD HIERARCHY");
        ImGui::Separator();

        // 1. Search Filter
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::InputTextWithHint("##HierarchySearch", "Search links/joints...", searchBuffer, sizeof(searchBuffer));
        std::string filter(searchBuffer);
        std::transform(filter.begin(), filter.end(), filter.begin(),
            [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

        if (ImGui::Button("Auto-Generate Starter Sidecar", ImVec2(-1.0f, 26.0f)))
        {
            state.AutoGenerateStarterSidecar();
        }

        ImGui::Spacing();

        if (!state.isCadLoaded)
        {
            ImGui::TextWrapped("No CAD manifest loaded.\nUse 'Open Folder' in the toolbar or load Reference2026 to view links and joints.");
            return;
        }

        // 2. Electromechanical Subsystems Section
        if (ImGui::CollapsingHeader("Subsystems & Calibrations", ImGuiTreeNodeFlags_DefaultOpen))
        {
            bool isSwerveSelected = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::SwerveDrivetrain);
            if (ImGui::Selectable("Swerve Drivetrain (4 Modules)", isSwerveSelected))
            {
                state.activeInspectorTab = ConfiguratorState::ActiveInspectorTab::SwerveDrivetrain;
                state.selectedLink.clear();
                state.selectedJoint.clear();
            }

            bool isMechSelected = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Mechanisms);
            std::string mechLabel = "Mechanisms (" + std::to_string(state.sidecar.mechanisms.size()) + " Defined)";
            if (ImGui::Selectable(mechLabel.c_str(), isMechSelected))
            {
                state.activeInspectorTab = ConfiguratorState::ActiveInspectorTab::Mechanisms;
                state.selectedLink.clear();
                state.selectedJoint.clear();
            }

            bool isCouplingSelected = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Couplings);
            std::string coupLabel = "Couplings & Linkages (" + std::to_string(state.sidecar.couplings.size()) + " Defined)";
            if (ImGui::Selectable(coupLabel.c_str(), isCouplingSelected))
            {
                state.activeInspectorTab = ConfiguratorState::ActiveInspectorTab::Couplings;
                state.selectedLink.clear();
                state.selectedJoint.clear();
            }

            bool isSensorSelected = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Sensors);
            std::string sensorLabel = "Sensor Suite (" + std::to_string(state.sidecar.sensors.size()) + " Defined)";
            if (ImGui::Selectable(sensorLabel.c_str(), isSensorSelected))
            {
                state.activeInspectorTab = ConfiguratorState::ActiveInspectorTab::Sensors;
                state.selectedLink.clear();
                state.selectedJoint.clear();
            }

            bool isMassSelected = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::MassReconciliation);
            if (ImGui::Selectable("Mass Reconciliation (Bench Scale)", isMassSelected))
            {
                state.activeInspectorTab = ConfiguratorState::ActiveInspectorTab::MassReconciliation;
                state.selectedLink.clear();
                state.selectedJoint.clear();
            }

            bool isBumperSelected = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Bumpers);
            std::string bumperLabel = state.sidecar.bumpers.enabled ?
                ("Bumpers (" + state.sidecar.bumpers.shape + ", " + state.sidecar.bumpers.color + ")") :
                "Bumpers (Disabled)";
            if (ImGui::Selectable(bumperLabel.c_str(), isBumperSelected))
            {
                state.activeInspectorTab = ConfiguratorState::ActiveInspectorTab::Bumpers;
                state.selectedLink.clear();
                state.selectedJoint.clear();
            }
        }

        // 3. Links Section
        if (ImGui::CollapsingHeader("Links & Bodies", ImGuiTreeNodeFlags_DefaultOpen))
        {
            for (const auto& link : state.manifest.links)
            {
                std::string lNameLower = link.name;
                std::transform(lNameLower.begin(), lNameLower.end(), lNameLower.begin(),
                    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

                if (!filter.empty() && lNameLower.find(filter) == std::string::npos)
                {
                    continue;
                }

                ImGui::BeginGroup();

                bool isSelected = (state.selectedLink == link.name &&
                    state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::CADSelection);
                bool isHovered = (state.hoveredLink == link.name);
                std::string label = link.name;
                if (link.isRoot)
                {
                    label += " [ROOT]";
                }

                bool stylePushed = false;
                if (isHovered && !isSelected)
                {
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.92f, 0.15f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4(0.6f, 0.55f, 0.1f, 0.85f));
                    stylePushed = true;
                }

                if (ImGui::Selectable(label.c_str(), isSelected))
                {
                    state.selectedLink = link.name;
                    state.selectedJoint.clear();
                    state.activeInspectorTab = ConfiguratorState::ActiveInspectorTab::CADSelection;
                }
                bool isItemHovered = ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem | ImGuiHoveredFlags_NoNavOverride);
                bool isNavigatedByKey = (ImGui::IsKeyPressed(ImGuiKey_UpArrow) || ImGui::IsKeyPressed(ImGuiKey_DownArrow)) && ImGui::IsItemFocused();
                if (isItemHovered || isNavigatedByKey)
                {
                    state.SetHoveredLink(link.name);
                }
                if (stylePushed)
                {
                    ImGui::PopStyleColor(2);
                }

                ImGui::Indent(14.0f);
                size_t extraCount = 0;
                for (const auto& co : state.sidecar.collisionOverrides)
                {
                    if (co.link == link.name) { extraCount = co.extra.size(); break; }
                }
                if (extraCount > 0)
                {
                    ImGui::TextColored(ImVec4(0.3f, 0.9f, 0.6f, 1.0f), "Mass: %.2f kg | Colliders: %zu (+%zu custom)",
                        link.massKg, link.colliders.size(), extraCount);
                }
                else
                {
                    ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1.0f), "Mass: %.2f kg | Colliders: %zu",
                        link.massKg, link.colliders.size());
                }
                ImGui::Unindent(14.0f);

                ImGui::EndGroup();
            }
        }

        // 3. Kinematic Joints Section
        if (ImGui::CollapsingHeader("Kinematic Joints", ImGuiTreeNodeFlags_DefaultOpen))
        {
            for (const auto& joint : state.manifest.joints)
            {
                std::string jNameLower = joint.name;
                std::transform(jNameLower.begin(), jNameLower.end(), jNameLower.begin(),
                    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

                if (!filter.empty() && jNameLower.find(filter) == std::string::npos)
                {
                    continue;
                }

                ImGui::BeginGroup();

                bool isSelected = (state.selectedJoint == joint.name &&
                    state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::CADSelection);
                bool isHovered = (state.hoveredJoint == joint.name);
                std::string label = joint.name + " (" + joint.type + ")";

                bool jointStylePushed = false;
                if (isHovered && !isSelected)
                {
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.92f, 0.15f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4(0.6f, 0.55f, 0.1f, 0.85f));
                    jointStylePushed = true;
                }

                if (ImGui::Selectable(label.c_str(), isSelected))
                {
                    state.selectedJoint = joint.name;
                    state.selectedLink.clear();
                    state.activeInspectorTab = ConfiguratorState::ActiveInspectorTab::CADSelection;
                }
                bool isItemHovered = ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem | ImGuiHoveredFlags_NoNavOverride);
                bool isNavigatedByKey = (ImGui::IsKeyPressed(ImGuiKey_UpArrow) || ImGui::IsKeyPressed(ImGuiKey_DownArrow)) && ImGui::IsItemFocused();
                if (isItemHovered || isNavigatedByKey)
                {
                    state.SetHoveredJoint(joint.name);
                }
                if (jointStylePushed)
                {
                    ImGui::PopStyleColor(2);
                }

                ImGui::Indent(14.0f);
                ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f), "%s -> %s",
                    joint.parentLink.c_str(), joint.childLink.c_str());
                auto effLimits = state.sidecar.GetEffectiveLimits(joint.name, state.manifest);
                bool isOverridden = (state.sidecar.FindJointOverride(joint.name) != nullptr);

                if (effLimits.hasLimits)
                {
                    if (isOverridden)
                    {
                        ImGui::TextColored(ImVec4(0.3f, 0.85f, 1.0f, 1.0f), "[%.2f, %.2f] %s [Override]",
                            effLimits.lower, effLimits.upper, effLimits.unit.c_str());
                    }
                    else
                    {
                        ImGui::TextColored(ImVec4(0.5f, 0.8f, 0.5f, 1.0f), "[%.2f, %.2f] %s",
                            effLimits.lower, effLimits.upper, effLimits.unit.c_str());
                    }
                }
                else
                {
                    if (isOverridden)
                    {
                        ImGui::TextColored(ImVec4(0.3f, 0.85f, 1.0f, 1.0f), "[Continuous / Unbounded] [Override]");
                    }
                    else
                    {
                        ImGui::TextColored(ImVec4(0.8f, 0.8f, 0.4f, 1.0f), "[Continuous / Unbounded]");
                    }
                }
                ImGui::Unindent(14.0f);

                ImGui::EndGroup();
            }
        }
    }
}
