/**
 * @file InspectorPanel.cpp
 * @brief Implementation of the property inspector panel with subsystem tabs.
 */

#include "Tools/Configurator/Panels/InspectorPanel.h"
#include "Tools/Configurator/Panels/SwervePanel.h"
#include "Tools/Configurator/Panels/MechanismPanel.h"
#include "Tools/Configurator/Panels/CouplingsPanel.h"
#include "Tools/Configurator/Panels/SensorPanel.h"
#include "Tools/Configurator/Panels/MassReconciliationPanel.h"
#include "Tools/Configurator/Panels/BumperPanel.h"
#include "Tools/Configurator/Panels/NetPanel.h"
#include "Tools/Configurator/Panels/CameraPanel.h"
#include "Tools/Configurator/ConfiguratorState.h"
#include "Tools/Configurator/Panels/ConfiguratorWidgets.h"
#include "Actuation/BatteryModel.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Schema/RobotManifest.h"
#include <glm/gtc/quaternion.hpp>

#include <imgui/imgui.h>

namespace FRCBananaSim::Tools::Configurator
{
    using namespace FRCBananaSim::Robot::Schema;

    static glm::quat ComputeShortestRotation(const glm::vec3& vFrom, const glm::vec3& vTo)
    {
        float dot = glm::dot(vFrom, vTo);
        if (std::abs(dot - 1.0f) < 1e-4f) return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        if (std::abs(dot + 1.0f) < 1e-4f)
        {
            glm::vec3 ortho = (std::abs(vFrom.y) < 0.9f) ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
            return glm::angleAxis(glm::radians(180.0f), glm::normalize(glm::cross(vFrom, ortho)));
        }
        glm::vec3 rotAxis = glm::normalize(glm::cross(vFrom, vTo));
        float angle = std::acos(std::clamp(dot, -1.0f, 1.0f));
        return glm::angleAxis(angle, rotAxis);
    }

    static bool RenderColliderFlagsUI(const char* idPrefix, ColliderDefinition& col)
    {
        struct FlagDesc
        {
            const char* key;
            const char* label;
            const char* tooltip;
        };
        static constexpr FlagDesc kFlags[] = {
            { "ball_guide",     "Ball Guide",     "Guides and collides with game piece balls." },
            { "structure",      "Structure",      "Structural robot frame or body surface." },
            { "roller_housing", "Roller Housing", "Roller mount/shroud (ignores game piece balls)." },
            { "ignore_ball",    "Ignore Ball",    "Ignores game piece ball collisions." },
            { "bumper",         "Bumper",         "Robot bumper perimeter surface." },
            { "ignore_ground",  "Ignore Ground",  "Ignores the static floor/carpet plane while keeping field, ball, and dynamic collisions." },
            { "ignore_field",   "Ignore Field",   "Ignores static field walls and obstacles while keeping floor, ball, and dynamic collisions." }
        };

        bool modified = false;
        ImGui::TextDisabled("Collider Flags:");
        for (int i = 0; i < 7; ++i)
        {
            if (i % 2 == 1)
            {
                ImGui::SameLine(200.0f);
            }
            bool checked = col.HasRoleFlag(kFlags[i].key);
            std::string checkboxLabel = std::string(kFlags[i].label) + "##" + idPrefix + "_" + kFlags[i].key;
            if (ImGui::Checkbox(checkboxLabel.c_str(), &checked))
            {
                col.SetRoleFlag(kFlags[i].key, checked);
                modified = true;
            }
            if (ImGui::IsItemHovered())
            {
                ImGui::SetTooltip("%s", kFlags[i].tooltip);
            }
        }
        return modified;
    }

    InspectorPanel::InspectorPanel()
        : swervePanel(std::make_unique<SwervePanel>()),
          mechanismPanel(std::make_unique<MechanismPanel>()),
          couplingsPanel(std::make_unique<CouplingsPanel>()),
          sensorPanel(std::make_unique<SensorPanel>()),
          massReconciliationPanel(std::make_unique<MassReconciliationPanel>()),
          bumperPanel(std::make_unique<BumperPanel>()),
          netPanel(std::make_unique<NetPanel>()),
          cameraPanel(std::make_unique<CameraPanel>())
    {
    }

    InspectorPanel::~InspectorPanel() = default;

    void InspectorPanel::Render(ConfiguratorState& state)
    {
        ImGui::PushTextWrapPos(0.0f);

        ImGui::TextDisabled("SUBSYSTEM & PROPERTY INSPECTOR");
        ImGui::Separator();

        // 3-Line 3x3 Subsystem Navigation Grid
        float availW = ImGui::GetContentRegionAvail().x;
        float spacing = ImGui::GetStyle().ItemSpacing.x;
        float btnW3 = std::max(60.0f, (availW - 2.0f * spacing) / 3.0f);
        float btnH = 26.0f;

        auto renderNavButton = [&](const char* label, ConfiguratorState::ActiveInspectorTab tab, float width)
        {
            bool isActive = (state.activeInspectorTab == tab);
            if (isActive)
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18f, 0.44f, 0.75f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.22f, 0.52f, 0.88f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.15f, 0.38f, 0.65f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
            }
            else
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.18f, 0.22f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.25f, 0.28f, 0.34f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.18f, 0.44f, 0.75f, 0.6f));
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.75f, 0.78f, 0.82f, 1.0f));
            }

            if (ImGui::Button(label, ImVec2(width, btnH)))
            {
                state.activeInspectorTab = tab;
            }

            ImGui::PopStyleColor(4);
        };

        // Row 1: CAD Selection | Swerve Drive | Mechanisms
        renderNavButton("CAD Selection", ConfiguratorState::ActiveInspectorTab::CADSelection, btnW3);
        ImGui::SameLine();
        renderNavButton("Swerve Drive", ConfiguratorState::ActiveInspectorTab::SwerveDrivetrain, btnW3);
        ImGui::SameLine();
        renderNavButton("Mechanisms", ConfiguratorState::ActiveInspectorTab::Mechanisms, btnW3);

        // Row 2: Couplings | Sensors | Cameras & Vision
        renderNavButton("Couplings", ConfiguratorState::ActiveInspectorTab::Couplings, btnW3);
        ImGui::SameLine();
        renderNavButton("Sensors", ConfiguratorState::ActiveInspectorTab::Sensors, btnW3);
        ImGui::SameLine();
        renderNavButton("Cameras & Vision", ConfiguratorState::ActiveInspectorTab::Cameras, btnW3);

        // Row 3: Bumpers | Nets | Mass & Scale
        renderNavButton("Bumpers", ConfiguratorState::ActiveInspectorTab::Bumpers, btnW3);
        ImGui::SameLine();
        renderNavButton("Nets", ConfiguratorState::ActiveInspectorTab::Nets, btnW3);
        ImGui::SameLine();
        renderNavButton("Mass & Scale", ConfiguratorState::ActiveInspectorTab::MassReconciliation, btnW3);

        // Row 4: Electrical & Battery
        renderNavButton("Electrical / Battery", ConfiguratorState::ActiveInspectorTab::Electrical, availW);

        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Spacing();

        // Render Active Panel
        switch (state.activeInspectorTab)
        {
        case ConfiguratorState::ActiveInspectorTab::CADSelection:
            RenderCADSelection(state);
            break;
        case ConfiguratorState::ActiveInspectorTab::SwerveDrivetrain:
            swervePanel->Render(state);
            break;
        case ConfiguratorState::ActiveInspectorTab::Mechanisms:
            mechanismPanel->Render(state);
            break;
        case ConfiguratorState::ActiveInspectorTab::Bumpers:
            bumperPanel->Render(state);
            break;
        case ConfiguratorState::ActiveInspectorTab::Couplings:
            couplingsPanel->Render(state);
            break;
        case ConfiguratorState::ActiveInspectorTab::Sensors:
            sensorPanel->Render(state);
            break;
        case ConfiguratorState::ActiveInspectorTab::MassReconciliation:
            massReconciliationPanel->Render(state);
            break;
        case ConfiguratorState::ActiveInspectorTab::Nets:
            netPanel->Render(state);
            break;
        case ConfiguratorState::ActiveInspectorTab::Cameras:
            cameraPanel->Render(state);
            break;
        case ConfiguratorState::ActiveInspectorTab::Electrical:
            RenderElectrical(state);
            break;
        }

        ImGui::PopTextWrapPos();
    }

    void InspectorPanel::RenderCADSelection(ConfiguratorState& state)
    {
        if (!state.isCadLoaded)
        {
            ImGui::TextWrapped("No CAD manifest loaded. Select an item in the CAD hierarchy to inspect.");
            return;
        }

        // Quick Link Selector Dropdown
        std::vector<const char*> linkNames;
        int currentLinkIdx = -1;
        for (size_t i = 0; i < state.manifest.links.size(); ++i)
        {
            linkNames.push_back(state.manifest.links[i].name.c_str());
            if (state.manifest.links[i].name == state.selectedLink)
            {
                currentLinkIdx = static_cast<int>(i);
            }
        }
        if (!linkNames.empty())
        {
            ImGui::TextDisabled("TARGET CAD LINK FOR INSPECTION & COLLIDERS");
            if (ImGui::Combo("Select Link##InspectorLinkCombo", &currentLinkIdx, linkNames.data(), static_cast<int>(linkNames.size())))
            {
                if (currentLinkIdx >= 0 && currentLinkIdx < static_cast<int>(linkNames.size()))
                {
                    state.selectedLink = linkNames[currentLinkIdx];
                    state.selectedJoint.clear();
                }
            }
            ImGui::Separator();
        }

        // 1. Inspect Selected Link
        if (!state.selectedLink.empty())
        {
            auto* link = state.manifest.FindLink(state.selectedLink);
            if (link)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Link: %s", link->name.c_str());
                if (link->isRoot)
                {
                    ImGui::SameLine();
                    ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.4f, 1.0f), "[Root Link / Chassis]");
                }
                ImGui::Separator();

                ImGui::Text("Material:     %s", link->material.c_str());

                auto oIt = state.sidecar.massReconciliation.linkMassOverrides.find(link->name);
                if (state.sidecar.massReconciliation.enabled && oIt != state.sidecar.massReconciliation.linkMassOverrides.end() && oIt->second > 0.0)
                {
                    ImGui::Text("Mass (CAD):   %.3f kg", link->massKg);
                    ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.4f, 1.0f), "Mass (Active): %.3f kg [Individual Override]", oIt->second);
                }
                else if (state.sidecar.massReconciliation.enabled && state.sidecar.massReconciliation.linkMassMultiplier != 1.0)
                {
                    ImGui::Text("Mass (CAD):   %.3f kg", link->massKg);
                    ImGui::TextColored(ImVec4(0.4f, 0.8f, 1.0f, 1.0f), "Mass (Scaled): %.3f kg [x%.3f Multiplier]",
                        link->massKg * state.sidecar.massReconciliation.linkMassMultiplier,
                        state.sidecar.massReconciliation.linkMassMultiplier);
                }
                else
                {
                    ImGui::Text("Mass:         %.3f kg", link->massKg);
                }

                glm::vec3 comRobot = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(link->centerOfMassM));
                ImGui::Text("Center of Mass (+X Right, +Y Up, +Z Front):");
                ImGui::Text("  [X=%.3f, Y=%.3f, Z=%.3f] m",
                    comRobot.x, comRobot.y, comRobot.z);

                ImGui::Spacing();
                ImGui::Text("Rotational Inertia (kg*m^2):");
                ImGui::Text("  Ixx=%.4f  Iyy=%.4f  Izz=%.4f",
                    link->inertiaTensor.ixx, link->inertiaTensor.iyy, link->inertiaTensor.izz);
                ImGui::Text("  Ixy=%.4f  Ixz=%.4f  Iyz=%.4f",
                    link->inertiaTensor.ixy, link->inertiaTensor.ixz, link->inertiaTensor.iyz);

                ImGui::Spacing();
                ImGui::Text("Visual Mesh:   %s", link->visualMesh.empty() ? "(None)" : link->visualMesh.c_str());
                size_t activeCount = 0;
                for (const auto& rawCol : link->colliders)
                {
                    if (!state.IsCADColliderRemoved(link->name, rawCol.name)) activeCount++;
                }
                ImGui::Text("CAD Colliders: %zu active (%zu in CAD)", activeCount, link->colliders.size());

                if (state.IsLinkCADModified(link->name))
                {
                    ImGui::SameLine();
                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.7f, 0.45f, 0.1f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.85f, 0.55f, 0.15f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.6f, 0.35f, 0.08f, 1.0f));
                    if (ImGui::Button("Revert All Link CAD Colliders##RevLinkCAD"))
                    {
                        state.RevertLinkCADColliders(link->name);
                    }
                    ImGui::PopStyleColor(3);
                }

                for (size_t i = 0; i < link->colliders.size(); ++i)
                {
                    const auto& rawCol = link->colliders[i];
                    if (state.IsCADColliderRemoved(link->name, rawCol.name))
                    {
                        continue;
                    }

                    bool isColMod = state.IsCADColliderModified(link->name, rawCol.name);
                    const auto* modCol = state.sidecar.manifestOverrides.FindModifiedCollider(link->name, rawCol.name);
                    ColliderDefinition col = modCol ? *modCol : rawCol;
                    bool isDirty = false;

                    ImGui::PushID(static_cast<int>(5000 + i));

                    std::string headerLabel = "CAD Col " + std::to_string(i + 1) + ": " + col.name + " (" + col.type + ")";
                    if (isColMod)
                    {
                        headerLabel += " [MODIFIED]";
                    }

                    ImGui::BeginGroup();

                    bool isThisColSelected = (!state.selectedCollider.empty() && (state.selectedCollider == col.name || state.selectedCollider == rawCol.name));
                    bool isThisColHovered = (!state.hoveredCollider.empty() && (col.name == state.hoveredCollider || rawCol.name == state.hoveredCollider));
                    ImGuiTreeNodeFlags nodeFlags = ImGuiTreeNodeFlags_SpanAvailWidth;
                    if (isThisColSelected)
                    {
                        nodeFlags |= ImGuiTreeNodeFlags_Selected;
                    }

                    int stylePushed = 0;
                    if (isThisColHovered && !isThisColSelected)
                    {
                        ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4(0.6f, 0.55f, 0.1f, 0.85f));
                        ImGui::PushStyleColor(ImGuiCol_Header, ImVec4(0.45f, 0.40f, 0.08f, 0.70f));
                        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.92f, 0.15f, 1.0f));
                        stylePushed = 3;
                    }

                    bool cadNodeOpen = ImGui::TreeNodeEx((void*)(intptr_t)i, nodeFlags, "%s", headerLabel.c_str());
                    if (stylePushed > 0)
                    {
                        ImGui::PopStyleColor(stylePushed);
                    }

                    bool isHovered = ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem | ImGuiHoveredFlags_NoNavOverride);
                    bool isNavigatedByKey = (ImGui::IsKeyPressed(ImGuiKey_UpArrow) || ImGui::IsKeyPressed(ImGuiKey_DownArrow)) && ImGui::IsItemFocused();
                    if (isHovered || isNavigatedByKey)
                    {
                        state.SetHoveredCollider(col.name);
                    }

                    if (ImGui::IsItemClicked())
                    {
                        state.selectedCollider = col.name;
                        state.selectedLink = link->name;
                    }

                    if (cadNodeOpen)
                    {
                        // Parent Link
                        std::vector<std::string> linkNames;
                        int curLinkIdx = 0;
                        for (size_t lIdx = 0; lIdx < state.manifest.links.size(); ++lIdx)
                        {
                            linkNames.push_back(state.manifest.links[lIdx].name);
                            if (state.manifest.links[lIdx].name == link->name)
                            {
                                curLinkIdx = static_cast<int>(lIdx);
                            }
                        }
                        if (!linkNames.empty())
                        {
                            std::vector<const char*> linkPtrs;
                            for (const auto& ln : linkNames) linkPtrs.push_back(ln.c_str());
                            int chosenLinkIdx = curLinkIdx;
                            if (ImGui::Combo("Parent Link##CADColParentLink", &chosenLinkIdx, linkPtrs.data(), static_cast<int>(linkPtrs.size())))
                            {
                                if (chosenLinkIdx != curLinkIdx && chosenLinkIdx >= 0 && chosenLinkIdx < static_cast<int>(linkNames.size()))
                                {
                                    state.MoveColliderToLink(link->name, linkNames[chosenLinkIdx], col.name);
                                    ImGui::TreePop();
                                    ImGui::EndGroup();
                                    ImGui::PopID();
                                    break;
                                }
                            }
                        }

                        // Name
                        char nameBuf[128] = { 0 };
                        strncpy_s(nameBuf, col.name.c_str(), sizeof(nameBuf) - 1);
                        if (ImGui::InputText("Name##CADColName", nameBuf, sizeof(nameBuf)))
                        {
                            col.name = nameBuf;
                            state.selectedCollider = col.name;
                            isDirty = true;
                        }

                        // Combinable Role & Collision Flags
                        if (RenderColliderFlagsUI("CADCol", col))
                        {
                            isDirty = true;
                        }

                        // Material
                        const char* matOptions[] = { "polycarbonate", "aluminum_6061", "steel", "delrin", "rubber_nitrile", "bumper_fabric" };
                        int curMat = 0;
                        for (int m = 0; m < 6; ++m) { if (col.material == matOptions[m]) { curMat = m; break; } }
                        if (ImGui::Combo("Material##CADColMat", &curMat, matOptions, 6))
                        {
                            col.material = matOptions[curMat];
                            isDirty = true;
                        }

                        // Local Offset in Robot Frame (+X Right, +Y Up, +Z Front)
                        glm::dvec3 origRob = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(col.originM);
                        float offX = static_cast<float>(origRob.x);
                        float offY = static_cast<float>(origRob.y);
                        float offZ = static_cast<float>(origRob.z);
                        bool posChanged = false;

                        ImGui::Spacing();
                        ImGui::TextColored(ImVec4(0.8f, 0.8f, 0.8f, 1.0f), "Local Offset (+X=Right, +Y=Up, +Z=Front):");
                        if (SliderWithDirectInput("Offset X (Right [+]) (m)##CADColX", &offX, -1.5f, 1.5f, "%.3f m", 100.0f)) posChanged = true;
                        if (SliderWithDirectInput("Elevation Y (Up [+]) (m)##CADColY", &offY, -1.5f, 1.5f, "%.3f m", 100.0f)) posChanged = true;
                        if (SliderWithDirectInput("Offset Z (Front [+]) (m)##CADColZ", &offZ, -1.5f, 1.5f, "%.3f m", 100.0f)) posChanged = true;

                        if (posChanged)
                        {
                            col.originM = Robot::Schema::RobotSchemaLoader::ConvertRobotFrameToNWU(glm::dvec3(offX, offY, offZ));
                            isDirty = true;
                        }

                        if (col.type == "arc_ramp")
                        {
                            ImGui::Spacing();
                            ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Arc Ramp Parameters:");

                            float r = static_cast<float>(col.radiusM);
                            if (SliderWithDirectInput("Arc Radius (m)##CADArcR", &r, 0.01f, 1.50f, "%.3f m", 100.0f))
                            {
                                col.radiusM = r;
                                isDirty = true;
                            }

                            float sweep = static_cast<float>(col.sweepAngleDeg);
                            if (SliderWithDirectInput("Sweep Angle (deg)##CADArcSweep", &sweep, 5.0f, 180.0f, "%.1f deg", 100.0f))
                            {
                                col.sweepAngleDeg = sweep;
                                isDirty = true;
                            }

                            float start = static_cast<float>(col.startAngleDeg);
                            if (SliderWithDirectInput("Start Angle (deg)##CADArcStart", &start, -180.0f, 180.0f, "%.1f deg", 100.0f))
                            {
                                col.startAngleDeg = start;
                                isDirty = true;
                            }

                            float width = static_cast<float>(col.widthM);
                            if (SliderWithDirectInput("Ramp Width (m)##CADArcW", &width, 0.01f, 2.0f, "%.3f m", 100.0f))
                            {
                                col.widthM = width;
                                isDirty = true;
                            }

                            float thick = static_cast<float>(col.thicknessM);
                            if (SliderWithDirectInput("Ramp Thickness (m)##CADArcT", &thick, 0.001f, 0.05f, "%.4f m", 100.0f))
                            {
                                col.thicknessM = thick;
                                isDirty = true;
                            }
                        }
                        else if (col.type == "cylinder" || col.type == "capsule")
                        {
                            ImGui::Spacing();
                            ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Cylinder / Wheel Parameters:");

                            float r = static_cast<float>(col.dimensionsM.x);
                            if (SliderWithDirectInput("Radius (m)##CADCylR", &r, 0.005f, 0.50f, "%.4f m", 100.0f))
                            {
                                col.dimensionsM.x = r;
                                isDirty = true;
                            }

                            float h = static_cast<float>(col.dimensionsM.y);
                            if (SliderWithDirectInput("Length / Width (m)##CADCylH", &h, 0.005f, 1.0f, "%.4f m", 100.0f))
                            {
                                col.dimensionsM.y = h;
                                isDirty = true;
                            }
                        }
                        else if (col.type == "sphere")
                        {
                            ImGui::Spacing();
                            ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Sphere Parameters:");

                            float r = static_cast<float>(col.dimensionsM.x);
                            if (SliderWithDirectInput("Radius (m)##CADSphR", &r, 0.005f, 0.50f, "%.4f m", 100.0f))
                            {
                                col.dimensionsM.x = r;
                                isDirty = true;
                            }
                        }
                        else // box or default
                        {
                            ImGui::Spacing();
                            ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Box Dimensions (Robot Frame):");

                            glm::dvec3 rawDimsRob = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(col.dimensionsM);
                            float dx = static_cast<float>(std::abs(rawDimsRob.x));
                            float dy = static_cast<float>(std::abs(rawDimsRob.y));
                            float dz = static_cast<float>(std::abs(rawDimsRob.z));
                            bool dimsChanged = false;

                            if (SliderWithDirectInput("Width X (m)##CADBoxX", &dx, 0.001f, 3.0f, "%.3f m", 100.0f)) dimsChanged = true;
                            if (SliderWithDirectInput("Height Y (m)##CADBoxY", &dy, 0.001f, 3.0f, "%.3f m", 100.0f)) dimsChanged = true;
                            if (SliderWithDirectInput("Length Z (m)##CADBoxZ", &dz, 0.001f, 3.0f, "%.3f m", 100.0f)) dimsChanged = true;

                            if (dimsChanged)
                            {
                                glm::dvec3 nwuDims = Robot::Schema::RobotSchemaLoader::ConvertRobotFrameToNWU(glm::dvec3(dx, dy, dz));
                                col.dimensionsM = glm::dvec3(std::abs(nwuDims.x), std::abs(nwuDims.y), std::abs(nwuDims.z));
                                isDirty = true;
                            }
                        }

                        // Pitch, Yaw, Roll Rotation for all shapes (except sphere)
                        if (col.type != "sphere")
                        {
                            ImGui::Spacing();
                            ImGui::TextColored(ImVec4(0.8f, 0.8f, 0.8f, 1.0f), "Rotation (Robot Frame):");

                            bool isQuatIdentity = (std::abs(col.rotationQuat.w - 1.0) < 1e-4 &&
                                                   std::abs(col.rotationQuat.x) < 1e-4 &&
                                                   std::abs(col.rotationQuat.y) < 1e-4 &&
                                                   std::abs(col.rotationQuat.z) < 1e-4);
                            if (isQuatIdentity && (col.type == "cylinder" || col.type == "capsule" || col.type == "arc_ramp"))
                            {
                                glm::dvec3 curAxRob = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(col.axis);
                                if (glm::length(curAxRob) > 1e-4)
                                {
                                    curAxRob = glm::normalize(curAxRob);
                                    if (std::abs(curAxRob.x - 1.0) > 1e-3)
                                    {
                                        glm::quat qAlign = ComputeShortestRotation(glm::vec3(1.0f, 0.0f, 0.0f), glm::vec3(curAxRob));
                                        col.rotationQuat = glm::dquat(Robot::Schema::RobotSchemaLoader::ConvertRobotFrameQuatToNWU(qAlign));
                                    }
                                }
                            }

                            glm::quat rotRob = Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToRobotFrame(glm::quat(col.rotationQuat));
                            glm::vec3 eulerRob = glm::degrees(glm::eulerAngles(rotRob));
                            float pitchDeg = eulerRob.x;
                            float yawDeg = eulerRob.y;
                            float rollDeg = eulerRob.z;
                            bool rotChanged = false;

                            if (SliderWithDirectInput("Pitch (X) (deg)##CADColPitch", &pitchDeg, -180.0f, 180.0f, "%.1f deg", 100.0f)) rotChanged = true;
                            if (SliderWithDirectInput("Yaw (Y) (deg)##CADColYaw", &yawDeg, -180.0f, 180.0f, "%.1f deg", 100.0f)) rotChanged = true;
                            if (SliderWithDirectInput("Roll (Z) (deg)##CADColRoll", &rollDeg, -180.0f, 180.0f, "%.1f deg", 100.0f)) rotChanged = true;

                            if (rotChanged)
                            {
                                glm::quat newRotRob = glm::quat(glm::radians(glm::vec3(pitchDeg, yawDeg, rollDeg)));
                                col.rotationQuat = glm::dquat(Robot::Schema::RobotSchemaLoader::ConvertRobotFrameQuatToNWU(newRotRob));

                                glm::dvec3 canonicalAxisRob(1.0, 0.0, 0.0);
                                glm::dvec3 rotatedAxisRob = glm::dquat(newRotRob) * canonicalAxisRob;
                                col.axis = Robot::Schema::RobotSchemaLoader::ConvertRobotFrameToNWU(rotatedAxisRob);

                                isDirty = true;
                            }
                        }

                        if (isDirty)
                        {
                            state.sidecar.manifestOverrides.ModifyCADCollider(link->name, col);
                            state.sidecarVersion++;
                            state.RunLinter();
                        }

                        ImGui::Spacing();
                        if (isColMod)
                        {
                            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.7f, 0.45f, 0.1f, 1.0f));
                            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.85f, 0.55f, 0.15f, 1.0f));
                            ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.6f, 0.35f, 0.08f, 1.0f));
                            if (ImGui::Button("Revert to Default CAD Values##RevColCAD"))
                            {
                                state.RevertCADCollider(link->name, rawCol.name);
                            }
                            ImGui::PopStyleColor(3);
                            ImGui::SameLine();
                        }

                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.7f, 0.15f, 0.15f, 1.0f));
                        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.85f, 0.2f, 0.2f, 1.0f));
                        ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.55f, 0.1f, 0.1f, 1.0f));
                        if (ImGui::Button("Delete Collider##CADColDel"))
                        {
                            state.RemoveCADCollider(link->name, rawCol.name);
                            if (state.selectedCollider == rawCol.name || state.selectedCollider == col.name)
                            {
                                state.selectedCollider.clear();
                            }
                        }
                        ImGui::PopStyleColor(3);

                        ImGui::TreePop();
                    }

                    ImGui::EndGroup();

                    ImGui::PopID();
                }

                // Render Deleted CAD Colliders section
                const auto* linkMo = state.sidecar.manifestOverrides.FindLinkOverride(link->name);
                if (linkMo && !linkMo->removedColliders.empty())
                {
                    ImGui::Spacing();
                    ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "Deleted CAD Colliders (%zu):", linkMo->removedColliders.size());
                    std::string colliderToRestore;
                    const auto removedCopy = linkMo->removedColliders;
                    for (const auto& remColName : removedCopy)
                    {
                        ImGui::BulletText("%s", remColName.c_str());
                        ImGui::SameLine();
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.15f, 0.6f, 0.25f, 1.0f));
                        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.2f, 0.75f, 0.35f, 1.0f));
                        ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.1f, 0.5f, 0.2f, 1.0f));
                        std::string restBtn = "Restore##Rest_" + remColName;
                        if (ImGui::Button(restBtn.c_str()))
                        {
                            colliderToRestore = remColName;
                        }
                        ImGui::PopStyleColor(3);
                    }

                    if (!colliderToRestore.empty())
                    {
                        state.RestoreCADCollider(link->name, colliderToRestore);
                    }
                }

                // -------------------------------------------------------------
                // CUSTOM COLLIDERS & ARC RAMPS (SIDECAR)
                // -------------------------------------------------------------
                ImGui::Spacing();
                ImGui::Separator();
                ImGui::TextColored(ImVec4(0.3f, 0.9f, 1.0f, 1.0f), "CUSTOM COLLIDERS & ARC RAMPS (SIDECAR)");

                CollisionOverrideConfig* activeOverride = nullptr;
                for (auto& co : state.sidecar.collisionOverrides)
                {
                    if (co.link == link->name)
                    {
                        activeOverride = &co;
                        break;
                    }
                }

                // Mode Combo
                const char* modeNames[] = { "auto_hulls", "custom_proxy", "none" };
                int curModeIdx = 0;
                if (activeOverride)
                {
                    for (int m = 0; m < 3; ++m) { if (activeOverride->mode == modeNames[m]) { curModeIdx = m; break; } }
                }

                if (ImGui::Combo("Collision Mode##ColMode", &curModeIdx, modeNames, 3))
                {
                    if (!activeOverride)
                    {
                        CollisionOverrideConfig newCo;
                        newCo.link = link->name;
                        newCo.mode = modeNames[curModeIdx];
                        state.sidecar.collisionOverrides.push_back(newCo);
                        activeOverride = &state.sidecar.collisionOverrides.back();
                    }
                    else
                    {
                        activeOverride->mode = modeNames[curModeIdx];
                    }
                    state.sidecarVersion++;
                    state.RunLinter();
                }

                // Action Buttons to Add Colliders
                ImGui::Spacing();
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.12f, 0.55f, 0.35f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.16f, 0.68f, 0.44f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.10f, 0.45f, 0.28f, 1.0f));
                if (ImGui::Button("+ Add Arc Ramp Collider##AddArc", ImVec2(180.0f, 28.0f)))
                {
                    if (!activeOverride)
                    {
                        CollisionOverrideConfig newCo;
                        newCo.link = link->name;
                        newCo.mode = "auto_hulls";
                        state.sidecar.collisionOverrides.push_back(newCo);
                        activeOverride = &state.sidecar.collisionOverrides.back();
                    }
                    ColliderDefinition arcDef;
                    arcDef.name = link->name + "_arc_ramp_" + std::to_string(activeOverride->extra.size() + 1);
                    arcDef.type = "arc_ramp";
                    arcDef.roles = { "ball_guide" };
                    arcDef.material = "polycarbonate";
                    arcDef.source = "manual";
                    arcDef.originM = glm::dvec3(0.0, 0.0, 0.0);
                    arcDef.rotationQuat = glm::dquat(1.0, 0.0, 0.0, 0.0);
                    arcDef.radiusM = 0.20;       // 200 mm
                    arcDef.sweepAngleDeg = 60.0; // 60 deg
                    arcDef.startAngleDeg = 0.0;
                    arcDef.widthM = 0.30;        // 300 mm
                    arcDef.thicknessM = 0.00635; // 1/4 inch
                    arcDef.axis = glm::dvec3(0.0, 1.0, 0.0); // NWU +Y is Robot +X (Left-Right feeder axis)
                    activeOverride->extra.push_back(arcDef);
                    state.selectedCollider = arcDef.name;
                    state.sidecarVersion++;
                    state.RunLinter();
                }
                ImGui::PopStyleColor(3);

                ImGui::SameLine();
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.45f, 0.55f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.26f, 0.55f, 0.68f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.16f, 0.38f, 0.48f, 1.0f));
                if (ImGui::Button("+ Add Cylinder Collider##AddCyl", ImVec2(165.0f, 28.0f)))
                {
                    if (!activeOverride)
                    {
                        CollisionOverrideConfig newCo;
                        newCo.link = link->name;
                        newCo.mode = "auto_hulls";
                        state.sidecar.collisionOverrides.push_back(newCo);
                        activeOverride = &state.sidecar.collisionOverrides.back();
                    }
                    ColliderDefinition cylDef;
                    cylDef.name = link->name + "_wheel_" + std::to_string(activeOverride->extra.size() + 1);
                    cylDef.type = "cylinder";
                    cylDef.roles = { "roller_housing" };
                    cylDef.material = "delrin";
                    cylDef.source = "manual";
                    cylDef.originM = glm::dvec3(0.0, 0.0, 0.0);
                    cylDef.rotationQuat = glm::dquat(1.0, 0.0, 0.0, 0.0);
                    cylDef.dimensionsM = glm::dvec3(0.0508, 0.050, 0.0); // radius 2", length 50mm
                    cylDef.axis = glm::dvec3(0.0, 1.0, 0.0); // NWU +Y (Robot +X / Left-Right)
                    activeOverride->extra.push_back(cylDef);
                    state.selectedCollider = cylDef.name;
                    state.sidecarVersion++;
                    state.RunLinter();
                }
                ImGui::PopStyleColor(3);

                ImGui::SameLine();
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18f, 0.38f, 0.65f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.24f, 0.48f, 0.80f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.14f, 0.30f, 0.55f, 1.0f));
                if (ImGui::Button("+ Add Box Collider##AddBox", ImVec2(150.0f, 28.0f)))
                {
                    if (!activeOverride)
                    {
                        CollisionOverrideConfig newCo;
                        newCo.link = link->name;
                        newCo.mode = "auto_hulls";
                        state.sidecar.collisionOverrides.push_back(newCo);
                        activeOverride = &state.sidecar.collisionOverrides.back();
                    }
                    ColliderDefinition boxDef;
                    boxDef.name = link->name + "_box_" + std::to_string(activeOverride->extra.size() + 1);
                    boxDef.type = "box";
                    boxDef.roles = { "structure" };
                    boxDef.material = "aluminum_6061";
                    boxDef.source = "manual";
                    boxDef.originM = glm::dvec3(0.0, 0.0, 0.0);
                    boxDef.rotationQuat = glm::dquat(1.0, 0.0, 0.0, 0.0);
                    boxDef.dimensionsM = glm::dvec3(0.20, 0.20, 0.05); // in NWU
                    activeOverride->extra.push_back(boxDef);
                    state.selectedCollider = boxDef.name;
                    state.sidecarVersion++;
                    state.RunLinter();
                }
                ImGui::PopStyleColor(3);

                // Render Extra Colliders List
                if (activeOverride && !activeOverride->extra.empty())
                {
                    ImGui::Spacing();
                    ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Custom Colliders on this Link (%zu defined):", activeOverride->extra.size());
                    int deleteIdx = -1;

                    for (size_t c = 0; c < activeOverride->extra.size(); ++c)
                    {
                        auto& col = activeOverride->extra[c];
                        ImGui::PushID(static_cast<int>(c));

                        bool isThisColSelected = (!state.selectedCollider.empty() && state.selectedCollider == col.name);
                        bool isThisColHovered = (!state.hoveredCollider.empty() && state.hoveredCollider == col.name);
                        ImGuiTreeNodeFlags nodeFlags = ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_SpanAvailWidth;
                        if (isThisColSelected)
                        {
                            nodeFlags |= ImGuiTreeNodeFlags_Selected;
                        }

                        ImGui::BeginGroup();

                        int customStylePushed = 0;
                        if (isThisColHovered && !isThisColSelected)
                        {
                            ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4(0.6f, 0.55f, 0.1f, 0.85f));
                            ImGui::PushStyleColor(ImGuiCol_Header, ImVec4(0.45f, 0.40f, 0.08f, 0.70f));
                            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.92f, 0.15f, 1.0f));
                            customStylePushed = 3;
                        }

                        bool nodeOpen = ImGui::TreeNodeEx((void*)(intptr_t)(1000 + c), nodeFlags,
                            "Custom %zu: %s (%s)", c + 1, col.name.c_str(), col.type.c_str());
                        if (customStylePushed > 0)
                        {
                            ImGui::PopStyleColor(customStylePushed);
                        }

                        bool isHovered = ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem | ImGuiHoveredFlags_NoNavOverride);
                        bool isNavigatedByKey = (ImGui::IsKeyPressed(ImGuiKey_UpArrow) || ImGui::IsKeyPressed(ImGuiKey_DownArrow)) && ImGui::IsItemFocused();
                        if (isHovered || isNavigatedByKey)
                        {
                            state.SetHoveredCollider(col.name);
                        }

                        if (ImGui::IsItemClicked())
                        {
                            state.selectedCollider = col.name;
                            state.selectedLink = link->name;
                        }

                        if (nodeOpen)
                        {
                            // Parent Link
                            std::vector<std::string> linkNames;
                            int curLinkIdx = 0;
                            for (size_t lIdx = 0; lIdx < state.manifest.links.size(); ++lIdx)
                            {
                                linkNames.push_back(state.manifest.links[lIdx].name);
                                if (state.manifest.links[lIdx].name == link->name)
                                {
                                    curLinkIdx = static_cast<int>(lIdx);
                                }
                            }
                            if (!linkNames.empty())
                            {
                                std::vector<const char*> linkPtrs;
                                for (const auto& ln : linkNames) linkPtrs.push_back(ln.c_str());
                                int chosenLinkIdx = curLinkIdx;
                                if (ImGui::Combo("Parent Link##CustomColParentLink", &chosenLinkIdx, linkPtrs.data(), static_cast<int>(linkPtrs.size())))
                                {
                                    if (chosenLinkIdx != curLinkIdx && chosenLinkIdx >= 0 && chosenLinkIdx < static_cast<int>(linkNames.size()))
                                    {
                                        state.MoveColliderToLink(link->name, linkNames[chosenLinkIdx], col.name);
                                        ImGui::TreePop();
                                        ImGui::EndGroup();
                                        ImGui::PopID();
                                        break;
                                    }
                                }
                            }

                            // Name
                            char nameBuf[128] = { 0 };
                            strncpy_s(nameBuf, col.name.c_str(), sizeof(nameBuf) - 1);
                            if (ImGui::InputText("Name##ColName", nameBuf, sizeof(nameBuf)))
                            {
                                col.name = nameBuf;
                                state.selectedCollider = col.name;
                                state.sidecarVersion++;
                                state.RunLinter();
                            }

                            // Combinable Role & Collision Flags
                            if (RenderColliderFlagsUI("CustomCol", col))
                            {
                                state.sidecarVersion++;
                                state.RunLinter();
                            }

                            // Material
                            const char* matOptions[] = { "polycarbonate", "aluminum_6061", "steel", "delrin", "rubber_nitrile", "bumper_fabric" };
                            int curMat = 0;
                            for (int m = 0; m < 6; ++m) { if (col.material == matOptions[m]) { curMat = m; break; } }
                            if (ImGui::Combo("Material##ColMat", &curMat, matOptions, 6))
                            {
                                col.material = matOptions[curMat];
                                state.sidecarVersion++;
                                state.RunLinter();
                            }

                            // Origin Position in Robot Frame (+X Right, +Y Up, +Z Front)
                            glm::dvec3 origRob = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(col.originM);
                            float offX = static_cast<float>(origRob.x);
                            float offY = static_cast<float>(origRob.y);
                            float offZ = static_cast<float>(origRob.z);
                            bool posChanged = false;

                            ImGui::Spacing();
                            ImGui::TextColored(ImVec4(0.8f, 0.8f, 0.8f, 1.0f), "Local Offset (+X=Right, +Y=Up, +Z=Front):");
                            if (SliderWithDirectInput("Offset X (Right [+]) (m)##ColX", &offX, -1.5f, 1.5f, "%.3f m", 100.0f)) posChanged = true;
                            if (SliderWithDirectInput("Elevation Y (Up [+]) (m)##ColY", &offY, -1.5f, 1.5f, "%.3f m", 100.0f)) posChanged = true;
                            if (SliderWithDirectInput("Offset Z (Front [+]) (m)##ColZ", &offZ, -1.5f, 1.5f, "%.3f m", 100.0f)) posChanged = true;

                            if (posChanged)
                            {
                                col.originM = Robot::Schema::RobotSchemaLoader::ConvertRobotFrameToNWU(glm::dvec3(offX, offY, offZ));
                                state.sidecarVersion++;
                                state.RunLinter();
                            }

                            if (col.type == "arc_ramp")
                            {
                                ImGui::Spacing();
                                ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Arc Ramp Parameters:");

                                float r = static_cast<float>(col.radiusM);
                                if (SliderWithDirectInput("Arc Radius (m)##ArcR", &r, 0.01f, 1.50f, "%.3f m", 100.0f))
                                {
                                    col.radiusM = r;
                                    state.sidecarVersion++;
                                    state.RunLinter();
                                }

                                float sweep = static_cast<float>(col.sweepAngleDeg);
                                if (SliderWithDirectInput("Sweep Angle (deg)##ArcSweep", &sweep, 5.0f, 180.0f, "%.1f deg", 100.0f))
                                {
                                    col.sweepAngleDeg = sweep;
                                    state.sidecarVersion++;
                                    state.RunLinter();
                                }

                                float start = static_cast<float>(col.startAngleDeg);
                                if (SliderWithDirectInput("Start Angle (deg)##ArcStart", &start, -180.0f, 180.0f, "%.1f deg", 100.0f))
                                {
                                    col.startAngleDeg = start;
                                    state.sidecarVersion++;
                                    state.RunLinter();
                                }

                                float width = static_cast<float>(col.widthM);
                                if (SliderWithDirectInput("Ramp Width (m)##ArcW", &width, 0.01f, 2.0f, "%.3f m", 100.0f))
                                {
                                    col.widthM = width;
                                    state.sidecarVersion++;
                                    state.RunLinter();
                                }

                                float thick = static_cast<float>(col.thicknessM);
                                if (SliderWithDirectInput("Ramp Thickness (m)##ArcT", &thick, 0.001f, 0.05f, "%.4f m", 100.0f))
                                {
                                    col.thicknessM = thick;
                                    state.sidecarVersion++;
                                    state.RunLinter();
                                }
                            }
                            else if (col.type == "cylinder" || col.type == "capsule")
                            {
                                ImGui::Spacing();
                                ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Cylinder / Wheel Parameters:");

                                float r = static_cast<float>(col.dimensionsM.x);
                                if (SliderWithDirectInput("Radius (m)##CylR", &r, 0.005f, 0.50f, "%.4f m", 100.0f))
                                {
                                    col.dimensionsM.x = r;
                                    state.sidecarVersion++;
                                    state.RunLinter();
                                }

                                float h = static_cast<float>(col.dimensionsM.y);
                                if (SliderWithDirectInput("Length / Width (m)##CylH", &h, 0.005f, 1.0f, "%.4f m", 100.0f))
                                {
                                    col.dimensionsM.y = h;
                                    state.sidecarVersion++;
                                    state.RunLinter();
                                }
                            }
                            else if (col.type == "box")
                            {
                                ImGui::Spacing();
                                ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Box Dimensions (Robot Frame):");

                                glm::dvec3 rawDimsRob = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(col.dimensionsM);
                                float dx = static_cast<float>(std::abs(rawDimsRob.x));
                                float dy = static_cast<float>(std::abs(rawDimsRob.y));
                                float dz = static_cast<float>(std::abs(rawDimsRob.z));
                                bool dimsChanged = false;

                                if (SliderWithDirectInput("Width X (m)##BoxX", &dx, 0.01f, 2.0f, "%.3f m", 100.0f)) dimsChanged = true;
                                if (SliderWithDirectInput("Height Y (m)##BoxY", &dy, 0.01f, 2.0f, "%.3f m", 100.0f)) dimsChanged = true;
                                if (SliderWithDirectInput("Length Z (m)##BoxZ", &dz, 0.01f, 2.0f, "%.3f m", 100.0f)) dimsChanged = true;

                                if (dimsChanged)
                                {
                                    glm::dvec3 nwuDims = Robot::Schema::RobotSchemaLoader::ConvertRobotFrameToNWU(glm::dvec3(dx, dy, dz));
                                    col.dimensionsM = glm::dvec3(std::abs(nwuDims.x), std::abs(nwuDims.y), std::abs(nwuDims.z));
                                    state.sidecarVersion++;
                                    state.RunLinter();
                                }
                            }

                            // Pitch, Yaw, Roll Rotation for all shapes (except sphere)
                            if (col.type != "sphere")
                            {
                                ImGui::Spacing();
                                ImGui::TextColored(ImVec4(0.8f, 0.8f, 0.8f, 1.0f), "Rotation (Robot Frame):");

                                bool isQuatIdentity = (std::abs(col.rotationQuat.w - 1.0) < 1e-4 &&
                                                       std::abs(col.rotationQuat.x) < 1e-4 &&
                                                       std::abs(col.rotationQuat.y) < 1e-4 &&
                                                       std::abs(col.rotationQuat.z) < 1e-4);
                                if (isQuatIdentity && (col.type == "cylinder" || col.type == "capsule" || col.type == "arc_ramp"))
                                {
                                    glm::dvec3 curAxRob = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(col.axis);
                                    if (glm::length(curAxRob) > 1e-4)
                                    {
                                        curAxRob = glm::normalize(curAxRob);
                                        if (std::abs(curAxRob.x - 1.0) > 1e-3)
                                        {
                                            glm::quat qAlign = ComputeShortestRotation(glm::vec3(1.0f, 0.0f, 0.0f), glm::vec3(curAxRob));
                                            col.rotationQuat = glm::dquat(Robot::Schema::RobotSchemaLoader::ConvertRobotFrameQuatToNWU(qAlign));
                                        }
                                    }
                                }

                                glm::quat rotRob = Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToRobotFrame(glm::quat(col.rotationQuat));
                                glm::vec3 eulerRob = glm::degrees(glm::eulerAngles(rotRob));
                                float pitchDeg = eulerRob.x;
                                float yawDeg = eulerRob.y;
                                float rollDeg = eulerRob.z;
                                bool rotChanged = false;

                                if (SliderWithDirectInput("Pitch (X) (deg)##ColPitch", &pitchDeg, -180.0f, 180.0f, "%.1f deg", 100.0f)) rotChanged = true;
                                if (SliderWithDirectInput("Yaw (Y) (deg)##ColYaw", &yawDeg, -180.0f, 180.0f, "%.1f deg", 100.0f)) rotChanged = true;
                                if (SliderWithDirectInput("Roll (Z) (deg)##ColRoll", &rollDeg, -180.0f, 180.0f, "%.1f deg", 100.0f)) rotChanged = true;

                                if (rotChanged)
                                {
                                    glm::quat newRotRob = glm::quat(glm::radians(glm::vec3(pitchDeg, yawDeg, rollDeg)));
                                    col.rotationQuat = glm::dquat(Robot::Schema::RobotSchemaLoader::ConvertRobotFrameQuatToNWU(newRotRob));

                                    glm::dvec3 canonicalAxisRob(1.0, 0.0, 0.0);
                                    glm::dvec3 rotatedAxisRob = glm::dquat(newRotRob) * canonicalAxisRob;
                                    col.axis = Robot::Schema::RobotSchemaLoader::ConvertRobotFrameToNWU(rotatedAxisRob);

                                    state.sidecarVersion++;
                                    state.RunLinter();
                                }
                            }

                            ImGui::Spacing();
                            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.6f, 0.15f, 0.15f, 1.0f));
                            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.75f, 0.2f, 0.2f, 1.0f));
                            ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.5f, 0.1f, 0.1f, 1.0f));
                            if (ImGui::Button("Delete Collider##DelCol"))
                            {
                                deleteIdx = static_cast<int>(c);
                            }
                            ImGui::PopStyleColor(3);

                            ImGui::TreePop();
                        }

                        ImGui::EndGroup();

                        ImGui::PopID();
                    }

                    if (deleteIdx >= 0)
                    {
                        if (state.selectedCollider == activeOverride->extra[deleteIdx].name)
                        {
                            state.selectedCollider.clear();
                        }
                        activeOverride->extra.erase(activeOverride->extra.begin() + deleteIdx);
                        state.sidecarVersion++;
                        state.RunLinter();
                    }
                }
                else
                {
                    ImGui::Spacing();
                    ImGui::TextDisabled("No custom colliders added for this link.");
                    ImGui::TextDisabled("Click '+ Add Arc Ramp Collider' or '+ Add Cylinder Collider' above.");
                }

                return;
            }
        }

        // 2. Inspect Selected Joint
        if (!state.selectedJoint.empty())
        {
            const auto* joint = state.manifest.FindJoint(state.selectedJoint);
            if (joint)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Joint: %s", joint->name.c_str());
                ImGui::Text("Type:        %s", joint->type.c_str());
                ImGui::Separator();

                const std::string effParent = state.sidecar.GetEffectiveJointParent(joint->name, state.manifest);
                const glm::dvec3 effOrigin = state.sidecar.GetEffectiveJointOrigin(joint->name, state.manifest);
                ImGui::Text("Parent Link: %s", effParent.c_str());
                if (effParent != joint->parentLink)
                {
                    ImGui::SameLine();
                    ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "(CAD: %s)", joint->parentLink.c_str());
                }
                for (const auto& mech : state.sidecar.mechanisms)
                {
                    if (mech.role != "differential" && mech.targetJoint == joint->name &&
                        !mech.parentLink.empty() && mech.parentLink != effParent)
                    {
                        ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f),
                            "Mechanism Parent: %s (via %s)", mech.parentLink.c_str(), mech.name.c_str());
                        break;
                    }
                }
                ImGui::Text("Child Link:  %s", joint->childLink.c_str());

                glm::vec3 jOrigRobot = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(effOrigin));
                glm::vec3 jAxisRobot = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(joint->axis));

                ImGui::Spacing();
                ImGui::Text("Anchor Origin (+X Right, +Y Up, +Z Front):");
                ImGui::Text("  [X=%.3f, Y=%.3f, Z=%.3f] m", jOrigRobot.x, jOrigRobot.y, jOrigRobot.z);
                ImGui::Text("Motion Axis (+X Right, +Y Up, +Z Front):");
                ImGui::Text("  [X=%.3f, Y=%.3f, Z=%.3f]", jAxisRobot.x, jAxisRobot.y, jAxisRobot.z);

                ImGui::Spacing();
                RenderJointLimitEditor(state, joint->name, "InspectorJointLimit");
                return;
            }
        }

        // 3. Fallback when nothing selected
        ImGui::TextWrapped("Click any Link or Joint in the CAD Hierarchy tree to inspect physical and kinematic properties, or switch tabs above to configure Swerve, Mechanisms, or Electrical.");
    }

    void InspectorPanel::RenderElectrical(ConfiguratorState& state)
    {
        ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "BATTERY & ELECTRICAL BUS");
        ImGui::Separator();

        auto& el = state.sidecar.electrical;
        const auto frc = Actuation::BatteryModel::FRCStandard();
        const auto ftc = Actuation::BatteryModel::FTCStandard();
        auto matchesModel = [&](const Actuation::BatteryModel& m) {
            return std::abs(el.openCircuitVoltageV - m.GetNominalVoltage()) < 1e-3 &&
                   std::abs(el.internalResistanceOhm - m.GetInternalResistance()) < 1e-4 &&
                   std::abs(el.quiescentCurrentA - m.GetQuiescentCurrent()) < 1e-3 &&
                   std::abs(el.brownoutWarningV - m.GetBrownoutWarningVoltage()) < 1e-3 &&
                   std::abs(el.brownoutShutoffV - m.GetBrownoutCutoffVoltage()) < 1e-3 &&
                   std::abs(el.brownoutRecoveryV - m.GetBrownoutRecoveryVoltage()) < 1e-3;
        };

        const bool isFrc = matchesModel(frc);
        const bool isFtc = matchesModel(ftc);
        ImGui::Text("Active Profile: ");
        ImGui::SameLine();
        if (isFtc)
            ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "FTC Standard (12V NiMH, 0.120 ohm)");
        else if (isFrc)
            ImGui::TextColored(ImVec4(0.40f, 0.95f, 0.45f, 1.0f), "FRC Standard (12.6V SLA, 0.023 ohm)");
        else
            ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.25f, 1.0f), "Custom");

        if (ImGui::CollapsingHeader("Battery Presets", ImGuiTreeNodeFlags_DefaultOpen))
        {
            const float availW = ImGui::GetContentRegionAvail().x;
            const float spacing = ImGui::GetStyle().ItemSpacing.x;
            const float btnW = std::max(80.0f, (availW - spacing) * 0.5f);
            if (ImGui::Button("FRC Standard (12.6V, 0.023 ohm)", ImVec2(btnW, 28.0f)))
            {
                state.ApplyBatteryPreset(false);
            }
            ImGui::SameLine();
            if (ImGui::Button("FTC Standard (12.0V, 0.120 ohm)", ImVec2(btnW, 28.0f)))
            {
                state.ApplyBatteryPreset(true);
            }
            ImGui::TextWrapped("FTC batteries have ~5x higher internal resistance than FRC batteries, producing noticeably stronger voltage sag under load.");
        }

        if (ImGui::CollapsingHeader("Battery Bus Parameters", ImGuiTreeNodeFlags_DefaultOpen))
        {
            float ocv = static_cast<float>(el.openCircuitVoltageV);
            if (SliderWithDirectInput("Open-Circuit Voltage (V)", &ocv, 9.0f, 14.5f, "%.2f", 120.0f, 65.0f))
                el.openCircuitVoltageV = ocv;

            float rInt = static_cast<float>(el.internalResistanceOhm);
            if (SliderWithDirectInput("Internal Resistance (ohm)", &rInt, 0.005f, 0.300f, "%.4f", 120.0f, 65.0f))
                el.internalResistanceOhm = std::max(0.001f, rInt);

            float iQuiescent = static_cast<float>(el.quiescentCurrentA);
            if (SliderWithDirectInput("Quiescent Current (A)", &iQuiescent, 0.0f, 10.0f, "%.2f", 120.0f, 65.0f))
                el.quiescentCurrentA = std::max(0.0f, iQuiescent);
        }

        if (ImGui::CollapsingHeader("Brownout Thresholds", ImGuiTreeNodeFlags_DefaultOpen))
        {
            float bWarn = static_cast<float>(el.brownoutWarningV);
            if (SliderWithDirectInput("Brownout Warning (V)", &bWarn, 4.0f, 12.0f, "%.2f", 120.0f, 65.0f))
                el.brownoutWarningV = bWarn;

            float bShut = static_cast<float>(el.brownoutShutoffV);
            if (SliderWithDirectInput("Brownout Shutoff (V)", &bShut, 4.0f, 12.0f, "%.2f", 120.0f, 65.0f))
                el.brownoutShutoffV = bShut;

            float bRec = static_cast<float>(el.brownoutRecoveryV);
            if (SliderWithDirectInput("Brownout Recovery (V)", &bRec, 4.0f, 12.0f, "%.2f", 120.0f, 65.0f))
                el.brownoutRecoveryV = bRec;
        }

        if (ImGui::CollapsingHeader("Regulated Servo Power Rail", ImGuiTreeNodeFlags_DefaultOpen))
        {
            float railV = static_cast<float>(el.regulatedRailVoltageV);
            if (SliderWithDirectInput("Servo Rail Voltage (V)", &railV, 3.3f, 8.4f, "%.2f", 120.0f, 65.0f))
                el.regulatedRailVoltageV = railV;

            float railI = static_cast<float>(el.regulatedRailCurrentLimitA);
            if (SliderWithDirectInput("Servo Rail Limit (A)", &railI, 0.5f, 20.0f, "%.2f", 120.0f, 65.0f))
                el.regulatedRailCurrentLimitA = railI;

            float railEff = static_cast<float>(el.regulatedRailEfficiency);
            if (SliderWithDirectInput("Servo Rail Efficiency", &railEff, 0.50f, 1.0f, "%.2f", 120.0f, 65.0f))
                el.regulatedRailEfficiency = std::clamp(static_cast<double>(railEff), 0.1, 1.0);
        }
    }
}
