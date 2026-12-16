/**
 * @file NetPanel.cpp
 * @brief Subsystem inspector panel for nets / flexible covers.
 *
 * A net is an ordered strip of anchor stations. Each station is a
 * left/right pair of points pinned to links (the two ends may be on
 * different links), and the fabric runs station to station in order, so a
 * cover can start on one mechanism, dip past another, and end on a third.
 * Anchor points are edited in link-local robot frame (X right, Y up,
 * Z front) and stored link-local NWU in the sidecar.
 */

#include "Tools/Configurator/Panels/NetPanel.h"
#include "Tools/Configurator/ConfiguratorState.h"
#include "Tools/Configurator/Panels/ConfiguratorWidgets.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#include <imgui/imgui.h>
#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

namespace FRCBananaSim::Tools::Configurator
{
    using namespace FRCBananaSim::Robot::Schema;

    namespace
    {
        void MarkDirty(ConfiguratorState& state)
        {
            state.sidecarVersion++;
            state.RunLinter();
        }

        std::string UniqueNetName(const ConfiguratorState& state)
        {
            for (int i = 1;; ++i)
            {
                std::string name = (i == 1) ? "Net" : "Net" + std::to_string(i);
                if (!state.sidecar.FindNet(name)) return name;
            }
        }

        // Link dropdown with the label stacked above so nothing clips in the
        // narrow inspector. Returns true when the selection changed.
        bool RenderLinkCombo(ConfiguratorState& state, const char* label,
                             const char* id, std::string& linkName)
        {
            ImGui::TextDisabled("%s", label);
            std::vector<const char*> names;
            int current = -1;
            for (size_t i = 0; i < state.manifest.links.size(); ++i)
            {
                names.push_back(state.manifest.links[i].name.c_str());
                if (state.manifest.links[i].name == linkName)
                    current = static_cast<int>(i);
            }
            if (names.empty())
            {
                ImGui::TextDisabled("(no CAD links loaded)");
                return false;
            }
            ImGui::SetNextItemWidth(-1.0f);
            if (ImGui::Combo(id, &current, names.data(), static_cast<int>(names.size())))
            {
                if (current >= 0 && current < static_cast<int>(names.size()))
                {
                    linkName = names[static_cast<size_t>(current)];
                    return true;
                }
            }
            return false;
        }

        // One anchor: link picker, XYZ point in link-local robot frame, and
        // a Pick vertex button that arms viewport vertex picking for this
        // exact anchor. Picking snapshots the clicked collider vertex into
        // this anchor's existing link frame; the link does not change and
        // the point is not attached to the collider afterwards.
        bool RenderAnchor(ConfiguratorState& state, const char* sideLabel,
                          NetAnchorConfig& anchor,
                          int netIndex, int stationIndex, bool leftSide)
        {
            bool changed = false;
            changed |= RenderLinkCombo(state, sideLabel, "##AnchorLink", anchor.link);

            const bool pickArmedHere = state.netVertexPick.active &&
                state.netVertexPick.netIndex == netIndex &&
                state.netVertexPick.stationIndex == stationIndex &&
                state.netVertexPick.leftSide == leftSide;
            if (pickArmedHere)
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.45f, 0.10f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.85f, 0.55f, 0.15f, 1.0f));
                if (ImGui::Button("Picking... click a collider vertex in 3D view##PickVertex"))
                    state.ClearNetVertexPick();
                ImGui::PopStyleColor(2);
                ImGui::SameLine();
                if (ImGui::Button("Cancel##CancelPickVertex"))
                    state.ClearNetVertexPick();
                ImGui::TextColored(ImVec4(1.0f, 0.80f, 0.40f, 1.0f),
                    "Click a highlighted collider vertex in the 3D view to move "
                    "this point there. The anchor link stays '%s' and this is a "
                    "one-time snapshot: if that collider later moves, this "
                    "point does not follow it. Esc or right-click cancels.",
                    anchor.link.c_str());
            }
            else
            {
                if (ImGui::Button("Pick vertex in 3D view##PickVertex"))
                {
                    state.ArmNetVertexPick(netIndex, stationIndex, leftSide);
                    state.selectedNet =
                        state.sidecar.nets[static_cast<size_t>(netIndex)].name;
                }
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Then click a vertex of any collider in the 3D view. "
                        "The point moves to that vertex; the anchor link does "
                        "not change and the point is not attached to the "
                        "collider afterwards.");
            }

            glm::dvec3 robotPt = RobotSchemaLoader::ConvertNWUToRobotFrame(anchor.pointM);
            float x = static_cast<float>(robotPt.x);
            float y = static_cast<float>(robotPt.y);
            float z = static_cast<float>(robotPt.z);
            bool pointChanged = false;
            pointChanged |= SliderWithDirectInput("X (Right) (m)##AnchorPt", &x, -1.5f, 1.5f, "%.3f");
            pointChanged |= SliderWithDirectInput("Y (Up) (m)##AnchorPt", &y, -1.5f, 1.5f, "%.3f");
            pointChanged |= SliderWithDirectInput("Z (Front) (m)##AnchorPt", &z, -1.5f, 1.5f, "%.3f");
            if (pointChanged)
            {
                anchor.pointM = RobotSchemaLoader::ConvertRobotFrameToNWU(
                    glm::dvec3(x, y, z));
                changed = true;
            }
            return changed;
        }
    }

    void NetPanel::Render(ConfiguratorState& state)
    {
        ImGui::PushTextWrapPos(0.0f);

        ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "NETS & FLEXIBLE COVERS");
        ImGui::TextDisabled(
            "A net is a strip through ordered anchor stations. Each station is a "
            "left/right pair of points pinned to links; the fabric runs station "
            "to station, following every link it is pinned to. Example: station 1 "
            "on the basket side panels, station 2 low before the shooter, "
            "station 3 on top of the intake.");
        ImGui::Separator();

        if (!state.isCadLoaded || state.manifest.links.empty())
        {
            ImGui::TextColored(ImVec4(0.85f, 0.70f, 0.20f, 1.0f),
                "Load a CAD robot first: net anchors pin to its links.");
            ImGui::PopTextWrapPos();
            return;
        }

        if (ImGui::Button("Add Net"))
        {
            // Seed with 3 stations on the selected link (or the first link)
            // so the strip is visible in the viewport right away; re-pin
            // each station to its real link afterwards.
            std::string seedLink = state.selectedLink;
            if (!state.manifest.FindLink(seedLink))
                seedLink = state.manifest.links[0].name;

            NetConfig net;
            net.name = UniqueNetName(state);
            const char* stationNames[3] = { "Start", "Middle", "End" };
            const double frontZ[3] = { -0.30, 0.0, 0.30 }; // robot frame
            for (int i = 0; i < 3; ++i)
            {
                NetStationConfig station;
                station.name = stationNames[i];
                station.left.link = seedLink;
                station.right.link = seedLink;
                station.left.pointM = RobotSchemaLoader::ConvertRobotFrameToNWU(
                    glm::dvec3(-0.25, 0.50, frontZ[i]));
                station.right.pointM = RobotSchemaLoader::ConvertRobotFrameToNWU(
                    glm::dvec3(0.25, 0.50, frontZ[i]));
                net.stations.push_back(station);
            }
            state.sidecar.nets.push_back(net);
            state.selectedNet = net.name;
            MarkDirty(state);
        }
        ImGui::SameLine();
        ImGui::TextDisabled("(%zu net%s)", state.sidecar.nets.size(),
                            state.sidecar.nets.size() == 1 ? "" : "s");
        ImGui::Spacing();

        int netToDelete = -1;
        for (size_t netIdx = 0; netIdx < state.sidecar.nets.size(); ++netIdx)
        {
            auto& net = state.sidecar.nets[netIdx];
            ImGui::PushID(static_cast<int>(netIdx));

            const std::string headerLabel = "Net: " + net.name +
                (net.enabled ? "" : " (disabled)") +
                "###NetHeader_" + std::to_string(netIdx);
            const bool isSelected = (state.selectedNet == net.name);
            if (isSelected)
                ImGui::PushStyleColor(ImGuiCol_Header, ImVec4(0.1f, 0.4f, 0.7f, 1.0f));
            const bool open = ImGui::CollapsingHeader(headerLabel.c_str(),
                                                      ImGuiTreeNodeFlags_DefaultOpen);
            if (isSelected)
                ImGui::PopStyleColor();
            if (ImGui::IsItemHovered())
                state.SetHoveredNet(net.name);
            if (ImGui::IsItemClicked())
                state.selectedNet = net.name;

            if (open)
            {
                ImGui::Indent();

                ImGui::TextDisabled("Net name");
                char nameBuf[64];
                std::snprintf(nameBuf, sizeof(nameBuf), "%s", net.name.c_str());
                ImGui::SetNextItemWidth(-1.0f);
                if (ImGui::InputText("##NetName", nameBuf, sizeof(nameBuf)))
                {
                    net.name = nameBuf;
                    state.selectedNet = net.name;
                    MarkDirty(state);
                }

                if (ImGui::Checkbox("Enabled##NetEnabled", &net.enabled))
                    MarkDirty(state);
                ImGui::SameLine();
                if (ImGui::Button("Delete Net"))
                    netToDelete = static_cast<int>(netIdx);

                ImGui::TextDisabled("Segments per span (collider boxes between stations)");
                if (ImGui::SliderInt("##SegmentsPerSpan", &net.segmentsPerSpan, 1, 32))
                    MarkDirty(state);

                float thickness = static_cast<float>(net.thicknessM);
                if (SliderWithDirectInput("Thickness (m)##NetThickness", &thickness,
                                          0.001f, 0.10f, "%.3f"))
                {
                    net.thicknessM = thickness;
                    MarkDirty(state);
                }
                float sag = static_cast<float>(net.sagM);
                if (SliderWithDirectInput("Sag (m)##NetSag", &sag, 0.0f, 0.30f, "%.3f"))
                {
                    net.sagM = sag;
                    MarkDirty(state);
                }
                ImGui::TextDisabled("Sag droops each span below the station-to-station line, most at mid-span.");

                ImGui::TextDisabled("Material");
                static const char* kMaterials[] = {
                    "bumper_fabric", "polycarbonate", "hdpe",
                    "neoprene_black", "aluminum_6061"
                };
                int materialIdx = -1;
                for (int i = 0; i < 5; ++i)
                    if (net.material == kMaterials[i]) materialIdx = i;
                ImGui::SetNextItemWidth(-1.0f);
                if (ImGui::Combo("##NetMaterial", &materialIdx, kMaterials, 5))
                {
                    if (materialIdx >= 0)
                    {
                        net.material = kMaterials[materialIdx];
                        MarkDirty(state);
                    }
                }
                if (materialIdx < 0)
                    ImGui::TextDisabled("(custom material: %s)", net.material.c_str());

                ImGui::Spacing();
                ImGui::TextColored(ImVec4(0.4f, 0.85f, 1.0f, 1.0f),
                                   "Anchor stations (in fabric order):");
                ImGui::TextDisabled("Points are link-local: X right, Y up, Z front.");

                int stationToDelete = -1;
                int stationToMove = -1;
                int moveDir = 0;
                for (size_t stIdx = 0; stIdx < net.stations.size(); ++stIdx)
                {
                    auto& station = net.stations[stIdx];
                    ImGui::PushID(static_cast<int>(stIdx));

                    const std::string stLabel = "Station " +
                        std::to_string(stIdx + 1) + ": " + station.name +
                        "###StationHeader_" + std::to_string(stIdx);
                    if (ImGui::CollapsingHeader(stLabel.c_str(),
                                                ImGuiTreeNodeFlags_DefaultOpen))
                    {
                        ImGui::Indent();
                        ImGui::TextDisabled("Station name");
                        char stBuf[64];
                        std::snprintf(stBuf, sizeof(stBuf), "%s", station.name.c_str());
                        ImGui::SetNextItemWidth(-1.0f);
                        if (ImGui::InputText("##StationName", stBuf, sizeof(stBuf)))
                        {
                            station.name = stBuf;
                            MarkDirty(state);
                        }

                        if (ImGui::Button("Move Up") && stIdx > 0)
                        {
                            stationToMove = static_cast<int>(stIdx);
                            moveDir = -1;
                        }
                        ImGui::SameLine();
                        if (ImGui::Button("Move Down") &&
                            stIdx + 1 < net.stations.size())
                        {
                            stationToMove = static_cast<int>(stIdx);
                            moveDir = 1;
                        }
                        ImGui::SameLine();
                        const bool canDelete = net.stations.size() > 2;
                        if (!canDelete) ImGui::BeginDisabled();
                        if (ImGui::Button("Delete Station"))
                            stationToDelete = static_cast<int>(stIdx);
                        if (!canDelete) ImGui::EndDisabled();

                        ImGui::PushID("left");
                        if (RenderAnchor(state, "Left anchor link", station.left,
                                         static_cast<int>(netIdx),
                                         static_cast<int>(stIdx), true))
                            MarkDirty(state);
                        ImGui::PopID();
                        ImGui::PushID("right");
                        if (RenderAnchor(state, "Right anchor link", station.right,
                                         static_cast<int>(netIdx),
                                         static_cast<int>(stIdx), false))
                            MarkDirty(state);
                        ImGui::PopID();
                        ImGui::Unindent();
                    }
                    ImGui::PopID();
                }
                if (stationToMove >= 0)
                {
                    state.ClearNetVertexPick(); // station indices change
                    const size_t from = static_cast<size_t>(stationToMove);
                    const size_t to = static_cast<size_t>(stationToMove + moveDir);
                    std::swap(net.stations[from], net.stations[to]);
                    MarkDirty(state);
                }
                if (stationToDelete >= 0)
                {
                    state.ClearNetVertexPick();
                    net.stations.erase(net.stations.begin() + stationToDelete);
                    MarkDirty(state);
                }

                if (ImGui::Button("Add Station"))
                {
                    NetStationConfig station = net.stations.back();
                    station.name = "Station " +
                        std::to_string(net.stations.size() + 1);
                    net.stations.push_back(station);
                    MarkDirty(state);
                }
                ImGui::SameLine();
                ImGui::TextDisabled("(copies the last station; re-pin it)");

                std::vector<std::string> netErrors;
                if (!ValidateNetConfig(net, state.manifest, netErrors))
                {
                    ImGui::Spacing();
                    for (const auto& err : netErrors)
                        ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                                           "%s", err.c_str());
                }

                ImGui::Unindent();
            }
            ImGui::PopID();
        }
        if (netToDelete >= 0)
        {
            state.ClearNetVertexPick();
            const std::string deletedName =
                state.sidecar.nets[static_cast<size_t>(netToDelete)].name;
            state.sidecar.nets.erase(state.sidecar.nets.begin() + netToDelete);
            if (state.selectedNet == deletedName)
                state.selectedNet.clear();
            MarkDirty(state);
        }

        ImGui::PopTextWrapPos();
    }
}
