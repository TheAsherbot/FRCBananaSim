/**
 * @file MatchPlotPanel.cpp
 * @brief Channel-picker ImPlot panel and mechanism readout table for MatchRecorder.
 */

#include "MatchPlotPanel.h"

#include <imgui.h>
#include <implot.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

namespace FRCBananaSim::Tools::MatchRecorder
{
    namespace
    {
        bool ContainsCaseInsensitive(const std::string& haystack, const char* needle)
        {
            if (!needle || needle[0] == '\0') return true;
            std::string h = haystack;
            std::string n = needle;
            for (char& c : h) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            for (char& c : n) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            return h.find(n) != std::string::npos;
        }

        const ImVec4 kPalette[] = {
            ImVec4(0.35f, 0.85f, 1.00f, 1.0f),
            ImVec4(1.00f, 0.62f, 0.25f, 1.0f),
            ImVec4(0.45f, 0.95f, 0.55f, 1.0f),
            ImVec4(0.95f, 0.45f, 0.75f, 1.0f),
            ImVec4(0.85f, 0.85f, 0.35f, 1.0f),
            ImVec4(0.65f, 0.60f, 1.00f, 1.0f),
        };
    } // namespace

    void MatchPlotPanel::ClearSelection()
    {
        m_selectedKeys.clear();
        m_lastSchemaHash = 0;
    }

    void MatchPlotPanel::EnsureDefaultSelection(const Recording::RecordingSchema& schema)
    {
        if (schema.hash != 0 && schema.hash == m_lastSchemaHash)
        {
            return;
        }
        m_lastSchemaHash = schema.hash;
        if (!m_selectedKeys.empty())
        {
            return;
        }

        // Pick Battery.vbat if present, plus up to 2 position/velocity channels.
        for (const auto& mech : schema.mechanisms)
        {
            for (const auto& ch : mech.channels)
            {
                const std::string qk = mech.name + "." + ch.key;
                if (mech.kind == "battery" && ch.key == "vbat")
                {
                    m_selectedKeys.insert(qk);
                }
                else if (m_selectedKeys.size() < 3 && (ch.key == "pos" || ch.key == "vel" || ch.key == "appliedV"))
                {
                    m_selectedKeys.insert(qk);
                }
            }
        }
    }

    void MatchPlotPanel::RenderPlots(
        const Recording::RecordingSchema& schema,
        const std::vector<Recording::Frame>& frames,
        const std::vector<Recording::EventMarker>& events,
        bool liveRolling,
        double* playbackCursorRelS,
        bool* outCursorChanged)
    {
        if (outCursorChanged) *outCursorChanged = false;
        EnsureDefaultSelection(schema);

        if (schema.mechanisms.empty() && !schema.hasPose)
        {
            ImGui::TextDisabled("Waiting for robot schema or recording...");
            return;
        }

        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float pickerW = std::clamp(avail.x * 0.24f, 190.0f, 280.0f);
        const float paneH = std::max(180.0f, avail.y);

        // Left: Channel picker
        ImGui::BeginChild("##MatchChannelPicker", ImVec2(pickerW, paneH), true);
        ImGui::Text("Channels (%zu selected)", m_selectedKeys.size());
        if (liveRolling)
        {
            ImGui::SetNextItemWidth(-1.0f);
            ImGui::SliderFloat("##RollWin", &m_rollingWindowS, 5.0f, 60.0f, "Window: %.0f s");
        }
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::InputTextWithHint("##ChanFilter", "Filter channels...", m_filterBuf, sizeof(m_filterBuf));
        if (ImGui::SmallButton("Clear"))
        {
            m_selectedKeys.clear();
        }
        ImGui::Separator();

        ImGui::BeginChild("##ChanListScroll", ImVec2(0.0f, 0.0f), false);
        for (const auto& mech : schema.mechanisms)
        {
            if (mech.channels.empty()) continue;
            bool anyMatch = false;
            for (const auto& ch : mech.channels)
            {
                if (ContainsCaseInsensitive(mech.name + "." + ch.key, m_filterBuf))
                {
                    anyMatch = true;
                    break;
                }
            }
            if (!anyMatch) continue;

            if (ImGui::TreeNodeEx(mech.name.c_str(), ImGuiTreeNodeFlags_DefaultOpen))
            {
                for (const auto& ch : mech.channels)
                {
                    const std::string qk = mech.name + "." + ch.key;
                    if (!ContainsCaseInsensitive(qk, m_filterBuf)) continue;
                    bool sel = m_selectedKeys.count(qk) > 0;
                    const std::string label = ch.unit.empty()
                        ? ch.key
                        : (ch.key + " (" + ch.unit + ")");
                    if (ImGui::Checkbox(label.c_str(), &sel))
                    {
                        if (sel) m_selectedKeys.insert(qk);
                        else m_selectedKeys.erase(qk);
                    }
                }
                ImGui::TreePop();
            }
        }
        if (schema.hasPose)
        {
            if (ImGui::TreeNode("Pose"))
            {
                for (const auto& pk : Recording::RecordingSchema::PoseChannelKeys())
                {
                    const std::string qk = "Pose." + pk;
                    if (!ContainsCaseInsensitive(qk, m_filterBuf)) continue;
                    bool sel = m_selectedKeys.count(qk) > 0;
                    if (ImGui::Checkbox(pk.c_str(), &sel))
                    {
                        if (sel) m_selectedKeys.insert(qk);
                        else m_selectedKeys.erase(qk);
                    }
                }
                ImGui::TreePop();
            }
        }
        ImGui::EndChild();
        ImGui::EndChild();

        ImGui::SameLine();

        // Right: ImPlot area
        ImGui::BeginChild("##MatchPlotArea", ImVec2(0.0f, paneH), false);
        if (frames.empty())
        {
            ImGui::TextDisabled("No frames yet.");
            ImGui::EndChild();
            return;
        }
        if (m_selectedKeys.empty())
        {
            ImGui::TextDisabled("Select one or more channels on the left to plot.");
            ImGui::EndChild();
            return;
        }

        const double t0 = frames.front().fpgaTimeS;
        const double tEnd = frames.back().fpgaTimeS - t0;

        if (ImPlot::BeginPlot("##MatchChannelsPlot", ImVec2(-1.0f, -1.0f)))
        {
            ImPlot::SetupAxes("Time (s)", "Value",
                              liveRolling ? ImPlotAxisFlags_None : ImPlotAxisFlags_AutoFit,
                              ImPlotAxisFlags_AutoFit);
            if (liveRolling)
            {
                const double xMax = std::max(static_cast<double>(m_rollingWindowS), tEnd);
                const double xMin = std::max(0.0, xMax - static_cast<double>(m_rollingWindowS));
                ImPlot::SetupAxisLimits(ImAxis_X1, xMin, xMax, ImPlotCond_Always);
            }

            std::vector<double> xs;
            std::vector<double> ys;
            xs.reserve(frames.size());
            ys.reserve(frames.size());

            int colorIdx = 0;
            for (const std::string& qk : m_selectedKeys)
            {
                const size_t dot = qk.find('.');
                if (dot == std::string::npos) continue;
                const std::string mechName = qk.substr(0, dot);
                const std::string chKey = qk.substr(dot + 1);
                const int idx = schema.ChannelIndex(mechName, chKey);
                if (idx < 0) continue;

                xs.clear();
                ys.clear();
                for (const auto& f : frames)
                {
                    if (static_cast<size_t>(idx) >= f.values.size()) continue;
                    const double relT = f.fpgaTimeS - t0;
                    if (liveRolling && relT < tEnd - static_cast<double>(m_rollingWindowS) - 1.0)
                    {
                        continue;
                    }
                    xs.push_back(relT);
                    ys.push_back(static_cast<double>(f.values[static_cast<size_t>(idx)]));
                }
                if (!xs.empty())
                {
                    ImPlotSpec spec;
                    spec.LineColor = kPalette[colorIdx % (sizeof(kPalette) / sizeof(kPalette[0]))];
                    spec.LineWeight = 2.0f;
                    ImPlot::PlotLine(qk.c_str(), xs.data(), ys.data(), static_cast<int>(xs.size()), spec);
                    ++colorIdx;
                }
            }

            int evId = 100;
            for (const auto& ev : events)
            {
                double ex = ev.fpgaTimeS - t0;
                if (ex >= 0.0 && ex <= tEnd + 0.1)
                {
                    ImPlot::DragLineX(evId++, &ex, ImVec4(0.95f, 0.75f, 0.25f, 0.65f), 1.2f, ImPlotDragToolFlags_NoInputs);
                }
            }

            if (playbackCursorRelS != nullptr)
            {
                double cur = *playbackCursorRelS;
                if (ImPlot::DragLineX(1, &cur, ImVec4(1.0f, 1.0f, 0.45f, 0.95f), 2.2f))
                {
                    *playbackCursorRelS = std::clamp(cur, 0.0, std::max(0.0, tEnd));
                    if (outCursorChanged) *outCursorChanged = true;
                }
            }

            ImPlot::EndPlot();
        }
        ImGui::EndChild();
    }

    void MatchPlotPanel::RenderMechanismReadout(
        const Recording::RecordingSchema& schema,
        const Recording::Frame* currentFrame)
    {
        if (schema.mechanisms.empty())
        {
            ImGui::TextDisabled("No mechanisms in schema.");
            return;
        }
        if (!ImGui::BeginTable("##MechReadoutTable", 4,
                               ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                               ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY))
        {
            return;
        }
        ImGui::TableSetupColumn("Mechanism", ImGuiTableColumnFlags_WidthFixed, 120.0f);
        ImGui::TableSetupColumn("Kind", ImGuiTableColumnFlags_WidthFixed, 75.0f);
        ImGui::TableSetupColumn("Channel", ImGuiTableColumnFlags_WidthFixed, 110.0f);
        ImGui::TableSetupColumn("Value");
        ImGui::TableHeadersRow();

        for (const auto& mech : schema.mechanisms)
        {
            for (size_t ci = 0; ci < mech.channels.size(); ++ci)
            {
                const auto& ch = mech.channels[ci];
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                if (ci == 0) ImGui::TextUnformatted(mech.name.c_str());
                ImGui::TableSetColumnIndex(1);
                if (ci == 0) ImGui::TextDisabled("%s", mech.kind.c_str());
                ImGui::TableSetColumnIndex(2);
                ImGui::TextUnformatted(ch.key.c_str());
                ImGui::TableSetColumnIndex(3);
                const int idx = schema.ChannelIndex(mech.name, ch.key);
                if (currentFrame && idx >= 0 && static_cast<size_t>(idx) < currentFrame->values.size())
                {
                    const float v = currentFrame->values[static_cast<size_t>(idx)];
                    if (std::isfinite(v))
                    {
                        ImGui::Text("%.3f %s", static_cast<double>(v), ch.unit.c_str());
                    }
                    else
                    {
                        ImGui::TextDisabled("NaN");
                    }
                }
                else
                {
                    ImGui::TextDisabled("--");
                }
            }
        }
        ImGui::EndTable();
    }
}
