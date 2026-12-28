#include "Game/Hud.h"
#include "Game/MatchFlow.h"
#include <imgui/imgui.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace FRCBananaSim::Game
{
    HudState ComputeHudState(const Field::MatchTiming& timing,
                             double matchElapsedS,
                             int bluePoints, int redPoints)
    {
        HudState state;
        state.bluePoints = bluePoints;
        state.redPoints = redPoints;
        state.phase = MatchFlow::PhaseLabel(timing, matchElapsedS);
        const double total = MatchFlow::TotalDurationS(timing);
        if (!timing.segments.empty() && total > 0.0)
            state.gameRemainingS = std::max(0.0, total - matchElapsedS);
        state.shiftRemainingS =
            MatchFlow::ShiftRemainingS(timing, matchElapsedS);
        return state;
    }

    std::string FormatClock(double seconds)
    {
        if (seconds < 0.0) return "--:--";
        const int whole = static_cast<int>(std::ceil(seconds));
        char buf[16];
        std::snprintf(buf, sizeof(buf), "%d:%02d", whole / 60, whole % 60);
        return buf;
    }

    void DrawHud(const HudState& state)
    {
        const ImVec2 display = ImGui::GetIO().DisplaySize;
        ImGui::SetNextWindowPos(ImVec2(display.x * 0.5f, 12.0f),
                                ImGuiCond_Always, ImVec2(0.5f, 0.0f));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.05f, 0.05f, 0.08f, 0.72f));
        ImGui::Begin("##hud", nullptr,
            ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoDecoration |
            ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoFocusOnAppearing);
        ImGui::SetWindowFontScale(1.6f);
        ImGui::TextColored(ImVec4(0.40f, 0.65f, 1.0f, 1.0f),
                           "BLUE %d", state.bluePoints);
        ImGui::SameLine();
        ImGui::Text("| %s | %s | shift %s |",
                    state.phase.c_str(),
                    FormatClock(state.gameRemainingS).c_str(),
                    FormatClock(state.shiftRemainingS).c_str());
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                           "%d RED", state.redPoints);
        ImGui::SetWindowFontScale(1.0f);
        ImGui::End();
        ImGui::PopStyleColor();
    }

    void DrawShootStatus(const std::string& status, bool ready)
    {
        if (status.empty()) return;
        const ImVec2 display = ImGui::GetIO().DisplaySize;
        ImGui::SetNextWindowPos(ImVec2(display.x * 0.5f, 64.0f),
                                ImGuiCond_Always, ImVec2(0.5f, 0.0f));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.05f, 0.05f, 0.08f, 0.78f));
        ImGui::Begin("##shoot_status", nullptr,
            ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoDecoration |
            ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoFocusOnAppearing);
        const ImVec4 color = ready
            ? ImVec4(0.45f, 1.0f, 0.55f, 1.0f)
            : ImVec4(1.0f, 0.80f, 0.30f, 1.0f);
        ImGui::TextColored(color, "%s", status.c_str());
        ImGui::End();
        ImGui::PopStyleColor();
    }

    void DrawDebugOverlay(const std::vector<std::string>& lines)
    {
        ImGui::SetNextWindowPos(ImVec2(16.0f, 64.0f), ImGuiCond_Always);
        ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.05f, 0.05f, 0.08f, 0.72f));
        ImGui::Begin("##debug", nullptr,
            ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoDecoration |
            ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoFocusOnAppearing);
        for (const auto& line : lines) ImGui::TextUnformatted(line.c_str());
        ImGui::End();
        ImGui::PopStyleColor();
    }
}
