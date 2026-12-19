#include "Game/Hud.h"
#include "Game/MatchFlow.h"
#include <imgui/imgui.h>
#include <algorithm>
#include <cmath>
#include <cctype>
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
        // Broadcast scorebug, FRC-livestream style: alliance score
        // boxes flanking a dark center clock block, phase + shift
        // timer on the strip under the clock. Still only the four
        // plan-Q10 facts: points, game timer, phase, shift timer.
        const ImVec2 display = ImGui::GetIO().DisplaySize;
        const float barW = 600.0f;
        const float barH = 86.0f;
        const float x0 = (display.x - barW) * 0.5f;
        const float y0 = 14.0f;
        ImGui::SetNextWindowPos(ImVec2(x0, y0), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(barW, barH), ImGuiCond_Always);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        ImGui::Begin("##hud", nullptr,
            ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs |
            ImGuiWindowFlags_NoFocusOnAppearing |
            ImGuiWindowFlags_NoBackground);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 o = ImGui::GetWindowPos();
        auto rect = [&](float x, float y, float w, float h, ImU32 col)
        {
            dl->AddRectFilled(ImVec2(o.x + x, o.y + y),
                              ImVec2(o.x + x + w, o.y + y + h), col);
        };
        auto centeredText = [&](float cx, float y, float scale,
                                const char* text, ImU32 col)
        {
            ImGui::SetWindowFontScale(scale);
            const ImVec2 size = ImGui::CalcTextSize(text);
            dl->AddText(ImGui::GetFont(), ImGui::GetFontSize(),
                        ImVec2(o.x + cx - size.x * 0.5f, o.y + y), col, text);
            ImGui::SetWindowFontScale(1.0f);
        };
        const ImU32 kBlue = IM_COL32(0, 84, 184, 242);
        const ImU32 kBlueDark = IM_COL32(0, 52, 120, 242);
        const ImU32 kRed = IM_COL32(200, 16, 46, 242);
        const ImU32 kRedDark = IM_COL32(140, 10, 32, 242);
        const ImU32 kDark = IM_COL32(16, 18, 24, 242);
        const ImU32 kWhite = IM_COL32(255, 255, 255, 255);
        const ImU32 kGold = IM_COL32(255, 196, 0, 255);
        const float sideW = 170.0f;
        const float centerW = barW - 2.0f * sideW;
        // Alliance boxes with a darker label band on top.
        rect(0, 0, sideW, barH, kBlue);
        rect(0, 0, sideW, 26.0f, kBlueDark);
        rect(barW - sideW, 0, sideW, barH, kRed);
        rect(barW - sideW, 0, sideW, 26.0f, kRedDark);
        rect(sideW, 0, centerW, barH, kDark);
        rect(0, barH - 4.0f, barW, 4.0f, kGold);
        char buf[64];
        centeredText(sideW * 0.5f, 3.0f, 1.25f, "BLUE", kWhite);
        std::snprintf(buf, sizeof(buf), "%d", state.bluePoints);
        centeredText(sideW * 0.5f, 28.0f, 2.6f, buf, kWhite);
        centeredText(barW - sideW * 0.5f, 3.0f, 1.25f, "RED", kWhite);
        std::snprintf(buf, sizeof(buf), "%d", state.redPoints);
        centeredText(barW - sideW * 0.5f, 28.0f, 2.6f, buf, kWhite);
        // Center: match clock big, phase + shift countdown under it.
        centeredText(sideW + centerW * 0.5f, 4.0f, 2.9f,
                     FormatClock(state.gameRemainingS).c_str(), kWhite);
        std::string phase = state.phase;
        for (char& ch : phase)
            ch = static_cast<char>(std::toupper(
                static_cast<unsigned char>(ch)));
        if (state.shiftRemainingS >= 0.0)
            std::snprintf(buf, sizeof(buf), "%s  |  SHIFT %s",
                          phase.c_str(),
                          FormatClock(state.shiftRemainingS).c_str());
        else
            std::snprintf(buf, sizeof(buf), "%s", phase.c_str());
        centeredText(sideW + centerW * 0.5f, 60.0f, 1.15f, buf, kGold);
        ImGui::End();
        ImGui::PopStyleVar(2);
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
