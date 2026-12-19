#include "Game/GameMenus.h"
#include <imgui/imgui.h>
#include <cstdio>

namespace FRCBananaSim::Game
{
    namespace
    {
        void BeginCentered(const char* title)
        {
            const ImVec2 display = ImGui::GetIO().DisplaySize;
            ImGui::SetNextWindowPos(
                ImVec2(display.x * 0.5f, display.y * 0.5f),
                ImGuiCond_Always, ImVec2(0.5f, 0.5f));
            ImGui::PushStyleColor(ImGuiCol_WindowBg,
                                  ImVec4(0.06f, 0.06f, 0.10f, 0.92f));
            ImGui::Begin(title, nullptr,
                ImGuiWindowFlags_AlwaysAutoResize |
                ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoMove);
        }

        void EndCentered()
        {
            ImGui::End();
            ImGui::PopStyleColor();
        }

        void Title(const char* text)
        {
            ImGui::SetWindowFontScale(2.2f);
            ImGui::TextUnformatted(text);
            ImGui::SetWindowFontScale(1.0f);
            ImGui::Spacing();
        }

        bool BigButton(const char* label)
        {
            return ImGui::Button(label, ImVec2(280.0f, 44.0f));
        }

        void ScoreLine(const MenuInfo& info)
        {
            ImGui::SetWindowFontScale(1.6f);
            ImGui::TextColored(ImVec4(0.40f, 0.65f, 1.0f, 1.0f),
                               "BLUE %d", info.blueScore);
            ImGui::SameLine();
            ImGui::TextUnformatted("-");
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                               "%d RED", info.redScore);
            ImGui::SetWindowFontScale(1.0f);
            ImGui::Spacing();
        }
    }

    const char* QualityName(int qualityIndex)
    {
        switch (qualityIndex)
        {
        case 0: return "Low";
        case 1: return "Medium";
        case 2: return "High";
        case 3: return "Ultra";
        default: return "High";
        }
    }

    MenuResult DrawMainMenu(const MenuInfo& info)
    {
        (void)info;
        MenuResult result;
        BeginCentered("BananaGame");
        Title("BananaGame");
        ImGui::TextUnformatted("Blue alliance - solo match against the clock");
        ImGui::Spacing();
        if (BigButton("Play")) result.action = MenuAction::Play;
        if (BigButton("Controls")) result.action = MenuAction::OpenControls;
        if (BigButton("Quality")) result.action = MenuAction::OpenQuality;
        if (BigButton("Quit")) result.action = MenuAction::Quit;
        EndCentered();
        return result;
    }

    MenuResult DrawPauseMenu(const MenuInfo& info)
    {
        MenuResult result;
        BeginCentered("Paused");
        Title("Paused");
        ScoreLine(info);
        if (BigButton("Resume")) result.action = MenuAction::Resume;
        if (BigButton("Restart Match")) result.action = MenuAction::Restart;
        if (BigButton("Controls")) result.action = MenuAction::OpenControls;
        if (BigButton("Quality")) result.action = MenuAction::OpenQuality;
        if (BigButton("Main Menu")) result.action = MenuAction::MainMenu;
        if (BigButton("Quit")) result.action = MenuAction::Quit;
        EndCentered();
        return result;
    }

    MenuResult DrawResultsMenu(const MenuInfo& info)
    {
        MenuResult result;
        BeginCentered("Match Results");
        Title("Match Results");
        ScoreLine(info);
        if (info.blueScore > info.redScore)
            ImGui::TextColored(ImVec4(0.40f, 0.65f, 1.0f, 1.0f), "Blue wins");
        else if (info.redScore > info.blueScore)
            ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "Red wins");
        else
            ImGui::TextUnformatted("Tie");
        ImGui::Spacing();
        if (BigButton("Play Again")) result.action = MenuAction::Restart;
        if (BigButton("Main Menu")) result.action = MenuAction::MainMenu;
        if (BigButton("Quit")) result.action = MenuAction::Quit;
        EndCentered();
        return result;
    }

    MenuResult DrawControlsScreen(const MenuInfo& info)
    {
        MenuResult result;
        BeginCentered("Controls");
        Title("Controls");
        ImGui::TextUnformatted("WASD          drive");
        ImGui::TextUnformatted("Arrow keys    rotate");
        ImGui::TextUnformatted("Shift (hold)  intake");
        ImGui::TextUnformatted("Space (hold)  auto-aim + shoot");
        ImGui::TextUnformatted("E             toggle intake up/down");
        ImGui::TextUnformatted("F             human player feeds a ball");
        ImGui::TextUnformatted("             (24 in stock, then empty)");
        ImGui::Text("C             drive frame (%s)",
                    info.fieldCentric ? "field-centric" : "robot-centric");
        ImGui::Text("1-5           camera (%s)", info.cameraName.c_str());
        ImGui::TextUnformatted("             1/2/3 driver stations,");
        ImGui::TextUnformatted("             4 follow red-to-blue,");
        ImGui::TextUnformatted("             5 follow blue-to-red");
        ImGui::TextUnformatted("V             next camera");
        ImGui::TextUnformatted("R             restart match");
        ImGui::TextUnformatted("Esc           pause");
        ImGui::TextUnformatted("Enter         confirm menu choice");
        ImGui::TextUnformatted("F3            profiler (off / FPS overlay / flame graph)");
        ImGui::Spacing();
        ImGui::TextUnformatted("Controller: sticks drive/rotate, LT intake,");
        ImGui::TextUnformatted("RT or A shoot, B lift, X feed ball,");
        ImGui::TextUnformatted("Y drive frame,");
        ImGui::TextUnformatted("LB/RB camera, Start pause, Back restart");
        ImGui::Spacing();
        if (BigButton("Back")) result.action = MenuAction::Back;
        EndCentered();
        return result;
    }

    MenuResult DrawQualityMenu(const MenuInfo& info)
    {
        MenuResult result;
        BeginCentered("Quality");
        Title("Quality");
        for (int i = 0; i < 4; ++i)
        {
            char label[64];
            std::snprintf(label, sizeof(label), "%s%s", QualityName(i),
                          i == info.qualityIndex ? "  (current)" : "");
            if (BigButton(label))
            {
                result.action = MenuAction::SetQuality;
                result.qualityIndex = i;
            }
        }
        if (BigButton("Back")) result.action = MenuAction::Back;
        EndCentered();
        return result;
    }

    void DrawLoadingScreen(const char* stage)
    {
        BeginCentered("Loading");
        Title("BananaGame");
        ImGui::TextUnformatted(stage ? stage : "Loading...");
        EndCentered();
    }

    void DrawCountdown(int seconds)
    {
        const ImVec2 display = ImGui::GetIO().DisplaySize;
        ImGui::SetNextWindowPos(
            ImVec2(display.x * 0.5f, display.y * 0.5f),
            ImGuiCond_Always, ImVec2(0.5f, 0.5f));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
        ImGui::Begin("##countdown", nullptr,
            ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoDecoration |
            ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoFocusOnAppearing);
        ImGui::SetWindowFontScale(6.0f);
        ImGui::Text("%d", seconds);
        ImGui::SetWindowFontScale(1.0f);
        ImGui::End();
        ImGui::PopStyleColor();
    }
}
