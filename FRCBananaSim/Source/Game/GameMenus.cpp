#include "Game/GameMenus.h"
#include "Game/GameInput.h"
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
        MenuResult result;
        BeginCentered("BananaGame");
        Title("BananaGame");
        ImGui::TextUnformatted("Blue alliance - solo match against the clock");
        ImGui::Spacing();
        if (BigButton("Play")) result.action = MenuAction::Play;
        if (BigButton("Controls")) result.action = MenuAction::OpenControls;
        if (BigButton("Quality")) result.action = MenuAction::OpenQuality;
        if (info.vrCompiledIn)
        {
            if (BigButton(info.vrActive ? "Exit VR Headset" : "Enter VR Headset"))
                result.action = MenuAction::ToggleVr;
            if (info.vrActive)
            {
                if (BigButton("Recenter VR View")) result.action = MenuAction::RecenterVr;
                if (BigButton(info.vrSeated ? "VR Mode: Seated" : "VR Mode: Standing"))
                    result.action = MenuAction::ToggleVrSeated;
            }
            if (!info.vrStatus.empty())
            {
                ImGui::Spacing();
                ImGui::TextWrapped("%s", info.vrStatus.c_str());
            }
        }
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
        if (info.vrCompiledIn)
        {
            if (BigButton(info.vrActive ? "Exit VR Headset" : "Enter VR Headset"))
                result.action = MenuAction::ToggleVr;
            if (info.vrActive)
            {
                if (BigButton("Recenter VR View")) result.action = MenuAction::RecenterVr;
            }
        }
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

        if (!info.settings)
        {
            ImGui::TextUnformatted("WASD          drive");
            ImGui::TextUnformatted("Arrow keys    rotate");
            ImGui::TextUnformatted("Shift (hold)  intake");
            ImGui::TextUnformatted("Space (hold)  auto-aim + shoot");
            ImGui::TextUnformatted("E             toggle intake up/down");
            ImGui::TextUnformatted("F             human player feeds a ball");
            ImGui::Text("C             drive frame (%s)",
                        info.fieldCentric ? "field-centric" : "robot-centric");
            ImGui::Text("1-5           camera (%s)", info.cameraName.c_str());
            ImGui::TextUnformatted("V             next camera");
            ImGui::TextUnformatted("R             restart match");
            ImGui::TextUnformatted("Esc           pause");
            ImGui::TextUnformatted("Enter         confirm menu choice");
            ImGui::TextUnformatted("F3            debug overlay");
            ImGui::Spacing();
            ImGui::TextUnformatted("Controller / Oculus Touch: sticks drive/rotate,");
            ImGui::TextUnformatted("LT intake, RT or A shoot, B fold intake, X feed, Y frame,");
            ImGui::TextUnformatted("LB/RB or Grips camera, Start/L-Menu pause, Back restart");
            ImGui::Spacing();
            if (BigButton("Back")) result.action = MenuAction::Back;
            EndCentered();
            return result;
        }

        GameSettings& cfg = *info.settings;
        int dummySlot = -1;
        bool dummyIsCtrl = false;
        bool dummyDirty = false;
        int& activeSlot = info.rebindingSlot ? *info.rebindingSlot : dummySlot;
        bool& activeIsCtrl = info.rebindingController ? *info.rebindingController : dummyIsCtrl;
        bool& dirty = info.settingsChanged ? *info.settingsChanged : dummyDirty;

        ImGui::Text("Drive frame: %s | Camera: %s (1-5 quick select)",
                    info.fieldCentric ? "Field-centric" : "Robot-centric",
                    info.cameraName.c_str());
        ImGui::Text("Gamepad: %s   |   Oculus Touch: %s",
                    info.controllerConnected ? "Connected" : "Not detected",
                    info.vrControllerConnected ? "Active" : "Inactive");
        ImGui::Spacing();

        if (ImGui::BeginTabBar("ControlsTabs"))
        {
            if (ImGui::BeginTabItem("Keyboard"))
            {
                struct KeyRow { const char* label; int* keyPtr; int slotId; };
                KeyRow rows[] = {
                    { "Move Forward",      &cfg.keyForward,          0 },
                    { "Move Backward",     &cfg.keyBackward,         1 },
                    { "Strafe Left",       &cfg.keyStrafeLeft,       2 },
                    { "Strafe Right",      &cfg.keyStrafeRight,      3 },
                    { "Rotate Left (CCW)", &cfg.keyRotateLeft,       4 },
                    { "Rotate Right (CW)", &cfg.keyRotateRight,      5 },
                    { "Intake (Hold)",     &cfg.keyIntake,           6 },
                    { "Aim + Shoot (Hold)",&cfg.keyShoot,            7 },
                    { "Toggle Intake Up/Down",&cfg.keyLiftIntake,     8 },
                    { "Feed Ball (HP)",    &cfg.keyFeedBall,         9 },
                    { "Toggle Drive Frame",&cfg.keyToggleDriveFrame,10 },
                    { "Next Camera",       &cfg.keyCycleCameraNext, 11 },
                    { "Prev Camera",       &cfg.keyCycleCameraPrev, 12 },
                    { "Pause Menu",        &cfg.keyPause,           13 },
                    { "Restart Match",     &cfg.keyRestart,         14 },
                    { "Debug Overlay",     &cfg.keyToggleDebug,     15 },
                    { "Menu Confirm",      &cfg.keyConfirm,         16 },
                };

                if (ImGui::BeginChild("KbdScroll", ImVec2(480.0f, 340.0f), true))
                {
                    if (ImGui::BeginTable("KbdTbl", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp))
                    {
                        for (const auto& r : rows)
                        {
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0);
                            ImGui::AlignTextToFramePadding();
                            ImGui::TextUnformatted(r.label);
                            ImGui::TableSetColumnIndex(1);
                            const bool listening = (!activeIsCtrl && activeSlot == r.slotId);
                            char btnLabel[96];
                            if (listening)
                            {
                                std::snprintf(btnLabel, sizeof(btnLabel), "Press key (Esc=cancel, Del=clear)##k%d", r.slotId);
                            }
                            else
                            {
                                std::snprintf(btnLabel, sizeof(btnLabel), "%s##k%d",
                                              GameInput::KeyDisplayName(*r.keyPtr), r.slotId);
                            }
                            if (ImGui::Button(btnLabel, ImVec2(220.0f, 0.0f)))
                            {
                                if (listening) activeSlot = -1;
                                else { activeIsCtrl = false; activeSlot = r.slotId; }
                            }
                        }
                        ImGui::EndTable();
                    }
                }
                ImGui::EndChild();

                if (ImGui::Button("Reset Keyboard Defaults", ImVec2(220.0f, 32.0f)))
                {
                    cfg.ResetKeyboardDefaults();
                    activeSlot = -1;
                    dirty = true;
                }
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Controller / Oculus Touch"))
            {
                struct CtrlRow { const char* label; ControllerControl* ctrlPtr; int slotId; };
                CtrlRow rows[] = {
                    { "Intake (Hold)",         &cfg.ctrlIntake,           0 },
                    { "Aim + Shoot (Hold)",    &cfg.ctrlShoot,            1 },
                    { "Alt Shoot",             &cfg.ctrlAltShoot,         2 },
                    { "Toggle Intake Up/Down", &cfg.ctrlLiftIntake,       3 },
                    { "Feed Ball (HP)",        &cfg.ctrlFeedBall,         4 },
                    { "Toggle Drive Frame",    &cfg.ctrlToggleDriveFrame, 5 },
                    { "Next Camera",           &cfg.ctrlCycleCameraNext,  6 },
                    { "Prev Camera",           &cfg.ctrlCycleCameraPrev,  7 },
                    { "Pause Menu",            &cfg.ctrlPause,            8 },
                    { "Restart Match",         &cfg.ctrlRestart,          9 },
                    { "Recenter VR View",      &cfg.ctrlRecenterVr,      10 },
                    { "Menu Confirm",          &cfg.ctrlConfirm,         11 },
                };

                if (ImGui::BeginChild("CtrlScroll", ImVec2(480.0f, 340.0f), true))
                {
                    if (ImGui::Checkbox("Swap Left / Right Sticks", &cfg.ctrlSwapSticks)) dirty = true;
                    ImGui::SameLine();
                    if (ImGui::Checkbox("Invert Forward", &cfg.ctrlInvertForward)) dirty = true;
                    if (ImGui::Checkbox("Invert Strafe", &cfg.ctrlInvertStrafe)) dirty = true;
                    ImGui::SameLine();
                    if (ImGui::Checkbox("Invert Rotate", &cfg.ctrlInvertRotate)) dirty = true;

                    float db = static_cast<float>(cfg.ctrlDeadband);
                    if (ImGui::SliderFloat("Stick Deadband", &db, 0.03f, 0.35f, "%.2f"))
                    {
                        cfg.ctrlDeadband = db;
                        dirty = true;
                    }
                    float tt = static_cast<float>(cfg.ctrlTriggerThreshold);
                    if (ImGui::SliderFloat("Trigger Threshold", &tt, 0.15f, 0.85f, "%.2f"))
                    {
                        cfg.ctrlTriggerThreshold = tt;
                        dirty = true;
                    }
                    ImGui::Separator();

                    if (ImGui::BeginTable("CtrlTbl", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp))
                    {
                        for (const auto& r : rows)
                        {
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0);
                            ImGui::AlignTextToFramePadding();
                            ImGui::TextUnformatted(r.label);
                            ImGui::TableSetColumnIndex(1);
                            const bool listening = (activeIsCtrl && activeSlot == r.slotId);
                            char btnLabel[96];
                            if (listening)
                            {
                                std::snprintf(btnLabel, sizeof(btnLabel), "Press button/trigger (Del=clear)##c%d", r.slotId);
                            }
                            else
                            {
                                std::snprintf(btnLabel, sizeof(btnLabel), "%s##c%d",
                                              ControllerControlDisplayName(*r.ctrlPtr), r.slotId);
                            }
                            if (ImGui::Button(btnLabel, ImVec2(220.0f, 0.0f)))
                            {
                                if (listening) activeSlot = -1;
                                else { activeIsCtrl = true; activeSlot = r.slotId; }
                            }
                        }
                        ImGui::EndTable();
                    }
                }
                ImGui::EndChild();

                if (ImGui::Button("Reset Controller Defaults", ImVec2(220.0f, 32.0f)))
                {
                    cfg.ResetControllerDefaults();
                    activeSlot = -1;
                    dirty = true;
                }
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
        }

        ImGui::Spacing();
        if (BigButton("Back"))
        {
            activeSlot = -1;
            result.action = MenuAction::Back;
        }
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
