#pragma once
#include "Game/GameSettings.h"
#include <string>

namespace FRCBananaSim::Game
{
    enum class MenuAction
    {
        None,
        Play,        // main menu -> start a match (countdown)
        Resume,      // pause -> back into the match
        Restart,     // pause/results -> reset + countdown
        Quit,
        OpenControls,
        OpenQuality,
        Back,        // controls/quality -> previous menu
        MainMenu,    // pause/results -> main menu (match reset)
        SetQuality,  // qualityIndex in the result is the pick
        ToggleVr,    // enter/exit OpenXR VR session
        ToggleVrSeated,
        RecenterVr
    };

    struct MenuResult
    {
        MenuAction action = MenuAction::None;
        int qualityIndex = -1; // 0 Low, 1 Medium, 2 High, 3 Ultra
    };

    struct MenuInfo
    {
        int blueScore = 0;
        int redScore = 0;
        int qualityIndex = 2;
        bool fieldCentric = true;
        std::string cameraName;
        bool vrCompiledIn = false;
        bool vrActive = false;
        bool vrSeated = false;
        std::string vrStatus;
        bool controllerConnected = false;
        bool vrControllerConnected = false;
        GameSettings* settings = nullptr;
        int* rebindingSlot = nullptr;       // -1 = not listening, else 0..16 (kbd) or 0..11 (ctrl)
        bool* rebindingController = nullptr;
        bool* settingsChanged = nullptr;
    };

    const char* QualityName(int qualityIndex);

    MenuResult DrawMainMenu(const MenuInfo& info);
    MenuResult DrawPauseMenu(const MenuInfo& info);
    MenuResult DrawResultsMenu(const MenuInfo& info);
    MenuResult DrawControlsScreen(const MenuInfo& info);
    MenuResult DrawQualityMenu(const MenuInfo& info);

    // Big centered countdown number (pre-match, world frozen).
    void DrawCountdown(int seconds);

    // Loading screen drawn between startup stages (no white window
    // while the robot/field packs load). Stage text names what is
    // loading right now, e.g. "Loading field...".
    void DrawLoadingScreen(const char* stage);
}
