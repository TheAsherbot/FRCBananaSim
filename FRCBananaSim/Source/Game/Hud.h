#pragma once
#include "Field/FieldSchema.h"
#include <string>
#include <vector>

namespace FRCBananaSim::Game
{
    // HUD state (plan Q10): game timer, shift timer, blue points,
    // red points, current phase. Nothing else goes in the HUD;
    // everything else lives in menus or the debug overlay.
    struct HudState
    {
        double gameRemainingS = -1.0;  // -1 = no match clock
        double shiftRemainingS = -1.0; // -1 = no timeline segment
        int bluePoints = 0;
        int redPoints = 0;
        std::string phase = "Practice";
    };

    HudState ComputeHudState(const Field::MatchTiming& timing,
                             double matchElapsedS,
                             int bluePoints, int redPoints);

    // "M:SS" counting up to whole seconds (0:01 until the buzzer);
    // negative input renders "--:--".
    std::string FormatClock(double seconds);

    void DrawHud(const HudState& state);

    // Subtle banner shown below the HUD only while the driver holds Shoot.
    void DrawShootStatus(const std::string& status, bool ready);

    // Phase 2 debug readouts, kept out of the HUD. Off by default;
    // GameApp toggles it with F3.
    void DrawDebugOverlay(const std::vector<std::string>& lines);
}
