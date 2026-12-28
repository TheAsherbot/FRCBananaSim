/**
 * @file CoachStationPanel.h
 * @brief Dual-mode VR UI panels: Solo-HUD Virtual Driver Station (in-headset quad),
 *        PC Match Spectator broadcast bar, PC Competition Coach Station, and VR control tab.
 */

#pragma once

#include "Control/SimControlBoundary.h"
#include "VR/VrHostServer.h"
#include "VR/VrTypes.h"

#include <functional>
#include <string>

namespace FRCBananaSim::Renderer::UI
{
    struct VrCoachHudData
    {
        std::string robotName;
        std::string fieldName;

        // Driver Station & Transport
        bool transportConnected = false;
        std::string transportLabel = "Disconnected";
        bool dsAttached = false;
        bool dsEnabled = false;
        bool dsAutonomous = false;
        bool dsTest = false;
        bool dsEStopped = false;
        bool dsFmsAttached = false;
        double dsMatchTimeS = -1.0;
        std::string gameSpecificMessage;
        Control::AllianceStation allianceStation = Control::AllianceStation::Blue1;

        // Match & Scoring
        bool hasMatchController = false;
        bool matchRunning = false;
        double matchElapsedS = 0.0;
        std::string matchPhase = "Practice";
        int blueScore = 0;
        int redScore = 0;

        // Electrical & Physics Telemetry
        double batteryVoltage = 12.6;
        double busCurrentA = 0.0;
        bool brownedOut = false;
        double robotSpeedMps = 0.0;
        double simSpeed = 1.0;
        double simTimeS = 0.0;
        float fps = 0.0f;

        // VR & Standalone Host State
        VR::VrPresentationMode vrMode = VR::VrPresentationMode::CompetitionCoach;
        VR::PcMonitorViewMode pcViewMode = VR::PcMonitorViewMode::AutoOrbitRobot;
        VR::VrFrameTelemetry vrTelemetry{};
        VR::Net::VrHostStats hostStats{};
        bool autoFollowDsStation = true;
        bool seatedMode = false;
        float resolutionScale = 0.85f;
        int selectedStationIdx = 1; // 1..6 -> Blue1..Red3
        bool showFullPcPanelsInSolo = false;
    };

    struct VrCoachHudActions
    {
        std::function<void(bool enable)> onToggleVrSession;
        std::function<void(bool enable)> onToggleStandaloneHost;
        std::function<void(VR::VrPresentationMode)> onSetVrMode;
        std::function<void(VR::PcMonitorViewMode)> onSetPcViewMode;
        std::function<void()> onRecenterVr;
        std::function<void(int stationIdx)> onSelectStation;
        std::function<void(bool seated)> onSetSeatedMode;
        std::function<void(bool autoFollow)> onSetAutoFollowStation;
        std::function<void()> onStartMatch;
        std::function<void()> onStopMatch;
        std::function<void()> onResetField;
        std::function<void()> onClearScore;
        std::function<void()> onSpawnBall;
        std::function<void()> onResetSimulation;
    };

    /**
     * @brief Draws the compact PC broadcast overlay bar shown during Solo-HUD VR Mode
     *        so observers on the PC monitor see a clean Match / Spectator view.
     */
    void DrawPcMatchSpectatorBar(VrCoachHudData& data, const VrCoachHudActions& actions);

    /**
     * @brief Draws the high-contrast PC Coach Station dashboard shown during Competition Coach VR Mode
     *        (while the Quest headset has zero HUD).
     */
    void DrawPcCoachStationPanel(VrCoachHudData& data, const VrCoachHudActions& actions);

    /**
     * @brief Draws the virtual Driver Station HUD inside the Quest's XrCompositionLayerQuad
     *        during Solo-HUD VR Mode (interactive with Oculus Touch laser pointer).
     */
    void DrawVrSoloQuadHud(const VrCoachHudData& data, const VrCoachHudActions& actions);

    /**
     * @brief Draws the "VR & Quest" tab inside Main's main Test Station ImGui window.
     */
    void DrawVrControlTab(VrCoachHudData& data, const VrCoachHudActions& actions);
}
