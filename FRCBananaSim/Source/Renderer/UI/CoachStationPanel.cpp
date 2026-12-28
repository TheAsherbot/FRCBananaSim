/**
 * @file CoachStationPanel.cpp
 * @brief Implementation of Solo-HUD VR quad, PC Match Spectator bar, PC Coach Station, and VR tab.
 */

#include "Renderer/UI/CoachStationPanel.h"

#include <imgui/imgui.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace FRCBananaSim::Renderer::UI
{
    namespace
    {
        constexpr const char* kStationNames[6] = {
            "Blue1", "Blue2", "Blue3", "Red1", "Red2", "Red3"
        };

        constexpr const char* kPcViewLabels[5] = {
            "Auto-Orbit Robot",
            "Sideline Broadcast",
            "Overhead Tactical",
            "Free-Fly",
            "VR Left Eye Mirror"
        };

        void FormatClock(double seconds, char* buf, size_t bufSize)
        {
            const double s = std::max(0.0, seconds);
            const int total = static_cast<int>(std::floor(s));
            const int mins = total / 60;
            const int secs = total % 60;
            std::snprintf(buf, bufSize, "%d:%02d", mins, secs);
        }

        void DrawDsStatusBadge(const VrCoachHudData& d, float scale = 1.0f)
        {
            ImVec4 col(0.65f, 0.65f, 0.70f, 1.0f);
            const char* text = "DS: DISCONNECTED";
            if (d.dsEStopped)
            {
                col = ImVec4(1.0f, 0.18f, 0.18f, 1.0f);
                text = "E-STOPPED";
            }
            else if (d.dsEnabled)
            {
                col = ImVec4(0.18f, 0.95f, 0.35f, 1.0f);
                text = d.dsAutonomous ? "ENABLED - AUTO" : (d.dsTest ? "ENABLED - TEST" : "ENABLED - TELEOP");
            }
            else if (d.transportConnected || d.dsAttached)
            {
                col = ImVec4(1.0f, 0.78f, 0.18f, 1.0f);
                text = "DISABLED";
            }

            ImGui::SetWindowFontScale(scale);
            ImGui::TextColored(col, "[ %s ]", text);
            ImGui::SetWindowFontScale(1.0f);
        }
    } // namespace

    void DrawPcMatchSpectatorBar(VrCoachHudData& data, const VrCoachHudActions& actions)
    {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(vp->Pos.x + 12.0f, vp->Pos.y + 30.0f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(std::max(640.0f, vp->Size.x - 24.0f), 0.0f), ImGuiCond_Always);

        const ImGuiWindowFlags flags =
            ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
            ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
            ImGuiWindowFlags_AlwaysAutoResize;

        ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.05f, 0.06f, 0.09f, 0.84f));
        if (ImGui::Begin("##VrMatchSpectatorBar", nullptr, flags))
        {
            ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "MATCH SPECTATOR VIEW");
            ImGui::SameLine();
            ImGui::TextDisabled("|");
            ImGui::SameLine();
            DrawDsStatusBadge(data, 1.0f);

            ImGui::SameLine();
            char clockBuf[32]{};
            FormatClock(data.matchElapsedS, clockBuf, sizeof(clockBuf));
            ImGui::Text("| %s  %s  |  Blue %d - %d Red  |  %.2f V",
                data.matchPhase.c_str(), clockBuf, data.blueScore, data.redScore, data.batteryVoltage);

            ImGui::SameLine();
            ImGui::SetNextItemWidth(165.0f);
            int camIdx = static_cast<int>(data.pcViewMode);
            if (ImGui::Combo("##SpectatorCam", &camIdx, kPcViewLabels, 5))
            {
                data.pcViewMode = static_cast<VR::PcMonitorViewMode>(camIdx);
                if (actions.onSetPcViewMode) actions.onSetPcViewMode(data.pcViewMode);
            }

            ImGui::SameLine();
            if (ImGui::Button("Switch to Coach Mode (Zero VR HUD)"))
            {
                data.vrMode = VR::VrPresentationMode::CompetitionCoach;
                if (actions.onSetVrMode) actions.onSetVrMode(data.vrMode);
            }

            ImGui::SameLine();
            ImGui::Checkbox("PC Panels", &data.showFullPcPanelsInSolo);
        }
        ImGui::End();
        ImGui::PopStyleColor();
    }

    void DrawPcCoachStationPanel(VrCoachHudData& data, const VrCoachHudActions& actions)
    {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(vp->Pos.x + vp->Size.x - 430.0f, vp->Pos.y + 32.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(416.0f, 520.0f), ImGuiCond_FirstUseEver);

        if (ImGui::Begin("COACH STATION (Driver VR: Zero HUD)"))
        {
            ImGui::TextColored(ImVec4(1.0f, 0.82f, 0.25f, 1.0f),
                "COMPETITION REALISM MODE - Quest Headset HUD OFF");
            ImGui::Separator();

            DrawDsStatusBadge(data, 1.45f);
            ImGui::Text("Transport: %s  |  Station: %s",
                data.transportLabel.c_str(),
                kStationNames[std::clamp(data.selectedStationIdx - 1, 0, 5)]);

            ImGui::Spacing();
            // Big Coach Scoreboard & Timer
            char clockBuf[32]{};
            FormatClock(data.matchElapsedS, clockBuf, sizeof(clockBuf));
            ImGui::SetWindowFontScale(1.8f);
            ImGui::TextColored(ImVec4(0.30f, 0.60f, 1.0f, 1.0f), "BLUE %d", data.blueScore);
            ImGui::SameLine();
            ImGui::Text("  |  %s  |  ", clockBuf);
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(1.0f, 0.30f, 0.30f, 1.0f), "RED %d", data.redScore);
            ImGui::SetWindowFontScale(1.0f);

            ImGui::Text("Phase: %s  |  DS Match Time: %.1fs",
                data.matchPhase.c_str(), data.dsMatchTimeS);
            if (!data.gameSpecificMessage.empty())
            {
                ImGui::TextColored(ImVec4(0.85f, 0.85f, 0.3f, 1.0f),
                    "Game Data: %s", data.gameSpecificMessage.c_str());
            }

            ImGui::Separator();
            const ImVec4 battCol = data.brownedOut
                ? ImVec4(1.0f, 0.2f, 0.2f, 1.0f)
                : (data.batteryVoltage < 10.5 ? ImVec4(1.0f, 0.7f, 0.15f, 1.0f)
                                              : ImVec4(0.25f, 0.95f, 0.45f, 1.0f));
            ImGui::TextColored(battCol, "Battery: %.2f V  |  Bus: %.1f A%s",
                data.batteryVoltage, data.busCurrentA, data.brownedOut ? "  [BROWNOUT!]" : "");
            ImGui::Text("Robot Speed: %.2f m/s  |  Sim: %.2fx  |  FPS: %.0f",
                data.robotSpeedMps, data.simSpeed, data.fps);

            ImGui::Separator();
            ImGui::TextUnformatted("Coach Match Controls:");
            if (data.hasMatchController)
            {
                if (!data.matchRunning)
                {
                    if (ImGui::Button("START MATCH", ImVec2(140.0f, 34.0f)) && actions.onStartMatch)
                        actions.onStartMatch();
                }
                else
                {
                    if (ImGui::Button("STOP MATCH", ImVec2(140.0f, 34.0f)) && actions.onStopMatch)
                        actions.onStopMatch();
                }
                ImGui::SameLine();
                if (ImGui::Button("Reset Field", ImVec2(115.0f, 34.0f)) && actions.onResetField)
                    actions.onResetField();
                ImGui::SameLine();
                if (ImGui::Button("Clear Score", ImVec2(115.0f, 34.0f)) && actions.onClearScore)
                    actions.onClearScore();
            }
            if (ImGui::Button("Spawn Ball") && actions.onSpawnBall) actions.onSpawnBall();
            ImGui::SameLine();
            if (ImGui::Button("Reset Robot") && actions.onResetSimulation) actions.onResetSimulation();
            ImGui::SameLine();
            if (ImGui::Button("Recenter Driver VR") && actions.onRecenterVr) actions.onRecenterVr();

            ImGui::Separator();
            int camIdx = static_cast<int>(data.pcViewMode);
            if (ImGui::Combo("Coach Camera", &camIdx, kPcViewLabels, 5))
            {
                data.pcViewMode = static_cast<VR::PcMonitorViewMode>(camIdx);
                if (actions.onSetPcViewMode) actions.onSetPcViewMode(data.pcViewMode);
            }

            if (ImGui::Button("Switch to Solo Full-HUD VR Mode", ImVec2(-1.0f, 0.0f)))
            {
                data.vrMode = VR::VrPresentationMode::SoloFullHud;
                if (actions.onSetVrMode) actions.onSetVrMode(data.vrMode);
            }

            if (data.hostStats.running)
            {
                ImGui::Separator();
                ImGui::TextColored(ImVec4(0.35f, 0.9f, 1.0f, 1.0f),
                    "Standalone Quest Host: %u client(s) | %llu pkts",
                    data.hostStats.connectedClients,
                    static_cast<unsigned long long>(data.hostStats.deltasSent));
            }
        }
        ImGui::End();
    }

    void DrawVrSoloQuadHud(const VrCoachHudData& data, const VrCoachHudActions& actions)
    {
        const ImGuiIO& io = ImGui::GetIO();
        ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(io.DisplaySize, ImGuiCond_Always);

        const ImGuiWindowFlags flags =
            ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
            ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoBringToFrontOnFocus;

        if (ImGui::Begin(("FRC Virtual Driver Station - " + data.robotName).c_str(), nullptr, flags))
        {
            DrawDsStatusBadge(data, 1.5f);
            ImGui::SameLine();
            ImGui::TextDisabled("  |  %s  |  Station: %s",
                data.transportLabel.c_str(),
                kStationNames[std::clamp(data.selectedStationIdx - 1, 0, 5)]);

            ImGui::Separator();
            char clockBuf[32]{};
            FormatClock(data.matchElapsedS, clockBuf, sizeof(clockBuf));
            ImGui::SetWindowFontScale(1.75f);
            ImGui::TextColored(ImVec4(0.30f, 0.65f, 1.0f, 1.0f), "BLUE %d", data.blueScore);
            ImGui::SameLine();
            ImGui::Text("   |   %s (%s)   |   ", clockBuf, data.matchPhase.c_str());
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(1.0f, 0.30f, 0.30f, 1.0f), "RED %d", data.redScore);
            ImGui::SetWindowFontScale(1.0f);

            ImGui::Spacing();
            const ImVec4 battCol = data.brownedOut
                ? ImVec4(1.0f, 0.2f, 0.2f, 1.0f)
                : (data.batteryVoltage < 10.5 ? ImVec4(1.0f, 0.7f, 0.15f, 1.0f)
                                              : ImVec4(0.25f, 0.95f, 0.45f, 1.0f));
            ImGui::TextColored(battCol, "Battery: %.2f V   |   Total Bus Current: %.1f A%s",
                data.batteryVoltage, data.busCurrentA, data.brownedOut ? "  [BROWNOUT]" : "");
            ImGui::Text("Robot Speed: %.2f m/s   |   Sim Time: %.1f s   |   DS Match Time: %.1f s",
                data.robotSpeedMps, data.simTimeS, data.dsMatchTimeS);
            if (!data.gameSpecificMessage.empty())
            {
                ImGui::TextColored(ImVec4(0.95f, 0.9f, 0.3f, 1.0f),
                    "FMS Game Data: %s", data.gameSpecificMessage.c_str());
            }

            ImGui::Separator();
            ImGui::TextUnformatted("Driver Station Quick Controls (Aim with Touch Controller + Trigger):");
            if (data.hasMatchController)
            {
                if (!data.matchRunning)
                {
                    if (ImGui::Button("START MATCH", ImVec2(190.0f, 44.0f)) && actions.onStartMatch)
                        actions.onStartMatch();
                }
                else
                {
                    if (ImGui::Button("STOP MATCH", ImVec2(190.0f, 44.0f)) && actions.onStopMatch)
                        actions.onStopMatch();
                }
                ImGui::SameLine();
                if (ImGui::Button("Reset Field", ImVec2(150.0f, 44.0f)) && actions.onResetField)
                    actions.onResetField();
                ImGui::SameLine();
                if (ImGui::Button("Clear Score", ImVec2(150.0f, 44.0f)) && actions.onClearScore)
                    actions.onClearScore();
            }

            if (ImGui::Button("Spawn Ball", ImVec2(150.0f, 40.0f)) && actions.onSpawnBall)
                actions.onSpawnBall();
            ImGui::SameLine();
            if (ImGui::Button("Reset Robot", ImVec2(150.0f, 40.0f)) && actions.onResetSimulation)
                actions.onResetSimulation();
            ImGui::SameLine();
            if (ImGui::Button("Recenter View", ImVec2(170.0f, 40.0f)) && actions.onRecenterVr)
                actions.onRecenterVr();

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::TextUnformatted("Driver Station Position:");
            for (int i = 0; i < 6; ++i)
            {
                if (i > 0) ImGui::SameLine();
                const bool sel = (data.selectedStationIdx == i + 1);
                if (sel) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.55f, 0.90f, 1.0f));
                if (ImGui::Button(kStationNames[i], ImVec2(95.0f, 36.0f)) && actions.onSelectStation)
                {
                    actions.onSelectStation(i + 1);
                }
                if (sel) ImGui::PopStyleColor();
            }

            ImGui::Spacing();
            if (ImGui::Button("Hide VR HUD -> Competition Realism (Coach Mode)", ImVec2(-1.0f, 42.0f)))
            {
                if (actions.onSetVrMode) actions.onSetVrMode(VR::VrPresentationMode::CompetitionCoach);
            }
        }
        ImGui::End();
    }

    void DrawVrControlTab(VrCoachHudData& data, const VrCoachHudActions& actions)
    {
        ImGui::TextUnformatted("Oculus / Meta Quest VR (OpenXR PCVR + Standalone LAN Host)");
        ImGui::Separator();

        // 1. PCVR OpenXR Session Toggle
        if (!data.vrTelemetry.openXrBuilt)
        {
            ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.25f, 1.0f),
                "OpenXR SDK not compiled in (FRCBANANASIM_ENABLE_VR=OFF).");
        }
        else if (data.vrTelemetry.sessionActive)
        {
            ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f),
                "PCVR ACTIVE: %s (%s)",
                data.vrTelemetry.runtimeName.c_str(),
                data.vrTelemetry.systemName.c_str());
            ImGui::Text("Eye Buffer: %dx%d | Space: %s | Frame Period: %.1f ms | VR Render: %.2f ms",
                data.vrTelemetry.eyeWidth, data.vrTelemetry.eyeHeight,
                data.vrTelemetry.usingStageSpace ? "STAGE (1:1 Walking)" : "LOCAL",
                data.vrTelemetry.predictedDisplayPeriodMs,
                data.vrTelemetry.vrRenderMs);
            ImGui::Text("Head World: (%.2f, %.2f, %.2f) m | Room Stage: (%.2f, %.2f, %.2f) m",
                data.vrTelemetry.headPosWorld.x, data.vrTelemetry.headPosWorld.y, data.vrTelemetry.headPosWorld.z,
                data.vrTelemetry.headPosStage.x, data.vrTelemetry.headPosStage.y, data.vrTelemetry.headPosStage.z);

            if (ImGui::Button("Stop PCVR Session") && actions.onToggleVrSession)
                actions.onToggleVrSession(false);
            ImGui::SameLine();
            if (ImGui::Button("Recenter Standing Pose") && actions.onRecenterVr)
                actions.onRecenterVr();
        }
        else
        {
            ImGui::SliderFloat("VR Resolution Scale", &data.resolutionScale, 0.55f, 1.20f, "%.2fx");
            if (ImGui::Button("Start PCVR Session (Quest Link / Air Link / SteamVR)"))
            {
                if (actions.onToggleVrSession) actions.onToggleVrSession(true);
            }
            if (!data.vrTelemetry.lastError.empty())
            {
                ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.25f, 1.0f), "%s", data.vrTelemetry.lastError.c_str());
            }
        }

        ImGui::Separator();
        // 2. Dual Presentation Mode
        ImGui::TextUnformatted("VR HUD & Coach Presentation Mode:");
        int modeInt = static_cast<int>(data.vrMode);
        if (ImGui::RadioButton("Solo / Full-HUD VR (VR = Virtual DS HUD | PC = Match Spectator View)", &modeInt, 0))
        {
            data.vrMode = VR::VrPresentationMode::SoloFullHud;
            if (actions.onSetVrMode) actions.onSetVrMode(data.vrMode);
        }
        if (ImGui::RadioButton("Competition Realism (VR = ZERO HUD | PC = Coach Station + Full HUD)", &modeInt, 1))
        {
            data.vrMode = VR::VrPresentationMode::CompetitionCoach;
            if (actions.onSetVrMode) actions.onSetVrMode(data.vrMode);
        }

        int camIdx = static_cast<int>(data.pcViewMode);
        if (ImGui::Combo("PC Monitor Camera", &camIdx, kPcViewLabels, 5))
        {
            data.pcViewMode = static_cast<VR::PcMonitorViewMode>(camIdx);
            if (actions.onSetPcViewMode) actions.onSetPcViewMode(data.pcViewMode);
        }

        ImGui::Separator();
        // 3. Driver Station Anchor & 1:1 Walking
        ImGui::TextUnformatted("Alliance Driver Station Anchor (1:1 Human Scale):");
        if (ImGui::Checkbox("Auto-follow Driver Station alliance from HALSim", &data.autoFollowDsStation))
        {
            if (actions.onSetAutoFollowStation) actions.onSetAutoFollowStation(data.autoFollowDsStation);
        }
        int stZeroBased = std::clamp(data.selectedStationIdx - 1, 0, 5);
        if (ImGui::Combo("Driver Station Pose", &stZeroBased, kStationNames, 6))
        {
            data.selectedStationIdx = stZeroBased + 1;
            if (actions.onSelectStation) actions.onSelectStation(data.selectedStationIdx);
        }
        if (ImGui::Checkbox("Seated Mode (lock eye height to station camZM)", &data.seatedMode))
        {
            if (actions.onSetSeatedMode) actions.onSetSeatedMode(data.seatedMode);
        }
        ImGui::TextDisabled("Standing Mode uses your real physical height and 1:1 room walking via OpenXR STAGE.");

        ImGui::Separator();
        // 4. Standalone Quest LAN Host Server
        ImGui::TextUnformatted("Standalone Quest APK Host (UDP :3320 / TCP :3321):");
        if (data.hostStats.running)
        {
            ImGui::TextColored(ImVec4(0.25f, 0.9f, 1.0f, 1.0f),
                "HOST RUNNING | Connected Quest Clients: %u | Deltas Sent: %llu",
                data.hostStats.connectedClients,
                static_cast<unsigned long long>(data.hostStats.deltasSent));
            if (!data.hostStats.lastClientAddress.empty())
            {
                ImGui::Text("Last Quest IP: %s", data.hostStats.lastClientAddress.c_str());
            }
            if (ImGui::Button("Stop Standalone Quest Host") && actions.onToggleStandaloneHost)
                actions.onToggleStandaloneHost(false);
        }
        else
        {
            if (ImGui::Button("Start Standalone Quest Host") && actions.onToggleStandaloneHost)
                actions.onToggleStandaloneHost(true);
            ImGui::TextDisabled("Streams 90 Hz transforms, indicator lights, and DS/Match state to a Standalone Quest APK.");
        }
    }
}
