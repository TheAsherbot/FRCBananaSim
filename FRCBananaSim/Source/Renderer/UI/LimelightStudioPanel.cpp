/**
 * @file LimelightStudioPanel.cpp
 * @brief Implementation of the dockable Camera & Vision Preview panel for FRCBananaSim Block 10.
 */

#include "Renderer/UI/LimelightStudioPanel.h"

#include <imgui/imgui.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <shellapi.h>
#endif

namespace FRCBananaSim::Renderer::UI
{
    void LimelightStudioPanel::Draw(
        Renderer& renderer,
        Vision::VisionSystem& visionSystem,
        Vision::LimelightProfileStore& profileStore,
        const std::filesystem::path& profileStorePath,
        const std::string& robotKey,
        Vision::LimelightNT4Bridge& nt4Bridge,
        const Vision::LimelightHttpServer& httpServer,
        bool& ioNt4ServerMode,
        std::string& ioNt4Host,
        uint16_t& ioNt4Port,
        bool& ioOcclusionRaycast,
        bool* outNt4ConfigChanged)
    {
        if (!open_) return;

        if (!nt4BufSynced_)
        {
            std::snprintf(nt4HostBuf_, sizeof(nt4HostBuf_), "%s", ioNt4Host.c_str());
            nt4BufSynced_ = true;
        }

        ImGui::SetNextWindowSize(ImVec2(760.0f, 640.0f), ImGuiCond_FirstUseEver);
        if (!ImGui::Begin("Camera & Vision Preview", &open_))
        {
            ImGui::End();
            return;
        }

        // 1. NT4 Connection Mode & Controls
        const auto ntStatus = nt4Bridge.GetStatus();
        {
            ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.25f, 1.0f), "NT4 Limelight Transport");
            ImGui::SameLine();
            ImGui::TextColored(
                ntStatus.connected ? ImVec4(0.35f, 0.95f, 0.45f, 1.0f) : ImVec4(0.95f, 0.55f, 0.25f, 1.0f),
                "[%s | %s | Tables: %zu | Frames: %llu]",
                ntStatus.isServer ? "Server" : "Client",
                ntStatus.connected ? "Connected" : "Waiting",
                ntStatus.activeCameraTables,
                static_cast<unsigned long long>(ntStatus.publishedFrames));

            int modeRadio = ioNt4ServerMode ? 1 : 0;
            bool modeChanged = false;
            modeChanged |= ImGui::RadioButton("NT4 Client (127.0.0.1 -> Robot Code)", &modeRadio, 0);
            ImGui::SameLine();
            modeChanged |= ImGui::RadioButton("Standalone NT4 Server (--nt4-server)", &modeRadio, 1);
            if (modeChanged)
            {
                ioNt4ServerMode = (modeRadio == 1);
                if (outNt4ConfigChanged) *outNt4ConfigChanged = true;
            }

            if (!ioNt4ServerMode)
            {
                ImGui::SetNextItemWidth(160.0f);
                if (ImGui::InputText("Host", nt4HostBuf_, sizeof(nt4HostBuf_), ImGuiInputTextFlags_EnterReturnsTrue))
                {
                    ioNt4Host = nt4HostBuf_;
                    if (outNt4ConfigChanged) *outNt4ConfigChanged = true;
                }
                ImGui::SameLine();
            }
            int portInt = static_cast<int>(ioNt4Port);
            ImGui::SetNextItemWidth(85.0f);
            if (ImGui::InputInt("Port", &portInt, 0, 0, ImGuiInputTextFlags_EnterReturnsTrue))
            {
                ioNt4Port = static_cast<uint16_t>(std::clamp(portInt, 1024, 65535));
                if (outNt4ConfigChanged) *outNt4ConfigChanged = true;
            }
            ImGui::SameLine();
            if (ImGui::Button("Reconnect NT4"))
            {
                ioNt4Host = nt4HostBuf_;
                if (outNt4ConfigChanged) *outNt4ConfigChanged = true;
            }
            ImGui::SameLine();
            ImGui::Checkbox("Jolt Occlusion", &ioOcclusionRaycast);
        }

        // 2. SystemCore CM5 CPU Telemetry & Web UI Shortcut
        const auto cpu = visionSystem.GetCpuStats();
        {
            ImGui::Separator();
            const float loadFrac = static_cast<float>(std::clamp(cpu.totalCpuLoadPct / 100.0, 0.0, 1.0));
            const ImVec4 barCol = (loadFrac > 0.85f) ? ImVec4(0.90f, 0.25f, 0.20f, 1.0f)
                : ((loadFrac > 0.50f) ? ImVec4(0.90f, 0.72f, 0.18f, 1.0f) : ImVec4(0.24f, 0.75f, 0.42f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, barCol);
            char cpuOv[96];
            std::snprintf(cpuOv, sizeof(cpuOv), "SystemCore CM5 CPU: %.1f%% (%d USB streams, +%.1f ms tl)",
                cpu.totalCpuLoadPct, cpu.activeSystemCoreCameras, cpu.latencyPenaltyMs);
            ImGui::ProgressBar(loadFrac, ImVec2(-240.0f, 18.0f), cpuOv);
            ImGui::PopStyleColor();
            ImGui::SameLine();

            const int webPort = httpServer.BasePort() + 1 + 10 * std::max(0, selectedCamIdx_);
            const std::string webUrl = "http://127.0.0.1:" + std::to_string(webPort);
            if (httpServer.IsRunning())
            {
                if (ImGui::Button(("Open Web UI :" + std::to_string(webPort)).c_str()))
                {
#ifdef _WIN32
                    ShellExecuteA(nullptr, "open", webUrl.c_str(), nullptr, nullptr, SW_SHOWNORMAL);
#endif
                }
                if (ImGui::IsItemHovered())
                {
                    ImGui::SetTooltip("Open Limelight Web Dashboard (%s) — MJPEG on :%d, REST on :%d",
                        webUrl.c_str(),
                        httpServer.BasePort() + 10 * std::max(0, selectedCamIdx_),
                        httpServer.BasePort() + 7 + 10 * std::max(0, selectedCamIdx_));
                }
            }
            else
            {
                ImGui::TextDisabled("Web UI Off (--no-vision-web)");
            }
        }

        ImGui::Separator();

        // 3. Camera Selector + Virtual Fallback Toggle
        const auto& cams = visionSystem.GetCameras();
        if (cams.empty())
        {
            ImGui::TextWrapped("Robot sidecar defines no entries in cameras[]. Add cameras in SidecarConfigurator or enable a virtual camera for testing:");
            bool vfb = visionSystem.IsVirtualFallbackActive();
            if (ImGui::Checkbox("Enable Virtual Limelight Fallback (/limelight)", &vfb))
            {
                visionSystem.EnableVirtualFallbackCamera(vfb);
            }
            ImGui::End();
            return;
        }

        selectedCamIdx_ = std::clamp(selectedCamIdx_, 0, static_cast<int>(cams.size()) - 1);
        {
            const auto& cur = cams[static_cast<size_t>(selectedCamIdx_)];
            std::string previewLabel = cur.config.name + " [" + cur.config.cameraKind + " -> /" + cur.config.ntTableName + "]";
            ImGui::SetNextItemWidth(380.0f);
            if (ImGui::BeginCombo("Active Camera", previewLabel.c_str()))
            {
                for (size_t i = 0; i < cams.size(); ++i)
                {
                    const auto& c = cams[i];
                    std::string item = c.config.name + " [" + c.config.cameraKind
                        + (c.config.cameraKind == "driver_usb" ? "" : (" -> /" + c.config.ntTableName))
                        + "]";
                    const bool isSel = (static_cast<int>(i) == selectedCamIdx_);
                    if (ImGui::Selectable(item.c_str(), isSel)) selectedCamIdx_ = static_cast<int>(i);
                    if (isSel) ImGui::SetItemDefaultFocus();
                }
                ImGui::EndCombo();
            }
            ImGui::SameLine();
            ImGui::Checkbox("2D Detections Overlay", &showOverlay_);
        }

        const auto& st = cams[static_cast<size_t>(selectedCamIdx_)];
        const auto& r = st.result;

        // 4. Two-Column Layout: Live Preview + Optics/Telemetry
        if (ImGui::BeginTable("##CamStudioCols", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV))
        {
            ImGui::TableSetupColumn("Preview", ImGuiTableColumnFlags_WidthStretch, 1.35f);
            ImGui::TableSetupColumn("Controls", ImGuiTableColumnFlags_WidthStretch, 1.0f);
            ImGui::TableNextRow();

            // Column 0: Live GPU Preview + Crosshair & Target Quads
            ImGui::TableSetColumnIndex(0);
            const uint32_t texId = renderer.GetCameraOutputTexture(st.renderConfig.name);
            const float availW = std::max(200.0f, ImGui::GetContentRegionAvail().x);
            const float aspect = static_cast<float>(std::max(1, st.renderConfig.intrinsics.height))
                / static_cast<float>(std::max(1, st.renderConfig.intrinsics.width));
            const ImVec2 imgSize(availW, availW * aspect);
            const ImVec2 imgOrigin = ImGui::GetCursorScreenPos();

            if (texId != 0u)
            {
                ImGui::Image(reinterpret_cast<ImTextureID>(static_cast<uintptr_t>(texId)), imgSize, ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
            }
            else
            {
                ImGui::Dummy(imgSize);
                ImGui::GetWindowDrawList()->AddRectFilled(
                    imgOrigin,
                    ImVec2(imgOrigin.x + imgSize.x, imgOrigin.y + imgSize.y),
                    IM_COL32(18, 20, 26, 255));
                ImGui::GetWindowDrawList()->AddText(
                    ImVec2(imgOrigin.x + 12.0f, imgOrigin.y + 12.0f),
                    IM_COL32(200, 200, 200, 255),
                    "Waiting for offscreen camera frame...");
            }

            if (showOverlay_ && texId != 0u)
            {
                ImDrawList* dl = ImGui::GetWindowDrawList();
                const float scaleX = imgSize.x / static_cast<float>(std::max(1, st.renderConfig.intrinsics.width));
                const float scaleY = imgSize.y / static_cast<float>(std::max(1, st.renderConfig.intrinsics.height));

                // Crosshair at principal point
                const float cx = imgOrigin.x + static_cast<float>(st.renderConfig.intrinsics.cx) * scaleX;
                const float cy = imgOrigin.y + static_cast<float>(st.renderConfig.intrinsics.cy) * scaleY;
                dl->AddLine(ImVec2(cx - 10.0f, cy), ImVec2(cx + 10.0f, cy), IM_COL32(0, 230, 140, 210), 1.5f);
                dl->AddLine(ImVec2(cx, cy - 10.0f), ImVec2(cx, cy + 10.0f), IM_COL32(0, 230, 140, 210), 1.5f);

                for (const auto& ov : r.overlays)
                {
                    const ImU32 boxCol = (ov.kind == "apriltag") ? IM_COL32(50, 255, 110, 240)
                        : ((ov.kind == "detector") ? IM_COL32(255, 205, 45, 240) : IM_COL32(90, 200, 255, 240));
                    for (int k = 0; k < 4; ++k)
                    {
                        const int n = (k + 1) % 4;
                        dl->AddLine(
                            ImVec2(imgOrigin.x + static_cast<float>(ov.cornersPx[k].x) * scaleX,
                                   imgOrigin.y + static_cast<float>(ov.cornersPx[k].y) * scaleY),
                            ImVec2(imgOrigin.x + static_cast<float>(ov.cornersPx[n].x) * scaleX,
                                   imgOrigin.y + static_cast<float>(ov.cornersPx[n].y) * scaleY),
                            boxCol, 2.0f);
                    }
                    dl->AddText(
                        ImVec2(imgOrigin.x + static_cast<float>(ov.cornersPx[0].x) * scaleX,
                               imgOrigin.y + static_cast<float>(ov.cornersPx[0].y) * scaleY - 14.0f),
                        boxCol, ov.label.c_str());
                }
            }

            // Telemetry bar below image
            ImGui::Text("tv=%.0f  tx=%.2f deg  ty=%.2f deg  ta=%.2f%%  tid=%.0f  cl=%.1f ms  tl=%.1f ms  FPS=%.1f",
                r.tv, r.tx, r.ty, r.ta, r.tid, r.cl, r.tl, st.effectiveFps);
            if (r.botpose_wpiblue.size() >= 6)
            {
                ImGui::Text("MT1 botpose_wpiblue: (%.2f, %.2f, %.2f) m  yaw=%.1f deg",
                    r.botpose_wpiblue[0], r.botpose_wpiblue[1], r.botpose_wpiblue[2], r.botpose_wpiblue[5]);
            }
            if (r.botpose_orb_wpiblue.size() >= 6)
            {
                ImGui::Text("MT2 botpose_orb_wpiblue: (%.2f, %.2f, %.2f) m  yaw=%.1f deg",
                    r.botpose_orb_wpiblue[0], r.botpose_orb_wpiblue[1], r.botpose_orb_wpiblue[2], r.botpose_orb_wpiblue[5]);
            }

            // Column 1: Live Runtime Overrides (saved to limelight_profiles.json, never sidecar.json)
            ImGui::TableSetColumnIndex(1);
            ImGui::TextDisabled("Live Profile Tuning (limelight_profiles.json)");
            ImGui::Text("Kind: %s | Preset: %s", st.config.cameraKind.c_str(), st.config.hardwarePreset.c_str());
            ImGui::Text("Resolution: %ux%u | Shutter: %s",
                st.config.intrinsics.widthPx, st.config.intrinsics.heightPx, st.config.optics.shutterMode.c_str());

            int pipeVal = st.config.activePipeline;
            float expVal = static_cast<float>(st.config.optics.exposureTimeMs);
            float gainVal = static_cast<float>(st.config.optics.gain);
            float blackVal = static_cast<float>(st.config.optics.blackLevel);
            float noiseVal = static_cast<float>(st.config.optics.sensorNoiseStdDev);
            float bloomVal = static_cast<float>(st.config.optics.bloomIntensity);
            bool rollMode = (st.config.optics.shutterMode == "rolling");

            bool patchDirty = false;
            patchDirty |= ImGui::SliderInt("Active Pipeline", &pipeVal, 0, 9);
            patchDirty |= ImGui::SliderFloat("Exposure (ms)", &expVal, 0.25f, 33.0f, "%.2f");
            patchDirty |= ImGui::SliderFloat("Gain", &gainVal, 0.25f, 16.0f, "%.2f");
            patchDirty |= ImGui::SliderFloat("Black Level", &blackVal, 0.0f, 0.2f, "%.4f");
            patchDirty |= ImGui::SliderFloat("Sensor Noise", &noiseVal, 0.0f, 0.1f, "%.4f");
            patchDirty |= ImGui::SliderFloat("Bloom", &bloomVal, 0.0f, 1.0f, "%.2f");
            patchDirty |= ImGui::Checkbox("Rolling Shutter", &rollMode);

            if (patchDirty)
            {
                nlohmann::json patch;
                patch["activePipeline"] = pipeVal;
                patch["exposureTimeMs"] = static_cast<double>(expVal);
                patch["gain"] = static_cast<double>(gainVal);
                patch["blackLevel"] = static_cast<double>(blackVal);
                patch["sensorNoiseStdDev"] = static_cast<double>(noiseVal);
                patch["bloomIntensity"] = static_cast<double>(bloomVal);
                patch["shutterMode"] = rollMode ? "rolling" : "global";
                visionSystem.ApplyConfigJsonPatch(
                    static_cast<size_t>(selectedCamIdx_),
                    patch.dump(),
                    profileStore,
                    profileStorePath,
                    robotKey);
            }

            ImGui::Spacing();
            if (ImGui::Button("Reset to Sidecar Defaults", ImVec2(-1.0f, 0.0f)))
            {
                visionSystem.ResetCameraToSidecarDefaults(
                    static_cast<size_t>(selectedCamIdx_),
                    profileStore,
                    profileStorePath,
                    robotKey);
                statusBanner_ = "Reset overrides for " + st.config.name + " to sidecar.json defaults.";
            }
            if (!statusBanner_.empty())
            {
                ImGui::TextWrapped("%s", statusBanner_.c_str());
            }

            ImGui::EndTable();
        }

        ImGui::End();
    }
}
