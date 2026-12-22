/**
 * @file LimelightStudioPanel.cpp
 * @brief Implementation of the 3-tab Block 11 Limelight & Camera Vision Studio.
 */

#include "Renderer/UI/LimelightStudioPanel.h"
#include "Vision/OnnxObjectDetector.h"

#include <glad/glad.h>
#include <imgui/imgui.h>
#include <implot.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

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
    namespace
    {
        void HelpTooltip(const char* text)
        {
            ImGui::SameLine();
            ImGui::TextDisabled("(?)");
            if (ImGui::IsItemHovered())
            {
                ImGui::BeginTooltip();
                ImGui::PushTextWrapPos(320.0f);
                ImGui::TextUnformatted(text);
                ImGui::PopTextWrapPos();
                ImGui::EndTooltip();
            }
        }
    } // namespace

    LimelightStudioPanel::~LimelightStudioPanel()
    {
        ReleaseDebugMaskTexture();
    }

    void LimelightStudioPanel::ReleaseDebugMaskTexture()
    {
        if (maskTexId_ != 0)
        {
            const GLuint t = static_cast<GLuint>(maskTexId_);
            glDeleteTextures(1, &t);
            maskTexId_ = 0;
            maskTexW_ = 0;
            maskTexH_ = 0;
        }
    }

    void LimelightStudioPanel::UploadDebugMaskTexture(const std::vector<uint8_t>& rgba, int width, int height)
    {
        if (width <= 0 || height <= 0 || rgba.size() < static_cast<size_t>(width) * height * 4u) return;
        if (maskTexId_ == 0)
        {
            GLuint t = 0;
            glGenTextures(1, &t);
            maskTexId_ = static_cast<uint32_t>(t);
            glBindTexture(GL_TEXTURE_2D, t);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        }
        else
        {
            glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(maskTexId_));
        }

        // Flip top-to-bottom RGBA to OpenGL bottom-to-top or just draw with UV (0,0)-(1,1) directly!
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        if (maskTexW_ != width || maskTexH_ != height)
        {
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
            maskTexW_ = width;
            maskTexH_ = height;
        }
        else
        {
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
        }
        glBindTexture(GL_TEXTURE_2D, 0);
    }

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
        Vision::VisionPipelineMode& ioVisionMode,
        Vision::VisionThreadingMode& ioThreadingMode,
        bool* outNt4ConfigChanged)
    {
        if (!open_) return;

        if (!nt4BufSynced_)
        {
            std::snprintf(nt4HostBuf_, sizeof(nt4HostBuf_), "%s", ioNt4Host.c_str());
            nt4BufSynced_ = true;
        }

        ImGui::SetNextWindowSize(ImVec2(880.0f, 700.0f), ImGuiCond_FirstUseEver);
        if (!ImGui::Begin("Camera & Vision Studio (Block 11)", &open_))
        {
            ImGui::End();
            return;
        }

        const auto cams = visionSystem.SnapshotCameras();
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
            ImGui::SetNextItemWidth(340.0f);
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
            }
            else
            {
                ImGui::TextDisabled("Web UI Off (--no-vision-web)");
            }
        }

        // Vision pipeline fidelity / performance mode selector
        {
            static constexpr const char* kVisionModeLabels[] = {
                "Fast (Analytical Ground Truth)",
                "Hybrid (Raycast + Analytical)",
                "Vision Only (Real Pixels)"
            };
            int vMode = std::clamp(static_cast<int>(ioVisionMode), 0, 2);
            ImGui::SetNextItemWidth(260.0f);
            if (ImGui::Combo("Vision Mode", &vMode, kVisionModeLabels, 3))
            {
                ioVisionMode = static_cast<Vision::VisionPipelineMode>(vMode);
            }
            ImGui::SameLine();
            HelpTooltip(
                "Fast: Analytical ground-truth pose/targets, zero GL render, zero detector, no occlusion raycast.\n"
                "Hybrid: Jolt physics raycast per AprilTag/piece + analytical pose solve, zero GL render, zero detector.\n"
                "Vision Only: Async GPU offscreen optics render + PBO readback + real AprilTag/Color/ONNX pipeline.");

            static constexpr const char* kThreadingModeLabels[] = {
                "Multithreaded (Async Worker)",
                "Main Thread Only (Async GPU, No Worker)"
            };
            int tMode = (ioThreadingMode == Vision::VisionThreadingMode::MainThreadOnly) ? 1 : 0;
            ImGui::SetNextItemWidth(260.0f);
            if (ImGui::Combo("Limelight Threading", &tMode, kThreadingModeLabels, 2))
            {
                ioThreadingMode = (tMode == 1)
                    ? Vision::VisionThreadingMode::MainThreadOnly
                    : Vision::VisionThreadingMode::Multithreaded;
            }
            ImGui::SameLine();
            HelpTooltip(
                "Multithreaded (default): Async PBO readback + background Vision worker thread (apriltag nthreads=2) + async MJPEG.\n"
                "Main Thread Only: Async GPU submit while physics continues; non-blocking PBO collect + single-threaded solve on the main thread (zero worker threads).");
        }

        // Limelight power: every camera starts inactive; turn each one on individually.
        ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.25f, 1.0f), "Limelights (start inactive):");
        for (size_t i = 0; i < cams.size(); ++i)
        {
            const auto& c = cams[i];
            ImGui::PushID(static_cast<int>(i));
            ImGui::TextColored(
                c.runtimeActive ? ImVec4(0.35f, 0.95f, 0.45f, 1.0f) : ImVec4(0.95f, 0.55f, 0.25f, 1.0f),
                "%s: %s", c.config.name.c_str(), c.runtimeActive ? "ON" : "OFF");
            ImGui::SameLine();
            if (ImGui::Button(c.runtimeActive ? "Turn Off" : "Turn On"))
            {
                visionSystem.SetCameraActive(i, !c.runtimeActive);
                selectedCamIdx_ = static_cast<int>(i);
            }
            if (i + 1 < cams.size() && (i % 3) != 2) ImGui::SameLine();
            ImGui::PopID();
        }
        HelpTooltip("Inactive Limelights do not render, detect, or publish (one cleared tv=0 state is sent so robot code sees no stale pose). Power state is not saved; every sim start begins with all Limelights off.");

        const auto st = cams[static_cast<size_t>(selectedCamIdx_)];
        const auto& r = st.result;

        // SystemCore CM5 CPU bar
        const auto cpu = visionSystem.GetCpuStats();
        {
            const float loadFrac = static_cast<float>(std::clamp(cpu.totalCpuLoadPct / 100.0, 0.0, 1.0));
            const ImVec4 barCol = (loadFrac > 0.85f) ? ImVec4(0.90f, 0.25f, 0.20f, 1.0f)
                : ((loadFrac > 0.50f) ? ImVec4(0.90f, 0.72f, 0.18f, 1.0f) : ImVec4(0.24f, 0.75f, 0.42f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, barCol);
            char cpuOv[112];
            std::snprintf(cpuOv, sizeof(cpuOv), "SystemCore CM5 CPU: %.1f%% (%d USB streams, +%.1f ms tl) | Sensor %.0f -> Cap %.1f -> Out %.1f FPS",
                cpu.totalCpuLoadPct, cpu.activeSystemCoreCameras, cpu.latencyPenaltyMs,
                st.sensorFps, st.effectiveFps, r.actualPublishFps);
            ImGui::ProgressBar(loadFrac, ImVec2(-1.0f, 18.0f), cpuOv);
            ImGui::PopStyleColor();
        }

        const Robot::Schema::VisionPipelineConfig* activePipe = nullptr;
        for (const auto& p : st.config.pipelines)
        {
            if (p.index == st.config.activePipeline) { activePipe = &p; break; }
        }
        if (!activePipe && !st.config.pipelines.empty()) activePipe = &st.config.pipelines[0];
        const int activePipeSlot = activePipe ? activePipe->index : st.config.activePipeline;

        if (syncedCamForBuf_ != selectedCamIdx_ || syncedPipeSlot_ != activePipeSlot)
        {
            std::snprintf(onnxModelBuf_, sizeof(onnxModelBuf_), "%s", activePipe ? activePipe->modelPath.c_str() : "");
            std::snprintf(onnxLabelsBuf_, sizeof(onnxLabelsBuf_), "%s", activePipe ? activePipe->labelsPath.c_str() : "");
            syncedCamForBuf_ = selectedCamIdx_;
            syncedPipeSlot_ = activePipeSlot;
        }

        // Enable debug binary mask capture only when Tab 2 mask preview is toggled on
        visionSystem.SetGenerateDebugMask(static_cast<size_t>(selectedCamIdx_), showBinaryMaskPreview_);

        if (ImGui::BeginTabBar("##LimelightStudioTabs"))
        {
            // ================================================================
            // TAB 1: Live Preview & Telemetry
            // ================================================================
            if (ImGui::BeginTabItem("Live Preview & Telemetry"))
            {
                const auto ntStatus = nt4Bridge.GetStatus();
                ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.25f, 1.0f), "NT4 Transport:");
                ImGui::SameLine();
                ImGui::TextColored(
                    ntStatus.connected ? ImVec4(0.35f, 0.95f, 0.45f, 1.0f) : ImVec4(0.95f, 0.55f, 0.25f, 1.0f),
                    "[%s | %s | Tables: %zu | Frames: %llu]",
                    ntStatus.isServer ? "Server" : "Client",
                    ntStatus.connected ? "Connected" : "Waiting",
                    ntStatus.activeCameraTables,
                    static_cast<unsigned long long>(ntStatus.publishedFrames));
                ImGui::SameLine();
                if (st.hasRobotOrientation)
                {
                    ImGui::TextColored(ImVec4(0.25f, 0.95f, 0.45f, 1.0f), " | [MT2 IMU Ready: %.1f deg]", st.robotOrientationSet[0]);
                }
                else
                {
                    ImGui::TextColored(ImVec4(0.95f, 0.65f, 0.20f, 1.0f), " | [No MT2 IMU: robot_orientation_set]");
                }
                HelpTooltip("MegaTag2 (botpose_orb*) uses robot_orientation_set from your robot code. Connect robot code or publish yaw to enable orientation-locked MT2.");

                int modeRadio = ioNt4ServerMode ? 1 : 0;
                bool modeChanged = false;
                modeChanged |= ImGui::RadioButton("NT4 Client (127.0.0.1)", &modeRadio, 0);
                ImGui::SameLine();
                modeChanged |= ImGui::RadioButton("Standalone NT4 Server (--nt4-server)", &modeRadio, 1);
                if (modeChanged)
                {
                    ioNt4ServerMode = (modeRadio == 1);
                    if (outNt4ConfigChanged) *outNt4ConfigChanged = true;
                }

                if (!ioNt4ServerMode)
                {
                    ImGui::SameLine();
                    ImGui::SetNextItemWidth(130.0f);
                    if (ImGui::InputText("Host", nt4HostBuf_, sizeof(nt4HostBuf_), ImGuiInputTextFlags_EnterReturnsTrue))
                    {
                        ioNt4Host = nt4HostBuf_;
                        if (outNt4ConfigChanged) *outNt4ConfigChanged = true;
                    }
                }
                ImGui::SameLine();
                int portInt = static_cast<int>(ioNt4Port);
                ImGui::SetNextItemWidth(70.0f);
                if (ImGui::InputInt("Port", &portInt, 0, 0, ImGuiInputTextFlags_EnterReturnsTrue))
                {
                    ioNt4Port = static_cast<uint16_t>(std::clamp(portInt, 1024, 65535));
                    if (outNt4ConfigChanged) *outNt4ConfigChanged = true;
                }
                ImGui::SameLine();
                if (ImGui::Button("Reconnect"))
                {
                    ioNt4Host = nt4HostBuf_;
                    if (outNt4ConfigChanged) *outNt4ConfigChanged = true;
                }

                ImGui::Checkbox("2D Detections Overlay", &showOverlay_);
                ImGui::SameLine();
                ImGui::Checkbox("3D Ghost Robot Pose", &showGhostPose_);
                HelpTooltip("Renders cyan (MT1) and green (MT2) wireframe robot silhouettes in the 3D arena viewport.");

                const uint32_t texId = (st.runtimeActive && (ioVisionMode == Vision::VisionPipelineMode::VisionOnly || st.config.cameraKind == "driver_usb"))
                    ? renderer.GetCameraOutputTexture(st.renderConfig.name)
                    : 0u;
                if (!st.runtimeActive)
                {
                    ImGui::TextColored(ImVec4(0.95f, 0.55f, 0.25f, 1.0f),
                        "%s is OFF (inactive). Press Turn On above to start capture/detect/publish.", st.config.name.c_str());
                }
                else if (ioVisionMode != Vision::VisionPipelineMode::VisionOnly && st.config.cameraKind != "driver_usb")
                {
                    ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f),
                        "%s running in %s mode (zero GL pixel render).",
                        st.config.name.c_str(),
                        ioVisionMode == Vision::VisionPipelineMode::FastAnalytical ? "Fast (Analytical)" : "Hybrid (Raycast + Analytical)");
                }
                const float availW = std::max(240.0f, ImGui::GetContentRegionAvail().x);
                const float aspect = static_cast<float>(std::max(1, st.renderConfig.intrinsics.height))
                    / static_cast<float>(std::max(1, st.renderConfig.intrinsics.width));
                const float previewW = std::min(availW, 640.0f);
                const ImVec2 imgSize(previewW, previewW * aspect);
                const ImVec2 imgOrigin = ImGui::GetCursorScreenPos();

                if (texId != 0u)
                {
                    ImGui::Image(reinterpret_cast<ImTextureID>(static_cast<uintptr_t>(texId)), imgSize, ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
                }
                else
                {
                    ImGui::Dummy(imgSize);
                    ImGui::GetWindowDrawList()->AddRectFilled(
                        imgOrigin, ImVec2(imgOrigin.x + imgSize.x, imgOrigin.y + imgSize.y), IM_COL32(18, 20, 26, 255));
                }

                if (showOverlay_ && texId != 0u)
                {
                    ImDrawList* dl = ImGui::GetWindowDrawList();
                    const float scaleX = imgSize.x / static_cast<float>(std::max(1, st.renderConfig.intrinsics.width));
                    const float scaleY = imgSize.y / static_cast<float>(std::max(1, st.renderConfig.intrinsics.height));

                    const float cx = imgOrigin.x + static_cast<float>(st.renderConfig.intrinsics.cx) * scaleX;
                    const float cy = imgOrigin.y + static_cast<float>(st.renderConfig.intrinsics.cy) * scaleY;
                    dl->AddLine(ImVec2(cx - 10.0f, cy), ImVec2(cx + 10.0f, cy), IM_COL32(0, 230, 140, 210), 1.5f);
                    dl->AddLine(ImVec2(cx, cy - 10.0f), ImVec2(cx, cy + 10.0f), IM_COL32(0, 230, 140, 210), 1.5f);

                    for (const auto& ov : r.overlays)
                    {
                        const ImU32 boxCol = (ov.kind == "apriltag") ? IM_COL32(50, 255, 110, 240)
                            : ((ov.kind == "detector" || ov.kind == "classifier") ? IM_COL32(255, 205, 45, 240) : IM_COL32(90, 200, 255, 240));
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

                ImGui::Text("tv=%.0f  tx=%.2f deg  ty=%.2f deg  ta=%.2f%%  tid=%.0f  tclass=%s",
                    r.tv, r.tx, r.ty, r.ta, r.tid, r.tclass.empty() ? "-" : r.tclass.c_str());
                ImGui::Text("Latency Ring: cl=%.1f ms  tl=%.1f ms  jitter=%+.1f ms  dropped=%llu  cap=%.1f Hz  out=%.1f Hz",
                    r.cl, r.tl, r.jitterSampleMs, static_cast<unsigned long long>(r.droppedFramesTotal),
                    st.effectiveFps, r.actualPublishFps);

                if (r.hasGtError)
                {
                    ImGui::TextColored(ImVec4(0.45f, 0.90f, 1.0f, 1.0f),
                        "GT Error -> MT1: %.2f cm, %.2f deg  |  MT2: %.2f cm, %.2f deg",
                        r.gtMt1ErrorPosM * 100.0, r.gtMt1ErrorYawDeg,
                        r.gtMt2ErrorPosM * 100.0, r.gtMt2ErrorYawDeg);
                }
                if (r.botpose_wpiblue.size() >= 6)
                {
                    ImGui::Text("MT1 botpose_wpiblue: (%.3f, %.3f, %.3f) m  yaw=%.2f deg",
                        r.botpose_wpiblue[0], r.botpose_wpiblue[1], r.botpose_wpiblue[2], r.botpose_wpiblue[5]);
                }
                if (r.botpose_orb_wpiblue.size() >= 6)
                {
                    ImGui::Text("MT2 botpose_orb_wpiblue: (%.3f, %.3f, %.3f) m  yaw=%.2f deg",
                        r.botpose_orb_wpiblue[0], r.botpose_orb_wpiblue[1], r.botpose_orb_wpiblue[2], r.botpose_orb_wpiblue[5]);
                }
                ImGui::EndTabItem();
            }

            // ================================================================
            // TAB: Camera Visuals (per-camera tier + post/optics tuning)
            // ================================================================
            if (ImGui::BeginTabItem("Camera Visuals"))
            {
                // Live preview pinned above the controls: same output texture the
                // detector reads, so slider changes are visible on the next capture
                // without switching tabs. Controls scroll in a child region below.
                {
                    const float availW = std::max(240.0f, ImGui::GetContentRegionAvail().x);
                    const float availH = std::max(200.0f, ImGui::GetContentRegionAvail().y);
                    const float aspect = static_cast<float>(std::max(1, st.renderConfig.intrinsics.height))
                        / static_cast<float>(std::max(1, st.renderConfig.intrinsics.width));
                    float previewW = std::min(availW, 640.0f);
                    float previewH = previewW * aspect;
                    const float maxPreviewH = availH * 0.45f;
                    if (previewH > maxPreviewH)
                    {
                        previewH = maxPreviewH;
                        previewW = previewH / aspect;
                    }
                    const ImVec2 imgSize(previewW, previewH);
                    const float indent = std::max(0.0f, (availW - previewW) * 0.5f);
                    if (indent > 0.0f) ImGui::SetCursorPosX(ImGui::GetCursorPosX() + indent);
                    const ImVec2 imgOrigin = ImGui::GetCursorScreenPos();
                    const uint32_t texId = st.runtimeActive ? renderer.GetCameraOutputTexture(st.renderConfig.name) : 0u;
                    if (texId != 0u)
                    {
                        ImGui::Image(reinterpret_cast<ImTextureID>(static_cast<uintptr_t>(texId)), imgSize, ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
                    }
                    else
                    {
                        ImGui::Dummy(imgSize);
                        ImGui::GetWindowDrawList()->AddRectFilled(
                            imgOrigin, ImVec2(imgOrigin.x + imgSize.x, imgOrigin.y + imgSize.y), IM_COL32(18, 20, 26, 255));
                        const char* msg = st.runtimeActive ? "Waiting for first capture..." : "Limelight is OFF";
                        const ImVec2 textSize = ImGui::CalcTextSize(msg);
                        ImGui::GetWindowDrawList()->AddText(
                            ImVec2(imgOrigin.x + (imgSize.x - textSize.x) * 0.5f,
                                   imgOrigin.y + (imgSize.y - textSize.y) * 0.5f - 14.0f),
                            IM_COL32(240, 160, 80, 255), msg);
                        if (!st.runtimeActive)
                        {
                            const float btnW = 110.0f;
                            ImGui::SetCursorScreenPos(ImVec2(imgOrigin.x + (imgSize.x - btnW) * 0.5f,
                                                              imgOrigin.y + imgSize.y * 0.5f + 6.0f));
                            if (ImGui::Button("Turn On##VisualsPreview", ImVec2(btnW, 0.0f)))
                                visionSystem.SetCameraActive(static_cast<size_t>(selectedCamIdx_), true);
                            ImGui::SetCursorScreenPos(ImVec2(imgOrigin.x, imgOrigin.y + imgSize.y + 4.0f));
                        }
                    }
                }
                ImGui::BeginChild("##CameraVisualsControls", ImVec2(0.0f, 0.0f), false);
                ImGui::TextWrapped("Per-camera visuals for %s, saved to limelight_profiles.json (sidecar untouched). "
                    "Preview shows the exact output texture the detector reads. Default = Follow Main with the "
                    "full HDR optics chain, exactly as before.", st.config.name.c_str());

                auto vis = st.visual; // defaults when has=false
                bool visDirty = false;
                float expVal = static_cast<float>(st.config.optics.exposureTimeMs);
                float gainVal = static_cast<float>(st.config.optics.gain);
                float blackVal = static_cast<float>(st.config.optics.blackLevel);
                float noiseVal = static_cast<float>(st.config.optics.sensorNoiseStdDev);
                float bloomIntVal = static_cast<float>(st.config.optics.bloomIntensity);
                bool rollMode = (st.config.optics.shutterMode == "rolling");
                float rollMs = static_cast<float>(st.config.optics.rollingShutterReadoutS * 1000.0);
                bool sensorDirty = false;

                const char* tierLabels[] = { "Follow Main (default)", "Ultra", "High", "Medium", "Legacy (cheap LDR)", "Diagnostic Clay" };
                int tierIdx = vis.tierOverride + 1; // -1 -> 0
                if (ImGui::Combo("Render Tier", &tierIdx, tierLabels, 6))
                {
                    vis.tierOverride = tierIdx - 1;
                    visDirty = true;
                }
                HelpTooltip("Follow Main renders the camera at the main viewport tier through the full HDR optics chain. "
                    "Legacy renders cheap LDR geometry straight to the output: no HDR, bloom, motion blur, distortion, or noise passes.");
                ImGui::SameLine();
                if (ImGui::Button("Reset Visuals to Default"))
                {
                    nlohmann::json patch;
                    patch["resetVisual"] = true;
                    std::string err;
                    visionSystem.ApplyConfigJsonPatch(static_cast<size_t>(selectedCamIdx_), patch.dump(),
                        profileStore, profileStorePath, robotKey, &err);
                    statusBanner_ = err.empty() ? "Camera visuals reset to default." : err;
                }

                const bool legacy = (vis.tierOverride == static_cast<int>(RenderFidelityTier::LowLegacy));
                auto gated = [&](bool disabled, const char* reason, auto&& draw) {
                    if (disabled) ImGui::BeginDisabled();
                    ImGui::BeginGroup();
                    draw();
                    ImGui::EndGroup();
                    if (disabled)
                    {
                        ImGui::EndDisabled();
                        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", reason);
                    }
                };
                const char* legacyReason = "Legacy camera mode skips the HDR/optics passes, so this does nothing. Choose another tier to edit.";

                ImGui::SeparatorText("Exposure & Sensor");
                gated(legacy, legacyReason, [&] {
                    sensorDirty |= ImGui::SliderFloat("Exposure (ms)", &expVal, 0.25f, 33.0f, "%.2f");
                    sensorDirty |= ImGui::SliderFloat("Gain", &gainVal, 0.25f, 16.0f, "%.2f");
                    sensorDirty |= ImGui::SliderFloat("Black Level", &blackVal, 0.0f, 0.2f, "%.4f");
                    visDirty |= ImGui::Checkbox("Auto-Normalize Exposure", &vis.autoNormalizeExposure);
                });
                gated(legacy || !vis.autoNormalizeExposure, legacy ? legacyReason
                    : "Reference exposure only applies while Auto-Normalize Exposure is on.", [&] {
                    float refMs = static_cast<float>(vis.referenceExposureMs);
                    if (ImGui::SliderFloat("Reference Exposure (ms)", &refMs, 0.25f, 33.0f, "%.2f"))
                    { vis.referenceExposureMs = refMs; visDirty = true; }
                });
                gated(legacy, legacyReason, [&] {
                    float compEv = static_cast<float>(vis.exposureCompensationEv);
                    if (ImGui::SliderFloat("Exposure Compensation (EV)", &compEv, -4.0f, 4.0f, "%.2f"))
                    { vis.exposureCompensationEv = compEv; visDirty = true; }
                    sensorDirty |= ImGui::SliderFloat("Sensor Noise", &noiseVal, 0.0f, 0.1f, "%.4f");
                    float shot = static_cast<float>(vis.shotNoiseStrength);
                    if (ImGui::SliderFloat("Shot Noise", &shot, 0.0f, 0.1f, "%.4f"))
                    { vis.shotNoiseStrength = shot; visDirty = true; }
                    visDirty |= ImGui::Checkbox("Monochrome Noise", &vis.monochromeNoise);
                });

                ImGui::SeparatorText("Post Processing");
                gated(legacy, legacyReason, [&] {
                    visDirty |= ImGui::Checkbox("Bloom", &vis.bloomEnabled);
                });
                gated(legacy || !vis.bloomEnabled, legacy ? legacyReason : "Bloom is off.", [&] {
                    float thr = static_cast<float>(vis.bloomThreshold);
                    if (ImGui::SliderFloat("Bloom Threshold", &thr, 0.0f, 4.0f, "%.2f"))
                    { vis.bloomThreshold = thr; visDirty = true; }
                    sensorDirty |= ImGui::SliderFloat("Bloom Intensity", &bloomIntVal, 0.0f, 1.0f, "%.2f");
                });
                gated(legacy, legacyReason, [&] {
                    const char* toneLabels[] = { "ACES Filmic", "AgX", "Reinhard", "Neutral (Uncharted2)", "Linear (Off)" };
                    visDirty |= ImGui::Combo("Tone Mapping", &vis.toneMapMode, toneLabels, 5);
                    float gamma = static_cast<float>(vis.gamma);
                    if (ImGui::SliderFloat("Gamma", &gamma, 0.5f, 3.5f, "%.2f"))
                    { vis.gamma = gamma; visDirty = true; }
                });

                ImGui::SeparatorText("Optics");
                gated(legacy, legacyReason, [&] {
                    visDirty |= ImGui::Checkbox("Lens Distortion", &vis.enableDistortion);
                    visDirty |= ImGui::Checkbox("Motion Blur", &vis.enableMotionBlur);
                });
                gated(legacy || !vis.enableMotionBlur, legacy ? legacyReason : "Motion blur is off.", [&] {
                    visDirty |= ImGui::SliderInt("Motion Blur Samples", &vis.motionBlurSamples, 1, 32);
                });
                gated(legacy, legacyReason, [&] {
                    sensorDirty |= ImGui::Checkbox("Rolling Shutter", &rollMode);
                });
                gated(legacy || !rollMode, legacy ? legacyReason : "Rolling shutter is off (global shutter).", [&] {
                    sensorDirty |= ImGui::SliderFloat("Rolling Readout (ms)", &rollMs, 0.0f, 50.0f, "%.1f");
                });

                if (visDirty || sensorDirty)
                {
                    nlohmann::json patch;
                    if (visDirty)
                    {
                        patch["visual"] = {
                            { "tierOverride", vis.tierOverride },
                            { "autoNormalizeExposure", vis.autoNormalizeExposure },
                            { "referenceExposureMs", vis.referenceExposureMs },
                            { "exposureCompensationEv", vis.exposureCompensationEv },
                            { "shotNoiseStrength", vis.shotNoiseStrength },
                            { "monochromeNoise", vis.monochromeNoise },
                            { "bloomEnabled", vis.bloomEnabled },
                            { "bloomThreshold", vis.bloomThreshold },
                            { "toneMapMode", vis.toneMapMode },
                            { "gamma", vis.gamma },
                            { "enableDistortion", vis.enableDistortion },
                            { "enableMotionBlur", vis.enableMotionBlur },
                            { "motionBlurSamples", vis.motionBlurSamples }
                        };
                    }
                    if (sensorDirty)
                    {
                        patch["exposureTimeMs"] = static_cast<double>(expVal);
                        patch["gain"] = static_cast<double>(gainVal);
                        patch["blackLevel"] = static_cast<double>(blackVal);
                        patch["sensorNoiseStdDev"] = static_cast<double>(noiseVal);
                        patch["bloomIntensity"] = static_cast<double>(bloomIntVal);
                        patch["shutterMode"] = rollMode ? "rolling" : "global";
                        patch["rollingShutterReadoutS"] = static_cast<double>(rollMs) / 1000.0;
                    }
                    std::string err;
                    visionSystem.ApplyConfigJsonPatch(static_cast<size_t>(selectedCamIdx_), patch.dump(),
                        profileStore, profileStorePath, robotKey, &err);
                    if (!err.empty()) statusBanner_ = err;
                }
                ImGui::EndChild();
                ImGui::EndTabItem();
            }

            // ================================================================
            // TAB 2: Pipeline & Latency Tuning
            // ================================================================
            if (ImGui::BeginTabItem("Pipeline & Latency Tuning"))
            {
                if (ImGui::BeginTable("##PipeTuningCols", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV))
                {
                    ImGui::TableSetupColumn("Preview", ImGuiTableColumnFlags_WidthStretch, 1.15f);
                    ImGui::TableSetupColumn("Controls", ImGuiTableColumnFlags_WidthStretch, 1.0f);
                    ImGui::TableNextRow();

                    ImGui::TableSetColumnIndex(0);
                    ImGui::Checkbox("Live Binary HSV Mask Preview", &showBinaryMaskPreview_);
                    HelpTooltip("Shows the thresholded + eroded/dilated binary mask computed from rendered camera pixels (for color/fallback pipelines).");

                    uint32_t dispTex = st.runtimeActive ? renderer.GetCameraOutputTexture(st.renderConfig.name) : 0u;
                    bool flipUv = true;
                    if (showBinaryMaskPreview_)
                    {
                        std::vector<uint8_t> maskRgba;
                        int mw = 0, mh = 0;
                        if (visionSystem.CopyDebugMaskRgba(static_cast<size_t>(selectedCamIdx_), mw, mh, maskRgba))
                        {
                            UploadDebugMaskTexture(maskRgba, mw, mh);
                            if (maskTexId_ != 0)
                            {
                                dispTex = maskTexId_;
                                flipUv = false; // CPU mask buffer is already top-to-bottom
                            }
                        }
                    }

                    const float availW = std::max(200.0f, ImGui::GetContentRegionAvail().x);
                    const float aspect = static_cast<float>(std::max(1, st.renderConfig.intrinsics.height))
                        / static_cast<float>(std::max(1, st.renderConfig.intrinsics.width));
                    const ImVec2 imgSize(availW, availW * aspect);
                    if (dispTex != 0u)
                    {
                        ImGui::Image(
                            reinterpret_cast<ImTextureID>(static_cast<uintptr_t>(dispTex)),
                            imgSize,
                            flipUv ? ImVec2(0.0f, 1.0f) : ImVec2(0.0f, 0.0f),
                            flipUv ? ImVec2(1.0f, 0.0f) : ImVec2(1.0f, 1.0f));
                    }
                    else
                    {
                        ImGui::Dummy(imgSize);
                    }

                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextDisabled("Saved non-destructively to limelight_profiles.json");
                    ImGui::Text("Preset: %s | Cap: %.1f Hz%s",
                        st.config.hardwarePreset.c_str(),
                        st.pipelineFpsCap,
                        st.hasCalibratedFpsCap ? " (Calibrated)" : " (Estimated)");

                    int pipeVal = st.config.activePipeline;
                    float expVal = static_cast<float>(st.config.optics.exposureTimeMs);
                    float gainVal = static_cast<float>(st.config.optics.gain);
                    float blackVal = static_cast<float>(st.config.optics.blackLevel);
                    float noiseVal = static_cast<float>(st.config.optics.sensorNoiseStdDev);
                    float bloomVal = static_cast<float>(st.config.optics.bloomIntensity);
                    bool rollMode = (st.config.optics.shutterMode == "rolling");

                    bool patchDirty = false;
                    nlohmann::json patch;

                    patchDirty |= ImGui::SliderInt("Active Pipeline", &pipeVal, 0, 9);
                    patchDirty |= ImGui::SliderFloat("Exposure (ms)", &expVal, 0.25f, 33.0f, "%.2f");
                    patchDirty |= ImGui::SliderFloat("Gain", &gainVal, 0.25f, 16.0f, "%.2f");
                    patchDirty |= ImGui::SliderFloat("Black Level", &blackVal, 0.0f, 0.2f, "%.4f");
                    patchDirty |= ImGui::SliderFloat("Sensor Noise", &noiseVal, 0.0f, 0.1f, "%.4f");
                    patchDirty |= ImGui::SliderFloat("Bloom", &bloomVal, 0.0f, 1.0f, "%.2f");
                    patchDirty |= ImGui::Checkbox("Rolling Shutter", &rollMode);

                    if (patchDirty)
                    {
                        patch["activePipeline"] = pipeVal;
                        patch["exposureTimeMs"] = static_cast<double>(expVal);
                        patch["gain"] = static_cast<double>(gainVal);
                        patch["blackLevel"] = static_cast<double>(blackVal);
                        patch["sensorNoiseStdDev"] = static_cast<double>(noiseVal);
                        patch["bloomIntensity"] = static_cast<double>(bloomVal);
                        patch["shutterMode"] = rollMode ? "rolling" : "global";
                    }

                    ImGui::Separator();
                    ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.25f, 1.0f), "Latency & Jitter Profile");
                    static const char* kLatPresets[] = { "ideal_zero", "hardware_typical", "systemcore_loaded", "custom" };
                    static const char* kLatLabels[] = { "Ideal (0 ms)", "Hardware Typical", "SystemCore Loaded", "Custom" };
                    int lpIdx = 1;
                    for (int l = 0; l < 4; ++l)
                    {
                        if (st.config.optics.latencyPreset == kLatPresets[l]) { lpIdx = l; break; }
                    }
                    if (ImGui::Combo("Latency Preset", &lpIdx, kLatLabels, 4))
                    {
                        patch["latencyPreset"] = kLatPresets[lpIdx];
                        patchDirty = true;
                    }
                    HelpTooltip("Controls LatencyRingBuffer delay, jitter, and frame-drop simulation.");
                    float delayMs = static_cast<float>(st.config.optics.extraPipelineDelayMs);
                    float jitterMs = static_cast<float>(st.config.optics.latencyJitterMs);
                    float dropPct = static_cast<float>(st.config.optics.frameDropPct);
                    if (ImGui::SliderFloat("Extra Delay (ms)", &delayMs, 0.0f, 80.0f, "%.1f"))
                    {
                        patch["extraPipelineDelayMs"] = static_cast<double>(delayMs);
                        patch["latencyPreset"] = "custom";
                        patchDirty = true;
                    }
                    if (ImGui::SliderFloat("Jitter (+/- ms)", &jitterMs, 0.0f, 20.0f, "%.1f"))
                    {
                        patch["latencyJitterMs"] = static_cast<double>(jitterMs);
                        patch["latencyPreset"] = "custom";
                        patchDirty = true;
                    }
                    if (ImGui::SliderFloat("Frame Drop (%)", &dropPct, 0.0f, 50.0f, "%.1f"))
                    {
                        patch["frameDropPct"] = static_cast<double>(dropPct);
                        patch["latencyPreset"] = "custom";
                        patchDirty = true;
                    }

                    if (activePipe)
                    {
                        ImGui::Separator();
                        ImGui::TextColored(ImVec4(0.45f, 0.90f, 1.0f, 1.0f), "Active Pipeline (%d: %s)", activePipe->index, activePipe->type.c_str());
                        nlohmann::json pp;
                        pp["index"] = activePipe->index;
                        bool pipeDirty = false;

                        if (activePipe->type == "apriltag")
                        {
                            float dec = static_cast<float>(activePipe->decimate);
                            bool mt2 = activePipe->enableMegaTag2;
                            if (ImGui::SliderFloat("Quad Decimate", &dec, 1.0f, 4.0f, "%.1f"))
                            {
                                pp["decimate"] = static_cast<double>(dec);
                                pipeDirty = true;
                            }
                            if (ImGui::Checkbox("Enable MegaTag2", &mt2))
                            {
                                pp["enableMegaTag2"] = mt2;
                                pipeDirty = true;
                            }
                        }
                        else if (activePipe->type == "color")
                        {
                            int hsvLo[3] = { static_cast<int>(activePipe->hsvMin[0]), static_cast<int>(activePipe->hsvMin[1]), static_cast<int>(activePipe->hsvMin[2]) };
                            int hsvHi[3] = { static_cast<int>(activePipe->hsvMax[0]), static_cast<int>(activePipe->hsvMax[1]), static_cast<int>(activePipe->hsvMax[2]) };
                            if (ImGui::SliderInt3("HSV Min", hsvLo, 0, 255))
                            {
                                hsvLo[0] = std::clamp(hsvLo[0], 0, 180);
                                pp["hsvMin"] = { hsvLo[0], hsvLo[1], hsvLo[2] };
                                pipeDirty = true;
                            }
                            if (ImGui::SliderInt3("HSV Max", hsvHi, 0, 255))
                            {
                                hsvHi[0] = std::clamp(hsvHi[0], 0, 180);
                                pp["hsvMax"] = { hsvHi[0], hsvHi[1], hsvHi[2] };
                                pipeDirty = true;
                            }
                            int er = activePipe->erosionSteps;
                            int di = activePipe->dilationSteps;
                            if (ImGui::SliderInt("Erosion", &er, 0, 6)) { pp["erosionSteps"] = er; pipeDirty = true; }
                            if (ImGui::SliderInt("Dilation", &di, 0, 6)) { pp["dilationSteps"] = di; pipeDirty = true; }
                        }
                        else if (activePipe->type == "detector" || activePipe->type == "classifier")
                        {
                            ImGui::TextDisabled("ONNX Runtime: %s",
                                Vision::OnnxObjectDetector::IsOnnxRuntimeAvailable() ? "Enabled" : "Not Built (HSV Fallback)");
                            if (ImGui::InputText("ONNX Model (.onnx)", onnxModelBuf_, sizeof(onnxModelBuf_), ImGuiInputTextFlags_EnterReturnsTrue))
                            {
                                pp["modelPath"] = std::string(onnxModelBuf_);
                                pipeDirty = true;
                            }
                            if (ImGui::InputText("Labels (.txt)", onnxLabelsBuf_, sizeof(onnxLabelsBuf_), ImGuiInputTextFlags_EnterReturnsTrue))
                            {
                                pp["labelsPath"] = std::string(onnxLabelsBuf_);
                                pipeDirty = true;
                            }
                            float conf = static_cast<float>(activePipe->confidenceThreshold);
                            float iou = static_cast<float>(activePipe->nmsIouThreshold);
                            if (ImGui::SliderFloat("Confidence", &conf, 0.05f, 0.99f, "%.2f")) { pp["confidenceThreshold"] = static_cast<double>(conf); pipeDirty = true; }
                            if (ImGui::SliderFloat("NMS IoU", &iou, 0.05f, 0.95f, "%.2f")) { pp["nmsIouThreshold"] = static_cast<double>(iou); pipeDirty = true; }
                        }

                        if (pipeDirty)
                        {
                            patch["pipelinePatch"] = pp;
                            patchDirty = true;
                        }
                    }

                    if (patchDirty)
                    {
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
                        syncedPipeSlot_ = -1;
                        statusBanner_ = "Reset overrides for " + st.config.name + " to sidecar.json defaults.";
                    }
                    if (!statusBanner_.empty()) ImGui::TextWrapped("%s", statusBanner_.c_str());

                    ImGui::EndTable();
                }
                ImGui::EndTabItem();
            }

            // ================================================================
            // TAB 3: Validation & Stress Suite
            // ================================================================
            if (ImGui::BeginTabItem("Validation & Stress Suite"))
            {
                ImGui::TextWrapped("Automates deterministic OpenGL PBR AprilTag camera sweeps using real rendered pixels, async PBO readback, and AprilTagPnPSolver.");

                auto runOne = [&](Vision::ValidationSweepKind k)
                {
                    validationReports_.clear();
                    validationReports_.push_back(Vision::VisionValidationRunner::RunSweep(
                        k, renderer, st.config, activePipe, st.effectiveFps));
                    selectedReportIdx_ = 0;
                    validationExportStatus_ = "Completed sweep.";
                };

                if (ImGui::Button("Run Distance Sweep")) runOne(Vision::ValidationSweepKind::Distance);
                ImGui::SameLine();
                if (ImGui::Button("Run Grazing Angle Sweep")) runOne(Vision::ValidationSweepKind::GrazingAngle);
                ImGui::SameLine();
                if (ImGui::Button("Run Spin Blur Sweep")) runOne(Vision::ValidationSweepKind::SpinBlur);
                ImGui::SameLine();
                if (ImGui::Button("Run Glare Sweep")) runOne(Vision::ValidationSweepKind::GlareExposure);
                ImGui::SameLine();
                if (ImGui::Button("Run All Sweeps"))
                {
                    validationReports_ = Vision::VisionValidationRunner::RunAllSweeps(
                        renderer, st.config, activePipe, st.effectiveFps);
                    selectedReportIdx_ = 0;
                    validationExportStatus_ = "Completed all 4 validation sweeps.";
                }

                if (!validationReports_.empty())
                {
                    selectedReportIdx_ = std::clamp(selectedReportIdx_, 0, static_cast<int>(validationReports_.size()) - 1);
                    if (validationReports_.size() > 1)
                    {
                        for (size_t i = 0; i < validationReports_.size(); ++i)
                        {
                            if (i > 0) ImGui::SameLine();
                            if (ImGui::RadioButton(validationReports_[i].title.c_str(), selectedReportIdx_ == static_cast<int>(i)))
                            {
                                selectedReportIdx_ = static_cast<int>(i);
                            }
                        }
                    }

                    const auto& rep = validationReports_[static_cast<size_t>(selectedReportIdx_)];
                    std::vector<double> xs, mt1Cm, mt2Cm, detPct;
                    const double kGap = std::numeric_limits<double>::quiet_NaN();
                    for (const auto& s : rep.samples)
                    {
                        xs.push_back(s.paramValue);
                        mt1Cm.push_back(s.detected ? s.mt1ErrorCm : kGap);
                        mt2Cm.push_back(s.detected ? s.mt2ErrorCm : kGap);
                        detPct.push_back(s.detectionRatePct);
                    }

                    if (!xs.empty() && ImPlot::BeginPlot((rep.title + "##validationPlot").c_str(), ImVec2(-1.0f, 240.0f)))
                    {
                        ImPlot::SetupAxes(rep.xAxisLabel.c_str(), "Pose Error (cm)");
                        ImPlot::SetupAxis(ImAxis_Y2, "Detection (%)", ImPlotAxisFlags_AuxDefault);
                        ImPlot::SetupAxisLimits(ImAxis_Y2, -5.0, 110.0, ImGuiCond_Always);
                        ImPlot::PlotLine("MT1 Error (cm)", xs.data(), mt1Cm.data(), static_cast<int>(xs.size()));
                        ImPlot::PlotLine("MT2 Error (cm)", xs.data(), mt2Cm.data(), static_cast<int>(xs.size()));
                        ImPlot::SetAxes(ImAxis_X1, ImAxis_Y2);
                        ImPlot::PlotLine("Detection Rate (%)", xs.data(), detPct.data(), static_cast<int>(xs.size()));
                        ImPlot::EndPlot();
                    }

                    if (ImGui::Button("Export CSV"))
                    {
                        const std::filesystem::path outCsv = std::filesystem::path("FRCBananaSim/Resources/Config/vision_validation_report.csv");
                        std::string err;
                        if (Vision::VisionValidationRunner::ExportReportsCsv(outCsv, validationReports_, &err))
                        {
                            validationExportStatus_ = "Exported CSV to " + outCsv.string();
                        }
                        else
                        {
                            validationExportStatus_ = "Export failed: " + err;
                        }
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Export JSON"))
                    {
                        const std::filesystem::path outJson = std::filesystem::path("FRCBananaSim/Resources/Config/vision_validation_report.json");
                        std::string err;
                        if (Vision::VisionValidationRunner::ExportReportsJson(outJson, validationReports_, &err))
                        {
                            validationExportStatus_ = "Exported JSON to " + outJson.string();
                        }
                        else
                        {
                            validationExportStatus_ = "Export failed: " + err;
                        }
                    }
                }
                if (!validationExportStatus_.empty())
                {
                    ImGui::TextWrapped("%s", validationExportStatus_.c_str());
                }
                ImGui::EndTabItem();
            }

            ImGui::EndTabBar();
        }

        ImGui::End();
    }
}
