/**
 * @file LimelightStudioPanel.cpp
 * @brief Implementation of the Block 10 Limelight & Camera Optics Studio ImGui panel.
 */

#include "Renderer/UI/LimelightStudioPanel.h"

#include <imgui/imgui.h>

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace FRCBananaSim::Renderer::UI
{
    void LimelightStudioPanel::Draw(
        Renderer& renderer,
        CameraSystemStore& store,
        Bridge::LimelightNT4Publisher& nt4Publisher,
        const std::unordered_map<std::string, Bridge::LimelightMeasurement>& latestMeasurements,
        const std::vector<std::string>& availableRobotLinks,
        bool* outNt4ConfigChanged)
    {
        if (outNt4ConfigChanged) *outNt4ConfigChanged = false;
        if (!open_) return;

        if (statusTimer_ > 0.0)
        {
            statusTimer_ -= ImGui::GetIO().DeltaTime;
            if (statusTimer_ <= 0.0) statusBanner_.clear();
        }

        ImGui::SetNextWindowSize(ImVec2(760.0f, 680.0f), ImGuiCond_FirstUseEver);
        if (!ImGui::Begin("Limelight & Camera Optics Studio (Block 10)", &open_))
        {
            ImGui::End();
            return;
        }

        if (!statusBanner_.empty())
        {
            ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.55f, 1.0f), "%s", statusBanner_.c_str());
            ImGui::Separator();
        }

        // 1. NT4 Limelight Server / Client Controls
        if (ImGui::CollapsingHeader("NetworkTables 4 (NT4) Limelight Bridge", ImGuiTreeNodeFlags_DefaultOpen))
        {
            const auto st = nt4Publisher.GetStatus();
            if (st.mode == LimelightNT4Mode::Off || !st.running)
            {
                ImGui::TextColored(ImVec4(0.75f, 0.75f, 0.75f, 1.0f), "Status: OFF");
            }
            else if (st.mode == LimelightNT4Mode::Server)
            {
                ImGui::TextColored(
                    st.connectionCount > 0 ? ImVec4(0.2f, 0.95f, 0.4f, 1.0f) : ImVec4(0.95f, 0.8f, 0.25f, 1.0f),
                    "Status: NT4 SERVER listening on port %u (%zu client(s) connected)",
                    st.port, st.connectionCount);
            }
            else
            {
                ImGui::TextColored(
                    st.connectedToPeer ? ImVec4(0.2f, 0.95f, 0.4f, 1.0f) : ImVec4(0.95f, 0.55f, 0.2f, 1.0f),
                    "Status: NT4 CLIENT -> %s:%u (%s)",
                    st.host.c_str(), st.port, st.connectedToPeer ? "CONNECTED" : "Waiting for robot NT4 server");
            }

            int modeInt = static_cast<int>(store.nt4Mode);
            const char* modeLabels[] = { "Off", "NT4 Server (Port 5810)", "NT4 Client (-> Robot Code)" };
            ImGui::SetNextItemWidth(220.0f);
            if (ImGui::Combo("NT4 Mode", &modeInt, modeLabels, IM_ARRAYSIZE(modeLabels)))
            {
                store.nt4Mode = static_cast<LimelightNT4Mode>(modeInt);
                if (outNt4ConfigChanged) *outNt4ConfigChanged = true;
            }
            ImGui::SameLine();
            int portInt = static_cast<int>(store.nt4Port);
            ImGui::SetNextItemWidth(90.0f);
            if (ImGui::InputInt("Port", &portInt, 0))
            {
                store.nt4Port = static_cast<uint16_t>(std::clamp(portInt, 1024, 65535));
            }
            if (store.nt4Mode == LimelightNT4Mode::Client)
            {
                char hostBuf[128]{};
                std::snprintf(hostBuf, sizeof(hostBuf), "%s", store.nt4ServerHost.c_str());
                ImGui::SetNextItemWidth(180.0f);
                if (ImGui::InputText("Robot NT4 Host", hostBuf, sizeof(hostBuf)))
                {
                    store.nt4ServerHost = hostBuf;
                }
                ImGui::SameLine();
            }
            if (ImGui::Button("Apply / Reconnect NT4"))
            {
                if (outNt4ConfigChanged) *outNt4ConfigChanged = true;
            }
            ImGui::SameLine();
            ImGui::Checkbox("Jolt Occlusion Raycast", &store.occlusionRaycastEnabled);
        }

        ImGui::Separator();

        // 2. Camera Selector + Add/Remove + Save/Load
        if (store.cameras.empty())
        {
            store = CreateDefaultCameraSystemStore();
        }
        selectedCamIdx_ = std::clamp(selectedCamIdx_, 0, static_cast<int>(store.cameras.size()) - 1);

        {
            std::vector<const char*> camNames;
            camNames.reserve(store.cameras.size());
            for (const auto& c : store.cameras) camNames.push_back(c.name.c_str());
            ImGui::SetNextItemWidth(200.0f);
            ImGui::Combo("Active Camera", &selectedCamIdx_, camNames.data(), static_cast<int>(camNames.size()));
            ImGui::SameLine();
            ImGui::SetNextItemWidth(130.0f);
            ImGui::InputText("##NewCamName", newCamNameBuf_, sizeof(newCamNameBuf_));
            ImGui::SameLine();
            if (ImGui::Button("+ Add"))
            {
                SimCameraConfig nc;
                nc.name = newCamNameBuf_[0] ? newCamNameBuf_ : ("limelight-" + std::to_string(store.cameras.size() + 1));
                ApplyLimelightPreset(LimelightModelPreset::Limelight3G, nc);
                store.cameras.push_back(nc);
                selectedCamIdx_ = static_cast<int>(store.cameras.size()) - 1;
            }
            ImGui::SameLine();
            ImGui::BeginDisabled(store.cameras.size() <= 1);
            if (ImGui::Button("- Remove"))
            {
                store.cameras.erase(store.cameras.begin() + selectedCamIdx_);
                selectedCamIdx_ = std::max(0, selectedCamIdx_ - 1);
            }
            ImGui::EndDisabled();
            ImGui::SameLine();
            if (ImGui::Button("Save Cameras JSON"))
            {
                std::string err;
                if (SaveCameraSystemStore(ResolveDefaultCameraStorePath(), store, &err))
                {
                    statusBanner_ = "Saved limelight_cameras.json";
                }
                else
                {
                    statusBanner_ = "Save failed: " + err;
                }
                statusTimer_ = 4.0;
            }
        }

        SimCameraConfig& cam = store.cameras[selectedCamIdx_];
        ImGui::Separator();

        // 3. Split view: Live Feed (left) & Controls (right)
        if (ImGui::BeginTable("LimelightStudioSplit", 2, ImGuiTableFlags_Resizable))
        {
            ImGui::TableSetupColumn("Feed", ImGuiTableColumnFlags_WidthStretch, 1.05f);
            ImGui::TableSetupColumn("Settings", ImGuiTableColumnFlags_WidthStretch, 1.0f);
            ImGui::TableNextRow();

            // LEFT: Live Camera Preview + NT4 Target Readout
            ImGui::TableSetColumnIndex(0);
            ImGui::Checkbox("Enabled", &cam.enabled);
            ImGui::SameLine();
            ImGui::Checkbox("Preview", &cam.previewInStudio);
            ImGui::SameLine();
            ImGui::Checkbox("Publish NT4", &cam.publishNt4);
            ImGui::SameLine();
            ImGui::Checkbox("Crosshair/Tags", &showOverlay_);

            const uint32_t texId = renderer.GetCameraOutputTexture(cam.name);
            if (cam.enabled && cam.previewInStudio && texId != 0)
            {
                const float availW = std::max(160.0f, ImGui::GetContentRegionAvail().x);
                const float aspect = static_cast<float>(std::max(1, cam.intrinsics.height))
                    / static_cast<float>(std::max(1, cam.intrinsics.width));
                const ImVec2 imgSize(availW, availW * aspect);
                const ImVec2 imgMin = ImGui::GetCursorScreenPos();
                const ImVec2 imgMax(imgMin.x + imgSize.x, imgMin.y + imgSize.y);

                ImGui::Image(reinterpret_cast<ImTextureID>(static_cast<uintptr_t>(texId)),
                    imgSize, ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));

                if (showOverlay_)
                {
                    ImDrawList* dl = ImGui::GetWindowDrawList();
                    const float wPx = static_cast<float>(std::max(1, cam.intrinsics.width));
                    const float hPx = static_cast<float>(std::max(1, cam.intrinsics.height));
                    const float cxScreen = imgMin.x + (static_cast<float>(cam.intrinsics.cx) / wPx) * imgSize.x;
                    const float cyScreen = imgMin.y + (static_cast<float>(cam.intrinsics.cy) / hPx) * imgSize.y;
                    dl->AddLine(ImVec2(cxScreen - 10.0f, cyScreen), ImVec2(cxScreen + 10.0f, cyScreen), IM_COL32(0, 255, 120, 220), 1.5f);
                    dl->AddLine(ImVec2(cxScreen, cyScreen - 10.0f), ImVec2(cxScreen, cyScreen + 10.0f), IM_COL32(0, 255, 120, 220), 1.5f);

                    auto mIt = latestMeasurements.find(cam.name);
                    if (mIt != latestMeasurements.end())
                    {
                        for (const auto& vt : mIt->second.visibleTags)
                        {
                            ImVec2 pts[4];
                            for (int i = 0; i < 4; ++i)
                            {
                                pts[i] = ImVec2(
                                    imgMin.x + (static_cast<float>(vt.cornersPx[i].x) / wPx) * imgSize.x,
                                    imgMin.y + (static_cast<float>(vt.cornersPx[i].y) / hPx) * imgSize.y);
                            }
                            dl->AddQuad(pts[0], pts[1], pts[2], pts[3], IM_COL32(40, 255, 80, 255), 2.0f);
                            char idBuf[24];
                            std::snprintf(idBuf, sizeof(idBuf), "ID %d", vt.id);
                            dl->AddText(pts[3], IM_COL32(255, 240, 60, 255), idBuf);
                        }
                    }
                    dl->AddRect(imgMin, imgMax, IM_COL32(90, 110, 130, 180));
                }
            }
            else
            {
                ImGui::TextDisabled("Camera preview disabled or not rendered yet.");
            }

            // Live /<name>/* NT4 Topic Values
            auto mIt = latestMeasurements.find(cam.name);
            if (mIt != latestMeasurements.end())
            {
                const auto& m = mIt->second;
                ImGui::TextColored(
                    m.tv ? ImVec4(0.25f, 0.95f, 0.45f, 1.0f) : ImVec4(0.9f, 0.55f, 0.25f, 1.0f),
                    "/%s/tv = %.0f | tid = %lld | tags = %d",
                    cam.name.c_str(), m.tv ? 1.0 : 0.0, static_cast<long long>(m.tid), m.tagCount);
                ImGui::Text("tx = %+.2f deg | ty = %+.2f deg | ta = %.2f%% | cl+tl = %.1f ms",
                    m.tx, m.ty, m.ta, m.cl + m.tl);
                ImGui::Text("botpose_wpiblue: [%.2f, %.2f, %.2f] m | yaw = %.1f deg",
                    m.botposeWpiBlue[0], m.botposeWpiBlue[1], m.botposeWpiBlue[2], m.botposeWpiBlue[5]);
            }

            // RIGHT: Hardware, Mount, Intrinsics, Optics
            ImGui::TableSetColumnIndex(1);
            ImGui::BeginChild("CamSettingsScroll", ImVec2(0.0f, 0.0f), false);

            char camNameBuf[64]{};
            std::snprintf(camNameBuf, sizeof(camNameBuf), "%s", cam.name.c_str());
            if (ImGui::InputText("NT4 Table Name", camNameBuf, sizeof(camNameBuf)))
            {
                if (camNameBuf[0] != '\0') cam.name = camNameBuf;
            }

            int presetInt = static_cast<int>(cam.preset);
            const char* presetLabels[] = {
                "Limelight 2+ (640x480)",
                "Limelight 3 (1280x960)",
                "Limelight 3G (1280x800 Global)",
                "Limelight 4 (1280x800 Global)",
                "Custom"
            };
            if (ImGui::Combo("Hardware Preset", &presetInt, presetLabels, IM_ARRAYSIZE(presetLabels)))
            {
                ApplyLimelightPreset(static_cast<LimelightModelPreset>(presetInt), cam);
            }

            if (ImGui::CollapsingHeader("Robot Mount (NWU)", ImGuiTreeNodeFlags_DefaultOpen))
            {
                const char* curParent = cam.parentLink.empty() ? "(Chassis Root)" : cam.parentLink.c_str();
                if (ImGui::BeginCombo("Parent Link", curParent))
                {
                    if (ImGui::Selectable("(Chassis Root)", cam.parentLink.empty()))
                    {
                        cam.parentLink.clear();
                    }
                    for (const auto& ln : availableRobotLinks)
                    {
                        if (ImGui::Selectable(ln.c_str(), cam.parentLink == ln))
                        {
                            cam.parentLink = ln;
                        }
                    }
                    ImGui::EndCombo();
                }

                float off[3] = {
                    static_cast<float>(cam.mountOffsetNwuM.x),
                    static_cast<float>(cam.mountOffsetNwuM.y),
                    static_cast<float>(cam.mountOffsetNwuM.z)
                };
                if (ImGui::DragFloat3("Offset (Fwd, Left, Up m)", off, 0.01f, -2.0f, 2.0f, "%.3f"))
                {
                    cam.mountOffsetNwuM = { off[0], off[1], off[2] };
                }
                float ypr[3] = {
                    static_cast<float>(cam.yawDeg),
                    static_cast<float>(cam.pitchDeg),
                    static_cast<float>(cam.rollDeg)
                };
                if (ImGui::DragFloat3("Yaw / Pitch+Up / Roll (deg)", ypr, 0.5f, -180.0f, 180.0f, "%.1f"))
                {
                    cam.yawDeg = ypr[0];
                    cam.pitchDeg = ypr[1];
                    cam.rollDeg = ypr[2];
                }
            }

            if (ImGui::CollapsingHeader("Intrinsics & Brown-Conrady Distortion", ImGuiTreeNodeFlags_DefaultOpen))
            {
                ImGui::Checkbox("Apply Lens Distortion", &cam.optics.enableDistortion);
                ImGui::Text("Resolution: %d x %d | HFOV: %.1f deg | VFOV: %.1f deg",
                    cam.intrinsics.width, cam.intrinsics.height,
                    cam.intrinsics.HorizontalFovDeg(), cam.intrinsics.VerticalFovDeg());

                float focal[2] = { static_cast<float>(cam.intrinsics.fx), static_cast<float>(cam.intrinsics.fy) };
                if (ImGui::DragFloat2("Focal (fx, fy px)", focal, 1.0f, 50.0f, 5000.0f, "%.1f"))
                {
                    cam.intrinsics.fx = focal[0];
                    cam.intrinsics.fy = focal[1];
                    cam.preset = LimelightModelPreset::Custom;
                }
                float princ[2] = { static_cast<float>(cam.intrinsics.cx), static_cast<float>(cam.intrinsics.cy) };
                if (ImGui::DragFloat2("Principal (cx, cy px)", princ, 0.5f, 0.0f, 4096.0f, "%.1f"))
                {
                    cam.intrinsics.cx = princ[0];
                    cam.intrinsics.cy = princ[1];
                    cam.preset = LimelightModelPreset::Custom;
                }
                float k123[3] = {
                    static_cast<float>(cam.intrinsics.k1),
                    static_cast<float>(cam.intrinsics.k2),
                    static_cast<float>(cam.intrinsics.k3)
                };
                if (ImGui::DragFloat3("Radial (k1, k2, k3)", k123, 0.005f, -1.5f, 1.5f, "%.4f"))
                {
                    cam.intrinsics.k1 = k123[0];
                    cam.intrinsics.k2 = k123[1];
                    cam.intrinsics.k3 = k123[2];
                }
                float p12[2] = { static_cast<float>(cam.intrinsics.p1), static_cast<float>(cam.intrinsics.p2) };
                if (ImGui::DragFloat2("Tangential (p1, p2)", p12, 0.001f, -0.5f, 0.5f, "%.4f"))
                {
                    cam.intrinsics.p1 = p12[0];
                    cam.intrinsics.p2 = p12[1];
                }

                if (calibPathBuf_[0] == '\0' && !cam.calibrationSourcePath.empty())
                {
                    std::snprintf(calibPathBuf_, sizeof(calibPathBuf_), "%s", cam.calibrationSourcePath.c_str());
                }
                ImGui::InputText("Calib JSON", calibPathBuf_, sizeof(calibPathBuf_));
                ImGui::SameLine();
                if (ImGui::Button("Load##Calib"))
                {
                    std::string err;
                    if (LoadCameraCalibrationJson(calibPathBuf_, cam.intrinsics, &err))
                    {
                        cam.calibrationSourcePath = calibPathBuf_;
                        cam.preset = LimelightModelPreset::Custom;
                        statusBanner_ = "Loaded calibration JSON into " + cam.name;
                    }
                    else
                    {
                        statusBanner_ = "Calibration load error: " + err;
                    }
                    statusTimer_ = 4.0;
                }
            }

            if (ImGui::CollapsingHeader("Shutter, Motion Blur, Exposure & Noise", ImGuiTreeNodeFlags_DefaultOpen))
            {
                ImGui::SliderFloat("Exposure Time (ms)", &cam.optics.exposureTimeMs, 0.2f, 33.3f, "%.2f ms");
                ImGui::Checkbox("Auto-Normalize Brightness", &cam.optics.autoNormalizeExposure);
                ImGui::SliderFloat("Exposure Comp (EV)", &cam.optics.exposureCompensationEv, -4.0f, 4.0f, "%.2f EV");
                ImGui::SliderFloat("Sensor Gain (dB)", &cam.optics.gainDb, 0.0f, 24.0f, "%.1f dB");

                ImGui::Separator();
                ImGui::Checkbox("Velocity Motion Blur", &cam.optics.enableMotionBlur);
                if (cam.optics.enableMotionBlur)
                {
                    ImGui::SliderInt("Blur Samples", &cam.optics.motionBlurSamples, 2, 24);
                }
                ImGui::Checkbox("Rolling Shutter", &cam.optics.rollingShutterEnabled);
                if (cam.optics.rollingShutterEnabled)
                {
                    ImGui::SliderFloat("Readout Time (ms)", &cam.optics.rollingShutterReadoutMs, 1.0f, 30.0f, "%.1f ms");
                }

                ImGui::Separator();
                ImGui::SliderFloat("Shot Noise", &cam.optics.shotNoiseStrength, 0.0f, 0.08f, "%.4f");
                ImGui::SliderFloat("Read Noise", &cam.optics.sensorNoiseStdDev, 0.0f, 0.05f, "%.4f");
                ImGui::Checkbox("Monochrome Noise", &cam.optics.monochromeNoise);
                ImGui::Checkbox("Camera Bloom", &cam.optics.bloomEnabled);
                if (cam.optics.bloomEnabled)
                {
                    ImGui::SliderFloat("Bloom Intensity", &cam.optics.bloomIntensity, 0.0f, 0.6f, "%.2f");
                }
            }

            ImGui::EndChild();
            ImGui::EndTable();
        }

        ImGui::End();
    }
} // namespace FRCBananaSim::Renderer::UI
