/**
 * @file CameraPanel.cpp
 * @brief Implementation of the Cameras & Vision inspector panel in SidecarConfigurator.
 */

#include "Tools/Configurator/Panels/CameraPanel.h"
#include "Tools/Configurator/ConfiguratorState.h"
#include "Tools/Configurator/Panels/ConfiguratorWidgets.h"
#include "Renderer/CameraOptics.h"
#include "Robot/Schema/RobotSidecar.h"

#include <imgui/imgui.h>
#include <glm/gtc/quaternion.hpp>
#include <glm/trigonometric.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>

namespace FRCBananaSim::Tools::Configurator
{
    using namespace Robot::Schema;

    namespace
    {
        constexpr const char* kCameraKinds[] = {
            "limelight_hw", "systemcore_usb", "driver_usb"
        };
        constexpr const char* kCameraKindLabels[] = {
            "Dedicated Limelight Hardware (coprocessor)",
            "SystemCore USB-as-Limelight (limelightsc0..3)",
            "Passive Driver USB Camera (no vision)"
        };

        constexpr const char* kHardwarePresets[] = {
            "limelight_2_plus",
            "limelight_3",
            "limelight_3a",
            "limelight_3g",
            "limelight_4",
            "arducam_ov9281",
            "arducam_ov9782",
            "arducam_ov2311",
            "innomaker_ov9281",
            "generic_usb_webcam",
            "custom"
        };

        constexpr const char* kPipelineTypes[] = {
            "apriltag", "detector", "color", "classifier", "python_snapscript"
        };

        std::string MakeUniqueCameraName(const std::vector<RobotCameraConfig>& cams, const std::string& base)
        {
            auto exists = [&](const std::string& n) {
                for (const auto& c : cams)
                {
                    if (c.name == n) return true;
                }
                return false;
            };
            if (!exists(base)) return base;
            for (int i = 1; i < 64; ++i)
            {
                std::string candidate = base + "_" + std::to_string(i);
                if (!exists(candidate)) return candidate;
            }
            return base + "_cam";
        }

        int FindNextFreeSystemCorePort(const std::vector<RobotCameraConfig>& cams)
        {
            for (int p = 0; p <= 3; ++p)
            {
                bool used = false;
                for (const auto& c : cams)
                {
                    if (c.cameraKind == "systemcore_usb" && c.systemcoreUsbPort == p)
                    {
                        used = true;
                        break;
                    }
                }
                if (!used) return p;
            }
            return 0;
        }

        void EnsureDefaultAprilTagPipeline(RobotCameraConfig& cam)
        {
            if (!cam.pipelines.empty()) return;
            VisionPipelineConfig p;
            p.index = 0;
            p.name = "AprilTag";
            p.type = "apriltag";
            p.tagFamily = "tag36h11";
            p.enableMegaTag2 = true;
            cam.pipelines.push_back(p);
        }

        std::string JoinClasses(const std::vector<std::string>& items)
        {
            std::string out;
            for (size_t i = 0; i < items.size(); ++i)
            {
                if (i > 0) out += ", ";
                out += items[i];
            }
            return out;
        }

        std::vector<std::string> SplitClasses(const std::string& text)
        {
            std::vector<std::string> out;
            std::stringstream ss(text);
            std::string tok;
            while (std::getline(ss, tok, ','))
            {
                size_t b = tok.find_first_not_of(" \t\r\n");
                size_t e = tok.find_last_not_of(" \t\r\n");
                if (b != std::string::npos && e >= b)
                {
                    out.push_back(tok.substr(b, e - b + 1));
                }
            }
            return out;
        }
    } // namespace

    void CameraPanel::Render(ConfiguratorState& state)
    {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "CAMERAS & VISION (LIMELIGHT / SYSTEMCORE)");
        ImGui::Separator();

        if (!state.isSidecarLoaded && !state.isCadLoaded)
        {
            ImGui::TextWrapped("No robot loaded. Open a CAD folder or load a reference robot to configure cameras.");
            ImGui::PopTextWrapPos();
            return;
        }

        auto& cameras = state.sidecar.cameras;
        const std::string defaultLink = !state.manifest.links.empty() ? state.manifest.links[0].name : "base_link";

        // 1. Quick-Add Actions
        ImGui::TextDisabled("ADD CAMERA:");
        if (ImGui::Button("+ Dedicated Limelight (LL3G/LL4)"))
        {
            RobotCameraConfig cam;
            cam.name = MakeUniqueCameraName(cameras, "limelight");
            cam.cameraKind = "limelight_hw";
            cam.ntTableName = cam.name;
            cam.parentLink = defaultLink;
            cam.mountOffsetM = { 0.25, 0.0, 0.35 };
            ApplyCameraHardwarePreset(cam, "limelight_3g");
            EnsureDefaultAprilTagPipeline(cam);
            cameras.push_back(cam);
            state.selectedCamera = cam.name;
            state.RunLinter();
        }
        ImGui::SameLine();
        if (ImGui::Button("+ SystemCore USB (limelightsc0..3)"))
        {
            const int port = FindNextFreeSystemCorePort(cameras);
            RobotCameraConfig cam;
            cam.systemcoreUsbPort = port;
            cam.cameraKind = "systemcore_usb";
            cam.ntTableName = "limelightsc" + std::to_string(port);
            cam.name = MakeUniqueCameraName(cameras, cam.ntTableName);
            cam.parentLink = defaultLink;
            cam.mountOffsetM = { 0.20, 0.10, 0.30 };
            ApplyCameraHardwarePreset(cam, "arducam_ov9281");
            EnsureDefaultAprilTagPipeline(cam);
            cameras.push_back(cam);
            state.selectedCamera = cam.name;
            state.RunLinter();
        }
        if (ImGui::Button("+ Driver USB Camera"))
        {
            RobotCameraConfig cam;
            cam.name = MakeUniqueCameraName(cameras, "driver_cam");
            cam.cameraKind = "driver_usb";
            cam.ntTableName = "";
            cam.parentLink = defaultLink;
            cam.mountOffsetM = { 0.15, 0.0, 0.45 };
            ApplyCameraHardwarePreset(cam, "generic_usb_webcam");
            cameras.push_back(cam);
            state.selectedCamera = cam.name;
            state.RunLinter();
        }

        ImGui::Spacing();
        ImGui::Separator();

        if (cameras.empty())
        {
            ImGui::TextDisabled("No cameras configured in sidecar.cameras[]. Use the buttons above to add one.");
            ImGui::PopTextWrapPos();
            return;
        }

        // 2. Camera List
        if (state.selectedCamera.empty() || !state.sidecar.FindCamera(state.selectedCamera))
        {
            state.selectedCamera = cameras[0].name;
        }

        int removeIdx = -1;
        for (size_t i = 0; i < cameras.size(); ++i)
        {
            auto& cam = cameras[i];
            const bool isSel = (state.selectedCamera == cam.name);
            ImGui::PushID(static_cast<int>(i));

            std::string label = cam.name + " [" + cam.cameraKind;
            if (cam.cameraKind != "driver_usb" && !cam.ntTableName.empty())
            {
                label += " -> /" + cam.ntTableName;
            }
            label += "]";
            if (!cam.enabled) label += " (OFF)";

            if (ImGui::Selectable(label.c_str(), isSel))
            {
                state.selectedCamera = cam.name;
            }
            if (ImGui::IsItemHovered())
            {
                state.SetHoveredCamera(cam.name);
            }
            ImGui::PopID();
        }

        RobotCameraConfig* sel = state.sidecar.FindCamera(state.selectedCamera);
        if (!sel)
        {
            ImGui::PopTextWrapPos();
            return;
        }

        ImGui::Spacing();
        ImGui::Separator();

        // SystemCore USB CPU Warning Banner
        if (sel->cameraKind == "systemcore_usb")
        {
            ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.32f, 0.22f, 0.04f, 0.85f));
            ImGui::BeginChild("##SysCoreWarn", ImVec2(0.0f, 58.0f), true);
            ImGui::TextColored(
                ImVec4(1.0f, 0.84f, 0.20f, 1.0f),
                "WARNING: SystemCore USB-as-Limelight runs vision pipelines on the SystemCore CM5 CPU.");
            ImGui::TextWrapped("Heavy AprilTag/Neural workloads can increase CM5 CPU load and throttle FPS compared to dedicated Limelight hardware.");
            ImGui::EndChild();
            ImGui::PopStyleColor();
            ImGui::Spacing();
        }

        // 3. Hardware & NT4 Section
        if (ImGui::CollapsingHeader("Hardware & NT4 Settings", ImGuiTreeNodeFlags_DefaultOpen))
        {
            char nameBuf[128];
            std::snprintf(nameBuf, sizeof(nameBuf), "%s", sel->name.c_str());
            if (ImGui::InputText("Camera Name", nameBuf, sizeof(nameBuf)))
            {
                sel->name = nameBuf;
                state.selectedCamera = sel->name;
                state.RunLinter();
            }

            if (ImGui::Checkbox("Enabled", &sel->enabled))
            {
                state.RunLinter();
            }

            int kindIdx = 0;
            for (int k = 0; k < IM_ARRAYSIZE(kCameraKinds); ++k)
            {
                if (sel->cameraKind == kCameraKinds[k]) { kindIdx = k; break; }
            }
            if (ImGui::Combo("Camera Kind", &kindIdx, kCameraKindLabels, IM_ARRAYSIZE(kCameraKindLabels)))
            {
                sel->cameraKind = kCameraKinds[kindIdx];
                if (sel->cameraKind == "systemcore_usb")
                {
                    if (sel->systemcoreUsbPort < 0 || sel->systemcoreUsbPort > 3) sel->systemcoreUsbPort = 0;
                    if (sel->ntTableName.empty() || sel->ntTableName == "limelight")
                    {
                        sel->ntTableName = "limelightsc" + std::to_string(sel->systemcoreUsbPort);
                    }
                }
                else if (sel->cameraKind == "limelight_hw" && sel->ntTableName.empty())
                {
                    sel->ntTableName = sel->name;
                }
                state.RunLinter();
            }

            int presetIdx = IM_ARRAYSIZE(kHardwarePresets) - 1;
            for (int p = 0; p < IM_ARRAYSIZE(kHardwarePresets); ++p)
            {
                if (sel->hardwarePreset == kHardwarePresets[p]) { presetIdx = p; break; }
            }
            if (ImGui::Combo("Hardware Preset", &presetIdx, kHardwarePresets, IM_ARRAYSIZE(kHardwarePresets)))
            {
                sel->hardwarePreset = kHardwarePresets[presetIdx];
                state.RunLinter();
            }
            ImGui::SameLine();
            if (ImGui::Button("Apply Preset Specs"))
            {
                ApplyCameraHardwarePreset(*sel, sel->hardwarePreset);
                state.RunLinter();
            }

            if (sel->cameraKind == "systemcore_usb")
            {
                if (ImGui::SliderInt("SystemCore USB Port (0..3)", &sel->systemcoreUsbPort, 0, 3))
                {
                    if (sel->ntTableName.rfind("limelightsc", 0) == 0)
                    {
                        sel->ntTableName = "limelightsc" + std::to_string(sel->systemcoreUsbPort);
                    }
                    state.RunLinter();
                }
            }

            if (sel->cameraKind != "driver_usb")
            {
                char ntBuf[128];
                std::snprintf(ntBuf, sizeof(ntBuf), "%s", sel->ntTableName.c_str());
                if (ImGui::InputText("NT4 Table Name", ntBuf, sizeof(ntBuf)))
                {
                    sel->ntTableName = ntBuf;
                    state.RunLinter();
                }
            }

            if (ImGui::InputDouble("Target FPS", &sel->targetFps, 5.0, 15.0, "%.1f"))
            {
                sel->targetFps = std::clamp(sel->targetFps, 1.0, 240.0);
                state.RunLinter();
            }
            if (ImGui::SliderInt("Active Pipeline", &sel->activePipeline, 0, 9))
            {
                state.RunLinter();
            }
        }

        // 4. Mounting Pose (NWU)
        if (ImGui::CollapsingHeader("Mounting Pose (NWU)", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::Checkbox("Keep World Pose on Parent Change", &preserveWorldOnRelink_);

            std::vector<const char*> links;
            int curLink = -1;
            for (size_t i = 0; i < state.manifest.links.size(); ++i)
            {
                links.push_back(state.manifest.links[i].name.c_str());
                if (state.manifest.links[i].name == sel->parentLink) curLink = static_cast<int>(i);
            }
            if (!links.empty())
            {
                if (ImGui::Combo("Parent Link", &curLink, links.data(), static_cast<int>(links.size())))
                {
                    if (curLink >= 0 && curLink < static_cast<int>(links.size()))
                    {
                        const std::string chosen = links[curLink];
                        if (preserveWorldOnRelink_)
                            state.SetCameraParentLinkPreserveWorld(*sel, chosen);
                        else
                        {
                            sel->parentLink = chosen;
                            state.RunLinter();
                        }
                    }
                }
            }

            // Unit-expression fields like the rest of the sidecar: double-click /
            // Ctrl+click / right-click and type e.g. 12", 1ft+2in, 30cm, (0.2m+5mm).
            float off[3] = {
                static_cast<float>(sel->mountOffsetM.x),
                static_cast<float>(sel->mountOffsetM.y),
                static_cast<float>(sel->mountOffsetM.z)
            };
            if (SliderWithDirectInput("X Forward (m)##CamOffX", &off[0], -1.5f, 1.5f, "%.4f m", 110.0f)
                || SliderWithDirectInput("Y Left (m)##CamOffY", &off[1], -1.5f, 1.5f, "%.4f m", 110.0f)
                || SliderWithDirectInput("Z Up (m)##CamOffZ", &off[2], -1.5f, 1.5f, "%.4f m", 110.0f))
            {
                sel->mountOffsetM = { off[0], off[1], off[2] };
                state.RunLinter();
            }

            const glm::dvec3 eulerRad = glm::eulerAngles(glm::normalize(sel->mountRotationQuat));
            float rpyDeg[3] = {
                static_cast<float>(glm::degrees(eulerRad.x)),
                static_cast<float>(glm::degrees(eulerRad.y)),
                static_cast<float>(glm::degrees(eulerRad.z))
            };
            if (SliderWithDirectInput("Roll (deg)##CamRoll", &rpyDeg[0], -180.0f, 180.0f, "%.2f deg", 110.0f)
                || SliderWithDirectInput("Pitch (deg)##CamPitch", &rpyDeg[1], -180.0f, 180.0f, "%.2f deg", 110.0f)
                || SliderWithDirectInput("Yaw (deg)##CamYaw", &rpyDeg[2], -180.0f, 180.0f, "%.2f deg", 110.0f))
            {
                sel->mountRotationQuat = glm::normalize(glm::dquat(glm::dvec3(
                    glm::radians(rpyDeg[0]),
                    glm::radians(rpyDeg[1]),
                    glm::radians(rpyDeg[2]))));
                state.RunLinter();
            }
        }

        // 5. Calibration & Optics
        if (ImGui::CollapsingHeader("Calibration & Optics", ImGuiTreeNodeFlags_DefaultOpen))
        {
            int res[2] = { static_cast<int>(sel->intrinsics.widthPx), static_cast<int>(sel->intrinsics.heightPx) };
            if (ImGui::InputInt2("Resolution (W x H)", res))
            {
                sel->intrinsics.widthPx = static_cast<uint32_t>(std::max(16, res[0]));
                sel->intrinsics.heightPx = static_cast<uint32_t>(std::max(16, res[1]));
                state.RunLinter();
            }
            float fovDeg[2] = {
                static_cast<float>(sel->intrinsics.horizontalFovDeg),
                static_cast<float>(sel->intrinsics.verticalFovDeg)
            };
            if (SliderWithDirectInput("Horizontal FOV (deg)##CamHFov", &fovDeg[0], 10.0f, 170.0f, "%.2f deg", 110.0f)
                || SliderWithDirectInput("Vertical FOV (deg)##CamVFov", &fovDeg[1], 10.0f, 170.0f, "%.2f deg", 110.0f))
            {
                sel->intrinsics.horizontalFovDeg = fovDeg[0];
                sel->intrinsics.verticalFovDeg = fovDeg[1];
                state.RunLinter();
            }
            ImGui::InputDouble("fx (px)", &sel->intrinsics.fx, 5.0, 25.0, "%.2f");
            ImGui::InputDouble("fy (px)", &sel->intrinsics.fy, 5.0, 25.0, "%.2f");
            ImGui::InputDouble("cx (px)", &sel->intrinsics.cx, 1.0, 10.0, "%.2f");
            ImGui::InputDouble("cy (px)", &sel->intrinsics.cy, 1.0, 10.0, "%.2f");

            ImGui::TextDisabled("Brown-Conrady Distortion (k1, k2, k3, p1, p2):");
            ImGui::InputDouble("k1", &sel->intrinsics.k1, 0.01, 0.05, "%.5f");
            ImGui::InputDouble("k2", &sel->intrinsics.k2, 0.01, 0.05, "%.5f");
            ImGui::InputDouble("k3", &sel->intrinsics.k3, 0.005, 0.02, "%.5f");
            ImGui::InputDouble("p1", &sel->intrinsics.p1, 0.001, 0.01, "%.5f");
            ImGui::InputDouble("p2", &sel->intrinsics.p2, 0.001, 0.01, "%.5f");

            ImGui::Separator();
            ImGui::TextDisabled("Camera Intrinsics Calibration (optional):");
            ImGui::TextWrapped("Hardware presets already include approximate intrinsics/distortion. "
                "Only import if you calibrated your real camera: Limelight web UI calibration page "
                "(download calibration result), PhotonVision calibration export, or an OpenCV "
                "camera_matrix/distortion_coefficients JSON. This is lens calibration, not robot "
                "mechanism calibration.");
            ImGui::InputText("Intrinsics Calibration JSON Path", calibPathBuf_, sizeof(calibPathBuf_));
            if (ImGui::IsItemHovered())
            {
                ImGui::SetTooltip("Path to a Limelight / PhotonVision / OpenCV intrinsics calibration JSON "
                    "(fx, fy, cx, cy + distortion). Not the robot calibrated.json overlay.");
            }
            if (ImGui::Button("Import Camera Intrinsics Calibration JSON"))
            {
                Renderer::CameraIntrinsics parsed;
                std::string err;
                if (Renderer::LoadCameraCalibrationJson(std::filesystem::path(calibPathBuf_), parsed, &err))
                {
                    sel->intrinsics.widthPx = static_cast<uint32_t>(parsed.width);
                    sel->intrinsics.heightPx = static_cast<uint32_t>(parsed.height);
                    sel->intrinsics.fx = parsed.fx;
                    sel->intrinsics.fy = parsed.fy;
                    sel->intrinsics.cx = parsed.cx;
                    sel->intrinsics.cy = parsed.cy;
                    sel->intrinsics.horizontalFovDeg = parsed.HorizontalFovDeg();
                    sel->intrinsics.verticalFovDeg = parsed.VerticalFovDeg();
                    sel->intrinsics.k1 = parsed.k1;
                    sel->intrinsics.k2 = parsed.k2;
                    sel->intrinsics.k3 = parsed.k3;
                    sel->intrinsics.p1 = parsed.p1;
                    sel->intrinsics.p2 = parsed.p2;
                    calibStatus_ = "Loaded intrinsics calibration (" + std::to_string(parsed.width) + "x" + std::to_string(parsed.height) + ")";
                    state.RunLinter();
                }
                else
                {
                    calibStatus_ = "Failed: " + err;
                }
            }
            if (!calibStatus_.empty())
            {
                ImGui::TextWrapped("%s", calibStatus_.c_str());
            }

            const char* shutterModes[] = { "global", "rolling" };
            int shIdx = (sel->optics.shutterMode == "rolling") ? 1 : 0;
            if (ImGui::Combo("Shutter Mode", &shIdx, shutterModes, 2))
            {
                sel->optics.shutterMode = shutterModes[shIdx];
                if (shIdx == 1 && sel->optics.rollingShutterReadoutS <= 0.0)
                {
                    sel->optics.rollingShutterReadoutS = 0.012;
                }
                state.RunLinter();
            }
            if (sel->optics.shutterMode == "rolling")
            {
                double readoutMs = sel->optics.rollingShutterReadoutS * 1000.0;
                if (ImGui::InputDouble("Rolling Readout (ms)", &readoutMs, 1.0, 5.0, "%.2f"))
                {
                    sel->optics.rollingShutterReadoutS = std::clamp(readoutMs * 0.001, 0.0, 0.1);
                }
            }
            if (ImGui::InputDouble("Exposure (ms)", &sel->optics.exposureTimeMs, 0.5, 2.0, "%.2f"))
            {
                sel->optics.exposureTimeMs = std::clamp(sel->optics.exposureTimeMs, 0.05, 100.0);
                state.RunLinter();
            }
            ImGui::InputDouble("Gain", &sel->optics.gain, 0.1, 0.5, "%.2f");
            ImGui::InputDouble("Black Level", &sel->optics.blackLevel, 0.005, 0.02, "%.4f");
            ImGui::InputDouble("Sensor Noise StdDev", &sel->optics.sensorNoiseStdDev, 0.005, 0.01, "%.4f");
            ImGui::InputDouble("Bloom Intensity", &sel->optics.bloomIntensity, 0.05, 0.1, "%.2f");

            ImGui::Separator();
            ImGui::TextDisabled("Latency, Jitter & Pipeline FPS Cap");
            static const char* kLatencyPresets[] = { "ideal_zero", "hardware_typical", "systemcore_loaded", "custom" };
            int lpIdx = 1;
            for (int l = 0; l < IM_ARRAYSIZE(kLatencyPresets); ++l)
            {
                if (sel->optics.latencyPreset == kLatencyPresets[l]) { lpIdx = l; break; }
            }
            if (ImGui::Combo("Latency Preset", &lpIdx, kLatencyPresets, IM_ARRAYSIZE(kLatencyPresets)))
            {
                ApplyCameraLatencyPreset(sel->optics, kLatencyPresets[lpIdx], sel->hardwarePreset);
            }
            if (ImGui::InputDouble("Extra Pipeline Delay (ms)", &sel->optics.extraPipelineDelayMs, 1.0, 5.0, "%.1f"))
            {
                sel->optics.extraPipelineDelayMs = std::clamp(sel->optics.extraPipelineDelayMs, 0.0, 200.0);
                sel->optics.latencyPreset = "custom";
            }
            if (ImGui::InputDouble("Latency Jitter (ms)", &sel->optics.latencyJitterMs, 0.5, 1.0, "%.1f"))
            {
                sel->optics.latencyJitterMs = std::clamp(sel->optics.latencyJitterMs, 0.0, 50.0);
                sel->optics.latencyPreset = "custom";
            }
            if (ImGui::InputDouble("Frame Drop (%)", &sel->optics.frameDropPct, 0.5, 2.0, "%.1f"))
            {
                sel->optics.frameDropPct = std::clamp(sel->optics.frameDropPct, 0.0, 95.0);
                sel->optics.latencyPreset = "custom";
            }
            const VisionPipelineConfig* activePipePtr = nullptr;
            for (const auto& p : sel->pipelines)
            {
                if (p.index == sel->activePipeline) { activePipePtr = &p; break; }
            }
            if (!activePipePtr && !sel->pipelines.empty()) activePipePtr = &sel->pipelines[0];
            ImGui::TextDisabled("Estimated Pipeline FPS Cap: %.1f Hz (tune measured value in CalibrationConfigurator)",
                EstimatePipelineFpsCap(*sel, activePipePtr));
        }

        // 6. Pipelines 0..9 Editor
        if (sel->cameraKind != "driver_usb" && ImGui::CollapsingHeader("Pipelines (0..9)", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::SetNextItemWidth(100.0f);
            ImGui::InputInt("Slot##NewPipeIdx", &newPipeIdx_);
            newPipeIdx_ = std::clamp(newPipeIdx_, 0, 9);
            ImGui::SameLine();
            if (ImGui::Button("+ Add Pipeline Slot"))
            {
                bool exists = false;
                for (const auto& p : sel->pipelines)
                {
                    if (p.index == newPipeIdx_) { exists = true; break; }
                }
                if (!exists)
                {
                    VisionPipelineConfig np;
                    np.index = newPipeIdx_;
                    np.name = "Pipeline " + std::to_string(newPipeIdx_);
                    sel->pipelines.push_back(np);
                    state.RunLinter();
                }
            }

            int removePipe = -1;
            for (size_t pi = 0; pi < sel->pipelines.size(); ++pi)
            {
                auto& p = sel->pipelines[pi];
                ImGui::PushID(static_cast<int>(pi));
                std::string hdr = "Slot " + std::to_string(p.index) + ": " + p.name + " (" + p.type + ")";
                if (ImGui::TreeNode(hdr.c_str()))
                {
                    char pName[96];
                    std::snprintf(pName, sizeof(pName), "%s", p.name.c_str());
                    if (ImGui::InputText("Name", pName, sizeof(pName))) p.name = pName;

                    int tIdx = 0;
                    for (int t = 0; t < IM_ARRAYSIZE(kPipelineTypes); ++t)
                    {
                        if (p.type == kPipelineTypes[t]) { tIdx = t; break; }
                    }
                    if (ImGui::Combo("Type", &tIdx, kPipelineTypes, IM_ARRAYSIZE(kPipelineTypes)))
                    {
                        p.type = kPipelineTypes[tIdx];
                    }

                    ImGui::Checkbox("JSON Dump Enabled", &p.jsonDumpEnabled);
                    if (p.type == "apriltag")
                    {
                        // Preset dropdown (no free text). An unknown value already in
                        // the sidecar stays selectable so it is visible, not silently
                        // rewritten; the linter flags it until a preset is picked.
                        std::vector<std::string> famLabels;
                        for (const char* f : kAprilTagFamilies)
                        {
                            famLabels.emplace_back(std::string(f) + (std::string(f) == "tag36h11" ? " (FRC)" : ""));
                        }
                        int famIdx = -1;
                        for (int f = 0; f < static_cast<int>(std::size(kAprilTagFamilies)); ++f)
                        {
                            if (p.tagFamily == kAprilTagFamilies[f]) { famIdx = f; break; }
                        }
                        if (famIdx < 0)
                        {
                            famLabels.push_back(p.tagFamily + " (unknown - pick a preset)");
                            famIdx = static_cast<int>(famLabels.size()) - 1;
                        }
                        std::vector<const char*> famPtrs;
                        for (const auto& l : famLabels) famPtrs.push_back(l.c_str());
                        if (ImGui::Combo("Tag Family", &famIdx, famPtrs.data(), static_cast<int>(famPtrs.size())))
                        {
                            if (famIdx >= 0 && famIdx < static_cast<int>(std::size(kAprilTagFamilies)))
                            {
                                p.tagFamily = kAprilTagFamilies[famIdx];
                                state.RunLinter();
                            }
                        }
                        ImGui::InputDouble("Decimate", &p.decimate, 0.5, 1.0, "%.1f");
                        p.decimate = std::clamp(p.decimate, 1.0, 8.0);
                        ImGui::Checkbox("Enable MegaTag2", &p.enableMegaTag2);
                        ImGui::InputInt("IMU Mode", &p.imuMode);
                    }
                    else if (p.type == "detector" || p.type == "classifier")
                    {
                        std::string cls = JoinClasses(p.targetClasses);
                        char clsBuf[256];
                        std::snprintf(clsBuf, sizeof(clsBuf), "%s", cls.c_str());
                        if (ImGui::InputText("Target Classes (csv)", clsBuf, sizeof(clsBuf)))
                        {
                            p.targetClasses = SplitClasses(clsBuf);
                        }
                        char modelBuf[384];
                        std::snprintf(modelBuf, sizeof(modelBuf), "%s", p.modelPath.c_str());
                        if (ImGui::InputText("ONNX Model (.onnx)", modelBuf, sizeof(modelBuf)))
                        {
                            p.modelPath = modelBuf;
                            state.RunLinter();
                        }
                        char lblBuf[384];
                        std::snprintf(lblBuf, sizeof(lblBuf), "%s", p.labelsPath.c_str());
                        if (ImGui::InputText("Labels (.txt)", lblBuf, sizeof(lblBuf)))
                        {
                            p.labelsPath = lblBuf;
                        }
                        if (ImGui::InputDouble("Confidence Threshold", &p.confidenceThreshold, 0.05, 0.1, "%.2f"))
                        {
                            p.confidenceThreshold = std::clamp(p.confidenceThreshold, 0.01, 0.99);
                        }
                        if (ImGui::InputDouble("NMS IoU Threshold", &p.nmsIouThreshold, 0.05, 0.1, "%.2f"))
                        {
                            p.nmsIouThreshold = std::clamp(p.nmsIouThreshold, 0.05, 0.95);
                        }
                    }
                    else if (p.type == "color")
                    {
                        double hMin[3] = { p.hsvMin[0], p.hsvMin[1], p.hsvMin[2] };
                        double hMax[3] = { p.hsvMax[0], p.hsvMax[1], p.hsvMax[2] };
                        if (ImGui::InputDouble("H Min", &hMin[0]) || ImGui::InputDouble("S Min", &hMin[1]) || ImGui::InputDouble("V Min", &hMin[2]))
                            p.hsvMin = { hMin[0], hMin[1], hMin[2] };
                        if (ImGui::InputDouble("H Max", &hMax[0]) || ImGui::InputDouble("S Max", &hMax[1]) || ImGui::InputDouble("V Max", &hMax[2]))
                            p.hsvMax = { hMax[0], hMax[1], hMax[2] };
                        if (ImGui::InputInt("Erosion Steps", &p.erosionSteps))
                            p.erosionSteps = std::clamp(p.erosionSteps, 0, 8);
                        if (ImGui::InputInt("Dilation Steps", &p.dilationSteps))
                            p.dilationSteps = std::clamp(p.dilationSteps, 0, 8);
                        if (ImGui::InputDouble("Min Aspect Ratio", &p.minAspectRatio, 0.05, 0.2, "%.2f"))
                            p.minAspectRatio = std::clamp(p.minAspectRatio, 0.01, 50.0);
                        if (ImGui::InputDouble("Max Aspect Ratio", &p.maxAspectRatio, 0.5, 1.0, "%.2f"))
                            p.maxAspectRatio = std::clamp(p.maxAspectRatio, 0.01, 50.0);
                        if (ImGui::InputDouble("Min Fullness", &p.minFullness, 0.05, 0.1, "%.2f"))
                            p.minFullness = std::clamp(p.minFullness, 0.0, 1.0);
                        static const char* kSortModes[] = { "largest", "smallest", "leftmost", "rightmost", "closest" };
                        int smIdx = 0;
                        for (int s = 0; s < IM_ARRAYSIZE(kSortModes); ++s)
                        {
                            if (p.sortMode == kSortModes[s]) { smIdx = s; break; }
                        }
                        if (ImGui::Combo("Sort Mode", &smIdx, kSortModes, IM_ARRAYSIZE(kSortModes)))
                        {
                            p.sortMode = kSortModes[smIdx];
                        }
                    }
                    ImGui::InputDouble("Min Area (%)", &p.minAreaPct, 0.01, 0.1, "%.3f");
                    ImGui::InputDouble("Max Area (%)", &p.maxAreaPct, 1.0, 5.0, "%.1f");

                    float cr[4] = {
                        static_cast<float>(p.cropRect[0]),
                        static_cast<float>(p.cropRect[1]),
                        static_cast<float>(p.cropRect[2]),
                        static_cast<float>(p.cropRect[3])
                    };
                    if (ImGui::InputFloat4("Crop [xMin,xMax,yMin,yMax]", cr))
                    {
                        for (int k = 0; k < 4; ++k) p.cropRect[k] = std::clamp(static_cast<double>(cr[k]), -1.0, 1.0);
                    }

                    if (ImGui::SmallButton("Delete Slot")) removePipe = static_cast<int>(pi);
                    ImGui::TreePop();
                }
                ImGui::PopID();
            }
            if (removePipe >= 0 && removePipe < static_cast<int>(sel->pipelines.size()))
            {
                sel->pipelines.erase(sel->pipelines.begin() + removePipe);
                state.RunLinter();
            }
        }

        ImGui::Spacing();
        for (size_t i = 0; i < cameras.size(); ++i)
        {
            if (cameras[i].name == state.selectedCamera) removeIdx = static_cast<int>(i);
        }
        if (removeIdx >= 0 && ImGui::Button("Remove Selected Camera", ImVec2(-1.0f, 0.0f)))
        {
            cameras.erase(cameras.begin() + removeIdx);
            state.selectedCamera.clear();
            state.RunLinter();
        }

        ImGui::PopTextWrapPos();
    }
}
