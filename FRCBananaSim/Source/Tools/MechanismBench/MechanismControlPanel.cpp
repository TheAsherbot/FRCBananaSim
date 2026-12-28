/**
 * @file MechanismControlPanel.cpp
 * @brief Left workbench panel for robot loading, multi-mechanism isolation, mount pose, and manual/robot-code control.
 */

#include "Tools/MechanismBench/MechanismControlPanel.h"

#include "Physics/Components/JointComponent.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/DifferentialComponent.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"

#include "Tools/Shared/DirectInputWidgets.h"
#include <imgui/imgui.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace FRCBananaSim::Tools::MechanismBench
{
    using namespace Robot::Mechanisms::Components;
    using Physics::Components::JointComponent;

    void MechanismControlPanel::RebuildControls(
        Core::ECS::Core::Scene& scene,
        const Robot::AssembledRobot& robot,
        const Robot::Schema::RobotSidecar& isolatedSidecar,
        Control::SimInputs& manualInputs)
    {
        entries_.clear();
        for (const auto& mechCfg : isolatedSidecar.mechanisms)
        {
            auto it = robot.mechanismEntities.find(mechCfg.name);
            if (it == robot.mechanismEntities.end()) continue;
            const auto entity = it->second;

            if (auto* arm = scene.GetComponent<ArmComponent>(entity))
            {
                MechControlEntry e;
                e.name = mechCfg.name;
                e.role = mechCfg.role;
                e.entity = entity;
                e.gearRatio = arm->gearRatio;
                e.brakeMode = arm->brakeMode;

                if (arm->jointEntity != Core::ECS::Core::invalidEntity)
                {
                    if (auto* jc = scene.GetComponent<JointComponent>(arm->jointEntity))
                    {
                        e.hasLimits = jc->hasLimits;
                        e.minLimit = jc->minLimit;
                        e.maxLimit = jc->maxLimit;
                    }
                }

                if (arm->actuatorType == ActuatorType::Servo)
                {
                    e.kind = MechControlKind::ServoPwm;
                    e.mode = MechManualMode::ServoPwm;
                    e.pwmChannel = arm->pwmChannel;
                    e.travelRangeDeg = (mechCfg.servo.travelRangeDeg > 1.0) ? mechCfg.servo.travelRangeDeg : 180.0;
                    const double initDeg = e.hasLimits ? glm::degrees(e.maxLimit) : 0.0;
                    e.servoNorm = static_cast<float>(std::clamp(0.5 + initDeg / e.travelRangeDeg, 0.0, 1.0));
                    if (e.pwmChannel < Control::MAX_PWM_CHANNELS)
                    {
                        manualInputs.pwmCommands[e.pwmChannel].isServo = true;
                        manualInputs.pwmCommands[e.pwmChannel].position = e.servoNorm;
                    }
                }
                else
                {
                    e.kind = MechControlKind::ArmJoint;
                    e.mode = MechManualMode::Voltage;
                    e.motorSlot = arm->GetPrimaryMotorSlot();
                    e.targetValue = 0.0f;
                }
                entries_.push_back(std::move(e));
            }
            else if (auto* elev = scene.GetComponent<ElevatorComponent>(entity))
            {
                MechControlEntry e;
                e.name = mechCfg.name;
                e.role = mechCfg.role;
                e.entity = entity;
                e.gearRatio = elev->gearRatio;
                e.brakeMode = elev->brakeMode;
                e.hasLimits = true;
                e.minLimit = elev->minHeightM;
                e.maxLimit = elev->maxHeightM;

                if (elev->actuatorType == ActuatorType::Servo)
                {
                    e.kind = MechControlKind::ServoPwm;
                    e.mode = MechManualMode::ServoPwm;
                    e.pwmChannel = elev->pwmChannel;
                    e.servoNorm = 0.5f;
                    if (e.pwmChannel < Control::MAX_PWM_CHANNELS)
                    {
                        manualInputs.pwmCommands[e.pwmChannel].isServo = true;
                        manualInputs.pwmCommands[e.pwmChannel].position = 0.5;
                    }
                }
                else
                {
                    e.kind = MechControlKind::Elevator;
                    e.mode = MechManualMode::Voltage;
                    e.motorSlot = elev->GetPrimaryMotorSlot();
                    e.targetValue = static_cast<float>(elev->minHeightM);
                }
                entries_.push_back(std::move(e));
            }
            else if (auto* fw = scene.GetComponent<FlywheelComponent>(entity))
            {
                MechControlEntry e;
                e.name = mechCfg.name;
                e.role = mechCfg.role;
                e.kind = MechControlKind::Flywheel;
                e.mode = MechManualMode::Voltage;
                e.entity = entity;
                e.motorSlot = fw->GetPrimaryMotorSlot();
                e.gearRatio = fw->gearRatio;
                e.brakeMode = fw->brakeMode;
                entries_.push_back(std::move(e));
            }
            else if (auto* diff = scene.GetComponent<DifferentialComponent>(entity))
            {
                MechControlEntry e;
                e.name = mechCfg.name;
                e.role = mechCfg.role;
                e.kind = MechControlKind::Differential;
                e.mode = (diff->actuatorType == ActuatorType::Servo)
                    ? MechManualMode::ServoPwm
                    : MechManualMode::DiffPitchRoll;
                e.entity = entity;
                e.motorSlot = diff->motorSlotA;
                e.motorSlotB = diff->motorSlotB;
                e.pwmChannel = diff->pwmChannelA;
                e.pwmChannelB = diff->pwmChannelB;
                e.brakeMode = diff->brakeModeA;
                entries_.push_back(std::move(e));
            }
        }
    }

    void MechanismControlPanel::ApplyManualInputs(
        double simTimeS,
        const Robot::AssembledRobot& robot,
        Control::SimInputs& manualInputs) const
    {
        for (const auto& e : entries_)
        {
            const Control::NeutralMode neutral = e.brakeMode
                ? Control::NeutralMode::Brake
                : Control::NeutralMode::Coast;

            if (e.kind == MechControlKind::ServoPwm)
            {
                if (e.pwmChannel < Control::MAX_PWM_CHANNELS)
                {
                    manualInputs.pwmCommands[e.pwmChannel].isServo = true;
                    manualInputs.pwmCommands[e.pwmChannel].position = std::clamp(static_cast<double>(e.servoNorm), 0.0, 1.0);
                }
                continue;
            }

            if (e.kind == MechControlKind::Differential)
            {
                if (e.mode == MechManualMode::ServoPwm)
                {
                    if (e.pwmChannel < Control::MAX_PWM_CHANNELS)
                    {
                        manualInputs.pwmCommands[e.pwmChannel].isServo = true;
                        manualInputs.pwmCommands[e.pwmChannel].position = std::clamp(0.5 + e.diffPitchV / 24.0, 0.0, 1.0);
                    }
                    if (e.pwmChannelB < Control::MAX_PWM_CHANNELS)
                    {
                        manualInputs.pwmCommands[e.pwmChannelB].isServo = true;
                        manualInputs.pwmCommands[e.pwmChannelB].position = std::clamp(0.5 + e.diffRollV / 24.0, 0.0, 1.0);
                    }
                }
                else
                {
                    double vA = e.commandedVoltage;
                    double vB = e.commandedVoltageB;
                    if (e.mode == MechManualMode::DiffPitchRoll)
                    {
                        vA = std::clamp(static_cast<double>(e.diffPitchV + e.diffRollV), -12.0, 12.0);
                        vB = std::clamp(static_cast<double>(e.diffPitchV - e.diffRollV), -12.0, 12.0);
                    }
                    if (e.motorSlot < Control::MAX_MOTOR_SLOTS)
                    {
                        auto& cmdA = manualInputs.motorCommands[e.motorSlot];
                        cmdA.mode = Control::MotorControlMode::Voltage;
                        cmdA.demand = vA;
                        cmdA.neutralMode = neutral;
                    }
                    if (e.motorSlotB < Control::MAX_MOTOR_SLOTS)
                    {
                        auto& cmdB = manualInputs.motorCommands[e.motorSlotB];
                        cmdB.mode = Control::MotorControlMode::Voltage;
                        cmdB.demand = vB;
                        cmdB.neutralMode = neutral;
                    }
                }
                continue;
            }

            if (e.motorSlot >= Control::MAX_MOTOR_SLOTS) continue;
            auto& cmd = manualInputs.motorCommands[e.motorSlot];
            cmd.neutralMode = neutral;

            switch (e.mode)
            {
            case MechManualMode::Voltage:
                cmd.mode = Control::MotorControlMode::Voltage;
                cmd.demand = e.commandedVoltage;
                break;

            case MechManualMode::Step:
                cmd.mode = Control::MotorControlMode::Voltage;
                cmd.demand = e.stepActive ? e.stepHighV : e.stepLowV;
                break;

            case MechManualMode::SineSweep:
                cmd.mode = Control::MotorControlMode::Voltage;
                cmd.demand = static_cast<double>(e.sineAmpV) *
                    std::sin(6.28318530718 * static_cast<double>(e.sineFreqHz) * simTimeS);
                break;

            case MechManualMode::ClosedLoop:
                if (e.kind == MechControlKind::Flywheel)
                {
                    cmd.mode = Control::MotorControlMode::VelocityVoltage;
                    cmd.demand = (static_cast<double>(e.targetValue) / 60.0) * 6.28318530718; // RPM -> rad/s
                    cmd.gains.kP = 0.08;
                    cmd.gains.kV = 12.0 / 600.0;
                    cmd.gains.kS = 0.15;
                }
                else if (e.kind == MechControlKind::Elevator)
                {
                    cmd.mode = Control::MotorControlMode::PositionVoltage;
                    cmd.demand = static_cast<double>(e.targetValue); // meters
                    cmd.gains.kP = 38.0;
                    cmd.gains.kD = 2.4;
                    cmd.gains.kG = 0.45;
                }
                else
                {
                    cmd.mode = Control::MotorControlMode::PositionVoltage;
                    cmd.demand = glm::radians(static_cast<double>(e.targetValue)); // deg -> rad
                    cmd.gains.kP = 18.0;
                    cmd.gains.kD = 0.9;
                }
                break;

            default:
                cmd.mode = Control::MotorControlMode::Voltage;
                cmd.demand = e.commandedVoltage;
                break;
            }
        }
        (void)robot;
    }

    void MechanismControlPanel::Render(
        Core::ECS::Core::Scene& scene,
        const Robot::AssembledRobot& robot,
        const Robot::Schema::RobotManifest& fullManifest,
        const Robot::Schema::RobotSidecar& fullSidecar,
        const Robot::MechanismIsolationReport& isoReport,
        Robot::MechanismIsolationOptions& isolation,
        const std::vector<std::pair<std::string, std::string>>& availableRobots,
        const std::string& currentRobotDir,
        const std::string& loadStatus,
        bool& autoReloadSidecar,
        bool& pinBaseRigidly,
        bool& carpetFloorEnabled,
        glm::vec3& mountOffsetEngine,
        glm::vec3& mountTiltDeg,
        bool& manualEnabled,
        bool& manualAutonomous,
        bool sharedConnected,
        bool sharedEStopped,
        bool wsRunning,
        bool wsConnected,
        bool& dsWsEnabled,
        bool& dsWsAuto,
        bool& showPhysicsColliders,
        bool& showActiveRollers,
        bool& hideSolidMeshes,
        bool& showGlbMeshes,
        const BenchAppCallbacks& callbacks,
        double fieldLengthM,
        double fieldWidthM)
    {
        ImGui::SetNextWindowPos(ImVec2(14.0f, 14.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(390.0f, 872.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSizeConstraints(ImVec2(320.0f, 300.0f), ImVec2(520.0f, 10000.0f));

        ImGui::Begin("MechanismBench — Mechanism & Control", nullptr);

        const float availW = ImGui::GetContentRegionAvail().x;
        const float spX = ImGui::GetStyle().ItemSpacing.x;
        const float btnW2 = (availW - spX) * 0.5f;

        // 1. Robot / CAD / Sidecar Source
        if (ImGui::CollapsingHeader("1. Robot & Sidecar", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (!availableRobots.empty())
            {
                int currentIdx = -1;
                for (int i = 0; i < static_cast<int>(availableRobots.size()); ++i)
                {
                    if (availableRobots[i].second == currentRobotDir)
                    {
                        currentIdx = i;
                        break;
                    }
                }
                const char* preview = (currentIdx >= 0) ? availableRobots[currentIdx].first.c_str() : "(Select Robot)";
                ImGui::SetNextItemWidth(availW * 0.65f);
                if (ImGui::BeginCombo("##RobotCombo", preview))
                {
                    for (int i = 0; i < static_cast<int>(availableRobots.size()); ++i)
                    {
                        const bool sel = (i == currentIdx);
                        if (ImGui::Selectable(availableRobots[i].first.c_str(), sel))
                        {
                            if (callbacks.openRobotFolder) callbacks.openRobotFolder(availableRobots[i].second);
                        }
                        if (sel) ImGui::SetItemDefaultFocus();
                    }
                    ImGui::EndCombo();
                }
                ImGui::SameLine();
            }
            if (ImGui::Button("Browse...", ImVec2(availW * 0.30f, 0.0f)))
            {
                if (callbacks.browseRobotFolder) callbacks.browseRobotFolder();
            }

            if (ImGui::Button("Launch SidecarConfigurator", ImVec2(btnW2, 0.0f)))
            {
                if (callbacks.launchSidecarConfigurator) callbacks.launchSidecarConfigurator();
            }
            ImGui::SameLine();
            if (ImGui::Button("Reload Sidecar", ImVec2(btnW2, 0.0f)))
            {
                if (callbacks.reloadFromDisk) callbacks.reloadFromDisk();
            }
            ImGui::Checkbox("Auto-Reload Sidecar on Save", &autoReloadSidecar);

            if (ImGui::Button("Save Bench Preset", ImVec2(btnW2, 0.0f)))
            {
                if (callbacks.savePresetDialog) callbacks.savePresetDialog();
            }
            ImGui::SameLine();
            if (ImGui::Button("Load Bench Preset", ImVec2(btnW2, 0.0f)))
            {
                if (callbacks.loadPresetDialog) callbacks.loadPresetDialog();
            }

            if (!loadStatus.empty())
            {
                ImGui::TextWrapped("%s", loadStatus.c_str());
            }
        }

        // 2. Mechanism Isolation Selector (1..N mechanisms)
        if (ImGui::CollapsingHeader("2. Mechanism Isolation (Pick 1..N)", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (fullSidecar.mechanisms.empty())
            {
                ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.25f, 1.0f),
                    "No mechanisms defined in sidecar.json.\nClick 'Launch SidecarConfigurator' to create a mechanism sidecar.");
            }
            else
            {
                bool isolationChanged = false;
                if (ImGui::SmallButton("Select All"))
                {
                    isolation.selectedMechanisms.clear();
                    for (const auto& m : fullSidecar.mechanisms) isolation.selectedMechanisms.push_back(m.name);
                    isolationChanged = true;
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("Clear"))
                {
                    isolation.selectedMechanisms.clear();
                    isolationChanged = true;
                }
                ImGui::SameLine();
                ImGui::TextDisabled("(%zu / %zu selected)", isolation.selectedMechanisms.size(), fullSidecar.mechanisms.size());

                for (const auto& mech : fullSidecar.mechanisms)
                {
                    auto it = std::find(isolation.selectedMechanisms.begin(), isolation.selectedMechanisms.end(), mech.name);
                    bool selected = (it != isolation.selectedMechanisms.end());
                    std::string label = mech.name + " [" + mech.role + "]";
                    if (!mech.controllers.empty())
                    {
                        label += " (CAN " + std::to_string(mech.controllers.front().canId) + ")";
                    }
                    else if (mech.actuatorType == "servo")
                    {
                        label += " (PWM " + std::to_string(mech.servo.pwmChannel) + ")";
                    }
                    if (ImGui::Checkbox(label.c_str(), &selected))
                    {
                        if (selected) isolation.selectedMechanisms.push_back(mech.name);
                        else if (it != isolation.selectedMechanisms.end()) isolation.selectedMechanisms.erase(it);
                        isolationChanged = true;
                    }
                }

                ImGui::Separator();
                if (ImGui::Checkbox("Include Coupled & Child Parts", &isolation.includeCoupledAndChildMechanisms))
                    isolationChanged = true;
                if (ImGui::Checkbox("Include Root/Base Colliders", &isolation.includeRootLinkColliders))
                    isolationChanged = true;
                if (isolation.includeRootLinkColliders)
                {
                    if (ImGui::Checkbox("Include Bumpers", &isolation.includeBumpers))
                        isolationChanged = true;
                }
                else
                {
                    isolation.includeBumpers = false;
                }
                if (ImGui::Checkbox("Keep Root IMU (for Robot Code)", &isolation.includeRootImu))
                    isolationChanged = true;

                if (ImGui::TreeNode("Per-Link & Net Overrides"))
                {
                    for (const auto& link : fullManifest.links)
                    {
                        if (link.isRoot) continue;
                        auto lIt = std::find(isolation.extraIncludedLinks.begin(), isolation.extraIncludedLinks.end(), link.name);
                        bool extra = (lIt != isolation.extraIncludedLinks.end());
                        if (ImGui::Checkbox(("Force Link: " + link.name).c_str(), &extra))
                        {
                            if (extra) isolation.extraIncludedLinks.push_back(link.name);
                            else if (lIt != isolation.extraIncludedLinks.end()) isolation.extraIncludedLinks.erase(lIt);
                            isolationChanged = true;
                        }
                    }
                    for (const auto& net : fullSidecar.nets)
                    {
                        auto nIt = std::find(isolation.enabledNets.begin(), isolation.enabledNets.end(), net.name);
                        bool on = (nIt != isolation.enabledNets.end());
                        if (ImGui::Checkbox(("Net: " + net.name).c_str(), &on))
                        {
                            if (on) isolation.enabledNets.push_back(net.name);
                            else if (nIt != isolation.enabledNets.end()) isolation.enabledNets.erase(nIt);
                            isolationChanged = true;
                        }
                    }
                    ImGui::TreePop();
                }

                if (isolationChanged && callbacks.rebuildIsolation)
                {
                    callbacks.rebuildIsolation();
                }

                if (!isoReport.ok && !isoReport.errorMessage.empty())
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.35f, 1.0f), "%s", isoReport.errorMessage.c_str());
                }
                else if (isoReport.ok)
                {
                    ImGui::TextDisabled("Active: %zu mech(s), %zu link(s), %zu roller(s), %zu sensor(s)",
                        isoReport.includedMechanisms.size(),
                        isoReport.includedLinks.size(),
                        isoReport.includedRollers.size(),
                        isoReport.includedSensors.size());
                }
            }
        }

        // 3. Test Stand Mount & Visuals
        if (ImGui::CollapsingHeader("3. Mount Stand, Floor & Visuals", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (ImGui::Checkbox("Pin Base Rigidly (No Tip/Drift)", &pinBaseRigidly))
            {
                if (callbacks.rebuildIsolation) callbacks.rebuildIsolation();
            }
            if (ImGui::Checkbox("Carpet Floor (y = 0)", &carpetFloorEnabled))
            {
                if (callbacks.toggleCarpetFloor) callbacks.toggleCarpetFloor();
            }
            ImGui::PushItemWidth(availW * 0.55f);
            {
                // Slider travel spans the loaded field (engine X = field
                // width, Z = field length, centered on the bench origin);
                // no field loaded falls back to a full FRC field. Typed
                // entry may go further by hand.
                const float halfW = static_cast<float>((fieldWidthM > 0.1 ? fieldWidthM : 8.03) * 0.5);
                const float halfL = static_cast<float>((fieldLengthM > 0.1 ? fieldLengthM : 16.51) * 0.5);
                const float mins[3] = { -halfW, 0.0f, -halfL };
                const float maxs[3] = { halfW, 3.0f, halfL };
                Widgets::SliderFloat3WithDirectInput("Mount Offset XYZ (m)", &mountOffsetEngine.x,
                    -halfL, halfL, "%.3f", 72.0f, mins, maxs, -50.0f, 50.0f);
            }
            Widgets::SliderFloat3WithDirectInput("Mount Tilt Y/P/R (deg)", &mountTiltDeg.x, -90.0f, 90.0f, "%.1f");
            ImGui::PopItemWidth();
            if (ImGui::SmallButton("Reset Mount"))
            {
                mountOffsetEngine = { 0.0f, 0.0f, 0.0f };
                mountTiltDeg = { 0.0f, 0.0f, 0.0f };
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Zero Mechanism Poses"))
            {
                if (callbacks.resetMechanismPoses) callbacks.resetMechanismPoses();
            }

            ImGui::Checkbox("Physics Colliders", &showPhysicsColliders);
            ImGui::SameLine();
            ImGui::Checkbox("Rollers", &showActiveRollers);
            ImGui::Checkbox("Show CAD GLB", &showGlbMeshes);
            ImGui::SameLine();
            ImGui::Checkbox("Hide Solid Meshes", &hideSolidMeshes);
        }

        // 4. Control Source (Robot Code vs Manual)
        const bool transportConnected = sharedConnected || wsConnected;
        if (ImGui::CollapsingHeader("4. Control Source (Optional Robot Code)", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (sharedConnected)
            {
                ImGui::TextColored(ImVec4(0.15f, 0.95f, 0.35f, 1.0f),
                    "Shared Memory CONNECTED%s", sharedEStopped ? " [E-STOPPED]" : "");
            }
            else if (wsConnected)
            {
                ImGui::TextColored(ImVec4(0.15f, 0.95f, 0.35f, 1.0f),
                    "HALSim WebSocket CONNECTED (:3300)");
                if (ImGui::Checkbox("DS Enabled", &dsWsEnabled)) {}
                ImGui::SameLine();
                if (ImGui::Checkbox("Autonomous", &dsWsAuto)) {}
            }
            else
            {
                ImGui::TextColored(wsRunning ? ImVec4(0.95f, 0.80f, 0.25f, 1.0f) : ImVec4(0.95f, 0.40f, 0.30f, 1.0f),
                    wsRunning ? "Listening on ws://127.0.0.1:3300/wpilibws (Manual Active)" : "Manual Active (WS Port 3300 busy)");
                ImGui::Checkbox("Bench Enabled", &manualEnabled);
                ImGui::SameLine();
                ImGui::Checkbox("Autonomous", &manualAutonomous);
            }

            if (!isoReport.ignoredDeviceDescriptions.empty() && ImGui::TreeNode("Ignored Unselected Devices (Safe for Robot Code)"))
            {
                for (const auto& d : isoReport.ignoredDeviceDescriptions)
                {
                    ImGui::BulletText("%s", d.c_str());
                }
                ImGui::TreePop();
            }
        }

        // 5. Manual Mechanism Controls
        if (ImGui::CollapsingHeader("5. Mechanism Controls", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (transportConnected)
            {
                ImGui::TextDisabled("WPILib robot code owns commands while connected.");
            }
            if (entries_.empty())
            {
                ImGui::TextDisabled("No active mechanisms assembled.");
            }
            ImGui::BeginDisabled(transportConnected || !manualEnabled);
            for (size_t i = 0; i < entries_.size(); ++i)
            {
                auto& e = entries_[i];
                ImGui::PushID(static_cast<int>(i));
                if (ImGui::TreeNodeEx(e.name.c_str(), ImGuiTreeNodeFlags_DefaultOpen, "%s [%s]", e.name.c_str(), e.role.c_str()))
                {
                    if (e.kind == MechControlKind::ServoPwm)
                    {
                        Widgets::SliderWithDirectInput("Servo Position [0..1]", &e.servoNorm, 0.0f, 1.0f, "%.3f", 170.0f);
                    }
                    else if (e.kind == MechControlKind::Differential)
                    {
                        const char* modes[] = { "Voltage A/B", "Closed-Loop", "Step", "Sine", "Servo", "Pitch / Roll" };
                        int mIdx = static_cast<int>(e.mode);
                        if (ImGui::Combo("Mode", &mIdx, modes, IM_ARRAYSIZE(modes)))
                            e.mode = static_cast<MechManualMode>(mIdx);
                        if (e.mode == MechManualMode::DiffPitchRoll)
                        {
                            Widgets::SliderWithDirectInput("Pitch Drive (V)", &e.diffPitchV, -12.0f, 12.0f, "%.2f V", 170.0f);
                            Widgets::SliderWithDirectInput("Roll Drive (V)", &e.diffRollV, -12.0f, 12.0f, "%.2f V", 170.0f);
                        }
                        else
                        {
                            Widgets::SliderWithDirectInput("Motor A (V)", &e.commandedVoltage, -12.0f, 12.0f, "%.2f V", 170.0f);
                            Widgets::SliderWithDirectInput("Motor B (V)", &e.commandedVoltageB, -12.0f, 12.0f, "%.2f V", 170.0f);
                        }
                        if (ImGui::SmallButton("Zero"))
                        {
                            e.commandedVoltage = 0.0f;
                            e.commandedVoltageB = 0.0f;
                            e.diffPitchV = 0.0f;
                            e.diffRollV = 0.0f;
                        }
                    }
                    else
                    {
                        const char* modes[] = { "Voltage", "Closed-Loop Target", "Step Input", "Sine Sweep" };
                        int mIdx = std::clamp(static_cast<int>(e.mode), 0, 3);
                        if (ImGui::Combo("Drive Mode", &mIdx, modes, IM_ARRAYSIZE(modes)))
                            e.mode = static_cast<MechManualMode>(mIdx);

                        if (e.mode == MechManualMode::Voltage)
                        {
                            Widgets::SliderWithDirectInput("Voltage (V)", &e.commandedVoltage, -12.0f, 12.0f, "%.2f V", 170.0f);
                            ImGui::SameLine();
                            if (ImGui::SmallButton("0V")) e.commandedVoltage = 0.0f;
                        }
                        else if (e.mode == MechManualMode::ClosedLoop)
                        {
                            if (e.kind == MechControlKind::Flywheel)
                            {
                                Widgets::SliderWithDirectInput("Target (RPM)", &e.targetValue, -7000.0f, 7000.0f, "%.0f RPM", 170.0f);
                            }
                            else if (e.kind == MechControlKind::Elevator)
                            {
                                float minM = static_cast<float>(e.minLimit);
                                float maxM = static_cast<float>(std::max(e.minLimit + 0.05, e.maxLimit));
                                Widgets::SliderWithDirectInput("Target (m)", &e.targetValue, minM, maxM, "%.3f m", 170.0f);
                            }
                            else
                            {
                                float minDeg = e.hasLimits ? static_cast<float>(glm::degrees(e.minLimit)) : -180.0f;
                                float maxDeg = e.hasLimits ? static_cast<float>(glm::degrees(e.maxLimit)) : 180.0f;
                                Widgets::SliderWithDirectInput("Target (deg)", &e.targetValue, minDeg, maxDeg, "%.1f deg", 170.0f);
                            }
                        }
                        else if (e.mode == MechManualMode::Step)
                        {
                            Widgets::SliderWithDirectInput("Base (V)", &e.stepLowV, -12.0f, 12.0f, "%.1f V", 170.0f);
                            Widgets::SliderWithDirectInput("Step (V)", &e.stepHighV, -12.0f, 12.0f, "%.1f V", 170.0f);
                            ImGui::Checkbox("Apply Step", &e.stepActive);
                        }
                        else if (e.mode == MechManualMode::SineSweep)
                        {
                            Widgets::SliderWithDirectInput("Amplitude (V)", &e.sineAmpV, 0.0f, 12.0f, "%.1f V", 170.0f);
                            Widgets::SliderWithDirectInput("Freq (Hz)", &e.sineFreqHz, 0.1f, 5.0f, "%.2f Hz", 170.0f);
                        }
                    }

                    if (e.kind != MechControlKind::ServoPwm)
                    {
                        ImGui::Checkbox("Brake Neutral", &e.brakeMode);
                    }
                    ImGui::TreePop();
                }
                ImGui::PopID();
            }
            ImGui::EndDisabled();

            if (!robot.rollerEntities.empty() && ImGui::TreeNode("Coupled Rollers"))
            {
                for (const auto& [rName, rEnt] : robot.rollerEntities)
                {
                    if (const auto* rc = scene.GetComponent<RollerComponent>(rEnt))
                    {
                        // RollerComponent omega is not written back by the
                        // contact system; read the driver's live omega.
                        double omega = rc->angularVelocityRadPerSec;
                        if (const auto* fw = scene.GetComponent<FlywheelComponent>(rc->driverEntity))
                            omega = fw->angularVelocityRadPerSec * rc->speedRatio * (rc->inverted ? -1.0 : 1.0);
                        const double surfMps = omega * rc->radiusM;
                        ImGui::BulletText("%s (%s): %.2f m/s (r=%.1f mm)",
                            rName.c_str(), rc->driverMechanism.c_str(), surfMps, rc->radiusM * 1000.0);
                    }
                }
                ImGui::TreePop();
            }
        }

        ImGui::End();
    }
}
