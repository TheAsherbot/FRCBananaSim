/**
 * @file BenchTelemetryPanel.cpp
 * @brief Live ImPlot mechanism telemetry, sensor readouts, and projectile shot metrics for MechanismBench.
 */

#include "Tools/MechanismBench/BenchTelemetryPanel.h"

#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/DifferentialComponent.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Robot/Sensors/Components/EncoderComponent.h"
#include "Robot/Sensors/Components/LimitSwitchComponent.h"

#include <imgui/imgui.h>
#include <implot.h>
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Tools::MechanismBench
{
    using namespace Robot::Mechanisms::Components;
    using namespace Robot::Sensors::Components;

    void BenchTelemetryPanel::Clear()
    {
        timeHistory_.clear();
        traces_.clear();
        nextSampleTimeS_ = 0.0;
        shotHistory_.clear();
    }

    void BenchTelemetryPanel::RecordShot(const BenchShotRecord& shot)
    {
        shotHistory_.push_back(shot);
        if (shotHistory_.size() > 12)
        {
            shotHistory_.erase(shotHistory_.begin());
        }
    }

    void BenchTelemetryPanel::Sample(
        double simTimeS,
        Core::ECS::Core::Scene& scene,
        const Robot::AssembledRobot& robot,
        const std::vector<MechControlEntry>& controls,
        const Control::SimOutputs& outputs)
    {
        (void)outputs;
        if (simTimeS + 1e-9 < nextSampleTimeS_) return;
        nextSampleTimeS_ = simTimeS + 0.025; // 40 Hz plot decimation

        timeHistory_.push_back(static_cast<float>(simTimeS));
        if (timeHistory_.size() > kHistorySize)
        {
            timeHistory_.erase(timeHistory_.begin());
        }

        for (const auto& e : controls)
        {
            auto it = robot.mechanismEntities.find(e.name);
            if (it == robot.mechanismEntities.end()) continue;

            auto& tr = traces_[e.name];
            if (tr.label.empty()) tr.label = e.name;

            float pos = 0.0f, vel = 0.0f, cur = 0.0f, volt = 0.0f;
            if (const auto* arm = scene.GetComponent<ArmComponent>(it->second))
            {
                pos = static_cast<float>(glm::degrees(arm->currentAngleRad));
                vel = static_cast<float>(glm::degrees(arm->currentVelocityRadPerSec));
                cur = static_cast<float>(arm->statorCurrentA);
                volt = static_cast<float>(arm->appliedVoltage);
            }
            else if (const auto* elev = scene.GetComponent<ElevatorComponent>(it->second))
            {
                pos = static_cast<float>(elev->totalCarriageHeightM);
                vel = static_cast<float>(elev->totalCarriageVelocityMps);
                cur = static_cast<float>(elev->statorCurrentA);
                volt = static_cast<float>(elev->appliedVoltage);
            }
            else if (const auto* fw = scene.GetComponent<FlywheelComponent>(it->second))
            {
                pos = static_cast<float>(glm::degrees(fw->angularPositionRad));
                vel = static_cast<float>(fw->angularVelocityRpm);
                cur = static_cast<float>(fw->statorCurrentA);
                volt = static_cast<float>(fw->appliedVoltage);
            }
            else if (const auto* diff = scene.GetComponent<DifferentialComponent>(it->second))
            {
                pos = static_cast<float>(glm::degrees(diff->jointPositionsRad.x));
                vel = static_cast<float>(glm::degrees(diff->jointVelocitiesRadS.x));
                cur = static_cast<float>(diff->motorStatorCurrentsA.x);
                volt = static_cast<float>(diff->commandedVoltageA);
            }

            auto pushSample = [&](std::vector<float>& buf, float v)
            {
                buf.push_back(v);
                if (buf.size() > kHistorySize) buf.erase(buf.begin());
            };
            pushSample(tr.pos, pos);
            pushSample(tr.vel, vel);
            pushSample(tr.currentA, cur);
            pushSample(tr.voltageV, volt);
        }
    }

    void BenchTelemetryPanel::Render(
        Core::ECS::Core::Scene& scene,
        const Robot::AssembledRobot& robot,
        const Control::SimOutputs& outputs,
        int activePieceCount,
        bool& showTrajectoryTrails)
    {
        ImGui::SetNextWindowPos(ImVec2(1186.0f, 544.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(400.0f, 342.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSizeConstraints(ImVec2(320.0f, 200.0f), ImVec2(540.0f, 10000.0f));

        ImGui::Begin("Bench Telemetry & Diagnostics", nullptr);

        // 1. Electrical Summary
        ImGui::Text("Bus: %.2f V | Total Current: %.1f A | Active Pieces: %d",
            outputs.batteryTerminalVoltage, outputs.totalBusCurrent, activePieceCount);
        ImGui::Checkbox("Show Piece Trajectory Trails", &showTrajectoryTrails);

        // 2. Live Mechanism Plots
        if (ImGui::CollapsingHeader("Mechanism Telemetry (ImPlot)", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (timeHistory_.size() >= 2 && !traces_.empty())
            {
                const float xMax = timeHistory_.back();
                const float xMin = std::max(0.0f, xMax - 10.0f);

                if (ImPlot::BeginPlot("Velocity / RPM", ImVec2(-1.0f, 120.0f), ImPlotFlags_NoMenus))
                {
                    ImPlot::SetupAxes("Time (s)", "deg/s | m/s | RPM", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    ImPlot::SetupAxisLimits(ImAxis_X1, xMin, std::max(xMin + 1.0f, xMax), ImGuiCond_Always);
                    for (const auto& [name, tr] : traces_)
                    {
                        const int n = static_cast<int>(std::min(timeHistory_.size(), tr.vel.size()));
                        if (n >= 2) ImPlot::PlotLine(name.c_str(), timeHistory_.data(), tr.vel.data(), n);
                    }
                    ImPlot::EndPlot();
                }

                if (ImPlot::BeginPlot("Position & Current", ImVec2(-1.0f, 120.0f), ImPlotFlags_NoMenus))
                {
                    ImPlot::SetupAxes("Time (s)", "deg / m / A", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    ImPlot::SetupAxisLimits(ImAxis_X1, xMin, std::max(xMin + 1.0f, xMax), ImGuiCond_Always);
                    for (const auto& [name, tr] : traces_)
                    {
                        const int np = static_cast<int>(std::min(timeHistory_.size(), tr.pos.size()));
                        if (np >= 2) ImPlot::PlotLine((name + " pos").c_str(), timeHistory_.data(), tr.pos.data(), np);
                        const int nc = static_cast<int>(std::min(timeHistory_.size(), tr.currentA.size()));
                        if (nc >= 2) ImPlot::PlotLine((name + " A").c_str(), timeHistory_.data(), tr.currentA.data(), nc);
                    }
                    ImPlot::EndPlot();
                }
            }
            else
            {
                ImGui::TextDisabled("Waiting for telemetry samples...");
            }
        }

        // 3. Sensor States
        if (ImGui::CollapsingHeader("Active Sensors", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (robot.sensorEntities.empty())
            {
                ImGui::TextDisabled("No sensors attached to isolated mechanisms.");
            }
            for (const auto& [sName, sEnt] : robot.sensorEntities)
            {
                if (const auto* bb = scene.GetComponent<BeamBreakComponent>(sEnt))
                {
                    ImGui::Text("%s (DIO %u): ", sName.c_str(), bb->dioChannel);
                    ImGui::SameLine();
                    if (bb->isBroken)
                        ImGui::TextColored(ImVec4(1.0f, 0.25f, 0.20f, 1.0f), "TRIPPED");
                    else
                        ImGui::TextColored(ImVec4(0.30f, 0.90f, 0.40f, 1.0f), "CLEAR");
                }
                else if (const auto* ls = scene.GetComponent<LimitSwitchComponent>(sEnt))
                {
                    ImGui::Text("%s (DIO %u): %s", sName.c_str(), ls->dioChannel,
                        ls->isTriggered ? "TRIGGERED" : "OPEN");
                }
                else if (const auto* enc = scene.GetComponent<EncoderComponent>(sEnt))
                {
                    double posRot = 0.0, velRps = 0.0;
                    if (enc->bindingType == EncoderBindingType::CANcoder && enc->slot < Control::MAX_CANCODER_SLOTS)
                    {
                        posRot = outputs.cancoderPositionsRot[enc->slot];
                        velRps = outputs.cancoderVelocitiesRps[enc->slot];
                    }
                    else if (enc->bindingType == EncoderBindingType::MotorRotor && enc->slot < Control::MAX_MOTOR_SLOTS)
                    {
                        posRot = outputs.rotorPositionsRot[enc->slot];
                        velRps = outputs.rotorVelocitiesRps[enc->slot];
                    }
                    else if (enc->bindingType == EncoderBindingType::DutyCycle && enc->slot < Control::MAX_DUTY_CYCLE_ENCODERS)
                    {
                        posRot = outputs.dutyCyclePositionsRot[enc->slot];
                    }
                    ImGui::Text("%s: %.3f rot | %.2f rps", sName.c_str(), posRot, velRps);
                }
            }
        }

        // 4. Projectile / Shot Metrics
        if (ImGui::CollapsingHeader("Projectile & Shot Metrics", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (shotHistory_.empty())
            {
                ImGui::TextDisabled("Spawn or launch a piece to measure exit speed & carry distance.");
            }
            else
            {
                const auto& last = shotHistory_.back();
                ImGui::TextColored(ImVec4(0.95f, 0.85f, 0.15f, 1.0f),
                    "Last (%s): Exit %.2f m/s | Elev %.1f deg | Dist %.2f m",
                    last.pieceName.c_str(), last.exitSpeedMps, last.exitElevDeg, last.carryDistanceM);
                if (ImGui::TreeNode("Recent Shots"))
                {
                    for (int i = static_cast<int>(shotHistory_.size()) - 1; i >= 0; --i)
                    {
                        const auto& s = shotHistory_[static_cast<size_t>(i)];
                        ImGui::BulletText("%s: %.2f m/s, %.1f deg, %.2f m",
                            s.pieceName.c_str(), s.exitSpeedMps, s.exitElevDeg, s.carryDistanceM);
                    }
                    ImGui::TreePop();
                }
            }
        }

        ImGui::End();
    }
}
