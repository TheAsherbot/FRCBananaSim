#include "CalibrationPlotPanels.h"

#include "Recording/UnitConversion.h"

#include <imgui.h>
#include <implot.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace FRCBananaSim::Tools::CalibrationConfigurator
{
    namespace
    {
        constexpr double RAD_TO_DEG = 180.0 / 3.14159265358979323846;

        ImPlotSpec MakeLineSpec(const ImVec4& col, float weight = 2.0f)
        {
            ImPlotSpec s;
            s.LineColor = col;
            s.LineWeight = weight;
            return s;
        }

        void RenderDualAndResidualPlot(
            const char* plotTitle,
            const char* yLabel,
            const std::vector<double>& times,
            const std::vector<double>& realVals,
            const std::vector<double>& simVals,
            const std::vector<double>& baselineVals,
            double holdoutTimeS,
            double& currentTimeS,
            const ImVec2& size)
        {
            if (times.empty() || realVals.size() != times.size()) return;

            if (ImPlot::BeginPlot(plotTitle, size))
            {
                ImPlot::SetupAxes("Time (s)", yLabel, ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                const int n = static_cast<int>(times.size());
                ImPlot::PlotLine("Real Log", times.data(), realVals.data(), n, MakeLineSpec(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), 2.0f));
                if (baselineVals.size() == times.size())
                {
                    ImPlot::PlotLine("Baseline-Sim", times.data(), baselineVals.data(), n, MakeLineSpec(ImVec4(0.72f, 0.62f, 0.96f, 0.85f), 1.6f));
                }
                if (simVals.size() == times.size())
                {
                    ImPlot::PlotLine(
                        baselineVals.size() == times.size() ? "Candidate-Sim" : "Sim 1 kHz",
                        times.data(), simVals.data(), n, MakeLineSpec(ImVec4(0.98f, 0.78f, 0.25f, 1.0f), 2.0f));
                    std::vector<double> residual(times.size());
                    for (size_t i = 0; i < times.size(); ++i)
                    {
                        residual[i] = simVals[i] - realVals[i];
                    }
                    ImPlot::PlotLine("Residual (Sim-Real)", times.data(), residual.data(), n, MakeLineSpec(ImVec4(0.95f, 0.35f, 0.40f, 0.9f), 1.4f));
                }
                if (holdoutTimeS > times.front() && holdoutTimeS < times.back())
                {
                    double hx = holdoutTimeS;
                    ImPlot::DragLineX(99, &hx, ImVec4(0.3f, 0.95f, 0.45f, 0.7f), 1.5f, ImPlotDragToolFlags_NoInputs);
                    ImPlot::TagX(holdoutTimeS, ImVec4(0.25f, 0.85f, 0.40f, 1.0f), "Holdout");
                }
                ImPlot::DragLineX(1, &currentTimeS, ImVec4(1.0f, 1.0f, 0.45f, 0.95f), 2.2f);
                ImPlot::EndPlot();
            }
        }
    } // namespace

    void CalibrationPlotPanels::RenderComparisonPlots(
        const Calibration::CalibrationLogBundle& realBundle,
        const Calibration::CalibrationLogBundle* simBundle,
        const Calibration::ReplayRmsMetrics* fullMetrics,
        const Calibration::ReplayRmsMetrics* holdoutMetrics,
        double& currentTimeS,
        int& selectedModule,
        const Calibration::CalibrationLogBundle* baselineSimBundle)
    {
        if (realBundle.samples.empty())
        {
            ImGui::TextDisabled("Load a calibration log bundle or recording to inspect Real vs 1 kHz Sim traces.");
            return;
        }

        const size_t n = realBundle.samples.size();
        const size_t nSim = simBundle ? std::min(n, simBundle->samples.size()) : 0;
        const size_t nBase = baselineSimBundle ? std::min(n, baselineSimBundle->samples.size()) : 0;
        const size_t trainEnd = std::min(realBundle.GetTrainEndIndex(), n - 1);
        const double holdoutTimeS = realBundle.samples[trainEnd].timestampS;

        std::vector<double> t(n);
        for (size_t i = 0; i < n; ++i) t[i] = realBundle.samples[i].timestampS;

        if (fullMetrics || holdoutMetrics)
        {
            ImGui::Text("Holdout Split @ t=%.2f s (%.0f%%)  |  ", holdoutTimeS, realBundle.holdoutFraction * 100.0);
            ImGui::SameLine();
            if (holdoutMetrics)
            {
                ImGui::TextColored(
                    ImVec4(0.45f, 0.95f, 0.55f, 1.0f),
                    "Holdout RMS: Vbat=%.3fV | SteerPos=%.2f deg | SteerVel=%.1f deg/s | DriveVel=%.2f rad/s | MechPos=%.4f",
                    holdoutMetrics->batteryVoltageRmsV,
                    holdoutMetrics->steerPosRmsDeg,
                    holdoutMetrics->steerVelRmsDegps,
                    holdoutMetrics->driveVelRmsRadps,
                    holdoutMetrics->mechPosRmsSI);
            }
        }

        selectedModule = std::clamp(selectedModule, 0, 3);
        ImGui::SetNextItemWidth(160.0f);
        ImGui::SliderInt("Swerve Module", &selectedModule, 0, 3, "M%d");

        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float plotW = std::max(260.0f, (avail.x - 10.0f) * 0.5f);
        const float plotH = std::max(170.0f, (avail.y - 14.0f) * 0.5f);
        const ImVec2 plotSz(plotW, plotH);

        // Plot 1: Steer Angle (deg)
        {
            std::vector<double> rVal(n), sVal(nSim), bVal(nBase);
            for (size_t i = 0; i < n; ++i) rVal[i] = realBundle.samples[i].steerPosRad[selectedModule] * RAD_TO_DEG;
            for (size_t i = 0; i < nSim; ++i) sVal[i] = simBundle->samples[i].steerPosRad[selectedModule] * RAD_TO_DEG;
            for (size_t i = 0; i < nBase; ++i) bVal[i] = baselineSimBundle->samples[i].steerPosRad[selectedModule] * RAD_TO_DEG;
            char title[64];
            std::snprintf(title, sizeof(title), "Module M%d Steer Angle (deg)##P1", selectedModule);
            RenderDualAndResidualPlot(title, "deg", t, rVal, sVal, bVal, holdoutTimeS, currentTimeS, plotSz);
        }
        ImGui::SameLine();

        // Plot 2: Steer Velocity (deg/s) or Drive Velocity (rad/s)
        {
            std::vector<double> rVal(n), sVal(nSim), bVal(nBase);
            const bool isDriveTest = (realBundle.testType == Calibration::LogTestType::DriveCoast ||
                                      realBundle.testType == Calibration::LogTestType::DriveTraction ||
                                      realBundle.testType == Calibration::LogTestType::FullSwerve);
            if (isDriveTest)
            {
                for (size_t i = 0; i < n; ++i) rVal[i] = realBundle.samples[i].driveVelRadps[selectedModule];
                for (size_t i = 0; i < nSim; ++i) sVal[i] = simBundle->samples[i].driveVelRadps[selectedModule];
                for (size_t i = 0; i < nBase; ++i) bVal[i] = baselineSimBundle->samples[i].driveVelRadps[selectedModule];
                RenderDualAndResidualPlot("Drive Wheel Velocity (rad/s)##P2", "rad/s", t, rVal, sVal, bVal, holdoutTimeS, currentTimeS, plotSz);
            }
            else
            {
                for (size_t i = 0; i < n; ++i) rVal[i] = realBundle.samples[i].steerVelRadps[selectedModule] * RAD_TO_DEG;
                for (size_t i = 0; i < nSim; ++i) sVal[i] = simBundle->samples[i].steerVelRadps[selectedModule] * RAD_TO_DEG;
                for (size_t i = 0; i < nBase; ++i) bVal[i] = baselineSimBundle->samples[i].steerVelRadps[selectedModule] * RAD_TO_DEG;
                RenderDualAndResidualPlot("Steer Angular Velocity (deg/s)##P2", "deg/s", t, rVal, sVal, bVal, holdoutTimeS, currentTimeS, plotSz);
            }
        }

        // Plot 3: Battery Voltage (V)
        {
            std::vector<double> rVal(n), sVal(nSim), bVal(nBase);
            for (size_t i = 0; i < n; ++i) rVal[i] = realBundle.samples[i].batteryVoltageV;
            for (size_t i = 0; i < nSim; ++i) sVal[i] = simBundle->samples[i].batteryVoltageV;
            for (size_t i = 0; i < nBase; ++i) bVal[i] = baselineSimBundle->samples[i].batteryVoltageV;
            RenderDualAndResidualPlot("Battery Terminal Voltage (V)##P3", "V", t, rVal, sVal, bVal, holdoutTimeS, currentTimeS, plotSz);
        }
        ImGui::SameLine();

        // Plot 4: Mechanism State or Chassis Speed
        {
            std::vector<double> rVal(n), sVal(nSim), bVal(nBase);
            const bool isMech = (realBundle.testType == Calibration::LogTestType::Flywheel ||
                                 realBundle.testType == Calibration::LogTestType::Intake ||
                                 realBundle.testType == Calibration::LogTestType::Arm ||
                                 realBundle.testType == Calibration::LogTestType::Elevator ||
                                 realBundle.testType == Calibration::LogTestType::Differential ||
                                 realBundle.testType == Calibration::LogTestType::Coupled);
            if (isMech)
            {
                const bool useVel = (realBundle.testType == Calibration::LogTestType::Flywheel ||
                                     realBundle.testType == Calibration::LogTestType::Intake);
                for (size_t i = 0; i < n; ++i) rVal[i] = useVel ? realBundle.samples[i].mechVelSI : realBundle.samples[i].mechPosSI;
                for (size_t i = 0; i < nSim; ++i) sVal[i] = useVel ? simBundle->samples[i].mechVelSI : simBundle->samples[i].mechPosSI;
                for (size_t i = 0; i < nBase; ++i) bVal[i] = useVel ? baselineSimBundle->samples[i].mechVelSI : baselineSimBundle->samples[i].mechPosSI;
                RenderDualAndResidualPlot(
                    useVel ? "Mechanism Speed (rad/s)##P4" : "Mechanism Position (rad or m)##P4",
                    useVel ? "rad/s" : "SI",
                    t, rVal, sVal, bVal, holdoutTimeS, currentTimeS, plotSz);
            }
            else
            {
                for (size_t i = 0; i < n; ++i) rVal[i] = std::hypot(realBundle.samples[i].chassisVxMps, realBundle.samples[i].chassisVyMps);
                for (size_t i = 0; i < nSim; ++i) sVal[i] = std::hypot(simBundle->samples[i].chassisVxMps, simBundle->samples[i].chassisVyMps);
                for (size_t i = 0; i < nBase; ++i) bVal[i] = std::hypot(baselineSimBundle->samples[i].chassisVxMps, baselineSimBundle->samples[i].chassisVyMps);
                RenderDualAndResidualPlot("Chassis Speed (m/s)##P4", "m/s", t, rVal, sVal, bVal, holdoutTimeS, currentTimeS, plotSz);
            }
        }

        if (!t.empty())
        {
            currentTimeS = std::clamp(currentTimeS, t.front(), t.back());
        }
    }

    void CalibrationPlotPanels::RenderChannelSeriesPlot(
        const std::string& title,
        const std::string& yLabel,
        const std::vector<ChannelSeries>& series,
        float heightPx)
    {
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const ImVec2 size(std::max(240.0f, avail.x), std::max(120.0f, heightPx));
        if (ImPlot::BeginPlot(title.c_str(), size))
        {
            ImPlot::SetupAxes("Time (s, robot FPGA)", yLabel.c_str(),
                              ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            for (const auto& s : series)
            {
                if (s.timesS.empty() || s.timesS.size() != s.values.size())
                {
                    continue;
                }
                ImPlot::PlotLine(s.label.c_str(), s.timesS.data(), s.values.data(),
                                 static_cast<int>(s.timesS.size()));
            }
            ImPlot::EndPlot();
        }
    }

    void CalibrationPlotPanels::RenderLiveMechanismPlots(
        const Recording::RecordingSchema& schemaIn,
        const std::vector<Recording::Frame>& framesIn,
        const std::vector<std::string>& activeMechanisms,
        const Robot::Schema::RobotSidecar* sidecar)
    {
        // Motor rotations -> mechanism SI from the sidecar, labeled.
        Recording::Recording live;
        live.schema = schemaIn;
        live.frames = framesIn;
        Recording::UnitConversionResult converted;
        const Recording::RecordingSchema* schemaPtr = &schemaIn;
        const std::vector<Recording::Frame>* framesPtr = &framesIn;
        if (sidecar && Recording::HasMotorUnitChannels(schemaIn))
        {
            converted = Recording::ConvertMotorUnitsToSI(live, *sidecar);
            for (const auto& err : converted.errors)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.35f, 1.0f), "%s", err.c_str());
            }
            for (const auto& note : converted.notes)
            {
                ImGui::TextDisabled("Converted: %s", note.c_str());
            }
            if (converted.Ok())
            {
                schemaPtr = &converted.recording.schema;
                framesPtr = &converted.recording.frames;
            }
        }
        const Recording::RecordingSchema& schema = *schemaPtr;
        const std::vector<Recording::Frame>& frames = *framesPtr;
        if (frames.empty())
        {
            ImGui::TextDisabled("Waiting for live frames on /BananaSim/Frames...");
            return;
        }
        if (schema.mechanisms.empty())
        {
            ImGui::TextDisabled("No recording schema yet; live plots need the schema to name channels.");
            return;
        }

        // Active set first; fall back to every registered mechanism so the
        // plots are never blank just because SetActive was not called.
        std::vector<std::string> mechNames = activeMechanisms;
        if (mechNames.empty())
        {
            for (const auto& m : schema.mechanisms)
            {
                mechNames.push_back(m.name);
            }
        }

        const float availY = ImGui::GetContentRegionAvail().y;
        const float perMechH = std::max(
            150.0f, availY / static_cast<float>(std::max<size_t>(1, mechNames.size())));

        for (const auto& mechName : mechNames)
        {
            const Recording::MechanismChannels* mech = nullptr;
            for (const auto& m : schema.mechanisms)
            {
                if (m.name == mechName)
                {
                    mech = &m;
                    break;
                }
            }
            if (!mech)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.20f, 1.0f),
                                   "Active mechanism '%s' is not in the recording schema.",
                                   mechName.c_str());
                continue;
            }

            auto buildSeries = [&](const char* channelKey, const char* label) {
                ChannelSeries s;
                s.key = mechName + "." + channelKey;
                s.label = label;
                const int idx = schema.ChannelIndex(mechName, channelKey);
                if (idx < 0)
                {
                    return s;
                }
                for (const auto& ch : mech->channels)
                {
                    if (ch.key == channelKey)
                    {
                        s.unit = ch.unit;
                        break;
                    }
                }
                s.timesS.reserve(frames.size());
                s.values.reserve(frames.size());
                for (const auto& f : frames)
                {
                    if (idx < static_cast<int>(f.values.size()))
                    {
                        s.timesS.push_back(f.fpgaTimeS);
                        s.values.push_back(static_cast<double>(f.values[idx]));
                    }
                }
                return s;
            };

            // Voltage plot: measured applied V against commanded demand.
            // Both are measured/recorded values, never priors.
            std::vector<ChannelSeries> voltage;
            {
                ChannelSeries applied = buildSeries("appliedV", "applied V (measured)");
                ChannelSeries demand = buildSeries("cmdDemand", "cmd demand");
                if (!applied.timesS.empty()) voltage.push_back(std::move(applied));
                if (!demand.timesS.empty()) voltage.push_back(std::move(demand));
            }
            std::vector<ChannelSeries> motion;
            {
                ChannelSeries pos = buildSeries("pos", "pos");
                if (!pos.unit.empty()) pos.label = "pos (" + pos.unit + ")";
                ChannelSeries vel = buildSeries("vel", "vel");
                if (!vel.unit.empty()) vel.label = "vel (" + vel.unit + ")";
                ChannelSeries cur = buildSeries("statorA", "stator A");
                if (!pos.timesS.empty()) motion.push_back(std::move(pos));
                if (!vel.timesS.empty()) motion.push_back(std::move(vel));
                if (!cur.timesS.empty()) motion.push_back(std::move(cur));
            }
            if (voltage.empty() && motion.empty())
            {
                // Unknown channel layout (e.g. battery/swerve expansions):
                // plot the mechanism's first channels by key rather than
                // showing nothing.
                std::vector<ChannelSeries> generic;
                for (size_t i = 0; i < mech->channels.size() && generic.size() < 4; ++i)
                {
                    ChannelSeries s = buildSeries(mech->channels[i].key.c_str(),
                                                  mech->channels[i].key.c_str());
                    if (!s.timesS.empty())
                    {
                        generic.push_back(std::move(s));
                    }
                }
                RenderChannelSeriesPlot(mechName + " (live)##live_" + mechName,
                                        "value", generic, perMechH);
                continue;
            }

            ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f),
                               "%s (%s) - live", mechName.c_str(), mech->kind.c_str());
            const float halfH = std::max(110.0f, perMechH * 0.5f - 14.0f);
            if (!voltage.empty())
            {
                RenderChannelSeriesPlot(mechName + " voltage##liveV_" + mechName,
                                        "V", voltage, halfH);
            }
            if (!motion.empty())
            {
                RenderChannelSeriesPlot(mechName + " pos / vel / current##liveM_" + mechName,
                                        "SI", motion, halfH);
            }
        }
    }
}
