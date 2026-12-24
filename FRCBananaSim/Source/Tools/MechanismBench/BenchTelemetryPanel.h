/**
 * @file BenchTelemetryPanel.h
 * @brief Live ImPlot mechanism telemetry, sensor readouts, and projectile shot metrics for MechanismBench.
 */

#pragma once

#include "Control/SimControlBoundary.h"
#include "Core/ECS/Core/Scene.h"
#include "Robot/RobotAssembler.h"
#include "Tools/MechanismBench/MechanismControlPanel.h"

#include <glm/vec3.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace FRCBananaSim::Tools::MechanismBench
{
    struct BenchShotRecord
    {
        std::string pieceName;
        double exitSpeedMps = 0.0;
        double exitElevDeg = 0.0;
        double exitAzimDeg = 0.0;
        glm::vec3 landingPos{ 0.0f };
        double carryDistanceM = 0.0;
    };

    class BenchTelemetryPanel
    {
    public:
        static constexpr size_t kHistorySize = 400; ///< 10 s @ 40 Hz sample rate

        void Clear();

        void Sample(
            double simTimeS,
            Core::ECS::Core::Scene& scene,
            const Robot::AssembledRobot& robot,
            const std::vector<MechControlEntry>& controls,
            const Control::SimOutputs& outputs);

        void RecordShot(const BenchShotRecord& shot);

        void Render(
            Core::ECS::Core::Scene& scene,
            const Robot::AssembledRobot& robot,
            const Control::SimOutputs& outputs,
            int activePieceCount,
            bool& showTrajectoryTrails);

    private:
        struct MechTrace
        {
            std::string label;
            std::vector<float> pos;
            std::vector<float> vel;
            std::vector<float> currentA;
            std::vector<float> voltageV;
        };

        std::vector<float> timeHistory_;
        std::unordered_map<std::string, MechTrace> traces_;
        double nextSampleTimeS_ = 0.0;
        std::vector<BenchShotRecord> shotHistory_;
    };
}
