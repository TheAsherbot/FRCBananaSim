/**
 * @file CalibrationPlotPanels.h
 * @brief Synchronized ImPlot trace panels comparing Real log vs 1 kHz Sim Replay & residuals, plus live streaming view.
 */

#pragma once

#include "Calibration/LogBundleImporter.h"
#include "Calibration/ReplayRunner.h"

#include <string>
#include <vector>

namespace FRCBananaSim::Tools::CalibrationConfigurator
{
    class CalibrationPlotPanels
    {
    public:
        void RenderComparisonPlots(
            const Calibration::CalibrationLogBundle& realBundle,
            const Calibration::CalibrationLogBundle* simBundle,
            const Calibration::ReplayRmsMetrics* fullMetrics,
            const Calibration::ReplayRmsMetrics* holdoutMetrics,
            double& currentTimeS,
            int& selectedModule,
            const Calibration::CalibrationLogBundle* baselineSimBundle = nullptr);

        void RenderLiveTelemetryPlots(
            const std::vector<Calibration::CalibrationLogSample>& liveSamples);
    };
}
