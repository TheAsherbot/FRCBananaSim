/**
 * @file CalibrationPlotPanels.h
 * @brief Synchronized ImPlot trace panels: Real log vs 1 kHz Sim Replay
 *        (legacy bundles) and channel-keyed live mechanism plots fed from
 *        BananaSimStreamClient::DrainFrames().
 */

#pragma once

#include "Calibration/LogBundleImporter.h"
#include "Calibration/ReplayRunner.h"
#include "Recording/RecordingTypes.h"
#include "Robot/Schema/RobotSidecar.h"

#include <string>
#include <vector>

namespace FRCBananaSim::Tools::CalibrationConfigurator
{
    /**
     * @struct ChannelSeries
     * @brief One plotted trace, keyed by schema channel ("Elevator.pos").
     *
     * Series are built from whatever channels the recording schema declares,
     * so any registered mechanism plots without plot code knowing its kind.
     * NaN values are missing samples and break the line (ImPlot skips them).
     */
    struct ChannelSeries
    {
        std::string key;    ///< "<mechanism>.<channel>"
        std::string label;  ///< Legend text
        std::string unit;
        std::vector<double> timesS;
        std::vector<double> values;
    };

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

        /**
         * @brief Live plots per active mechanism from streamed frames:
         *        applied V vs command demand, position, velocity, current.
         *        Channels are looked up by key in the schema; a mechanism
         *        without those keys plots its first channels instead.
         */
        /// Motor-rotation channels are converted to mechanism SI with
        /// the sidecar (when given) and labeled as converted; a
        /// conversion error is shown instead of plotting raw rotations
        /// as if they were SI.
        void RenderLiveMechanismPlots(
            const Recording::RecordingSchema& schema,
            const std::vector<Recording::Frame>& frames,
            const std::vector<std::string>& activeMechanisms,
            const Robot::Schema::RobotSidecar* sidecar = nullptr);

        /** @brief Generic channel-keyed series plot (one axes, N traces). */
        void RenderChannelSeriesPlot(
            const std::string& title,
            const std::string& yLabel,
            const std::vector<ChannelSeries>& series,
            float heightPx);
    };
}
