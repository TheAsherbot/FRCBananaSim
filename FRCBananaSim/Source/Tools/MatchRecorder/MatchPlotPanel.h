/**
 * @file MatchPlotPanel.h
 * @brief Channel-picker ImPlot panel and mechanism readout table for MatchRecorder.
 */

#pragma once

#include "Recording/RecordingTypes.h"

#include <set>
#include <string>
#include <vector>

namespace FRCBananaSim::Tools::MatchRecorder
{
    class MatchPlotPanel
    {
    public:
        /// Render the channel-picker + rolling/playback ImPlot.
        /// When `playbackCursorRelS` is non-null, draws a draggable time cursor
        /// (relative to `frames.front().fpgaTimeS`) and sets `*outCursorChanged`.
        void RenderPlots(
            const Recording::RecordingSchema& schema,
            const std::vector<Recording::Frame>& frames,
            const std::vector<Recording::EventMarker>& events,
            bool liveRolling,
            double* playbackCursorRelS = nullptr,
            bool* outCursorChanged = nullptr);

        /// Render a compact table of current frame values per mechanism.
        void RenderMechanismReadout(
            const Recording::RecordingSchema& schema,
            const Recording::Frame* currentFrame);

        void ClearSelection();
        const std::set<std::string>& SelectedChannels() const { return m_selectedKeys; }
        void SetSelectedChannels(std::set<std::string> keys) { m_selectedKeys = std::move(keys); }

    private:
        void EnsureDefaultSelection(const Recording::RecordingSchema& schema);

        uint32_t m_lastSchemaHash = 0;
        std::set<std::string> m_selectedKeys;
        char m_filterBuf[128]{};
        float m_rollingWindowS = 15.0f;
    };
}
