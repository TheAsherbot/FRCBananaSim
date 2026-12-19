/**
 * @file TelemetryManager.h
 * @brief Central singleton managing performance logging, trace streaming, and runtime frame statistics.
 */

#pragma once

#include "Telemetry/TelemeteryViewer/ProfileResult.h"

#include <array>
#include <fstream>
#include <mutex>
#include <unordered_map>
#include <string>
#include <vector>

namespace FRCBananaSim::Telemetry
{
    /**
     * @enum TelemetryMode
     * @brief Visualization display state modes for profiling metrics.
     */
    enum class TelemetryMode
    {
        Off = 0,
        Minimal = 1,
        Full = 2
    };

    /**
     * @class TelemetryManager
     * @brief Singleton orchestrator that serializes session events to disk and buffers live frame performance.
     */
    class TelemetryManager
    {
    public:
        /**
         * @brief Retrieves the global TelemetryManager singleton instance.
         * @return Reference to the singleton instance.
         */
        static TelemetryManager& Get();

        /**
         * @brief Opens the session output trace file and serializes the format header.
         */
        void Initialize();

        /**
         * @brief Serializes the format footer and safely flushes remaining log streams to disk.
         */
        void Shutdown();

        /**
         * @brief Thread-safe ingestion and serialization of an individual scope profiling entry.
         * @param result Collected execution scope metadata.
         */
        void WriteProfile(const ProfileResult& result);

        /**
         * @brief Sets the active visual telemetry display mode.
         * @param mode Target display mode.
         */
        void SetMode(TelemetryMode mode);

        /**
         * @brief Retrieves the current visual telemetry display mode.
         * @return Active TelemetryMode.
         */
        TelemetryMode GetMode() const;

        /**
         * @brief Enables or disables recording of profiling scopes (e.g. to only record on physics steps).
         * @param enabled True to record incoming scopes; false to discard them.
         */
        void SetRecordingEnabled(bool enabled);

        /**
         * @brief Checks if telemetry scope recording is currently enabled.
         * @return True if actively recording scopes.
         */
        bool IsRecordingEnabled() const;

        /**
         * @brief Adds a high-level frame execution breakdown to the rolling history buffer.
         * @param summary High-level subsystem timing measurements for the completed frame.
         */
        void PushFrameSummary(const FrameSummary& summary);

        /**
         * @brief Retrieves historical frame summary data used for averaging.
         * @return Const reference to the frame summary buffer.
         */
        const std::vector<FrameSummary>& GetFrameHistory() const;

        /**
         * @brief Retrieves live profiling events captured during the active session.
         * @return Const reference to active session profile results.
         */
        const std::vector<ProfileResult>& GetLiveResults() const;

        /**
         * @brief Clears accumulated live profiling records.
         */
        void ClearLiveResults();

        // Appends a plain-text aggregate of every recorded scope
        // since the last dump (count, avg, approx p95, max, total)
        // plus caller-supplied context lines (FPS, awake bodies,
        // ball count) to `path`, then resets the aggregates.
        // Always writes a dump, even with no scopes recorded
        // (the dump says so), so a missing/empty log can never be
        // mistaken for "profiler never ran". Returns false only
        // if no path could be opened.
        bool DumpProfileLog(const std::string& path,
                            const std::string& contextLines);
        // Same dump appended to every path (exe dir + working
        // dir), aggregates reset once.
        bool DumpProfileLog(const std::vector<std::string>& paths,
                            const std::string& contextLines);

    private:
        TelemetryManager();
        ~TelemetryManager();

        TelemetryManager(const TelemetryManager&) = delete;
        TelemetryManager& operator=(const TelemetryManager&) = delete;

        void WriteHeader();
        void WriteFooter();

        std::ofstream outputStream;
        int profileCount;
        std::mutex mutex;
        bool isInitialized;
        bool isRecordingEnabled;
        TelemetryMode currentMode;

        std::vector<FrameSummary> frameHistory;
        std::vector<ProfileResult> liveResults;

        // Per-scope aggregates for DumpProfileLog, updated in
        // WriteProfile. Histogram buckets are powers of two in
        // microseconds (bucket i covers [2^i, 2^(i+1)) us), so
        // p95 is approximate to within a factor of two.
        struct ScopeStats
        {
            long long count = 0;
            long long totalUs = 0;
            long long maxUs = 0;
            std::array<long long, 32> buckets{};
        };
        std::unordered_map<std::string, ScopeStats> scopeStats;
    };
}