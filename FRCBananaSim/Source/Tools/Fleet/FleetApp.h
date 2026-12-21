/**
 * @file FleetApp.h
 * @brief Block 8C-3/8C-4: Fleet GUI application.
 *
 * Own GUI app (not a Main panel): configure and run 1..50 lockstep
 * worker pairs through FleetCoordinator, watch one member in a 2D
 * top-down view at a render rate independent of sim speed, and run
 * the environment-labeled benchmark sweep that recommends a worker
 * count for this machine (cap stays 50; override always wins).
 *
 * CMake-only tool app: never linked into Main (VS project).
 */
#pragma once

#include "Fleet/FleetBenchmark.h"
#include "Fleet/FleetCoordinator.h"

#include <atomic>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace FRCBananaSim::Tools::Fleet
{
    class FleetApp
    {
    public:
        /// exeDir: directory containing the Fleet executable (used
        /// for the default headless exe sibling path, field-pack
        /// discovery, and profile path resolution). May be empty.
        explicit FleetApp(std::filesystem::path exeDir = {});
        ~FleetApp();

        FleetApp(const FleetApp&) = delete;
        FleetApp& operator=(const FleetApp&) = delete;

        /// Discover field packs and load Saved/fleet_profile.json
        /// if present. Call once before the render loop.
        void Initialize();
        /// Stop the fleet and join the benchmark thread.
        void Shutdown();
        /// Poll worker telemetry, sample the watched pose at the
        /// watch render rate, and reap a finished benchmark.
        void Tick(double dt);
        void RenderUI();

        /// Current UI state as a coordinator/benchmark config.
        FRCBananaSim::Fleet::FleetConfig BuildConfig() const;
        /// Resolved Saved/fleet_profile.json path.
        const std::filesystem::path& ProfilePath() const { return m_profilePath; }

    private:
        void DiscoverFieldPacks();
        void DiscoverRobotProfiles();
        std::filesystem::path ResolveProfilePath() const;
        void LoadProfileFromDisk();
        bool SaveProfileToDisk(std::string& error);
        void ApplyOverridesToProfile();

        void StartFleet();
        void StartBenchmark();
        void ReapBenchmarkIfDone();
        void RefreshFieldDimsIfNeeded();

        void RenderConfigPanel();
        void RenderRunPanel();
        void RenderBenchmarkPanel();
        void RenderWatchedView();
        void RenderStatusTables();

        std::filesystem::path m_exeDir;
        std::filesystem::path m_profilePath;

        // --- Fleet configuration (UI state) ---
        int m_workerCount = 4;              ///< 1..50.
        float m_speedX = 10.0f;             ///< 1..20.
        float m_durationSimS = 15.0f;
        char m_headlessExeBuf[512]{};
        char m_robotExeBuf[512]{};
        char m_robotArgsBuf[512]{};
        char m_robotFolderBuf[512]{};
        char m_fieldPackBuf[512] = "Block_Field";
        // Environment dropdown indices (order matches the enums /
        // option arrays in FleetApp.cpp).
        int m_fieldExtentIdx = 3;           ///< Full.
        int m_ballsIdx = 3;                 ///< Full.
        int m_limelightIdx = 0;             ///< None (fail-closed).
        int m_robotsPerWorkerIdx = 0;       ///< 1 (other option: 6).
        bool m_mechanisms = true;
        int m_phaseIdx = 2;                 ///< Full.
        float m_poseJitterPosM = 0.0f;
        float m_poseJitterHeadingDeg = 0.0f;
        uint64_t m_seedBase = 2352;
        int m_batteryIdx = 0;               ///< Fresh.
        bool m_sensorNoise = false;
        char m_sweepEnvVarBuf[128]{};
        char m_sweepNtTopicBuf[256]{};
        char m_sweepValuesBuf[512]{};
        bool m_watchEnabled = false;
        int m_watchIndex = 0;
        float m_watchRenderFps = 30.0f;

        // Discovered field packs: (pack name, pack directory).
        std::vector<std::pair<std::string, std::filesystem::path>> m_fieldPacks;
        // Discovered robot profiles under Resources/Robots:
        // (profile name, profile directory, has manifest.json).
        // A profile is a folder with sidecar.json and/or
        // manifest.json; workers need both, but a sidecar-only
        // profile (manifest kept local) still lists, labeled.
        std::vector<std::tuple<std::string, std::filesystem::path, bool>>
            m_robotProfiles;

        // --- Run state ---
        FRCBananaSim::Fleet::FleetCoordinator m_coordinator;
        bool m_fleetStarted = false;
        std::string m_statusText = "Idle.";
        std::string m_errorText;

        // --- Benchmark / profile state ---
        float m_benchMinAcceptableSpeedX = 5.0f;
        int m_benchMaxProbe = 50;
        float m_benchTrialDurationSimS = 15.0f;
        FRCBananaSim::Fleet::FleetProfile m_profile;
        bool m_hasProfile = false;
        std::string m_profileStatusText;

        std::thread m_benchThread;
        std::atomic<bool> m_benchRunning{ false };
        std::atomic<bool> m_benchCancel{ false };
        std::atomic<bool> m_benchDone{ false };
        std::mutex m_benchMutex;
        std::vector<FRCBananaSim::Fleet::BenchmarkTrial> m_benchTrials; ///< Guarded by m_benchMutex.
        FRCBananaSim::Fleet::FleetProfile m_benchResultProfile;         ///< Guarded by m_benchMutex.
        std::string m_benchResultError;                                 ///< Guarded by m_benchMutex.
        bool m_benchResultOk = false;                                   ///< Guarded by m_benchMutex.

        // --- Watched view (2D top-down) ---
        double m_elapsedS = 0.0;
        double m_lastWatchSampleS = -1e9;
        bool m_watchHasPose = false;
        double m_watchPosXM = 0.0, m_watchPosYM = 0.0, m_watchHeadingDeg = 0.0;
        std::deque<std::pair<double, double>> m_watchTrail;
        // Field rectangle dims: parsed read-only from the pack's
        // field.json when found, else a generic 2:1 rectangle.
        std::string m_fieldDimsPackKey;
        double m_fieldLengthM = 16.0, m_fieldWidthM = 8.0;
        bool m_fieldDimsFromPack = false;
    };
}
