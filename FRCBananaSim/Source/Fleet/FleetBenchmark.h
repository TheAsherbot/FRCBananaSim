/**
 * @file FleetBenchmark.h
 * @brief Block 8C-4: auto-recommend sweep + per-machine profile.
 *
 * The benchmark runs the environment exactly as the user selected
 * it (no forced worst case) and labels its recommendation with
 * that selection. A different selection is "not benchmarked for
 * this environment", never a silently reused number. The worker
 * cap stays 50; the recommendation is advice and user override
 * always wins. Profile persists to Saved/fleet_profile.json
 * (git-ignored).
 */
#pragma once

#include "Fleet/FleetCoordinator.h"

#include <functional>
#include <string>
#include <vector>

namespace FRCBananaSim::Fleet
{
    struct BenchmarkTrial
    {
        int instances = 0;
        double wallS = 0.0;
        double simSPerInstance = 0.0;
        double aggregateSimSPerWallS = 0.0; ///< instances * achieved, summed.
        double minAchievedSpeedX = 0.0;
        double hostCpuPercent = -1.0;       ///< -1 = not measured.
        double hostRamUsedMB = -1.0;        ///< -1 = not measured.
        bool ok = false;
        std::string error;
    };

    struct FleetProfile
    {
        std::string cpuBrand;
        int coreCount = 0;
        double ramGB = 0.0;
        std::string timestampUtc;
        std::string environmentLabel;       ///< Selection measured under.
        std::vector<BenchmarkTrial> trials;
        int recommendedInstances = 0;       ///< 0 = none.
        double recommendedSpeedX = 0.0;     ///< Measured sustainable, see below.
        double benchmarkMinAcceptableSpeedX = 0.0; ///< Floor used.
        bool recommendationMeetsFloor = true; ///< False = below floor.
        // User overrides (always win over the recommendation).
        int configuredInstances = 4;
        double configuredSpeedX = 10.0;
        bool watchEnabled = false;
        double watchRenderFps = 30.0;
        // Environment selection the recommendation belongs to.
        std::string fieldPack;
        std::string fieldExtent, balls, limelight, phase, battery;
        int robotsPerWorker = 1;
        bool mechanisms = true;
        bool sensorNoise = false;
    };

    /// Human label, e.g. "Field half, Balls few, Limelight
    /// analytical, 1 robot/worker, mechanisms on, phase auto,
    /// battery fresh, noise off, pack Block_Field".
    std::string EnvironmentLabel(const FleetConfig& c);

    /// True when the profile recommendation was measured under
    /// exactly this config's environment selection.
    bool ProfileMatchesEnvironment(const FleetProfile& p, const FleetConfig& c);

    /**
     * @brief Knee pick (pure): among trials where every instance
     * achieved >= minAcceptableSpeedX, the highest aggregate
     * throughput; ties go to fewer instances. If no trial meets
     * the floor, the best-aggregate trial is returned so the GUI
     * can show it labeled below-floor. Returns trial index or -1.
     */
    int RecommendTrialIndex(const std::vector<BenchmarkTrial>& trials,
                            double minAcceptableSpeedX);

    /**
     * @brief Speed a trial actually sustained (pure): its slowest
     * worker's achieved speed, floored to 0.1x and clamped to
     * the 1..20x requestable range. This is measured, never the
     * GUI's current Speed setting: requesting 20x on a trial that
     * achieved 5.67x recommends 5.6x, not 20x.
     */
    double RecommendedSpeedXForTrial(const BenchmarkTrial& trial);

    struct BenchmarkRecommendation
    {
        int instances = 0;      ///< 0 = no usable trial.
        double speedX = 0.0;    ///< RecommendedSpeedXForTrial(pick).
        bool meetsFloor = false;
    };

    /**
     * @brief Full recommendation from measured trials only (pure).
     * Takes no FleetConfig on purpose: the current worker count
     * and Speed slider cannot leak into the result. Instances
     * come from the knee pick (RecommendTrialIndex); speed from
     * that trial's measured min achieved speed. meetsFloor is
     * false when even the best trial fell below
     * minAcceptableSpeedX (GUI must label it, not hide it).
     */
    BenchmarkRecommendation RecommendFromTrials(
        const std::vector<BenchmarkTrial>& trials,
        double minAcceptableSpeedX);

    /// Probe speed for every benchmark trial. Trials always
    /// request the max so achieved speed measures machine
    /// capacity: probing at the GUI's Speed setting would cap
    /// achieved at that setting (a 1.2x slider can never meet a
    /// 5x floor, and aggregate grows linearly with workers, so
    /// the "knee" degenerates to the max probe count).
    inline constexpr double kBenchmarkProbeSpeedX = Headless::kMaxSpeedX;

    /// Default probe counts up to maxInstances (cap 50).
    std::vector<int> DefaultProbeCounts(int maxInstances);

    bool SaveProfile(const std::string& path, const FleetProfile& p, std::string& error);
    bool LoadProfile(const std::string& path, FleetProfile& p, std::string& error);

    /// Fill cpuBrand/coreCount/ramGB/timestamp from this machine.
    void FillMachineInfo(FleetProfile& p);

    /**
     * @brief Run the sweep: for each probe count, run that many
     * workers for trialDurationSimS under config's environment
     * (exactly as selected; only the requested speed is forced
     * to kBenchmarkProbeSpeedX so achieved measures capacity,
     * independent of config.speedX / config.workerCount) and
     * measure. progress(trial) fires after each trial;
     * return false from it to cancel (current fleet is stopped).
     * Fills profile trials + recommendation. Blocking: call from
     * a worker thread in the GUI.
     */
    bool RunBenchmark(const FleetConfig& config,
                      const std::vector<int>& probeCounts,
                      double trialDurationSimS,
                      double minAcceptableSpeedX,
                      const std::function<bool(const BenchmarkTrial&)>& progress,
                      FleetProfile& profile,
                      std::string& error);
}
