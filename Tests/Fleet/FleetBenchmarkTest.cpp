/**
 * @file FleetBenchmarkTest.cpp
 * @brief Block 8C-4: benchmark recommendation logic + profile
 *        persistence (pure parts; no workers are spawned here).
 *
 * Verifies the knee pick (highest aggregate throughput among
 * trials meeting the speed floor, ties to fewer instances,
 * below-floor fallback labeled by the caller), probe counts,
 * environment labeling/matching, and a Save/LoadProfile
 * roundtrip in a temp directory.
 */
#include "Fleet/FleetBenchmarkTest.h"
#include "Fleet/FleetBenchmark.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <iostream>
#include <set>
#include <string>
#include <vector>

namespace FRCBananaSim::Tests
{
namespace
{
    using namespace FRCBananaSim::Fleet;

    BenchmarkTrial Trial(int instances, double aggregate,
                         double minAchieved)
    {
        BenchmarkTrial t;
        t.instances = instances;
        t.aggregateSimSPerWallS = aggregate;
        t.minAchievedSpeedX = minAchieved;
        t.ok = true;
        return t;
    }

    std::string Lower(std::string s)
    {
        std::transform(s.begin(), s.end(), s.begin(),
                       [](unsigned char ch) { return std::tolower(ch); });
        return s;
    }

    bool Contains(const std::string& haystack, const std::string& needle)
    {
        return Lower(haystack).find(Lower(needle)) != std::string::npos;
    }

    // One fixed environment selection used by label/match tests.
    FleetConfig SelectedConfig()
    {
        FleetConfig c;
        c.fieldPack = "Block_Field";
        c.env.fieldExtent = Headless::FieldExtent::Half;
        c.env.balls = Headless::BallCount::Few;
        c.env.limelight = Headless::LimelightMode::Analytical;
        c.env.robotsPerWorker = 1;
        c.env.mechanisms = true;
        c.env.phase = Headless::MatchPhase::Auto;
        c.env.battery = Headless::BatteryMode::Fresh;
        c.env.sensorNoise = false;
        return c;
    }

    // Profile measured under SelectedConfig()'s environment.
    FleetProfile MatchingProfile()
    {
        FleetProfile p;
        p.fieldPack = "Block_Field";
        p.fieldExtent = "half";
        p.balls = "few";
        p.limelight = "analytical";
        p.phase = "auto";
        p.battery = "fresh";
        p.robotsPerWorker = 1;
        p.mechanisms = true;
        p.sensorNoise = false;
        return p;
    }
}

void RunFleetBenchmarkTest(TestContext& ctx)
{
    std::cout << "[TEST] FleetBenchmarkTest: knee pick, probe counts, "
                 "environment label/match, profile roundtrip\n";

    // ---- RecommendTrialIndex: knee, floor, tie, none. ----
    {
        // Knee: aggregate throughput peaks at 8 instances, then
        // more workers only add contention. All meet the floor.
        const std::vector<BenchmarkTrial> knee = {
            Trial(1, 9.8, 9.8), Trial(2, 19.4, 9.7),
            Trial(4, 37.0, 9.3), Trial(8, 64.0, 8.0),
            Trial(16, 61.0, 3.9), Trial(32, 55.0, 1.8),
        };
        TEST_EXPECT_EQ(ctx, RecommendTrialIndex(knee, 1.0), 3);

        // Floor: the 16/32-instance trials have higher aggregate
        // but some instance fell below the acceptable speed, so
        // the pick stays at the best trial that meets the floor.
        const std::vector<BenchmarkTrial> floored = {
            Trial(4, 37.0, 9.3), Trial(8, 64.0, 8.0),
            Trial(16, 90.0, 4.0), Trial(32, 95.0, 2.5),
        };
        TEST_EXPECT_EQ(ctx, RecommendTrialIndex(floored, 5.0), 1);
        // Exactly at the floor counts as meeting it.
        TEST_EXPECT_EQ(ctx, RecommendTrialIndex(floored, 4.0), 2);

        // Tie on aggregate: fewer instances wins (same throughput,
        // less RAM/CPU contention).
        const std::vector<BenchmarkTrial> tie = {
            Trial(4, 60.0, 9.0), Trial(8, 60.0, 8.0),
            Trial(2, 30.0, 9.5),
        };
        TEST_EXPECT_EQ(ctx, RecommendTrialIndex(tie, 5.0), 0);

        // No trial meets the floor: best aggregate is returned so
        // the GUI can show it labeled below-floor (never -1 while
        // trials exist).
        const std::vector<BenchmarkTrial> belowFloor = {
            Trial(8, 30.0, 3.0), Trial(16, 44.0, 2.0),
        };
        TEST_EXPECT_EQ(ctx, RecommendTrialIndex(belowFloor, 9.0), 1);

        // No trials at all: no recommendation.
        TEST_EXPECT_EQ(ctx,
            RecommendTrialIndex(std::vector<BenchmarkTrial>{}, 5.0), -1);
    }

    // ---- RecommendFromTrials: measured, never GUI echo. ----
    {
        // Regression (2026-12-20, Asher's PC): GUI at 4 workers /
        // 20x, floor 5x. Trials below are that run's table. The
        // old code recommended "4 at 20.0x" by copying the Speed
        // slider; the pick's slowest worker only achieved
        // 5.67x, so the recommendation must say 5.6x.
        const std::vector<BenchmarkTrial> asher20 = {
            Trial(1, 10.33, 10.33), Trial(2, 17.45, 8.66),
            Trial(4, 22.84, 5.67),  Trial(6, 25.52, 4.17),
            Trial(8, 27.56, 3.34),  Trial(10, 26.97, 2.63),
        };
        const BenchmarkRecommendation rec =
            RecommendFromTrials(asher20, 5.0);
        TEST_EXPECT_EQ(ctx, rec.instances, 4);
        TEST_EXPECT_NEAR(ctx, rec.speedX, 5.6, 1e-9);
        TEST_EXPECT_TRUE(ctx, rec.meetsFloor);

        // Same trials, lower floor: knee moves to the aggregate
        // peak (8) and speed follows that trial's measurement.
        const BenchmarkRecommendation recLow =
            RecommendFromTrials(asher20, 3.0);
        TEST_EXPECT_EQ(ctx, recLow.instances, 8);
        TEST_EXPECT_NEAR(ctx, recLow.speedX, 3.3, 1e-9);
        TEST_EXPECT_TRUE(ctx, recLow.meetsFloor);

        // Pacing-capped table (old 1.2x-slider probe): nothing
        // meets the 5x floor. Fallback is best aggregate, but
        // labeled below-floor and speed is measured (clamped to
        // the 1x requestable minimum), never the slider value.
        const std::vector<BenchmarkTrial> capped = {
            Trial(1, 1.16, 1.16), Trial(2, 2.30, 1.15),
            Trial(4, 4.44, 1.11), Trial(10, 10.14, 0.99),
        };
        const BenchmarkRecommendation recCapped =
            RecommendFromTrials(capped, 5.0);
        TEST_EXPECT_EQ(ctx, recCapped.instances, 10);
        TEST_EXPECT_NEAR(ctx, recCapped.speedX, 1.0, 1e-9);
        TEST_EXPECT_FALSE(ctx, recCapped.meetsFloor);

        // No usable trials: empty recommendation.
        const BenchmarkRecommendation recNone =
            RecommendFromTrials({}, 5.0);
        TEST_EXPECT_EQ(ctx, recNone.instances, 0);
        TEST_EXPECT_NEAR(ctx, recNone.speedX, 0.0, 1e-9);
        TEST_EXPECT_FALSE(ctx, recNone.meetsFloor);

        // Speed derivation: floored to 0.1, clamped 1..20.
        TEST_EXPECT_NEAR(ctx,
            RecommendedSpeedXForTrial(Trial(1, 25.0, 25.0)), 20.0, 1e-9);
        TEST_EXPECT_NEAR(ctx,
            RecommendedSpeedXForTrial(Trial(1, 0.71, 0.71)), 1.0, 1e-9);
        TEST_EXPECT_NEAR(ctx,
            RecommendedSpeedXForTrial(Trial(1, 5.69, 5.69)), 5.6, 1e-9);

        // Probes request max speed so achieved measures
        // capacity independent of the GUI Speed slider.
        TEST_EXPECT_NEAR(ctx, kBenchmarkProbeSpeedX, 20.0, 1e-9);
    }

    // ---- DefaultProbeCounts: ascending, unique, within cap. ----
    {
        const auto probes = DefaultProbeCounts(kMaxWorkers);
        TEST_EXPECT_FALSE(ctx, probes.empty());
        TEST_EXPECT_EQ(ctx, probes.front(), 1);
        TEST_EXPECT_TRUE(ctx, std::is_sorted(probes.begin(), probes.end()));
        TEST_EXPECT_EQ(ctx,
            static_cast<int>(std::set<int>(probes.begin(), probes.end())
                                 .size()),
            static_cast<int>(probes.size()));
        for (int n : probes)
            TEST_EXPECT_TRUE(ctx, n >= 1 && n <= kMaxWorkers);

        // A smaller cap is respected too.
        for (int n : DefaultProbeCounts(4))
            TEST_EXPECT_TRUE(ctx, n >= 1 && n <= 4);
        const auto one = DefaultProbeCounts(1);
        TEST_EXPECT_EQ(ctx, static_cast<int>(one.size()), 1);
        TEST_EXPECT_EQ(ctx, one.front(), 1);
    }

    // ---- EnvironmentLabel names every selection. ----
    {
        const std::string label = EnvironmentLabel(SelectedConfig());
        TEST_EXPECT_TRUE(ctx, Contains(label, "half"));       // field
        TEST_EXPECT_TRUE(ctx, Contains(label, "few"));        // balls
        TEST_EXPECT_TRUE(ctx, Contains(label, "analytical")); // limelight
        TEST_EXPECT_TRUE(ctx, Contains(label, "auto"));       // phase
        TEST_EXPECT_TRUE(ctx, Contains(label, "fresh"));      // battery
        TEST_EXPECT_TRUE(ctx, Contains(label, "Block_Field"));// pack
        TEST_EXPECT_TRUE(ctx, Contains(label, "1"));          // robots/worker

        // A different selection produces a different label: the
        // recommendation is never silently reused across setups.
        FleetConfig other = SelectedConfig();
        other.env.balls = Headless::BallCount::Full;
        TEST_EXPECT_TRUE(ctx, EnvironmentLabel(other) != label);
        TEST_EXPECT_TRUE(ctx, Contains(EnvironmentLabel(other), "full"));
    }

    // ---- ProfileMatchesEnvironment: exact selection only. ----
    {
        const FleetConfig c = SelectedConfig();
        TEST_EXPECT_TRUE(ctx,
            ProfileMatchesEnvironment(MatchingProfile(), c));

        FleetProfile p = MatchingProfile();
        p.balls = "full";
        TEST_EXPECT_FALSE(ctx, ProfileMatchesEnvironment(p, c));

        p = MatchingProfile();
        p.fieldExtent = "full";
        TEST_EXPECT_FALSE(ctx, ProfileMatchesEnvironment(p, c));

        p = MatchingProfile();
        p.limelight = "none";
        TEST_EXPECT_FALSE(ctx, ProfileMatchesEnvironment(p, c));

        p = MatchingProfile();
        p.mechanisms = false;
        TEST_EXPECT_FALSE(ctx, ProfileMatchesEnvironment(p, c));

        p = MatchingProfile();
        p.robotsPerWorker = 6;
        TEST_EXPECT_FALSE(ctx, ProfileMatchesEnvironment(p, c));

        p = MatchingProfile();
        p.sensorNoise = true;
        TEST_EXPECT_FALSE(ctx, ProfileMatchesEnvironment(p, c));

        p = MatchingProfile();
        p.fieldPack = "SomeOtherPack";
        TEST_EXPECT_FALSE(ctx, ProfileMatchesEnvironment(p, c));

        // Changing the config side breaks the match the same way.
        FleetConfig changed = c;
        changed.env.phase = Headless::MatchPhase::Teleop;
        TEST_EXPECT_FALSE(ctx,
            ProfileMatchesEnvironment(MatchingProfile(), changed));
    }

    // ---- Save/LoadProfile roundtrip in a temp directory. ----
    {
        namespace fs = std::filesystem;
        const fs::path dir = fs::temp_directory_path() /
                             "bananasim_fleet_benchmark_test";
        std::error_code ec;
        fs::create_directories(dir, ec);
        const fs::path path = dir / "fleet_profile.json";

        FleetProfile p = MatchingProfile();
        p.cpuBrand = "Test CPU 9000";
        p.coreCount = 16;
        p.ramGB = 31.5;
        p.timestampUtc = "2026-12-20T00:00:00Z";
        p.environmentLabel = EnvironmentLabel(SelectedConfig());
        p.recommendedInstances = 8;
        p.recommendedSpeedX = 10.0;
        p.benchmarkMinAcceptableSpeedX = 5.0;
        p.recommendationMeetsFloor = false;
        p.configuredInstances = 12;  // user override above advice
        p.configuredSpeedX = 15.0;
        p.watchEnabled = true;
        p.watchRenderFps = 30.0;
        BenchmarkTrial t1 = Trial(4, 37.0, 9.3);
        t1.wallS = 1.62;
        t1.simSPerInstance = 15.0;
        t1.hostCpuPercent = 55.0;
        t1.hostRamUsedMB = 4096.0;
        BenchmarkTrial t2 = Trial(8, 64.0, 8.0);
        t2.wallS = 1.88;
        t2.simSPerInstance = 15.0;
        // hostCpuPercent/hostRamUsedMB stay -1 = not measured;
        // that must roundtrip as -1, never as a fake measurement.
        p.trials = {t1, t2};

        std::string error;
        TEST_EXPECT_TRUE(ctx, SaveProfile(path.string(), p, error));
        TEST_EXPECT_TRUE(ctx, fs::exists(path));

        FleetProfile loaded;
        TEST_EXPECT_TRUE(ctx, LoadProfile(path.string(), loaded, error));
        TEST_EXPECT_EQ(ctx, loaded.cpuBrand, p.cpuBrand);
        TEST_EXPECT_EQ(ctx, loaded.coreCount, p.coreCount);
        TEST_EXPECT_NEAR(ctx, loaded.ramGB, p.ramGB, 1e-9);
        TEST_EXPECT_EQ(ctx, loaded.timestampUtc, p.timestampUtc);
        TEST_EXPECT_EQ(ctx, loaded.environmentLabel, p.environmentLabel);
        TEST_EXPECT_EQ(ctx, loaded.recommendedInstances, 8);
        TEST_EXPECT_NEAR(ctx, loaded.recommendedSpeedX, 10.0, 1e-9);
        TEST_EXPECT_NEAR(ctx, loaded.benchmarkMinAcceptableSpeedX,
                         5.0, 1e-9);
        TEST_EXPECT_FALSE(ctx, loaded.recommendationMeetsFloor);
        TEST_EXPECT_EQ(ctx, loaded.configuredInstances, 12);
        TEST_EXPECT_NEAR(ctx, loaded.configuredSpeedX, 15.0, 1e-9);
        TEST_EXPECT_TRUE(ctx, loaded.watchEnabled);
        TEST_EXPECT_NEAR(ctx, loaded.watchRenderFps, 30.0, 1e-9);
        TEST_EXPECT_EQ(ctx, loaded.fieldPack, p.fieldPack);
        TEST_EXPECT_EQ(ctx, loaded.fieldExtent, p.fieldExtent);
        TEST_EXPECT_EQ(ctx, loaded.balls, p.balls);
        TEST_EXPECT_EQ(ctx, loaded.limelight, p.limelight);
        TEST_EXPECT_EQ(ctx, loaded.phase, p.phase);
        TEST_EXPECT_EQ(ctx, loaded.battery, p.battery);
        TEST_EXPECT_EQ(ctx, loaded.robotsPerWorker, p.robotsPerWorker);
        TEST_EXPECT_TRUE(ctx, loaded.mechanisms == p.mechanisms);
        TEST_EXPECT_TRUE(ctx, loaded.sensorNoise == p.sensorNoise);
        TEST_EXPECT_EQ(ctx, static_cast<int>(loaded.trials.size()), 2);
        if (loaded.trials.size() == 2)
        {
            TEST_EXPECT_EQ(ctx, loaded.trials[0].instances, 4);
            TEST_EXPECT_NEAR(ctx, loaded.trials[0].aggregateSimSPerWallS,
                             37.0, 1e-9);
            TEST_EXPECT_NEAR(ctx, loaded.trials[0].minAchievedSpeedX,
                             9.3, 1e-9);
            TEST_EXPECT_NEAR(ctx, loaded.trials[0].hostCpuPercent,
                             55.0, 1e-9);
            TEST_EXPECT_TRUE(ctx, loaded.trials[0].ok);
            TEST_EXPECT_EQ(ctx, loaded.trials[1].instances, 8);
            TEST_EXPECT_NEAR(ctx, loaded.trials[1].hostCpuPercent,
                             -1.0, 1e-9);
            TEST_EXPECT_NEAR(ctx, loaded.trials[1].hostRamUsedMB,
                             -1.0, 1e-9);
        }
        // The loaded profile still matches its environment.
        TEST_EXPECT_TRUE(ctx,
            ProfileMatchesEnvironment(loaded, SelectedConfig()));

        // Missing file is a visible failure, not an empty profile.
        FleetProfile missing;
        error.clear();
        TEST_EXPECT_FALSE(ctx, LoadProfile(
            (dir / "does_not_exist.json").string(), missing, error));
        TEST_EXPECT_FALSE(ctx, error.empty());

        fs::remove_all(dir, ec);
    }
}
}
