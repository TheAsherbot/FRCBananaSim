/**
 * @file FleetBenchmark.cpp
 * @brief Block 8C-4 sweep + profile. See header.
 */
#include "Fleet/FleetBenchmark.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <thread>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <sys/sysinfo.h>
#include <unistd.h>
#endif

namespace FRCBananaSim::Fleet
{
    std::string EnvironmentLabel(const FleetConfig& c)
    {
        const auto& e = c.env;
        std::string label = "Field ";
        label += Headless::ToString(e.fieldExtent);
        label += ", Balls ";
        label += Headless::ToString(e.balls);
        label += ", Limelight ";
        label += Headless::ToString(e.limelight);
        label += ", " + std::to_string(e.robotsPerWorker) + " robot/worker";
        label += e.mechanisms ? ", mechanisms on" : ", mechanisms off";
        label += ", phase ";
        label += Headless::ToString(e.phase);
        label += ", battery ";
        label += Headless::ToString(e.battery);
        label += e.sensorNoise ? ", noise on x" + std::to_string(e.sensorNoiseScale) : ", noise off";
        label += ", pack " + (c.fieldPack.empty() ? std::string("none") : c.fieldPack);
        return label;
    }

    bool ProfileMatchesEnvironment(const FleetProfile& p, const FleetConfig& c)
    {
        const auto& e = c.env;
        return p.fieldPack == c.fieldPack &&
               p.fieldExtent == Headless::ToString(e.fieldExtent) &&
               p.balls == Headless::ToString(e.balls) &&
               p.limelight == Headless::ToString(e.limelight) &&
               p.phase == Headless::ToString(e.phase) &&
               p.battery == Headless::ToString(e.battery) &&
               p.robotsPerWorker == e.robotsPerWorker &&
               p.mechanisms == e.mechanisms &&
               p.sensorNoise == e.sensorNoise;
    }

    int RecommendTrialIndex(const std::vector<BenchmarkTrial>& trials,
                            double minAcceptableSpeedX)
    {
        int best = -1;
        for (int pass = 0; pass < 2; ++pass)
        {
            for (size_t i = 0; i < trials.size(); ++i)
            {
                const auto& t = trials[i];
                if (!t.ok) continue;
                if (pass == 0 && t.minAchievedSpeedX < minAcceptableSpeedX)
                    continue;
                if (best < 0 ||
                    t.aggregateSimSPerWallS >
                        trials[static_cast<size_t>(best)].aggregateSimSPerWallS + 1e-9 ||
                    (std::abs(t.aggregateSimSPerWallS -
                              trials[static_cast<size_t>(best)].aggregateSimSPerWallS) <= 1e-9 &&
                     t.instances < trials[static_cast<size_t>(best)].instances))
                    best = static_cast<int>(i);
            }
            if (best >= 0) return best;
        }
        return -1;
    }

    double RecommendedSpeedXForTrial(const BenchmarkTrial& trial)
    {
        if (!std::isfinite(trial.minAchievedSpeedX) ||
            trial.minAchievedSpeedX <= 0.0)
            return Headless::kMinSpeedX;
        // Floor to 0.1x: recommend only what was measured, with
        // the rounding always in the sustainable direction.
        const double floored =
            std::floor(trial.minAchievedSpeedX * 10.0) / 10.0;
        return std::clamp(floored, Headless::kMinSpeedX,
                          Headless::kMaxSpeedX);
    }

    BenchmarkRecommendation RecommendFromTrials(
        const std::vector<BenchmarkTrial>& trials,
        double minAcceptableSpeedX)
    {
        BenchmarkRecommendation rec;
        const int best = RecommendTrialIndex(trials, minAcceptableSpeedX);
        if (best < 0) return rec;
        const BenchmarkTrial& pick = trials[static_cast<size_t>(best)];
        rec.instances = pick.instances;
        rec.speedX = RecommendedSpeedXForTrial(pick);
        rec.meetsFloor = pick.minAchievedSpeedX >= minAcceptableSpeedX;
        return rec;
    }

    std::vector<int> DefaultProbeCounts(int maxInstances)
    {
        const int cap = std::clamp(maxInstances, 1, kMaxWorkers);
        std::vector<int> counts;
        for (int n : {1, 2, 4, 6, 8, 10, 12, 16, 20, 24, 32, 40, 50})
            if (n <= cap) counts.push_back(n);
        if (counts.empty() || counts.back() != cap) counts.push_back(cap);
        return counts;
    }

    namespace
    {
        nlohmann::json TrialToJson(const BenchmarkTrial& t)
        {
            return {{"instances", t.instances},
                    {"wallS", t.wallS},
                    {"simSPerInstance", t.simSPerInstance},
                    {"aggregateSimSPerWallS", t.aggregateSimSPerWallS},
                    {"minAchievedSpeedX", t.minAchievedSpeedX},
                    {"hostCpuPercent", t.hostCpuPercent},
                    {"hostRamUsedMB", t.hostRamUsedMB},
                    {"ok", t.ok},
                    {"error", t.error}};
        }
        BenchmarkTrial TrialFromJson(const nlohmann::json& j)
        {
            BenchmarkTrial t;
            t.instances = j.value("instances", 0);
            t.wallS = j.value("wallS", 0.0);
            t.simSPerInstance = j.value("simSPerInstance", 0.0);
            t.aggregateSimSPerWallS = j.value("aggregateSimSPerWallS", 0.0);
            t.minAchievedSpeedX = j.value("minAchievedSpeedX", 0.0);
            t.hostCpuPercent = j.value("hostCpuPercent", -1.0);
            t.hostRamUsedMB = j.value("hostRamUsedMB", -1.0);
            t.ok = j.value("ok", false);
            t.error = j.value("error", std::string{});
            return t;
        }

        double HostRamUsedMB()
        {
#if defined(_WIN32)
            MEMORYSTATUSEX ms{};
            ms.dwLength = sizeof(ms);
            if (GlobalMemoryStatusEx(&ms))
                return static_cast<double>(ms.ullTotalPhys - ms.ullAvailPhys) /
                       (1024.0 * 1024.0);
            return -1.0;
#else
            struct sysinfo si {};
            if (sysinfo(&si) == 0)
                return static_cast<double>(si.totalram - si.freeram) *
                       static_cast<double>(si.mem_unit) / (1024.0 * 1024.0);
            return -1.0;
#endif
        }

#if defined(_WIN32)
        uint64_t FileTimeToU64(const FILETIME& ft)
        {
            return (static_cast<uint64_t>(ft.dwHighDateTime) << 32) | ft.dwLowDateTime;
        }
#endif
        // Host CPU busy % sampled over the trial window; -1 when
        // the platform sample is unavailable. Labeled measured,
        // never estimated.
        struct CpuSampler
        {
#if defined(_WIN32)
            uint64_t idle0 = 0, total0 = 0;
            bool ok = false;
            void Begin()
            {
                FILETIME idle{}, kernel{}, user{};
                ok = GetSystemTimes(&idle, &kernel, &user) != FALSE;
                if (ok)
                {
                    idle0 = FileTimeToU64(idle);
                    total0 = FileTimeToU64(kernel) + FileTimeToU64(user);
                }
            }
            double EndPercent() const
            {
                if (!ok) return -1.0;
                FILETIME idle{}, kernel{}, user{};
                if (!GetSystemTimes(&idle, &kernel, &user)) return -1.0;
                const uint64_t idle1 = FileTimeToU64(idle);
                const uint64_t total1 = FileTimeToU64(kernel) + FileTimeToU64(user);
                if (total1 <= total0) return -1.0;
                const double busy = 1.0 - static_cast<double>(idle1 - idle0) /
                                              static_cast<double>(total1 - total0);
                return std::clamp(busy * 100.0, 0.0, 100.0);
            }
#else
            double load0 = -1.0;
            void Begin()
            {
                double loads[3];
                if (getloadavg(loads, 1) == 1) load0 = loads[0];
            }
            double EndPercent() const
            {
                // Load average is not CPU%; report unmeasured
                // rather than dressing it up as one.
                return -1.0;
            }
#endif
        };
    }

    bool SaveProfile(const std::string& path, const FleetProfile& p, std::string& error)
    {
        nlohmann::json j;
        j["version"] = 1;
        j["cpuBrand"] = p.cpuBrand;
        j["coreCount"] = p.coreCount;
        j["ramGB"] = p.ramGB;
        j["timestampUtc"] = p.timestampUtc;
        j["environmentLabel"] = p.environmentLabel;
        j["trials"] = nlohmann::json::array();
        for (const auto& t : p.trials) j["trials"].push_back(TrialToJson(t));
        j["recommendedInstances"] = p.recommendedInstances;
        j["recommendedSpeedX"] = p.recommendedSpeedX;
        j["benchmarkMinAcceptableSpeedX"] = p.benchmarkMinAcceptableSpeedX;
        j["recommendationMeetsFloor"] = p.recommendationMeetsFloor;
        j["configuredInstances"] = p.configuredInstances;
        j["configuredSpeedX"] = p.configuredSpeedX;
        j["watchEnabled"] = p.watchEnabled;
        j["watchRenderFps"] = p.watchRenderFps;
        j["environment"] = {{"fieldPack", p.fieldPack},
                            {"fieldExtent", p.fieldExtent},
                            {"balls", p.balls},
                            {"limelight", p.limelight},
                            {"phase", p.phase},
                            {"battery", p.battery},
                            {"robotsPerWorker", p.robotsPerWorker},
                            {"mechanisms", p.mechanisms},
                            {"sensorNoise", p.sensorNoise}};
        std::error_code ec;
        const std::filesystem::path fp(path);
        if (fp.has_parent_path())
            std::filesystem::create_directories(fp.parent_path(), ec);
        std::ofstream out(path);
        if (!out)
        {
            error = "cannot write fleet profile: " + path;
            return false;
        }
        out << j.dump(2) << "\n";
        return static_cast<bool>(out);
    }

    bool LoadProfile(const std::string& path, FleetProfile& p, std::string& error)
    {
        std::ifstream in(path);
        if (!in)
        {
            error = "cannot open fleet profile: " + path;
            return false;
        }
        nlohmann::json j;
        try { in >> j; }
        catch (const std::exception& ex)
        {
            error = std::string("fleet profile parse error: ") + ex.what();
            return false;
        }
        p = FleetProfile{};
        p.cpuBrand = j.value("cpuBrand", std::string{});
        p.coreCount = j.value("coreCount", 0);
        p.ramGB = j.value("ramGB", 0.0);
        p.timestampUtc = j.value("timestampUtc", std::string{});
        p.environmentLabel = j.value("environmentLabel", std::string{});
        if (j.contains("trials") && j["trials"].is_array())
            for (const auto& tj : j["trials"]) p.trials.push_back(TrialFromJson(tj));
        p.recommendedInstances = j.value("recommendedInstances", 0);
        p.recommendedSpeedX = j.value("recommendedSpeedX", 0.0);
        p.benchmarkMinAcceptableSpeedX =
            j.value("benchmarkMinAcceptableSpeedX", 0.0);
        p.recommendationMeetsFloor =
            j.value("recommendationMeetsFloor", true);
        p.configuredInstances = j.value("configuredInstances", 4);
        p.configuredSpeedX = j.value("configuredSpeedX", 10.0);
        p.watchEnabled = j.value("watchEnabled", false);
        p.watchRenderFps = j.value("watchRenderFps", 30.0);
        if (j.contains("environment"))
        {
            const auto& e = j["environment"];
            p.fieldPack = e.value("fieldPack", std::string{});
            p.fieldExtent = e.value("fieldExtent", std::string{});
            p.balls = e.value("balls", std::string{});
            p.limelight = e.value("limelight", std::string{});
            p.phase = e.value("phase", std::string{});
            p.battery = e.value("battery", std::string{});
            p.robotsPerWorker = e.value("robotsPerWorker", 1);
            p.mechanisms = e.value("mechanisms", true);
            p.sensorNoise = e.value("sensorNoise", false);
        }
        return true;
    }

    void FillMachineInfo(FleetProfile& p)
    {
        p.coreCount = static_cast<int>(std::thread::hardware_concurrency());
#if defined(_WIN32)
        MEMORYSTATUSEX ms{};
        ms.dwLength = sizeof(ms);
        if (GlobalMemoryStatusEx(&ms))
            p.ramGB = static_cast<double>(ms.ullTotalPhys) / (1024.0 * 1024.0 * 1024.0);
        char brand[256] = {};
        DWORD size = sizeof(brand);
        HKEY key = nullptr;
        if (RegOpenKeyExA(HKEY_LOCAL_MACHINE,
                          "HARDWARE\\DESCRIPTION\\System\\CentralProcessor\\0",
                          0, KEY_READ, &key) == ERROR_SUCCESS)
        {
            if (RegQueryValueExA(key, "ProcessorNameString", nullptr, nullptr,
                                 reinterpret_cast<LPBYTE>(brand), &size) == ERROR_SUCCESS)
                p.cpuBrand = brand;
            RegCloseKey(key);
        }
#else
        struct sysinfo si {};
        if (sysinfo(&si) == 0)
            p.ramGB = static_cast<double>(si.totalram) *
                      static_cast<double>(si.mem_unit) / (1024.0 * 1024.0 * 1024.0);
        std::ifstream cpuinfo("/proc/cpuinfo");
        std::string line;
        while (std::getline(cpuinfo, line))
        {
            if (line.rfind("model name", 0) == 0)
            {
                const size_t colon = line.find(':');
                if (colon != std::string::npos)
                {
                    p.cpuBrand = line.substr(colon + 1);
                    const size_t first = p.cpuBrand.find_first_not_of(" \t");
                    if (first != std::string::npos) p.cpuBrand = p.cpuBrand.substr(first);
                }
                break;
            }
        }
#endif
        const std::time_t now = std::time(nullptr);
        std::tm tmv{};
#if defined(_WIN32)
        gmtime_s(&tmv, &now);
#else
        gmtime_r(&now, &tmv);
#endif
        char buf[32];
        std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tmv);
        p.timestampUtc = buf;
    }

    bool RunBenchmark(const FleetConfig& config,
                      const std::vector<int>& probeCounts,
                      double trialDurationSimS,
                      double minAcceptableSpeedX,
                      const std::function<bool(const BenchmarkTrial&)>& progress,
                      FleetProfile& profile,
                      std::string& error)
    {
        if (probeCounts.empty() || trialDurationSimS <= 0.0)
        {
            error = "benchmark needs probe counts and a positive trial duration";
            return false;
        }
        profile.trials.clear();
        profile.recommendedInstances = 0;
        profile.recommendedSpeedX = 0.0;
        profile.benchmarkMinAcceptableSpeedX = minAcceptableSpeedX;
        profile.recommendationMeetsFloor = false;
        profile.environmentLabel = EnvironmentLabel(config);
        profile.fieldPack = config.fieldPack;
        profile.fieldExtent = Headless::ToString(config.env.fieldExtent);
        profile.balls = Headless::ToString(config.env.balls);
        profile.limelight = Headless::ToString(config.env.limelight);
        profile.phase = Headless::ToString(config.env.phase);
        profile.battery = Headless::ToString(config.env.battery);
        profile.robotsPerWorker = config.env.robotsPerWorker;
        profile.mechanisms = config.env.mechanisms;
        profile.sensorNoise = config.env.sensorNoise;
        FillMachineInfo(profile);

        for (int count : probeCounts)
        {
            FleetConfig trialConfig = config;
            trialConfig.workerCount = std::clamp(count, 1, kMaxWorkers);
            // Probe at max requested speed regardless of the
            // GUI Speed slider: achieved speed must measure
            // capacity, not echo the pacing cap. Environment
            // selection stays exactly as the user picked it.
            trialConfig.speedX = kBenchmarkProbeSpeedX;
            trialConfig.env.speedX = kBenchmarkProbeSpeedX;
            trialConfig.durationSimS = trialDurationSimS;
            trialConfig.watchEnabled = false;

            BenchmarkTrial trial;
            trial.instances = trialConfig.workerCount;
            trial.simSPerInstance = trialDurationSimS;

            FleetCoordinator coordinator;
            CpuSampler cpu;
            cpu.Begin();
            const auto wallStart = std::chrono::steady_clock::now();
            std::string startError;
            if (!coordinator.Start(trialConfig, startError))
            {
                trial.ok = false;
                trial.error = startError;
                trial.wallS = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - wallStart).count();
                profile.trials.push_back(trial);
                if (progress && !progress(trial)) break;
                continue;
            }
            // Wait for completion; generous bound so a hung worker
            // fails the trial instead of hanging the benchmark.
            const double boundS = trialDurationSimS + 120.0;
            while (coordinator.IsRunning())
            {
                coordinator.Poll();
                const double elapsed = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - wallStart).count();
                if (elapsed > boundS)
                {
                    trial.error = "trial timed out after " +
                                  std::to_string(static_cast<int>(boundS)) + " s";
                    coordinator.Stop();
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
            }
            coordinator.Poll();
            trial.wallS = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - wallStart).count();
            trial.hostCpuPercent = cpu.EndPercent();
            trial.hostRamUsedMB = HostRamUsedMB();

            double aggregate = 0.0;
            double minAchieved = 0.0;
            bool first = true;
            bool allOk = trial.error.empty();
            for (const auto& st : coordinator.Statuses())
            {
                aggregate += st.achievedSpeedX;
                if (first || st.achievedSpeedX < minAchieved)
                    minAchieved = st.achievedSpeedX;
                first = false;
                if (!st.hasResult || st.exitCode != 0)
                {
                    allOk = false;
                    if (trial.error.empty())
                        trial.error = "worker " + std::to_string(st.alloc.index) +
                                      " " + ToString(st.state) + " exit " +
                                      std::to_string(st.exitCode) + ": " +
                                      (st.detail.empty() ? st.lastLine
                                                         : st.detail);
                }
            }
            trial.aggregateSimSPerWallS = aggregate;
            trial.minAchievedSpeedX = minAchieved;
            trial.ok = allOk;
            coordinator.Stop();
            profile.trials.push_back(trial);
            if (progress && !progress(trial)) break;
        }

        // Recommendation derives from measured trials only;
        // config.workerCount / config.speedX never enter it.
        const BenchmarkRecommendation rec =
            RecommendFromTrials(profile.trials, minAcceptableSpeedX);
        profile.recommendedInstances = rec.instances;
        profile.recommendedSpeedX = rec.speedX;
        profile.recommendationMeetsFloor = rec.meetsFloor;
        return true;
    }
}
