/**
 * @file FleetCoordinatorTest.cpp
 * @brief Block 8C-3: FleetCoordinator validation, allocation,
 *        argv/env construction, telemetry parsing, lifecycle.
 *
 * Pure parts (validation / AllocateWorkers / BuildHeadlessArgs /
 * BuildRobotEnv / ParseTelemetryLine) run anywhere. The lifecycle
 * part spawns two fake workers: the headless exe is this test
 * binary itself, re-invoked with --fleet-fake-worker (handled in
 * MainTests), so spawn/pause/resume/stop and stdout telemetry
 * draining are exercised without a robot or a field pack.
 */
#include "Fleet/FleetCoordinatorTest.h"
#include "Fleet/FleetCoordinator.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <string>
#include <thread>
#include <vector>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <limits.h>
#include <unistd.h>
#endif

namespace FRCBananaSim::Tests
{
namespace
{
    using namespace FRCBananaSim::Fleet;

    // A config that passes validation; tests mutate one field.
    FleetConfig ValidConfig()
    {
        FleetConfig c;
        c.workerCount = 4;
        c.speedX = 10.0;
        c.durationSimS = 15.0;
        c.lockstep = true;
        c.robotExe = "robot-sim.exe";
        return c;
    }

    // Value following `flag` in argv, or "" when absent. Also
    // accepts the "--flag=value" spelling.
    std::string ArgValue(const std::vector<std::string>& args,
                         const std::string& flag)
    {
        for (size_t i = 0; i < args.size(); ++i)
        {
            if (args[i] == flag && i + 1 < args.size()) return args[i + 1];
            if (args[i].rfind(flag + "=", 0) == 0)
                return args[i].substr(flag.size() + 1);
        }
        return "";
    }

    bool HasArg(const std::vector<std::string>& args, const std::string& flag)
    {
        return std::find(args.begin(), args.end(), flag) != args.end();
    }

    bool ArgNear(const std::vector<std::string>& args,
                 const std::string& flag, double expected)
    {
        const std::string v = ArgValue(args, flag);
        if (v.empty()) return false;
        try { return std::abs(std::stod(v) - expected) < 1e-9; }
        catch (...) { return false; }
    }

    // Path of the currently running test executable, so the fake
    // workers are this same binary re-invoked.
    std::string CurrentExePath()
    {
#if defined(_WIN32)
        char buf[MAX_PATH] = {};
        const DWORD n = GetModuleFileNameA(nullptr, buf, MAX_PATH);
        if (n > 0 && n < MAX_PATH) return std::string(buf, n);
        return "";
#else
        char buf[PATH_MAX] = {};
        const ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
        if (n > 0) return std::string(buf, static_cast<size_t>(n));
        return "";
#endif
    }
}

void RunFleetCoordinatorTest(TestContext& ctx)
{
    std::cout << "[TEST] FleetCoordinatorTest: validation, allocation, "
                 "args/env, telemetry, fake-worker lifecycle\n";

    // ---- Validation: out of range is an error, never clamped. ----
    {
        std::string error;
        TEST_EXPECT_TRUE(ctx, ValidateFleetConfig(ValidConfig(), error));

        FleetConfig c = ValidConfig();
        c.workerCount = 0;
        TEST_EXPECT_FALSE(ctx, ValidateFleetConfig(c, error));
        TEST_EXPECT_FALSE(ctx, error.empty());

        c = ValidConfig();
        c.workerCount = kMaxWorkers + 1; // 51: cap is 50
        TEST_EXPECT_FALSE(ctx, ValidateFleetConfig(c, error));
        TEST_EXPECT_FALSE(ctx, error.empty());

        c = ValidConfig();
        c.workerCount = 1;
        TEST_EXPECT_TRUE(ctx, ValidateFleetConfig(c, error));
        c.workerCount = kMaxWorkers;
        TEST_EXPECT_TRUE(ctx, ValidateFleetConfig(c, error));

        c = ValidConfig();
        c.speedX = 0.5;
        TEST_EXPECT_FALSE(ctx, ValidateFleetConfig(c, error));
        c.speedX = 20.5;
        TEST_EXPECT_FALSE(ctx, ValidateFleetConfig(c, error));
        c.speedX = 1.0;
        TEST_EXPECT_TRUE(ctx, ValidateFleetConfig(c, error));
        c.speedX = 20.0;
        TEST_EXPECT_TRUE(ctx, ValidateFleetConfig(c, error));

        // Lockstep needs a robot process to ack slices; without
        // one it must fail validation, not hang at runtime.
        c = ValidConfig();
        c.lockstep = true;
        c.robotExe.clear();
        TEST_EXPECT_FALSE(ctx, ValidateFleetConfig(c, error));
        TEST_EXPECT_FALSE(ctx, error.empty());
        // Headless-only (synthetic/benchmark) is fine unlocked.
        c.lockstep = false;
        TEST_EXPECT_TRUE(ctx, ValidateFleetConfig(c, error));
    }

    // ---- Allocation: 50 workers, everything collision-free. ----
    {
        FleetConfig c = ValidConfig();
        c.workerCount = kMaxWorkers;
        c.seedBase = 1000;
        c.sweepEnvVar = "BANANASIM_AUTO_VARIANT";
        c.sweepValues = {"left", "center", "right"};

        const auto allocs = AllocateWorkers(c);
        TEST_EXPECT_EQ(ctx, static_cast<int>(allocs.size()), kMaxWorkers);

        std::set<std::string> shmNames;
        std::set<int> wsPorts, nt4Ports, limelightBases;
        std::set<uint64_t> seeds;
        for (int i = 0; i < kMaxWorkers; ++i)
        {
            const auto& a = allocs[static_cast<size_t>(i)];
            TEST_EXPECT_EQ(ctx, a.index, i);
            TEST_EXPECT_EQ(ctx, a.wsPort, 3400 + i);
            TEST_EXPECT_EQ(ctx, a.nt4Port, 5900 + i);
            TEST_EXPECT_EQ(ctx, a.limelightPortBase, 6800 + 100 * i);
            TEST_EXPECT_TRUE(ctx, a.seed == 1000ULL + static_cast<uint64_t>(i));
            TEST_EXPECT_TRUE(ctx,
                a.shmName.find("fleet_" + std::to_string(i)) !=
                std::string::npos);
            // Sweep values cycle in order across workers.
            TEST_EXPECT_EQ(ctx, a.sweepValue, c.sweepValues[i % 3]);
            shmNames.insert(a.shmName);
            wsPorts.insert(a.wsPort);
            nt4Ports.insert(a.nt4Port);
            limelightBases.insert(a.limelightPortBase);
            seeds.insert(a.seed);
        }
        TEST_EXPECT_EQ(ctx, static_cast<int>(shmNames.size()), kMaxWorkers);
        TEST_EXPECT_EQ(ctx, static_cast<int>(wsPorts.size()), kMaxWorkers);
        TEST_EXPECT_EQ(ctx, static_cast<int>(nt4Ports.size()), kMaxWorkers);
        TEST_EXPECT_EQ(ctx, static_cast<int>(limelightBases.size()),
                       kMaxWorkers);
        TEST_EXPECT_EQ(ctx, static_cast<int>(seeds.size()), kMaxWorkers);

        // No sweep configured -> no sweep value on any worker.
        FleetConfig plain = ValidConfig();
        plain.workerCount = 3;
        for (const auto& a : AllocateWorkers(plain))
            TEST_EXPECT_TRUE(ctx, a.sweepValue.empty());
    }

    // ---- Headless argv: lockstep/speed/ports/env flags/seed. ----
    {
        FleetConfig c = ValidConfig();
        c.workerCount = 4;
        c.speedX = 10.0;
        c.durationSimS = 15.0;
        c.fieldPack = "Block_Field";
        c.seedBase = 2352;
        c.env.fieldExtent = Headless::FieldExtent::Half;
        c.env.balls = Headless::BallCount::Few;
        c.env.limelight = Headless::LimelightMode::Analytical;
        c.env.robotsPerWorker = 6;
        c.env.mechanisms = false;
        c.env.phase = Headless::MatchPhase::Auto;
        c.env.battery = Headless::BatteryMode::Sagging;
        c.env.sensorNoise = true;

        const auto allocs = AllocateWorkers(c);
        const auto& a = allocs[2]; // worker 2: distinct ports/seed
        const auto args = BuildHeadlessArgs(c, a);

        TEST_EXPECT_TRUE(ctx, HasArg(args, "--lockstep"));
        TEST_EXPECT_TRUE(ctx, ArgNear(args, "--speed", 10.0));
        TEST_EXPECT_TRUE(ctx, ArgNear(args, "--exit-after-sim-s", 15.0));
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--shm-name"), a.shmName);
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--ws-port"),
                       std::to_string(a.wsPort));
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--nt4-port"),
                       std::to_string(a.nt4Port));
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--field"), c.fieldPack);
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--field-extent"),
                       std::string(Headless::ToString(c.env.fieldExtent)));
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--balls"),
                       std::string(Headless::ToString(c.env.balls)));
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--limelight"),
                       std::string(Headless::ToString(c.env.limelight)));
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--robots-per-worker"),
                       std::string("6"));
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--mechanisms"),
                       std::string("off"));
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--phase"),
                       std::string(Headless::ToString(c.env.phase)));
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--battery"),
                       std::string(Headless::ToString(c.env.battery)));
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--sensor-noise"),
                       std::string("on"));
        TEST_EXPECT_EQ(ctx, ArgValue(args, "--seed"),
                       std::to_string(a.seed));

        // Unlocked headless-only run must not claim lockstep.
        FleetConfig unlocked = c;
        unlocked.lockstep = false;
        unlocked.robotExe.clear();
        TEST_EXPECT_FALSE(ctx,
            HasArg(BuildHeadlessArgs(unlocked, a), "--lockstep"));
    }

    // ---- Adaptive threading strategy & affinity resolution. ----
    {
        FleetConfig c = ValidConfig();
        c.threadingStrategy = ThreadingStrategy::Auto;
        c.affinityMode = AffinityMode::Auto;

        // 16-thread CPU assumptions via explicit hwConcurrency=16:
        c.env.robotsPerWorker = 1;
        c.lockstep = true;
        c.workerCount = 4;
        TEST_EXPECT_EQ(ctx, ResolveJoltThreads(c, 16), 1);
        TEST_EXPECT_EQ(ctx, static_cast<int>(ResolveAffinityMode(c, 16)),
                       static_cast<int>(AffinityMode::Unpinned));

        c.workerCount = 16;
        TEST_EXPECT_EQ(ctx, ResolveJoltThreads(c, 16), 1);
        TEST_EXPECT_EQ(ctx, static_cast<int>(ResolveAffinityMode(c, 16)),
                       static_cast<int>(AffinityMode::PhysicalFirst));

        c.lockstep = false;
        c.robotExe.clear();
        c.workerCount = 4;
        TEST_EXPECT_EQ(ctx, ResolveJoltThreads(c, 16), 4);
        c.workerCount = 12;
        TEST_EXPECT_EQ(ctx, ResolveJoltThreads(c, 16), 1);

        // 6-robot match scales floor(hw / workerCount) and stays unpinned for SlotWorkerPool.
        c.env.robotsPerWorker = 6;
        c.workerCount = 1;
        TEST_EXPECT_EQ(ctx, ResolveJoltThreads(c, 16), 8);
        c.workerCount = 4;
        TEST_EXPECT_EQ(ctx, ResolveJoltThreads(c, 16), 4);
        c.workerCount = 8;
        TEST_EXPECT_EQ(ctx, ResolveJoltThreads(c, 16), 2);
        TEST_EXPECT_EQ(ctx, static_cast<int>(ResolveAffinityMode(c, 16)),
                       static_cast<int>(AffinityMode::Unpinned));
        c.workerCount = 12;
        TEST_EXPECT_EQ(ctx, ResolveJoltThreads(c, 16), 1);
    }

    // ---- Robot env: lockstep + SHM + ports/seed + sweep. ----
    {
        FleetConfig c = ValidConfig();
        c.workerCount = 4;
        c.sweepEnvVar = "BANANASIM_AUTO_VARIANT";
        c.sweepValues = {"left", "center", "right"};
        const auto allocs = AllocateWorkers(c);
        const auto& a = allocs[1];

        const auto env = BuildRobotEnv(c, a);
        auto get = [&](const std::string& key) -> std::string
        {
            const auto it = env.find(key);
            return it == env.end() ? std::string() : it->second;
        };
        TEST_EXPECT_EQ(ctx, get("BANANASIM_LOCKSTEP"), std::string("1"));
        TEST_EXPECT_EQ(ctx, get("BANANASIM_SHM_NAME"), a.shmName);
        TEST_EXPECT_EQ(ctx, get("BANANASIM_AUTO_VARIANT"), a.sweepValue);
        // Ports and seed ride along under some key; the values
        // must be this worker's, not a shared default.
        bool hasWs = false, hasNt4 = false, hasSeed = false;
        for (const auto& [key, value] : env)
        {
            hasWs |= value == std::to_string(a.wsPort);
            hasNt4 |= value == std::to_string(a.nt4Port);
            hasSeed |= value == std::to_string(a.seed);
        }
        TEST_EXPECT_TRUE(ctx, hasWs);
        TEST_EXPECT_TRUE(ctx, hasNt4);
        TEST_EXPECT_TRUE(ctx, hasSeed);

        // No sweep configured -> sweep variable is not invented.
        FleetConfig plain = ValidConfig();
        const auto plainEnv =
            BuildRobotEnv(plain, AllocateWorkers(plain)[0]);
        TEST_EXPECT_TRUE(ctx,
            plainEnv.find("BANANASIM_AUTO_VARIANT") == plainEnv.end());
    }

    // ---- Robot launch outside Gradle: PATH/HALSIM/cwd derived. ----
    {
        FleetConfig c = ValidConfig();
        c.headlessExe = "C:\\Game Dev\\C++\\Projects\\FRCBananaSim\\build_rel\\FRCBananaSimHeadless.exe";
        // Asher's real layout: robot project is the "Swerve Drive"
        // subfolder, so root/build derive under it, spaces intact.
        c.robotExe = "C:\\Rototics\\FRC\\2026\\2026_SeasonCode\\Swerve Drive\\build\\exe\\frcUserProgram\\windowsx86-64\\release\\frcUserProgram.exe";
        const auto plan = DeriveRobotLaunchPlan(c);
        TEST_EXPECT_EQ(ctx, plan.workingDirectory,
                       std::string("C:\\Rototics\\FRC\\2026\\2026_SeasonCode\\Swerve Drive"));
        TEST_EXPECT_EQ(ctx, plan.buildDir,
                       std::string("C:\\Rototics\\FRC\\2026\\2026_SeasonCode\\Swerve Drive\\build"));
        bool hasInstallLib = false;
        for (const auto& d : plan.dllSearchDirs)
            hasInstallLib |= d == "C:\\Rototics\\FRC\\2026\\2026_SeasonCode\\Swerve Drive\\build\\install\\frcUserProgram\\windowsx86-64\\release\\lib";
        TEST_EXPECT_TRUE(ctx, hasInstallLib);
        TEST_EXPECT_EQ(ctx, plan.dsSocketDll,
            std::string("C:\\Rototics\\FRC\\2026\\2026_SeasonCode\\Swerve Drive\\build\\install\\frcUserProgram\\windowsx86-64\\release\\lib\\halsim_ds_socket.dll"));
        bool hasStableCopy = false;
        for (const auto& d : plan.bananasimDllCandidates)
            hasStableCopy |= d == "C:\\Rototics\\FRC\\Libs\\halsim_bananasim.dll";
        TEST_EXPECT_TRUE(ctx, hasStableCopy);

        const auto env = BuildRobotEnv(c, AllocateWorkers(c)[0],
            "C:\\Windows\\system32",
            "C:\\x\\halsim_gui.dll;C:\\y\\halsim_ds_socket.dll");
        const std::string path = env.at("PATH");
        TEST_EXPECT_TRUE(ctx, path.find("build\\install\\frcUserProgram") != std::string::npos);
        TEST_EXPECT_TRUE(ctx, path.find("C:\\Windows\\system32") != std::string::npos);
        const std::string ext = env.at("HALSIM_EXTENSIONS");
        TEST_EXPECT_TRUE(ctx, ext.find("halsim_gui") == std::string::npos);
        TEST_EXPECT_TRUE(ctx, ext.find("halsim_ds_socket.dll") != std::string::npos);
    }

    // ---- DLL discovery: search the build tree, don't assume. ----
    {
        namespace fs = std::filesystem;
        std::error_code ec;
        const fs::path root = fs::temp_directory_path(ec) /
            "bananasim_fleet_dll_discovery_test" / "Swerve Drive";
        fs::remove_all(root.parent_path(), ec);
        auto touch = [&](const fs::path& p) {
            fs::create_directories(p.parent_path(), ec);
            std::ofstream(p) << "x";
        };
        // Exe in standard layout, but NO install/lib: DLLs live
        // under jni + a vendor tmp dir (the 0xC0000135 case).
        touch(root / "build/exe/frcUserProgram/windowsx86-64/release/frcUserProgram.exe");
        touch(root / "build/jni/release/wpilibc.dll");
        touch(root / "build/jni/release/wpiHal.dll");
        touch(root / "build/jni/release/halsim_ds_socket.dll");
        touch(root / "build/tmp/vendor/windowsx86-64/release/CTRE_Phoenix6_WPISim.dll");
        touch(root / "build/jni/debug/wpilibcd.dll"); // must rank below release

        FleetConfig c = ValidConfig();
        c.robotExe = (root / "build/exe/frcUserProgram/windowsx86-64/release/frcUserProgram.exe").string();
        const auto disc = DiscoverRobotDllDirs(c);
        TEST_EXPECT_TRUE(ctx, disc.foundWpilibc);
        TEST_EXPECT_FALSE(ctx, disc.dirs.empty());
        TEST_EXPECT_TRUE(ctx, disc.dirs.front().find("jni") != std::string::npos);
        TEST_EXPECT_TRUE(ctx, disc.dirs.front().find("release") != std::string::npos);
        bool hasVendor = false, logMissingInstall = false, logFound = false;
        for (const auto& d : disc.dirs)
            hasVendor |= d.find("vendor") != std::string::npos;
        for (const auto& line : disc.logLines)
        {
            logMissingInstall |= line.find("install") != std::string::npos &&
                                 line.find("[MISSING]") != std::string::npos;
            logFound |= line.find("wpilibc.dll found") != std::string::npos;
        }
        TEST_EXPECT_TRUE(ctx, hasVendor);
        TEST_EXPECT_TRUE(ctx, logMissingInstall);
        TEST_EXPECT_TRUE(ctx, logFound);
        TEST_EXPECT_TRUE(ctx, disc.dsSocketDll.find("halsim_ds_socket.dll") !=
                                  std::string::npos);
        // Discovered dirs lead PATH in the robot env.
        const auto env = BuildRobotEnv(c, AllocateWorkers(c)[0],
                                       "C:\\Windows\\system32", "", disc.dirs);
        TEST_EXPECT_TRUE(ctx, env.at("PATH").rfind(disc.dirs.front(), 0) == 0);
        fs::remove_all(root.parent_path(), ec);
    }

    // ---- NT sweep delivery config (topic normalize + allocation). ----
    {
        TEST_EXPECT_EQ(ctx, NormalizeSweepNtTopic("BananaSim/Fleet/SweepValue"),
                       std::string("/BananaSim/Fleet/SweepValue"));
        TEST_EXPECT_EQ(ctx, NormalizeSweepNtTopic(" /A/B/ "), std::string("/A/B"));
        TEST_EXPECT_TRUE(ctx, NormalizeSweepNtTopic("  ").empty());
        FleetConfig c = ValidConfig();
        c.workerCount = 4;
        c.sweepNtTopic = "/BananaSim/Fleet/SweepValue"; // NT only, no env var
        c.sweepValues = {"1.5", "2.5"};
        std::string err;
        TEST_EXPECT_TRUE(ctx, ValidateFleetConfig(c, err));
        const auto allocs = AllocateWorkers(c);
        TEST_EXPECT_EQ(ctx, allocs[0].sweepValue, std::string("1.5"));
        TEST_EXPECT_EQ(ctx, allocs[3].sweepValue, std::string("2.5"));
        c.sweepValues.clear();
        TEST_EXPECT_FALSE(ctx, ValidateFleetConfig(c, err));
    }

    // ---- Telemetry / result line parsing (runner's format). ----
    {
        WorkerStatus s;
        TEST_EXPECT_TRUE(ctx, ParseTelemetryLine(
            "[HeadlessTelemetry] simTimeS=7.500 achievedSpeedX=9.812 "
            "requestedSpeedX=10.000 cpuMsPerStep=0.421 "
            "ackWaitMsPerStep=0.103 enabled=1 pos=(3.250,1.500)", s));
        TEST_EXPECT_NEAR(ctx, s.simTimeS, 7.5, 1e-9);
        TEST_EXPECT_NEAR(ctx, s.achievedSpeedX, 9.812, 1e-9);
        TEST_EXPECT_NEAR(ctx, s.cpuMsPerStep, 0.421, 1e-9);
        TEST_EXPECT_NEAR(ctx, s.ackWaitMsPerStep, 0.103, 1e-9);
        TEST_EXPECT_TRUE(ctx, s.hasPose);
        TEST_EXPECT_NEAR(ctx, s.posXM, 3.25, 1e-9);
        TEST_EXPECT_NEAR(ctx, s.posYM, 1.5, 1e-9);
        TEST_EXPECT_FALSE(ctx, s.hasResult);

        TEST_EXPECT_TRUE(ctx, ParseTelemetryLine(
            "[HeadlessResult] simTimeS=15.000 achievedSpeedX=9.900 "
            "requestedSpeedX=10.000 cpuMsPerStep=0.400 "
            "ackWaitMsPerStep=0.100 slices=750 "
            "finalPose=(4.000,2.000,90.000deg) blueScore=12 "
            "redScore=7 seed=2354", s));
        TEST_EXPECT_TRUE(ctx, s.hasResult);
        TEST_EXPECT_NEAR(ctx, s.simTimeS, 15.0, 1e-9);
        TEST_EXPECT_NEAR(ctx, s.posXM, 4.0, 1e-9);
        TEST_EXPECT_NEAR(ctx, s.posYM, 2.0, 1e-9);
        TEST_EXPECT_NEAR(ctx, s.headingDeg, 90.0, 1e-9);
        TEST_EXPECT_EQ(ctx, s.blueScore, 12);
        TEST_EXPECT_EQ(ctx, s.redScore, 7);

        // Ordinary chatter is not telemetry and changes nothing.
        WorkerStatus untouched;
        TEST_EXPECT_FALSE(ctx, ParseTelemetryLine(
            "[Lockstep] client(s) connected, clock paused", untouched));
        TEST_EXPECT_NEAR(ctx, untouched.simTimeS, 0.0, 1e-12);
        TEST_EXPECT_FALSE(ctx, ParseTelemetryLine("", untouched));
    }

    // ---- Worker log tail + stuck-reason detail (sim 0 diagnosis). ----
    {
        WorkerStatus s;
        s.state = WorkerState::Running;
        s.elapsedWallS = 12.0;
        AppendWorkerLogLine(s, "fleet", "headless: C:\\x\\FRCBananaSimHeadless.exe --lockstep");
        AppendWorkerLogLine(s, "sim",
            "[Lockstep] waiting up to 30 s for 1 lockstep client(s) "
            "(BANANASIM_LOCKSTEP=1, BANANASIM_SHM_NAME must match)...");
        AppendWorkerLogLine(s, "robot", "HAL: extension load failed");
        TEST_EXPECT_EQ(ctx, static_cast<int>(s.logTail.size()), 3);
        TEST_EXPECT_TRUE(ctx, s.logTail[0].rfind("[fleet] ", 0) == 0);
        TEST_EXPECT_TRUE(ctx, s.logTail[2].rfind("[robot] ", 0) == 0);
        TEST_EXPECT_TRUE(ctx, s.lockstepWaiting);
        TEST_EXPECT_FALSE(ctx, s.lockstepConnected);
        // Waiting detail names the elapsed/timeout and where to look.
        const std::string waiting = DescribeWorkerDetail(s, true, 30.0);
        TEST_EXPECT_TRUE(ctx, waiting.find("waiting for lockstep client") !=
                                  std::string::npos);
        TEST_EXPECT_TRUE(ctx, waiting.find("12s of 30s") != std::string::npos);

        AppendWorkerLogLine(s, "sim",
            "[Lockstep] client(s) connected, clock paused; driving 20 ms slices at 10x");
        TEST_EXPECT_TRUE(ctx, s.lockstepConnected);
        TEST_EXPECT_FALSE(ctx, s.lockstepWaiting);

        // Dead robot code is the headline, with its exit code.
        WorkerStatus dead;
        dead.state = WorkerState::Running;
        dead.robotExited = true;
        dead.robotExitCode = 3;
        const std::string deadDetail = DescribeWorkerDetail(dead, true, 30.0);
        TEST_EXPECT_TRUE(ctx, deadDetail.find("robot code exited (code 3)") !=
                                  std::string::npos);
        TEST_EXPECT_TRUE(ctx, deadDetail.find("before connecting") !=
                                  std::string::npos);

        // Disabled robot still advances sim; detail must not
        // blame the DS for a stuck worker.
        WorkerStatus disabled;
        disabled.state = WorkerState::Running;
        disabled.lockstepConnected = true;
        ParseTelemetryLine(
            "[HeadlessTelemetry] simTimeS=1.000 achievedSpeedX=6.000 "
            "requestedSpeedX=10.000 cpuMsPerStep=2.000 "
            "ackWaitMsPerStep=1.000 enabled=0 pos=(3.000,4.000)",
            disabled);
        TEST_EXPECT_TRUE(ctx, disabled.hasTelemetry);
        TEST_EXPECT_FALSE(ctx, disabled.robotEnabled);
        TEST_EXPECT_TRUE(ctx,
            DescribeWorkerDetail(disabled, true, 30.0)
                    .find("not sim advance") != std::string::npos);

        // Tail is capped and long lines truncated (chatty robot
        // code cannot grow status without bound).
        WorkerStatus chatty;
        for (int i = 0; i < 200; ++i)
            AppendWorkerLogLine(chatty, "robot",
                                "line " + std::to_string(i) +
                                    std::string(600, 'x'));
        TEST_EXPECT_TRUE(ctx, chatty.logTail.size() <= 80);
        TEST_EXPECT_TRUE(ctx, chatty.logTail.back().size() <= 503);
        TEST_EXPECT_TRUE(ctx,
            chatty.logTail.back().find("line 199") != std::string::npos);
    }

    // ---- Start names a nonexistent exe path instead of sim 0. ----
    {
        FleetConfig c;
        c.workerCount = 1;
        c.lockstep = false;
        c.robotExe.clear();
        c.headlessExe = "C:\\nope\\missing\\FRCBananaSimHeadless.exe";
        FleetCoordinator coordinator;
        std::string error;
        TEST_EXPECT_FALSE(ctx, coordinator.Start(c, error));
        TEST_EXPECT_TRUE(ctx, error.find("Headless exe not found") !=
                                  std::string::npos);
        TEST_EXPECT_TRUE(ctx, error.find(c.headlessExe) != std::string::npos);
        TEST_EXPECT_EQ(ctx,
            static_cast<int>(coordinator.Statuses().size()), 1);
        TEST_EXPECT_TRUE(ctx,
            coordinator.Statuses()[0].state == WorkerState::Failed);
        TEST_EXPECT_FALSE(ctx, coordinator.Statuses()[0].detail.empty());
        TEST_EXPECT_FALSE(ctx, coordinator.Statuses()[0].logTail.empty());
    }

    // ---- Lifecycle: 2 fake workers (this exe, --fleet-fake-worker).
    {
        const std::string exe = CurrentExePath();
        TEST_EXPECT_FALSE(ctx, exe.empty());
        if (exe.empty()) return;

        FleetConfig c;
        c.workerCount = 2;
        c.speedX = 1.0;
        c.durationSimS = 30.0;
        c.headlessExe = exe;
        c.headlessExtraArgs = "--fleet-fake-worker 30";
        c.lockstep = false;   // no robot process in this test
        c.robotExe.clear();

        FleetCoordinator coordinator;
        std::string error;
        const bool started = coordinator.Start(c, error);
        if (!started)
            std::cerr << "  [FAIL] FleetCoordinator::Start: " << error
                      << "\n";
        TEST_EXPECT_TRUE(ctx, started);
        if (!started) return;
        TEST_EXPECT_TRUE(ctx, coordinator.IsRunning());
        TEST_EXPECT_EQ(ctx,
            static_cast<int>(coordinator.Statuses().size()), 2);

        // Poll until both workers report telemetry (bounded).
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::seconds(15);
        bool bothReporting = false;
        while (std::chrono::steady_clock::now() < deadline)
        {
            coordinator.Poll();
            bothReporting =
                coordinator.Statuses().size() == 2 &&
                coordinator.Statuses()[0].simTimeS > 0.0 &&
                coordinator.Statuses()[1].simTimeS > 0.0;
            if (bothReporting) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
        TEST_EXPECT_TRUE(ctx, bothReporting);

        // Spawn config and sim output are in the worker log tail,
        // and detail is populated (never blank RUNNING).
        {
            const auto& s0 = coordinator.Statuses()[0];
            bool hasFleet = false, hasSim = false;
            for (const auto& line : s0.logTail)
            {
                hasFleet |= line.rfind("[fleet] headless: ", 0) == 0;
                hasSim |= line.find("[sim] [HeadlessTelemetry]") !=
                          std::string::npos;
            }
            TEST_EXPECT_TRUE(ctx, hasFleet);
            TEST_EXPECT_TRUE(ctx, hasSim);
            TEST_EXPECT_FALSE(ctx, s0.detail.empty());
        }

        // Pause holds the workers: no sim time may advance.
        coordinator.Pause();
        TEST_EXPECT_TRUE(ctx, coordinator.IsPaused());
        coordinator.Poll();
        const double pausedT0 = coordinator.Statuses()[0].simTimeS;
        const double pausedT1 = coordinator.Statuses()[1].simTimeS;
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        coordinator.Poll();
        TEST_EXPECT_NEAR(ctx, coordinator.Statuses()[0].simTimeS,
                         pausedT0, 1e-9);
        TEST_EXPECT_NEAR(ctx, coordinator.Statuses()[1].simTimeS,
                         pausedT1, 1e-9);
        TEST_EXPECT_TRUE(ctx, coordinator.IsRunning());

        coordinator.Resume();
        TEST_EXPECT_FALSE(ctx, coordinator.IsPaused());

        coordinator.Stop();
        coordinator.Poll();
        TEST_EXPECT_FALSE(ctx, coordinator.IsRunning());
        for (const auto& s : coordinator.Statuses())
        {
            TEST_EXPECT_TRUE(ctx, s.state != WorkerState::Running &&
                                  s.state != WorkerState::Paused);
        }
    }
}
}
