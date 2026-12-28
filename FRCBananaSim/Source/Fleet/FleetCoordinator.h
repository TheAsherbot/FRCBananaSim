/**
 * @file FleetCoordinator.h
 * @brief Block 8C-3: spawn/control 1..50 lockstep worker pairs.
 *
 * Each worker is one FRCBananaSimHeadless process plus (optionally)
 * one robot-code process. The coordinator owns every child: on
 * Windows all children join a Job Object with
 * JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE, so Stop, coordinator exit,
 * or a coordinator crash leaves zero orphans. Pause suspends the
 * headless processes, which stops lockstep pulsing and therefore
 * holds every robot clock; Resume releases them. Per-worker SHM
 * name / WS / NT4 / Limelight ports are allocated collision-free
 * (base + index) and checked at launch. Worker stdout telemetry
 * ([HeadlessTelemetry]/[HeadlessResult]) is parsed into live
 * status without throttling the workers.
 *
 * CMake-only: never linked into Main (VS project).
 */
#pragma once

#include "Headless/HeadlessEnvironment.h"

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace FRCBananaSim::Fleet
{
    inline constexpr int kMaxWorkers = 50;

    enum class ThreadingStrategy
    {
        Auto,            ///< Adaptive: 1T for 1R lockstep / >hw/2 workers; floor(hw/W) otherwise.
        CoreBudget,      ///< Adaptive budget: allocate floor(hw / workerCount) Jolt threads per worker (min 1, max 8).
        SingleThread,    ///< Force --jolt-threads 1 per worker (zero Jolt thread-pool overhead).
        HeadlessDefault, ///< Let FRCBananaSimHeadless decide (1T lockstep 1R, 8T free-running/6R).
        Fixed            ///< Force --jolt-threads joltThreads (1..64) per worker.
    };

    enum class AffinityMode
    {
        Auto,            ///< Pin PhysicalFirst when 1R single-thread workers >= hw; Unpinned otherwise.
        Unpinned,        ///< Default OS scheduler (all logical CPUs allowed).
        PhysicalFirst,   ///< Pin worker i to 1 logical CPU, physical cores first before SMT siblings.
        CorePair         ///< Pin worker i to one physical core's SMT pair {2c, 2c+1} round-robin.
    };

    struct FleetConfig
    {
        int workerCount = 4;              ///< 1..50 (cap; benchmark only recommends).
        double speedX = 10.0;             ///< 1..20.
        double durationSimS = 15.0;       ///< Per-worker sim duration.
        std::string headlessExe = "FRCBananaSimHeadless.exe";
        std::string headlessExtraArgs;    ///< Appended verbatim (tests/advanced).
        std::string robotExe;             ///< Empty = headless-only (synthetic/benchmark).
        std::string robotArgs;            ///< Arguments for robotExe, verbatim.
        std::string robotFolder;          ///< Passed as --robot when non-empty.
        std::string fieldPack = "Block_Field"; ///< --field value (name or path).
        std::string workingDirectory;     ///< Empty = inherit.
        bool lockstep = true;             ///< Requires robotExe (client must ack).
        Headless::EnvironmentOptions env; ///< Environment selection (all workers).
        uint64_t seedBase = 2352;         ///< Worker i seed = seedBase + i.
        ThreadingStrategy threadingStrategy = ThreadingStrategy::Auto;
        int joltThreads = 0;              ///< Used when threadingStrategy == Fixed (0 = unset, 1..64).
        AffinityMode affinityMode = AffinityMode::Auto;
        bool belowNormalPriority = false; ///< Launch workers at BELOW_NORMAL priority on Windows.
        // Optional per-worker sweep variable (never required):
        // env var name + values; worker i gets values[i % size].
        std::string sweepEnvVar;
        // Optional NT delivery of the same sweep value: topic the
        // coordinator publishes (string) to each worker's NT4
        // server (127.0.0.1:nt4Port) before robot code spawns,
        // retained/republished for the whole run. Numeric values
        // also publish as double at <topic>Numeric. Either or
        // both delivery paths may be set; both empty = sweep off.
        std::string sweepNtTopic;
        std::vector<std::string> sweepValues;
        bool watchEnabled = false;
        int watchIndex = 0;
        double watchRenderFps = 30.0;     ///< Independent of sim speed.
    };

    struct WorkerAllocation
    {
        int index = 0;
        std::string shmName;              ///< Local\BananaSimSharedStateV4_fleet_<i>
        int wsPort = 0;                   ///< 3400+i
        int nt4Port = 0;                  ///< 5900+i
        int limelightPortBase = 0;        ///< 6800 + 100*i (HTTP/web/REST offsets inside)
        uint64_t seed = 0;
        std::string sweepValue;           ///< Empty when sweep unused.
    };

    enum class WorkerState { Idle, Running, Paused, Finished, Failed, Stopped };

    struct WorkerStatus
    {
        WorkerAllocation alloc;
        WorkerState state = WorkerState::Idle;
        double simTimeS = 0.0;
        double achievedSpeedX = 0.0;
        double cpuMsPerStep = 0.0;
        double ackWaitMsPerStep = 0.0;
        double posXM = 0.0, posYM = 0.0, headingDeg = 0.0;
        bool hasPose = false;
        int blueScore = 0, redScore = 0;
        bool hasResult = false;
        int exitCode = 0;          ///< Headless exit code.
        int robotExitCode = 0;     ///< Robot-code exit code.
        bool headlessExited = false;
        bool robotExited = false;
        std::string lastLine;      ///< Last headless stdout/stderr line.
        bool sweepNtConnected = false; ///< NT sweep client connected to worker NT server.
        // Live diagnosis, so a worker stuck at sim 0 says why
        // instead of just RUNNING: plain-language detail, the
        // lockstep connect state parsed from headless output,
        // wall time since Start, and a capped tail of BOTH
        // processes' output (prefixed [fleet]/[sim]/[robot]).
        // Robot-code output used to be drained and discarded,
        // which hid exactly the lines that explain a stuck
        // worker (missing DLL, extension load failure, crash).
        std::string detail;
        std::string failureReason; ///< Set when the coordinator fails the worker itself.
        bool lockstepWaiting = false;   ///< Headless printed its connect wait.
        bool lockstepConnected = false; ///< Extension client connected, clock paused.
        bool robotEnabled = false;      ///< From telemetry enabled= (DS state).
        bool hasTelemetry = false;
        double elapsedWallS = 0.0;
        std::vector<std::string> logTail;
    };

    /// Append one output line to a worker's capped log tail
    /// (prefixed "[source] ", long lines truncated) and update
    /// the lockstep connect markers from headless output. Pure.
    void AppendWorkerLogLine(WorkerStatus& status,
                             const std::string& source,
                             const std::string& line);

    /// Plain-language "what is this worker doing / stuck on"
    /// from its status. Pure; Poll refreshes WorkerStatus::detail
    /// with this every tick.
    std::string DescribeWorkerDetail(const WorkerStatus& status,
                                     bool lockstep,
                                     double lockstepConnectTimeoutS);

    const char* ToString(WorkerState s);
    const char* ToString(ThreadingStrategy s);
    const char* ToString(AffinityMode m);
    bool ParseThreadingStrategy(const std::string& s, ThreadingStrategy& out);
    bool ParseAffinityMode(const std::string& s, AffinityMode& out);
    /// Resolve per-worker --jolt-threads value from strategy/workerCount/hw (0 = omit flag / headless default).
    int ResolveJoltThreads(const FleetConfig& c, int hwConcurrency = 0);
    /// Resolve effective AffinityMode (resolving Auto from workerCount/robotsPerWorker/joltThreads/hw).
    AffinityMode ResolveAffinityMode(const FleetConfig& c, int hwConcurrency = 0);

    /// Strict validation; out-of-range is an error, never clamped.
    bool ValidateFleetConfig(const FleetConfig& c, std::string& error);

    /// Collision-free per-worker allocation (pure; unit-tested).
    std::vector<WorkerAllocation> AllocateWorkers(const FleetConfig& c);

    /// Headless argv (without exe) for one worker (pure).
    std::vector<std::string> BuildHeadlessArgs(const FleetConfig& c,
                                               const WorkerAllocation& a);

    /// How to launch the robot-code exe outside Gradle (pure
    /// string derivation from robotExe/headlessExe): working
    /// directory (robot project root when the exe is the standard
    /// WPILib build output, else the exe's folder), DLL search
    /// dirs to prepend to PATH (exe folder + the project's
    /// build/install/.../lib where wpilibc/wpiHal/ntcore/vendor
    /// DLLs live), and HALSIM_EXTENSIONS candidates. Without
    /// these the exe dies instantly with missing-DLL dialogs
    /// (wpilibc.dll, CTRE_Phoenix6_WPISim.dll, ...) because
    /// Gradle normally arranges PATH/HALSIM_EXTENSIONS itself.
    struct RobotLaunchPlan
    {
        std::string workingDirectory;
        std::string projectRoot; ///< Robot project root (standard layout only).
        std::string buildDir;    ///< <projectRoot>\build (standard layout only).
        std::string arch;        ///< e.g. windowsx86-64 (standard layout only).
        std::string config;      ///< e.g. release/debug (standard layout only).
        std::vector<std::string> dllSearchDirs;
        std::string dsSocketDll; ///< Derived halsim_ds_socket candidate (may be empty).
        std::vector<std::string> bananasimDllCandidates;
    };
    RobotLaunchPlan DeriveRobotLaunchPlan(const FleetConfig& c);

    /// Filesystem discovery of the robot code's DLL folders.
    /// The derived install/lib path is only where Gradle
    /// *usually* puts wpilibc/wpiHal/ntcore/vendor DLLs; real
    /// projects also scatter them under build/jni, build/tmp,
    /// vendor extraction dirs, etc., and the install folder may
    /// not exist at all if only the exe was built. So Start()
    /// searches the project build tree (bounded) for the known
    /// DLL names and prepends every folder that actually
    /// contains them to PATH, best match first (release/arch
    /// match, wpilibc present). logLines name every candidate
    /// dir checked and whether it exists, for the worker log:
    /// a missing-DLL exit (0xC0000135) must be diagnosable from
    /// the log alone, never a bare exit code.
    struct RobotDllDiscovery
    {
        std::vector<std::string> dirs;     ///< Existing dirs with known DLLs, ranked.
        std::vector<std::string> logLines; ///< Searched root, per-dir existence, finds.
        std::string searchRoot;            ///< Build tree searched (may be empty).
        bool foundWpilibc = false;         ///< wpilibc(d).dll in some dir above.
        std::string dsSocketDll;           ///< halsim_ds_socket(d).dll found, if any.
    };
    RobotDllDiscovery DiscoverRobotDllDirs(const FleetConfig& c);

    /// Environment for the robot-code process (pure). Includes
    /// BANANASIM_LOCKSTEP/SHM, ports, seed, optional sweep value,
    /// PATH with the launch plan's DLL dirs prepended to
    /// inheritedPath, and HALSIM_EXTENSIONS built from
    /// inheritedHalsimExtensions (halsim_gui dropped -- one Sim
    /// GUI window per worker is never wanted) plus the derived
    /// halsim_ds_socket. Start() resolves the actual
    /// halsim_bananasim.dll from the plan's candidates against
    /// the filesystem and prepends it; lockstep with robot code
    /// fails visibly at Start when no copy is found anywhere.
    /// Recorder stays off by default: nothing here enables it, and
    /// each worker's distinct NT4 port keeps streams separate.
    std::map<std::string, std::string> BuildRobotEnv(
        const FleetConfig& c, const WorkerAllocation& a,
        const std::string& inheritedPath = "",
        const std::string& inheritedHalsimExtensions = "",
        const std::vector<std::string>& discoveredDllDirs = {});

    /// Parse one [HeadlessTelemetry]/[HeadlessResult] line into
    /// status. Returns true when the line was telemetry/result.
    /// Normalized sweep NT topic (leading '/', no trailing '/'),
    /// or empty when NT sweep delivery is off. Pure.
    std::string NormalizeSweepNtTopic(const std::string& topic);

    bool ParseTelemetryLine(const std::string& line, WorkerStatus& status);

    class FleetCoordinator
    {
    public:
        FleetCoordinator();
        ~FleetCoordinator();
        FleetCoordinator(const FleetCoordinator&) = delete;
        FleetCoordinator& operator=(const FleetCoordinator&) = delete;

        /// Spawn all worker pairs. On any spawn failure, tears
        /// down everything already started and returns false.
        bool Start(const FleetConfig& config, std::string& error);
        /// Suspend headless workers (lockstep stops pulsing, robot
        /// clocks held). No-op unless running.
        void Pause();
        void Resume();
        /// Terminate every child (Job Object / process group).
        void Stop();
        /// Drain worker stdout, refresh states/exit codes.
        void Poll();

        bool IsRunning() const;   ///< Any worker still alive.
        bool IsPaused() const;
        const FleetConfig& Config() const;
        const std::vector<WorkerStatus>& Statuses() const;

    private:
        struct Impl;
        std::unique_ptr<Impl> m_impl;
    };
}
