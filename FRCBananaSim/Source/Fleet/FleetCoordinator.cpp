/**
 * @file FleetCoordinator.cpp
 * @brief Block 8C-3 worker orchestration. See header.
 */
#include "Fleet/FleetCoordinator.h"

#include <networktables/DoubleTopic.h>
#include <networktables/IntegerTopic.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/StringTopic.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <set>
#include <sstream>
#include <thread>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <tlhelp32.h>
#else
#include <fcntl.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif

namespace FRCBananaSim::Fleet
{
    const char* ToString(WorkerState s)
    {
        switch (s)
        {
        case WorkerState::Running: return "RUNNING";
        case WorkerState::Paused: return "PAUSED";
        case WorkerState::Finished: return "FINISHED";
        case WorkerState::Failed: return "FAILED";
        case WorkerState::Stopped: return "STOPPED";
        default: return "IDLE";
        }
    }

    const char* ToString(ThreadingStrategy s)
    {
        switch (s)
        {
        case ThreadingStrategy::Auto: return "auto";
        case ThreadingStrategy::CoreBudget: return "budget";
        case ThreadingStrategy::SingleThread: return "single";
        case ThreadingStrategy::Fixed: return "fixed";
        default: return "default";
        }
    }

    const char* ToString(AffinityMode m)
    {
        switch (m)
        {
        case AffinityMode::Auto: return "auto";
        case AffinityMode::PhysicalFirst: return "logical";
        case AffinityMode::CorePair: return "core-pair";
        default: return "none";
        }
    }

    bool ParseThreadingStrategy(const std::string& s, ThreadingStrategy& out)
    {
        if (s == "auto") { out = ThreadingStrategy::Auto; return true; }
        if (s == "default" || s == "headless") { out = ThreadingStrategy::HeadlessDefault; return true; }
        if (s == "budget" || s == "adaptive") { out = ThreadingStrategy::CoreBudget; return true; }
        if (s == "single" || s == "1") { out = ThreadingStrategy::SingleThread; return true; }
        if (s == "fixed") { out = ThreadingStrategy::Fixed; return true; }
        return false;
    }

    bool ParseAffinityMode(const std::string& s, AffinityMode& out)
    {
        if (s == "auto") { out = AffinityMode::Auto; return true; }
        if (s == "none" || s == "unpinned") { out = AffinityMode::Unpinned; return true; }
        if (s == "logical" || s == "physical-first") { out = AffinityMode::PhysicalFirst; return true; }
        if (s == "core-pair" || s == "pair") { out = AffinityMode::CorePair; return true; }
        return false;
    }

    int ResolveJoltThreads(const FleetConfig& c, int hwConcurrency)
    {
        if (c.threadingStrategy == ThreadingStrategy::SingleThread)
            return 1;
        if (c.threadingStrategy == ThreadingStrategy::Fixed)
            return (c.joltThreads > 0) ? std::clamp(c.joltThreads, 1, 64) : 0;
        if (c.threadingStrategy == ThreadingStrategy::HeadlessDefault)
            return 0;

        const int hw = std::max(1, hwConcurrency > 0
            ? hwConcurrency
            : static_cast<int>(std::thread::hardware_concurrency()));
        const int workers = std::max(1, c.workerCount);
        if (c.threadingStrategy == ThreadingStrategy::Auto)
        {
            const bool lockstepSingle =
                (c.env.robotsPerWorker <= 1) &&
                (c.lockstep || c.headlessExtraArgs.find("--lockstep") != std::string::npos);
            if (lockstepSingle ||
                (c.env.robotsPerWorker <= 1 &&
                 (workers > hw / 2 || c.env.balls == Headless::BallCount::None)))
            {
                return 1;
            }
        }
        const int budget = hw / workers;
        if (budget <= 1) return 1;
        const int joltCap = std::clamp(hw / 2, 2, 8);
        return std::min(budget, joltCap);
    }

    AffinityMode ResolveAffinityMode(const FleetConfig& c, int hwConcurrency)
    {
        if (c.affinityMode != AffinityMode::Auto)
            return c.affinityMode;
        const int hw = std::max(1, hwConcurrency > 0
            ? hwConcurrency
            : static_cast<int>(std::thread::hardware_concurrency()));
        // Pin single-threaded 1R workers physical-core-first when saturating all hw threads
        // (avoids cross-core migration and straggler starvation without starving MT/6R pools).
        if (c.env.robotsPerWorker <= 1 &&
            ResolveJoltThreads(c, hw) == 1 &&
            c.workerCount >= hw)
        {
            return AffinityMode::PhysicalFirst;
        }
        return AffinityMode::Unpinned;
    }

    bool ValidateFleetConfig(const FleetConfig& c, std::string& error)
    {
        if (c.workerCount < 1 || c.workerCount > kMaxWorkers)
        {
            error = "worker count must be 1..50 (got " +
                    std::to_string(c.workerCount) + ")";
            return false;
        }
        if (!std::isfinite(c.speedX) || c.speedX < Headless::kMinSpeedX ||
            c.speedX > Headless::kMaxSpeedX)
        {
            error = "speed must be within 1..20x";
            return false;
        }
        if (!std::isfinite(c.durationSimS) || c.durationSimS <= 0.0)
        {
            error = "duration must be > 0 sim seconds";
            return false;
        }
        if (c.headlessExe.empty())
        {
            error = "headless exe path is empty";
            return false;
        }
        if (c.lockstep && c.robotExe.empty())
        {
            error = "lockstep needs a robot code exe (the client that acks); "
                    "set robot exe or turn lockstep off for a synthetic run";
            return false;
        }
        if (c.watchEnabled && (c.watchIndex < 0 || c.watchIndex >= c.workerCount))
        {
            error = "watched worker index out of range";
            return false;
        }
        if (c.watchEnabled && (!std::isfinite(c.watchRenderFps) ||
                               c.watchRenderFps < 1.0 || c.watchRenderFps > 240.0))
        {
            error = "watched render FPS must be 1..240";
            return false;
        }
        if (c.threadingStrategy == ThreadingStrategy::Fixed &&
            (c.joltThreads < 1 || c.joltThreads > 64))
        {
            error = "fixed threading strategy requires joltThreads in 1..64";
            return false;
        }
        if (c.joltThreads < 0 || c.joltThreads > 64)
        {
            error = "joltThreads must be 0..64";
            return false;
        }
        if ((!c.sweepEnvVar.empty() || !c.sweepNtTopic.empty()) &&
            c.sweepValues.empty())
        {
            error = "sweep variable/topic set but no sweep values given";
            return false;
        }
        if (!c.sweepNtTopic.empty() &&
            NormalizeSweepNtTopic(c.sweepNtTopic).size() < 2)
        {
            error = "sweep NT topic must name a topic, e.g. /BananaSim/Fleet/SweepValue";
            return false;
        }
        // Environment validation, with per-worker fields overridden
        // at launch; validate a copy carrying fleet speed/duration.
        Headless::EnvironmentOptions env = c.env;
        env.speedX = c.speedX;
        env.exitAfterSimS = c.durationSimS;
        if (!Headless::ValidateEnvironmentOptions(env, error))
            return false;
        // Port headroom: highest allocated port must fit.
        const int hi = 6800 + 100 * (c.workerCount - 1) + 7;
        if (hi > 65535)
        {
            error = "worker count overflows Limelight port allocation";
            return false;
        }
        return true;
    }

    std::string NormalizeSweepNtTopic(const std::string& topic)
    {
        std::string t = topic;
        const size_t b = t.find_first_not_of(" \t");
        if (b == std::string::npos) return {};
        const size_t e = t.find_last_not_of(" \t");
        t = t.substr(b, e - b + 1);
        if (t.empty() || t.front() != '/') t = "/" + t;
        while (t.size() > 1 && t.back() == '/') t.pop_back();
        return t;
    }

    std::vector<WorkerAllocation> AllocateWorkers(const FleetConfig& c)
    {
        std::vector<WorkerAllocation> out;
        out.reserve(static_cast<size_t>(std::max(0, c.workerCount)));
        for (int i = 0; i < c.workerCount; ++i)
        {
            WorkerAllocation a;
            a.index = i;
            a.shmName = "Local\\BananaSimSharedStateV4_fleet_" + std::to_string(i);
            a.wsPort = 3400 + i;
            a.nt4Port = 5900 + i;
            a.limelightPortBase = 6800 + 100 * i; // clear of NT4 5900+i
            a.seed = c.seedBase + static_cast<uint64_t>(i);
            if ((!c.sweepEnvVar.empty() || !c.sweepNtTopic.empty()) &&
                !c.sweepValues.empty())
                a.sweepValue = c.sweepValues[static_cast<size_t>(i) % c.sweepValues.size()];
            out.push_back(std::move(a));
        }
        return out;
    }

    namespace
    {
        std::string Num(double v)
        {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "%.6g", v);
            return buf;
        }
    }

    std::vector<std::string> BuildHeadlessArgs(const FleetConfig& c,
                                               const WorkerAllocation& a)
    {
        const Headless::EnvironmentOptions& e = c.env;
        std::vector<std::string> args;
        auto add = [&](const std::string& flag, const std::string& value) {
            args.push_back(flag);
            args.push_back(value);
        };
        if (c.lockstep) args.push_back("--lockstep");
        add("--scenario", "halsim");
        add("--speed", Num(c.speedX));
        add("--exit-after-sim-s", Num(c.durationSimS));
        add("--shm-name", a.shmName);
        add("--ws-port", std::to_string(a.wsPort));
        add("--nt4-port", std::to_string(a.nt4Port));
        add("--field", c.fieldPack.empty() ? "none" : c.fieldPack);
        add("--field-extent", Headless::ToString(e.fieldExtent));
        add("--balls", Headless::ToString(e.balls));
        add("--limelight", Headless::ToString(e.limelight));
        add("--robots-per-worker", std::to_string(e.robotsPerWorker));
        add("--mechanisms", e.mechanisms ? "on" : "off");
        add("--phase", Headless::ToString(e.phase));
        if (e.poseJitterPosM > 0.0 || e.poseJitterHeadingDeg > 0.0)
            add("--pose-jitter", Num(e.poseJitterPosM) + "," + Num(e.poseJitterHeadingDeg));
        add("--seed", std::to_string(a.seed));
        add("--battery", Headless::ToString(e.battery));
        add("--sensor-noise", e.sensorNoise ? "on" : "off");
        add("--sensor-noise-scale", std::to_string(e.sensorNoiseScale));
        if (e.hasPose)
            add("--pose", Num(e.poseXM) + "," + Num(e.poseYM) + "," + Num(e.poseHeadingDeg));
        add("--lockstep-ack-timeout-ms", std::to_string(e.lockstepAckTimeoutMs));
        add("--lockstep-connect-timeout-s", Num(e.lockstepConnectTimeoutS));
        const int joltThreads = ResolveJoltThreads(c);
        if (joltThreads > 0)
            add("--jolt-threads", std::to_string(joltThreads));
        if (!c.robotFolder.empty())
            add("--robot", c.robotFolder);
        return args;
    }

    namespace
    {
        // Split a Windows path on either separator, keeping a
        // leading drive/root as the first component.
        std::vector<std::string> PathParts(const std::string& path)
        {
            std::vector<std::string> parts;
            std::string cur;
            for (char ch : path)
            {
                if (ch == '\\' || ch == '/')
                {
                    if (!cur.empty()) { parts.push_back(cur); cur.clear(); }
                }
                else cur += ch;
            }
            if (!cur.empty()) parts.push_back(cur);
            return parts;
        }
        std::string JoinParts(const std::vector<std::string>& parts, size_t count)
        {
            std::string out;
            for (size_t i = 0; i < count && i < parts.size(); ++i)
            {
                if (!out.empty()) out += '\\';
                out += parts[i];
            }
            return out;
        }
        std::string Lower(std::string s)
        {
            for (char& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            return s;
        }
        bool EndsWithCI(const std::string& s, const std::string& suffix)
        {
            return s.size() >= suffix.size() &&
                   Lower(s.substr(s.size() - suffix.size())) == Lower(suffix);
        }
        std::string DirOf(const std::string& path)
        {
            const auto parts = PathParts(path);
            if (parts.size() < 2) return {};
            std::string dir = JoinParts(parts, parts.size() - 1);
            // PathParts drops a leading '/' (POSIX absolute path);
            // Windows drive paths keep "C:" as first component.
            if (!path.empty() && path.front() == '/') dir = "/" + dir;
            return dir;
        }
        void AddUnique(std::vector<std::string>& v, const std::string& s)
        {
            if (s.empty()) return;
            for (const auto& e : v) if (Lower(e) == Lower(s)) return;
            v.push_back(s);
        }
        std::vector<std::string> SplitSemi(const std::string& s)
        {
            std::vector<std::string> out;
            std::string cur;
            for (char ch : s)
            {
                if (ch == ';') { if (!cur.empty()) out.push_back(cur); cur.clear(); }
                else cur += ch;
            }
            if (!cur.empty()) out.push_back(cur);
            return out;
        }
        std::string JoinSemi(const std::vector<std::string>& v)
        {
            std::string out;
            for (const auto& e : v)
            {
                if (e.empty()) continue;
                if (!out.empty()) out += ';';
                out += e;
            }
            return out;
        }
    }

    RobotLaunchPlan DeriveRobotLaunchPlan(const FleetConfig& c)
    {
        RobotLaunchPlan plan;
        if (c.robotExe.empty()) return plan;
        const auto parts = PathParts(c.robotExe);
        const std::string exeDir = DirOf(c.robotExe);
        plan.workingDirectory = exeDir;
        AddUnique(plan.dllSearchDirs, exeDir);

        // Standard WPILib desktop output:
        // <root>\build\exe\frcUserProgram\windowsx86-64\<cfg>\frcUserProgram.exe
        // Its DLLs (wpilibc, wpiHal, ntcore, vendor) are installed
        // under <root>\build\install\frcUserProgram\windowsx86-64\<cfg>\lib
        // -- exactly where Gradle puts them on PATH for sim.
        const size_t n = parts.size();
        if (n >= 6 && Lower(parts[n - 6]) == "build" &&
            Lower(parts[n - 5]) == "exe" &&
            Lower(parts[n - 4]) == "frcuserprogram")
        {
            std::string root = JoinParts(parts, n - 6);
            if (!c.robotExe.empty() && c.robotExe.front() == '/')
                root = "/" + root;
            const std::string arch = parts[n - 3];
            const std::string cfg = parts[n - 2];
            plan.workingDirectory = root;
            plan.projectRoot = root;
            plan.buildDir = root + "\\build";
            plan.arch = arch;
            plan.config = cfg;
            const std::string installBase = root + "\\build\\install\\frcUserProgram\\" + arch + "\\" + cfg;
            AddUnique(plan.dllSearchDirs, installBase + "\\lib");
            AddUnique(plan.dllSearchDirs, installBase + "\\bin");
            AddUnique(plan.dllSearchDirs, root + "\\build\\jni\\" + cfg);
            const bool debug = Lower(cfg) == "debug";
            plan.dsSocketDll = installBase + "\\lib\\halsim_ds_socket" +
                               (debug ? "d.dll" : ".dll");
        }

        // halsim_bananasim.dll candidates, most specific first:
        // beside the headless exe / in the usual build outputs,
        // the stable copy locations build_dll.bat and the guides
        // use, and the robot project's own install lib.
        const std::string headlessDir = DirOf(c.headlessExe);
        if (!headlessDir.empty())
        {
            AddUnique(plan.bananasimDllCandidates, headlessDir + "\\halsim_bananasim.dll");
            AddUnique(plan.bananasimDllCandidates, headlessDir + "\\Release\\halsim_bananasim.dll");
            const std::string parent = DirOf(headlessDir);
            if (!parent.empty())
            {
                AddUnique(plan.bananasimDllCandidates, parent + "\\build\\Release\\halsim_bananasim.dll");
                AddUnique(plan.bananasimDllCandidates, parent + "\\build_rel\\halsim_bananasim.dll");
                AddUnique(plan.bananasimDllCandidates, parent + "\\Release\\halsim_bananasim.dll");
            }
        }
        AddUnique(plan.bananasimDllCandidates, "C:\\Rototics\\FRC\\Libs\\halsim_bananasim.dll");
        AddUnique(plan.bananasimDllCandidates, "C:\\FRC\\Libs\\halsim_bananasim.dll");
        for (const auto& dir : plan.dllSearchDirs)
            AddUnique(plan.bananasimDllCandidates, dir + "\\halsim_bananasim.dll");
        return plan;
    }

    namespace
    {
        // Filesystem form of a derived Windows-style path (the
        // derivation joins with '\\' on every platform so tests
        // can assert exact strings; only Windows accepts that).
        std::string FsPath(std::string p)
        {
#if !defined(_WIN32)
            for (auto& ch : p) if (ch == '\\') ch = '/';
#endif
            return p;
        }
        bool IsKnownRobotDll(const std::string& lowerName)
        {
            static const char* const kNames[] = {
                "wpilibc.dll", "wpilibcd.dll", "wpihal.dll", "wpihald.dll",
                "ntcore.dll", "ntcored.dll", "wpiutil.dll", "wpiutild.dll",
                "wpinet.dll", "wpinetd.dll", "wpimath.dll", "wpimathd.dll",
                "cscore.dll", "cscored.dll", "cameraserver.dll",
                "cameraserverd.dll", "apriltag.dll", "apriltagd.dll",
                "ctre_phoenix6_wpisim.dll", "ctre_phoenix6_wpisimd.dll",
                "ctre_phoenix6.dll", "ctre_phoenix6d.dll",
                "revlib.dll", "revlibd.dll", "halsim_ds_socket.dll",
                "halsim_ds_socketd.dll", "halsim_bananasim.dll",
            };
            for (const char* n : kNames) if (lowerName == n) return true;
            return false;
        }
    }

    RobotDllDiscovery DiscoverRobotDllDirs(const FleetConfig& c)
    {
        RobotDllDiscovery out;
        if (c.robotExe.empty()) return out;
        const RobotLaunchPlan plan = DeriveRobotLaunchPlan(c);
        std::error_code ec;

        // Derived candidates first in the log, existence named:
        // this is the line that tells the user whether the
        // assumed install/lib folder is even there.
        for (const auto& dir : plan.dllSearchDirs)
        {
            const bool exists = std::filesystem::is_directory(FsPath(dir), ec);
            out.logLines.push_back("dll candidate " + dir +
                                   (exists ? " [exists]" : " [MISSING]"));
        }

        // Fast-path: check derived/exe directories directly first (1 level deep).
        // Only fall back to a bounded recursive build-tree scan if wpilibc.dll
        // or a ds_socket extension is still unresolved.
        struct FoundDir { std::string dir; std::vector<std::string> dlls; int score = 0; };
        std::map<std::string, FoundDir> found; // lower dir -> entry
        const std::string wantCfg = Lower(plan.config);
        const std::string wantArch = Lower(plan.arch);
        size_t scanned = 0;
        auto recordDllFile = [&](const std::filesystem::path& p) {
            const std::string name = Lower(p.filename().string());
            if (!IsKnownRobotDll(name)) return;
            const std::string dir = p.parent_path().string();
            auto& fd = found[Lower(dir)];
            if (fd.dir.empty()) fd.dir = dir;
            AddUnique(fd.dlls, name);
            if (name == "wpilibc.dll" || name == "wpilibcd.dll")
                out.foundWpilibc = true;
            if ((name == "halsim_ds_socket.dll" ||
                 name == "halsim_ds_socketd.dll") &&
                out.dsSocketDll.empty())
                out.dsSocketDll = p.string();
        };

        std::vector<std::string> fastDirs;
        if (!plan.buildDir.empty() && !plan.arch.empty() && !plan.config.empty())
        {
            const std::string installBase =
                plan.buildDir + "\\install\\frcUserProgram\\" + plan.arch + "\\" + plan.config;
            AddUnique(fastDirs, installBase + "\\lib");
            AddUnique(fastDirs, installBase + "\\bin");
        }
        const std::string exeDir = DirOf(c.robotExe);
        if (!exeDir.empty()) AddUnique(fastDirs, exeDir);
        bool fastHasWpilibc = false;
        std::string fastDsSocket;
        for (const auto& dir : fastDirs)
        {
            const std::string fsDir = FsPath(dir);
            if (!std::filesystem::is_directory(fsDir, ec)) continue;
            std::filesystem::directory_iterator it(
                fsDir, std::filesystem::directory_options::skip_permission_denied, ec);
            for (const auto& entry : it)
            {
                if (ec) break;
                ++scanned;
                std::error_code fec;
                if (!entry.is_regular_file(fec)) continue;
                recordDllFile(entry.path());
                const std::string name = Lower(entry.path().filename().string());
                if (name == "wpilibc.dll" || name == "wpilibcd.dll")
                    fastHasWpilibc = true;
                if ((name == "halsim_ds_socket.dll" ||
                     name == "halsim_ds_socketd.dll") &&
                    fastDsSocket.empty())
                    fastDsSocket = entry.path().string();
            }
        }

        const bool derivedDsExists =
            !plan.dsSocketDll.empty() &&
            std::filesystem::is_regular_file(FsPath(plan.dsSocketDll), ec);
        // Only skip the build-tree scan when the self-contained install/lib or
        // exe dir already bundles both wpilibc and ds_socket (not jni-only fallback
        // where vendor DLLs still live in tmp/vendor).
        const bool fastPathComplete =
            fastHasWpilibc && (!fastDsSocket.empty() || derivedDsExists);

        // Search roots: the project build tree (standard layout),
        // else the nearest ancestor folder named "build", else
        // the exe's own folder.
        std::vector<std::string> roots;
        if (!plan.buildDir.empty()) AddUnique(roots, plan.buildDir);
        else
        {
            const auto parts = PathParts(c.robotExe);
            for (size_t i = parts.size(); i-- > 0;)
                if (Lower(parts[i]) == "build")
                {
                    std::string root = JoinParts(parts, i + 1);
                    if (!c.robotExe.empty() && c.robotExe.front() == '/')
                        root = "/" + root;
                    AddUnique(roots, root);
                    break;
                }
            if (roots.empty()) AddUnique(roots, exeDir);
        }
        out.searchRoot = roots.empty() ? std::string() : roots.front();

        if (!fastPathComplete)
        {
            for (const auto& root : roots)
            {
                const std::string fsRoot = FsPath(root);
                if (!std::filesystem::is_directory(fsRoot, ec))
                {
                    out.logLines.push_back("dll search root " + root + " [MISSING]");
                    continue;
                }
                out.logLines.push_back("dll search root " + root + " [exists]");
                std::filesystem::recursive_directory_iterator it(
                    fsRoot, std::filesystem::directory_options::skip_permission_denied, ec);
                const std::filesystem::recursive_directory_iterator end;
                for (; !ec && it != end; it.increment(ec))
                {
                    if (++scanned > 60000) break; // bounded: build trees can be huge
                    if (it.depth() > 10) { it.disable_recursion_pending(); continue; }
                    std::error_code fec;
                    if (!it->is_regular_file(fec))
                    {
                        const std::string dname = Lower(it->path().filename().string());
                        if (dname == "cmakefiles" || dname == ".git" || dname == ".vs" ||
                            dname == "obj" || dname == "linuxathena" || dname == "roborio" ||
                            EndsWithCI(dname, ".dir") ||
                            (wantCfg == "release" && dname == "debug") ||
                            (wantCfg == "debug" && dname == "release"))
                        {
                            it.disable_recursion_pending();
                        }
                        continue;
                    }
                    recordDllFile(it->path());
                }
            }
        }

        std::vector<FoundDir> ranked;
        for (auto& [key, fd] : found)
        {
            const std::string lowerDir = Lower(fd.dir);
            int score = static_cast<int>(fd.dlls.size()) * 10;
            for (const auto& d : fd.dlls)
                if (d == "wpilibc.dll" || d == "wpilibcd.dll") score += 100;
            if (!wantCfg.empty() && lowerDir.find(wantCfg) != std::string::npos)
                score += 40;
            if (!wantArch.empty() && lowerDir.find(wantArch) != std::string::npos)
                score += 20;
            if (lowerDir.find("install") != std::string::npos) score += 15;
            if (lowerDir.find("jni") != std::string::npos) score += 10;
            // Wrong-config / roboRIO folders must not shadow the
            // desktop release DLLs the exe actually links.
            if (wantCfg == "release" && lowerDir.find("debug") != std::string::npos)
                score -= 60;
            if (wantCfg == "debug" && lowerDir.find("release") != std::string::npos)
                score -= 60;
            if (lowerDir.find("linuxathena") != std::string::npos ||
                lowerDir.find("roborio") != std::string::npos)
                score -= 100;
            fd.score = score;
            ranked.push_back(std::move(fd));
        }
        std::sort(ranked.begin(), ranked.end(),
                  [](const FoundDir& a, const FoundDir& b) {
                      if (a.score != b.score) return a.score > b.score;
                      return a.dir < b.dir;
                  });
        for (const auto& fd : ranked)
        {
            std::string dllList;
            for (const auto& d : fd.dlls)
            {
                if (!dllList.empty()) dllList += ",";
                dllList += d;
            }
            out.logLines.push_back("dll dir [exists] " + fd.dir +
                                   " contains " + dllList);
            if (out.dirs.size() < 12) out.dirs.push_back(fd.dir);
        }
        out.logLines.push_back(
            std::string("dll search scanned ") + std::to_string(scanned) +
            " entries; wpilibc.dll " +
            (out.foundWpilibc ? "found" : "NOT FOUND in build tree"));
        return out;
    }

    std::map<std::string, std::string> BuildRobotEnv(
        const FleetConfig& c, const WorkerAllocation& a,
        const std::string& inheritedPath,
        const std::string& inheritedHalsimExtensions,
        const std::vector<std::string>& discoveredDllDirs)
    {
        std::map<std::string, std::string> env;
        env["BANANASIM_LOCKSTEP"] = c.lockstep ? "1" : "0";
        env["BANANASIM_SHM_NAME"] = a.shmName;
        env["HALSIMWS_PORT"] = std::to_string(a.wsPort);
        env["NT4_PORT"] = std::to_string(a.nt4Port);
        env["BANANASIM_FLEET_WORKER"] = std::to_string(a.index);
        env["BANANASIM_FLEET_SEED"] = std::to_string(a.seed);
        if (c.env.limelight != Headless::LimelightMode::None)
        {
            env["BANANASIM_LIMELIGHT_HTTP_PORT"] = std::to_string(a.limelightPortBase);
            env["BANANASIM_LIMELIGHT_WEB_PORT"] = std::to_string(a.limelightPortBase + 1);
            env["BANANASIM_LIMELIGHT_REST_PORT"] = std::to_string(a.limelightPortBase + 7);
        }
        if (!c.sweepEnvVar.empty())
            env[c.sweepEnvVar] = a.sweepValue;
        // Launching outside Gradle: PATH must find the WPILib /
        // vendor DLLs, and HALSIM_EXTENSIONS must name the DS
        // socket extension (Start prepends the resolved
        // halsim_bananasim.dll). halsim_gui is always dropped.
        const RobotLaunchPlan plan = DeriveRobotLaunchPlan(c);
        if (!plan.dllSearchDirs.empty() || !discoveredDllDirs.empty())
        {
            // Discovered (actually contain the DLLs) first, then
            // derived candidates, then inherited PATH.
            std::vector<std::string> path;
            for (const auto& e : discoveredDllDirs) AddUnique(path, e);
            for (const auto& e : plan.dllSearchDirs) AddUnique(path, e);
            for (const auto& e : SplitSemi(inheritedPath)) AddUnique(path, e);
            env["PATH"] = JoinSemi(path);
        }
        std::vector<std::string> extensions;
        for (const auto& e : SplitSemi(inheritedHalsimExtensions))
            if (!EndsWithCI(e, "halsim_gui.dll") &&
                !EndsWithCI(e, "halsim_guid.dll"))
                AddUnique(extensions, e);
        AddUnique(extensions, plan.dsSocketDll);
        if (!extensions.empty())
            env["HALSIM_EXTENSIONS"] = JoinSemi(extensions);
        return env;
    }

    namespace
    {
        bool ExtractDouble(const std::string& line, const char* key, double& out)
        {
            const std::string needle = std::string(key) + "=";
            const size_t pos = line.find(needle);
            if (pos == std::string::npos) return false;
            const char* begin = line.c_str() + pos + needle.size();
            char* end = nullptr;
            const double v = std::strtod(begin, &end);
            if (end == begin) return false;
            out = v;
            return true;
        }
        bool ExtractInt(const std::string& line, const char* key, int& out)
        {
            double v = 0.0;
            if (!ExtractDouble(line, key, v)) return false;
            out = static_cast<int>(v);
            return true;
        }
    }

    bool ParseTelemetryLine(const std::string& line, WorkerStatus& st)
    {
        const bool isTelemetry = line.find("[HeadlessTelemetry]") != std::string::npos;
        const bool isResult = line.find("[HeadlessResult]") != std::string::npos;
        if (!isTelemetry && !isResult) return false;
        ExtractDouble(line, "simTimeS", st.simTimeS);
        ExtractDouble(line, "achievedSpeedX", st.achievedSpeedX);
        ExtractDouble(line, "cpuMsPerStep", st.cpuMsPerStep);
        ExtractDouble(line, "ackWaitMsPerStep", st.ackWaitMsPerStep);
        if (isTelemetry)
        {
            st.hasTelemetry = true;
            int enabled = 0;
            if (ExtractInt(line, "enabled", enabled))
                st.robotEnabled = enabled != 0;
            const size_t pos = line.find("pos=(");
            if (pos != std::string::npos)
            {
                double x = 0.0, y = 0.0;
                if (std::sscanf(line.c_str() + pos, "pos=(%lf,%lf)", &x, &y) == 2)
                {
                    st.posXM = x; st.posYM = y; st.hasPose = true;
                }
            }
        }
        if (isResult)
        {
            st.hasResult = true;
            ExtractInt(line, "blueScore", st.blueScore);
            ExtractInt(line, "redScore", st.redScore);
            const size_t pos = line.find("finalPose=(");
            if (pos != std::string::npos)
            {
                double x = 0.0, y = 0.0, h = 0.0;
                if (std::sscanf(line.c_str() + pos, "finalPose=(%lf,%lf,%lfdeg)",
                                &x, &y, &h) == 3)
                {
                    st.posXM = x; st.posYM = y; st.headingDeg = h; st.hasPose = true;
                }
            }
        }
        return true;
    }

    void AppendWorkerLogLine(WorkerStatus& st, const std::string& source,
                             const std::string& line)
    {
        if (line.empty()) return;
        // Lockstep connect markers come from the headless worker.
        if (line.find("[Lockstep] waiting") != std::string::npos)
            st.lockstepWaiting = true;
        if (line.find("[Lockstep] client(s) connected") != std::string::npos)
        {
            st.lockstepConnected = true;
            st.lockstepWaiting = false;
        }
        constexpr size_t kMaxLogLines = 80;
        constexpr size_t kMaxLogLineChars = 500;
        std::string entry = "[" + source + "] " + line;
        if (entry.size() > kMaxLogLineChars)
            entry = entry.substr(0, kMaxLogLineChars) + "...";
        st.logTail.push_back(std::move(entry));
        if (st.logTail.size() > kMaxLogLines)
            st.logTail.erase(st.logTail.begin(),
                             st.logTail.begin() +
                                 static_cast<std::ptrdiff_t>(
                                     st.logTail.size() - kMaxLogLines));
    }

    std::string DescribeWorkerDetail(const WorkerStatus& st, bool lockstep,
                                     double lockstepConnectTimeoutS)
    {
        auto secs = [](double v) {
            return std::to_string(static_cast<int>(v + 0.5)) + "s";
        };
        if (!st.failureReason.empty()) return st.failureReason;
        if (st.state == WorkerState::Finished)
            return "finished: result received";
        if (st.state == WorkerState::Stopped)
            return "stopped";
        if (st.robotExited && !st.hasResult)
            return "robot code exited (code " +
                   std::to_string(st.robotExitCode) + ")" +
                   (lockstep && !st.lockstepConnected
                        ? " before connecting to lockstep"
                        : " before finishing") +
                   " - see [robot] lines in the worker log below";
        if (st.headlessExited && !st.hasResult)
            return "headless sim exited (code " +
                   std::to_string(st.exitCode) +
                   ") without a result - see [sim] lines in the worker log below";
        if (st.state == WorkerState::Paused)
            return "paused (headless suspended, robot clock held)";
        if (lockstep && !st.lockstepConnected)
        {
            if (st.lockstepWaiting)
                return "waiting for lockstep client (" +
                       secs(st.elapsedWallS) + " of " +
                       secs(lockstepConnectTimeoutS) +
                       " connect timeout): robot code has not connected "
                       "yet - check [robot] log lines and "
                       "halsim_bananasim.dll";
            return "starting (" + secs(st.elapsedWallS) +
                   "): headless loading, lockstep client not connected yet";
        }
        if (lockstep && st.lockstepConnected && !st.hasTelemetry)
            return "lockstep connected, first telemetry not received yet";
        if (st.hasTelemetry)
            return std::string("running (robot ") +
                   (st.robotEnabled
                        ? "enabled"
                        : "disabled - DS enable controls motion, "
                          "not sim advance") +
                   ")";
        return "running";
    }

    // ---- process layer -------------------------------------------------
    namespace
    {
        struct ChildProcess
        {
            bool started = false;
            bool exited = false;
            int exitCode = 0;
            std::string partialLine;
#if defined(_WIN32)
            HANDLE process = nullptr;
            HANDLE stdoutRead = nullptr;
#else
            pid_t pid = -1;
            int stdoutFd = -1;
#endif
        };

        std::string QuoteArg(const std::string& a)
        {
            if (a.find_first_of(" \t\"") == std::string::npos && !a.empty())
                return a;
            std::string out = "\"";
            for (char ch : a)
            {
                if (ch == '"') out += '\\';
                out += ch;
            }
            out += '"';
            return out;
        }

        std::vector<std::string> SplitArgs(const std::string& s)
        {
            std::vector<std::string> out;
            std::string cur;
            bool inQuote = false;
            for (char ch : s)
            {
                if (ch == '"') { inQuote = !inQuote; continue; }
                if (!inQuote && (ch == ' ' || ch == '\t'))
                {
                    if (!cur.empty()) { out.push_back(cur); cur.clear(); }
                    continue;
                }
                cur += ch;
            }
            if (!cur.empty()) out.push_back(cur);
            return out;
        }
    }

    struct FleetCoordinator::Impl
    {
        FleetConfig config;
        std::vector<WorkerStatus> statuses;
        std::vector<ChildProcess> headless;
        std::vector<ChildProcess> robot;
        // One NT4 client per worker when NT sweep delivery is on.
        // Created and set BEFORE robot code spawns: ntcore queues
        // the retained value and sends it the moment the worker's
        // NT server appears, i.e. before enable; Poll republishes.
        struct NtSweepClient
        {
            nt::NetworkTableInstance inst;
            nt::StringPublisher valuePub;
            nt::DoublePublisher numericPub;
            nt::IntegerPublisher indexPub;
            nt::IntegerPublisher seedPub;
            std::string value;
            bool hasNumeric = false;
            double numeric = 0.0;
            int64_t index = 0;
            int64_t seed = 0;
            void Publish()
            {
                if (!inst) return;
                valuePub.Set(value);
                if (hasNumeric) numericPub.Set(numeric);
                indexPub.Set(index);
                seedPub.Set(seed);
            }
            void Close()
            {
                if (!inst) return;
                inst.StopClient();
                nt::NetworkTableInstance::Destroy(inst);
                inst = nt::NetworkTableInstance{};
            }
        };
        std::vector<NtSweepClient> ntSweep;

        void StartNtSweep(const FleetConfig& c,
                          const std::vector<WorkerAllocation>& allocs)
        {
            ntSweep.clear();
            const std::string topic = NormalizeSweepNtTopic(c.sweepNtTopic);
            if (topic.empty()) return;
            ntSweep.resize(allocs.size());
            for (size_t i = 0; i < allocs.size(); ++i)
            {
                auto& cl = ntSweep[i];
                cl.inst = nt::NetworkTableInstance::Create();
                cl.inst.StartClient4("BananaSimFleet");
                cl.inst.SetServer("127.0.0.1",
                                  static_cast<unsigned int>(allocs[i].nt4Port));
                nt::PubSubOptions opts;
                opts.periodic = 0.02;
                opts.keepDuplicates = true;
                cl.valuePub = cl.inst.GetStringTopic(topic).Publish(opts);
                cl.numericPub = cl.inst.GetDoubleTopic(topic + "Numeric").Publish(opts);
                cl.indexPub = cl.inst.GetIntegerTopic("/BananaSim/Fleet/WorkerIndex").Publish(opts);
                cl.seedPub = cl.inst.GetIntegerTopic("/BananaSim/Fleet/Seed").Publish(opts);
                cl.value = allocs[i].sweepValue;
                char* end = nullptr;
                cl.numeric = std::strtod(cl.value.c_str(), &end);
                cl.hasNumeric = end != cl.value.c_str() && end && *end == '\0';
                cl.index = allocs[i].index;
                cl.seed = static_cast<int64_t>(allocs[i].seed);
                cl.Publish();
            }
        }
        void CloseNtSweep()
        {
            for (auto& cl : ntSweep) cl.Close();
            ntSweep.clear();
        }
        bool paused = false;
        bool stopped = false;
        std::chrono::steady_clock::time_point startedAt{};
#if defined(_WIN32)
        HANDLE job = nullptr;
        // Cached lower(name) -> {origName, value} populated once per Start().
        std::map<std::string, std::pair<std::string, std::string>> cachedBaseEnv;
        void RefreshBaseEnvCache()
        {
            cachedBaseEnv.clear();
            if (LPCH block = GetEnvironmentStringsA())
            {
                for (const char* p = block; *p; p += std::strlen(p) + 1)
                {
                    const std::string entry = p;
                    const size_t eq = entry.find('=');
                    if (eq != std::string::npos && eq > 0)
                    {
                        const std::string key = entry.substr(0, eq);
                        cachedBaseEnv[Lower(key)] = { key, entry.substr(eq + 1) };
                    }
                }
                FreeEnvironmentStringsA(block);
            }
        }
#endif

        static uint64_t ComputeWorkerAffinityMask(AffinityMode mode, int workerIdx)
        {
#if defined(_WIN32)
            if (mode == AffinityMode::Unpinned || workerIdx < 0) return 0;
            DWORD_PTR procMask = 0, sysMask = 0;
            if (!GetProcessAffinityMask(GetCurrentProcess(), &procMask, &sysMask) || procMask == 0)
                return 0;
            std::vector<int> evenCpus, oddCpus, allCpus;
            for (int bit = 0; bit < static_cast<int>(sizeof(DWORD_PTR) * 8); ++bit)
            {
                if ((procMask & (DWORD_PTR(1) << bit)) != 0)
                {
                    allCpus.push_back(bit);
                    if ((bit & 1) == 0) evenCpus.push_back(bit);
                    else oddCpus.push_back(bit);
                }
            }
            if (allCpus.empty()) return 0;
            if (mode == AffinityMode::PhysicalFirst)
            {
                std::vector<int> ordered = evenCpus;
                ordered.insert(ordered.end(), oddCpus.begin(), oddCpus.end());
                const int cpu = ordered[static_cast<size_t>(workerIdx) % ordered.size()];
                return static_cast<uint64_t>(DWORD_PTR(1) << cpu);
            }
            if (mode == AffinityMode::CorePair)
            {
                if (evenCpus.empty())
                    return static_cast<uint64_t>(DWORD_PTR(1) << allCpus[static_cast<size_t>(workerIdx) % allCpus.size()]);
                const int evenBit = evenCpus[static_cast<size_t>(workerIdx) % evenCpus.size()];
                DWORD_PTR mask = (DWORD_PTR(1) << evenBit);
                if (evenBit + 1 < static_cast<int>(sizeof(DWORD_PTR) * 8) &&
                    (procMask & (DWORD_PTR(1) << (evenBit + 1))) != 0)
                {
                    mask |= (DWORD_PTR(1) << (evenBit + 1));
                }
                return static_cast<uint64_t>(mask);
            }
#else
            (void)mode;
            (void)workerIdx;
#endif
            return 0;
        }

        bool Spawn(const std::string& exe, const std::vector<std::string>& args,
                   const std::map<std::string, std::string>& extraEnv,
                   ChildProcess& child, std::string& error,
                   const std::string& cwdOverride = "",
                   uint64_t affinityMask = 0,
                   bool belowNormalPriority = false)
        {
#if defined(_WIN32)
            SECURITY_ATTRIBUTES sa{};
            sa.nLength = sizeof(sa);
            sa.bInheritHandle = TRUE;
            HANDLE readPipe = nullptr, writePipe = nullptr;
            if (!CreatePipe(&readPipe, &writePipe, &sa, 0))
            {
                error = "CreatePipe failed for " + exe;
                return false;
            }
            SetHandleInformation(readPipe, HANDLE_FLAG_INHERIT, 0);

            if (cachedBaseEnv.empty()) RefreshBaseEnvCache();
            auto merged = cachedBaseEnv;
            for (const auto& [k, v] : extraEnv)
            {
                merged[Lower(k)] = { k, v };
            }
            std::string envBlock;
            envBlock.reserve(8192);
            for (const auto& [lk, kv] : merged)
            {
                envBlock += kv.first;
                envBlock.push_back('=');
                envBlock += kv.second;
                envBlock.push_back('\0');
            }
            envBlock.push_back('\0');

            std::string cmd = QuoteArg(exe);
            for (const auto& a : args) cmd += " " + QuoteArg(a);
            std::vector<char> cmdBuf(cmd.begin(), cmd.end());
            cmdBuf.push_back('\0');

            STARTUPINFOA si{};
            si.cb = sizeof(si);
            si.dwFlags = STARTF_USESTDHANDLES;
            si.hStdOutput = writePipe;
            si.hStdError = writePipe;
            si.hStdInput = GetStdHandle(STD_INPUT_HANDLE);
            PROCESS_INFORMATION pi{};
            const std::string cwdStr = !cwdOverride.empty() ? cwdOverride
                                       : config.workingDirectory;
            const char* cwd = cwdStr.empty() ? nullptr : cwdStr.c_str();
            DWORD flags = CREATE_NO_WINDOW;
            if (belowNormalPriority) flags |= BELOW_NORMAL_PRIORITY_CLASS;
            const BOOL ok = CreateProcessA(
                nullptr, cmdBuf.data(), nullptr, nullptr, TRUE,
                flags, envBlock.data(), cwd, &si, &pi);
            CloseHandle(writePipe);
            if (!ok)
            {
                error = "failed to launch " + exe + " (Win32 error " +
                        std::to_string(GetLastError()) + ")";
                CloseHandle(readPipe);
                return false;
            }
            if (affinityMask != 0)
                SetProcessAffinityMask(pi.hProcess, static_cast<DWORD_PTR>(affinityMask));
            CloseHandle(pi.hThread);
            child.process = pi.hProcess;
            child.stdoutRead = readPipe;
            if (job)
                AssignProcessToJobObject(job, pi.hProcess);
            child.started = true;
            return true;
#else
            (void)affinityMask;
            (void)belowNormalPriority;
            int pipeFds[2];
            if (pipe(pipeFds) != 0)
            {
                error = "pipe() failed for " + exe;
                return false;
            }
            const pid_t pid = fork();
            if (pid < 0)
            {
                error = "fork() failed for " + exe;
                close(pipeFds[0]); close(pipeFds[1]);
                return false;
            }
            if (pid == 0)
            {
                setpgid(0, 0);
                dup2(pipeFds[1], STDOUT_FILENO);
                dup2(pipeFds[1], STDERR_FILENO);
                close(pipeFds[0]); close(pipeFds[1]);
                const std::string cwdStr = !cwdOverride.empty() ? cwdOverride
                                           : config.workingDirectory;
                if (!cwdStr.empty())
                    (void)chdir(cwdStr.c_str());
                for (const auto& [k, v] : extraEnv)
                    setenv(k.c_str(), v.c_str(), 1);
                std::vector<std::string> all;
                all.push_back(exe);
                all.insert(all.end(), args.begin(), args.end());
                std::vector<char*> argv;
                for (auto& s : all) argv.push_back(s.data());
                argv.push_back(nullptr);
                execvp(exe.c_str(), argv.data());
                _exit(127);
            }
            close(pipeFds[1]);
            fcntl(pipeFds[0], F_SETFL, O_NONBLOCK);
            child.pid = pid;
            child.stdoutFd = pipeFds[0];
            child.started = true;
            return true;
#endif
        }

        // Drain one child's merged stdout/stderr into the worker
        // status: every line lands in the capped log tail under
        // its source prefix ([sim]/[robot]); headless lines also
        // feed telemetry parsing and lastLine. Bounded per call
        // so a chatty robot program cannot stall Poll.
        void Drain(ChildProcess& child, WorkerStatus* status,
                   const char* source)
        {
            if (!child.started) return;
            char buf[4096];
            size_t drainedBytes = 0;
            for (;;)
            {
                if (drainedBytes > 256 * 1024) break;
                int n = 0;
#if defined(_WIN32)
                DWORD avail = 0;
                if (!child.stdoutRead ||
                    !PeekNamedPipe(child.stdoutRead, nullptr, 0, nullptr, &avail, nullptr) ||
                    avail == 0)
                    break;
                DWORD read = 0;
                if (!ReadFile(child.stdoutRead, buf,
                              std::min<DWORD>(avail, sizeof(buf)), &read, nullptr) ||
                    read == 0)
                    break;
                n = static_cast<int>(read);
#else
                if (child.stdoutFd < 0) break;
                const ssize_t r = read(child.stdoutFd, buf, sizeof(buf));
                if (r <= 0) break;
                n = static_cast<int>(r);
#endif
                drainedBytes += static_cast<size_t>(n);
                child.partialLine.append(buf, buf + n);
                size_t nl;
                while ((nl = child.partialLine.find('\n')) != std::string::npos)
                {
                    std::string line = child.partialLine.substr(0, nl);
                    if (!line.empty() && line.back() == '\r') line.pop_back();
                    child.partialLine.erase(0, nl + 1);
                    if (status && !line.empty())
                    {
                        AppendWorkerLogLine(*status, source, line);
                        if (std::strcmp(source, "sim") == 0)
                        {
                            status->lastLine = line;
                            ParseTelemetryLine(line, *status);
                        }
                    }
                }
                // A child printing without newlines must not grow
                // the partial buffer without bound.
                if (child.partialLine.size() > 8192)
                {
                    if (status)
                        AppendWorkerLogLine(*status, source,
                                            child.partialLine);
                    child.partialLine.clear();
                }
            }
        }

        // Emit a trailing partial line once the child has exited
        // (crash messages often have no final newline).
        void FlushPartial(ChildProcess& child, WorkerStatus& status,
                          const char* source)
        {
            if (!child.exited || child.partialLine.empty()) return;
            std::string line = child.partialLine;
            if (!line.empty() && line.back() == '\r') line.pop_back();
            child.partialLine.clear();
            if (line.empty()) return;
            AppendWorkerLogLine(status, source, line);
            if (std::strcmp(source, "sim") == 0)
            {
                status.lastLine = line;
                ParseTelemetryLine(line, status);
            }
        }

        void CheckExit(ChildProcess& child)
        {
            if (!child.started || child.exited) return;
#if defined(_WIN32)
            DWORD code = 0;
            if (child.process && GetExitCodeProcess(child.process, &code) &&
                code != STILL_ACTIVE)
            {
                child.exited = true;
                child.exitCode = static_cast<int>(code);
            }
#else
            int status = 0;
            const pid_t r = waitpid(child.pid, &status, WNOHANG);
            if (r == child.pid)
            {
                child.exited = true;
                child.exitCode = WIFEXITED(status) ? WEXITSTATUS(status)
                                 : WIFSIGNALED(status) ? 128 + WTERMSIG(status) : -1;
            }
#endif
        }

        void Suspend(ChildProcess& child, bool suspend)
        {
            if (!child.started || child.exited) return;
#if defined(_WIN32)
            // Suspend/resume every thread of the process.
            const DWORD pid = GetProcessId(child.process);
            HANDLE snap = CreateToolhelp32Snapshot(TH32CS_SNAPTHREAD, 0);
            if (snap == INVALID_HANDLE_VALUE) return;
            THREADENTRY32 te{};
            te.dwSize = sizeof(te);
            if (Thread32First(snap, &te))
            {
                do
                {
                    if (te.th32OwnerProcessID == pid)
                    {
                        if (HANDLE th = OpenThread(THREAD_SUSPEND_RESUME, FALSE,
                                                   te.th32ThreadID))
                        {
                            if (suspend) SuspendThread(th);
                            else ResumeThread(th);
                            CloseHandle(th);
                        }
                    }
                } while (Thread32Next(snap, &te));
            }
            CloseHandle(snap);
#else
            kill(child.pid, suspend ? SIGSTOP : SIGCONT);
#endif
        }

        void Terminate(ChildProcess& child)
        {
            if (!child.started || child.exited) return;
#if defined(_WIN32)
            if (child.process) TerminateProcess(child.process, 1);
#else
            kill(-child.pid, SIGTERM);
            kill(child.pid, SIGTERM);
#endif
        }

        void CloseChild(ChildProcess& child)
        {
#if defined(_WIN32)
            if (child.stdoutRead) { CloseHandle(child.stdoutRead); child.stdoutRead = nullptr; }
            if (child.process) { CloseHandle(child.process); child.process = nullptr; }
#else
            if (child.stdoutFd >= 0) { close(child.stdoutFd); child.stdoutFd = -1; }
#endif
            child.started = false;
        }

        void Teardown()
        {
            CloseNtSweep();
#if defined(_WIN32)
            // Closing the job handle kills every assigned child
            // (KILL_ON_JOB_CLOSE) — the zero-orphan guarantee.
            if (job) { CloseHandle(job); job = nullptr; }
#endif
            for (auto& ch : headless) Terminate(ch);
            for (auto& ch : robot) Terminate(ch);
            // Brief grace, then force.
            for (int i = 0; i < 50; ++i)
            {
                bool allDone = true;
                for (auto& ch : headless) { CheckExit(ch); allDone &= (!ch.started || ch.exited); }
                for (auto& ch : robot) { CheckExit(ch); allDone &= (!ch.started || ch.exited); }
                if (allDone) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
#if !defined(_WIN32)
            for (auto& ch : headless) if (ch.started && !ch.exited) kill(-ch.pid, SIGKILL);
            for (auto& ch : robot) if (ch.started && !ch.exited) kill(-ch.pid, SIGKILL);
            for (auto& ch : headless) if (ch.started && !ch.exited) { int s; waitpid(ch.pid, &s, 0); ch.exited = true; }
            for (auto& ch : robot) if (ch.started && !ch.exited) { int s; waitpid(ch.pid, &s, 0); ch.exited = true; }
#endif
            for (auto& ch : headless) CloseChild(ch);
            for (auto& ch : robot) CloseChild(ch);
        }
    };

    FleetCoordinator::FleetCoordinator() : m_impl(std::make_unique<Impl>()) {}
    FleetCoordinator::~FleetCoordinator() { Stop(); }

    bool FleetCoordinator::Start(const FleetConfig& config, std::string& error)
    {
        Stop();
        if (!ValidateFleetConfig(config, error)) return false;
        m_impl->config = config;
        m_impl->paused = false;
        m_impl->stopped = false;
        const auto allocs = AllocateWorkers(config);
        m_impl->statuses.assign(allocs.size(), WorkerStatus{});
        m_impl->headless.assign(allocs.size(), ChildProcess{});
        m_impl->robot.assign(allocs.size(), ChildProcess{});
        for (size_t i = 0; i < allocs.size(); ++i)
        {
            m_impl->statuses[i].alloc = allocs[i];
            m_impl->statuses[i].state = WorkerState::Running;
        }
        m_impl->startedAt = std::chrono::steady_clock::now();
        // An explicit exe path that does not exist is a config
        // error worth naming in full: the GUI fields truncate
        // long paths, so "RUNNING at sim 0" must never be how a
        // typo'd Headless/Robot exe path presents. Bare names
        // (no separator) still resolve through PATH at spawn.
        auto checkExePath = [&](const std::string& exe,
                                const char* field) -> bool {
            if (exe.find_first_of("\\/") == std::string::npos) return true;
            std::error_code ec;
            if (std::filesystem::is_regular_file(exe, ec)) return true;
            error = std::string(field) + " exe not found: " + exe +
                    " (check the " + field + " exe field in Fleet)";
            for (auto& st : m_impl->statuses)
            {
                st.state = WorkerState::Failed;
                st.failureReason = error;
                st.detail = error;
                AppendWorkerLogLine(st, "fleet", error);
            }
            return false;
        };
        if (!checkExePath(config.headlessExe, "Headless")) return false;
        if (!config.robotExe.empty() &&
            !checkExePath(config.robotExe, "Robot"))
            return false;
        // Resolve how robot code launches outside Gradle: PATH
        // with its install lib dir, HALSIM_EXTENSIONS naming the
        // actual halsim_bananasim.dll found on disk, and the
        // robot project root as working directory. Lockstep
        // without the extension can never connect, so fail here
        // with the fix named instead of spawning workers that
        // die with missing-DLL dialogs.
        const RobotLaunchPlan launchPlan = DeriveRobotLaunchPlan(config);
        // Search the actual build tree for the DLL folders:
        // the derived install/lib path may not exist (only the
        // exe built) or Gradle may have put the DLLs under
        // jni/tmp/vendor dirs. Discovery results go to every
        // worker log with existence named per dir.
        const RobotDllDiscovery dllDiscovery =
            config.robotExe.empty() ? RobotDllDiscovery{}
                                    : DiscoverRobotDllDirs(config);
        const char* inheritedPathC = std::getenv("PATH");
        const char* inheritedHalsimC = std::getenv("HALSIM_EXTENSIONS");
        const std::string inheritedPath = inheritedPathC ? inheritedPathC : "";
        const std::string inheritedHalsim = inheritedHalsimC ? inheritedHalsimC : "";
        std::string bananasimDll;
        if (!config.robotExe.empty())
        {
            std::vector<std::string> candidates;
            for (const auto& e : SplitSemi(inheritedHalsim))
                if (EndsWithCI(e, "halsim_bananasim.dll")) AddUnique(candidates, e);
#if defined(_WIN32)
            char selfBuf[MAX_PATH] = {};
            const DWORD selfN = GetModuleFileNameA(nullptr, selfBuf, MAX_PATH);
            if (selfN > 0 && selfN < MAX_PATH)
            {
                const std::string selfDir = DirOf(std::string(selfBuf, selfN));
                AddUnique(candidates, selfDir + "\\halsim_bananasim.dll");
                AddUnique(candidates, selfDir + "\\Release\\halsim_bananasim.dll");
            }
#endif
            for (const auto& e : launchPlan.bananasimDllCandidates)
                AddUnique(candidates, e);
            for (const auto& dir : dllDiscovery.dirs)
                AddUnique(candidates, dir + "\\halsim_bananasim.dll");
            std::error_code ec;
            for (const auto& e : candidates)
                if (std::filesystem::is_regular_file(e, ec)) { bananasimDll = e; break; }
            if (bananasimDll.empty() && config.lockstep)
            {
                error = "halsim_bananasim.dll not found (looked beside Fleet/headless, "
                        "in build outputs, C:\\Rototics\\FRC\\Libs, C:\\FRC\\Libs, and the "
                        "robot install lib). Run build_dll.bat, then Start again.";
                for (auto& st : m_impl->statuses)
                {
                    st.state = WorkerState::Failed;
                    st.failureReason = error;
                    st.detail = error;
                    AppendWorkerLogLine(st, "fleet", error);
                }
                return false;
            }
        }
        // A real WPILib exe links wpilibc.dll; if it is in none
        // of the discovered/derived/inherited PATH dirs, every
        // worker would die 0xC0000135. Fail at Start naming the
        // searched tree instead of spawning doomed workers.
        if (!config.robotExe.empty() && !dllDiscovery.foundWpilibc &&
            EndsWithCI(config.robotExe, "frcUserProgram.exe"))
        {
            std::error_code ec;
            bool onPath = false;
            std::vector<std::string> checkDirs = launchPlan.dllSearchDirs;
            for (const auto& e : SplitSemi(inheritedPath))
                AddUnique(checkDirs, e);
            for (const auto& dir : checkDirs)
                for (const char* dll : {"wpilibc.dll", "wpilibcd.dll"})
                    onPath |= std::filesystem::is_regular_file(
                        FsPath(dir) + "/" + dll, ec);
            if (!onPath)
            {
                error = "wpilibc.dll not found anywhere Fleet can put on PATH "
                        "(searched build tree " +
                        (dllDiscovery.searchRoot.empty()
                             ? std::string("(none derived)")
                             : dllDiscovery.searchRoot) +
                        " plus derived/inherited PATH dirs; see worker log). "
                        "Run WPILib: Simulate Robot Code once (or build the "
                        "install task) so Gradle extracts the DLLs, then Start again.";
                for (auto& st : m_impl->statuses)
                {
                    st.state = WorkerState::Failed;
                    st.failureReason = error;
                    st.detail = error;
                    for (const auto& line : dllDiscovery.logLines)
                        AppendWorkerLogLine(st, "fleet", line);
                    AppendWorkerLogLine(st, "fleet", error);
                }
                return false;
            }
        }
        auto robotEnvFor = [&](const WorkerAllocation& a) {
            auto env = BuildRobotEnv(config, a, inheritedPath, inheritedHalsim,
                                     dllDiscovery.dirs);
            // Prefer a ds_socket that actually exists over the
            // derived candidate when the derived one is missing.
            if (!dllDiscovery.dsSocketDll.empty())
            {
                std::error_code ec;
                const bool derivedExists =
                    !launchPlan.dsSocketDll.empty() &&
                    std::filesystem::is_regular_file(
                        FsPath(launchPlan.dsSocketDll), ec);
                if (!derivedExists)
                {
                    std::vector<std::string> ext;
                    for (const auto& e : SplitSemi(env["HALSIM_EXTENSIONS"]))
                        if (!EndsWithCI(e, "halsim_ds_socket.dll") &&
                            !EndsWithCI(e, "halsim_ds_socketd.dll"))
                            AddUnique(ext, e);
                    AddUnique(ext, dllDiscovery.dsSocketDll);
                    env["HALSIM_EXTENSIONS"] = JoinSemi(ext);
                }
            }
            if (!bananasimDll.empty())
            {
                std::vector<std::string> ext{bananasimDll};
                for (const auto& e : SplitSemi(env["HALSIM_EXTENSIONS"]))
                    if (!EndsWithCI(e, "halsim_bananasim.dll")) AddUnique(ext, e);
                env["HALSIM_EXTENSIONS"] = JoinSemi(ext);
            }
            return env;
        };
        // Precompute shared base env templates once per Start() so the worker spawn
        // loop avoids repeated DeriveRobotLaunchPlan + O(N^2) PATH splitting.
        const auto staticHeadlessEnv = allocs.empty()
            ? std::map<std::string, std::string>{}
            : BuildRobotEnv(config, allocs[0]);
        const auto staticRobotEnv = (config.robotExe.empty() || allocs.empty())
            ? std::map<std::string, std::string>{}
            : robotEnvFor(allocs[0]);
        auto patchWorkerEnv = [&](std::map<std::string, std::string> env,
                                  const WorkerAllocation& a) {
            env["BANANASIM_SHM_NAME"] = a.shmName;
            env["HALSIMWS_PORT"] = std::to_string(a.wsPort);
            env["NT4_PORT"] = std::to_string(a.nt4Port);
            env["BANANASIM_FLEET_WORKER"] = std::to_string(a.index);
            env["BANANASIM_FLEET_SEED"] = std::to_string(a.seed);
            if (config.env.limelight != Headless::LimelightMode::None)
            {
                env["BANANASIM_LIMELIGHT_HTTP_PORT"] = std::to_string(a.limelightPortBase);
                env["BANANASIM_LIMELIGHT_WEB_PORT"] = std::to_string(a.limelightPortBase + 1);
                env["BANANASIM_LIMELIGHT_REST_PORT"] = std::to_string(a.limelightPortBase + 7);
            }
            if (!config.sweepEnvVar.empty())
                env[config.sweepEnvVar] = a.sweepValue;
            return env;
        };
#if defined(_WIN32)
        m_impl->RefreshBaseEnvCache();
#endif
#if defined(_WIN32)
        // Children inherit the error mode: a robot exe that still
        // cannot find a DLL must exit nonzero, not pop a modal
        // "wpilibc.dll was not found" dialog per worker.
        struct ErrorModeGuard
        {
            UINT old;
            ErrorModeGuard() : old(SetErrorMode(
                SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX |
                SEM_NOOPENFILEERRORBOX)) {}
            ~ErrorModeGuard() { SetErrorMode(old); }
        } errorModeGuard;
#endif
#if defined(_WIN32)
        m_impl->job = CreateJobObjectA(nullptr, nullptr);
        if (m_impl->job)
        {
            JOBOBJECT_EXTENDED_LIMIT_INFORMATION info{};
            info.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
            SetInformationJobObject(m_impl->job, JobObjectExtendedLimitInformation,
                                    &info, sizeof(info));
        }
#endif
        // NT sweep clients first, values already set, so each
        // worker's robot code sees its sweep value as soon as its
        // NT server comes up -- before any enable.
        m_impl->StartNtSweep(config, allocs);
        auto failAll = [&](const std::string& reason) {
            for (auto& st : m_impl->statuses)
            {
                st.state = WorkerState::Failed;
                st.failureReason = reason;
                st.detail = reason;
                AppendWorkerLogLine(st, "fleet", reason);
            }
        };
        for (size_t i = 0; i < allocs.size(); ++i)
        {
            auto& st = m_impl->statuses[i];
            auto args = BuildHeadlessArgs(config, allocs[i]);
            if (!config.headlessExtraArgs.empty())
            {
                auto extra = SplitArgs(config.headlessExtraArgs);
                args.insert(args.end(), extra.begin(), extra.end());
            }
            // The exact spawn config goes in the worker log: the
            // GUI path fields truncate, and "which exe / SHM /
            // DLL did this worker actually get" is the first
            // question when one sits at sim 0.
            std::string cmd = config.headlessExe;
            for (const auto& a : args) cmd += " " + a;
            AppendWorkerLogLine(st, "fleet", "headless: " + cmd);
            auto headlessEnv = patchWorkerEnv(staticHeadlessEnv, allocs[i]);
            const AffinityMode effectiveAffinity = ResolveAffinityMode(config);
            const uint64_t affinityMask =
                m_impl->ComputeWorkerAffinityMask(effectiveAffinity, static_cast<int>(i));
            if (!m_impl->Spawn(config.headlessExe, args,
                               headlessEnv,
                               m_impl->headless[i], error,
                               "", affinityMask, config.belowNormalPriority))
            {
                error = "worker " + std::to_string(i) + " headless: " + error;
                m_impl->Teardown();
                failAll(error);
                return false;
            }
            if (!config.robotExe.empty())
            {
                const auto robotEnv = patchWorkerEnv(staticRobotEnv, allocs[i]);
                const std::string robotCwd =
                    config.workingDirectory.empty()
                        ? launchPlan.workingDirectory
                        : config.workingDirectory;
                auto envVal = [&](const char* key) {
                    const auto it = robotEnv.find(key);
                    return it == robotEnv.end() ? std::string("(unset)")
                                               : it->second;
                };
                for (const auto& line : dllDiscovery.logLines)
                    AppendWorkerLogLine(st, "fleet", line);
                {
                    std::string added;
                    for (const auto& dir : dllDiscovery.dirs)
                    {
                        if (!added.empty()) added += ";";
                        added += dir;
                    }
                    AppendWorkerLogLine(st, "fleet",
                        "PATH dirs added (discovered): " +
                        (added.empty() ? std::string("(none)") : added));
                }
                AppendWorkerLogLine(st, "fleet",
                    "robot: " + config.robotExe +
                    (config.robotArgs.empty() ? "" : " " + config.robotArgs) +
                    " cwd=" + robotCwd +
                    " BANANASIM_LOCKSTEP=" + envVal("BANANASIM_LOCKSTEP") +
                    " BANANASIM_SHM_NAME=" + envVal("BANANASIM_SHM_NAME") +
                    " HALSIM_EXTENSIONS=" + envVal("HALSIM_EXTENSIONS"));
                // Headless first: it waits (bounded) for the lockstep
                // client, so robot code can start right after.
                if (!m_impl->Spawn(config.robotExe, SplitArgs(config.robotArgs),
                                   robotEnv,
                                   m_impl->robot[i], error,
                                   config.workingDirectory.empty()
                                       ? launchPlan.workingDirectory : "",
                                   affinityMask, config.belowNormalPriority))
                {
                    error = "worker " + std::to_string(i) + " robot code: " + error;
                    m_impl->Teardown();
                    failAll(error);
                    return false;
                }
            }
            st.detail = DescribeWorkerDetail(
                st, config.lockstep, config.env.lockstepConnectTimeoutS);
        }
        return true;
    }

    void FleetCoordinator::Pause()
    {
        if (m_impl->paused || !IsRunning()) return;
        // Suspending headless stops lockstep pulses; robot clocks
        // stay held by the extension. Robot processes keep running
        // but their paused clock means no loop progress.
        for (auto& ch : m_impl->headless) m_impl->Suspend(ch, true);
        m_impl->paused = true;
        for (auto& st : m_impl->statuses)
            if (st.state == WorkerState::Running) st.state = WorkerState::Paused;
    }

    void FleetCoordinator::Resume()
    {
        if (!m_impl->paused) return;
        for (auto& ch : m_impl->headless) m_impl->Suspend(ch, false);
        m_impl->paused = false;
        for (auto& st : m_impl->statuses)
            if (st.state == WorkerState::Paused) st.state = WorkerState::Running;
    }

    void FleetCoordinator::Stop()
    {
        if (m_impl->headless.empty() && m_impl->robot.empty())
        {
            m_impl->CloseNtSweep();
            return;
        }
        if (m_impl->paused)
        {
            for (auto& ch : m_impl->headless) m_impl->Suspend(ch, false);
            m_impl->paused = false;
        }
        m_impl->Teardown();
        m_impl->stopped = true;
        for (auto& st : m_impl->statuses)
            if (st.state == WorkerState::Running || st.state == WorkerState::Paused)
                st.state = WorkerState::Stopped;
    }

    void FleetCoordinator::Poll()
    {
        for (size_t i = 0; i < m_impl->ntSweep.size() &&
                            i < m_impl->statuses.size(); ++i)
        {
            m_impl->ntSweep[i].Publish();
            m_impl->statuses[i].sweepNtConnected =
                m_impl->ntSweep[i].inst &&
                m_impl->ntSweep[i].inst.IsConnected();
        }
        const double elapsedS = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - m_impl->startedAt).count();
        for (size_t i = 0; i < m_impl->statuses.size(); ++i)
        {
            auto& st = m_impl->statuses[i];
            if (st.state == WorkerState::Running ||
                st.state == WorkerState::Paused)
                st.elapsedWallS = elapsedS;
            if (i < m_impl->headless.size())
            {
                m_impl->Drain(m_impl->headless[i], &st, "sim");
                m_impl->CheckExit(m_impl->headless[i]);
                // Final drain after exit so the [FAIL]/result
                // line is captured even if it raced CheckExit.
                m_impl->Drain(m_impl->headless[i], &st, "sim");
                m_impl->FlushPartial(m_impl->headless[i], st, "sim");
                st.headlessExited = m_impl->headless[i].exited;
                if (st.headlessExited) st.exitCode = m_impl->headless[i].exitCode;
            }
            if (i < m_impl->robot.size() && m_impl->robot[i].started)
            {
                m_impl->Drain(m_impl->robot[i], &st, "robot");
                m_impl->CheckExit(m_impl->robot[i]);
                m_impl->Drain(m_impl->robot[i], &st, "robot");
                m_impl->FlushPartial(m_impl->robot[i], st, "robot");
                st.robotExited = m_impl->robot[i].exited;
                if (st.robotExited)
                    st.robotExitCode = m_impl->robot[i].exitCode;
            }
            const bool active = st.state == WorkerState::Running ||
                                st.state == WorkerState::Paused;
            if (active && m_impl->config.lockstep && st.robotExited &&
                !st.hasResult && !st.headlessExited)
            {
                // Dead robot code can never connect or ack: fail
                // now with the reason instead of sitting at
                // RUNNING sim 0 until the connect/ack timeout.
                st.state = WorkerState::Failed;
                st.failureReason =
                    "robot code exited (code " +
                    std::to_string(st.robotExitCode) + ")" +
                    (st.lockstepConnected
                         ? " mid-run"
                         : " before connecting to lockstep") +
                    " - see [robot] lines in the worker log below";
                AppendWorkerLogLine(st, "fleet", st.failureReason);
                if (i < m_impl->headless.size())
                    m_impl->Terminate(m_impl->headless[i]);
            }
            else if (active && st.headlessExited)
            {
                st.state = (st.exitCode == 0 && st.hasResult)
                               ? WorkerState::Finished
                               : WorkerState::Failed;
                if (st.state == WorkerState::Failed &&
                    st.failureReason.empty())
                {
                    // Prefer the headless worker's own [FAIL]
                    // line (connect timeout, ack timeout, ...)
                    // over a bare exit code.
                    for (auto it = st.logTail.rbegin();
                         it != st.logTail.rend(); ++it)
                    {
                        if (it->find("[FAIL]") != std::string::npos)
                        {
                            st.failureReason = *it;
                            break;
                        }
                    }
                }
                // Headless done: its robot code has nothing to ack.
                if (i < m_impl->robot.size())
                    m_impl->Terminate(m_impl->robot[i]);
            }
            st.detail = DescribeWorkerDetail(
                st, m_impl->config.lockstep,
                m_impl->config.env.lockstepConnectTimeoutS);
        }
    }

    bool FleetCoordinator::IsRunning() const
    {
        for (size_t i = 0; i < m_impl->headless.size(); ++i)
            if (m_impl->headless[i].started && !m_impl->headless[i].exited)
                return true;
        return false;
    }

    bool FleetCoordinator::IsPaused() const { return m_impl->paused; }
    const FleetConfig& FleetCoordinator::Config() const { return m_impl->config; }
    const std::vector<WorkerStatus>& FleetCoordinator::Statuses() const
    {
        return m_impl->statuses;
    }
}
