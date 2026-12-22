/**
 * @file FleetMain.cpp
 * @brief Entry point and headless smoke test for the Fleet GUI.
 *
 * CMake-only tool app: never linked into Main (VS project).
 */

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include "backend/imgui_impl_glfw.h"
#include "backend/imgui_impl_opengl3.h"

#include "FleetApp.h"
#include "Fleet/FleetBenchmark.h"
#include "Fleet/FleetCoordinator.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <set>
#include <string>
#include <vector>

namespace
{
    void GlfwErrorCallback(int error, const char* description)
    {
        std::fprintf(stderr, "GLFW error (%d): %s\n", error, description ? description : "(null)");
    }

    std::filesystem::path ExeDirFromArgv0(const char* argv0)
    {
        std::error_code ec;
        if (!argv0 || !argv0[0]) return {};
        const std::filesystem::path abs = std::filesystem::absolute(argv0, ec);
        if (ec) return {};
        return abs.parent_path();
    }

    int RunSmokeTest()
    {
        IMGUI_CHECKVERSION();
        ImGuiContext* imguiCtx = ImGui::CreateContext();
        if (!imguiCtx)
        {
            std::fprintf(stderr, "Fleet smoke test failed: ImGui init failed.\n");
            return 1;
        }
        auto fail = [&](const char* what)
        {
            std::fprintf(stderr, "Fleet smoke test failed: %s\n", what);
            ImGui::DestroyContext(imguiCtx);
            return 1;
        };

        {
            FRCBananaSim::Tools::Fleet::FleetApp app;
            const FRCBananaSim::Fleet::FleetConfig config = app.BuildConfig();

            std::string error;
            if (!FRCBananaSim::Fleet::ValidateFleetConfig(config, error))
            {
                std::fprintf(stderr, "Fleet smoke test: default config invalid: %s\n",
                             error.c_str());
                return fail("default config did not validate");
            }

            // Allocation check: one collision-free allocation per
            // worker (SHM name, WS/NT4/Limelight ports, seed).
            const auto allocs = FRCBananaSim::Fleet::AllocateWorkers(config);
            if (static_cast<int>(allocs.size()) != config.workerCount)
                return fail("allocation count != worker count");
            std::set<std::string> shmNames;
            std::set<int> wsPorts, nt4Ports, limelightPorts;
            std::set<uint64_t> seeds;
            for (const auto& a : allocs)
            {
                if (!shmNames.insert(a.shmName).second ||
                    !wsPorts.insert(a.wsPort).second ||
                    !nt4Ports.insert(a.nt4Port).second ||
                    !limelightPorts.insert(a.limelightPortBase).second ||
                    !seeds.insert(a.seed).second)
                    return fail("duplicate worker allocation");
                if (a.seed != config.seedBase + static_cast<uint64_t>(a.index))
                    return fail("worker seed != seedBase + index");
            }

            // Profile save/load round-trip in a temp file.
            FRCBananaSim::Fleet::FleetProfile profile;
            FRCBananaSim::Fleet::FillMachineInfo(profile);
            profile.environmentLabel = FRCBananaSim::Fleet::EnvironmentLabel(config);
            profile.recommendedInstances = 4;
            profile.recommendedSpeedX = 10.0;
            profile.configuredInstances = config.workerCount;
            profile.configuredSpeedX = config.speedX;
            profile.fieldPack = config.fieldPack;

            std::error_code ec;
            const auto tmpPath = std::filesystem::temp_directory_path(ec) /
                                 "bananasim_fleet_smoke_profile.json";
            if (ec) return fail("no temp directory");
            std::filesystem::remove(tmpPath, ec);
            if (!FRCBananaSim::Fleet::SaveProfile(tmpPath.string(), profile, error))
            {
                std::fprintf(stderr, "Fleet smoke test: SaveProfile: %s\n", error.c_str());
                return fail("profile save failed");
            }
            FRCBananaSim::Fleet::FleetProfile loaded;
            const bool loadedOk =
                FRCBananaSim::Fleet::LoadProfile(tmpPath.string(), loaded, error);
            std::filesystem::remove(tmpPath, ec);
            if (!loadedOk)
            {
                std::fprintf(stderr, "Fleet smoke test: LoadProfile: %s\n", error.c_str());
                return fail("profile load failed");
            }
            if (loaded.recommendedInstances != profile.recommendedInstances ||
                loaded.recommendedSpeedX != profile.recommendedSpeedX ||
                loaded.environmentLabel != profile.environmentLabel)
                return fail("profile round-trip mismatch");
        }

        ImGui::DestroyContext(imguiCtx);
        std::printf("Fleet smoke test passed.\n");
        return 0;
    }

    int RunCliBenchmark(const char* argv0, int argc, char** argv)
    {
        double trialSimS = 3.0;
        double minAcceptableSpeedX = 1.0;
        int robotsPerWorker = 1;
        std::string balls = "full";
        FRCBananaSim::Fleet::ThreadingStrategy strategy = FRCBananaSim::Fleet::ThreadingStrategy::Auto;
        int joltThreads = 0;
        FRCBananaSim::Fleet::AffinityMode affinity = FRCBananaSim::Fleet::AffinityMode::Auto;
        bool belowNormal = false;
        bool syntheticLockstep = false;
        std::string extraArgs;
        std::vector<int> probeCounts = { 1, 2, 4, 6, 8, 10, 12, 16 };
        for (int i = 1; i < argc; ++i)
        {
            const std::string a = argv[i];
            if (a == "--benchmark-seconds" && i + 1 < argc)
            {
                trialSimS = std::max(0.5, std::atof(argv[++i]));
            }
            else if (a == "--benchmark-robots" && i + 1 < argc)
            {
                robotsPerWorker = (std::atoi(argv[++i]) == 6) ? 6 : 1;
            }
            else if (a == "--benchmark-balls" && i + 1 < argc)
            {
                balls = argv[++i];
            }
            else if (a == "--benchmark-strategy" && i + 1 < argc)
            {
                if (!FRCBananaSim::Fleet::ParseThreadingStrategy(argv[++i], strategy))
                {
                    std::fprintf(stderr, "Unknown --benchmark-strategy (use auto|default|budget|single|fixed)\n");
                    return 2;
                }
            }
            else if (a == "--benchmark-jolt-threads" && i + 1 < argc)
            {
                joltThreads = std::clamp(std::atoi(argv[++i]), 1, 64);
                strategy = FRCBananaSim::Fleet::ThreadingStrategy::Fixed;
            }
            else if (a == "--benchmark-affinity" && i + 1 < argc)
            {
                if (!FRCBananaSim::Fleet::ParseAffinityMode(argv[++i], affinity))
                {
                    std::fprintf(stderr, "Unknown --benchmark-affinity (use auto|none|logical|core-pair)\n");
                    return 2;
                }
            }
            else if (a == "--benchmark-below-normal")
            {
                belowNormal = true;
            }
            else if (a == "--benchmark-synthetic-lockstep")
            {
                syntheticLockstep = true;
            }
            else if (a == "--benchmark-extra" && i + 1 < argc)
            {
                extraArgs = argv[++i];
            }
            else if (a == "--benchmark-workers" && i + 1 < argc)
            {
                probeCounts.clear();
                std::string list = argv[++i];
                size_t start = 0;
                while (start < list.size())
                {
                    size_t comma = list.find(',', start);
                    std::string tok = (comma == std::string::npos) ? list.substr(start) : list.substr(start, comma - start);
                    int v = std::atoi(tok.c_str());
                    if (v > 0) probeCounts.push_back(v);
                    if (comma == std::string::npos) break;
                    start = comma + 1;
                }
            }
        }
        if (probeCounts.empty()) probeCounts = { 1, 2, 4, 6, 8, 12, 16 };

        IMGUI_CHECKVERSION();
        ImGuiContext* imguiCtx = ImGui::CreateContext();
        if (!imguiCtx)
        {
            std::fprintf(stderr, "Fleet CLI benchmark failed: ImGui init failed.\n");
            return 1;
        }

        int exitCode = 0;
        {
            FRCBananaSim::Tools::Fleet::FleetApp app(ExeDirFromArgv0(argv0));
            FRCBananaSim::Fleet::FleetConfig config = app.BuildConfig();
            config.lockstep = false;
            config.env.lockstep = false;
            config.env.robotsPerWorker = robotsPerWorker;
            config.threadingStrategy = strategy;
            config.joltThreads = joltThreads;
            config.affinityMode = affinity;
            config.belowNormalPriority = belowNormal;
            if (syntheticLockstep)
            {
                config.headlessExtraArgs = "--lockstep --synthetic-lockstep";
            }
            if (!extraArgs.empty())
            {
                if (!config.headlessExtraArgs.empty()) config.headlessExtraArgs += " ";
                config.headlessExtraArgs += extraArgs;
            }
            FRCBananaSim::Headless::ParseBallCount(balls, config.env.balls);

            std::printf("[FleetBenchmark] headlessExe='%s' field='%s' balls=%s robotsPerWorker=%d trialSimS=%.2f strategy=%s jolt=%d affinity=%s prio=%s%s\n",
                        config.headlessExe.c_str(),
                        config.fieldPack.c_str(),
                        FRCBananaSim::Headless::ToString(config.env.balls),
                        config.env.robotsPerWorker,
                        trialSimS,
                        FRCBananaSim::Fleet::ToString(config.threadingStrategy),
                        config.joltThreads,
                        FRCBananaSim::Fleet::ToString(config.affinityMode),
                        config.belowNormalPriority ? "below-normal" : "normal",
                        syntheticLockstep ? " synthetic-lockstep=on" : "");

            FRCBananaSim::Fleet::FleetProfile profile;
            std::string error;
            const bool ok = FRCBananaSim::Fleet::RunBenchmark(
                config, probeCounts, trialSimS, minAcceptableSpeedX,
                [](const FRCBananaSim::Fleet::BenchmarkTrial& tr)
                {
                    std::printf("  [Trial] workers=%2d wallS=%6.3f simS/inst=%5.2f minSpeedX=%6.3f aggSimS/wallS=%7.3f cpu=%5.1f%% ram=%.0fMB\n",
                                tr.instances, tr.wallS, tr.simSPerInstance,
                                tr.minAchievedSpeedX, tr.aggregateSimSPerWallS,
                                tr.hostCpuPercent, tr.hostRamUsedMB);
                    std::fflush(stdout);
                    return true;
                },
                profile, error);
            if (!ok)
            {
                std::fprintf(stderr, "[FleetBenchmark] FAILED: %s\n", error.c_str());
                exitCode = 1;
            }
            else
            {
                std::printf("[FleetBenchmark] Recommended: %d worker(s) @ %.1fx (env=%s)\n",
                            profile.recommendedInstances,
                            profile.recommendedSpeedX,
                            profile.environmentLabel.c_str());
            }
        }
        ImGui::DestroyContext(imguiCtx);
        return exitCode;
    }
} // namespace

int main(int argc, char** argv)
{
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--smoke-test") == 0)
        {
            return RunSmokeTest();
        }
        if (std::strcmp(argv[i], "--benchmark") == 0)
        {
            return RunCliBenchmark(argc > 0 ? argv[0] : nullptr, argc, argv);
        }
    }

    glfwSetErrorCallback(GlfwErrorCallback);
    if (!glfwInit())
    {
        std::fprintf(stderr, "Failed to initialize GLFW.\n");
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    GLFWwindow* window = glfwCreateWindow(1600, 950, "FRC BananaSim - Fleet", nullptr, nullptr);
    if (!window)
    {
        std::fprintf(stderr, "Failed to create GLFW window.\n");
        glfwTerminate();
        return 1;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress)))
    {
        std::fprintf(stderr, "Failed to load OpenGL functions via GLAD.\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    {
        FRCBananaSim::Tools::Fleet::FleetApp app(ExeDirFromArgv0(argc > 0 ? argv[0] : nullptr));
        app.Initialize();

        double prevTime = glfwGetTime();
        while (!glfwWindowShouldClose(window))
        {
            glfwPollEvents();
            const double now = glfwGetTime();
            const double dt = std::min(0.1, std::max(0.0, now - prevTime));
            prevTime = now;

            app.Tick(dt);

            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplGlfw_NewFrame();
            ImGui::NewFrame();

            app.RenderUI();

            ImGui::Render();
            int displayW = 0;
            int displayH = 0;
            glfwGetFramebufferSize(window, &displayW, &displayH);
            glViewport(0, 0, displayW, displayH);
            glClearColor(0.07f, 0.08f, 0.10f, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

            glfwSwapBuffers(window);
        }

        app.Shutdown();
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
