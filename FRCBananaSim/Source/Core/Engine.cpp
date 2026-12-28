/**
 * @file Engine.cpp
 * @brief Implementation of the main Engine coordinator and execution loop.
 */

#include "Core/Engine.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Telemetry/TelemeteryViewer/TelemetryManager.h"
#include "Telemetry/SliceProfileStats.h"
#include "Utils/FixedTimestep.h"
#include "Utils/Log.h"

#include <algorithm>
#include <chrono>
#include <thread>

#define NOMINMAX
#include <windows.h>
#include <timeapi.h>
#pragma comment(lib, "winmm.lib")

namespace FRCBananaSim::Core
{
    Engine::Engine(double physicsHz, double maxFrameRate)
        : isRunning(true),
        maxFrameRate(maxFrameRate),
        fixedTimestep(new FixedTimestep(physicsHz))
    {
        if (maxFrameRate > 0.0)
        {
            SIM_LOG_INFO("Engine constructed at " << physicsHz << " Hz (max frame rate: " << maxFrameRate << " FPS)");
        }
        else
        {
            SIM_LOG_INFO("Engine constructed at " << physicsHz << " Hz (max frame rate: unlimited)");
        }
    }

    Engine::~Engine()
    {
        delete fixedTimestep;
    }

    void Engine::SetMaxFrameRate(double maxFrameRate)
    {
        this->maxFrameRate = maxFrameRate;
        if (maxFrameRate > 0.0)
        {
            SIM_LOG_INFO("Max frame rate set to " << maxFrameRate << " FPS");
        }
        else
        {
            SIM_LOG_INFO("Max frame rate set to unlimited");
        }
    }

    double Engine::GetMaxFrameRate() const
    {
        return maxFrameRate;
    }

    void Engine::SetFixedUpdateCallback(FixedUpdateCallback fixedUpdateCallBack)
    {
        this->fixedUpdateCallback = std::move(fixedUpdateCallBack);
    }

    void Engine::SetUpdateCallback(UpdateCallback updateCallBack)
    {
        this->updateCallback = std::move(updateCallBack);
    }

    void Engine::SetRenderCallback(RenderCallback renderCallBack)
    {
        this->renderCallback = std::move(renderCallBack);
    }

    void Engine::SetPostRenderCallback(PostRenderCallback postRenderCallBack)
    {
        this->postRenderCallback = std::move(postRenderCallBack);
    }

    void Engine::SetFramePacingCallback(FramePacingCallback framePacingCallBack)
    {
        this->framePacingCallback = std::move(framePacingCallBack);
    }

    void Engine::RequestExit()
    {
        SIM_LOG_INFO("Exit requested");
        isRunning = false;
    }

    void Engine::Run()
    {
        SIM_LOG_INFO("Engine loop starting");

#if defined(_WIN32)
        // Request 1 ms OS timer granularity on Windows so thread sleeping is accurate
        timeBeginPeriod(1);
#endif

        auto lastUpdateTime = std::chrono::high_resolution_clock::now();

        while (isRunning)
        {
            const bool externallyPaced = framePacingCallback ? framePacingCallback() : false;
            std::uint32_t steps = fixedTimestep->Step();
            if (steps == 0 && !externallyPaced)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }

            // Cap catch-up steps per frame to avoid spiral of death after window drag stalls (allow up to 8 steps = 40 ms at 200 Hz)
            steps = std::min<std::uint32_t>(steps, 8u);

            auto frameStart = std::chrono::high_resolution_clock::now();
            double fixedDeltaTime = fixedTimestep->FixedDeltaSeconds();
            double deltaTime = fixedTimestep->DeltaSeconds();

            double physicsMs = 0.0;
            double updateMs = 0.0;
            double renderMs = 0.0;
            double presentMs = 0.0;
            double waitMs = 0.0;

            {
                SIM_PROFILE_SCOPE("Frame");

                {
                    SIM_PROFILE_SCOPE("FixedUpdate");
                    auto physicsStart = std::chrono::high_resolution_clock::now();

                    for (std::uint32_t i = 0; i < steps; i++)
                    {
                        if (fixedUpdateCallback)
                        {
                            fixedUpdateCallback(fixedDeltaTime);
                        }
                    }

                    auto physicsEnd = std::chrono::high_resolution_clock::now();
                    physicsMs = std::chrono::duration<double, std::milli>(physicsEnd - physicsStart).count();
                }

                {
                    SIM_PROFILE_SCOPE("Update");
                    auto updateStart = std::chrono::high_resolution_clock::now();
                    const double updateDt = std::clamp(
                        std::chrono::duration<double>(updateStart - lastUpdateTime).count(),
                        0.0, 0.1);
                    lastUpdateTime = updateStart;

                    if (updateCallback)
                    {
                        updateCallback(updateDt);
                    }

                    auto updateEnd = std::chrono::high_resolution_clock::now();
                    updateMs = std::chrono::duration<double, std::milli>(updateEnd - updateStart).count();
                }

                if (!isRunning)
                {
                    break;
                }

                double alpha = fixedTimestep->Alpha();
                {
                    SIM_PROFILE_SCOPE("Render");
                    auto renderStart = std::chrono::high_resolution_clock::now();

                    if (renderCallback)
                    {
                        renderCallback(alpha);
                    }

                    auto renderEnd = std::chrono::high_resolution_clock::now();
                    renderMs = std::chrono::duration<double, std::milli>(renderEnd - renderStart).count();
                }

                // Presentation (tool windows, ImGui draw, swap) is timed
                // separately from Render so the frame breakdown adds up.
                {
                    SIM_PROFILE_SCOPE("Present");
                    auto presentStart = std::chrono::high_resolution_clock::now();
                    if (postRenderCallback)
                    {
                        postRenderCallback();
                    }
                    auto presentEnd = std::chrono::high_resolution_clock::now();
                    presentMs = std::chrono::duration<double, std::milli>(presentEnd - presentStart).count();
                }

                if (maxFrameRate > 0.0 && !externallyPaced)
                {
                    SIM_PROFILE_SCOPE("FrameLimiter");
                    auto waitStart = std::chrono::high_resolution_clock::now();

                    const std::chrono::duration<double> targetFrameDuration(1.0 / maxFrameRate);
                    const auto targetEndTime = frameStart + std::chrono::duration_cast<std::chrono::high_resolution_clock::duration>(targetFrameDuration);

                    auto now = std::chrono::high_resolution_clock::now();
                    while (now < targetEndTime)
                    {
                        auto remaining = targetEndTime - now;

                        if (remaining > std::chrono::milliseconds(2))
                        {
                            std::this_thread::sleep_for(std::chrono::milliseconds(1));
                        }
                        else if (remaining > std::chrono::microseconds(200))
                        {
                            std::this_thread::yield();
                        }

                        now = std::chrono::high_resolution_clock::now();
                    }
                    waitMs = std::chrono::duration<double, std::milli>(now - waitStart).count();
                }
            }

            auto frameEnd = std::chrono::high_resolution_clock::now();
            double totalFrameMs = std::chrono::duration<double, std::milli>(frameEnd - frameStart).count();

            if (Telemetry::SliceProfiler::IsFrameEnabled())
            {
                auto& fs = Telemetry::SliceProfiler::Mutable();
                ++fs.frameCount;
                fs.frameTotalNs += static_cast<uint64_t>(std::llround(totalFrameMs * 1e6));
                fs.framePhysicsNs += static_cast<uint64_t>(std::llround(physicsMs * 1e6));
                fs.frameUpdateNs += static_cast<uint64_t>(std::llround(updateMs * 1e6));
                fs.frameRenderNs += static_cast<uint64_t>(std::llround(renderMs * 1e6));
                fs.framePresentNs += static_cast<uint64_t>(std::llround(presentMs * 1e6));
                fs.frameWaitNs += static_cast<uint64_t>(std::llround(waitMs * 1e6));
            }

            Telemetry::TelemetryManager::Get().PushFrameSummary({ totalFrameMs, physicsMs, updateMs, renderMs, presentMs, waitMs });
        }

#if defined(_WIN32)
        timeEndPeriod(1);
#endif

        SIM_LOG_INFO("Engine loop stopped");
    }
}
