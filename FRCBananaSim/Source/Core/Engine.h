/**
 * @file Engine.h
 * @brief Main engine coordinator managing the game loop, timing, and lifecycle callbacks.
 */

#pragma once

#include <functional>

namespace FRCBananaSim::Utils
{
    class FixedTimestep;
}

namespace FRCBananaSim::Core
{
    using FRCBananaSim::Utils::FixedTimestep;

    /**
     * @class Engine
     * @brief Orchestrates the simulation lifecycle and main execution loop.
     *
     * Coordinates fixed-timestep simulation updates, variable-rate frame logic,
     * and presentation interpolation. Decouples physics execution (fixed rate)
     * from rendering and general updates (variable frame rate) using an
     * accumulator-based fixed timestep timer.
     */
    class Engine
    {
    public:
        /// @brief Callback invoked for fixed-rate physics steps.
        /// @param fixedDeltaTime Duration of one fixed physics step in seconds.
        using FixedUpdateCallback = std::function<void(double fixedDeltaTime)>;

        /// @brief Callback invoked once per frame for general logic and system updates.
        /// @param deltaTime Time elapsed since the previous frame in seconds.
        using UpdateCallback = std::function<void(double deltaTime)>;

        /// @brief Callback invoked once per frame for rendering.
        /// @param alpha Blend factor [0.0, 1.0] representing the sub-step interpolation progress.
        using RenderCallback = std::function<void(double alpha)>;

        /// @brief Callback invoked once per frame after scene rendering completes for diagnostic/tool presentation.
        using PostRenderCallback = std::function<void()>;

        /// @brief Optional external frame-pacing hook (e.g., OpenXR xrWaitFrame).
        /// Return true if the pacer paced this frame (Engine will run Update/Render even when physics steps == 0
        /// and skip the CPU spin-wait limiter); return false to use default Engine pacing.
        using FramePacingCallback = std::function<bool()>;

        /**
         * @brief Constructs an Engine instance configured with a target physics frequency and optional maximum frame rate.
         * @param physicsHz Frequency of the fixed physics update in Hertz (default: 60 Hz).
         * @param maxFrameRate Target maximum frame rate in frames per second, or 0.0 for uncapped (default: 0.0).
         */
        Engine(double physicsHz = 60.0, double maxFrameRate = 0.0);

        /**
         * @brief Destructor. Cleans up internal timestep resources.
         */
        ~Engine();

        /**
         * @brief Sets the maximum frame rate limit.
         * @param maxFrameRate Target frame rate in frames per second. Pass 0.0 or negative for uncapped.
         */
        void SetMaxFrameRate(double maxFrameRate);

        /**
         * @brief Gets the current maximum frame rate limit.
         * @return Maximum frame rate in frames per second, or 0.0 if uncapped.
         */
        double GetMaxFrameRate() const;

        /**
         * @brief Registers the callback for fixed-rate physics simulation steps.
         * @param cb Callback function receiving the fixed delta time in seconds.
         */
        void SetFixedUpdateCallback(FixedUpdateCallback cb);

        /**
         * @brief Registers the callback for per-frame variable updates.
         * @param cb Callback function receiving the frame delta time in seconds.
         */
        void SetUpdateCallback(UpdateCallback cb);

        /**
         * @brief Registers the callback for per-frame rendering and presentation.
         * @param cb Callback function receiving the interpolation factor alpha.
         */
        void SetRenderCallback(RenderCallback cb);

        /**
         * @brief Registers the callback for post-render tool presentation (e.g. secondary profiler window).
         * @param cb Callback function executed outside the timed scene Render scope.
         */
        void SetPostRenderCallback(PostRenderCallback cb);

        /**
         * @brief Registers an optional external frame-pacing hook (e.g., OpenXR xrWaitFrame).
         */
        void SetFramePacingCallback(FramePacingCallback cb);

        /**
         * @brief Starts the blocking engine loop. Runs until RequestExit() is called.
         */
        void Run();

        /**
         * @brief Requests termination of the main engine loop at the end of the current frame.
         */
        void RequestExit();

    private:
        bool isRunning = true;
        double maxFrameRate = 0.0;
        FixedTimestep* fixedTimestep = nullptr;

        FixedUpdateCallback fixedUpdateCallback;
        UpdateCallback updateCallback;
        RenderCallback renderCallback;
        PostRenderCallback postRenderCallback;
        FramePacingCallback framePacingCallback;
    };
}