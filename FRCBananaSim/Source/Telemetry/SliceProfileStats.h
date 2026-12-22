#pragma once

/**
 * @file SliceProfileStats.h
 * @brief Lightweight Step 0 nanosecond breakdown profiler for headless slices and interactive frames.
 *
 * When disabled (the default for all production runs and CTest), probes compile down to a
 * single non-atomic bool check with zero clock calls, zero mutexes, and zero allocations.
 */

#include <atomic>
#include <chrono>
#include <cstdint>
#include <iosfwd>

namespace FRCBananaSim::Telemetry
{
    struct SliceProfileStats
    {
        // Execution counts
        uint64_t sliceCount = 0;
        uint64_t worldStepCalls = 0;
        uint64_t substepCount = 0;
        uint64_t physicsStepCalls = 0;

        // Outer headless slice loop (Headless::RunSlices)
        uint64_t lockstepWaitNs = 0;
        uint64_t stepSliceNs = 0;
        uint64_t visionAnalyticalNs = 0;

        // SimulationWorld::Step (200 Hz outer step)
        uint64_t worldStepTotalNs = 0;
        uint64_t transportPollNs = 0;
        uint64_t shmReadNs = 0;
        uint64_t dispatcherApplyCmdsNs = 0;
        uint64_t transportSendNs = 0;
        uint64_t dispatcherBuildFeedbackNs = 0;
        uint64_t shmPublishNs = 0;
        uint64_t syncManagedPiecesNs = 0;

        // SimulationWorld::StepSubstep (1 kHz robot, 200 Hz physics/aero/rollers)
        uint64_t closedLoopNs = 0;
        uint64_t applyInputsNs = 0;
        uint64_t prePhysicsNs = 0;
        uint64_t rollerBeginTickNs = 0;
        uint64_t flightAeroCcdNs = 0;
        uint64_t physicsFixedUpdateNs = 0;
        uint64_t postPhysicsNs = 0;
        uint64_t assembleOutputsNs = 0;

        // RobotAssembler::StepPrePhysicsPipeline breakdown
        uint64_t preElevMechDiffNs = 0;
        uint64_t preJointKinematics1Ns = 0;
        uint64_t preNetTransforms1Ns = 0;
        uint64_t preAttachedSubShapesNs = 0;
        uint64_t preRollerUpdateNs = 0;
        uint64_t preFlywheelNs = 0;
        uint64_t preCompositeMassNs = 0;
        uint64_t preSwerveNs = 0;
        uint64_t swerveTerrainProbeNs = 0;
        uint64_t swerveTerrainProbeCalls = 0;
        uint64_t preElectricalNs = 0;

        // PhysicsSystem::FixedUpdate & JoltContext::Step breakdown
        uint64_t physicsCreateBodiesNs = 0;
        uint64_t physicsPushKinematicNs = 0;
        uint64_t joltStepNs = 0;
        uint64_t joltUpdateNs = 0;
        uint64_t joltCompliantNs = 0;
        uint64_t physicsPullSimulatedNs = 0;

        // ContactListenerImpl callbacks (atomic because Jolt runs multithreaded when !lockstep)
        std::atomic<uint64_t> contactValidateNs{0};
        std::atomic<uint64_t> contactValidateCalls{0};
        std::atomic<uint64_t> contactAddedNs{0};
        std::atomic<uint64_t> contactAddedCalls{0};
        std::atomic<uint64_t> contactPersistedNs{0};
        std::atomic<uint64_t> contactPersistedCalls{0};
        std::atomic<uint64_t> contactApplyMaterialNs{0};

        // RobotAssembler::StepPostPhysicsPipeline breakdown
        uint64_t postRollerFinalizeNs = 0;
        uint64_t postJointKinematics2Ns = 0;
        uint64_t postNetTransforms2Ns = 0;
        uint64_t postSensorsNs = 0;
        uint64_t beamBreakRaycastNs = 0;
        uint64_t beamBreakRaycastCalls = 0;

        // Interactive frame breakdown (Main.cpp / Engine.cpp / RenderSystem.cpp / Renderer.cpp)
        uint64_t frameCount = 0;
        uint64_t frameTotalNs = 0;
        uint64_t framePhysicsNs = 0;
        uint64_t frameUpdateNs = 0;
        uint64_t frameRenderNs = 0;
        uint64_t framePresentNs = 0;
        uint64_t frameWaitNs = 0;

        uint64_t renderPreSyncNs = 0;
        uint64_t renderSceneSystemsNs = 0;
        uint64_t renderBuildSubmission1Ns = 0;
        uint64_t renderSceneFrameNs = 0;
        uint64_t rendererPrepNs = 0;
        uint64_t rendererShadowNs = 0;
        uint64_t rendererMainPassNs = 0;
        uint64_t rendererPostNs = 0;

        uint64_t renderLimelightNs = 0;
        uint64_t limelightReadbackNs = 0;
        uint64_t limelightPboConsumeNs = 0;
        uint64_t limelightProcessPixelsNs = 0;
        uint64_t limelightJpegNs = 0;
        uint64_t limelightNt4Ns = 0;
        uint64_t limelightPboFrames = 0;
        uint64_t limelightBuildSubmission2Ns = 0;
        uint64_t limelightRenderSimCamNs = 0;
        uint64_t limelightCameraRenderCalls = 0;

        uint64_t renderDebugDrawNs = 0;
        uint64_t renderImGuiBuildNs = 0;
        uint64_t presentEndFrameNs = 0;
        uint64_t presentImGuiDrawNs = 0;
        uint64_t presentSwapBuffersNs = 0;
    };

    class SliceProfiler
    {
    public:
        static inline bool IsEnabled() noexcept { return s_enabled; }
        static inline bool IsFrameEnabled() noexcept { return s_frameEnabled; }

        static void SetEnabled(bool enabled) noexcept { s_enabled = enabled; }
        static void SetFrameEnabled(bool enabled) noexcept { s_frameEnabled = enabled; }
        static void Reset() noexcept;

        static inline SliceProfileStats& Mutable() noexcept
        {
            return t_workerStats ? *t_workerStats : s_stats;
        }
        static inline void SetThreadLocalStats(SliceProfileStats* stats) noexcept
        {
            t_workerStats = stats;
        }
        static void MergeThreadStats(const SliceProfileStats& src) noexcept;

        struct WorkerStatsScope
        {
            WorkerStatsScope(bool active, SliceProfileStats& local) noexcept
                : m_active(active), m_prev(active ? t_workerStats : nullptr)
            {
                if (m_active) t_workerStats = &local;
            }
            ~WorkerStatsScope() noexcept
            {
                if (m_active) t_workerStats = m_prev;
            }
            WorkerStatsScope(const WorkerStatsScope&) = delete;
            WorkerStatsScope& operator=(const WorkerStatsScope&) = delete;
        private:
            bool m_active;
            SliceProfileStats* m_prev;
        };

        static void PrintSliceReport(std::ostream& os, double simTimeS, double wallTimeS);
        static void PrintFrameReport(std::ostream& os);

        class ScopedNs
        {
        public:
            ScopedNs(bool active, uint64_t& dstNs) noexcept
                : m_active(active), m_dst(dstNs)
            {
                if (m_active)
                {
                    m_start = std::chrono::steady_clock::now();
                }
            }

            ~ScopedNs() noexcept
            {
                if (m_active)
                {
                    const auto elapsed = std::chrono::steady_clock::now() - m_start;
                    m_dst += static_cast<uint64_t>(
                        std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count());
                }
            }

            ScopedNs(const ScopedNs&) = delete;
            ScopedNs& operator=(const ScopedNs&) = delete;

        private:
            bool m_active;
            uint64_t& m_dst;
            std::chrono::steady_clock::time_point m_start{};
        };

        class ScopedAtomicNs
        {
        public:
            ScopedAtomicNs(bool active, std::atomic<uint64_t>& dstNs,
                           std::atomic<uint64_t>* dstCalls = nullptr) noexcept
                : m_active(active), m_dst(dstNs), m_calls(dstCalls)
            {
                if (m_active)
                {
                    m_start = std::chrono::steady_clock::now();
                }
            }

            ~ScopedAtomicNs() noexcept
            {
                if (m_active)
                {
                    const auto elapsed = std::chrono::steady_clock::now() - m_start;
                    m_dst.fetch_add(
                        static_cast<uint64_t>(
                            std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count()),
                        std::memory_order_relaxed);
                    if (m_calls)
                    {
                        m_calls->fetch_add(1, std::memory_order_relaxed);
                    }
                }
            }

            ScopedAtomicNs(const ScopedAtomicNs&) = delete;
            ScopedAtomicNs& operator=(const ScopedAtomicNs&) = delete;

        private:
            bool m_active;
            std::atomic<uint64_t>& m_dst;
            std::atomic<uint64_t>* m_calls;
            std::chrono::steady_clock::time_point m_start{};
        };

    private:
        static inline bool s_enabled = false;
        static inline bool s_frameEnabled = false;
        static inline thread_local SliceProfileStats* t_workerStats = nullptr;
        static SliceProfileStats s_stats;
    };
}
