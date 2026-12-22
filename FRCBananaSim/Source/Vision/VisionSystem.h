/**
 * @file VisionSystem.h
 * @brief Block 11 pixel-only vision manager: SystemCore CM5 CPU budget, Pipeline FPS Cap + calibrated.json
 *        integration, AprilTag/Color/ONNX pixel solvers, LatencyRingBuffer, and gated headless fallback.
 */

#pragma once

#include "Calibration/CalibrationOverlay.h"
#include "Field/FieldLoader.h"
#include "Field/FieldSchema.h"
#include "Field/PieceManager.h"
#include "Renderer/CameraOptics.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Vision/LimelightProfileStore.h"
#include "Vision/VisionTypes.h"

#include <array>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace FRCBananaSim::Vision
{
    class AprilTagPnPSolver;
    class OnnxObjectDetector;
    class LatencyRingBuffer;

    struct CameraRuntimeState
    {
        Robot::Schema::RobotCameraConfig sidecarDefault;
        Robot::Schema::RobotCameraConfig config;
        Renderer::SimCameraConfig renderConfig;
        // Per-camera visual tuning from limelight_profiles.json (has=false = historical defaults).
        LimelightVisualOverride visual;
        Renderer::CameraWorldPoseAndMotion worldPose;
        LimelightVisionResult result;

        // Runtime power state: every Limelight starts INACTIVE at sim start / configure,
        // regardless of sidecar `enabled` (which only defines that the camera exists).
        // Turned on/off individually from the Studio panel / web UI; never persisted.
        bool runtimeActive = false;

        // Live NT4 subscriber controls
        std::array<double, 4> ntCrop{ -1.0, 1.0, -1.0, 1.0 };
        bool hasNtCrop = false;
        int ntLedMode = 0;
        int ntCamMode = 0;
        int ntStreamMode = 0;
        std::vector<int> fiducialIdFilters;
        double fiducialDownscale = 0.0;
        int imuModeOverride = -1;
        bool hasCameraPoseOverride = false;
        std::array<double, 6> cameraPoseRobotSpaceOverride{}; // fwd, right, up, roll, pitch, yaw (deg)
        bool hasRobotOrientation = false;
        double robotOrientationSetSimTimeS = -1e9;
        std::array<double, 6> robotOrientationSet{}; // yaw, yawRate, pitch, pitchRate, roll, rollRate

        // Timing, Pipeline FPS Cap & Calibration Overlay
        double sensorFps = 90.0;
        double pipelineFpsCap = 30.0;
        bool hasCalibratedFpsCap = false;
        double calibratedFpsCapHz = 0.0;
        // calibrated.json overlay overrides fetched/entered in the Calibration
        // Configurator (cameras.<name>.*); applied over sidecar/profile defaults.
        bool hasCalibratedIntrinsics = false;
        Renderer::CameraIntrinsics calibratedIntrinsics{};
        bool hasCalibratedCaptureLatency = false;
        double calibratedCaptureLatencyMs = 0.0;
        bool hasCalibratedPipelineLatency = false;
        double calibratedPipelineLatencyMs = 0.0;
        bool hasCalibratedExposure = false;
        double calibratedExposureTimeMs = 0.0;
        bool hasCalibratedGain = false;
        double calibratedGain = 1.0;
        double effectiveFps = 30.0;
        double currentSimTimeS = 0.0;
        double accumulatorS = 0.0;
        bool dueThisStep = false;
        uint32_t frameCounter = 0;

        // Post-solve Ground Truth diagnostics only (never read by pixel solvers)
        bool hasLastGtPose = false;
        glm::dvec3 lastGtRobotPosBlueM{ 0.0 };
        double lastGtRobotYawDeg = 0.0;
    };

    class VisionSystem
    {
    public:
        VisionSystem();
        ~VisionSystem();

        VisionSystem(const VisionSystem&) = delete;
        VisionSystem& operator=(const VisionSystem&) = delete;

        void ConfigureFromSidecar(
            const std::vector<Robot::Schema::RobotCameraConfig>& sidecarCameras,
            const LimelightProfileStore& profileStore,
            const std::string& robotKey,
            const Calibration::CalibrationOverlay* calibrationOverlay = nullptr,
            const Calibration::CalibrationSourceHashes* sourceHashes = nullptr);

        void ApplyCalibrationOverlay(
            const Calibration::CalibrationOverlay& calibrationOverlay,
            const Calibration::CalibrationSourceHashes& sourceHashes,
            bool allowStale = false);

        void EnableVirtualFallbackCamera(bool enable);

        /**
         * @brief Turns one Limelight on/off at runtime. Cameras start inactive; turning on
         *        starts capture/detect/publish at the capped FPS, turning off clears the
         *        result (tv=0, zeroed botpose) so one cleared state is published to NT4
         *        and no stale pose remains. Not persisted anywhere.
         */
        bool SetCameraActive(size_t camIndex, bool active);
        bool IsCameraActive(size_t camIndex) const;

        bool IsVirtualFallbackActive() const { return virtualFallbackActive_; }

        /**
         * @brief Headless fail-closed policy: non-GL analytical vision is disabled by default
         *        and only runs when explicitly enabled (--allow-analytical-vision-headless).
         */
        void SetAllowAnalyticalHeadless(bool allow) { allowAnalyticalHeadless_ = allow; }
        bool IsAnalyticalHeadlessAllowed() const { return allowAnalyticalHeadless_; }

        /**
         * @brief Seeded sensor noise for the ANALYTICAL (headless) Limelight path only,
         *        mirroring IMU/encoder SetNoiseEnabled. Off by default: analytical
         *        botpose/corners are then exact (zero perturbation, zero stddevs).
         *        When on, corner + MT1/MT2 pose perturbation is drawn from the
         *        counter-based NoiseStream keyed by (seed, robotSlot, camera name,
         *        channel, frame counter), so the same seed reproduces the same
         *        stream at any sim speed. Amplitude comes from the camera's
         *        optics.sensorNoiseStdDev stddev path, multiplied by scale (0..2).
         *        The pixel (Full) path is never touched here: it already carries
         *        optics noise in the render shader, so adding this there would
         *        double-count (Docs/SensorNoiseGuide.md).
         */
        void SetSensorNoise(bool enabled, uint64_t seed, double scale = 1.0,
                            uint32_t robotSlot = 0)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            sensorNoiseEnabled_ = enabled;
            sensorNoiseSeed_ = seed;
            sensorNoiseScale_ = scale;
            sensorNoiseRobotSlot_ = robotSlot;
        }
        bool IsSensorNoiseEnabled() const { return sensorNoiseEnabled_; }

        /** Computes SystemCore CM5 CPU load, pipeline FPS cap, and dueThisStep flags. */
        void UpdateCpuBudget(double simDtS);
        const SystemCoreCpuStats& GetCpuStats() const { return cpuStats_; }

        size_t GetCameraCount() const;
        std::vector<CameraRuntimeState> SnapshotCameras() const;
        const std::vector<CameraRuntimeState>& GetCameras() const { return cameras_; }
        std::vector<CameraRuntimeState>& GetCameras() { return cameras_; }
        CameraRuntimeState* FindCameraByName(const std::string& name);
        CameraRuntimeState* FindCameraByTable(const std::string& ntTable);
        std::string GetPreferredAprilTagFamily() const;

        void NeedCameraReadbackPlanes(size_t camIndex, bool hasMjpeg, bool& outNeedRgba, bool& outNeedGray) const;

        /** Updates world pose + motion for a single camera from its parent link Engine pose & velocities. */
        void UpdateCameraPoseAndMotion(
            size_t camIndex,
            const glm::vec3& parentPosEngine,
            const glm::quat& parentRotEngine,
            const glm::vec3& parentLinVelEngine,
            const glm::vec3& parentAngVelEngine,
            const glm::dvec3& chassisPosWpiNwu,
            double chassisRollDeg,
            double chassisPitchDeg,
            double chassisYawDeg,
            double fieldLengthM,
            double fieldWidthM);

        /**
         * @brief Block 11 primary vision path: runs 100% pixel-based solvers (AprilTag / Color / ONNX)
         *        on async PBO readback pixels and enqueues result into the per-camera LatencyRingBuffer.
         */
        void ProcessCameraPixels(
            size_t camIndex,
            const CapturedCameraFrame& frame,
            const std::vector<Field::AprilTag>& aprilTags,
            double fieldLengthM,
            double fieldWidthM,
            int detectorThreads = 1);

        using JpegEncodeFn = bool(*)(
            int width,
            int height,
            const uint8_t* rgbaTopToBottom,
            int quality,
            std::vector<uint8_t>& outJpeg,
            std::vector<uint8_t>& scratchRgb);

        struct AsyncFrameSubmission
        {
            size_t camIndex = 0;
            int width = 0;
            int height = 0;
            double captureSimTimeS = 0.0;
            double pboReadbackMs = 0.0;
            std::vector<uint8_t> rgbaTopToBottom;
            std::vector<uint8_t> grayTopToBottom;
            std::shared_ptr<const std::vector<Field::AprilTag>> aprilTags;
            double fieldLengthM = 16.54;
            double fieldWidthM = 8.21;
            int detectorThreads = 2;
            bool encodeJpeg = false;
            int jpegQuality = 80;
            JpegEncodeFn jpegEncoder = nullptr;
            bool generateDebugMask = false;
        };

        /** Enqueues a completed PBO frame onto the async vision worker (latest-frame-wins per camera, zero blocking). */
        void SubmitAsyncCameraFrame(AsyncFrameSubmission&& job);

        /** Blocks until all queued/running async pixel solves complete (for cleanup / deterministic tests). */
        void WaitForAsyncIdle();

        /** Stops and joins the async vision worker thread (e.g. when switching to Main Thread Only mode). */
        void StopAsyncWorker();

        /** Returns true while the background Vision worker thread is alive. */
        bool IsAsyncWorkerRunning() const
        {
            std::lock_guard<std::mutex> aLock(asyncMutex_);
            return workerStarted_;
        }

        /**
         * @brief Flushes ready LatencyRingBuffer packets up to currentSimTimeS into camera results.
         * @return True if at least one camera updated its published result.
         */
        bool FlushReadyResults(double currentSimTimeS);

        /**
         * @brief Legacy Block 10 analytical solver — fails closed unless SetAllowAnalyticalHeadless(true)
         *        is explicitly enabled for non-GL Fleet headless runs.
         */
        void EvaluateCamera(
            size_t camIndex,
            const std::vector<Field::AprilTag>& aprilTags,
            double fieldLengthM,
            double fieldWidthM,
            const Field::PieceManager* pieces,
            const OcclusionRayFn& occlusionRay = OcclusionRayFn{},
            const std::vector<LiveGamePiece>* livePieces = nullptr);

        // Debug binary HSV mask preview (Tab 2)
        void SetGenerateDebugMask(size_t camIndex, bool enable);
        bool CopyDebugMaskRgba(size_t camIndex, int& outWidth, int& outHeight, std::vector<uint8_t>& outRgba) const;

        // MJPEG Frame Buffer Cache + Viewer Demand Tracking
        void SetJpegFrame(size_t camIndex, std::vector<uint8_t> jpegBytes);
        bool CopyJpegFrame(size_t camIndex, std::vector<uint8_t>& outBytes) const;
        void AddMjpegSubscriber(size_t camIndex, int delta);
        bool HasMjpegSubscribers(size_t camIndex) const;

        // Thread-safe REST / Web UI helpers
        std::string BuildStatusJson(size_t camIndex) const;
        std::string BuildResultsJson(size_t camIndex) const;
        std::string BuildConfigJson(size_t camIndex) const;
        bool ApplyConfigJsonPatch(
            size_t camIndex,
            const std::string& jsonText,
            LimelightProfileStore& profileStore,
            const std::filesystem::path& storePath,
            const std::string& robotKey,
            std::string* outError = nullptr);
        bool ResetCameraToSidecarDefaults(
            size_t camIndex,
            LimelightProfileStore& profileStore,
            const std::filesystem::path& storePath,
            const std::string& robotKey);

    private:
        struct CameraSolverContext
        {
            std::unique_ptr<AprilTagPnPSolver> aprilTagSolver;
            std::unique_ptr<OnnxObjectDetector> onnxDetector;
            std::unique_ptr<LatencyRingBuffer> latencyRing;
            std::unique_ptr<std::mutex> solveMutex;
            bool generateDebugMask = false;
            std::vector<uint8_t> debugMaskRgba;
            int debugMaskWidth = 0;
            int debugMaskHeight = 0;
        };

        struct PendingAsyncJob
        {
            bool hasPending = false;
            AsyncFrameSubmission job;
        };

        void EnsureAsyncWorkerStarted();
        void AsyncWorkerLoop();
        void ProcessFrameImpl(
            size_t camIndex,
            const CapturedCameraFrame& frame,
            const std::vector<Field::AprilTag>& aprilTags,
            double fieldLengthM,
            double fieldWidthM,
            int detectorThreads,
            bool encodeJpeg,
            int jpegQuality,
            JpegEncodeFn jpegEncoder,
            std::vector<uint8_t>& scratchRgb);

        const Robot::Schema::VisionPipelineConfig* ResolveActivePipeline(const CameraRuntimeState& cam) const;
        bool SetCameraActiveLocked(size_t camIndex, bool active);
        void ClearCameraResultLocked(size_t camIndex);
        void RefreshCameraFpsCap(CameraRuntimeState& st) const;
        void ApplyCameraCalibrationOverlay(
            CameraRuntimeState& st,
            const Calibration::CalibrationOverlay& overlay,
            const Calibration::CalibrationSourceHashes& sourceHashes,
            bool allowStale) const;
        void EvaluateCameraAnalytical(
            size_t camIndex,
            const std::vector<Field::AprilTag>& aprilTags,
            double fieldLengthM,
            double fieldWidthM,
            const Field::PieceManager* pieces,
            const OcclusionRayFn& occlusionRay,
            const std::vector<LiveGamePiece>* livePieces);

        mutable std::mutex mutex_;
        std::vector<CameraRuntimeState> cameras_;
        std::vector<CameraSolverContext> solverContexts_;
        std::vector<std::vector<uint8_t>> jpegBuffers_;
        std::vector<int> mjpegSubscriberCounts_;
        SystemCoreCpuStats cpuStats_;
        bool virtualFallbackActive_ = false;
        bool allowAnalyticalHeadless_ = false;
        // Analytical-path seeded sensor noise (see SetSensorNoise). Default off.
        bool sensorNoiseEnabled_ = false;
        uint64_t sensorNoiseSeed_ = 1337;
        double sensorNoiseScale_ = 1.0;
        uint32_t sensorNoiseRobotSlot_ = 0;
        std::string robotKey_ = "default";

        mutable std::mutex asyncMutex_;
        std::condition_variable asyncCv_;
        std::condition_variable asyncIdleCv_;
        std::vector<PendingAsyncJob> pendingAsyncJobs_;
        size_t asyncCursor_ = 0;
        bool workerStarted_ = false;
        bool stopWorker_ = false;
        bool workerBusy_ = false;
        std::thread asyncWorker_;
    };
}
