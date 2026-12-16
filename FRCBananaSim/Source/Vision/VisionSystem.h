/**
 * @file VisionSystem.h
 * @brief Runtime vision camera manager, SystemCore CM5 CPU budget model, and Block 10 analytical Limelight solver.
 */

#pragma once

#include "Field/FieldLoader.h"
#include "Field/FieldSchema.h"
#include "Field/PieceManager.h"
#include "Renderer/CameraOptics.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Vision/LimelightProfileStore.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

namespace FRCBananaSim::Vision
{
    using OcclusionRayFn = std::function<bool(const glm::vec3& originEngine, const glm::vec3& targetEngine)>;

    struct LiveGamePiece
    {
        std::string typeId = "fuel";
        glm::vec3 worldPosEngine{ 0.0f };
        double diameterM = 0.15;
    };

    struct VisionOverlayBox
    {
        std::string label;
        std::string kind = "apriltag"; // "apriltag", "detector", "color"
        int id = -1;
        std::array<glm::dvec2, 4> cornersPx{};
        double tx = 0.0;
        double ty = 0.0;
        double ta = 0.0;
        double distM = 0.0;
    };

    struct LimelightVisionResult
    {
        bool valid = false;
        double tv = 0.0;
        double tx = 0.0;
        double ty = 0.0;
        double txnc = 0.0;
        double tync = 0.0;
        double ta = 0.0;
        double tid = -1.0;
        std::string tclass;
        double cl = 6.0;
        double tl = 4.0;
        uint64_t hb = 0;
        int activePipeline = 0;
        std::string activePipelineType = "apriltag";

        std::vector<double> t2d;           // 17 doubles
        std::vector<double> tcornxy;       // 2 * 4 * N pixel corners
        std::vector<double> rawfiducials;  // 7 * N: id, txnc, tync, ta, distToCam, distToRobot, ambiguity
        std::vector<double> rawdetections; // 12 * N: classId, txnc, tync, ta, x0..y3
        std::vector<double> botpose;       // 11 doubles
        std::vector<double> botpose_wpiblue;     // 11 doubles
        std::vector<double> botpose_wpired;      // 11 doubles
        std::vector<double> botpose_orb;         // 11 doubles
        std::vector<double> botpose_orb_wpiblue; // 11 doubles
        std::vector<double> botpose_orb_wpired;  // 11 doubles
        std::vector<double> stddevs;             // 12 doubles (MT1[6] + MT2[6])
        std::vector<double> camerapose_robotspace;  // 6 doubles
        std::vector<double> camerapose_targetspace; // 6 doubles
        std::vector<double> targetpose_cameraspace; // 6 doubles
        std::vector<double> targetpose_robotspace;  // 6 doubles
        std::vector<double> botpose_targetspace;    // 6 doubles

        std::string jsonDump;
        std::vector<VisionOverlayBox> overlays;
    };

    struct SystemCoreCpuStats
    {
        int activeSystemCoreCameras = 0;
        double totalCpuLoadPct = 0.0;
        double latencyPenaltyMs = 0.0;
        double fpsScale = 1.0;
    };

    struct CameraRuntimeState
    {
        Robot::Schema::RobotCameraConfig sidecarDefault;
        Robot::Schema::RobotCameraConfig config;
        Renderer::SimCameraConfig renderConfig;
        Renderer::CameraWorldPoseAndMotion worldPose;
        LimelightVisionResult result;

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
        std::array<double, 6> robotOrientationSet{}; // yaw, yawRate, pitch, pitchRate, roll, rollRate

        // Timing & effective rate under SystemCore throttling
        double effectiveFps = 90.0;
        double accumulatorS = 0.0;
        bool dueThisStep = true;
        uint32_t frameCounter = 0;
    };

    class VisionSystem
    {
    public:
        void ConfigureFromSidecar(
            const std::vector<Robot::Schema::RobotCameraConfig>& sidecarCameras,
            const LimelightProfileStore& profileStore,
            const std::string& robotKey);

        void EnableVirtualFallbackCamera(bool enable);
        bool IsVirtualFallbackActive() const { return virtualFallbackActive_; }

        /** Computes SystemCore CM5 CPU load, latency penalty, and FPS scaling across active systemcore_usb cameras. */
        void UpdateCpuBudget(double simDtS);
        const SystemCoreCpuStats& GetCpuStats() const { return cpuStats_; }

        size_t GetCameraCount() const { return cameras_.size(); }
        const std::vector<CameraRuntimeState>& GetCameras() const { return cameras_; }
        std::vector<CameraRuntimeState>& GetCameras() { return cameras_; }
        CameraRuntimeState* FindCameraByName(const std::string& name);
        CameraRuntimeState* FindCameraByTable(const std::string& ntTable);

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
         * @brief Runs Block 10 analytical pipeline evaluation (AprilTag / Detector / Color + Jolt raycast occlusion).
         * // TODO(Block 11): Replace entire analytical projection/occlusion/noise solver with real AprilTag solvePnP on async PBO readback frames.
         */
        void EvaluateCamera(
            size_t camIndex,
            const std::vector<Field::AprilTag>& aprilTags,
            double fieldLengthM,
            double fieldWidthM,
            const Field::PieceManager* pieces,
            const OcclusionRayFn& occlusionRay = OcclusionRayFn{},
            const std::vector<LiveGamePiece>* livePieces = nullptr);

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
        const Robot::Schema::VisionPipelineConfig* ResolveActivePipeline(const CameraRuntimeState& cam) const;

        mutable std::mutex mutex_;
        std::vector<CameraRuntimeState> cameras_;
        std::vector<std::vector<uint8_t>> jpegBuffers_;
        std::vector<int> mjpegSubscriberCounts_;
        SystemCoreCpuStats cpuStats_;
        bool virtualFallbackActive_ = false;
        std::string robotKey_ = "default";
    };
}
