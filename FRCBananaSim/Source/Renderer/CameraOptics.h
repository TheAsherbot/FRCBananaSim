/**
 * @file CameraOptics.h
 * @brief Simulated Limelight camera intrinsics, Brown-Conrady distortion, shutter/sensor optics, and calibration JSON I/O.
 */

#pragma once

#include "Renderer/RenderSettings.h"
#include "Robot/Schema/RobotSidecar.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/mat3x3.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <filesystem>
#include <string>
#include <vector>

namespace FRCBananaSim::Renderer
{
    enum class LimelightModelPreset : int
    {
        Limelight2Plus = 0,
        Limelight3 = 1,
        Limelight3G = 2,
        Limelight4 = 3,
        Custom = 4
    };

    struct CameraIntrinsics
    {
        int width = 1280;
        int height = 800;
        double fx = 890.0;
        double fy = 890.0;
        double cx = 640.0;
        double cy = 400.0;
        float nearPlane = 0.05f;
        float farPlane = 45.0f;

        // OpenCV Brown-Conrady distortion coefficients [k1, k2, p1, p2, k3]
        double k1 = 0.0;
        double k2 = 0.0;
        double k3 = 0.0;
        double p1 = 0.0;
        double p2 = 0.0;

        /** Returns the 3x3 OpenCV camera intrinsics matrix K (row-major logical, GLM column-major). */
        glm::mat3 CameraMatrixK() const;

        /** Horizontal field of view in degrees derived from width & fx. */
        double HorizontalFovDeg() const;

        /** Vertical field of view in degrees derived from height & fy. */
        double VerticalFovDeg() const;

        /**
         * @brief Computes a symmetric overscan scale >= 1.0 so barrel distortion
         *        does not sample outside the pinhole render target.
         */
        float ComputeRecommendedOverscanScale() const;

        /**
         * @brief Builds an OpenGL clip-space perspective projection matrix matching
         *        (fx, fy, cx, cy) at pixel size (width, height), optionally expanded
         *        symmetrically around the principal point by overscanScale.
         */
        glm::mat4 BuildOpenGLProjectionMatrix(float overscanScale = 1.0f) const;

        /** Forward Brown-Conrady distortion: undistorted normalized (x,y) -> distorted normalized (xd,yd). */
        glm::dvec2 DistortNormalized(const glm::dvec2& undistorted) const;

        /** Inverse Brown-Conrady distortion via fixed-point iteration: distorted (xd,yd) -> undistorted (x,y). */
        glm::dvec2 UndistortNormalized(const glm::dvec2& distorted, int iterations = 8) const;

        /**
         * @brief Projects a 3D world point through an OpenGL view matrix, camera intrinsics,
         *        and optional Brown-Conrady distortion into OpenCV top-left pixel coordinates.
         * @return True if point is in front of the camera (depth > nearPlane).
         */
        bool ProjectWorldPoint(
            const glm::mat4& viewGl,
            const glm::vec3& worldPos,
            glm::dvec2& outPixelTopLeft,
            double& outDepthM,
            bool applyDistortion = true) const;
    };

    struct CameraOpticsSettings
    {
        float exposureTimeMs = 4.0f;
        float gainDb = 0.0f;
        float blackLevel = 0.0f;
        bool autoNormalizeExposure = true;
        float referenceExposureMs = 4.0f;
        float exposureCompensationEv = 0.0f;

        float sensorNoiseStdDev = 0.006f;
        float shotNoiseStrength = 0.012f;
        bool monochromeNoise = false;

        bool bloomEnabled = true;
        float bloomThreshold = 1.15f;
        float bloomIntensity = 0.16f;
        ToneMapMode toneMapMode = ToneMapMode::AcesFilmic;
        float gamma = 2.2f;

        bool enableDistortion = true;
        bool enableMotionBlur = true;
        int motionBlurSamples = 12;
        bool rollingShutterEnabled = false;
        float rollingShutterReadoutMs = 12.0f;

        // Per-camera render tier override: -1 = Follow Main (default, exactly the
        // historical behavior), otherwise a RenderFidelityTier value. Explicit
        // LowLegacy selects the cheap direct-LDR camera path (no HDR/bloom/optics).
        int tierOverride = -1;
    };

    /** Resolves the fidelity tier a camera renders at given the main viewport tier. */
    RenderFidelityTier ResolveCameraRenderTier(const CameraOpticsSettings& optics, RenderFidelityTier mainTier);

    /** Which passes one camera capture runs. Pure/testable; defaults reproduce the historical pass set. */
    struct CameraPassPlan
    {
        RenderFidelityTier tier = RenderFidelityTier::LowLegacy;
        bool legacyDirect = false; // explicit Legacy: geometry straight to RGBA8 output, nothing else
        bool hdrTarget = true;
        bool bloom = false;
        bool velocityMrt = true;
        bool velMax = false;
        bool opticsPass = true;
        bool iblUpdate = false;
        bool shadowPass = false;
    };

    CameraPassPlan ComputeCameraPassPlan(
        const CameraOpticsSettings& optics,
        RenderFidelityTier mainTier,
        bool shadowProjectionEnabled);

    struct SimCameraConfig
    {
        std::string name = "limelight";
        bool enabled = true;
        std::string parentLink;
        glm::dvec3 mountOffsetNwuM{ 0.25, 0.0, 0.35 };
        double yawDeg = 0.0;
        double pitchDeg = 15.0;
        double rollDeg = 0.0;
        bool useMountRotationQuat = false;
        glm::dquat mountRotationNwuQuat{ 1.0, 0.0, 0.0, 0.0 };
        LimelightModelPreset preset = LimelightModelPreset::Limelight3G;
        CameraIntrinsics intrinsics;
        CameraOpticsSettings optics;
        bool previewInStudio = true;
        bool publishNt4 = true;
        double captureLatencyMs = 8.0;
        double pipelineLatencyMs = 6.0;
        std::string calibrationSourcePath;
    };

    enum class LimelightNT4Mode : int
    {
        Off = 0,
        Server = 1,
        Client = 2
    };

    struct CameraSystemStore
    {
        LimelightNT4Mode nt4Mode = LimelightNT4Mode::Client;
        std::string nt4ServerHost = "127.0.0.1";
        uint16_t nt4Port = 5810;
        bool occlusionRaycastEnabled = true;
        std::vector<SimCameraConfig> cameras;
    };

    struct CameraWorldPoseAndMotion
    {
        glm::vec3 worldPosEngine{ 0.0f };
        glm::quat worldRotEngine{ 1.0f, 0.0f, 0.0f, 0.0f };
        glm::vec3 forwardEngine{ 0.0f, 0.0f, 1.0f };
        glm::vec3 upEngine{ 0.0f, 1.0f, 0.0f };
        glm::vec3 linearVelEngine{ 0.0f };
        glm::vec3 angularVelEngine{ 0.0f };

        glm::mat4 viewMatrix{ 1.0f };
        glm::mat4 exposureStartViewMatrix{ 1.0f };
        glm::mat4 projectionMatrix{ 1.0f };
        glm::mat4 viewProjMatrix{ 1.0f };
        glm::mat4 exposureStartViewProjMatrix{ 1.0f };
        float overscanScale = 1.0f;
        int overscanWidth = 1280;
        int overscanHeight = 800;
    };

    /** Returns factory intrinsics & default shutter settings for a Limelight hardware preset. */
    CameraIntrinsics CreateLimelightPresetIntrinsics(LimelightModelPreset preset);

    /** Applies a Limelight hardware preset to a SimCameraConfig (keeping mount pose and name). */
    void ApplyLimelightPreset(LimelightModelPreset preset, SimCameraConfig& cam);

    /**
     * @brief Computes camera world pose, view/projection matrices, and shutter-start viewProj
     *        from parent link Engine pose & velocities.
     */
    CameraWorldPoseAndMotion ComputeCameraWorldPoseAndMotion(
        const SimCameraConfig& cam,
        const glm::vec3& parentPosEngine,
        const glm::quat& parentRotEngine,
        const glm::vec3& parentLinVelEngine,
        const glm::vec3& parentAngVelEngine);

    /**
     * @brief Loads real camera intrinsics & Brown-Conrady coefficients from OpenCV, WPILib,
     *        PhotonVision, or Limelight calibration JSON files.
     */
    bool LoadCameraCalibrationJson(
        const std::filesystem::path& path,
        CameraIntrinsics& outIntrinsics,
        std::string* outError = nullptr);

    /** Same parser as LoadCameraCalibrationJson, from an in-memory JSON document
     *  (e.g. a real Limelight's GET :5807/cal-file response body). */
    bool ParseCameraCalibrationJson(
        const std::string& jsonText,
        CameraIntrinsics& outIntrinsics,
        std::string* outError = nullptr);

    std::filesystem::path ResolveDefaultCameraStorePath();
    CameraSystemStore CreateDefaultCameraSystemStore();
    bool LoadCameraSystemStore(const std::filesystem::path& path, CameraSystemStore& outStore, std::string* outError = nullptr);
    bool SaveCameraSystemStore(const std::filesystem::path& path, const CameraSystemStore& store, std::string* outError = nullptr);

    /** Converts a RobotSidecar camera definition into a Renderer SimCameraConfig. */
    SimCameraConfig SimCameraConfigFromSidecar(const Robot::Schema::RobotCameraConfig& sidecarCam);

    const char* ToString(LimelightModelPreset preset);
    const char* ToString(LimelightNT4Mode mode);
}
