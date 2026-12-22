/**
 * @file AprilTagPnPSolver.h
 * @brief 100% pixel-based AprilTag detector (AprilRobotics/apriltag) and distortion-aware PnP solver
 *        (IPPE-Square single-tag ambiguity, multi-tag Levenberg-Marquardt, MegaTag2, dynamic stddevs).
 */

#pragma once

#include "Field/FieldLoader.h"
#include "Renderer/CameraOptics.h"
#include "Robot/Schema/RobotSidecar.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/mat3x3.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

struct apriltag_detector;
struct apriltag_family;
struct image_u8;

namespace FRCBananaSim::Vision
{
    struct DetectedTagPixel
    {
        int id = -1;
        int hamming = 0;
        float decisionMargin = 0.0f;
        std::array<glm::dvec2, 4> cornersDistortedPx{};
        std::array<glm::dvec2, 4> cornersUndistortedPx{};
        glm::dvec2 centerDistortedPx{ 0.0 };
        glm::dvec2 centerUndistortedPx{ 0.0 };
        double taPct = 0.0;
        double txDeg = 0.0;
        double tyDeg = 0.0;
        double txncDeg = 0.0;
        double tyncDeg = 0.0;
        double distToCamM = 0.0;
        double distToRobotM = 0.0;
        double ambiguity = 0.0;
    };

    struct IpPeSquareResult
    {
        bool valid = false;
        glm::dmat3 R_cam_tag{ 1.0 }; // maps tag local (+x right, +y down, +z into tag) -> OpenCV cam
        glm::dvec3 t_cam_tag{ 0.0 };
        double reprojectionRmsePx1 = 0.0;
        glm::dmat3 R_cam_tag_alt{ 1.0 };
        glm::dvec3 t_cam_tag_alt{ 0.0 };
        double reprojectionRmsePx2 = 0.0;
        double ambiguity = 1.0; // e1 / max(e2, 1e-9)
    };

    struct AprilTagSolveOutput
    {
        bool valid = false;
        std::vector<DetectedTagPixel> detections;
        int bestTagIndex = -1;

        // Solved WPILib Blue NWU robot poses (MegaTag1 & MegaTag2)
        bool hasMt1 = false;
        glm::dvec3 mt1RobotPosBlueM{ 0.0 };
        glm::dvec3 mt1RobotRpyDeg{ 0.0 };
        double mt1ReprojRmsePx = 0.0;

        bool hasMt2 = false;
        glm::dvec3 mt2RobotPosBlueM{ 0.0 };
        glm::dvec3 mt2RobotRpyDeg{ 0.0 };
        double mt2ReprojRmsePx = 0.0;

        std::array<double, 12> stddevs{}; // MT1[6] + MT2[6]
        double computeMs = 0.0;
    };

    class AprilTagPnPSolver
    {
    public:
        AprilTagPnPSolver() = default;
        ~AprilTagPnPSolver();

        AprilTagPnPSolver(const AprilTagPnPSolver&) = delete;
        AprilTagPnPSolver& operator=(const AprilTagPnPSolver&) = delete;
        AprilTagPnPSolver(AprilTagPnPSolver&& other) noexcept;
        AprilTagPnPSolver& operator=(AprilTagPnPSolver&& other) noexcept;

        /**
         * @brief Runs pure-pixel apriltag_detector_detect on grayscale pixels and solves PnP.
         *        The aprilTags parameter is used strictly as the static field map (tag ID -> 3D pose)
         *        after pixel detection succeeds; never for analytical visibility/projection.
         */
        AprilTagSolveOutput DetectAndSolve(
            const uint8_t* grayTopToBottom,
            int width,
            int height,
            const Renderer::SimCameraConfig& camConfig,
            const Robot::Schema::VisionPipelineConfig& pipe,
            const std::array<double, 4>& cropRect,
            const std::vector<int>& fiducialIdFilters,
            const std::vector<Field::AprilTag>& aprilTags,
            double fieldLengthM,
            double fieldWidthM,
            bool hasRobotOrientation,
            const std::array<double, 6>& robotOrientationSet,
            double tagSizeM = 0.1651,
            int detectorThreads = 1);

        /**
         * @brief Iterative Newton-Raphson inverse Brown-Conrady undistortion.
         */
        static glm::dvec2 UndistortNormalizedNewton(
            const Renderer::CameraIntrinsics& intr,
            const glm::dvec2& distortedNorm,
            int iterations = 6);

        /**
         * @brief Analytical IPPE-Square pose solver with LM refinement for both planar ambiguity branches.
         */
        static IpPeSquareResult SolvePnPIppeSquare(
            const std::array<glm::dvec2, 4>& undistortedNormCorners,
            double tagSizeM,
            double fx,
            double fy);

        /**
         * @brief Multi-tag (or single-tag) 6-DOF Levenberg-Marquardt PnP in Engine world coordinates.
         * @param cornersWorldEng 4*N world positions matching cornersUndistortedNorm.
         */
        static bool SolvePnPMultiTagLM(
            const std::vector<glm::dvec3>& cornersWorldEng,
            const std::vector<glm::dvec2>& cornersUndistortedNorm,
            const Renderer::CameraIntrinsics& intr,
            glm::dmat3& ioR_cv_world,
            glm::dvec3& ioT_cv_world,
            double& outRmsePx,
            int maxIters = 20);

        /**
         * @brief MegaTag2 yaw/orientation-constrained translation solver across all visible tag corners.
         */
        static bool SolveMegaTag2YawConstrained(
            const std::vector<glm::dvec3>& cornersWorldEng,
            const std::vector<glm::dvec2>& cornersUndistortedNorm,
            const Renderer::CameraIntrinsics& intr,
            const glm::dmat3& fixedR_cv_world,
            glm::dvec3& outCamPosWorldEng,
            double& outRmsePx);

    private:
        void EnsureDetector(const std::string& familyName, double decimate, int detectorThreads = 1);
        void DestroyDetector();

        apriltag_detector* detector_ = nullptr;
        apriltag_family* family_ = nullptr;
        image_u8* cachedImage_ = nullptr;
        std::string activeFamilyName_;
    };
}
