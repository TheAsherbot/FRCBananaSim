/**
 * @file VisionValidationRunner.h
 * @brief Automated Block 11 pixel-vision validation & stress sweeps (Distance, Grazing Angle,
 *        Spin Motion Blur, Arena Glare/Exposure) with CSV/JSON report export.
 */

#pragma once

#include "Renderer/CameraOptics.h"
#include "Renderer/Renderer.h"
#include "Robot/Schema/RobotSidecar.h"

#include <filesystem>
#include <string>
#include <vector>

namespace FRCBananaSim::Vision
{
    enum class ValidationSweepKind : int
    {
        Distance = 0,
        GrazingAngle = 1,
        SpinBlur = 2,
        GlareExposure = 3
    };

    struct ValidationSamplePoint
    {
        ValidationSweepKind kind = ValidationSweepKind::Distance;
        std::string paramLabel;
        double paramValue = 0.0;
        bool detected = false;
        double detectionRatePct = 0.0;
        double mt1ErrorCm = 0.0;
        double mt1YawErrorDeg = 0.0;
        double mt2ErrorCm = 0.0;
        double mt2YawErrorDeg = 0.0;
        double ippeAmbiguity = 0.0;
        double reprojRmsePx = 0.0;
        double effectiveFpsCap = 0.0;
    };

    struct ValidationSweepReport
    {
        ValidationSweepKind kind = ValidationSweepKind::Distance;
        std::string title;
        std::string xAxisLabel;
        std::vector<ValidationSamplePoint> samples;
    };

    class VisionValidationRunner
    {
    public:
        static ValidationSweepReport RunSweep(
            ValidationSweepKind kind,
            Renderer::Renderer& renderer,
            const Robot::Schema::RobotCameraConfig& camConfig,
            const Robot::Schema::VisionPipelineConfig* activePipe = nullptr,
            double effectiveFpsCap = 30.0);

        static std::vector<ValidationSweepReport> RunAllSweeps(
            Renderer::Renderer& renderer,
            const Robot::Schema::RobotCameraConfig& camConfig,
            const Robot::Schema::VisionPipelineConfig* activePipe = nullptr,
            double effectiveFpsCap = 30.0);

        static bool ExportReportsCsv(
            const std::filesystem::path& path,
            const std::vector<ValidationSweepReport>& reports,
            std::string* outError = nullptr);

        static bool ExportReportsJson(
            const std::filesystem::path& path,
            const std::vector<ValidationSweepReport>& reports,
            std::string* outError = nullptr);
    };
}
