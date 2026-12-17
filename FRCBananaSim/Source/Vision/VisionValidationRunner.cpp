/**
 * @file VisionValidationRunner.cpp
 * @brief Runs deterministic OpenGL PBR AprilTag sweeps (Distance, Angle, Spin Blur, Glare)
 *        using real rendered pixels, async PBO readback, and AprilTagPnPSolver.
 */

#include "Vision/VisionValidationRunner.h"
#include "Field/FieldSchema.h"
#include "Vision/AprilTagPnPSolver.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace FRCBananaSim::Vision
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;

        double DegToRad(double deg) { return deg * (kPi / 180.0); }

        double WrapDeg180(double deg)
        {
            while (deg > 180.0) deg -= 360.0;
            while (deg < -180.0) deg += 360.0;
            return deg;
        }

        std::vector<uint8_t> RgbaToGray(const std::vector<uint8_t>& rgba, int w, int h)
        {
            std::vector<uint8_t> gray(static_cast<size_t>(w) * static_cast<size_t>(h));
            for (size_t i = 0; i < gray.size(); ++i)
            {
                const uint32_t r = rgba[i * 4u + 0];
                const uint32_t g = rgba[i * 4u + 1];
                const uint32_t b = rgba[i * 4u + 2];
                gray[i] = static_cast<uint8_t>((77u * r + 150u * g + 29u * b + 128u) >> 8);
            }
            return gray;
        }
    } // namespace

    ValidationSweepReport VisionValidationRunner::RunSweep(
        ValidationSweepKind kind,
        Renderer::Renderer& renderer,
        const Robot::Schema::RobotCameraConfig& camConfig,
        const Robot::Schema::VisionPipelineConfig* activePipe,
        double effectiveFpsCap)
    {
        ValidationSweepReport report;
        report.kind = kind;

        if (!renderer.IsValid()) return report;

        const double fieldLenM = 16.54;
        const double fieldWidM = 8.21;

        // Place a bright tag36h11 ID 7 board at (8.0, 4.105, 0.85) facing -X (yaw = 180 deg)
        Field::AprilTag refTag;
        refTag.id = 7;
        refTag.pos = glm::dvec3(8.0, 4.105, 0.85);
        refTag.yawDeg = 180.0;
        const std::vector<Field::AprilTag> tags = { refTag };

        const glm::dvec3 tagCenterEng = Field::FieldCoords::WpiNwuToEngine(refTag.pos, fieldLenM, fieldWidM);
        const float tagYawRad = static_cast<float>(DegToRad(refTag.yawDeg));
        const glm::vec3 tagNormalEng(std::sin(tagYawRad), 0.0f, std::cos(tagYawRad));
        const glm::vec3 tagRightEng(std::cos(tagYawRad), 0.0f, -std::sin(tagYawRad));
        const glm::vec3 tagUpEng(0.0f, 1.0f, 0.0f);

        Renderer::AprilTagQuadSubmission tagQuad;
        tagQuad.centerEngine = glm::vec3(tagCenterEng);
        tagQuad.rightEngine = tagRightEng;
        tagQuad.upEngine = tagUpEng;
        tagQuad.normalEngine = tagNormalEng;
        tagQuad.tagSizeM = 0.1651f;
        tagQuad.tagId = refTag.id;
        tagQuad.family = activePipe ? activePipe->tagFamily : "tag36h11";
        tagQuad.roughness = (kind == ValidationSweepKind::GlareExposure) ? 0.12f : 0.42f;
        const std::vector<Renderer::AprilTagQuadSubmission> quads = { tagQuad };

        // Neutral backing wall behind tag (thin 4cm along tag normal, 1.6m wide x 1.4m tall)
        const glm::vec3 wallCenter = glm::vec3(tagCenterEng) - tagNormalEng * 0.03f;
        Renderer::PrimitiveInstance wallInst;
        wallInst.model = glm::translate(glm::mat4(1.0f), wallCenter)
            * glm::scale(glm::mat4(1.0f), glm::vec3(1.6f, 1.4f, 0.04f));
        wallInst.normalMatrix = glm::mat3(1.0f);
        wallInst.color = glm::vec4(0.32f, 0.34f, 0.37f, 1.0f);

        Renderer::RenderFrameSubmission sub;
        sub.opaquePrimitives.push_back({ Renderer::Components::PrimitiveShape::Cube, &wallInst, 1 });
        sub.aprilTagQuads = &quads;

        Renderer::SimCameraConfig simCam = Renderer::SimCameraConfigFromSidecar(camConfig);
        simCam.name = "__validation_cam__";
        simCam.enabled = true;
        simCam.mountOffsetNwuM = { 0.0, 0.0, 0.85 };
        simCam.yawDeg = 0.0;
        simCam.pitchDeg = 0.0;
        simCam.rollDeg = 0.0;
        simCam.useMountRotationQuat = false;
        simCam.optics.bloomEnabled = (kind == ValidationSweepKind::GlareExposure);

        Robot::Schema::VisionPipelineConfig pipe = activePipe ? *activePipe : Robot::Schema::VisionPipelineConfig{};
        pipe.type = "apriltag";
        pipe.enableMegaTag2 = true;

        std::vector<double> values;
        if (kind == ValidationSweepKind::Distance)
        {
            report.title = "Distance Sweep (0.5 m -> 8.0 m)";
            report.xAxisLabel = "Distance (m)";
            values = { 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0 };
        }
        else if (kind == ValidationSweepKind::GrazingAngle)
        {
            report.title = "Grazing Incidence Angle Sweep (0 -> 75 deg)";
            report.xAxisLabel = "Incidence Angle (deg)";
            values = { 0.0, 15.0, 30.0, 45.0, 55.0, 65.0, 75.0 };
        }
        else if (kind == ValidationSweepKind::SpinBlur)
        {
            report.title = "Spin Motion Blur Sweep (0 -> 540 deg/s)";
            report.xAxisLabel = "Angular Velocity (deg/s)";
            values = { 0.0, 90.0, 180.0, 270.0, 360.0, 450.0, 540.0 };
        }
        else
        {
            report.title = "Arena Glare & Exposure Sweep (0.5 -> 25 ms)";
            report.xAxisLabel = "Exposure (ms)";
            values = { 0.5, 1.0, 2.0, 4.0, 8.0, 14.0, 20.0, 25.0 };
        }

        AprilTagPnPSolver solver;
        const std::array<double, 4> fullCrop{ -1.0, 1.0, -1.0, 1.0 };

        for (double val : values)
        {
            double distM = 2.0;
            double angleDeg = 0.0;
            double spinDegS = 0.0;
            Renderer::SimCameraConfig stepCam = simCam;

            if (kind == ValidationSweepKind::Distance)
            {
                distM = val;
            }
            else if (kind == ValidationSweepKind::GrazingAngle)
            {
                angleDeg = val;
            }
            else if (kind == ValidationSweepKind::SpinBlur)
            {
                spinDegS = val;
                stepCam.optics.enableMotionBlur = true;
                stepCam.optics.motionBlurSamples = 16;
                stepCam.optics.exposureTimeMs = std::max(stepCam.optics.exposureTimeMs, 8.0f);
            }
            else if (kind == ValidationSweepKind::GlareExposure)
            {
                stepCam.optics.exposureTimeMs = static_cast<float>(val);
                stepCam.optics.autoNormalizeExposure = false;
                stepCam.optics.gainDb = (val > 12.0) ? 10.0f : 0.0f;
                stepCam.optics.bloomIntensity = 0.65f;
                stepCam.optics.bloomThreshold = 0.85f;
            }

            // Position robot at distM along the angled ray from the tag, facing the tag
            const double angRad = DegToRad(angleDeg);
            const double rxBlue = refTag.pos.x - distM * std::cos(angRad);
            const double ryBlue = refTag.pos.y - distM * std::sin(angRad);
            const double robotYawDeg = WrapDeg180(angleDeg);

            const glm::dvec3 robotPosEng = Field::FieldCoords::WpiNwuToEngine(glm::dvec3(rxBlue, ryBlue, 0.0), fieldLenM, fieldWidM);
            const glm::quat robotRotEng = glm::angleAxis(static_cast<float>(DegToRad(robotYawDeg)), glm::vec3(0.0f, 1.0f, 0.0f));
            const glm::vec3 angVelEng(0.0f, static_cast<float>(DegToRad(spinDegS)), 0.0f);

            const auto camPose = Renderer::ComputeCameraWorldPoseAndMotion(
                stepCam,
                glm::vec3(robotPosEng),
                robotRotEng,
                glm::vec3(0.0f),
                angVelEng);

            ValidationSamplePoint sample;
            sample.kind = kind;
            sample.paramValue = val;
            sample.effectiveFpsCap = effectiveFpsCap;
            {
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(1) << val;
                sample.paramLabel = oss.str();
            }

            if (renderer.RenderSimCamera(stepCam, camPose, sub))
            {
                renderer.BeginAsyncCameraReadback(stepCam.name, 0.0);
                Renderer::CompletedCameraFrame frame;
                if (renderer.ConsumeCompletedCameraReadback(stepCam.name, frame, true) && !frame.gray8TopToBottom.empty())
                {
                    const std::array<double, 6> ori = { robotYawDeg, spinDegS, 0.0, 0.0, 0.0, 0.0 };
                    const auto res = solver.DetectAndSolve(
                        frame.gray8TopToBottom.data(),
                        frame.width,
                        frame.height,
                        stepCam,
                        pipe,
                        fullCrop,
                        {},
                        tags,
                        fieldLenM,
                        fieldWidM,
                        true,
                        ori,
                        0.1651);

                    if (res.valid && !res.detections.empty())
                    {
                        sample.detected = true;
                        sample.detectionRatePct = 100.0;
                        sample.ippeAmbiguity = res.detections[0].ambiguity;
                        sample.reprojRmsePx = res.mt1ReprojRmsePx;
                        if (res.hasMt1)
                        {
                            sample.mt1ErrorCm = 100.0 * std::hypot(res.mt1RobotPosBlueM.x - rxBlue, res.mt1RobotPosBlueM.y - ryBlue);
                            sample.mt1YawErrorDeg = std::abs(WrapDeg180(res.mt1RobotRpyDeg.z - robotYawDeg));
                        }
                        if (res.hasMt2)
                        {
                            sample.mt2ErrorCm = 100.0 * std::hypot(res.mt2RobotPosBlueM.x - rxBlue, res.mt2RobotPosBlueM.y - ryBlue);
                            sample.mt2YawErrorDeg = std::abs(WrapDeg180(res.mt2RobotRpyDeg.z - robotYawDeg));
                        }
                    }
                }
            }

            report.samples.push_back(std::move(sample));
        }

        renderer.RemoveSimCamera(simCam.name);
        return report;
    }

    std::vector<ValidationSweepReport> VisionValidationRunner::RunAllSweeps(
        Renderer::Renderer& renderer,
        const Robot::Schema::RobotCameraConfig& camConfig,
        const Robot::Schema::VisionPipelineConfig* activePipe,
        double effectiveFpsCap)
    {
        return {
            RunSweep(ValidationSweepKind::Distance, renderer, camConfig, activePipe, effectiveFpsCap),
            RunSweep(ValidationSweepKind::GrazingAngle, renderer, camConfig, activePipe, effectiveFpsCap),
            RunSweep(ValidationSweepKind::SpinBlur, renderer, camConfig, activePipe, effectiveFpsCap),
            RunSweep(ValidationSweepKind::GlareExposure, renderer, camConfig, activePipe, effectiveFpsCap)
        };
    }

    bool VisionValidationRunner::ExportReportsCsv(
        const std::filesystem::path& path,
        const std::vector<ValidationSweepReport>& reports,
        std::string* outError)
    {
        try
        {
            if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
            std::ofstream ofs(path);
            if (!ofs.is_open())
            {
                if (outError) *outError = "Could not open CSV export path: " + path.string();
                return false;
            }
            ofs << "sweep,x_axis,value,detected,detection_rate_pct,mt1_err_cm,mt1_yaw_deg,mt2_err_cm,mt2_yaw_deg,ippe_ambiguity,reproj_rmse_px,effective_fps_cap\n";
            for (const auto& rep : reports)
            {
                for (const auto& s : rep.samples)
                {
                    ofs << '"' << rep.title << "\","
                        << '"' << rep.xAxisLabel << "\","
                        << s.paramValue << ','
                        << (s.detected ? 1 : 0) << ','
                        << s.detectionRatePct << ',';
                    if (s.detected)
                    {
                        ofs << s.mt1ErrorCm << ','
                            << s.mt1YawErrorDeg << ','
                            << s.mt2ErrorCm << ','
                            << s.mt2YawErrorDeg << ','
                            << s.ippeAmbiguity << ','
                            << s.reprojRmsePx << ',';
                    }
                    else
                    {
                        ofs << ",,,,,,";
                    }
                    ofs << s.effectiveFpsCap << '\n';
                }
            }
            return true;
        }
        catch (const std::exception& e)
        {
            if (outError) *outError = e.what();
            return false;
        }
    }

    bool VisionValidationRunner::ExportReportsJson(
        const std::filesystem::path& path,
        const std::vector<ValidationSweepReport>& reports,
        std::string* outError)
    {
        try
        {
            if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
            nlohmann::json root = nlohmann::json::array();
            for (const auto& rep : reports)
            {
                nlohmann::json rj;
                rj["title"] = rep.title;
                rj["xAxisLabel"] = rep.xAxisLabel;
                nlohmann::json samples = nlohmann::json::array();
                for (const auto& s : rep.samples)
                {
                    samples.push_back({
                        { "value", s.paramValue },
                        { "detected", s.detected },
                        { "detectionRatePct", s.detectionRatePct },
                        { "mt1ErrorCm", s.detected ? nlohmann::json(s.mt1ErrorCm) : nlohmann::json(nullptr) },
                        { "mt1YawErrorDeg", s.detected ? nlohmann::json(s.mt1YawErrorDeg) : nlohmann::json(nullptr) },
                        { "mt2ErrorCm", s.detected ? nlohmann::json(s.mt2ErrorCm) : nlohmann::json(nullptr) },
                        { "mt2YawErrorDeg", s.detected ? nlohmann::json(s.mt2YawErrorDeg) : nlohmann::json(nullptr) },
                        { "ippeAmbiguity", s.detected ? nlohmann::json(s.ippeAmbiguity) : nlohmann::json(nullptr) },
                        { "reprojRmsePx", s.detected ? nlohmann::json(s.reprojRmsePx) : nlohmann::json(nullptr) },
                        { "effectiveFpsCap", s.effectiveFpsCap }
                    });
                }
                rj["samples"] = samples;
                root.push_back(std::move(rj));
            }
            std::ofstream ofs(path);
            if (!ofs.is_open())
            {
                if (outError) *outError = "Could not open JSON export path: " + path.string();
                return false;
            }
            ofs << root.dump(2) << '\n';
            return true;
        }
        catch (const std::exception& e)
        {
            if (outError) *outError = e.what();
            return false;
        }
    }
}
