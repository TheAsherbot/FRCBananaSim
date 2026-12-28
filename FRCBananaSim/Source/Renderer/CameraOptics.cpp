/**
 * @file CameraOptics.cpp
 * @brief Implementation of Limelight camera intrinsics, Brown-Conrady distortion, motion projection, and calibration JSON I/O.
 */

#include "Renderer/CameraOptics.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#include <glm/gtc/matrix_transform.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace FRCBananaSim::Renderer
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;

        double DegToRad(double deg)
        {
            return deg * (kPi / 180.0);
        }

        double RadToDeg(double rad)
        {
            return rad * (180.0 / kPi);
        }
    } // namespace

    RenderFidelityTier ResolveCameraRenderTier(const CameraOpticsSettings& optics, RenderFidelityTier mainTier)
    {
        if (optics.tierOverride >= static_cast<int>(RenderFidelityTier::Ultra)
            && optics.tierOverride <= static_cast<int>(RenderFidelityTier::DiagnosticClay))
        {
            return static_cast<RenderFidelityTier>(optics.tierOverride);
        }
        // Follow Main (default): historical mapping, DiagnosticClay main -> Medium camera.
        return (mainTier == RenderFidelityTier::DiagnosticClay) ? RenderFidelityTier::Medium : mainTier;
    }

    CameraPassPlan ComputeCameraPassPlan(
        const CameraOpticsSettings& optics,
        RenderFidelityTier mainTier,
        bool shadowProjectionEnabled)
    {
        CameraPassPlan plan;
        plan.tier = ResolveCameraRenderTier(optics, mainTier);
        // Only an explicit Legacy choice takes the direct-LDR path; Follow Main with a
        // Legacy main viewport keeps the historical HDR + optics camera pipeline.
        plan.legacyDirect = (optics.tierOverride == static_cast<int>(RenderFidelityTier::LowLegacy));
        if (plan.legacyDirect)
        {
            plan.hdrTarget = false;
            plan.bloom = false;
            plan.velocityMrt = false;
            plan.velMax = false;
            plan.opticsPass = false;
            plan.iblUpdate = false;
            plan.shadowPass = false;
            return plan;
        }
        plan.hdrTarget = true;
        plan.bloom = optics.bloomEnabled && optics.bloomIntensity > 0.001f;
        plan.velocityMrt = true;
        plan.velMax = (optics.enableMotionBlur && optics.motionBlurSamples > 1)
            || optics.rollingShutterEnabled;
        plan.opticsPass = true;
        plan.iblUpdate = (plan.tier == RenderFidelityTier::Ultra || plan.tier == RenderFidelityTier::High);
        plan.shadowPass = (plan.tier == RenderFidelityTier::Ultra && shadowProjectionEnabled);
        return plan;
    }

    glm::mat3 CameraIntrinsics::CameraMatrixK() const
    {
        glm::mat3 K(1.0f);
        K[0][0] = static_cast<float>(fx);
        K[1][1] = static_cast<float>(fy);
        K[2][0] = static_cast<float>(cx);
        K[2][1] = static_cast<float>(cy);
        return K;
    }

    double CameraIntrinsics::HorizontalFovDeg() const
    {
        if (width <= 0 || fx <= 1e-6) return 60.0;
        return RadToDeg(2.0 * std::atan(static_cast<double>(width) / (2.0 * fx)));
    }

    double CameraIntrinsics::VerticalFovDeg() const
    {
        if (height <= 0 || fy <= 1e-6) return 45.0;
        return RadToDeg(2.0 * std::atan(static_cast<double>(height) / (2.0 * fy)));
    }

    glm::dvec2 CameraIntrinsics::DistortNormalized(const glm::dvec2& undistorted) const
    {
        const double x = undistorted.x;
        const double y = undistorted.y;
        const double r2 = x * x + y * y;
        const double r4 = r2 * r2;
        const double r6 = r4 * r2;
        const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
        const double dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        const double dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        return glm::dvec2(x * radial + dx, y * radial + dy);
    }

    glm::dvec2 CameraIntrinsics::UndistortNormalized(const glm::dvec2& distorted, int iterations) const
    {
        glm::dvec2 x = distorted;
        const int iters = std::max(1, iterations);
        for (int i = 0; i < iters; ++i)
        {
            const double r2 = glm::dot(x, x);
            const double r4 = r2 * r2;
            const double r6 = r4 * r2;
            const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
            const double dx = 2.0 * p1 * x.x * x.y + p2 * (r2 + 2.0 * x.x * x.x);
            const double dy = p1 * (r2 + 2.0 * x.y * x.y) + 2.0 * p2 * x.x * x.y;
            const double safeRadial = std::max(radial, 0.1);
            x = (distorted - glm::dvec2(dx, dy)) / safeRadial;
        }
        return x;
    }

    float CameraIntrinsics::ComputeRecommendedOverscanScale() const
    {
        if (width <= 0 || height <= 0 || fx <= 1e-6 || fy <= 1e-6)
        {
            return 1.0f;
        }
        if (std::abs(k1) < 1e-7 && std::abs(k2) < 1e-7 && std::abs(k3) < 1e-7
            && std::abs(p1) < 1e-7 && std::abs(p2) < 1e-7)
        {
            return 1.0f;
        }

        const double w = static_cast<double>(width);
        const double h = static_cast<double>(height);
        const double halfW = w * 0.5;
        const double halfH = h * 0.5;

        double maxScale = 1.0;
        const double samples[3] = { 0.0, 0.5, 1.0 };
        for (double sx : samples)
        {
            for (double sy : samples)
            {
                if (sx > 0.1 && sx < 0.9 && sy > 0.1 && sy < 0.9) continue;
                const double uPx = sx * w;
                const double vPx = sy * h;
                const glm::dvec2 xd((uPx - cx) / fx, (vPx - cy) / fy);
                const glm::dvec2 xu = UndistortNormalized(xd, 10);
                const double uUndist = fx * xu.x + cx;
                const double vUndist = fy * xu.y + cy;

                const double needX = std::abs(uUndist - halfW) / std::max(halfW, 1.0);
                const double needY = std::abs(vUndist - halfH) / std::max(halfH, 1.0);
                maxScale = std::max({ maxScale, needX, needY });
            }
        }
        return static_cast<float>(std::clamp(maxScale * 1.04, 1.0, 1.65));
    }

    glm::mat4 CameraIntrinsics::BuildOpenGLProjectionMatrix(float overscanScale) const
    {
        const double s = std::max(1.0, static_cast<double>(overscanScale));
        const double w = std::max(1.0, static_cast<double>(width) * s);
        const double h = std::max(1.0, static_cast<double>(height) * s);
        const double cxOs = cx + (w - static_cast<double>(width)) * 0.5;
        const double cyOs = cy + (h - static_cast<double>(height)) * 0.5;

        const double n = static_cast<double>(std::max(1e-3f, nearPlane));
        const double f = static_cast<double>(std::max(nearPlane + 1.0f, farPlane));

        glm::mat4 P(0.0f);
        P[0][0] = static_cast<float>(2.0 * fx / w);
        P[1][1] = static_cast<float>(2.0 * fy / h);
        P[2][0] = static_cast<float>(1.0 - 2.0 * cxOs / w);
        P[2][1] = static_cast<float>(2.0 * cyOs / h - 1.0);
        P[2][2] = static_cast<float>(-(f + n) / (f - n));
        P[2][3] = -1.0f;
        P[3][2] = static_cast<float>(-2.0 * f * n / (f - n));
        return P;
    }

    bool CameraIntrinsics::ProjectWorldPoint(
        const glm::mat4& viewGl,
        const glm::vec3& worldPos,
        glm::dvec2& outPixelTopLeft,
        double& outDepthM,
        bool applyDistortion) const
    {
        const glm::vec4 camPt = viewGl * glm::vec4(worldPos, 1.0f);
        const double depth = -static_cast<double>(camPt.z);
        outDepthM = depth;
        if (depth <= static_cast<double>(nearPlane))
        {
            return false;
        }

        // OpenGL camera space (+X right, +Y up, -Z forward) -> OpenCV normalized (+x right, +y down)
        const glm::dvec2 undist(
            static_cast<double>(camPt.x) / depth,
            -static_cast<double>(camPt.y) / depth);
        const glm::dvec2 norm = applyDistortion ? DistortNormalized(undist) : undist;

        outPixelTopLeft.x = fx * norm.x + cx;
        outPixelTopLeft.y = fy * norm.y + cy;
        return std::isfinite(outPixelTopLeft.x) && std::isfinite(outPixelTopLeft.y);
    }

    CameraIntrinsics CreateLimelightPresetIntrinsics(LimelightModelPreset preset)
    {
        CameraIntrinsics ci;
        switch (preset)
        {
        case LimelightModelPreset::Limelight2Plus:
        {
            ci.width = 640;
            ci.height = 480;
            const double hfov = DegToRad(59.6);
            const double vfov = DegToRad(45.7);
            ci.fx = (ci.width * 0.5) / std::tan(hfov * 0.5);
            ci.fy = (ci.height * 0.5) / std::tan(vfov * 0.5);
            ci.cx = ci.width * 0.5;
            ci.cy = ci.height * 0.5;
            ci.k1 = -0.08;
            ci.k2 = 0.02;
            break;
        }
        case LimelightModelPreset::Limelight3:
        {
            ci.width = 1280;
            ci.height = 960;
            const double hfov = DegToRad(62.5);
            const double vfov = DegToRad(48.9);
            ci.fx = (ci.width * 0.5) / std::tan(hfov * 0.5);
            ci.fy = (ci.height * 0.5) / std::tan(vfov * 0.5);
            ci.cx = ci.width * 0.5;
            ci.cy = ci.height * 0.5;
            ci.k1 = -0.05;
            ci.k2 = 0.015;
            break;
        }
        case LimelightModelPreset::Limelight3G:
        {
            ci.width = 1280;
            ci.height = 800;
            const double hfov = DegToRad(82.0);
            const double vfov = DegToRad(56.2);
            ci.fx = (ci.width * 0.5) / std::tan(hfov * 0.5);
            ci.fy = (ci.height * 0.5) / std::tan(vfov * 0.5);
            ci.cx = ci.width * 0.5;
            ci.cy = ci.height * 0.5;
            ci.k1 = -0.11;
            ci.k2 = 0.03;
            break;
        }
        case LimelightModelPreset::Limelight4:
        {
            ci.width = 1280;
            ci.height = 800;
            const double hfov = DegToRad(82.0);
            const double vfov = DegToRad(56.2);
            ci.fx = (ci.width * 0.5) / std::tan(hfov * 0.5);
            ci.fy = (ci.height * 0.5) / std::tan(vfov * 0.5);
            ci.cx = ci.width * 0.5;
            ci.cy = ci.height * 0.5;
            ci.k1 = -0.09;
            ci.k2 = 0.025;
            break;
        }
        case LimelightModelPreset::Custom:
        default:
            break;
        }
        return ci;
    }

    void ApplyLimelightPreset(LimelightModelPreset preset, SimCameraConfig& cam)
    {
        cam.preset = preset;
        if (preset == LimelightModelPreset::Custom) return;
        cam.intrinsics = CreateLimelightPresetIntrinsics(preset);
        cam.optics.rollingShutterEnabled = (preset == LimelightModelPreset::Limelight2Plus || preset == LimelightModelPreset::Limelight3);
        cam.optics.rollingShutterReadoutMs = cam.optics.rollingShutterEnabled ? 12.0f : 0.0f;
    }

    CameraWorldPoseAndMotion ComputeCameraWorldPoseAndMotion(
        const SimCameraConfig& cam,
        const glm::vec3& parentPosEngine,
        const glm::quat& parentRotEngine,
        const glm::vec3& parentLinVelEngine,
        const glm::vec3& parentAngVelEngine)
    {
        CameraWorldPoseAndMotion out;

        // Parent local NWU (+X fwd, +Y left, +Z up) -> Engine (+X left, +Y up, +Z fwd)
        const glm::vec3 localOffsetEng(
            static_cast<float>(cam.mountOffsetNwuM.y),
            static_cast<float>(cam.mountOffsetNwuM.z),
            static_cast<float>(cam.mountOffsetNwuM.x));

        const float yawRad = static_cast<float>(DegToRad(cam.yawDeg));
        const float pitchRad = static_cast<float>(DegToRad(cam.pitchDeg));
        const float rollRad = static_cast<float>(DegToRad(cam.rollDeg));

        const glm::quat qYaw = glm::angleAxis(yawRad, glm::vec3(0.0f, 1.0f, 0.0f));
        const glm::quat qPitch = glm::angleAxis(-pitchRad, glm::vec3(1.0f, 0.0f, 0.0f));
        const glm::quat qRoll = glm::angleAxis(rollRad, glm::vec3(0.0f, 0.0f, 1.0f));
        const glm::quat localRotEng = cam.useMountRotationQuat
            ? glm::quat(Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToEngine(glm::normalize(cam.mountRotationNwuQuat)))
            : glm::normalize(qYaw * qPitch * qRoll);

        out.worldPosEngine = parentPosEngine + (parentRotEngine * localOffsetEng);
        out.worldRotEngine = glm::normalize(parentRotEngine * localRotEng);
        out.forwardEngine = glm::normalize(out.worldRotEngine * glm::vec3(0.0f, 0.0f, 1.0f));
        out.upEngine = glm::normalize(out.worldRotEngine * glm::vec3(0.0f, 1.0f, 0.0f));

        const glm::vec3 rArm = out.worldPosEngine - parentPosEngine;
        out.linearVelEngine = parentLinVelEngine + glm::cross(parentAngVelEngine, rArm);
        out.angularVelEngine = parentAngVelEngine;

        out.viewMatrix = glm::lookAt(out.worldPosEngine, out.worldPosEngine + out.forwardEngine, out.upEngine);

        // Compute shutter-start view matrix by integrating physics velocity backward over exposureTimeS
        const float expS = std::max(0.0f, cam.optics.exposureTimeMs * 0.001f);
        const glm::vec3 prevPos = out.worldPosEngine - out.linearVelEngine * expS;
        glm::quat prevRot = out.worldRotEngine;
        const float angSpeed = glm::length(out.angularVelEngine);
        if (angSpeed > 1e-6f && expS > 0.0f)
        {
            const glm::quat invDelta = glm::angleAxis(-angSpeed * expS, out.angularVelEngine / angSpeed);
            prevRot = glm::normalize(invDelta * out.worldRotEngine);
        }
        const glm::vec3 prevFwd = glm::normalize(prevRot * glm::vec3(0.0f, 0.0f, 1.0f));
        const glm::vec3 prevUp = glm::normalize(prevRot * glm::vec3(0.0f, 1.0f, 0.0f));
        out.exposureStartViewMatrix = glm::lookAt(prevPos, prevPos + prevFwd, prevUp);

        out.overscanScale = cam.optics.enableDistortion ? cam.intrinsics.ComputeRecommendedOverscanScale() : 1.0f;
        out.overscanWidth = std::max(16, static_cast<int>(std::lround(cam.intrinsics.width * out.overscanScale)));
        out.overscanHeight = std::max(16, static_cast<int>(std::lround(cam.intrinsics.height * out.overscanScale)));
        out.projectionMatrix = cam.intrinsics.BuildOpenGLProjectionMatrix(out.overscanScale);
        out.viewProjMatrix = out.projectionMatrix * out.viewMatrix;
        out.exposureStartViewProjMatrix = out.projectionMatrix * out.exposureStartViewMatrix;
        return out;
    }

    namespace
    {
        bool ExtractFlatNumberArray(const nlohmann::json& j, std::vector<double>& out)
        {
            out.clear();
            if (j.is_array())
            {
                for (const auto& elem : j)
                {
                    if (elem.is_number())
                    {
                        out.push_back(elem.get<double>());
                    }
                    else if (elem.is_array())
                    {
                        for (const auto& sub : elem)
                        {
                            if (sub.is_number()) out.push_back(sub.get<double>());
                        }
                    }
                }
                return !out.empty();
            }
            if (j.is_object() && j.contains("data") && j["data"].is_array())
            {
                return ExtractFlatNumberArray(j["data"], out);
            }
            return false;
        }
    } // namespace

    bool LoadCameraCalibrationJson(
        const std::filesystem::path& path,
        CameraIntrinsics& outIntrinsics,
        std::string* outError)
    {
        std::ifstream ifs(path);
        if (!ifs.is_open())
        {
            if (outError) *outError = "Could not open calibration file: " + path.string();
            return false;
        }
        std::ostringstream ss;
        ss << ifs.rdbuf();
        return ParseCameraCalibrationJson(ss.str(), outIntrinsics, outError);
    }

    bool ParseCameraCalibrationJson(
        const std::string& jsonText,
        CameraIntrinsics& outIntrinsics,
        std::string* outError)
    {
        nlohmann::json root;
        try
        {
            root = nlohmann::json::parse(jsonText);
        }
        catch (const std::exception& e)
        {
            if (outError) *outError = std::string("Invalid calibration JSON: ") + e.what();
            return false;
        }

        // Limelight REST cal endpoints may wrap the result or return a 1-entry array.
        if (root.is_array() && !root.empty() && root[0].is_object()) root = root[0];
        for (const char* wrap : { "calibration", "result", "data", "calibrationResult" })
        {
            if (root.is_object() && root.contains(wrap) && root[wrap].is_object()
                && !root.contains("cameraMatrix") && !root.contains("camera_matrix") && !root.contains("fx"))
            {
                root = root[wrap];
                break;
            }
        }

        // PhotonVision config.json wraps entries in "calibrations": pick the entry
        // matching the current resolution when possible, else the first.
        if (root.contains("calibrations") && root["calibrations"].is_array() && !root["calibrations"].empty())
        {
            nlohmann::json chosen = root["calibrations"][0];
            for (const auto& entry : root["calibrations"])
            {
                if (entry.contains("resolution") && entry["resolution"].is_object()
                    && entry["resolution"].value("width", 0) == outIntrinsics.width
                    && entry["resolution"].value("height", 0) == outIntrinsics.height)
                {
                    chosen = entry;
                    break;
                }
            }
            root = chosen;
        }

        CameraIntrinsics parsed = outIntrinsics;
        if (root.contains("image_width") && root["image_width"].is_number()) parsed.width = root["image_width"].get<int>();
        if (root.contains("image_height") && root["image_height"].is_number()) parsed.height = root["image_height"].get<int>();
        if (root.contains("width") && root["width"].is_number()) parsed.width = root["width"].get<int>();
        if (root.contains("height") && root["height"].is_number()) parsed.height = root["height"].get<int>();
        if (root.contains("resolution") && root["resolution"].is_array() && root["resolution"].size() >= 2)
        {
            parsed.width = root["resolution"][0].get<int>();
            parsed.height = root["resolution"][1].get<int>();
        }
        else if (root.contains("resolution") && root["resolution"].is_object())
        {
            // PhotonVision export: "resolution": {"width": W, "height": H}
            parsed.width = root["resolution"].value("width", parsed.width);
            parsed.height = root["resolution"].value("height", parsed.height);
        }
        else if (root.contains("imageSize") && root["imageSize"].is_array() && root["imageSize"].size() >= 2)
        {
            parsed.width = root["imageSize"][0].get<int>();
            parsed.height = root["imageSize"][1].get<int>();
        }
        else if (root.contains("Resolution") && root["Resolution"].is_array() && root["Resolution"].size() >= 2)
        {
            parsed.width = root["Resolution"][0].get<int>();
            parsed.height = root["Resolution"][1].get<int>();
        }
        // Limelight .cal download / REST cal endpoints: RES_X / RES_Y.
        if (root.contains("RES_X") && root["RES_X"].is_number()) parsed.width = root["RES_X"].get<int>();
        if (root.contains("RES_Y") && root["RES_Y"].is_number()) parsed.height = root["RES_Y"].get<int>();

        std::vector<double> matVals;
        bool hasK = false;
        for (const char* key : { "camera_matrix", "cameraMatrix", "cameraIntrinsics", "K", "intrinsics", "INTRINSICS_MATRIX" })
        {
            if (root.contains(key) && ExtractFlatNumberArray(root[key], matVals) && matVals.size() >= 9)
            {
                parsed.fx = matVals[0];
                parsed.cx = matVals[2];
                parsed.fy = matVals[4];
                parsed.cy = matVals[5];
                hasK = true;
                break;
            }
        }

        if (!hasK)
        {
            if (root.contains("fx") && root["fx"].is_number()) { parsed.fx = root["fx"].get<double>(); hasK = true; }
            if (root.contains("fy") && root["fy"].is_number()) { parsed.fy = root["fy"].get<double>(); hasK = true; }
            if (root.contains("cx") && root["cx"].is_number()) { parsed.cx = root["cx"].get<double>(); }
            if (root.contains("cy") && root["cy"].is_number()) { parsed.cy = root["cy"].get<double>(); }
        }

        if (!hasK || parsed.width <= 0 || parsed.height <= 0 || parsed.fx <= 0.0 || parsed.fy <= 0.0)
        {
            if (outError) *outError = "Calibration JSON missing valid camera matrix / focal lengths or resolution.";
            return false;
        }

        std::vector<double> distVals;
        for (const char* key : { "distortion_coefficients", "distortionCoefficients", "distCoeffs", "distortion", "D", "DISTORTION_COEFFICIENTS" })
        {
            if (root.contains(key) && ExtractFlatNumberArray(root[key], distVals))
            {
                if (distVals.size() >= 1) parsed.k1 = distVals[0];
                if (distVals.size() >= 2) parsed.k2 = distVals[1];
                if (distVals.size() >= 3) parsed.p1 = distVals[2];
                if (distVals.size() >= 4) parsed.p2 = distVals[3];
                if (distVals.size() >= 5) parsed.k3 = distVals[4];
                break;
            }
        }
        if (root.contains("k1") && root["k1"].is_number()) parsed.k1 = root["k1"].get<double>();
        if (root.contains("k2") && root["k2"].is_number()) parsed.k2 = root["k2"].get<double>();
        if (root.contains("k3") && root["k3"].is_number()) parsed.k3 = root["k3"].get<double>();
        if (root.contains("p1") && root["p1"].is_number()) parsed.p1 = root["p1"].get<double>();
        if (root.contains("p2") && root["p2"].is_number()) parsed.p2 = root["p2"].get<double>();

        outIntrinsics = parsed;
        return true;
    }

    std::filesystem::path ResolveDefaultCameraStorePath()
    {
        std::error_code ec;
        for (const auto& candidate : {
            std::filesystem::path("FRCBananaSim/Resources/Config/limelight_cameras.json"),
            std::filesystem::path("Resources/Config/limelight_cameras.json"),
            std::filesystem::path("../FRCBananaSim/Resources/Config/limelight_cameras.json"),
            std::filesystem::path("../../FRCBananaSim/Resources/Config/limelight_cameras.json")
        })
        {
            if (std::filesystem::exists(candidate, ec) || std::filesystem::exists(candidate.parent_path(), ec))
            {
                return candidate;
            }
        }
        return std::filesystem::path("FRCBananaSim/Resources/Config/limelight_cameras.json");
    }

    CameraSystemStore CreateDefaultCameraSystemStore()
    {
        CameraSystemStore store;
        store.nt4Mode = LimelightNT4Mode::Server;
        store.nt4ServerHost = "127.0.0.1";
        store.nt4Port = 5810;
        store.occlusionRaycastEnabled = true;

        SimCameraConfig cam;
        cam.name = "limelight";
        cam.enabled = true;
        cam.mountOffsetNwuM = { 0.28, 0.0, 0.35 };
        cam.yawDeg = 0.0;
        cam.pitchDeg = 18.0;
        cam.rollDeg = 0.0;
        ApplyLimelightPreset(LimelightModelPreset::Limelight3G, cam);
        store.cameras.push_back(cam);
        return store;
    }

    namespace
    {
        nlohmann::json CameraToJson(const SimCameraConfig& c)
        {
            return nlohmann::json{
                { "name", c.name },
                { "enabled", c.enabled },
                { "parentLink", c.parentLink },
                { "mountOffsetNwuM", { c.mountOffsetNwuM.x, c.mountOffsetNwuM.y, c.mountOffsetNwuM.z } },
                { "yawDeg", c.yawDeg },
                { "pitchDeg", c.pitchDeg },
                { "rollDeg", c.rollDeg },
                { "preset", static_cast<int>(c.preset) },
                { "previewInStudio", c.previewInStudio },
                { "publishNt4", c.publishNt4 },
                { "captureLatencyMs", c.captureLatencyMs },
                { "pipelineLatencyMs", c.pipelineLatencyMs },
                { "calibrationSourcePath", c.calibrationSourcePath },
                { "intrinsics", {
                    { "width", c.intrinsics.width },
                    { "height", c.intrinsics.height },
                    { "fx", c.intrinsics.fx },
                    { "fy", c.intrinsics.fy },
                    { "cx", c.intrinsics.cx },
                    { "cy", c.intrinsics.cy },
                    { "nearPlane", c.intrinsics.nearPlane },
                    { "farPlane", c.intrinsics.farPlane },
                    { "k1", c.intrinsics.k1 },
                    { "k2", c.intrinsics.k2 },
                    { "k3", c.intrinsics.k3 },
                    { "p1", c.intrinsics.p1 },
                    { "p2", c.intrinsics.p2 }
                } },
                { "optics", {
                    { "exposureTimeMs", c.optics.exposureTimeMs },
                    { "gainDb", c.optics.gainDb },
                    { "autoNormalizeExposure", c.optics.autoNormalizeExposure },
                    { "referenceExposureMs", c.optics.referenceExposureMs },
                    { "exposureCompensationEv", c.optics.exposureCompensationEv },
                    { "sensorNoiseStdDev", c.optics.sensorNoiseStdDev },
                    { "shotNoiseStrength", c.optics.shotNoiseStrength },
                    { "monochromeNoise", c.optics.monochromeNoise },
                    { "bloomEnabled", c.optics.bloomEnabled },
                    { "bloomThreshold", c.optics.bloomThreshold },
                    { "bloomIntensity", c.optics.bloomIntensity },
                    { "toneMapMode", static_cast<int>(c.optics.toneMapMode) },
                    { "gamma", c.optics.gamma },
                    { "enableDistortion", c.optics.enableDistortion },
                    { "enableMotionBlur", c.optics.enableMotionBlur },
                    { "motionBlurSamples", c.optics.motionBlurSamples },
                    { "rollingShutterEnabled", c.optics.rollingShutterEnabled },
                    { "rollingShutterReadoutMs", c.optics.rollingShutterReadoutMs }
                } }
            };
        }

        SimCameraConfig CameraFromJson(const nlohmann::json& j)
        {
            SimCameraConfig c;
            if (j.contains("name")) c.name = j["name"].get<std::string>();
            if (j.contains("enabled")) c.enabled = j["enabled"].get<bool>();
            if (j.contains("parentLink")) c.parentLink = j["parentLink"].get<std::string>();
            if (j.contains("mountOffsetNwuM") && j["mountOffsetNwuM"].is_array() && j["mountOffsetNwuM"].size() == 3)
            {
                c.mountOffsetNwuM = { j["mountOffsetNwuM"][0], j["mountOffsetNwuM"][1], j["mountOffsetNwuM"][2] };
            }
            if (j.contains("yawDeg")) c.yawDeg = j["yawDeg"].get<double>();
            if (j.contains("pitchDeg")) c.pitchDeg = j["pitchDeg"].get<double>();
            if (j.contains("rollDeg")) c.rollDeg = j["rollDeg"].get<double>();
            if (j.contains("preset"))
            {
                const int p = std::clamp(j["preset"].get<int>(), 0, 4);
                ApplyLimelightPreset(static_cast<LimelightModelPreset>(p), c);
            }
            if (j.contains("previewInStudio")) c.previewInStudio = j["previewInStudio"].get<bool>();
            if (j.contains("publishNt4")) c.publishNt4 = j["publishNt4"].get<bool>();
            if (j.contains("captureLatencyMs")) c.captureLatencyMs = j["captureLatencyMs"].get<double>();
            if (j.contains("pipelineLatencyMs")) c.pipelineLatencyMs = j["pipelineLatencyMs"].get<double>();
            if (j.contains("calibrationSourcePath")) c.calibrationSourcePath = j["calibrationSourcePath"].get<std::string>();

            if (j.contains("intrinsics") && j["intrinsics"].is_object())
            {
                const auto& ji = j["intrinsics"];
                if (ji.contains("width")) c.intrinsics.width = ji["width"].get<int>();
                if (ji.contains("height")) c.intrinsics.height = ji["height"].get<int>();
                if (ji.contains("fx")) c.intrinsics.fx = ji["fx"].get<double>();
                if (ji.contains("fy")) c.intrinsics.fy = ji["fy"].get<double>();
                if (ji.contains("cx")) c.intrinsics.cx = ji["cx"].get<double>();
                if (ji.contains("cy")) c.intrinsics.cy = ji["cy"].get<double>();
                if (ji.contains("nearPlane")) c.intrinsics.nearPlane = ji["nearPlane"].get<float>();
                if (ji.contains("farPlane")) c.intrinsics.farPlane = ji["farPlane"].get<float>();
                if (ji.contains("k1")) c.intrinsics.k1 = ji["k1"].get<double>();
                if (ji.contains("k2")) c.intrinsics.k2 = ji["k2"].get<double>();
                if (ji.contains("k3")) c.intrinsics.k3 = ji["k3"].get<double>();
                if (ji.contains("p1")) c.intrinsics.p1 = ji["p1"].get<double>();
                if (ji.contains("p2")) c.intrinsics.p2 = ji["p2"].get<double>();
            }
            if (j.contains("optics") && j["optics"].is_object())
            {
                const auto& jo = j["optics"];
                if (jo.contains("exposureTimeMs")) c.optics.exposureTimeMs = jo["exposureTimeMs"].get<float>();
                if (jo.contains("gainDb")) c.optics.gainDb = jo["gainDb"].get<float>();
                if (jo.contains("autoNormalizeExposure")) c.optics.autoNormalizeExposure = jo["autoNormalizeExposure"].get<bool>();
                if (jo.contains("referenceExposureMs")) c.optics.referenceExposureMs = jo["referenceExposureMs"].get<float>();
                if (jo.contains("exposureCompensationEv")) c.optics.exposureCompensationEv = jo["exposureCompensationEv"].get<float>();
                if (jo.contains("sensorNoiseStdDev")) c.optics.sensorNoiseStdDev = jo["sensorNoiseStdDev"].get<float>();
                if (jo.contains("shotNoiseStrength")) c.optics.shotNoiseStrength = jo["shotNoiseStrength"].get<float>();
                if (jo.contains("monochromeNoise")) c.optics.monochromeNoise = jo["monochromeNoise"].get<bool>();
                if (jo.contains("bloomEnabled")) c.optics.bloomEnabled = jo["bloomEnabled"].get<bool>();
                if (jo.contains("bloomThreshold")) c.optics.bloomThreshold = jo["bloomThreshold"].get<float>();
                if (jo.contains("bloomIntensity")) c.optics.bloomIntensity = jo["bloomIntensity"].get<float>();
                if (jo.contains("toneMapMode")) c.optics.toneMapMode = static_cast<ToneMapMode>(std::clamp(jo["toneMapMode"].get<int>(), 0, 4));
                if (jo.contains("gamma")) c.optics.gamma = jo["gamma"].get<float>();
                if (jo.contains("enableDistortion")) c.optics.enableDistortion = jo["enableDistortion"].get<bool>();
                if (jo.contains("enableMotionBlur")) c.optics.enableMotionBlur = jo["enableMotionBlur"].get<bool>();
                if (jo.contains("motionBlurSamples")) c.optics.motionBlurSamples = std::clamp(jo["motionBlurSamples"].get<int>(), 1, 32);
                if (jo.contains("rollingShutterEnabled")) c.optics.rollingShutterEnabled = jo["rollingShutterEnabled"].get<bool>();
                if (jo.contains("rollingShutterReadoutMs")) c.optics.rollingShutterReadoutMs = jo["rollingShutterReadoutMs"].get<float>();
            }
            return c;
        }
    } // namespace

    bool LoadCameraSystemStore(const std::filesystem::path& path, CameraSystemStore& outStore, std::string* outError)
    {
        outStore = CreateDefaultCameraSystemStore();
        std::error_code ec;
        if (!std::filesystem::exists(path, ec))
        {
            return true;
        }

        std::ifstream ifs(path);
        if (!ifs.is_open())
        {
            if (outError) *outError = "Could not open camera store: " + path.string();
            return false;
        }

        try
        {
            nlohmann::json root;
            ifs >> root;
            if (root.contains("nt4Mode"))
                outStore.nt4Mode = static_cast<LimelightNT4Mode>(std::clamp(root["nt4Mode"].get<int>(), 0, 2));
            if (root.contains("nt4ServerHost"))
                outStore.nt4ServerHost = root["nt4ServerHost"].get<std::string>();
            if (root.contains("nt4Port"))
                outStore.nt4Port = static_cast<uint16_t>(root["nt4Port"].get<int>());
            if (root.contains("occlusionRaycastEnabled"))
                outStore.occlusionRaycastEnabled = root["occlusionRaycastEnabled"].get<bool>();
            if (root.contains("cameras") && root["cameras"].is_array())
            {
                outStore.cameras.clear();
                for (const auto& jc : root["cameras"])
                {
                    outStore.cameras.push_back(CameraFromJson(jc));
                }
            }
            if (outStore.cameras.empty())
            {
                outStore = CreateDefaultCameraSystemStore();
            }
            return true;
        }
        catch (const std::exception& e)
        {
            if (outError) *outError = std::string("Failed parsing camera store: ") + e.what();
            return false;
        }
    }

    bool SaveCameraSystemStore(const std::filesystem::path& path, const CameraSystemStore& store, std::string* outError)
    {
        try
        {
            if (path.has_parent_path())
            {
                std::filesystem::create_directories(path.parent_path());
            }
            nlohmann::json root;
            root["nt4Mode"] = static_cast<int>(store.nt4Mode);
            root["nt4ServerHost"] = store.nt4ServerHost;
            root["nt4Port"] = store.nt4Port;
            root["occlusionRaycastEnabled"] = store.occlusionRaycastEnabled;
            nlohmann::json arr = nlohmann::json::array();
            for (const auto& cam : store.cameras)
            {
                arr.push_back(CameraToJson(cam));
            }
            root["cameras"] = arr;

            std::ofstream ofs(path);
            if (!ofs.is_open())
            {
                if (outError) *outError = "Could not write camera store: " + path.string();
                return false;
            }
            ofs << root.dump(2) << '\n';
            return true;
        }
        catch (const std::exception& e)
        {
            if (outError) *outError = std::string("Failed saving camera store: ") + e.what();
            return false;
        }
    }

    SimCameraConfig SimCameraConfigFromSidecar(const Robot::Schema::RobotCameraConfig& sc)
    {
        SimCameraConfig out;
        out.name = sc.ntTableName.empty() ? sc.name : sc.ntTableName;
        out.enabled = sc.enabled;
        out.parentLink = sc.parentLink;
        out.mountOffsetNwuM = sc.mountOffsetM;
        out.useMountRotationQuat = true;
        out.mountRotationNwuQuat = glm::normalize(sc.mountRotationQuat);

        const glm::dvec3 euler = glm::eulerAngles(out.mountRotationNwuQuat);
        out.rollDeg = RadToDeg(euler.x);
        out.pitchDeg = -RadToDeg(euler.y);
        out.yawDeg = RadToDeg(euler.z);

        if (sc.hardwarePreset == "limelight_2_plus") out.preset = LimelightModelPreset::Limelight2Plus;
        else if (sc.hardwarePreset == "limelight_3") out.preset = LimelightModelPreset::Limelight3;
        else if (sc.hardwarePreset == "limelight_3g") out.preset = LimelightModelPreset::Limelight3G;
        else if (sc.hardwarePreset == "limelight_4") out.preset = LimelightModelPreset::Limelight4;
        else out.preset = LimelightModelPreset::Custom;

        out.intrinsics.width = static_cast<int>(std::max<uint32_t>(16u, sc.intrinsics.widthPx));
        out.intrinsics.height = static_cast<int>(std::max<uint32_t>(16u, sc.intrinsics.heightPx));
        if (sc.intrinsics.fx > 0.0 && sc.intrinsics.fy > 0.0)
        {
            out.intrinsics.fx = sc.intrinsics.fx;
            out.intrinsics.fy = sc.intrinsics.fy;
        }
        else
        {
            const double hfov = DegToRad(std::clamp(sc.intrinsics.horizontalFovDeg, 5.0, 175.0));
            const double vfov = DegToRad(std::clamp(sc.intrinsics.verticalFovDeg, 5.0, 175.0));
            out.intrinsics.fx = (out.intrinsics.width * 0.5) / std::tan(hfov * 0.5);
            out.intrinsics.fy = (out.intrinsics.height * 0.5) / std::tan(vfov * 0.5);
        }
        out.intrinsics.cx = (sc.intrinsics.cx > 0.0) ? sc.intrinsics.cx : (out.intrinsics.width * 0.5);
        out.intrinsics.cy = (sc.intrinsics.cy > 0.0) ? sc.intrinsics.cy : (out.intrinsics.height * 0.5);
        out.intrinsics.k1 = sc.intrinsics.k1;
        out.intrinsics.k2 = sc.intrinsics.k2;
        out.intrinsics.k3 = sc.intrinsics.k3;
        out.intrinsics.p1 = sc.intrinsics.p1;
        out.intrinsics.p2 = sc.intrinsics.p2;

        out.optics.exposureTimeMs = static_cast<float>(std::max(0.05, sc.optics.exposureTimeMs));
        const double g = std::max(0.01, sc.optics.gain);
        out.optics.gainDb = static_cast<float>(20.0 * std::log10(g));
        out.optics.blackLevel = static_cast<float>(std::clamp(sc.optics.blackLevel, 0.0, 0.5));
        out.optics.sensorNoiseStdDev = static_cast<float>(std::max(0.0, sc.optics.sensorNoiseStdDev));
        out.optics.bloomIntensity = static_cast<float>(std::max(0.0, sc.optics.bloomIntensity));
        out.optics.bloomEnabled = out.optics.bloomIntensity > 0.001f;
        out.optics.rollingShutterEnabled = (sc.optics.shutterMode == "rolling");
        out.optics.rollingShutterReadoutMs = static_cast<float>(std::max(0.0, sc.optics.rollingShutterReadoutS * 1000.0));
        out.publishNt4 = (sc.cameraKind != "driver_usb");
        return out;
    }

    const char* ToString(LimelightModelPreset preset)
    {
        switch (preset)
        {
        case LimelightModelPreset::Limelight2Plus: return "Limelight 2+ (640x480)";
        case LimelightModelPreset::Limelight3: return "Limelight 3 (1280x960)";
        case LimelightModelPreset::Limelight3G: return "Limelight 3G (1280x800 Global)";
        case LimelightModelPreset::Limelight4: return "Limelight 4 (1280x800 Global)";
        default: return "Custom";
        }
    }

    const char* ToString(LimelightNT4Mode mode)
    {
        switch (mode)
        {
        case LimelightNT4Mode::Off: return "Off";
        case LimelightNT4Mode::Server: return "NT4 Server (Port 5810)";
        case LimelightNT4Mode::Client: return "NT4 Client (-> Robot Code)";
        default: return "Unknown";
        }
    }
} // namespace FRCBananaSim::Renderer
