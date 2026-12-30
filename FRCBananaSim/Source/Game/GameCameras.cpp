#include "Game/GameCameras.h"
#include <glm/geometric.hpp>
#include <glm/trigonometric.hpp>
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Game
{
    namespace
    {
        constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
        // Eye height of a 6'0" (1.8288 m) driver standing at the alliance wall (~5'8" / 68").
        constexpr double kDriverEyeHeightM = 1.73;
        // Default eye X behind the Blue alliance glass (~9.5" / 0.24 m back from the acrylic at -0.097 m).
        constexpr double kDriverStationCamXM = -0.34;

        // NWU heading -> renderer yaw. Engine frame: +X is NWU +Y
        // (south-to-north), +Z is NWU +X (blue-to-red), so a heading
        // of 0 (facing red) is renderer yaw +90.
        float HeadingToYawDeg(double headingDeg)
        {
            return static_cast<float>(90.0 - headingDeg);
        }

        void ResolveStationEye(const Field::FieldManifest& manifest,
                               const char* key, double fallbackYM,
                               glm::vec3& outEye, float& outFovDeg)
        {
            double camXM = kDriverStationCamXM;
            double camYM = fallbackYM;
            double fovDeg = 60.0;
            auto it = manifest.allianceStations.find(key);
            if (it != manifest.allianceStations.end())
            {
                const auto& st = it->second;
                camXM = std::max(st.camXM, kDriverStationCamXM);
                camYM = st.camYM;
                fovDeg = st.camFovDeg;
            }
            const glm::dvec3 eye = Field::FieldCoords::WpiNwuToEngine(
                glm::dvec3(camXM, camYM, kDriverEyeHeightM),
                manifest.fieldLengthM, manifest.fieldWidthM);
            outEye = glm::vec3(eye);
            outFovDeg = static_cast<float>(fovDeg);
        }

        GameCameraPose MakeLookPose(glm::vec3 eye, glm::vec3 target, float fovDeg)
        {
            GameCameraPose pose;
            pose.orbitTarget = target;
            pose.fovDeg = fovDeg;
            const glm::vec3 delta = target - eye;
            const float dist = glm::length(delta);
            if (dist > 1e-3f)
            {
                const glm::vec3 dir = delta / dist;
                pose.yawDeg = glm::degrees(std::atan2(dir.z, dir.x));
                pose.pitchDeg = glm::degrees(std::asin(std::clamp(dir.y, -0.999f, 0.999f)));
                pose.distanceM = std::max(0.25f, dist);
            }
            else
            {
                pose.yawDeg = 90.0f;
                pose.pitchDeg = -8.0f;
                pose.distanceM = 1.0f;
            }
            return pose;
        }

        float WrapDeg180(float deg)
        {
            while (deg > 180.0f) deg -= 360.0f;
            while (deg <= -180.0f) deg += 360.0f;
            return deg;
        }

        double WrapDeg180D(double deg)
        {
            while (deg > 180.0) deg -= 360.0;
            while (deg <= -180.0) deg += 360.0;
            return deg;
        }
    }

    void GameCameras::Configure(const Field::FieldManifest& manifest)
    {
        const double w = manifest.fieldWidthM;
        ResolveStationEye(manifest, "Blue1", w * 0.75, stationEyes_[0], stationFovs_[0]);
        ResolveStationEye(manifest, "Blue2", w * 0.50, stationEyes_[1], stationFovs_[1]);
        ResolveStationEye(manifest, "Blue3", w * 0.25, stationEyes_[2], stationFovs_[2]);
    }

    bool GameCameras::IsStationMode() const
    {
        const int idx = static_cast<int>(mode_);
        return idx >= 0 && idx < 3;
    }

    void GameCameras::Cycle(int direction)
    {
        const int count = static_cast<int>(GameCameraMode::Count);
        int next = (static_cast<int>(mode_) + direction) % count;
        if (next < 0) next += count;
        mode_ = static_cast<GameCameraMode>(next);
    }

    const char* GameCameras::Name() const
    {
        switch (mode_)
        {
        case GameCameraMode::DriverStation1: return "Driver Station 1";
        case GameCameraMode::DriverStation2: return "Driver Station 2";
        case GameCameraMode::DriverStation3: return "Driver Station 3";
        case GameCameraMode::FollowRedToBlue: return "Follow (red to blue)";
        case GameCameraMode::FollowBlueToRed: return "Follow (blue to red)";
        default: return "Follow (blue to red)";
        }
    }

    GameCameraPose GameCameras::DesiredPose(glm::vec3 robotPosEngine) const
    {
        const glm::vec3 robotTarget = robotPosEngine + glm::vec3(0.0f, 0.30f, 0.0f);
        switch (mode_)
        {
        case GameCameraMode::DriverStation1:
            return MakeLookPose(stationEyes_[0], robotTarget, stationFovs_[0]);
        case GameCameraMode::DriverStation2:
            return MakeLookPose(stationEyes_[1], robotTarget, stationFovs_[1]);
        case GameCameraMode::DriverStation3:
            return MakeLookPose(stationEyes_[2], robotTarget, stationFovs_[2]);
        case GameCameraMode::FollowRedToBlue:
        case GameCameraMode::FollowBlueToRed:
        default:
        {
            GameCameraPose pose;
            pose.orbitTarget = robotTarget;
            // Facing red-to-blue = NWU heading 180; blue-to-red = 0.
            pose.yawDeg = HeadingToYawDeg(
                mode_ == GameCameraMode::FollowRedToBlue ? 180.0 : 0.0);
            pose.pitchDeg = -30.0f;
            pose.distanceM = 7.5f;
            pose.fovDeg = 55.0f;
            return pose;
        }
        }
    }

    GameCameraPose GameCameras::Update(double dtS, glm::vec3 robotPosEngine)
    {
        const GameCameraPose desired = DesiredPose(robotPosEngine);
        if (!initialized_) return Snap(robotPosEngine);
        const double clampedDt = std::max(0.0, dtS);
        // Exponential damping: frame-rate independent glide between views.
        const double alpha = 1.0 - std::exp(-clampedDt * 4.5);
        const float a = static_cast<float>(std::clamp(alpha, 0.0, 1.0));
        const double targetDriveHeadingDeg =
            (mode_ == GameCameraMode::FollowRedToBlue) ? 180.0 : 0.0;
        driveHeadingDeg_ = WrapDeg180D(
            driveHeadingDeg_ + WrapDeg180D(targetDriveHeadingDeg - driveHeadingDeg_) * alpha);

        if (IsStationMode())
        {
            // Keep eye position anchored behind the glass (no velocity-lag drift
            // into the wall/glass) while smoothly turning to track the robot.
            const int idx = static_cast<int>(mode_);
            const glm::vec3 curEye = CameraEye(current_);
            const glm::vec3 newEye = curEye + (stationEyes_[idx] - curEye) * a;
            const double trackAlpha = 1.0 - std::exp(-clampedDt * 12.0);
            const float aTrack = static_cast<float>(std::clamp(trackAlpha, 0.0, 1.0));
            const glm::vec3 newTarget =
                current_.orbitTarget + (desired.orbitTarget - current_.orbitTarget) * aTrack;
            const float newFov = current_.fovDeg + (desired.fovDeg - current_.fovDeg) * a;
            current_ = MakeLookPose(newEye, newTarget, newFov);
            return current_;
        }

        current_.orbitTarget += (desired.orbitTarget - current_.orbitTarget) * a;
        current_.yawDeg = WrapDeg180(
            current_.yawDeg + WrapDeg180(desired.yawDeg - current_.yawDeg) * a);
        current_.pitchDeg += (desired.pitchDeg - current_.pitchDeg) * a;
        current_.distanceM += (desired.distanceM - current_.distanceM) * a;
        current_.fovDeg += (desired.fovDeg - current_.fovDeg) * a;
        return current_;
    }

    GameCameraPose GameCameras::Snap(glm::vec3 robotPosEngine)
    {
        current_ = DesiredPose(robotPosEngine);
        driveHeadingDeg_ = (mode_ == GameCameraMode::FollowRedToBlue) ? 180.0 : 0.0;
        initialized_ = true;
        return current_;
    }

    double GameCameras::FacingHeadingRad() const
    {
        return driveHeadingDeg_ * kDegToRad;
    }
}
