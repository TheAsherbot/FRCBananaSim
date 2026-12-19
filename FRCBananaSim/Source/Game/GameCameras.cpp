#include "Game/GameCameras.h"
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Game
{
    namespace
    {
        constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

        // NWU heading -> renderer yaw. Engine frame: +X is NWU +Y
        // (south-to-north), +Z is NWU +X (blue-to-red), so a heading
        // of 0 (facing red) is renderer yaw +90.
        float HeadingToYawDeg(double headingDeg)
        {
            return static_cast<float>(90.0 - headingDeg);
        }

        GameCameraPose StationPose(const Field::FieldManifest& manifest,
                                   const char* key, double fallbackYM)
        {
            double camXM = -1.2, camYM = fallbackYM, camZM = 1.7;
            double headingDeg = 0.0, pitchDeg = -8.0, fovDeg = 60.0;
            auto it = manifest.allianceStations.find(key);
            if (it != manifest.allianceStations.end())
            {
                const auto& st = it->second;
                camXM = st.camXM; camYM = st.camYM; camZM = st.camZM;
                headingDeg = st.camHeadingDeg;
                pitchDeg = st.camPitchDeg;
                fovDeg = st.camFovDeg;
            }
            const glm::dvec3 eye = Field::FieldCoords::WpiNwuToEngine(
                glm::dvec3(camXM, camYM, camZM),
                manifest.fieldLengthM, manifest.fieldWidthM);
            GameCameraPose pose;
            pose.yawDeg = HeadingToYawDeg(headingDeg);
            pose.pitchDeg = static_cast<float>(pitchDeg);
            pose.fovDeg = static_cast<float>(fovDeg);
            pose.distanceM = 10.0f;
            // Orbit target 10 m down the look direction puts the eye
            // exactly on the station camera position.
            pose.orbitTarget = glm::vec3(eye) +
                CameraFront(pose.yawDeg, pose.pitchDeg) * pose.distanceM;
            return pose;
        }

        float WrapDeg180(float deg)
        {
            while (deg > 180.0f) deg -= 360.0f;
            while (deg <= -180.0f) deg += 360.0f;
            return deg;
        }
    }

    void GameCameras::Configure(const Field::FieldManifest& manifest)
    {
        const double w = manifest.fieldWidthM;
        stationPoses_[0] = StationPose(manifest, "Blue1", w * 0.75);
        stationPoses_[1] = StationPose(manifest, "Blue2", w * 0.50);
        stationPoses_[2] = StationPose(manifest, "Blue3", w * 0.25);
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
        switch (mode_)
        {
        case GameCameraMode::DriverStation1: return stationPoses_[0];
        case GameCameraMode::DriverStation2: return stationPoses_[1];
        case GameCameraMode::DriverStation3: return stationPoses_[2];
        case GameCameraMode::FollowRedToBlue:
        case GameCameraMode::FollowBlueToRed:
        default:
        {
            GameCameraPose pose;
            pose.orbitTarget = robotPosEngine + glm::vec3(0.0f, 0.3f, 0.0f);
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
        // Exponential damping: frame-rate independent glide that
        // also smooths follow tracking.
        const double alpha = 1.0 - std::exp(-std::max(0.0, dtS) * 4.5);
        const float a = static_cast<float>(std::clamp(alpha, 0.0, 1.0));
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
        initialized_ = true;
        return current_;
    }

    double GameCameras::FacingHeadingRad() const
    {
        return (90.0 - static_cast<double>(current_.yawDeg)) * kDegToRad;
    }
}
