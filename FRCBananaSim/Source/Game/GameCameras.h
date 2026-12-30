#pragma once
#include "Field/FieldSchema.h"
#include <glm/vec3.hpp>
#include <cmath>

namespace FRCBananaSim::Game
{
    // The 5 game cameras (plan Q11): the 3 blue driver-station
    // cameras from the field pack, follow-robot facing red-to-blue,
    // and follow-robot facing blue-to-red.
    enum class GameCameraMode : int
    {
        DriverStation1 = 0,
        DriverStation2 = 1,
        DriverStation3 = 2,
        FollowRedToBlue = 3,
        FollowBlueToRed = 4,
        Count = 5
    };

    // Renderer orbit representation: the eye sits at
    // orbitTarget - Front(yaw, pitch) * distance, looking along
    // Front. pitchDeg is negative looking down (Main convention).
    struct GameCameraPose
    {
        glm::vec3 orbitTarget{ 0.0f, 0.3f, 0.0f }; // engine frame
        float yawDeg = 90.0f;
        float pitchDeg = -30.0f;
        float distanceM = 7.5f;
        float fovDeg = 55.0f;
    };

    inline glm::vec3 CameraFront(float yawDeg, float pitchDeg)
    {
        const float yaw = yawDeg * 3.14159265358979323846f / 180.0f;
        const float pitch = pitchDeg * 3.14159265358979323846f / 180.0f;
        return glm::vec3(std::cos(yaw) * std::cos(pitch),
                         std::sin(pitch),
                         std::sin(yaw) * std::cos(pitch));
    }

    inline glm::vec3 CameraEye(const GameCameraPose& pose)
    {
        return pose.orbitTarget -
               CameraFront(pose.yawDeg, pose.pitchDeg) * pose.distanceM;
    }

    class GameCameras
    {
    public:
        // Reads the blue station camera poses from the field pack;
        // stations the pack does not define fall back to behind-the-glass
        // driver eye defaults. All three driver stations share the same
        // 6' person eye height and sit close to the glass.
        void Configure(const Field::FieldManifest& manifest);

        void Select(GameCameraMode mode) { mode_ = mode; }
        void Cycle(int direction);
        GameCameraMode Mode() const { return mode_; }
        const char* Name() const;

        // Desired pose for the active mode (follow modes track the
        // robot from fixed directions; station modes look from the
        // fixed driver eye behind the glass toward the robot).
        GameCameraPose DesiredPose(glm::vec3 robotPosEngine) const;

        // Smoothly damped pose for this frame; transitions between
        // cameras glide instead of cutting, while station modes keep
        // the eye anchored behind the glass and turn toward the robot.
        GameCameraPose Update(double dtS, glm::vec3 robotPosEngine);

        // Jump straight to the desired pose (match reset / first
        // frame, where gliding across the field would be wrong).
        GameCameraPose Snap(glm::vec3 robotPosEngine);

        // NWU heading the camera's field-centric reference faces (0 = blue-to-red).
        // Driver station views keep the fixed blue-to-red alliance wall reference
        // so W always drives downfield even as the driver's head tracks the robot.
        double FacingHeadingRad() const;

    private:
        bool IsStationMode() const;

        GameCameraMode mode_ = GameCameraMode::FollowBlueToRed;
        glm::vec3 stationEyes_[3]{};
        float stationFovs_[3]{ 60.0f, 60.0f, 60.0f };
        GameCameraPose current_;
        double driveHeadingDeg_ = 0.0;
        bool initialized_ = false;
    };
}
