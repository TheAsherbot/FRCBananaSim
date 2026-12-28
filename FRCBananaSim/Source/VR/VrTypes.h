/**
 * @file VrTypes.h
 * @brief Shared types, modes, and transforms for PCVR (OpenXR Win32) and Standalone Quest (OpenXR Android).
 */

#pragma once

#include <array>
#include <cstdint>
#include <string>

#include <glm/gtc/quaternion.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

namespace FRCBananaSim::VR
{
    /**
     * @enum VrPresentationMode
     * @brief Controls HUD visibility in the VR headset and the complementary PC monitor layout.
     */
    enum class VrPresentationMode : uint8_t
    {
        /// Quest shows the full PC HUD on a sharp virtual DS console quad;
        /// PC monitor shows a clean Match / Broadcast Spectator view.
        SoloFullHud = 0,

        /// Competition Realism (Driver + Coach): Quest has ZERO HUD / zero overlays
        /// (100% realistic sightline behind the alliance glass);
        /// PC monitor shows the full Coach Station (DS state, timer, shifts, score, battery, camera).
        CompetitionCoach = 1
    };

    /**
     * @enum PcMonitorViewMode
     * @brief Camera view shown on the PC monitor while VR is active.
     */
    enum class PcMonitorViewMode : uint8_t
    {
        AutoOrbitRobot = 0,    ///< Follows and orbits the active robot smoothly.
        SidelineBroadcast = 1, ///< Elevated sideline broadcast camera tracking the robot.
        OverheadTactical = 2,  ///< Top-down tactical field view for coaches.
        FreeFly = 3,           ///< Standard desktop Free-Fly camera.
        VrLeftEyeMirror = 4    ///< Direct mirror of the VR driver's left eye perspective.
    };

    /**
     * @struct VrFov
     * @brief Asymmetric per-eye field-of-view tangent angles in radians (matches XrFovf).
     */
    struct VrFov
    {
        float angleLeft = -0.8f;
        float angleRight = 0.8f;
        float angleUp = 0.8f;
        float angleDown = -0.8f;
    };

    /**
     * @struct VrPose
     * @brief Right-handed 6-DOF pose (meters, unit quaternion).
     */
    struct VrPose
    {
        glm::vec3 position{ 0.0f, 1.65f, 0.0f };
        glm::quat orientation{ 1.0f, 0.0f, 0.0f, 0.0f };
    };

    /**
     * @struct VrStageAnchor
     * @brief Places the OpenXR room floor (STAGE origin) into FRCBananaSim Engine world space.
     *
     * WorldFromEye = Translate(floorOriginEngine) * RotateY(stageYawRad)
     *              * Translate(recenterOffsetStage) * RotateY(recenterYawRad)
     *              * StageFromEye
     *
     * Walking in the real room moves StageFromEye 1:1 in meters inside Engine world space.
     */
    struct VrStageAnchor
    {
        glm::vec3 floorOriginEngine{ 0.0f, 0.0f, 0.0f };
        float stageYawRad = 0.0f;           ///< Maps OpenXR -Z forward to field sightline direction.
        float defaultEyeHeightM = 1.65f;    ///< Station camZM used for seated mode / LOCAL fallback.
        bool seatedMode = false;            ///< When true, pins eye Y to defaultEyeHeightM on recenter.
        glm::vec3 recenterOffsetStage{ 0.0f, 0.0f, 0.0f }; ///< Stage-space translation applied after recenterYaw.
        float recenterYawRad = 0.0f;        ///< Stage-space yaw correction so current facing = station forward.
        std::string stationLabel = "Blue1";
    };

    /**
     * @struct VrEyeView
     * @brief Per-eye camera matrices and swapchain render target for one stereo frame.
     */
    struct VrEyeView
    {
        glm::mat4 viewMat{ 1.0f };
        glm::mat4 projMat{ 1.0f };
        glm::vec3 eyePosWorld{ 0.0f };
        glm::quat eyeRotWorld{ 1.0f, 0.0f, 0.0f, 0.0f };
        VrFov fov{};
        uint32_t swapchainFbo = 0;
        int width = 0;
        int height = 0;
        bool swapchainIsSrgb = true;
    };

    /**
     * @struct VrHudQuadTransform
     * @brief Pose and physical size (meters) of the Solo-HUD virtual Driver Station quad in Stage space.
     */
    struct VrHudQuadTransform
    {
        glm::vec3 posInStage{ 0.0f, 1.12f, -0.82f }; ///< 0.82 m in front of station center, shelf height.
        glm::quat rotInStage{ 1.0f, 0.0f, 0.0f, 0.0f };
        glm::vec2 sizeMeters{ 0.72f, 0.45f };        ///< 16:10 virtual Driver Station display.
    };

    /**
     * @struct VrControllerState
     * @brief Tracked Oculus Touch / OpenXR controller state in both Stage and World coordinates.
     */
    struct VrControllerState
    {
        bool active = false;
        bool aimPoseValid = false;
        VrPose aimPoseStage{};
        VrPose aimPoseWorld{};
        float triggerValue = 0.0f;
        bool triggerPressed = false;
        bool triggerJustPressed = false;
        bool triggerJustReleased = false;
        float gripValue = 0.0f;
        bool gripPressed = false;
        bool gripJustPressed = false;
        glm::vec2 thumbstick{ 0.0f, 0.0f };
        bool thumbstickClick = false;
        bool primaryButton = false;      ///< A (right) / X (left) on Oculus Touch
        bool secondaryButton = false;    ///< B (right) / Y (left) on Oculus Touch
        bool menuButton = false;         ///< Left Touch menu button
        bool recenterJustPressed = false;
        bool modeToggleJustPressed = false;
    };

    /**
     * @struct VrFrameTelemetry
     * @brief Live diagnostics for VR performance monitoring (PC Coach / VR tab).
     */
    struct VrFrameTelemetry
    {
        bool openXrBuilt = false;
        bool sessionActive = false;
        bool hmdFocused = false;
        bool usingStageSpace = false;
        std::string runtimeName;
        std::string systemName;
        int eyeWidth = 0;
        int eyeHeight = 0;
        float resolutionScale = 0.85f;
        double predictedDisplayPeriodMs = 11.11;
        double vrRenderMs = 0.0;
        glm::vec3 headPosWorld{ 0.0f };
        glm::vec3 headPosStage{ 0.0f };
        std::string lastError;
    };
}
