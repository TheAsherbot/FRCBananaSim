/**
 * @file ViewportCameraController.h
 * @brief Orbit/pan/zoom camera controller driven by ImGui viewport hover input, with FRC field presets.
 */

#pragma once

#include <glm/vec3.hpp>
#include "Renderer/Camera.h"

namespace FRCBananaSim::Renderer
{
    enum class ViewportCameraPreset
    {
        FollowRobot = 0,
        FieldOverview,
        DriverStationBlue,
        DriverStationRed,
        IsoLocal,
        TopDown,
        Front,
        Side
    };

    /**
     * @class ViewportCameraController
     * @brief Wraps Renderer::Camera in Orbit mode for ImGui::Image viewport panels.
     */
    class ViewportCameraController
    {
    public:
        ViewportCameraController();

        void ApplyPreset(
            ViewportCameraPreset preset,
            const glm::vec3& robotWorldPosEngine = glm::vec3(0.0f),
            double fieldLengthM = 16.54,
            double fieldWidthM = 8.21);

        /**
         * @brief Updates orbit target when in FollowRobot preset.
         */
        void UpdateFollow(const glm::vec3& robotWorldPosEngine);

        /**
         * @brief Processes ImGui mouse drag/pan/wheel while viewport is hovered.
         * @return True if the user interacted with the camera this frame.
         */
        bool HandleImGuiInput(bool hovered);

        void SyncFrom(const ViewportCameraController& other);

        ViewportCameraPreset GetPreset() const { return preset_; }
        Camera& GetCamera() { return camera_; }
        const Camera& GetCamera() const { return camera_; }

    private:
        void SyncEyeFromOrbit();

        Camera camera_;
        ViewportCameraPreset preset_ = ViewportCameraPreset::FollowRobot;
        glm::vec3 followLocalOffset_{ 0.0f, 0.35f, 0.0f };
    };
}
