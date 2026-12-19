/**
 * @file ViewportCameraController.cpp
 * @brief Orbit/pan/zoom camera controller driven by ImGui viewport hover input.
 */

#include "Renderer/Scene/ViewportCameraController.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/constants.hpp>
#include <imgui.h>

namespace FRCBananaSim::Renderer
{
    ViewportCameraController::ViewportCameraController()
    {
        camera_.SetMode(Camera::Mode::Orbit);
        camera_.SetKeyboardMovementEnabled(false);
        camera_.fovDegrees = 45.0f;
        camera_.nearPlane = 0.05f;
        camera_.farPlane = 200.0f;
        camera_.minOrbitDistance = 0.4f;
        camera_.maxOrbitDistance = 60.0f;
        ApplyPreset(ViewportCameraPreset::FollowRobot, glm::vec3(0.0f));
    }

    void ViewportCameraController::SyncEyeFromOrbit()
    {
        camera_.pitchDegrees = std::clamp(camera_.pitchDegrees, -89.0f, 89.0f);
        camera_.orbitDistance = std::clamp(camera_.orbitDistance, camera_.minOrbitDistance, camera_.maxOrbitDistance);

        const float yawRad = glm::radians(camera_.yawDegrees);
        const float pitchRad = glm::radians(camera_.pitchDegrees);
        glm::vec3 front;
        front.x = std::cos(yawRad) * std::cos(pitchRad);
        front.y = std::sin(pitchRad);
        front.z = std::sin(yawRad) * std::cos(pitchRad);
        front = glm::normalize(front);

        camera_.position = camera_.orbitTarget - front * camera_.orbitDistance;
    }

    void ViewportCameraController::ApplyPreset(
        ViewportCameraPreset preset,
        const glm::vec3& robotWorldPosEngine,
        double fieldLengthM,
        double /*fieldWidthM*/)
    {
        preset_ = preset;
        switch (preset)
        {
        case ViewportCameraPreset::FollowRobot:
            camera_.orbitTarget = robotWorldPosEngine + followLocalOffset_;
            camera_.yawDegrees = -45.0f;
            camera_.pitchDegrees = -28.0f;
            camera_.orbitDistance = 2.8f;
            break;
        case ViewportCameraPreset::FieldOverview:
            camera_.orbitTarget = glm::vec3(0.0f, 0.25f, 0.0f);
            camera_.yawDegrees = -90.0f;
            camera_.pitchDegrees = -55.0f;
            camera_.orbitDistance = static_cast<float>(std::max(10.0, fieldLengthM * 0.95));
            break;
        case ViewportCameraPreset::DriverStationBlue:
            camera_.orbitTarget = glm::vec3(0.0f, 0.6f, 0.0f);
            camera_.yawDegrees = 90.0f; // looking toward +Z (Red end from Blue wall)
            camera_.pitchDegrees = -18.0f;
            camera_.orbitDistance = static_cast<float>(fieldLengthM * 0.5 + 3.2);
            break;
        case ViewportCameraPreset::DriverStationRed:
            camera_.orbitTarget = glm::vec3(0.0f, 0.6f, 0.0f);
            camera_.yawDegrees = -90.0f; // looking toward -Z (Blue end from Red wall)
            camera_.pitchDegrees = -18.0f;
            camera_.orbitDistance = static_cast<float>(fieldLengthM * 0.5 + 3.2);
            break;
        case ViewportCameraPreset::IsoLocal:
            camera_.orbitTarget = robotWorldPosEngine + followLocalOffset_;
            camera_.yawDegrees = -135.0f;
            camera_.pitchDegrees = -26.0f;
            camera_.orbitDistance = 2.4f;
            break;
        case ViewportCameraPreset::TopDown:
            camera_.orbitTarget = robotWorldPosEngine + followLocalOffset_;
            camera_.yawDegrees = -90.0f;
            camera_.pitchDegrees = -88.0f;
            camera_.orbitDistance = 3.6f;
            break;
        case ViewportCameraPreset::Front:
            camera_.orbitTarget = robotWorldPosEngine + followLocalOffset_;
            camera_.yawDegrees = -90.0f;
            camera_.pitchDegrees = -10.0f;
            camera_.orbitDistance = 2.4f;
            break;
        case ViewportCameraPreset::Side:
            camera_.orbitTarget = robotWorldPosEngine + followLocalOffset_;
            camera_.yawDegrees = 0.0f;
            camera_.pitchDegrees = -10.0f;
            camera_.orbitDistance = 2.4f;
            break;
        }
        SyncEyeFromOrbit();
    }

    void ViewportCameraController::UpdateFollow(const glm::vec3& robotWorldPosEngine)
    {
        if (preset_ == ViewportCameraPreset::FollowRobot)
        {
            camera_.orbitTarget = robotWorldPosEngine + followLocalOffset_;
            SyncEyeFromOrbit();
        }
    }

    bool ViewportCameraController::HandleImGuiInput(bool hovered)
    {
        if (!hovered) return false;
        ImGuiIO& io = ImGui::GetIO();
        bool changed = false;

        if (std::abs(io.MouseWheel) > 1e-4f)
        {
            const float factor = std::pow(0.88f, io.MouseWheel);
            camera_.orbitDistance = std::clamp(
                camera_.orbitDistance * factor,
                camera_.minOrbitDistance,
                camera_.maxOrbitDistance);
            changed = true;
        }

        if (ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0.0f))
        {
            const ImVec2 d = io.MouseDelta;
            if (io.KeyShift)
            {
                // Shift + Left drag pans
                const float yawRad = glm::radians(camera_.yawDegrees);
                const float pitchRad = glm::radians(camera_.pitchDegrees);
                glm::vec3 front(
                    std::cos(yawRad) * std::cos(pitchRad),
                    std::sin(pitchRad),
                    std::sin(yawRad) * std::cos(pitchRad));
                front = glm::normalize(front);
                glm::vec3 right = glm::normalize(glm::cross(front, glm::vec3(0.0f, 1.0f, 0.0f)));
                glm::vec3 up = glm::normalize(glm::cross(right, front));
                const float panScale = 0.0022f * camera_.orbitDistance;
                camera_.orbitTarget -= right * (d.x * panScale);
                camera_.orbitTarget += up * (d.y * panScale);
            }
            else
            {
                camera_.yawDegrees += d.x * 0.40f;
                camera_.pitchDegrees = std::clamp(camera_.pitchDegrees - d.y * 0.35f, -89.0f, 89.0f);
            }
            changed = true;
        }

        if (ImGui::IsMouseDragging(ImGuiMouseButton_Right, 0.0f) ||
            ImGui::IsMouseDragging(ImGuiMouseButton_Middle, 0.0f))
        {
            const ImVec2 d = io.MouseDelta;
            const float yawRad = glm::radians(camera_.yawDegrees);
            const float pitchRad = glm::radians(camera_.pitchDegrees);
            glm::vec3 front(
                std::cos(yawRad) * std::cos(pitchRad),
                std::sin(pitchRad),
                std::sin(yawRad) * std::cos(pitchRad));
            front = glm::normalize(front);
            glm::vec3 right = glm::normalize(glm::cross(front, glm::vec3(0.0f, 1.0f, 0.0f)));
            glm::vec3 up = glm::normalize(glm::cross(right, front));
            const float panScale = 0.0022f * camera_.orbitDistance;
            camera_.orbitTarget -= right * (d.x * panScale);
            camera_.orbitTarget += up * (d.y * panScale);
            changed = true;
        }

        if (changed)
        {
            SyncEyeFromOrbit();
        }
        return changed;
    }

    void ViewportCameraController::SyncFrom(const ViewportCameraController& other)
    {
        camera_.yawDegrees = other.camera_.yawDegrees;
        camera_.pitchDegrees = other.camera_.pitchDegrees;
        camera_.orbitDistance = other.camera_.orbitDistance;
        camera_.orbitTarget = other.camera_.orbitTarget;
        camera_.fovDegrees = other.camera_.fovDegrees;
        SyncEyeFromOrbit();
    }
}
