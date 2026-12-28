/**
 * @file Camera.cpp
 * @brief Implementation of camera view/projection mathematics and input handling.
 */

#include "Renderer/Camera.h"
#include "Renderer/GlApi.h"
#include "Utils/Log.h"
#include "Utils/DebugDraw.h"

#if !FRCBANANASIM_USE_GLES
#include <GLFW/glfw3.h>
#endif
#include <algorithm>
#include <cmath>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

namespace FRCBananaSim::Renderer
{
    using Utils::DebugDraw;

    Camera::Camera(glm::vec3 startPosition)
        : position(startPosition)
    {}

    glm::vec3 Camera::Front() const
    {
        float yawRad = glm::radians(yawDegrees);
        float pitchRad = glm::radians(pitchDegrees);
        glm::vec3 front;
        front.x = std::cos(yawRad) * std::cos(pitchRad);
        front.y = std::sin(pitchRad);
        front.z = std::sin(yawRad) * std::cos(pitchRad);
        return glm::normalize(front);
    }

    glm::vec3 Camera::Right() const
    {
        return glm::normalize(glm::cross(Front(), glm::vec3(0.0f, 1.0f, 0.0f)));
    }

    glm::vec3 Camera::Up() const
    {
        return glm::normalize(glm::cross(Right(), Front()));
    }

    void Camera::SetMode(Mode newMode)
    {
        if (newMode == mode)
        {
            return;
        }

        if (newMode == Mode::Orbit)
        {
            orbitTarget = position + Front() * orbitDistance;
        }

        mode = newMode;
        SIM_LOG_INFO("Camera: switched to " << (mode == Mode::Orbit ? "Orbit" : "Free-fly") << " mode");
    }

    Camera::Mode Camera::GetMode() const
    {
        return mode;
    }

    void Camera::ProcessInput(Input& input, float deltaTime)
    {
#if FRCBANANASIM_USE_GLES
        (void)input; (void)deltaTime;
        return;
#else
        // Capture cursor while right mouse button is held down; release when not
        bool isLookButtonDown = m_mouseLookEnabled && input.IsMouseButtonDown(GLFW_MOUSE_BUTTON_RIGHT);
        input.SetCursorCaptured(isLookButtonDown);

        // --- Mode toggle (Tab) using edge-triggered check from Input ---
        if (m_keyboardMovementEnabled && input.WasKeyPressed(GLFW_KEY_TAB))
        {
            SetMode(mode == Mode::FreeFly ? Mode::Orbit : Mode::FreeFly);
        }

        // Consume scroll accumulated via ProcessScroll
        double scrollThisFrame = input.MouseScrollDeltaY() - pendingScrollDelta;
        pendingScrollDelta = input.MouseScrollDeltaY();

        float velocity = moveSpeed * deltaTime;
        glm::vec3 front = Front();
        glm::vec3 right = Right();

        if (m_keyboardMovementEnabled)
        {
            if (mode == Mode::FreeFly)
            {
                if (isLookButtonDown)
                {
                    if (input.IsKeyDown(GLFW_KEY_W)) position += front * velocity;
                    if (input.IsKeyDown(GLFW_KEY_S)) position -= front * velocity;
                    if (input.IsKeyDown(GLFW_KEY_A)) position -= right * velocity;
                    if (input.IsKeyDown(GLFW_KEY_D)) position += right * velocity;
                    if (input.IsKeyDown(GLFW_KEY_SPACE))        position += glm::vec3(0.0f, 1.0f, 0.0f) * velocity;
                    if (input.IsKeyDown(GLFW_KEY_LEFT_CONTROL)) position -= glm::vec3(0.0f, 1.0f, 0.0f) * velocity;
                }
            }
            else // Mode::Orbit
            {
                if (isLookButtonDown)
                {
                    if (input.IsKeyDown(GLFW_KEY_W)) orbitTarget += front * velocity;
                    if (input.IsKeyDown(GLFW_KEY_S)) orbitTarget -= front * velocity;
                    if (input.IsKeyDown(GLFW_KEY_A)) orbitTarget -= right * velocity;
                    if (input.IsKeyDown(GLFW_KEY_D)) orbitTarget += right * velocity;
                    if (input.IsKeyDown(GLFW_KEY_SPACE))        orbitTarget += glm::vec3(0.0f, 1.0f, 0.0f) * velocity;
                    if (input.IsKeyDown(GLFW_KEY_LEFT_CONTROL)) orbitTarget -= glm::vec3(0.0f, 1.0f, 0.0f) * velocity;
                }

                if (m_mouseLookEnabled)
                {
                    orbitDistance -= static_cast<float>(scrollThisFrame) * zoomSpeed;
                    orbitDistance = std::clamp(orbitDistance, minOrbitDistance, maxOrbitDistance);
                }
            }
        }

        // Apply mouse-look only when enabled and cursor is captured
        if (m_mouseLookEnabled && input.IsCursorCaptured())
        {
            double deltaX = input.MouseDeltaX();
            // Input delivers screen delta where downward is positive; invert for pitch
            double deltaY = -input.MouseDeltaY();

            yawDegrees += static_cast<float>(deltaX) * mouseSensitivity;
            pitchDegrees += static_cast<float>(deltaY) * mouseSensitivity;
            pitchDegrees = std::clamp(pitchDegrees, -89.0f, 89.0f);
        }

        if (mode == Mode::Orbit)
        {
            position = orbitTarget - Front() * orbitDistance;
        }
#endif
    }

    glm::mat4 Camera::GetViewMatrix() const
    {
        return glm::lookAt(position, position + Front(), Up());
    }

    glm::mat4 Camera::GetProjectionMatrix(float aspectRatio) const
    {
        return glm::perspective(glm::radians(fovDegrees), aspectRatio, nearPlane, farPlane);
    }
}