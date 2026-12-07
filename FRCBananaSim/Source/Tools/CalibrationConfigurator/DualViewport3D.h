/**
 * @file DualViewport3D.h
 * @brief OpenGL 3.3 Core side-by-side 3D offscreen FBO renderer comparing Real robot pose vs 1 kHz Sim Replay.
 */

#pragma once

#include "Calibration/CalibrationPoseReconstructor.h"

#include <glad/glad.h>
#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>
#include <imgui.h>

#include <cstdint>
#include <string>

namespace FRCBananaSim::Tools::CalibrationConfigurator
{
    enum class SplitCameraPreset
    {
        IsoNWU = 0,
        TopDown,
        Front,
        Side
    };

    class DualViewport3D
    {
    public:
        DualViewport3D() = default;
        ~DualViewport3D();

        DualViewport3D(const DualViewport3D&) = delete;
        DualViewport3D& operator=(const DualViewport3D&) = delete;

        bool Initialize();
        void Shutdown();

        void ApplyCameraPreset(SplitCameraPreset preset);

        void RenderSideBySideUI(
            const Calibration::ReconstructedRobotScene& realScene,
            const Calibration::ReconstructedRobotScene& simScene,
            double currentTimeS,
            const Calibration::CalibrationLogSample& realSample,
            const Calibration::CalibrationLogSample& simSample);

        bool syncCameras = true;
        bool followChassis = true;
        bool showGhostOverlay = true;
        bool showGrid = true;

    private:
        struct FramebufferTarget
        {
            GLuint fbo = 0;
            GLuint colorTex = 0;
            GLuint depthRbo = 0;
            int width = 0;
            int height = 0;
        };

        struct CameraState
        {
            float yawDeg = 35.0f;
            float pitchDeg = 28.0f;
            float distanceM = 2.6f;
            glm::vec3 target{0.0f, 0.22f, 0.0f};
        };

        void EnsureFramebuffer(FramebufferTarget& fb, int width, int height);
        void DestroyFramebuffer(FramebufferTarget& fb);

        void RenderSceneToFbo(
            FramebufferTarget& fb,
            const Calibration::ReconstructedRobotScene& primary,
            const Calibration::ReconstructedRobotScene* ghost,
            const CameraState& cam,
            const glm::vec3& bgClear);

        void DrawPrimitive(
            const Calibration::ReconstructedPrimitive& prim,
            const glm::mat4& viewProj,
            bool isGhost);

        void HandleViewportInput(CameraState& activeCam, bool isHovered, const ImVec2& canvasOrigin, const ImVec2& canvasSize);

        bool m_initialized = false;
        GLuint m_litProgram = 0;
        GLuint m_lineProgram = 0;

        GLuint m_boxVao = 0, m_boxVbo = 0, m_boxEbo = 0;
        GLuint m_cylVao = 0, m_cylVbo = 0, m_cylEbo = 0;
        GLsizei m_cylIndexCount = 0;
        GLuint m_gridVao = 0, m_gridVbo = 0;
        GLsizei m_gridVertexCount = 0;

        FramebufferTarget m_leftFbo{};
        FramebufferTarget m_rightFbo{};
        CameraState m_leftCam{};
        CameraState m_rightCam{};
    };
}
