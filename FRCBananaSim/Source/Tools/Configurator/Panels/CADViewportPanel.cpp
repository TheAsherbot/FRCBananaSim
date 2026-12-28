/**
 * @file CADViewportPanel.cpp
 * @brief Implementation of the interactive 3D CAD preview viewport with orbit camera,
 *        left-handed coordinate system (+X Right, +Y Up, +Z Front), bumper wireframes,
 *        and joint arc visualization.
 */

#include "Tools/Configurator/Panels/CADViewportPanel.h"
#include "Tools/Configurator/Panels/ConfiguratorWidgets.h"
#include "Tools/Configurator/ConfiguratorState.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/ext/matrix_clip_space.hpp>
#include <glm/ext/matrix_transform.hpp>
#include <nlohmann/json.hpp>
#include <fstream>
#include <filesystem>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Tools::Configurator
{
    using Robot::Schema::RobotSchemaLoader;

    CADViewportPanel::CADViewportPanel()
    {
        SetPreset(CameraPreset::Fusion360, /*save=*/false);
        // Default camera state
        cameraTarget = glm::vec3(0.0f, 0.25f, 0.0f);
        cameraDistance = 2.2f;
        cameraYaw = 215.0f;
        cameraPitch = 25.0f;
        cameraConfig.isOrthographic = false;

        LoadSettings();
    }

    void CADViewportPanel::SetPreset(CameraPreset preset, bool save)
    {
        cameraConfig.preset = preset;
        if (preset == CameraPreset::Fusion360)
        {
            cameraConfig.invertScrollZoom = true; // Inverted: Scroll forward/up = zoom in
            cameraConfig.orbitSensitivity = 0.40f;
            cameraConfig.panSensitivity = 0.0025f;
            cameraConfig.zoomSensitivity = 0.20f;
        }
        else if (preset == CameraPreset::Blender)
        {
            cameraConfig.invertScrollZoom = true;
            cameraConfig.orbitSensitivity = 0.40f;
            cameraConfig.panSensitivity = 0.0025f;
            cameraConfig.zoomSensitivity = 0.20f;
        }
        else if (preset == CameraPreset::StandardCAD)
        {
            cameraConfig.invertScrollZoom = true;
            cameraConfig.orbitSensitivity = 0.40f;
            cameraConfig.panSensitivity = 0.0025f;
            cameraConfig.zoomSensitivity = 0.20f;
        }
        if (save)
        {
            SaveSettings();
        }
    }

    void CADViewportPanel::LoadSettings(const std::string& filepath)
    {
        std::string configPath = ConfiguratorState::ResolveSettingsPath(filepath);

        if (!configPath.empty() && std::filesystem::exists(configPath))
        {
            try
            {
                std::ifstream f(configPath);
                if (f.is_open())
                {
                    nlohmann::json j;
                    f >> j;
                    if (j.contains("preset")) cameraConfig.preset = static_cast<CameraPreset>(j["preset"].get<int>());
                    if (j.contains("invertScrollZoom")) cameraConfig.invertScrollZoom = j["invertScrollZoom"].get<bool>();
                    if (j.contains("invertOrbitX")) cameraConfig.invertOrbitX = j["invertOrbitX"].get<bool>();
                    if (j.contains("invertOrbitY")) cameraConfig.invertOrbitY = j["invertOrbitY"].get<bool>();
                    if (j.contains("orbitSensitivity")) cameraConfig.orbitSensitivity = j["orbitSensitivity"].get<float>();
                    if (j.contains("panSensitivity")) cameraConfig.panSensitivity = j["panSensitivity"].get<float>();
                    if (j.contains("zoomSensitivity")) cameraConfig.zoomSensitivity = j["zoomSensitivity"].get<float>();
                    if (j.contains("fovDegrees")) cameraConfig.fovDegrees = j["fovDegrees"].get<float>();
                    if (j.contains("isOrthographic")) cameraConfig.isOrthographic = j["isOrthographic"].get<bool>();
                    if (j.contains("cameraYaw")) cameraYaw = j["cameraYaw"].get<float>();
                    if (j.contains("cameraPitch")) cameraPitch = j["cameraPitch"].get<float>();
                    if (j.contains("cameraDistance")) cameraDistance = j["cameraDistance"].get<float>();
                    if (j.contains("cameraTarget") && j["cameraTarget"].is_array() && j["cameraTarget"].size() == 3)
                    {
                        cameraTarget.x = j["cameraTarget"][0].get<float>();
                        cameraTarget.y = j["cameraTarget"][1].get<float>();
                        cameraTarget.z = j["cameraTarget"][2].get<float>();
                    }
                }
            }
            catch (...) {}
        }
    }

    void CADViewportPanel::SaveSettings(const std::string& filepath) const
    {
        std::string configPath = ConfiguratorState::ResolveSettingsPath(filepath);

        try
        {
            nlohmann::json j;

            if (std::filesystem::exists(configPath))
            {
                std::ifstream inF(configPath);
                if (inF.is_open())
                {
                    inF >> j;
                }
            }

            j["preset"] = static_cast<int>(cameraConfig.preset);
            j["invertScrollZoom"] = cameraConfig.invertScrollZoom;
            j["invertOrbitX"] = cameraConfig.invertOrbitX;
            j["invertOrbitY"] = cameraConfig.invertOrbitY;
            j["orbitSensitivity"] = cameraConfig.orbitSensitivity;
            j["panSensitivity"] = cameraConfig.panSensitivity;
            j["zoomSensitivity"] = cameraConfig.zoomSensitivity;
            j["fovDegrees"] = cameraConfig.fovDegrees;
            j["isOrthographic"] = cameraConfig.isOrthographic;
            j["cameraYaw"] = cameraYaw;
            j["cameraPitch"] = cameraPitch;
            j["cameraDistance"] = cameraDistance;
            j["cameraTarget"] = { cameraTarget.x, cameraTarget.y, cameraTarget.z };

            std::ofstream f(configPath);
            if (f.is_open())
            {
                f << j.dump(2);
            }
        }
        catch (...) {}
    }

    void CADViewportPanel::ResetCamera()
    {
        cameraTarget = glm::vec3(0.0f, 0.25f, 0.0f);
        cameraDistance = 2.2f;
        cameraYaw = 215.0f; // Behind and slightly left of robot, looking forward (+Z) and right (+X)
        cameraPitch = 25.0f;
        cameraConfig.isOrthographic = false;
        SaveSettings();
    }

    void CADViewportPanel::SetCanonicalView(CanonicalView view, bool makeOrtho)
    {
        switch (view)
        {
        case CanonicalView::Right: // +X
            cameraYaw = 90.0f;
            cameraPitch = 0.0f;
            break;
        case CanonicalView::Left: // -X
            cameraYaw = 270.0f;
            cameraPitch = 0.0f;
            break;
        case CanonicalView::Top: // +Y
            cameraYaw = 180.0f;
            cameraPitch = 89.99f;
            break;
        case CanonicalView::Bottom: // -Y
            cameraYaw = 180.0f;
            cameraPitch = -89.99f;
            break;
        case CanonicalView::Front: // +Z
            cameraYaw = 0.0f;
            cameraPitch = 0.0f;
            break;
        case CanonicalView::Back: // -Z
            cameraYaw = 180.0f;
            cameraPitch = 0.0f;
            break;
        default:
            break;
        }

        if (makeOrtho)
        {
            cameraConfig.isOrthographic = true;
        }

        SaveSettings();
    }

    void CADViewportPanel::ToggleOrthographic()
    {
        cameraConfig.isOrthographic = !cameraConfig.isOrthographic;
        SaveSettings();
    }

    bool CADViewportPanel::IsOrthographic() const
    {
        return cameraConfig.isOrthographic;
    }

    std::string CADViewportPanel::GetCurrentViewName() const
    {
        auto approxEq = [](float a, float b, float eps = 1.5f) {
            return std::abs(a - b) <= eps;
        };

        float normYaw = std::fmod(cameraYaw, 360.0f);
        if (normYaw < 0.0f) normYaw += 360.0f;

        std::string viewName;
        if (approxEq(cameraPitch, 89.99f, 2.0f) || approxEq(cameraPitch, 90.0f, 2.0f))
        {
            viewName = "Top (+Y)";
        }
        else if (approxEq(cameraPitch, -89.99f, 2.0f) || approxEq(cameraPitch, -90.0f, 2.0f))
        {
            viewName = "Bottom (-Y)";
        }
        else if (approxEq(cameraPitch, 0.0f, 2.0f))
        {
            if (approxEq(normYaw, 0.0f, 2.0f) || approxEq(normYaw, 360.0f, 2.0f))
                viewName = "Front (+Z)";
            else if (approxEq(normYaw, 90.0f, 2.0f))
                viewName = "Right (+X)";
            else if (approxEq(normYaw, 180.0f, 2.0f))
                viewName = "Back (-Z)";
            else if (approxEq(normYaw, 270.0f, 2.0f))
                viewName = "Left (-X)";
            else
                viewName = "Custom Angle";
        }
        else
        {
            viewName = "Perspective Orbit";
        }

        if (cameraConfig.isOrthographic)
        {
            viewName += " [Orthographic]";
        }
        else
        {
            viewName += " [Perspective]";
        }

        return viewName;
    }

    ImVec2 CADViewportPanel::ProjectToScreen(const glm::vec3& worldPos, const glm::mat4& viewProj,
        const ImVec2& viewOrigin, const ImVec2& viewSize)
    {
        glm::vec4 clip = viewProj * glm::vec4(worldPos, 1.0f);
        if (!cameraConfig.isOrthographic && clip.w <= 0.01f)
        {
            return ImVec2(-10000.0f, -10000.0f); // Behind near clipping plane
        }

        float w = cameraConfig.isOrthographic ? 1.0f : clip.w;
        glm::vec3 ndc = glm::vec3(clip) / w;
        float x = viewOrigin.x + (ndc.x * 0.5f + 0.5f) * viewSize.x;
        float y = viewOrigin.y + (-ndc.y * 0.5f + 0.5f) * viewSize.y;
        return ImVec2(x, y);
    }

    void CADViewportPanel::DrawWireframeBox(ImDrawList* drawList, const glm::vec3& center,
        const glm::vec3& halfExtents, const glm::quat& orientation, const glm::mat4& viewProj,
        const ImVec2& viewOrigin, const ImVec2& viewSize, ImU32 color, float lineThickness)
    {
        const glm::vec3 localCorners[8] = {
            glm::vec3(-halfExtents.x, -halfExtents.y, -halfExtents.z),
            glm::vec3( halfExtents.x, -halfExtents.y, -halfExtents.z),
            glm::vec3( halfExtents.x,  halfExtents.y, -halfExtents.z),
            glm::vec3(-halfExtents.x,  halfExtents.y, -halfExtents.z),
            glm::vec3(-halfExtents.x, -halfExtents.y,  halfExtents.z),
            glm::vec3( halfExtents.x, -halfExtents.y,  halfExtents.z),
            glm::vec3( halfExtents.x,  halfExtents.y,  halfExtents.z),
            glm::vec3(-halfExtents.x,  halfExtents.y,  halfExtents.z)
        };

        ImVec2 pts[8];
        for (int i = 0; i < 8; ++i)
        {
            glm::vec3 worldCorner = center + (orientation * localCorners[i]);
            pts[i] = ProjectToScreen(worldCorner, viewProj, viewOrigin, viewSize);
        }

        auto drawEdge = [&](int i, int j) {
            if (pts[i].x > -5000.0f && pts[j].x > -5000.0f)
            {
                drawList->AddLine(pts[i], pts[j], color, lineThickness);
            }
        };

        // Bottom quad
        drawEdge(0, 1); drawEdge(1, 2); drawEdge(2, 3); drawEdge(3, 0);
        // Top quad
        drawEdge(4, 5); drawEdge(5, 6); drawEdge(6, 7); drawEdge(7, 4);
        // Vertical pillars
        drawEdge(0, 4); drawEdge(1, 5); drawEdge(2, 6); drawEdge(3, 7);
    }

    void CADViewportPanel::DrawWireframeCylinder(ImDrawList* drawList, const glm::vec3& center,
        float radius, float halfHeight, const glm::vec3& inAxis, const glm::quat& orientation,
        const glm::mat4& viewProj, const ImVec2& viewOrigin, const ImVec2& viewSize,
        ImU32 color, int segments, float lineThickness)
    {
        if (radius <= 1e-4f || halfHeight <= 1e-4f) return;

        int N = std::max(8, std::min(32, segments));
        glm::vec3 axis = glm::length(inAxis) > 1e-5f ? glm::normalize(inAxis) : glm::vec3(1.0f, 0.0f, 0.0f);
        glm::vec3 ref = (std::abs(axis.y) < 0.9f) ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
        glm::vec3 u = glm::normalize(glm::cross(axis, ref));
        glm::vec3 v = glm::cross(axis, u);

        float step = (2.0f * 3.14159265358979323846f) / static_cast<float>(N);
        std::vector<ImVec2> topPts(N);
        std::vector<ImVec2> botPts(N);

        for (int i = 0; i < N; ++i)
        {
            float theta = static_cast<float>(i) * step;
            glm::vec3 radial = radius * (std::cos(theta) * u + std::sin(theta) * v);
            glm::vec3 pTopWorld = center + orientation * (axis * halfHeight + radial);
            glm::vec3 pBotWorld = center + orientation * (-axis * halfHeight + radial);

            topPts[i] = ProjectToScreen(pTopWorld, viewProj, viewOrigin, viewSize);
            botPts[i] = ProjectToScreen(pBotWorld, viewProj, viewOrigin, viewSize);
        }

        auto drawScreenLine = [&](const ImVec2& p0, const ImVec2& p1) {
            if (p0.x > -5000.0f && p1.x > -5000.0f)
            {
                drawList->AddLine(p0, p1, color, lineThickness);
            }
        };

        for (int i = 0; i < N; ++i)
        {
            int next = (i + 1) % N;
            drawScreenLine(topPts[i], topPts[next]);
            drawScreenLine(botPts[i], botPts[next]);
            if (i % (N / 4) == 0)
            {
                drawScreenLine(topPts[i], botPts[i]);
            }
        }
    }

    void CADViewportPanel::DrawWireframeSphere(ImDrawList* drawList, const glm::vec3& center,
        float radius, const glm::mat4& viewProj, const ImVec2& viewOrigin, const ImVec2& viewSize,
        ImU32 color, int segments, float lineThickness)
    {
        if (radius <= 1e-4f) return;

        int N = std::max(8, std::min(32, segments));
        float step = (2.0f * 3.14159265358979323846f) / static_cast<float>(N);

        auto drawCircle = [&](const glm::vec3& u, const glm::vec3& v) {
            ImVec2 prev;
            bool hasPrev = false;
            for (int i = 0; i <= N; ++i)
            {
                float theta = static_cast<float>(i) * step;
                glm::vec3 worldPt = center + radius * (std::cos(theta) * u + std::sin(theta) * v);
                ImVec2 scr = ProjectToScreen(worldPt, viewProj, viewOrigin, viewSize);
                if (scr.x > -5000.0f)
                {
                    if (hasPrev)
                    {
                        drawList->AddLine(prev, scr, color, lineThickness);
                    }
                    prev = scr;
                    hasPrev = true;
                }
                else
                {
                    hasPrev = false;
                }
            }
        };

        drawCircle(glm::vec3(1, 0, 0), glm::vec3(0, 1, 0)); // XY
        drawCircle(glm::vec3(1, 0, 0), glm::vec3(0, 0, 1)); // XZ
        drawCircle(glm::vec3(0, 1, 0), glm::vec3(0, 0, 1)); // YZ
    }

    void CADViewportPanel::DrawWireframeArcRamp(ImDrawList* drawList, const glm::vec3& center,
        float radius, float sweepAngleDeg, float startAngleDeg, float width, float thickness,
        const glm::vec3& inAxis, const glm::quat& orientation, const glm::mat4& viewProj,
        const ImVec2& viewOrigin, const ImVec2& viewSize, ImU32 color, float lineThickness)
    {
        if (radius <= 1e-4f || sweepAngleDeg <= 1e-4f || width <= 1e-4f) return;

        int N = 12;
        float sweepRad = glm::radians(sweepAngleDeg);
        float startRad = glm::radians(startAngleDeg);
        float stepRad = sweepRad / static_cast<float>(N);

        glm::vec3 axis = glm::length(inAxis) > 1e-5f ? glm::normalize(inAxis) : glm::vec3(1.0f, 0.0f, 0.0f);
        glm::vec3 ref = (std::abs(axis.x) < 0.9f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
        glm::vec3 u = glm::normalize(ref - glm::dot(ref, axis) * axis);
        glm::vec3 v = glm::cross(axis, u);

        float rInner = radius;
        float rOuter = radius + thickness;
        float halfW = width * 0.5f;

        auto getScreenPt = [&](float r, float theta, float wSign) -> ImVec2
        {
            glm::vec3 r_dir = std::cos(theta) * u + std::sin(theta) * v;
            glm::vec3 worldPt = center + orientation * (r * r_dir + (wSign * halfW) * axis);
            return ProjectToScreen(worldPt, viewProj, viewOrigin, viewSize);
        };

        auto drawScreenLine = [&](const ImVec2& p0, const ImVec2& p1) {
            if (p0.x > -5000.0f && p1.x > -5000.0f)
            {
                drawList->AddLine(p0, p1, color, lineThickness);
            }
        };

        for (int i = 0; i < N; ++i)
        {
            float th0 = startRad + static_cast<float>(i) * stepRad;
            float th1 = startRad + static_cast<float>(i + 1) * stepRad;

            ImVec2 inL0 = getScreenPt(rInner, th0, -1.0f);
            ImVec2 inL1 = getScreenPt(rInner, th1, -1.0f);
            ImVec2 inR0 = getScreenPt(rInner, th0,  1.0f);
            ImVec2 inR1 = getScreenPt(rInner, th1,  1.0f);

            ImVec2 outL0 = getScreenPt(rOuter, th0, -1.0f);
            ImVec2 outL1 = getScreenPt(rOuter, th1, -1.0f);
            ImVec2 outR0 = getScreenPt(rOuter, th0,  1.0f);
            ImVec2 outR1 = getScreenPt(rOuter, th1,  1.0f);

            drawScreenLine(inL0, inL1);
            drawScreenLine(inR0, inR1);
            drawScreenLine(outL0, outL1);
            drawScreenLine(outR0, outR1);

            if (i == 0 || i == N - 1 || (i % 3 == 0))
            {
                drawScreenLine(inL0, inR0);
                drawScreenLine(outL0, outR0);
                drawScreenLine(inL0, outL0);
                drawScreenLine(inR0, outR0);
            }
        }
        float thEnd = startRad + sweepRad;
        ImVec2 inLend = getScreenPt(rInner, thEnd, -1.0f);
        ImVec2 inRend = getScreenPt(rInner, thEnd,  1.0f);
        ImVec2 outLend = getScreenPt(rOuter, thEnd, -1.0f);
        ImVec2 outRend = getScreenPt(rOuter, thEnd,  1.0f);
        drawScreenLine(inLend, inRend);
        drawScreenLine(outLend, outRend);
        drawScreenLine(inLend, outLend);
        drawScreenLine(inRend, outRend);
    }

    void CADViewportPanel::DrawJointAxis(ImDrawList* drawList, const glm::vec3& origin,
        const glm::vec3& axis, float lowerLimit, float upperLimit, bool hasLimits,
        bool isRevolute, const glm::mat4& viewProj, const ImVec2& viewOrigin,
        const ImVec2& viewSize, bool isSelected, bool isHovered)
    {
        ImU32 axisColor;
        float lineThick = 1.8f;
        if (isSelected)
        {
            axisColor = IM_COL32(0, 190, 255, 255); // Electric Blue strictly for Selected
            lineThick = 3.2f;
        }
        else if (isHovered)
        {
            axisColor = IM_COL32(255, 235, 40, 255); // Electric Yellow for Hover / Arrow Navigation
            lineThick = 3.0f;
        }
        else
        {
            axisColor = IM_COL32(0, 220, 120, 180); // Muted Green for unselected joint
            lineThick = 1.8f;
        }

        // Outer glow halo if selected or hovered
        if (isSelected || isHovered)
        {
            ImU32 glowCol = isSelected ? IM_COL32(0, 170, 255, 95) : IM_COL32(255, 220, 0, 95);
            glm::vec3 normAxis = (glm::length(axis) > 1e-6f) ? glm::normalize(axis) : glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 axisEnd = origin + normAxis * 0.25f;
            ImVec2 p0 = ProjectToScreen(origin, viewProj, viewOrigin, viewSize);
            ImVec2 p1 = ProjectToScreen(axisEnd, viewProj, viewOrigin, viewSize);
            if (p0.x > -5000.0f && p1.x > -5000.0f)
            {
                drawList->AddLine(p0, p1, glowCol, 5.5f);
                drawList->AddCircleFilled(p0, 6.0f, glowCol);
            }
        }

        // Draw axis stem
        glm::vec3 normAxis = (glm::length(axis) > 1e-6f) ? glm::normalize(axis) : glm::vec3(0.0f, 1.0f, 0.0f);
        glm::vec3 axisEnd = origin + normAxis * 0.25f;
        ImVec2 p0 = ProjectToScreen(origin, viewProj, viewOrigin, viewSize);
        ImVec2 p1 = ProjectToScreen(axisEnd, viewProj, viewOrigin, viewSize);

        if (p0.x > -5000.0f && p1.x > -5000.0f)
        {
            drawList->AddLine(p0, p1, axisColor, lineThick);
            drawList->AddCircleFilled(p0, 4.0f, axisColor);
        }

        // Draw range of motion arc for revolute joint
        if (isRevolute && hasLimits && (isSelected || isHovered) && p0.x > -5000.0f)
        {
            ImU32 arcColor = isSelected ? IM_COL32(0, 190, 255, 180) : IM_COL32(255, 235, 40, 180);
            // Build reference perpendicular vector to axis
            glm::vec3 ref(0.0f, 1.0f, 0.0f);
            if (std::abs(glm::dot(ref, normAxis)) > 0.9f)
            {
                ref = glm::vec3(1.0f, 0.0f, 0.0f);
            }
            glm::vec3 u = glm::normalize(glm::cross(normAxis, ref));
            glm::vec3 v = glm::normalize(glm::cross(normAxis, u));

            constexpr int segments = 16;
            float arcRadius = 0.18f;
            float step = (upperLimit - lowerLimit) / static_cast<float>(segments);

            ImVec2 prevPt;
            bool hasPrev = false;

            for (int s = 0; s <= segments; ++s)
            {
                float ang = lowerLimit + s * step;
                glm::vec3 arcPt = origin + (u * std::cos(ang) + v * std::sin(ang)) * arcRadius;
                ImVec2 scr = ProjectToScreen(arcPt, viewProj, viewOrigin, viewSize);
                if (scr.x > -5000.0f)
                {
                    if (hasPrev)
                    {
                        drawList->AddLine(prevPt, scr, arcColor, 2.2f);
                    }
                    prevPt = scr;
                    hasPrev = true;
                }
                else
                {
                    hasPrev = false;
                }
            }
        }
    }

    bool CADViewportPanel::DrawOrientationGizmo(ImDrawList* drawList, const glm::mat4& view,
        const ImVec2& viewOrigin, const ImVec2& viewSize)
    {
        ImVec2 center(viewOrigin.x + 55.0f, viewOrigin.y + viewSize.y - 55.0f);
        constexpr float gizmoRadius = 40.0f;
        drawList->AddCircleFilled(center, gizmoRadius, IM_COL32(20, 22, 28, 220));
        drawList->AddCircle(center, gizmoRadius, IM_COL32(55, 60, 72, 230), 36, 1.5f);

        glm::mat3 rot(view);
        struct AxisGizmo
        {
            glm::vec3 worldDir;
            ImU32 color;
            const char* label;
            const char* tooltip;
            CanonicalView view;
            bool isPositive;
            float radius;
            float depth;
            ImVec2 scrPt;
        };

        AxisGizmo axes[6] = {
            { glm::vec3( 1.0f,  0.0f,  0.0f), IM_COL32(235,  60,  60, 255), "X",  "Right View (+X)",  CanonicalView::Right,  true,  8.0f, 0.0f, ImVec2(0,0) },
            { glm::vec3(-1.0f,  0.0f,  0.0f), IM_COL32(180,  50,  50, 210), "-X", "Left View (-X)",   CanonicalView::Left,   false, 5.5f, 0.0f, ImVec2(0,0) },
            { glm::vec3( 0.0f,  1.0f,  0.0f), IM_COL32( 60, 230,  60, 255), "Y",  "Top View (+Y)",    CanonicalView::Top,    true,  8.0f, 0.0f, ImVec2(0,0) },
            { glm::vec3( 0.0f, -1.0f,  0.0f), IM_COL32( 50, 170,  50, 210), "-Y", "Bottom View (-Y)", CanonicalView::Bottom, false, 5.5f, 0.0f, ImVec2(0,0) },
            { glm::vec3( 0.0f,  0.0f,  1.0f), IM_COL32( 70, 140, 255, 255), "Z",  "Front View (+Z)",  CanonicalView::Front,  true,  8.0f, 0.0f, ImVec2(0,0) },
            { glm::vec3( 0.0f,  0.0f, -1.0f), IM_COL32( 50, 100, 210, 210), "-Z", "Back View (-Z)",   CanonicalView::Back,   false, 5.5f, 0.0f, ImVec2(0,0) }
        };

        float armLen = 26.0f;
        for (int i = 0; i < 6; ++i)
        {
            glm::vec3 camDir = rot * axes[i].worldDir;
            axes[i].depth = camDir.z;
            axes[i].scrPt = ImVec2(center.x + camDir.x * armLen, center.y - camDir.y * armLen);
        }

        // Sort order: largest depth (farthest away) first, smallest depth (closest) last
        int order[6] = { 0, 1, 2, 3, 4, 5 };
        std::sort(std::begin(order), std::end(order), [&](int a, int b) {
            return axes[a].depth > axes[b].depth;
        });

        // Hit testing: test closest axes first
        ImGuiIO& io = ImGui::GetIO();
        int hoveredIndex = -1;
        for (int i = 5; i >= 0; --i)
        {
            int idx = order[i];
            float dist = std::hypot(io.MousePos.x - axes[idx].scrPt.x, io.MousePos.y - axes[idx].scrPt.y);
            if (dist <= axes[idx].radius + 3.0f)
            {
                hoveredIndex = idx;
                break;
            }
        }

        bool clicked = false;
        if (hoveredIndex != -1)
        {
            ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
            ImGui::SetTooltip("%s\nClick to snap view [Orthographic]", axes[hoveredIndex].tooltip);
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left))
            {
                SetCanonicalView(axes[hoveredIndex].view, /*makeOrtho=*/true);
                clicked = true;
            }
        }

        // Render stalks and bubbles from back to front
        for (int i = 0; i < 6; ++i)
        {
            const auto& a = axes[order[i]];
            bool isHovered = (order[i] == hoveredIndex);

            if (a.isPositive)
            {
                drawList->AddLine(center, a.scrPt, a.color, isHovered ? 3.5f : 2.5f);
                drawList->AddCircleFilled(a.scrPt, a.radius, a.color);
                if (isHovered)
                {
                    drawList->AddCircle(a.scrPt, a.radius + 2.0f, IM_COL32(255, 255, 255, 255), 16, 2.0f);
                }
                drawList->AddText(ImVec2(a.scrPt.x - 3.5f, a.scrPt.y - 6.5f), IM_COL32(15, 15, 20, 255), a.label);
            }
            else
            {
                // Negative axis opposite dot / stalk
                if (a.depth < 0.0f || isHovered)
                {
                    drawList->AddLine(center, a.scrPt, IM_COL32(90, 95, 110, 140), 1.5f);
                    drawList->AddCircleFilled(a.scrPt, a.radius, a.color);
                    if (isHovered)
                    {
                        drawList->AddCircle(a.scrPt, a.radius + 2.0f, IM_COL32(255, 255, 255, 255), 16, 2.0f);
                    }
                }
            }
        }

        return clicked;
    }

    void CADViewportPanel::Render(ConfiguratorState& state)
    {
        ImGui::TextDisabled("3D CAD PREVIEW VIEWPORT");

        float resetViewW = ImGui::CalcTextSize("Reset View").x + ImGui::GetStyle().FramePadding.x * 2.0f + 8.0f;
        AutoWrapSameLine(resetViewW);
        if (ImGui::SmallButton("Reset View"))
        {
            ResetCamera();
        }

        float camSettingsW = ImGui::CalcTextSize("Camera Settings").x + ImGui::GetStyle().FramePadding.x * 2.0f + 8.0f;
        AutoWrapSameLine(camSettingsW);
        if (ImGui::SmallButton("Camera Settings"))
        {
            showCameraSettings = !showCameraSettings;
        }

        const char* projBtnLabel = cameraConfig.isOrthographic ? "[Projection: Ortho (O)]" : "[Projection: Perspective (P)]";
        float projBtnW = ImGui::CalcTextSize(projBtnLabel).x + ImGui::GetStyle().FramePadding.x * 2.0f + 8.0f;
        AutoWrapSameLine(projBtnW);
        if (ImGui::SmallButton(projBtnLabel))
        {
            ToggleOrthographic();
        }
        if (ImGui::IsItemHovered())
        {
            ImGui::SetTooltip("Toggle between Perspective and Orthographic projection (Hotkey: O/P)");
        }

        const char* axesLabel = "Axes: +X Right (Red) | +Y Up (Green) | +Z Front (Blue)";
        float axesW = ImGui::CalcTextSize(axesLabel).x + 16.0f;
        AutoWrapSameLine(axesW);
        ImGui::TextColored(ImVec4(0.6f, 0.7f, 0.85f, 1.0f), "%s", axesLabel);

        // Camera Settings Popover / Window
        if (showCameraSettings)
        {
            ImGui::SetNextWindowSize(ImVec2(360.0f, 360.0f), ImGuiCond_FirstUseEver);
            if (ImGui::Begin("Camera Navigation Settings", &showCameraSettings))
            {
                ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Navigation Preset");
                int currentPreset = static_cast<int>(cameraConfig.preset);
                const char* presets[] = {
                    "Fusion 360 (MMB Pan, Shift+MMB Rotate)",
                    "Blender (MMB Rotate, Shift+MMB Pan)",
                    "Standard CAD (LMB Rotate, RMB Pan)"
                };
                if (ImGui::Combo("##PresetCombo", &currentPreset, presets, IM_ARRAYSIZE(presets)))
                {
                    SetPreset(static_cast<CameraPreset>(currentPreset));
                }

                ImGui::Spacing();
                ImGui::Separator();
                ImGui::Spacing();

                ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Projection & Optics");
                if (ImGui::Checkbox("Orthographic Projection", &cameraConfig.isOrthographic))
                {
                    SaveSettings();
                }
                if (ImGui::IsItemHovered())
                {
                    ImGui::SetTooltip("Flat, parallel projection without perspective foreshortening (Hotkey: O/P).");
                }

                ImGui::Spacing();
                ImGui::Separator();
                ImGui::Spacing();

                ImGui::TextColored(ImVec4(1.0f, 0.84f, 0.0f, 1.0f), "Controls & Sensitivity");
                if (ImGui::Checkbox("Invert Mouse Wheel Zoom", &cameraConfig.invertScrollZoom))
                {
                    SaveSettings();
                }
                if (ImGui::IsItemHovered())
                {
                    ImGui::SetTooltip("Reverse scroll wheel zoom direction.");
                }

                if (ImGui::Checkbox("Invert Orbit (Horizontal X)", &cameraConfig.invertOrbitX))
                {
                    SaveSettings();
                }
                if (ImGui::IsItemHovered())
                {
                    ImGui::SetTooltip("Reverse left/right orbit direction.");
                }

                if (ImGui::Checkbox("Invert Orbit (Vertical Y)", &cameraConfig.invertOrbitY))
                {
                    SaveSettings();
                }
                if (ImGui::IsItemHovered())
                {
                    ImGui::SetTooltip("Reverse up/down orbit direction.");
                }

                if (ImGui::SliderFloat("Orbit Sensitivity", &cameraConfig.orbitSensitivity, 0.10f, 1.20f, "%.2f"))
                {
                    SaveSettings();
                }
                if (ImGui::SliderFloat("Pan Sensitivity", &cameraConfig.panSensitivity, 0.0005f, 0.0080f, "%.4f"))
                {
                    SaveSettings();
                }
                if (ImGui::SliderFloat("Zoom Sensitivity", &cameraConfig.zoomSensitivity, 0.05f, 0.60f, "%.2f"))
                {
                    SaveSettings();
                }
                if (ImGui::SliderFloat("Field of View", &cameraConfig.fovDegrees, 30.0f, 90.0f, "%.0f deg"))
                {
                    SaveSettings();
                }

                ImGui::Spacing();
                ImGui::Separator();
                ImGui::Spacing();

                if (ImGui::Button("Reset View"))
                {
                    ResetCamera();
                }
                ImGui::SameLine();
                if (ImGui::Button("Restore Defaults"))
                {
                    SetPreset(CameraPreset::Fusion360);
                }
                ImGui::SameLine();
                if (ImGui::Button("Close"))
                {
                    showCameraSettings = false;
                }
            }
            ImGui::End();
        }

        ImVec2 viewOrigin = ImGui::GetCursorScreenPos();
        ImVec2 viewSize = ImGui::GetContentRegionAvail();

        if (viewSize.x < 50.0f || viewSize.y < 50.0f)
        {
            return;
        }

        ImGuiIO& io = ImGui::GetIO();

        // Invisible canvas to capture mouse interactions
        ImGui::InvisibleButton("ViewportCanvas", viewSize,
            ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight | ImGuiButtonFlags_MouseButtonMiddle);
        bool isHovered = ImGui::IsItemHovered();

        ImVec2 gizmoCenter(viewOrigin.x + 55.0f, viewOrigin.y + viewSize.y - 55.0f);
        bool isOverGizmo = (std::hypot(io.MousePos.x - gizmoCenter.x, io.MousePos.y - gizmoCenter.y) <= 44.0f);

        // Net anchor vertex picking: disarm if the target went away or the
        // user left the Nets tab; Esc / right-click in the viewport cancels.
        if (state.netVertexPick.active &&
            (state.activeInspectorTab != ConfiguratorState::ActiveInspectorTab::Nets ||
             !state.IsNetVertexPickValid()))
        {
            state.ClearNetVertexPick();
        }
        const bool netPickArmed = state.netVertexPick.active;
        if (netPickArmed && ImGui::IsKeyPressed(ImGuiKey_Escape, false))
            state.ClearNetVertexPick();
        if (netPickArmed && isHovered && !isOverGizmo &&
            ImGui::IsMouseClicked(ImGuiMouseButton_Right))
            state.ClearNetVertexPick();

        // 1. Camera Orbit / Pan / Zoom Interaction
        if ((isHovered && !isOverGizmo) || ImGui::IsItemActive())
        {
            // Keyboard Shortcuts
            if (isHovered)
            {
                if (ImGui::IsKeyPressed(ImGuiKey_O, false))
                {
                    cameraConfig.isOrthographic = true;
                    SaveSettings();
                }
                else if (ImGui::IsKeyPressed(ImGuiKey_P, false))
                {
                    cameraConfig.isOrthographic = false;
                    SaveSettings();
                }
                else if (ImGui::IsKeyPressed(ImGuiKey_1, false) || ImGui::IsKeyPressed(ImGuiKey_Keypad1, false))
                {
                    SetCanonicalView(io.KeyCtrl ? CanonicalView::Back : CanonicalView::Front, true);
                }
                else if (ImGui::IsKeyPressed(ImGuiKey_3, false) || ImGui::IsKeyPressed(ImGuiKey_Keypad3, false))
                {
                    SetCanonicalView(io.KeyCtrl ? CanonicalView::Left : CanonicalView::Right, true);
                }
                else if (ImGui::IsKeyPressed(ImGuiKey_7, false) || ImGui::IsKeyPressed(ImGuiKey_Keypad7, false))
                {
                    SetCanonicalView(io.KeyCtrl ? CanonicalView::Bottom : CanonicalView::Top, true);
                }
                else if (ImGui::IsKeyPressed(ImGuiKey_5, false) || ImGui::IsKeyPressed(ImGuiKey_Keypad5, false))
                {
                    ToggleOrthographic();
                }
            }

            // Zoom via scroll wheel
            if (io.MouseWheel != 0.0f)
            {
                // Inverted (Fusion 360 Inverted / Standard Games): Wheel up (positive) -> Zooms IN (distance decreases)
                float zoomSign = cameraConfig.invertScrollZoom ? -1.0f : 1.0f;
                cameraDistance = std::clamp(cameraDistance + io.MouseWheel * zoomSign * cameraConfig.zoomSensitivity, 0.2f, 25.0f);
                SaveSettings();
            }

            bool doOrbit = false;
            bool doPan = false;

            if (cameraConfig.preset == CameraPreset::Fusion360)
            {
                // Fusion 360: MMB Pan, Shift + MMB Orbit
                if (ImGui::IsMouseDragging(ImGuiMouseButton_Middle))
                {
                    if (io.KeyShift)
                    {
                        doOrbit = true;
                    }
                    else
                    {
                        doPan = true;
                    }
                }
            }
            else if (cameraConfig.preset == CameraPreset::Blender)
            {
                // Blender: MMB Orbit, Shift + MMB Pan
                if (ImGui::IsMouseDragging(ImGuiMouseButton_Middle))
                {
                    if (io.KeyShift)
                    {
                        doPan = true;
                    }
                    else
                    {
                        doOrbit = true;
                    }
                }
            }
            else if (cameraConfig.preset == CameraPreset::StandardCAD)
            {
                // Standard: LMB Orbit, RMB Pan
                if (ImGui::IsMouseDragging(ImGuiMouseButton_Left))
                {
                    doOrbit = true;
                }
                else if (ImGui::IsMouseDragging(ImGuiMouseButton_Right))
                {
                    doPan = true;
                }
            }

            // While picking a net vertex, left/right drags must not orbit or
            // pan: the left click belongs to the pick. Middle-button
            // navigation (Fusion/Blender presets) and scroll zoom still work.
            if (state.netVertexPick.active &&
                cameraConfig.preset == CameraPreset::StandardCAD)
            {
                doOrbit = false;
                doPan = false;
            }

            if (doOrbit)
            {
                float signX = cameraConfig.invertOrbitX ? 1.0f : -1.0f;
                float signY = cameraConfig.invertOrbitY ? -1.0f : 1.0f;
                cameraYaw += signX * io.MouseDelta.x * cameraConfig.orbitSensitivity;
                cameraPitch = std::clamp(cameraPitch + signY * io.MouseDelta.y * cameraConfig.orbitSensitivity, -89.99f, 89.99f);
                ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
            }
            else if (doPan)
            {
                float radYaw = glm::radians(cameraYaw);
                float radPitch = glm::radians(cameraPitch);
                glm::vec3 camPos = cameraTarget + glm::vec3(
                    cameraDistance * std::cos(radPitch) * std::sin(radYaw),
                    cameraDistance * std::sin(radPitch),
                    cameraDistance * std::cos(radPitch) * std::cos(radYaw)
                );
                glm::vec3 forward = glm::normalize(cameraTarget - camPos);
                glm::vec3 upRef = (std::abs(cameraPitch) >= 88.0f) ?
                    (cameraPitch >= 0.0f ? glm::vec3(0.0f, 0.0f, 1.0f) : glm::vec3(0.0f, 0.0f, -1.0f)) :
                    glm::vec3(0.0f, 1.0f, 0.0f);
                glm::vec3 right = glm::normalize(glm::cross(upRef, forward));
                glm::vec3 up = glm::normalize(glm::cross(forward, right));

                float panSpeed = cameraConfig.panSensitivity * cameraDistance;
                cameraTarget += (-io.MouseDelta.x * right + io.MouseDelta.y * up) * panSpeed;
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
            }

            if (ImGui::IsMouseReleased(ImGuiMouseButton_Left) ||
                ImGui::IsMouseReleased(ImGuiMouseButton_Middle) ||
                ImGui::IsMouseReleased(ImGuiMouseButton_Right))
            {
                SaveSettings();
            }
        }

        // 2. Compute Left-Handed View-Projection Matrix (+X Right, +Y Up, +Z Front)
        float radYaw = glm::radians(cameraYaw);
        float radPitch = glm::radians(cameraPitch);
        glm::vec3 camPos = cameraTarget + glm::vec3(
            cameraDistance * std::cos(radPitch) * std::sin(radYaw),
            cameraDistance * std::sin(radPitch),
            cameraDistance * std::cos(radPitch) * std::cos(radYaw)
        );

        glm::vec3 upVector(0.0f, 1.0f, 0.0f);
        if (cameraPitch >= 88.0f)
        {
            upVector = glm::vec3(0.0f, 0.0f, 1.0f);
        }
        else if (cameraPitch <= -88.0f)
        {
            upVector = glm::vec3(0.0f, 0.0f, -1.0f);
        }

        glm::mat4 view = glm::lookAtLH(camPos, cameraTarget, upVector);
        glm::mat4 proj;
        if (cameraConfig.isOrthographic)
        {
            float halfH = cameraDistance * std::tan(glm::radians(cameraConfig.fovDegrees) * 0.5f);
            float halfW = halfH * (viewSize.x / viewSize.y);
            proj = glm::orthoLH(-halfW, halfW, -halfH, halfH, 0.05f, 50.0f);
        }
        else
        {
            proj = glm::perspectiveLH(glm::radians(cameraConfig.fovDegrees), viewSize.x / viewSize.y, 0.05f, 50.0f);
        }
        glm::mat4 viewProj = proj * view;

        ImDrawList* drawList = ImGui::GetWindowDrawList();

        // 3. Render Viewport Background & Frame
        drawList->AddRectFilled(viewOrigin, ImVec2(viewOrigin.x + viewSize.x, viewOrigin.y + viewSize.y),
            IM_COL32(24, 25, 30, 255));
        drawList->AddRect(viewOrigin, ImVec2(viewOrigin.x + viewSize.x, viewOrigin.y + viewSize.y),
            IM_COL32(60, 62, 70, 255));

        // 4. Ground Grid (Y = 0.0 plane)
        constexpr float gridHalfSize = 1.2f;
        constexpr float gridStep = 0.20f;
        ImU32 gridColor = IM_COL32(45, 48, 56, 255);

        for (float z = -gridHalfSize; z <= gridHalfSize + 1e-4f; z += gridStep)
        {
            ImVec2 p0 = ProjectToScreen(glm::vec3(-gridHalfSize, 0.0f, z), viewProj, viewOrigin, viewSize);
            ImVec2 p1 = ProjectToScreen(glm::vec3( gridHalfSize, 0.0f, z), viewProj, viewOrigin, viewSize);
            if (p0.x > -5000.0f && p1.x > -5000.0f)
            {
                drawList->AddLine(p0, p1, gridColor);
            }
        }
        for (float x = -gridHalfSize; x <= gridHalfSize + 1e-4f; x += gridStep)
        {
            ImVec2 p0 = ProjectToScreen(glm::vec3(x, 0.0f, -gridHalfSize), viewProj, viewOrigin, viewSize);
            ImVec2 p1 = ProjectToScreen(glm::vec3(x, 0.0f,  gridHalfSize), viewProj, viewOrigin, viewSize);
            if (p0.x > -5000.0f && p1.x > -5000.0f)
            {
                drawList->AddLine(p0, p1, gridColor);
            }
        }

        // 5. Origin Coordinate Triad with Directional Arrowheads (+X Right, +Y Up, +Z Front)
        ImVec2 originPt = ProjectToScreen(glm::vec3(0.0f), viewProj, viewOrigin, viewSize);
        ImVec2 xAxisPt = ProjectToScreen(glm::vec3(0.25f, 0.0f, 0.0f), viewProj, viewOrigin, viewSize);
        ImVec2 yAxisPt = ProjectToScreen(glm::vec3(0.0f, 0.25f, 0.0f), viewProj, viewOrigin, viewSize);
        ImVec2 zAxisPt = ProjectToScreen(glm::vec3(0.0f, 0.0f, 0.25f), viewProj, viewOrigin, viewSize);

        auto drawAxisArrow = [&](const ImVec2& p0, const ImVec2& p1, ImU32 col, const char* label, const ImVec4& textCol)
        {
            if (p0.x <= -5000.0f || p1.x <= -5000.0f) return;
            drawList->AddLine(p0, p1, col, 2.5f);
            ImVec2 dir(p1.x - p0.x, p1.y - p0.y);
            float len = std::sqrt(dir.x * dir.x + dir.y * dir.y);
            if (len > 4.0f)
            {
                dir.x /= len; dir.y /= len;
                ImVec2 perp(-dir.y, dir.x);
                float aSize = 8.0f;
                ImVec2 left(p1.x - dir.x * aSize + perp.x * aSize * 0.5f, p1.y - dir.y * aSize + perp.y * aSize * 0.5f);
                ImVec2 right(p1.x - dir.x * aSize - perp.x * aSize * 0.5f, p1.y - dir.y * aSize - perp.y * aSize * 0.5f);
                drawList->AddTriangleFilled(p1, left, right, col);
                drawList->AddText(ImVec2(p1.x + dir.x * 6.0f + 2.0f, p1.y + dir.y * 6.0f - 7.0f), ImGui::ColorConvertFloat4ToU32(textCol), label);
            }
        };

        if (originPt.x > -5000.0f)
        {
            drawAxisArrow(originPt, xAxisPt, IM_COL32(235, 60, 60, 255), "+X (Right)", ImVec4(1.0f, 0.4f, 0.4f, 1.0f));
            drawAxisArrow(originPt, yAxisPt, IM_COL32(60, 235, 60, 255), "+Y (Up)", ImVec4(0.4f, 1.0f, 0.4f, 1.0f));
            drawAxisArrow(originPt, zAxisPt, IM_COL32(70, 140, 255, 255), "+Z (Front)", ImVec4(0.45f, 0.70f, 1.0f, 1.0f));
        }

        // 6. Compute Link World Poses via Kinematic Joint Tree in NWU
        glm::dvec3 bumperMountPosRobot(0.0);
        glm::dquat bumperMountRotRobot(1.0, 0.0, 0.0, 0.0);

        struct LinkPoseNWU
        {
            glm::dvec3 pos{ 0.0 };
            glm::dquat rot{ 1.0, 0.0, 0.0, 0.0 };
        };
        std::unordered_map<std::string, LinkPoseNWU> linkPosesNWU;

        if (state.isCadLoaded)
        {
            std::string rootLinkName = "base_link";
            for (const auto& link : state.manifest.links)
            {
                if (link.isRoot)
                {
                    rootLinkName = link.name;
                    break;
                }
            }
            linkPosesNWU[rootLinkName] = { glm::dvec3(0.0), glm::dquat(1.0, 0.0, 0.0, 0.0) };

            bool expanded = true;
            while (expanded)
            {
                expanded = false;
                for (const auto& joint : state.manifest.joints)
                {
                    auto pIt = linkPosesNWU.find(joint.parentLink);
                    if (pIt != linkPosesNWU.end() && linkPosesNWU.find(joint.childLink) == linkPosesNWU.end())
                    {
                        glm::dvec3 childPos = pIt->second.pos + (pIt->second.rot * joint.originM);
                        glm::dquat childRot = pIt->second.rot;
                        linkPosesNWU[joint.childLink] = { childPos, childRot };
                        expanded = true;
                    }
                }
            }

            // Flywheel visual links attachment from sidecar if defined
            for (const auto& mech : state.sidecar.mechanisms)
            {
                if ((mech.role == "flywheel" || mech.role == "intake") && !mech.visualLink.empty() && !mech.parentLink.empty())
                {
                    auto pIt = linkPosesNWU.find(mech.parentLink);
                    if (pIt != linkPosesNWU.end() && linkPosesNWU.find(mech.visualLink) == linkPosesNWU.end())
                    {
                        glm::dvec3 jointOrigin(0.0);
                        if (!mech.targetJoint.empty())
                        {
                            const auto* j = state.manifest.FindJoint(mech.targetJoint);
                            if (j) jointOrigin = j->originM;
                        }
                        linkPosesNWU[mech.visualLink] = {
                            pIt->second.pos + (pIt->second.rot * (jointOrigin + mech.mountOffsetM)),
                            pIt->second.rot
                        };
                    }
                }
            }

            for (const auto& link : state.manifest.links)
            {
                if (linkPosesNWU.find(link.name) == linkPosesNWU.end())
                {
                    linkPosesNWU[link.name] = { glm::dvec3(0.0), glm::dquat(1.0, 0.0, 0.0, 0.0) };
                }
            }

            // Check for viewport mouse click picking on colliders
            // (suppressed while net vertex picking is armed: that click
            // places the anchor instead of selecting a collider)
            if (!state.netVertexPick.active && isHovered && !isOverGizmo &&
                ImGui::IsMouseReleased(ImGuiMouseButton_Left))
            {
                ImVec2 dragDelta = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);
                if (std::hypot(dragDelta.x, dragDelta.y) < 4.0f)
                {
                    float ndcX = ((io.MousePos.x - viewOrigin.x) / viewSize.x) * 2.0f - 1.0f;
                    float ndcY = 1.0f - ((io.MousePos.y - viewOrigin.y) / viewSize.y) * 2.0f;

                    glm::mat4 invVP = glm::inverse(viewProj);
                    glm::vec4 pNear = invVP * glm::vec4(ndcX, ndcY, 0.0f, 1.0f);
                    glm::vec4 pFar = invVP * glm::vec4(ndcX, ndcY, 1.0f, 1.0f);
                    if (std::abs(pNear.w) > 1e-6f && std::abs(pFar.w) > 1e-6f)
                    {
                        glm::vec3 rayOrig = glm::vec3(pNear / pNear.w);
                        glm::vec3 rayDir = glm::normalize(glm::vec3(pFar / pFar.w) - rayOrig);

                        float closestHitT = 1e30f;
                        std::string hitLink;
                        std::string hitCollider;

                        auto testRayAABB = [](const glm::vec3& rOrig, const glm::vec3& rDir, const glm::vec3& halfExt, float& tHit) -> bool
                        {
                            float tMin = 0.0f;
                            float tMax = 1e30f;
                            for (int ax = 0; ax < 3; ++ax)
                            {
                                float minB = -halfExt[ax];
                                float maxB =  halfExt[ax];
                                if (std::abs(rDir[ax]) < 1e-8f)
                                {
                                    if (rOrig[ax] < minB || rOrig[ax] > maxB) return false;
                                }
                                else
                                {
                                    float invD = 1.0f / rDir[ax];
                                    float t1 = (minB - rOrig[ax]) * invD;
                                    float t2 = (maxB - rOrig[ax]) * invD;
                                    if (t1 > t2) std::swap(t1, t2);
                                    tMin = std::max(tMin, t1);
                                    tMax = std::min(tMax, t2);
                                    if (tMin > tMax) return false;
                                }
                            }
                            tHit = tMin;
                            return true;
                        };

                        // 1. Test CAD colliders (skipped for links whose
                        // collision mode drops manifest colliders)
                        for (const auto& l : state.manifest.links)
                        {
                            bool skipCadColliders = false;
                            for (const auto& co : state.sidecar.collisionOverrides)
                            {
                                if (co.link == l.name &&
                                    !Robot::Schema::CollisionModeUsesManifestColliders(co.mode))
                                {
                                    skipCadColliders = true;
                                    break;
                                }
                            }
                            if (skipCadColliders) continue;
                            auto pIt = linkPosesNWU.find(l.name);
                            if (pIt == linkPosesNWU.end()) continue;
                            const auto& lp = pIt->second;

                            for (const auto& rawCol : l.colliders)
                            {
                                if (state.sidecar.manifestOverrides.IsColliderRemoved(l.name, rawCol.name))
                                {
                                    continue;
                                }

                                const auto* modCol = state.sidecar.manifestOverrides.FindModifiedCollider(l.name, rawCol.name);
                                const auto& col = modCol ? *modCol : rawCol;

                                glm::dvec3 colCenterNWU = lp.pos + (lp.rot * col.originM);
                                glm::dquat colRotNWU = lp.rot * col.rotationQuat;
                                glm::vec3 worldColCenter = RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(colCenterNWU));
                                glm::quat worldColRot = RobotSchemaLoader::ConvertNWUQuatToRobotFrame(glm::quat(colRotNWU));

                                glm::vec3 localRayOrig = glm::inverse(worldColRot) * (rayOrig - worldColCenter);
                                glm::vec3 localRayDir = glm::inverse(worldColRot) * rayDir;

                                glm::vec3 halfExt(0.05f);
                                if (col.type == "cylinder" || col.type == "capsule")
                                {
                                    float r = static_cast<float>(col.dimensionsM.x);
                                    float h = static_cast<float>(col.dimensionsM.y * 0.5);
                                    halfExt = glm::vec3(r, h, r);
                                }
                                else if (col.type == "sphere")
                                {
                                    float r = static_cast<float>(col.dimensionsM.x);
                                    halfExt = glm::vec3(r);
                                }
                                else if (col.type == "arc_ramp")
                                {
                                    float r = static_cast<float>(col.radiusM + col.thicknessM);
                                    float w = static_cast<float>(col.widthM * 0.5);
                                    halfExt = glm::vec3(r, r, w);
                                }
                                else
                                {
                                    halfExt = glm::abs(RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.dimensionsM))) * 0.5f;
                                }
                                halfExt = glm::max(halfExt, glm::vec3(0.02f));

                                float tHit = 0.0f;
                                if (testRayAABB(localRayOrig, localRayDir, halfExt, tHit))
                                {
                                    if (tHit < closestHitT)
                                    {
                                        closestHitT = tHit;
                                        hitLink = l.name;
                                        hitCollider = col.name;
                                    }
                                }
                            }
                        }

                        // 2. Test Custom colliders
                        for (const auto& co : state.sidecar.collisionOverrides)
                        {
                            if (co.mode == "none") continue;
                            auto pIt = linkPosesNWU.find(co.link);
                            if (pIt == linkPosesNWU.end()) continue;
                            const auto& lp = pIt->second;

                            for (const auto& col : co.extra)
                            {
                                glm::dvec3 colCenterNWU = lp.pos + (lp.rot * col.originM);
                                glm::dquat colRotNWU = lp.rot * col.rotationQuat;
                                glm::vec3 worldColCenter = RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(colCenterNWU));
                                glm::quat worldColRot = RobotSchemaLoader::ConvertNWUQuatToRobotFrame(glm::quat(colRotNWU));

                                glm::vec3 localRayOrig = glm::inverse(worldColRot) * (rayOrig - worldColCenter);
                                glm::vec3 localRayDir = glm::inverse(worldColRot) * rayDir;

                                glm::vec3 halfExt(0.05f);
                                if (col.type == "cylinder" || col.type == "capsule")
                                {
                                    float r = static_cast<float>(col.dimensionsM.x);
                                    float h = static_cast<float>(col.dimensionsM.y * 0.5);
                                    halfExt = glm::vec3(r, h, r);
                                }
                                else if (col.type == "sphere")
                                {
                                    float r = static_cast<float>(col.dimensionsM.x);
                                    halfExt = glm::vec3(r);
                                }
                                else if (col.type == "arc_ramp")
                                {
                                    float r = static_cast<float>(col.radiusM + col.thicknessM);
                                    float w = static_cast<float>(col.widthM * 0.5);
                                    halfExt = glm::vec3(r, r, w);
                                }
                                else
                                {
                                    halfExt = glm::abs(RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.dimensionsM))) * 0.5f;
                                }
                                halfExt = glm::max(halfExt, glm::vec3(0.02f));

                                float tHit = 0.0f;
                                if (testRayAABB(localRayOrig, localRayDir, halfExt, tHit))
                                {
                                    if (tHit < closestHitT)
                                    {
                                        closestHitT = tHit;
                                        hitLink = co.link;
                                        hitCollider = col.name;
                                    }
                                }
                            }
                        }

                        if (!hitCollider.empty())
                        {
                            state.selectedLink = hitLink;
                            state.selectedCollider = hitCollider;
                            state.selectedJoint.clear();
                            state.activeInspectorTab = ConfiguratorState::ActiveInspectorTab::CADSelection;
                        }
                    }
                }
            }

            bool isCadTabActive = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::CADSelection);

            // Render CAD Link Colliders (+X=Right, +Y=Up, +Z=Front)
            for (const auto& link : state.manifest.links)
            {
                // custom_proxy/manual/none links show only their extra
                // colliders, matching runtime effective-collider selection.
                bool skipCadColliders = false;
                for (const auto& co : state.sidecar.collisionOverrides)
                {
                    if (co.link == link.name &&
                        !Robot::Schema::CollisionModeUsesManifestColliders(co.mode))
                    {
                        skipCadColliders = true;
                        break;
                    }
                }
                if (skipCadColliders) continue;

                bool isLinkSelected = isCadTabActive && (state.selectedLink == link.name);
                bool isLinkHovered = (state.hoveredLink == link.name);
                const auto& lPose = linkPosesNWU[link.name];

                for (const auto& rawCol : link.colliders)
                {
                    if (state.sidecar.manifestOverrides.IsColliderRemoved(link.name, rawCol.name))
                    {
                        continue;
                    }

                    const auto* modCol = state.sidecar.manifestOverrides.FindModifiedCollider(link.name, rawCol.name);
                    const auto& col = modCol ? *modCol : rawCol;

                    bool isColSelected = isCadTabActive && (!state.selectedCollider.empty() && col.name == state.selectedCollider);
                    bool isColHovered = isCadTabActive && (!state.hoveredCollider.empty() && (col.name == state.hoveredCollider || rawCol.name == state.hoveredCollider));

                    ImU32 colColor;
                    float thickness = 1.5f;

                    if (isColSelected)
                    {
                        colColor = IM_COL32(0, 190, 255, 255); // Electric Blue for selected collider
                        thickness = 3.0f;
                    }
                    else if (isColHovered)
                    {
                        colColor = IM_COL32(255, 235, 40, 255); // Electric Yellow for hovered collider
                        thickness = 2.8f;
                    }
                    else
                    {
                        if (isCadTabActive)
                        {
                            colColor = IM_COL32(110, 115, 128, 90); // Muted neutral slate (NOT blue!)
                            thickness = 1.0f;
                        }
                        else
                        {
                            colColor = IM_COL32(75, 80, 90, 45); // Faint neutral ghost wireframe when on other tabs
                            thickness = 0.9f;
                        }
                    }

                    glm::dvec3 colCenterNWU = lPose.pos + (lPose.rot * col.originM);
                    glm::dquat colRotNWU = lPose.rot * col.rotationQuat;

                    glm::vec3 worldColCenter = RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(colCenterNWU));
                    glm::quat worldColRot = RobotSchemaLoader::ConvertNWUQuatToRobotFrame(glm::quat(colRotNWU));

                    bool isQuatIdentity = (std::abs(col.rotationQuat.w - 1.0) < 1e-4 &&
                                           std::abs(col.rotationQuat.x) < 1e-4 &&
                                           std::abs(col.rotationQuat.y) < 1e-4 &&
                                           std::abs(col.rotationQuat.z) < 1e-4);
                    glm::vec3 localAxisRob = (isQuatIdentity && glm::length(col.axis) > 1e-5) ?
                        RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.axis)) :
                        glm::vec3(1.0f, 0.0f, 0.0f);

                    // Outer halo glow pass if this collider is selected or hovered
                    if (isColSelected || isColHovered)
                    {
                        ImU32 glowColor = isColSelected ? IM_COL32(0, 170, 255, 95) : IM_COL32(255, 220, 0, 95);
                        float glowThick = 5.5f;
                        if (col.type == "arc_ramp" && (col.radiusM > 0.0 || col.dimensionsM.x > 0.0))
                        {
                            float r = static_cast<float>(col.radiusM > 0.0 ? col.radiusM : col.dimensionsM.x);
                            float sw = static_cast<float>(col.sweepAngleDeg);
                            float st = static_cast<float>(col.startAngleDeg);
                            float w = static_cast<float>(col.widthM > 0.0 ? col.widthM : col.dimensionsM.y);
                            float t = static_cast<float>(col.thicknessM > 0.0 ? col.thicknessM : 0.00635);
                            DrawWireframeArcRamp(drawList, worldColCenter, r, sw, st, w, t, localAxisRob, worldColRot, viewProj, viewOrigin, viewSize, glowColor, glowThick);
                        }
                        else if (col.type == "cylinder" || col.type == "capsule")
                        {
                            float radius = static_cast<float>(col.dimensionsM.x);
                            float halfHeight = static_cast<float>(col.dimensionsM.y * 0.5);
                            DrawWireframeCylinder(drawList, worldColCenter, radius, halfHeight, localAxisRob, worldColRot, viewProj, viewOrigin, viewSize, glowColor, 16, glowThick);
                        }
                        else if (col.type == "sphere")
                        {
                            float radius = static_cast<float>(col.dimensionsM.x);
                            DrawWireframeSphere(drawList, worldColCenter, radius, viewProj, viewOrigin, viewSize, glowColor, 16, glowThick);
                        }
                        else
                        {
                            glm::vec3 dims = glm::abs(RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.dimensionsM)));
                            glm::vec3 halfExtents = glm::max(dims * 0.5f, glm::vec3(0.005f));
                            DrawWireframeBox(drawList, worldColCenter, halfExtents, worldColRot, viewProj, viewOrigin, viewSize, glowColor, glowThick);
                        }
                    }

                    // Main crisp wireframe pass
                    if (col.type == "arc_ramp" && (col.radiusM > 0.0 || col.dimensionsM.x > 0.0))
                    {
                        float r = static_cast<float>(col.radiusM > 0.0 ? col.radiusM : col.dimensionsM.x);
                        float sw = static_cast<float>(col.sweepAngleDeg);
                        float st = static_cast<float>(col.startAngleDeg);
                        float w = static_cast<float>(col.widthM > 0.0 ? col.widthM : col.dimensionsM.y);
                        float t = static_cast<float>(col.thicknessM > 0.0 ? col.thicknessM : 0.00635);
                        DrawWireframeArcRamp(drawList, worldColCenter, r, sw, st, w, t, localAxisRob, worldColRot, viewProj, viewOrigin, viewSize, colColor, thickness);
                    }
                    else if (col.type == "cylinder" || col.type == "capsule")
                    {
                        float radius = static_cast<float>(col.dimensionsM.x);
                        float halfHeight = static_cast<float>(col.dimensionsM.y * 0.5);
                        DrawWireframeCylinder(drawList, worldColCenter, radius, halfHeight, localAxisRob, worldColRot, viewProj, viewOrigin, viewSize, colColor, 16, thickness);
                    }
                    else if (col.type == "sphere")
                    {
                        float radius = static_cast<float>(col.dimensionsM.x);
                        DrawWireframeSphere(drawList, worldColCenter, radius, viewProj, viewOrigin, viewSize, colColor, 16, thickness);
                    }
                    else
                    {
                        glm::vec3 dims = glm::abs(RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.dimensionsM)));
                        glm::vec3 halfExtents = glm::max(dims * 0.5f, glm::vec3(0.005f));
                        DrawWireframeBox(drawList, worldColCenter, halfExtents, worldColRot, viewProj, viewOrigin, viewSize, colColor, thickness);
                    }
                }
            }

            // Render Sidecar Custom Extra Colliders (collisionOverrides)
            for (const auto& co : state.sidecar.collisionOverrides)
            {
                if (co.mode == "none") continue;
                auto poseIt = linkPosesNWU.find(co.link);
                if (poseIt == linkPosesNWU.end()) continue;
                const auto& lPose = poseIt->second;
                bool isLinkSelected = isCadTabActive && (state.selectedLink == co.link);
                bool isLinkHovered = (state.hoveredLink == co.link);

                for (const auto& col : co.extra)
                {
                    bool isColSelected = isCadTabActive && (!state.selectedCollider.empty() && col.name == state.selectedCollider);
                    bool isColHovered = isCadTabActive && (!state.hoveredCollider.empty() && col.name == state.hoveredCollider);

                    ImU32 colColor;
                    float thickness = 1.5f;

                    if (isColSelected)
                    {
                        colColor = IM_COL32(0, 190, 255, 255); // Electric Blue strictly for Selected
                        thickness = 3.0f;
                    }
                    else if (isColHovered)
                    {
                        colColor = IM_COL32(255, 235, 40, 255); // Electric Yellow for Hover / Arrow Navigation
                        thickness = 2.8f;
                    }
                    else
                    {
                        if (isCadTabActive)
                        {
                            colColor = IM_COL32(90, 120, 105, 90); // Muted neutral sage/gray
                            thickness = 1.0f;
                        }
                        else
                        {
                            colColor = IM_COL32(75, 80, 90, 45); // Faint neutral ghost wireframe when on other tabs
                            thickness = 0.9f;
                        }
                    }

                    glm::dvec3 colCenterNWU = lPose.pos + (lPose.rot * col.originM);
                    glm::dquat colRotNWU = lPose.rot * col.rotationQuat;

                    glm::vec3 worldColCenter = RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(colCenterNWU));
                    glm::quat worldColRot = RobotSchemaLoader::ConvertNWUQuatToRobotFrame(glm::quat(colRotNWU));

                    bool isQuatIdentity = (std::abs(col.rotationQuat.w - 1.0) < 1e-4 &&
                                           std::abs(col.rotationQuat.x) < 1e-4 &&
                                           std::abs(col.rotationQuat.y) < 1e-4 &&
                                           std::abs(col.rotationQuat.z) < 1e-4);
                    glm::vec3 localAxisRob = (isQuatIdentity && glm::length(col.axis) > 1e-5) ?
                        RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.axis)) :
                        glm::vec3(1.0f, 0.0f, 0.0f);

                    // Outer halo glow pass if selected or hovered
                    if (isColSelected || isColHovered)
                    {
                        ImU32 glowColor = isColSelected ? IM_COL32(0, 170, 255, 95) : IM_COL32(255, 220, 0, 95);
                        float glowThick = 5.5f;
                        if (col.type == "arc_ramp" && (col.radiusM > 0.0 || col.dimensionsM.x > 0.0))
                        {
                            float r = static_cast<float>(col.radiusM > 0.0 ? col.radiusM : col.dimensionsM.x);
                            float sw = static_cast<float>(col.sweepAngleDeg);
                            float st = static_cast<float>(col.startAngleDeg);
                            float w = static_cast<float>(col.widthM > 0.0 ? col.widthM : col.dimensionsM.y);
                            float t = static_cast<float>(col.thicknessM > 0.0 ? col.thicknessM : 0.00635);
                            DrawWireframeArcRamp(drawList, worldColCenter, r, sw, st, w, t, localAxisRob, worldColRot, viewProj, viewOrigin, viewSize, glowColor, glowThick);
                        }
                        else if (col.type == "cylinder" || col.type == "capsule")
                        {
                            float radius = static_cast<float>(col.dimensionsM.x);
                            float halfHeight = static_cast<float>(col.dimensionsM.y * 0.5);
                            DrawWireframeCylinder(drawList, worldColCenter, radius, halfHeight, localAxisRob, worldColRot, viewProj, viewOrigin, viewSize, glowColor, 16, glowThick);
                        }
                        else if (col.type == "sphere")
                        {
                            float radius = static_cast<float>(col.dimensionsM.x);
                            DrawWireframeSphere(drawList, worldColCenter, radius, viewProj, viewOrigin, viewSize, glowColor, 16, glowThick);
                        }
                        else
                        {
                            glm::vec3 dims = glm::abs(RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.dimensionsM)));
                            glm::vec3 halfExtents = glm::max(dims * 0.5f, glm::vec3(0.005f));
                            DrawWireframeBox(drawList, worldColCenter, halfExtents, worldColRot, viewProj, viewOrigin, viewSize, glowColor, glowThick);
                        }
                    }

                    // Main crisp wireframe pass
                    if (col.type == "arc_ramp" && (col.radiusM > 0.0 || col.dimensionsM.x > 0.0))
                    {
                        float r = static_cast<float>(col.radiusM > 0.0 ? col.radiusM : col.dimensionsM.x);
                        float sw = static_cast<float>(col.sweepAngleDeg);
                        float st = static_cast<float>(col.startAngleDeg);
                        float w = static_cast<float>(col.widthM > 0.0 ? col.widthM : col.dimensionsM.y);
                        float t = static_cast<float>(col.thicknessM > 0.0 ? col.thicknessM : 0.00635);
                        DrawWireframeArcRamp(drawList, worldColCenter, r, sw, st, w, t, localAxisRob, worldColRot, viewProj, viewOrigin, viewSize, colColor, thickness);
                    }
                    else if (col.type == "cylinder" || col.type == "capsule")
                    {
                        float radius = static_cast<float>(col.dimensionsM.x);
                        float halfHeight = static_cast<float>(col.dimensionsM.y * 0.5);
                        DrawWireframeCylinder(drawList, worldColCenter, radius, halfHeight, localAxisRob, worldColRot, viewProj, viewOrigin, viewSize, colColor, 16, thickness);
                    }
                    else if (col.type == "sphere")
                    {
                        float radius = static_cast<float>(col.dimensionsM.x);
                        DrawWireframeSphere(drawList, worldColCenter, radius, viewProj, viewOrigin, viewSize, colColor, 16, thickness);
                    }
                    else
                    {
                        glm::vec3 dims = glm::abs(RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.dimensionsM)));
                        glm::vec3 halfExtents = glm::max(dims * 0.5f, glm::vec3(0.005f));
                        DrawWireframeBox(drawList, worldColCenter, halfExtents, worldColRot, viewProj, viewOrigin, viewSize, colColor, thickness);
                    }
                }
            }

            // Resolve bumper mount link pose if CAD loaded
            if (state.sidecar.bumpers.enabled)
            {
                const auto& b = state.sidecar.bumpers;
                std::string bTarget = b.targetLink.empty() ?
                    (!state.manifest.links.empty() ? state.manifest.links[0].name : "") :
                    b.targetLink;

                auto targetIt = linkPosesNWU.find(bTarget);
                if (targetIt != linkPosesNWU.end())
                {
                    bumperMountPosRobot = RobotSchemaLoader::ConvertNWUToRobotFrame(targetIt->second.pos);
                    bumperMountRotRobot = RobotSchemaLoader::ConvertNWUQuatToRobotFrame(targetIt->second.rot);
                }
                else if (!linkPosesNWU.empty())
                {
                    auto rIt = linkPosesNWU.find(rootLinkName);
                    if (rIt != linkPosesNWU.end())
                    {
                        bumperMountPosRobot = RobotSchemaLoader::ConvertNWUToRobotFrame(rIt->second.pos);
                        bumperMountRotRobot = RobotSchemaLoader::ConvertNWUQuatToRobotFrame(rIt->second.rot);
                    }
                }
            }

            // 7. Render Kinematic Joints & Motion Arcs (+X=Right, +Y=Up, +Z=Front)
            for (const auto& joint : state.manifest.joints)
            {
                bool isJointSelected = isCadTabActive && (state.selectedJoint == joint.name);
                bool isHovered = (!state.hoveredJoint.empty() && state.hoveredJoint == joint.name);
                auto pIt = linkPosesNWU.find(joint.parentLink);
                glm::dvec3 pPos = (pIt != linkPosesNWU.end()) ? pIt->second.pos : glm::dvec3(0.0);
                glm::dquat pRot = (pIt != linkPosesNWU.end()) ? pIt->second.rot : glm::dquat(1.0, 0.0, 0.0, 0.0);

                glm::dvec3 worldJointAnchorNWU = pPos + (pRot * joint.originM);
                glm::dvec3 worldJointAxisNWU = pRot * joint.axis;

                glm::vec3 worldAnchor = RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(worldJointAnchorNWU));
                glm::vec3 worldAxis = RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(worldJointAxisNWU));

                bool isRev = (joint.type == "revolute" || joint.type == "continuous");
                DrawJointAxis(drawList, worldAnchor, worldAxis,
                    static_cast<float>(joint.limits.lower),
                    static_cast<float>(joint.limits.upper),
                    joint.limits.hasLimits,
                    isRev,
                    viewProj, viewOrigin, viewSize, isJointSelected, isHovered);
            }

            // 7a. Render Nets / flexible covers at CAD rest pose: station
            // cross-edges plus the sagging strip edges between them, using
            // the same NetGeometry math as the runtime colliders.
            {
                const bool netsTabActive =
                    state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Nets;
                const glm::dvec3 downRobot(0.0, -1.0, 0.0); // robot frame +Y up
                for (const auto& net : state.sidecar.nets)
                {
                    if (!net.enabled || net.stations.size() < 2) continue;
                    const bool highlighted = netsTabActive &&
                        (state.selectedNet == net.name || state.hoveredNet == net.name);
                    const ImU32 stripColor = highlighted
                        ? IM_COL32(255, 170, 60, 255)
                        : IM_COL32(240, 140, 40, 200);
                    const ImU32 stationColor = highlighted
                        ? IM_COL32(255, 235, 40, 255)
                        : IM_COL32(255, 190, 90, 220);
                    const float stripThick = highlighted ? 2.6f : 1.8f;

                    auto anchorRobot = [&](const Robot::Schema::NetAnchorConfig& anchor) {
                        auto pIt = linkPosesNWU.find(anchor.link);
                        glm::dvec3 worldNWU = (pIt != linkPosesNWU.end())
                            ? pIt->second.pos + (pIt->second.rot * anchor.pointM)
                            : anchor.pointM;
                        return RobotSchemaLoader::ConvertNWUToRobotFrame(worldNWU);
                    };
                    auto drawSeg = [&](const glm::dvec3& a, const glm::dvec3& b,
                                       ImU32 color, float thick) {
                        ImVec2 pa = ProjectToScreen(glm::vec3(a), viewProj, viewOrigin, viewSize);
                        ImVec2 pb = ProjectToScreen(glm::vec3(b), viewProj, viewOrigin, viewSize);
                        if (pa.x > -5000.0f && pb.x > -5000.0f)
                            drawList->AddLine(pa, pb, color, thick);
                    };

                    std::vector<Robot::Schema::NetGeometry::StationEdge> edges;
                    for (const auto& station : net.stations)
                        edges.push_back({ anchorRobot(station.left),
                                          anchorRobot(station.right) });

                    for (size_t s = 0; s < edges.size(); ++s)
                    {
                        drawSeg(edges[s].left, edges[s].right, stationColor, stripThick);
                        for (const glm::dvec3& pt : { edges[s].left, edges[s].right })
                        {
                            ImVec2 scr = ProjectToScreen(glm::vec3(pt), viewProj, viewOrigin, viewSize);
                            if (scr.x > -5000.0f)
                                drawList->AddCircleFilled(scr, highlighted ? 4.5f : 3.5f, stationColor);
                        }
                        if (netsTabActive && !net.stations[s].name.empty())
                        {
                            glm::dvec3 mid = (edges[s].left + edges[s].right) * 0.5;
                            ImVec2 scr = ProjectToScreen(glm::vec3(mid), viewProj, viewOrigin, viewSize);
                            if (scr.x > -5000.0f)
                                drawList->AddText(ImVec2(scr.x + 6.0f, scr.y - 6.0f),
                                                  stationColor, net.stations[s].name.c_str());
                        }
                    }
                    const int samples = std::max(1, net.segmentsPerSpan);
                    for (size_t span = 0; span + 1 < edges.size(); ++span)
                    {
                        for (int i = 0; i < samples; ++i)
                        {
                            const double t0 = static_cast<double>(i) / samples;
                            const double t1 = static_cast<double>(i + 1) / samples;
                            const auto e0 = Robot::Schema::NetGeometry::EdgeAt(
                                edges[span], edges[span + 1], t0, net.sagM, downRobot);
                            const auto e1 = Robot::Schema::NetGeometry::EdgeAt(
                                edges[span], edges[span + 1], t1, net.sagM, downRobot);
                            drawSeg(e0.left, e1.left, stripColor, stripThick);
                            drawSeg(e0.right, e1.right, stripColor, stripThick);
                            drawSeg(e0.left, e0.right, stripColor, 1.0f);
                        }
                    }
                }
            }
            // 7a2. Net anchor vertex picking: while armed from the Nets tab,
            // highlight every vertex of every drawn collider and let a click
            // snapshot one into the armed anchor's existing link frame.
            if (state.netVertexPick.active && state.IsNetVertexPickValid())
            {
                struct PickVertex
                {
                    glm::vec3 robot;   // viewport frame, for projection
                    glm::dvec3 nwu;    // world NWU, for placement
                    std::string collider;
                    std::string link;
                };
                std::vector<PickVertex> pickVertices;

                auto addVertexRobot = [&](const glm::vec3& robotPt,
                                          const std::string& colliderName,
                                          const std::string& linkName) {
                    pickVertices.push_back({
                        robotPt,
                        RobotSchemaLoader::ConvertRobotFrameToNWU(glm::dvec3(robotPt)),
                        colliderName, linkName });
                };

                // Vertices of one collider, generated with the same center /
                // orientation / axis math as the wireframe drawing above so
                // the dots sit exactly on the drawn geometry.
                auto enumerateCollider = [&](const Robot::Schema::ColliderDefinition& col,
                                             const std::string& linkName,
                                             const LinkPoseNWU& lPose) {
                    const glm::dvec3 colCenterNWU = lPose.pos + (lPose.rot * col.originM);
                    const glm::dquat colRotNWU = lPose.rot * col.rotationQuat;
                    const glm::vec3 centerRob =
                        RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(colCenterNWU));
                    const glm::quat rotRob =
                        RobotSchemaLoader::ConvertNWUQuatToRobotFrame(glm::quat(colRotNWU));
                    const bool isQuatIdentity = (std::abs(col.rotationQuat.w - 1.0) < 1e-4 &&
                                                 std::abs(col.rotationQuat.x) < 1e-4 &&
                                                 std::abs(col.rotationQuat.y) < 1e-4 &&
                                                 std::abs(col.rotationQuat.z) < 1e-4);
                    const glm::vec3 axisRob = (isQuatIdentity && glm::length(col.axis) > 1e-5) ?
                        RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.axis)) :
                        glm::vec3(1.0f, 0.0f, 0.0f);

                    if ((col.type == "convex_hull" || col.type == "mesh") &&
                        !col.pointsM.empty())
                    {
                        for (const auto& p : col.pointsM)
                        {
                            const glm::dvec3 worldNWU = colCenterNWU + (colRotNWU * p);
                            pickVertices.push_back({
                                RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(worldNWU)),
                                worldNWU, col.name, linkName });
                        }
                    }
                    else if (col.type == "arc_ramp" &&
                             (col.radiusM > 0.0 || col.dimensionsM.x > 0.0))
                    {
                        // Same construction as DrawWireframeArcRamp.
                        const float rInner = static_cast<float>(
                            col.radiusM > 0.0 ? col.radiusM : col.dimensionsM.x);
                        const float thickness = static_cast<float>(
                            col.thicknessM > 0.0 ? col.thicknessM : 0.00635);
                        const float rOuter = rInner + thickness;
                        const float halfW = static_cast<float>(
                            (col.widthM > 0.0 ? col.widthM : col.dimensionsM.y) * 0.5);
                        const glm::vec3 axis = glm::length(axisRob) > 1e-5f ?
                            glm::normalize(axisRob) : glm::vec3(1.0f, 0.0f, 0.0f);
                        const glm::vec3 ref = (std::abs(axis.x) < 0.9f) ?
                            glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
                        const glm::vec3 u = glm::normalize(ref - glm::dot(ref, axis) * axis);
                        const glm::vec3 v = glm::cross(axis, u);
                        constexpr int kSteps = 12;
                        for (int i = 0; i <= kSteps; ++i)
                        {
                            const float theta = glm::radians(
                                static_cast<float>(col.startAngleDeg) +
                                static_cast<float>(col.sweepAngleDeg) *
                                    static_cast<float>(i) / kSteps);
                            const glm::vec3 rDir = std::cos(theta) * u + std::sin(theta) * v;
                            for (float r : { rInner, rOuter })
                                for (float wSign : { -1.0f, 1.0f })
                                    addVertexRobot(
                                        centerRob + rotRob * (r * rDir + (wSign * halfW) * axis),
                                        col.name, linkName);
                        }
                    }
                    else if (col.type == "cylinder" || col.type == "capsule")
                    {
                        // Same construction as DrawWireframeCylinder: rim
                        // points on both end rings plus the end centers.
                        const float radius = static_cast<float>(col.dimensionsM.x);
                        const float halfHeight = static_cast<float>(col.dimensionsM.y * 0.5);
                        const glm::vec3 axis = glm::length(axisRob) > 1e-5f ?
                            glm::normalize(axisRob) : glm::vec3(1.0f, 0.0f, 0.0f);
                        const glm::vec3 ref = (std::abs(axis.y) < 0.9f) ?
                            glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
                        const glm::vec3 u = glm::normalize(glm::cross(axis, ref));
                        const glm::vec3 v = glm::cross(axis, u);
                        constexpr int kRing = 12;
                        for (float endSign : { -1.0f, 1.0f })
                        {
                            addVertexRobot(centerRob + rotRob * (axis * (endSign * halfHeight)),
                                           col.name, linkName);
                            for (int i = 0; i < kRing; ++i)
                            {
                                const float theta = 2.0f * 3.14159265358979323846f *
                                    static_cast<float>(i) / kRing;
                                const glm::vec3 radial =
                                    radius * (std::cos(theta) * u + std::sin(theta) * v);
                                addVertexRobot(
                                    centerRob + rotRob * (axis * (endSign * halfHeight) + radial),
                                    col.name, linkName);
                            }
                        }
                    }
                    else if (col.type == "sphere")
                    {
                        const float r = static_cast<float>(col.dimensionsM.x);
                        addVertexRobot(centerRob, col.name, linkName);
                        for (const glm::vec3& dir : { glm::vec3(1, 0, 0), glm::vec3(-1, 0, 0),
                                                      glm::vec3(0, 1, 0), glm::vec3(0, -1, 0),
                                                      glm::vec3(0, 0, 1), glm::vec3(0, 0, -1) })
                            addVertexRobot(centerRob + rotRob * (dir * r),
                                           col.name, linkName);
                    }
                    else
                    {
                        // Box (and any other type drawn as a box): 8 corners.
                        const glm::vec3 dims = glm::abs(
                            RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.dimensionsM)));
                        const glm::vec3 half = glm::max(dims * 0.5f, glm::vec3(0.005f));
                        for (float sx : { -1.0f, 1.0f })
                            for (float sy : { -1.0f, 1.0f })
                                for (float sz : { -1.0f, 1.0f })
                                    addVertexRobot(
                                        centerRob + rotRob * glm::vec3(sx * half.x,
                                                                       sy * half.y,
                                                                       sz * half.z),
                                        col.name, linkName);
                    }
                };

                // Same visibility rules as the collider drawing: CAD
                // colliders hidden by mode custom_proxy/manual/none or removed in
                // manifestOverrides are not pickable; modified colliders
                // pick at their modified geometry; extra colliders included
                // unless their override mode is none.
                for (const auto& link : state.manifest.links)
                {
                    bool skipCadColliders = false;
                    for (const auto& co : state.sidecar.collisionOverrides)
                    {
                        if (co.link == link.name &&
                            !Robot::Schema::CollisionModeUsesManifestColliders(co.mode))
                        {
                            skipCadColliders = true;
                            break;
                        }
                    }
                    if (skipCadColliders) continue;
                    const auto& lPose = linkPosesNWU[link.name];
                    for (const auto& rawCol : link.colliders)
                    {
                        if (state.sidecar.manifestOverrides.IsColliderRemoved(
                                link.name, rawCol.name))
                            continue;
                        const auto* modCol =
                            state.sidecar.manifestOverrides.FindModifiedCollider(
                                link.name, rawCol.name);
                        enumerateCollider(modCol ? *modCol : rawCol, link.name, lPose);
                    }
                }
                for (const auto& co : state.sidecar.collisionOverrides)
                {
                    if (co.mode == "none") continue;
                    auto poseIt = linkPosesNWU.find(co.link);
                    if (poseIt == linkPosesNWU.end()) continue;
                    for (const auto& col : co.extra)
                        enumerateCollider(col, co.link, poseIt->second);
                }

                // Nearest vertex to the mouse in screen space; near-ties go
                // to the frontmost (smallest view-space depth).
                constexpr float kPickThresholdPx = 16.0f;
                int nearestIdx = -1;
                float nearestDist = kPickThresholdPx;
                float nearestDepth = 1e30f;
                ImVec2 nearestScr(0.0f, 0.0f);
                for (size_t i = 0; i < pickVertices.size(); ++i)
                {
                    const ImVec2 scr = ProjectToScreen(pickVertices[i].robot,
                                                       viewProj, viewOrigin, viewSize);
                    if (scr.x <= -5000.0f) continue;
                    if (scr.x >= viewOrigin.x && scr.x <= viewOrigin.x + viewSize.x &&
                        scr.y >= viewOrigin.y && scr.y <= viewOrigin.y + viewSize.y)
                        drawList->AddCircleFilled(scr, 3.0f, IM_COL32(80, 220, 255, 200));
                    const float dist = std::hypot(io.MousePos.x - scr.x,
                                                  io.MousePos.y - scr.y);
                    if (dist > kPickThresholdPx) continue;
                    const float depth =
                        (view * glm::vec4(pickVertices[i].robot, 1.0f)).z;
                    if (dist < nearestDist - 2.0f ||
                        (dist <= nearestDist + 2.0f && depth < nearestDepth))
                    {
                        nearestIdx = static_cast<int>(i);
                        nearestDist = std::min(nearestDist, dist);
                        nearestDepth = depth;
                        nearestScr = scr;
                    }
                }

                if (isHovered && !isOverGizmo)
                    ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
                if (nearestIdx >= 0)
                {
                    const auto& pv = pickVertices[static_cast<size_t>(nearestIdx)];
                    drawList->AddCircleFilled(nearestScr, 5.5f,
                                              IM_COL32(255, 235, 40, 255));
                    drawList->AddCircle(nearestScr, 9.0f,
                                        IM_COL32(255, 255, 255, 255), 20, 2.0f);
                    if (isHovered && !isOverGizmo)
                        ImGui::SetTooltip(
                            "%s [Link: %s]\nClick to place the net anchor here. "
                            "The anchor link does not change; this is a one-time "
                            "snapshot, not an attachment to this collider.\n"
                            "Esc or right-click cancels.",
                            pv.collider.c_str(), pv.link.c_str());
                }

                // Click places the anchor. Drags (>4 px) do not place, so an
                // orbit attempt never drops the point by accident.
                if (nearestIdx >= 0 && isHovered && !isOverGizmo &&
                    ImGui::IsMouseReleased(ImGuiMouseButton_Left))
                {
                    const ImVec2 dragDelta =
                        ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);
                    if (std::hypot(dragDelta.x, dragDelta.y) < 4.0f &&
                        state.IsNetVertexPickValid())
                    {
                        auto& net = state.sidecar.nets[
                            static_cast<size_t>(state.netVertexPick.netIndex)];
                        auto& station = net.stations[
                            static_cast<size_t>(state.netVertexPick.stationIndex)];
                        auto& anchor = state.netVertexPick.leftSide
                            ? station.left : station.right;
                        auto poseIt = linkPosesNWU.find(anchor.link);
                        if (poseIt != linkPosesNWU.end())
                        {
                            const auto& pv =
                                pickVertices[static_cast<size_t>(nearestIdx)];
                            // Snapshot into the anchor's EXISTING link frame.
                            // anchor.link is untouched and no reference to
                            // the picked collider is kept.
                            anchor.pointM =
                                Robot::Schema::NetGeometry::AnchorPointFromWorld(
                                    pv.nwu, poseIt->second.pos, poseIt->second.rot);
                            state.statusMessage =
                                "Net '" + net.name + "' station '" + station.name +
                                "' " + (state.netVertexPick.leftSide ? "left" : "right") +
                                " anchor placed at vertex of '" + pv.collider +
                                "' (link stays '" + anchor.link + "').";
                            state.sidecarVersion++;
                            state.RunLinter();
                            state.ClearNetVertexPick();
                        }
                    }
                }
            }
        }

        // 7b. Render Virtual Bumpers in Viewport (+X=Right, +Y=Up, +Z=Front)
        // (Rendered whenever enabled, anchored to CAD link if present or robot origin if standalone)
        if (state.sidecar.bumpers.enabled)
        {
            const auto& b = state.sidecar.bumpers;
            bool isBlue = (b.color == "blue");
            bool isTabActive = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Bumpers);
            bool isBumperHovered = isTabActive && state.hoveredBumper;
            ImU32 bumperColor;
            if (isBumperHovered)
            {
                bumperColor = IM_COL32(255, 235, 40, 255); // Electric Yellow when hovered
            }
            else if (isTabActive)
            {
                bumperColor = isBlue ? IM_COL32(80, 160, 255, 255) : IM_COL32(255, 80, 80, 255);
            }
            else
            {
                bumperColor = isBlue ? IM_COL32(40, 120, 240, 220) : IM_COL32(235, 45, 45, 220);
            }

            std::vector<std::pair<glm::dvec3, glm::dvec3>> renderBoxesRobot;
            auto addBumperBox = [&](const glm::dvec3& origRob, const glm::dvec3& dimsRob)
            {
                renderBoxesRobot.push_back({ origRob, glm::abs(dimsRob) });
            };

            if (b.shape == "box")
            {
                addBumperBox(b.offsetM, glm::dvec3(b.widthM, b.heightM, b.lengthM));
            }
            else if (b.shape == "perimeter")
            {
                // Front (+Z)
                addBumperBox(
                    glm::dvec3(b.offsetM.x, b.offsetM.y, b.offsetM.z + b.lengthM * 0.5 - b.thicknessM * 0.5),
                    glm::dvec3(b.widthM, b.heightM, b.thicknessM));
                // Back (-Z)
                addBumperBox(
                    glm::dvec3(b.offsetM.x, b.offsetM.y, b.offsetM.z - b.lengthM * 0.5 + b.thicknessM * 0.5),
                    glm::dvec3(b.widthM, b.heightM, b.thicknessM));
                // Left (-X)
                double sideLen = std::max(0.01, b.lengthM - 2.0 * b.thicknessM);
                addBumperBox(
                    glm::dvec3(b.offsetM.x - b.widthM * 0.5 + b.thicknessM * 0.5, b.offsetM.y, b.offsetM.z),
                    glm::dvec3(b.thicknessM, b.heightM, sideLen));
                // Right (+X)
                addBumperBox(
                    glm::dvec3(b.offsetM.x + b.widthM * 0.5 - b.thicknessM * 0.5, b.offsetM.y, b.offsetM.z),
                    glm::dvec3(b.thicknessM, b.heightM, sideLen));
            }
            else if (b.shape == "u_shape" || b.shape == "u_shape_front")
            {
                // Back (-Z)
                addBumperBox(
                    glm::dvec3(b.offsetM.x, b.offsetM.y, b.offsetM.z - b.lengthM * 0.5 + b.thicknessM * 0.5),
                    glm::dvec3(b.widthM, b.heightM, b.thicknessM));
                // Left (-X)
                double sideLen = std::max(0.01, b.lengthM - 2.0 * b.thicknessM);
                addBumperBox(
                    glm::dvec3(b.offsetM.x - b.widthM * 0.5 + b.thicknessM * 0.5, b.offsetM.y, b.offsetM.z),
                    glm::dvec3(b.thicknessM, b.heightM, sideLen));
                // Right (+X)
                addBumperBox(
                    glm::dvec3(b.offsetM.x + b.widthM * 0.5 - b.thicknessM * 0.5, b.offsetM.y, b.offsetM.z),
                    glm::dvec3(b.thicknessM, b.heightM, sideLen));
                // Front corners if cutout is narrower than the inside width
                double innerWidth = b.widthM - 2.0 * b.thicknessM;
                if (b.cutoutWidthM < innerWidth && innerWidth > 0.02)
                {
                    double cornerW = (innerWidth - b.cutoutWidthM) * 0.5 + b.thicknessM;
                    // Front-Left (-X, +Z)
                    addBumperBox(
                        glm::dvec3(b.offsetM.x - (b.widthM - cornerW) * 0.5, b.offsetM.y, b.offsetM.z + b.lengthM * 0.5 - b.thicknessM * 0.5),
                        glm::dvec3(cornerW, b.heightM, b.thicknessM));
                    // Front-Right (+X, +Z)
                    addBumperBox(
                        glm::dvec3(b.offsetM.x + (b.widthM - cornerW) * 0.5, b.offsetM.y, b.offsetM.z + b.lengthM * 0.5 - b.thicknessM * 0.5),
                        glm::dvec3(cornerW, b.heightM, b.thicknessM));
                }
            }
            else if (b.shape == "u_shape_rear" || b.shape == "u_shape_back")
            {
                // Front (+Z)
                addBumperBox(
                    glm::dvec3(b.offsetM.x, b.offsetM.y, b.offsetM.z + b.lengthM * 0.5 - b.thicknessM * 0.5),
                    glm::dvec3(b.widthM, b.heightM, b.thicknessM));
                // Left (-X)
                double sideLen = std::max(0.01, b.lengthM - 2.0 * b.thicknessM);
                addBumperBox(
                    glm::dvec3(b.offsetM.x - b.widthM * 0.5 + b.thicknessM * 0.5, b.offsetM.y, b.offsetM.z),
                    glm::dvec3(b.thicknessM, b.heightM, sideLen));
                // Right (+X)
                addBumperBox(
                    glm::dvec3(b.offsetM.x + b.widthM * 0.5 - b.thicknessM * 0.5, b.offsetM.y, b.offsetM.z),
                    glm::dvec3(b.thicknessM, b.heightM, sideLen));
                // Rear corners if cutout is narrower than the inside width
                double innerWidth = b.widthM - 2.0 * b.thicknessM;
                if (b.cutoutWidthM < innerWidth && innerWidth > 0.02)
                {
                    double cornerW = (innerWidth - b.cutoutWidthM) * 0.5 + b.thicknessM;
                    // Back-Left (-X, -Z)
                    addBumperBox(
                        glm::dvec3(b.offsetM.x - (b.widthM - cornerW) * 0.5, b.offsetM.y, b.offsetM.z - b.lengthM * 0.5 + b.thicknessM * 0.5),
                        glm::dvec3(cornerW, b.heightM, b.thicknessM));
                    // Back-Right (+X, -Z)
                    addBumperBox(
                        glm::dvec3(b.offsetM.x + (b.widthM - cornerW) * 0.5, b.offsetM.y, b.offsetM.z - b.lengthM * 0.5 + b.thicknessM * 0.5),
                        glm::dvec3(cornerW, b.heightM, b.thicknessM));
                }
            }

            for (const auto& box : renderBoxesRobot)
            {
                glm::dvec3 worldCenterRob = bumperMountPosRobot + (bumperMountRotRobot * box.first);
                glm::dquat worldRotRob = bumperMountRotRobot;

                glm::vec3 worldCenter = glm::vec3(worldCenterRob);
                glm::quat worldRot = glm::quat(worldRotRob);
                glm::vec3 dims = glm::vec3(box.second);
                glm::vec3 halfExtents = dims * 0.5f;

                if (isBumperHovered)
                {
                    DrawWireframeBox(drawList, worldCenter, halfExtents, worldRot, viewProj, viewOrigin, viewSize, IM_COL32(255, 220, 0, 95), 5.5f);
                }
                DrawWireframeBox(drawList, worldCenter, halfExtents, worldRot, viewProj, viewOrigin, viewSize, bumperColor, isBumperHovered ? 2.8f : 1.5f);
            }
        }

        // 7c. Render Swerve Modules in Viewport (When Swerve Tab is active)
        bool isSwerveTabActive = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::SwerveDrivetrain);
        if (isSwerveTabActive)
        {
            float wRadius = static_cast<float>(state.sidecar.swerve.wheelRadiusM > 0.005 ? state.sidecar.swerve.wheelRadiusM : 0.0508);
            float wHalfLen = 0.0254f; // 2" tread width (1" half-length)

            for (size_t i = 0; i < state.sidecar.swerve.modules.size(); ++i)
            {
                const auto& mod = state.sidecar.swerve.modules[i];
                bool isModHovered = (state.hoveredSwerveModule == static_cast<int>(i));

                // mod.posM is in Robot Frame (+X Right, +Y Up, +Z Front)
                glm::vec3 modPosRob = glm::vec3(mod.posM);
                glm::vec3 wheelAxisRob(1.0f, 0.0f, 0.0f); // Lateral axis along Robot X
                glm::quat identityRot(1.0f, 0.0f, 0.0f, 0.0f);

                ImU32 wheelColor = isModHovered ? IM_COL32(255, 235, 40, 255) : IM_COL32(110, 120, 135, 160);
                if (isModHovered)
                {
                    DrawWireframeCylinder(drawList, modPosRob, wRadius, wHalfLen, wheelAxisRob, identityRot, viewProj, viewOrigin, viewSize, IM_COL32(255, 220, 0, 95), 16, 5.5f);
                }
                DrawWireframeCylinder(drawList, modPosRob, wRadius, wHalfLen, wheelAxisRob, identityRot, viewProj, viewOrigin, viewSize, wheelColor, 16, isModHovered ? 3.0f : 1.8f);

                // Small center steer peg & label
                ImVec2 scr = ProjectToScreen(modPosRob, viewProj, viewOrigin, viewSize);
                if (scr.x > -5000.0f)
                {
                    drawList->AddCircleFilled(scr, isModHovered ? 6.0f : 4.0f, wheelColor);
                    std::string modLabel = "M" + std::to_string(i) + " (" + mod.name + ")";
                    drawList->AddText(ImVec2(scr.x + 8.0f, scr.y - 8.0f), wheelColor, modLabel.c_str());
                }
            }
        }

        // 7d. Render Sensors in Viewport (When Sensors tab is active, or a sensor is hovered/selected)
        bool isSensTabActive = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Sensors);
        for (const auto& sens : state.sidecar.sensors)
        {
            bool isSensSelected = isSensTabActive && (!state.selectedSensor.empty() && state.selectedSensor == sens.name);
            bool isSensHovered = isSensTabActive && (!state.hoveredSensor.empty() && state.hoveredSensor == sens.name);
            bool drawAlways = isSensTabActive;

            if (!drawAlways && !isSensSelected && !isSensHovered)
            {
                continue;
            }

            // Find parent link pose in NWU
            std::string pLink = sens.parentLink.empty() ?
                (!state.manifest.links.empty() ? state.manifest.links[0].name : "") : sens.parentLink;
            auto lIt = linkPosesNWU.find(pLink);
            glm::dvec3 linkPosNWU = (lIt != linkPosesNWU.end()) ? lIt->second.pos : glm::dvec3(0.0);
            glm::dquat linkRotNWU = (lIt != linkPosesNWU.end()) ? lIt->second.rot : glm::dquat(1.0, 0.0, 0.0, 0.0);

            if (sens.type == "beam_break")
            {
                glm::dvec3 emWorldNWU = linkPosNWU + (linkRotNWU * sens.emitterM);
                glm::dvec3 recWorldNWU = linkPosNWU + (linkRotNWU * sens.receiverM);
                glm::vec3 emRob = RobotSchemaLoader::ConvertNWUToRobotFrame(emWorldNWU);
                glm::vec3 recRob = RobotSchemaLoader::ConvertNWUToRobotFrame(recWorldNWU);

                ImU32 rayColor = isSensSelected ? IM_COL32(0, 190, 255, 255) :
                    (isSensHovered ? IM_COL32(255, 235, 40, 255) : IM_COL32(255, 60, 60, 200));
                float rayThick = (isSensSelected || isSensHovered) ? 3.5f : 1.8f;

                ImVec2 p0 = ProjectToScreen(emRob, viewProj, viewOrigin, viewSize);
                ImVec2 p1 = ProjectToScreen(recRob, viewProj, viewOrigin, viewSize);
                if (p0.x > -5000.0f && p1.x > -5000.0f)
                {
                    if (isSensSelected || isSensHovered)
                    {
                        ImU32 glowCol = isSensSelected ? IM_COL32(0, 170, 255, 95) : IM_COL32(255, 220, 0, 95);
                        drawList->AddLine(p0, p1, glowCol, 6.0f);
                    }
                    drawList->AddLine(p0, p1, rayColor, rayThick);
                    drawList->AddCircleFilled(p0, (isSensHovered || isSensSelected) ? 5.5f : 3.5f, IM_COL32(0, 255, 100, 255));
                    drawList->AddCircleFilled(p1, (isSensHovered || isSensSelected) ? 5.5f : 3.5f, IM_COL32(255, 50, 50, 255));
                }
            }
            else if (sens.type == "laser_can" || sens.type == "andymark_lidar3")
            {
                glm::dvec3 posWorldNWU = linkPosNWU + (linkRotNWU * sens.mountOffsetM);
                glm::vec3 posRob = RobotSchemaLoader::ConvertNWUToRobotFrame(posWorldNWU);
                glm::dvec3 dirWorldNWU = linkRotNWU * (sens.mountRotationQuat * glm::dvec3(1.0, 0.0, 0.0));
                glm::vec3 dirRob = glm::normalize(RobotSchemaLoader::ConvertNWUToRobotFrame(dirWorldNWU));
                float beamLen = (sens.type == "andymark_lidar3") ?
                    (sens.triggerMax > 0.0 ? static_cast<float>(std::min(sens.triggerMax, 1.5)) : 0.60f) :
                    0.40f;
                glm::vec3 targetRob = posRob + dirRob * beamLen;

                ImVec2 p0 = ProjectToScreen(posRob, viewProj, viewOrigin, viewSize);
                ImVec2 p1 = ProjectToScreen(targetRob, viewProj, viewOrigin, viewSize);
                if (p0.x > -5000.0f && p1.x > -5000.0f)
                {
                    ImU32 col = isSensSelected ? IM_COL32(0, 190, 255, 255) :
                        (isSensHovered ? IM_COL32(255, 235, 40, 255) : IM_COL32(0, 255, 200, 180));
                    if (isSensSelected || isSensHovered)
                    {
                        drawList->AddLine(p0, p1, isSensSelected ? IM_COL32(0, 170, 255, 95) : IM_COL32(255, 220, 0, 95), 5.5f);
                    }
                    drawList->AddLine(p0, p1, col, (isSensSelected || isSensHovered) ? 3.0f : 1.5f);
                    drawList->AddCircleFilled(p0, 4.0f, col);
                }
            }
            else if (sens.type == "imu_pigeon2" || sens.type == "imu_navx")
            {
                glm::dvec3 posWorldNWU = linkPosNWU + (linkRotNWU * sens.mountOffsetM);
                glm::vec3 posRob = RobotSchemaLoader::ConvertNWUToRobotFrame(posWorldNWU);
                glm::dquat rotWorldNWU = linkRotNWU * sens.mountRotationQuat;
                glm::quat rotRob = RobotSchemaLoader::ConvertNWUQuatToRobotFrame(rotWorldNWU);

                glm::vec3 halfExt(0.025f, 0.015f, 0.025f);
                ImU32 col = isSensSelected ? IM_COL32(0, 190, 255, 255) :
                    (isSensHovered ? IM_COL32(255, 235, 40, 255) : IM_COL32(160, 120, 240, 200));
                if (isSensSelected || isSensHovered)
                {
                    DrawWireframeBox(drawList, posRob, halfExt, rotRob, viewProj, viewOrigin, viewSize,
                        isSensSelected ? IM_COL32(0, 170, 255, 95) : IM_COL32(255, 220, 0, 95), 5.5f);
                }
                DrawWireframeBox(drawList, posRob, halfExt, rotRob, viewProj, viewOrigin, viewSize, col, (isSensSelected || isSensHovered) ? 2.5f : 1.5f);
            }
        }

        // 7d2. Render Cameras & FOV Frustum Gizmos (NWU triad + frustum pyramid out to ~1.2m)
        const bool isCamTabActive = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Cameras);
        for (const auto& cam : state.sidecar.cameras)
        {
            const bool isCamSelected = isCamTabActive && (!state.selectedCamera.empty() && state.selectedCamera == cam.name);
            const bool isCamHovered = isCamTabActive && (!state.hoveredCamera.empty() && state.hoveredCamera == cam.name);
            if (!isCamTabActive && !isCamSelected && !isCamHovered) continue;

            std::string pLink = cam.parentLink.empty() ?
                (!state.manifest.links.empty() ? state.manifest.links[0].name : "") : cam.parentLink;
            auto lIt = linkPosesNWU.find(pLink);
            const glm::dvec3 linkPosNWU = (lIt != linkPosesNWU.end()) ? lIt->second.pos : glm::dvec3(0.0);
            const glm::dquat linkRotNWU = (lIt != linkPosesNWU.end()) ? lIt->second.rot : glm::dquat(1.0, 0.0, 0.0, 0.0);

            const glm::dvec3 camPosNWU = linkPosNWU + (linkRotNWU * cam.mountOffsetM);
            const glm::dquat camRotNWU = glm::normalize(linkRotNWU * cam.mountRotationQuat);

            const glm::vec3 camPosRob = RobotSchemaLoader::ConvertNWUToRobotFrame(camPosNWU);
            const glm::vec3 fwdRob = glm::normalize(RobotSchemaLoader::ConvertNWUToRobotFrame(camRotNWU * glm::dvec3(1.0, 0.0, 0.0)));
            const glm::vec3 leftRob = glm::normalize(RobotSchemaLoader::ConvertNWUToRobotFrame(camRotNWU * glm::dvec3(0.0, 1.0, 0.0)));
            const glm::vec3 upRob = glm::normalize(RobotSchemaLoader::ConvertNWUToRobotFrame(camRotNWU * glm::dvec3(0.0, 0.0, 1.0)));

            constexpr float kFrustumLenM = 1.20f;
            const float halfH = kFrustumLenM * static_cast<float>(std::tan(glm::radians(std::clamp(cam.intrinsics.horizontalFovDeg, 10.0, 170.0) * 0.5)));
            const float halfV = kFrustumLenM * static_cast<float>(std::tan(glm::radians(std::clamp(cam.intrinsics.verticalFovDeg, 10.0, 170.0) * 0.5)));

            const glm::vec3 fc[4] = {
                camPosRob + fwdRob * kFrustumLenM + leftRob * halfH + upRob * halfV,
                camPosRob + fwdRob * kFrustumLenM - leftRob * halfH + upRob * halfV,
                camPosRob + fwdRob * kFrustumLenM - leftRob * halfH - upRob * halfV,
                camPosRob + fwdRob * kFrustumLenM + leftRob * halfH - upRob * halfV
            };

            const ImVec2 pOri = ProjectToScreen(camPosRob, viewProj, viewOrigin, viewSize);
            ImVec2 pFar[4];
            bool allValid = (pOri.x > -5000.0f);
            for (int k = 0; k < 4; ++k)
            {
                pFar[k] = ProjectToScreen(fc[k], viewProj, viewOrigin, viewSize);
                if (pFar[k].x <= -5000.0f) allValid = false;
            }

            if (allValid)
            {
                const ImU32 lineCol = isCamSelected
                    ? IM_COL32(0, 210, 255, 240)
                    : (isCamHovered ? IM_COL32(255, 235, 40, 240)
                        : (cam.enabled ? IM_COL32(90, 230, 130, 185) : IM_COL32(130, 130, 140, 130)));
                const ImU32 fillCol = isCamSelected
                    ? IM_COL32(0, 190, 255, 28)
                    : (isCamHovered ? IM_COL32(255, 235, 40, 24) : IM_COL32(80, 220, 120, 16));
                const float thick = (isCamSelected || isCamHovered) ? 2.4f : 1.4f;

                for (int k = 0; k < 4; ++k)
                {
                    const int next = (k + 1) % 4;
                    drawList->AddTriangleFilled(pOri, pFar[k], pFar[next], fillCol);
                    drawList->AddLine(pOri, pFar[k], lineCol, thick);
                    drawList->AddLine(pFar[k], pFar[next], lineCol, thick);
                }

                // Mount frame triad (+X Fwd Red, +Y Left Green, +Z Up Blue)
                constexpr float kTriadLenM = 0.14f;
                const ImVec2 pX = ProjectToScreen(camPosRob + fwdRob * kTriadLenM, viewProj, viewOrigin, viewSize);
                const ImVec2 pY = ProjectToScreen(camPosRob + leftRob * kTriadLenM, viewProj, viewOrigin, viewSize);
                const ImVec2 pZ = ProjectToScreen(camPosRob + upRob * kTriadLenM, viewProj, viewOrigin, viewSize);
                if (pX.x > -5000.0f) drawList->AddLine(pOri, pX, IM_COL32(255, 80, 80, 240), 2.5f);
                if (pY.x > -5000.0f) drawList->AddLine(pOri, pY, IM_COL32(80, 255, 110, 240), 2.5f);
                if (pZ.x > -5000.0f) drawList->AddLine(pOri, pZ, IM_COL32(80, 170, 255, 240), 2.5f);
                drawList->AddCircleFilled(pOri, 4.5f, lineCol);
                drawList->AddText(ImVec2(pOri.x + 7.0f, pOri.y - 8.0f), lineCol, cam.name.c_str());
            }
        }

        // 7e. Render Couplings in Viewport (When Couplings tab is active or a coupling is hovered/selected)
        bool isCoupTabActive = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Couplings);
        for (const auto& coup : state.sidecar.couplings)
        {
            bool isCoupSelected = isCoupTabActive && (!state.selectedCoupling.empty() && state.selectedCoupling == coup.name);
            bool isCoupHovered = isCoupTabActive && (!state.hoveredCoupling.empty() && state.hoveredCoupling == coup.name);
            bool drawAlways = isCoupTabActive;

            if (!drawAlways && !isCoupSelected && !isCoupHovered)
            {
                continue;
            }

            if (coup.type == "power_coupling")
            {
                const auto* j1 = state.manifest.FindJoint(coup.powerCoupling.masterJoint);
                const auto* j2 = state.manifest.FindJoint(coup.powerCoupling.slaveJoint);
                if (j1 && j2)
                {
                    auto p1It = linkPosesNWU.find(j1->parentLink);
                    auto p2It = linkPosesNWU.find(j2->parentLink);
                    glm::dvec3 p1NWU = (p1It != linkPosesNWU.end()) ? (p1It->second.pos + p1It->second.rot * j1->originM) : glm::dvec3(0.0);
                    glm::dvec3 p2NWU = (p2It != linkPosesNWU.end()) ? (p2It->second.pos + p2It->second.rot * j2->originM) : glm::dvec3(0.0);
                    glm::vec3 r1 = RobotSchemaLoader::ConvertNWUToRobotFrame(p1NWU);
                    glm::vec3 r2 = RobotSchemaLoader::ConvertNWUToRobotFrame(p2NWU);
                    ImVec2 scr1 = ProjectToScreen(r1, viewProj, viewOrigin, viewSize);
                    ImVec2 scr2 = ProjectToScreen(r2, viewProj, viewOrigin, viewSize);
                    if (scr1.x > -5000.0f && scr2.x > -5000.0f)
                    {
                        ImU32 col = isCoupSelected ? IM_COL32(0, 190, 255, 255) :
                            (isCoupHovered ? IM_COL32(255, 235, 40, 255) : IM_COL32(240, 160, 40, 200));
                        if (isCoupSelected || isCoupHovered)
                        {
                            drawList->AddLine(scr1, scr2, isCoupSelected ? IM_COL32(0, 170, 255, 95) : IM_COL32(255, 220, 0, 95), 5.5f);
                        }
                        drawList->AddLine(scr1, scr2, col, (isCoupSelected || isCoupHovered) ? 3.0f : 1.8f);
                        drawList->AddCircleFilled(scr1, (isCoupSelected || isCoupHovered) ? 5.5f : 4.0f, col);
                        drawList->AddCircleFilled(scr2, (isCoupSelected || isCoupHovered) ? 5.5f : 4.0f, col);
                    }
                }
            }
        }

        // 7b. Render explicit rollers from sidecar.rollers only; a
        // flywheel/intake without one renders no roller cylinder.
        bool isMechTabActive = (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Mechanisms);
        for (const auto& r : state.sidecar.rollers)
        {

            const auto* driverMech = state.sidecar.FindMechanism(r.mechanism);
            bool isFlywheel = driverMech ? (driverMech->role == "flywheel") : r.rigid;

            std::string targetLink = r.link;
            if (targetLink.empty() && !r.targetJoint.empty())
            {
                const auto* j = state.manifest.FindJoint(r.targetJoint);
                if (j) targetLink = j->parentLink;
            }
            if (targetLink.empty() && driverMech)
            {
                targetLink = driverMech->parentLink;
            }
            if (targetLink.empty() && !state.manifest.links.empty())
            {
                targetLink = state.manifest.links[0].name;
            }

            auto lIt = linkPosesNWU.find(targetLink);
            glm::dvec3 linkPosNWU = (lIt != linkPosesNWU.end()) ? lIt->second.pos : glm::dvec3(0.0);
            glm::dquat linkRotNWU = (lIt != linkPosesNWU.end()) ? lIt->second.rot : glm::dquat(1.0, 0.0, 0.0, 0.0);

            glm::dvec3 jointOrigin(0.0);
            if (!r.targetJoint.empty())
            {
                const auto* j = state.manifest.FindJoint(r.targetJoint);
                if (j) jointOrigin = j->originM;
            }

            glm::dvec3 centerWorldNWU = linkPosNWU + (linkRotNWU * (jointOrigin + r.mountOffsetM));
            glm::vec3 centerRobot = RobotSchemaLoader::ConvertNWUToRobotFrame(centerWorldNWU);

            glm::vec3 axisNWU = glm::length(r.axisLocal) > 1e-4 ?
                glm::normalize(glm::vec3(r.axisLocal)) : glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 localAxisRob = glm::normalize(RobotSchemaLoader::ConvertNWUToRobotFrame(axisNWU));
            glm::quat worldRot = RobotSchemaLoader::ConvertNWUQuatToRobotFrame(linkRotNWU);

            float radius = static_cast<float>(r.radiusM);
            float length = static_cast<float>(r.lengthM);
            float halfLength = length * 0.5f;

            bool isSelected = (state.selectedRoller == r.name) ||
                (isMechTabActive && !state.selectedMechanism.empty() && state.selectedMechanism == r.mechanism);
            bool isHovered = (state.hoveredRoller == r.name) ||
                (isMechTabActive && !state.hoveredMechanism.empty() && state.hoveredMechanism == r.mechanism);

            ImU32 cylColor;
            if (isSelected)
            {
                cylColor = IM_COL32(0, 190, 255, 255); // Electric Blue for selected
            }
            else if (isHovered)
            {
                cylColor = IM_COL32(255, 235, 40, 255); // Electric Yellow for hovered
            }
            else if (isFlywheel)
            {
                cylColor = IM_COL32(255, 140, 0, 200); // Orange for flywheels
            }
            else
            {
                cylColor = IM_COL32(0, 230, 160, 200); // Teal / green for intakes
            }

            if (isSelected || isHovered)
            {
                ImU32 glowCol = isSelected ? IM_COL32(0, 170, 255, 95) : IM_COL32(255, 220, 0, 95);
                DrawWireframeCylinder(drawList, centerRobot, radius, halfLength, localAxisRob, worldRot, viewProj, viewOrigin, viewSize, glowCol, 16, 5.0f);
            }

            DrawWireframeCylinder(drawList, centerRobot, radius, halfLength, localAxisRob, worldRot, viewProj, viewOrigin, viewSize, cylColor, 16, (isSelected || isHovered) ? 3.0f : 1.5f);

            if (r.maxDiameterExpansionM > 1e-5)
            {
                const float expandedRadius = radius + 0.5f * static_cast<float>(r.maxDiameterExpansionM);
                const ImU32 expCol = (isSelected || isHovered)
                    ? IM_COL32(255, 195, 60, 210)
                    : IM_COL32(255, 195, 60, 85);
                DrawWireframeCylinder(drawList, centerRobot, expandedRadius, halfLength, localAxisRob, worldRot, viewProj, viewOrigin, viewSize, expCol, 16, 1.25f);
            }
        }

        // 8. Draw Orientation Triad Gizmo (Bottom-Left)
        DrawOrientationGizmo(drawList, view, viewOrigin, viewSize);

        // 9. Viewport HUD Overlay
        std::string viewStatus = GetCurrentViewName();
        drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + 10.0f),
            IM_COL32(255, 215, 0, 255), ("View: " + viewStatus).c_str());

        const char* navHelp = "Fusion 360: MMB Pan | Shift+MMB Rotate | Scroll Zoom";
        if (cameraConfig.preset == CameraPreset::Blender)
        {
            navHelp = "Blender: MMB Rotate | Shift+MMB Pan | Scroll Zoom";
        }
        else if (cameraConfig.preset == CameraPreset::StandardCAD)
        {
            navHelp = "Standard CAD: LMB Rotate | RMB Pan | Scroll Zoom";
        }

        drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + 26.0f),
            IM_COL32(185, 190, 200, 220), navHelp);

        float textOffsetY = 44.0f;
        if (state.netVertexPick.active && state.IsNetVertexPickValid())
        {
            const auto& pickNet = state.sidecar.nets[
                static_cast<size_t>(state.netVertexPick.netIndex)];
            const auto& pickStation = pickNet.stations[
                static_cast<size_t>(state.netVertexPick.stationIndex)];
            const auto& pickAnchor = state.netVertexPick.leftSide
                ? pickStation.left : pickStation.right;
            const std::string pickText =
                "Picking vertex for net '" + pickNet.name + "' station '" +
                pickStation.name + "' " +
                (state.netVertexPick.leftSide ? "left" : "right") +
                " anchor: click a highlighted collider vertex "
                "(link stays '" + pickAnchor.link +
                "', snapshot only; Esc/right-click cancels)";
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(255, 170, 60, 255), pickText.c_str());
            textOffsetY += 16.0f;
        }
        if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::CADSelection && !state.hoveredCollider.empty())
        {
            std::string hovText = "Hovered Collider: " + state.hoveredCollider;
            if (!state.hoveredLink.empty()) hovText += " [Link: " + state.hoveredLink + "]";
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(255, 235, 40, 255), hovText.c_str());
            textOffsetY += 16.0f;
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Mechanisms && (!state.hoveredMechanism.empty() || !state.hoveredRoller.empty()))
        {
            std::string hovText = "Hovered Mechanism: " + (state.hoveredMechanism.empty() ? "(Shaft)" : state.hoveredMechanism);
            if (!state.hoveredRoller.empty()) hovText += " [Shaft: " + state.hoveredRoller + "]";
            else if (!state.hoveredJoint.empty()) hovText += " [Joint: " + state.hoveredJoint + "]";
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(255, 235, 40, 255), hovText.c_str());
            textOffsetY += 16.0f;
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Couplings && !state.hoveredCoupling.empty())
        {
            std::string hovText = "Hovered Coupling: " + state.hoveredCoupling;
            if (!state.hoveredJoint.empty()) hovText += " [Joint: " + state.hoveredJoint + "]";
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(255, 235, 40, 255), hovText.c_str());
            textOffsetY += 16.0f;
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Sensors && !state.hoveredSensor.empty())
        {
            std::string hovText = "Hovered Sensor: " + state.hoveredSensor;
            if (!state.hoveredLink.empty()) hovText += " [Link: " + state.hoveredLink + "]";
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(255, 235, 40, 255), hovText.c_str());
            textOffsetY += 16.0f;
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::SwerveDrivetrain && state.hoveredSwerveModule >= 0 && state.hoveredSwerveModule < static_cast<int>(state.sidecar.swerve.modules.size()))
        {
            std::string hovText = "Hovered Swerve Module: " + state.sidecar.swerve.modules[state.hoveredSwerveModule].name;
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(255, 235, 40, 255), hovText.c_str());
            textOffsetY += 16.0f;
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Bumpers && state.hoveredBumper)
        {
            std::string hovText = "Hovered Bumpers";
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(255, 235, 40, 255), hovText.c_str());
            textOffsetY += 16.0f;
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Nets && !state.hoveredNet.empty())
        {
            std::string hovText = "Hovered Net: " + state.hoveredNet;
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(255, 235, 40, 255), hovText.c_str());
            textOffsetY += 16.0f;
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Cameras && !state.hoveredCamera.empty())
        {
            std::string hovText = "Hovered Camera: " + state.hoveredCamera;
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(255, 235, 40, 255), hovText.c_str());
            textOffsetY += 16.0f;
        }
        else if (!state.hoveredJoint.empty())
        {
            std::string hovText = "Hovered Joint: " + state.hoveredJoint;
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(255, 235, 40, 255), hovText.c_str());
            textOffsetY += 16.0f;
        }
        else if (!state.hoveredLink.empty())
        {
            std::string hovText = "Hovered Link: " + state.hoveredLink;
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(255, 235, 40, 255), hovText.c_str());
            textOffsetY += 16.0f;
        }

        // Selected element HUD display - strictly scoped to active tab
        if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::CADSelection)
        {
            if (!state.selectedCollider.empty())
            {
                std::string selText = "Selected Collider: " + state.selectedCollider;
                if (!state.selectedLink.empty()) selText += " [Link: " + state.selectedLink + "]";
                drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                    IM_COL32(0, 190, 255, 255), selText.c_str());
            }
            else if (!state.selectedLink.empty())
            {
                std::string selText = "Selected Link: " + state.selectedLink;
                drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                    IM_COL32(0, 190, 255, 255), selText.c_str());
            }
            else if (!state.selectedJoint.empty())
            {
                std::string selText = "Selected Joint: " + state.selectedJoint;
                drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                    IM_COL32(0, 190, 255, 255), selText.c_str());
            }
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Mechanisms && !state.selectedMechanism.empty())
        {
            std::string selText = "Mechanism: " + state.selectedMechanism;
            if (!state.selectedJoint.empty()) selText += " [Joint: " + state.selectedJoint + "]";
            if (!state.selectedLink.empty()) selText += " [Link: " + state.selectedLink + "]";
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(0, 190, 255, 255), selText.c_str());
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Couplings && !state.selectedCoupling.empty())
        {
            std::string selText = "Coupling: " + state.selectedCoupling;
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(0, 190, 255, 255), selText.c_str());
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Sensors && !state.selectedSensor.empty())
        {
            std::string selText = "Sensor: " + state.selectedSensor;
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(0, 190, 255, 255), selText.c_str());
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::SwerveDrivetrain)
        {
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(0, 190, 255, 255), "Swerve Drivetrain Active (4 Modules)");
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Bumpers && state.sidecar.bumpers.enabled)
        {
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(0, 190, 255, 255), "Bumpers: Enabled");
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Nets && !state.selectedNet.empty())
        {
            std::string selText = "Net: " + state.selectedNet;
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(0, 190, 255, 255), selText.c_str());
        }
        else if (state.activeInspectorTab == ConfiguratorState::ActiveInspectorTab::Cameras && !state.selectedCamera.empty())
        {
            std::string selText = "Camera: " + state.selectedCamera;
            drawList->AddText(ImVec2(viewOrigin.x + 10.0f, viewOrigin.y + textOffsetY),
                IM_COL32(0, 190, 255, 255), selText.c_str());
        }
    }
}
