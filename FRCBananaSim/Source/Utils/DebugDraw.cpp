/**
 * @file DebugDraw.cpp
 * @brief Implementation of immediate-mode debug shape generation and vertex collection.
 */

#include "Utils/DebugDraw.h"
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <cmath>

namespace FRCBananaSim::Utils
{
    namespace
    {
        std::vector<DebugLineVertex>& DepthTestedBuffer()
        {
            static std::vector<DebugLineVertex> buffer;
            return buffer;
        }

        std::vector<DebugLineVertex>& AlwaysOnTopBuffer()
        {
            static std::vector<DebugLineVertex> buffer;
            return buffer;
        }

        constexpr float kPi = 3.14159265358979323846f;
    }

    void DebugDraw::Line(const glm::vec3& a, const glm::vec3& b, const glm::vec3& color, bool depthTest)
    {
        auto& buffer = depthTest ? DepthTestedBuffer() : AlwaysOnTopBuffer();
        buffer.push_back({ a, color });
        buffer.push_back({ b, color });
    }

    void DebugDraw::Box(const glm::vec3& center, const glm::vec3& halfExtents, const glm::vec3& color, bool depthTest)
    {
        glm::vec3 h = halfExtents;

        glm::vec3 c[8] = {
            center + glm::vec3(-h.x, -h.y, -h.z), // 0
            center + glm::vec3(-h.x, -h.y,  h.z), // 1
            center + glm::vec3(-h.x,  h.y, -h.z), // 2
            center + glm::vec3(-h.x,  h.y,  h.z), // 3
            center + glm::vec3(h.x, -h.y, -h.z),  // 4
            center + glm::vec3(h.x, -h.y,  h.z),  // 5
            center + glm::vec3(h.x,  h.y, -h.z),  // 6
            center + glm::vec3(h.x,  h.y,  h.z),  // 7
        };

        // bottom face
        Line(c[0], c[4], color, depthTest);
        Line(c[4], c[5], color, depthTest);
        Line(c[5], c[1], color, depthTest);
        Line(c[1], c[0], color, depthTest);
        // top face
        Line(c[2], c[6], color, depthTest);
        Line(c[6], c[7], color, depthTest);
        Line(c[7], c[3], color, depthTest);
        Line(c[3], c[2], color, depthTest);
        // vertical edges
        Line(c[0], c[2], color, depthTest);
        Line(c[4], c[6], color, depthTest);
        Line(c[5], c[7], color, depthTest);
        Line(c[1], c[3], color, depthTest);
    }

    void DebugDraw::OrientedBox(const glm::vec3& center, const glm::quat& orientation, const glm::vec3& halfExtents, const glm::vec3& color, bool depthTest)
    {
        glm::vec3 h = halfExtents;

        glm::vec3 c[8] = {
            center + orientation * glm::vec3(-h.x, -h.y, -h.z),
            center + orientation * glm::vec3(-h.x, -h.y,  h.z),
            center + orientation * glm::vec3(-h.x,  h.y, -h.z),
            center + orientation * glm::vec3(-h.x,  h.y,  h.z),
            center + orientation * glm::vec3( h.x, -h.y, -h.z),
            center + orientation * glm::vec3( h.x, -h.y,  h.z),
            center + orientation * glm::vec3( h.x,  h.y, -h.z),
            center + orientation * glm::vec3( h.x,  h.y,  h.z),
        };

        // bottom face
        Line(c[0], c[4], color, depthTest);
        Line(c[4], c[5], color, depthTest);
        Line(c[5], c[1], color, depthTest);
        Line(c[1], c[0], color, depthTest);
        // top face
        Line(c[2], c[6], color, depthTest);
        Line(c[6], c[7], color, depthTest);
        Line(c[7], c[3], color, depthTest);
        Line(c[3], c[2], color, depthTest);
        // vertical edges
        Line(c[0], c[2], color, depthTest);
        Line(c[4], c[6], color, depthTest);
        Line(c[5], c[7], color, depthTest);
        Line(c[1], c[3], color, depthTest);
    }

    void DebugDraw::Sphere(const glm::vec3& center, float radius, const glm::vec3& color, int segments, bool depthTest)
    {
        if (segments < 3)
        {
            segments = 3;
        }

        auto ring = [&](int axis)
            {
                for (int i = 0; i < segments; ++i)
                {
                    float a0 = (2.0f * kPi * i) / segments;
                    float a1 = (2.0f * kPi * (i + 1)) / segments;

                    glm::vec3 p0, p1;
                    switch (axis)
                    {
                    case 0:
                        p0 = { std::cos(a0) * radius, std::sin(a0) * radius, 0.0f };
                        p1 = { std::cos(a1) * radius, std::sin(a1) * radius, 0.0f };
                        break;
                    case 1:
                        p0 = { std::cos(a0) * radius, 0.0f, std::sin(a0) * radius };
                        p1 = { std::cos(a1) * radius, 0.0f, std::sin(a1) * radius };
                        break;
                    default:
                        p0 = { 0.0f, std::cos(a0) * radius, std::sin(a0) * radius };
                        p1 = { 0.0f, std::cos(a1) * radius, std::sin(a1) * radius };
                        break;
                    }
                    Line(center + p0, center + p1, color, depthTest);
                }
            };

        ring(0);
        ring(1);
        ring(2);
    }

    void DebugDraw::Cylinder(const glm::vec3& center, const glm::quat& orientation, float radius, float halfHeight, const glm::vec3& color, int segments, bool depthTest)
    {
        if (segments < 3)
        {
            segments = 3;
        }

        // --- Top and bottom rings ---
        for (int circle = 0; circle < 2; ++circle)
        {
            float localY = (circle == 0) ? halfHeight : -halfHeight;

            for (int i = 0; i < segments; ++i)
            {
                float a0 = (2.0f * kPi * i) / segments;
                float a1 = (2.0f * kPi * (i + 1)) / segments;

                glm::vec3 p0 = orientation * glm::vec3(std::cos(a0) * radius, localY, std::sin(a0) * radius);
                glm::vec3 p1 = orientation * glm::vec3(std::cos(a1) * radius, localY, std::sin(a1) * radius);

                Line(center + p0, center + p1, color, depthTest);
            }
        }

        // --- Vertical lines (4 cardinal directions) ---
        for (int i = 0; i < 4; ++i)
        {
            float angle = (2.0f * kPi * i) / 4.0f;

            float cx = std::cos(angle) * radius;
            float cz = std::sin(angle) * radius;

            glm::vec3 top = orientation * glm::vec3(cx, halfHeight, cz);
            glm::vec3 bottom = orientation * glm::vec3(cx, -halfHeight, cz);

            Line(center + top, center + bottom, color, depthTest);
        }
    }

    void DebugDraw::Cylinder(const glm::vec3& center, float radius, float halfHeight, const glm::vec3& color, int segments, bool depthTest)
    {
        Cylinder(center, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), radius, halfHeight, color, segments, depthTest);
    }

    void DebugDraw::ConvexHull(const glm::vec3& center, const glm::quat& orientation, const std::vector<glm::vec3>& points, const glm::vec3& color, bool depthTest)
    {
        if (points.size() < 2) return;
        if (points.size() == 2)
        {
            Line(center + orientation * points[0], center + orientation * points[1], color, depthTest);
            return;
        }

        JPH::Array<JPH::Vec3> joltPoints;
        joltPoints.reserve(points.size());
        for (const auto& p : points)
        {
            joltPoints.push_back(JPH::Vec3(p.x, p.y, p.z));
        }

        JPH::ConvexHullShapeSettings settings(joltPoints.data(), static_cast<int>(joltPoints.size()), JPH::cDefaultConvexRadius);
        auto result = settings.Create();
        if (result.IsValid())
        {
            const auto* hull = static_cast<const JPH::ConvexHullShape*>(result.Get().GetPtr());
            uint32_t numFaces = hull->GetNumFaces();
            std::vector<uint32_t> faceVertices(32);
            for (uint32_t f = 0; f < numFaces; ++f)
            {
                uint32_t nVerts = hull->GetNumVerticesInFace(f);
                if (faceVertices.size() < nVerts) faceVertices.resize(nVerts);
                hull->GetFaceVertices(f, nVerts, faceVertices.data());

                for (uint32_t i = 0; i < nVerts; ++i)
                {
                    JPH::Vec3 v0 = hull->GetPoint(faceVertices[i]);
                    JPH::Vec3 v1 = hull->GetPoint(faceVertices[(i + 1) % nVerts]);

                    glm::vec3 p0 = center + orientation * glm::vec3(v0.GetX(), v0.GetY(), v0.GetZ());
                    glm::vec3 p1 = center + orientation * glm::vec3(v1.GetX(), v1.GetY(), v1.GetZ());
                    Line(p0, p1, color, depthTest);
                }
            }
        }
        else
        {
            for (size_t i = 0; i < points.size(); ++i)
            {
                glm::vec3 p0 = center + orientation * points[i];
                glm::vec3 p1 = center + orientation * points[(i + 1) % points.size()];
                Line(p0, p1, color, depthTest);
            }
        }
    }

    void DebugDraw::ArcRamp(const glm::vec3& center, const glm::quat& orientation,
                            float radius, float sweepAngleDeg, float startAngleDeg,
                            float width, float thickness, const glm::vec3& inAxis,
                            const glm::vec3& color, int segments, bool depthTest)
    {
        if (radius <= 1e-4f || sweepAngleDeg <= 1e-4f || width <= 1e-4f) return;

        int N = std::max(4, std::min(64, segments));
        float sweepRad = glm::radians(sweepAngleDeg);
        float startRad = glm::radians(startAngleDeg);
        float stepRad = sweepRad / static_cast<float>(N);

        glm::vec3 axis = glm::length(inAxis) > 1e-5f ? glm::normalize(inAxis) : glm::vec3(0.0f, 1.0f, 0.0f);
        glm::vec3 ref = (std::abs(axis.x) < 0.9f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
        glm::vec3 u = glm::normalize(ref - glm::dot(ref, axis) * axis);
        glm::vec3 v = glm::cross(axis, u);

        float rInner = radius;
        float rOuter = radius + thickness;
        float halfW = width * 0.5f;

        auto getPt = [&](float r, float theta, float wSign) -> glm::vec3
        {
            glm::vec3 r_dir = std::cos(theta) * u + std::sin(theta) * v;
            glm::vec3 localPt = r * r_dir + (wSign * halfW) * axis;
            return center + orientation * localPt;
        };

        // Draw longitudinal arc lines (4 edges: inner-left, inner-right, outer-left, outer-right)
        for (int i = 0; i < N; ++i)
        {
            float th0 = startRad + static_cast<float>(i) * stepRad;
            float th1 = startRad + static_cast<float>(i + 1) * stepRad;

            Line(getPt(rInner, th0, -1.0f), getPt(rInner, th1, -1.0f), color, depthTest);
            Line(getPt(rInner, th0,  1.0f), getPt(rInner, th1,  1.0f), color, depthTest);
            Line(getPt(rOuter, th0, -1.0f), getPt(rOuter, th1, -1.0f), color, depthTest);
            Line(getPt(rOuter, th0,  1.0f), getPt(rOuter, th1,  1.0f), color, depthTest);

            // Transverse ribs every few segments or at boundaries
            if (i == 0 || i == N - 1 || (i % 4 == 0))
            {
                Line(getPt(rInner, th0, -1.0f), getPt(rInner, th0,  1.0f), color, depthTest);
                Line(getPt(rOuter, th0, -1.0f), getPt(rOuter, th0,  1.0f), color, depthTest);
                Line(getPt(rInner, th0, -1.0f), getPt(rOuter, th0, -1.0f), color, depthTest);
                Line(getPt(rInner, th0,  1.0f), getPt(rOuter, th0,  1.0f), color, depthTest);
            }
        }
        // Final end cap rib
        float thEnd = startRad + sweepRad;
        Line(getPt(rInner, thEnd, -1.0f), getPt(rInner, thEnd,  1.0f), color, depthTest);
        Line(getPt(rOuter, thEnd, -1.0f), getPt(rOuter, thEnd,  1.0f), color, depthTest);
        Line(getPt(rInner, thEnd, -1.0f), getPt(rOuter, thEnd, -1.0f), color, depthTest);
        Line(getPt(rInner, thEnd,  1.0f), getPt(rOuter, thEnd,  1.0f), color, depthTest);
    }

    DebugDrawData DebugDraw::TakeLines()
    {
        DebugDrawData result;
        result.depthTestedLines = std::move(DepthTestedBuffer());
        result.alwaysOnTopLines = std::move(AlwaysOnTopBuffer());
        DepthTestedBuffer().clear();
        AlwaysOnTopBuffer().clear();
        return result;
    }

    void DebugDraw::SwapLines(DebugDrawData& out)
    {
        out.depthTestedLines.clear();
        out.alwaysOnTopLines.clear();
        out.depthTestedLines.swap(DepthTestedBuffer());
        out.alwaysOnTopLines.swap(AlwaysOnTopBuffer());
    }
}