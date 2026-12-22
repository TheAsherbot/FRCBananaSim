/**
 * @file DebugDraw.h
 * @brief Immediate-mode 3D wireframe debug visualization queue.
 */

#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <vector>

namespace FRCBananaSim::Utils
{
    /**
     * @struct DebugLineVertex
     * @brief A single colored endpoint of a debug line segment.
     */
    struct DebugLineVertex
    {
        glm::vec3 position; ///< World-space vertex position.
        glm::vec3 color;    ///< Linear RGB vertex color.
    };

    /**
     * @struct DebugDrawData
     * @brief Drained debug line buffers separated by depth-testing behavior.
     */
    struct DebugDrawData
    {
        std::vector<DebugLineVertex> depthTestedLines; ///< Lines occluded by 3D scene geometry.
        std::vector<DebugLineVertex> alwaysOnTopLines;  ///< Overlay lines rendered on top of everything.
    };

    /**
     * @class DebugDraw
     * @brief Static queue for submitting immediate-mode diagnostic geometry.
     *
     * Provides graphics-agnostic geometry collection for lines, wireframe boxes,
     * and spheres, drained each frame by the active Renderer.
     */
    class DebugDraw
    {
    public:
        /**
         * @brief Queues a 3D line segment between two points.
         * @param a World-space starting coordinate.
         * @param b World-space ending coordinate.
         * @param color Line RGB color.
         * @param depthTest True if occluded by depth buffer; false for overlay rendering.
         */
        static void Line(const glm::vec3& a, const glm::vec3& b, const glm::vec3& color, bool depthTest = true);

        /**
         * @brief Queues a wireframe axis-aligned bounding box (12 edges).
         * @param center World-space center point.
         * @param halfExtents Half-dimensions along X, Y, Z.
         * @param color Wireframe RGB color.
         * @param depthTest True if occluded by depth buffer; false for overlay rendering.
         */
        static void Box(const glm::vec3& center, const glm::vec3& halfExtents, const glm::vec3& color, bool depthTest = true);

        /**
         * @brief Queues an oriented wireframe box (12 edges).
         * @param center World-space center point.
         * @param orientation 3D rotation quaternion.
         * @param halfExtents Half-dimensions along X, Y, Z.
         * @param color Wireframe RGB color.
         * @param depthTest True if occluded by depth buffer; false for overlay rendering.
         */
        static void OrientedBox(const glm::vec3& center, const glm::quat& orientation, const glm::vec3& halfExtents, const glm::vec3& color, bool depthTest = true);

        /**
         * @brief Queues a wireframe arced ramp ribbon with inner, outer, and cross-rib segments.
         * @param center World-space origin of the arc cylinder axis.
         * @param orientation Orientation quaternion of the arc.
         * @param radius Arc inner radius in meters.
         * @param sweepAngleDeg Angular sweep span in degrees.
         * @param startAngleDeg Starting angle in degrees.
         * @param width Extrusion width along the cylinder axis.
         * @param thickness Material thickness of the ramp plate.
         * @param axis Local cylinder axis vector.
         * @param color Wireframe RGB color.
         * @param segments Number of subdivisions along the arc (default: 16).
         * @param depthTest True if occluded by depth buffer.
         */
        static void ArcRamp(const glm::vec3& center, const glm::quat& orientation,
                            float radius, float sweepAngleDeg, float startAngleDeg,
                            float width, float thickness, const glm::vec3& axis,
                            const glm::vec3& color, int segments = 16, bool depthTest = true);

        /**
         * @brief Queues a wireframe sphere drawn as three orthogonal great-circle rings.
         * @param center World-space center point.
         * @param radius Sphere radius.
         * @param color Wireframe RGB color.
         * @param segments Vertex resolution per circle ring (default: 16).
         * @param depthTest True if occluded by depth buffer; false for overlay rendering.
         */
        static void Sphere(const glm::vec3& center, float radius, const glm::vec3& color, int segments = 16, bool depthTest = true);

        /**
         * @brief Queues an oriented wireframe cylinder drawn as a series of circular rings and vertical lines.
         * @param center World-space center point.
         * @param orientation 3D rotation quaternion.
         * @param radius Cylinder radius.
         * @param halfHeight Half-height along local Y axis.
         * @param color Wireframe RGB color.
         * @param segments Vertex resolution per circle ring (default: 16).
         * @param depthTest True if occluded by depth buffer; false for overlay rendering.
         */
        static void Cylinder(const glm::vec3& center, const glm::quat& orientation, float radius, float halfHeight, const glm::vec3& color, int segments = 16, bool depthTest = true);

        /**
         * @brief Queues a wireframe cylinder drawn as a series of circular rings and vertical lines.
         * @param center World-space center point.
         * @param radius Cylinder radius.
         * @param halfHeight Half-height along the Y-axis.
         * @param color Wireframe RGB color.
         * @param segments Vertex resolution per circle ring (default: 16).
         * @param depthTest True if occluded by depth buffer; false for overlay rendering.
         */
        static void Cylinder(const glm::vec3& center, float radius, float halfHeight, const glm::vec3& color, int segments = 16, bool depthTest = true);

        /**
         * @brief Queues a wireframe convex hull from an array of local vertex points.
         * @param center World-space origin.
         * @param orientation Orientation quaternion.
         * @param points Local-space vertices forming the convex hull.
         * @param color Wireframe RGB color.
         * @param depthTest True if occluded by depth buffer; false for overlay rendering.
         */
        static void ConvexHull(const glm::vec3& center, const glm::quat& orientation, const std::vector<glm::vec3>& points, const glm::vec3& color, bool depthTest = true);

        /**
         * @brief Drains and clears all queued debug lines for GPU submission.
         * @note Dedicated to Renderer only; calling elsewhere steals line data.
         * @return Populated DebugDrawData structure containing accumulated segments.
         */
        static DebugDrawData TakeLines();
        static void SwapLines(DebugDrawData& out);
    };
}