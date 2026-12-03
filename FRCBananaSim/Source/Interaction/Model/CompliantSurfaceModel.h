/**
 * @file CompliantSurfaceModel.h
 * @brief Mathematical model for compliant contact between a planar guide/hood and a spherical game piece.
 */

#pragma once

#include <glm/vec3.hpp>
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Interaction::Model
{
    struct CompliantSurfaceSpec
    {
        double stiffnessK = 50000.0;          ///< Guide surface compliance (N/m^1.5).
        double restitutionE = 0.25;           ///< Restitution coefficient.
        double frictionMu = 0.10;             ///< Low-friction guide coefficient (e.g. UHMW, polycarbonate).
        glm::vec2 halfExtentsM = { 0.25, 0.25 }; ///< Half width and half length of rectangular guide plate (m).
    };

    struct CompliantSurfaceKinematics
    {
        glm::vec3 center = { 0.0f, 0.0f, 0.0f };         ///< Center of the guide plate in world coordinates.
        glm::vec3 normal = { 0.0f, -1.0f, 0.0f };        ///< Outward unit normal of the surface pointing toward the ball.
        glm::quat rotation = { 1.0f, 0.0f, 0.0f, 0.0f }; ///< Orientation of the guide plate.
        glm::vec3 linearVelocity = { 0.0f, 0.0f, 0.0f }; ///< Velocity of the surface in world coordinates.
    };

    struct SurfaceContactResponse
    {
        bool hasContact = false;
        double penetrationM = 0.0;
        double compressionRateMPerS = 0.0;
        double normalForceN = 0.0;
        double frictionForceN = 0.0;

        glm::vec3 contactPointWorld = { 0.0f, 0.0f, 0.0f };
        glm::vec3 contactNormalWorld = { 0.0f, 1.0f, 0.0f };

        glm::vec3 forceOnBallN = { 0.0f, 0.0f, 0.0f };
        glm::vec3 torqueOnBallNm = { 0.0f, 0.0f, 0.0f };

        glm::vec3 forceOnGuideN = { 0.0f, 0.0f, 0.0f };
    };

    class CompliantSurfaceModel
    {
    public:
        static double CalculateEffectiveStiffness(double kBall, double kSurface);

        static SurfaceContactResponse EvaluateContact(
            const CompliantSurfaceSpec& surface,
            double ballRadiusM,
            double ballStiffnessK,
            double ballRestitutionE,
            double ballFrictionMu,
            const CompliantSurfaceKinematics& surfaceKin,
            const glm::vec3& ballPos,
            const glm::vec3& ballLinearVel,
            const glm::vec3& ballAngularVel);
    };
}
