/**
 * @file CompliantSurfaceModel.cpp
 * @brief Implementation of compliant contact dynamics between planar guides and game pieces.
 */

#include "Interaction/Model/CompliantSurfaceModel.h"
#include <glm/glm.hpp>
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Interaction::Model
{
    double CompliantSurfaceModel::CalculateEffectiveStiffness(double kBall, double kSurface)
    {
        double kb = std::max(10.0, kBall);
        double ks = std::max(10.0, kSurface);
        return (kb * ks) / (kb + ks);
    }

    SurfaceContactResponse CompliantSurfaceModel::EvaluateContact(
        const CompliantSurfaceSpec& surface,
        double ballRadiusM,
        double ballStiffnessK,
        double ballRestitutionE,
        double ballFrictionMu,
        const CompliantSurfaceKinematics& surfaceKin,
        const glm::vec3& ballPos,
        const glm::vec3& ballLinearVel,
        const glm::vec3& ballAngularVel)
    {
        SurfaceContactResponse resp;
        resp.hasContact = false;

        glm::vec3 n = glm::length(surfaceKin.normal) > 1e-4f ? glm::normalize(surfaceKin.normal) : glm::vec3(0.0f, -1.0f, 0.0f);

        // Distance from surface plane to ball center along outward normal
        glm::vec3 delta = ballPos - surfaceKin.center;
        double distAlongNormal = glm::dot(delta, n);

        // Bounding box check in tangent plane
        glm::vec3 tangentOffset = delta - n * static_cast<float>(distAlongNormal);
        // Approximate planar bounds check
        if (surface.halfExtentsM.x > 0.001 && surface.halfExtentsM.y > 0.001)
        {
            float maxR = std::max(surface.halfExtentsM.x, surface.halfExtentsM.y) + static_cast<float>(ballRadiusM);
            if (glm::length(tangentOffset) > maxR * 1.5f)
            {
                return resp; // Far out of lateral bounds
            }
        }

        // Penetration occurs when distAlongNormal < ballRadiusM
        double penetration = ballRadiusM - distAlongNormal;
        if (penetration <= 1e-7)
        {
            return resp; // No contact
        }

        resp.hasContact = true;
        resp.penetrationM = penetration;
        resp.contactNormalWorld = n;
        resp.contactPointWorld = ballPos - n * static_cast<float>(ballRadiusM - 0.5 * penetration);

        // Relative velocity at contact point
        glm::vec3 rBallContact = -n * static_cast<float>(ballRadiusM);
        glm::vec3 vBallSurf = ballLinearVel + glm::cross(ballAngularVel, rBallContact);
        glm::vec3 vRel = surfaceKin.linearVelocity - vBallSurf;

        double compressionRate = -glm::dot(ballLinearVel - surfaceKin.linearVelocity, n);
        resp.compressionRateMPerS = compressionRate;

        // Hunt-Crossley normal force with series compliance
        double kEff = CalculateEffectiveStiffness(ballStiffnessK, surface.stiffnessK);
        double eEff = std::min(ballRestitutionE, surface.restitutionE);
        double vApp = std::max(static_cast<double>(glm::length(vRel)), 0.50);
        double alpha = (1.5 * (1.0 - eEff)) / vApp;
        double damping = 1.0 + alpha * compressionRate;
        double fn = (damping > 0.0) ? (kEff * std::pow(penetration, 1.5) * damping) : 0.0;
        fn = std::max(0.0, fn);
        resp.normalForceN = fn;

        // Tangential friction
        glm::vec3 vSlipTan = vRel - n * glm::dot(vRel, n);
        float slipSpeed = glm::length(vSlipTan);
        double muEff = std::min(surface.frictionMu > 0.01 ? surface.frictionMu : 0.10,
                                ballFrictionMu > 0.01 ? ballFrictionMu : 0.65);

        glm::vec3 ft(0.0f);
        if (slipSpeed > 1e-5f && fn > 1e-6)
        {
            double ftMag = muEff * fn * std::tanh(static_cast<double>(slipSpeed) / 0.05);
            ft = (vSlipTan / slipSpeed) * static_cast<float>(ftMag);
            resp.frictionForceN = ftMag;
        }

        // Action on ball: normal + friction
        resp.forceOnBallN = n * static_cast<float>(fn) + ft;
        resp.torqueOnBallNm = glm::cross(rBallContact, ft);

        // Equal and opposite reaction on guide
        resp.forceOnGuideN = -resp.forceOnBallN;

        return resp;
    }
}
