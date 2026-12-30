/**
 * @file CompositeMassComponent.h
 * @brief Component holding dynamic composite mass, center of mass, and inertia tensor for a robot mechanism hierarchy.
 */

#pragma once

#include "Core/ECS/Core/Entity.h"
#include <glm/vec3.hpp>
#include <glm/mat3x3.hpp>
#include <vector>

namespace FRCBananaSim::Robot::Mechanisms::Components
{
    /**
     * @struct CompositeMassComponent
     * @brief Aggregated mass properties tracking the chassis and articulating mechanism links.
     */
    struct CompositeMassComponent
    {
        Core::ECS::Core::Entity chassisEntity = Core::ECS::Core::invalidEntity; ///< Root chassis entity.
        std::vector<Core::ECS::Core::Entity> mechanismLinks;                   ///< Dynamic links articulating relative to chassis.

        // Runtime aggregated properties in WPILib NWU frame (+X Forward, +Y Left, +Z Up)
        double totalMassKg = 0.0;
        glm::vec3 compositeCenterOfMassNWU = { 0.0f, 0.0f, 0.0f };
        glm::mat3 compositeInertiaTensorNWU = glm::mat3(1.0f);

        // Runtime aggregated properties in Engine frame (+X Right/Left, +Y Up, +Z Forward)
        glm::vec3 compositeCenterOfMassEngine = { 0.0f, 0.0f, 0.0f };
        glm::mat3 compositeInertiaTensorEngine = glm::mat3(1.0f);

        // Last composite mass/inertia pushed into the Jolt chassis body
        // (see CompositeMassSystem). Cached so the body is only touched
        // when the values actually move. Deliberately NOT written back
        // into the chassis RigidBodyComponent: that mass is the root
        // link's own contribution to the composite sum, and overwriting
        // it would double-count every mechanism link.
        double appliedJoltMassKg = 0.0;
        glm::mat3 appliedJoltInertiaEngine = glm::mat3(0.0f);
        glm::vec3 appliedJoltComEngine = { 0.0f, 0.0f, 0.0f };
        bool hasAppliedJoltCom = false;
    };

    /** Inertia tensor about a point offset from the composite CG, via the
     * parallel-axis theorem: I_point = I_cg + m * (|d|^2 I - d d^T) with
     * d = cg - point. The Jolt chassis body's shape COM sits at the root
     * link's COM, not the composite CG, so its inertia must be expressed
     * about that point for contact impulses to produce the same angular
     * response the analytic plant computes about the composite CG. */
    inline glm::dmat3 InertiaAboutPoint(const glm::dmat3& inertiaAboutCg,
                                        double massKg,
                                        const glm::dvec3& cg,
                                        const glm::dvec3& point)
    {
        const glm::dvec3 d = cg - point;
        const double dSq = glm::dot(d, d);
        glm::dmat3 parallel(
            massKg * (dSq - d.x * d.x), -massKg * d.x * d.y, -massKg * d.x * d.z,
            -massKg * d.x * d.y, massKg * (dSq - d.y * d.y), -massKg * d.y * d.z,
            -massKg * d.x * d.z, -massKg * d.y * d.z, massKg * (dSq - d.z * d.z));
        return inertiaAboutCg + parallel;
    }
}