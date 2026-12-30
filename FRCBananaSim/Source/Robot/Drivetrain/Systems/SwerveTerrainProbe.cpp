/**
 * @file SwerveTerrainProbe.cpp
 * @brief Implementation of Jolt CollideShape terrain query provider.
 */

#include "Robot/Drivetrain/Systems/SwerveTerrainProbe.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Telemetry/SliceProfileStats.h"

#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <glm/geometric.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace FRCBananaSim::Robot::Drivetrain::Systems
{
    namespace
    {
        class StaticObjectLayerFilter : public JPH::ObjectLayerFilter
        {
        public:
            bool ShouldCollide(JPH::ObjectLayer inLayer) const override
            {
                return inLayer == Physics::ObjectLayers::NonMoving ||
                    inLayer == Physics::ObjectLayers::Ground;
            }
        };

        class StaticBroadPhaseLayerFilter : public JPH::BroadPhaseLayerFilter
        {
        public:
            bool ShouldCollide(JPH::BroadPhaseLayer inLayer) const override
            {
                return inLayer == Physics::BroadPhaseLayers::NonMoving;
            }
        };
    }

    SwerveTerrainProbe::SwerveTerrainProbe(Physics::JoltContext& joltContext,
        double nominalRadius, double nominalWidth, JPH::BodyID ignoredBody)
        : context(joltContext),
        ignoredBodyID(ignoredBody),
        maxSeparationDistance(0.005f),
        cachedRadius(nominalRadius),
        cachedWidth(nominalWidth)
    {
        // JPH::CylinderShape is oriented along vertical Y: top at +halfHeight, bottom at -halfHeight
        JPH::CylinderShapeSettings shapeSettings(
            static_cast<float>(nominalWidth * 0.5),
            static_cast<float>(nominalRadius),
            0.0f // Zero convex radius for exact mathematical cylinder profile
        );

        auto result = shapeSettings.Create();
        if (result.IsValid())
        {
            wheelShape = result.Get();
        }
    }

    void SwerveTerrainProbe::SetIgnoredBody(JPH::BodyID bodyID)
    {
        ignoredBodyID = bodyID;
    }

    void SwerveTerrainProbe::SetMaxSeparationDistance(float separationDistance)
    {
        maxSeparationDistance = separationDistance;
    }

    Model::WheelContactProbe SwerveTerrainProbe::QueryWheelContact(const glm::vec3& hubPosition,
        double wheelRadius, double wheelWidth) const
    {
        return QueryWheelContactOriented(hubPosition, wheelRadius, wheelWidth, glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
    }

    Model::WheelContactProbe SwerveTerrainProbe::QueryWheelContactOriented(const glm::vec3& hubPosition,
        double wheelRadius, double wheelWidth, const glm::quat& wheelOrientation) const
    {
        SIM_PROFILE_SCOPE("SwerveTerrainProbe::QueryWheelContact");

        Model::WheelContactProbe probe;
        probe.surfaceNormal = glm::vec3(0.0f, 0.0f, 1.0f);
        probe.contactPoint = hubPosition - glm::vec3(0.0f, 0.0f, static_cast<float>(wheelRadius));
        probe.penetrationDepth = 0.0;
        probe.hasContact = false;

        if (!context.IsInitialized() || !wheelShape)
        {
            return probe;
        }

        // Canonical coordinate conversion NWU -> Jolt Engine (+X Right, +Y Up, +Z Forward):
        glm::vec3 engHubPos = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(hubPosition);
        JPH::RVec3 joltHubPos(
            static_cast<double>(engHubPos.x),
            static_cast<double>(engHubPos.y),
            static_cast<double>(engHubPos.z)
        );

        // In Jolt, CylinderShape axis is along Y (+Y Up).
        // When wheelOrientation is NWU identity (+X Forward, +Y Left, +Z Up),
        // rotate -90 deg around Engine Z so cylinder axis lies along +X Right (wheel axle).
        constexpr float halfSqrt2 = 0.70710678f;
        const JPH::Quat localAxleRot(0.0f, 0.0f, -halfSqrt2, halfSqrt2);
        const glm::dquat engWheelQ = Schema::RobotSchemaLoader::ConvertNWUQuatToEngine(
            glm::dquat(wheelOrientation.w, wheelOrientation.x, wheelOrientation.y, wheelOrientation.z));
        const JPH::Quat worldWheelQ(
            static_cast<float>(engWheelQ.x),
            static_cast<float>(engWheelQ.y),
            static_cast<float>(engWheelQ.z),
            static_cast<float>(engWheelQ.w));
        JPH::Quat joltWheelRot = (worldWheelQ * localAxleRot).Normalized();

        JPH::RMat44 queryTransform = JPH::RMat44::sRotationTranslation(joltWheelRot, joltHubPos);

        JPH::CollideShapeSettings settings;
        settings.mMaxSeparationDistance = maxSeparationDistance;
        settings.mActiveEdgeMode = JPH::EActiveEdgeMode::CollideOnlyWithActive;

        static const StaticBroadPhaseLayerFilter broadphaseFilter;
        static const StaticObjectLayerFilter objectFilter;
        static const JPH::BodyFilter defaultBodyFilter;
        const JPH::IgnoreSingleBodyFilter ignoredBodyFilter(ignoredBodyID);
        const JPH::BodyFilter& activeBodyFilter = ignoredBodyID.IsInvalid() ? defaultBodyFilter : static_cast<const JPH::BodyFilter&>(ignoredBodyFilter);

        auto& collector = collectorScratch_;
        collector.Reset();

        {
            const bool prof = Telemetry::SliceProfiler::IsEnabled();
            auto& profStats = Telemetry::SliceProfiler::Mutable();
            if (prof) ++profStats.swerveTerrainProbeCalls;
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.swerveTerrainProbeNs);
            context.GetPhysicsSystem().GetNarrowPhaseQueryNoLock().CollideShape(
                wheelShape.GetPtr(),
                JPH::Vec3::sReplicate(1.0f),
                queryTransform,
                settings,
                joltHubPos,
                collector,
                broadphaseFilter,
                objectFilter,
                activeBodyFilter
            );
        }

        if (!collector.mHits.empty())
        {
            // Outward normal of static geometry pushing the wheel out is -mPenetrationAxis.
            // Reject vertical walls, posts, and downward-facing overhangs (Y < 0.20 in Engine
            // frame, i.e., steeper than ~78.5 deg from horizontal) instead of flipping negative-Y
            // normals inward into walls. Curbs (e.g., 3.34 cm edge with Y ~ 0.34) still pass.
            constexpr float kMinGroundNormalY = 0.20f;
            auto tryExtractNormalNWU = [](const JPH::CollideShapeResult& hit, glm::vec3& outNormalNWU) -> bool
            {
                JPH::Vec3 groundNormalEng = -hit.mPenetrationAxis.NormalizedOr(JPH::Vec3(0.0f, 1.0f, 0.0f));
                if (groundNormalEng.GetY() < kMinGroundNormalY)
                {
                    return false;
                }
                glm::vec3 engNormal(groundNormalEng.GetX(), groundNormalEng.GetY(), groundNormalEng.GetZ());
                glm::vec3 normalNWU = Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(engNormal);
                float len = glm::length(normalNWU);
                outNormalNWU = (len > 1e-5f) ? (normalNWU / len) : glm::vec3(0.0f, 0.0f, 1.0f);
                return true;
            };

            const size_t hitCount = collector.mHits.size();
            std::array<glm::vec3, 16> stackNormals;
            std::array<uint8_t, 16> stackValid;
            std::vector<glm::vec3> heapNormals;
            std::vector<uint8_t> heapValid;
            if (hitCount > stackNormals.size())
            {
                heapNormals.resize(hitCount);
                heapValid.resize(hitCount);
            }
            glm::vec3* hitNormals = (hitCount <= stackNormals.size()) ? stackNormals.data() : heapNormals.data();
            uint8_t* hitValid = (hitCount <= stackValid.size()) ? stackValid.data() : heapValid.data();

            glm::vec3 weightedNormal(0.0f);
            glm::vec3 firstPositiveNormal(0.0f, 0.0f, 1.0f);
            bool hasPositive = false;
            double bestSepDepth = -1e9;
            glm::vec3 bestSepNormal(0.0f, 0.0f, 1.0f);

            for (size_t idx = 0; idx < hitCount; ++idx)
            {
                const auto& hit = collector.mHits[idx];
                const double depth = static_cast<double>(hit.mPenetrationDepth);
                glm::vec3 normalNWU(0.0f, 0.0f, 1.0f);
                if (!tryExtractNormalNWU(hit, normalNWU))
                {
                    hitValid[idx] = 0;
                    continue;
                }
                hitValid[idx] = 1;
                hitNormals[idx] = normalNWU;
                if (depth > 1e-6)
                {
                    if (!hasPositive)
                    {
                        firstPositiveNormal = normalNWU;
                        hasPositive = true;
                    }
                    weightedNormal += static_cast<float>(depth) * normalNWU;
                }
                if (depth > bestSepDepth)
                {
                    bestSepDepth = depth;
                    bestSepNormal = normalNWU;
                }
            }

            if (hasPositive)
            {
                float wLen = glm::length(weightedNormal);
                glm::vec3 blendedNormal = (wLen > 1e-5f) ? (weightedNormal / wLen) : firstPositiveNormal;
                double effectiveDepth = 0.0;
                for (size_t idx = 0; idx < hitCount; ++idx)
                {
                    if (!hitValid[idx]) continue;
                    const double depth = static_cast<double>(collector.mHits[idx].mPenetrationDepth);
                    if (depth > 1e-6)
                    {
                        double proj = depth * std::max(0.0, static_cast<double>(glm::dot(hitNormals[idx], blendedNormal)));
                        effectiveDepth = std::max(effectiveDepth, proj);
                    }
                }

                probe.surfaceNormal = blendedNormal;
                probe.penetrationDepth = effectiveDepth;
                probe.hasContact = (effectiveDepth > 0.0);
                probe.contactPoint = hubPosition - blendedNormal * static_cast<float>(wheelRadius - effectiveDepth);
            }
            else if (bestSepDepth > -1e8)
            {
                probe.surfaceNormal = bestSepNormal;
                probe.penetrationDepth = bestSepDepth;
                probe.hasContact = false;
                probe.contactPoint = hubPosition - bestSepNormal * static_cast<float>(wheelRadius - bestSepDepth);
            }
        }

        return probe;
    }
}