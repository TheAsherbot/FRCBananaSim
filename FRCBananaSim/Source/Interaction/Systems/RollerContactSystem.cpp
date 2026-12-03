/**
 * @file RollerContactSystem.cpp
 * @brief Implementation of compliant roller contact, torque coupling, and native 200 Hz analytic ArcRamp/channel integration.
 */

#include "Interaction/Systems/RollerContactSystem.h"
#include "Interaction/Model/RollerBallContactModel.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/LinkFrame.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/JoltContext.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"

#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <vector>

namespace FRCBananaSim::Interaction::Systems
{
    using Components::GamePieceComponent;
    using Components::GamePieceState;
    using Robot::Mechanisms::Components::FlywheelComponent;
    using Robot::Mechanisms::Components::RollerComponent;
    using Physics::Components::ColliderComponent;
    using Physics::Components::ColliderRole;
    namespace ColliderRoleFlags = Physics::Components::ColliderRoleFlags;
    using Physics::Components::ColliderShape;
    using Physics::Components::RigidBodyComponent;
    using Model::RollerBallContactModel;
    using Model::RollerSpec;
    using Model::BallSpec;
    using Model::RollerKinematics;
    using Model::BallKinematics;

    namespace
    {
        constexpr double kPi = 3.14159265358979323846;
        constexpr double kTwoPi = 2.0 * kPi;

        double NormalizeAngleNear(double angle, double reference)
        {
            while (angle - reference > kPi)  angle -= kTwoPi;
            while (angle - reference < -kPi) angle += kTwoPi;
            return angle;
        }

        struct ActiveRoller
        {
            std::string name;
            RollerSpec spec;
            RollerKinematics kin;
            JPH::BodyID parentBodyID;
            FlywheelComponent* fw = nullptr;
        };

        struct ArcSpanSegment
        {
            double startRad = 0.0;
            double endRad = 0.0;
            double friction = 0.40;
            double restitution = 0.15;
            Core::ECS::Core::Entity linkEntity = Core::ECS::Core::invalidEntity;
            JPH::BodyID bodyID;
        };

        struct MergedArcInterval
        {
            double startRad = 0.0;
            double endRad = 0.0;
            double friction = 0.40;
            double restitution = 0.15;
            Core::ECS::Core::Entity linkEntity = Core::ECS::Core::invalidEntity;
            JPH::BodyID bodyID;
        };

        struct MergedArcTrack
        {
            glm::vec3 center{ 0.0f };
            glm::vec3 U{ 1.0f, 0.0f, 0.0f };
            glm::vec3 V{ 0.0f, 1.0f, 0.0f };
            glm::vec3 Axis{ 0.0f, 0.0f, 1.0f };
            double innerRadius = 0.0;
            double thickness = 0.00635;
            double minZ = 0.0;
            double maxZ = 0.0;
            std::vector<ArcSpanSegment> segments;
            std::vector<MergedArcInterval> intervals;
        };

        struct ArcWorldPrimitive
        {
            glm::vec3 center{ 0.0f };
            glm::vec3 U{ 1.0f, 0.0f, 0.0f };
            glm::vec3 V{ 0.0f, 1.0f, 0.0f };
            glm::vec3 Axis{ 0.0f, 0.0f, 1.0f };
            double radius = 0.0;
            double thickness = 0.00635;
            double width = 0.0;
            double startRad = 0.0;
            double sweepRad = 0.0;
            double friction = 0.40;
            double restitution = 0.15;
            Core::ECS::Core::Entity linkEntity = Core::ECS::Core::invalidEntity;
            JPH::BodyID bodyID;
        };

        void AppendArcPrimitiveIfActive(
            const Core::ECS::Core::Scene& scene,
            const Physics::JoltContext* joltCtx,
            const JPH::BodyInterface* bi,
            Core::ECS::Core::Entity entity,
            const RigidBodyComponent* rb,
            float arcRadius,
            float arcSweepAngleDeg,
            float arcStartAngleDeg,
            float arcWidth,
            float arcThickness,
            const glm::vec3& arcAxis,
            const glm::vec3& localOffset,
            const glm::quat& localRotation,
            uint32_t roleFlags,
            float arcFriction,
            float arcRestitution,
            std::vector<ArcWorldPrimitive>& out)
        {
            if (arcRadius <= 1e-4f || arcSweepAngleDeg <= 1e-4f || arcWidth <= 1e-4f)
            {
                return;
            }
            if ((roleFlags & (ColliderRoleFlags::IgnoreBall | ColliderRoleFlags::RollerHousing)) != 0u)
            {
                return;
            }

            // Build orthonormal basis identical to PhysicsSystem::AddArcRampToCompound
            glm::vec3 axisLocal = glm::length(arcAxis) > 1e-5f ? glm::normalize(arcAxis) : glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 ref = (std::abs(axisLocal.x) < 0.9f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 uLocal = glm::normalize(ref - glm::dot(ref, axisLocal) * axisLocal);
            glm::vec3 vLocal = glm::cross(axisLocal, uLocal);

            auto pose = Robot::LinkFrame::GetWorld(scene, entity, joltCtx);
            glm::quat qWorld = pose.rotation * localRotation;

            ArcWorldPrimitive prim;
            prim.center = pose.position + pose.rotation * localOffset;
            prim.U = glm::normalize(qWorld * uLocal);
            prim.V = glm::normalize(qWorld * vLocal);
            prim.Axis = glm::normalize(qWorld * axisLocal);
            prim.radius = static_cast<double>(arcRadius);
            prim.thickness = static_cast<double>(std::max(0.001f, arcThickness));
            prim.width = static_cast<double>(arcWidth);
            prim.startRad = static_cast<double>(glm::radians(arcStartAngleDeg));
            prim.sweepRad = static_cast<double>(glm::radians(arcSweepAngleDeg));

            if (arcFriction >= 0.0f)
            {
                prim.friction = static_cast<double>(arcFriction);
            }
            else if (rb)
            {
                prim.friction = static_cast<double>(rb->friction);
            }

            if (arcRestitution >= 0.0f)
            {
                prim.restitution = static_cast<double>(arcRestitution);
            }
            else if (rb)
            {
                prim.restitution = static_cast<double>(rb->restitution);
            }

            prim.linkEntity = entity;
            if (rb && !rb->bodyID.IsInvalid() && bi->IsAdded(rb->bodyID))
            {
                prim.bodyID = rb->bodyID;
            }

            out.push_back(prim);
        }

        std::vector<MergedArcTrack> BuildMergedArcTracks(const std::vector<ArcWorldPrimitive>& primitives)
        {
            std::vector<MergedArcTrack> tracks;
            std::vector<bool> consumed(primitives.size(), false);

            for (size_t i = 0; i < primitives.size(); ++i)
            {
                if (consumed[i]) continue;
                consumed[i] = true;

                const auto& seed = primitives[i];
                MergedArcTrack track;
                track.center = seed.center;
                track.U = seed.U;
                track.V = seed.V;
                track.Axis = seed.Axis;
                track.innerRadius = seed.radius;
                track.thickness = seed.thickness;
                track.minZ = -0.5 * seed.width;
                track.maxZ = +0.5 * seed.width;

                track.segments.push_back({
                    seed.startRad,
                    seed.startRad + seed.sweepRad,
                    seed.friction,
                    seed.restitution,
                    seed.linkEntity,
                    seed.bodyID
                });

                const double refMid = seed.startRad + 0.5 * seed.sweepRad;

                // Group co-planar, collinear-axis arcs with matching inner channel center & radius (e.g. Static_Hood + Moveing_Hood)
                for (size_t j = i + 1; j < primitives.size(); ++j)
                {
                    if (consumed[j]) continue;
                    const auto& cand = primitives[j];

                    double align = static_cast<double>(glm::dot(seed.Axis, cand.Axis));
                    if (std::abs(align) < 0.995) continue;
                    if (std::abs(cand.radius - seed.radius) > 0.004) continue;

                    glm::vec3 dC = cand.center - seed.center;
                    double axialOffset = static_cast<double>(glm::dot(dC, seed.Axis));
                    glm::vec3 radialOffset = dC - static_cast<float>(axialOffset) * seed.Axis;
                    if (glm::length(radialOffset) > 0.008f) continue;

                    double candMinZ = axialOffset - 0.5 * cand.width;
                    double candMaxZ = axialOffset + 0.5 * cand.width;
                    if (std::min(track.maxZ, candMaxZ) - std::max(track.minZ, candMinZ) < 0.005) continue;

                    consumed[j] = true;
                    track.minZ = std::min(track.minZ, candMinZ);
                    track.maxZ = std::max(track.maxZ, candMaxZ);
                    track.thickness = std::max(track.thickness, cand.thickness);

                    glm::vec3 pStart = static_cast<float>(std::cos(cand.startRad)) * cand.U +
                                       static_cast<float>(std::sin(cand.startRad)) * cand.V;
                    glm::vec3 pEnd = static_cast<float>(std::cos(cand.startRad + cand.sweepRad)) * cand.U +
                                     static_cast<float>(std::sin(cand.startRad + cand.sweepRad)) * cand.V;

                    double aStart = std::atan2(static_cast<double>(glm::dot(pStart, track.V)),
                                               static_cast<double>(glm::dot(pStart, track.U)));
                    double aEnd = std::atan2(static_cast<double>(glm::dot(pEnd, track.V)),
                                             static_cast<double>(glm::dot(pEnd, track.U)));

                    double segLo = (align >= 0.0) ? aStart : aEnd;
                    double segMid = NormalizeAngleNear(segLo + 0.5 * cand.sweepRad, refMid);
                    segLo = segMid - 0.5 * cand.sweepRad;

                    track.segments.push_back({
                        segLo,
                        segLo + cand.sweepRad,
                        cand.friction,
                        cand.restitution,
                        cand.linkEntity,
                        cand.bodyID
                    });
                }

                // Build unified contiguous angular intervals (union of overlapping / <= 3 deg touching arcs)
                std::vector<ArcSpanSegment> sorted = track.segments;
                std::sort(sorted.begin(), sorted.end(), [](const ArcSpanSegment& a, const ArcSpanSegment& b)
                {
                    return a.startRad < b.startRad;
                });

                for (const auto& s : sorted)
                {
                    if (track.intervals.empty() || s.startRad > track.intervals.back().endRad + 0.05)
                    {
                        track.intervals.push_back({ s.startRad, s.endRad, s.friction, s.restitution, s.linkEntity, s.bodyID });
                    }
                    else if (s.endRad > track.intervals.back().endRad)
                    {
                        track.intervals.back().endRad = s.endRad;
                        track.intervals.back().friction = 0.5 * (track.intervals.back().friction + s.friction);
                        track.intervals.back().restitution = 0.5 * (track.intervals.back().restitution + s.restitution);
                    }
                }

                tracks.push_back(std::move(track));
            }

            return tracks;
        }

        const ArcSpanSegment* FindOwningSegment(const MergedArcTrack& track, double thetaRaw)
        {
            for (const auto& seg : track.segments)
            {
                double mid = 0.5 * (seg.startRad + seg.endRad);
                double th = NormalizeAngleNear(thetaRaw, mid);
                if (th >= seg.startRad && th <= seg.endRad)
                {
                    return &seg;
                }
            }
            return track.segments.empty() ? nullptr : &track.segments[0];
        }
    }

    void RollerContactSystem::UpdateRollerContacts(Core::ECS::Core::Scene& scene, Robot::AssembledRobot& robot, double dt)
    {
        SIM_PROFILE_SCOPE("RollerContactSystem::UpdateRollerContacts");

        if (dt <= 1e-9)
        {
            return;
        }

        JPH::BodyInterface* bi = nullptr;
        Physics::JoltContext* joltCtx = nullptr;
        if (robot.physicsSystem && robot.physicsSystem->GetJoltContext().IsInitialized())
        {
            joltCtx = &robot.physicsSystem->GetJoltContext();
            bi = &joltCtx->GetBodyInterface();
            joltCtx->SetAnalyticArcRampsEnabled(true);
        }

        if (!bi)
        {
            return;
        }

        auto pieceEntities = scene.Query<GamePieceComponent>();
        if (pieceEntities.empty())
        {
            return;
        }

        // Clear per-tick telemetry and pending post-Jolt analytic state
        for (auto pEntity : pieceEntities)
        {
            if (auto* piece = scene.GetComponent<GamePieceComponent>(pEntity))
            {
                piece->currentCompressionM = 0.0;
                piece->currentNormalForceN = 0.0;
                piece->currentTractionForceN = 0.0;
                piece->hasAnalyticChannelState = false;
            }
        }

        // 1. Collect all active rollers (Declarative + Standalone Flywheel fallback)
        std::vector<ActiveRoller> activeRollers;
        std::unordered_set<Core::ECS::Core::Entity> processedFlywheelEntities;

        for (auto rEntity : scene.Query<RollerComponent>())
        {
            auto* roller = scene.GetComponent<RollerComponent>(rEntity);
            if (!roller) continue;

            FlywheelComponent* fw = nullptr;
            if (roller->driverEntity != Core::ECS::Core::invalidEntity && scene.IsEntityValid(roller->driverEntity))
            {
                fw = scene.GetComponent<FlywheelComponent>(roller->driverEntity);
                if (fw) processedFlywheelEntities.insert(roller->driverEntity);
            }
            else if (!roller->driverMechanism.empty())
            {
                auto mIt = robot.mechanismEntities.find(roller->driverMechanism);
                if (mIt != robot.mechanismEntities.end() && scene.IsEntityValid(mIt->second))
                {
                    fw = scene.GetComponent<FlywheelComponent>(mIt->second);
                    if (fw) processedFlywheelEntities.insert(mIt->second);
                }
            }

            Core::ECS::Core::Entity parentLink = roller->linkEntity != Core::ECS::Core::invalidEntity
                ? roller->linkEntity
                : (robot.chassisEntity != Core::ECS::Core::invalidEntity ? robot.chassisEntity : robot.rootLinkEntity);

            JPH::BodyID parentBodyID;
            if (parentLink != Core::ECS::Core::invalidEntity)
            {
                auto* parentRb = scene.GetComponent<RigidBodyComponent>(parentLink);
                if (parentRb && !parentRb->bodyID.IsInvalid() && bi->IsAdded(parentRb->bodyID))
                {
                    parentBodyID = parentRb->bodyID;
                }
            }

            auto rollerPose = Robot::LinkFrame::GetWorld(scene, parentLink, roller->centerLocalM, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), joltCtx);
            auto linkBasePose = Robot::LinkFrame::GetWorld(scene, parentLink, joltCtx);

            ActiveRoller ar;
            ar.name = roller->name;
            ar.spec.radiusM = roller->radiusM > 0.001 ? roller->radiusM : 0.0508;
            ar.spec.lengthM = roller->lengthM > 0.001 ? roller->lengthM : 0.460;
            ar.spec.complianceK = roller->complianceK;
            ar.spec.restitutionE = roller->restitutionE;
            ar.spec.frictionMu = roller->frictionMu;
            ar.spec.isRigidWheel = roller->rigid;

            ar.kin.center = rollerPose.position;
            glm::vec3 localAxis = glm::length(roller->axisLocal) > 1e-4f ? glm::normalize(roller->axisLocal) : glm::vec3(1.0f, 0.0f, 0.0f);
            ar.kin.axis = glm::normalize(linkBasePose.rotation * localAxis);
            double baseAngularVelocity = fw ? fw->angularVelocityRadPerSec : roller->angularVelocityRadPerSec;
            ar.kin.angularVelocityRadS = baseAngularVelocity * roller->speedRatio * (roller->inverted ? -1.0 : 1.0);
            ar.kin.linearVelocity = Robot::LinkFrame::GetPointVelocity(scene, parentLink, ar.kin.center, joltCtx);
            ar.parentBodyID = parentBodyID;
            ar.fw = fw;

            activeRollers.push_back(std::move(ar));
        }

        for (const auto& [mechName, mechEntity] : robot.mechanismEntities)
        {
            if (processedFlywheelEntities.find(mechEntity) != processedFlywheelEntities.end())
            {
                continue;
            }
            auto* fw = scene.GetComponent<FlywheelComponent>(mechEntity);
            if (!fw) continue;

            Core::ECS::Core::Entity parentLink = fw->parentEntity != Core::ECS::Core::invalidEntity
                ? fw->parentEntity
                : (robot.chassisEntity != Core::ECS::Core::invalidEntity ? robot.chassisEntity : robot.rootLinkEntity);

            JPH::BodyID parentBodyID;
            if (parentLink != Core::ECS::Core::invalidEntity)
            {
                auto* parentRb = scene.GetComponent<RigidBodyComponent>(parentLink);
                if (parentRb && !parentRb->bodyID.IsInvalid() && bi->IsAdded(parentRb->bodyID))
                {
                    parentBodyID = parentRb->bodyID;
                }
            }

            auto parentBasePose = Robot::LinkFrame::GetWorld(scene, parentLink, joltCtx);
            auto rollerPose = Robot::LinkFrame::GetWorld(scene, parentLink, fw->visualLocalOffset, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), joltCtx);

            ActiveRoller ar;
            ar.name = mechName;
            ar.spec.radiusM = fw->rollerRadiusM > 0.001 ? fw->rollerRadiusM : 0.0508;
            ar.spec.lengthM = fw->rollerLengthM > 0.001 ? fw->rollerLengthM : 0.300;
            ar.spec.complianceK = fw->rollerComplianceK;
            ar.spec.restitutionE = fw->rollerRestitutionE;
            ar.spec.frictionMu = fw->rollerFrictionMu;
            ar.spec.isRigidWheel = fw->isRigidWheel;

            ar.kin.center = rollerPose.position;
            glm::vec3 localAxis = glm::length(fw->spinAxis) > 1e-4f ? glm::normalize(fw->spinAxis) : glm::vec3(1.0f, 0.0f, 0.0f);
            ar.kin.axis = glm::normalize(parentBasePose.rotation * localAxis);
            ar.kin.angularVelocityRadS = fw->angularVelocityRadPerSec;
            ar.kin.linearVelocity = Robot::LinkFrame::GetPointVelocity(scene, parentLink, ar.kin.center, joltCtx);
            ar.parentBodyID = parentBodyID;
            ar.fw = fw;

            activeRollers.push_back(std::move(ar));
        }

        // 2. Collect all active ArcRamp collider primitives & merge co-planar contiguous curved tracks
        std::vector<ArcWorldPrimitive> arcPrimitives;
        for (auto colEntity : scene.Query<ColliderComponent>())
        {
            auto* col = scene.GetComponent<ColliderComponent>(colEntity);
            auto* rb = scene.GetComponent<RigidBodyComponent>(colEntity);
            if (!col) continue;

            if (col->shape == ColliderShape::ArcRamp)
            {
                AppendArcPrimitiveIfActive(scene, joltCtx, bi, colEntity, rb,
                    col->arcRadius, col->arcSweepAngleDeg, col->arcStartAngleDeg,
                    col->arcWidth, col->arcThickness, col->arcAxis,
                    col->localOffset, col->localRotation, col->GetEffectiveRoleFlags(),
                    col->arcFriction, col->arcRestitution, arcPrimitives);
            }
            for (const auto& sub : col->subColliders)
            {
                if (sub.shape == ColliderShape::ArcRamp)
                {
                    AppendArcPrimitiveIfActive(scene, joltCtx, bi, colEntity, rb,
                        sub.arcRadius, sub.arcSweepAngleDeg, sub.arcStartAngleDeg,
                        sub.arcWidth, sub.arcThickness, sub.arcAxis,
                        sub.localOffset, sub.localRotation, sub.GetEffectiveRoleFlags(),
                        sub.arcFriction, sub.arcRestitution, arcPrimitives);
                }
            }
        }

        std::vector<MergedArcTrack> arcTracks = BuildMergedArcTracks(arcPrimitives);
        JPH::Vec3 joltGrav = joltCtx->GetPhysicsSystem().GetGravity();
        glm::vec3 worldGravity(joltGrav.GetX(), joltGrav.GetY(), joltGrav.GetZ());

        // Track (ballIdx, rollerIdx) handled analytically so standard fallback does not double-apply forces
        std::vector<std::vector<bool>> rollerHandledForPiece(pieceEntities.size(), std::vector<bool>(activeRollers.size(), false));

            // 3. Evaluate Continuous 3D Compliant Merged Arc-Ramp & Paired Roller Channels per Spherical GamePiece
        for (size_t pIdx = 0; pIdx < pieceEntities.size(); ++pIdx)
        {
            auto pEntity = pieceEntities[pIdx];
            auto* piece = scene.GetComponent<GamePieceComponent>(pEntity);
            auto* pieceRb = scene.GetComponent<RigidBodyComponent>(pEntity);
            if (!piece) continue;

            bool isDisk = (piece->spec.innerRadiusM > 0.01 ||
                           piece->spec.name.find("Note") != std::string::npos ||
                           piece->spec.name.find("Disk") != std::string::npos) &&
                          (piece->spec.name.find("Ball") == std::string::npos &&
                           piece->spec.name.find("Sphere") == std::string::npos);
            if (isDisk || arcTracks.empty()) continue;

            JPH::BodyID ballBodyID = !piece->bodyID.IsInvalid() ? piece->bodyID
                : (pieceRb && !pieceRb->bodyID.IsInvalid() ? pieceRb->bodyID : JPH::BodyID());
            if (ballBodyID.IsInvalid() || !bi->IsAdded(ballBodyID)) continue;

            JPH::RVec3 jp = bi->GetPosition(ballBodyID);
            JPH::Vec3 jv = bi->GetLinearVelocity(ballBodyID);
            JPH::Vec3 ja = bi->GetAngularVelocity(ballBodyID);
            glm::dvec3 ballPos0(static_cast<double>(jp.GetX()), static_cast<double>(jp.GetY()), static_cast<double>(jp.GetZ()));
            glm::dvec3 ballVel0(static_cast<double>(jv.GetX()), static_cast<double>(jv.GetY()), static_cast<double>(jv.GetZ()));
            glm::dvec3 ballAngVel0(static_cast<double>(ja.GetX()), static_cast<double>(ja.GetY()), static_cast<double>(ja.GetZ()));

            BallSpec ballSpec;
            ballSpec.radiusM = piece->spec.outerRadiusM > 0.001 ? piece->spec.outerRadiusM : 0.0762;
            ballSpec.massKg = piece->spec.massKg > 0.001 ? piece->spec.massKg : 0.250;
            ballSpec.momentOfInertiaKgm2 = 0.4 * ballSpec.massKg * ballSpec.radiusM * ballSpec.radiusM;
            ballSpec.complianceK = piece->spec.complianceK > 1.0 ? piece->spec.complianceK : 35000.0;
            ballSpec.restitutionE = piece->spec.restitutionE;
            ballSpec.surfaceFriction = piece->spec.surfaceFriction;

            const double rBall = ballSpec.radiusM;
            const double mBall = ballSpec.massKg;
            const double IBall = std::max(1e-6, ballSpec.momentOfInertiaKgm2);
            const double sweepReach = glm::length(ballVel0) * dt + 0.04;

            // Collect ALL MergedArcTracks near the ball's swept path [0, dt] (handles multi-track / orthogonal Funnel+Hood handoff smoothly)
            std::vector<size_t> nearbyTracks;
            for (size_t tIdx = 0; tIdx < arcTracks.size(); ++tIdx)
            {
                const auto& track = arcTracks[tIdx];
                glm::dvec3 tCenter(track.center);
                glm::dvec3 tAxis(track.Axis);
                glm::dvec3 rel0 = ballPos0 - tCenter;
                double z = glm::dot(rel0, tAxis);
                if (z < track.minZ - rBall - sweepReach || z > track.maxZ + rBall + sweepReach) continue;

                glm::dvec3 radialVec = rel0 - tAxis * z;
                double rProj = glm::length(radialVec);
                double rLo = std::max(0.0, track.innerRadius - rBall - sweepReach);
                double rHi = track.innerRadius + track.thickness + rBall + sweepReach;
                if (rProj < rLo || rProj > rHi) continue;

                nearbyTracks.push_back(tIdx);
            }

            if (nearbyTracks.empty()) continue;

            // Collect ALL ActiveRollers near the ball over [0, dt]
            struct PairedRollerState
            {
                size_t rollerIdx = 0;
                double omegaW = 0.0;
                double invInertia = 0.0;
                double motorTorqueApprox = 0.0;
                double loadTorqueAccum = 0.0;
                glm::dvec3 reactionImpulseAccum{ 0.0 };
            };
            std::vector<PairedRollerState> paired;
            for (size_t rIdx = 0; rIdx < activeRollers.size(); ++rIdx)
            {
                const auto& r = activeRollers[rIdx];
                glm::dvec3 rc(r.kin.center);
                glm::dvec3 ra(r.kin.axis);
                glm::dvec3 relR = ballPos0 - rc;
                double sAx = glm::dot(relR, ra);
                double halfL = 0.5 * std::max(0.01, r.spec.lengthM);
                double sClamped = std::clamp(sAx, -halfL, halfL);
                double distR = glm::length(ballPos0 - (rc + ra * sClamped));
                if (distR > r.spec.radiusM + rBall + sweepReach) continue;

                PairedRollerState pr;
                pr.rollerIdx = rIdx;
                pr.omegaW = r.kin.angularVelocityRadS;
                if (r.fw)
                {
                    double effI = r.fw->totalRotationalInertiaKgm2 > 1e-6
                        ? r.fw->totalRotationalInertiaKgm2
                        : std::max(1e-4, r.fw->flywheelInertiaKgm2);
                    pr.invInertia = 1.0 / effI;
                    pr.motorTorqueApprox = r.fw->motorTorqueNm;
                }
                paired.push_back(pr);
                rollerHandledForPiece[pIdx][rIdx] = true;
            }

            // Continuous 3D analytic sub-stepping at native 200 Hz (no facet steps, no radial snapping, continuous end-cap chamfers)
            constexpr int kSubSteps = 24;
            const double h = dt / static_cast<double>(kSubSteps);
            const double gravFactor = pieceRb ? static_cast<double>(pieceRb->gravityFactor) : 1.0;
            const glm::dvec3 g3d(
                static_cast<double>(worldGravity.x) * gravFactor,
                static_cast<double>(worldGravity.y) * gravFactor,
                static_cast<double>(worldGravity.z) * gravFactor);

            glm::dvec3 p3d = ballPos0;
            glm::dvec3 v3d = ballVel0;
            glm::dvec3 w3d = ballAngVel0;

            bool touchedArcThisTick = false;
            double maxDeltaM = 0.0;
            double avgNormalForceN = 0.0;
            double avgTractionForceN = 0.0;
            double workJ = 0.0;

            struct ArcReactionAccum
            {
                JPH::BodyID bodyID;
                glm::dvec3 impulse{ 0.0 };
                glm::dvec3 contactSum{ 0.0 };
                double weight = 0.0;
            };
            std::vector<ArcReactionAccum> arcReactions;
            Core::ECS::Core::Entity primaryTrackEntity = Core::ECS::Core::invalidEntity;
            glm::vec3 primaryTrackAxis{ 0.0f };
            bool multipleTrackAxes = false;

            for (int k = 0; k < kSubSteps; ++k)
            {
                glm::dvec3 forceSum(0.0);
                glm::dvec3 torqueSum(0.0);

                // 1) All nearby rollers (arbitrary 3D orientation & off-circle gap deltaW)
                for (auto& pr : paired)
                {
                    const auto& r = activeRollers[pr.rollerIdx];
                    glm::dvec3 rc(r.kin.center);
                    glm::dvec3 ra(r.kin.axis);
                    glm::dvec3 rVel(r.kin.linearVelocity);
                    glm::dvec3 relR = p3d - rc;
                    double halfL = 0.5 * std::max(0.01, r.spec.lengthM);
                    double sClamped = std::clamp(glm::dot(relR, ra), -halfL, halfL);
                    glm::dvec3 closestAxisPt = rc + ra * sClamped;
                    glm::dvec3 dW = p3d - closestAxisPt;
                    double distW = glm::length(dW);
                    double deltaW = (r.spec.radiusM + rBall) - distW;
                    if (deltaW <= 1e-7)
                    {
                        pr.omegaW += pr.motorTorqueApprox * pr.invInertia * h;
                        continue;
                    }

                    glm::dvec3 nW = (distW > 1e-7) ? (dW / distW) : glm::dvec3(0.0, 1.0, 0.0);
                    double compRate = -glm::dot(v3d - rVel, nW);

                    double kEff = RollerBallContactModel::CalculateEffectiveStiffness(
                        ballSpec.complianceK, r.spec.complianceK, r.spec.isRigidWheel);
                    double eEff = r.spec.isRigidWheel
                        ? ballSpec.restitutionE
                        : std::min(ballSpec.restitutionE, r.spec.restitutionE);
                    double vApp = std::max(std::abs(pr.omegaW * r.spec.radiusM), 0.50);
                    double fn = RollerBallContactModel::CalculateHuntCrossleyNormalForce(
                        deltaW, compRate, kEff, eEff, vApp);

                    glm::dvec3 vWheelSurf = rVel + glm::cross(ra * pr.omegaW, nW * r.spec.radiusM);
                    glm::dvec3 vBallSurf = v3d + glm::cross(w3d, -nW * rBall);
                    glm::dvec3 vSlip = vWheelSurf - vBallSurf;
                    glm::dvec3 vSlipTan = vSlip - nW * glm::dot(vSlip, nW);
                    double slipSpeed = glm::length(vSlipTan);

                    double muEff = std::min(r.spec.frictionMu > 0.01 ? r.spec.frictionMu : 0.70,
                                            ballSpec.surfaceFriction > 0.01 ? ballSpec.surfaceFriction : 0.65);
                    glm::dvec3 ft(0.0);
                    double ftMag = 0.0;
                    if (slipSpeed > 1e-5 && fn > 1e-6)
                    {
                        ftMag = muEff * fn * std::tanh(slipSpeed / 0.05);
                        ft = (vSlipTan / slipSpeed) * ftMag;
                    }

                    glm::dvec3 fRoller = nW * fn + ft;
                    forceSum += fRoller;
                    torqueSum += glm::cross(-nW * rBall, ft);

                    double loadTorque = glm::dot(glm::cross(nW * r.spec.radiusM, ft), ra);
                    pr.loadTorqueAccum += loadTorque / static_cast<double>(kSubSteps);
                    pr.reactionImpulseAccum -= fRoller * h;
                    pr.omegaW += (pr.motorTorqueApprox - loadTorque) * pr.invInertia * h;

                    maxDeltaM = std::max(maxDeltaM, deltaW);
                    avgNormalForceN += fn / static_cast<double>(kSubSteps);
                    avgTractionForceN += ftMag / static_cast<double>(kSubSteps);
                    workJ += ftMag * slipSpeed * h;
                }

                // 2) All nearby MergedArcTracks using smooth compliant Hunt-Crossley annular shells + rounded end-caps
                for (size_t tIdx : nearbyTracks)
                {
                    const auto& track = arcTracks[tIdx];
                    glm::dvec3 tCenter(track.center);
                    glm::dvec3 tU(track.U);
                    glm::dvec3 tV(track.V);
                    glm::dvec3 tAxis(track.Axis);

                    glm::dvec3 rel = p3d - tCenter;
                    double z = glm::dot(rel, tAxis);
                    double zClamped = std::clamp(z, track.minZ, track.maxZ);
                    double dz = z - zClamped;

                    glm::dvec2 p2d(glm::dot(rel, tU), glm::dot(rel, tV));
                    double th = std::atan2(p2d.y, p2d.x);
                    const double rCapFull = 0.5 * track.thickness;
                    const double Rmid = track.innerRadius + rCapFull;
                    const double rFillet = std::min(0.0025, rCapFull);

                    // Pick deepest contacting point across merged intervals of this track
                    double bestDelta = -1e9;
                    double bestTh = 0.0;
                    const MergedArcInterval* bestInterval = nullptr;
                    glm::dvec3 bestD3d(0.0);
                    double bestDist = 0.0;
                    bool bestIsInnerConcave = false;

                    for (const auto& interval : track.intervals)
                    {
                        double mid = 0.5 * (interval.startRad + interval.endRad);
                        double thN = NormalizeAngleNear(th, mid);
                        if (thN >= interval.startRad && thN <= interval.endRad)
                        {
                            glm::dvec2 rHat(std::cos(thN), std::sin(thN));
                            bool isInner = (glm::dot(p2d, rHat) <= Rmid);
                            double rWall = isInner ? (track.innerRadius + rFillet) : (track.innerRadius + track.thickness - rFillet);
                            glm::dvec2 q2d = rHat * rWall;
                            glm::dvec2 d2d = p2d - q2d;
                            glm::dvec3 d3d = tU * d2d.x + tV * d2d.y + tAxis * dz;
                            double dist = glm::length(d3d);
                            double deltaArc = (rBall + rFillet) - dist;
                            if (deltaArc > bestDelta)
                            {
                                bestDelta = deltaArc;
                                bestTh = thN;
                                bestInterval = &interval;
                                bestD3d = d3d;
                                bestDist = dist;
                                bestIsInnerConcave = isInner;
                            }
                        }
                        else
                        {
                            double thEdge = (thN < interval.startRad) ? interval.startRad : interval.endRad;
                            glm::dvec2 rHatEdge(std::cos(thEdge), std::sin(thEdge));
                            double rProj = std::clamp(glm::dot(p2d, rHatEdge),
                                                      track.innerRadius + rFillet,
                                                      track.innerRadius + track.thickness - rFillet);
                            glm::dvec2 q2d = rHatEdge * rProj;
                            glm::dvec2 d2d = p2d - q2d;
                            glm::dvec3 d3d = tU * d2d.x + tV * d2d.y + tAxis * dz;
                            double dist = glm::length(d3d);
                            double deltaArc = (rBall + rFillet) - dist;
                            if (deltaArc > bestDelta)
                            {
                                bestDelta = deltaArc;
                                bestTh = thEdge;
                                bestInterval = &interval;
                                bestD3d = d3d;
                                bestDist = dist;
                                bestIsInnerConcave = false;
                            }
                        }
                    }

                    if (!bestInterval || bestDelta <= 1e-7) continue;

                    touchedArcThisTick = true;
                    glm::dvec3 nWall = (bestDist > 1e-7) ? (bestD3d / bestDist) : (-tU * std::cos(bestTh) - tV * std::sin(bestTh));

                    const auto* seg = FindOwningSegment(track, bestTh);
                    const double arcFric = seg ? seg->friction : bestInterval->friction;
                    const double arcRest = seg ? seg->restitution : bestInterval->restitution;
                    const Core::ECS::Core::Entity wallEnt = seg ? seg->linkEntity : bestInterval->linkEntity;
                    const JPH::BodyID wallBody = seg ? seg->bodyID : bestInterval->bodyID;

                    if (primaryTrackEntity == Core::ECS::Core::invalidEntity)
                    {
                        primaryTrackEntity = wallEnt;
                        primaryTrackAxis = track.Axis;
                    }
                    else if (std::abs(glm::dot(primaryTrackAxis, track.Axis)) < 0.96f)
                    {
                        multipleTrackAxes = true;
                    }

                    glm::dvec3 contactWorld = p3d - nWall * rBall;
                    glm::vec3 cwFloat(static_cast<float>(contactWorld.x), static_cast<float>(contactWorld.y), static_cast<float>(contactWorld.z));
                    glm::dvec3 vWall(Robot::LinkFrame::GetPointVelocity(scene, wallEnt, cwFloat, joltCtx));

                    double compRateArc = -glm::dot(v3d - vWall, nWall);
                    double eArc = std::min(ballSpec.restitutionE, arcRest);
                    double vAppArc = std::max(glm::length(v3d - vWall), 0.50);

                    // Hertz conformal stiffening: concave channel walls conform to a broader contact patch than a flat/convex roller
                    double kArcEff = ballSpec.complianceK;
                    if (bestIsInnerConcave && track.innerRadius > rBall * 1.05)
                    {
                        double rStarRatio = track.innerRadius / (track.innerRadius - rBall);
                        kArcEff *= std::clamp(std::sqrt(rStarRatio), 1.0, 2.5);
                    }
                    double fnArc = RollerBallContactModel::CalculateHuntCrossleyNormalForce(
                        bestDelta, compRateArc, kArcEff, eArc, vAppArc);

                    glm::dvec3 vBallSurf = v3d + glm::cross(w3d, -nWall * rBall);
                    glm::dvec3 vSlipArc = vWall - vBallSurf;
                    glm::dvec3 vSlipTan = vSlipArc - nWall * glm::dot(vSlipArc, nWall);
                    double slipSpeed = glm::length(vSlipTan);

                    double muWall = std::min(arcFric > 0.01 ? arcFric : 0.40,
                                             ballSpec.surfaceFriction > 0.01 ? ballSpec.surfaceFriction : 0.65);
                    glm::dvec3 ftArc(0.0);
                    double ftArcMag = 0.0;
                    if (slipSpeed > 1e-5 && fnArc > 1e-6)
                    {
                        ftArcMag = muWall * fnArc * std::tanh(slipSpeed / 0.05);
                        ftArc = (vSlipTan / slipSpeed) * ftArcMag;
                    }

                    glm::dvec3 fArc = nWall * fnArc + ftArc;
                    forceSum += fArc;
                    torqueSum += glm::cross(-nWall * rBall, ftArc);

                    if (!wallBody.IsInvalid())
                    {
                        bool found = false;
                        for (auto& rec : arcReactions)
                        {
                            if (rec.bodyID == wallBody)
                            {
                                rec.impulse -= fArc * h;
                                rec.contactSum += contactWorld * (fnArc * h);
                                rec.weight += fnArc * h;
                                found = true;
                                break;
                            }
                        }
                        if (!found)
                        {
                            arcReactions.push_back({ wallBody, -fArc * h, contactWorld * (fnArc * h), fnArc * h });
                        }
                    }

                    maxDeltaM = std::max(maxDeltaM, bestDelta);
                }

                // Symplectic Euler advance over micro-step h
                v3d += (g3d + forceSum / mBall) * h;
                p3d += v3d * h;
                w3d += (torqueSum / IBall) * h;
            }

            if (!touchedArcThisTick && maxDeltaM <= 1e-7)
            {
                // Ball neither touched any smooth arc nor any paired roller during the step; leave Jolt + fallback untouched
                std::fill(rollerHandledForPiece[pIdx].begin(), rollerHandledForPiece[pIdx].end(), false);
                continue;
            }

            // Set Jolt pre-step secant velocity so Jolt arrives smoothly at p3d while cheek plates/ball-ball collisions remain active
            glm::dvec3 secantD = (p3d - ballPos0) / dt;
            glm::vec3 secantVel = glm::vec3(static_cast<float>(secantD.x), static_cast<float>(secantD.y), static_cast<float>(secantD.z))
                - worldGravity * static_cast<float>(dt * gravFactor);
            bi->SetLinearVelocity(ballBodyID, JPH::Vec3(secantVel.x, secantVel.y, secantVel.z));
            bi->SetAngularVelocity(ballBodyID, JPH::Vec3(
                static_cast<float>(w3d.x),
                static_cast<float>(w3d.y),
                static_cast<float>(w3d.z)));
            bi->ActivateBody(ballBodyID);

            piece->hasAnalyticChannelState = true;
            piece->analyticExpectedPos = glm::vec3(static_cast<float>(p3d.x), static_cast<float>(p3d.y), static_cast<float>(p3d.z));
            piece->analyticEndVel = glm::vec3(static_cast<float>(v3d.x), static_cast<float>(v3d.y), static_cast<float>(v3d.z));
            piece->analyticEndAngularVel = glm::vec3(static_cast<float>(w3d.x), static_cast<float>(w3d.y), static_cast<float>(w3d.z));
            piece->analyticPlaneAxis = primaryTrackAxis;
            piece->hasSinglePlaneAxis = (primaryTrackEntity != Core::ECS::Core::invalidEntity && !multipleTrackAxes);

            // Apply Newton-Third-Law forces to paired flywheel/mechanism axles and arc wall link bodies
            for (const auto& pr : paired)
            {
                const auto& r = activeRollers[pr.rollerIdx];
                if (r.fw)
                {
                    r.fw->externalLoadTorqueNm += pr.loadTorqueAccum;
                }
                if (!r.parentBodyID.IsInvalid() && bi->GetMotionType(r.parentBodyID) == JPH::EMotionType::Dynamic)
                {
                    glm::vec3 avgForce = glm::vec3(pr.reactionImpulseAccum / dt);
                    bi->AddForce(r.parentBodyID,
                        JPH::Vec3(avgForce.x, avgForce.y, avgForce.z),
                        JPH::RVec3(r.kin.center.x, r.kin.center.y, r.kin.center.z));
                }
            }
            for (const auto& rec : arcReactions)
            {
                if (bi->GetMotionType(rec.bodyID) == JPH::EMotionType::Dynamic && glm::length(rec.impulse) > 1e-7)
                {
                    glm::vec3 avgArcForce = glm::vec3(rec.impulse / dt);
                    glm::dvec3 cp = rec.weight > 1e-9 ? (rec.contactSum / rec.weight) : ballPos0;
                    bi->AddForce(rec.bodyID,
                        JPH::Vec3(avgArcForce.x, avgArcForce.y, avgArcForce.z),
                        JPH::RVec3(static_cast<float>(cp.x), static_cast<float>(cp.y), static_cast<float>(cp.z)));
                }
            }

            piece->currentCompressionM = std::max(piece->currentCompressionM, maxDeltaM);
            piece->currentNormalForceN += avgNormalForceN;
            piece->currentTractionForceN += avgTractionForceN;
            piece->cumulativeWorkJ += workJ;
        }

        // 4. Evaluate remaining un-paired roller contacts with standard RollerBallContactModel
        for (size_t rIdx = 0; rIdx < activeRollers.size(); ++rIdx)
        {
            const auto& ar = activeRollers[rIdx];
            for (size_t pIdx = 0; pIdx < pieceEntities.size(); ++pIdx)
            {
                if (rollerHandledForPiece[pIdx][rIdx]) continue;

                auto pEntity = pieceEntities[pIdx];
                auto* piece = scene.GetComponent<GamePieceComponent>(pEntity);
                auto* pieceRb = scene.GetComponent<RigidBodyComponent>(pEntity);
                if (!piece) continue;

                JPH::BodyID ballBodyID = !piece->bodyID.IsInvalid() ? piece->bodyID
                    : (pieceRb && !pieceRb->bodyID.IsInvalid() ? pieceRb->bodyID : JPH::BodyID());
                if (ballBodyID.IsInvalid() || !bi->IsAdded(ballBodyID)) continue;

                JPH::RVec3 jp = bi->GetPosition(ballBodyID);
                JPH::Vec3 jv = bi->GetLinearVelocity(ballBodyID);
                JPH::Vec3 ja = bi->GetAngularVelocity(ballBodyID);
                JPH::Quat jq = bi->GetRotation(ballBodyID);

                Model::ContactResponse resp;
                bool isDisk = (piece->spec.innerRadiusM > 0.01 ||
                               piece->spec.name.find("Note") != std::string::npos ||
                               piece->spec.name.find("Disk") != std::string::npos) &&
                              (piece->spec.name.find("Ball") == std::string::npos &&
                               piece->spec.name.find("Sphere") == std::string::npos);

                if (isDisk)
                {
                    Model::DiskSpec diskSpec;
                    diskSpec.outerRadiusM = piece->spec.outerRadiusM > 0.001 ? piece->spec.outerRadiusM : 0.1778;
                    diskSpec.innerRadiusM = piece->spec.innerRadiusM > 0.001 ? piece->spec.innerRadiusM : 0.1270;
                    diskSpec.thicknessM = piece->spec.thicknessM > 0.001 ? piece->spec.thicknessM : 0.0508;
                    diskSpec.massKg = piece->spec.massKg > 0.001 ? piece->spec.massKg : 0.235;
                    diskSpec.complianceK = piece->spec.complianceK > 1.0 ? piece->spec.complianceK : 35000.0;
                    diskSpec.restitutionE = piece->spec.restitutionE;
                    diskSpec.surfaceFriction = piece->spec.surfaceFriction;

                    Model::DiskKinematics diskKin;
                    diskKin.position = glm::vec3(static_cast<float>(jp.GetX()), static_cast<float>(jp.GetY()), static_cast<float>(jp.GetZ()));
                    glm::quat qDisk(jq.GetW(), jq.GetX(), jq.GetY(), jq.GetZ());
                    diskKin.planeNormal = qDisk * glm::vec3(0.0f, 1.0f, 0.0f);
                    diskKin.linearVelocity = glm::vec3(jv.GetX(), jv.GetY(), jv.GetZ());
                    diskKin.angularVelocity = glm::vec3(ja.GetX(), ja.GetY(), ja.GetZ());

                    resp = RollerBallContactModel::EvaluateDiskContact(ar.spec, diskSpec, ar.kin, diskKin);
                }
                else
                {
                    BallSpec ballSpec;
                    ballSpec.radiusM = piece->spec.outerRadiusM > 0.001 ? piece->spec.outerRadiusM : 0.080;
                    ballSpec.massKg = piece->spec.massKg > 0.001 ? piece->spec.massKg : 0.235;
                    ballSpec.complianceK = piece->spec.complianceK > 1.0 ? piece->spec.complianceK : 35000.0;
                    ballSpec.restitutionE = piece->spec.restitutionE;
                    ballSpec.surfaceFriction = piece->spec.surfaceFriction;

                    BallKinematics ballKin;
                    ballKin.position = glm::vec3(static_cast<float>(jp.GetX()), static_cast<float>(jp.GetY()), static_cast<float>(jp.GetZ()));
                    ballKin.linearVelocity = glm::vec3(jv.GetX(), jv.GetY(), jv.GetZ());
                    ballKin.angularVelocity = glm::vec3(ja.GetX(), ja.GetY(), ja.GetZ());

                    resp = RollerBallContactModel::EvaluateContact(ar.spec, ballSpec, ar.kin, ballKin);
                }

                if (resp.hasContact)
                {
                    bi->AddForce(ballBodyID,
                        JPH::Vec3(resp.forceOnBallN.x, resp.forceOnBallN.y, resp.forceOnBallN.z),
                        JPH::RVec3(resp.contactPointWorld.x, resp.contactPointWorld.y, resp.contactPointWorld.z));
                    bi->AddTorque(ballBodyID,
                        JPH::Vec3(resp.torqueOnBallNm.x, resp.torqueOnBallNm.y, resp.torqueOnBallNm.z));
                    bi->ActivateBody(ballBodyID);

                    if (!ar.parentBodyID.IsInvalid() && bi->GetMotionType(ar.parentBodyID) == JPH::EMotionType::Dynamic)
                    {
                        bi->AddForce(ar.parentBodyID,
                            JPH::Vec3(resp.forceOnRollerAxleN.x, resp.forceOnRollerAxleN.y, resp.forceOnRollerAxleN.z),
                            JPH::RVec3(resp.axleBearingPointWorld.x, resp.axleBearingPointWorld.y, resp.axleBearingPointWorld.z));
                    }

                    if (ar.fw)
                    {
                        ar.fw->externalLoadTorqueNm += resp.loadTorqueOnMotorNm;
                    }

                    piece->currentCompressionM = std::max(piece->currentCompressionM, resp.penetrationM);
                    piece->currentNormalForceN += resp.normalForceN;
                    piece->currentTractionForceN += resp.tractionForceN;
                    piece->cumulativeWorkJ += resp.slipPowerW * dt;
                }
            }
        }
    }

    void RollerContactSystem::FinalizeAnalyticContacts(Core::ECS::Core::Scene& scene, Robot::AssembledRobot& robot)
    {
        if (!robot.physicsSystem || !robot.physicsSystem->GetJoltContext().IsInitialized())
        {
            return;
        }
        auto& bi = robot.physicsSystem->GetJoltContext().GetBodyInterface();

        for (auto pEntity : scene.Query<GamePieceComponent>())
        {
            auto* piece = scene.GetComponent<GamePieceComponent>(pEntity);
            if (!piece || !piece->hasAnalyticChannelState) continue;
            piece->hasAnalyticChannelState = false;

            auto* pieceRb = scene.GetComponent<RigidBodyComponent>(pEntity);
            JPH::BodyID ballBodyID = !piece->bodyID.IsInvalid() ? piece->bodyID
                : (pieceRb && !pieceRb->bodyID.IsInvalid() ? pieceRb->bodyID : JPH::BodyID());
            if (ballBodyID.IsInvalid() || !bi.IsAdded(ballBodyID)) continue;

            JPH::RVec3 jpPost = bi.GetPosition(ballBodyID);
            glm::vec3 postPos(static_cast<float>(jpPost.GetX()), static_cast<float>(jpPost.GetY()), static_cast<float>(jpPost.GetZ()));
            glm::vec3 dPos = postPos - piece->analyticExpectedPos;

            if (piece->hasSinglePlaneAxis)
            {
                glm::vec3 dPosPlane = dPos - piece->analyticPlaneAxis * glm::dot(dPos, piece->analyticPlaneAxis);
                if (glm::length(dPosPlane) < 0.008f)
                {
                    JPH::Vec3 jvPost = bi.GetLinearVelocity(ballBodyID);
                    JPH::Vec3 jaPost = bi.GetAngularVelocity(ballBodyID);
                    glm::vec3 postVel(jvPost.GetX(), jvPost.GetY(), jvPost.GetZ());
                    glm::vec3 postAng(jaPost.GetX(), jaPost.GetY(), jaPost.GetZ());

                    glm::vec3 endVelPlane = piece->analyticEndVel - piece->analyticPlaneAxis * glm::dot(piece->analyticEndVel, piece->analyticPlaneAxis);
                    glm::vec3 axialVel = piece->analyticPlaneAxis * glm::dot(postVel, piece->analyticPlaneAxis);
                    glm::vec3 finalVel = endVelPlane + axialVel;

                    // Preserve Jolt cheek-plate friction off-axis spin if Jolt deflected along axis
                    float axialDefl = std::abs(glm::dot(dPos, piece->analyticPlaneAxis));
                    glm::vec3 finalAng = (axialDefl > 0.0003f)
                        ? ((postAng - piece->analyticPlaneAxis * glm::dot(postAng, piece->analyticPlaneAxis))
                           + piece->analyticPlaneAxis * glm::dot(piece->analyticEndAngularVel, piece->analyticPlaneAxis))
                        : piece->analyticEndAngularVel;

                    bi.SetLinearVelocity(ballBodyID, JPH::Vec3(finalVel.x, finalVel.y, finalVel.z));
                    bi.SetAngularVelocity(ballBodyID, JPH::Vec3(finalAng.x, finalAng.y, finalAng.z));

                    if (pieceRb)
                    {
                        pieceRb->linearVelocity = finalVel;
                        pieceRb->angularVelocity = finalAng;
                    }
                }
            }
            else if (glm::length(dPos) < 0.008f)
            {
                bi.SetLinearVelocity(ballBodyID, JPH::Vec3(piece->analyticEndVel.x, piece->analyticEndVel.y, piece->analyticEndVel.z));
                bi.SetAngularVelocity(ballBodyID, JPH::Vec3(piece->analyticEndAngularVel.x, piece->analyticEndAngularVel.y, piece->analyticEndAngularVel.z));
                if (pieceRb)
                {
                    pieceRb->linearVelocity = piece->analyticEndVel;
                    pieceRb->angularVelocity = piece->analyticEndAngularVel;
                }
            }
        }
    }
}

