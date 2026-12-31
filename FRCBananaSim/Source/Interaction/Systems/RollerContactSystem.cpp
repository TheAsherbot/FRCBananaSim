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
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace FRCBananaSim::Interaction::Systems
{
    using Components::GamePieceComponent;
    using Components::GamePieceState;
    using Robot::Mechanisms::Components::FlywheelComponent;
    using Robot::Mechanisms::Components::RollerComponent;
    using Physics::Components::ColliderComponent;
    namespace ColliderRoleFlags = Physics::Components::ColliderRoleFlags;
    using Physics::Components::ColliderShape;
    using Physics::Components::RigidBodyComponent;
    using Model::RollerBallContactModel;
    using Model::RollerSpec;
    using Model::BallSpec;
    using Model::RollerKinematics;
    using Model::BallKinematics;

    struct ActiveRoller
    {
        RollerSpec spec;
        RollerKinematics kin;
        glm::dvec3 axisD{ 0.0, 0.0, 1.0 };
        double baseRadiusM = 0.0508;
        double maxDiameterExpansionM = 0.0;
        double expansionRefRpm = 1500.0;
        double coreRadiusM = 0.0;
        double velMagMps = 0.0;
        double halfLengthM = 0.05;
        double toFlywheelScale = 1.0;
        JPH::BodyID parentBodyID;
        JPH::BodyID reactionBodyID;
        FlywheelComponent* fw = nullptr;
    };

    struct SubstepMotorDrive
    {
        bool active = false;
        double jMech = 1e-4;
        double toFlywheelScale = 1.0;
        double stallTorqueCmdNm = 0.0;
        double electricalDamping = 0.0;
        double statorTorqueLimitNm = 1e12;
        double coulombFrictionNm = 0.0;
        double viscousDampingNms = 0.0;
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

    struct NearbyPiece
    {
        Core::ECS::Core::Entity entity = Core::ECS::Core::invalidEntity;
        GamePieceComponent* piece = nullptr;
        RigidBodyComponent* rb = nullptr;
        JPH::BodyID bodyID;
        JPH::RVec3 pos{0, 0, 0};
        JPH::Vec3 vel{0, 0, 0};
        JPH::Vec3 angVel{0, 0, 0};
        JPH::Quat rot{JPH::Quat::sIdentity()};
        bool isDisk = false;
    };

    struct PairedRollerState
    {
        size_t rollerIdx = 0;
        double omegaW = 0.0;
        double invInertia = 0.0;
        SubstepMotorDrive motorDrive;
        double loadTorqueAccum = 0.0;
        glm::dvec3 reactionImpulseAccum{ 0.0 };
        glm::dvec3 reactionContactSum{ 0.0 };
        double reactionContactWeight = 0.0;
    };

    struct ArcReactionAccum
    {
        JPH::BodyID bodyID;
        glm::dvec3 impulse{ 0.0 };
        glm::dvec3 contactSum{ 0.0 };
        double weight = 0.0;
    };

    struct SubRollerState
    {
        size_t rollerIdx = 0;
        double omegaW = 0.0;
        double invInertia = 0.0;
        SubstepMotorDrive motorDrive;
        double loadTorqueSum = 0.0;
        glm::dvec3 reactionForceSum{ 0.0 };
        glm::dvec3 reactionContactSum{ 0.0 };
        double reactionContactWeight = 0.0;
        bool hadContact = false;
        Model::RollerBallContactModel::PreparedRollerBall prepared;
    };

    struct CachedLinkKin
    {
        Core::ECS::Core::Entity entity = Core::ECS::Core::invalidEntity;
        JPH::BodyID bodyID;
        JPH::BodyID reactionBodyID;
        glm::vec3 pos{ 0.0f };
        glm::vec3 comPos{ 0.0f };
        glm::quat rot{ 1.0f, 0.0f, 0.0f, 0.0f };
        glm::vec3 linVel{ 0.0f };
        glm::vec3 angVel{ 0.0f };
    };

    struct RollerContactScratch
    {
        std::size_t cachedOwnedCount = 0;
        std::vector<Core::ECS::Core::Entity> cachedRollerEntities;
        std::vector<Core::ECS::Core::Entity> cachedArcColliderEntities;
        bool chassisRoiValid = false;
        glm::vec3 chassisRoiExtent{ 0.0f };
        std::string lastPieceSpecName;
        bool lastPieceSpecIsDisk = false;
        std::vector<CachedLinkKin> linkCache;
        std::vector<ActiveRoller> activeRollers;
        std::vector<ArcWorldPrimitive> arcPrimitives;
        std::vector<MergedArcTrack> arcTracks;
        std::vector<std::uint8_t> consumedPrimitives;
        std::vector<ArcSpanSegment> sortedSegments;
        std::vector<NearbyPiece> nearbyPieces;
        std::vector<std::uint8_t> rollerHandled;
        std::vector<size_t> nearbyTracks;
        std::vector<PairedRollerState> paired;
        std::vector<ArcReactionAccum> arcReactions;
        std::vector<SubRollerState> candRollers;
        std::vector<JPH::BodyID> broadPhaseHits;
        std::vector<Core::ECS::Core::Entity> touchedEntities;
    };

    struct ScenePieceSummary
    {
        bool hasAnyPieces = true;
        bool hasCustomPieces = true;
        bool anyAnalyticChannelSet = false;
        bool layoutDirty = true;
        std::size_t lastPieceCount = static_cast<std::size_t>(-1);
        std::vector<Core::ECS::Core::Entity> touchedEntities;
    };

    std::mutex& SceneSummaryMutex()
    {
        static std::mutex m;
        return m;
    }

    std::unordered_map<const Core::ECS::Core::Scene*, ScenePieceSummary>& SceneSummaries()
    {
        static std::unordered_map<const Core::ECS::Core::Scene*, ScenePieceSummary> map;
        return map;
    }

    ScenePieceSummary GetSceneSummary(const Core::ECS::Core::Scene* scene)
    {
        std::lock_guard<std::mutex> lock(SceneSummaryMutex());
        auto it = SceneSummaries().find(scene);
        if (it == SceneSummaries().end()) return ScenePieceSummary{};
        ScenePieceSummary copy;
        copy.hasAnyPieces = it->second.hasAnyPieces;
        copy.hasCustomPieces = it->second.hasCustomPieces;
        copy.anyAnalyticChannelSet = it->second.anyAnalyticChannelSet;
        copy.layoutDirty = it->second.layoutDirty;
        copy.lastPieceCount = it->second.lastPieceCount;
        return copy;
    }

    void FlushSummaryTouches(const Core::ECS::Core::Scene* scene,
        const std::vector<Core::ECS::Core::Entity>& touched,
        bool analyticActive)
    {
        if (touched.empty() && !analyticActive) return;
        std::lock_guard<std::mutex> lock(SceneSummaryMutex());
        auto& s = SceneSummaries()[scene];
        if (analyticActive)
            s.anyAnalyticChannelSet = true;
        for (Core::ECS::Core::Entity e : touched)
            s.touchedEntities.push_back(e);
    }

    class GamePieceBpFilter final : public JPH::BroadPhaseLayerFilter
    {
    public:
        bool ShouldCollide(JPH::BroadPhaseLayer inLayer) const override
        {
            return inLayer == Physics::BroadPhaseLayers::Moving;
        }
    };

    class GamePieceOlFilter final : public JPH::ObjectLayerFilter
    {
    public:
        bool ShouldCollide(JPH::ObjectLayer inLayer) const override
        {
            return inLayer == Physics::ObjectLayers::GamePiece;
        }
    };

    class GamePieceBodyCollector final : public JPH::CollideShapeBodyCollector
    {
    public:
        explicit GamePieceBodyCollector(std::vector<JPH::BodyID>& outHits) : hits(outHits) {}
        void AddHit(const JPH::BodyID& inResult) override { hits.push_back(inResult); }
        std::vector<JPH::BodyID>& hits;
    };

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

        template <typename GetLinkKinFn>
        void AppendArcPrimitiveIfActive(
            const GetLinkKinFn& getLinkKin,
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

            const CachedLinkKin& lk = getLinkKin(entity);
            glm::quat qWorld = lk.rot * localRotation;

            ArcWorldPrimitive prim;
            prim.center = lk.pos + lk.rot * localOffset;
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
            prim.bodyID = lk.bodyID;

            out.push_back(prim);
        }

        void BuildMergedArcTracks(
            const std::vector<ArcWorldPrimitive>& primitives,
            std::vector<MergedArcTrack>& outTracks,
            size_t& outTrackCount,
            std::vector<std::uint8_t>& consumed,
            std::vector<ArcSpanSegment>& sorted)
        {
            outTrackCount = 0;
            consumed.assign(primitives.size(), 0);

            for (size_t i = 0; i < primitives.size(); ++i)
            {
                if (consumed[i]) continue;
                consumed[i] = 1;

                const auto& seed = primitives[i];
                if (outTrackCount >= outTracks.size())
                {
                    outTracks.emplace_back();
                }
                MergedArcTrack& track = outTracks[outTrackCount++];
                track.segments.clear();
                track.intervals.clear();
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

                    consumed[j] = 1;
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
                sorted.assign(track.segments.begin(), track.segments.end());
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
            }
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

        SubstepMotorDrive BuildSubstepMotorDrive(const FlywheelComponent* fw, double toFlywheelScale)
        {
            SubstepMotorDrive d;
            if (!fw) return d;
            d.active = true;
            d.toFlywheelScale = (std::abs(toFlywheelScale) > 1e-6) ? toFlywheelScale : 1.0;

            const uint32_t mc = std::max<uint32_t>(1u, fw->motorCount);
            const double nf = static_cast<double>(mc);
            const double G = fw->motorModel.GetGearRatio();
            const double effI = (fw->totalRotationalInertiaKgm2 > 1e-6)
                ? fw->totalRotationalInertiaKgm2
                : std::max(1e-4, fw->flywheelInertiaKgm2 + fw->motorModel.GetRotorInertia() * nf * G * G);
            d.jMech = std::max(1e-6, effI);

            const double vApplied = fw->commandedVoltage;
            const double vNom = std::max(1e-3, fw->motorModel.GetNominalVoltage());
            const double eta = fw->motorModel.GetGearboxEfficiency();
            const double kt = fw->motorModel.GetTorqueConstantKt();
            const double ke = fw->motorModel.GetBackEmfConstantKe();
            const double res = std::max(1e-6, fw->motorModel.GetResistance());

            d.stallTorqueCmdNm = G * eta * (fw->motorModel.GetStallTorque() * nf) * (vApplied / vNom);
            const bool dActive = (fw->brakeMode || std::abs(vApplied) > 1e-3);
            d.electricalDamping = dActive ? ((kt * ke * G * G * eta * nf) / res) : 0.0;
            d.statorTorqueLimitNm = std::isfinite(fw->statorCurrentLimitA)
                ? (G * eta * kt * std::max(0.0, fw->statorCurrentLimitA))
                : 1e12;
            d.coulombFrictionNm = std::max(0.0, fw->coulombFrictionNm);
            d.viscousDampingNms = std::max(0.0, fw->viscousDampingNms);
            return d;
        }

        double StepSubstepRollerOmega(const SubstepMotorDrive& d, double omegaW, double loadTorqueRollerNm, double h)
        {
            if (!d.active) return omegaW;
            double omegaMech = omegaW / d.toFlywheelScale;
            const double loadTauMech = loadTorqueRollerNm * d.toFlywheelScale;

            double stallCmd = d.stallTorqueCmdNm;
            double dElec = d.electricalDamping;
            const double natural = stallCmd - dElec * omegaMech;
            if (std::abs(natural) > d.statorTorqueLimitNm)
            {
                stallCmd = std::clamp(natural, -d.statorTorqueLimitNm, d.statorTorqueLimitNm);
                dElec = 0.0;
            }

            const double elecDenom = 1.0 + ((dElec * h) / d.jMech);
            const double tauMotor = (stallCmd - (dElec * omegaMech)) / elecDenom;
            const double viscDenom = 1.0 + ((d.viscousDampingNms * h) / d.jMech);
            omegaMech = (omegaMech + ((tauMotor - loadTauMech) * h / d.jMech)) / viscDenom;

            if (d.coulombFrictionNm > 1e-7)
            {
                const double dvCoul = (d.coulombFrictionNm * h) / d.jMech;
                if (std::abs(omegaMech) <= dvCoul)
                    omegaMech = 0.0;
                else
                    omegaMech -= (omegaMech > 0.0 ? 1.0 : -1.0) * dvCoul;
            }
            return omegaMech * d.toFlywheelScale;
        }

        bool EnforceRollerCoreGuard(
            const ActiveRoller& ar,
            double rEff,
            double rBall,
            double mBall,
            double IBall,
            double muEff,
            double eEff,
            double invInertiaRoller,
            double h,
            const glm::dvec3& rCenter,
            const glm::dvec3& pPrev,
            glm::dvec3& p3d,
            glm::dvec3& v3d,
            glm::dvec3& w3d,
            double& omegaW,
            double& outTotalPenM,
            double& outLoadTauDelta,
            glm::dvec3& outReactForce,
            glm::dvec3& outReactPoint)
        {
            const glm::dvec3 d0 = p3d - rCenter;
            const double s = glm::dot(d0, ar.axisD);
            if (std::abs(s) > ar.halfLengthM) return false;

            const glm::dvec3 axisPt = rCenter + ar.axisD * s;
            const glm::dvec3 dPerp = p3d - axisPt;
            const double dist = glm::length(dPerp);

            const double coreRadius = ar.spec.isRigidWheel ? rEff : ar.coreRadiusM;
            const double minCoreDist = ar.spec.isRigidWheel
                ? (rEff + 0.15 * rBall)
                : (coreRadius + 0.25 * rBall);
            if (dist >= minCoreDist) return false;

            glm::dvec3 nCore;
            if (dist > 1e-7)
            {
                nCore = dPerp / dist;
            }
            else
            {
                const glm::dvec3 prevOff = pPrev - axisPt;
                const glm::dvec3 prevPerp = prevOff - ar.axisD * glm::dot(prevOff, ar.axisD);
                const double prevLen = glm::length(prevPerp);
                if (prevLen > 1e-7)
                {
                    nCore = prevPerp / prevLen;
                }
                else
                {
                    const glm::dvec3 arb = std::abs(ar.axisD.y) < 0.9 ? glm::dvec3(0.0, 1.0, 0.0) : glm::dvec3(0.0, 0.0, 1.0);
                    nCore = glm::normalize(glm::cross(ar.axisD, arb));
                }
            }

            const double corePen = minCoreDist - dist;
            // Use outer effective roller radius rEff for surface velocity & traction lever arm:
            // the compliant outer tread grips the ball at rEff, not at the inner coreRadius (~0.45*rEff),
            // which otherwise reverses slip and brakes fast-moving balls during deep compression.
            const double tractionR = rEff;
            p3d = axisPt + nCore * minCoreDist;
            outTotalPenM = std::max(0.0, (rEff + rBall) - minCoreDist + corePen);
            outLoadTauDelta = 0.0;
            outReactForce = glm::dvec3(0.0);
            outReactPoint = axisPt + nCore * tractionR;

            const glm::dvec3 rVel(ar.kin.linearVelocity);
            const double vn = glm::dot(v3d - rVel, nCore);
            const bool applyImpulse = (vn < 0.0) || (!ar.spec.isRigidWheel && corePen > 1e-6);
            if (applyImpulse)
            {
                const double eApplied = (ar.spec.isRigidWheel || vn < -0.25) ? eEff : 0.0;
                const double dvN = (vn < 0.0) ? (-(1.0 + eApplied) * vn) : 0.0;
                const double jNMag = (vn < 0.0)
                    ? (mBall * dvN)
                    : (mBall * std::min(corePen / std::max(h, 1e-6), 1.5));
                const glm::dvec3 jN = nCore * (mBall * dvN);
                if (dvN > 0.0)
                {
                    v3d += nCore * dvN;
                }

                const glm::dvec3 vRollerSurf = rVel + glm::cross(ar.axisD * omegaW, nCore * tractionR);
                const glm::dvec3 vBallSurf = v3d + glm::cross(w3d, -nCore * rBall);
                const glm::dvec3 vSlip = vRollerSurf - vBallSurf;
                const glm::dvec3 vSlipTan = vSlip - nCore * glm::dot(vSlip, nCore);
                const double slipSpeed = glm::length(vSlipTan);
                glm::dvec3 jT(0.0);
                if (slipSpeed > 1e-5 && jNMag > 1e-9)
                {
                    const double maxJT = muEff * jNMag;
                    const double invEffMassTan = (1.0 / mBall) + (rBall * rBall / IBall) + (tractionR * tractionR * invInertiaRoller);
                    const double effMassTan = 1.0 / invEffMassTan;
                    const double jTMag = std::min(maxJT, effMassTan * slipSpeed);
                    jT = (vSlipTan / slipSpeed) * jTMag;
                    v3d += jT / mBall;
                    w3d += glm::cross(-nCore * rBall, jT) / IBall;
                    const double coreLoadTau = glm::dot(glm::cross(nCore * tractionR, jT), ar.axisD) / h;
                    outLoadTauDelta = coreLoadTau;
                    omegaW -= coreLoadTau * invInertiaRoller * h;
                }
                outReactForce = -(jN + jT) / h;
            }
            return true;
        }
    }

    void RollerContactSystem::NotifyPieceLayoutChanged(Core::ECS::Core::Scene& scene)
    {
        std::lock_guard<std::mutex> lock(SceneSummaryMutex());
        SceneSummaries()[&scene].layoutDirty = true;
    }

    void RollerContactSystem::BeginTick(Core::ECS::Core::Scene& scene)
    {
        const size_t pieceCount = scene.GetComponentCount<GamePieceComponent>();
        std::lock_guard<std::mutex> lock(SceneSummaryMutex());
        ScenePieceSummary& summary = SceneSummaries()[&scene];
        summary.hasAnyPieces = (pieceCount > 0);
        summary.anyAnalyticChannelSet = false;

        if (summary.layoutDirty || pieceCount != summary.lastPieceCount)
        {
            summary.layoutDirty = false;
            summary.lastPieceCount = pieceCount;
            summary.hasCustomPieces = false;
            summary.touchedEntities.clear();
            scene.Each<GamePieceComponent>([&](Core::ECS::Core::Entity, GamePieceComponent& piece)
            {
                if (piece.customSolverManaged)
                {
                    summary.hasCustomPieces = true;
                }
                piece.currentCompressionM = 0.0;
                piece.currentNormalForceN = 0.0;
                piece.currentTractionForceN = 0.0;
                piece.hasAnalyticChannelState = false;
                piece.customRollerPending = false;
                piece.customAnalyticApplied = false;
                piece.customPendingForce = glm::vec3(0.0f);
                piece.customPendingTorque = glm::vec3(0.0f);
                piece.customSecantVel = glm::vec3(0.0f);
            });
            return;
        }

        for (Core::ECS::Core::Entity e : summary.touchedEntities)
        {
            if (!scene.IsEntityValid(e)) continue;
            if (auto* piece = scene.GetComponent<GamePieceComponent>(e))
            {
                piece->currentCompressionM = 0.0;
                piece->currentNormalForceN = 0.0;
                piece->currentTractionForceN = 0.0;
                piece->hasAnalyticChannelState = false;
                piece->customRollerPending = false;
                piece->customAnalyticApplied = false;
                piece->customPendingForce = glm::vec3(0.0f);
                piece->customPendingTorque = glm::vec3(0.0f);
                piece->customSecantVel = glm::vec3(0.0f);
            }
        }
        summary.touchedEntities.clear();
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
            bi = &joltCtx->GetPhysicsSystem().GetBodyInterfaceNoLock();
            joltCtx->SetAnalyticArcRampsEnabled(true);
        }

        if (!bi)
        {
            return;
        }

        if (!robot.usesExternalPhysics)
        {
            BeginTick(scene);
        }

        const ScenePieceSummary pieceSummary = GetSceneSummary(&scene);
        if (!pieceSummary.hasAnyPieces)
        {
            return;
        }

        if (!robot.rollerScratch)
        {
            robot.rollerScratch = std::make_shared<RollerContactScratch>();
        }
        RollerContactScratch& scratch = *robot.rollerScratch;
        const int32_t robotSlot = static_cast<int32_t>(robot.slotIndex);
        const JPH::BodyLockInterface& lockInterface = joltCtx->GetPhysicsSystem().GetBodyLockInterfaceNoLock();

        JPH::BodyID chassisBodyID;
        bool chassisIsDynamic = false;
        const Core::ECS::Core::Entity chassisEnt = robot.chassisEntity != Core::ECS::Core::invalidEntity
            ? robot.chassisEntity : robot.rootLinkEntity;
        if (chassisEnt != Core::ECS::Core::invalidEntity)
        {
            if (auto* chassisRb = scene.GetComponent<RigidBodyComponent>(chassisEnt))
            {
                chassisBodyID = chassisRb->bodyID;
                if (!chassisBodyID.IsInvalid() && bi->IsAdded(chassisBodyID))
                {
                    if (const JPH::Body* cb = lockInterface.TryGetBody(chassisBodyID))
                    {
                        chassisIsDynamic = cb->IsDynamic();
                    }
                }
            }
        }

        // Invalidate cached entity lists & conservative robot ROI if owned robot entities changed.
        if (!robot.ownedEntities.empty() && scratch.cachedOwnedCount != robot.ownedEntities.size())
        {
            scratch.chassisRoiValid = false;
        }

        // Per-link kinematic cache for this tick (lock-free TryGetBody + ECS transforms).
        auto& linkCache = scratch.linkCache;
        linkCache.clear();
        auto getLinkKin = [&](Core::ECS::Core::Entity linkEnt) -> const CachedLinkKin&
        {
            for (const auto& entry : linkCache)
            {
                if (entry.entity == linkEnt) return entry;
            }
            CachedLinkKin kin;
            kin.entity = linkEnt;
            if (linkEnt != Core::ECS::Core::invalidEntity && scene.IsEntityValid(linkEnt))
            {
                const auto* rb = scene.GetComponent<RigidBodyComponent>(linkEnt);
                const auto* wt = scene.GetComponent<Core::ECS::Components::WorldTransformComponent>(linkEnt);
                const auto* tc = scene.GetComponent<Core::ECS::Components::TransformComponent>(linkEnt);
                if (rb && !rb->bodyID.IsInvalid() && bi->IsAdded(rb->bodyID))
                {
                    kin.bodyID = rb->bodyID;
                    if (const JPH::Body* b = lockInterface.TryGetBody(rb->bodyID))
                    {
                        kin.reactionBodyID = b->IsDynamic() ? rb->bodyID
                            : (chassisIsDynamic ? chassisBodyID : JPH::BodyID());
                    }
                }
                else if (chassisIsDynamic)
                {
                    kin.reactionBodyID = chassisBodyID;
                }

                const bool ecsIsTruth = !rb || rb->motionType == Physics::Components::BodyMotionType::Kinematic ||
                    rb->motionType == Physics::Components::BodyMotionType::Static;
                if (ecsIsTruth && (wt || tc))
                {
                    kin.pos = wt ? wt->worldPosition : tc->position;
                    kin.comPos = kin.pos;
                    kin.rot = wt ? wt->worldRotation : tc->rotation;
                    if (rb)
                    {
                        kin.linVel = rb->linearVelocity;
                        kin.angVel = rb->angularVelocity;
                    }
                }
                else if (rb && !rb->bodyID.IsInvalid() && bi->IsAdded(rb->bodyID))
                {
                    if (const JPH::Body* b = lockInterface.TryGetBody(rb->bodyID))
                    {
                        const JPH::RVec3 jp = b->GetPosition();
                        const JPH::RVec3 jcom = b->GetCenterOfMassPosition();
                        const JPH::Quat jq = b->GetRotation();
                        const JPH::Vec3 jv = b->GetLinearVelocity();
                        const JPH::Vec3 ja = b->GetAngularVelocity();
                        kin.pos = glm::vec3(static_cast<float>(jp.GetX()), static_cast<float>(jp.GetY()), static_cast<float>(jp.GetZ()));
                        kin.comPos = glm::vec3(static_cast<float>(jcom.GetX()), static_cast<float>(jcom.GetY()), static_cast<float>(jcom.GetZ()));
                        kin.rot = glm::quat(jq.GetW(), jq.GetX(), jq.GetY(), jq.GetZ());
                        kin.linVel = glm::vec3(jv.GetX(), jv.GetY(), jv.GetZ());
                        kin.angVel = glm::vec3(ja.GetX(), ja.GetY(), ja.GetZ());
                    }
                }
                else if (wt)
                {
                    kin.pos = wt->worldPosition;
                    kin.comPos = kin.pos;
                    kin.rot = wt->worldRotation;
                }
                else if (tc)
                {
                    kin.pos = tc->position;
                    kin.comPos = kin.pos;
                    kin.rot = tc->rotation;
                }
            }
            linkCache.push_back(kin);
            return linkCache.back();
        };

        // Pre-collection broadphase ROI gate: when no custom pieces exist and our
        // rotation-invariant chassis ROI sees zero nearby GamePieces in Jolt's BVH,
        // skip collecting rollers, arc colliders, and BuildMergedArcTracks completely.
        bool alreadyQueriedBroadPhase = false;
        if (!pieceSummary.hasCustomPieces && scratch.chassisRoiValid && chassisEnt != Core::ECS::Core::invalidEntity)
        {
            const glm::vec3 cPos = getLinkKin(chassisEnt).pos;
            const glm::vec3 preMin = cPos - scratch.chassisRoiExtent;
            const glm::vec3 preMax = cPos + scratch.chassisRoiExtent;
            auto& bpHits = scratch.broadPhaseHits;
            bpHits.clear();
            const JPH::AABox preBox(JPH::Vec3(preMin.x, preMin.y, preMin.z),
                                    JPH::Vec3(preMax.x, preMax.y, preMax.z));
            GamePieceBpFilter bpFilter;
            GamePieceOlFilter olFilter;
            GamePieceBodyCollector collector(bpHits);
            joltCtx->GetPhysicsSystem().GetBroadPhaseQuery().CollideAABox(preBox, collector, bpFilter, olFilter);
            alreadyQueriedBroadPhase = true;
            if (bpHits.empty())
            {
                return;
            }
        }

        auto& activeRollers = scratch.activeRollers;
        activeRollers.clear();
        auto& arcPrimitives = scratch.arcPrimitives;
        arcPrimitives.clear();

        auto collectRoller = [&](Core::ECS::Core::Entity /*rEntity*/, RollerComponent& roller)
        {
            if (glm::length(roller.axisLocal) < 1e-4f || roller.radiusM <= 0.0 || roller.lengthM <= 0.0)
                return; // invalid explicit roller; assembler validation reports it

            FlywheelComponent* fw = nullptr;
            if (roller.driverEntity != Core::ECS::Core::invalidEntity && scene.IsEntityValid(roller.driverEntity))
            {
                fw = scene.GetComponent<FlywheelComponent>(roller.driverEntity);
            }
            else if (!roller.driverMechanism.empty())
            {
                auto mIt = robot.mechanismEntities.find(roller.driverMechanism);
                if (mIt != robot.mechanismEntities.end() && scene.IsEntityValid(mIt->second))
                {
                    fw = scene.GetComponent<FlywheelComponent>(mIt->second);
                }
            }

            Core::ECS::Core::Entity parentLink = roller.linkEntity != Core::ECS::Core::invalidEntity
                ? roller.linkEntity : chassisEnt;

            const CachedLinkKin& lk = getLinkKin(parentLink);
            const glm::vec3 worldCenter = lk.pos + (lk.rot * roller.centerLocalM);

            ActiveRoller ar;
            ar.toFlywheelScale = roller.speedRatio * (roller.inverted ? -1.0 : 1.0);
            const double rollerOmega = fw
                ? (fw->angularVelocityRadPerSec * ar.toFlywheelScale)
                : roller.angularVelocityRadPerSec;
            const double effRadiusM = RollerComponent::ComputeEffectiveRadiusM(
                roller.radiusM, roller.maxDiameterExpansionM, roller.expansionRefRpm, rollerOmega);
            roller.effectiveRadiusM = effRadiusM;
            roller.angularVelocityRadPerSec = rollerOmega;

            ar.baseRadiusM = roller.radiusM;
            ar.maxDiameterExpansionM = roller.maxDiameterExpansionM;
            ar.expansionRefRpm = roller.expansionRefRpm;
            ar.coreRadiusM = RollerComponent::ComputeEffectiveCoreRadiusM(
                roller.radiusM, roller.coreRadiusM, roller.rigid);

            ar.spec.radiusM = effRadiusM;
            ar.spec.lengthM = roller.lengthM;
            ar.spec.coreRadiusM = ar.coreRadiusM;
            ar.spec.complianceK = roller.complianceK;
            ar.spec.restitutionE = roller.restitutionE;
            ar.spec.frictionMu = roller.frictionMu;
            ar.spec.isRigidWheel = roller.rigid;
            ar.spec.isPairResolvedFriction = roller.isPairResolvedFriction;

            ar.kin.center = worldCenter;
            const glm::vec3 localAxis = glm::normalize(roller.axisLocal);
            ar.kin.axis = glm::normalize(lk.rot * localAxis);
            ar.axisD = glm::dvec3(ar.kin.axis);
            ar.halfLengthM = 0.5 * std::max(0.01, roller.lengthM);
            ar.kin.angularVelocityRadS = rollerOmega;
            ar.kin.linearVelocity = lk.linVel + glm::cross(lk.angVel, worldCenter - lk.comPos);
            ar.velMagMps = glm::length(glm::dvec3(ar.kin.linearVelocity));
            ar.parentBodyID = lk.bodyID;
            ar.reactionBodyID = lk.reactionBodyID;
            ar.fw = fw;
            if (fw && fw->externalLoadRemainingS > 1e-9)
            {
                // Expire any previous 200 Hz roller load before accumulating this outer step's pieces
                fw->externalLoadTorqueNm = 0.0;
                fw->externalLoadRemainingS = 0.0;
            }

            activeRollers.push_back(ar);
        };

        auto collectArcCollider = [&](Core::ECS::Core::Entity colEntity, const ColliderComponent& col, const RigidBodyComponent* rb)
        {
            if (col.shape == ColliderShape::ArcRamp)
            {
                AppendArcPrimitiveIfActive(getLinkKin, colEntity, rb,
                    col.arcRadius, col.arcSweepAngleDeg, col.arcStartAngleDeg,
                    col.arcWidth, col.arcThickness, col.arcAxis,
                    col.localOffset, col.localRotation, col.GetEffectiveRoleFlags(),
                    col.arcFriction, col.arcRestitution, arcPrimitives);
            }
            for (const auto& sub : col.subColliders)
            {
                if (sub.shape == ColliderShape::ArcRamp)
                {
                    AppendArcPrimitiveIfActive(getLinkKin, colEntity, rb,
                        sub.arcRadius, sub.arcSweepAngleDeg, sub.arcStartAngleDeg,
                        sub.arcWidth, sub.arcThickness, sub.arcAxis,
                        sub.localOffset, sub.localRotation, sub.GetEffectiveRoleFlags(),
                        sub.arcFriction, sub.arcRestitution, arcPrimitives);
                }
            }
        };

        // 1 & 2. Collect explicit RollerComponents and ArcRamp ColliderComponents owned by this robot
        // using cached entity sublists when ownedEntities is populated (avoids scanning 400+ ball colliders).
        if (robot.ownedEntities.empty())
        {
            scene.Each<RollerComponent>([&](Core::ECS::Core::Entity rEntity, RollerComponent& roller)
            {
                collectRoller(rEntity, roller);
            });
            scene.Each<ColliderComponent>([&](Core::ECS::Core::Entity colEntity, const ColliderComponent& col)
            {
                collectArcCollider(colEntity, col, scene.GetComponent<RigidBodyComponent>(colEntity));
            });
        }
        else
        {
            if (scratch.cachedOwnedCount != robot.ownedEntities.size())
            {
                scratch.cachedRollerEntities.clear();
                scratch.cachedArcColliderEntities.clear();
                for (auto e : robot.ownedEntities)
                {
                    if (scene.HasComponent<RollerComponent>(e))
                    {
                        scratch.cachedRollerEntities.push_back(e);
                    }
                    if (const auto* col = scene.GetComponent<ColliderComponent>(e))
                    {
                        bool hasArc = (col->shape == ColliderShape::ArcRamp);
                        if (!hasArc)
                        {
                            for (const auto& sub : col->subColliders)
                            {
                                if (sub.shape == ColliderShape::ArcRamp)
                                {
                                    hasArc = true;
                                    break;
                                }
                            }
                        }
                        if (hasArc)
                        {
                            scratch.cachedArcColliderEntities.push_back(e);
                        }
                    }
                }
                scratch.cachedOwnedCount = robot.ownedEntities.size();
            }

            for (auto rEntity : scratch.cachedRollerEntities)
            {
                if (auto* roller = scene.GetComponent<RollerComponent>(rEntity))
                {
                    collectRoller(rEntity, *roller);
                }
            }
            for (auto colEntity : scratch.cachedArcColliderEntities)
            {
                if (const auto* col = scene.GetComponent<ColliderComponent>(colEntity))
                {
                    collectArcCollider(colEntity, *col, scene.GetComponent<RigidBodyComponent>(colEntity));
                }
            }
        }

        auto& arcTracks = scratch.arcTracks;
        size_t arcTrackCount = 0;
        BuildMergedArcTracks(arcPrimitives, arcTracks, arcTrackCount, scratch.consumedPrimitives, scratch.sortedSegments);
        if (activeRollers.empty() && arcTrackCount == 0)
        {
            return;
        }

        // Broad-phase AABB cull around all active rollers and arc tracks so
        // hundreds of resting field pieces meters away don't pay Jolt body
        // locks or analytic contact evaluations at 1 kHz.
        glm::vec3 roiMin(1e30f), roiMax(-1e30f);
        for (const auto& r : activeRollers)
        {
            const double maxR = r.baseRadiusM + 0.5 * r.maxDiameterExpansionM;
            const float reach = static_cast<float>(maxR + 0.5 * r.spec.lengthM) + 0.75f;
            const glm::vec3 ext(reach);
            roiMin = glm::min(roiMin, r.kin.center - ext);
            roiMax = glm::max(roiMax, r.kin.center + ext);
        }
        for (size_t tIdx = 0; tIdx < arcTrackCount; ++tIdx)
        {
            const auto& tr = arcTracks[tIdx];
            const float zReach = static_cast<float>(std::max(std::abs(tr.minZ), std::abs(tr.maxZ)));
            const float reach = static_cast<float>(tr.innerRadius + tr.thickness) + zReach + 0.75f;
            const glm::vec3 ext(reach);
            roiMin = glm::min(roiMin, tr.center - ext);
            roiMax = glm::max(roiMax, tr.center + ext);
        }

        if (!scratch.chassisRoiValid && chassisEnt != Core::ECS::Core::invalidEntity)
        {
            const glm::vec3 cPos = getLinkKin(chassisEnt).pos;
            const glm::vec3 ext = glm::max(glm::abs(roiMin - cPos), glm::abs(roiMax - cPos));
            const float maxComp = std::max({ ext.x, ext.y, ext.z }) + 0.50f;
            scratch.chassisRoiExtent = glm::vec3(maxComp);
            scratch.chassisRoiValid = true;
        }

        auto& nearbyPieces = scratch.nearbyPieces;
        nearbyPieces.clear();

        auto pushNearbyFromBody = [&](Core::ECS::Core::Entity pEntity, GamePieceComponent* piece, RigidBodyComponent* pieceRb, const JPH::Body* b)
        {
            if (piece->ownerRobotSlot >= 0 && piece->ownerRobotSlot != robotSlot) return;
            const JPH::RVec3 jp = b->GetPosition();
            const float px = static_cast<float>(jp.GetX());
            const float py = static_cast<float>(jp.GetY());
            const float pz = static_cast<float>(jp.GetZ());
            if (px < roiMin.x || px > roiMax.x ||
                py < roiMin.y || py > roiMax.y ||
                pz < roiMin.z || pz > roiMax.z)
            {
                return;
            }

            NearbyPiece np;
            np.entity = pEntity;
            np.piece = piece;
            np.rb = pieceRb;
            np.bodyID = b->GetID();
            np.pos = jp;
            np.vel = b->GetLinearVelocity();
            np.angVel = b->GetAngularVelocity();
            np.rot = b->GetRotation();
            const bool hasValidTorusHole = (piece->spec.innerRadiusM > 0.01 &&
                                            piece->spec.innerRadiusM < piece->spec.outerRadiusM * 0.98);
            if (piece->spec.name == scratch.lastPieceSpecName && !hasValidTorusHole)
            {
                np.isDisk = scratch.lastPieceSpecIsDisk;
            }
            else
            {
                np.isDisk = (hasValidTorusHole ||
                             piece->spec.name.find("Note") != std::string::npos ||
                             piece->spec.name.find("Disk") != std::string::npos) &&
                            (piece->spec.name.find("Ball") == std::string::npos &&
                             piece->spec.name.find("Sphere") == std::string::npos);
                if (!hasValidTorusHole)
                {
                    scratch.lastPieceSpecName = piece->spec.name;
                    scratch.lastPieceSpecIsDisk = np.isDisk;
                }
            }
            nearbyPieces.push_back(np);
        };

        bool usedBroadPhase = false;
        if (!pieceSummary.hasCustomPieces)
        {
            auto& bpHits = scratch.broadPhaseHits;
            if (!alreadyQueriedBroadPhase)
            {
                bpHits.clear();
                const JPH::AABox roiBox(
                    JPH::Vec3(roiMin.x, roiMin.y, roiMin.z),
                    JPH::Vec3(roiMax.x, roiMax.y, roiMax.z));
                GamePieceBpFilter bpFilter;
                GamePieceOlFilter olFilter;
                GamePieceBodyCollector collector(bpHits);
                joltCtx->GetPhysicsSystem().GetBroadPhaseQuery().CollideAABox(roiBox, collector, bpFilter, olFilter);
            }

            usedBroadPhase = true;
            for (const JPH::BodyID bid : bpHits)
            {
                const JPH::Body* b = lockInterface.TryGetBody(bid);
                if (!b || !b->IsInBroadPhase()) continue;
                const uint64_t ud = b->GetUserData();
                if (ud == 0)
                {
                    // Body was created outside PhysicsSystem (unit test); fall back to full scan cleanly.
                    usedBroadPhase = false;
                    nearbyPieces.clear();
                    break;
                }
                const Core::ECS::Core::Entity pEntity = static_cast<Core::ECS::Core::Entity>(ud - 1ULL);
                if (!scene.IsEntityValid(pEntity)) continue;
                auto* piece = scene.GetComponent<GamePieceComponent>(pEntity);
                if (!piece || piece->customSolverManaged) continue;
                if (piece->bodyID.IsInvalid()) piece->bodyID = bid;
                pushNearbyFromBody(pEntity, piece, scene.GetComponent<RigidBodyComponent>(pEntity), b);
            }
            if (usedBroadPhase && nearbyPieces.size() > 1)
            {
                std::sort(nearbyPieces.begin(), nearbyPieces.end(),
                    [](const NearbyPiece& a, const NearbyPiece& b) { return a.entity < b.entity; });
            }
        }

        if (!usedBroadPhase)
        {
            scene.Each<GamePieceComponent>([&](Core::ECS::Core::Entity pEntity, GamePieceComponent& pieceRef)
            {
                auto* piece = &pieceRef;
                if (piece->ownerRobotSlot >= 0 && piece->ownerRobotSlot != robotSlot) return;

                auto* pieceRb = scene.GetComponent<RigidBodyComponent>(pEntity);

                NearbyPiece np;
                np.entity = pEntity;
                np.piece = piece;
                np.rb = pieceRb;

                if (piece->customSolverManaged)
                {
                    auto* t = scene.GetComponent<Core::ECS::Components::TransformComponent>(pEntity);
                    if (!t) return;
                    if (t->position.x < roiMin.x || t->position.x > roiMax.x ||
                        t->position.y < roiMin.y || t->position.y > roiMax.y ||
                        t->position.z < roiMin.z || t->position.z > roiMax.z)
                    {
                        return;
                    }
                    np.bodyID = JPH::BodyID();
                    np.pos = JPH::RVec3(t->position.x, t->position.y, t->position.z);
                    np.vel = JPH::Vec3(piece->linearVelocity.x, piece->linearVelocity.y, piece->linearVelocity.z);
                    np.angVel = JPH::Vec3(piece->angularVelocity.x, piece->angularVelocity.y, piece->angularVelocity.z);
                    np.rot = JPH::Quat(t->rotation.x, t->rotation.y, t->rotation.z, t->rotation.w);
                }
                else
                {
                    JPH::BodyID ballBodyID = !piece->bodyID.IsInvalid() ? piece->bodyID
                        : (pieceRb && !pieceRb->bodyID.IsInvalid() ? pieceRb->bodyID : JPH::BodyID());
                    if (ballBodyID.IsInvalid()) return;

                    const JPH::Body* b = lockInterface.TryGetBody(ballBodyID);
                    if (!b || !b->IsInBroadPhase()) return;

                    const JPH::RVec3 jp = b->GetPosition();
                    const float px = static_cast<float>(jp.GetX());
                    const float py = static_cast<float>(jp.GetY());
                    const float pz = static_cast<float>(jp.GetZ());
                    if (px < roiMin.x || px > roiMax.x ||
                        py < roiMin.y || py > roiMax.y ||
                        pz < roiMin.z || pz > roiMax.z)
                    {
                        return;
                    }

                    np.bodyID = ballBodyID;
                    np.pos = jp;
                    np.vel = b->GetLinearVelocity();
                    np.angVel = b->GetAngularVelocity();
                    np.rot = b->GetRotation();
                }
                const bool hasValidTorusHole = (piece->spec.innerRadiusM > 0.01 &&
                                                piece->spec.innerRadiusM < piece->spec.outerRadiusM * 0.98);
                np.isDisk = (hasValidTorusHole ||
                             piece->spec.name.find("Note") != std::string::npos ||
                             piece->spec.name.find("Disk") != std::string::npos) &&
                            (piece->spec.name.find("Ball") == std::string::npos &&
                             piece->spec.name.find("Sphere") == std::string::npos);
                nearbyPieces.push_back(np);
            });
        }

        if (nearbyPieces.empty())
        {
            return;
        }

        JPH::Vec3 joltGrav = joltCtx->GetPhysicsSystem().GetGravity();
        glm::vec3 worldGravity(joltGrav.GetX(), joltGrav.GetY(), joltGrav.GetZ());

        // Track (nearbyIdx, rollerIdx) handled analytically so the standard contact pass does not double-apply forces
        const size_t numRollers = activeRollers.size();
        auto& rollerHandled = scratch.rollerHandled;
        rollerHandled.assign(nearbyPieces.size() * numRollers, 0);
        scratch.touchedEntities.clear();
        bool anyAnalyticChannelSet = false;

            // 3. Evaluate Continuous 3D Compliant Merged Arc-Ramp & Paired Roller Channels per Spherical GamePiece
        for (size_t pIdx = 0; pIdx < nearbyPieces.size(); ++pIdx)
        {
            const auto& np = nearbyPieces[pIdx];
            auto* piece = np.piece;
            auto* pieceRb = np.rb;
            if (np.isDisk || arcTrackCount == 0) continue;

            JPH::BodyID ballBodyID = np.bodyID;
            glm::dvec3 ballPos0(static_cast<double>(np.pos.GetX()), static_cast<double>(np.pos.GetY()), static_cast<double>(np.pos.GetZ()));
            glm::dvec3 ballVel0(static_cast<double>(np.vel.GetX()), static_cast<double>(np.vel.GetY()), static_cast<double>(np.vel.GetZ()));
            glm::dvec3 ballAngVel0(static_cast<double>(np.angVel.GetX()), static_cast<double>(np.angVel.GetY()), static_cast<double>(np.angVel.GetZ()));

            BallSpec ballSpec;
            ballSpec.radiusM = piece->spec.outerRadiusM;
            ballSpec.massKg = piece->spec.massKg;
            ballSpec.momentOfInertiaKgm2 = 0.4 * ballSpec.massKg * ballSpec.radiusM * ballSpec.radiusM;
            ballSpec.complianceK = piece->spec.complianceK;
            ballSpec.restitutionE = piece->spec.restitutionE;
            ballSpec.surfaceFriction = piece->spec.surfaceFriction;

            const double rBall = ballSpec.radiusM;
            const double mBall = ballSpec.massKg;
            const double IBall = std::max(1e-6, ballSpec.momentOfInertiaKgm2);
            const double sweepReach = glm::length(ballVel0) * dt + 0.04;

            // Collect ALL MergedArcTracks near the ball's swept path [0, dt] (handles multi-track / orthogonal Funnel+Hood handoff smoothly)
            auto& nearbyTracks = scratch.nearbyTracks;
            nearbyTracks.clear();
            for (size_t tIdx = 0; tIdx < arcTrackCount; ++tIdx)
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
            auto& paired = scratch.paired;
            paired.clear();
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
                const double maxRollerR = r.baseRadiusM + 0.5 * r.maxDiameterExpansionM;
                if (distR > maxRollerR + rBall + sweepReach) continue;

                PairedRollerState pr;
                pr.rollerIdx = rIdx;
                pr.omegaW = r.kin.angularVelocityRadS;
                pr.motorDrive = BuildSubstepMotorDrive(r.fw, r.toFlywheelScale);
                if (pr.motorDrive.active)
                {
                    pr.invInertia = (pr.motorDrive.toFlywheelScale * pr.motorDrive.toFlywheelScale) / pr.motorDrive.jMech;
                }
                paired.push_back(pr);
                rollerHandled[pIdx * numRollers + rIdx] = 1;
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

            auto& arcReactions = scratch.arcReactions;
            arcReactions.clear();
            Core::ECS::Core::Entity primaryTrackEntity = Core::ECS::Core::invalidEntity;
            glm::vec3 primaryTrackAxis{ 0.0f };
            bool multipleTrackAxes = false;

            for (int k = 0; k < kSubSteps; ++k)
            {
                const double tStep = k * h;
                const glm::dvec3 pPrev = p3d;
                glm::dvec3 forceSum(0.0);
                glm::dvec3 torqueSum(0.0);

                // 1) All nearby rollers (arbitrary 3D orientation & off-circle gap deltaW)
                for (auto& pr : paired)
                {
                    const auto& r = activeRollers[pr.rollerIdx];
                    const double rEff = (r.maxDiameterExpansionM > 1e-6)
                        ? RollerComponent::ComputeEffectiveRadiusM(
                            r.baseRadiusM, r.maxDiameterExpansionM, r.expansionRefRpm, pr.omegaW)
                        : r.spec.radiusM;
                    glm::dvec3 rc = glm::dvec3(r.kin.center) + glm::dvec3(r.kin.linearVelocity) * tStep;
                    glm::dvec3 ra(r.kin.axis);
                    glm::dvec3 rVel(r.kin.linearVelocity);
                    glm::dvec3 relR = p3d - rc;
                    double halfL = 0.5 * std::max(0.01, r.spec.lengthM);
                    double sClamped = std::clamp(glm::dot(relR, ra), -halfL, halfL);
                    glm::dvec3 closestAxisPt = rc + ra * sClamped;
                    glm::dvec3 dW = p3d - closestAxisPt;
                    double distW = glm::length(dW);
                    double deltaW = (rEff + rBall) - distW;
                    if (deltaW <= 1e-7)
                    {
                        pr.omegaW = StepSubstepRollerOmega(pr.motorDrive, pr.omegaW, 0.0, h);
                        continue;
                    }

                    glm::dvec3 nW = (distW > 1e-7) ? (dW / distW) : glm::dvec3(0.0, 1.0, 0.0);
                    double compRate = -glm::dot(v3d - rVel, nW);

                    double kEff = RollerBallContactModel::CalculateEffectiveStiffness(
                        ballSpec.complianceK, r.spec.complianceK, r.spec.isRigidWheel);
                    double eEff = r.spec.isRigidWheel
                        ? ballSpec.restitutionE
                        : std::min(ballSpec.restitutionE, r.spec.restitutionE);
                    double vApp = std::max(std::abs(pr.omegaW * rEff), 0.50);
                    double fn = RollerBallContactModel::CalculateHuntCrossleyNormalForce(
                        deltaW, compRate, kEff, eEff, vApp);
                    const double deltaDensify = (r.spec.isRigidWheel ? 0.55 : 0.68) * rBall;
                    if (deltaW > deltaDensify)
                    {
                        const double eClamped = std::clamp(eEff, 0.0, 1.0);
                        const double dampingTerm = 1.0 + (1.5 * (1.0 - eClamped) / vApp) * compRate;
                        fn += RollerBallContactModel::CalculateCoreDensificationForce(
                            deltaW, deltaDensify, std::max(0.004, 0.30 * rBall), kEff, dampingTerm);
                    }

                    glm::dvec3 vWheelSurf = rVel + glm::cross(ra * pr.omegaW, nW * rEff);
                    glm::dvec3 vBallSurf = v3d + glm::cross(w3d, -nW * rBall);
                    glm::dvec3 vSlip = vWheelSurf - vBallSurf;
                    glm::dvec3 vSlipTan = vSlip - nW * glm::dot(vSlip, nW);
                    double slipSpeed = glm::length(vSlipTan);

                    double rMu = r.spec.frictionMu > 0.01 ? r.spec.frictionMu : 0.70;
                    double bMu = ballSpec.surfaceFriction > 0.01 ? ballSpec.surfaceFriction : 0.65;
                    double muEff = (r.spec.isPairResolvedFriction && bMu >= 0.50) ? rMu : std::min(rMu, bMu);
                    glm::dvec3 ft(0.0);
                    double ftMag = 0.0;
                    if (slipSpeed > 1e-5 && fn > 1e-6)
                    {
                        const double invEffMassTan = (1.0 / mBall) + (rBall * rBall / IBall) + (rEff * rEff * pr.invInertia);
                        const double ftStickMax = slipSpeed / (invEffMassTan * h);
                        ftMag = std::min(muEff * fn * std::tanh(slipSpeed / 0.05), ftStickMax);
                        ft = (vSlipTan / slipSpeed) * ftMag;
                    }

                    glm::dvec3 fRoller = nW * fn + ft;
                    forceSum += fRoller;
                    torqueSum += glm::cross(-nW * rBall, ft);

                    double loadTorque = glm::dot(glm::cross(nW * rEff, ft), ra);
                    pr.loadTorqueAccum += loadTorque / static_cast<double>(kSubSteps);
                    pr.reactionImpulseAccum -= fRoller * h;
                    {
                        // Reaction acts at the contact point on the
                        // roller surface, not the axle center: applying
                        // it at the center invents a pitch/roll torque
                        // (contact offset x friction force) that shoves
                        // the nose down into a ball pile.
                        const double wgt = glm::length(fRoller) * h;
                        pr.reactionContactSum +=
                            (closestAxisPt + nW * rEff) * wgt;
                        pr.reactionContactWeight += wgt;
                    }
                    pr.omegaW = StepSubstepRollerOmega(pr.motorDrive, pr.omegaW, loadTorque, h);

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

                    const CachedLinkKin& wallLk = getLinkKin(wallEnt);
                    const glm::dvec3 contactWorld = p3d - nWall * rBall;
                    const glm::vec3 cwFloat(static_cast<float>(contactWorld.x), static_cast<float>(contactWorld.y), static_cast<float>(contactWorld.z));
                    const glm::dvec3 vWall(wallLk.linVel + glm::cross(wallLk.angVel, cwFloat - wallLk.comPos));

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

                // Impenetrable solid roller/hub core guard inside paired channel substeps
                const double tNext = (k + 1) * h;
                for (auto& pr : paired)
                {
                    const auto& r = activeRollers[pr.rollerIdx];
                    const double rEff = (r.maxDiameterExpansionM > 1e-6)
                        ? RollerComponent::ComputeEffectiveRadiusM(
                            r.baseRadiusM, r.maxDiameterExpansionM, r.expansionRefRpm, pr.omegaW)
                        : r.spec.radiusM;
                    const double rMu = r.spec.frictionMu > 0.01 ? r.spec.frictionMu : 0.70;
                    const double bMu = ballSpec.surfaceFriction > 0.01 ? ballSpec.surfaceFriction : 0.65;
                    const double muEff = (r.spec.isPairResolvedFriction && bMu >= 0.50) ? rMu : std::min(rMu, bMu);
                    const double eEff = r.spec.isRigidWheel
                        ? ballSpec.restitutionE
                        : std::min(ballSpec.restitutionE, r.spec.restitutionE);

                    const glm::dvec3 rCenterNext = glm::dvec3(r.kin.center) + glm::dvec3(r.kin.linearVelocity) * tNext;
                    double totalPenM = 0.0, coreLoadTau = 0.0;
                    glm::dvec3 coreReactForce(0.0), coreReactPt(0.0);
                    if (EnforceRollerCoreGuard(
                            r, rEff, rBall, mBall, IBall, muEff, eEff, pr.invInertia, h,
                            rCenterNext, pPrev, p3d, v3d, w3d, pr.omegaW,
                            totalPenM, coreLoadTau, coreReactForce, coreReactPt))
                    {
                        touchedArcThisTick = true;
                        maxDeltaM = std::max(maxDeltaM, totalPenM);
                        pr.loadTorqueAccum += coreLoadTau / static_cast<double>(kSubSteps);
                        pr.reactionImpulseAccum += coreReactForce * h;
                        const double wgt = glm::length(coreReactForce) * h;
                        pr.reactionContactSum += coreReactPt * wgt;
                        pr.reactionContactWeight += wgt;
                    }
                }
            }

            if (!touchedArcThisTick && maxDeltaM <= 1e-7)
            {
                // Ball neither touched any smooth arc nor any paired roller during the step; leave Jolt untouched
                if (piece->ownerRobotSlot == robotSlot &&
                    (piece->state == GamePieceState::Free || piece->state == GamePieceState::Launched))
                {
                    piece->ownerRobotSlot = -1;
                    piece->capturingRobot = Core::ECS::Core::invalidEntity;
                }
                std::fill_n(&rollerHandled[pIdx * numRollers], numRollers, static_cast<uint8_t>(0));
                continue;
            }
            piece->ownerRobotSlot = robotSlot;
            piece->capturingRobot = robot.chassisEntity;

            // Set pre-step secant velocity so ball arrives smoothly at p3d while cheek plates/ball-ball collisions remain active
            glm::dvec3 secantD = (p3d - ballPos0) / dt;
            glm::vec3 secantVel = piece->customSolverManaged
                ? glm::vec3(static_cast<float>(secantD.x), static_cast<float>(secantD.y), static_cast<float>(secantD.z))
                : (glm::vec3(static_cast<float>(secantD.x), static_cast<float>(secantD.y), static_cast<float>(secantD.z))
                   - worldGravity * static_cast<float>(dt * gravFactor));
            if (piece->customSolverManaged)
            {
                piece->customSecantVel = secantVel;
                piece->angularVelocity = glm::vec3(static_cast<float>(w3d.x), static_cast<float>(w3d.y), static_cast<float>(w3d.z));
                piece->customRollerPending = true;
            }
            else
            {
                bi->SetLinearVelocity(ballBodyID, JPH::Vec3(secantVel.x, secantVel.y, secantVel.z));
                bi->SetAngularVelocity(ballBodyID, JPH::Vec3(
                    static_cast<float>(w3d.x),
                    static_cast<float>(w3d.y),
                    static_cast<float>(w3d.z)));
                bi->ActivateBody(ballBodyID);
            }

            piece->hasAnalyticChannelState = true;
            anyAnalyticChannelSet = true;
            scratch.touchedEntities.push_back(np.entity);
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
                    r.fw->externalLoadTorqueNm += pr.loadTorqueAccum * r.toFlywheelScale;
                    r.fw->externalLoadRemainingS = std::max(r.fw->externalLoadRemainingS, dt);
                }
                const JPH::BodyID targetBodyID = r.reactionBodyID;
                if (!targetBodyID.IsInvalid())
                {
                    glm::vec3 avgForce = glm::vec3(pr.reactionImpulseAccum / dt);
                    const glm::dvec3 cp = pr.reactionContactWeight > 1e-9
                        ? (pr.reactionContactSum / pr.reactionContactWeight)
                        : glm::dvec3(r.kin.center);
                    bi->AddForce(targetBodyID,
                        JPH::Vec3(avgForce.x, avgForce.y, avgForce.z),
                        JPH::RVec3(static_cast<float>(cp.x), static_cast<float>(cp.y), static_cast<float>(cp.z)));
                }
            }
            for (const auto& rec : arcReactions)
            {
                JPH::BodyID targetBodyID;
                if (!rec.bodyID.IsInvalid() && bi->IsAdded(rec.bodyID))
                {
                    if (const JPH::Body* wb = lockInterface.TryGetBody(rec.bodyID))
                    {
                        if (wb->IsDynamic()) targetBodyID = rec.bodyID;
                    }
                }
                if (targetBodyID.IsInvalid() && chassisIsDynamic)
                {
                    targetBodyID = chassisBodyID;
                }
                if (!targetBodyID.IsInvalid() && glm::dot(rec.impulse, rec.impulse) > 1e-14)
                {
                    glm::vec3 avgArcForce = glm::vec3(rec.impulse / dt);
                    glm::dvec3 cp = rec.weight > 1e-9 ? (rec.contactSum / rec.weight) : ballPos0;
                    bi->AddForce(targetBodyID,
                        JPH::Vec3(avgArcForce.x, avgArcForce.y, avgArcForce.z),
                        JPH::RVec3(static_cast<float>(cp.x), static_cast<float>(cp.y), static_cast<float>(cp.z)));
                }
            }

            piece->currentCompressionM = std::max(piece->currentCompressionM, maxDeltaM);
            piece->currentNormalForceN += avgNormalForceN;
            piece->currentTractionForceN += avgTractionForceN;
            piece->cumulativeWorkJ += workJ;
        }

        // 4. Evaluate remaining un-paired roller contacts with sub-stepped compliant integration
        // Sub-stepping (kSubSteps = 24) prevents explicit-Euler Hunt-Crossley energy blowup
        // when fast-moving robot chassis/rollers impact lightweight (~0.22 kg) game pieces at 200 Hz.
        for (size_t pIdx = 0; pIdx < nearbyPieces.size(); ++pIdx)
        {
            const auto& np = nearbyPieces[pIdx];
            auto* piece = np.piece;
            JPH::BodyID ballBodyID = np.bodyID;

            const double rBall = std::max(0.01, piece->spec.outerRadiusM);
            const double mBall = std::max(0.01, piece->spec.massKg);
            const double IBall = std::max(1e-6, (np.isDisk ? 0.5 : 0.4) * mBall * rBall * rBall);

            const glm::dvec3 p0(static_cast<double>(np.pos.GetX()), static_cast<double>(np.pos.GetY()), static_cast<double>(np.pos.GetZ()));
            const glm::dvec3 v0(static_cast<double>(np.vel.GetX()), static_cast<double>(np.vel.GetY()), static_cast<double>(np.vel.GetZ()));
            const glm::dvec3 w0(static_cast<double>(np.angVel.GetX()), static_cast<double>(np.angVel.GetY()), static_cast<double>(np.angVel.GetZ()));

            BallSpec ballSpec;
            ballSpec.radiusM = piece->spec.outerRadiusM;
            ballSpec.massKg = piece->spec.massKg;
            ballSpec.momentOfInertiaKgm2 = IBall;
            ballSpec.complianceK = piece->spec.complianceK;
            ballSpec.restitutionE = piece->spec.restitutionE;
            ballSpec.surfaceFriction = piece->spec.surfaceFriction;

            auto& candRollers = scratch.candRollers;
            candRollers.clear();
            for (size_t rIdx = 0; rIdx < activeRollers.size(); ++rIdx)
            {
                if (rollerHandled[pIdx * numRollers + rIdx]) continue;
                const auto& ar = activeRollers[rIdx];
                const glm::dvec3 rc(ar.kin.center);
                const glm::dvec3& ra = ar.axisD;
                const glm::dvec3 vRel = v0 - glm::dvec3(ar.kin.linearVelocity);
                const double vRelMag = glm::length(vRel);
                const double vRollerSurfMax = std::abs(ar.kin.angularVelocityRadS * ar.spec.radiusM);
                const double axialMargin = (std::abs(glm::dot(vRel, ra)) + 0.25 * vRollerSurfMax) * dt + 0.020;
                const glm::dvec3 rel = p0 - rc;
                const double axialDist = glm::dot(rel, ra);
                if (!np.isDisk && std::abs(axialDist) > ar.halfLengthM + axialMargin) continue;

                const double sClamped = std::clamp(axialDist, -ar.halfLengthM, ar.halfLengthM);
                const glm::dvec3 dVec = p0 - (rc + ra * sClamped);
                const double maxRollerR = ar.baseRadiusM + 0.5 * ar.maxDiameterExpansionM;
                const double maxSurfVel = std::max(vRollerSurfMax, std::abs(ar.kin.angularVelocityRadS * maxRollerR));
                const double rReach = maxRollerR + rBall + (vRelMag + maxSurfVel) * dt + 0.025;
                const double distSq = glm::dot(dVec, dVec);
                if (distSq > rReach * rReach) continue;

                SubRollerState sr;
                sr.rollerIdx = rIdx;
                sr.omegaW = ar.kin.angularVelocityRadS;
                sr.motorDrive = BuildSubstepMotorDrive(ar.fw, ar.toFlywheelScale);
                if (sr.motorDrive.active)
                {
                    sr.invInertia = (sr.motorDrive.toFlywheelScale * sr.motorDrive.toFlywheelScale) / sr.motorDrive.jMech;
                }
                if (!np.isDisk)
                {
                    sr.prepared = RollerBallContactModel::PrepareRollerBall(ar.spec, ballSpec, ra);
                }
                candRollers.push_back(sr);
            }
            if (candRollers.empty()) continue;

            Model::DiskSpec diskSpec;
            glm::vec3 diskNormal(0.0f, 1.0f, 0.0f);
            if (np.isDisk)
            {
                const glm::quat qDisk(np.rot.GetW(), np.rot.GetX(), np.rot.GetY(), np.rot.GetZ());
                diskNormal = qDisk * glm::vec3(0.0f, 1.0f, 0.0f);
                diskSpec.outerRadiusM = piece->spec.outerRadiusM;
                diskSpec.innerRadiusM = piece->spec.innerRadiusM;
                diskSpec.thicknessM = piece->spec.thicknessM;
                diskSpec.massKg = piece->spec.massKg;
                diskSpec.complianceK = piece->spec.complianceK;
                diskSpec.restitutionE = piece->spec.restitutionE;
                diskSpec.surfaceFriction = piece->spec.surfaceFriction;
            }

            constexpr int kSubSteps = 32;
            const double h = dt / static_cast<double>(kSubSteps);
            const double gravFactor = np.rb ? static_cast<double>(np.rb->gravityFactor) : 1.0;
            const glm::dvec3 g3d(
                static_cast<double>(worldGravity.x) * gravFactor,
                static_cast<double>(worldGravity.y) * gravFactor,
                static_cast<double>(worldGravity.z) * gravFactor);
            glm::dvec3 p3d = p0;
            glm::dvec3 v3d = v0;
            glm::dvec3 w3d = w0;
            glm::dvec3 forceSumTotal{ 0.0 };
            glm::dvec3 torqueSumTotal{ 0.0 };
            double maxPenetrationM = 0.0;
            double avgNormalForceN = 0.0;
            double avgTractionForceN = 0.0;
            double workJ = 0.0;
            bool anyContact = false;

            for (int k = 0; k < kSubSteps; ++k)
            {
                const double tStep = k * h;
                const glm::dvec3 pPrev = p3d;
                glm::dvec3 stepForce(0.0);
                glm::dvec3 stepTorque(0.0);

                for (auto& sr : candRollers)
                {
                    const auto& ar = activeRollers[sr.rollerIdx];
                    const double rEff = (ar.maxDiameterExpansionM > 1e-6)
                        ? RollerComponent::ComputeEffectiveRadiusM(
                            ar.baseRadiusM, ar.maxDiameterExpansionM, ar.expansionRefRpm, sr.omegaW)
                        : ar.spec.radiusM;
                    if (np.isDisk)
                    {
                        Model::RollerSpec effSpec = ar.spec;
                        effSpec.radiusM = rEff;
                        Model::RollerKinematics rKin = ar.kin;
                        rKin.center = ar.kin.center + ar.kin.linearVelocity * static_cast<float>(tStep);
                        rKin.angularVelocityRadS = sr.omegaW;

                        Model::DiskKinematics diskKin;
                        diskKin.position = glm::vec3(static_cast<float>(p3d.x), static_cast<float>(p3d.y), static_cast<float>(p3d.z));
                        diskKin.planeNormal = diskNormal;
                        diskKin.linearVelocity = glm::vec3(static_cast<float>(v3d.x), static_cast<float>(v3d.y), static_cast<float>(v3d.z));
                        diskKin.angularVelocity = glm::vec3(static_cast<float>(w3d.x), static_cast<float>(w3d.y), static_cast<float>(w3d.z));
                        const Model::ContactResponse resp = RollerBallContactModel::EvaluateDiskContact(effSpec, diskSpec, rKin, diskKin);
                        if (!resp.hasContact)
                        {
                            sr.omegaW = StepSubstepRollerOmega(sr.motorDrive, sr.omegaW, 0.0, h);
                            continue;
                        }

                        anyContact = true;
                        sr.hadContact = true;
                        const glm::dvec3 fBall(resp.forceOnBallN);
                        const glm::dvec3 tBall(resp.torqueOnBallNm);
                        stepForce += fBall;
                        stepTorque += tBall;
                        sr.reactionForceSum += glm::dvec3(resp.forceOnRollerAxleN);
                        {
                            const double wgt = glm::length(glm::dvec3(resp.forceOnRollerAxleN));
                            sr.reactionContactSum += glm::dvec3(resp.contactPointWorld) * wgt;
                            sr.reactionContactWeight += wgt;
                        }
                        sr.loadTorqueSum += resp.loadTorqueOnMotorNm;
                        sr.omegaW = StepSubstepRollerOmega(sr.motorDrive, sr.omegaW, resp.loadTorqueOnMotorNm, h);

                        maxPenetrationM = std::max(maxPenetrationM, resp.penetrationM);
                        avgNormalForceN += resp.normalForceN / static_cast<double>(kSubSteps);
                        avgTractionForceN += resp.tractionForceN / static_cast<double>(kSubSteps);
                        workJ += resp.slipPowerW * h;
                        continue;
                    }

                    if (ar.maxDiameterExpansionM > 1e-6)
                    {
                        sr.prepared.SetRollerRadius(rEff);
                    }
                    const glm::dvec3 rCenter = glm::dvec3(ar.kin.center) + glm::dvec3(ar.kin.linearVelocity) * tStep;
                    double penM = 0.0, fnN = 0.0, ftN = 0.0, slipW = 0.0, loadTau = 0.0;
                    glm::dvec3 cpWorld(0.0), fBall(0.0), tBall(0.0);
                    if (!RollerBallContactModel::EvaluateContactPrepared(
                            sr.prepared,
                            rCenter,
                            glm::dvec3(ar.kin.linearVelocity),
                            sr.omegaW,
                            p3d,
                            v3d,
                            w3d,
                            penM, fnN, ftN, slipW, loadTau,
                            cpWorld, fBall, tBall))
                    {
                        sr.omegaW = StepSubstepRollerOmega(sr.motorDrive, sr.omegaW, 0.0, h);
                        continue;
                    }

                    anyContact = true;
                    sr.hadContact = true;
                    // Discrete-time Coulomb stick-slip bound: tangential friction cannot overshoot
                    // zero slip within one substep (prevents energy/spin blowup under deep compression).
                    if (ftN > 1e-6 && slipW > 1e-9)
                    {
                        const double slipSpeed = slipW / ftN;
                        const double invEffMassTan = (1.0 / mBall) + (rBall * rBall / IBall) + (rEff * rEff * sr.invInertia);
                        const double ftStickMax = slipSpeed / (invEffMassTan * h);
                        if (ftN > ftStickMax)
                        {
                            const double scale = ftStickMax / ftN;
                            const glm::dvec3 d0C = p3d - rCenter;
                            const glm::dvec3 dPerpC = d0C - sr.prepared.uAxis * glm::dot(d0C, sr.prepared.uAxis);
                            const double dLen = glm::length(dPerpC);
                            if (dLen > 1e-7)
                            {
                                const glm::dvec3 nC = dPerpC / dLen;
                                const glm::dvec3 fNorm = nC * fnN;
                                const glm::dvec3 fTan = fBall - fNorm;
                                fBall = fNorm + fTan * scale;
                                tBall *= scale;
                                loadTau *= scale;
                                ftN = ftStickMax;
                                slipW = ftN * slipSpeed;
                            }
                        }
                    }
                    stepForce += fBall;
                    // Rate-dependent viscoelastic rolling resistance (Brilliantov-Poeschel) on actively
                    // driven compliant roller-foam contacts: negligible at low spin / unpowered rollers,
                    // but scales with circumferential deformation speed |rBall * wAxis| so a foam ball
                    // cannot spin in place at zero-slip (w = vSurf / rBall) forever inside a driven cradle.
                    if (!ar.spec.isRigidWheel && fnN > 1e-6 && std::abs(sr.omegaW * rEff) > 0.5)
                    {
                        const double wAxis = glm::dot(w3d, sr.prepared.uAxis);
                        const double vSpin = rBall * std::abs(wAxis);
                        if (vSpin > 0.10)
                        {
                            const double cRR = std::min(0.40, 0.12 * (1.0 - sr.prepared.eEff) * vSpin);
                            const double maxTauRR = std::abs(wAxis) * IBall / h;
                            const double tauRR = std::min(cRR * rBall * fnN, maxTauRR);
                            tBall -= sr.prepared.uAxis * ((wAxis > 0.0 ? 1.0 : -1.0) * tauRR);
                        }
                    }
                    stepTorque += tBall;
                    const glm::dvec3 fReact = -fBall;
                    sr.reactionForceSum += fReact;
                    {
                        const double wgt = glm::length(fReact);
                        sr.reactionContactSum += cpWorld * wgt;
                        sr.reactionContactWeight += wgt;
                    }
                    sr.loadTorqueSum += loadTau;
                    sr.omegaW = StepSubstepRollerOmega(sr.motorDrive, sr.omegaW, loadTau, h);

                    maxPenetrationM = std::max(maxPenetrationM, penM);
                    avgNormalForceN += fnN * (1.0 / static_cast<double>(kSubSteps));
                    avgTractionForceN += ftN * (1.0 / static_cast<double>(kSubSteps));
                    workJ += slipW * h;
                }

                v3d += (stepForce / mBall + g3d) * h;
                p3d += v3d * h;
                w3d += (stepTorque / IBall) * h;
                forceSumTotal += stepForce;
                torqueSumTotal += stepTorque;

                // Impenetrable solid roller/hub core guard: prevents extreme-speed impacts or
                // pile/braking pushes from clipping balls through rigid flywheels or compliant hubs.
                if (!np.isDisk)
                {
                    const double tNext = (k + 1) * h;
                    for (auto& sr : candRollers)
                    {
                        const auto& ar = activeRollers[sr.rollerIdx];
                        const double rEff = (ar.maxDiameterExpansionM > 1e-6)
                            ? RollerComponent::ComputeEffectiveRadiusM(
                                ar.baseRadiusM, ar.maxDiameterExpansionM, ar.expansionRefRpm, sr.omegaW)
                            : ar.spec.radiusM;
                        const glm::dvec3 rCenter = glm::dvec3(ar.kin.center) + glm::dvec3(ar.kin.linearVelocity) * tNext;
                        double totalPenM = 0.0, coreLoadTau = 0.0;
                        glm::dvec3 coreReactForce(0.0), coreReactPt(0.0);
                        if (EnforceRollerCoreGuard(
                                ar, rEff, rBall, mBall, IBall, sr.prepared.muEff, sr.prepared.eEff, sr.invInertia, h,
                                rCenter, pPrev, p3d, v3d, w3d, sr.omegaW,
                                totalPenM, coreLoadTau, coreReactForce, coreReactPt))
                        {
                            anyContact = true;
                            sr.hadContact = true;
                            sr.loadTorqueSum += coreLoadTau;
                            sr.reactionForceSum += coreReactForce;
                            const double wgt = glm::length(coreReactForce);
                            sr.reactionContactSum += coreReactPt * wgt;
                            sr.reactionContactWeight += wgt;
                            maxPenetrationM = std::max(maxPenetrationM, totalPenM);
                        }
                    }

                    // Floor-plane support inside roller substeps for floor-resting balls:
                    // downward intake rollers compress balls against the field floor (y = 0 in engine coords).
                    // Without a floor clamp here, p3d.y sinks below rBall during substeps, weakening roller
                    // squeeze delta, sending a downward secantVel into Jolt's rigid floor, and causing
                    // FinalizeAnalyticContacts to reject analyticEndVel on the floor rebound.
                    if (worldGravity.y < -1.0f && p0.y >= rBall - 0.02 && p3d.y < rBall)
                    {
                        p3d.y = rBall;
                        if (v3d.y < 0.0)
                        {
                            const double jFloorN = -mBall * v3d.y;
                            v3d.y = 0.0;
                            const double muFloor = std::min(0.65, ballSpec.surfaceFriction > 0.01 ? ballSpec.surfaceFriction : 0.65);
                            const glm::dvec3 rBot(0.0, -rBall, 0.0);
                            const glm::dvec3 vBot = glm::dvec3(v3d.x, 0.0, v3d.z) + glm::cross(w3d, rBot);
                            const glm::dvec3 vBotTan(vBot.x, 0.0, vBot.z);
                            const double slipFloor = glm::length(vBotTan);
                            if (slipFloor > 1e-5)
                            {
                                const double invEffFloor = (1.0 / mBall) + (rBall * rBall / IBall);
                                const double jTFloorMag = std::min(muFloor * jFloorN, slipFloor / invEffFloor);
                                const glm::dvec3 jTFloor = -(vBotTan / slipFloor) * jTFloorMag;
                                v3d += jTFloor / mBall;
                                w3d += glm::cross(rBot, jTFloor) / IBall;
                            }
                        }
                    }
                }
            }

            if (anyContact)
            {
                if (!np.isDisk)
                {
                    // Hand off exact sub-stepped end position via secant velocity and restore exact
                    // sub-stepped end velocity in FinalizeAnalyticContacts (matching Section 3),
                    // preventing single-step AddForce Euler overshoot into opposing rollers while
                    // preserving Jolt collisions against walls, floor, and other game pieces.
                    const glm::dvec3 secantD = (p3d - p0) / dt;
                    if (std::isfinite(secantD.x) && std::isfinite(secantD.y) && std::isfinite(secantD.z) &&
                        std::isfinite(v3d.x) && std::isfinite(v3d.y) && std::isfinite(v3d.z) &&
                        std::isfinite(w3d.x) && std::isfinite(w3d.y) && std::isfinite(w3d.z))
                    {
                        const glm::vec3 secantVel = piece->customSolverManaged
                            ? glm::vec3(static_cast<float>(secantD.x), static_cast<float>(secantD.y), static_cast<float>(secantD.z))
                            : (glm::vec3(static_cast<float>(secantD.x), static_cast<float>(secantD.y), static_cast<float>(secantD.z))
                               - worldGravity * static_cast<float>(dt * gravFactor));
                        if (piece->customSolverManaged)
                        {
                            piece->customSecantVel = secantVel;
                            piece->angularVelocity = glm::vec3(static_cast<float>(w3d.x), static_cast<float>(w3d.y), static_cast<float>(w3d.z));
                            piece->customRollerPending = true;
                        }
                        else
                        {
                            bi->SetLinearVelocity(ballBodyID, JPH::Vec3(secantVel.x, secantVel.y, secantVel.z));
                            bi->SetAngularVelocity(ballBodyID, JPH::Vec3(
                                static_cast<float>(w3d.x),
                                static_cast<float>(w3d.y),
                                static_cast<float>(w3d.z)));
                            bi->ActivateBody(ballBodyID);
                        }

                        piece->hasAnalyticChannelState = true;
                        anyAnalyticChannelSet = true;
                        piece->analyticExpectedPos = glm::vec3(static_cast<float>(p3d.x), static_cast<float>(p3d.y), static_cast<float>(p3d.z));
                        piece->analyticEndVel = glm::vec3(static_cast<float>(v3d.x), static_cast<float>(v3d.y), static_cast<float>(v3d.z));
                        piece->analyticEndAngularVel = glm::vec3(static_cast<float>(w3d.x), static_cast<float>(w3d.y), static_cast<float>(w3d.z));
                        piece->hasSinglePlaneAxis = false;
                    }
                }
                else
                {
                    const glm::dvec3 avgForce = forceSumTotal / static_cast<double>(kSubSteps);
                    const glm::dvec3 avgTorque = torqueSumTotal / static_cast<double>(kSubSteps);
                    if (std::isfinite(avgForce.x) && std::isfinite(avgForce.y) && std::isfinite(avgForce.z) &&
                        std::isfinite(avgTorque.x) && std::isfinite(avgTorque.y) && std::isfinite(avgTorque.z))
                    {
                        if (piece->customSolverManaged)
                        {
                            piece->customPendingForce += glm::vec3(
                                static_cast<float>(avgForce.x),
                                static_cast<float>(avgForce.y),
                                static_cast<float>(avgForce.z));
                            piece->customPendingTorque += glm::vec3(
                                static_cast<float>(avgTorque.x),
                                static_cast<float>(avgTorque.y),
                                static_cast<float>(avgTorque.z));
                            piece->customRollerPending = true;
                        }
                        else
                        {
                            // Apply integrated average force at ball COM and tangential torque separately
                            // so spin torque (r x F_t) is applied once without double-counting.
                            bi->AddForce(ballBodyID, JPH::Vec3(
                                static_cast<float>(avgForce.x),
                                static_cast<float>(avgForce.y),
                                static_cast<float>(avgForce.z)));
                            bi->AddTorque(ballBodyID, JPH::Vec3(
                                static_cast<float>(avgTorque.x),
                                static_cast<float>(avgTorque.y),
                                static_cast<float>(avgTorque.z)));
                            bi->ActivateBody(ballBodyID);
                        }
                    }
                }

                for (const auto& sr : candRollers)
                {
                    if (!sr.hadContact) continue;
                    const auto& ar = activeRollers[sr.rollerIdx];
                    const JPH::BodyID targetBodyID = ar.reactionBodyID;
                    if (!targetBodyID.IsInvalid())
                    {
                        const glm::dvec3 avgReact = sr.reactionForceSum / static_cast<double>(kSubSteps);
                        const glm::dvec3 cp = sr.reactionContactWeight > 1e-9
                            ? (sr.reactionContactSum / sr.reactionContactWeight)
                            : glm::dvec3(ar.kin.center);
                        bi->AddForce(targetBodyID,
                            JPH::Vec3(static_cast<float>(avgReact.x), static_cast<float>(avgReact.y), static_cast<float>(avgReact.z)),
                            JPH::RVec3(static_cast<float>(cp.x), static_cast<float>(cp.y), static_cast<float>(cp.z)));
                    }
                    if (ar.fw)
                    {
                        ar.fw->externalLoadTorqueNm += (sr.loadTorqueSum / static_cast<double>(kSubSteps)) * ar.toFlywheelScale;
                        ar.fw->externalLoadRemainingS = std::max(ar.fw->externalLoadRemainingS, dt);
                    }
                }

                piece->currentCompressionM = std::max(piece->currentCompressionM, maxPenetrationM);
                piece->currentNormalForceN += avgNormalForceN;
                piece->currentTractionForceN += avgTractionForceN;
                piece->cumulativeWorkJ += workJ;
                scratch.touchedEntities.push_back(np.entity);
            }
        }
        FlushSummaryTouches(&scene, scratch.touchedEntities, anyAnalyticChannelSet);
    }

    void RollerContactSystem::FinalizeAnalyticContacts(Core::ECS::Core::Scene& scene, Robot::AssembledRobot& robot)
    {
        if (!robot.physicsSystem || !robot.physicsSystem->GetJoltContext().IsInitialized())
        {
            return;
        }
        if (!GetSceneSummary(&scene).anyAnalyticChannelSet)
        {
            return;
        }
        auto& bi = robot.physicsSystem->GetJoltContext().GetPhysicsSystem().GetBodyInterfaceNoLock();

        const int32_t robotSlot = static_cast<int32_t>(robot.slotIndex);
        scene.Each<GamePieceComponent>([&](Core::ECS::Core::Entity pEntity, GamePieceComponent& pieceRef)
        {
            auto* piece = &pieceRef;
            if (!piece->hasAnalyticChannelState) return;
            if (piece->ownerRobotSlot >= 0 && piece->ownerRobotSlot != robotSlot) return;
            piece->hasAnalyticChannelState = false;

            auto* pieceRb = scene.GetComponent<RigidBodyComponent>(pEntity);
            if (piece->customSolverManaged)
            {
                auto* t = scene.GetComponent<Core::ECS::Components::TransformComponent>(pEntity);
                if (!t) return;
                const glm::vec3 dPos = t->position - piece->analyticExpectedPos;
                constexpr float kMaxUndeflectedPosDriftM = 0.0005f;
                if (piece->hasSinglePlaneAxis)
                {
                    const glm::vec3 dPosPlane = dPos - piece->analyticPlaneAxis * glm::dot(dPos, piece->analyticPlaneAxis);
                    if (glm::length(dPosPlane) < kMaxUndeflectedPosDriftM)
                    {
                        const glm::vec3 postVel = piece->linearVelocity;
                        const glm::vec3 postAng = piece->angularVelocity;
                        const glm::vec3 endVelPlane = piece->analyticEndVel - piece->analyticPlaneAxis * glm::dot(piece->analyticEndVel, piece->analyticPlaneAxis);
                        const glm::vec3 axialVel = piece->analyticPlaneAxis * glm::dot(postVel, piece->analyticPlaneAxis);
                        const glm::vec3 finalVel = endVelPlane + axialVel;
                        const float axialDefl = std::abs(glm::dot(dPos, piece->analyticPlaneAxis));
                        const glm::vec3 finalAng = (axialDefl > 0.0003f)
                            ? ((postAng - piece->analyticPlaneAxis * glm::dot(postAng, piece->analyticPlaneAxis))
                               + piece->analyticPlaneAxis * glm::dot(piece->analyticEndAngularVel, piece->analyticPlaneAxis))
                            : piece->analyticEndAngularVel;
                        piece->linearVelocity = finalVel;
                        piece->angularVelocity = finalAng;
                        piece->customAnalyticApplied = true;
                        if (pieceRb) { pieceRb->linearVelocity = finalVel; pieceRb->angularVelocity = finalAng; }
                    }
                }
                else if (glm::length(dPos) < kMaxUndeflectedPosDriftM)
                {
                    piece->linearVelocity = piece->analyticEndVel;
                    piece->angularVelocity = piece->analyticEndAngularVel;
                    piece->customAnalyticApplied = true;
                    if (pieceRb) { pieceRb->linearVelocity = piece->analyticEndVel; pieceRb->angularVelocity = piece->analyticEndAngularVel; }
                }
                return;
            }

            JPH::BodyID ballBodyID = !piece->bodyID.IsInvalid() ? piece->bodyID
                : (pieceRb && !pieceRb->bodyID.IsInvalid() ? pieceRb->bodyID : JPH::BodyID());
            if (ballBodyID.IsInvalid() || !bi.IsAdded(ballBodyID)) return;

            JPH::RVec3 jpPost = bi.GetPosition(ballBodyID);
            glm::vec3 postPos(static_cast<float>(jpPost.GetX()), static_cast<float>(jpPost.GetY()), static_cast<float>(jpPost.GetZ()));
            glm::vec3 dPos = postPos - piece->analyticExpectedPos;

            // Only restore analytic tangent speed if Jolt did not materially deflect the ball
            // against another body (e.g. chassis wall, net, or stacked balls). Overwriting Jolt
            // collision rebounds back into analyticEndVel replays the wall impact every step.
            constexpr float kMaxUndeflectedPosDriftM = 0.0005f;
            if (piece->hasSinglePlaneAxis)
            {
                glm::vec3 dPosPlane = dPos - piece->analyticPlaneAxis * glm::dot(dPos, piece->analyticPlaneAxis);
                if (glm::length(dPosPlane) < kMaxUndeflectedPosDriftM)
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
                    piece->linearVelocity = finalVel;
                    piece->angularVelocity = finalAng;

                    if (pieceRb)
                    {
                        pieceRb->linearVelocity = finalVel;
                        pieceRb->angularVelocity = finalAng;
                    }
                }
            }
            else if (glm::length(dPos) < kMaxUndeflectedPosDriftM)
            {
                bi.SetLinearVelocity(ballBodyID, JPH::Vec3(piece->analyticEndVel.x, piece->analyticEndVel.y, piece->analyticEndVel.z));
                bi.SetAngularVelocity(ballBodyID, JPH::Vec3(piece->analyticEndAngularVel.x, piece->analyticEndAngularVel.y, piece->analyticEndAngularVel.z));
                piece->linearVelocity = piece->analyticEndVel;
                piece->angularVelocity = piece->analyticEndAngularVel;
                if (pieceRb)
                {
                    pieceRb->linearVelocity = piece->analyticEndVel;
                    pieceRb->angularVelocity = piece->analyticEndAngularVel;
                }
            }
        });
    }
}

