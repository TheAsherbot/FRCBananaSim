/**
 * @file JoltContext.cpp
 * @brief Implementation of the Jolt Physics subsystem wrapper and collision filter tables.
 */

#include "JoltContext.h"
#include "Physics/Components/ColliderComponent.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Utils/Log.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <unordered_map>
#include <vector>

#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/IssueReporting.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/CollideShape.h>

#include <atomic>
#include <cstdarg>
#include <mutex>
#include <thread>

namespace FRCBananaSim::Physics
{
    namespace
    {
        std::mutex g_joltGlobalMutex;
        int g_joltGlobalRefCount = 0;
        bool g_joltAllocatorRegistered = false;
    }
    /**
     * @brief Custom Jolt trace handler routing messages to the SIM_LOG system.
     * @param format Printf-style format string.
     */
    static void JoltTraceCallback(const char* format, ...)
    {
        va_list args;
        va_start(args, format);
        char buffer[1024];
        vsnprintf(buffer, sizeof(buffer), format, args);
        va_end(args);
        SIM_LOG_DEBUG("[Jolt] " << buffer);
    }

#ifdef JPH_ENABLE_ASSERTS
    /**
     * @brief Custom Jolt assertion failure handler.
     * @param expression Failed condition expression string.
     * @param message Optional diagnostic message.
     * @param file Source file name.
     * @param line Source line number.
     * @return True to trigger breakpoint in attached debugger.
     */
    static bool JoltAssertCallback(const char* expression, const char* message, const char* file, JPH::uint line)
    {
        SIM_LOG_ERROR("[Jolt Assert] " << (file ? file : "") << ":" << line << ": (" << (expression ? expression : "") << ") " << (message ? message : ""));
        return true;
    }
#endif

    /**
     * @class BPLayerInterfaceImpl
     * @brief Maps ObjectLayers to BroadPhaseLayers.
     */
    class BPLayerInterfaceImpl final : public JPH::BroadPhaseLayerInterface
    {
    public:
        BPLayerInterfaceImpl()
        {
            objectToBroadPhase[ObjectLayers::NonMoving] = BroadPhaseLayers::NonMoving;
            objectToBroadPhase[ObjectLayers::Moving] = BroadPhaseLayers::Moving;
            objectToBroadPhase[ObjectLayers::Sensor] = BroadPhaseLayers::Sensor;
            objectToBroadPhase[ObjectLayers::GamePiece] = BroadPhaseLayers::Moving;
            objectToBroadPhase[ObjectLayers::Ground] = BroadPhaseLayers::NonMoving;
            objectToBroadPhase[ObjectLayers::KinematicTracker] = BroadPhaseLayers::Sensor;
        }

        virtual JPH::uint GetNumBroadPhaseLayers() const override
        {
            return BroadPhaseLayers::NumLayers;
        }

        virtual JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer inLayer) const override
        {
            if (inLayer < ObjectLayers::NumLayers)
            {
                return objectToBroadPhase[inLayer];
            }
            return BroadPhaseLayers::NonMoving;
        }

#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
        virtual const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer inLayer) const override
        {
            switch (static_cast<JPH::BroadPhaseLayer::Type>(inLayer))
            {
            case static_cast<JPH::BroadPhaseLayer::Type>(BroadPhaseLayers::NonMoving): return "NON_MOVING";
            case static_cast<JPH::BroadPhaseLayer::Type>(BroadPhaseLayers::Moving):    return "MOVING";
            case static_cast<JPH::BroadPhaseLayer::Type>(BroadPhaseLayers::Sensor):    return "SENSOR";
            default:                                                                    return "UNKNOWN";
            }
        }
#endif

    private:
        JPH::BroadPhaseLayer objectToBroadPhase[ObjectLayers::NumLayers];
    };

    /**
     * @class ObjectVsBroadPhaseLayerFilterImpl
     * @brief Determines whether an ObjectLayer should test for collision against a BroadPhaseLayer.
     */
    class ObjectVsBroadPhaseLayerFilterImpl final : public JPH::ObjectVsBroadPhaseLayerFilter
    {
    public:
        virtual bool ShouldCollide(JPH::ObjectLayer inLayer1, JPH::BroadPhaseLayer inLayer2) const override
        {
            switch (inLayer1)
            {
            case ObjectLayers::NonMoving:
            case ObjectLayers::Ground:
                // Static field and ground only collide with moving bodies (including game pieces)
                return inLayer2 == BroadPhaseLayers::Moving;

            case ObjectLayers::Moving:
                // Moving collides with everything
                return true;

            case ObjectLayers::Sensor:
                // Sensors detect moving objects (including game pieces)
                return inLayer2 == BroadPhaseLayers::Moving;

            case ObjectLayers::GamePiece:
                // Game pieces collide with static ground/field, dynamic moving bodies, and sensor triggers
                return inLayer2 == BroadPhaseLayers::NonMoving ||
                    inLayer2 == BroadPhaseLayers::Moving ||
                    inLayer2 == BroadPhaseLayers::Sensor;

            default:
                return false;
            }
        }
    };

    /**
     * @class ObjectLayerPairFilterImpl
     * @brief Determines whether two ObjectLayers can produce contact constraints.
     */
    class ObjectLayerPairFilterImpl final : public JPH::ObjectLayerPairFilter
    {
    public:
        virtual bool ShouldCollide(JPH::ObjectLayer inLayer1, JPH::ObjectLayer inLayer2) const override
        {
            switch (inLayer1)
            {
            case ObjectLayers::NonMoving:
            case ObjectLayers::Ground:
                return inLayer2 == ObjectLayers::Moving || inLayer2 == ObjectLayers::GamePiece;

            case ObjectLayers::Moving:
                return inLayer2 == ObjectLayers::NonMoving ||
                    inLayer2 == ObjectLayers::Ground ||
                    inLayer2 == ObjectLayers::Moving ||
                    inLayer2 == ObjectLayers::Sensor ||
                    inLayer2 == ObjectLayers::GamePiece;

            case ObjectLayers::Sensor:
                return inLayer2 == ObjectLayers::Moving || inLayer2 == ObjectLayers::GamePiece;

            case ObjectLayers::GamePiece:
                return inLayer2 == ObjectLayers::NonMoving ||
                    inLayer2 == ObjectLayers::Ground ||
                    inLayer2 == ObjectLayers::Moving ||
                    inLayer2 == ObjectLayers::Sensor ||
                    inLayer2 == ObjectLayers::GamePiece;

            default:
                return false;
            }
        }
    };

    /**
     * @class ContactListenerImpl
     * @brief Validates contact points to enforce sub-shape role semantics (e.g. ignore_ball).
     */
    class ContactListenerImpl final : public JPH::ContactListener
    {
    public:
        bool analyticArcRampsEnabled = false;
        mutable std::mutex materialMutex;
        bool hasMaterialLibrary = false;
        Robot::Schema::MaterialLibrary materialLibrary;
        std::unordered_map<uint32_t, std::string> bodyMaterials;
        // Resolved material-pair cache: ResolveContactProperties
        // builds a heap string key per contact per step; with
        // 1000+ awake contacts that allocation+hash serialized
        // Jolt's job threads. Key = ordered pair of name hashes.
        mutable std::unordered_map<uint64_t, Robot::Schema::MaterialPairProperties> materialPairCache;

        // One-way gates (field colliders): body id -> allowed
        // travel direction + gate center (engine frame).
        struct OneWayGate {
            JPH::Vec3 allowedDir{0, -1, 0};
            JPH::Vec3 center{0, 0, 0};
            bool piecesOnly = true;
            // Closed flap (human player): solid both ways.
            // Open: one-way along allowedDir.
            bool open = true;
        };
        std::unordered_map<uint32_t, OneWayGate> oneWayGates;
        // Lock-free gate count: contact callbacks run on Jolt job
        // threads; when no gates exist (most fields) they must not
        // serialize on materialMutex twice per contact.
        std::atomic<size_t> oneWayGateCount{ 0 };
        // Body pairs with an accepted (blocking) one-way
        // contact, refcounted by sub-shape contact. Latched
        // until separation so a ball bouncing off the blocked
        // side (velocity now along the allowed direction)
        // cannot slip through on the rebound.
        std::unordered_map<uint64_t, int> oneWayBlockedPairs;

        // ---- Attached subshape overrides (tag 1..N packed in LeafShape::mUserData bits 32..47) ----
        mutable std::mutex subShapeMutex;
        std::unordered_map<uint64_t, SubShapeOverride> subShapeOverrides;

        // ---- Compliant GamePiece-vs-Moving (Robot) Hunt-Crossley contacts ----
        struct GamePieceContactProps
        {
            float complianceK = 0.0f;
            float restitutionE = 0.0f;
        };
        struct CompliantContactKey
        {
            uint32_t body1 = 0;
            uint32_t sub1 = 0;
            uint32_t body2 = 0;
            uint32_t sub2 = 0;
            bool operator==(const CompliantContactKey& o) const
            {
                return body1 == o.body1 && sub1 == o.sub1 && body2 == o.body2 && sub2 == o.sub2;
            }
        };
        struct CompliantContactKeyHash
        {
            size_t operator()(const CompliantContactKey& k) const noexcept
            {
                uint64_t h1 = (static_cast<uint64_t>(k.body1) << 32) | k.sub1;
                uint64_t h2 = (static_cast<uint64_t>(k.body2) << 32) | k.sub2;
                h1 ^= h2 * 0x9e3779b97f4a7c15ULL;
                return std::hash<uint64_t>{}(h1);
            }
        };
        struct CompliantContactEntry
        {
            JPH::BodyID body1;
            JPH::BodyID body2;
            JPH::Vec3 normal{ 0.0f, 1.0f, 0.0f }; // 1 -> 2
            float penetration = 0.0f;
            JPH::RVec3 contactPoint = JPH::RVec3::sZero();
            JPH::Vec3 relSurfaceVel{ 0.0f, 0.0f, 0.0f };
            float friction = 0.5f;
            float restitution = 0.2f;
            float complianceK = 0.0f;
        };
        mutable std::mutex compliantMutex;
        std::unordered_map<uint32_t, GamePieceContactProps> gamePieceProps;
        std::vector<CompliantContactEntry> compliantContacts;
        std::unordered_map<CompliantContactKey, size_t, CompliantContactKeyHash> compliantPairIndex;
        std::unordered_map<uint32_t, std::vector<JPH::Vec3>> pieceSupportNormals;
        std::unordered_map<uint32_t, std::vector<JPH::Vec3>> prevPieceSupportNormals;

        void BeginCompliantStep()
        {
            std::lock_guard<std::mutex> lock(compliantMutex);
            compliantContacts.clear();
            compliantPairIndex.clear();
            prevPieceSupportNormals = std::move(pieceSupportNormals);
            pieceSupportNormals.clear();
        }

        bool HandleCompliantOrSupport(
            const JPH::Body& inBody1,
            const JPH::Body& inBody2,
            const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings)
        {
            if (ioSettings.mIsSensor) return false;
            const JPH::ObjectLayer l1 = inBody1.GetObjectLayer();
            const JPH::ObjectLayer l2 = inBody2.GetObjectLayer();
            const bool gp1 = (l1 == ObjectLayers::GamePiece);
            const bool gp2 = (l2 == ObjectLayers::GamePiece);
            if (gp1 == gp2) return false;

            const JPH::Body& gpBody = gp1 ? inBody1 : inBody2;
            const JPH::Body& otherBody = gp1 ? inBody2 : inBody1;
            const JPH::ObjectLayer otherLayer = otherBody.GetObjectLayer();

            if (otherLayer == ObjectLayers::Ground || otherLayer == ObjectLayers::NonMoving)
            {
                if (inManifold.mPenetrationDepth >= -0.002f)
                {
                    const JPH::Vec3 intoGp = (gp1 ? -inManifold.mWorldSpaceNormal : inManifold.mWorldSpaceNormal)
                        .NormalizedOr(JPH::Vec3::sAxisY());
                    std::lock_guard<std::mutex> lock(compliantMutex);
                    auto& normals = pieceSupportNormals[gpBody.GetID().GetIndexAndSequenceNumber()];
                    bool duplicate = false;
                    for (const auto& existing : normals)
                    {
                        if (existing.Dot(intoGp) > 0.99f) { duplicate = true; break; }
                    }
                    if (!duplicate && normals.size() < 4)
                    {
                        normals.push_back(intoGp);
                    }
                }
                return false;
            }

            if (otherLayer != ObjectLayers::Moving) return false;

            const JPH::SubShapeID& otherSubId = gp1 ? inManifold.mSubShapeID2 : inManifold.mSubShapeID1;
            SubShapeOverride otherOv;
            if (LookupSubShapeOverride(otherBody, otherSubId, otherOv) &&
                otherOv.kind == ContactDiag::BodyKind::NetSegment)
            {
                // Nets are thin (~1 cm) containment membranes and must stay rigid so balls cannot squish through.
                return false;
            }

            GamePieceContactProps props{};
            bool hasStaticSupport = false;
            {
                const uint32_t gpId = gpBody.GetID().GetIndexAndSequenceNumber();
                std::lock_guard<std::mutex> lock(compliantMutex);
                auto it = gamePieceProps.find(gpId);
                if (it == gamePieceProps.end() || it->second.complianceK <= 0.0f)
                {
                    return false;
                }
                props = it->second;
                // Only pieces backed by immovable Ground/NonMoving supports can pinch/vault
                // the 0-gravity Jolt chassis; lifted/basket/shooter pieces must keep Jolt's
                // rigid containment so they don't slip through thin basket/hood plates.
                hasStaticSupport = (pieceSupportNormals.count(gpId) > 0) ||
                                   (prevPieceSupportNormals.count(gpId) > 0);
            }
            if (!hasStaticSupport)
            {
                return false;
            }

            // Preserve Jolt CCD / rigid stopping for high-speed shots (both normal & tangential, e.g. shooter hood)
            // or extreme bottom-out so fast balls never tunnel or deflect off curved guides.
            const JPH::RVec3 refPt = !inManifold.mRelativeContactPointsOn1.empty()
                ? inManifold.GetWorldSpaceContactPointOn1(0)
                : inBody1.GetCenterOfMassPosition();
            const JPH::Vec3 v1 = inBody1.GetPointVelocity(refPt);
            const JPH::Vec3 v2 = inBody2.GetPointVelocity(refPt);
            const float relSpeed = (v2 - v1 - ioSettings.mRelativeLinearSurfaceVelocity).Length();
            constexpr float kRigidSpeedThresholdMps = 5.0f;
            constexpr float kMaxCompliantPenetrationM = 0.065f;
            if (relSpeed > kRigidSpeedThresholdMps || inManifold.mPenetrationDepth > kMaxCompliantPenetrationM)
            {
                return false;
            }

            ioSettings.mIsSensor = true;
            if (inManifold.mPenetrationDepth <= 0.0f)
            {
                return false;
            }

            JPH::RVec3 cpAvg = inBody1.GetCenterOfMassPosition();
            const JPH::uint count = static_cast<JPH::uint>(std::min(
                inManifold.mRelativeContactPointsOn1.size(),
                inManifold.mRelativeContactPointsOn2.size()));
            if (count > 0)
            {
                JPH::Vec3 sumRel = JPH::Vec3::sZero();
                for (JPH::uint i = 0; i < count; ++i)
                {
                    sumRel += 0.5f * (inManifold.mRelativeContactPointsOn1[i] + inManifold.mRelativeContactPointsOn2[i]);
                }
                cpAvg = inManifold.mBaseOffset + sumRel / static_cast<float>(count);
            }
            else if (!inManifold.mRelativeContactPointsOn1.empty())
            {
                cpAvg = inManifold.GetWorldSpaceContactPointOn1(0);
            }

            CompliantContactEntry entry;
            entry.body1 = inBody1.GetID();
            entry.body2 = inBody2.GetID();
            entry.normal = inManifold.mWorldSpaceNormal.NormalizedOr(JPH::Vec3::sAxisY());
            entry.penetration = inManifold.mPenetrationDepth;
            entry.contactPoint = cpAvg;
            entry.relSurfaceVel = ioSettings.mRelativeLinearSurfaceVelocity;
            entry.friction = ioSettings.mCombinedFriction;
            entry.restitution = std::max(ioSettings.mCombinedRestitution, props.restitutionE);
            entry.complianceK = props.complianceK;

            const CompliantContactKey key{
                inBody1.GetID().GetIndexAndSequenceNumber(),
                inManifold.mSubShapeID1.GetValue(),
                inBody2.GetID().GetIndexAndSequenceNumber(),
                inManifold.mSubShapeID2.GetValue()
            };

            std::lock_guard<std::mutex> lock(compliantMutex);
            auto [it, inserted] = compliantPairIndex.emplace(key, compliantContacts.size());
            if (inserted)
            {
                compliantContacts.push_back(entry);
            }
            else
            {
                compliantContacts[it->second] = entry;
            }
            return true;
        }

        static uint64_t SubShapeKey(uint32_t bodyIdVal, uint16_t tag)
        {
            return (static_cast<uint64_t>(bodyIdVal) << 16) | static_cast<uint64_t>(tag);
        }

        bool LookupSubShapeOverride(const JPH::Body& body,
                                    const JPH::SubShapeID& subId,
                                    SubShapeOverride& out) const
        {
            const uint64_t ud = body.GetShape()->GetSubShapeUserData(subId);
            const uint16_t tag = Components::UnpackSubShapeTag(ud);
            if (tag == 0) return false;
            std::lock_guard<std::mutex> lock(subShapeMutex);
            auto it = subShapeOverrides.find(SubShapeKey(body.GetID().GetIndexAndSequenceNumber(), tag));
            if (it == subShapeOverrides.end()) return false;
            out = it->second;
            return true;
        }

        // ---- Contact diagnostics (opt-in recording only) ----
        std::atomic<bool> diagEnabled{false};
        int diagFocusSlot = 0;
        mutable std::mutex diagMutex;
        std::unordered_map<uint32_t, ContactDiag::BodyDebugInfo> bodyDebug;
        ContactDiag::ContactStepSample diagCurrent;
        ContactDiag::ContactStepSample diagLatest;
        uint64_t diagStepIndex = 0;
        double diagDtS = 0.005;
        bool diagHasRobotBounds = false;
        JPH::Vec3 diagBoundsMin{0, 0, 0};
        JPH::Vec3 diagBoundsMax{0, 0, 0};
        bool diagHasChassisPose = false;
        JPH::Vec3 diagChassisPos{0, 0, 0};
        JPH::Quat diagChassisRot = JPH::Quat::sIdentity();

        static ContactDiag::Vec3d ToVec3d(JPH::Vec3 v)
        {
            return {v.GetX(), v.GetY(), v.GetZ()};
        }
        static double InvMassOf(const JPH::Body& body)
        {
            if (body.GetMotionType() != JPH::EMotionType::Dynamic)
                return 0.0;
            return body.GetMotionProperties()->GetInverseMassUnchecked();
        }
        // Caller holds diagMutex.
        ContactDiag::BodyDebugInfo DebugInfoFor(const JPH::Body& body) const
        {
            auto it = bodyDebug.find(body.GetID().GetIndexAndSequenceNumber());
            if (it != bodyDebug.end()) return it->second;
            ContactDiag::BodyDebugInfo info;
            const JPH::ObjectLayer layer = body.GetObjectLayer();
            if (layer == ObjectLayers::GamePiece)
                info.kind = ContactDiag::BodyKind::GamePiece;
            else if (layer == ObjectLayers::Ground)
                info.kind = ContactDiag::BodyKind::Ground;
            else if (layer == ObjectLayers::NonMoving)
                info.kind = ContactDiag::BodyKind::Field;
            info.name = "body_" +
                std::to_string(body.GetID().GetIndexAndSequenceNumber());
            return info;
        }

        static std::string RoleFlagNames(uint32_t flags)
        {
            std::string out;
            auto add = [&](uint32_t bit, const char* name) {
                if (flags & bit) { if (!out.empty()) out += "|"; out += name; }
            };
            add(Components::ColliderRoleFlags::Structure, "structure");
            add(Components::ColliderRoleFlags::BallGuide, "ball_guide");
            add(Components::ColliderRoleFlags::RollerHousing, "roller_housing");
            add(Components::ColliderRoleFlags::IgnoreBall, "ignore_ball");
            add(Components::ColliderRoleFlags::Bumper, "bumper");
            add(Components::ColliderRoleFlags::IgnoreGround, "ignore_ground");
            add(Components::ColliderRoleFlags::IgnoreField, "ignore_field");
            add(Components::ColliderRoleFlags::AnalyticArcRamp, "analytic_arc");
            return out.empty() ? "none" : out;
        }

        void RecordContact(const JPH::Body& inBody1,
                           const JPH::Body& inBody2,
                           const JPH::ContactManifold& inManifold,
                           const JPH::ContactSettings& inSettings,
                           bool recordCompliant = false)
        {
            if (!diagEnabled.load(std::memory_order_relaxed)) return;
            if (inSettings.mIsSensor && !recordCompliant) return;
            SubShapeOverride ov1, ov2;
            const bool hasOv1 = LookupSubShapeOverride(inBody1, inManifold.mSubShapeID1, ov1);
            const bool hasOv2 = LookupSubShapeOverride(inBody2, inManifold.mSubShapeID2, ov2);
            std::lock_guard<std::mutex> lock(diagMutex);
            auto info1 = DebugInfoFor(inBody1);
            auto info2 = DebugInfoFor(inBody2);
            if (hasOv1)
            {
                info1.kind = ov1.kind;
                if (!ov1.name.empty()) info1.name = ov1.name;
            }
            if (hasOv2)
            {
                info2.kind = ov2.kind;
                if (!ov2.name.empty()) info2.name = ov2.name;
            }
            const auto category =
                ContactDiag::Classify(info1, info2, diagFocusSlot);
            const JPH::Vec3 normal = inManifold.mWorldSpaceNormal;
            const double penetration = inManifold.mPenetrationDepth;
            const uint32_t pointCount = static_cast<uint32_t>(
                inManifold.mRelativeContactPointsOn1.size());

            // Relative velocity at the first contact point, incl. spin.
            double relNormalVel = 0.0;
            JPH::Vec3 contactPoint = JPH::Vec3::sZero();
            if (pointCount > 0)
            {
                contactPoint = JPH::Vec3(
                    inManifold.GetWorldSpaceContactPointOn1(0));
                auto pointVel = [](const JPH::Body& body, JPH::Vec3 point) {
                    const JPH::Vec3 r =
                        point - JPH::Vec3(body.GetCenterOfMassPosition());
                    return body.GetLinearVelocity() +
                           body.GetAngularVelocity().Cross(r);
                };
                const JPH::Vec3 relVel =
                    pointVel(inBody2, contactPoint) -
                    pointVel(inBody1, contactPoint);
                relNormalVel = relVel.Dot(normal);
            }

            const auto est = ContactDiag::EstimateImpulse(
                penetration, relNormalVel,
                InvMassOf(inBody1), InvMassOf(inBody2),
                inSettings.mCombinedFriction, diagDtS);
            const double totalNormal = est.TotalNormalNs();

            // Impulse on body2 is along +normal, on body1 along -normal.
            // Vector-sum on the focus chassis (chassis categories) or on
            // the game piece (piece categories).
            ContactDiag::Vec3d impulseOnFocus{};
            const bool body1Focus =
                (info1.kind == ContactDiag::BodyKind::Chassis &&
                 info1.robotSlot == diagFocusSlot) ||
                info1.kind == ContactDiag::BodyKind::GamePiece;
            const bool body2Focus =
                (info2.kind == ContactDiag::BodyKind::Chassis &&
                 info2.robotSlot == diagFocusSlot) ||
                info2.kind == ContactDiag::BodyKind::GamePiece;
            if (body1Focus && !body2Focus)
                impulseOnFocus = ToVec3d(normal) * (-totalNormal);
            else if (body2Focus && !body1Focus)
                impulseOnFocus = ToVec3d(normal) * totalNormal;

            diagCurrent.categories[static_cast<size_t>(category)].Add(
                penetration, pointCount, est, impulseOnFocus);

            const bool piece1 =
                info1.kind == ContactDiag::BodyKind::GamePiece;
            const bool piece2 =
                info2.kind == ContactDiag::BodyKind::GamePiece;
            const JPH::Body* pieceBody =
                piece1 ? &inBody1 : (piece2 ? &inBody2 : nullptr);
            const bool ownRobotContact =
                category == ContactDiag::Category::PieceChassis ||
                category == ContactDiag::Category::PieceOwnLink ||
                category == ContactDiag::Category::PieceOwnNet;
            if (pieceBody && ownRobotContact && diagHasRobotBounds)
            {
                const JPH::Vec3 pp = JPH::Vec3(pieceBody->GetPosition());
                const float margin = 0.10f;
                if (pp.GetX() >= diagBoundsMin.GetX() - margin &&
                    pp.GetX() <= diagBoundsMax.GetX() + margin &&
                    pp.GetY() >= diagBoundsMin.GetY() - margin &&
                    pp.GetY() <= diagBoundsMax.GetY() + margin &&
                    pp.GetZ() >= diagBoundsMin.GetZ() - margin &&
                    pp.GetZ() <= diagBoundsMax.GetZ() + margin)
                {
                    diagCurrent.ballsInsideMaxPenetrationM = std::max(
                        diagCurrent.ballsInsideMaxPenetrationM, penetration);
                }
            }

            const bool worstCandidate =
                penetration > 0.0 &&
                (ownRobotContact ||
                 category == ContactDiag::Category::ChassisField ||
                 category == ContactDiag::Category::ChassisGround ||
                 category == ContactDiag::Category::ChassisOtherRobot);
            if (worstCandidate)
            {
                ContactDiag::WorstContact worst;
                worst.valid = true;
                worst.category = category;
                worst.penetrationM = penetration;
                worst.normalEngine = ToVec3d(normal);
                worst.pointEngine = ToVec3d(contactPoint);
                worst.body1Name = std::string(
                    ContactDiag::BodyKindName(info1.kind)) + ":" + info1.name;
                worst.body2Name = std::string(
                    ContactDiag::BodyKindName(info2.kind)) + ":" + info2.name;
                const JPH::Body& roleBody = piece1 ? inBody2 : inBody1;
                const JPH::SubShapeID& roleSub =
                    piece1 ? inManifold.mSubShapeID2 : inManifold.mSubShapeID1;
                worst.subShapeRole = RoleFlagNames(
                    Components::UnpackSubShapeRoleFlags(
                        roleBody.GetShape()->GetSubShapeUserData(roleSub)));
                if (pieceBody)
                {
                    worst.ballVelocityEngine =
                        ToVec3d(pieceBody->GetLinearVelocity());
                    worst.ballSpeedMps = worst.ballVelocityEngine.Length();
                }
                worst.relativeNormalVelocityMps = relNormalVel;
                worst.normalImpulseEstNs = totalNormal;
                ContactDiag::ConsiderWorst(diagCurrent.worst, worst);
            }
        }

        static uint64_t PairKey(uint32_t a, uint32_t b)
        {
            if (a > b) std::swap(a, b);
            return (static_cast<uint64_t>(a) << 32) | b;
        }
        // If exactly one body is a one-way gate and the other
        // body is in the gate's scope, fill gate/other and
        // return true. Caller holds materialMutex.
        bool FindOneWayGate(const JPH::Body& inBody1,
                            const JPH::Body& inBody2,
                            OneWayGate& gate,
                            const JPH::Body*& other) const
        {
            auto it1 = oneWayGates.find(
                inBody1.GetID().GetIndexAndSequenceNumber());
            auto it2 = oneWayGates.find(
                inBody2.GetID().GetIndexAndSequenceNumber());
            if ((it1 == oneWayGates.end()) ==
                (it2 == oneWayGates.end()))
                return false; // neither, or both gates
            gate = (it1 != oneWayGates.end()) ? it1->second
                                              : it2->second;
            other = (it1 != oneWayGates.end()) ? &inBody2
                                               : &inBody1;
            const JPH::ObjectLayer layer = other->GetObjectLayer();
            if (layer == ObjectLayers::GamePiece) return true;
            return !gate.piecesOnly &&
                   layer == ObjectLayers::Moving;
        }

        void ApplyMovingSubShapeSurfaceVelocity(
            const JPH::Body& inBody1,
            const JPH::Body& inBody2,
            const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings) const
        {
            if (inManifold.mRelativeContactPointsOn1.empty()) return;
            SubShapeOverride ov1, ov2;
            const bool hasOv1 = LookupSubShapeOverride(inBody1, inManifold.mSubShapeID1, ov1);
            const bool hasOv2 = LookupSubShapeOverride(inBody2, inManifold.mSubShapeID2, ov2);
            auto evalSurfaceVelWorld = [](const JPH::Body& body, const JPH::RVec3& contactWorld, const SubShapeOverride& ov) -> JPH::Vec3
            {
                if (ov.relLinearVelLocal.LengthSq() <= 1e-8f && ov.relAngularVelLocal.LengthSq() <= 1e-8f)
                {
                    return JPH::Vec3::sZero();
                }
                const JPH::Quat rot = body.GetRotation();
                const JPH::Vec3 ptLocal = rot.Conjugated() * JPH::Vec3(contactWorld - body.GetPosition());
                const JPH::Vec3 vLocal = ov.relLinearVelLocal + ov.relAngularVelLocal.Cross(ptLocal - ov.localOrigin);
                return rot * vLocal;
            };
            if (hasOv1)
            {
                const JPH::RVec3 cp1 = inManifold.GetWorldSpaceContactPointOn1(0);
                ioSettings.mRelativeLinearSurfaceVelocity -= evalSurfaceVelWorld(inBody1, cp1, ov1);
            }
            if (hasOv2 && !inManifold.mRelativeContactPointsOn2.empty())
            {
                const JPH::RVec3 cp2 = inManifold.GetWorldSpaceContactPointOn2(0);
                ioSettings.mRelativeLinearSurfaceVelocity += evalSurfaceVelWorld(inBody2, cp2, ov2);
            }
        }

        void ApplyMaterialPairSettings(
            const JPH::Body& inBody1,
            const JPH::Body& inBody2,
            const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings) const
        {
            SubShapeOverride ov1, ov2;
            const bool hasOv1 = LookupSubShapeOverride(inBody1, inManifold.mSubShapeID1, ov1);
            const bool hasOv2 = LookupSubShapeOverride(inBody2, inManifold.mSubShapeID2, ov2);

            std::lock_guard<std::mutex> lock(materialMutex);
            if (!hasMaterialLibrary)
            {
                return;
            }
            // References, not copies: this runs per contact on
            // Jolt job threads under materialMutex.
            const std::string* mat1Ptr = nullptr;
            const std::string* mat2Ptr = nullptr;
            if (hasOv1 && !ov1.materialName.empty())
            {
                mat1Ptr = &ov1.materialName;
            }
            else
            {
                auto it1 = bodyMaterials.find(inBody1.GetID().GetIndexAndSequenceNumber());
                if (it1 == bodyMaterials.end()) return;
                mat1Ptr = &it1->second;
            }
            if (hasOv2 && !ov2.materialName.empty())
            {
                mat2Ptr = &ov2.materialName;
            }
            else
            {
                auto it2 = bodyMaterials.find(inBody2.GetID().GetIndexAndSequenceNumber());
                if (it2 == bodyMaterials.end()) return;
                mat2Ptr = &it2->second;
            }
            const std::string& mat1 = *mat1Ptr;
            const std::string& mat2 = *mat2Ptr;
            const uint64_t h1 = std::hash<std::string>{}(mat1);
            const uint64_t h2 = std::hash<std::string>{}(mat2);
            const uint64_t pairKey = (h1 < h2)
                ? (h1 * 1099511628211ULL ^ h2)
                : (h2 * 1099511628211ULL ^ h1);
            auto cacheIt = materialPairCache.find(pairKey);
            if (cacheIt == materialPairCache.end())
                cacheIt = materialPairCache.emplace(pairKey,
                    materialLibrary.ResolveContactProperties(mat1, mat2)).first;
            const auto& props = cacheIt->second;

            // Use static friction near zero tangential slip and dynamic friction once sliding
            const JPH::Vec3 relVel = inBody2.GetLinearVelocity() - inBody1.GetLinearVelocity();
            const JPH::Vec3 normalVel = relVel.Dot(inManifold.mWorldSpaceNormal) * inManifold.mWorldSpaceNormal;
            const float tangentSpeed = (relVel - normalVel).Length();
            const double mu = (tangentSpeed < 0.05f) ? props.staticFriction : props.dynamicFriction;

            ioSettings.mCombinedFriction = static_cast<float>(std::max(0.0, mu));
            ioSettings.mCombinedRestitution = static_cast<float>(std::clamp(props.restitution, 0.0, 1.0));
        }

        virtual void OnContactAdded(
            const JPH::Body& inBody1,
            const JPH::Body& inBody2,
            const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings) override
        {
            ApplyMaterialPairSettings(inBody1, inBody2, inManifold, ioSettings);
            ApplyMovingSubShapeSurfaceVelocity(inBody1, inBody2, inManifold, ioSettings);
            const bool compliantHandled = HandleCompliantOrSupport(inBody1, inBody2, inManifold, ioSettings);
            RecordContact(inBody1, inBody2, inManifold, ioSettings, compliantHandled);
            // An accepted one-way contact is a blocking one:
            // latch the pair until separation (see
            // oneWayBlockedPairs).
            if (oneWayGateCount.load(std::memory_order_relaxed) == 0)
                return;
            std::lock_guard<std::mutex> lock(materialMutex);
            OneWayGate gate; const JPH::Body* other = nullptr;
            if (FindOneWayGate(inBody1, inBody2, gate, other))
                ++oneWayBlockedPairs[PairKey(
                    inBody1.GetID().GetIndexAndSequenceNumber(),
                    inBody2.GetID().GetIndexAndSequenceNumber())];
        }

        virtual void OnContactPersisted(
            const JPH::Body& inBody1,
            const JPH::Body& inBody2,
            const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings) override
        {
            ApplyMaterialPairSettings(inBody1, inBody2, inManifold, ioSettings);
            ApplyMovingSubShapeSurfaceVelocity(inBody1, inBody2, inManifold, ioSettings);
            // Resting on the entry face, then pushed the
            // allowed way: persisted contacts are not
            // re-validated, so sensor this contact out or the
            // gate would block the very direction it allows.
            // Entry side only (center still on the -dir side
            // of the gate center): a ball rebounding off the
            // blocked side is on the exit side and stays
            // solid until it separates.
            if (oneWayGateCount.load(std::memory_order_relaxed) > 0)
            {
                std::lock_guard<std::mutex> lock(materialMutex);
                OneWayGate gate; const JPH::Body* other = nullptr;
                if (FindOneWayGate(inBody1, inBody2, gate, other))
                {
                    const float along =
                        other->GetLinearVelocity().Dot(gate.allowedDir);
                    const JPH::Vec3 rel =
                        JPH::Vec3(other->GetPosition()) - gate.center;
                    // Latched blocking pair stays solid: a ball that
                    // penetrated past the gate center plane before
                    // rebounding must not sensor through.
                    const uint64_t key = PairKey(
                        inBody1.GetID().GetIndexAndSequenceNumber(),
                        inBody2.GetID().GetIndexAndSequenceNumber());
                    if (gate.open && along > 0.05f &&
                        !oneWayBlockedPairs.count(key) &&
                        rel.Dot(gate.allowedDir) < 0.0f)
                        ioSettings.mIsSensor = true;
                }
            }
            const bool compliantHandled = HandleCompliantOrSupport(inBody1, inBody2, inManifold, ioSettings);
            RecordContact(inBody1, inBody2, inManifold, ioSettings, compliantHandled);
        }

        virtual void OnContactRemoved(
            const JPH::SubShapeIDPair& inSubShapePair) override
        {
            // Deliberately do NOT clear the one-way latch
            // here: contact points churn (removed+re-added)
            // while a ball is still penetrating/rebounding,
            // and clearing then lets validate reject the
            // re-added contact and the ball slips through.
            // The latch clears in OnContactValidate once
            // the ball is clearly separated from the gate.
            (void)inSubShapePair;
        }

        virtual JPH::ValidateResult OnContactValidate(
            const JPH::Body& inBody1,
            const JPH::Body& inBody2,
            JPH::RVec3Arg inBaseOffset,
            const JPH::CollideShapeResult& inCollisionResult) override
        {
            auto getSubShapeUserData = [&](const JPH::Body& body, const JPH::SubShapeID& subShapeID) -> uint64_t
            {
                return body.GetShape()->GetSubShapeUserData(subShapeID);
            };

            // One-way gate: pass when moving along the
            // allowed direction, collide moving against it.
            // A latched blocking pair stays solid until
            // separation, whatever the rebound velocity.
            {
                std::lock_guard<std::mutex> lock(materialMutex);
                OneWayGate gate; const JPH::Body* other = nullptr;
                if (FindOneWayGate(inBody1, inBody2, gate, other))
                {
                    const uint64_t key = PairKey(
                        inBody1.GetID()
                            .GetIndexAndSequenceNumber(),
                        inBody2.GetID()
                            .GetIndexAndSequenceNumber());
                    if (oneWayBlockedPairs.count(key)) {
                        const JPH::Vec3 rel =
                            JPH::Vec3(other->GetPosition()) -
                            gate.center;
                        if (std::abs(rel.Dot(gate.allowedDir)) >
                                0.30f)
                            oneWayBlockedPairs.erase(key);
                    }
                    if (gate.open &&
                        !oneWayBlockedPairs.count(key) &&
                        other->GetLinearVelocity()
                                .Dot(gate.allowedDir) > 0.0f)
                        return JPH::ValidateResult::
                            RejectAllContactsForThisBodyPair;
                }
            }

            bool b1IsGamePiece = (inBody1.GetObjectLayer() == ObjectLayers::GamePiece);
            bool b2IsGamePiece = (inBody2.GetObjectLayer() == ObjectLayers::GamePiece);

            if (b1IsGamePiece != b2IsGamePiece)
            {
                const JPH::Body& otherBody = b1IsGamePiece ? inBody2 : inBody1;
                const JPH::SubShapeID& otherSubId = b1IsGamePiece ? inCollisionResult.mSubShapeID2 : inCollisionResult.mSubShapeID1;
                const uint32_t flags = Components::UnpackSubShapeRoleFlags(getSubShapeUserData(otherBody, otherSubId));
                if ((flags & (Components::ColliderRoleFlags::IgnoreBall | Components::ColliderRoleFlags::RollerHousing)) != 0u)
                {
                    return JPH::ValidateResult::RejectContact;
                }
                if (analyticArcRampsEnabled && (flags & Components::ColliderRoleFlags::AnalyticArcRamp) != 0u)
                {
                    return JPH::ValidateResult::RejectContact;
                }
            }

            auto validateMovingVsStatic = [&](const JPH::Body& staticBody, const JPH::Body& movingBody, const JPH::SubShapeID& movingSubId) -> bool
            {
                const JPH::ObjectLayer staticLayer = staticBody.GetObjectLayer();
                if (movingBody.GetObjectLayer() != ObjectLayers::Moving)
                {
                    return true;
                }
                const uint64_t userData = getSubShapeUserData(movingBody, movingSubId);
                if (staticLayer == ObjectLayers::Ground && Components::UnpackSubShapeIgnoreGround(userData))
                {
                    return false;
                }
                if (staticLayer == ObjectLayers::NonMoving && Components::UnpackSubShapeIgnoreField(userData))
                {
                    return false;
                }
                return true;
            };

            if (!validateMovingVsStatic(inBody1, inBody2, inCollisionResult.mSubShapeID2) ||
                !validateMovingVsStatic(inBody2, inBody1, inCollisionResult.mSubShapeID1))
            {
                return JPH::ValidateResult::RejectContact;
            }

            if (inBody1.GetObjectLayer() == ObjectLayers::Moving &&
                inBody2.GetObjectLayer() == ObjectLayers::Moving)
            {
                const uint64_t ud1 = getSubShapeUserData(inBody1, inCollisionResult.mSubShapeID1);
                const uint64_t ud2 = getSubShapeUserData(inBody2, inCollisionResult.mSubShapeID2);
                if (Components::UnpackSubShapeIgnoreOtherRobot(ud1) ||
                    Components::UnpackSubShapeIgnoreOtherRobot(ud2))
                {
                    return JPH::ValidateResult::RejectContact;
                }
            }

            return JPH::ValidateResult::AcceptContact;
        }
    };

    JoltContext::JoltContext()
        : isInitialized(false),
        tempAllocator(nullptr),
        jobSystem(nullptr),
        broadPhaseLayerInterface(nullptr),
        objectVsBroadPhaseLayerFilter(nullptr),
        objectLayerPairFilter(nullptr),
        physicsSystem(nullptr)
    {}

    JoltContext::~JoltContext()
    {
        if (isInitialized)
        {
            Shutdown();
        }
    }

    bool JoltContext::Initialize()
    {
        if (isInitialized)
        {
            return true;
        }

        SIM_PROFILE_SCOPE("JoltContext::Initialize");

        // 1. Install callbacks
        JPH::Trace = JoltTraceCallback;
        JPH_IF_ENABLE_ASSERTS(JPH::AssertFailed = JoltAssertCallback;)

        // 2. Global allocation & type registrations (ref-counted across JoltContext instances)
        {
            std::lock_guard<std::mutex> lock(g_joltGlobalMutex);
            if (g_joltGlobalRefCount == 0)
            {
                if (!g_joltAllocatorRegistered)
                {
                    JPH::RegisterDefaultAllocator();
                    g_joltAllocatorRegistered = true;
                }
                if (JPH::Factory::sInstance == nullptr)
                {
                    JPH::Factory::sInstance = new JPH::Factory();
                }
                JPH::RegisterTypes();
            }
            ++g_joltGlobalRefCount;
        }

        // 3. Allocators and job system
        tempAllocator = std::make_unique<JPH::TempAllocatorImpl>(PhysicsConfig::tempAllocatorBytes);
        // Thread pool: a full field (456 pieces) on one thread
        // ate 70+ ms/frame.
        jobSystem = std::make_unique<JPH::JobSystemThreadPool>(
            JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers,
            std::max(1u, std::thread::hardware_concurrency() > 1
                             ? std::thread::hardware_concurrency() - 1
                             : 1u));

        // 4. Broadphase & layer filter interfaces
        broadPhaseLayerInterface = std::make_unique<BPLayerInterfaceImpl>();
        objectVsBroadPhaseLayerFilter = std::make_unique<ObjectVsBroadPhaseLayerFilterImpl>();
        objectLayerPairFilter = std::make_unique<ObjectLayerPairFilterImpl>();

        // 5. PhysicsSystem instance
        physicsSystem = std::make_unique<JPH::PhysicsSystem>();
        physicsSystem->Init(
            PhysicsConfig::maxBodies,
            PhysicsConfig::numBodyMutexes,
            PhysicsConfig::maxBodyPairs,
            PhysicsConfig::maxContactConstraints,
            *broadPhaseLayerInterface,
            *objectVsBroadPhaseLayerFilter,
            *objectLayerPairFilter
        );

        // 6. Physics world configuration
        physicsSystem->SetGravity(JPH::Vec3(0.0f, -9.80665f, 0.0f));

        contactListener = std::make_unique<ContactListenerImpl>();
        physicsSystem->SetContactListener(contactListener.get());

        JPH::PhysicsSettings settings = physicsSystem->GetPhysicsSettings();
        settings.mNumVelocitySteps = PhysicsConfig::defaultVelocitySteps;
        settings.mNumPositionSteps = PhysicsConfig::defaultPositionSteps;
        settings.mBaumgarte = PhysicsConfig::defaultBaumgarte;
        settings.mDeterministicSimulation = true;
        // Balls in touching grids/piles jitter above Jolt's default
        // 0.03 m/s sleep threshold and stay awake forever, so a
        // 411-ball field solves every contact island every step and
        // cost grows as more of the pile wakes. Foam pieces at
        // <0.10 m/s point velocity are at rest for gameplay; let
        // them sleep (wake on real contact still applies).
        settings.mPointVelocitySleepThreshold = 0.10f;
        settings.mTimeBeforeSleep = 0.25f;
        physicsSystem->SetPhysicsSettings(settings);

        isInitialized = true;
        SIM_LOG_INFO("Jolt Physics initialized successfully (200 Hz fixed tick, 0.0 damping).");
        return true;
    }

    void JoltContext::Shutdown()
    {
        if (!isInitialized)
        {
            return;
        }

        SIM_PROFILE_SCOPE("JoltContext::Shutdown");

        if (physicsSystem)
        {
            physicsSystem->SetContactListener(nullptr);
        }
        contactListener.reset();
        physicsSystem.reset();
        objectLayerPairFilter.reset();
        objectVsBroadPhaseLayerFilter.reset();
        broadPhaseLayerInterface.reset();
        jobSystem.reset();
        tempAllocator.reset();

        {
            std::lock_guard<std::mutex> lock(g_joltGlobalMutex);
            if (g_joltGlobalRefCount > 0)
            {
                --g_joltGlobalRefCount;
                if (g_joltGlobalRefCount == 0)
                {
                    JPH::UnregisterTypes();
                    delete JPH::Factory::sInstance;
                    JPH::Factory::sInstance = nullptr;
                }
            }
        }

        isInitialized = false;
        SIM_LOG_INFO("Jolt Physics shut down cleanly.");
    }

    void JoltContext::Step(float deltaTime)
    {
        if (!isInitialized)
        {
            return;
        }

        SIM_PROFILE_SCOPE("JoltContext::Step");
        constexpr int collisionSteps = 1;

        // Contact diagnostics: capture focus chassis velocity/pose and
        // own-robot bounds before the step, aggregates during it (in
        // the contact listener), velocity + inside-ball stats after.
        const bool diag = contactListener &&
            contactListener->diagEnabled.load(std::memory_order_relaxed);
        JPH::BodyID diagChassisId;
        if (diag)
        {
            auto& listener = *contactListener;
            std::lock_guard<std::mutex> lock(listener.diagMutex);
            listener.diagCurrent = ContactDiag::ContactStepSample{};
            listener.diagCurrent.valid = true;
            listener.diagCurrent.stepIndex = listener.diagStepIndex;
            listener.diagCurrent.dtS = deltaTime;
            listener.diagDtS = deltaTime;
            listener.diagHasRobotBounds = false;
            listener.diagHasChassisPose = false;
            const auto& lockInterface =
                physicsSystem->GetBodyLockInterfaceNoLock();
            for (const auto& [id, info] : listener.bodyDebug)
            {
                if (info.robotSlot != listener.diagFocusSlot ||
                    !ContactDiag::IsRobotKind(info.kind))
                    continue;
                const JPH::Body* body =
                    lockInterface.TryGetBody(JPH::BodyID(id));
                if (!body) continue;
                const JPH::AABox bounds = body->GetWorldSpaceBounds();
                if (!listener.diagHasRobotBounds)
                {
                    listener.diagBoundsMin = bounds.mMin;
                    listener.diagBoundsMax = bounds.mMax;
                    listener.diagHasRobotBounds = true;
                }
                else
                {
                    listener.diagBoundsMin = JPH::Vec3::sMin(
                        listener.diagBoundsMin, bounds.mMin);
                    listener.diagBoundsMax = JPH::Vec3::sMax(
                        listener.diagBoundsMax, bounds.mMax);
                }
                if (info.kind == ContactDiag::BodyKind::Chassis)
                {
                    diagChassisId = JPH::BodyID(id);
                    listener.diagChassisPos = JPH::Vec3(body->GetPosition());
                    listener.diagChassisRot = body->GetRotation();
                    listener.diagHasChassisPose = true;
                    listener.diagCurrent.chassisVelBeforeEngineMps =
                        ContactListenerImpl::ToVec3d(body->GetLinearVelocity());
                    listener.diagCurrent.chassisAngVelBeforeEngineRadS =
                        ContactListenerImpl::ToVec3d(body->GetAngularVelocity());
                }
            }
        }

        if (contactListener)
        {
            contactListener->BeginCompliantStep();
        }

        physicsSystem->Update(deltaTime, collisionSteps, tempAllocator.get(), jobSystem.get());

        if (deltaTime > 0.0f && contactListener && !contactListener->compliantContacts.empty())
        {
            const auto& lockInterface = physicsSystem->GetBodyLockInterfaceNoLock();
            JPH::BodyInterface& bodyInterface = physicsSystem->GetBodyInterfaceNoLock();

            for (const auto& c : contactListener->compliantContacts)
            {
                JPH::Body* b1 = lockInterface.TryGetBody(c.body1);
                JPH::Body* b2 = lockInterface.TryGetBody(c.body2);
                if (!b1 || !b2) continue;

                const bool dyn1 = b1->IsDynamic();
                const bool dyn2 = b2->IsDynamic();
                if (!dyn1 && !dyn2) continue;

                if (dyn1 && !b1->IsActive()) bodyInterface.ActivateBody(c.body1);
                if (dyn2 && !b2->IsActive()) bodyInterface.ActivateBody(c.body2);

                const float delta = std::max(0.0f, c.penetration);
                if (delta <= 0.0f || c.complianceK <= 0.0f) continue;

                const float invM1 = dyn1 ? b1->GetMotionProperties()->GetInverseMass() : 0.0f;
                const float invM2 = dyn2 ? b2->GetMotionProperties()->GetInverseMass() : 0.0f;
                const JPH::Mat44 invI1 = dyn1 ? b1->GetInverseInertia() : JPH::Mat44::sZero();
                const JPH::Mat44 invI2 = dyn2 ? b2->GetInverseInertia() : JPH::Mat44::sZero();

                const JPH::Vec3 r1 = JPH::Vec3(c.contactPoint - b1->GetCenterOfMassPosition());
                const JPH::Vec3 r2 = JPH::Vec3(c.contactPoint - b2->GetCenterOfMassPosition());

                auto effectiveInvMass = [&](const JPH::Vec3& dir) -> float
                {
                    float eff = invM1 + invM2;
                    if (dyn1)
                    {
                        const JPH::Vec3 rXu = r1.Cross(dir);
                        eff += rXu.Dot(invI1.Multiply3x3(rXu));
                    }
                    if (dyn2)
                    {
                        const JPH::Vec3 rXu = r2.Cross(dir);
                        eff += rXu.Dot(invI2.Multiply3x3(rXu));
                    }
                    return std::max(eff, 1e-6f);
                };

                const JPH::Vec3 v1Cp = b1->GetPointVelocity(c.contactPoint);
                const JPH::Vec3 v2Cp = b2->GetPointVelocity(c.contactPoint);
                const JPH::Vec3 vRel = v2Cp - v1Cp - c.relSurfaceVel;
                const float vRelN = vRel.Dot(c.normal);

                // Implicit backward-Euler Hunt-Crossley normal force:
                // F_n = max(0, (k*delta^1.5 - (k_lin*dt + c_eff)*vRelN) / (1 + (k_lin*dt + c_eff)*dt*invM_eff))
                const float sqrtDelta = std::sqrt(delta);
                const float fSpring = c.complianceK * delta * sqrtDelta;
                const float kLin = 1.5f * c.complianceK * sqrtDelta;
                const float alpha = 1.5f * (1.0f - std::clamp(c.restitution, 0.0f, 0.99f)) /
                                    std::max(std::abs(vRelN), 0.50f);
                const float cEff = fSpring * alpha;
                const float cTotal = kLin * deltaTime + cEff;
                const float invMEffN = effectiveInvMass(c.normal);
                const float denom = 1.0f + cTotal * deltaTime * invMEffN;
                const float fN = std::max(0.0f, (fSpring - cTotal * vRelN) / denom);
                const float jN = fN * deltaTime;
                if (jN <= 0.0f) continue;

                JPH::Vec3 jTotal = jN * c.normal;

                if (c.friction > 0.0f)
                {
                    const JPH::Vec3 vRelT = vRel - vRelN * c.normal;
                    const float speedT = vRelT.Length();
                    if (speedT > 1e-5f)
                    {
                        const JPH::Vec3 tHat = vRelT / speedT;
                        const float invMEffT = effectiveInvMass(tHat);
                        const float jTStop = speedT / invMEffT;
                        const float jT = std::min(c.friction * jN, jTStop);
                        jTotal -= jT * tHat;
                    }
                }

                if (dyn1) b1->AddImpulse(-jTotal, c.contactPoint);
                if (dyn2) b2->AddImpulse(jTotal, c.contactPoint);
            }

            // Prevent post-Update compliant forces from pushing grounded balls through Floor/Field supports.
            for (const auto& [gpIdVal, normals] : contactListener->pieceSupportNormals)
            {
                JPH::Body* gpBody = lockInterface.TryGetBody(JPH::BodyID(gpIdVal));
                if (!gpBody || !gpBody->IsDynamic()) continue;
                JPH::Vec3 v = gpBody->GetLinearVelocity();
                bool changed = false;
                for (int iter = 0; iter < 2; ++iter)
                {
                    for (const auto& uSup : normals)
                    {
                        const float vInto = v.Dot(uSup);
                        if (vInto < 0.0f)
                        {
                            v -= vInto * uSup;
                            changed = true;
                        }
                    }
                }
                if (changed)
                {
                    gpBody->SetLinearVelocity(v);
                }
            }
        }

        if (diag)
        {
            auto& listener = *contactListener;
            std::lock_guard<std::mutex> lock(listener.diagMutex);
            const auto& lockInterface =
                physicsSystem->GetBodyLockInterfaceNoLock();
            if (!diagChassisId.IsInvalid())
            {
                if (const JPH::Body* body =
                        lockInterface.TryGetBody(diagChassisId))
                {
                    listener.diagCurrent.chassisVelAfterEngineMps =
                        ContactListenerImpl::ToVec3d(body->GetLinearVelocity());
                    listener.diagCurrent.chassisAngVelAfterEngineRadS =
                        ContactListenerImpl::ToVec3d(body->GetAngularVelocity());
                }
            }
            // Balls inside own-robot bounds: count + fastest.
            if (listener.diagHasRobotBounds)
            {
                const float margin = 0.10f;
                for (const auto& [id, info] : listener.bodyDebug)
                {
                    if (info.kind != ContactDiag::BodyKind::GamePiece)
                        continue;
                    const JPH::Body* body =
                        lockInterface.TryGetBody(JPH::BodyID(id));
                    if (!body) continue;
                    const JPH::Vec3 pp = JPH::Vec3(body->GetPosition());
                    if (pp.GetX() < listener.diagBoundsMin.GetX() - margin ||
                        pp.GetX() > listener.diagBoundsMax.GetX() + margin ||
                        pp.GetY() < listener.diagBoundsMin.GetY() - margin ||
                        pp.GetY() > listener.diagBoundsMax.GetY() + margin ||
                        pp.GetZ() < listener.diagBoundsMin.GetZ() - margin ||
                        pp.GetZ() > listener.diagBoundsMax.GetZ() + margin)
                        continue;
                    ++listener.diagCurrent.ballsInsideRobot;
                    listener.diagCurrent.ballsInsideMaxSpeedMps = std::max(
                        listener.diagCurrent.ballsInsideMaxSpeedMps,
                        static_cast<double>(body->GetLinearVelocity().Length()));
                }
            }
            // Worst contact points in focus chassis frame.
            if (listener.diagHasChassisPose)
            {
                const JPH::Quat invRot =
                    listener.diagChassisRot.Conjugated();
                for (auto& worst : listener.diagCurrent.worst)
                {
                    if (!worst.valid) continue;
                    const JPH::Vec3 point(
                        static_cast<float>(worst.pointEngine.x),
                        static_cast<float>(worst.pointEngine.y),
                        static_cast<float>(worst.pointEngine.z));
                    worst.pointRobotFrame = ContactListenerImpl::ToVec3d(
                        invRot * (point - listener.diagChassisPos));
                }
            }
            listener.diagLatest = listener.diagCurrent;
            ++listener.diagStepIndex;
        }
    }

    void JoltContext::OptimizeBroadPhase()
    {
        if (isInitialized && physicsSystem)
        {
            physicsSystem->OptimizeBroadPhase();
        }
    }

    JPH::PhysicsSystem& JoltContext::GetPhysicsSystem()
    {
        return *physicsSystem;
    }

    const JPH::PhysicsSystem& JoltContext::GetPhysicsSystem() const
    {
        return *physicsSystem;
    }

    JPH::BodyInterface& JoltContext::GetBodyInterface()
    {
        return physicsSystem->GetBodyInterface();
    }

    const JPH::BodyInterface& JoltContext::GetBodyInterface() const
    {
        return physicsSystem->GetBodyInterface();
    }

    bool JoltContext::IsInitialized() const
    {
        return isInitialized;
    }

    void JoltContext::SetAnalyticArcRampsEnabled(bool enabled)
    {
        if (contactListener)
        {
            contactListener->analyticArcRampsEnabled = enabled;
        }
    }

    bool JoltContext::IsAnalyticArcRampsEnabled() const
    {
        return contactListener ? contactListener->analyticArcRampsEnabled : false;
    }

    void JoltContext::SetMaterialLibrary(const Robot::Schema::MaterialLibrary& materials)
    {
        if (!contactListener) return;
        std::lock_guard<std::mutex> lock(contactListener->materialMutex);
        contactListener->materialLibrary = materials;
        contactListener->materialPairCache.clear();
        contactListener->hasMaterialLibrary = true;
    }

    void JoltContext::RegisterBodyMaterial(JPH::BodyID bodyId, const std::string& materialName)
    {
        if (!contactListener || bodyId.IsInvalid() || materialName.empty()) return;
        std::lock_guard<std::mutex> lock(contactListener->materialMutex);
        contactListener->bodyMaterials[bodyId.GetIndexAndSequenceNumber()] = materialName;
    }

    void JoltContext::UnregisterBodyMaterial(JPH::BodyID bodyId)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        std::lock_guard<std::mutex> lock(contactListener->materialMutex);
        contactListener->bodyMaterials.erase(bodyId.GetIndexAndSequenceNumber());
    }

    void JoltContext::RegisterOneWayBody(JPH::BodyID bodyId,
                                         JPH::Vec3 allowedDirEngine,
                                         JPH::Vec3 centerEngine,
                                         bool piecesOnly,
                                         bool startOpen)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        const float len = allowedDirEngine.Length();
        if (len < 1e-6f) return;
        std::lock_guard<std::mutex> lock(contactListener->materialMutex);
        contactListener->oneWayGates[
            bodyId.GetIndexAndSequenceNumber()] =
            {allowedDirEngine / len, centerEngine, piecesOnly,
             startOpen};
        contactListener->oneWayGateCount.store(
            contactListener->oneWayGates.size(),
            std::memory_order_relaxed);
    }

    void JoltContext::SetOneWayBodyOpen(JPH::BodyID bodyId,
                                        bool open)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        std::lock_guard<std::mutex> lock(
            contactListener->materialMutex);
        auto it = contactListener->oneWayGates.find(
            bodyId.GetIndexAndSequenceNumber());
        if (it != contactListener->oneWayGates.end())
            it->second.open = open;
    }

    void JoltContext::UnregisterOneWayBody(JPH::BodyID bodyId)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        std::lock_guard<std::mutex> lock(contactListener->materialMutex);
        const uint32_t id = bodyId.GetIndexAndSequenceNumber();
        contactListener->oneWayGates.erase(id);
        contactListener->oneWayGateCount.store(
            contactListener->oneWayGates.size(),
            std::memory_order_relaxed);
        for (auto it = contactListener->oneWayBlockedPairs.begin();
             it != contactListener->oneWayBlockedPairs.end();)
        {
            const uint32_t a = static_cast<uint32_t>(it->first >> 32);
            const uint32_t b = static_cast<uint32_t>(it->first);
            if (a == id || b == id)
                it = contactListener->oneWayBlockedPairs.erase(it);
            else
                ++it;
        }
    }

    void JoltContext::SetContactDiagnosticsEnabled(bool enabled, int focusSlot)
    {
        if (!contactListener) return;
        std::lock_guard<std::mutex> lock(contactListener->diagMutex);
        contactListener->diagFocusSlot = focusSlot;
        contactListener->diagEnabled.store(enabled,
                                           std::memory_order_relaxed);
        if (enabled)
        {
            contactListener->diagLatest = ContactDiag::ContactStepSample{};
            contactListener->diagStepIndex = 0;
        }
    }

    bool JoltContext::IsContactDiagnosticsEnabled() const
    {
        return contactListener &&
            contactListener->diagEnabled.load(std::memory_order_relaxed);
    }

    void JoltContext::RegisterBodyDebugInfo(
        JPH::BodyID bodyId, const ContactDiag::BodyDebugInfo& info)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        std::lock_guard<std::mutex> lock(contactListener->diagMutex);
        contactListener->bodyDebug[
            bodyId.GetIndexAndSequenceNumber()] = info;
    }

    void JoltContext::UnregisterBodyDebugInfo(JPH::BodyID bodyId)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        std::lock_guard<std::mutex> lock(contactListener->diagMutex);
        contactListener->bodyDebug.erase(
            bodyId.GetIndexAndSequenceNumber());
    }

    void JoltContext::RegisterSubShapeOverride(
        JPH::BodyID bodyId, uint16_t tag, const SubShapeOverride& info)
    {
        if (!contactListener || bodyId.IsInvalid() || tag == 0) return;
        std::lock_guard<std::mutex> lock(contactListener->subShapeMutex);
        contactListener->subShapeOverrides[
            ContactListenerImpl::SubShapeKey(bodyId.GetIndexAndSequenceNumber(), tag)] = info;
    }

    void JoltContext::UpdateSubShapeMotion(
        JPH::BodyID bodyId, uint16_t tag,
        JPH::Vec3 localOrigin,
        JPH::Vec3 relLinearVelLocal,
        JPH::Vec3 relAngularVelLocal)
    {
        if (!contactListener || bodyId.IsInvalid() || tag == 0) return;
        std::lock_guard<std::mutex> lock(contactListener->subShapeMutex);
        auto it = contactListener->subShapeOverrides.find(
            ContactListenerImpl::SubShapeKey(bodyId.GetIndexAndSequenceNumber(), tag));
        if (it != contactListener->subShapeOverrides.end())
        {
            it->second.localOrigin = localOrigin;
            it->second.relLinearVelLocal = relLinearVelLocal;
            it->second.relAngularVelLocal = relAngularVelLocal;
        }
    }

    void JoltContext::UnregisterBodySubShapeOverrides(JPH::BodyID bodyId)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        std::lock_guard<std::mutex> lock(contactListener->subShapeMutex);
        const uint32_t targetId = bodyId.GetIndexAndSequenceNumber();
        for (auto it = contactListener->subShapeOverrides.begin();
             it != contactListener->subShapeOverrides.end();)
        {
            if (static_cast<uint32_t>(it->first >> 16) == targetId)
                it = contactListener->subShapeOverrides.erase(it);
            else
                ++it;
        }
    }

    void JoltContext::RegisterGamePieceProps(JPH::BodyID bodyId, float complianceK, float restitutionE)
    {
        if (!contactListener || bodyId.IsInvalid() || complianceK <= 0.0f) return;
        std::lock_guard<std::mutex> lock(contactListener->compliantMutex);
        contactListener->gamePieceProps[bodyId.GetIndexAndSequenceNumber()] = {
            complianceK,
            std::clamp(restitutionE, 0.0f, 1.0f)
        };
    }

    void JoltContext::UnregisterGamePieceProps(JPH::BodyID bodyId)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        std::lock_guard<std::mutex> lock(contactListener->compliantMutex);
        const uint32_t id = bodyId.GetIndexAndSequenceNumber();
        contactListener->gamePieceProps.erase(id);
        contactListener->pieceSupportNormals.erase(id);
        contactListener->prevPieceSupportNormals.erase(id);
    }

    ContactDiag::ContactStepSample
    JoltContext::GetLatestContactDiagnostics() const
    {
        if (!contactListener) return {};
        std::lock_guard<std::mutex> lock(contactListener->diagMutex);
        return contactListener->diagLatest;
    }
}
