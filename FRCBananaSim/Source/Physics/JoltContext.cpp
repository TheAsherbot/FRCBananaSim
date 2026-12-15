/**
 * @file JoltContext.cpp
 * @brief Implementation of the Jolt Physics subsystem wrapper and collision filter tables.
 */

#include "JoltContext.h"
#include "Physics/Components/ColliderComponent.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Utils/Log.h"
#include <iostream>
#include <unordered_map>

#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/IssueReporting.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/CollideShape.h>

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
        // Body pairs with an accepted (blocking) one-way
        // contact, refcounted by sub-shape contact. Latched
        // until separation so a ball bouncing off the blocked
        // side (velocity now along the allowed direction)
        // cannot slip through on the rebound.
        std::unordered_map<uint64_t, int> oneWayBlockedPairs;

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

        void ApplyMaterialPairSettings(
            const JPH::Body& inBody1,
            const JPH::Body& inBody2,
            const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings) const
        {
            std::lock_guard<std::mutex> lock(materialMutex);
            if (!hasMaterialLibrary)
            {
                return;
            }
            auto it1 = bodyMaterials.find(inBody1.GetID().GetIndexAndSequenceNumber());
            auto it2 = bodyMaterials.find(inBody2.GetID().GetIndexAndSequenceNumber());
            if (it1 == bodyMaterials.end() || it2 == bodyMaterials.end())
            {
                return;
            }
            const auto props = materialLibrary.ResolveContactProperties(it1->second, it2->second);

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
            // An accepted one-way contact is a blocking one:
            // latch the pair until separation (see
            // oneWayBlockedPairs).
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
            // Resting on the entry face, then pushed the
            // allowed way: persisted contacts are not
            // re-validated, so sensor this contact out or the
            // gate would block the very direction it allows.
            // Entry side only (center still on the -dir side
            // of the gate center): a ball rebounding off the
            // blocked side is on the exit side and stays
            // solid until it separates.
            std::lock_guard<std::mutex> lock(materialMutex);
            OneWayGate gate; const JPH::Body* other = nullptr;
            if (!FindOneWayGate(inBody1, inBody2, gate, other))
                return;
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
        physicsSystem->Update(deltaTime, collisionSteps, tempAllocator.get(), jobSystem.get());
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
}