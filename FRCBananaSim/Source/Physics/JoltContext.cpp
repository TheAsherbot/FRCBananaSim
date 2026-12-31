/**
 * @file JoltContext.cpp
 * @brief Implementation of the Jolt Physics subsystem wrapper and collision filter tables.
 */

#include "JoltContext.h"
#include "Physics/Components/ColliderComponent.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Telemetry/SliceProfileStats.h"
#include "Utils/Log.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/IssueReporting.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Body/BodyFilter.h>

#include <atomic>
#include <array>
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
            objectToBroadPhase[ObjectLayers::SetupRobot] = BroadPhaseLayers::Moving;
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

            case ObjectLayers::SetupRobot:
                // Setup chassis only tests against the static tree
                // (Ground lives there; pair filter rejects field).
                return inLayer2 == BroadPhaseLayers::NonMoving;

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
                return inLayer2 == ObjectLayers::Moving || inLayer2 == ObjectLayers::GamePiece;

            case ObjectLayers::Ground:
                return inLayer2 == ObjectLayers::Moving || inLayer2 == ObjectLayers::GamePiece ||
                    inLayer2 == ObjectLayers::SetupRobot;

            case ObjectLayers::SetupRobot:
                return inLayer2 == ObjectLayers::Ground;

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
     * @brief Lock-free, flat-indexed contact listener for material pair resolution,
     *        sub-shape role filtering, one-way gates, and Hunt-Crossley compliant contacts.
     */
    class ContactListenerImpl final : public JPH::ContactListener
    {
    public:
        static inline std::atomic<uint64_t> s_nextListenerEpoch{1};
        const uint64_t instanceEpoch = s_nextListenerEpoch.fetch_add(1, std::memory_order_relaxed);

        std::atomic<bool> analyticArcRampsEnabled{false};

        // ---- Flat material pair lookup table (mutated only at setup outside Step()) ----
        struct FlatContactPairProps
        {
            float staticFriction = 0.7f;
            float dynamicFriction = 0.6f;
            float restitution = 0.0f;
        };
        bool hasMaterialLibrary = false;
        Robot::Schema::MaterialLibrary materialLibrary;
        std::unordered_map<std::string, uint16_t> materialNameToId;
        std::vector<std::string> idToMaterialName{ "" }; // 0 = unset/none
        std::vector<FlatContactPairProps> pairPropsTable;
        size_t materialStride = 1;

        uint16_t InternMaterial(const std::string& name)
        {
            if (name.empty()) return 0;
            auto it = materialNameToId.find(name);
            if (it != materialNameToId.end()) return it->second;
            const uint16_t newId = static_cast<uint16_t>(idToMaterialName.size());
            materialNameToId.emplace(name, newId);
            idToMaterialName.push_back(name);
            RebuildMaterialPairTable();
            return newId;
        }

        void RebuildMaterialPairTable()
        {
            materialStride = idToMaterialName.size();
            pairPropsTable.assign(materialStride * materialStride, FlatContactPairProps{});
            if (!hasMaterialLibrary) return;
            for (size_t i = 1; i < materialStride; ++i)
            {
                for (size_t j = i; j < materialStride; ++j)
                {
                    const auto props = materialLibrary.ResolveContactProperties(
                        idToMaterialName[i], idToMaterialName[j]);
                    FlatContactPairProps flat;
                    flat.staticFriction = static_cast<float>(props.staticFriction);
                    flat.dynamicFriction = static_cast<float>(props.dynamicFriction);
                    flat.restitution = static_cast<float>(std::clamp(props.restitution, 0.0, 1.0));
                    pairPropsTable[i * materialStride + j] = flat;
                    pairPropsTable[j * materialStride + i] = flat;
                }
            }
        }

        // ---- One-way gates (field colliders) ----
        struct OneWayGate
        {
            JPH::Vec3 allowedDir{0, -1, 0};
            JPH::Vec3 center{0, 0, 0};
            bool piecesOnly = true;
            bool open = true;
        };
        // Read-only during PhysicsSystem::Update(); shard oneWayEvents apply deterministically after Update().
        std::unordered_set<uint64_t> oneWayBlockedPairs;
        std::atomic<bool> hasOneWayEvents{false};

        // ---- Attached subshape overrides (flat per-body vector indexed by tag) ----
        struct SubShapeFlatOverride
        {
            bool valid = false;
            ContactDiag::BodyKind kind = ContactDiag::BodyKind::Unknown;
            int robotSlot = 0;
            uint16_t materialId = 0;
            std::string materialName;
            std::string name;
            JPH::Vec3 localOrigin{0, 0, 0};
            JPH::Vec3 relLinearVelLocal{0, 0, 0};
            JPH::Vec3 relAngularVelLocal{0, 0, 0};
        };

        // ---- Compliant GamePiece-vs-Moving (Robot) Hunt-Crossley contacts ----
        struct GamePieceContactProps
        {
            float complianceK = 0.0f;
            float restitutionE = 0.0f;
        };

        std::atomic<uint32_t> compliantPieceCount{0};

        static constexpr uint8_t kSlotFlagOneWayGate = 1u << 0;
        static constexpr uint8_t kSlotFlagGamePieceProps = 1u << 1;
        static constexpr uint8_t kSlotFlagSubShapes = 1u << 2;

        // Hot per-body contact metadata (8 bytes/slot -> 80 KB total, L1/L2 friendly).
        struct HotBodySlot
        {
            uint32_t bodyIdVal = 0xFFFFFFFFu;
            uint16_t materialId = 0;
            uint8_t flags = 0;
            uint8_t pad = 0;
        };

        // Cold per-body contact metadata (accessed only when corresponding hot flag bit is set).
        struct ColdBodySlot
        {
            OneWayGate oneWayGate{};
            GamePieceContactProps gamePieceProps{};
            std::vector<SubShapeFlatOverride> subShapes;
        };

        std::vector<HotBodySlot> hotBodySlots{ PhysicsConfig::maxBodies };
        std::vector<ColdBodySlot> coldBodySlots{ PhysicsConfig::maxBodies };

        HotBodySlot& EnsureHotSlot(JPH::BodyID bodyId, ColdBodySlot*& outCold)
        {
            const uint32_t idx = bodyId.GetIndex();
            const uint32_t idVal = bodyId.GetIndexAndSequenceNumber();
            HotBodySlot& slot = hotBodySlots[idx];
            ColdBodySlot& cold = coldBodySlots[idx];
            if (slot.bodyIdVal != idVal)
            {
                if (slot.flags & kSlotFlagGamePieceProps)
                {
                    compliantPieceCount.fetch_sub(1, std::memory_order_relaxed);
                }
                slot.bodyIdVal = idVal;
                slot.materialId = 0;
                slot.flags = 0;
                cold.oneWayGate = OneWayGate{};
                cold.gamePieceProps = GamePieceContactProps{};
                cold.subShapes.clear();
            }
            outCold = &cold;
            return slot;
        }

        const HotBodySlot* FindHotSlot(const JPH::Body& body) const noexcept
        {
            const JPH::BodyID id = body.GetID();
            const uint32_t idx = id.GetIndex();
            if (idx >= hotBodySlots.size()) return nullptr;
            const HotBodySlot& slot = hotBodySlots[idx];
            return (slot.bodyIdVal == id.GetIndexAndSequenceNumber()) ? &slot : nullptr;
        }

        HotBodySlot* FindHotSlotMutable(JPH::BodyID id, ColdBodySlot*& outCold) noexcept
        {
            const uint32_t idx = id.GetIndex();
            if (idx >= hotBodySlots.size())
            {
                outCold = nullptr;
                return nullptr;
            }
            HotBodySlot& slot = hotBodySlots[idx];
            if (slot.bodyIdVal != id.GetIndexAndSequenceNumber())
            {
                outCold = nullptr;
                return nullptr;
            }
            outCold = &coldBodySlots[idx];
            return &slot;
        }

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
            CompliantContactKey key{};
        };

        struct SupportNormalSample
        {
            JPH::BodyID gpBodyId;
            JPH::Vec3 intoGp{ 0.0f, 1.0f, 0.0f };
        };

        struct OneWayEvent
        {
            uint64_t key = 0;
            bool add = true;
        };

        static constexpr size_t kMaxWorkerShards = 128;
        struct alignas(64) CompliantThreadShard
        {
            std::vector<CompliantContactEntry> compliantContacts;
            std::vector<SupportNormalSample> supportNormals;
            std::vector<OneWayEvent> oneWayEvents;
        };
        std::array<CompliantThreadShard, kMaxWorkerShards> workerShards{};
        std::atomic<uint32_t> nextShardIdx{0};

        std::vector<uint8_t> prevSupportFlag = std::vector<uint8_t>(PhysicsConfig::maxBodies, 0);
        std::vector<uint8_t> currSupportSeen = std::vector<uint8_t>(PhysicsConfig::maxBodies, 0);
        struct BodySupportNormals
        {
            JPH::BodyID bodyId;
            uint8_t count = 0;
            std::array<JPH::Vec3, 4> normals{};
        };
        std::vector<BodySupportNormals> currSupportNormals = std::vector<BodySupportNormals>(PhysicsConfig::maxBodies);
        std::vector<uint32_t> prevSupportActiveIndices;
        std::vector<uint32_t> currSupportActiveIndices;

        std::vector<CompliantContactEntry> compliantContacts;
        std::vector<SupportNormalSample> supportNormalsScratch_;
        std::vector<OneWayEvent> oneWayEventsScratch_;

        CompliantThreadShard& GetThreadShard() noexcept
        {
            thread_local uint64_t t_lastEpoch = 0;
            thread_local uint32_t t_shardIdx = 0;
            if (t_lastEpoch != instanceEpoch)
            {
                t_lastEpoch = instanceEpoch;
                t_shardIdx = nextShardIdx.fetch_add(1, std::memory_order_relaxed) % static_cast<uint32_t>(kMaxWorkerShards);
            }
            return workerShards[t_shardIdx];
        }

        void BeginCompliantStep()
        {
            compliantContacts.clear();
            hasOneWayEvents.store(false, std::memory_order_relaxed);

            for (const uint32_t idx : prevSupportActiveIndices)
            {
                prevSupportFlag[idx] = 0;
            }
            prevSupportActiveIndices.clear();

            for (const uint32_t idx : currSupportActiveIndices)
            {
                prevSupportFlag[idx] = 1;
                prevSupportActiveIndices.push_back(idx);
                currSupportSeen[idx] = 0;
                currSupportNormals[idx].count = 0;
            }
            currSupportActiveIndices.clear();

            const uint32_t shardCount = std::min<uint32_t>(
                nextShardIdx.load(std::memory_order_relaxed),
                static_cast<uint32_t>(kMaxWorkerShards));
            for (uint32_t s = 0; s < shardCount; ++s)
            {
                workerShards[s].compliantContacts.clear();
                workerShards[s].supportNormals.clear();
                workerShards[s].oneWayEvents.clear();
            }
        }

        void FinalizeCompliantStep()
        {
            const uint32_t shardCount = std::min<uint32_t>(
                nextShardIdx.load(std::memory_order_relaxed),
                static_cast<uint32_t>(kMaxWorkerShards));

            if (hasOneWayEvents.load(std::memory_order_relaxed))
            {
                oneWayEventsScratch_.clear();
                for (uint32_t s = 0; s < shardCount; ++s)
                {
                    const auto& ev = workerShards[s].oneWayEvents;
                    oneWayEventsScratch_.insert(oneWayEventsScratch_.end(), ev.begin(), ev.end());
                }
                std::sort(oneWayEventsScratch_.begin(), oneWayEventsScratch_.end(),
                    [](const OneWayEvent& a, const OneWayEvent& b)
                    {
                        if (a.key != b.key) return a.key < b.key;
                        return !a.add && b.add; // erase before add for same key if both ever occurred
                    });
                for (const auto& ev : oneWayEventsScratch_)
                {
                    if (ev.add) oneWayBlockedPairs.insert(ev.key);
                    else oneWayBlockedPairs.erase(ev.key);
                }
            }

            for (uint32_t s = 0; s < shardCount; ++s)
            {
                const auto& shard = workerShards[s];
                compliantContacts.insert(compliantContacts.end(), shard.compliantContacts.begin(), shard.compliantContacts.end());
            }

            if (compliantContacts.size() > 1)
            {
                auto keyLess = [](const CompliantContactKey& a, const CompliantContactKey& b)
                {
                    if (a.body1 != b.body1) return a.body1 < b.body1;
                    if (a.sub1 != b.sub1) return a.sub1 < b.sub1;
                    if (a.body2 != b.body2) return a.body2 < b.body2;
                    return a.sub2 < b.sub2;
                };
                std::sort(compliantContacts.begin(), compliantContacts.end(),
                    [&](const CompliantContactEntry& a, const CompliantContactEntry& b)
                    {
                        if (!(a.key == b.key)) return keyLess(a.key, b.key);
                        return a.penetration < b.penetration;
                    });
                // Keep last (largest penetration) entry for each unique contact key deterministically.
                size_t writeIdx = 0;
                for (size_t i = 0; i < compliantContacts.size(); ++i)
                {
                    if (i + 1 == compliantContacts.size() || !(compliantContacts[i].key == compliantContacts[i + 1].key))
                    {
                        if (writeIdx != i) compliantContacts[writeIdx] = compliantContacts[i];
                        ++writeIdx;
                    }
                }
                compliantContacts.resize(writeIdx);
            }

            const bool hasCompliant = !compliantContacts.empty();
            supportNormalsScratch_.clear();
            for (uint32_t s = 0; s < shardCount; ++s)
            {
                const auto& snVec = workerShards[s].supportNormals;
                supportNormalsScratch_.insert(supportNormalsScratch_.end(), snVec.begin(), snVec.end());
            }
            if (!supportNormalsScratch_.empty())
            {
                std::sort(supportNormalsScratch_.begin(), supportNormalsScratch_.end(),
                    [](const SupportNormalSample& a, const SupportNormalSample& b)
                    {
                        const uint32_t aid = a.gpBodyId.GetIndexAndSequenceNumber();
                        const uint32_t bid = b.gpBodyId.GetIndexAndSequenceNumber();
                        if (aid != bid) return aid < bid;
                        if (a.intoGp.GetX() != b.intoGp.GetX()) return a.intoGp.GetX() < b.intoGp.GetX();
                        if (a.intoGp.GetY() != b.intoGp.GetY()) return a.intoGp.GetY() < b.intoGp.GetY();
                        return a.intoGp.GetZ() < b.intoGp.GetZ();
                    });

                for (const auto& sn : supportNormalsScratch_)
                {
                    const uint32_t gpIdx = sn.gpBodyId.GetIndex();
                    auto& dst = currSupportNormals[gpIdx];
                    if (currSupportSeen[gpIdx] == 0)
                    {
                        currSupportSeen[gpIdx] = 1;
                        dst.bodyId = sn.gpBodyId;
                        currSupportActiveIndices.push_back(gpIdx);
                        if (!hasCompliant)
                        {
                            // Mark seen so BeginCompliantStep clears prevSupportFlag; normals aren't used without compliant contacts.
                            dst.count = 1;
                            continue;
                        }
                    }
                    else if (!hasCompliant)
                    {
                        continue;
                    }
                    bool duplicate = false;
                    for (uint8_t k = 0; k < dst.count; ++k)
                    {
                        if (dst.normals[k].Dot(sn.intoGp) > 0.99f)
                        {
                            duplicate = true;
                            break;
                        }
                    }
                    if (!duplicate && dst.count < 4)
                    {
                        dst.normals[dst.count++] = sn.intoGp;
                    }
                }
            }
        }

        const SubShapeFlatOverride* FindSubShapeOverride(
            const HotBodySlot* slot,
            const JPH::Body& body,
            const JPH::SubShapeID& subId) const noexcept
        {
            if (!slot || !(slot->flags & kSlotFlagSubShapes)) return nullptr;
            const size_t idx = static_cast<size_t>(slot - hotBodySlots.data());
            const auto& subShapes = coldBodySlots[idx].subShapes;
            const uint64_t ud = body.GetShape()->GetSubShapeUserData(subId);
            const uint16_t tag = Components::UnpackSubShapeTag(ud);
            if (tag == 0 || tag >= subShapes.size()) return nullptr;
            const auto& entry = subShapes[tag];
            return entry.valid ? &entry : nullptr;
        }

        bool HandleCompliantOrSupport(
            const JPH::Body& inBody1,
            const JPH::Body& inBody2,
            const HotBodySlot* slot1,
            const HotBodySlot* slot2,
            const SubShapeFlatOverride* ov1,
            const SubShapeFlatOverride* ov2,
            const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings)
        {
            if (ioSettings.mIsSensor || compliantPieceCount.load(std::memory_order_relaxed) == 0) return false;
            const JPH::ObjectLayer l1 = inBody1.GetObjectLayer();
            const JPH::ObjectLayer l2 = inBody2.GetObjectLayer();
            const bool gp1 = (l1 == ObjectLayers::GamePiece);
            const bool gp2 = (l2 == ObjectLayers::GamePiece);
            if (gp1 == gp2) return false;

            const JPH::Body& gpBody = gp1 ? inBody1 : inBody2;
            const JPH::Body& otherBody = gp1 ? inBody2 : inBody1;
            const JPH::ObjectLayer otherLayer = otherBody.GetObjectLayer();
            const uint32_t gpIdx = gpBody.GetID().GetIndex();
            const HotBodySlot* gpSlot = gp1 ? slot1 : slot2;
            if (!gpSlot || !(gpSlot->flags & kSlotFlagGamePieceProps) || gpIdx >= PhysicsConfig::maxBodies)
            {
                return false;
            }

            if (otherLayer == ObjectLayers::Ground || otherLayer == ObjectLayers::NonMoving)
            {
                if (inManifold.mPenetrationDepth >= -0.002f)
                {
                    const JPH::Vec3 intoGp = gp1 ? -inManifold.mWorldSpaceNormal : inManifold.mWorldSpaceNormal;
                    GetThreadShard().supportNormals.push_back({ gpBody.GetID(), intoGp });
                }
                return false;
            }

            if (otherLayer != ObjectLayers::Moving) return false;

            const SubShapeFlatOverride* otherOv = gp1 ? ov2 : ov1;
            if (otherOv && otherOv->kind == ContactDiag::BodyKind::NetSegment)
            {
                // Nets are thin (~1 cm) containment membranes and must stay rigid so balls cannot squish through.
                return false;
            }

            const GamePieceContactProps& props = coldBodySlots[static_cast<size_t>(gpSlot - hotBodySlots.data())].gamePieceProps;
            if (props.complianceK <= 0.0f)
            {
                return false;
            }

            // Only pieces backed by immovable Ground/NonMoving supports can pinch/vault
            // the 0-gravity Jolt chassis; lifted/basket/shooter pieces must keep Jolt's
            // rigid containment so they don't slip through thin basket/hood plates.
            // Also treat balls resting on the field floor plane (bounds min Y <= 15 mm)
            // as statically supported on tick 0 so sleeping floor balls do not suffer a
            // 1-tick rigid punt before Ground contact callbacks populate prevSupportFlag.
            const bool onFloorPlane = (gpBody.GetWorldSpaceBounds().mMin.GetY() <= 0.015f);
            const bool hasStaticSupport = (prevSupportFlag[gpIdx] != 0) || onFloorPlane;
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
            entry.key = CompliantContactKey{
                inBody1.GetID().GetIndexAndSequenceNumber(),
                inManifold.mSubShapeID1.GetValue(),
                inBody2.GetID().GetIndexAndSequenceNumber(),
                inManifold.mSubShapeID2.GetValue()
            };

            GetThreadShard().compliantContacts.push_back(entry);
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
                           const HotBodySlot* slot1,
                           const HotBodySlot* slot2,
                           const SubShapeFlatOverride* ov1,
                           const SubShapeFlatOverride* ov2,
                           const JPH::ContactManifold& inManifold,
                           const JPH::ContactSettings& inSettings,
                           bool recordCompliant = false)
        {
            if (!diagEnabled.load(std::memory_order_relaxed)) return;
            if (inSettings.mIsSensor && !recordCompliant) return;
            (void)slot1;
            (void)slot2;
            std::lock_guard<std::mutex> lock(diagMutex);
            auto info1 = DebugInfoFor(inBody1);
            auto info2 = DebugInfoFor(inBody2);
            if (ov1)
            {
                info1.kind = ov1->kind;
                if (!ov1->name.empty()) info1.name = ov1->name;
            }
            if (ov2)
            {
                info2.kind = ov2->kind;
                if (!ov2->name.empty()) info2.name = ov2->name;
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
        bool FindOneWayGate(
            const JPH::Body& b1, const JPH::Body& b2,
            const HotBodySlot* slot1, const HotBodySlot* slot2,
            OneWayGate& outGate, const JPH::Body*& outOther) const noexcept
        {
            const bool g1 = (slot1 != nullptr && (slot1->flags & kSlotFlagOneWayGate));
            const bool g2 = (slot2 != nullptr && (slot2->flags & kSlotFlagOneWayGate));
            if (g1 == g2) return false;
            const HotBodySlot* gateSlot = g1 ? slot1 : slot2;
            outGate = coldBodySlots[static_cast<size_t>(gateSlot - hotBodySlots.data())].oneWayGate;
            outOther = g1 ? &b2 : &b1;
            const JPH::ObjectLayer ol = outOther->GetObjectLayer();
            if (ol == ObjectLayers::GamePiece) return true;
            if (!outGate.piecesOnly && ol == ObjectLayers::Moving) return true;
            return false;
        }

        static void ApplyMovingSubShapeSurfaceVelocity(
            const JPH::Body& inBody1,
            const JPH::Body& inBody2,
            const SubShapeFlatOverride* ov1,
            const SubShapeFlatOverride* ov2,
            const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings)
        {
            if ((!ov1 && !ov2) || inManifold.mRelativeContactPointsOn1.empty())
            {
                return;
            }
            auto evalSurfaceVelWorld = [](const JPH::Body& body, const JPH::RVec3& contactWorld, const SubShapeFlatOverride& ov) -> JPH::Vec3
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
            if (ov1)
            {
                const JPH::RVec3 cp1 = inManifold.GetWorldSpaceContactPointOn1(0);
                ioSettings.mRelativeLinearSurfaceVelocity -= evalSurfaceVelWorld(inBody1, cp1, *ov1);
            }
            if (ov2 && !inManifold.mRelativeContactPointsOn2.empty())
            {
                const JPH::RVec3 cp2 = inManifold.GetWorldSpaceContactPointOn2(0);
                ioSettings.mRelativeLinearSurfaceVelocity += evalSurfaceVelWorld(inBody2, cp2, *ov2);
            }
        }

        void ApplyMaterialPairSettings(
            const JPH::Body& inBody1,
            const JPH::Body& inBody2,
            const HotBodySlot* slot1,
            const HotBodySlot* slot2,
            const SubShapeFlatOverride* ov1,
            const SubShapeFlatOverride* ov2,
            const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings) const
        {
            Telemetry::SliceProfiler::ScopedAtomicNs matScope(
                Telemetry::SliceProfiler::IsEnabled(),
                Telemetry::SliceProfiler::Mutable().contactApplyMaterialNs);
            if (!hasMaterialLibrary) return;

            const uint16_t matId1 = (ov1 && ov1->materialId != 0)
                ? ov1->materialId
                : (slot1 ? slot1->materialId : 0);
            if (matId1 == 0) return;

            const uint16_t matId2 = (ov2 && ov2->materialId != 0)
                ? ov2->materialId
                : (slot2 ? slot2->materialId : 0);
            if (matId2 == 0) return;

            const FlatContactPairProps& props = pairPropsTable[matId1 * materialStride + matId2];

            // Use static friction near zero tangential slip and dynamic friction once sliding.
            float mu;
            if (std::abs(props.staticFriction - props.dynamicFriction) <= 1e-6f)
            {
                mu = props.staticFriction;
            }
            else
            {
                // Evaluate relative velocity at the contact point (including omega x r)
                // so a rotating bumper corner scraping a wall or robot uses dynamic friction.
                JPH::Vec3 relVel;
                if (!inManifold.mRelativeContactPointsOn1.empty() &&
                    !inManifold.mRelativeContactPointsOn2.empty())
                {
                    const JPH::RVec3 cp1 = inManifold.GetWorldSpaceContactPointOn1(0);
                    const JPH::RVec3 cp2 = inManifold.GetWorldSpaceContactPointOn2(0);
                    relVel = inBody2.GetPointVelocity(cp2) - inBody1.GetPointVelocity(cp1);
                }
                else
                {
                    relVel = inBody2.GetLinearVelocity() - inBody1.GetLinearVelocity();
                }
                if (relVel.LengthSq() < 0.0025f)
                {
                    mu = props.staticFriction;
                }
                else
                {
                    const float vn = relVel.Dot(inManifold.mWorldSpaceNormal);
                    const float tangentSpeedSq = (relVel - vn * inManifold.mWorldSpaceNormal).LengthSq();
                    mu = (tangentSpeedSq < 0.0025f) ? props.staticFriction : props.dynamicFriction;
                }
            }

            ioSettings.mCombinedFriction = std::max(0.0f, mu);
            ioSettings.mCombinedRestitution = props.restitution;
        }

        virtual void OnContactAdded(
            const JPH::Body& inBody1,
            const JPH::Body& inBody2,
            const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings) override
        {
            Telemetry::SliceProfiler::ScopedAtomicNs cbScope(
                Telemetry::SliceProfiler::IsEnabled(),
                Telemetry::SliceProfiler::Mutable().contactAddedNs,
                &Telemetry::SliceProfiler::Mutable().contactAddedCalls);
            const HotBodySlot* slot1 = FindHotSlot(inBody1);
            const HotBodySlot* slot2 = FindHotSlot(inBody2);
            const SubShapeFlatOverride* ov1 = FindSubShapeOverride(slot1, inBody1, inManifold.mSubShapeID1);
            const SubShapeFlatOverride* ov2 = FindSubShapeOverride(slot2, inBody2, inManifold.mSubShapeID2);

            ApplyMaterialPairSettings(inBody1, inBody2, slot1, slot2, ov1, ov2, inManifold, ioSettings);
            ApplyMovingSubShapeSurfaceVelocity(inBody1, inBody2, ov1, ov2, inManifold, ioSettings);
            const bool compliantHandled = HandleCompliantOrSupport(
                inBody1, inBody2, slot1, slot2, ov1, ov2, inManifold, ioSettings);
            RecordContact(inBody1, inBody2, slot1, slot2, ov1, ov2, inManifold, ioSettings, compliantHandled);

            if (((slot1 ? slot1->flags : 0u) | (slot2 ? slot2->flags : 0u)) & kSlotFlagOneWayGate)
            {
                OneWayGate gate; const JPH::Body* other = nullptr;
                if (FindOneWayGate(inBody1, inBody2, slot1, slot2, gate, other))
                {
                    // Only latch a blocking pair when the gate is closed or the body is on
                    // the blocked/exit side (rel.Dot(allowedDir) >= 0). Latching a ball on
                    // the entry/inside side of an open gate (e.g. after a brief bounce off
                    // another exiting ball) permanently welds the exit shut because it
                    // cannot back up 0.30 m against the chute slope to clear the latch.
                    const JPH::Vec3 rel = JPH::Vec3(other->GetPosition()) - gate.center;
                    if (!gate.open || rel.Dot(gate.allowedDir) >= 0.0f)
                    {
                        GetThreadShard().oneWayEvents.push_back({
                            PairKey(
                                inBody1.GetID().GetIndexAndSequenceNumber(),
                                inBody2.GetID().GetIndexAndSequenceNumber()),
                            true});
                        hasOneWayEvents.store(true, std::memory_order_relaxed);
                    }
                }
            }
        }

        virtual void OnContactPersisted(
            const JPH::Body& inBody1,
            const JPH::Body& inBody2,
            const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings) override
        {
            Telemetry::SliceProfiler::ScopedAtomicNs cbScope(
                Telemetry::SliceProfiler::IsEnabled(),
                Telemetry::SliceProfiler::Mutable().contactPersistedNs,
                &Telemetry::SliceProfiler::Mutable().contactPersistedCalls);
            const HotBodySlot* slot1 = FindHotSlot(inBody1);
            const HotBodySlot* slot2 = FindHotSlot(inBody2);
            const SubShapeFlatOverride* ov1 = FindSubShapeOverride(slot1, inBody1, inManifold.mSubShapeID1);
            const SubShapeFlatOverride* ov2 = FindSubShapeOverride(slot2, inBody2, inManifold.mSubShapeID2);

            ApplyMaterialPairSettings(inBody1, inBody2, slot1, slot2, ov1, ov2, inManifold, ioSettings);
            ApplyMovingSubShapeSurfaceVelocity(inBody1, inBody2, ov1, ov2, inManifold, ioSettings);

            if (((slot1 ? slot1->flags : 0u) | (slot2 ? slot2->flags : 0u)) & kSlotFlagOneWayGate)
            {
                OneWayGate gate; const JPH::Body* other = nullptr;
                if (FindOneWayGate(inBody1, inBody2, slot1, slot2, gate, other))
                {
                    const float along = other->GetLinearVelocity().Dot(gate.allowedDir);
                    const JPH::Vec3 rel = JPH::Vec3(other->GetPosition()) - gate.center;
                    if (gate.open && along > 0.05f && rel.Dot(gate.allowedDir) < 0.0f)
                    {
                        const uint64_t key = PairKey(
                            inBody1.GetID().GetIndexAndSequenceNumber(),
                            inBody2.GetID().GetIndexAndSequenceNumber());
                        if (!oneWayBlockedPairs.count(key))
                            ioSettings.mIsSensor = true;
                    }
                }
            }
            const bool compliantHandled = HandleCompliantOrSupport(
                inBody1, inBody2, slot1, slot2, ov1, ov2, inManifold, ioSettings);
            RecordContact(inBody1, inBody2, slot1, slot2, ov1, ov2, inManifold, ioSettings, compliantHandled);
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
            Telemetry::SliceProfiler::ScopedAtomicNs cbScope(
                Telemetry::SliceProfiler::IsEnabled(),
                Telemetry::SliceProfiler::Mutable().contactValidateNs,
                &Telemetry::SliceProfiler::Mutable().contactValidateCalls);
            auto getSubShapeUserData = [&](const JPH::Body& body, const JPH::SubShapeID& subShapeID) -> uint64_t
            {
                return body.GetShape()->GetSubShapeUserData(subShapeID);
            };

            // One-way gate: pass when moving along the
            // allowed direction, collide moving against it.
            // A latched blocking pair stays solid until
            // separation, whatever the rebound velocity.
            const HotBodySlot* slot1 = FindHotSlot(inBody1);
            const HotBodySlot* slot2 = FindHotSlot(inBody2);
            if (((slot1 ? slot1->flags : 0u) | (slot2 ? slot2->flags : 0u)) & kSlotFlagOneWayGate)
            {
                OneWayGate gate; const JPH::Body* other = nullptr;
                if (FindOneWayGate(inBody1, inBody2, slot1, slot2, gate, other))
                {
                    const uint64_t key = PairKey(
                        inBody1.GetID().GetIndexAndSequenceNumber(),
                        inBody2.GetID().GetIndexAndSequenceNumber());
                    bool blocked = (oneWayBlockedPairs.count(key) != 0);
                    if (blocked)
                    {
                        const JPH::Vec3 rel = JPH::Vec3(other->GetPosition()) - gate.center;
                        const float alongPos = rel.Dot(gate.allowedDir);
                        const float alongVel = other->GetLinearVelocity().Dot(gate.allowedDir);
                        if (std::abs(alongPos) > 0.30f ||
                            (gate.open && alongPos < -0.05f && alongVel > 0.05f))
                        {
                            GetThreadShard().oneWayEvents.push_back({ key, false });
                            hasOneWayEvents.store(true, std::memory_order_relaxed);
                            blocked = false;
                        }
                    }
                    if (gate.open &&
                        !blocked &&
                        other->GetLinearVelocity().Dot(gate.allowedDir) > 0.0f)
                    {
                        return JPH::ValidateResult::RejectAllContactsForThisBodyPair;
                    }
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
                if (analyticArcRampsEnabled.load(std::memory_order_relaxed) &&
                    (flags & Components::ColliderRoleFlags::AnalyticArcRamp) != 0u)
                {
                    return JPH::ValidateResult::RejectContact;
                }
            }

            auto validateMovingVsStatic = [&](const JPH::Body& staticBody, const JPH::Body& movingBody, const JPH::SubShapeID& movingSubId) -> bool
            {
                const JPH::ObjectLayer staticLayer = staticBody.GetObjectLayer();
                if (movingBody.GetObjectLayer() != ObjectLayers::Moving &&
                    movingBody.GetObjectLayer() != ObjectLayers::SetupRobot)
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

    class BodyActivationListenerImpl final : public JPH::BodyActivationListener
    {
    public:
        static constexpr size_t kMaxWorkerShards = 128;
        struct alignas(64) Shard
        {
            std::vector<JPH::BodyID> bodies;
        };
        const uint64_t instanceEpoch = []() {
            static std::atomic<uint64_t> s_epoch{1};
            return s_epoch.fetch_add(1, std::memory_order_relaxed);
        }();
        std::array<Shard, kMaxWorkerShards> shards{};
        std::atomic<uint32_t> nextShardIdx{0};
        std::vector<JPH::BodyID> deactivatedBodies;

        Shard& GetShard() noexcept
        {
            thread_local uint64_t t_lastEpoch = 0;
            thread_local uint32_t t_shardIdx = 0;
            if (t_lastEpoch != instanceEpoch)
            {
                t_lastEpoch = instanceEpoch;
                t_shardIdx = nextShardIdx.fetch_add(1, std::memory_order_relaxed) % static_cast<uint32_t>(kMaxWorkerShards);
            }
            return shards[t_shardIdx];
        }

        void BeginStep()
        {
            deactivatedBodies.clear();
            const uint32_t shardCount = std::min<uint32_t>(
                nextShardIdx.load(std::memory_order_relaxed),
                static_cast<uint32_t>(kMaxWorkerShards));
            for (uint32_t s = 0; s < shardCount; ++s)
            {
                shards[s].bodies.clear();
            }
        }

        void FinishStep()
        {
            const uint32_t shardCount = std::min<uint32_t>(
                nextShardIdx.load(std::memory_order_relaxed),
                static_cast<uint32_t>(kMaxWorkerShards));
            for (uint32_t s = 0; s < shardCount; ++s)
            {
                const auto& b = shards[s].bodies;
                deactivatedBodies.insert(deactivatedBodies.end(), b.begin(), b.end());
            }
            if (deactivatedBodies.size() > 1)
            {
                std::sort(deactivatedBodies.begin(), deactivatedBodies.end(),
                    [](const JPH::BodyID& a, const JPH::BodyID& b)
                    {
                        return a.GetIndexAndSequenceNumber() < b.GetIndexAndSequenceNumber();
                    });
            }
        }

        void OnBodyActivated(const JPH::BodyID& /*inBodyID*/, JPH::uint64 /*inBodyUserData*/) override {}

        void OnBodyDeactivated(const JPH::BodyID& inBodyID, JPH::uint64 /*inBodyUserData*/) override
        {
            GetShard().bodies.push_back(inBodyID);
        }
    };

    const std::vector<JPH::BodyID>& JoltContext::LastDeactivatedBodies() const
    {
        static const std::vector<JPH::BodyID> empty;
        return bodyActivationListener ? bodyActivationListener->deactivatedBodies : empty;
    }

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

    bool JoltContext::Initialize(bool deterministicSingleThread, int joltTotalThreads)
    {
        if (isInitialized)
        {
            return true;
        }

        SIM_PROFILE_SCOPE("JoltContext::Initialize");

        // 1. Global allocation, callbacks, & type registrations (ref-counted across JoltContext instances)
        {
            std::lock_guard<std::mutex> lock(g_joltGlobalMutex);
            if (g_joltGlobalRefCount == 0)
            {
                JPH::Trace = JoltTraceCallback;
                JPH_IF_ENABLE_ASSERTS(JPH::AssertFailed = JoltAssertCallback;)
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
        const bool useSingleThread =
            (joltTotalThreads == 1) || (joltTotalThreads <= 0 && deterministicSingleThread);
        if (useSingleThread)
        {
            jobSystem = std::make_unique<JPH::JobSystemSingleThreaded>(
                JPH::cMaxPhysicsJobs);
        }
        else
        {
            // Cap default Jolt total concurrency at 8 threads (7 workers + calling thread):
            // avoids 16-thread SMT/barrier thrashing while saturating 6-robot & active-ball scaling.
            const uint32_t hw = std::max(2u, std::thread::hardware_concurrency());
            const uint32_t defaultTotal = std::clamp(hw / 2u, 2u, 8u);
            const uint32_t workers = (joltTotalThreads >= 2)
                ? static_cast<uint32_t>(joltTotalThreads - 1)
                : (defaultTotal - 1u);
            jobSystem = std::make_unique<JPH::JobSystemThreadPool>(
                JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, workers);
        }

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
        bodyActivationListener = std::make_unique<BodyActivationListenerImpl>();
        physicsSystem->SetBodyActivationListener(bodyActivationListener.get());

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
            physicsSystem->SetBodyActivationListener(nullptr);
            physicsSystem->SetContactListener(nullptr);
        }
        bodyActivationListener.reset();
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
        if (bodyActivationListener)
        {
            bodyActivationListener->BeginStep();
        }

        const bool prof = Telemetry::SliceProfiler::IsEnabled();
        auto& profStats = Telemetry::SliceProfiler::Mutable();
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.joltUpdateNs);
            physicsSystem->Update(deltaTime, collisionSteps, tempAllocator.get(), jobSystem.get());
        }
        if (bodyActivationListener)
        {
            bodyActivationListener->FinishStep();
        }
        if (contactListener)
        {
            contactListener->FinalizeCompliantStep();
        }

        if (deltaTime > 0.0f && contactListener && !contactListener->compliantContacts.empty())
        {
            Telemetry::SliceProfiler::ScopedNs compliantScope(prof, profStats.joltCompliantNs);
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

                auto supportedLinearFactor = [&](JPH::BodyID bid, const JPH::Body* b, const JPH::Vec3& pushDir) -> float
                {
                    const uint32_t idx = bid.GetIndex();
                    if (idx >= PhysicsConfig::maxBodies) return 1.0f;
                    const auto& sup = contactListener->currSupportNormals[idx];
                    const bool hasCurrSup = (sup.count > 0 && sup.bodyId == bid);
                    const bool onFloorFallback = (!hasCurrSup && b && b->GetObjectLayer() == ObjectLayers::GamePiece &&
                        b->GetWorldSpaceBounds().mMin.GetY() <= 0.015f);
                    if (!hasCurrSup && !onFloorFallback) return 1.0f;
                    JPH::Vec3 freeDir = pushDir;
                    if (onFloorFallback)
                    {
                        if (freeDir.GetY() < 0.0f) freeDir.SetY(0.0f);
                        return std::clamp(freeDir.LengthSq(), 0.0f, 1.0f);
                    }
                    for (int iter = 0; iter < 2; ++iter)
                    {
                        for (uint8_t k = 0; k < sup.count; ++k)
                        {
                            const float into = freeDir.Dot(sup.normals[k]);
                            if (into < 0.0f)
                            {
                                freeDir -= into * sup.normals[k];
                            }
                        }
                    }
                    return std::clamp(freeDir.LengthSq(), 0.0f, 1.0f);
                };

                auto effectiveInvMass = [&](const JPH::Vec3& dir,
                                            const JPH::Vec3& pushDir1,
                                            const JPH::Vec3& pushDir2) -> float
                {
                    // When a light game piece is backed by an immovable Ground/NonMoving
                    // support, clampBodySupport prevents it from accelerating into the
                    // support normal. Projecting out the blocked component from invM
                    // keeps the implicit Hunt-Crossley denominator physically accurate
                    // so balls trapped under a chassis can support/beach the robot
                    // instead of having their upward force artificially capped at ~20 N.
                    float eff = invM1 * supportedLinearFactor(c.body1, b1, pushDir1) +
                                invM2 * supportedLinearFactor(c.body2, b2, pushDir2);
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
                const float invMEffN = effectiveInvMass(c.normal, -c.normal, c.normal);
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
                        const float invMEffT = effectiveInvMass(tHat, tHat, -tHat);
                        const float jTStop = speedT / invMEffT;
                        const float jT = std::min(c.friction * jN, jTStop);
                        jTotal -= jT * tHat;
                    }
                }

                if (dyn1) b1->AddImpulse(-jTotal, c.contactPoint);
                if (dyn2) b2->AddImpulse(jTotal, c.contactPoint);
            }

            // Prevent post-Update compliant forces from pushing grounded bodies through Floor/Field supports
            // without scanning all sleeping/unaffected balls (only clamp bodies touched by compliant impulses).
            compliantClampedIndicesScratch_.clear();
            auto clampBodySupport = [&](JPH::BodyID bid)
            {
                const uint32_t idx = bid.GetIndex();
                if (idx >= PhysicsConfig::maxBodies) return;
                const auto& sup = contactListener->currSupportNormals[idx];
                if (sup.count == 0 || sup.bodyId != bid) return;
                if (std::find(compliantClampedIndicesScratch_.begin(), compliantClampedIndicesScratch_.end(), idx) != compliantClampedIndicesScratch_.end()) return;
                compliantClampedIndicesScratch_.push_back(idx);
                JPH::Body* gpBody = lockInterface.TryGetBody(sup.bodyId);
                if (!gpBody || !gpBody->IsDynamic()) return;
                JPH::Vec3 v = gpBody->GetLinearVelocity();
                bool changed = false;
                for (int iter = 0; iter < 2; ++iter)
                {
                    for (uint8_t k = 0; k < sup.count; ++k)
                    {
                        const float vInto = v.Dot(sup.normals[k]);
                        if (vInto < 0.0f)
                        {
                            v -= vInto * sup.normals[k];
                            changed = true;
                        }
                    }
                }
                if (changed)
                {
                    gpBody->SetLinearVelocity(v);
                }
            };
            for (const auto& c : contactListener->compliantContacts)
            {
                clampBodySupport(c.body1);
                clampBodySupport(c.body2);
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
            contactListener->analyticArcRampsEnabled.store(enabled, std::memory_order_relaxed);
        }
    }

    bool JoltContext::IsAnalyticArcRampsEnabled() const
    {
        return contactListener ? contactListener->analyticArcRampsEnabled.load(std::memory_order_relaxed) : false;
    }

    void JoltContext::SetMaterialLibrary(const Robot::Schema::MaterialLibrary& materials)
    {
        if (!contactListener) return;
        contactListener->materialLibrary = materials;
        contactListener->hasMaterialLibrary = true;
        contactListener->RebuildMaterialPairTable();
    }

    void JoltContext::RegisterBodyMaterial(JPH::BodyID bodyId, const std::string& materialName)
    {
        if (!contactListener || bodyId.IsInvalid() || materialName.empty()) return;
        ContactListenerImpl::ColdBodySlot* cold = nullptr;
        auto& slot = contactListener->EnsureHotSlot(bodyId, cold);
        slot.materialId = contactListener->InternMaterial(materialName);
    }

    void JoltContext::UnregisterBodyMaterial(JPH::BodyID bodyId)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        ContactListenerImpl::ColdBodySlot* cold = nullptr;
        if (auto* slot = contactListener->FindHotSlotMutable(bodyId, cold))
        {
            slot->materialId = 0;
        }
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
        ContactListenerImpl::ColdBodySlot* cold = nullptr;
        auto& slot = contactListener->EnsureHotSlot(bodyId, cold);
        slot.flags |= ContactListenerImpl::kSlotFlagOneWayGate;
        cold->oneWayGate = { allowedDirEngine / len, centerEngine, piecesOnly, startOpen };
    }

    void JoltContext::SetOneWayBodyOpen(JPH::BodyID bodyId,
                                        bool open)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        ContactListenerImpl::ColdBodySlot* cold = nullptr;
        if (auto* slot = contactListener->FindHotSlotMutable(bodyId, cold))
        {
            if (slot->flags & ContactListenerImpl::kSlotFlagOneWayGate)
            {
                cold->oneWayGate.open = open;
            }
        }
    }

    void JoltContext::UnregisterOneWayBody(JPH::BodyID bodyId)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        ContactListenerImpl::ColdBodySlot* cold = nullptr;
        if (auto* slot = contactListener->FindHotSlotMutable(bodyId, cold))
        {
            slot->flags &= ~ContactListenerImpl::kSlotFlagOneWayGate;
        }
        const uint32_t id = bodyId.GetIndexAndSequenceNumber();
        for (auto it = contactListener->oneWayBlockedPairs.begin();
             it != contactListener->oneWayBlockedPairs.end();)
        {
            const uint64_t key = *it;
            const uint32_t a = static_cast<uint32_t>(key >> 32);
            const uint32_t b = static_cast<uint32_t>(key);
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
        ContactListenerImpl::ColdBodySlot* cold = nullptr;
        auto& slot = contactListener->EnsureHotSlot(bodyId, cold);
        slot.flags |= ContactListenerImpl::kSlotFlagSubShapes;
        if (cold->subShapes.size() <= tag)
        {
            cold->subShapes.resize(static_cast<size_t>(tag) + 1);
        }
        auto& entry = cold->subShapes[tag];
        entry.valid = true;
        entry.kind = info.kind;
        entry.robotSlot = info.robotSlot;
        entry.materialName = info.materialName;
        entry.materialId = contactListener->InternMaterial(info.materialName);
        entry.name = info.name;
        entry.localOrigin = info.localOrigin;
        entry.relLinearVelLocal = info.relLinearVelLocal;
        entry.relAngularVelLocal = info.relAngularVelLocal;
    }

    void JoltContext::UpdateSubShapeMotion(
        JPH::BodyID bodyId, uint16_t tag,
        JPH::Vec3 localOrigin,
        JPH::Vec3 relLinearVelLocal,
        JPH::Vec3 relAngularVelLocal)
    {
        if (!contactListener || bodyId.IsInvalid() || tag == 0) return;
        ContactListenerImpl::ColdBodySlot* cold = nullptr;
        if (auto* slot = contactListener->FindHotSlotMutable(bodyId, cold))
        {
            if ((slot->flags & ContactListenerImpl::kSlotFlagSubShapes) &&
                tag < cold->subShapes.size() && cold->subShapes[tag].valid)
            {
                auto& entry = cold->subShapes[tag];
                entry.localOrigin = localOrigin;
                entry.relLinearVelLocal = relLinearVelLocal;
                entry.relAngularVelLocal = relAngularVelLocal;
            }
        }
    }

    void JoltContext::UnregisterBodySubShapeOverrides(JPH::BodyID bodyId)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        ContactListenerImpl::ColdBodySlot* cold = nullptr;
        if (auto* slot = contactListener->FindHotSlotMutable(bodyId, cold))
        {
            slot->flags &= ~ContactListenerImpl::kSlotFlagSubShapes;
            cold->subShapes.clear();
        }
    }

    void JoltContext::RegisterGamePieceProps(JPH::BodyID bodyId, float complianceK, float restitutionE)
    {
        if (!contactListener || bodyId.IsInvalid() || complianceK <= 0.0f) return;
        ContactListenerImpl::ColdBodySlot* cold = nullptr;
        auto& slot = contactListener->EnsureHotSlot(bodyId, cold);
        if (!(slot.flags & ContactListenerImpl::kSlotFlagGamePieceProps))
        {
            slot.flags |= ContactListenerImpl::kSlotFlagGamePieceProps;
            contactListener->compliantPieceCount.fetch_add(1, std::memory_order_relaxed);
        }
        cold->gamePieceProps = {
            complianceK,
            std::clamp(restitutionE, 0.0f, 1.0f)
        };
    }

    void JoltContext::UnregisterGamePieceProps(JPH::BodyID bodyId)
    {
        if (!contactListener || bodyId.IsInvalid()) return;
        ContactListenerImpl::ColdBodySlot* cold = nullptr;
        if (auto* slot = contactListener->FindHotSlotMutable(bodyId, cold))
        {
            if (slot->flags & ContactListenerImpl::kSlotFlagGamePieceProps)
            {
                slot->flags &= ~ContactListenerImpl::kSlotFlagGamePieceProps;
                contactListener->compliantPieceCount.fetch_sub(1, std::memory_order_relaxed);
            }
            cold->gamePieceProps = {};
        }
        const uint32_t idx = bodyId.GetIndex();
        if (idx < PhysicsConfig::maxBodies)
        {
            contactListener->prevSupportFlag[idx] = 0;
            contactListener->currSupportSeen[idx] = 0;
            contactListener->currSupportNormals[idx].count = 0;
        }
    }

    ContactDiag::ContactStepSample
    JoltContext::GetLatestContactDiagnostics() const
    {
        if (!contactListener) return {};
        std::lock_guard<std::mutex> lock(contactListener->diagMutex);
        return contactListener->diagLatest;
    }

    bool JoltContext::IsRayOccludedForVision(
        const glm::vec3& originEngine,
        const glm::vec3& targetEngine,
        const std::vector<JPH::BodyID>& ignoredBodies,
        float pullbackM) const
    {
        if (!isInitialized || !physicsSystem) return false;
        const glm::vec3 diff = targetEngine - originEngine;
        const float dist = glm::length(diff);
        const float pull = std::max(0.0f, pullbackM);
        if (dist <= pull + 0.02f) return false;

        const glm::vec3 dir = diff * ((dist - pull) / dist);
        const JPH::RRayCast ray(
            JPH::RVec3(originEngine.x, originEngine.y, originEngine.z),
            JPH::Vec3(dir.x, dir.y, dir.z));

        class VisionBPLayerFilter final : public JPH::BroadPhaseLayerFilter
        {
        public:
            bool ShouldCollide(JPH::BroadPhaseLayer inLayer) const override
            {
                return inLayer != BroadPhaseLayers::Sensor;
            }
        } bpFilter;

        class VisionObjLayerFilter final : public JPH::ObjectLayerFilter
        {
        public:
            bool ShouldCollide(JPH::ObjectLayer inLayer) const override
            {
                return inLayer == ObjectLayers::NonMoving
                    || inLayer == ObjectLayers::Moving
                    || inLayer == ObjectLayers::Ground;
            }
        } objFilter;

        class VisionBodyFilter final : public JPH::BodyFilter
        {
        public:
            VisionBodyFilter(const JPH::BodyID* ignored, size_t count)
                : ignored_(ignored), count_(count) {}
            bool ShouldCollide(const JPH::BodyID& inBodyID) const override
            {
                for (size_t i = 0; i < count_; ++i)
                {
                    if (ignored_[i] == inBodyID) return false;
                }
                return true;
            }
            bool ShouldCollideLocked(const JPH::Body& inBody) const override
            {
                return !inBody.IsSensor();
            }
        private:
            const JPH::BodyID* ignored_ = nullptr;
            size_t count_ = 0;
        } bodyFilter(ignoredBodies.empty() ? nullptr : ignoredBodies.data(), ignoredBodies.size());

        JPH::RayCastResult hit;
        const bool hitAny = physicsSystem->GetNarrowPhaseQueryNoLock().CastRay(
            ray, hit, bpFilter, objFilter, bodyFilter);
        return hitAny && hit.mFraction <= 1.0f;
    }
}
