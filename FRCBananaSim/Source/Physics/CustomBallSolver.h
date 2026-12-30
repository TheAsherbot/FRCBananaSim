/**
 * @file CustomBallSolver.h
 * @brief Level 3 custom lightweight spatial-hash sphere solver for ~500 game pieces.
 */

#pragma once

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyID.h>

#include "Core/ECS/Core/Entity.h"
#include "Core/ECS/Core/Scene.h"
#include "Field/FieldSchema.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/PhysicsConfig.h"

#include <glm/vec3.hpp>
#include <glm/gtc/quaternion.hpp>

#include <array>
#include <cstdint>
#include <vector>

namespace JPH
{
    class Shape;
}

namespace FRCBananaSim::Physics
{
    class JoltContext;

    struct CustomBallAttachDesc
    {
        Core::ECS::Core::Entity entity = Core::ECS::Core::invalidEntity;
        uint32_t subShapeIndex = 0;
        bool isNetSegment = false;
    };

    struct CustomRobotSlotDesc
    {
        uint32_t slotIndex = 0;
        bool active = false;
        bool setupCollisionMode = false;
        Core::ECS::Core::Entity chassisEntity = Core::ECS::Core::invalidEntity;
        JPH::BodyID chassisBodyID;
        std::vector<CustomBallAttachDesc> attachedParts;
    };

    /**
     * @class CustomBallSolver
     * @brief Deterministic spatial-hash sphere physics solver (Level 3) handling:
     *        - ball-to-ball collisions
     *        - ball-to-field collisions (floor, boxes, wedges, cylinders, bars, capsules, spheres, hulls, one-way gates)
     *        - ball-to-robot exterior & interior collisions (chassis, bumpers, nets, moving links)
     *        - inline flight aerodynamics, rolling resistance, and RollerContactSystem integration.
     */
    class CustomBallSolver
    {
    public:
        static constexpr int kSubSteps = 4;
        static constexpr float kCellSizeM = 0.20f;
        static constexpr int kHashBuckets = 2048;

        struct CustomBall
        {
            Core::ECS::Core::Entity entity = Core::ECS::Core::invalidEntity;
            JPH::BodyID bodyID;

            glm::vec3 pos{ 0.0f };
            glm::vec3 prevSyncedPos{ 0.0f };
            glm::vec3 vel{ 0.0f };
            glm::vec3 omega{ 0.0f };
            glm::quat rot{ 1.0f, 0.0f, 0.0f, 0.0f };

            float radius = 0.0762f;
            float restHeight = 0.0762f;
            float mass = 0.250f;
            float invMass = 4.0f;
            float invInertia = 1.0f / (0.4f * 0.250f * 0.0762f * 0.0762f);
            float friction = 0.65f;
            float restitution = 0.35f;
            float complianceK = 45000.0f;
            float dragCd = 0.47f;
            float areaM2 = 0.01824f;
            float liftSlope = 0.20f;
            float linearDamping = 0.01f;
            float angularDamping = 0.30f;

            Interaction::Components::GamePieceState state = Interaction::Components::GamePieceState::Free;
            int32_t ownerRobotSlot = -1;
            uint32_t muzzleMaskTicks = 0;

            bool sleeping = false;
            float sleepTimer = 0.0f;
            bool dirtyEcs = true;

            bool hasAnalyticChannelState = false;
            glm::vec3 analyticSecantVel{ 0.0f };
            glm::vec3 pendingForce{ 0.0f };
            glm::vec3 pendingTorque{ 0.0f };

            // Latched one-way field gate indices this ball has already started traversing.
            uint64_t oneWayLatchMask = 0;
        };

        void Reset();

        /** Precomputes static field colliders from a loaded FieldManifest. */
        void BuildFieldColliders(const Field::FieldManifest& manifest);
        void ClearFieldColliders();

        /** Builds or refreshes robot geometry cache for a slot from Jolt chassis compound shape. */
        void RebuildRobotCache(const CustomRobotSlotDesc& desc, JoltContext& jolt, const Core::ECS::Core::Scene& scene);
        void ClearRobotCache(uint32_t slotIndex);

        /** Imports all GamePieceComponent entities from scene into Level 3 and removes their Jolt bodies. */
        void ActivateForScene(Core::ECS::Core::Scene& scene, JoltContext& jolt);

        /** Restores all Level 3 balls back to Jolt bodies with current pos/vel/omega. */
        void RestoreToJolt(Core::ECS::Core::Scene& scene, JoltContext& jolt);

        /** Registers a single newly spawned ball entity if Level 3 is currently active. */
        void AddOrSyncBallEntity(Core::ECS::Core::Entity entity, Core::ECS::Core::Scene& scene, JoltContext& jolt);

        /** Updates an existing ball pose (reset / scoring teleport). */
        void TeleportBall(Core::ECS::Core::Entity entity, const glm::vec3& posEngine, const glm::quat& rotEngine);

        /** Synchronizes any RollerContactSystem analytic post-step overrides back into CustomBall. */
        void PullAnalyticPostStep(Core::ECS::Core::Scene& scene);

        /** Steps Level 3 sphere physics for physicsDtS (200 Hz outer step -> 4x 1.25 ms substeps). */
        void Step(double physicsDtS,
                  Core::ECS::Core::Scene& scene,
                  JoltContext& jolt,
                  const std::array<CustomRobotSlotDesc, 6>& robots);

        /** Exact ray-vs-sphere occlusion query for BeamBreakComponent sensors. */
        bool RaycastAny(const glm::vec3& origin, const glm::vec3& unitDir, float maxDistM) const;

        uint32_t BallCount() const { return static_cast<uint32_t>(balls_.size()); }
        uint32_t ActiveBallCount() const;

    private:
        enum class PrimKind : uint8_t
        {
            Box = 0,
            Sphere = 1,
            CylinderY = 2,
            CapsuleY = 3,
            Hull = 4
        };

        struct HullTri
        {
            glm::vec3 v0{ 0.0f };
            glm::vec3 v1{ 0.0f };
            glm::vec3 v2{ 0.0f };
            glm::vec3 normal{ 0.0f, 1.0f, 0.0f };
            float planeD = 0.0f;
        };

        struct StaticShape
        {
            PrimKind kind = PrimKind::Box;
            glm::vec3 pos{ 0.0f };
            glm::quat rot{ 1.0f, 0.0f, 0.0f, 0.0f };
            glm::quat invRot{ 1.0f, 0.0f, 0.0f, 0.0f };
            glm::vec3 halfExtents{ 0.5f };
            float radius = 0.5f;
            float halfHeight = 0.5f;
            uint32_t triStart = 0;
            uint32_t triCount = 0;
            glm::vec3 aabbMin{ 0.0f };
            glm::vec3 aabbMax{ 0.0f };
            float friction = 0.6f;
            float restitution = 0.1f;

            bool oneWay = false;
            int oneWayGateIndex = -1;
            glm::vec3 oneWayDir{ 0.0f, -1.0f, 0.0f };
            glm::vec3 oneWayCenter{ 0.0f };
            bool oneWayPiecesOnly = true;
        };

        struct RobotShapePart
        {
            Core::ECS::Core::Entity ownerEntity = Core::ECS::Core::invalidEntity;
            PrimKind kind = PrimKind::Box;
            glm::vec3 localPos{ 0.0f };
            glm::quat localRot{ 1.0f, 0.0f, 0.0f, 0.0f };
            glm::vec3 halfExtents{ 0.1f };
            float radius = 0.1f;
            float halfHeight = 0.1f;
            uint32_t triStart = 0;
            uint32_t triCount = 0;
            uint32_t roleFlags = 0;
            bool isNetSegment = false;

            // Per-step live world cache
            glm::vec3 worldPos{ 0.0f };
            glm::quat worldRot{ 1.0f, 0.0f, 0.0f, 0.0f };
            glm::quat invWorldRot{ 1.0f, 0.0f, 0.0f, 0.0f };
            glm::vec3 linVel{ 0.0f };
            glm::vec3 angVel{ 0.0f };
            glm::vec3 comPos{ 0.0f };
            glm::vec3 aabbMin{ 0.0f };
            glm::vec3 aabbMax{ 0.0f };
        };

        struct RobotCache
        {
            bool built = false;
            bool active = false;
            bool setupMode = false;
            Core::ECS::Core::Entity chassisEntity = Core::ECS::Core::invalidEntity;
            JPH::BodyID chassisBodyID;
            glm::vec3 chassisPos{ 0.0f };
            glm::vec3 chassisVel{ 0.0f };
            glm::vec3 chassisAngVel{ 0.0f };
            float chassisInvMass = 0.0f;
            glm::vec3 aabbMin{ 0.0f };
            glm::vec3 aabbMax{ 0.0f };
            glm::vec3 reactionImpulse{ 0.0f };
            glm::vec3 reactionTorque{ 0.0f };
            std::vector<RobotShapePart> parts;
        };

        static uint32_t HashCell(int cx, int cy, int cz);
        void AppendConvexHullTriangles(const JPH::Shape* shape, uint32_t& outStart, uint32_t& outCount);
        void ExtractJoltShapeTree(
            const JPH::Shape* shape,
            const glm::vec3& localPos,
            const glm::quat& localRot,
            uint32_t inheritedFlags,
            Core::ECS::Core::Entity ownerEnt,
            bool isNetSegment,
            std::vector<RobotShapePart>& outParts);
        void RebuildFieldCellGrid();
        bool FindShapeClosestPoint(
            PrimKind kind,
            const glm::vec3& shapePos,
            const glm::quat& shapeRot,
            const glm::quat& invShapeRot,
            const glm::vec3& halfExtents,
            float shapeRadius,
            float shapeHalfHeight,
            uint32_t triStart,
            uint32_t triCount,
            const glm::vec3& sphereCenter,
            float sphereRadius,
            glm::vec3& outNormal,
            float& outDepth,
            glm::vec3& outContactPoint) const;
        void ResolveSphereStaticCollision(
            CustomBall& ball,
            const glm::vec3& normal,
            float depth,
            const glm::vec3& contactPoint,
            const glm::vec3& surfVel,
            float surfFriction,
            float surfRestitution,
            glm::vec3* outImpulseOnBall);

        std::vector<CustomBall> balls_;
        std::vector<int32_t> entityToBallIdx_;

        std::vector<HullTri> triPool_;
        std::vector<StaticShape> fieldShapes_;
        int oneWayGateCount_ = 0;

        // 1 m x 1 m 2D grid covering [-16m, +16m] in X and Z for fast static field lookup
        static constexpr int kFieldGridN = 32;
        static constexpr float kFieldGridMin = -16.0f;
        std::array<std::vector<uint16_t>, kFieldGridN * kFieldGridN> fieldCells_;
        std::vector<uint16_t> fieldOversizeIndices_;

        std::array<RobotCache, 6> robotCaches_{};

        // Spatial hash arrays (zero per-step allocation)
        std::array<int16_t, kHashBuckets> hashHead_{};
        std::vector<int16_t> hashNext_;
    };
}
