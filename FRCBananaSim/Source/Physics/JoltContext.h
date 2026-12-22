/**
 * @file JoltContext.h
 * @brief Subsystem wrapper managing Jolt Physics initialization, collision layers, and world stepping.
 */

#pragma once

#include "PhysicsConfig.h"
#include "Physics/ContactDiagnostics.h"

#include <Jolt/Jolt.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystem.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <glm/vec3.hpp>

#include <memory>
#include <string>
#include <vector>

namespace FRCBananaSim::Robot::Schema
{
    class MaterialLibrary;
}

namespace FRCBananaSim::Physics
{
    struct SubShapeOverride
    {
        ContactDiag::BodyKind kind = ContactDiag::BodyKind::Chassis;
        int robotSlot = 0;
        std::string name;
        std::string materialName;
        JPH::Vec3 localOrigin{ 0.0f, 0.0f, 0.0f };
        JPH::Vec3 relLinearVelLocal{ 0.0f, 0.0f, 0.0f };
        JPH::Vec3 relAngularVelLocal{ 0.0f, 0.0f, 0.0f };
    };

    class BPLayerInterfaceImpl;
    class ObjectVsBroadPhaseLayerFilterImpl;
    class ObjectLayerPairFilterImpl;
    class ContactListenerImpl;
    class BodyActivationListenerImpl;

    /**
     * @class JoltContext
     * @brief Encapsulates a complete deterministic Jolt physics world instance.
     */
    class JoltContext
    {
    public:
        /**
         * @brief Default constructor. Prepares context in uninitialized state.
         */
        JoltContext();

        /**
         * @brief Destructor. Ensures clean teardown of Jolt structures and allocators.
         */
        ~JoltContext();

        // Non-copyable, non-movable context owning singleton factory references
        JoltContext(const JoltContext&) = delete;
        JoltContext& operator=(const JoltContext&) = delete;
        JoltContext(JoltContext&&) = delete;
        JoltContext& operator=(JoltContext&&) = delete;

        /**
         * @brief Initializes Jolt factories, job system, collision filtering, and physics system.
         * @return True if initialized successfully, false otherwise.
         */
        /** deterministicSingleThread: run Jolt jobs on the calling
         *  thread (JobSystemSingleThreaded). Multithreaded Jolt
         *  contact/island ordering depends on thread scheduling, so
         *  identical inputs can diverge run-to-run; deterministic
         *  mode is required for lockstep/fleet reproducibility and
         *  for physics tests asserting exact transit outcomes. */
        bool Initialize(bool deterministicSingleThread = false, int joltTotalThreads = -1);

        /**
         * @brief Shuts down the physics world and deallocates Jolt resources.
         */
        void Shutdown();

        /**
         * @brief Advances the physics simulation by the given delta time.
         * @param deltaTime Step duration in seconds (typically PhysicsConfig::fixedDeltaTime).
         */
        void Step(float deltaTime);

        /**
         * @brief Re-indexes and optimizes broadphase acceleration structures.
         */
        void OptimizeBroadPhase();

        /**
         * @brief Accesses the internal Jolt physics system.
         * @return Reference to the JPH::PhysicsSystem.
         */
        JPH::PhysicsSystem& GetPhysicsSystem();
        const JPH::PhysicsSystem& GetPhysicsSystem() const;
        JPH::PhysicsSystem* GetPhysicsSystemPtr() { return physicsSystem.get(); }
        const JPH::PhysicsSystem* GetPhysicsSystemPtr() const { return physicsSystem.get(); }

        /**
         * @brief Accesses the body interface for creating and manipulating bodies.
         * @return Reference to JPH::BodyInterface.
         */
        JPH::BodyInterface& GetBodyInterface();
        const JPH::BodyInterface& GetBodyInterface() const;

        /**
         * @brief Checks whether the physics world has been successfully initialized.
         * @return True if active and ready to simulate.
         */
        bool IsInitialized() const;

        /**
         * @brief Controls whether GamePiece contacts against ArcRamp subshapes are suppressed in Jolt
         *        so the engine's exact analytical curved-arc solver owns those contacts without faceted box bumps.
         */
        void SetAnalyticArcRampsEnabled(bool enabled);
        bool IsAnalyticArcRampsEnabled() const;

        /**
         * @brief Installs a MaterialLibrary snapshot for Jolt pairwise contact friction/restitution overrides.
         */
        void SetMaterialLibrary(const Robot::Schema::MaterialLibrary& materials);

        /**
         * @brief Registers a body's surface material identifier for ContactListener pair lookups.
         */
        void RegisterBodyMaterial(JPH::BodyID bodyId, const std::string& materialName);

        /**
         * @brief Removes a body's material mapping on destruction.
         */
        void UnregisterBodyMaterial(JPH::BodyID bodyId);

        /**
         * @brief Registers a static body as a one-way gate:
         *        bodies moving along allowedDirEngine pass
         *        through it, bodies moving against it collide
         *        (Jolt has no one-way shape; the contact
         *        listener rejects allowed-direction contacts).
         *        piecesOnly=true gates GamePiece bodies only,
         *        the robot collides both ways; false also
         *        gates Moving (robot) bodies. centerEngine is
         *        the gate center, used to tell the entry side
         *        from the exit side for resting contacts.
         */
        void RegisterOneWayBody(JPH::BodyID bodyId,
                                JPH::Vec3 allowedDirEngine,
                                JPH::Vec3 centerEngine,
                                bool piecesOnly,
                                bool startOpen=true);
        void UnregisterOneWayBody(JPH::BodyID bodyId);
        // Human-player flap: a CLOSED gate is solid both
        // ways; opening it makes it one-way (pieces pass
        // along the allowed direction only, never back).
        // No-op for bodies that are not registered gates.
        void SetOneWayBodyOpen(JPH::BodyID bodyId,bool open);

        /**
         * @brief Opt-in contact-force diagnostics (recording only).
         * When enabled, the contact listener aggregates every manifold
         * of each physics step by category relative to focusSlot and
         * JoltContext::Step captures chassis velocity before/after.
         * Zero cost when disabled (atomic early-out in callbacks).
         */
        void SetContactDiagnosticsEnabled(bool enabled, int focusSlot = 0);
        bool IsContactDiagnosticsEnabled() const;
        /** Register debug identity (kind/slot/name) for diagnostics. */
        void RegisterBodyDebugInfo(JPH::BodyID bodyId,
                                   const ContactDiag::BodyDebugInfo& info);
        void UnregisterBodyDebugInfo(JPH::BodyID bodyId);
        /** Register per-subshape metadata/velocity override (attached links & nets on chassis MutableCompoundShape). */
        void RegisterSubShapeOverride(JPH::BodyID bodyId, uint16_t tag, const SubShapeOverride& info);
        void UpdateSubShapeMotion(JPH::BodyID bodyId, uint16_t tag,
                                  JPH::Vec3 localOrigin,
                                  JPH::Vec3 relLinearVelLocal,
                                  JPH::Vec3 relAngularVelLocal);
        void UnregisterBodySubShapeOverrides(JPH::BodyID bodyId);
        /** Register Hunt-Crossley compliance parameters for a GamePiece body (complianceK > 0 enables compliant GamePiece-vs-Robot contacts). */
        void RegisterGamePieceProps(JPH::BodyID bodyId, float complianceK, float restitutionE);
        void UnregisterGamePieceProps(JPH::BodyID bodyId);
        /** Most recent completed physics step's contact sample. */
        ContactDiag::ContactStepSample GetLatestContactDiagnostics() const;

        /** BodyIDs transitioned from active to asleep during the most recent Step(). */
        const std::vector<JPH::BodyID>& LastDeactivatedBodies() const;

        /**
         * @brief Line-of-sight occlusion raycast for Hybrid Vision mode.
         *        Tests NonMoving, Moving, and Ground layers (ignoring BroadPhaseLayers::Sensor,
         *        any sensor bodies, and the camera's own robot BodyIDs). Pulls endpoint back
         *        along the ray by pullbackM so wall-mounted AprilTags don't self-hit.
         */
        bool IsRayOccludedForVision(
            const glm::vec3& originEngine,
            const glm::vec3& targetEngine,
            const std::vector<JPH::BodyID>& ignoredBodies,
            float pullbackM = 0.06f) const;

    private:
        bool isInitialized;
        std::unique_ptr<JPH::TempAllocator> tempAllocator;
        std::unique_ptr<JPH::JobSystem> jobSystem;
        std::unique_ptr<BPLayerInterfaceImpl> broadPhaseLayerInterface;
        std::unique_ptr<ObjectVsBroadPhaseLayerFilterImpl> objectVsBroadPhaseLayerFilter;
        std::unique_ptr<ObjectLayerPairFilterImpl> objectLayerPairFilter;
        std::unique_ptr<ContactListenerImpl> contactListener;
        std::unique_ptr<BodyActivationListenerImpl> bodyActivationListener;
        std::unique_ptr<JPH::PhysicsSystem> physicsSystem;
        std::vector<uint32_t> compliantClampedIndicesScratch_;
    };
}