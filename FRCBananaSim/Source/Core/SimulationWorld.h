/**
 * @file SimulationWorld.h
 * @brief Multi-robot simulation world owning Scene, JoltContext, single shared PhysicsSystem, field/scoring, and up to 6 robot slots.
 */

#pragma once

#include "Core/ECS/Core/Entity.h"
#include "Core/ECS/Core/Scene.h"
#include "Physics/PhysicsConfig.h"
#include "Physics/JoltContext.h"
#include "Physics/CustomBallSolver.h"
#include "Physics/FieldColliderBodies.h"
#include "Physics/Systems/PhysicsSystem.h"
#include "Interaction/Systems/FlightAerodynamicsSystem.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Calibration/CalibrationOverlay.h"
#include "Control/SimControlBoundary.h"
#include "Bridge/SharedMemoryBridge.h"
#include "Bridge/NetworkHalBridge.h"
#include "Bridge/HALSimWebSocketServer.h"
#include "Playground/RobotSession.h"
#include "Field/FieldSchema.h"
#include "Field/PieceManager.h"
#include "Field/MatchController.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <glm/vec3.hpp>
#include <glm/gtc/quaternion.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace FRCBananaSim::Core
{
    /**
     * @struct RobotSlotConfig
     * @brief Configuration for one robot slot (0..5) inside SimulationWorld.
     */
    struct RobotSlotConfig
    {
        bool enabled = false;
        Control::AllianceStation allianceStation = Control::AllianceStation::Unknown;
        Session::RobotPaths paths;
        double startXM = 0.0;
        double startYM = 0.0;
        double startHeadingDeg = 0.0;
        bool hasExplicitStartPose = false;
        std::string shmMappingName; ///< Empty = V4 default for slot 0, "_slot<N>" for slots 1..5.
        uint16_t wsPort = 0;        ///< 0 = 3300 + slotIndex.
        bool enableTransports = true;
        bool enableWebSocket = true; ///< Skippable in SHM-only headless/Fleet runs.
        bool enableNetworkHal = false; ///< Phase 5 wireless LAN UDP binary HALSim bridge (:3310 + slot).
        uint16_t netHalPort = 0;     ///< 0 = 3310 + slotIndex.
        bool rezeroGyroOnTeleport = true;
    };

    /**
     * @struct RobotSlot
     * @brief Runtime state, robot assembly, control buffers, and IPC transports for one slot.
     */
    struct RobotSlot
    {
        uint32_t slotIndex = 0;
        RobotSlotConfig config;
        bool active = false;
        bool useDirectInputs = false;

        Robot::AssembledRobot robot;
        Robot::Schema::RobotSidecar loadedSidecar;
        Calibration::CalibrationOverlay loadedCalibrationOverlay;
        Calibration::CalibrationSourceHashes loadedSourceHashes;
        Control::SimInputs inputs{};
        Control::SimOutputs outputs{};
        Session::TransportSession transportSession{};
        Session::TransportState lastTransportState{};
        std::unique_ptr<Bridge::SharedMemoryBridge> sharedBridge;
        std::unique_ptr<Bridge::NetworkHalBridge> netHalBridge;
        std::unique_ptr<Bridge::HALSimWebSocketServer> wsServer;
    };

    /**
     * @class SimulationWorld
     * @brief Owns the shared ECS Scene, JoltContext, world PhysicsSystem, field/scoring, and 1..6 robots.
     */
    class SimulationWorld
    {
    public:
        static constexpr uint32_t kMaxRobots = 6;

        SimulationWorld();
        ~SimulationWorld();

        SimulationWorld(const SimulationWorld&) = delete;
        SimulationWorld& operator=(const SimulationWorld&) = delete;

        /** Initializes Jolt, ECS Scene, TransformPropagationSystem, shared PhysicsSystem, and FlightAerodynamicsSystem. */
        bool Initialize(bool createDefaultGround = true, bool deterministicPhysics = false, bool attachVisuals = true, int joltTotalThreads = -1);

        /** Tears down all robots, pieces, field bodies, and physics resources. */
        void Shutdown();

        bool IsInitialized() const { return initialized_; }

        /** Loads a Season FieldManifest, creates static Jolt field colliders, PieceManager, and MatchController. */
        bool LoadField(const Field::FieldManifest& manifest);

        /** Loads a Season FieldManifest from a field.json file. */
        bool LoadFieldFromFile(const std::string& fieldJsonPath, std::string& outError);

        /** Unloads field colliders and managed field pieces. */
        void ClearField();

        /** Configures and assembles a robot into slotIndex [0..5] from disk files. */
        bool ConfigureRobotSlot(uint32_t slotIndex, const RobotSlotConfig& cfg, std::string& outError);

        /** Configures and assembles a robot into slotIndex [0..5] from pre-loaded Schema v1 structs. */
        bool AssembleRobotSlotFromData(
            uint32_t slotIndex,
            const Robot::Schema::RobotManifest& manifest,
            const Robot::Schema::RobotSidecar& sidecar,
            const Robot::Schema::MaterialLibrary& materials,
            const RobotSlotConfig& cfg,
            std::string& outError,
            const Calibration::CalibrationOverlay* calibration = nullptr,
            const Calibration::CalibrationSourceHashes* sourceHashes = nullptr);

        /** Tears down the robot and stops IPC transports in slotIndex [0..5]. */
        void RemoveRobotSlot(uint32_t slotIndex);

        /** Roster setup mode: while on, every robot chassis collides
         *  with Ground only (no robot/field/piece contact, analytic
         *  roller contact off) so match start poses can be configured
         *  overlapping without exploding. Applies to current slots and
         *  any slot assembled while on. Turn off on match start/reset
         *  to restore full collision. Velocities are zeroed on toggle. */
        void SetSetupCollisionMode(bool enabled);
        bool SetupCollisionMode() const { return setupCollisionMode_; }

        /** Sets direct SimInputs for a disconnected/test slot (bypasses transport clear). */
        void SetSlotDirectInputs(uint32_t slotIndex, const Control::SimInputs& inputs);

        /** Clears direct-input mode for a slot so IPC transports govern it again. */
        void ClearSlotDirectInputs(uint32_t slotIndex);

        /** Teleports a robot slot to a WPILib NWU pose, zeroes velocities, resets swerve/IMU, and releases captured pieces. */
        void TeleportRobot(uint32_t slotIndex, const glm::dvec3& posWpiNWU, double headingRad, bool rezeroGyro);

        /** Spawns a managed game piece in WPILib NWU coords (evaluated by ScoringEngine, cleared by ResetFieldPieces). */
        bool SpawnManagedGamePiece(
            const std::string& typeId,
            const glm::dvec3& posWpiNWU,
            const glm::dvec3& velWpiNWU = glm::dvec3(0.0));

        /** Spawns a free game-piece ball in Engine coordinates and registers it with the shared PhysicsSystem. */
        ECS::Core::Entity SpawnFreeGamePiece(
            const glm::vec3& posEngine,
            const glm::vec3& velEngine,
            const Session::BallParams& params = Session::BallParams{});

        /** Destroys all free + managed game-piece entities and clears PieceManager if loaded. */
        void ClearAllGamePieces();

        /** Destroys only free-spawned game pieces (preserving managed field pieces). */
        void ClearFreeGamePieces();

        /** Respawns all PieceManager field pieces at their starting layout. */
        void ResetFieldPieces();

        /** Fire a named field event: spawners stock up on
         *  their addEvent and release a piece on their
         *  spawnEvent, with velocityNwu (default zero).
         *  Returns how many pieces spawned. */
        int FireFieldEvent(const std::string& name,
            const glm::dvec3& velocityNwu = glm::dvec3(0.0),
            std::optional<glm::dvec3> positionNwu = std::nullopt,
            bool randomPosition = false);

        /** Warn-only start-zone rule check for every
         *  configured robot (footprint from module layout).
         *  Empty = legal or no zones defined. */
        std::vector<std::string> StartPositionWarnings() const;

        /** Advances all active robots, shared aerodynamics, shared Jolt physics, pieces, scoring, and match state by outerDtS. */
        void Step(double outerDtS);

        /** Advances a single substep of duration subDtS (called internally by Step or directly in tests). */
        void StepSubstep(double subDtS, bool pollTransports = true,
                         double physicsDtS = 0.0);

        /** Configures Level 1 (Jolt) or Level 3 (Custom Sphere Solver) ball physics solver. */
        void SetBallPhysicsMode(Physics::BallPhysicsMode mode);
        Physics::BallPhysicsMode GetBallPhysicsMode() const { return ballPhysicsMode_; }
        Physics::BallSolverStats GetBallSolverStats() const;

        // Accessors
        ECS::Core::Scene& GetScene() { return scene_; }
        const ECS::Core::Scene& GetScene() const { return scene_; }
        Physics::JoltContext& GetJoltContext() { return joltContext_; }
        const Physics::JoltContext& GetJoltContext() const { return joltContext_; }
        Physics::Systems::PhysicsSystem* GetPhysicsSystem() { return physicsSystem_.get(); }
        Interaction::Systems::FlightAerodynamicsSystem* GetFlightAerodynamicsSystem() { return flightAeroSystem_.get(); }

        RobotSlot* GetSlot(uint32_t slotIndex);
        const RobotSlot* GetSlot(uint32_t slotIndex) const;
        std::vector<uint32_t> ActiveSlotIndices() const;

        bool HasFieldManifest() const { return hasFieldManifest_; }
        const Field::FieldManifest& GetFieldManifest() const { return fieldManifest_; }
        Field::PieceManager* GetPieceManager() { return pieceManager_.get(); }
        const Field::PieceManager* GetPieceManager() const { return pieceManager_.get(); }
        Field::MatchController* GetMatchController() { return matchController_.get(); }
        const Field::MatchController* GetMatchController() const { return matchController_.get(); }
        const std::vector<ECS::Core::Entity>& GetManagedPieceEntities() const { return managedPieceEntities_; }
        const std::vector<ECS::Core::Entity>& GetFreePieceEntities() const { return freePieceEntities_; }
        double SimTimeS() const { return simTimeS_; }

        /** Optional callback invoked immediately after a slot's AssembledRobot is created. */
        std::function<void(uint32_t slotIndex, Robot::AssembledRobot& robot)> onRobotAssembled;
        /** Optional callback invoked right before a slot's AssembledRobot is torn down. */
        std::function<void(uint32_t slotIndex, Robot::AssembledRobot& robot)> onRobotTeardown;
        /** Optional callback invoked once per 1 kHz substep after post-physics pipeline & outputs assembly. */
        std::function<void(double subDtS)> onSubstepComplete;

        /** Default SHM mapping name for a slot index when shmMappingName is empty. */
        static std::string DefaultShmNameForSlot(uint32_t slotIndex);
        /** Default WebSocket port for a slot index when wsPort == 0. */
        static uint16_t DefaultWsPortForSlot(uint32_t slotIndex);
        /** String key ("Red1".."Blue3") for FieldManifest::allianceStations lookup. */
        static std::string AllianceStationKey(Control::AllianceStation station);
        /** "Blue", "Red", or "" for ScoringEngine::RobotState::alliance. */
        static std::string AllianceName(Control::AllianceStation station);

    private:
        void ResolveInitialPoseEngine(const RobotSlotConfig& cfg, glm::vec3& outPosEngine, glm::quat& outRotEngine,
            glm::dvec3& outPosNwu, double& outHeadingRad) const;
        void SpawnManagedPieceEntities();
        ECS::Core::Entity SpawnManagedPieceEntity(
            const Field::ManagedPiece& piece,
            const glm::dvec3& velNwu,
            bool createBodyNow = true);
        void SyncManagedPieceStates(double dtS);
        void SyncPieceBodyToManaged(Field::ManagedPiece& mp, ECS::Core::Entity entity);
        void ApplyBallPhysicsMode(Physics::BallPhysicsMode mode);
        void BuildCustomRobotDescs(std::array<Physics::CustomRobotSlotDesc, kMaxRobots>& outDescs) const;
        void ApplyCustomSolverHooks();
        void ApplySetupCollisionToSlot(RobotSlot& slot);
        void UpdateSlotTransportsPoll(RobotSlot& slot);
        void StartSlotTransports(RobotSlot& slot);
        void StopSlotTransports(RobotSlot& slot);
        glm::dvec3 EngineToWorldNwu(const glm::vec3& pEngine) const;
        glm::vec3 WorldNwuToEngine(const glm::dvec3& pNwu) const;

        bool initialized_ = false;
        bool attachVisuals_ = true;
        bool setupCollisionMode_ = false;
        ECS::Core::Scene scene_;
        Physics::JoltContext joltContext_;
        std::unique_ptr<Physics::Systems::PhysicsSystem> physicsSystem_;
        std::unique_ptr<Interaction::Systems::FlightAerodynamicsSystem> flightAeroSystem_;
        ECS::Core::Entity groundEntity_ = ECS::Core::invalidEntity;

        bool hasFieldManifest_ = false;
        Field::FieldManifest fieldManifest_;
        Physics::FieldBodies fieldColliderBodies_;
        std::unique_ptr<Field::PieceManager> pieceManager_;
        std::unique_ptr<Field::MatchController> matchController_;
        std::vector<ECS::Core::Entity> managedPieceEntities_;
        std::vector<ECS::Core::Entity> freePieceEntities_;

        std::array<RobotSlot, kMaxRobots> slots_{};
        double simTimeS_ = 0.0;

        Physics::BallPhysicsMode ballPhysicsMode_ = Physics::BallPhysicsMode::JoltLevel1;
        bool ballModeOverridden_ = false;
        Physics::CustomBallSolver customBallSolver_;
        bool customFieldBuilt_ = false;

        void UpdateManagedPieceTrackerLayout();
        void MarkManagedPieceActive(size_t idx);
        void StepFlightAeroAndCcd(double physicsDtS);
        void SyncOneManagedPieceCcd(size_t idx,
            const JPH::BodyLockInterface& lockInterface,
            JPH::BodyInterface& bodyInterface,
            bool aeroUpdated);

        // Reusable per-tick scratch containers for 1 kHz / 200 Hz hot paths.
        std::array<Control::SimInputs, kMaxRobots> effectiveInputsScratch_{};
        std::array<Physics::CustomRobotSlotDesc, kMaxRobots> customRobotDescs_{};
        std::vector<Field::PieceState> evalPiecesScratch_;
        std::vector<size_t> evalIndicesScratch_;
        std::vector<Field::RobotState> robotStatesScratch_;
        std::vector<int32_t> entityToPieceIdx_;
        size_t trackedPieceLayoutCount_ = 0;
        std::vector<size_t> activePieceIndices_;
        std::vector<uint8_t> pieceTrackedMask_;
        bool activePieceSeeded_ = false;
        struct SlotWorkerPool;
        std::unique_ptr<SlotWorkerPool> slotWorkerPool_;
    };
}
