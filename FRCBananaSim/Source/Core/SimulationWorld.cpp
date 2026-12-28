/**
 * @file SimulationWorld.cpp
 * @brief Multi-robot SimulationWorld implementation.
 */

#include "Core/SimulationWorld.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Systems/TransformPropagationSystem.h"
#include "Physics/PhysicsConfig.h"
#include "Physics/FieldColliderBodies.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Interaction/Systems/RollerContactSystem.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Telemetry/SliceProfileStats.h"
#include "Utils/Log.h"

#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyLockInterface.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <thread>

namespace FRCBananaSim::Core
{
    namespace
    {
        ECS::Core::Entity SpawnPieceEntity(
            ECS::Core::Scene& scene,
            Physics::Systems::PhysicsSystem* physicsSystem,
            const glm::vec3& posEngine,
            const glm::vec3& velEngine,
            const Session::BallParams& params,
            bool attachVisuals,
            bool createBodyNow = true)
        {
            Robot::AssembledRobot dummy;
            dummy.physicsSystem = physicsSystem
                ? std::shared_ptr<Physics::Systems::PhysicsSystem>(physicsSystem, [](Physics::Systems::PhysicsSystem*) {})
                : nullptr;
            ECS::Core::Entity e = Session::SpawnGamePieceBall(scene, dummy, posEngine, velEngine, params, attachVisuals);
            if (physicsSystem && createBodyNow)
            {
                physicsSystem->CreateBodiesNow();
            }
            return e;
        }
    }

    SimulationWorld::SimulationWorld()
    {
        for (uint32_t i = 0; i < kMaxRobots; ++i)
        {
            slots_[i].slotIndex = i;
        }
    }

    SimulationWorld::~SimulationWorld()
    {
        Shutdown();
    }

    bool SimulationWorld::Initialize(bool createDefaultGround, bool deterministicPhysics, bool attachVisuals, int joltTotalThreads)
    {
        if (initialized_)
        {
            return true;
        }

        attachVisuals_ = attachVisuals;
        if (!joltContext_.Initialize(deterministicPhysics, joltTotalThreads))
        {
            SIM_LOG_FATAL("SimulationWorld: Failed to initialize Jolt Physics Context.");
            return false;
        }

        scene_.SetFixedDeltaTime(Physics::PhysicsConfig::fixedDeltaTime);
        scene_.AddSystem(std::make_unique<ECS::Systems::TransformPropagationSystem>(scene_));

        physicsSystem_ = std::make_unique<Physics::Systems::PhysicsSystem>(scene_, joltContext_);
        flightAeroSystem_ = std::make_unique<Interaction::Systems::FlightAerodynamicsSystem>(scene_, &joltContext_);

        if (createDefaultGround)
        {
            groundEntity_ = Session::CreateFieldGround(
                scene_,
                glm::vec3(0.0f, 0.0f, 0.0f),
                glm::vec2(28.0f, 18.0f),
                glm::vec3(0.18f, 0.45f, 0.22f),
                attachVisuals_);
            physicsSystem_->RegisterExternalEntities({ groundEntity_ });
            physicsSystem_->CreateBodiesNow();
        }

        simTimeS_ = 0.0;
        ballModeOverridden_ = false;
        customFieldBuilt_ = false;
        customBallSolver_.Reset();
        initialized_ = true;
        return true;
    }

    struct SimulationWorld::SlotWorkerPool
    {
        std::vector<std::thread> workers;
        std::mutex mtx;
        std::condition_variable cvWork;
        std::condition_variable cvDone;
        uint64_t generation = 0;
        bool stopping = false;
        std::atomic<size_t> nextTask{ 0 };
        std::atomic<size_t> doneCount{ 0 };
        size_t taskCount = 0;
        const std::function<void(size_t)>* fn = nullptr;

        ~SlotWorkerPool()
        {
            {
                std::lock_guard<std::mutex> lock(mtx);
                stopping = true;
                ++generation;
            }
            cvWork.notify_all();
            for (auto& w : workers)
            {
                if (w.joinable()) w.join();
            }
        }

        void EnsureWorkers(size_t count)
        {
            if (workers.size() >= count) return;
            const size_t target = std::min<size_t>(count, kMaxRobots - 1);
            while (workers.size() < target)
            {
                workers.emplace_back([this]() { WorkerLoop(); });
            }
        }

        void WorkerLoop()
        {
            uint64_t seenGen = 0;
            for (;;)
            {
                const std::function<void(size_t)>* localFn = nullptr;
                size_t localCount = 0;
                {
                    std::unique_lock<std::mutex> lock(mtx);
                    cvWork.wait(lock, [&]() { return stopping || generation != seenGen; });
                    if (stopping) return;
                    seenGen = generation;
                    localFn = fn;
                    localCount = taskCount;
                }
                for (;;)
                {
                    const size_t idx = nextTask.fetch_add(1, std::memory_order_relaxed);
                    if (idx >= localCount) break;
                    (*localFn)(idx);
                }
                if (doneCount.fetch_add(1, std::memory_order_acq_rel) + 1 == workers.size() + 1)
                {
                    std::lock_guard<std::mutex> lock(mtx);
                    cvDone.notify_one();
                }
            }
        }

        template <typename Fn>
        void ParallelFor(size_t count, Fn&& taskFn)
        {
            if (count == 0) return;
            if (count == 1)
            {
                taskFn(0);
                return;
            }
            const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
            const size_t maxDesiredWorkers = (hw > 1) ? std::min<size_t>(count - 1, hw - 1) : 0;
            if (maxDesiredWorkers == 0)
            {
                for (size_t i = 0; i < count; ++i) taskFn(i);
                return;
            }
            EnsureWorkers(maxDesiredWorkers);

            std::function<void(size_t)> wrapper(std::forward<Fn>(taskFn));
            {
                std::lock_guard<std::mutex> lock(mtx);
                fn = &wrapper;
                taskCount = count;
                nextTask.store(0, std::memory_order_relaxed);
                doneCount.store(0, std::memory_order_relaxed);
                ++generation;
            }
            cvWork.notify_all();

            for (;;)
            {
                const size_t idx = nextTask.fetch_add(1, std::memory_order_relaxed);
                if (idx >= count) break;
                wrapper(idx);
            }
            const size_t participants = workers.size() + 1;
            if (doneCount.fetch_add(1, std::memory_order_acq_rel) + 1 < participants)
            {
                std::unique_lock<std::mutex> lock(mtx);
                cvDone.wait(lock, [&]() { return doneCount.load(std::memory_order_acquire) >= participants; });
            }
        }
    };

    void SimulationWorld::Shutdown()
    {
        if (!initialized_)
        {
            return;
        }

        slotWorkerPool_.reset();

        for (uint32_t i = 0; i < kMaxRobots; ++i)
        {
            RemoveRobotSlot(i);
        }

        ClearField();
        ClearAllGamePieces();

        if (groundEntity_ != ECS::Core::invalidEntity && scene_.IsEntityValid(groundEntity_))
        {
            if (physicsSystem_)
            {
                physicsSystem_->DestroyBody(groundEntity_);
                physicsSystem_->UnregisterExternalEntities({ groundEntity_ });
            }
            scene_.DestroyEntity(groundEntity_);
            groundEntity_ = ECS::Core::invalidEntity;
        }

        flightAeroSystem_.reset();
        physicsSystem_.reset();
        scene_.Clear();
        joltContext_.Shutdown();
        setupCollisionMode_ = false;
        initialized_ = false;
    }

    std::string SimulationWorld::DefaultShmNameForSlot(uint32_t slotIndex)
    {
        if (slotIndex == 0)
        {
            return Bridge::Shared::kMappingName;
        }
        return std::string(Bridge::Shared::kMappingName) + "_slot" + std::to_string(slotIndex);
    }

    uint16_t SimulationWorld::DefaultWsPortForSlot(uint32_t slotIndex)
    {
        return static_cast<uint16_t>(3300 + slotIndex);
    }

    std::string SimulationWorld::AllianceStationKey(Control::AllianceStation station)
    {
        switch (station)
        {
        case Control::AllianceStation::Red1: return "Red1";
        case Control::AllianceStation::Red2: return "Red2";
        case Control::AllianceStation::Red3: return "Red3";
        case Control::AllianceStation::Blue1: return "Blue1";
        case Control::AllianceStation::Blue2: return "Blue2";
        case Control::AllianceStation::Blue3: return "Blue3";
        default: return "";
        }
    }

    std::string SimulationWorld::AllianceName(Control::AllianceStation station)
    {
        switch (station)
        {
        case Control::AllianceStation::Red1:
        case Control::AllianceStation::Red2:
        case Control::AllianceStation::Red3:
            return "Red";
        case Control::AllianceStation::Blue1:
        case Control::AllianceStation::Blue2:
        case Control::AllianceStation::Blue3:
            return "Blue";
        default:
            return "";
        }
    }

    glm::dvec3 SimulationWorld::EngineToWorldNwu(const glm::vec3& pEngine) const
    {
        if (hasFieldManifest_)
        {
            return Field::FieldCoords::EngineToWpiNwu(
                glm::dvec3(pEngine), fieldManifest_.fieldLengthM, fieldManifest_.fieldWidthM);
        }
        return Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(pEngine));
    }

    glm::vec3 SimulationWorld::WorldNwuToEngine(const glm::dvec3& pNwu) const
    {
        if (hasFieldManifest_)
        {
            const glm::dvec3 e = Field::FieldCoords::WpiNwuToEngine(
                pNwu, fieldManifest_.fieldLengthM, fieldManifest_.fieldWidthM);
            return glm::vec3(static_cast<float>(e.x), static_cast<float>(e.y), static_cast<float>(e.z));
        }
        const glm::dvec3 e = Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(pNwu);
        return glm::vec3(static_cast<float>(e.x), static_cast<float>(e.y), static_cast<float>(e.z));
    }

    void SimulationWorld::ResolveInitialPoseEngine(
        const RobotSlotConfig& cfg,
        glm::vec3& outPosEngine,
        glm::quat& outRotEngine,
        glm::dvec3& outPosNwu,
        double& outHeadingRad) const
    {
        double xM = cfg.startXM;
        double yM = cfg.startYM;
        double headingDeg = cfg.startHeadingDeg;

        if (!cfg.hasExplicitStartPose && hasFieldManifest_)
        {
            // Safe default: quarter-field, centered. (0,0) is a
            // corner; pre-field engine origin is field center,
            // inside hub colliders -- both explode on load.
            xM = fieldManifest_.fieldLengthM * 0.25;
            yM = fieldManifest_.fieldWidthM * 0.5;
            headingDeg = 0.0;
            bool resolvedStation = false;
            const std::string key = AllianceStationKey(cfg.allianceStation);
            if (!key.empty())
            {
                auto it = fieldManifest_.allianceStations.find(key);
                if (it != fieldManifest_.allianceStations.end() &&
                    it->second.hasStartPose)
                {
                    xM = it->second.xM;
                    yM = it->second.yM;
                    headingDeg = it->second.headingDeg;
                    resolvedStation = true;
                }
            }

            // If no explicit station start pose was selected, verify the
            // quarter-field fallback does not overlap a field obstacle
            // (e.g. a mid-zone Hub sitting near x = L/4 in 2026 layouts).
            if (!resolvedStation && joltContext_.IsInitialized() && !fieldColliderBodies_.Empty())
            {
                struct NonMovingBroadPhaseFilter final : public JPH::BroadPhaseLayerFilter
                {
                    bool ShouldCollide(JPH::BroadPhaseLayer inLayer) const override
                    {
                        return inLayer == Physics::BroadPhaseLayers::NonMoving;
                    }
                };
                struct NonMovingObstacleFilter final : public JPH::ObjectLayerFilter
                {
                    bool ShouldCollide(JPH::ObjectLayer inLayer) const override
                    {
                        return inLayer == Physics::ObjectLayers::NonMoving;
                    }
                };

                // Check a generous robot envelope above the carpet (z in [0.05, 1.05] m)
                // so flat floor strips do not disqualify clear spawn spots.
                JPH::BoxShapeSettings probeSettings(JPH::Vec3(0.52f, 0.50f, 0.52f));
                auto probeResult = probeSettings.Create();
                if (probeResult.IsValid())
                {
                    const auto& narrow = joltContext_.GetPhysicsSystem().GetNarrowPhaseQuery();
                    NonMovingBroadPhaseFilter bpFilter;
                    NonMovingObstacleFilter objFilter;
                    JPH::CollideShapeSettings settings;

                    auto isPoseClear = [&](double cx, double cy) -> bool
                    {
                        const glm::dvec3 pE = Field::FieldCoords::WpiNwuToEngine(
                            glm::dvec3(cx, cy, 0.55),
                            fieldManifest_.fieldLengthM,
                            fieldManifest_.fieldWidthM);
                        const JPH::RVec3 jPos(
                            static_cast<float>(pE.x),
                            static_cast<float>(pE.y),
                            static_cast<float>(pE.z));
                        const JPH::RMat44 xform = JPH::RMat44::sTranslation(jPos);
                        JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> collector;
                        narrow.CollideShape(probeResult.Get().GetPtr(),
                            JPH::Vec3::sReplicate(1.0f), xform, settings, jPos,
                            collector, bpFilter, objFilter);
                        return !collector.HadHit();
                    };

                    if (!isPoseClear(xM, yM))
                    {
                        struct Candidate { double x; double y; double hdg; };
                        std::vector<Candidate> candidates;
                        if (!key.empty())
                        {
                            auto it = fieldManifest_.allianceStations.find(key);
                            if (it != fieldManifest_.allianceStations.end())
                                candidates.push_back({it->second.xM, it->second.yM, it->second.headingDeg});
                        }
                        const double L = fieldManifest_.fieldLengthM;
                        const double W = fieldManifest_.fieldWidthM;
                        for (double xf : {0.20, 0.15, 0.10, 0.30, 0.35})
                            for (double yf : {0.50, 0.35, 0.65, 0.25, 0.75})
                                candidates.push_back({L * xf, W * yf, 0.0});
                        for (const char* stKey : {"Blue2", "Blue1", "Blue3", "Red2", "Red1", "Red3"})
                        {
                            auto it = fieldManifest_.allianceStations.find(stKey);
                            if (it != fieldManifest_.allianceStations.end())
                                candidates.push_back({it->second.xM, it->second.yM, it->second.headingDeg});
                        }
                        for (const auto& c : candidates)
                        {
                            if (std::isfinite(c.x) && std::isfinite(c.y) && isPoseClear(c.x, c.y))
                            {
                                xM = c.x;
                                yM = c.y;
                                headingDeg = c.hdg;
                                break;
                            }
                        }
                    }
                }
            }
        }

        outPosNwu = glm::dvec3(xM, yM, 0.002);
        outHeadingRad = glm::radians(headingDeg);
        outPosEngine = WorldNwuToEngine(outPosNwu);
        const glm::dquat qNwu = glm::angleAxis(outHeadingRad, glm::dvec3(0.0, 0.0, 1.0));
        outRotEngine = glm::quat(Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToEngine(qNwu));
    }

    bool SimulationWorld::LoadField(const Field::FieldManifest& manifest)
    {
        if (!initialized_)
        {
            return false;
        }

        ClearField();
        fieldManifest_ = manifest;
        // Elevated thin vertical hub-chute zones (e.g. REBUILT Block_Field blue_score/red_score
        // at Z~1.0m, halfExtentsM.x<=0.10m) sit at the outake ramp exit where scored balls
        // can bounce slightly upward (+Z) while crossing X=5.0m; do not let a downward Z
        // normal filter drop valid scores.
        for (auto& zone : fieldManifest_.scoringZones)
        {
            if (zone.type == "PieceEntersZone" && zone.shape == "Box" &&
                zone.requireEntryDirection && zone.halfExtentsM.x <= 0.10 &&
                zone.centerM.z >= 0.75 && std::abs(zone.entryPlaneNormal.z) > 0.9)
            {
                zone.requireEntryDirection = false;
            }
        }
        hasFieldManifest_ = true;

        fieldColliderBodies_ = Physics::CreateFieldColliderBodies(joltContext_, fieldManifest_);
        pieceManager_ = std::make_unique<Field::PieceManager>(fieldManifest_);
        matchController_ = std::make_unique<Field::MatchController>(fieldManifest_);

        pieceManager_->onBodyReset = [this](Field::ManagedPiece& mp)
        {
            const size_t idx = static_cast<size_t>(mp.state.id);
            if (idx < managedPieceEntities_.size())
            {
                SyncPieceBodyToManaged(mp, managedPieceEntities_[idx]);
            }
        };

        matchController_->onResetPieces = [this]()
        {
            ResetFieldPieces();
        };

        matchController_->onTeleport = [this](const Field::PoseConfig& pose)
        {
            const bool rezero = (pose.gyroBehavior != "FieldAbsolute");
            TeleportRobot(0, glm::dvec3(pose.xM, pose.yM, 0.002), glm::radians(pose.headingDeg), rezero);
        };

        SpawnManagedPieceEntities();
        customFieldBuilt_ = false;
        if (!ballModeOverridden_)
        {
            const Physics::BallPhysicsMode fieldDesired = manifest.customSpherePhysics
                ? Physics::BallPhysicsMode::CustomSolverLevel3
                : Physics::BallPhysicsMode::JoltLevel1;
            ApplyBallPhysicsMode(fieldDesired);
        }
        if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
        {
            customBallSolver_.BuildFieldColliders(fieldManifest_);
            customFieldBuilt_ = true;
            customBallSolver_.ActivateForScene(scene_, joltContext_);
        }

        // Robots configured before the field existed sit at the
        // engine origin = field center, inside colliders.
        // Re-resolve every active slot onto the field and seed
        // the practice pose to match.
        for (auto& slot : slots_)
        {
            if (!slot.active) continue;
            glm::vec3 posE; glm::quat rotE;
            glm::dvec3 posNwu; double headingRad = 0.0;
            ResolveInitialPoseEngine(slot.config, posE, rotE,
                                     posNwu, headingRad);
            TeleportRobot(slot.slotIndex, posNwu, headingRad,
                          slot.config.rezeroGyroOnTeleport);
            if (slot.slotIndex == 0)
            {
                auto& pose = matchController_->PracticePose();
                pose.xM = posNwu.x;
                pose.yM = posNwu.y;
                pose.headingDeg = glm::degrees(headingRad);
            }
        }
        return true;
    }

    bool SimulationWorld::LoadFieldFromFile(const std::string& fieldJsonPath, std::string& outError)
    {
        Field::FieldManifest manifest;
        if (!Field::LoadFieldManifest(fieldJsonPath, manifest, outError))
        {
            return false;
        }
        return LoadField(manifest);
    }

    void SimulationWorld::ClearField()
    {
        for (ECS::Core::Entity e : managedPieceEntities_)
        {
            if (e != ECS::Core::invalidEntity && scene_.IsEntityValid(e))
            {
                if (physicsSystem_)
                {
                    physicsSystem_->DestroyBody(e);
                    physicsSystem_->UnregisterExternalEntities({ e });
                }
                scene_.DestroyEntity(e);
            }
        }
        managedPieceEntities_.clear();

        if (joltContext_.IsInitialized() && !fieldColliderBodies_.Empty())
        {
            Physics::RemoveFieldColliderBodies(joltContext_, fieldColliderBodies_);
        }
        fieldColliderBodies_ = Physics::FieldBodies{};

        matchController_.reset();
        pieceManager_.reset();
        hasFieldManifest_ = false;
        customFieldBuilt_ = false;
        customBallSolver_.ClearFieldColliders();
    }

    void SimulationWorld::SpawnManagedPieceEntities()
    {
        if (!pieceManager_)
        {
            return;
        }

        managedPieceEntities_.reserve(pieceManager_->Pieces().size());
        for (const auto& piece : pieceManager_->Pieces())
        {
            managedPieceEntities_.push_back(
                SpawnManagedPieceEntity(piece, glm::dvec3(0.0), false));
        }
        if (physicsSystem_)
        {
            physicsSystem_->CreateBodiesNow();
        }
        if (joltContext_.IsInitialized())
        {
            joltContext_.GetPhysicsSystem().OptimizeBroadPhase();
        }
        if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
        {
            for (ECS::Core::Entity e : managedPieceEntities_)
            {
                if (e != ECS::Core::invalidEntity)
                {
                    customBallSolver_.AddOrSyncBallEntity(e, scene_, joltContext_);
                }
            }
        }
    }

    ECS::Core::Entity SimulationWorld::SpawnManagedPieceEntity(
        const Field::ManagedPiece& piece, const glm::dvec3& velNwu, bool createBodyNow)
    {
        {
            Session::BallParams params;
            params.diameterM = static_cast<float>(piece.config.diameterM);
            params.massKg = static_cast<float>(piece.config.massKg);
            params.friction = static_cast<float>(piece.config.friction);
            params.restitution = static_cast<float>(piece.config.restitution);
            params.complianceK = piece.config.complianceK;
            params.shape = piece.config.shape;
            params.sizeM = glm::vec3(
                static_cast<float>(piece.config.sizeM.x),
                static_cast<float>(piece.config.sizeM.y),
                static_cast<float>(piece.config.sizeM.z));
            params.colorRgb = glm::vec3(
                static_cast<float>(piece.config.colorRgb.x),
                static_cast<float>(piece.config.colorRgb.y),
                static_cast<float>(piece.config.colorRgb.z));
            params.name = piece.config.name;
            params.subShapes = piece.config.subShapes;
            params.spawnAsleep = (glm::length(velNwu) < 1e-6 &&
                                  piece.spawn.z <= piece.config.RestHeightM() + 0.01);

            const glm::vec3 posEngine = WorldNwuToEngine(piece.spawn);
            // NWU velocity -> engine (x=width, y=up, z=length).
            const glm::vec3 velEngine(
                static_cast<float>(velNwu.y),
                static_cast<float>(velNwu.z),
                static_cast<float>(velNwu.x));
            ECS::Core::Entity e = SpawnPieceEntity(
                scene_, physicsSystem_.get(), posEngine, velEngine, params, attachVisuals_, createBodyNow);
            if (createBodyNow && ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3 && e != ECS::Core::invalidEntity)
            {
                customBallSolver_.AddOrSyncBallEntity(e, scene_, joltContext_);
            }
            return e;
        }
    }

    void SimulationWorld::SyncPieceBodyToManaged(Field::ManagedPiece& mp, ECS::Core::Entity entity)
    {
        if (entity == ECS::Core::invalidEntity || !scene_.IsEntityValid(entity))
        {
            return;
        }

        const glm::vec3 posEngine = WorldNwuToEngine(mp.spawn);
        const glm::quat identityRot(1.0f, 0.0f, 0.0f, 0.0f);

        if (auto* t = scene_.GetComponent<ECS::Components::TransformComponent>(entity))
        {
            t->position = posEngine;
            t->rotation = identityRot;
        }
        if (auto* wt = scene_.GetComponent<ECS::Components::WorldTransformComponent>(entity))
        {
            wt->worldPosition = posEngine;
            wt->worldRotation = identityRot;
        }
        if (auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(entity))
        {
            gp->state = Interaction::Components::GamePieceState::Free;
            gp->ownerRobotSlot = -1;
            gp->capturingRobot = ECS::Core::invalidEntity;
            gp->linearVelocity = glm::vec3(0.0f);
            gp->angularVelocity = glm::vec3(0.0f);
            gp->hasAnalyticChannelState = false;
            gp->muzzleCollisionMaskTicks = 0;
        }
        if (auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(entity))
        {
            rb->linearVelocity = glm::vec3(0.0f);
            rb->angularVelocity = glm::vec3(0.0f);
            rb->useCCD = false;
            rb->appliedUseCCD = false;
            rb->syncedSleepingPose = false;
            if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
            {
                customBallSolver_.TeleportBall(entity, posEngine, identityRot);
                return;
            }
            if (!rb->bodyID.IsInvalid() && joltContext_.IsInitialized())
            {
                auto& bi = joltContext_.GetBodyInterface();
                const JPH::RVec3 joltPos(posEngine.x, posEngine.y, posEngine.z);
                if (bi.IsAdded(rb->bodyID))
                {
                    bi.SetPositionAndRotation(
                        rb->bodyID,
                        joltPos,
                        JPH::Quat::sIdentity(),
                        JPH::EActivation::Activate);
                    bi.SetLinearAndAngularVelocity(rb->bodyID, JPH::Vec3::sZero(), JPH::Vec3::sZero());
                    bi.SetMotionQuality(rb->bodyID, JPH::EMotionQuality::Discrete);
                }
            }
        }
    }

    int SimulationWorld::FireFieldEvent(
        const std::string& name, const glm::dvec3& velocityNwu,
        std::optional<glm::dvec3> positionNwu,
        bool randomPosition)
    {
        if (!pieceManager_) return 0;
        auto events = pieceManager_->FireEvent(
            name, velocityNwu, positionNwu, randomPosition);
        for (const auto& ev : events)
        {
            if (ev.pieceIndex < 0 ||
                ev.pieceIndex >= static_cast<int>(
                    pieceManager_->Pieces().size()))
                continue;
            // Entities stay index-aligned with Pieces().
            while (static_cast<int>(
                       managedPieceEntities_.size()) <
                   ev.pieceIndex)
                managedPieceEntities_.push_back(
                    ECS::Core::invalidEntity);
            ECS::Core::Entity e = SpawnManagedPieceEntity(
                pieceManager_->Pieces()[ev.pieceIndex],
                ev.velocityMps);
            if (static_cast<int>(
                    managedPieceEntities_.size()) ==
                ev.pieceIndex)
                managedPieceEntities_.push_back(e);
            else
                managedPieceEntities_[ev.pieceIndex] = e;
        }
        return static_cast<int>(events.size());
    }

    void SimulationWorld::ResetFieldPieces()
    {
        if (pieceManager_)
        {
            pieceManager_->ResetToStartingLayout();
            // Human-player-fed pieces were truncated away by
            // the reset; destroy their entities to match.
            while (managedPieceEntities_.size() >
                   pieceManager_->Pieces().size())
            {
                ECS::Core::Entity e = managedPieceEntities_.back();
                managedPieceEntities_.pop_back();
                if (e != ECS::Core::invalidEntity &&
                    scene_.IsEntityValid(e))
                {
                    if (physicsSystem_)
                    {
                        physicsSystem_->DestroyBody(e);
                        physicsSystem_->UnregisterExternalEntities({ e });
                    }
                    scene_.DestroyEntity(e);
                }
            }
        }
    }

    bool SimulationWorld::SpawnManagedGamePiece(
        const std::string& typeId,
        const glm::dvec3& posWpiNWU,
        const glm::dvec3& velWpiNWU)
    {
        if (!initialized_ || !pieceManager_)
        {
            return false;
        }
        auto& mp = pieceManager_->SpawnPiece(typeId, posWpiNWU);
        mp.state.prevPos = posWpiNWU;
        mp.state.pos = posWpiNWU;
        const size_t idx = pieceManager_->Pieces().size() - 1;
        ECS::Core::Entity e = SpawnManagedPieceEntity(mp, velWpiNWU);
        while (managedPieceEntities_.size() < idx)
        {
            managedPieceEntities_.push_back(ECS::Core::invalidEntity);
        }
        if (managedPieceEntities_.size() == idx)
        {
            managedPieceEntities_.push_back(e);
        }
        else
        {
            managedPieceEntities_[idx] = e;
        }
        UpdateManagedPieceTrackerLayout();
        return e != ECS::Core::invalidEntity;
    }

    ECS::Core::Entity SimulationWorld::SpawnFreeGamePiece(
        const glm::vec3& posEngine,
        const glm::vec3& velEngine,
        const Session::BallParams& params)
    {
        if (!initialized_)
        {
            return ECS::Core::invalidEntity;
        }
        ECS::Core::Entity e = SpawnPieceEntity(scene_, physicsSystem_.get(), posEngine, velEngine, params, attachVisuals_);
        if (e != ECS::Core::invalidEntity)
        {
            freePieceEntities_.push_back(e);
            if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
            {
                customBallSolver_.AddOrSyncBallEntity(e, scene_, joltContext_);
            }
        }
        return e;
    }

    void SimulationWorld::ClearAllGamePieces()
    {
        auto destroyList = [&](std::vector<ECS::Core::Entity>& list)
        {
            for (ECS::Core::Entity e : list)
            {
                if (e != ECS::Core::invalidEntity && scene_.IsEntityValid(e))
                {
                    if (physicsSystem_)
                    {
                        physicsSystem_->DestroyBody(e);
                        physicsSystem_->UnregisterExternalEntities({ e });
                    }
                    scene_.DestroyEntity(e);
                }
            }
            list.clear();
        };

        destroyList(freePieceEntities_);
        if (pieceManager_)
        {
            destroyList(managedPieceEntities_);
        }
        if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
        {
            customBallSolver_.ActivateForScene(scene_, joltContext_);
        }
    }

    void SimulationWorld::ClearFreeGamePieces()
    {
        for (ECS::Core::Entity e : freePieceEntities_)
        {
            if (e != ECS::Core::invalidEntity && scene_.IsEntityValid(e))
            {
                if (physicsSystem_)
                {
                    physicsSystem_->DestroyBody(e);
                    physicsSystem_->UnregisterExternalEntities({ e });
                }
                scene_.DestroyEntity(e);
            }
        }
        freePieceEntities_.clear();
        if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
        {
            customBallSolver_.ActivateForScene(scene_, joltContext_);
        }
    }

    std::vector<std::string>
    SimulationWorld::StartPositionWarnings() const
    {
        std::vector<Field::RobotStartPose> robots;
        for (const auto& slot : slots_)
        {
            if (!slot.active) continue;
            glm::vec3 posE; glm::quat rotE;
            glm::dvec3 posNwu; double headingRad = 0;
            ResolveInitialPoseEngine(slot.config, posE, rotE,
                                     posNwu, headingRad);
            Field::RobotStartPose r;
            r.alliance = AllianceName(slot.config.allianceStation);
            r.label = AllianceStationKey(
                slot.config.allianceStation);
            if (r.label.empty())
                r.label = "Slot " +
                    std::to_string(slot.slotIndex);
            r.centerM = {posNwu.x, posNwu.y};
            r.headingDeg = glm::degrees(headingRad);
            // Footprint from swerve module extent + bumper
            // margin; fall back to a typical frame.
            double minX = 1e9, maxX = -1e9,
                   minY = 1e9, maxY = -1e9;
            for (const auto& mod :
                 slot.loadedSidecar.swerve.modules)
            {
                glm::dvec2 loc =
                    Robot::Schema::ModuleLocationNWU(mod.posM);
                minX = std::min(minX, loc.x);
                maxX = std::max(maxX, loc.x);
                minY = std::min(minY, loc.y);
                maxY = std::max(maxY, loc.y);
            }
            if (maxX > minX)
            {
                r.lengthM = (maxX - minX) + 0.18;
                r.widthM = (maxY - minY) + 0.18;
            }
            robots.push_back(r);
        }
        return Field::CheckStartZones(fieldManifest_, robots);
    }

    bool SimulationWorld::ConfigureRobotSlot(uint32_t slotIndex, const RobotSlotConfig& cfg, std::string& outError)
    {
        if (!initialized_)
        {
            outError = "SimulationWorld is not initialized.";
            return false;
        }
        if (slotIndex >= kMaxRobots)
        {
            outError = "Robot slot index out of range [0..5].";
            return false;
        }

        Robot::Schema::RobotSchemaLoader loader;
        if (!loader.LoadRobot(cfg.paths.manifestPath, cfg.paths.sidecarPath, cfg.paths.materialsPath))
        {
            outError = "Failed to load Schema v1 files for slot " + std::to_string(slotIndex);
            for (const auto& e : loader.GetErrors())
            {
                outError += "\n - " + e;
            }
            return false;
        }

        RemoveRobotSlot(slotIndex);

        RobotSlot& slot = slots_[slotIndex];
        slot.slotIndex = slotIndex;
        slot.config = cfg;
        slot.config.enabled = true;
        slot.loadedSidecar = loader.GetSidecar();
        slot.loadedCalibrationOverlay = loader.GetCalibrationOverlay();
        slot.loadedSourceHashes = loader.GetBaseSourceHashes();

        glm::vec3 spawnPosEngine(0.0f, 0.002f, 0.0f);
        glm::quat spawnRotEngine(1.0f, 0.0f, 0.0f, 0.0f);
        glm::dvec3 spawnNwu(0.0);
        double headingRad = 0.0;
        ResolveInitialPoseEngine(cfg, spawnPosEngine, spawnRotEngine, spawnNwu, headingRad);

        const auto* calPtr = loader.GetCalibrationOverlay().IsEmpty() ? nullptr : &loader.GetCalibrationOverlay();
        Robot::RobotAssembler assembler(scene_, &joltContext_);
        slot.robot = assembler.Assemble(
            loader.GetManifest(),
            slot.loadedSidecar,
            loader.GetMaterials(),
            spawnPosEngine,
            spawnRotEngine,
            calPtr,
            &loader.GetBaseSourceHashes(),
            physicsSystem_.get(),
            slotIndex,
            flightAeroSystem_.get());

        if (!slot.robot.isSuccess)
        {
            outError = slot.robot.errorMessage;
            slot.active = false;
            return false;
        }

        slot.active = true;
        ApplySetupCollisionToSlot(slot);
        slot.useDirectInputs = false;
        slot.inputs = Control::SimInputs{};
        if (slot.robot.dispatcher)
        {
            slot.robot.dispatcher->SeedInputLimits(slot.inputs);
        }
        slot.outputs = Control::SimOutputs{};
        if (slot.robot.electricalSystem)
        {
            slot.robot.electricalSystem->SetOutputs(&slot.outputs);
        }
        if (slot.robot.sensorSystem)
        {
            slot.robot.sensorSystem->SetOutputs(&slot.outputs);
            slot.robot.sensorSystem->ResetPose(
                glm::angleAxis(headingRad, glm::dvec3(0.0, 0.0, 1.0)),
                cfg.rezeroGyroOnTeleport);
        }
        if (slot.robot.swerveSystem)
        {
            const glm::vec3 chassisEngineNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(spawnPosEngine);
            slot.robot.swerveSystem->ResetPose(chassisEngineNwu, headingRad);
        }

        if (cfg.enableTransports)
        {
            StartSlotTransports(slot);
        }

        ApplyCustomSolverHooks();
        if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
        {
            std::array<Physics::CustomRobotSlotDesc, kMaxRobots> descs{};
            BuildCustomRobotDescs(descs);
            customBallSolver_.RebuildRobotCache(descs[slotIndex], joltContext_, scene_);
        }

        if (onRobotAssembled)
        {
            onRobotAssembled(slotIndex, slot.robot);
        }
        return true;
    }

    bool SimulationWorld::AssembleRobotSlotFromData(
        uint32_t slotIndex,
        const Robot::Schema::RobotManifest& manifest,
        const Robot::Schema::RobotSidecar& sidecar,
        const Robot::Schema::MaterialLibrary& materials,
        const RobotSlotConfig& cfg,
        std::string& outError,
        const Calibration::CalibrationOverlay* calibration,
        const Calibration::CalibrationSourceHashes* sourceHashes)
    {
        if (!initialized_)
        {
            outError = "SimulationWorld is not initialized.";
            return false;
        }
        if (slotIndex >= kMaxRobots)
        {
            outError = "Robot slot index out of range [0..5].";
            return false;
        }

        RemoveRobotSlot(slotIndex);

        RobotSlot& slot = slots_[slotIndex];
        slot.slotIndex = slotIndex;
        slot.config = cfg;
        slot.config.enabled = true;
        slot.loadedSidecar = sidecar;
        slot.loadedCalibrationOverlay = calibration ? *calibration : Calibration::CalibrationOverlay{};
        slot.loadedSourceHashes = sourceHashes ? *sourceHashes : Calibration::CalibrationSourceHashes{};

        glm::vec3 spawnPosEngine(0.0f, 0.002f, 0.0f);
        glm::quat spawnRotEngine(1.0f, 0.0f, 0.0f, 0.0f);
        glm::dvec3 spawnNwu(0.0);
        double headingRad = 0.0;
        ResolveInitialPoseEngine(cfg, spawnPosEngine, spawnRotEngine, spawnNwu, headingRad);

        Robot::RobotAssembler assembler(scene_, &joltContext_);
        slot.robot = assembler.Assemble(
            manifest,
            sidecar,
            materials,
            spawnPosEngine,
            spawnRotEngine,
            calibration,
            sourceHashes,
            physicsSystem_.get(),
            slotIndex,
            flightAeroSystem_.get());

        if (!slot.robot.isSuccess)
        {
            outError = slot.robot.errorMessage;
            slot.active = false;
            return false;
        }

        slot.active = true;
        ApplySetupCollisionToSlot(slot);
        slot.useDirectInputs = false;
        slot.inputs = Control::SimInputs{};
        if (slot.robot.dispatcher)
        {
            slot.robot.dispatcher->SeedInputLimits(slot.inputs);
        }
        slot.outputs = Control::SimOutputs{};
        if (slot.robot.electricalSystem)
        {
            slot.robot.electricalSystem->SetOutputs(&slot.outputs);
        }
        if (slot.robot.sensorSystem)
        {
            slot.robot.sensorSystem->SetOutputs(&slot.outputs);
            slot.robot.sensorSystem->ResetPose(
                glm::angleAxis(headingRad, glm::dvec3(0.0, 0.0, 1.0)),
                cfg.rezeroGyroOnTeleport);
        }
        if (slot.robot.swerveSystem)
        {
            const glm::vec3 chassisEngineNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(spawnPosEngine);
            slot.robot.swerveSystem->ResetPose(chassisEngineNwu, headingRad);
        }

        if (cfg.enableTransports)
        {
            StartSlotTransports(slot);
        }

        ApplyCustomSolverHooks();
        if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
        {
            std::array<Physics::CustomRobotSlotDesc, kMaxRobots> descs{};
            BuildCustomRobotDescs(descs);
            customBallSolver_.RebuildRobotCache(descs[slotIndex], joltContext_, scene_);
        }

        if (onRobotAssembled)
        {
            onRobotAssembled(slotIndex, slot.robot);
        }
        return true;
    }

    void SimulationWorld::ApplySetupCollisionToSlot(RobotSlot& slot)
    {
        slot.robot.collisionEnabled = !setupCollisionMode_;
        if (!initialized_ || !joltContext_.IsInitialized())
            return;
        auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(
            slot.robot.chassisEntity);
        if (!rb || rb->bodyID.IsInvalid())
            return;
        auto& bodyInterface = joltContext_.GetBodyInterface();
        bodyInterface.SetObjectLayer(rb->bodyID, setupCollisionMode_
            ? Physics::ObjectLayers::SetupRobot
            : Physics::ObjectLayers::Moving);
        bodyInterface.SetLinearVelocity(rb->bodyID, JPH::Vec3::sZero());
        bodyInterface.SetAngularVelocity(rb->bodyID, JPH::Vec3::sZero());
        bodyInterface.ActivateBody(rb->bodyID);
    }

    void SimulationWorld::SetSetupCollisionMode(bool enabled)
    {
        if (setupCollisionMode_ == enabled)
            return;
        setupCollisionMode_ = enabled;
        for (auto& slot : slots_)
            if (slot.active)
                ApplySetupCollisionToSlot(slot);
    }

    void SimulationWorld::RemoveRobotSlot(uint32_t slotIndex)
    {
        if (slotIndex >= kMaxRobots)
        {
            return;
        }

        RobotSlot& slot = slots_[slotIndex];
        StopSlotTransports(slot);

        if (slot.active)
        {
            if (onRobotTeardown)
            {
                onRobotTeardown(slotIndex, slot.robot);
            }

            // Release any pieces captured by this slot
            const int32_t signedSlot = static_cast<int32_t>(slotIndex);
            for (ECS::Core::Entity pEntity : scene_.Query<Interaction::Components::GamePieceComponent>())
            {
                if (auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(pEntity))
                {
                    if (gp->ownerRobotSlot == signedSlot ||
                        (slot.robot.chassisEntity != ECS::Core::invalidEntity && gp->capturingRobot == slot.robot.chassisEntity))
                    {
                        gp->state = Interaction::Components::GamePieceState::Free;
                        gp->ownerRobotSlot = -1;
                        gp->capturingRobot = ECS::Core::invalidEntity;
                        gp->hasAnalyticChannelState = false;
                        gp->muzzleCollisionMaskTicks = 0;
                    }
                }
            }

            Robot::RobotAssembler::TeardownRobot(slot.robot);
        }
        customBallSolver_.ClearRobotCache(slotIndex);

        slot.active = false;
        slot.useDirectInputs = false;
        slot.inputs = Control::SimInputs{};
        slot.outputs = Control::SimOutputs{};
        slot.transportSession = Session::TransportSession{};
        slot.lastTransportState = Session::TransportState{};
        slot.loadedSidecar = Robot::Schema::RobotSidecar{};
        slot.config = RobotSlotConfig{};
    }

    void SimulationWorld::StartSlotTransports(RobotSlot& slot)
    {
        StopSlotTransports(slot);

        const std::string shmName = slot.config.shmMappingName.empty()
            ? DefaultShmNameForSlot(slot.slotIndex)
            : slot.config.shmMappingName;
        slot.sharedBridge = std::make_unique<Bridge::SharedMemoryBridge>(shmName);

        if (slot.config.enableWebSocket)
        {
            const uint16_t wsPort = (slot.config.wsPort != 0)
                ? slot.config.wsPort
                : DefaultWsPortForSlot(slot.slotIndex);
            Bridge::BridgeConfig wsCfg;
            wsCfg.port = wsPort;
            slot.wsServer = std::make_unique<Bridge::HALSimWebSocketServer>(wsCfg);
            if (slot.robot.dispatcher)
            {
                slot.wsServer->SetDispatcher(slot.robot.dispatcher);
            }
            slot.wsServer->Start();
        }

        if (slot.config.enableNetworkHal)
        {
            const uint16_t netPort = (slot.config.netHalPort != 0)
                ? slot.config.netHalPort
                : static_cast<uint16_t>(Bridge::NetHal::kDefaultPort + slot.slotIndex);
            slot.netHalBridge = std::make_unique<Bridge::NetworkHalBridge>(netPort);
            if (slot.robot.dispatcher)
            {
                slot.netHalBridge->SetDispatcher(slot.robot.dispatcher);
            }
            slot.netHalBridge->Start();
        }

        if (slot.robot.dispatcher)
        {
            slot.sharedBridge->SetDispatcher(slot.robot.dispatcher);
        }

        slot.sharedBridge->Start();
    }

    void SimulationWorld::StopSlotTransports(RobotSlot& slot)
    {
        if (slot.sharedBridge)
        {
            slot.sharedBridge->Stop();
            slot.sharedBridge.reset();
        }
        if (slot.netHalBridge)
        {
            slot.netHalBridge->Stop();
            slot.netHalBridge.reset();
        }
        if (slot.wsServer)
        {
            slot.wsServer->Stop();
            slot.wsServer.reset();
        }
    }

    void SimulationWorld::SetSlotDirectInputs(uint32_t slotIndex, const Control::SimInputs& inputs)
    {
        if (slotIndex >= kMaxRobots)
        {
            return;
        }
        slots_[slotIndex].useDirectInputs = true;
        slots_[slotIndex].inputs = inputs;
    }

    void SimulationWorld::ClearSlotDirectInputs(uint32_t slotIndex)
    {
        if (slotIndex >= kMaxRobots)
        {
            return;
        }
        slots_[slotIndex].useDirectInputs = false;
    }

    void SimulationWorld::TeleportRobot(uint32_t slotIndex, const glm::dvec3& posWpiNWU, double headingRad, bool rezeroGyro)
    {
        if (slotIndex >= kMaxRobots)
        {
            return;
        }
        RobotSlot& slot = slots_[slotIndex];
        if (!slot.active)
        {
            return;
        }

        const glm::vec3 posEngine = WorldNwuToEngine(posWpiNWU);
        const glm::dquat qNwu = glm::angleAxis(headingRad, glm::dvec3(0.0, 0.0, 1.0));
        const glm::quat rotEngine(Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToEngine(qNwu));

        // 1. Move root/chassis ECS transforms and Jolt body with zeroed velocities
        const ECS::Core::Entity targetEntity =
            (slot.robot.chassisEntity != ECS::Core::invalidEntity)
            ? slot.robot.chassisEntity
            : slot.robot.rootLinkEntity;

        if (targetEntity != ECS::Core::invalidEntity && scene_.IsEntityValid(targetEntity))
        {
            if (auto* t = scene_.GetComponent<ECS::Components::TransformComponent>(targetEntity))
            {
                t->position = posEngine;
                t->rotation = rotEngine;
            }
            if (auto* wt = scene_.GetComponent<ECS::Components::WorldTransformComponent>(targetEntity))
            {
                wt->worldPosition = posEngine;
                wt->worldRotation = rotEngine;
            }
            if (auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(targetEntity))
            {
                rb->linearVelocity = glm::vec3(0.0f);
                rb->angularVelocity = glm::vec3(0.0f);
                if (!rb->bodyID.IsInvalid() && joltContext_.IsInitialized())
                {
                    auto& bi = joltContext_.GetBodyInterface();
                    if (bi.IsAdded(rb->bodyID))
                    {
                        bi.SetPositionAndRotation(
                            rb->bodyID,
                            JPH::RVec3(posEngine.x, posEngine.y, posEngine.z),
                            JPH::Quat(rotEngine.x, rotEngine.y, rotEngine.z, rotEngine.w),
                            JPH::EActivation::Activate);
                        bi.SetLinearAndAngularVelocity(rb->bodyID, JPH::Vec3::sZero(), JPH::Vec3::sZero());
                    }
                }
            }
        }

        // 2. Reset SwerveDrivetrainModel pose & midpoint velocity deltas
        if (slot.robot.swerveSystem)
        {
            const glm::vec3 chassisEngineNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(posEngine);
            slot.robot.swerveSystem->ResetPose(chassisEngineNwu, headingRad);
        }

        // 3. Reset IMU orientation/yaw
        if (slot.robot.sensorSystem)
        {
            slot.robot.sensorSystem->ResetPose(qNwu, rezeroGyro);
        }

        // 4. Release any pieces owned/captured by this robot slot
        const int32_t signedSlot = static_cast<int32_t>(slotIndex);
        for (ECS::Core::Entity pEntity : scene_.Query<Interaction::Components::GamePieceComponent>())
        {
            if (auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(pEntity))
            {
                if (gp->ownerRobotSlot == signedSlot ||
                    (slot.robot.chassisEntity != ECS::Core::invalidEntity && gp->capturingRobot == slot.robot.chassisEntity))
                {
                    gp->state = Interaction::Components::GamePieceState::Free;
                    gp->ownerRobotSlot = -1;
                    gp->capturingRobot = ECS::Core::invalidEntity;
                    gp->hasAnalyticChannelState = false;
                    gp->muzzleCollisionMaskTicks = 0;
                }
            }
        }

        // 5. Immediately propagate joint kinematics, flywheel visuals, and Jolt kinematic bodies
        if (slot.robot.jointKinematicsSystem)
        {
            slot.robot.jointKinematicsSystem->FixedUpdate(0.0);
        }
        if (slot.robot.flywheelSystem)
        {
            slot.robot.flywheelSystem->RenderUpdate();
        }
        if (joltContext_.IsInitialized())
        {
            auto& bi = joltContext_.GetBodyInterface();
            for (ECS::Core::Entity owned : slot.robot.ownedEntities)
            {
                if (owned == targetEntity) continue;
                auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(owned);
                auto* t = scene_.GetComponent<ECS::Components::TransformComponent>(owned);
                if (!rb || !t || !rb->isCreated || rb->bodyID.IsInvalid()) continue;
                if (rb->motionType == Physics::Components::BodyMotionType::Kinematic && bi.IsAdded(rb->bodyID))
                {
                    bi.SetPositionAndRotation(
                        rb->bodyID,
                        JPH::RVec3(t->position.x, t->position.y, t->position.z),
                        JPH::Quat(t->rotation.x, t->rotation.y, t->rotation.z, t->rotation.w),
                        JPH::EActivation::DontActivate);
                    bi.SetLinearAndAngularVelocity(rb->bodyID, JPH::Vec3::sZero(), JPH::Vec3::sZero());
                }
            }
        }
        scene_.UpdateSystems();

        if (slot.robot.chassisEntity != ECS::Core::invalidEntity)
        {
            Robot::RobotAssembler::AssembleOutputs(slot.robot, slot.outputs);
        }
    }

    void SimulationWorld::UpdateSlotTransportsPoll(RobotSlot& slot)
    {
        if (slot.useDirectInputs)
        {
            slot.lastTransportState = Session::TransportState{};
            return;
        }
        const bool localShmLive = slot.sharedBridge && slot.sharedBridge->IsClientConnected();
        if (!localShmLive && slot.netHalBridge && slot.netHalBridge->IsClientConnected())
        {
            slot.netHalBridge->UpdateInputs(slot.inputs);
            Session::TransportState st{};
            st.active = Session::ActiveTransport::SharedMemory;
            st.robotEnabled = slot.netHalBridge->DriverStationEnabled();
            st.autonomous = slot.netHalBridge->Autonomous();
            st.testMode = slot.netHalBridge->TestMode();
            st.eStopped = slot.netHalBridge->EStopped();
            slot.lastTransportState = st;
            return;
        }
        if (slot.sharedBridge)
        {
            slot.lastTransportState = Session::PollTransports(
                slot.transportSession, *slot.sharedBridge, slot.wsServer.get(), slot.inputs);
        }
        else
        {
            Control::ClearMotorDemands(slot.inputs);
            slot.inputs.robotEnabled = false;
            slot.lastTransportState = Session::TransportState{};
        }
    }

    void SimulationWorld::StepFlightAeroAndCcd(double physicsDtS)
    {
        if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
        {
            // Level 3 handles aero + tunneling-free substepping inline without Jolt bodies.
            if (pieceManager_)
            {
                for (size_t idx = 0; idx < pieceManager_->Pieces().size() && idx < managedPieceEntities_.size(); ++idx)
                {
                    auto& mp = pieceManager_->Pieces()[idx];
                    ECS::Core::Entity e = managedPieceEntities_[idx];
                    auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(e);
                    auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(e);
                    if (rb)
                    {
                        rb->useCCD = false;
                        if (rb->appliedUseCCD && rb->isCreated && !rb->bodyID.IsInvalid() && joltContext_.IsInitialized())
                        {
                            joltContext_.GetPhysicsSystem().GetBodyInterfaceNoLock().SetMotionQuality(
                                rb->bodyID, JPH::EMotionQuality::Discrete);
                            rb->appliedUseCCD = false;
                        }
                    }
                    if (gp)
                    {
                        const glm::vec3 v = gp->linearVelocity;
                        mp.speedMps = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
                    }
                }
            }
            return;
        }

        if (flightAeroSystem_)
        {
            flightAeroSystem_->FixedUpdate(physicsDtS);
        }

        // Sync speed-gated LinearCast CCD flag before PhysicsSystem::FixedUpdate
        if (pieceManager_ && joltContext_.IsInitialized())
        {
            const auto& lockInterface = joltContext_.GetPhysicsSystem().GetBodyLockInterfaceNoLock();
            JPH::BodyInterface& bodyInterface = joltContext_.GetPhysicsSystem().GetBodyInterfaceNoLock();
            const bool aeroUpdated = (flightAeroSystem_ != nullptr);
            UpdateManagedPieceTrackerLayout();
            JPH::PhysicsSystem& joltPs = joltContext_.GetPhysicsSystem();
            const uint32_t numActive = joltPs.GetNumActiveBodies(JPH::EBodyType::RigidBody);
            if (activePieceSeeded_ && pieceManager_->Pieces().size() > 32 && numActive <= 64)
            {
                const JPH::BodyID* activeIds = joltPs.GetActiveBodiesUnsafe(JPH::EBodyType::RigidBody);
                for (uint32_t i = 0; i < numActive; ++i)
                {
                    const JPH::Body* body = lockInterface.TryGetBody(activeIds[i]);
                    if (!body) continue;
                    const uint64_t ud = body->GetUserData();
                    if (ud == 0) continue;
                    const ECS::Core::Entity e = static_cast<ECS::Core::Entity>(ud - 1ULL);
                    if (e < entityToPieceIdx_.size() && entityToPieceIdx_[e] >= 0)
                    {
                        MarkManagedPieceActive(static_cast<size_t>(entityToPieceIdx_[e]));
                    }
                }
                for (const JPH::BodyID& deactId : joltContext_.LastDeactivatedBodies())
                {
                    const JPH::Body* body = lockInterface.TryGetBody(deactId);
                    if (!body) continue;
                    const uint64_t ud = body->GetUserData();
                    if (ud == 0) continue;
                    const ECS::Core::Entity e = static_cast<ECS::Core::Entity>(ud - 1ULL);
                    if (e < entityToPieceIdx_.size() && entityToPieceIdx_[e] >= 0)
                    {
                        MarkManagedPieceActive(static_cast<size_t>(entityToPieceIdx_[e]));
                    }
                }
                for (size_t idx : activePieceIndices_)
                {
                    SyncOneManagedPieceCcd(idx, lockInterface, bodyInterface, aeroUpdated);
                }
            }
            else
            {
                activePieceSeeded_ = false;
                for (size_t idx = 0; idx < pieceManager_->Pieces().size() && idx < managedPieceEntities_.size(); ++idx)
                {
                    SyncOneManagedPieceCcd(idx, lockInterface, bodyInterface, aeroUpdated);
                }
            }
        }
    }

    void SimulationWorld::StepSubstep(double subDtS, bool pollTransports,
                                      double physicsDtS)
    {
        if (!initialized_ || subDtS <= 0.0)
        {
            return;
        }

        const bool prof = Telemetry::SliceProfiler::IsEnabled();
        auto& profStats = Telemetry::SliceProfiler::Mutable();
        if (prof)
        {
            ++profStats.substepCount;
            if (physicsDtS > 0.0) ++profStats.physicsStepCalls;
        }

        for (uint32_t i = 0; i < kMaxRobots; ++i)
        {
            RobotSlot& slot = slots_[i];
            if (!slot.active)
            {
                continue;
            }
            if (pollTransports)
            {
                UpdateSlotTransportsPoll(slot);
            }
            effectiveInputsScratch_[i] = Session::ApplyEnableGate(slot.inputs);
        }

        // 1. Reset shared game-piece roller contact telemetry
        if (physicsDtS > 0.0)
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.rollerBeginTickNs);
            Interaction::Systems::RollerContactSystem::BeginTick(scene_);
        }

        // 2. Per-robot pre-physics stages (2..6a); rollers run only at the 200 Hz Jolt rate (physicsDtS)
        for (uint32_t i = 0; i < kMaxRobots; ++i)
        {
            RobotSlot& slot = slots_[i];
            if (!slot.active)
            {
                continue;
            }
            if (slot.robot.dispatcher)
            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.closedLoopNs);
                slot.robot.dispatcher->StepClosedLoopControllers(effectiveInputsScratch_[i], slot.outputs, subDtS);
            }
            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.applyInputsNs);
                Robot::RobotAssembler::ApplyInputs(slot.robot, effectiveInputsScratch_[i], scene_);
            }
            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.prePhysicsNs);
                Robot::RobotAssembler::StepPrePhysicsPipeline(slot.robot, subDtS, physicsDtS);
            }
        }

        // 3. Shared aerodynamic pass for airborne game pieces.
        // Jolt, aero, and CCD sync run at the 200 Hz outer
        // rate (physicsDtS > 0 on the last substep); the
        // robot plant/controllers stay at 1 kHz. Balls do
        // not need 1 kHz and 456 of them ate the frame.
        if (physicsDtS > 0.0)
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.flightAeroCcdNs);
            StepFlightAeroAndCcd(physicsDtS);
        }

        // 5. Single shared Jolt physics step across all robots, field colliders, and Level 1 pieces
        if (physicsSystem_ && physicsDtS > 0.0)
        {
            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.physicsFixedUpdateNs);
                physicsSystem_->FixedUpdate(physicsDtS);
                if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
                {
                    BuildCustomRobotDescs(customRobotDescs_);
                    customBallSolver_.Step(physicsDtS, scene_, joltContext_, customRobotDescs_);
                }
            }
        }

        // 6. Per-robot post-physics stages (7b..8) & output assembly
        for (uint32_t i = 0; i < kMaxRobots; ++i)
        {
            RobotSlot& slot = slots_[i];
            if (!slot.active)
            {
                continue;
            }
            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.postPhysicsNs);
                Robot::RobotAssembler::StepPostPhysicsPipeline(slot.robot, subDtS, physicsDtS > 0.0);
            }
            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.assembleOutputsNs);
                Robot::RobotAssembler::AssembleOutputs(slot.robot, slot.outputs);
            }
        }
        if (physicsDtS > 0.0 && ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
        {
            customBallSolver_.PullAnalyticPostStep(scene_);
        }

        simTimeS_ += subDtS;

        if (onSubstepComplete)
        {
            onSubstepComplete(subDtS);
        }
    }

    void SimulationWorld::UpdateManagedPieceTrackerLayout()
    {
        if (!pieceManager_) return;
        const size_t n = std::min(pieceManager_->Pieces().size(), managedPieceEntities_.size());
        if (n == trackedPieceLayoutCount_ && pieceTrackedMask_.size() == n)
            return;
        trackedPieceLayoutCount_ = n;
        pieceTrackedMask_.assign(n, 0);
        activePieceIndices_.clear();
        activePieceSeeded_ = false;
        ECS::Core::Entity maxEnt = 0;
        for (size_t i = 0; i < n; ++i)
        {
            if (managedPieceEntities_[i] > maxEnt)
                maxEnt = managedPieceEntities_[i];
        }
        entityToPieceIdx_.assign(static_cast<size_t>(maxEnt) + 1, -1);
        for (size_t i = 0; i < n; ++i)
        {
            entityToPieceIdx_[managedPieceEntities_[i]] = static_cast<int32_t>(i);
        }
    }

    void SimulationWorld::MarkManagedPieceActive(size_t idx)
    {
        if (idx < pieceTrackedMask_.size() && !pieceTrackedMask_[idx])
        {
            pieceTrackedMask_[idx] = 1;
            activePieceIndices_.push_back(idx);
        }
    }

    void SimulationWorld::SyncOneManagedPieceCcd(size_t idx,
        const JPH::BodyLockInterface& lockInterface,
        JPH::BodyInterface& bodyInterface,
        bool aeroUpdated)
    {
        auto& mp = pieceManager_->Pieces()[idx];
        const ECS::Core::Entity e = managedPieceEntities_[idx];
        auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(e);
        if (!rb || rb->bodyID.IsInvalid())
        {
            return;
        }
        if (aeroUpdated)
        {
            if (const auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(e))
            {
                const glm::vec3 v = gp->linearVelocity;
                const double speedSq = static_cast<double>(v.x) * v.x +
                                       static_cast<double>(v.y) * v.y +
                                       static_cast<double>(v.z) * v.z;
                mp.speedMps = (speedSq > 0.0) ? std::sqrt(speedSq) : 0.0;
                rb->useCCD = pieceManager_->NeedsCcd(mp);
                if (rb->appliedUseCCD != rb->useCCD)
                {
                    bodyInterface.SetMotionQuality(rb->bodyID,
                        rb->useCCD ? JPH::EMotionQuality::LinearCast : JPH::EMotionQuality::Discrete);
                    rb->appliedUseCCD = rb->useCCD;
                }
                return;
            }
        }
        if (const JPH::Body* b = lockInterface.TryGetBody(rb->bodyID))
        {
            if (!b->IsActive())
            {
                mp.speedMps = 0.0;
                rb->useCCD = false;
                if (rb->appliedUseCCD)
                {
                    bodyInterface.SetMotionQuality(rb->bodyID, JPH::EMotionQuality::Discrete);
                    rb->appliedUseCCD = false;
                }
                return;
            }
            const JPH::Vec3 v = b->GetLinearVelocity();
            const double speedSq = static_cast<double>(v.GetX()) * v.GetX() +
                                   static_cast<double>(v.GetY()) * v.GetY() +
                                   static_cast<double>(v.GetZ()) * v.GetZ();
            mp.speedMps = (speedSq > 0.0) ? std::sqrt(speedSq) : 0.0;
        }
        rb->useCCD = pieceManager_->NeedsCcd(mp);
        if (rb->appliedUseCCD != rb->useCCD)
        {
            bodyInterface.SetMotionQuality(rb->bodyID,
                rb->useCCD ? JPH::EMotionQuality::LinearCast : JPH::EMotionQuality::Discrete);
            rb->appliedUseCCD = rb->useCCD;
        }
    }

    void SimulationWorld::SyncManagedPieceStates(double dtS)
    {
        if (!pieceManager_ || !matchController_)
        {
            return;
        }

        // ScoringEngine::PieceEntersZone only triggers when p.active && p.pos != p.prevPos;
        // skipping stationary sleeping pieces avoids copying/scanning 400+ Field::PieceStates per tick.
        evalPiecesScratch_.clear();
        evalIndicesScratch_.clear();
        UpdateManagedPieceTrackerLayout();

        auto syncSinglePiece = [&](size_t idx) -> bool
        {
            auto& mp = pieceManager_->Pieces()[idx];
            mp.state.prevPos = mp.state.pos;
            const Physics::Components::RigidBodyComponent* rb = nullptr;
            if (idx < managedPieceEntities_.size())
            {
                const ECS::Core::Entity e = managedPieceEntities_[idx];
                rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(e);
                if (!rb || !rb->syncedSleepingPose)
                {
                    if (auto* t = scene_.GetComponent<ECS::Components::TransformComponent>(e))
                    {
                        mp.state.pos = EngineToWorldNwu(t->position);
                    }
                    if (auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(e))
                    {
                        mp.launched = (gp->state == Interaction::Components::GamePieceState::Launched);
                        mp.intaking = (gp->state == Interaction::Components::GamePieceState::Intaking);
                        mp.stored = (gp->state == Interaction::Components::GamePieceState::Stored);
                    }
                }
                else if (mp.launched || mp.intaking || mp.stored)
                {
                    if (auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(e))
                    {
                        mp.launched = (gp->state == Interaction::Components::GamePieceState::Launched);
                        mp.intaking = (gp->state == Interaction::Components::GamePieceState::Intaking);
                        mp.stored = (gp->state == Interaction::Components::GamePieceState::Stored);
                    }
                }
            }
            const bool moved = (mp.state.pos != mp.state.prevPos);
            if (mp.state.active && moved)
            {
                evalPiecesScratch_.push_back(mp.state);
                evalIndicesScratch_.push_back(idx);
            }
            return !rb || !rb->syncedSleepingPose || moved ||
                   mp.launched || mp.intaking || mp.stored ||
                   mp.speedMps > 0.0 || rb->useCCD || rb->appliedUseCCD;
        };

        const bool canUseTrackedFastPath =
            ballPhysicsMode_ == Physics::BallPhysicsMode::JoltLevel1 &&
            joltContext_.IsInitialized() &&
            pieceManager_->Pieces().size() > 32 &&
            pieceManager_->Pieces().size() == managedPieceEntities_.size() &&
            joltContext_.GetPhysicsSystem().GetNumActiveBodies(JPH::EBodyType::RigidBody) <= 64;

        if (canUseTrackedFastPath && activePieceSeeded_)
        {
            JPH::PhysicsSystem& joltPs = joltContext_.GetPhysicsSystem();
            const auto& lockInterface = joltPs.GetBodyLockInterfaceNoLock();
            const uint32_t numActive = joltPs.GetNumActiveBodies(JPH::EBodyType::RigidBody);
            const JPH::BodyID* activeIds = joltPs.GetActiveBodiesUnsafe(JPH::EBodyType::RigidBody);
            for (uint32_t i = 0; i < numActive; ++i)
            {
                const JPH::Body* body = lockInterface.TryGetBody(activeIds[i]);
                if (!body) continue;
                const uint64_t ud = body->GetUserData();
                if (ud == 0) continue;
                const ECS::Core::Entity e = static_cast<ECS::Core::Entity>(ud - 1ULL);
                if (e < entityToPieceIdx_.size() && entityToPieceIdx_[e] >= 0)
                {
                    MarkManagedPieceActive(static_cast<size_t>(entityToPieceIdx_[e]));
                }
            }
            for (const JPH::BodyID& deactId : joltContext_.LastDeactivatedBodies())
            {
                const JPH::Body* body = lockInterface.TryGetBody(deactId);
                if (!body) continue;
                const uint64_t ud = body->GetUserData();
                if (ud == 0) continue;
                const ECS::Core::Entity e = static_cast<ECS::Core::Entity>(ud - 1ULL);
                if (e < entityToPieceIdx_.size() && entityToPieceIdx_[e] >= 0)
                {
                    MarkManagedPieceActive(static_cast<size_t>(entityToPieceIdx_[e]));
                }
            }
            for (size_t k = 0; k < activePieceIndices_.size();)
            {
                const size_t idx = activePieceIndices_[k];
                if (!syncSinglePiece(idx))
                {
                    pieceTrackedMask_[idx] = 0;
                    activePieceIndices_[k] = activePieceIndices_.back();
                    activePieceIndices_.pop_back();
                }
                else
                {
                    ++k;
                }
            }
        }
        else
        {
            activePieceIndices_.clear();
            std::fill(pieceTrackedMask_.begin(), pieceTrackedMask_.end(), 0);
            for (size_t idx = 0; idx < pieceManager_->Pieces().size(); ++idx)
            {
                if (syncSinglePiece(idx) && idx < pieceTrackedMask_.size())
                {
                    pieceTrackedMask_[idx] = 1;
                    activePieceIndices_.push_back(idx);
                }
            }
            activePieceSeeded_ = (ballPhysicsMode_ == Physics::BallPhysicsMode::JoltLevel1 &&
                                  pieceManager_->Pieces().size() == managedPieceEntities_.size());
        }

        robotStatesScratch_.clear();
        if (matchController_->Scoring().HasRobotZones())
        {
            for (uint32_t i = 0; i < kMaxRobots; ++i)
            {
                const RobotSlot& slot = slots_[i];
                if (!slot.active)
                {
                    continue;
                }
                const std::string alliance = AllianceName(slot.config.allianceStation);
                if (alliance.empty())
                {
                    continue;
                }
                const ECS::Core::Entity chassisEnt =
                    (slot.robot.chassisEntity != ECS::Core::invalidEntity)
                    ? slot.robot.chassisEntity
                    : slot.robot.rootLinkEntity;
                if (auto* t = scene_.GetComponent<ECS::Components::TransformComponent>(chassisEnt))
                {
                    Field::RobotState rs;
                    rs.alliance = alliance;
                    rs.center = EngineToWorldNwu(t->position);
                    rs.lowestZ = rs.center.z;
                    robotStatesScratch_.push_back(std::move(rs));
                }
            }
        }

        // Feed MatchController using slot 0 DS state (or first connected DS)
        Field::DsState dsState{};
        for (uint32_t i = 0; i < kMaxRobots; ++i)
        {
            const RobotSlot& slot = slots_[i];
            if (!slot.active) continue;
            if (slot.lastTransportState.Connected() || slot.useDirectInputs)
            {
                dsState.enabled = slot.inputs.robotEnabled;
                dsState.autonomous = slot.inputs.isAutonomous;
                dsState.test = slot.inputs.testMode;
                dsState.eStopped = slot.inputs.eStopped;
                dsState.matchTimeValid = slot.inputs.matchTimeValid;
                dsState.matchTime = slot.inputs.matchTime;
                break;
            }
        }

        matchController_->Update(dtS, dsState);

        const double matchTimeS = matchController_->ScoringMatchTimeS();
        if (matchController_->Scoring().UpdateNoAlloc(
                simTimeS_, matchTimeS, dsState.autonomous, evalPiecesScratch_, robotStatesScratch_))
        {
            for (size_t eIdx = 0; eIdx < evalIndicesScratch_.size(); ++eIdx)
            {
                const size_t idx = evalIndicesScratch_[eIdx];
                auto& mp = pieceManager_->Pieces()[idx];
                const glm::dvec3 delta = evalPiecesScratch_[eIdx].pos - mp.state.pos;
                const bool posTeleported = (delta.x * delta.x + delta.y * delta.y + delta.z * delta.z) > 1e-8;
                mp.state = evalPiecesScratch_[eIdx];
                if (posTeleported && idx < managedPieceEntities_.size())
                {
                    const glm::vec3 newPosEngine = WorldNwuToEngine(mp.state.pos);
                    ECS::Core::Entity e = managedPieceEntities_[idx];
                    if (auto* t = scene_.GetComponent<ECS::Components::TransformComponent>(e))
                    {
                        t->position = newPosEngine;
                    }
                    if (auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(e))
                    {
                        if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
                        {
                            customBallSolver_.TeleportBall(e, newPosEngine, glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
                            rb->syncedSleepingPose = false;
                        }
                        else if (!rb->bodyID.IsInvalid() && joltContext_.IsInitialized())
                        {
                            auto& bi = joltContext_.GetPhysicsSystem().GetBodyInterfaceNoLock();
                            const JPH::RVec3 jpos(newPosEngine.x, newPosEngine.y, newPosEngine.z);
                            bi.SetPosition(rb->bodyID, jpos, JPH::EActivation::Activate);
                            rb->syncedSleepingPose = false;
                        }
                    }
                    MarkManagedPieceActive(idx);
                }
            }
        }
    }

    void SimulationWorld::Step(double outerDtS)
    {
        if (!initialized_ || outerDtS <= 0.0)
        {
            return;
        }

        const bool prof = Telemetry::SliceProfiler::IsEnabled();
        auto& profStats = Telemetry::SliceProfiler::Mutable();
        if (prof)
        {
            ++profStats.worldStepCalls;
        }
        Telemetry::SliceProfiler::ScopedNs worldScope(prof, profStats.worldStepTotalNs);

        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.transportPollNs);
            for (uint32_t i = 0; i < kMaxRobots; ++i)
            {
                if (slots_[i].active)
                {
                    UpdateSlotTransportsPoll(slots_[i]);
                }
            }
        }

        const int substeps = std::max(1, static_cast<int>(std::lround(outerDtS * Session::kPlantStepHz)));
        const double subDt = outerDtS / static_cast<double>(substeps);

        std::array<uint32_t, kMaxRobots> activeSlotIndices{};
        size_t activeCount = 0;
        for (uint32_t i = 0; i < kMaxRobots; ++i)
        {
            if (slots_[i].active) activeSlotIndices[activeCount++] = i;
        }

        if (activeCount >= 2 && substeps > 1 && !onSubstepComplete)
        {
            for (size_t k = 0; k < activeCount; ++k)
            {
                const uint32_t idx = activeSlotIndices[k];
                effectiveInputsScratch_[idx] = Session::ApplyEnableGate(slots_[idx].inputs);
            }

            if (!slotWorkerPool_)
            {
                slotWorkerPool_ = std::make_unique<SlotWorkerPool>();
            }
            std::array<Telemetry::SliceProfileStats, kMaxRobots> workerProf{};
            const int plantOnlySubsteps = substeps - 1;
            // Dispatch 1: all plant-only 1 kHz substeps (0..N-2) PLUS isolated pre-physics
            // stages (ClosedLoop, ApplyInputs, Elev/Mech/Diff, JointKinematics#1, NetTransforms#1)
            // of the final 200 Hz substep in a single barrier wakeup.
            slotWorkerPool_->ParallelFor(activeCount, [&](size_t taskIdx)
            {
                Telemetry::SliceProfiler::WorkerStatsScope profGuard(prof, workerProf[taskIdx]);
                const uint32_t slotIdx = activeSlotIndices[taskIdx];
                RobotSlot& slot = slots_[slotIdx];
                const Control::SimInputs& baseEff = effectiveInputsScratch_[slotIdx];
                auto& localStats = Telemetry::SliceProfiler::Mutable();

                for (int s = 0; s < plantOnlySubsteps; ++s)
                {
                    Control::SimInputs eff = baseEff;
                    if (slot.robot.dispatcher)
                    {
                        Telemetry::SliceProfiler::ScopedNs scope(prof, localStats.closedLoopNs);
                        slot.robot.dispatcher->StepClosedLoopControllers(eff, slot.outputs, subDt);
                    }
                    {
                        Telemetry::SliceProfiler::ScopedNs scope(prof, localStats.applyInputsNs);
                        Robot::RobotAssembler::ApplyInputs(slot.robot, eff, scene_);
                    }
                    {
                        Telemetry::SliceProfiler::ScopedNs scope(prof, localStats.prePhysicsNs);
                        Robot::RobotAssembler::StepPrePhysicsPipeline(slot.robot, subDt, 0.0);
                    }
                    {
                        Telemetry::SliceProfiler::ScopedNs scope(prof, localStats.postPhysicsNs);
                        Robot::RobotAssembler::StepPostPhysicsPipeline(slot.robot, subDt, false);
                    }
                    {
                        Telemetry::SliceProfiler::ScopedNs scope(prof, localStats.assembleOutputsNs);
                        Robot::RobotAssembler::AssembleOutputs(slot.robot, slot.outputs);
                    }
                }

                // Substep N-1 isolated pre-physics prefix (Stage 1..3c)
                {
                    Control::SimInputs eff = baseEff;
                    if (slot.robot.dispatcher)
                    {
                        Telemetry::SliceProfiler::ScopedNs scope(prof, localStats.closedLoopNs);
                        slot.robot.dispatcher->StepClosedLoopControllers(eff, slot.outputs, subDt);
                    }
                    {
                        Telemetry::SliceProfiler::ScopedNs scope(prof, localStats.applyInputsNs);
                        Robot::RobotAssembler::ApplyInputs(slot.robot, eff, scene_);
                    }
                    {
                        Telemetry::SliceProfiler::ScopedNs scope(prof, localStats.prePhysicsNs);
                        Robot::RobotAssembler::StepPrePhysicsIsolatedPlant(slot.robot, subDt, true);
                    }
                }
            });

            if (prof)
            {
                profStats.substepCount += static_cast<uint64_t>(substeps);
                profStats.physicsStepCalls += 1;
                for (size_t k = 0; k < activeCount; ++k)
                {
                    Telemetry::SliceProfiler::MergeThreadStats(workerProf[k]);
                }
            }
            simTimeS_ += static_cast<double>(plantOnlySubsteps) * subDt;

            // Final 200 Hz substep: shared-scene RollerContact, attached subshapes, Jolt writes,
            // FlightAero, and Jolt::Step, followed by parallel isolated post-physics & outputs.
            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.rollerBeginTickNs);
                Interaction::Systems::RollerContactSystem::BeginTick(scene_);
            }
            for (size_t k = 0; k < activeCount; ++k)
            {
                RobotSlot& slot = slots_[activeSlotIndices[k]];
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.prePhysicsNs);
                Robot::RobotAssembler::StepPrePhysicsRollersAndDynamics(slot.robot, subDt, outerDtS);
            }

            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.flightAeroCcdNs);
                StepFlightAeroAndCcd(outerDtS);
            }

            if (physicsSystem_)
            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.physicsFixedUpdateNs);
                physicsSystem_->FixedUpdate(outerDtS);
                if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
                {
                    BuildCustomRobotDescs(customRobotDescs_);
                    customBallSolver_.Step(outerDtS, scene_, joltContext_, customRobotDescs_);
                }
            }

            for (size_t k = 0; k < activeCount; ++k)
            {
                Robot::RobotAssembler::FinalizeAnalyticRollers(slots_[activeSlotIndices[k]].robot);
            }

            std::array<Telemetry::SliceProfileStats, kMaxRobots> workerProfPost{};
            // Dispatch 2: isolated post-physics (JointKinematics#2, NetTransforms#2, SensorSystem raycasts) & outputs.
            slotWorkerPool_->ParallelFor(activeCount, [&](size_t taskIdx)
            {
                Telemetry::SliceProfiler::WorkerStatsScope profGuard(prof, workerProfPost[taskIdx]);
                RobotSlot& slot = slots_[activeSlotIndices[taskIdx]];
                auto& localStats = Telemetry::SliceProfiler::Mutable();
                {
                    Telemetry::SliceProfiler::ScopedNs scope(prof, localStats.postPhysicsNs);
                    Robot::RobotAssembler::StepPostPhysicsIsolated(slot.robot, subDt, true);
                }
                {
                    Telemetry::SliceProfiler::ScopedNs scope(prof, localStats.assembleOutputsNs);
                    Robot::RobotAssembler::AssembleOutputs(slot.robot, slot.outputs);
                }
            });
            if (prof)
            {
                for (size_t k = 0; k < activeCount; ++k)
                {
                    Telemetry::SliceProfiler::MergeThreadStats(workerProfPost[k]);
                }
            }

            if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
            {
                customBallSolver_.PullAnalyticPostStep(scene_);
            }
            simTimeS_ += subDt;
        }
        else
        {
            for (int s = 0; s < substeps; ++s)
            {
                // Physics (Jolt/balls) steps once per outer step
                // at 200 Hz; plant substeps run at 1 kHz.
                StepSubstep(subDt, false,
                            s == substeps - 1 ? outerDtS : 0.0);
            }
        }

        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.syncManagedPiecesNs);
            SyncManagedPieceStates(outerDtS);
        }

        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.transportSendNs);
            for (uint32_t i = 0; i < kMaxRobots; ++i)
            {
                RobotSlot& slot = slots_[i];
                if (!slot.active || slot.useDirectInputs)
                {
                    continue;
                }
                const bool localShmLive = slot.sharedBridge && slot.sharedBridge->IsClientConnected();
                if (!localShmLive && slot.netHalBridge && slot.netHalBridge->IsClientConnected())
                {
                    slot.netHalBridge->SendOutputs(slot.outputs);
                }
                else if (slot.sharedBridge)
                {
                    Session::SendTransportOutputs(
                        slot.lastTransportState, *slot.sharedBridge, slot.wsServer.get(), slot.outputs);
                }
            }
        }
    }

    RobotSlot* SimulationWorld::GetSlot(uint32_t slotIndex)
    {
        return (slotIndex < kMaxRobots) ? &slots_[slotIndex] : nullptr;
    }

    const RobotSlot* SimulationWorld::GetSlot(uint32_t slotIndex) const
    {
        return (slotIndex < kMaxRobots) ? &slots_[slotIndex] : nullptr;
    }

    std::vector<uint32_t> SimulationWorld::ActiveSlotIndices() const
    {
        std::vector<uint32_t> out;
        for (uint32_t i = 0; i < kMaxRobots; ++i)
        {
            if (slots_[i].active)
            {
                out.push_back(i);
            }
        }
        return out;
    }

    void SimulationWorld::SetBallPhysicsMode(Physics::BallPhysicsMode mode)
    {
        ballModeOverridden_ = true;
        ApplyBallPhysicsMode(mode);
    }

    void SimulationWorld::ApplyBallPhysicsMode(Physics::BallPhysicsMode mode)
    {
        if (ballPhysicsMode_ == mode)
        {
            return;
        }
        if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
        {
            customBallSolver_.RestoreToJolt(scene_, joltContext_);
        }
        ballPhysicsMode_ = mode;
        if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
        {
            if (hasFieldManifest_ && !customFieldBuilt_)
            {
                customBallSolver_.BuildFieldColliders(fieldManifest_);
                customFieldBuilt_ = true;
            }
            customBallSolver_.ActivateForScene(scene_, joltContext_);
            std::array<Physics::CustomRobotSlotDesc, kMaxRobots> descs{};
            BuildCustomRobotDescs(descs);
            for (uint32_t i = 0; i < kMaxRobots; ++i)
            {
                if (slots_[i].active)
                {
                    customBallSolver_.RebuildRobotCache(descs[i], joltContext_, scene_);
                }
            }
        }
        Interaction::Systems::RollerContactSystem::NotifyPieceLayoutChanged(scene_);
        ApplyCustomSolverHooks();
    }

    void SimulationWorld::BuildCustomRobotDescs(std::array<Physics::CustomRobotSlotDesc, kMaxRobots>& outDescs) const
    {
        for (uint32_t i = 0; i < kMaxRobots; ++i)
        {
            const RobotSlot& slot = slots_[i];
            auto& d = outDescs[i];
            d.slotIndex = i;
            d.active = slot.active;
            d.setupCollisionMode = setupCollisionMode_;
            d.chassisEntity = ECS::Core::invalidEntity;
            d.chassisBodyID = JPH::BodyID();
            d.attachedParts.clear();
            if (!slot.active) continue;

            d.chassisEntity = (slot.robot.chassisEntity != ECS::Core::invalidEntity)
                ? slot.robot.chassisEntity
                : slot.robot.rootLinkEntity;
            if (const auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(d.chassisEntity))
            {
                d.chassisBodyID = rb->bodyID;
            }
            d.attachedParts.reserve(slot.robot.attachedChassisSubShapes.size());
            for (const auto& att : slot.robot.attachedChassisSubShapes)
            {
                Physics::CustomBallAttachDesc ad;
                ad.entity = att.entity;
                ad.subShapeIndex = att.subShapeIndex;
                ad.isNetSegment = false;
                for (const auto& net : slot.robot.nets)
                {
                    for (const auto& seg : net.segments)
                    {
                        if (seg.entity == att.entity)
                        {
                            ad.isNetSegment = true;
                            break;
                        }
                    }
                    if (ad.isNetSegment) break;
                }
                d.attachedParts.push_back(ad);
            }
        }
    }

    void SimulationWorld::ApplyCustomSolverHooks()
    {
        const Physics::CustomBallSolver* hook =
            (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3) ? &customBallSolver_ : nullptr;
        for (uint32_t i = 0; i < kMaxRobots; ++i)
        {
            if (slots_[i].active && slots_[i].robot.sensorSystem)
            {
                slots_[i].robot.sensorSystem->SetCustomBallSolver(hook);
            }
        }
    }

    Physics::BallSolverStats SimulationWorld::GetBallSolverStats() const
    {
        Physics::BallSolverStats stats{};
        const JPH::BodyLockInterface* lockIface = joltContext_.IsInitialized()
            ? &joltContext_.GetPhysicsSystem().GetBodyLockInterfaceNoLock()
            : nullptr;

        const_cast<ECS::Core::Scene&>(scene_).Each<Interaction::Components::GamePieceComponent>(
            [&](ECS::Core::Entity e, const Interaction::Components::GamePieceComponent& gp)
        {
            ++stats.totalBalls;
            if (gp.customSolverManaged)
            {
                ++stats.customSolverBalls;
                return;
            }
            const auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(e);
            if (lockIface && rb && !rb->bodyID.IsInvalid())
            {
                if (const JPH::Body* b = lockIface->TryGetBody(rb->bodyID))
                {
                    if (b->IsInBroadPhase() && b->IsActive())
                    {
                        ++stats.joltActiveBalls;
                        return;
                    }
                }
            }
            ++stats.joltSleepingBalls;
        });
        return stats;
    }

}
