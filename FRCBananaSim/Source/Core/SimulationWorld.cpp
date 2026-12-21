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
#include <cmath>
#include <cstring>

namespace FRCBananaSim::Core
{
    namespace
    {
        ECS::Core::Entity SpawnPieceEntity(
            ECS::Core::Scene& scene,
            Physics::Systems::PhysicsSystem* physicsSystem,
            const glm::vec3& posEngine,
            const glm::vec3& velEngine,
            const Session::BallParams& params)
        {
            Robot::AssembledRobot dummy;
            dummy.physicsSystem = physicsSystem
                ? std::shared_ptr<Physics::Systems::PhysicsSystem>(physicsSystem, [](Physics::Systems::PhysicsSystem*) {})
                : nullptr;
            ECS::Core::Entity e = Session::SpawnGamePieceBall(scene, dummy, posEngine, velEngine, params);
            if (physicsSystem)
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

    bool SimulationWorld::Initialize(bool createDefaultGround, bool deterministicPhysics)
    {
        if (initialized_)
        {
            return true;
        }

        if (!joltContext_.Initialize(deterministicPhysics))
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
                glm::vec3(0.18f, 0.45f, 0.22f));
            physicsSystem_->RegisterExternalEntities({ groundEntity_ });
            physicsSystem_->CreateBodiesNow();
        }

        simTimeS_ = 0.0;
        hybridWarmupDone_ = false;
        hybridBallListDirty_ = true;
        hybridDemotedCount_ = 0;
        hybridDemoteTickDiv_ = 0;
        customFieldBuilt_ = false;
        customBallSolver_.Reset();
        initialized_ = true;
        return true;
    }

    void SimulationWorld::Shutdown()
    {
        if (!initialized_)
        {
            return;
        }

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
        hybridWarmupDone_ = false;
        hybridBallListDirty_ = true;
        hybridDemotedCount_ = 0;
        hybridDemoteTickDiv_ = 0;
        customFieldBuilt_ = false;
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
                SpawnManagedPieceEntity(piece, glm::dvec3(0.0)));
        }
    }

    ECS::Core::Entity SimulationWorld::SpawnManagedPieceEntity(
        const Field::ManagedPiece& piece, const glm::dvec3& velNwu)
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
                scene_, physicsSystem_.get(), posEngine, velEngine, params);
            if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3 && e != ECS::Core::invalidEntity)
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
                if (rb->hybridDemoted)
                {
                    if (!bi.IsAdded(rb->bodyID))
                    {
                        bi.SetPositionAndRotation(rb->bodyID, joltPos, JPH::Quat::sIdentity(), JPH::EActivation::DontActivate);
                        bi.SetLinearAndAngularVelocity(rb->bodyID, JPH::Vec3::sZero(), JPH::Vec3::sZero());
                        bi.SetMotionQuality(rb->bodyID, JPH::EMotionQuality::Discrete);
                        bi.AddBody(rb->bodyID, JPH::EActivation::Activate);
                    }
                    rb->hybridDemoted = false;
                    if (auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(entity))
                    {
                        gp->hybridDemoted = false;
                    }
                    if (hybridDemotedCount_ > 0) --hybridDemotedCount_;
                    hybridBallListDirty_ = true;
                }
                else if (bi.IsAdded(rb->bodyID))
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
        hybridBallListDirty_ = true;
        return static_cast<int>(events.size());
    }

    void SimulationWorld::ResetFieldPieces()
    {
        hybridWarmupDone_ = false;
        hybridBallListDirty_ = true;
        hybridDemoteTickDiv_ = 0;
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

    ECS::Core::Entity SimulationWorld::SpawnFreeGamePiece(
        const glm::vec3& posEngine,
        const glm::vec3& velEngine,
        const Session::BallParams& params)
    {
        if (!initialized_)
        {
            return ECS::Core::invalidEntity;
        }
        ECS::Core::Entity e = SpawnPieceEntity(scene_, physicsSystem_.get(), posEngine, velEngine, params);
        if (e != ECS::Core::invalidEntity)
        {
            freePieceEntities_.push_back(e);
            hybridBallListDirty_ = true;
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
        hybridWarmupDone_ = false;
        hybridBallListDirty_ = true;
        hybridDemotedCount_ = 0;
        hybridDemoteTickDiv_ = 0;
        hybridBalls_.clear();
        hybridHotIndices_.clear();
        hybridColdIndices_.clear();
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
        const uint16_t wsPort = (slot.config.wsPort != 0)
            ? slot.config.wsPort
            : DefaultWsPortForSlot(slot.slotIndex);

        Bridge::BridgeConfig wsCfg;
        wsCfg.port = wsPort;
        slot.wsServer = std::make_unique<Bridge::HALSimWebSocketServer>(wsCfg);
        slot.sharedBridge = std::make_unique<Bridge::SharedMemoryBridge>(shmName);

        if (slot.robot.dispatcher)
        {
            slot.wsServer->SetDispatcher(slot.robot.dispatcher);
            slot.sharedBridge->SetDispatcher(slot.robot.dispatcher);
        }

        slot.wsServer->Start();
        slot.sharedBridge->Start();
    }

    void SimulationWorld::StopSlotTransports(RobotSlot& slot)
    {
        if (slot.sharedBridge)
        {
            slot.sharedBridge->Stop();
            slot.sharedBridge.reset();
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
        if (slot.sharedBridge && slot.wsServer)
        {
            slot.lastTransportState = Session::PollTransports(
                slot.transportSession, *slot.sharedBridge, *slot.wsServer, slot.inputs);
        }
        else
        {
            Control::ClearMotorDemands(slot.inputs);
            slot.inputs.robotEnabled = false;
            slot.lastTransportState = Session::TransportState{};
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

        std::array<Control::SimInputs, kMaxRobots> effectiveInputs{};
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
            effectiveInputs[i] = Session::ApplyEnableGate(slot.inputs);
        }

        // 1. Reset shared game-piece roller contact telemetry & promote Level 2 balls entering ROI
        if (physicsDtS > 0.0)
        {
            if (ballPhysicsMode_ == Physics::BallPhysicsMode::HybridLevel2 && hybridWarmupDone_)
            {
                UpdateHybridBallPromotion(physicsDtS);
            }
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
                slot.robot.dispatcher->StepClosedLoopControllers(effectiveInputs[i], slot.outputs, subDtS);
            }
            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.applyInputsNs);
                Robot::RobotAssembler::ApplyInputs(slot.robot, effectiveInputs[i], scene_);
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
                        if (rb) rb->useCCD = false;
                        if (gp)
                        {
                            const glm::vec3 v = gp->linearVelocity;
                            mp.speedMps = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
                        }
                    }
                }
            }
            else
            {
                if (flightAeroSystem_)
                {
                    flightAeroSystem_->FixedUpdate(physicsDtS);
                }

                // 4. Sync speed-gated LinearCast CCD flag before PhysicsSystem::FixedUpdate
                if (pieceManager_ && joltContext_.IsInitialized())
                {
                    const auto& lockInterface = joltContext_.GetPhysicsSystem().GetBodyLockInterfaceNoLock();
                    for (size_t idx = 0; idx < pieceManager_->Pieces().size() && idx < managedPieceEntities_.size(); ++idx)
                    {
                        auto& mp = pieceManager_->Pieces()[idx];
                        ECS::Core::Entity e = managedPieceEntities_[idx];
                        auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(e);
                        if (!rb || rb->bodyID.IsInvalid() || rb->hybridDemoted)
                        {
                            if (rb && rb->hybridDemoted)
                            {
                                mp.speedMps = 0.0;
                                rb->useCCD = false;
                            }
                            continue;
                        }
                        if (const JPH::Body* b = lockInterface.TryGetBody(rb->bodyID))
                        {
                            if (!b->IsActive())
                            {
                                mp.speedMps = 0.0;
                                rb->useCCD = false;
                                continue;
                            }
                            const JPH::Vec3 v = b->GetLinearVelocity();
                            mp.speedMps = std::sqrt(v.GetX() * v.GetX() + v.GetY() * v.GetY() + v.GetZ() * v.GetZ());
                        }
                        rb->useCCD = pieceManager_->NeedsCcd(mp);
                    }
                }
            }
        }

        // 5. Single shared Jolt physics step across all robots, field colliders, and (Level 1/2) pieces
        if (physicsSystem_ && physicsDtS > 0.0)
        {
            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.physicsFixedUpdateNs);
                physicsSystem_->FixedUpdate(physicsDtS);
                if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
                {
                    std::array<Physics::CustomRobotSlotDesc, kMaxRobots> descs{};
                    BuildCustomRobotDescs(descs);
                    customBallSolver_.Step(physicsDtS, scene_, joltContext_, descs);
                }
            }
            if (ballPhysicsMode_ == Physics::BallPhysicsMode::HybridLevel2)
            {
                if (!hybridWarmupDone_ || ((hybridDemoteTickDiv_++ & 3u) == 0u))
                {
                    UpdateHybridBallDemotion(physicsDtS);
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

    void SimulationWorld::SyncManagedPieceStates(double dtS)
    {
        if (!pieceManager_ || !matchController_)
        {
            return;
        }

        // ScoringEngine::PieceEntersZone only triggers when p.active && p.pos != p.prevPos;
        // skipping stationary sleeping pieces avoids copying/scanning 400+ Field::PieceStates per tick.
        std::vector<Field::PieceState> evalPieces;
        std::vector<size_t> evalIndices;

        for (size_t idx = 0; idx < pieceManager_->Pieces().size(); ++idx)
        {
            auto& mp = pieceManager_->Pieces()[idx];
            mp.state.prevPos = mp.state.pos;
            if (idx < managedPieceEntities_.size())
            {
                ECS::Core::Entity e = managedPieceEntities_[idx];
                if (auto* t = scene_.GetComponent<ECS::Components::TransformComponent>(e))
                {
                    const auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(e);
                    if (!rb || !rb->syncedSleepingPose)
                    {
                        mp.state.pos = EngineToWorldNwu(t->position);
                    }
                }
                if (auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(e))
                {
                    mp.launched = (gp->state == Interaction::Components::GamePieceState::Launched);
                    mp.intaking = (gp->state == Interaction::Components::GamePieceState::Intaking);
                    mp.stored = (gp->state == Interaction::Components::GamePieceState::Stored);
                }
            }
            if (mp.state.active && mp.state.pos != mp.state.prevPos)
            {
                evalPieces.push_back(mp.state);
                evalIndices.push_back(idx);
            }
        }

        std::vector<Field::RobotState> robotStates;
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
                robotStates.push_back(std::move(rs));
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

        const double matchTimeS = matchController_->MatchElapsedS();
        matchController_->Scoring().Update(
            simTimeS_, matchTimeS, dsState.autonomous, evalPieces, robotStates);

        for (size_t eIdx = 0; eIdx < evalIndices.size(); ++eIdx)
        {
            const size_t idx = evalIndices[eIdx];
            auto& mp = pieceManager_->Pieces()[idx];
            const bool posTeleported = glm::distance(evalPieces[eIdx].pos, mp.state.pos) > 1e-4;
            mp.state = evalPieces[eIdx];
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
                        auto& bi = joltContext_.GetBodyInterface();
                        const JPH::RVec3 jpos(newPosEngine.x, newPosEngine.y, newPosEngine.z);
                        if (rb->hybridDemoted)
                        {
                            bi.SetPosition(rb->bodyID, jpos, JPH::EActivation::DontActivate);
                            if (!bi.IsAdded(rb->bodyID))
                            {
                                bi.AddBody(rb->bodyID, JPH::EActivation::Activate);
                            }
                            rb->hybridDemoted = false;
                            if (auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(e))
                            {
                                gp->hybridDemoted = false;
                            }
                            if (hybridDemotedCount_ > 0) --hybridDemotedCount_;
                            hybridBallListDirty_ = true;
                        }
                        else
                        {
                            bi.SetPosition(rb->bodyID, jpos, JPH::EActivation::Activate);
                        }
                        rb->syncedSleepingPose = false;
                    }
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

        for (int s = 0; s < substeps; ++s)
        {
            // Physics (Jolt/balls) steps once per outer step
            // at 200 Hz; plant substeps run at 1 kHz.
            StepSubstep(subDt, false,
                        s == substeps - 1 ? outerDtS : 0.0);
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
                if (slot.sharedBridge && slot.wsServer)
                {
                    Session::SendTransportOutputs(
                        slot.lastTransportState, *slot.sharedBridge, *slot.wsServer, slot.outputs);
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
        if (ballPhysicsMode_ == mode)
        {
            return;
        }
        if (ballPhysicsMode_ == Physics::BallPhysicsMode::HybridLevel2)
        {
            RestoreAllHybridBalls();
        }
        else if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
        {
            customBallSolver_.RestoreToJolt(scene_, joltContext_);
        }
        ballPhysicsMode_ = mode;
        hybridWarmupDone_ = false;
        hybridBallListDirty_ = true;
        hybridDemoteTickDiv_ = 0;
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
            if ((rb && rb->hybridDemoted) || gp.hybridDemoted)
            {
                ++stats.hybridColdBalls;
                return;
            }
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

    void SimulationWorld::StampHybridGrid(float cx, float cz, float radiusM)
    {
        const int ix0 = std::clamp(
            static_cast<int>(std::floor((cx - radiusM - kHybridGridMinM) * kHybridGridInvCell)),
            0, kHybridGridN - 1);
        const int ix1 = std::clamp(
            static_cast<int>(std::floor((cx + radiusM - kHybridGridMinM) * kHybridGridInvCell)),
            0, kHybridGridN - 1);
        const int iz0 = std::clamp(
            static_cast<int>(std::floor((cz - radiusM - kHybridGridMinM) * kHybridGridInvCell)),
            0, kHybridGridN - 1);
        const int iz1 = std::clamp(
            static_cast<int>(std::floor((cz + radiusM - kHybridGridMinM) * kHybridGridInvCell)),
            0, kHybridGridN - 1);
        const size_t span = static_cast<size_t>(ix1 - ix0 + 1);
        for (int gz = iz0; gz <= iz1; ++gz)
        {
            std::memset(&hybridActiveCells_[static_cast<size_t>(gz) * kHybridGridN + ix0], 1, span);
        }
    }

    uint16_t SimulationWorld::ComputeHybridCell(float x, float z, bool& outInBounds) const
    {
        if (x < kHybridGridMinM || x >= -kHybridGridMinM ||
            z < kHybridGridMinM || z >= -kHybridGridMinM)
        {
            outInBounds = false;
            return 0;
        }
        outInBounds = true;
        const int ix = std::clamp(
            static_cast<int>(std::floor((x - kHybridGridMinM) * kHybridGridInvCell)),
            0, kHybridGridN - 1);
        const int iz = std::clamp(
            static_cast<int>(std::floor((z - kHybridGridMinM) * kHybridGridInvCell)),
            0, kHybridGridN - 1);
        return static_cast<uint16_t>(iz * kHybridGridN + ix);
    }

    void SimulationWorld::RefreshHybridBallEntities()
    {
        hybridBalls_.clear();
        hybridHotIndices_.clear();
        hybridColdIndices_.clear();
        hybridDemotedCount_ = 0;

        const_cast<ECS::Core::Scene&>(scene_).Each<Interaction::Components::GamePieceComponent>(
            [&](ECS::Core::Entity e, const Interaction::Components::GamePieceComponent& gp)
        {
            const auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(e);
            if (!rb || !rb->isCreated || rb->bodyID.IsInvalid())
            {
                return;
            }
            const auto* t = scene_.GetComponent<ECS::Components::TransformComponent>(e);
            HybridBallEntry entry;
            entry.entity = e;
            entry.bodyID = rb->bodyID;
            entry.x = t ? t->position.x : 0.0f;
            entry.z = t ? t->position.z : 0.0f;
            entry.radiusM = static_cast<float>(gp.spec.outerRadiusM);
            entry.cellIdx = ComputeHybridCell(entry.x, entry.z, entry.inBounds);
            entry.demoted = rb->hybridDemoted;

            const uint32_t idx = static_cast<uint32_t>(hybridBalls_.size());
            hybridBalls_.push_back(entry);
            if (entry.demoted)
            {
                hybridColdIndices_.push_back(idx);
                ++hybridDemotedCount_;
            }
            else
            {
                hybridHotIndices_.push_back(idx);
            }
        });
        hybridBallListDirty_ = false;
    }

    void SimulationWorld::CollectRobotHybridGrid(float padRadiusM)
    {
        hybridActiveCells_.fill(0);
        for (uint32_t i = 0; i < kMaxRobots; ++i)
        {
            const RobotSlot& slot = slots_[i];
            if (!slot.active)
            {
                continue;
            }
            const ECS::Core::Entity chassisEnt =
                (slot.robot.chassisEntity != ECS::Core::invalidEntity)
                ? slot.robot.chassisEntity
                : slot.robot.rootLinkEntity;
            const auto* t = scene_.GetComponent<ECS::Components::TransformComponent>(chassisEnt);
            if (!t)
            {
                continue;
            }
            const auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(chassisEnt);
            const glm::vec3 vel = rb ? rb->linearVelocity : glm::vec3(0.0f);
            const float speedXZ = std::sqrt(vel.x * vel.x + vel.z * vel.z);
            const float r = 1.35f + speedXZ * 0.08f + padRadiusM;
            StampHybridGrid(t->position.x + vel.x * 0.04f, t->position.z + vel.z * 0.04f, r);
        }
    }

    void SimulationWorld::UpdateHybridBallPromotion(double physicsDtS)
    {
        if (hybridDemotedCount_ == 0 || !joltContext_.IsInitialized())
        {
            return;
        }
        if (hybridBallListDirty_)
        {
            RefreshHybridBallEntities();
        }
        if (hybridColdIndices_.empty())
        {
            return;
        }

        CollectRobotHybridGrid(0.0f);

        const auto& lockIface = joltContext_.GetPhysicsSystem().GetBodyLockInterfaceNoLock();
        for (uint32_t idx : hybridHotIndices_)
        {
            const HybridBallEntry& entry = hybridBalls_[idx];
            const JPH::Body* b = lockIface.TryGetBody(entry.bodyID);
            if (!b || !b->IsInBroadPhase() || !b->IsActive())
            {
                continue;
            }
            const JPH::RVec3 jp = b->GetPosition();
            const JPH::Vec3 jv = b->GetLinearVelocity();
            const float speedXZ = std::sqrt(jv.GetX() * jv.GetX() + jv.GetZ() * jv.GetZ());
            const float r = std::max(0.35f,
                entry.radiusM * 2.5f + speedXZ * static_cast<float>(physicsDtS) * 4.0f);
            StampHybridGrid(
                static_cast<float>(jp.GetX()) + jv.GetX() * 0.02f,
                static_cast<float>(jp.GetZ()) + jv.GetZ() * 0.02f,
                r);
        }

        auto& bi = joltContext_.GetBodyInterface();
        size_t i = 0;
        while (i < hybridColdIndices_.size())
        {
            const uint32_t idx = hybridColdIndices_[i];
            HybridBallEntry& entry = hybridBalls_[idx];
            if (entry.inBounds && hybridActiveCells_[entry.cellIdx] == 0)
            {
                ++i;
                continue;
            }

            if (!bi.IsAdded(entry.bodyID))
            {
                bi.AddBody(entry.bodyID, JPH::EActivation::DontActivate);
            }
            entry.demoted = false;
            if (scene_.IsEntityValid(entry.entity))
            {
                if (auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(entry.entity))
                {
                    rb->hybridDemoted = false;
                    rb->syncedSleepingPose = false;
                }
                if (auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(entry.entity))
                {
                    gp->hybridDemoted = false;
                }
            }
            hybridHotIndices_.push_back(idx);
            hybridColdIndices_[i] = hybridColdIndices_.back();
            hybridColdIndices_.pop_back();
            if (hybridDemotedCount_ > 0)
            {
                --hybridDemotedCount_;
            }
        }
    }

    void SimulationWorld::UpdateHybridBallDemotion(double physicsDtS)
    {
        if (!joltContext_.IsInitialized())
        {
            return;
        }
        if (hybridBallListDirty_)
        {
            RefreshHybridBallEntities();
        }
        if (hybridHotIndices_.empty())
        {
            hybridWarmupDone_ = true;
            return;
        }

        CollectRobotHybridGrid(0.35f);

        const auto& lockIface = joltContext_.GetPhysicsSystem().GetBodyLockInterfaceNoLock();
        for (uint32_t idx : hybridHotIndices_)
        {
            HybridBallEntry& entry = hybridBalls_[idx];
            const JPH::Body* b = lockIface.TryGetBody(entry.bodyID);
            if (!b || !b->IsInBroadPhase())
            {
                continue;
            }
            const JPH::RVec3 jp = b->GetPosition();
            entry.x = static_cast<float>(jp.GetX());
            entry.z = static_cast<float>(jp.GetZ());
            entry.cellIdx = ComputeHybridCell(entry.x, entry.z, entry.inBounds);

            bool activeBall = b->IsActive();
            if (!activeBall && scene_.IsEntityValid(entry.entity))
            {
                if (const auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(entry.entity))
                {
                    activeBall = (gp->state != Interaction::Components::GamePieceState::Free ||
                                  gp->muzzleCollisionMaskTicks > 0);
                }
            }
            if (activeBall)
            {
                const JPH::Vec3 jv = b->GetLinearVelocity();
                const float speedXZ = std::sqrt(jv.GetX() * jv.GetX() + jv.GetZ() * jv.GetZ());
                const float r = std::max(0.55f,
                    entry.radiusM * 2.5f + speedXZ * static_cast<float>(physicsDtS) * 4.0f + 0.20f);
                StampHybridGrid(
                    entry.x + jv.GetX() * 0.02f,
                    entry.z + jv.GetZ() * 0.02f,
                    r);
            }
        }

        auto& bi = joltContext_.GetBodyInterface();
        size_t i = 0;
        while (i < hybridHotIndices_.size())
        {
            const uint32_t idx = hybridHotIndices_[i];
            HybridBallEntry& entry = hybridBalls_[idx];
            if (!entry.inBounds || hybridActiveCells_[entry.cellIdx] != 0)
            {
                ++i;
                continue;
            }

            const JPH::Body* b = lockIface.TryGetBody(entry.bodyID);
            if (!b || !b->IsInBroadPhase() || b->IsActive())
            {
                ++i;
                continue;
            }

            if (scene_.IsEntityValid(entry.entity))
            {
                auto* gp = scene_.GetComponent<Interaction::Components::GamePieceComponent>(entry.entity);
                if (gp && (gp->state != Interaction::Components::GamePieceState::Free ||
                           gp->muzzleCollisionMaskTicks > 0))
                {
                    ++i;
                    continue;
                }
                auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(entry.entity);
                if (rb && !rb->syncedSleepingPose)
                {
                    const JPH::RVec3 jp = b->GetPosition();
                    const JPH::Quat jr = b->GetRotation();
                    const glm::vec3 worldPos(
                        static_cast<float>(jp.GetX()),
                        static_cast<float>(jp.GetY()),
                        static_cast<float>(jp.GetZ()));
                    const glm::quat worldRot(jr.GetW(), jr.GetX(), jr.GetY(), jr.GetZ());
                    if (auto* t = scene_.GetComponent<ECS::Components::TransformComponent>(entry.entity))
                    {
                        t->position = worldPos;
                        t->rotation = worldRot;
                    }
                    if (auto* wt = scene_.GetComponent<ECS::Components::WorldTransformComponent>(entry.entity))
                    {
                        wt->worldPosition = worldPos;
                        wt->worldRotation = worldRot;
                    }
                }
                if (rb)
                {
                    rb->linearVelocity = glm::vec3(0.0f);
                    rb->angularVelocity = glm::vec3(0.0f);
                    rb->useCCD = false;
                    if (rb->appliedUseCCD)
                    {
                        bi.SetMotionQuality(entry.bodyID, JPH::EMotionQuality::Discrete);
                        rb->appliedUseCCD = false;
                    }
                    rb->hybridDemoted = true;
                    rb->syncedSleepingPose = true;
                }
                if (gp)
                {
                    gp->linearVelocity = glm::vec3(0.0f);
                    gp->angularVelocity = glm::vec3(0.0f);
                    gp->hybridDemoted = true;
                }
            }

            if (bi.IsAdded(entry.bodyID))
            {
                bi.RemoveBody(entry.bodyID);
            }
            entry.demoted = true;
            hybridColdIndices_.push_back(idx);
            hybridHotIndices_[i] = hybridHotIndices_.back();
            hybridHotIndices_.pop_back();
            ++hybridDemotedCount_;
        }

        hybridWarmupDone_ = true;
    }

    void SimulationWorld::RestoreAllHybridBalls()
    {
        if (!joltContext_.IsInitialized())
        {
            hybridDemotedCount_ = 0;
            return;
        }
        auto& bi = joltContext_.GetBodyInterface();
        scene_.Each<Interaction::Components::GamePieceComponent>(
            [&](ECS::Core::Entity e, Interaction::Components::GamePieceComponent& gp)
        {
            auto* rb = scene_.GetComponent<Physics::Components::RigidBodyComponent>(e);
            if (rb && rb->hybridDemoted && rb->isCreated && !rb->bodyID.IsInvalid())
            {
                if (!bi.IsAdded(rb->bodyID))
                {
                    bi.AddBody(rb->bodyID, JPH::EActivation::DontActivate);
                }
                rb->hybridDemoted = false;
                rb->syncedSleepingPose = false;
            }
            gp.hybridDemoted = false;
        });
        hybridDemotedCount_ = 0;
        hybridWarmupDone_ = false;
        hybridBallListDirty_ = true;
        hybridBalls_.clear();
        hybridHotIndices_.clear();
        hybridColdIndices_.clear();
        if (ballPhysicsMode_ == Physics::BallPhysicsMode::CustomSolverLevel3)
        {
            customBallSolver_.ActivateForScene(scene_, joltContext_);
        }
    }
}
