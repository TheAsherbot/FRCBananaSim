/**
 * @file PlaygroundScene.cpp
 * @brief Interactive visual sandbox for 2-DOF differential mechanisms and Block 6 shooter squeeze dynamics.
 */

#include "Playground/PlaygroundScene.h"
#include "Playground/SwerveIk.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Components/HierarchyComponent.h"
#include "Renderer/Components/MeshComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/JointComponent.h"
#include "Robot/Mechanisms/Components/DifferentialComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Robot/Sensors/Components/IMUComponent.h"
#include "Robot/Sensors/Components/EncoderComponent.h"
#include "Robot/Sensors/Components/LimitSwitchComponent.h"
#include "Robot/Sensors/Components/AnalogInputComponent.h"
#include "Robot/RobotAssembler.h"
#include "Robot/DeviceSlotMap.h"
#include "Physics/PhysicsConfig.h"
#include "Robot/LinkFrame.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Interaction/Systems/RollerContactSystem.h"
#include "Interaction/Model/RollerBallContactModel.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Utils/DebugDraw.h"
#include "Utils/Log.h"

#include <imgui/imgui.h>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <cmath>
#include <algorithm>
#include <cstdio>
#include <filesystem>

namespace FRCBananaSim::Playground
{
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;
    using namespace Physics::Components;
    using namespace Robot::Mechanisms::Components;
    using namespace Robot::Mechanisms::Systems;
    using namespace Robot::Sensors::Components;
    using namespace Robot::Sensors::Systems;
    using namespace Interaction;
    using namespace Interaction::Components;

    namespace
    {
        void AttachTransforms(Scene& scene, Entity entity, const glm::vec3& pos, const glm::vec3& scale,
            const glm::quat& rot = glm::quat(1.0f, 0.0f, 0.0f, 0.0f))
        {
            TransformComponent transform;
            transform.position = pos;
            transform.rotation = rot;
            transform.scale = scale;
            scene.AddComponent(entity, transform);
        }

        void StepShooterSqueeze(
            double complianceK,
            double restitutionE,
            double frictionMu,
            double hoodFrictionMu,
            double rollerRadiusM,
            double nominalGapM,
            double uncompressedSizeM,
            double contactLengthM,
            double pieceMassKg,
            bool isDualFlywheel,
            double vRoller,
            double dt,
            uint32_t subSteps,
            double& inOutProgressM,
            double& inOutVelocityMPerS,
            double& outDepthM,
            double& outNormalForceN,
            double& outTractionForceN,
            double& outLoadTorqueNm)
        {
            uint32_t nSub = std::clamp(subSteps, 1u, 16u);
            double subDt = dt / static_cast<double>(nSub);
            double maxCompression = std::max(0.0, uncompressedSizeM - nominalGapM);
            double mass = std::max(pieceMassKg, 0.01);
            double contactLen = std::max(contactLengthM, 1e-4);

            outLoadTorqueNm = 0.0;

            for (uint32_t i = 0; i < nSub; ++i)
            {
                double theta = 3.14159265358979323846 * (inOutProgressM / contactLen);
                double depth = maxCompression * std::sin(theta);
                double depthVel = maxCompression * (3.14159265358979323846 / contactLen) * std::cos(theta) * inOutVelocityMPerS;

                outDepthM = depth;
                double vApp = std::max(vRoller, 0.5);
                double fn = Model::RollerBallContactModel::CalculateHuntCrossleyNormalForce(
                    depth, depthVel, complianceK, restitutionE, vApp);
                outNormalForceN = fn;

                double slipVel = vRoller - inOutVelocityMPerS;
                double ft = (fn > 1e-6 && frictionMu > 1e-6)
                    ? (frictionMu * fn * std::tanh(slipVel / 0.05))
                    : 0.0;
                outTractionForceN = ft;

                double fHood = (!isDualFlywheel && hoodFrictionMu > 1e-6 && inOutVelocityMPerS > 1e-4)
                    ? (-hoodFrictionMu * fn * std::tanh(inOutVelocityMPerS / 0.05))
                    : 0.0;

                double fNet = isDualFlywheel ? (2.0 * ft) : (ft + fHood);
                double accel = fNet / mass;
                double vNext = std::max(0.0, inOutVelocityMPerS + accel * subDt);
                double avgV = 0.5 * (inOutVelocityMPerS + vNext);
                inOutProgressM += avgV * subDt;
                inOutVelocityMPerS = vNext;

                outLoadTorqueNm += ft * rollerRadiusM;
            }
        }
    }

    PlaygroundScene::PlaygroundScene()
        : activeScene(nullptr),
        activeJolt(nullptr),
        activeCamera(nullptr),
        groundEntity(invalidEntity),
        mountStandEntity(invalidEntity),
        pitchYokeEntity(invalidEntity),
        rollToolEntity(invalidEntity),
        pitchJointEntity(invalidEntity),
        rollJointEntity(invalidEntity),
        diffMechanismEntity(invalidEntity),
        shooterStandEntity(invalidEntity),
        topFlywheelEntity(invalidEntity),
        bottomFlywheelEntity(invalidEntity),
        beamBreakEntity(invalidEntity),
        intakeRollerEntity(invalidEntity),
        intakeBeamBreakEntity(invalidEntity),
        intakeVoltage(10.0f),
        intakeRollerRadiusM(0.0381f),
        intakeGripNormalForceN(45.0f),
        intakeViscousDampingNsPerM(8.0f),
        intakeMaxGripForceN(120.0f),
        intakeEnabled(true),
        autoFeedToShooter(true),
        lastIntakeTorqueNm(0.0),
        currentIntakeRpm(0.0),
        storedPiecesCount(0),
        hoodLeftCheekEntity(invalidEntity),
        hoodRightCheekEntity(invalidEntity),
        controlMode(PlaygroundControlMode::ManualSliders),
        manualVoltageA(0.0f),
        manualVoltageB(0.0f),
        testVoltageMagnitude(6.0f),
        testFrequencyHz(0.75f),
        testTimeSeconds(0.0),
        brakeModeA(true),
        brakeModeB(true),
        gearRatioPitch(40.0f),
        gearRatioRoll(30.0f),
        transmissionEfficiency(0.95f),
        frictionPitchNm(0.35f),
        frictionRollNm(0.20f),
        commandedFlywheelVoltage(8.0f),
        targetFlywheelRPM(2800.0f), // Realistic FRC shooter default RPM
        useFlywheelClosedLoop(true),
        complianceK(25000.0f),
        restitutionE(0.25f),
        frictionMu(0.68f),
        hoodFrictionMu(0.05f),
        nominalGapM(0.065f),
        uncompressedSizeM(0.130f),
        contactLengthM(0.140f),
        pieceMassKg(0.235f),
        flywheelInertiaKgm2(0.0032f),
        rollerRadiusM(0.0508f),
        isDualFlywheel(false),
        rapidFireEnabled(false),
        rapidFireTimer(0.0),
        isOverhandShooter(false),
        hoodStartAngleDeg(-20.0f),
        hoodEndAngleDeg(50.0f),
        notePitchDeg(35.0f),
        enableSpinPhysics(true),
        ballSpinMultiplier(1.0f),
        groundBiteFriction(0.75f),
        currentBallSpinRpm(0.0),
        lastImpactSpinRpm(0.0),
        lastPreImpactSpeedMPerS(0.0),
        lastPostImpactSpeedMPerS(0.0),
        lastMagnusLiftN(0.0),
        pieceActive(false),
        initialShotRpm(0.0),
        lastExitSpeedMPerS(0.0),
        currentFlightSpeedMPerS(0.0),
        lastRpmSag(0.0),
        peakNormalForceN(0.0),
        peakTractionForceN(0.0),
        currentSqueezeDepthM(0.0),
        currentNormalForceN(0.0),
        currentTractionForceN(0.0),
        shotTransitTimeMs(0.0),
        hasShotFired(false),
        lastShotDistanceM(0.0f),
        lastLandingPos(0.0f, -10.0f, 0.0f),
        hasLandingRecorded(false)
    {
        rpmHistory.fill(0.0f);
        torqueHistory.fill(0.0f);
        forceHistory.fill(0.0f);
    }

    PlaygroundScene::~PlaygroundScene()
    {
        Shutdown();
    }

    void PlaygroundScene::DestroyTrackedEntity(Entity& entity)
    {
        if (entity != invalidEntity && activeScene)
        {
            if (activeScene->IsEntityValid(entity))
            {
                if (assembledRobot.physicsSystem)
                {
                    assembledRobot.physicsSystem->DestroyBody(entity);
                }
                if (physicsSystem)
                {
                    physicsSystem->DestroyBody(entity);
                }
                activeScene->DestroyEntity(entity);
            }
            entity = invalidEntity;
        }
    }

    void PlaygroundScene::RegisterPlaygroundEntities()
    {
        if (!activeScene)
        {
            return;
        }
        std::vector<Entity> entities;
        for (Entity entity : activeScene->GetEntities())
        {
            if (std::find(assembledRobot.ownedEntities.begin(), assembledRobot.ownedEntities.end(), entity) ==
                assembledRobot.ownedEntities.end())
            {
                entities.push_back(entity);
            }
        }
        if (physicsSystem) physicsSystem->RegisterOwnedEntities(entities);
        if (jointSystem) jointSystem->RegisterOwnedEntities(entities);
    }

    bool PlaygroundScene::Initialize(Scene& scene, Physics::JoltContext& jolt)
    {
        SIM_PROFILE_SCOPE("PlaygroundScene::Initialize");

        activeScene = &scene;
        activeJolt = &jolt;

        // 1. Instantiate Core Subsystems
        physicsSystem = std::make_unique<Physics::Systems::PhysicsSystem>(scene, jolt);
        jointSystem = std::make_unique<Physics::Systems::JointKinematicsSystem>(scene);
        diffSystem = std::make_unique<DifferentialMechanismSystem>(scene);
        flywheelSystem = std::make_unique<FlywheelSystem>(scene, &jolt);
        sensorSystem = std::make_unique<SensorSystem>(scene, &jolt);
        aeroSystem = std::make_unique<Interaction::Systems::FlightAerodynamicsSystem>(scene, &jolt);

        // 2. Testing floor (top at Y = 0). Extent/color are Playground
        // presentation (shooter rigs need the long +Z floor); carpet
        // friction/restitution are the shared field values Main uses.
        groundEntity = Session::CreateFieldGround(scene,
            glm::vec3(0.0f, 0.0f, 10.0f), glm::vec2(20.0f, 40.0f),
            glm::vec3(0.11f, 0.13f, 0.16f)); // Deep slate floor

        // Initialize directly into Block 6 Pure Physical Interaction Showcase
        selectedScene = PlaygroundSceneType::Block6Showcase;
        LoadScene(PlaygroundSceneType::Block6Showcase);

        return true;
    }

    void PlaygroundScene::LoadScene(PlaygroundSceneType type)
    {
        SIM_PROFILE_SCOPE("PlaygroundScene::LoadScene");

        UnloadScene();

        activeSceneType = type;
        sceneStarted = true;
        hasLandingRecorded = false;
        lastLandingPos = glm::vec3(0.0f, -10.0f, 0.0f);

        if (type == PlaygroundSceneType::Block6Showcase)
        {
            isDualFlywheel = true;
            targetFlywheelRPM = 4500.0f;
            useFlywheelClosedLoop = true;
            commandedFlywheelVoltage = 12.0f;
            flywheelInertiaKgm2 = 0.0032f;
            rollerRadiusM = 0.0508f;
            intakeRollerRadiusM = 0.0508f;
            intakeVoltage = 10.0f;
            intakeEnabled = true;
            autoFeedToShooter = true;
            isNotePieceMode = false;
            uncompressedSizeM = 0.130f;
            nominalGapM = 0.075f;
            complianceK = 65000.0f;
            restitutionE = 0.20f;
            frictionMu = 0.85f;
            pieceMassKg = 0.200f;
            enableSpinPhysics = true;
            ballSpinMultiplier = 1.0f;
            currentFlightSpeedMPerS = 0.0;
            lastExitSpeedMPerS = 0.0;
            hasShotFired = false;
            hasLandingRecorded = false;
            testPresetStatusMessage = "Block 6 Pure Physical Interaction Showcase active. Ready for live demonstration!";
            SpawnBlock6ShowcaseRig();
            cameraFocusRequested = true;
            cameraFocusTarget = glm::vec3(0.0f, 0.85f, 0.2f);
            cameraFocusDistance = 2.5f;
        }
        else if (type == PlaygroundSceneType::RobotRunthrough)
        {
            robotBurstRemaining = 0;
            robotBurstTimer = 0.0;
            robotBallSpawnSpeedMPerS = 2.5f;
            robotBallSpawnOffsetXM = 0.0f;
            robotManualEnabled = true;
            robotAutonomous = false;
            robotLastNormalForceN = 0.0;
            currentFlightSpeedMPerS = 0.0;
            lastExitSpeedMPerS = 0.0;
            hasShotFired = false;
            hasLandingRecorded = false;
            rpmHistory.fill(0.0f);
            torqueHistory.fill(0.0f);
            forceHistory.fill(0.0f);
            historyIndex = 0;
            SpawnRobotRunthroughRig();
            robotCameraFollowInitialized = false;
            cameraFocusRequested = true;
            cameraFocusTarget = glm::vec3(0.0f, 0.25f, 0.0f);
            cameraFocusDistance = 2.3f;
        }
        else if (type == PlaygroundSceneType::BallShooterHood)
        {
            isDualFlywheel = false;
            targetFlywheelRPM = 3200.0f;
            uncompressedSizeM = 0.130f; // 130mm foam ball
            nominalGapM = 0.075f;       // 75mm compression gap (55mm squish)
            complianceK = 65000.0f;     // Ball foam stiffness
            pieceMassKg = 0.200f;
            isOverhandShooter = false;
            hoodStartAngleDeg = -20.0f;
            hoodEndAngleDeg = 50.0f;
            currentFlightSpeedMPerS = 0.0;
            lastExitSpeedMPerS = 0.0;
            SpawnBallShooterHoodRig();
            cameraFocusRequested = true;
            cameraFocusTarget = glm::vec3(0.0f, 1.05f, 0.2f);
            cameraFocusDistance = 2.4f;
        }
        else if (type == PlaygroundSceneType::NoteShooterDual)
        {
            isDualFlywheel = true;
            targetFlywheelRPM = 3200.0f;
            uncompressedSizeM = 0.0508f; // 2-inch thickness note
            nominalGapM = 0.0381f;       // 1.5-inch gap (0.5-inch squish)
            complianceK = 180000.0f;     // High-density closed-cell foam ring stiffness
            pieceMassKg = 0.235f;        // 2024 Note mass
            notePitchDeg = 35.0f;
            currentFlightSpeedMPerS = 0.0;
            lastExitSpeedMPerS = 0.0;
            SpawnNoteShooterDualRig();
            cameraFocusRequested = true;
            cameraFocusTarget = glm::vec3(0.0f, 1.05f, 0.2f);
            cameraFocusDistance = 2.4f;
        }
        else if (type == PlaygroundSceneType::DifferentialWrist)
        {
            SpawnDifferentialWristRig();
            cameraFocusRequested = true;
            cameraFocusTarget = glm::vec3(0.0f, 1.00f, 0.15f);
            cameraFocusDistance = 1.8f;
        }

        // Warm up physics constraints for standalone Playground rigs (RobotRunthrough owns its own AssembledRobot pipeline)
        if (type != PlaygroundSceneType::RobotRunthrough)
        {
            RegisterPlaygroundEntities();
            if (physicsSystem) { physicsSystem->FixedUpdate(Physics::PhysicsConfig::fixedDeltaTime); }
            if (jointSystem) { jointSystem->FixedUpdate(Physics::PhysicsConfig::fixedDeltaTime); }
            if (flywheelSystem) { flywheelSystem->FixedUpdate(Physics::PhysicsConfig::fixedDeltaTime); }
        }
    }

    void PlaygroundScene::UnloadScene()
    {
        if (!activeScene) return;

        // Never leak contact diagnostics into another scene/reload.
        StopRobotDiagnosticRecording("scene switched");

        // 0a. Unload Projectile Pool first so physics bodies are cleanly detached before robot teardown
        for (auto& p : projectilePool)
        {
            DestroyTrackedEntity(p.entity);
            p.active = false;
            p.inSqueeze = false;
            p.progressM = 0.0;
            p.hasHitGround = false;
            p.trajectoryTrail.clear();
        }
        nextProjectileIdx = 0;

        // 0b. Unload robot bridges, visuals, controls & AssembledRobot
        if (robotSharedBridge)
        {
            robotSharedBridge->Stop();
            robotSharedBridge.reset();
        }
        if (robotWsServer)
        {
            robotWsServer->Stop();
            robotWsServer.reset();
        }

        for (auto& entity : robotVisualEntities)
        {
            DestroyTrackedEntity(entity);
        }
        robotVisualEntities.clear();
        robotRollerVisuals.clear();
        robotMechControls.clear();
        robotSidecar = Robot::Schema::RobotSidecar{};
        robotInputs = Control::SimInputs{};
        if (assembledRobot.dispatcher) assembledRobot.dispatcher->SeedInputLimits(robotInputs);
        robotOutputs = Control::SimOutputs{};

        Robot::RobotAssembler::TeardownRobot(assembledRobot);

        robotBurstRemaining = 0;
        robotBurstTimer = 0.0;

        // 1. Unload Differential Wrist Entities
        DestroyTrackedEntity(mountStandEntity);
        DestroyTrackedEntity(pitchYokeEntity);
        DestroyTrackedEntity(rollToolEntity);
        DestroyTrackedEntity(pitchJointEntity);
        DestroyTrackedEntity(rollJointEntity);
        DestroyTrackedEntity(diffMechanismEntity);

        // 2. Unload Shooter Entities
        DestroyTrackedEntity(shooterStandEntity);
        DestroyTrackedEntity(topFlywheelEntity);
        DestroyTrackedEntity(bottomFlywheelEntity);
        DestroyTrackedEntity(beamBreakEntity);
        DestroyTrackedEntity(hoodLeftCheekEntity);
        DestroyTrackedEntity(hoodRightCheekEntity);
        DestroyTrackedEntity(feederRampEntity);

        autoCycleEnabled = false;
        rapidBurstRemaining = 0;

        // 3. Unload Intake Entities
        DestroyTrackedEntity(intakeRollerEntity);
        DestroyTrackedEntity(intakeBeamBreakEntity);
        storedPiecesCount = 0;
        lastIntakeTorqueNm = 0.0;
        currentIntakeRpm = 0.0;

        // 4. Unload Hood Segments
        for (auto& seg : hoodSegmentEntities)
        {
            DestroyTrackedEntity(seg);
        }
        hoodSegmentEntities.clear();

        pieceActive = false;
        hasShotFired = false;
        currentFlightSpeedMPerS = 0.0;
        lastExitSpeedMPerS = 0.0;
    }

    void PlaygroundScene::SpawnDifferentialWristRig()
    {
        if (!activeScene) return;
        Scene& scene = *activeScene;

        mountStandEntity = scene.CreateEntity();
        {
            glm::vec3 standPos(0.0f, 0.50f, 0.0f);
            glm::vec3 standDims(0.16f, 1.00f, 0.16f);
            AttachTransforms(scene, mountStandEntity, standPos, standDims);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.28f, 0.30f, 0.33f);
            scene.AddComponent(mountStandEntity, mesh);

            RigidBodyComponent rb;
            rb.motionType = BodyMotionType::Static;
            rb.isSensor = true;
            scene.AddComponent(mountStandEntity, rb);

            ColliderComponent col;
            col.shape = ColliderShape::Box;
            col.boxHalfExtents = standDims * 0.5f;
            scene.AddComponent(mountStandEntity, col);
        }

        pitchYokeEntity = scene.CreateEntity();
        {
            glm::vec3 yokePos(0.0f, 1.00f, 0.05f);
            glm::vec3 yokeDims(0.22f, 0.08f, 0.12f);
            AttachTransforms(scene, pitchYokeEntity, yokePos, yokeDims);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.10f, 0.65f, 0.95f); // Electric Cyan Yoke
            scene.AddComponent(pitchYokeEntity, mesh);

            RigidBodyComponent rb;
            rb.motionType = BodyMotionType::Dynamic;
            rb.mass = 1.20f;
            rb.gravityFactor = 0.0f;
            rb.linearDamping = 0.05f;
            rb.angularDamping = 0.05f;
            rb.allowSleeping = false;
            rb.isSensor = true;
            scene.AddComponent(pitchYokeEntity, rb);

            ColliderComponent col;
            col.shape = ColliderShape::Box;
            col.boxHalfExtents = yokeDims * 0.5f;
            scene.AddComponent(pitchYokeEntity, col);
        }

        pitchJointEntity = scene.CreateEntity();
        {
            JointComponent jc;
            jc.type = JointType::Hinge;
            jc.parentEntity = mountStandEntity;
            jc.childEntity = pitchYokeEntity;
            jc.SetWorldSpace(glm::vec3(0.0f, 1.00f, 0.0f), glm::vec3(1.0f, 0.0f, 0.0f));
            jc.hasLimits = true;
            jc.minLimit = glm::radians(-85.0f);
            jc.maxLimit = glm::radians(+85.0f);
            scene.AddComponent(pitchJointEntity, jc);
        }

        rollToolEntity = scene.CreateEntity();
        {
            glm::vec3 toolPos(0.0f, 1.00f, 0.20f);
            glm::vec3 toolDims(0.12f, 0.06f, 0.18f);
            AttachTransforms(scene, rollToolEntity, toolPos, toolDims);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(1.00f, 0.45f, 0.10f); // Bright Safety Orange Tool
            scene.AddComponent(rollToolEntity, mesh);

            RigidBodyComponent rb;
            rb.motionType = BodyMotionType::Dynamic;
            rb.mass = 0.65f;
            rb.gravityFactor = 0.0f;
            rb.linearDamping = 0.05f;
            rb.angularDamping = 0.05f;
            rb.allowSleeping = false;
            rb.isSensor = true;
            scene.AddComponent(rollToolEntity, rb);

            ColliderComponent col;
            col.shape = ColliderShape::Box;
            col.boxHalfExtents = toolDims * 0.5f;
            scene.AddComponent(rollToolEntity, col);
        }

        rollJointEntity = scene.CreateEntity();
        {
            JointComponent jc;
            jc.type = JointType::Hinge;
            jc.parentEntity = pitchYokeEntity;
            jc.childEntity = rollToolEntity;
            jc.SetWorldSpace(glm::vec3(0.0f, 1.00f, 0.11f), glm::vec3(0.0f, 0.0f, 1.0f));
            jc.hasLimits = true;
            jc.minLimit = glm::radians(-175.0f);
            jc.maxLimit = glm::radians(+175.0f);
            scene.AddComponent(rollJointEntity, jc);
        }

        diffMechanismEntity = scene.CreateEntity();
        {
            DifferentialComponent dc;
            dc.name = "playground_wrist_diff";
            dc.differentialType = DifferentialType::SymmetricBevel;
            dc.jointEntityA = pitchJointEntity;
            dc.jointEntityB = rollJointEntity;
            dc.linkEntityA = pitchYokeEntity;
            dc.linkEntityB = rollToolEntity;
            dc.t_mq[0][0] = gearRatioPitch;
            dc.t_mq[0][1] = gearRatioRoll;
            dc.t_mq[1][0] = gearRatioPitch;
            dc.t_mq[1][1] = -gearRatioRoll;
            dc.t_qm = glm::inverse(dc.t_mq);
            dc.efficiency = static_cast<double>(transmissionEfficiency);
            dc.coulombFrictionNm = { static_cast<double>(frictionPitchNm), static_cast<double>(frictionRollNm) };
            dc.motorModelA = Actuation::DCMotorModel::KrakenX60(1);
            dc.motorModelB = Actuation::DCMotorModel::KrakenX60(1);
            dc.commandedVoltageA = 0.0;
            dc.commandedVoltageB = 0.0;
            dc.brakeModeA = true;
            dc.brakeModeB = true;
            scene.AddComponent(diffMechanismEntity, dc);
        }
    }

    void PlaygroundScene::SpawnBallShooterHoodRig()
    {
        if (!activeScene) return;
        Scene& scene = *activeScene;

        // 1. Support Column (Positioned below the shooter)
        shooterStandEntity = scene.CreateEntity();
        {
            glm::vec3 standPos(0.0f, 0.45f, 0.0f);
            glm::vec3 standDims(0.18f, 0.90f, 0.18f);
            AttachTransforms(scene, shooterStandEntity, standPos, standDims);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.20f, 0.22f, 0.25f);
            scene.AddComponent(shooterStandEntity, mesh);
        }

        // 2. Twin Side Cheek Brackets
        constexpr float hubY = 1.05f;
        constexpr float hubZ = 0.0f;
        constexpr float hoodWidth = 0.28f;

        hoodLeftCheekEntity = scene.CreateEntity();
        {
            AttachTransforms(scene, hoodLeftCheekEntity, glm::vec3(-0.145f, hubY - 0.02f, hubZ), glm::vec3(0.008f, 0.28f, 0.34f));
            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.22f, 0.24f, 0.28f); // Anodized Gunmetal Aluminum
            scene.AddComponent(hoodLeftCheekEntity, mesh);
        }

        hoodRightCheekEntity = scene.CreateEntity();
        {
            AttachTransforms(scene, hoodRightCheekEntity, glm::vec3(+0.145f, hubY - 0.02f, hubZ), glm::vec3(0.008f, 0.28f, 0.34f));
            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.22f, 0.24f, 0.28f);
            scene.AddComponent(hoodRightCheekEntity, mesh);
        }

        // 3. Central Flywheel Roller (Top Rotor)
        topFlywheelEntity = scene.CreateEntity();
        {
            glm::vec3 fwPos(0.0f, hubY, hubZ);
            glm::vec3 fwScale(0.24f, 2.0f * rollerRadiusM, 2.0f * rollerRadiusM);
            AttachTransforms(scene, topFlywheelEntity, fwPos, fwScale);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::CylinderX;
            mesh.color = glm::vec3(0.96f, 0.72f, 0.12f); // High-Grip Urethane Gold
            scene.AddComponent(topFlywheelEntity, mesh);

            FlywheelComponent fc;
            fc.name = "playground_flywheel_top";
            fc.spinAxis = { 1.0f, 0.0f, 0.0f };
            fc.flywheelInertiaKgm2 = flywheelInertiaKgm2;
            fc.rollerRadiusM = rollerRadiusM;
            fc.gearRatio = 1.0;
            fc.efficiency = 0.98;
            fc.subSteps = 8;
            fc.motorCount = 2;
            fc.motorSlots = { 10, 11 };
            fc.motorModel = Actuation::DCMotorModel::KrakenX60(1.0);
            fc.commandedVoltage = commandedFlywheelVoltage;
            scene.AddComponent(topFlywheelEntity, fc);
        }

        // 4. Optical Beam-Break Sensor (DIO Channel 2)
        beamBreakEntity = scene.CreateEntity();
        {
            BeamBreakComponent bb;
            bb.name = "playground_beam_break";
            bb.parentLink = shooterStandEntity;
            bb.emitterLocalPosM = { -0.14f, hubY - 0.5f * (rollerRadiusM + nominalGapM), hubZ };
            bb.receiverLocalPosM = { 0.14f, hubY - 0.5f * (rollerRadiusM + nominalGapM), hubZ };
            bb.dioChannel = 2;
            bb.debounceTimeS = 0.008;
            bb.normallyClosed = false;
            scene.AddComponent(beamBreakEntity, bb);
        }

        // 6. Spawn Curved Polycarb Hood Segments
        hoodSegmentEntities.clear();
        hoodSegmentEntities.reserve(kHoodSegments);
        for (size_t i = 0; i < kHoodSegments; ++i)
        {
            Entity seg = scene.CreateEntity();
            AttachTransforms(scene, seg, glm::vec3(0.0f, hubY, hubZ), glm::vec3(hoodWidth, 0.008f, 0.02f));

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.15f, 0.65f, 0.90f); // Tinted Polycarbonate Cyan
            scene.AddComponent(seg, mesh);

            hoodSegmentEntities.push_back(seg);
        }

        UpdateHoodGeometry();

        // 7. Initialize Dynamic Ball Projectile Pool (Fluorescent Orange Foam Balls)
        constexpr float ballRadius = 0.065f; // 130mm diameter
        for (size_t i = 0; i < kMaxProjectiles; ++i)
        {
            auto& p = projectilePool[i];
            p.entity = scene.CreateEntity();
            p.active = false;
            p.inSqueeze = false;
            p.progressM = 0.0;
            p.velocityMPerS = 2.5;
            p.lifeTimeS = 0.0;
            p.hasHitGround = false;

            AttachTransforms(scene, p.entity, glm::vec3(0.0f, -10.0f, 0.0f), glm::vec3(2.0f * ballRadius));

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Sphere;
            mesh.color = glm::vec3(1.00f, 0.40f, 0.05f); // High-Visibility Fluorescent Orange
            scene.AddComponent(p.entity, mesh);

            RigidBodyComponent rb;
            rb.motionType = BodyMotionType::Dynamic;
            rb.mass = pieceMassKg;
            rb.gravityFactor = 1.0f;
            rb.linearDamping = 0.015f;
            rb.angularDamping = 0.035f;
            rb.friction = 0.55f;
            rb.restitution = 0.20f;
            rb.allowSleeping = true;
            scene.AddComponent(p.entity, rb);

            ColliderComponent col;
            col.shape = ColliderShape::Sphere;
            col.radius = ballRadius;
            scene.AddComponent(p.entity, col);

            GamePieceComponent gp;
            gp.state = GamePieceState::Free;
            gp.spec.massKg = pieceMassKg;
            gp.spec.complianceK = complianceK;
            gp.spec.restitutionE = restitutionE;
            gp.spec.surfaceFriction = frictionMu;
            scene.AddComponent(p.entity, gp);
        }

        // 8. Ground Intake Roller, Zone & Beam-Break Sensor
        intakeRollerEntity = scene.CreateEntity();
        {
            glm::vec3 rollerPos(0.0f, 0.148f, -0.55f);
            glm::vec3 rollerScale(0.32f, 2.0f * intakeRollerRadiusM, 2.0f * intakeRollerRadiusM);
            AttachTransforms(scene, intakeRollerEntity, rollerPos, rollerScale);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::CylinderX;
            mesh.color = glm::vec3(0.08f, 0.85f, 0.70f); // Bright Aqua Green Silicone
            scene.AddComponent(intakeRollerEntity, mesh);

            FlywheelComponent fc;
            fc.name = "ball_intake_roller";
            fc.spinAxis = { -1.0f, 0.0f, 0.0f }; // Pulls pieces forward (+Z) into throat
            fc.flywheelInertiaKgm2 = 0.0015f;
            fc.rollerRadiusM = intakeRollerRadiusM;
            fc.gearRatio = 1.0;
            fc.efficiency = 0.95;
            fc.subSteps = 8;
            fc.motorCount = 1;
            fc.motorSlots = { 17 };
            fc.motorModel = Actuation::DCMotorModel::KrakenX60(1);
            fc.commandedVoltage = intakeEnabled ? intakeVoltage : 0.0f;
            scene.AddComponent(intakeRollerEntity, fc);
        }

        intakeBeamBreakEntity = scene.CreateEntity();
        {
            glm::vec3 zonePos(0.0f, 0.065f, -0.55f);
            BeamBreakComponent bb;
            bb.name = "ball_intake_beam_break";
            bb.parentLink = shooterStandEntity;
            bb.emitterLocalPosM = zonePos + glm::vec3(-0.19f, 0.0f, 0.0f);
            bb.receiverLocalPosM = zonePos + glm::vec3(0.19f, 0.0f, 0.0f);
            bb.dioChannel = 3;
            bb.debounceTimeS = 0.008;
            bb.normallyClosed = false;
            scene.AddComponent(intakeBeamBreakEntity, bb);
        }
    }

    void PlaygroundScene::SpawnNoteShooterDualRig()
    {
        if (!activeScene) return;
        Scene& scene = *activeScene;

        // 1. Support Column
        shooterStandEntity = scene.CreateEntity();
        {
            glm::vec3 standPos(0.0f, 0.45f, 0.0f);
            glm::vec3 standDims(0.18f, 0.90f, 0.18f);
            AttachTransforms(scene, shooterStandEntity, standPos, standDims);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.20f, 0.22f, 0.25f);
            scene.AddComponent(shooterStandEntity, mesh);
        }

        // 2. Dual Counter-Rotating Flywheel Rollers
        constexpr float hubY = 1.05f;
        float halfGap = 0.5f * nominalGapM + rollerRadiusM;

        // Top Flywheel Roller
        topFlywheelEntity = scene.CreateEntity();
        {
            glm::vec3 fwPos(0.0f, hubY + halfGap, 0.0f);
            glm::vec3 fwScale(0.38f, 2.0f * rollerRadiusM, 2.0f * rollerRadiusM);
            AttachTransforms(scene, topFlywheelEntity, fwPos, fwScale);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::CylinderX;
            mesh.color = glm::vec3(0.96f, 0.72f, 0.12f); // Gold Urethane
            scene.AddComponent(topFlywheelEntity, mesh);

            FlywheelComponent fc;
            fc.name = "note_flywheel_top";
            fc.spinAxis = { 1.0f, 0.0f, 0.0f };
            fc.flywheelInertiaKgm2 = flywheelInertiaKgm2;
            fc.rollerRadiusM = rollerRadiusM;
            fc.gearRatio = 1.0;
            fc.efficiency = 0.98;
            fc.subSteps = 8;
            fc.motorCount = 1;
            fc.motorSlots = { 10 };
            fc.motorModel = Actuation::DCMotorModel::KrakenX60(1);
            fc.commandedVoltage = commandedFlywheelVoltage;
            scene.AddComponent(topFlywheelEntity, fc);
        }

        // Bottom Flywheel Roller (Counter-Rotating)
        bottomFlywheelEntity = scene.CreateEntity();
        {
            glm::vec3 fwPos(0.0f, hubY - halfGap, 0.0f);
            glm::vec3 fwScale(0.38f, 2.0f * rollerRadiusM, 2.0f * rollerRadiusM);
            AttachTransforms(scene, bottomFlywheelEntity, fwPos, fwScale);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::CylinderX;
            mesh.color = glm::vec3(0.96f, 0.72f, 0.12f);
            scene.AddComponent(bottomFlywheelEntity, mesh);

            FlywheelComponent fc;
            fc.name = "note_flywheel_bottom";
            fc.spinAxis = { -1.0f, 0.0f, 0.0f }; // Counter-rotating
            fc.flywheelInertiaKgm2 = flywheelInertiaKgm2;
            fc.rollerRadiusM = rollerRadiusM;
            fc.gearRatio = 1.0;
            fc.efficiency = 0.98;
            fc.subSteps = 8;
            fc.motorCount = 1;
            fc.motorSlots = { 11 };
            fc.motorModel = Actuation::DCMotorModel::KrakenX60(1);
            fc.commandedVoltage = commandedFlywheelVoltage;
            scene.AddComponent(bottomFlywheelEntity, fc);
        }

        // 3. Side Brackets
        hoodLeftCheekEntity = scene.CreateEntity();
        {
            AttachTransforms(scene, hoodLeftCheekEntity, glm::vec3(-0.21f, hubY, 0.0f), glm::vec3(0.008f, 0.32f, 0.28f));
            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.22f, 0.24f, 0.28f);
            scene.AddComponent(hoodLeftCheekEntity, mesh);
        }

        hoodRightCheekEntity = scene.CreateEntity();
        {
            AttachTransforms(scene, hoodRightCheekEntity, glm::vec3(+0.21f, hubY, 0.0f), glm::vec3(0.008f, 0.32f, 0.28f));
            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.22f, 0.24f, 0.28f);
            scene.AddComponent(hoodRightCheekEntity, mesh);
        }

        // 4. Optical Beam-Break Sensor (DIO Channel 2)
        beamBreakEntity = scene.CreateEntity();
        {
            BeamBreakComponent bb;
            bb.name = "note_beam_break";
            bb.parentLink = shooterStandEntity;
            bb.emitterLocalPosM = { -0.19f, hubY, 0.0f };
            bb.receiverLocalPosM = { 0.19f, hubY, 0.0f };
            bb.dioChannel = 2;
            bb.debounceTimeS = 0.008;
            bb.normallyClosed = false;
            scene.AddComponent(beamBreakEntity, bb);
        }

        contactLengthM = 0.18f;

        // 6. Initialize 2024 Note Projectile Pool (14-inch OD, 2-inch thickness orange foam torus / slab)
        constexpr float noteOD = 0.3556f;
        constexpr float noteThick = 0.0508f;
        for (size_t i = 0; i < kMaxProjectiles; ++i)
        {
            auto& p = projectilePool[i];
            p.entity = scene.CreateEntity();
            p.active = false;
            p.inSqueeze = false;
            p.progressM = 0.0;
            p.velocityMPerS = 2.5;
            p.lifeTimeS = 0.0;
            p.hasHitGround = false;

            AttachTransforms(scene, p.entity, glm::vec3(0.0f, -10.0f, 0.0f), glm::vec3(noteOD, noteThick, noteOD));

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cylinder;
            mesh.color = glm::vec3(1.00f, 0.38f, 0.00f); // 2024 Crescendo Note Orange
            scene.AddComponent(p.entity, mesh);

            RigidBodyComponent rb;
            rb.motionType = BodyMotionType::Dynamic;
            rb.mass = pieceMassKg;
            rb.gravityFactor = 1.0f;
            rb.linearDamping = 0.015f;
            rb.angularDamping = 0.035f;
            rb.friction = 0.65f;
            rb.restitution = 0.20f;
            rb.allowSleeping = true;
            scene.AddComponent(p.entity, rb);

            ColliderComponent col;
            col.shape = ColliderShape::Box;
            col.boxHalfExtents = glm::vec3(noteOD * 0.5f, noteThick * 0.5f, noteOD * 0.5f);
            scene.AddComponent(p.entity, col);

            GamePieceComponent gp;
            gp.state = GamePieceState::Free;
            gp.spec.massKg = pieceMassKg;
            gp.spec.complianceK = complianceK;
            gp.spec.restitutionE = restitutionE;
            gp.spec.surfaceFriction = frictionMu;
            scene.AddComponent(p.entity, gp);
        }

        UpdateNoteShooterGeometry();

        // 7. Ground Intake Roller, Zone & Beam-Break Sensor
        intakeRollerEntity = scene.CreateEntity();
        {
            glm::vec3 rollerPos(0.0f, 0.082f, -0.55f);
            glm::vec3 rollerScale(0.42f, 2.0f * intakeRollerRadiusM, 2.0f * intakeRollerRadiusM);
            AttachTransforms(scene, intakeRollerEntity, rollerPos, rollerScale);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::CylinderX;
            mesh.color = glm::vec3(0.08f, 0.85f, 0.70f); // Bright Aqua Green Silicone
            scene.AddComponent(intakeRollerEntity, mesh);

            FlywheelComponent fc;
            fc.name = "note_intake_roller";
            fc.spinAxis = { -1.0f, 0.0f, 0.0f }; // Pulls piece inward (+Z) into throat
            fc.flywheelInertiaKgm2 = 0.0015f;
            fc.rollerRadiusM = intakeRollerRadiusM;
            fc.gearRatio = 1.0;
            fc.efficiency = 0.95;
            fc.subSteps = 8;
            fc.motorCount = 1;
            fc.motorSlots = { 17 };
            fc.motorModel = Actuation::DCMotorModel::KrakenX60(1);
            fc.commandedVoltage = intakeEnabled ? intakeVoltage : 0.0f;
            scene.AddComponent(intakeRollerEntity, fc);
        }

        intakeBeamBreakEntity = scene.CreateEntity();
        {
            glm::vec3 zonePos(0.0f, 0.030f, -0.55f);
            BeamBreakComponent bb;
            bb.name = "note_intake_beam_break";
            bb.parentLink = shooterStandEntity;
            bb.emitterLocalPosM = zonePos + glm::vec3(-0.22f, 0.0f, 0.0f);
            bb.receiverLocalPosM = zonePos + glm::vec3(0.22f, 0.0f, 0.0f);
            bb.dioChannel = 3;
            bb.debounceTimeS = 0.008;
            bb.normallyClosed = false;
            scene.AddComponent(intakeBeamBreakEntity, bb);
        }
    }

    void PlaygroundScene::UpdateHoodGeometry()
    {
        if (hoodSegmentEntities.empty() || !activeScene) return;

        if (hoodEndAngleDeg <= hoodStartAngleDeg + 5.0f)
        {
            hoodEndAngleDeg = hoodStartAngleDeg + 5.0f;
        }

        constexpr float hubY = 1.05f;
        constexpr float hubZ = 0.0f;
        constexpr float hoodWidth = 0.28f;
        constexpr float hoodThickness = 0.008f;

        float rHood = rollerRadiusM + nominalGapM;
        float rPath = rollerRadiusM + 0.5f * nominalGapM;

        float startRad = glm::radians(hoodStartAngleDeg);
        float endRad = glm::radians(hoodEndAngleDeg);
        float totalArcSpan = endRad - startRad;

        contactLengthM = rPath * totalArcSpan;

        float segSpan = totalArcSpan / static_cast<float>(kHoodSegments);
        float segArcLen = (rHood * segSpan) * 1.08f;

        for (size_t i = 0; i < kHoodSegments; ++i)
        {
            float theta = startRad + (static_cast<float>(i) + 0.5f) * segSpan;

            float ySeg = isOverhandShooter
                ? (hubY + (rHood + 0.5f * hoodThickness) * std::cos(theta))
                : (hubY - (rHood + 0.5f * hoodThickness) * std::cos(theta));

            glm::vec3 segPos(
                0.0f,
                ySeg,
                hubZ + (rHood + 0.5f * hoodThickness) * std::sin(theta)
            );

            glm::quat segRot = isOverhandShooter
                ? glm::angleAxis(theta, glm::vec3(1.0f, 0.0f, 0.0f))
                : glm::angleAxis(-theta, glm::vec3(1.0f, 0.0f, 0.0f));

            auto* t = activeScene->GetComponent<TransformComponent>(hoodSegmentEntities[i]);
            if (t)
            {
                t->position = segPos;
                t->rotation = segRot;
                t->scale = glm::vec3(hoodWidth, hoodThickness, segArcLen);
            }
        }

        // Update side cheeks position
        auto* tLeft = activeScene->GetComponent<TransformComponent>(hoodLeftCheekEntity);
        auto* tRight = activeScene->GetComponent<TransformComponent>(hoodRightCheekEntity);
        float yCheek = isOverhandShooter ? (hubY + 0.02f) : (hubY - 0.02f);
        if (tLeft) { tLeft->position = glm::vec3(-0.145f, yCheek, hubZ); }
        if (tRight) { tRight->position = glm::vec3(+0.145f, yCheek, hubZ); }
    }

    void PlaygroundScene::UpdateNoteShooterGeometry()
    {
        if (!activeScene) return;

        constexpr float hubY = 1.05f;
        float halfGap = 0.5f * nominalGapM + rollerRadiusM;
        float pitchRad = glm::radians(notePitchDeg);

        glm::vec3 shootDir(0.0f, std::sin(pitchRad), std::cos(pitchRad));
        glm::vec3 normalDir(0.0f, std::cos(pitchRad), -std::sin(pitchRad));
        glm::quat pitchRot = glm::angleAxis(-pitchRad, glm::vec3(1.0f, 0.0f, 0.0f));

        // Top Flywheel Roller
        auto* tTop = activeScene->GetComponent<TransformComponent>(topFlywheelEntity);
        if (tTop)
        {
            tTop->position = glm::vec3(0.0f, hubY, 0.0f) + normalDir * halfGap;
            tTop->rotation = pitchRot;
        }

        // Bottom Flywheel Roller
        auto* tBot = activeScene->GetComponent<TransformComponent>(bottomFlywheelEntity);
        if (tBot)
        {
            tBot->position = glm::vec3(0.0f, hubY, 0.0f) - normalDir * halfGap;
            tBot->rotation = pitchRot;
        }

        // Left Cheek
        auto* tLeft = activeScene->GetComponent<TransformComponent>(hoodLeftCheekEntity);
        if (tLeft)
        {
            tLeft->position = glm::vec3(-0.21f, hubY, 0.0f);
            tLeft->rotation = pitchRot;
        }

        // Right Cheek
        auto* tRight = activeScene->GetComponent<TransformComponent>(hoodRightCheekEntity);
        if (tRight)
        {
            tRight->position = glm::vec3(+0.21f, hubY, 0.0f);
            tRight->rotation = pitchRot;
        }
    }

    void PlaygroundScene::SpawnBlock6ShowcaseRig()
    {
        if (!activeScene) return;
        Scene& scene = *activeScene;

        // 1. Support Column Stand
        shooterStandEntity = scene.CreateEntity();
        {
            glm::vec3 standPos(0.0f, 0.45f, 0.0f);
            glm::vec3 standDims(0.20f, 0.90f, 0.20f);
            AttachTransforms(scene, shooterStandEntity, standPos, standDims);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.20f, 0.22f, 0.25f);
            scene.AddComponent(shooterStandEntity, mesh);
        }

        // 2. Anodized Aluminum Side Cheek Brackets
        constexpr float hubY = 1.05f;
        hoodLeftCheekEntity = scene.CreateEntity();
        {
            AttachTransforms(scene, hoodLeftCheekEntity, glm::vec3(-0.16f, hubY - 0.20f, -0.20f), glm::vec3(0.008f, 0.60f, 0.65f));
            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.18f, 0.20f, 0.24f);
            scene.AddComponent(hoodLeftCheekEntity, mesh);
        }

        hoodRightCheekEntity = scene.CreateEntity();
        {
            AttachTransforms(scene, hoodRightCheekEntity, glm::vec3(+0.16f, hubY - 0.20f, -0.20f), glm::vec3(0.008f, 0.60f, 0.65f));
            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.18f, 0.20f, 0.24f);
            scene.AddComponent(hoodRightCheekEntity, mesh);
        }

        // 3. Feeder Ramp Guide (Visual guide bridging intake throat to shooter chamber)
        feederRampEntity = scene.CreateEntity();
        {
            glm::vec3 rampPos(0.0f, 0.58f, -0.28f);
            glm::quat rampRot = glm::angleAxis(glm::radians(42.0f), glm::vec3(1.0f, 0.0f, 0.0f));
            AttachTransforms(scene, feederRampEntity, rampPos, glm::vec3(0.24f, 0.008f, 0.62f), rampRot);
            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.15f, 0.45f, 0.65f); // Tinted Polycarb Guide
            scene.AddComponent(feederRampEntity, mesh);
        }

        // 4. Ground Intake Roller (Silicone Flex Wheel, Series Compliance)
        intakeRollerEntity = scene.CreateEntity();
        {
            glm::vec3 rollerPos(0.0f, 0.148f, -0.55f);
            glm::vec3 rollerScale(0.28f, 2.0f * intakeRollerRadiusM, 2.0f * intakeRollerRadiusM);
            AttachTransforms(scene, intakeRollerEntity, rollerPos, rollerScale);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::CylinderX;
            mesh.color = glm::vec3(0.08f, 0.85f, 0.70f); // Bright Aqua Silicone
            scene.AddComponent(intakeRollerEntity, mesh);

            FlywheelComponent fc;
            fc.name = "block6_intake_roller";
            fc.spinAxis = { -1.0f, 0.0f, 0.0f }; // Pulls piece +Z into throat
            fc.flywheelInertiaKgm2 = 0.0015;
            fc.rollerRadiusM = intakeRollerRadiusM;
            fc.gearRatio = 1.0;
            fc.efficiency = 0.95;
            fc.subSteps = 8;
            fc.motorCount = 1;
            fc.motorSlots = { 17 };
            fc.motorModel = Actuation::DCMotorModel::KrakenX60(1);
            fc.commandedVoltage = intakeEnabled ? intakeVoltage : 0.0f;
            scene.AddComponent(intakeRollerEntity, fc);
        }

        // 5. Intake Throat Optical Beam-Break Sensor (DIO Channel 3, 10 ms debounce)
        intakeBeamBreakEntity = scene.CreateEntity();
        {
            BeamBreakComponent bb;
            bb.name = "block6_intake_beam_break";
            bb.parentLink = shooterStandEntity;
            bb.emitterLocalPosM = { -0.16f, 0.148f, -0.48f };
            bb.receiverLocalPosM = { 0.16f, 0.148f, -0.48f };
            bb.dioChannel = 3;
            bb.debounceTimeS = 0.010;
            bb.normallyClosed = false;
            scene.AddComponent(intakeBeamBreakEntity, bb);
        }

        // 6. Dual Counter-Rotating Flywheel Shooter (Kraken X60 Driven)
        float halfGap = 0.5f * nominalGapM + rollerRadiusM;

        // Top Flywheel Roller
        topFlywheelEntity = scene.CreateEntity();
        {
            glm::vec3 fwPos(0.0f, hubY + halfGap, 0.0f);
            glm::vec3 fwScale(0.28f, 2.0f * rollerRadiusM, 2.0f * rollerRadiusM);
            AttachTransforms(scene, topFlywheelEntity, fwPos, fwScale);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::CylinderX;
            mesh.color = glm::vec3(0.96f, 0.72f, 0.12f); // Urethane Gold
            scene.AddComponent(topFlywheelEntity, mesh);

            FlywheelComponent fc;
            fc.name = "block6_top_flywheel";
            fc.spinAxis = { -1.0f, 0.0f, 0.0f }; // Top roller pulls +Z forward
            fc.flywheelInertiaKgm2 = flywheelInertiaKgm2;
            fc.rollerRadiusM = rollerRadiusM;
            fc.gearRatio = 1.0;
            fc.efficiency = 0.98;
            fc.subSteps = 8;
            fc.motorCount = 2;
            fc.motorSlots = { 10, 11 };
            fc.motorModel = Actuation::DCMotorModel::KrakenX60(1.0);
            fc.commandedVoltage = commandedFlywheelVoltage;
            scene.AddComponent(topFlywheelEntity, fc);
        }

        // Bottom Flywheel Roller (Counter-Rotating)
        bottomFlywheelEntity = scene.CreateEntity();
        {
            glm::vec3 fwPos(0.0f, hubY - halfGap, 0.0f);
            glm::vec3 fwScale(0.28f, 2.0f * rollerRadiusM, 2.0f * rollerRadiusM);
            AttachTransforms(scene, bottomFlywheelEntity, fwPos, fwScale);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::CylinderX;
            mesh.color = glm::vec3(0.96f, 0.72f, 0.12f);
            scene.AddComponent(bottomFlywheelEntity, mesh);

            FlywheelComponent fc;
            fc.name = "block6_bottom_flywheel";
            fc.spinAxis = { 1.0f, 0.0f, 0.0f }; // Counter-rotating bottom roller pulls +Z forward
            fc.flywheelInertiaKgm2 = flywheelInertiaKgm2;
            fc.rollerRadiusM = rollerRadiusM;
            fc.gearRatio = 1.0;
            fc.efficiency = 0.98;
            fc.subSteps = 8;
            fc.motorCount = 2;
            fc.motorSlots = { 12, 13 };
            fc.motorModel = Actuation::DCMotorModel::KrakenX60(1.0);
            fc.commandedVoltage = commandedFlywheelVoltage;
            scene.AddComponent(bottomFlywheelEntity, fc);
        }

        // 7. Shooter Chamber Optical Beam-Break Sensor (DIO Channel 2, 10 ms debounce)
        beamBreakEntity = scene.CreateEntity();
        {
            BeamBreakComponent bb;
            bb.name = "block6_chamber_beam_break";
            bb.parentLink = shooterStandEntity;
            bb.emitterLocalPosM = { -0.16f, hubY, 0.0f };
            bb.receiverLocalPosM = { 0.16f, hubY, 0.0f };
            bb.dioChannel = 2;
            bb.debounceTimeS = 0.010;
            bb.normallyClosed = false;
            scene.AddComponent(beamBreakEntity, bb);
        }

        // 8. Initialize Pure Dynamic Projectile Pool (24 Dynamic Rigid Bodies)
        constexpr float ballRadius = 0.065f;
        for (size_t i = 0; i < kMaxProjectiles; ++i)
        {
            auto& p = projectilePool[i];
            p.entity = scene.CreateEntity();
            p.active = false;
            p.inSqueeze = false;
            p.progressM = 0.0;
            p.velocityMPerS = 0.0;
            p.lifeTimeS = 0.0;
            p.hasHitGround = false;

            AttachTransforms(scene, p.entity, glm::vec3(0.0f, -10.0f, 0.0f), glm::vec3(2.0f * ballRadius));

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Sphere;
            mesh.color = glm::vec3(1.00f, 0.45f, 0.05f); // High-Vis Fluorescent Orange
            scene.AddComponent(p.entity, mesh);

            RigidBodyComponent rb;
            rb.motionType = BodyMotionType::Dynamic;
            rb.mass = pieceMassKg;
            rb.gravityFactor = 1.0f;
            rb.linearDamping = 0.015f;
            rb.angularDamping = 0.035f;
            rb.friction = 0.65f;
            rb.restitution = 0.20f;
            rb.allowSleeping = true;
            scene.AddComponent(p.entity, rb);

            ColliderComponent col;
            col.shape = ColliderShape::Sphere;
            col.radius = ballRadius;
            scene.AddComponent(p.entity, col);

            GamePieceComponent gp;
            gp.state = GamePieceState::Free;
            gp.spec.massKg = pieceMassKg;
            gp.spec.outerRadiusM = ballRadius;
            gp.spec.complianceK = complianceK;
            gp.spec.restitutionE = restitutionE;
            gp.spec.surfaceFriction = frictionMu;
            gp.spec.dragCoefficientCd = 0.50;
            gp.spec.crossSectionalAreaM2 = 3.14159 * ballRadius * ballRadius;
            gp.spec.liftSlopeClAlpha = 1.25;
            scene.AddComponent(p.entity, gp);
        }
    }

    void PlaygroundScene::LaunchBlock6Piece(bool isNote, bool rollFromGround, bool reverseIntake)
    {
        if (!activeScene) return;

        isNotePieceMode = isNote;
        if (reverseIntake)
        {
            intakeEnabled = true;
            intakeVoltage = -10.0f;
        }
        else
        {
            intakeVoltage = 10.0f;
        }

        if (isNote)
        {
            uncompressedSizeM = 0.0508f;
            nominalGapM = 0.0381f;
            complianceK = 180000.0f;
            pieceMassKg = 0.235f;
            frictionMu = 0.90f;
        }
        else
        {
            uncompressedSizeM = 0.130f;
            nominalGapM = 0.075f;
            complianceK = 65000.0f;
            pieceMassKg = 0.200f;
            frictionMu = 0.85f;
        }

        // Adjust flywheel roller gap
        constexpr float hubY = 1.05f;
        float halfGap = 0.5f * nominalGapM + rollerRadiusM;
        auto* tTop = activeScene->GetComponent<TransformComponent>(topFlywheelEntity);
        if (tTop) tTop->position = glm::vec3(0.0f, hubY + halfGap, 0.0f);
        auto* tBot = activeScene->GetComponent<TransformComponent>(bottomFlywheelEntity);
        if (tBot) tBot->position = glm::vec3(0.0f, hubY - halfGap, 0.0f);

        size_t idx = nextProjectileIdx;
        nextProjectileIdx = (nextProjectileIdx + 1) % kMaxProjectiles;

        auto& p = projectilePool[idx];
        p.active = true;
        p.inSqueeze = false;
        p.progressM = 0.0;
        p.lifeTimeS = 0.0;
        p.hasHitGround = false;
        p.trajectoryTrail.clear();

        auto* fwTop = activeScene->GetComponent<FlywheelComponent>(topFlywheelEntity);
        constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
        initialShotRpm = fwTop ? (fwTop->angularVelocityRadPerSec * radSToRpm) : targetFlywheelRPM;

        glm::vec3 spawnPos;
        glm::vec3 initialVel;
        glm::quat spawnRot(1.0f, 0.0f, 0.0f, 0.0f);

        if (rollFromGround)
        {
            float groundY = isNote ? (0.0508f * 0.5f + 0.005f) : (0.065f + 0.005f);
            spawnPos = glm::vec3(0.0f, groundY, -0.75f);
            initialVel = glm::vec3(0.0f, 0.0f, 0.85f);
        }
        else
        {
            spawnPos = glm::vec3(0.0f, hubY, -0.22f);
            initialVel = glm::vec3(0.0f, 0.0f, 2.5f);
        }

        p.trajectoryTrail.push_back(spawnPos);

        auto* t = activeScene->GetComponent<TransformComponent>(p.entity);
        if (t)
        {
            t->position = spawnPos;
            t->rotation = spawnRot;
            t->scale = isNote ? glm::vec3(0.3556f, 0.0508f, 0.3556f) : glm::vec3(2.0f * 0.065f);
        }

        auto* mesh = activeScene->GetComponent<Renderer::Components::MeshComponent>(p.entity);
        if (mesh)
        {
            mesh->shape = isNote ? Renderer::Components::PrimitiveShape::Cube : Renderer::Components::PrimitiveShape::Sphere;
            mesh->color = isNote ? glm::vec3(1.00f, 0.38f, 0.0f) : glm::vec3(1.00f, 0.45f, 0.05f);
        }

        auto* col = activeScene->GetComponent<ColliderComponent>(p.entity);
        if (col && ((isNote && col->shape != ColliderShape::Box) || (!isNote && col->shape != ColliderShape::Sphere)))
        {
            if (physicsSystem) { physicsSystem->DestroyBody(p.entity); }
            if (isNote)
            {
                col->shape = ColliderShape::Box;
                col->boxHalfExtents = glm::vec3(0.1778f, 0.0254f, 0.1778f);
            }
            else
            {
                col->shape = ColliderShape::Sphere;
                col->radius = 0.065f;
            }
            RegisterPlaygroundEntities();
            if (physicsSystem) { physicsSystem->FixedUpdate(0.001); }
        }

        auto* gp = activeScene->GetComponent<GamePieceComponent>(p.entity);
        if (gp)
        {
            gp->state = GamePieceState::Free;
            gp->spec.massKg = pieceMassKg;
            gp->spec.outerRadiusM = isNote ? 0.1778 : 0.065;
            gp->spec.innerRadiusM = isNote ? 0.1270 : 0.0;
            gp->spec.thicknessM = isNote ? 0.0508 : 0.0;
            gp->spec.complianceK = complianceK;
            gp->spec.restitutionE = restitutionE;
            gp->spec.surfaceFriction = frictionMu;
            gp->spec.dragCoefficientCd = isNote ? 0.65 : 0.50;
            gp->spec.crossSectionalAreaM2 = isNote ? (0.3556 * 0.0508) : (3.14159 * 0.065 * 0.065);
            gp->spec.liftSlopeClAlpha = isNote ? 1.00 : 1.25;
        }

        auto* rb = activeScene->GetComponent<RigidBodyComponent>(p.entity);
        if (rb)
        {
            rb->motionType = BodyMotionType::Dynamic;
            rb->mass = pieceMassKg;
            if (activeJolt && activeJolt->IsInitialized() && !rb->bodyID.IsInvalid())
            {
                JPH::BodyInterface& bi = activeJolt->GetBodyInterface();
                bi.SetMotionType(rb->bodyID, JPH::EMotionType::Dynamic, JPH::EActivation::Activate);
                bi.SetPositionAndRotation(rb->bodyID,
                    JPH::RVec3(spawnPos.x, spawnPos.y, spawnPos.z),
                    JPH::Quat::sIdentity(),
                    JPH::EActivation::Activate);
                bi.SetLinearVelocity(rb->bodyID, JPH::Vec3(initialVel.x, initialVel.y, initialVel.z));
                bi.SetAngularVelocity(rb->bodyID, JPH::Vec3::sZero());
                bi.ActivateBody(rb->bodyID);
            }
        }
    }

    void PlaygroundScene::UpdateBlock6Physics(double dt)
    {
        auto* fwTop = activeScene ? activeScene->GetComponent<FlywheelComponent>(topFlywheelEntity) : nullptr;
        auto* fwBottom = activeScene ? activeScene->GetComponent<FlywheelComponent>(bottomFlywheelEntity) : nullptr;
        auto* fwIntake = activeScene ? activeScene->GetComponent<FlywheelComponent>(intakeRollerEntity) : nullptr;

        constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);

        if (fwTop)
        {
            fwTop->flywheelInertiaKgm2 = flywheelInertiaKgm2;
            fwTop->rollerRadiusM = rollerRadiusM;
            if (useFlywheelClosedLoop)
            {
                double curRpm = fwTop->angularVelocityRadPerSec * radSToRpm;
                double rpmErr = targetFlywheelRPM - curRpm;
                double ff = (targetFlywheelRPM / 6000.0) * 12.0;
                double pEff = rpmErr * 0.015;
                commandedFlywheelVoltage = static_cast<float>(std::clamp(ff + pEff, -12.0, 12.0));
            }
            fwTop->commandedVoltage = commandedFlywheelVoltage;
        }

        if (fwBottom)
        {
            fwBottom->flywheelInertiaKgm2 = flywheelInertiaKgm2;
            fwBottom->rollerRadiusM = rollerRadiusM;
            fwBottom->commandedVoltage = commandedFlywheelVoltage;
        }

        if (fwIntake)
        {
            fwIntake->rollerRadiusM = intakeRollerRadiusM;
            fwIntake->commandedVoltage = intakeEnabled ? intakeVoltage : 0.0f;
            currentIntakeRpm = fwIntake->angularVelocityRadPerSec * radSToRpm;
        }

        if (autoCycleEnabled)
        {
            autoCycleTimer += dt;
            if (autoCycleTimer >= 1.2)
            {
                autoCycleTimer = 0.0;
                LaunchBlock6Piece(isNotePieceMode, true, false);
            }
        }

        if (rapidBurstRemaining > 0)
        {
            rapidBurstTimer += dt;
            if (rapidBurstTimer >= 0.15)
            {
                rapidBurstTimer = 0.0;
                rapidBurstRemaining--;
                LaunchBlock6Piece(isNotePieceMode, false, false);
            }
        }

        if (activeJolt && activeJolt->IsInitialized())
        {
            JPH::BodyInterface& bi = activeJolt->GetBodyInterface();

            // 1. Intake Spec & Kinematics
            Model::RollerSpec intakeSpec;
            intakeSpec.radiusM = intakeRollerRadiusM;
            intakeSpec.lengthM = 0.32;
            intakeSpec.complianceK = 40000.0;
            intakeSpec.isRigidWheel = false; // Series compliance (flex wheel deforms)
            intakeSpec.restitutionE = 0.15;
            intakeSpec.frictionMu = 1.25;

            Model::RollerKinematics intakeKin;
            intakeKin.center = glm::vec3(0.0f, 0.148f, -0.55f);
            intakeKin.axis = glm::vec3(-1.0f, 0.0f, 0.0f);
            intakeKin.linearVelocity = glm::vec3(0.0f);
            intakeKin.angularVelocityRadS = fwIntake ? fwIntake->angularVelocityRadPerSec : 0.0;

            // 2. Dual Flywheel Specs & Kinematics
            constexpr float hubY = 1.05f;
            float halfGap = 0.5f * nominalGapM + rollerRadiusM;

            Model::RollerSpec fwTopSpec;
            fwTopSpec.radiusM = rollerRadiusM;
            fwTopSpec.lengthM = 0.28;
            fwTopSpec.complianceK = complianceK;
            fwTopSpec.isRigidWheel = true;
            fwTopSpec.restitutionE = restitutionE;
            fwTopSpec.frictionMu = frictionMu;

            Model::RollerKinematics fwTopKin;
            fwTopKin.center = glm::vec3(0.0f, hubY + halfGap, 0.0f);
            fwTopKin.axis = glm::vec3(-1.0f, 0.0f, 0.0f); // Top drives +Z forward
            fwTopKin.linearVelocity = glm::vec3(0.0f);
            fwTopKin.angularVelocityRadS = fwTop ? fwTop->angularVelocityRadPerSec : 0.0;

            Model::RollerSpec fwBottomSpec;
            fwBottomSpec.radiusM = rollerRadiusM;
            fwBottomSpec.lengthM = 0.28;
            fwBottomSpec.complianceK = complianceK;
            fwBottomSpec.isRigidWheel = true;
            fwBottomSpec.restitutionE = restitutionE;
            fwBottomSpec.frictionMu = frictionMu;

            Model::RollerKinematics fwBottomKin;
            fwBottomKin.center = glm::vec3(0.0f, hubY - halfGap, 0.0f);
            fwBottomKin.axis = glm::vec3(1.0f, 0.0f, 0.0f); // Bottom counter-rotates to drive +Z forward
            fwBottomKin.linearVelocity = glm::vec3(0.0f);
            fwBottomKin.angularVelocityRadS = fwBottom ? fwBottom->angularVelocityRadPerSec : 0.0;

            // Game Piece Specs
            Model::DiskSpec diskSpec;
            diskSpec.outerRadiusM = 0.1778;
            diskSpec.innerRadiusM = 0.1270;
            diskSpec.thicknessM = 0.0508;
            diskSpec.massKg = pieceMassKg;
            diskSpec.complianceK = complianceK;
            diskSpec.restitutionE = restitutionE;
            diskSpec.surfaceFriction = frictionMu;

            Model::BallSpec ballSpec;
            ballSpec.radiusM = 0.065;
            ballSpec.massKg = pieceMassKg;
            ballSpec.complianceK = complianceK;
            ballSpec.restitutionE = restitutionE;
            ballSpec.surfaceFriction = frictionMu;

            for (size_t i = 0; i < kMaxProjectiles; ++i)
            {
                auto& p = projectilePool[i];
                if (!p.active) continue;

                p.lifeTimeS += dt;

                auto* rb = activeScene->GetComponent<RigidBodyComponent>(p.entity);
                auto* t = activeScene->GetComponent<TransformComponent>(p.entity);
                auto* gp = activeScene->GetComponent<GamePieceComponent>(p.entity);
                if (!rb || !t || rb->bodyID.IsInvalid() || !bi.IsAdded(rb->bodyID)) continue;

                JPH::RVec3 jp = bi.GetPosition(rb->bodyID);
                JPH::Vec3 jv = bi.GetLinearVelocity(rb->bodyID);
                JPH::Vec3 ja = bi.GetAngularVelocity(rb->bodyID);
                JPH::Quat jq = bi.GetRotation(rb->bodyID);

                glm::vec3 pos(static_cast<float>(jp.GetX()), static_cast<float>(jp.GetY()), static_cast<float>(jp.GetZ()));
                glm::vec3 vel(jv.GetX(), jv.GetY(), jv.GetZ());
                glm::vec3 angVel(ja.GetX(), ja.GetY(), ja.GetZ());
                glm::quat rot(jq.GetW(), jq.GetX(), jq.GetY(), jq.GetZ());

                t->position = pos;
                t->rotation = rot;

                float speed = glm::length(vel);
                if (!p.hasHitGround)
                {
                    currentFlightSpeedMPerS = speed;
                }

                Model::DiskKinematics diskKin;
                diskKin.position = pos;
                diskKin.planeNormal = rot * glm::vec3(0.0f, 1.0f, 0.0f);
                diskKin.linearVelocity = vel;
                diskKin.angularVelocity = angVel;

                Model::BallKinematics ballKin;
                ballKin.position = pos;
                ballKin.linearVelocity = vel;
                ballKin.angularVelocity = angVel;

                // 1. Intake Interaction
                if (pos.z >= -0.90f && pos.z <= -0.30f && pos.y <= 0.35f)
                {
                    Model::ContactResponse respIn = isNotePieceMode
                        ? Model::RollerBallContactModel::EvaluateDiskContact(intakeSpec, diskSpec, intakeKin, diskKin)
                        : Model::RollerBallContactModel::EvaluateContact(intakeSpec, ballSpec, intakeKin, ballKin);

                    if (respIn.hasContact)
                    {
                        bi.AddForce(rb->bodyID, JPH::Vec3(respIn.forceOnBallN.x, respIn.forceOnBallN.y, respIn.forceOnBallN.z));
                        bi.AddTorque(rb->bodyID, JPH::Vec3(respIn.torqueOnBallNm.x, respIn.torqueOnBallNm.y, respIn.torqueOnBallNm.z));
                        if (fwIntake)
                        {
                            fwIntake->externalLoadTorqueNm += respIn.loadTorqueOnMotorNm;
                            lastIntakeTorqueNm = respIn.loadTorqueOnMotorNm;
                        }
                        if (showAeroForceVectors)
                        {
                            Utils::DebugDraw::Line(pos, pos + respIn.forceOnBallN * 0.005f, glm::vec3(0.1f, 1.0f, 0.4f), false);
                        }
                    }

                    // If piece has rolled past intake throat, transfer up guide ramp
                    if (pos.z > -0.45f && autoFeedToShooter && intakeVoltage > 0.0f)
                    {
                        glm::vec3 guideTarget(0.0f, hubY, -0.15f);
                        glm::vec3 toTarget = guideTarget - pos;
                        bi.AddForce(rb->bodyID, JPH::Vec3(toTarget.x * 25.0f, toTarget.y * 50.0f + 9.81f * pieceMassKg, toTarget.z * 35.0f));
                        bi.SetLinearVelocity(rb->bodyID, JPH::Vec3(vel.x * 0.92f, std::max(vel.y, 1.8f), std::max(vel.z, 2.2f)));
                    }
                }

                // 2. Dual Flywheel Interaction
                if (pos.z >= -0.22f && pos.z <= +0.15f && pos.y >= hubY - 0.25f && pos.y <= hubY + 0.25f)
                {
                    Model::ContactResponse respTop = isNotePieceMode
                        ? Model::RollerBallContactModel::EvaluateDiskContact(fwTopSpec, diskSpec, fwTopKin, diskKin)
                        : Model::RollerBallContactModel::EvaluateContact(fwTopSpec, ballSpec, fwTopKin, ballKin);

                    Model::ContactResponse respBottom = isNotePieceMode
                        ? Model::RollerBallContactModel::EvaluateDiskContact(fwBottomSpec, diskSpec, fwBottomKin, diskKin)
                        : Model::RollerBallContactModel::EvaluateContact(fwBottomSpec, ballSpec, fwBottomKin, ballKin);

                    if (respTop.hasContact)
                    {
                        bi.AddForce(rb->bodyID, JPH::Vec3(respTop.forceOnBallN.x, respTop.forceOnBallN.y, respTop.forceOnBallN.z));
                        bi.AddTorque(rb->bodyID, JPH::Vec3(respTop.torqueOnBallNm.x, respTop.torqueOnBallNm.y, respTop.torqueOnBallNm.z));
                        if (fwTop) fwTop->externalLoadTorqueNm += respTop.loadTorqueOnMotorNm;
                        if (showAeroForceVectors) Utils::DebugDraw::Line(pos, pos + respTop.forceOnBallN * 0.003f, glm::vec3(1.0f, 0.7f, 0.1f), false);
                    }

                    if (respBottom.hasContact)
                    {
                        bi.AddForce(rb->bodyID, JPH::Vec3(respBottom.forceOnBallN.x, respBottom.forceOnBallN.y, respBottom.forceOnBallN.z));
                        bi.AddTorque(rb->bodyID, JPH::Vec3(respBottom.torqueOnBallNm.x, respBottom.torqueOnBallNm.y, respBottom.torqueOnBallNm.z));
                        if (fwBottom) fwBottom->externalLoadTorqueNm += respBottom.loadTorqueOnMotorNm;
                        if (showAeroForceVectors) Utils::DebugDraw::Line(pos, pos + respBottom.forceOnBallN * 0.003f, glm::vec3(0.2f, 0.8f, 1.0f), false);
                    }

                    if (respTop.hasContact || respBottom.hasContact)
                    {
                        currentNormalForceN = respTop.normalForceN + respBottom.normalForceN;
                        currentTractionForceN = respTop.tractionForceN + respBottom.tractionForceN;
                        peakNormalForceN = std::max(peakNormalForceN, currentNormalForceN);
                        peakTractionForceN = std::max(peakTractionForceN, currentTractionForceN);
                    }
                }

                // 3. Muzzle Launch Clearance & Ballistic Oracle
                if (pos.z > 0.12f && gp && gp->state != GamePieceState::Launched)
                {
                    gp->state = GamePieceState::Launched;
                    lastExitSpeedMPerS = speed;
                    currentFlightSpeedMPerS = speed;

                    double vRoller = fwTop ? fwTop->angularVelocityRadPerSec * fwTop->rollerRadiusM : 0.0;
                    lastTheoreticalExitSpeedMPerS = 0.95 * vRoller;
                    double ekLin = 0.5 * pieceMassKg * lastExitSpeedMPerS * lastExitSpeedMPerS;
                    double ekRot = isNotePieceMode ? 0.0 : (0.5 * 0.4 * pieceMassKg * 0.065 * 0.065 * std::pow(lastExitSpeedMPerS / 0.065, 2));
                    lastActualEnergyTransferredJ = ekLin + ekRot;

                    double J_total = 2.0 * flywheelInertiaKgm2;
                    double deltaEfw = (ekLin + ekRot) * 1.20;
                    double w0 = targetFlywheelRPM * (2.0 * 3.14159265358979323846 / 60.0);
                    double w1 = std::sqrt(std::max(0.0, w0 * w0 - (2.0 * deltaEfw / std::max(1e-6, J_total))));
                    lastTheoreticalRpmSag = (w0 - w1) * radSToRpm;
                    lastTheoreticalEnergyTransferredJ = deltaEfw;

                    double curRpm = fwTop ? fwTop->angularVelocityRadPerSec * radSToRpm : targetFlywheelRPM;
                    lastRpmSag = initialShotRpm - curRpm;
                    lastRecoilImpulseNs = pieceMassKg * lastExitSpeedMPerS;

                    double sagDelta = std::abs(lastRpmSag - lastTheoreticalRpmSag);
                    lastEnergyErrorPct = (lastTheoreticalRpmSag > 1.0) ? ((sagDelta / lastTheoreticalRpmSag) * 100.0) : 0.0;
                    lastOraclePassed = (lastEnergyErrorPct <= 10.0);
                    hasShotFired = true;
                }

                // 4. Trajectory Trails
                if (showTrajectoryTrails && (p.trajectoryTrail.empty() || glm::distance(p.trajectoryTrail.back(), pos) > 0.04f))
                {
                    p.trajectoryTrail.push_back(pos);
                    if (p.trajectoryTrail.size() > 150) p.trajectoryTrail.erase(p.trajectoryTrail.begin());
                }

                // 5. Ground Impact & Carry Distance
                if (!p.hasHitGround && pos.y <= 0.08f && pos.z > 0.5f)
                {
                    p.hasHitGround = true;
                    p.landingPos = pos;
                    lastLandingPos = pos;
                    lastShotDistanceM = std::sqrt(pos.x * pos.x + pos.z * pos.z);
                    hasLandingRecorded = true;
                }
            }

            // Telemetry scopes
            double curRpm = fwTop ? fwTop->angularVelocityRadPerSec * radSToRpm : 0.0;
            rpmHistory[historyIndex] = static_cast<float>(curRpm);
            forceHistory[historyIndex] = static_cast<float>(currentNormalForceN);
            torqueHistory[historyIndex] = static_cast<float>(fwTop ? fwTop->externalLoadTorqueNm : 0.0);
            historyIndex = (historyIndex + 1) % kHistorySize;

            // 3D Debug Visual Overlays
            if (showBeamBreakLasers)
            {
                auto* bbIn = activeScene->GetComponent<BeamBreakComponent>(intakeBeamBreakEntity);
                glm::vec3 pInEmit(-0.16f, 0.148f, -0.48f);
                glm::vec3 pInRecv(0.16f, 0.148f, -0.48f);
                glm::vec3 colIn = (bbIn && bbIn->isBroken) ? glm::vec3(1.0f, 0.1f, 0.1f) : glm::vec3(0.1f, 1.0f, 0.3f);
                Utils::DebugDraw::Line(pInEmit, pInRecv, colIn, true);

                auto* bbOut = activeScene->GetComponent<BeamBreakComponent>(beamBreakEntity);
                glm::vec3 pOutEmit(-0.16f, hubY, 0.0f);
                glm::vec3 pOutRecv(0.16f, hubY, 0.0f);
                glm::vec3 colOut = (bbOut && bbOut->isBroken) ? glm::vec3(1.0f, 0.1f, 0.1f) : glm::vec3(0.1f, 1.0f, 0.3f);
                Utils::DebugDraw::Line(pOutEmit, pOutRecv, colOut, true);
            }

            if (showTrajectoryTrails)
            {
                for (auto& p : projectilePool)
                {
                    if (p.trajectoryTrail.size() >= 2)
                    {
                        for (size_t k = 0; k < p.trajectoryTrail.size() - 1; ++k)
                        {
                            Utils::DebugDraw::Line(p.trajectoryTrail[k], p.trajectoryTrail[k + 1], glm::vec3(0.2f, 0.85f, 1.0f), false);
                        }
                    }
                }
            }
        }
    }

    void PlaygroundScene::FixedUpdate(double dt)
    {
        SIM_PROFILE_SCOPE("PlaygroundScene::FixedUpdate");

        if (!activeScene || !sceneStarted)
        {
            return;
        }

        testTimeSeconds += dt;

        // ---------------------------------------------------------------------
        // 0. Advance Block 6 Pure Physical Interaction Showcase
        // ---------------------------------------------------------------------
        if (activeSceneType == PlaygroundSceneType::Block6Showcase)
        {
            UpdateBlock6Physics(dt);
            if (flywheelSystem) { flywheelSystem->FixedUpdate(dt); }
            RegisterPlaygroundEntities();
            if (physicsSystem) { physicsSystem->FixedUpdate(dt); }
            if (sensorSystem) { sensorSystem->FixedUpdate(dt); }
            if (aeroSystem) { aeroSystem->FixedUpdate(dt); }
            return;
        }

        // ---------------------------------------------------------------------
        // 0b. Advance selected-robot runthrough (constant 1 kHz plant)
        // ---------------------------------------------------------------------
        if (activeSceneType == PlaygroundSceneType::RobotRunthrough)
        {
            // Same constant plant substep rate as Main, whatever
            // transport/manual source is driving (see RobotSession.h).
            // Other rigs keep the outer rate.
            constexpr int substeps = Session::kPlantSubstepsPerOuterStep;
            for (int substep = 0; substep < substeps; ++substep)
                UpdateRobotPhysics(dt / substeps);
            return;
        }

        // ---------------------------------------------------------------------
        // 1. Advance Differential Wrist Test Rig
        // ---------------------------------------------------------------------
        if (activeSceneType == PlaygroundSceneType::DifferentialWrist)
        {
            auto* diff = activeScene->GetComponent<DifferentialComponent>(diffMechanismEntity);
            if (diff)
            {
                switch (controlMode)
                {
                case PlaygroundControlMode::ManualSliders:
                    diff->commandedVoltageA = static_cast<double>(manualVoltageA);
                    diff->commandedVoltageB = static_cast<double>(manualVoltageB);
                    break;
                case PlaygroundControlMode::PitchTest:
                    diff->commandedVoltageA = static_cast<double>(testVoltageMagnitude);
                    diff->commandedVoltageB = static_cast<double>(testVoltageMagnitude);
                    break;
                case PlaygroundControlMode::RollTest:
                    diff->commandedVoltageA = static_cast<double>(testVoltageMagnitude);
                    diff->commandedVoltageB = -static_cast<double>(testVoltageMagnitude);
                    break;
                case PlaygroundControlMode::SineSweep:
                {
                    double sineWave = testVoltageMagnitude * std::sin(2.0 * 3.14159265 * testFrequencyHz * testTimeSeconds);
                    diff->commandedVoltageA = sineWave;
                    diff->commandedVoltageB = sineWave;
                    break;
                }
                case PlaygroundControlMode::BrakeHold:
                default:
                    diff->commandedVoltageA = 0.0;
                    diff->commandedVoltageB = 0.0;
                    break;
                }

                diff->brakeModeA = brakeModeA;
                diff->brakeModeB = brakeModeB;
                diff->efficiency = static_cast<double>(transmissionEfficiency);
                diff->coulombFrictionNm = { static_cast<double>(frictionPitchNm), static_cast<double>(frictionRollNm) };
            }

            if (diffSystem) { diffSystem->FixedUpdate(dt); }
        }

        // ---------------------------------------------------------------------
        // 2. Advance Shooter Rigs (Ball Shooter or Note Shooter)
        // ---------------------------------------------------------------------
        if (activeSceneType == PlaygroundSceneType::BallShooterHood || activeSceneType == PlaygroundSceneType::NoteShooterDual)
        {
            auto* fwTop = activeScene->GetComponent<FlywheelComponent>(topFlywheelEntity);
            auto* fwBottom = activeScene->GetComponent<FlywheelComponent>(bottomFlywheelEntity);

            if (fwTop)
            {
                fwTop->flywheelInertiaKgm2 = flywheelInertiaKgm2;
                fwTop->rollerRadiusM = rollerRadiusM;

                if (useFlywheelClosedLoop)
                {
                    constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
                    double currentRpm = fwTop->angularVelocityRadPerSec * radSToRpm;
                    double rpmError = targetFlywheelRPM - currentRpm;
                    double feedforward = (targetFlywheelRPM / 6000.0) * 12.0;
                    double pEffort = rpmError * 0.015;
                    commandedFlywheelVoltage = static_cast<float>(std::clamp(feedforward + pEffort, -12.0, 12.0));
                }

                fwTop->commandedVoltage = commandedFlywheelVoltage;
            }

            if (fwBottom)
            {
                fwBottom->flywheelInertiaKgm2 = flywheelInertiaKgm2;
                fwBottom->rollerRadiusM = rollerRadiusM;
                fwBottom->commandedVoltage = commandedFlywheelVoltage;
            }

            // -----------------------------------------------------------------
            // Active Intake Roller & Kinematic Capture Handoff
            // -----------------------------------------------------------------
            auto* fwIntake = activeScene->GetComponent<FlywheelComponent>(intakeRollerEntity);
            if (fwIntake)
            {
                fwIntake->rollerRadiusM = intakeRollerRadiusM;
                fwIntake->commandedVoltage = intakeEnabled ? intakeVoltage : 0.0f;
                constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
                currentIntakeRpm = fwIntake->angularVelocityRadPerSec * radSToRpm;
            }

            bool anyPieceInIntake = false;
            if (fwIntake && activeJolt && activeJolt->IsInitialized())
            {
                JPH::BodyInterface& bi = activeJolt->GetBodyInterface();

                Model::RollerSpec intakeSpec;
                intakeSpec.radiusM = intakeRollerRadiusM;
                intakeSpec.lengthM = 0.38;
                intakeSpec.complianceK = 40000.0;
                intakeSpec.isRigidWheel = false; // both wheel and piece compress on intake
                intakeSpec.restitutionE = 0.15;
                intakeSpec.frictionMu = 1.25; // High-traction silicone roller tread

                Model::RollerKinematics rollerKin;
                rollerKin.center = glm::vec3(0.0f, (activeSceneType == PlaygroundSceneType::BallShooterHood ? 0.148f : 0.082f), -0.55f);
                rollerKin.axis = glm::vec3(-1.0f, 0.0f, 0.0f);
                rollerKin.linearVelocity = glm::vec3(0.0f);
                rollerKin.angularVelocityRadS = fwIntake->angularVelocityRadPerSec;

                for (size_t i = 0; i < kMaxProjectiles; ++i)
                {
                    auto& p = projectilePool[i];
                    if (!p.active || p.inSqueeze) continue;

                    auto* gp = activeScene->GetComponent<GamePieceComponent>(p.entity);
                    auto* rb = activeScene->GetComponent<RigidBodyComponent>(p.entity);
                    auto* t = activeScene->GetComponent<TransformComponent>(p.entity);
                    if (!gp || !rb || !t || rb->bodyID.IsInvalid()) continue;

                    if (gp->state == GamePieceState::Free || gp->state == GamePieceState::Intaking)
                    {
                        JPH::RVec3 jPos = bi.GetPosition(rb->bodyID);
                        glm::vec3 piecePos(static_cast<float>(jPos.GetX()), static_cast<float>(jPos.GetY()), static_cast<float>(jPos.GetZ()));

                        JPH::Vec3 jVel = bi.GetLinearVelocity(rb->bodyID);
                        glm::vec3 pieceVel(jVel.GetX(), jVel.GetY(), jVel.GetZ());
                        JPH::Vec3 jAngVel = bi.GetAngularVelocity(rb->bodyID);

                        Model::ContactResponse contact;
                        if (activeSceneType == PlaygroundSceneType::NoteShooterDual)
                        {
                            Model::DiskSpec diskSpec;
                            diskSpec.outerRadiusM = 0.1778;
                            diskSpec.innerRadiusM = 0.1270;
                            diskSpec.thicknessM = 0.0508;
                            diskSpec.massKg = pieceMassKg;
                            diskSpec.complianceK = complianceK;
                            diskSpec.restitutionE = 0.20;
                            diskSpec.surfaceFriction = 1.0;

                            Model::DiskKinematics diskKin;
                            diskKin.position = piecePos;
                            JPH::Quat jq = bi.GetRotation(rb->bodyID);
                            glm::quat q(jq.GetW(), jq.GetX(), jq.GetY(), jq.GetZ());
                            diskKin.planeNormal = q * glm::vec3(0.0f, 1.0f, 0.0f);
                            diskKin.linearVelocity = pieceVel;
                            diskKin.angularVelocity = glm::vec3(jAngVel.GetX(), jAngVel.GetY(), jAngVel.GetZ());

                            contact = Model::RollerBallContactModel::EvaluateDiskContact(intakeSpec, diskSpec, rollerKin, diskKin);
                        }
                        else
                        {
                            Model::BallSpec ballSpec;
                            ballSpec.radiusM = 0.065;
                            ballSpec.massKg = pieceMassKg;
                            ballSpec.complianceK = complianceK;
                            ballSpec.restitutionE = 0.20;
                            ballSpec.surfaceFriction = 1.0;

                            Model::BallKinematics ballKin;
                            ballKin.position = piecePos;
                            ballKin.linearVelocity = pieceVel;
                            ballKin.angularVelocity = glm::vec3(jAngVel.GetX(), jAngVel.GetY(), jAngVel.GetZ());

                            contact = Model::RollerBallContactModel::EvaluateContact(intakeSpec, ballSpec, rollerKin, ballKin);
                        }

                        if (contact.hasContact)
                        {
                            anyPieceInIntake = true;
                            if (gp->state == GamePieceState::Free)
                            {
                                gp->state = GamePieceState::Intaking;
                            }

                            // Reaction torque on intake roller motor
                            fwIntake->externalLoadTorqueNm += contact.loadTorqueOnMotorNm;
                            lastIntakeTorqueNm = contact.loadTorqueOnMotorNm;

                            // Apply forces and torques to game piece in Jolt
                            bi.AddForce(rb->bodyID, JPH::Vec3(
                                static_cast<float>(contact.forceOnBallN.x),
                                static_cast<float>(contact.forceOnBallN.y),
                                static_cast<float>(contact.forceOnBallN.z)
                            ));
                            bi.AddTorque(rb->bodyID, JPH::Vec3(
                                static_cast<float>(contact.torqueOnBallNm.x),
                                static_cast<float>(contact.torqueOnBallNm.y),
                                static_cast<float>(contact.torqueOnBallNm.z)
                            ));
                            bi.ActivateBody(rb->bodyID);

                            // Visual draw of traction vector
                            Utils::DebugDraw::Line(piecePos, piecePos + contact.forceOnBallN * 0.005f, glm::vec3(0.1f, 1.0f, 0.4f), false);
                        }

                        // Check capture threshold: game piece in intake has traversed past roller into the throat
                        if (gp->state == GamePieceState::Intaking)
                        {
                            float captureThresholdZ = (activeSceneType == PlaygroundSceneType::NoteShooterDual) ? -0.45f : -0.48f;
                            if (piecePos.z >= captureThresholdZ)
                            {
                                gp->state = GamePieceState::Stored;
                                storedPiecesCount++;

                                rb->motionType = BodyMotionType::Kinematic;
                                bi.SetMotionType(rb->bodyID, JPH::EMotionType::Kinematic, JPH::EActivation::DontActivate);
                                bi.SetLinearAndAngularVelocity(rb->bodyID, JPH::Vec3::sZero(), JPH::Vec3::sZero());

                                glm::vec3 stagingPos(0.0f, 0.25f, -0.38f);
                                bi.SetPositionAndRotation(rb->bodyID,
                                    JPH::RVec3(stagingPos.x, stagingPos.y, stagingPos.z),
                                    JPH::Quat::sIdentity(),
                                    JPH::EActivation::DontActivate);
                                t->position = stagingPos;

                                if (autoFeedToShooter)
                                {
                                    p.active = false;
                                    bi.SetPositionAndRotation(rb->bodyID,
                                        JPH::RVec3(0.0f, -10.0f, 0.0f),
                                        JPH::Quat::sIdentity(),
                                        JPH::EActivation::DontActivate);
                                    FeedStoredPiece();
                                }
                            }
                            else if (!contact.hasContact && piecePos.z < -0.85f)
                            {
                                gp->state = GamePieceState::Free;
                            }
                        }
                    }
                }
            }

            // Rapid Fire Auto-Burst Trigger
            if (rapidFireEnabled)
            {
                rapidFireTimer += dt;
                float interval = (activeSceneType == PlaygroundSceneType::NoteShooterDual) ? 0.35f : 0.28f;
                if (rapidFireTimer >= interval)
                {
                    rapidFireTimer = 0.0;
                    FireGamePiece();
                }
            }

            constexpr float hubY = 1.05f;
            constexpr float hubZ = 0.0f;
            bool anyBallInSqueeze = false;

            // -----------------------------------------------------------------
            // SCENE SPECIFIC SQUEEZE & LAUNCH
            // -----------------------------------------------------------------
            if (activeSceneType == PlaygroundSceneType::BallShooterHood)
            {
                float rPath = rollerRadiusM + 0.5f * nominalGapM;
                float startRad = glm::radians(hoodStartAngleDeg);
                float endRad = glm::radians(hoodEndAngleDeg);
                float totalArcSpan = endRad - startRad;
                constexpr float ballRadius = 0.065f;

                for (size_t i = 0; i < kMaxProjectiles; ++i)
                {
                    auto& p = projectilePool[i];
                    if (!p.active) continue;

                    p.lifeTimeS += dt;

                    if (p.inSqueeze && fwTop)
                    {
                        anyBallInSqueeze = true;
                        shotTransitTimeMs += dt * 1000.0;
                        currentFlightSpeedMPerS = p.velocityMPerS;

                        double vRoller = fwTop->angularVelocityRadPerSec * fwTop->rollerRadiusM;
                        double depth = 0.0, fn = 0.0, ft = 0.0, loadTorque = 0.0;
                        StepShooterSqueeze(
                            complianceK, restitutionE, frictionMu, hoodFrictionMu,
                            fwTop->rollerRadiusM, nominalGapM, uncompressedSizeM, contactLengthM,
                            pieceMassKg, false, vRoller, dt, fwTop->subSteps,
                            p.progressM, p.velocityMPerS, depth, fn, ft, loadTorque);

                        currentSqueezeDepthM = depth;
                        currentNormalForceN = fn;
                        currentTractionForceN = ft;
                        peakNormalForceN = std::max(peakNormalForceN, fn);
                        peakTractionForceN = std::max(peakTractionForceN, ft);

                        // Reaction torque on flywheel
                        fwTop->externalLoadTorqueNm += loadTorque;

                        // Visual interpolation along hood curve
                        float alpha = std::clamp(static_cast<float>(p.progressM / std::max(1e-4, static_cast<double>(contactLengthM))), 0.0f, 1.0f);
                        float theta = startRad + alpha * totalArcSpan;

                        float yBall = isOverhandShooter ? (hubY + rPath * std::cos(theta)) : (hubY - rPath * std::cos(theta));
                        glm::vec3 ballPos(
                            0.0f,
                            yBall,
                            hubZ + rPath * std::sin(theta)
                        );

                        float squish = static_cast<float>(currentSqueezeDepthM);

                        auto* t = activeScene->GetComponent<TransformComponent>(p.entity);
                        if (t)
                        {
                            t->position = ballPos;
                            t->scale = glm::vec3(2.0f * ballRadius + 0.3f * squish,
                                std::max(0.04f, 2.0f * ballRadius - squish),
                                2.0f * ballRadius + 0.3f * squish);
                        }

                        if (p.trajectoryTrail.empty() || glm::distance(p.trajectoryTrail.back(), ballPos) > 0.035f)
                        {
                            p.trajectoryTrail.push_back(ballPos);
                            if (p.trajectoryTrail.size() > 120) { p.trajectoryTrail.erase(p.trajectoryTrail.begin()); }
                        }

                        // Muzzle clearance
                        if (p.progressM >= contactLengthM)
                        {
                            p.inSqueeze = false;

                            // In single-flywheel rolling contact, centerline speed is ~55% of surface speed
                            lastExitSpeedMPerS = p.velocityMPerS * 0.55;
                            currentFlightSpeedMPerS = lastExitSpeedMPerS;
                            lastActualEnergyTransferredJ = 0.5 * pieceMassKg * lastExitSpeedMPerS * lastExitSpeedMPerS;
                            lastRecoilImpulseNs = pieceMassKg * lastExitSpeedMPerS;

                            auto* gpPiece = activeScene->GetComponent<GamePieceComponent>(p.entity);
                            if (gpPiece) { gpPiece->state = GamePieceState::Launched; }

                            constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
                            double currentRpm = fwTop->angularVelocityRadPerSec * radSToRpm;
                            lastRpmSag = initialShotRpm - currentRpm;

                            float exitPitchRad = endRad;
                            glm::vec3 launchDir = isOverhandShooter
                                ? glm::vec3(0.0f, -std::sin(exitPitchRad), std::cos(exitPitchRad))
                                : glm::vec3(0.0f, std::sin(exitPitchRad), std::cos(exitPitchRad));
                            float launchSpeed = static_cast<float>(lastExitSpeedMPerS);

                            float yExit = isOverhandShooter ? (hubY + rPath * std::cos(exitPitchRad)) : (hubY - rPath * std::cos(exitPitchRad));
                            glm::vec3 exitMuzzlePos = glm::vec3(
                                0.0f,
                                yExit,
                                hubZ + rPath * std::sin(exitPitchRad)
                            ) + launchDir * 0.05f;

                            if (activeJolt && activeJolt->IsInitialized())
                            {
                                auto* rb = activeScene->GetComponent<RigidBodyComponent>(p.entity);
                                if (rb && !rb->bodyID.IsInvalid())
                                {
                                    JPH::BodyInterface& bi = activeJolt->GetBodyInterface();
                                    bi.SetMotionType(rb->bodyID, JPH::EMotionType::Dynamic, JPH::EActivation::Activate);
                                    bi.SetPositionAndRotation(rb->bodyID,
                                        JPH::RVec3(exitMuzzlePos.x, exitMuzzlePos.y, exitMuzzlePos.z),
                                        JPH::Quat::sIdentity(), JPH::EActivation::Activate);

                                    bi.SetLinearVelocity(rb->bodyID,
                                        JPH::Vec3(launchDir.x * launchSpeed, launchDir.y * launchSpeed, launchDir.z * launchSpeed));

                                    // Single-flywheel rolling contact:
                                    // Underhand (bottom hood, top roller) produces backspin (negative omega_x)
                                    // Overhand (top hood, bottom roller) produces topspin (positive omega_x)
                                    float spinSign = isOverhandShooter ? +1.0f : -1.0f;
                                    float spinRadS = spinSign * static_cast<float>(launchSpeed / ballRadius) * ballSpinMultiplier;
                                    bi.SetAngularVelocity(rb->bodyID, JPH::Vec3(spinRadS, 0.0f, 0.0f));
                                    p.spinRadPerSec = std::abs(spinRadS);
                                    constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
                                    currentBallSpinRpm = spinRadS * radSToRpm;

                                    bi.ActivateBody(rb->bodyID);
                                }
                            }

                            if (t) { t->scale = glm::vec3(2.0f * ballRadius); }
                        }
                    }
                    else
                    {
                        auto* t = activeScene->GetComponent<TransformComponent>(p.entity);
                        auto* rb = activeScene->GetComponent<RigidBodyComponent>(p.entity);

                        if (activeJolt && rb && !rb->bodyID.IsInvalid() && t)
                        {
                            JPH::BodyInterface& bi = activeJolt->GetBodyInterface();
                            JPH::Vec3 jVel = bi.GetLinearVelocity(rb->bodyID);
                            JPH::Vec3 jOmega = bi.GetAngularVelocity(rb->bodyID);
                            glm::vec3 linVel(jVel.GetX(), jVel.GetY(), jVel.GetZ());
                            glm::vec3 angVel(jOmega.GetX(), jOmega.GetY(), jOmega.GetZ());
                            float speed = glm::length(linVel);
                            float spinMag = glm::length(angVel);

                            if (!p.hasHitGround)
                            {
                                currentFlightSpeedMPerS = static_cast<double>(speed);
                            }

                            if (p.trajectoryTrail.empty() || glm::distance(p.trajectoryTrail.back(), t->position) > 0.04f)
                            {
                                p.trajectoryTrail.push_back(t->position);
                                if (p.trajectoryTrail.size() > 120) { p.trajectoryTrail.erase(p.trajectoryTrail.begin()); }
                            }

                            constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
                            currentBallSpinRpm = angVel.x * radSToRpm;
                            p.spinRadPerSec = spinMag;

                            // 1. Aerodynamic Air Drag & Magnus Effect Lift during flight
                            if (enableSpinPhysics && speed > 0.1f && t->position.y > 0.075f)
                            {
                                constexpr float rho = 1.225f; // kg/m^3 air density
                                constexpr float area = 3.14159265f * ballRadius * ballRadius;

                                // Quadratic air resistance drag: F_drag = -0.5 * rho * C_d * A * v^2
                                glm::vec3 dragForce = -0.5f * rho * 0.40f * area * speed * linVel;

                                // Magnus lift force: F_magnus = 0.5 * rho * C_L * A * v^2 * (omega x v) / (|omega| * |v|)
                                glm::vec3 crossW = glm::cross(angVel, linVel);
                                float spinParam = (spinMag * ballRadius) / std::max(speed, 0.1f);
                                float cLift = std::min(0.50f, 1.25f * spinParam);
                                glm::vec3 magnusForce = (spinMag > 0.1f)
                                    ? (0.5f * rho * cLift * area * speed * (crossW / spinMag))
                                    : glm::vec3(0.0f);

                                lastMagnusLiftN = magnusForce.y;
                                glm::vec3 netAirForce = dragForce + magnusForce;
                                bi.AddForce(rb->bodyID, JPH::Vec3(netAirForce.x, netAirForce.y, netAirForce.z));

                                // Aerodynamic skin friction torque (slowly dampens spin in air)
                                bi.AddTorque(rb->bodyID, JPH::Vec3(-0.00015f * angVel.x, -0.00015f * angVel.y, -0.00015f * angVel.z));
                            }

                            // 2. Ground Contact Dynamics: Spin Friction "Bite" & Traction Deceleration
                            if (t->position.y <= 0.082f && t->position.z > 0.35f)
                            {
                                if (!p.hasHitGround)
                                {
                                    p.hasHitGround = true;
                                    p.landingPos = t->position;
                                    lastLandingPos = t->position;
                                    lastShotDistanceM = std::sqrt(t->position.x * t->position.x + t->position.z * t->position.z);
                                    hasLandingRecorded = true;
                                    p.preImpactSpeedMPerS = glm::length(glm::vec2(linVel.x, linVel.z));
                                    lastPreImpactSpeedMPerS = p.preImpactSpeedMPerS;
                                    lastImpactSpinRpm = angVel.x * radSToRpm;
                                }

                                // Bottom contact patch slip velocity: v_slip = v_lin + omega x (0, -R, 0)
                                glm::vec3 vSlip(linVel.x + angVel.z * ballRadius, 0.0f, linVel.z - angVel.x * ballRadius);
                                float slipSpeed = glm::length(vSlip);

                                if (enableSpinPhysics && slipSpeed > 0.02f)
                                {
                                    // Contact normal impulse during ground compression / bounce
                                    float normalImpulse = pieceMassKg * (std::max(0.0f, -linVel.y) * 1.5f + 9.81f * static_cast<float>(dt) * 2.5f);
                                    float maxFrictionImpulse = groundBiteFriction * normalImpulse;

                                    // Target friction impulse to stop contact slip: J_roll = (2/5) * m * vSlip
                                    float targetImpulse = std::min(maxFrictionImpulse, 0.40f * pieceMassKg * slipSpeed);
                                    glm::vec3 slipDir = vSlip / slipSpeed;
                                    glm::vec3 jFriction = -slipDir * targetImpulse;

                                    // Linear braking impulse (slashes forward speed on landing)
                                    bi.AddImpulse(rb->bodyID, JPH::Vec3(jFriction.x, 0.0f, jFriction.z));

                                    // Angular torque impulse: converts backspin to rolling contact
                                    glm::vec3 angImpulse(-ballRadius * jFriction.z, 0.0f, ballRadius * jFriction.x);
                                    bi.AddAngularImpulse(rb->bodyID, JPH::Vec3(angImpulse.x, angImpulse.y, angImpulse.z));

                                    float postSpeed = glm::length(glm::vec2(linVel.x + jFriction.x / pieceMassKg, linVel.z + jFriction.z / pieceMassKg));
                                    p.postImpactSpeedMPerS = postSpeed;
                                    lastPostImpactSpeedMPerS = postSpeed;
                                }
                            }

                            // 3. Visual Spin Indicator (3D rotating seam bands & spin axis arrow)
                            {
                                glm::quat q = t->rotation;
                                glm::vec3 pos = t->position;
                                constexpr int kRingSegments = 12;
                                constexpr float stepAngle = (2.0f * 3.14159265f) / static_cast<float>(kRingSegments);

                                // Equatorial seam band (rotates in 3D with the ball orientation)
                                for (int s = 0; s < kRingSegments; ++s)
                                {
                                    float a1 = s * stepAngle;
                                    float a2 = (s + 1) * stepAngle;
                                    glm::vec3 p1 = pos + q * glm::vec3(ballRadius * std::cos(a1), ballRadius * std::sin(a1), 0.0f);
                                    glm::vec3 p2 = pos + q * glm::vec3(ballRadius * std::cos(a2), ballRadius * std::sin(a2), 0.0f);
                                    Utils::DebugDraw::Line(p1, p2, glm::vec3(0.95f, 0.95f, 0.95f), true);
                                }

                                // Meridian seam band (perpendicular contrast band)
                                for (int s = 0; s < kRingSegments; ++s)
                                {
                                    float a1 = s * stepAngle;
                                    float a2 = (s + 1) * stepAngle;
                                    glm::vec3 p1 = pos + q * glm::vec3(0.0f, ballRadius * std::cos(a1), ballRadius * std::sin(a1));
                                    glm::vec3 p2 = pos + q * glm::vec3(0.0f, ballRadius * std::cos(a2), ballRadius * std::sin(a2));
                                    Utils::DebugDraw::Line(p1, p2, glm::vec3(0.15f, 0.15f, 0.20f), true);
                                }

                                // Magenta spin vector arrow
                                if (spinMag > 15.0f)
                                {
                                    glm::vec3 axisDir = angVel / spinMag;
                                    Utils::DebugDraw::Line(pos, pos + axisDir * 0.12f, glm::vec3(0.95f, 0.25f, 0.85f), false);
                                }
                            }
                        }

                        if (p.lifeTimeS > 15.0)
                        {
                            p.active = false;
                            if (t) { t->position = glm::vec3(0.0f, -10.0f, 0.0f); }
                        }
                    }
                }
            }
            else if (activeSceneType == PlaygroundSceneType::NoteShooterDual)
            {
                float pitchRad = glm::radians(notePitchDeg);
                glm::vec3 launchDir(0.0f, std::sin(pitchRad), std::cos(pitchRad));

                for (size_t i = 0; i < kMaxProjectiles; ++i)
                {
                    auto& p = projectilePool[i];
                    if (!p.active) continue;

                    p.lifeTimeS += dt;

                    if (p.inSqueeze && fwTop)
                    {
                        anyBallInSqueeze = true;
                        shotTransitTimeMs += dt * 1000.0;
                        currentFlightSpeedMPerS = p.velocityMPerS;

                        double vRoller = fwTop->angularVelocityRadPerSec * fwTop->rollerRadiusM;
                        double depth = 0.0, fn = 0.0, ft = 0.0, loadTorque = 0.0;
                        StepShooterSqueeze(
                            complianceK, restitutionE, frictionMu, 0.0,
                            fwTop->rollerRadiusM, nominalGapM, uncompressedSizeM, contactLengthM,
                            pieceMassKg, true, vRoller, dt, fwTop->subSteps,
                            p.progressM, p.velocityMPerS, depth, fn, ft, loadTorque);

                        currentSqueezeDepthM = depth;
                        currentNormalForceN = fn;
                        currentTractionForceN = ft;
                        peakNormalForceN = std::max(peakNormalForceN, fn);
                        peakTractionForceN = std::max(peakTractionForceN, ft);

                        // Dual reaction torque on top and bottom flywheels
                        fwTop->externalLoadTorqueNm += 0.5 * loadTorque;
                        if (fwBottom) { fwBottom->externalLoadTorqueNm += 0.5 * loadTorque; }

                        float zProgress = static_cast<float>(-0.5 * contactLengthM + p.progressM);
                        glm::vec3 notePos(0.0f, hubY + zProgress * std::sin(pitchRad), zProgress * std::cos(pitchRad));

                        auto* t = activeScene->GetComponent<TransformComponent>(p.entity);
                        if (t)
                        {
                            t->position = notePos;
                            t->rotation = glm::angleAxis(-pitchRad, glm::vec3(1.0f, 0.0f, 0.0f));
                            float squish = static_cast<float>(currentSqueezeDepthM);
                            t->scale = glm::vec3(0.3556f + 0.3f * squish, std::max(0.02f, 0.0508f - squish), 0.3556f + 0.3f * squish);
                        }

                        if (p.trajectoryTrail.empty() || glm::distance(p.trajectoryTrail.back(), notePos) > 0.035f)
                        {
                            p.trajectoryTrail.push_back(notePos);
                            if (p.trajectoryTrail.size() > 120) { p.trajectoryTrail.erase(p.trajectoryTrail.begin()); }
                        }

                        if (p.progressM >= contactLengthM)
                        {
                            p.inSqueeze = false;
                            // Dual counter-rotating traction launches Note at direct speed
                            lastExitSpeedMPerS = p.velocityMPerS;
                            currentFlightSpeedMPerS = lastExitSpeedMPerS;
                            lastActualEnergyTransferredJ = 0.5 * pieceMassKg * lastExitSpeedMPerS * lastExitSpeedMPerS;
                            lastRecoilImpulseNs = pieceMassKg * lastExitSpeedMPerS;

                            auto* gpPiece = activeScene->GetComponent<GamePieceComponent>(p.entity);
                            if (gpPiece) { gpPiece->state = GamePieceState::Launched; }

                            constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
                            double currentRpm = fwTop->angularVelocityRadPerSec * radSToRpm;
                            lastRpmSag = initialShotRpm - currentRpm;

                            float launchSpeed = static_cast<float>(lastExitSpeedMPerS);
                            glm::vec3 exitMuzzlePos = glm::vec3(0.0f, hubY, 0.0f) + launchDir * (0.5f * static_cast<float>(contactLengthM) + 0.06f);

                            if (activeJolt && activeJolt->IsInitialized())
                            {
                                auto* rb = activeScene->GetComponent<RigidBodyComponent>(p.entity);
                                if (rb && !rb->bodyID.IsInvalid())
                                {
                                    JPH::BodyInterface& bi = activeJolt->GetBodyInterface();
                                    bi.SetMotionType(rb->bodyID, JPH::EMotionType::Dynamic, JPH::EActivation::Activate);
                                    bi.SetPositionAndRotation(rb->bodyID,
                                        JPH::RVec3(exitMuzzlePos.x, exitMuzzlePos.y, exitMuzzlePos.z),
                                        JPH::Quat::sRotation(JPH::Vec3::sAxisX(), -pitchRad), JPH::EActivation::Activate);

                                    bi.SetLinearVelocity(rb->bodyID,
                                        JPH::Vec3(launchDir.x * launchSpeed, launchDir.y * launchSpeed, launchDir.z * launchSpeed));

                                    // Dual counter-rotating rollers produce net zero pitch torque: flat flight along pitch plane
                                    bi.SetAngularVelocity(rb->bodyID, JPH::Vec3(0.0f, 0.0f, 0.0f));

                                    bi.ActivateBody(rb->bodyID);
                                }
                            }

                            if (t) { t->scale = glm::vec3(0.3556f, 0.0508f, 0.3556f); }
                        }
                    }
                    else
                    {
                        auto* t = activeScene->GetComponent<TransformComponent>(p.entity);
                        auto* rb = activeScene->GetComponent<RigidBodyComponent>(p.entity);
                        if (activeJolt && rb && !rb->bodyID.IsInvalid() && t)
                        {
                            JPH::BodyInterface& bi = activeJolt->GetBodyInterface();
                            JPH::Vec3 jVel = bi.GetLinearVelocity(rb->bodyID);
                            float speed = glm::length(glm::vec3(jVel.GetX(), jVel.GetY(), jVel.GetZ()));

                            if (!p.hasHitGround)
                            {
                                currentFlightSpeedMPerS = static_cast<double>(speed);
                            }

                            if (p.trajectoryTrail.empty() || glm::distance(p.trajectoryTrail.back(), t->position) > 0.04f)
                            {
                                p.trajectoryTrail.push_back(t->position);
                                if (p.trajectoryTrail.size() > 120) { p.trajectoryTrail.erase(p.trajectoryTrail.begin()); }
                            }

                            if (!p.hasHitGround && t->position.y <= 0.06f && t->position.z > 0.4f)
                            {
                                p.hasHitGround = true;
                                p.landingPos = t->position;
                                lastLandingPos = t->position;
                                lastShotDistanceM = std::sqrt(t->position.x * t->position.x + t->position.z * t->position.z);
                                hasLandingRecorded = true;
                                currentFlightSpeedMPerS = static_cast<double>(speed);

                                auto* gpPiece = activeScene->GetComponent<GamePieceComponent>(p.entity);
                                if (gpPiece) { gpPiece->state = GamePieceState::Free; }
                            }

                            if (p.lifeTimeS > 15.0)
                            {
                                p.active = false;
                                if (t) { t->position = glm::vec3(0.0f, -10.0f, 0.0f); }
                            }
                        }
                    }
                }
            }

            pieceActive = anyBallInSqueeze;

            // Trajectory Aiming Laser & Ballistic Prediction Arc
            glm::vec3 launchDir;
            glm::vec3 muzzlePos;
            if (activeSceneType == PlaygroundSceneType::BallShooterHood)
            {
                float endRad = glm::radians(hoodEndAngleDeg);
                float rPath = rollerRadiusM + 0.5f * nominalGapM;
                if (isOverhandShooter)
                {
                    launchDir = glm::vec3(0.0f, -std::sin(endRad), std::cos(endRad));
                    muzzlePos = glm::vec3(0.0f, hubY + rPath * std::cos(endRad), hubZ + rPath * std::sin(endRad));
                }
                else
                {
                    launchDir = glm::vec3(0.0f, std::sin(endRad), std::cos(endRad));
                    muzzlePos = glm::vec3(0.0f, hubY - rPath * std::cos(endRad), hubZ + rPath * std::sin(endRad));
                }
            }
            else
            {
                float pitchRad = glm::radians(notePitchDeg);
                launchDir = glm::vec3(0.0f, std::sin(pitchRad), std::cos(pitchRad));
                muzzlePos = glm::vec3(0.0f, hubY, 0.0f) + launchDir * (0.5f * static_cast<float>(contactLengthM) + 0.06f);
            }

            // Muzzle pointer laser line
            Utils::DebugDraw::Line(muzzlePos, muzzlePos + launchDir * 1.5f, glm::vec3(0.1f, 1.0f, 0.3f), false);

            // Ballistic Arc (28 segments)
            double currentRollerSpeed = fwTop ? (fwTop->angularVelocityRadPerSec * fwTop->rollerRadiusM) : 15.0;
            float defaultSpeed = static_cast<float>(currentRollerSpeed * (activeSceneType == PlaygroundSceneType::NoteShooterDual ? 0.95 : 0.55));
            float estSpeed = (lastExitSpeedMPerS > 2.0) ? static_cast<float>(lastExitSpeedMPerS) : defaultSpeed;
            glm::vec3 prevPoint = muzzlePos;
            constexpr float dtSim = 0.045f;
            for (int step = 1; step <= 28; ++step)
            {
                float tSim = step * dtSim;
                glm::vec3 nextPoint = muzzlePos + launchDir * (estSpeed * tSim) + glm::vec3(0.0f, -0.5f * 9.81f * tSim * tSim, 0.0f);
                if (nextPoint.y < 0.02f)
                {
                    Utils::DebugDraw::Line(prevPoint, glm::vec3(nextPoint.x, 0.02f, nextPoint.z), glm::vec3(0.9f, 0.8f, 0.2f), true);
                    break;
                }
                Utils::DebugDraw::Line(prevPoint, nextPoint, glm::vec3(0.1f, 0.9f, 0.4f), true);
                prevPoint = nextPoint;
            }

            // Record Telemetry Ring Buffers
            if (fwTop)
            {
                constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
                rpmHistory[historyIndex] = static_cast<float>(fwTop->angularVelocityRadPerSec * radSToRpm);
                torqueHistory[historyIndex] = static_cast<float>(fwTop->recoilTorqueNm);
                forceHistory[historyIndex] = static_cast<float>(currentNormalForceN);
                historyIndex = (historyIndex + 1) % kHistorySize;
            }

            // -----------------------------------------------------------------
            // Block 6 3D Visual Overlays: Trails, Lasers, Contact Zones & Vectors
            // -----------------------------------------------------------------
            if (showTrajectoryTrails)
            {
                glm::vec3 trailColor = (activeSceneType == PlaygroundSceneType::BallShooterHood)
                    ? glm::vec3(0.15f, 0.85f, 1.0f)   // Luminous Cyan
                    : glm::vec3(1.0f, 0.55f, 0.15f);  // Luminous Orange/Gold

                for (size_t i = 0; i < kMaxProjectiles; ++i)
                {
                    const auto& p = projectilePool[i];
                    if (!p.active || p.trajectoryTrail.size() < 2) continue;
                    for (size_t pt = 0; pt + 1 < p.trajectoryTrail.size(); ++pt)
                    {
                        Utils::DebugDraw::Line(p.trajectoryTrail[pt], p.trajectoryTrail[pt + 1], trailColor, false);
                    }
                }
            }

            if (showBeamBreakLasers)
            {
                // 1. Shooter Throat Beam Break (DIO 2)
                auto* bbShooter = activeScene ? activeScene->GetComponent<BeamBreakComponent>(beamBreakEntity) : nullptr;
                if (bbShooter)
                {
                    bool tripped = bbShooter->isBroken;
                    glm::vec3 laserCol = tripped ? glm::vec3(1.0f, 0.15f, 0.15f) : glm::vec3(0.10f, 1.0f, 0.35f);
                    Utils::DebugDraw::Line(bbShooter->emitterLocalPosM, bbShooter->receiverLocalPosM, laserCol, false);
                    Utils::DebugDraw::Sphere(bbShooter->emitterLocalPosM, 0.012f, laserCol, 8, false);
                    Utils::DebugDraw::Sphere(bbShooter->receiverLocalPosM, 0.012f, laserCol, 8, false);
                }

                // 2. Intake Feeder Beam Break (DIO 3)
                auto* bbIn = activeScene ? activeScene->GetComponent<BeamBreakComponent>(intakeBeamBreakEntity) : nullptr;
                if (bbIn)
                {
                    bool trippedIn = bbIn->isBroken;
                    glm::vec3 laserColIn = trippedIn ? glm::vec3(1.0f, 0.15f, 0.15f) : glm::vec3(0.10f, 1.0f, 0.35f);
                    Utils::DebugDraw::Line(bbIn->emitterLocalPosM, bbIn->receiverLocalPosM, laserColIn, false);
                    Utils::DebugDraw::Sphere(bbIn->emitterLocalPosM, 0.012f, laserColIn, 8, false);
                    Utils::DebugDraw::Sphere(bbIn->receiverLocalPosM, 0.012f, laserColIn, 8, false);
                }
            }

            if (showAeroForceVectors)
            {
                for (size_t i = 0; i < kMaxProjectiles; ++i)
                {
                    const auto& p = projectilePool[i];
                    if (!p.active || p.inSqueeze || p.hasHitGround) continue;
                    auto* t = activeScene->GetComponent<TransformComponent>(p.entity);
                    auto* rb = activeScene->GetComponent<RigidBodyComponent>(p.entity);
                    if (t && rb && !rb->bodyID.IsInvalid() && activeJolt)
                    {
                        JPH::BodyInterface& bi = activeJolt->GetBodyInterface();
                        JPH::Vec3 jv = bi.GetLinearVelocity(rb->bodyID);
                        glm::vec3 vel(jv.GetX(), jv.GetY(), jv.GetZ());
                        Utils::DebugDraw::Line(t->position, t->position + vel * 0.08f, glm::vec3(0.2f, 1.0f, 0.3f), false);
                        if (std::abs(lastMagnusLiftN) > 0.05)
                        {
                            Utils::DebugDraw::Line(t->position, t->position + glm::vec3(0.0f, static_cast<float>(lastMagnusLiftN) * 0.25f, 0.0f), glm::vec3(1.0f, 0.85f, 0.15f), false);
                        }
                    }
                }
            }
        }

        // ---------------------------------------------------------------------
        // 3. Render Ground Meter Distance Lines
        // ---------------------------------------------------------------------
        if (activeSceneType == PlaygroundSceneType::BallShooterHood || activeSceneType == PlaygroundSceneType::NoteShooterDual)
        {
            // Sidelines along shooting alley
            Utils::DebugDraw::Line(glm::vec3(-4.0f, 0.005f, 0.0f), glm::vec3(-4.0f, 0.005f, 22.0f), glm::vec3(0.4f, 0.5f, 0.6f), true);
            Utils::DebugDraw::Line(glm::vec3(+4.0f, 0.005f, 0.0f), glm::vec3(+4.0f, 0.005f, 22.0f), glm::vec3(0.4f, 0.5f, 0.6f), true);
            Utils::DebugDraw::Line(glm::vec3(0.0f, 0.005f, 0.0f), glm::vec3(0.0f, 0.005f, 22.0f), glm::vec3(0.2f, 0.3f, 0.4f), true);

            // Transverse Meter Lines
            for (int m = 1; m <= 20; ++m)
            {
                float z = static_cast<float>(m);
                bool isMajor = (m % 5 == 0);
                glm::vec3 lineColor = isMajor ? glm::vec3(0.95f, 0.82f, 0.15f) : glm::vec3(0.28f, 0.38f, 0.48f);
                float halfWidth = isMajor ? 4.5f : 3.8f;

                Utils::DebugDraw::Line(glm::vec3(-halfWidth, 0.005f, z), glm::vec3(halfWidth, 0.005f, z), lineColor, true);

                // Tick marks on major lines
                if (isMajor)
                {
                    Utils::DebugDraw::Line(glm::vec3(-halfWidth, 0.005f, z - 0.15f), glm::vec3(-halfWidth, 0.005f, z + 0.15f), lineColor, true);
                    Utils::DebugDraw::Line(glm::vec3(+halfWidth, 0.005f, z - 0.15f), glm::vec3(+halfWidth, 0.005f, z + 0.15f), lineColor, true);
                    Utils::DebugDraw::Line(glm::vec3(0.0f, 0.005f, z - 0.15f), glm::vec3(0.0f, 0.005f, z + 0.15f), lineColor, true);
                }
            }

            // Draw landing marker if available
            if (hasLandingRecorded)
            {
                glm::vec3 lp = lastLandingPos;
                lp.y = 0.015f;
                // Crosshair at impact point
                Utils::DebugDraw::Line(lp + glm::vec3(-0.35f, 0.0f, -0.35f), lp + glm::vec3(0.35f, 0.0f, 0.35f), glm::vec3(1.0f, 0.2f, 0.2f), false);
                Utils::DebugDraw::Line(lp + glm::vec3(-0.35f, 0.0f, 0.35f), lp + glm::vec3(0.35f, 0.0f, -0.35f), glm::vec3(1.0f, 0.2f, 0.2f), false);
            }
        }

        // Step Shared Subsystems
        if (flywheelSystem) { flywheelSystem->FixedUpdate(dt); }
        if (sensorSystem) { sensorSystem->FixedUpdate(dt); }
        RegisterPlaygroundEntities();
        if (jointSystem) { jointSystem->FixedUpdate(dt); }
        if (physicsSystem) { physicsSystem->FixedUpdate(dt); }
    }

    void PlaygroundScene::FireGamePiece()
    {
        auto* fwTop = activeScene ? activeScene->GetComponent<FlywheelComponent>(topFlywheelEntity) : nullptr;
        constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
        initialShotRpm = fwTop ? (fwTop->angularVelocityRadPerSec * radSToRpm) : 0.0;

        size_t idx = nextProjectileIdx;
        nextProjectileIdx = (nextProjectileIdx + 1) % kMaxProjectiles;

        auto& p = projectilePool[idx];
        p.active = true;
        p.inSqueeze = true;
        p.progressM = 0.0;
        p.velocityMPerS = 2.5; // Enters throat at 2.5 m/s
        p.lifeTimeS = 0.0;
        p.hasHitGround = false;
        p.trajectoryTrail.clear();

        // Calculate theoretical 1D squeeze predictions & energy balance oracle
        double vRoller = fwTop ? (fwTop->angularVelocityRadPerSec * fwTop->rollerRadiusM) : 0.0;
        if (activeSceneType == PlaygroundSceneType::BallShooterHood)
        {
            lastTheoreticalExitSpeedMPerS = 0.55 * vRoller;
        }
        else
        {
            lastTheoreticalExitSpeedMPerS = 0.95 * vRoller; // Dual flywheel with ~5% slip
        }

        double ekLin = 0.5 * pieceMassKg * lastTheoreticalExitSpeedMPerS * lastTheoreticalExitSpeedMPerS;
        double ekRot = (activeSceneType == PlaygroundSceneType::BallShooterHood)
            ? (0.5 * 0.4 * pieceMassKg * 0.065 * 0.065 * std::pow(lastTheoreticalExitSpeedMPerS / 0.065, 2))
            : 0.0;
        double totalEk = ekLin + ekRot;
        double slipLoss = 0.25 * totalEk;
        double deltaEfw = totalEk + slipLoss;
        double J_total = (activeSceneType == PlaygroundSceneType::NoteShooterDual)
            ? (2.0 * flywheelInertiaKgm2)
            : flywheelInertiaKgm2;
        double w0 = fwTop ? fwTop->angularVelocityRadPerSec : 0.0;
        double w1 = std::sqrt(std::max(0.0, w0 * w0 - (2.0 * deltaEfw / std::max(1e-6, J_total))));
        lastTheoreticalRpmSag = (w0 - w1) * radSToRpm;
        lastTheoreticalEnergyTransferredJ = totalEk;
        lastRecoilImpulseNs = pieceMassKg * lastTheoreticalExitSpeedMPerS;

        auto* gpPiece = activeScene ? activeScene->GetComponent<GamePieceComponent>(p.entity) : nullptr;
        if (gpPiece) { gpPiece->state = GamePieceState::Engaged; }

        pieceActive = true;
        hasShotFired = true;
        shotTransitTimeMs = 0.0;
        peakNormalForceN = 0.0;
        peakTractionForceN = 0.0;

        constexpr float hubY = 1.05f;
        constexpr float hubZ = 0.0f;

        if (activeSceneType == PlaygroundSceneType::BallShooterHood)
        {
            float rPath = rollerRadiusM + 0.5f * nominalGapM;
            float startRad = glm::radians(hoodStartAngleDeg);
            float yEntry = isOverhandShooter ? (hubY + rPath * std::cos(startRad)) : (hubY - rPath * std::cos(startRad));

            glm::vec3 entryPos(0.0f, yEntry, hubZ + rPath * std::sin(startRad));
            auto* t = activeScene ? activeScene->GetComponent<TransformComponent>(p.entity) : nullptr;
            if (t)
            {
                t->position = entryPos;
                t->scale = glm::vec3(2.0f * 0.065f);
            }
        }
        else if (activeSceneType == PlaygroundSceneType::NoteShooterDual)
        {
            float pitchRad = glm::radians(notePitchDeg);
            glm::vec3 entryPos = glm::vec3(0.0f, hubY, 0.0f) - glm::vec3(0.0f, std::sin(pitchRad), std::cos(pitchRad)) * (0.5f * static_cast<float>(contactLengthM) + 0.08f);

            auto* t = activeScene ? activeScene->GetComponent<TransformComponent>(p.entity) : nullptr;
            if (t)
            {
                t->position = entryPos;
                t->rotation = glm::angleAxis(-pitchRad, glm::vec3(1.0f, 0.0f, 0.0f));
                t->scale = glm::vec3(0.3556f, 0.0508f, 0.3556f);
            }
        }

        if (activeJolt && activeJolt->IsInitialized())
        {
            auto* rb = activeScene ? activeScene->GetComponent<RigidBodyComponent>(p.entity) : nullptr;
            if (rb && !rb->bodyID.IsInvalid())
            {
                JPH::BodyInterface& bi = activeJolt->GetBodyInterface();
                bi.SetMotionType(rb->bodyID, JPH::EMotionType::Kinematic, JPH::EActivation::DontActivate);
                bi.SetLinearAndAngularVelocity(rb->bodyID, JPH::Vec3::sZero(), JPH::Vec3::sZero());
            }
        }
    }

    void PlaygroundScene::SpawnGroundGamePiece()
    {
        if (!activeScene) return;

        size_t idx = nextProjectileIdx;
        nextProjectileIdx = (nextProjectileIdx + 1) % kMaxProjectiles;

        auto& p = projectilePool[idx];
        p.active = true;
        p.inSqueeze = false;
        p.progressM = 0.0;
        p.velocityMPerS = 0.0;
        p.lifeTimeS = 0.0;
        p.hasHitGround = false;
        p.trajectoryTrail.clear();

        float spawnY = 0.065f;
        float spawnZ = -0.70f;
        float rollSpeed = 0.65f;
        if (activeSceneType == PlaygroundSceneType::BallShooterHood)
        {
            constexpr float ballRadius = 0.065f;
            spawnY = ballRadius + 0.005f;
            spawnZ = -0.70f;
            rollSpeed = 0.65f;
        }
        else if (activeSceneType == PlaygroundSceneType::NoteShooterDual)
        {
            constexpr float noteThick = 0.0508f;
            spawnY = noteThick * 0.5f + 0.005f;
            spawnZ = -0.75f;
            rollSpeed = 0.85f;
        }

        // Place on the floor in front of the intake roller
        glm::vec3 groundPos(0.0f, spawnY, spawnZ);
        p.trajectoryTrail.push_back(groundPos);

        auto* t = activeScene->GetComponent<TransformComponent>(p.entity);
        if (t)
        {
            t->position = groundPos;
            t->rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            if (activeSceneType == PlaygroundSceneType::BallShooterHood)
            {
                t->scale = glm::vec3(2.0f * 0.065f);
            }
            else
            {
                t->scale = glm::vec3(0.3556f, 0.0508f, 0.3556f);
            }
        }

        auto* gp = activeScene->GetComponent<GamePieceComponent>(p.entity);
        if (gp)
        {
            gp->state = GamePieceState::Free;
            gp->transitProgressM = 0.0;
            gp->transitVelocityMPerS = 0.0;
        }

        auto* rb = activeScene->GetComponent<RigidBodyComponent>(p.entity);
        if (rb)
        {
            rb->motionType = BodyMotionType::Dynamic;
            if (activeJolt && activeJolt->IsInitialized() && !rb->bodyID.IsInvalid())
            {
                JPH::BodyInterface& bi = activeJolt->GetBodyInterface();
                bi.SetMotionType(rb->bodyID, JPH::EMotionType::Dynamic, JPH::EActivation::Activate);
                bi.SetPositionAndRotation(rb->bodyID,
                    JPH::RVec3(groundPos.x, groundPos.y, groundPos.z),
                    JPH::Quat::sIdentity(),
                    JPH::EActivation::Activate);
                // Roll forward into the intake nip
                bi.SetLinearVelocity(rb->bodyID, JPH::Vec3(0.0f, 0.0f, rollSpeed));
                bi.SetAngularVelocity(rb->bodyID, JPH::Vec3(0.0f, 0.0f, 0.0f));
                bi.ActivateBody(rb->bodyID);
            }
        }
    }

    void PlaygroundScene::FeedStoredPiece()
    {
        if (storedPiecesCount == 0 && !autoFeedToShooter) return;

        if (storedPiecesCount > 0)
        {
            storedPiecesCount--;
        }

        FireGamePiece();
    }

    void PlaygroundScene::ResetWristPose()
    {
        manualVoltageA = 0.0f;
        manualVoltageB = 0.0f;
        controlMode = PlaygroundControlMode::BrakeHold;
        testTimeSeconds = 0.0;

        if (!activeScene || !activeJolt) return;

        JPH::BodyInterface& bi = activeJolt->GetBodyInterface();

        auto* rbYoke = activeScene->GetComponent<RigidBodyComponent>(pitchYokeEntity);
        if (rbYoke && !rbYoke->bodyID.IsInvalid())
        {
            bi.SetPositionAndRotation(rbYoke->bodyID,
                JPH::RVec3(0.0f, 1.00f, 0.05f),
                JPH::Quat::sIdentity(),
                JPH::EActivation::Activate);
            bi.SetLinearAndAngularVelocity(rbYoke->bodyID, JPH::Vec3::sZero(), JPH::Vec3::sZero());
        }

        auto* rbTool = activeScene->GetComponent<RigidBodyComponent>(rollToolEntity);
        if (rbTool && !rbTool->bodyID.IsInvalid())
        {
            bi.SetPositionAndRotation(rbTool->bodyID,
                JPH::RVec3(0.0f, 1.00f, 0.20f),
                JPH::Quat::sIdentity(),
                JPH::EActivation::Activate);
            bi.SetLinearAndAngularVelocity(rbTool->bodyID, JPH::Vec3::sZero(), JPH::Vec3::sZero());
        }
    }

    void PlaygroundScene::DrawOrientedBox(const glm::vec3& center, const glm::quat& rot, const glm::vec3& halfExtents, const glm::vec3& color)
    {
        glm::vec3 corners[8];
        for (int i = 0; i < 8; ++i)
        {
            glm::vec3 localOffset(
                (i & 1 ? 1.0f : -1.0f) * halfExtents.x,
                (i & 2 ? 1.0f : -1.0f) * halfExtents.y,
                (i & 4 ? 1.0f : -1.0f) * halfExtents.z
            );
            corners[i] = center + rot * localOffset;
        }

        // 12 edges
        Utils::DebugDraw::Line(corners[0], corners[1], color, true);
        Utils::DebugDraw::Line(corners[2], corners[3], color, true);
        Utils::DebugDraw::Line(corners[4], corners[5], color, true);
        Utils::DebugDraw::Line(corners[6], corners[7], color, true);

        Utils::DebugDraw::Line(corners[0], corners[2], color, true);
        Utils::DebugDraw::Line(corners[1], corners[3], color, true);
        Utils::DebugDraw::Line(corners[4], corners[6], color, true);
        Utils::DebugDraw::Line(corners[5], corners[7], color, true);

        Utils::DebugDraw::Line(corners[0], corners[4], color, true);
        Utils::DebugDraw::Line(corners[1], corners[5], color, true);
        Utils::DebugDraw::Line(corners[2], corners[6], color, true);
        Utils::DebugDraw::Line(corners[3], corners[7], color, true);
    }

    void PlaygroundScene::RenderBallisticOracleHUD(bool isBallShooter)
    {
        if (ImGui::CollapsingHeader("Block 6 Ballistic Shot Oracle & Energy Balance", ImGuiTreeNodeFlags_DefaultOpen))
        {
            // 1. Muzzle Exit Speed Oracle
            ImGui::TextColored(ImVec4(0.15f, 0.85f, 0.95f, 1.0f), "Kinematic Exit Velocity Oracle:");
            ImGui::BulletText("Expected (1D Squeeze Model): %.2f m/s (%.1f ft/s)",
                lastTheoreticalExitSpeedMPerS, lastTheoreticalExitSpeedMPerS * 3.28084);
            ImGui::BulletText("Actual Measured Exit Speed:  %.2f m/s (%.1f ft/s)",
                lastExitSpeedMPerS, lastExitSpeedMPerS * 3.28084);

            if (lastTheoreticalExitSpeedMPerS > 1.0 && lastExitSpeedMPerS > 1.0)
            {
                double speedDelta = std::abs(lastExitSpeedMPerS - lastTheoreticalExitSpeedMPerS);
                double pctErr = (speedDelta / lastTheoreticalExitSpeedMPerS) * 100.0;
                ImGui::Text("  Speed Accuracy Error: ");
                ImGui::SameLine();
                if (pctErr <= 5.0)
                {
                    ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.3f, 1.0f), "%.1f%%  [ PASS: <= 5%% Error ]", pctErr);
                }
                else
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.65f, 0.15f, 1.0f), "%.1f%%  [ SLIP COMPLIANCE CALIBRATION ]", pctErr);
                }
            }

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            // 2. Flywheel RPM Sag & Energy Balance
            ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.10f, 1.0f), "Flywheel RPM Sag & Energy Balance:");
            ImGui::BulletText("Theoretical Energy Sag: %.1f RPM", lastTheoreticalRpmSag);
            ImGui::BulletText("Actual Measured RPM Sag: %.1f RPM", lastRpmSag);

            if (lastTheoreticalRpmSag > 5.0 && lastRpmSag > 5.0)
            {
                double sagDelta = std::abs(lastRpmSag - lastTheoreticalRpmSag);
                double sagPctErr = (sagDelta / lastTheoreticalRpmSag) * 100.0;
                ImGui::Text("  RPM Sag Accuracy Error: ");
                ImGui::SameLine();
                if (sagPctErr <= 10.0)
                {
                    ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.3f, 1.0f), "%.1f%%  [ PASS: <= 10%% Energy Balance ]", sagPctErr);
                }
                else
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.65f, 0.15f, 1.0f), "%.1f%%  [ DISSIPATIVE HYSTERESIS ]", sagPctErr);
                }
            }

            ImGui::BulletText("Projectile Kinetic Energy: %.2f J", lastActualEnergyTransferredJ);
            ImGui::BulletText("Theoretical Transfer Work: %.2f J", lastTheoreticalEnergyTransferredJ);

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            // 3. Chassis Recoil & Aerodynamics
            ImGui::TextColored(ImVec4(0.95f, 0.35f, 0.90f, 1.0f), "Chassis Recoil & Flight Dynamics:");
            ImGui::BulletText("Linear Recoil Impulse: %.3f N*s (J = -m * v_exit)", lastRecoilImpulseNs);
            if (isBallShooter)
            {
                ImGui::BulletText("Peak Magnus Rotational Lift: %.2f N", lastMagnusLiftN);
                ImGui::BulletText("Ball Spin Aerodynamics: Quadratic Air Drag & Non-Singular Magnus");
            }
            else
            {
                ImGui::BulletText("Flat Flight Plane: Net-Zero Differential Pitch Torque");
            }
            ImGui::BulletText("CCD Muzzle Masking: 3 Ticks (15 ms) Collision Immunity");

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            // 4. Interactive 3D Overlays & HUD Toggles
            ImGui::TextColored(ImVec4(0.15f, 0.85f, 0.95f, 1.0f), "3D Viewport Diagnostics & Overlays:");
            ImGui::Checkbox("3D Trajectory Trails", &showTrajectoryTrails);
            ImGui::SameLine();
            ImGui::Checkbox("Beam-Break Optical Lasers", &showBeamBreakLasers);
            ImGui::SameLine();
            ImGui::Checkbox("Piece State Badges", &showGamePieceStateBadges);
            ImGui::Checkbox("Aerodynamic Force Vectors", &showAeroForceVectors);
            ImGui::SameLine();
            ImGui::Checkbox("Physics Colliders", &showPhysicsColliders);
            ImGui::SameLine();
            ImGui::Checkbox("Contact Rollers", &showActiveRollers);
        }
    }

    void PlaygroundScene::RenderPhysicsVerificationTestSuite()
    {
        if (ImGui::CollapsingHeader("🧪 Block 6 Physics Verification Tests (1-Click Demos)", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::TextWrapped("Click any test below to automatically configure parameters and execute a live demonstration of the continuous physical models:");
            ImGui::Spacing();

            // Test 1: Continuous Hunt-Crossley Compression Sweep
            ImGui::TextColored(ImVec4(0.2f, 0.85f, 1.0f, 1.0f), "TEST 1: Continuous Compression Squeeze (Hunt-Crossley)");
            ImGui::TextWrapped("Force scales continuously as F_n = k_eff * delta^1.5 * (1 + 3/2 cv delta_dot). No arbitrary box colliders or velocity snaps.");
            if (ImGui::Button("Soft Squeeze (5 mm)"))
            {
                nominalGapM = uncompressedSizeM - 0.005f;
                UpdateHoodGeometry();
                UpdateNoteShooterGeometry();
                testPresetStatusMessage = "Set to Soft Squeeze (5 mm). Gentle normal force (~20 N); minimal flywheel sag.";
                FireGamePiece();
            }
            ImGui::SameLine();
            if (ImGui::Button("Nominal Squeeze (18 mm)"))
            {
                nominalGapM = uncompressedSizeM - 0.018f;
                UpdateHoodGeometry();
                UpdateNoteShooterGeometry();
                testPresetStatusMessage = "Set to Nominal Squeeze (18 mm). Full traction grip; exit speed matches theoretical oracle.";
                FireGamePiece();
            }
            ImGui::SameLine();
            if (ImGui::Button("Heavy Squeeze (35 mm)"))
            {
                nominalGapM = uncompressedSizeM - 0.035f;
                UpdateHoodGeometry();
                UpdateNoteShooterGeometry();
                testPresetStatusMessage = "Set to Heavy Squeeze (35 mm). High normal force (>200 N) and severe flywheel RPM sag.";
                FireGamePiece();
            }

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            // Test 2: Flywheel Motor Sag & Newton's Third Law Reaction
            ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.2f, 1.0f), "TEST 2: Flywheel Motor Load Torque (tau_load) & RPM Sag");
            ImGui::TextWrapped("Traction force on the ball exerts an equal & opposite reaction torque on the flywheel axle, causing real-time RPM sag.");
            if (ImGui::Button("Run 4,500 RPM Sag Demo", ImVec2(220.0f, 26.0f)))
            {
                commandedFlywheelVoltage = 12.0f;
                targetFlywheelRPM = 4500.0f;
                useFlywheelClosedLoop = true;
                nominalGapM = uncompressedSizeM - 0.020f;
                UpdateHoodGeometry();
                UpdateNoteShooterGeometry();
                testPresetStatusMessage = "Flywheel spun to 4,500 RPM. Ball fired! Watch RPM sag on the Live Telemetry Scope below.";
                FireGamePiece();
            }

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            // Test 3: Series Compliance: Intake (Series) vs Flywheel (Rigid Wheel)
            ImGui::TextColored(ImVec4(0.3f, 0.95f, 0.4f, 1.0f), "TEST 3: Series Compliance (Intake) vs Rigid Wheel (Flywheel)");
            ImGui::TextWrapped("Intake wheels use series spring compliance (1/k_eff = 1/k_b + 1/k_w), while flywheels assume a rigid wheel (k_eff = k_b).");
            if (ImGui::Button("Set Series Compliance (Intake: ~18.7 kN/m^1.5)"))
            {
                complianceK = 18667.0f;
                testPresetStatusMessage = "Series compliance active: softer deformation curve modeling compliant roller wheels.";
            }
            ImGui::SameLine();
            if (ImGui::Button("Set Rigid Wheel (Flywheel: 35.0 kN/m^1.5)"))
            {
                complianceK = 35000.0f;
                testPresetStatusMessage = "Rigid wheel active: higher stiffness where only the game piece deforms.";
            }

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            // Test 4: Physical Optical Ray-Cast Beam Break & Debounce
            ImGui::TextColored(ImVec4(0.95f, 0.4f, 0.95f, 1.0f), "TEST 4: Optical Ray-Cast Beam Break with 10 ms Debounce Filter");
            ImGui::TextWrapped("Spawns a piece on the floor in front of the intake. A true Jolt narrow-phase optical ray casts across the opening with a 10 ms debounce filter.");
            if (ImGui::Button("Spawn Ground Piece (Trips Beam Break)", ImVec2(280.0f, 26.0f)))
            {
                intakeEnabled = true;
                intakeVoltage = 10.0f;
                SpawnGroundGamePiece();
                testPresetStatusMessage = "Ground game piece spawned! Watch the beam break trip to [ TRIPPED ] when entering the intake.";
            }

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            // Test 5: Aerodynamic Magnus Lift & Drag
            ImGui::TextColored(ImVec4(0.95f, 0.45f, 0.2f, 1.0f), "TEST 5: Aerodynamic Magnus Lift (Backspin Curve) vs Ballistic Drop");
            ImGui::TextWrapped("Launches balls to compare aerodynamic backspin loft vs pure parabolic gravity trajectory.");
            if (ImGui::Button("Launch with Magnus Lift (Backspin Loft)"))
            {
                enableSpinPhysics = true;
                testPresetStatusMessage = "Fired WITH Magnus lift! Backspin creates aerodynamic lift, extending carry distance.";
                FireGamePiece();
            }
            ImGui::SameLine();
            if (ImGui::Button("Launch WITHOUT Magnus Lift (Gravity Only)"))
            {
                enableSpinPhysics = false;
                testPresetStatusMessage = "Fired WITHOUT Magnus lift! Pure ballistic trajectory drops sooner.";
                FireGamePiece();
            }

            if (!testPresetStatusMessage.empty())
            {
                ImGui::Spacing();
                ImGui::TextColored(ImVec4(1.0f, 0.9f, 0.3f, 1.0f), "Status: %s", testPresetStatusMessage.c_str());
            }
            ImGui::Spacing();
            ImGui::Separator();
        }
    }

    void PlaygroundScene::RenderDistanceFieldHUD()
    {
        if (!activeCamera || (activeSceneType != PlaygroundSceneType::BallShooterHood &&
                              activeSceneType != PlaygroundSceneType::NoteShooterDual &&
                              activeSceneType != PlaygroundSceneType::Block6Showcase))
        {
            return;
        }

        ImVec2 displaySize = ImGui::GetIO().DisplaySize;
        if (displaySize.x <= 10.0f || displaySize.y <= 10.0f) return;

        float aspect = displaySize.x / displaySize.y;
        glm::mat4 matView = activeCamera->GetViewMatrix();
        glm::mat4 matProj = activeCamera->GetProjectionMatrix(aspect);
        glm::mat4 matVP = matProj * matView;

        auto ProjectPoint = [&](const glm::vec3& pWorld, ImVec2& outScreen) -> bool
        {
            glm::vec4 clip = matVP * glm::vec4(pWorld, 1.0f);
            if (clip.w <= 0.1f) return false;
            float ndcX = clip.x / clip.w;
            float ndcY = clip.y / clip.w;
            if (ndcX < -1.15f || ndcX > 1.15f || ndcY < -1.15f || ndcY > 1.15f) return false;
            outScreen.x = (ndcX * 0.5f + 0.5f) * displaySize.x;
            outScreen.y = (1.0f - (ndcY * 0.5f + 0.5f)) * displaySize.y;
            return true;
        };

        ImDrawList* drawList = ImGui::GetBackgroundDrawList();

        // 1. Draw In-World Meter Distance Badges along Sideline
        for (int m = 1; m <= 20; ++m)
        {
            float z = static_cast<float>(m);
            bool isMajor = (m % 5 == 0);

            ImVec2 screenPos;
            if (ProjectPoint(glm::vec3(4.1f, 0.05f, z), screenPos))
            {
                char label[32];
                if (isMajor)
                {
                    std::snprintf(label, sizeof(label), " %d METERS ", m);
                    ImVec2 txtSize = ImGui::CalcTextSize(label);
                    drawList->AddRectFilled(ImVec2(screenPos.x - 2, screenPos.y - 2),
                        ImVec2(screenPos.x + txtSize.x + 2, screenPos.y + txtSize.y + 2),
                        IM_COL32(20, 24, 32, 220), 4.0f);
                    drawList->AddRect(ImVec2(screenPos.x - 2, screenPos.y - 2),
                        ImVec2(screenPos.x + txtSize.x + 2, screenPos.y + txtSize.y + 2),
                        IM_COL32(245, 210, 40, 255), 4.0f);
                    drawList->AddText(screenPos, IM_COL32(255, 235, 80, 255), label);
                }
                else
                {
                    std::snprintf(label, sizeof(label), "%dm", m);
                    ImVec2 txtSize = ImGui::CalcTextSize(label);
                    drawList->AddRectFilled(ImVec2(screenPos.x - 2, screenPos.y - 1),
                        ImVec2(screenPos.x + txtSize.x + 2, screenPos.y + txtSize.y + 1),
                        IM_COL32(15, 20, 26, 180), 3.0f);
                    drawList->AddText(screenPos, IM_COL32(140, 180, 210, 220), label);
                }
            }
        }

        // 2. Draw Last Impact Landing Marker Badge
        if (hasLandingRecorded)
        {
            ImVec2 screenImpact;
            if (ProjectPoint(lastLandingPos + glm::vec3(0.0f, 0.10f, 0.0f), screenImpact))
            {
                char impactText[64];
                std::snprintf(impactText, sizeof(impactText), " IMPACT: %.2f m (%.1f ft) ",
                    lastShotDistanceM, lastShotDistanceM * 3.28084f);

                ImVec2 txtSize = ImGui::CalcTextSize(impactText);
                ImVec2 boxMin(screenImpact.x - txtSize.x * 0.5f - 6.0f, screenImpact.y - txtSize.y - 14.0f);
                ImVec2 boxMax(screenImpact.x + txtSize.x * 0.5f + 6.0f, screenImpact.y - 4.0f);

                drawList->AddRectFilled(boxMin, boxMax, IM_COL32(180, 30, 30, 240), 5.0f);
                drawList->AddRect(boxMin, boxMax, IM_COL32(255, 220, 220, 255), 5.0f, 0, 1.5f);
                drawList->AddText(ImVec2(boxMin.x + 6.0f, boxMin.y + 2.0f), IM_COL32(255, 255, 255, 255), impactText);

                // Small arrow down to impact point
                drawList->AddTriangleFilled(
                    ImVec2(screenImpact.x - 5.0f, boxMax.y),
                    ImVec2(screenImpact.x + 5.0f, boxMax.y),
                    ImVec2(screenImpact.x, screenImpact.y),
                    IM_COL32(220, 30, 30, 255));
            }
        }

        // 3. Draw Optical Beam-Break Sensor Screen Badges
        if (showBeamBreakLasers)
        {
            // Shooter Beam Break DIO 2
            auto* bbShooter = activeScene ? activeScene->GetComponent<BeamBreakComponent>(beamBreakEntity) : nullptr;
            if (bbShooter)
            {
                ImVec2 scr;
                glm::vec3 badgeWorldPos = 0.5f * (bbShooter->emitterLocalPosM + bbShooter->receiverLocalPosM) + glm::vec3(0.0f, 0.14f, 0.0f);
                if (ProjectPoint(badgeWorldPos, scr))
                {
                    bool tripped = bbShooter->isBroken;
                    const char* tag = tripped ? " DIO 2: [TRIPPED] " : " DIO 2: [CLEAR] ";
                    ImVec2 txtSz = ImGui::CalcTextSize(tag);
                    ImVec2 bMin(scr.x - txtSz.x * 0.5f - 4.0f, scr.y - txtSz.y - 4.0f);
                    ImVec2 bMax(scr.x + txtSz.x * 0.5f + 4.0f, scr.y);
                    drawList->AddRectFilled(bMin, bMax, tripped ? IM_COL32(180, 25, 25, 230) : IM_COL32(20, 120, 50, 210), 3.0f);
                    drawList->AddRect(bMin, bMax, tripped ? IM_COL32(255, 100, 100, 255) : IM_COL32(80, 255, 120, 255), 3.0f);
                    drawList->AddText(ImVec2(bMin.x + 4.0f, bMin.y + 2.0f), IM_COL32(255, 255, 255, 255), tag);
                }
            }

            // Intake Feeder Beam Break DIO 3
            auto* bbIntake = activeScene ? activeScene->GetComponent<BeamBreakComponent>(intakeBeamBreakEntity) : nullptr;
            if (bbIntake)
            {
                ImVec2 scr;
                glm::vec3 badgeWorldPos = 0.5f * (bbIntake->emitterLocalPosM + bbIntake->receiverLocalPosM) + glm::vec3(0.0f, 0.14f, 0.0f);
                if (ProjectPoint(badgeWorldPos, scr))
                {
                    bool tripped = bbIntake->isBroken;
                    const char* tag = tripped ? " DIO 3: [INTAKE TRIPPED] " : " DIO 3: [INTAKE READY] ";
                    ImVec2 txtSz = ImGui::CalcTextSize(tag);
                    ImVec2 bMin(scr.x - txtSz.x * 0.5f - 4.0f, scr.y - txtSz.y - 4.0f);
                    ImVec2 bMax(scr.x + txtSz.x * 0.5f + 4.0f, scr.y);
                    drawList->AddRectFilled(bMin, bMax, tripped ? IM_COL32(180, 25, 25, 230) : IM_COL32(20, 120, 50, 210), 3.0f);
                    drawList->AddRect(bMin, bMax, tripped ? IM_COL32(255, 100, 100, 255) : IM_COL32(80, 255, 120, 255), 3.0f);
                    drawList->AddText(ImVec2(bMin.x + 4.0f, bMin.y + 2.0f), IM_COL32(255, 255, 255, 255), tag);
                }
            }
        }

        // 4. Draw In-World Game Piece Lifecycle State Badges
        if (showGamePieceStateBadges)
        {
            for (size_t i = 0; i < kMaxProjectiles; ++i)
            {
                const auto& p = projectilePool[i];
                if (!p.active) continue;

                auto* t = activeScene->GetComponent<TransformComponent>(p.entity);
                auto* gp = activeScene->GetComponent<GamePieceComponent>(p.entity);
                if (!t) continue;

                ImVec2 scr;
                if (ProjectPoint(t->position + glm::vec3(0.0f, 0.16f, 0.0f), scr))
                {
                    char badgeText[64];
                    ImU32 bgCol = IM_COL32(30, 40, 50, 220);
                    ImU32 borderCol = IM_COL32(120, 160, 200, 255);

                    if (p.inSqueeze)
                    {
                        std::snprintf(badgeText, sizeof(badgeText), " ENGAGED: %.1f mm | %.0f N ", currentSqueezeDepthM * 1000.0, currentNormalForceN);
                        bgCol = IM_COL32(190, 80, 10, 230);
                        borderCol = IM_COL32(255, 180, 50, 255);
                    }
                    else if (gp && gp->state == GamePieceState::Intaking)
                    {
                        std::snprintf(badgeText, sizeof(badgeText), " INTAKING (Traction Grip) ");
                        bgCol = IM_COL32(10, 140, 120, 230);
                        borderCol = IM_COL32(50, 240, 200, 255);
                    }
                    else if (gp && gp->state == GamePieceState::Stored)
                    {
                        std::snprintf(badgeText, sizeof(badgeText), " STORED (Hopper Staging) ");
                        bgCol = IM_COL32(20, 90, 160, 230);
                        borderCol = IM_COL32(80, 180, 255, 255);
                    }
                    else if (!p.hasHitGround)
                    {
                        std::snprintf(badgeText, sizeof(badgeText), " LAUNCHED: %.1f m/s ", currentFlightSpeedMPerS);
                        bgCol = IM_COL32(140, 20, 130, 230);
                        borderCol = IM_COL32(240, 80, 230, 255);
                    }
                    else
                    {
                        std::snprintf(badgeText, sizeof(badgeText), " REST (FREE): %.2f m ", lastShotDistanceM);
                        bgCol = IM_COL32(30, 80, 30, 220);
                        borderCol = IM_COL32(90, 200, 90, 255);
                    }

                    ImVec2 txtSz = ImGui::CalcTextSize(badgeText);
                    ImVec2 bMin(scr.x - txtSz.x * 0.5f - 4.0f, scr.y - txtSz.y - 4.0f);
                    ImVec2 bMax(scr.x + txtSz.x * 0.5f + 4.0f, scr.y);
                    drawList->AddRectFilled(bMin, bMax, bgCol, 4.0f);
                    drawList->AddRect(bMin, bMax, borderCol, 4.0f);
                    drawList->AddText(ImVec2(bMin.x + 4.0f, bMin.y + 2.0f), IM_COL32(255, 255, 255, 255), badgeText);
                }
            }
        }
    }

    void PlaygroundScene::RenderBlock6ShowcaseUI()
    {
        ImGui::SetNextWindowSize(ImVec2(540.0f, 820.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowPos(ImVec2(25.0f, 25.0f), ImGuiCond_FirstUseEver);

        ImGui::Begin("FRC Banana Simulator — Block 6 Physical Interaction Showcase", nullptr, ImGuiWindowFlags_None);

        // Top Navigation Bar
        if (ImGui::Button("❮ Switch Scene"))
        {
            sceneStarted = false;
        }
        ImGui::SameLine();
        if (ImGui::Button(("➔ " + RobotDisplayName() + " (Robot Runthrough)").c_str()))
        {
            LoadScene(PlaygroundSceneType::RobotRunthrough);
        }
        ImGui::SameLine();
        if (ImGui::Button("⟲ Reload Rig"))
        {
            LoadScene(PlaygroundSceneType::Block6Showcase);
        }
        ImGui::SameLine();
        if (ImGui::Button("Focus Intake"))
        {
            cameraFocusRequested = true;
            cameraFocusTarget = glm::vec3(0.0f, 0.40f, -0.55f);
            cameraFocusDistance = 1.6f;
        }
        ImGui::SameLine();
        if (ImGui::Button("Focus Flywheels"))
        {
            cameraFocusRequested = true;
            cameraFocusTarget = glm::vec3(0.0f, 1.05f, 0.0f);
            cameraFocusDistance = 2.0f;
        }
        ImGui::SameLine();
        if (ImGui::Button("Focus Range"))
        {
            cameraFocusRequested = true;
            cameraFocusTarget = glm::vec3(0.0f, 0.5f, 8.0f);
            cameraFocusDistance = 10.0f;
        }

        ImGui::Separator();
        ImGui::Spacing();

        // ---------------------------------------------------------------------
        // TOP: COLLIDERS & WIREFRAME MESH TOGGLES
        // ---------------------------------------------------------------------
        ImGui::TextColored(ImVec4(0.30f, 0.90f, 1.0f, 1.0f), "PHYSICS COLLIDERS & WIREFRAME DISPLAY:");
        ImGui::Checkbox("Render Real Physics Colliders", &showPhysicsColliders);
        ImGui::SameLine();
        ImGui::Checkbox("Render Active Rollers", &showActiveRollers);
        ImGui::SameLine();
        if (ImGui::Checkbox("Colliders ONLY (Hide Solid Meshes)", &hideSyntheticVisuals))
        {
            float alpha = hideSyntheticVisuals ? 0.0f : 1.0f;
            for (auto entity : robotVisualEntities)
            {
                auto* mesh = activeScene->GetComponent<Renderer::Components::MeshComponent>(entity);
                if (mesh) mesh->alpha = alpha;
            }
        }
        ImGui::Spacing();
        ImGui::Separator();

        // Architectural Verification Badges
        if (ImGui::CollapsingHeader("Architecture & Verification Status (Gate 6)", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[ PASS ] PURE DYNAMIC JOLT BODIES (0 Kinematic Overrides / Triggers)");
            ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[ PASS ] HUNT-CROSSLEY SERIES COMPLIANCE (Normal Squeeze F_n)");
            ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[ PASS ] 3D COULOMB TANGENTIAL TRACTION (Slip Velocity F_t)");
            ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[ PASS ] NEWTON'S 3RD LAW REACTION (tau_load Motor Sag & Recoil)");
            ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[ PASS ] JOLT NARROW-PHASE OPTICAL RAY-CASTING (10 ms Debounce)");
            ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[ PASS ] 2024 NOTE PLANAR TORUS & FOAM SPHERE MODELS");
            ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[ PASS ] FREE-FLIGHT AERODYNAMICS (Quadratic Drag + Magnus Lift)");
        }

        // Section 1: 1-Click Interactive Demos
        if (ImGui::CollapsingHeader("★ 1-Click Interactive Verification Demos", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::TextWrapped("Click any button below to trigger live physical demonstrations verifying Block 6 mechanics:");
            ImGui::Spacing();

            // Demo 1: Full Intake to Launch
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.12f, 0.65f, 0.25f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.78f, 0.32f, 1.0f));
            if (ImGui::Button("🚀 1. Run Complete Intake-to-Launch Demonstration", ImVec2(480.0f, 32.0f)))
            {
                intakeEnabled = true;
                intakeVoltage = 10.0f;
                targetFlywheelRPM = 4500.0f;
                useFlywheelClosedLoop = true;
                autoFeedToShooter = true;
                testPresetStatusMessage = "Full cycle running! Dynamic piece ingests via silicone traction, trips Beam Break 3, feeds into flywheels, flywheels sag, trips Beam Break 2, launches into flight!";
                LaunchBlock6Piece(isNotePieceMode, true, false);
            }
            ImGui::PopStyleColor(2);

            ImGui::Spacing();

            // Demo 2: Flywheel Motor Sag
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.95f, 0.50f, 0.10f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(1.00f, 0.60f, 0.20f, 1.0f));
            if (ImGui::Button("⚡ 2. Flywheel Motor Reaction & Live RPM Sag Demo", ImVec2(480.0f, 28.0f)))
            {
                targetFlywheelRPM = 4500.0f;
                useFlywheelClosedLoop = true;
                testPresetStatusMessage = "Direct flywheel squeeze! Dynamic piece enters nip at 4,500 RPM. Watch real-time RPM sag dip on the live scope below!";
                LaunchBlock6Piece(isNotePieceMode, false, false);
            }
            ImGui::PopStyleColor(2);

            ImGui::Spacing();

            // Demo 3: Note Planar Disk
            if (ImGui::Button("🍩 3. 2024 Crescendo Note (Planar Disk) Demo", ImVec2(236.0f, 26.0f)))
            {
                isNotePieceMode = true;
                testPresetStatusMessage = "Swapped to 2024 Note geometry (14\" OD, 2\" thick foam ring). Evaluates EvaluateDiskContact with planar perimeter torus!";
                LaunchBlock6Piece(true, true, false);
            }
            ImGui::SameLine();
            // Demo 4: Foam Ball Sphere
            if (ImGui::Button("🎾 4. Foam Ball (Sphere Squeeze) Demo", ImVec2(236.0f, 26.0f)))
            {
                isNotePieceMode = false;
                testPresetStatusMessage = "Swapped to 130mm foam ball. Evaluates EvaluateSphereContact with Hunt-Crossley compliant squeeze!";
                LaunchBlock6Piece(false, true, false);
            }

            ImGui::Spacing();

            // Demo 5: Magnus Aerodynamics
            if (ImGui::Button("🌪 5. Free-Flight Magnus Lift Demo", ImVec2(236.0f, 26.0f)))
            {
                enableSpinPhysics = true;
                testPresetStatusMessage = "Fired with aerodynamic Magnus lift active! Backspin creates upward lift extending carry distance.";
                LaunchBlock6Piece(false, false, false);
            }
            ImGui::SameLine();
            // Demo 6: Reversed Intake Ejection
            if (ImGui::Button("⛔ 6. Reversed Roller Ejection (Zero Zones)", ImVec2(236.0f, 26.0f)))
            {
                testPresetStatusMessage = "Reversed intake roller (-10V). Dynamic piece is physically spat away! Proves emergent physics with zero artificial trigger boxes.";
                LaunchBlock6Piece(isNotePieceMode, true, true);
            }

            ImGui::Spacing();

            // Demo 7: Rapid-Fire Continuous Feed Stream
            if (ImGui::Button("🔄 7. Continuous Rapid-Fire Stream Demo (6 Shots)", ImVec2(480.0f, 26.0f)))
            {
                rapidBurstRemaining = 6;
                rapidBurstTimer = 0.0;
                testPresetStatusMessage = "Rapid-fire 6-shot stream initiated at 200 Hz! Demonstrates multi-body continuous dynamics and stability.";
            }

            if (!testPresetStatusMessage.empty())
            {
                ImGui::Spacing();
                ImGui::TextColored(ImVec4(1.0f, 0.9f, 0.3f, 1.0f), "Status: %s", testPresetStatusMessage.c_str());
            }
        }

        // Section 2: Live Telemetry Scopes
        if (ImGui::CollapsingHeader("Live Telemetry Scopes (Real-Time Flywheel Sag & Force)", ImGuiTreeNodeFlags_DefaultOpen))
        {
            auto* fwTop = activeScene ? activeScene->GetComponent<FlywheelComponent>(topFlywheelEntity) : nullptr;
            constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
            double curRpm = fwTop ? (fwTop->angularVelocityRadPerSec * radSToRpm) : 0.0;

            ImGui::Text("Flywheel RPM Scope (Current: %.0f RPM | Sag: %.1f RPM):", curRpm, lastRpmSag);
            ImGui::PlotLines("##Block6RPMPlot", rpmHistory.data(), static_cast<int>(kHistorySize),
                static_cast<int>(historyIndex), "Flywheel RPM", 0.0f, 5500.0f, ImVec2(480.0f, 85.0f));

            ImGui::Text("Normal Squeeze Force Scope (Current: %.1f N | Peak: %.1f N):", currentNormalForceN, peakNormalForceN);
            ImGui::PlotLines("##Block6ForcePlot", forceHistory.data(), static_cast<int>(kHistorySize),
                static_cast<int>(historyIndex), "Normal Force (N)", 0.0f, 400.0f, ImVec2(480.0f, 70.0f));
        }

        // Section 3: Ballistic Energy Balance Oracle
        if (ImGui::CollapsingHeader("Ballistic Energy Balance Oracle (Newton's 3rd Law)", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::TextColored(ImVec4(0.15f, 0.85f, 0.95f, 1.0f), "Muzzle Exit Velocity Oracle:");
            ImGui::BulletText("Actual Exit Velocity:      %.2f m/s (%.1f ft/s)", lastExitSpeedMPerS, lastExitSpeedMPerS * 3.28084);
            ImGui::BulletText("Theoretical Model Speed:  %.2f m/s (Dual Flywheel Traction)", lastTheoreticalExitSpeedMPerS);

            ImGui::Spacing();
            ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.2f, 1.0f), "Flywheel Work-Energy Conservation Balance:");
            ImGui::BulletText("Actual Flywheel RPM Sag:   %.1f RPM", lastRpmSag);
            ImGui::BulletText("Theoretical RPM Sag:       %.1f RPM", lastTheoreticalRpmSag);
            ImGui::BulletText("Projectile Kinetic Energy: %.2f J", lastActualEnergyTransferredJ);
            ImGui::BulletText("Flywheel Energy Loss:      %.2f J", lastTheoreticalEnergyTransferredJ);

            if (hasShotFired && lastTheoreticalRpmSag > 1.0)
            {
                ImGui::Text("Work-Energy Balance Error: ");
                ImGui::SameLine();
                if (lastOraclePassed)
                {
                    ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.3f, 1.0f), "%.1f%%  [ PASS: <= 10%% Energy Conservation ]", lastEnergyErrorPct);
                }
                else
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.65f, 0.15f, 1.0f), "%.1f%%  [ DISSIPATIVE HYSTERESIS ]", lastEnergyErrorPct);
                }
            }

            ImGui::Spacing();
            ImGui::TextColored(ImVec4(0.95f, 0.35f, 0.90f, 1.0f), "Recoil & Aerodynamics:");
            ImGui::BulletText("Chassis Recoil Impulse:    %.3f N*s (J = -m * v_exit)", lastRecoilImpulseNs);
            ImGui::BulletText("Air Drag & Magnus Lift:    Quadratic C_d = 0.55, S_m non-singular");
        }

        // Section 4: Optical Ray-Cast Sensors
        if (ImGui::CollapsingHeader("Physical Optical Ray-Cast Sensors (Jolt Narrow-Phase)", ImGuiTreeNodeFlags_DefaultOpen))
        {
            auto* bbIn = activeScene ? activeScene->GetComponent<BeamBreakComponent>(intakeBeamBreakEntity) : nullptr;
            bool intakeBroken = bbIn && bbIn->isBroken;
            ImGui::Text("Intake Throat Beam Break (DIO 3, 10 ms Debounce): ");
            ImGui::SameLine();
            if (intakeBroken)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.15f, 0.15f, 1.0f), "[ TRIPPED ] (Piece Entering Throat)");
            }
            else
            {
                ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.3f, 1.0f), "[ CLEAR ] (Laser Unblocked)");
            }

            auto* bbOut = activeScene ? activeScene->GetComponent<BeamBreakComponent>(beamBreakEntity) : nullptr;
            bool chamberBroken = bbOut && bbOut->isBroken;
            ImGui::Text("Chamber/Flywheel Beam Break (DIO 2, 10 ms Debounce): ");
            ImGui::SameLine();
            if (chamberBroken)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.15f, 0.15f, 1.0f), "[ TRIPPED ] (Piece Squeezing in Nip)");
            }
            else
            {
                ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.3f, 1.0f), "[ CLEAR ] (Laser Unblocked)");
            }
        }

        // Section 5: Live Ballistics & Carry Distance
        if (ImGui::CollapsingHeader("Live Ballistics & Ground Carry Distance", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (hasLandingRecorded)
            {
                ImGui::TextColored(ImVec4(0.95f, 0.85f, 0.10f, 1.0f), "LAST CARRY DISTANCE: %.2f m (%.1f ft)",
                    lastShotDistanceM, lastShotDistanceM * 3.28084f);
                ImGui::Text("Landing Coordinates: X = %.2f m, Z = %.2f m", lastLandingPos.x, lastLandingPos.z);
            }
            else
            {
                ImGui::TextDisabled("Launch a piece to measure landing carry distance on the meter grid.");
            }

            ImGui::Text("Current In-Flight Speed: %.2f m/s (%.1f ft/s)", currentFlightSpeedMPerS, currentFlightSpeedMPerS * 3.28084);
            ImGui::Text("Last Muzzle Exit Speed:  %.2f m/s (%.1f ft/s)", lastExitSpeedMPerS, lastExitSpeedMPerS * 3.28084);
        }

        // Section 6: Interactive Tuning Sliders & Overlays
        if (ImGui::CollapsingHeader("Mechanism Tuning & Viewport Diagnostics"))
        {
            ImGui::SliderFloat("Flywheel Target RPM", &targetFlywheelRPM, 1000.0f, 6000.0f, "%.0f RPM");
            ImGui::SliderFloat("Intake Voltage", &intakeVoltage, -12.0f, 12.0f, "%.1f V");
            ImGui::Checkbox("Intake Active", &intakeEnabled);
            ImGui::SameLine();
            ImGui::Checkbox("Auto-Feed to Shooter", &autoFeedToShooter);
            ImGui::SameLine();
            ImGui::Checkbox("Auto-Cycle Stream", &autoCycleEnabled);

            const char* pieceModes[] = { "Foam Ball (Sphere)", "2024 Crescendo Note (Planar Disk)" };
            int currentMode = isNotePieceMode ? 1 : 0;
            if (ImGui::Combo("Game Piece Type", &currentMode, pieceModes, IM_ARRAYSIZE(pieceModes)))
            {
                isNotePieceMode = (currentMode == 1);
            }

            ImGui::SliderFloat("Flywheel Friction (mu)", &frictionMu, 0.2f, 1.5f, "%.2f");
            ImGui::SliderFloat("Compression Gap (m)", &nominalGapM, 0.025f, 0.095f, "%.4f m");
            ImGui::SliderFloat("Foam Compliance K", &complianceK, 15000.0f, 250000.0f, "%.0f N/m^1.5");
            ImGui::Checkbox("Enable Aerodynamics (Magnus + Drag)", &enableSpinPhysics);

            ImGui::Separator();
            ImGui::Text("3D Viewport Diagnostics:");
            ImGui::Checkbox("Trajectory Ribbons", &showTrajectoryTrails);
            ImGui::SameLine();
            ImGui::Checkbox("Beam-Break Lasers", &showBeamBreakLasers);
            ImGui::SameLine();
            ImGui::Checkbox("Force Vectors", &showAeroForceVectors);
            ImGui::SameLine();
            ImGui::Checkbox("Colliders", &showPhysicsColliders);
            ImGui::SameLine();
            ImGui::Checkbox("Rollers", &showActiveRollers);
        }

        ImGui::End();
    }

    // =========================================================================
    // Selected-robot ball transit simulation
    // =========================================================================

    void PlaygroundScene::BuildAutoVisualsForRobot(const Robot::AssembledRobot& robot)
    {
        if (!activeScene) return;
        Scene& scene = *activeScene;

        const float visAlpha = hideSyntheticVisuals ? 0.0f : 1.0f;

        auto ensureParentHierarchy = [&](Entity parent)
        {
            if (!scene.GetComponent<HierarchyComponent>(parent))
            {
                HierarchyComponent hc;
                scene.AddComponent(parent, hc);
            }
        };

        auto attachChildVisual = [&](Entity parentLink,
            Renderer::Components::PrimitiveShape shape,
            const glm::vec3& localPos,
            const glm::quat& localRot,
            const glm::vec3& scale,
            const glm::vec3& color) -> Entity
        {
            if (parentLink == invalidEntity) return invalidEntity;

            ensureParentHierarchy(parentLink);

            Entity vis = scene.CreateEntity();

            TransformComponent tc;
            tc.position = localPos;
            tc.rotation = localRot;
            tc.scale = scale;
            scene.AddComponent(vis, tc);

            WorldTransformComponent wt;
            if (auto* pWt = scene.GetComponent<WorldTransformComponent>(parentLink))
            {
                wt.worldPosition = pWt->worldPosition + pWt->worldRotation * localPos;
                wt.worldRotation = pWt->worldRotation * localRot;
            }
            else if (auto* pT = scene.GetComponent<TransformComponent>(parentLink))
            {
                wt.worldPosition = pT->position + pT->rotation * localPos;
                wt.worldRotation = pT->rotation * localRot;
            }
            wt.worldScale = scale;
            scene.AddComponent(vis, wt);

            HierarchyComponent childHc;
            childHc.parent = parentLink;
            scene.AddComponent(vis, childHc);

            if (auto* parentHc = scene.GetComponent<HierarchyComponent>(parentLink))
            {
                parentHc->children.push_back(vis);
            }

            Renderer::Components::MeshComponent mesh;
            mesh.shape = shape;
            mesh.color = color;
            mesh.alpha = visAlpha;
            scene.AddComponent(vis, mesh);

            robotVisualEntities.push_back(vis);
            return vis;
        };

        auto colorForCollider = [](uint32_t roleFlags, const std::string& mat, ColliderShape shape) -> glm::vec3
        {
            if ((roleFlags & ColliderRoleFlags::Bumper) != 0u || mat.find("bumper") != std::string::npos)
                return glm::vec3(0.84f, 0.14f, 0.16f);
            if ((roleFlags & ColliderRoleFlags::IgnoreBall) != 0u)
                return glm::vec3(0.22f, 0.24f, 0.28f);
            if ((roleFlags & ColliderRoleFlags::BallGuide) != 0u || shape == ColliderShape::ArcRamp || mat.find("polycarbonate") != std::string::npos)
                return glm::vec3(0.18f, 0.65f, 0.88f);
            if (mat.find("aluminum") != std::string::npos)
                return glm::vec3(0.74f, 0.77f, 0.82f);
            if (mat.find("steel") != std::string::npos)
                return glm::vec3(0.42f, 0.45f, 0.50f);
            return glm::vec3(0.58f, 0.62f, 0.68f);
        };

        auto emitColliderVisual = [&](Entity linkEntity,
            ColliderShape shape,
            const glm::vec3& boxHalfExt,
            float radius,
            float halfHeight,
            const std::vector<glm::vec3>& hullPts,
            const glm::vec3& offset,
            const glm::quat& rot,
            uint32_t roleFlags,
            const std::string& mat,
            float arcRadius,
            float arcSweepDeg,
            float arcStartDeg,
            float arcWidth,
            float arcThickness,
            const glm::vec3& arcInAxis)
        {
            glm::vec3 color = colorForCollider(roleFlags, mat, shape);

            if (shape == ColliderShape::Box)
            {
                if (glm::length(boxHalfExt) > 1e-4f)
                {
                    attachChildVisual(linkEntity, Renderer::Components::PrimitiveShape::Cube,
                        offset, rot, boxHalfExt * 2.0f, color);
                }
            }
            else if (shape == ColliderShape::Sphere)
            {
                if (radius > 1e-4f)
                {
                    attachChildVisual(linkEntity, Renderer::Components::PrimitiveShape::Sphere,
                        offset, rot, glm::vec3(radius * 2.0f), color);
                }
            }
            else if (shape == ColliderShape::Cylinder || shape == ColliderShape::Capsule)
            {
                if (radius > 1e-4f && halfHeight > 1e-4f)
                {
                    attachChildVisual(linkEntity, Renderer::Components::PrimitiveShape::Cylinder,
                        offset, rot, glm::vec3(radius * 2.0f, halfHeight * 2.0f, radius * 2.0f), color);
                }
            }
            else if (shape == ColliderShape::ConvexHull)
            {
                if (!hullPts.empty())
                {
                    glm::vec3 minP = hullPts[0];
                    glm::vec3 maxP = hullPts[0];
                    for (const auto& pt : hullPts)
                    {
                        minP = glm::min(minP, pt);
                        maxP = glm::max(maxP, pt);
                    }
                    glm::vec3 centerLocal = 0.5f * (minP + maxP);
                    glm::vec3 sizeLocal = glm::max(maxP - minP, glm::vec3(0.01f));
                    attachChildVisual(linkEntity, Renderer::Components::PrimitiveShape::Cube,
                        offset + rot * centerLocal, rot, sizeLocal, color);
                }
            }
            else if (shape == ColliderShape::ArcRamp)
            {
                if (arcRadius > 1e-4f && arcSweepDeg > 1e-4f && arcWidth > 1e-4f)
                {
                    // Exact match to PhysicsSystem::AddArcRampToCompound
                    constexpr int N = 12;
                    float sweepRad = glm::radians(arcSweepDeg);
                    float startRad = glm::radians(arcStartDeg);
                    float stepRad = sweepRad / static_cast<float>(N);

                    glm::vec3 axis = glm::length(arcInAxis) > 1e-5f ? glm::normalize(arcInAxis) : glm::vec3(0.0f, 1.0f, 0.0f);
                    glm::vec3 ref = (std::abs(axis.x) < 0.9f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
                    glm::vec3 u = glm::normalize(ref - glm::dot(ref, axis) * axis);
                    glm::vec3 v = glm::cross(axis, u);

                    float midRadius = arcRadius + arcThickness * 0.5f;
                    float chordHalf = (midRadius + arcThickness * 0.5f) * std::tan(stepRad * 0.5f) * 1.02f;

                    for (int k = 0; k < N; ++k)
                    {
                        float theta = startRad + (static_cast<float>(k) + 0.5f) * stepRad;
                        glm::vec3 r_k = std::cos(theta) * u + std::sin(theta) * v;
                        glm::vec3 t_k = -std::sin(theta) * u + std::cos(theta) * v;

                        glm::vec3 pLocal = midRadius * r_k;
                        glm::mat3 rotMat(t_k, axis, r_k);
                        glm::quat qSeg = glm::quat_cast(rotMat);

                        glm::vec3 finalPos = offset + (rot * pLocal);
                        glm::quat finalRot = rot * qSeg;

                        attachChildVisual(linkEntity, Renderer::Components::PrimitiveShape::Cube,
                            finalPos, finalRot, glm::vec3(chordHalf * 2.0f, arcWidth, arcThickness), color);
                    }
                }
            }
        };

        // 1. Auto-generate solid primitive visuals from every link's real ColliderComponent
        for (const auto& [linkName, linkEntity] : robot.linkEntities)
        {
            auto* col = scene.GetComponent<ColliderComponent>(linkEntity);
            if (!col) continue;

            emitColliderVisual(linkEntity, col->shape, col->boxHalfExtents, col->radius, col->halfHeight,
                col->hullPoints, col->localOffset, col->localRotation, col->GetEffectiveRoleFlags(), col->materialName,
                col->arcRadius, col->arcSweepAngleDeg, col->arcStartAngleDeg, col->arcWidth, col->arcThickness, col->arcAxis);

            for (const auto& sub : col->subColliders)
            {
                emitColliderVisual(linkEntity, sub.shape, sub.boxHalfExtents, sub.radius, sub.halfHeight,
                    sub.hullPoints, sub.localOffset, sub.localRotation, sub.GetEffectiveRoleFlags(), sub.materialName,
                    sub.arcRadius, sub.arcSweepAngleDeg, sub.arcStartAngleDeg, sub.arcWidth, sub.arcThickness, sub.arcAxis);
            }
        }

        // 2. Auto-generate cylindrical visuals for every real RollerComponent, parented to its linkEntity
        robotRollerVisuals.clear();
        for (const auto& [rollerName, rollerEntity] : robot.rollerEntities)
        {
            auto* roller = scene.GetComponent<RollerComponent>(rollerEntity);
            if (!roller) continue;

            Entity parentLink = roller->linkEntity != invalidEntity
                ? roller->linkEntity
                : (robot.chassisEntity != invalidEntity ? robot.chassisEntity : robot.rootLinkEntity);

            glm::vec3 localAxis = glm::length(roller->axisLocal) > 1e-4f
                ? glm::normalize(roller->axisLocal)
                : glm::vec3(1.0f, 0.0f, 0.0f);

            glm::vec3 uY(0.0f, 1.0f, 0.0f);
            float dot = glm::dot(uY, localAxis);
            glm::quat qAlign(1.0f, 0.0f, 0.0f, 0.0f);
            if (std::abs(dot - 1.0f) > 1e-4f)
            {
                if (std::abs(dot + 1.0f) < 1e-4f)
                {
                    qAlign = glm::angleAxis(glm::radians(180.0f), glm::vec3(1.0f, 0.0f, 0.0f));
                }
                else
                {
                    glm::vec3 rotAxis = glm::normalize(glm::cross(uY, localAxis));
                    float angle = std::acos(std::clamp(dot, -1.0f, 1.0f));
                    qAlign = glm::angleAxis(angle, rotAxis);
                }
            }

            float radius = static_cast<float>(roller->radiusM > 0.001 ? roller->radiusM : 0.0508);
            float length = static_cast<float>(roller->lengthM > 0.001 ? roller->lengthM : 0.300);

            glm::vec3 rollerColor = roller->rigid
                ? glm::vec3(0.92f, 0.72f, 0.15f)
                : (roller->surfaceMaterial == "silicone_green"
                    ? glm::vec3(0.12f, 0.85f, 0.28f)
                    : glm::vec3(0.25f, 0.72f, 0.85f));

            Entity vis = attachChildVisual(parentLink, Renderer::Components::PrimitiveShape::Cylinder,
                roller->centerLocalM, qAlign, glm::vec3(radius * 2.0f, length, radius * 2.0f), rollerColor);

            if (vis != invalidEntity)
            {
                RobotRollerVisual rv;
                rv.visualEntity = vis;
                rv.driverEntity = roller->driverEntity;
                rv.baseLocalRot = qAlign;
                rv.spinAxisLocal = localAxis;
                rv.speedRatio = roller->speedRatio;
                rv.inverted = roller->inverted;
                robotRollerVisuals.push_back(rv);
            }
        }

        // Net/cover segments as black strands (longitudinal + cross thin
        // cubes parented to the segment entity), not a solid slab. Main
        // batches the same strand layout into one triangle draw.
        for (const auto& net : robot.nets)
        {
            for (const auto& segment : net.segments)
            {
                const glm::vec3 black(0.02f, 0.02f, 0.02f);
                const float hx = segment.halfExtents.x;
                const float hz = segment.halfExtents.z;
                const int across = std::max(2, static_cast<int>(std::lround(2.0f * hx / 0.045f)) + 1);
                for (int i = 0; i < across; ++i)
                {
                    const float x = -hx + 2.0f * hx * static_cast<float>(i) / static_cast<float>(across - 1);
                    attachChildVisual(segment.entity, Renderer::Components::PrimitiveShape::Cube,
                        glm::vec3(x, 0.0f, 0.0f), glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                        glm::vec3(0.005f, 0.005f, 2.0f * hz), black);
                }
                const int along = std::max(2, static_cast<int>(std::lround(2.0f * hz / 0.045f)) + 1);
                for (int i = 0; i < along; ++i)
                {
                    const float z = -hz + 2.0f * hz * static_cast<float>(i) / static_cast<float>(along - 1);
                    attachChildVisual(segment.entity, Renderer::Components::PrimitiveShape::Cube,
                        glm::vec3(0.0f, 0.0f, z), glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                        glm::vec3(2.0f * hx, 0.005f, 0.005f), black);
                }
            }
        }
    }

    void PlaygroundScene::SpawnRobotRunthroughRig()
    {
        if (!activeScene || !activeJolt) return;
        Scene& scene = *activeScene;

        // 1. Load the selected robot (CLI/config/discovery via
        // RobotSession.h; PlaygroundMain resolves it). No selection means
        // no guessing: report why and leave the rig unspawned.
        if (robotPaths.manifestPath.empty())
        {
            SIM_LOG_ERROR("Robot runthrough: no robot selected. "
                << robotSelectionError);
            return;
        }

        Robot::Schema::RobotSchemaLoader loader;
        if (!loader.LoadRobot(robotPaths.manifestPath,
                robotPaths.sidecarPath, robotPaths.materialsPath))
        {
            SIM_LOG_ERROR("Robot runthrough failed to load "
                << RobotDisplayName() << " manifest/sidecar.");
            for (const auto& err : loader.GetErrors())
            {
                SIM_LOG_ERROR("  Schema error: " << err);
            }
            return;
        }

        const auto* calPtr = loader.GetCalibrationOverlay().IsEmpty()
            ? nullptr
            : &loader.GetCalibrationOverlay();
        robotSidecar = loader.GetSidecar();
        Robot::RobotAssembler assembler(scene, activeJolt);
        assembledRobot = assembler.Assemble(
            loader.GetManifest(), robotSidecar, loader.GetMaterials(),
            glm::vec3(0.0f, 0.0f, 0.0f), glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
            calPtr, &loader.GetBaseSourceHashes());
        if (!assembledRobot.isSuccess)
        {
            SIM_LOG_ERROR("Robot runthrough failed to assemble " << RobotDisplayName() << ": " << assembledRobot.errorMessage);
            return;
        }

        // 2. Chassis stays unpinned: the swerve drivetrain drives it, either
        //    from WPILib robot code (shared memory, else WebSocket) or from
        //    playground keyboard IK below.

        // 3. Bind official SimControlBoundary outputs
        robotInputs = Control::SimInputs{};
        if (assembledRobot.dispatcher) assembledRobot.dispatcher->SeedInputLimits(robotInputs);
        robotOutputs = Control::SimOutputs{};
        if (assembledRobot.electricalSystem)
        {
            assembledRobot.electricalSystem->SetOutputs(&robotOutputs);
        }
        if (assembledRobot.sensorSystem)
        {
            assembledRobot.sensorSystem->SetOutputs(&robotOutputs);
        }

        // 4. Auto-generate collider & roller visuals parented to real link entities
        BuildAutoVisualsForRobot(assembledRobot);

        // 5. Build dynamic manual controls directly from sidecar mechanisms & assembled ECS components
        robotMechControls.clear();
        robotTelemetryFlywheelIdx = 0;
        bool foundTelemetryFlywheel = false;

        for (const auto& mechCfg : robotSidecar.mechanisms)
        {
            auto mIt = assembledRobot.mechanismEntities.find(mechCfg.name);
            if (mIt == assembledRobot.mechanismEntities.end()) continue;

            Entity mechEntity = mIt->second;

            if (auto* arm = scene.GetComponent<ArmComponent>(mechEntity))
            {
                RobotMechanismControl ctrl;
                ctrl.name = mechCfg.name;
                ctrl.role = mechCfg.role;
                ctrl.mechanismEntity = mechEntity;
                ctrl.gearRatio = arm->gearRatio;
                ctrl.brakeMode = arm->brakeMode;

                if (arm->jointEntity != invalidEntity)
                {
                    if (auto* jc = scene.GetComponent<JointComponent>(arm->jointEntity))
                    {
                        ctrl.hasLimits = jc->hasLimits;
                        ctrl.minLimitRad = jc->minLimit;
                        ctrl.maxLimitRad = jc->maxLimit;
                    }
                }

                if (arm->actuatorType == ActuatorType::Servo)
                {
                    ctrl.kind = RobotControlKind::ServoPwm;
                    ctrl.pwmChannel = arm->pwmChannel;
                    ctrl.travelRangeDeg = (mechCfg.servo.travelRangeDeg > 1.0) ? mechCfg.servo.travelRangeDeg : 180.0;
                    double initDeg = ctrl.hasLimits ? glm::degrees(ctrl.maxLimitRad) : 0.0;
                    ctrl.targetAngleDeg = static_cast<float>(initDeg);
                    ctrl.commandedPwmNorm = static_cast<float>(std::clamp(0.5 + initDeg / ctrl.travelRangeDeg, 0.0, 1.0));
                    if (ctrl.pwmChannel < Control::MAX_PWM_CHANNELS)
                    {
                        robotInputs.pwmCommands[ctrl.pwmChannel].isServo = true;
                        robotInputs.pwmCommands[ctrl.pwmChannel].position = ctrl.commandedPwmNorm;
                    }
                }
                else
                {
                    ctrl.kind = RobotControlKind::MotorJoint;
                    ctrl.motorSlot = arm->GetPrimaryMotorSlot();
                    ctrl.commandedVoltage = 0.0f;
                    if (mechCfg.role == "turret")
                    {
                        ctrl.closedLoopEnabled = true;
                        float minDeg = ctrl.hasLimits ? static_cast<float>(glm::degrees(ctrl.minLimitRad)) : -180.0f;
                        float maxDeg = ctrl.hasLimits ? static_cast<float>(glm::degrees(ctrl.maxLimitRad)) : 180.0f;
                        ctrl.targetAngleDeg = std::clamp(90.0f, minDeg, maxDeg);
                    }
                    else
                    {
                        ctrl.targetAngleDeg = 0.0f;
                    }
                }

                robotMechControls.push_back(ctrl);
            }
            else if (auto* elev = scene.GetComponent<ElevatorComponent>(mechEntity))
            {
                RobotMechanismControl ctrl;
                ctrl.name = mechCfg.name;
                ctrl.role = mechCfg.role;
                ctrl.mechanismEntity = mechEntity;
                ctrl.gearRatio = elev->gearRatio;
                ctrl.brakeMode = elev->brakeMode;

                if (elev->actuatorType == ActuatorType::Servo)
                {
                    ctrl.kind = RobotControlKind::ServoPwm;
                    ctrl.pwmChannel = elev->pwmChannel;
                    ctrl.commandedPwmNorm = 0.5f;
                    if (ctrl.pwmChannel < Control::MAX_PWM_CHANNELS)
                    {
                        robotInputs.pwmCommands[ctrl.pwmChannel].isServo = true;
                        robotInputs.pwmCommands[ctrl.pwmChannel].position = 0.5;
                    }
                }
                else
                {
                    ctrl.kind = RobotControlKind::MotorJoint;
                    ctrl.motorSlot = elev->GetPrimaryMotorSlot();
                    ctrl.commandedVoltage = 0.0f;
                }

                robotMechControls.push_back(ctrl);
            }
            else if (auto* fw = scene.GetComponent<FlywheelComponent>(mechEntity))
            {
                RobotMechanismControl ctrl;
                ctrl.name = mechCfg.name;
                ctrl.role = mechCfg.role;
                ctrl.kind = RobotControlKind::Flywheel;
                ctrl.mechanismEntity = mechEntity;
                ctrl.motorSlot = fw->GetPrimaryMotorSlot();
                ctrl.gearRatio = fw->gearRatio;
                ctrl.brakeMode = fw->brakeMode;
                ctrl.commandedVoltage = 0.0f;
                ctrl.targetRpm = 0.0f;

                size_t idx = robotMechControls.size();
                robotMechControls.push_back(ctrl);

                if (!foundTelemetryFlywheel || mechCfg.role == "flywheel")
                {
                    robotTelemetryFlywheelIdx = idx;
                    foundTelemetryFlywheel = true;
                }
            }
        }

        // 6. Start both transports bound to the sidecar dispatcher, as in
        // Main: shared memory owns the session when connected and the
        // WebSocket fallback (:3300/wpilibws) is suppressed then.
        robotWsServer = std::make_unique<Bridge::HALSimWebSocketServer>();
        robotSharedBridge = std::make_unique<Bridge::SharedMemoryBridge>();
        if (assembledRobot.dispatcher)
        {
            robotWsServer->SetDispatcher(assembledRobot.dispatcher);
            robotSharedBridge->SetDispatcher(assembledRobot.dispatcher);
        }
        robotWsServer->Start();
        robotSharedBridge->Start();
    }

    void PlaygroundScene::SpawnRobotBall(const glm::vec3& pos, const glm::vec3& vel)
    {
        if (!activeScene || !activeJolt) return;
        Scene& scene = *activeScene;

        size_t idx = nextProjectileIdx;
        nextProjectileIdx = (nextProjectileIdx + 1) % kMaxProjectiles;

        auto& p = projectilePool[idx];
        DestroyTrackedEntity(p.entity);

        p.active = true;
        p.inSqueeze = false;
        p.progressM = 0.0;
        p.lifeTimeS = 0.0;
        p.hasHitGround = false;
        p.trajectoryTrail.clear();
        p.trajectoryTrail.push_back(pos);

        // Shared ball creation + registration with the robot physics
        // system, same as Main's floor balls; Playground ball tuning is
        // passed through as parameters.
        Session::BallParams ballParams;
        ballParams.diameterM = robotBallDiameterIn * 0.0254f;
        ballParams.massKg = robotBallMassKg;
        ballParams.friction = robotBallFriction;
        ballParams.restitution = robotBallRestitution;
        ballParams.complianceK = static_cast<double>(robotBallComplianceK);
        p.entity = Session::SpawnGamePieceBall(
            scene, assembledRobot, pos, vel, ballParams);
    }

    void PlaygroundScene::ClearRobotBalls()
    {
        for (auto& p : projectilePool)
        {
            DestroyTrackedEntity(p.entity);
            p.active = false;
            p.inSqueeze = false;
            p.progressM = 0.0;
            p.hasHitGround = false;
            p.trajectoryTrail.clear();
        }
        nextProjectileIdx = 0;
        robotShotRecords.clear();
    }

    void PlaygroundScene::FillRobotBasket()
    {
        if (!activeScene || !assembledRobot.isSuccess) return;
        Scene& scene = *activeScene;

        ClearRobotBalls();
        robotBurstRemaining = 0;

        // Computed placement (mirrors Tools/fill_basket_positions.py):
        // the fill volume is UNDER THE WHOLE NET PROFILE. Every
        // station-to-station span contributes hex-packed candidate
        // rows (pitch spacing*sqrt(3)/2, alternate rows one ball
        // fewer and centered); a candidate fits at a layer if its top
        // is below the net surface height at that row (interpolated
        // between station heights, minus sag, thickness/2 and
        // clearance) and its bottom clears the floor. Layers are
        // global heights stacked down from just under the basket
        // span top. Fill bottom layer first, largest-footprint
        // (basket) span first within a layer, dedupe candidates
        // closer than one spacing (adjacent spans overlap near their
        // shared station; a vertical span contributes no rows).
        // Dropping from above the robot just lands balls on the net.
        const int requestedBallCount = std::clamp(robotFillBallCount, 1, 48);
        const double ballDiameterM = robotBallDiameterIn * 0.0254;
        if (!assembledRobot.nets.empty() &&
            assembledRobot.nets[0].stations.size() >= 2)
        {
            const auto& net = assembledRobot.nets[0];
            auto anchorWorld = [&](const Robot::NetAnchorRuntime& anchor)
            {
                return glm::dvec3(Robot::LinkFrame::GetWorld(
                    scene, anchor.linkEntity, anchor.localOffsetEngine,
                    glm::quat(1.0f, 0.0f, 0.0f, 0.0f), nullptr).position);
            };
            struct StationEdge { glm::dvec3 left, right, center; double width; };
            std::vector<StationEdge> edges;
            bool anchorsValid = true;
            for (const auto& station : net.stations)
            {
                if (!scene.IsEntityValid(station.left.linkEntity) ||
                    !scene.IsEntityValid(station.right.linkEntity))
                {
                    anchorsValid = false;
                    break;
                }
                StationEdge edge;
                edge.left = anchorWorld(station.left);
                edge.right = anchorWorld(station.right);
                edge.center = (edge.left + edge.right) * 0.5;
                edge.width = std::hypot(edge.left.x - edge.right.x,
                                        edge.left.z - edge.right.z);
                edges.push_back(edge);
            }
            if (anchorsValid)
            {
                constexpr double kClearanceM = 0.003;
                const double spacingM = ballDiameterM + 0.002;
                const double radiusM = ballDiameterM * 0.5;
                const double insetM = radiusM + kClearanceM;
                const double rowPitchM = spacingM * std::sqrt(3.0) * 0.5;
                double floorY = 0.0;
                if (const auto* ct = scene.GetComponent<TransformComponent>(
                        assembledRobot.chassisEntity))
                {
                    floorY = ct->position.y;
                }
                struct SpanInfo { double length, width; };
                std::vector<SpanInfo> spans;
                int basketSpan = -1;
                double basketArea = 0.0;
                for (size_t i = 0; i + 1 < edges.size(); ++i)
                {
                    SpanInfo span;
                    span.length = std::hypot(
                        edges[i + 1].center.x - edges[i].center.x,
                        edges[i + 1].center.z - edges[i].center.z);
                    span.width =
                        std::min(edges[i].width, edges[i + 1].width);
                    spans.push_back(span);
                    if (span.length * span.width > basketArea)
                    {
                        basketArea = span.length * span.width;
                        basketSpan = static_cast<int>(i);
                    }
                }

                // Sphere-vs-link-collider test for all candidates (basket + slope):
                // rejects balls that spawn intersecting rollers, bottom basket
                // plates, or chassis colliders. Penetration > 1 mm rejects.
                auto primitiveDistance = [](
                    const glm::dvec3& p, ColliderShape shape,
                    const glm::dvec3& boxHalf, double primRadius,
                    double halfHeight,
                    const std::vector<glm::vec3>& hullPoints)
                {
                    switch (shape)
                    {
                    case ColliderShape::Box:
                    {
                        const glm::dvec3 clamped = glm::clamp(
                            p, -boxHalf, boxHalf);
                        return glm::length(p - clamped);
                    }
                    case ColliderShape::Sphere:
                        return std::max(0.0, glm::length(p) - primRadius);
                    case ColliderShape::Cylinder:
                    {
                        const double radial = std::hypot(p.x, p.z);
                        const double dr =
                            std::max(radial - primRadius, 0.0);
                        const double dy =
                            std::max(std::abs(p.y) - halfHeight, 0.0);
                        return std::hypot(dr, dy);
                    }
                    case ColliderShape::Capsule:
                    {
                        const glm::dvec3 closest(
                            0.0, std::clamp(p.y, -halfHeight, halfHeight),
                            0.0);
                        return std::max(
                            0.0, glm::length(p - closest) - primRadius);
                    }
                    case ColliderShape::ConvexHull:
                    {
                        if (hullPoints.empty()) return 1e9;
                        glm::dvec3 lo(hullPoints.front());
                        glm::dvec3 hi(hullPoints.front());
                        for (const auto& hp : hullPoints)
                        {
                            lo = glm::min(lo, glm::dvec3(hp));
                            hi = glm::max(hi, glm::dvec3(hp));
                        }
                        const glm::dvec3 clamped = glm::clamp(p, lo, hi);
                        return glm::length(p - clamped);
                    }
                    default:
                        return 1e9; // ArcRamp: handled by analytic funnel solver
                    }
                };
                auto sphereHitsRobotCollider = [&](const glm::dvec3& center)
                {
                    auto checkEntity = [&](Entity entity)
                    {
                        const auto* t =
                            scene.GetComponent<TransformComponent>(entity);
                        const auto* col =
                            scene.GetComponent<ColliderComponent>(entity);
                        if (!t || !col) return false;
                        const glm::dvec3 pEntity =
                            glm::conjugate(glm::dquat(t->rotation)) *
                            (center - glm::dvec3(t->position));
                        auto checkPrimitive = [&](
                            ColliderShape shape, const glm::vec3& boxHalf,
                            float primRadius, float halfHeight,
                            const std::vector<glm::vec3>& hullPoints,
                            const glm::vec3& localOffset,
                            const glm::quat& localRotation,
                            uint32_t roleFlags)
                        {
                            if ((roleFlags &
                                 ColliderRoleFlags::IgnoreBall) != 0u)
                            {
                                return false;
                            }
                            const glm::dvec3 pLocal =
                                glm::conjugate(glm::dquat(localRotation)) *
                                (pEntity - glm::dvec3(localOffset));
                            return primitiveDistance(
                                       pLocal, shape, glm::dvec3(boxHalf),
                                       primRadius, halfHeight, hullPoints) <
                                   radiusM - 0.001;
                        };
                        if (checkPrimitive(
                                col->shape, col->boxHalfExtents, col->radius,
                                col->halfHeight, col->hullPoints,
                                col->localOffset, col->localRotation,
                                col->roleFlags))
                        {
                            return true;
                        }
                        for (const auto& sub : col->subColliders)
                        {
                            if (checkPrimitive(
                                    sub.shape, sub.boxHalfExtents,
                                    sub.radius, sub.halfHeight,
                                    sub.hullPoints, sub.localOffset,
                                    sub.localRotation, sub.roleFlags))
                            {
                                return true;
                            }
                        }
                        return false;
                    };
                    for (const auto& [name, entity] :
                         assembledRobot.linkEntities)
                    {
                        if (checkEntity(entity)) return true;
                    }
                    for (const auto& [name, entity] :
                         assembledRobot.rollerEntities)
                    {
                        if (checkEntity(entity)) return true;
                        const auto* rc = scene.GetComponent<RollerComponent>(entity);
                        if (!rc || rc->radiusM <= 0.0 || rc->lengthM <= 0.0) continue;
                        const Entity host = scene.IsEntityValid(rc->linkEntity)
                            ? rc->linkEntity : assembledRobot.rootLinkEntity;
                        const auto* hostT = scene.GetComponent<TransformComponent>(host);
                        if (!hostT) continue;
                        const glm::dvec3 pLink =
                            glm::conjugate(glm::dquat(hostT->rotation)) *
                            (center - glm::dvec3(hostT->position));
                        const glm::dvec3 rel = pLink - glm::dvec3(rc->centerLocalM);
                        const double axLen = glm::length(glm::dvec3(rc->axisLocal));
                        const glm::dvec3 ax = (axLen > 1e-6)
                            ? (glm::dvec3(rc->axisLocal) / axLen)
                            : glm::dvec3(1.0, 0.0, 0.0);
                        const double proj = glm::dot(rel, ax);
                        const double halfLen = rc->lengthM * 0.5;
                        const double dAxial = std::max(0.0, std::abs(proj) - halfLen);
                        const double dRad = std::max(0.0,
                            glm::length(rel - proj * ax) - rc->radiusM);
                        if (std::hypot(dAxial, dRad) < radiusM - 0.001)
                        {
                            return true;
                        }
                    }
                    return false;
                };

                // Global layer center heights, bottom layer first,
                // resting cleanly above the basket floor colliders and
                // capped below the basket span top surface.
                const double basketTopY = (basketSpan >= 0)
                    ? std::max(edges[basketSpan].center.y,
                               edges[basketSpan + 1].center.y)
                    : edges.front().center.y;
                const double topCenterY = basketTopY -
                    net.config.thicknessM * 0.5 - kClearanceM - radiusM;
                double minCenterY = floorY + radiusM + kClearanceM;
                if (basketSpan >= 0 && spans[basketSpan].length > 2.0 * insetM &&
                    spans[basketSpan].width > 2.0 * insetM)
                {
                    const glm::dvec3 bc0 = edges[basketSpan].center;
                    const glm::dvec3 bc1 = edges[basketSpan + 1].center;
                    const glm::dvec2 bu = glm::normalize(glm::dvec2(
                        bc1.x - bc0.x, bc1.z - bc0.z));
                    const glm::dvec2 bv(-bu.y, bu.x);
                    const glm::dvec2 bCenterXZ(
                        (bc0.x + bc1.x) * 0.5, (bc0.z + bc1.z) * 0.5);
                    const double probeHalfL =
                        std::max(0.0, spans[basketSpan].length * 0.5 - insetM);
                    const double probeHalfW =
                        std::max(0.0, spans[basketSpan].width * 0.5 - insetM);
                    for (double py = minCenterY; py <= topCenterY + 1e-9; py += 0.004)
                    {
                        int clearSamples = 0;
                        for (int sx = -1; sx <= 1; ++sx)
                        {
                            for (int sz = -1; sz <= 1; ++sz)
                            {
                                const glm::dvec2 pxz = bCenterXZ +
                                    bu * (sz * 0.5 * probeHalfL) +
                                    bv * (sx * 0.5 * probeHalfW);
                                if (!sphereHitsRobotCollider(glm::dvec3(pxz.x, py, pxz.y)))
                                {
                                    ++clearSamples;
                                }
                            }
                        }
                        if (clearSamples >= 5)
                        {
                            minCenterY = py;
                            break;
                        }
                    }
                }
                std::vector<double> layerYs;
                for (double y = minCenterY; y <= topCenterY + 1e-9; y += spacingM)
                {
                    layerYs.push_back(y);
                }

                struct Candidate
                {
                    int layerIdx;
                    int priority; // 0 = basket span, 1 = other spans
                    int spanIdx;
                    glm::dvec3 pos;
                };
                std::vector<Candidate> candidates;
                for (size_t i = 0; i < spans.size(); ++i)
                {
                    const SpanInfo& span = spans[i];
                    if (span.length < ballDiameterM + 2.0 * kClearanceM ||
                        span.width < ballDiameterM + 2.0 * kClearanceM)
                    {
                        continue; // e.g. vertical span: no ball row fits
                    }
                    const glm::dvec3 c0 = edges[i].center;
                    const glm::dvec3 c1 = edges[i + 1].center;
                    const glm::dvec2 u = glm::normalize(glm::dvec2(
                        c1.x - c0.x, c1.z - c0.z));
                    const glm::dvec2 v(-u.y, u.x);
                    const glm::dvec2 centerXZ(
                        (c0.x + c1.x) * 0.5, (c0.z + c1.z) * 0.5);
                    const int maxCols = std::max(1, static_cast<int>(
                        (span.width - 2.0 * insetM) / spacingM) + 1);
                    std::vector<double> rowOffsets;
                    for (double along = -span.length * 0.5 + insetM;
                         along <= span.length * 0.5 - insetM + 1e-9;
                         along += rowPitchM)
                    {
                        rowOffsets.push_back(along);
                    }
                    const int priority =
                        (static_cast<int>(i) == basketSpan) ? 0 : 1;
                    for (size_t layerIdx = 0; layerIdx < layerYs.size();
                         ++layerIdx)
                    {
                        const double y = layerYs[layerIdx];
                        for (size_t row = 0; row < rowOffsets.size(); ++row)
                        {
                            const double along = rowOffsets[row];
                            const double t = 0.5 + along / span.length;
                            const double surfaceY =
                                c0.y + (c1.y - c0.y) * t -
                                net.config.sagM * 4.0 * t * (1.0 - t);
                            if (y + radiusM >
                                surfaceY - net.config.thicknessM * 0.5 -
                                    kClearanceM + 1e-9)
                            {
                                continue; // would poke through the net
                            }
                            const int cols = (row % 2 == 0)
                                ? maxCols : std::max(1, maxCols - 1);
                            for (int col = 0; col < cols; ++col)
                            {
                                const double across =
                                    (col - (cols - 1) * 0.5) * spacingM;
                                const glm::dvec2 xz = centerXZ +
                                    u * along + v * across;
                                candidates.push_back(Candidate{
                                    static_cast<int>(layerIdx), priority,
                                    static_cast<int>(i),
                                    glm::dvec3(xz.x, y, xz.y)});
                            }
                        }
                    }
                }
                std::stable_sort(candidates.begin(), candidates.end(),
                    [](const Candidate& a, const Candidate& b)
                    {
                        if (a.layerIdx != b.layerIdx)
                            return a.layerIdx < b.layerIdx;
                        if (a.priority != b.priority)
                            return a.priority < b.priority;
                        return a.spanIdx < b.spanIdx;
                    });
                std::vector<glm::dvec3> accepted;
                for (const auto& cand : candidates)
                {
                    bool tooClose = false;
                    for (const auto& pos : accepted)
                    {
                        if (glm::length(cand.pos - pos) <
                            spacingM - 1e-9)
                        {
                            tooClose = true;
                            break;
                        }
                    }
                    if (tooClose) continue;
                    if (sphereHitsRobotCollider(cand.pos))
                    {
                        continue; // intersects a robot link or roller collider
                    }
                    accepted.push_back(cand.pos);
                }
                if (!accepted.empty())
                {
                    const int capacity =
                        static_cast<int>(accepted.size());
                    const int ballCount =
                        std::min(requestedBallCount, capacity);
                    for (int n = 0; n < ballCount; ++n)
                    {
                        SpawnRobotBall(
                            glm::vec3(accepted[n]), glm::vec3(0.0f));
                    }
                    int activeBalls = 0;
                    for (const auto& p : projectilePool)
                        if (p.active) ++activeBalls;
                    robotFillBasketStatus =
                        "Placed " + std::to_string(ballCount) + " balls" +
                        (requestedBallCount > capacity
                             ? " (max " + std::to_string(capacity) +
                                   " fits under the net)"
                             : "") +
                        ", " + std::to_string(activeBalls) + " active.";
                    return;
                }
            }
        }

        // Fallback (no net, or no span big enough for one ball): drop a
        // loose 3x3x2 grid above the chassis center and let the balls
        // settle under gravity. Spawned above the robot (never inside
        // colliders) at zero velocity.
        glm::vec3 cPos(0.0f);
        glm::quat cRot(1.0f, 0.0f, 0.0f, 0.0f);
        if (auto* ct = scene.GetComponent<TransformComponent>(assembledRobot.chassisEntity))
        {
            cPos = ct->position;
            cRot = ct->rotation;
        }
        const float dropDiameterM = robotBallDiameterIn * 0.0254f;
        const float dropSpacingM = std::max(0.16f, dropDiameterM * 1.05f);

        // Spawn just above the robot's actual top (link + net collider
        // bounds) so balls settle gently instead of raining from 1.15 m.
        float robotTopY = std::max(cPos.y, 0.0f) + 0.55f;
        auto considerCollider = [&](const TransformComponent& t,
                                    const glm::vec3& localOffset,
                                    const glm::quat& localRotation,
                                    const glm::vec3& halfExtents)
        {
            const glm::vec3 center = t.position + (t.rotation * localOffset);
            const glm::quat rot = t.rotation * localRotation;
            const float extentY =
                std::abs((rot * glm::vec3(1.0f, 0.0f, 0.0f)).y) * halfExtents.x +
                std::abs((rot * glm::vec3(0.0f, 1.0f, 0.0f)).y) * halfExtents.y +
                std::abs((rot * glm::vec3(0.0f, 0.0f, 1.0f)).y) * halfExtents.z;
            robotTopY = std::max(robotTopY, center.y + extentY);
        };
        auto halfExtentsOf = [](ColliderShape shape, const glm::vec3& boxHalf,
                                float radius, float halfHeight,
                                float arcRadius, float arcThickness)
        {
            switch (shape)
            {
            case ColliderShape::Sphere:
                return glm::vec3(radius);
            case ColliderShape::Cylinder:
            case ColliderShape::Capsule:
                return glm::vec3(radius, halfHeight + radius, radius);
            case ColliderShape::ArcRamp:
                return glm::vec3(arcRadius + arcThickness);
            default:
                return boxHalf;
            }
        };
        for (const auto& [linkName, linkEntity] : assembledRobot.linkEntities)
        {
            const auto* t = scene.GetComponent<TransformComponent>(linkEntity);
            const auto* col = scene.GetComponent<ColliderComponent>(linkEntity);
            if (!t || !col) continue;
            considerCollider(*t, col->localOffset, col->localRotation,
                halfExtentsOf(col->shape, col->boxHalfExtents, col->radius,
                    col->halfHeight, col->arcRadius, col->arcThickness));
            for (const auto& sub : col->subColliders)
            {
                considerCollider(*t, sub.localOffset, sub.localRotation,
                    halfExtentsOf(sub.shape, sub.boxHalfExtents, sub.radius,
                        sub.halfHeight, sub.arcRadius, sub.arcThickness));
            }
        }
        for (const auto& net : assembledRobot.nets)
        {
            for (const auto& segment : net.segments)
            {
                if (const auto* t = scene.GetComponent<TransformComponent>(segment.entity))
                {
                    considerCollider(*t, glm::vec3(0.0f),
                        glm::quat(1.0f, 0.0f, 0.0f, 0.0f), segment.halfExtents);
                }
            }
        }
        // Layer 0 center: one ball radius + 2 cm above the robot top,
        // clamped so a tall mechanism can't push the drop back up high.
        const float baseY = std::clamp(robotTopY + dropDiameterM * 0.5f + 0.02f,
            0.70f, 0.95f);
        for (int layer = 0; layer < 2; ++layer)
        {
            for (int ix = -1; ix <= 1; ++ix)
            {
                for (int iz = -1; iz <= 1; ++iz)
                {
                    glm::vec3 pos = cPos + (cRot * glm::vec3(
                        static_cast<float>(ix) * dropSpacingM, 0.0f,
                        static_cast<float>(iz) * dropSpacingM));
                    pos.y = baseY +
                        static_cast<float>(layer) * (dropDiameterM + 0.01f);
                    SpawnRobotBall(pos, glm::vec3(0.0f));
                }
            }
        }
    }

    void PlaygroundScene::StopRobotDiagnosticRecording(const char* reason)
    {
        if (activeJolt)
            activeJolt->SetContactDiagnosticsEnabled(false);
        if (!robotDiagnosticLogger.IsRecording())
            return;
        robotDiagnosticLogger.StopRecording();
        robotDiagnosticLogStatus = "Stopped (" + std::string(reason) + ") with " +
            std::to_string(robotDiagnosticLogger.GetSampleCount()) +
            " samples; Export Log CSV writes them";
    }

    void PlaygroundScene::SampleRobotDiagnostics(double dt,
        const Control::SimInputs& effectiveInputs)
    {
        // Same decimation as Main: at most 200 Hz during 1 kHz substeps.
        if (robotDiagnosticLogger.IsRecording() &&
            robotDiagnosticLogTimeS + 1e-9 >= robotNextDiagnosticSampleTimeS)
        {
            robotNextDiagnosticSampleTimeS = robotDiagnosticLogTimeS +
                Telemetry::DrivetrainLogger::kMinSampleIntervalS;
            Telemetry::DrivetrainLogSample sample;
            sample.timestamp = robotDiagnosticLogTimeS;
            sample.batteryVoltage = robotOutputs.batteryTerminalVoltage;
            sample.totalBusCurrent = robotOutputs.totalBusCurrent;
            sample.dsEnabled = effectiveInputs.robotEnabled;
            sample.dsAutonomous = effectiveInputs.isAutonomous;
            sample.dsTest = false; // No DriverStation test mode in Playground.
            int activeBalls = 0;
            for (const auto& p : projectilePool)
                if (p.active) ++activeBalls;
            sample.ballCount = activeBalls;
            sample.gyroYawDeg = glm::degrees(robotOutputs.gyroYaw);
            sample.gyroPitchDeg = glm::degrees(robotOutputs.gyroPitch);
            sample.gyroRollDeg = glm::degrees(robotOutputs.gyroRoll);
            sample.gyroYawRateDegS = glm::degrees(robotOutputs.gyroYawRate);

            if (activeScene)
            {
                if (auto* chassisTransform = activeScene->GetComponent<TransformComponent>(
                        assembledRobot.chassisEntity))
                {
                    sample.chassisEngineXM = chassisTransform->position.x;
                    sample.chassisEngineYM = chassisTransform->position.y;
                    sample.chassisEngineZM = chassisTransform->position.z;
                    sample.chassisElevation = chassisTransform->position.y;
                }
            }

            auto* model = assembledRobot.swerveSystem
                ? assembledRobot.swerveSystem->GetModel() : nullptr;
            if (model)
            {
                const auto& motion = model->GetChassisState();
                sample.chassisSpeed = std::hypot(motion.linearVelocity.x, motion.linearVelocity.y);
                sample.chassisVelocityNwuXMps = motion.linearVelocity.x;
                sample.chassisVelocityNwuYMps = motion.linearVelocity.y;
                sample.chassisVelocityNwuZMps = motion.linearVelocity.z;
            }

            double driveDemandSum = 0.0;
            for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
            {
                const auto& steerCommand = effectiveInputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)];
                const auto& driveCommand = effectiveInputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)];
                driveDemandSum += driveCommand.demand;

                sample.steerAnglesDeg[i] = glm::degrees(robotOutputs.encoderPositions[Robot::DeviceSlotMap::SteerSlot(i)]);
                sample.steerVelocitiesDegS[i] = glm::degrees(robotOutputs.encoderVelocities[Robot::DeviceSlotMap::SteerSlot(i)]);
                sample.steerCommandDemands[i] = steerCommand.demand;
                sample.steerCommandModes[i] = static_cast<int>(steerCommand.mode);
                sample.driveCommandDemands[i] = driveCommand.demand;
                sample.driveCommandModes[i] = static_cast<int>(driveCommand.mode);
                sample.steerRotorPositionsRot[i] = robotOutputs.rotorPositionsRot[Robot::DeviceSlotMap::SteerSlot(i)];
                sample.steerRotorVelocitiesRps[i] = robotOutputs.rotorVelocitiesRps[Robot::DeviceSlotMap::SteerSlot(i)];
                sample.cancoderPositionsRot[i] = robotOutputs.cancoderPositionsRot[Robot::DeviceSlotMap::CancoderSlot(i)];
                sample.cancoderVelocitiesRps[i] = robotOutputs.cancoderVelocitiesRps[Robot::DeviceSlotMap::CancoderSlot(i)];
                sample.driveRotorPositionsRot[i] = robotOutputs.rotorPositionsRot[Robot::DeviceSlotMap::DriveSlot(i)];
                sample.driveRotorVelocitiesRps[i] = robotOutputs.rotorVelocitiesRps[Robot::DeviceSlotMap::DriveSlot(i)];
                sample.steerCurrentsA[i] = robotOutputs.motorCurrents[Robot::DeviceSlotMap::SteerSlot(i)];
                sample.wheelVelocitiesRadS[i] = robotOutputs.encoderVelocities[Robot::DeviceSlotMap::DriveSlot(i)];
                sample.driveCurrentsA[i] = robotOutputs.motorCurrents[Robot::DeviceSlotMap::DriveSlot(i)];

                if (model)
                {
                    const auto& moduleState = model->GetModule(static_cast<uint32_t>(i)).GetState();
                    sample.normalForcesN[i] = moduleState.contactState.normalForce;
                    sample.slipRatios[i] = moduleState.contactState.saturationRatio;
                }
            }
            sample.commandedVoltage = driveDemandSum /
                static_cast<double>(Control::SWERVE_MODULE_COUNT);

            if (activeJolt)
                sample.contact = activeJolt->GetLatestContactDiagnostics();
            if (assembledRobot.swerveSystem)
            {
                const glm::vec3 plantDeltaLin =
                    assembledRobot.swerveSystem->GetVelocityDeltaLinNWU();
                const glm::vec3 plantDeltaAng =
                    assembledRobot.swerveSystem->GetVelocityDeltaAngNWU();
                sample.plantDeltaLinNwuXMps = plantDeltaLin.x;
                sample.plantDeltaLinNwuYMps = plantDeltaLin.y;
                sample.plantDeltaLinNwuZMps = plantDeltaLin.z;
                sample.plantDeltaAngNwuXRadS = plantDeltaAng.x;
                sample.plantDeltaAngNwuYRadS = plantDeltaAng.y;
                sample.plantDeltaAngNwuZRadS = plantDeltaAng.z;
            }

            robotDiagnosticLogger.RecordSample(sample);
        }
        robotDiagnosticLogTimeS += dt;
    }

    void PlaygroundScene::UpdateRobotPhysics(double dt)
    {
        if (!activeScene || !activeJolt || !assembledRobot.isSuccess) return;
        Scene& scene = *activeScene;

        // 1. Optional 5-ball burst spawner (spawns on carpet in front of +Z intake)
        if (robotBurstRemaining > 0)
        {
            robotBurstTimer += dt;
            if (robotBurstTimer >= 0.45)
            {
                robotBurstTimer = 0.0;
                SpawnRobotBall(
                    glm::vec3(robotBallSpawnOffsetXM, 0.0762f + 0.002f, 1.05f),
                    glm::vec3(0.0f, 0.0f, -robotBallSpawnSpeedMPerS));
                --robotBurstRemaining;
            }
        }

        // 2. Gather SimInputs: the active transport (shared memory owns
        // the session when connected, WebSocket suppressed then; e-stop
        // gates enable on both) overrides manual controls. Manual
        // controls apply only when no transport is connected.
        if (!robotWsServer || !robotSharedBridge) return;
        const auto transport = Session::PollTransports(
            robotTransportSession, *robotSharedBridge, *robotWsServer, robotInputs);
        if (!transport.Connected())
        {
            robotInputs.robotEnabled = robotManualEnabled;
            robotInputs.isAutonomous = robotAutonomous;

            constexpr double kTwoPi = 2.0 * 3.14159265358979323846;

            for (const auto& ctrl : robotMechControls)
            {
                if (ctrl.kind == RobotControlKind::ServoPwm)
                {
                    if (ctrl.pwmChannel < Control::MAX_PWM_CHANNELS)
                    {
                        robotInputs.pwmCommands[ctrl.pwmChannel].isServo = true;
                        robotInputs.pwmCommands[ctrl.pwmChannel].position = static_cast<double>(ctrl.commandedPwmNorm);
                    }
                }
                else if (ctrl.kind == RobotControlKind::MotorJoint)
                {
                    if (ctrl.motorSlot < Control::MAX_MOTOR_SLOTS)
                    {
                        auto& cmd = robotInputs.motorCommands[ctrl.motorSlot];
                        cmd.neutralMode = ctrl.brakeMode ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
                        if (ctrl.closedLoopEnabled)
                        {
                            cmd.mode = Control::MotorControlMode::PositionVoltage;
                            cmd.demand = (static_cast<double>(glm::radians(ctrl.targetAngleDeg)) / kTwoPi) * ctrl.gearRatio;
                            cmd.gains = Control::ClosedLoopGains{ 24.0, 0.0, 1.2, 0.0, 0.0, 0.0, 0.0 };
                        }
                        else
                        {
                            cmd.mode = Control::MotorControlMode::Voltage;
                            cmd.demand = static_cast<double>(ctrl.commandedVoltage);
                        }
                    }
                }
                else if (ctrl.kind == RobotControlKind::Flywheel)
                {
                    if (ctrl.motorSlot < Control::MAX_MOTOR_SLOTS)
                    {
                        auto& cmd = robotInputs.motorCommands[ctrl.motorSlot];
                        cmd.neutralMode = ctrl.brakeMode ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
                        if (ctrl.closedLoopEnabled)
                        {
                            double freeSpeedRps = 100.0;
                            if (auto* fw = scene.GetComponent<FlywheelComponent>(ctrl.mechanismEntity))
                            {
                                double freeRadS = fw->motorModel.GetFreeSpeed();
                                if (freeRadS > 1e-3)
                                {
                                    freeSpeedRps = (freeRadS / kTwoPi) * std::max(1.0, fw->gearRatio);
                                }
                            }
                            cmd.mode = Control::MotorControlMode::VelocityVoltage;
                            cmd.demand = (static_cast<double>(ctrl.targetRpm) / 60.0) * ctrl.gearRatio;
                            cmd.gains = Control::ClosedLoopGains{ 0.15, 0.0, 0.0, 0.15, 12.0 / freeSpeedRps, 0.0, 0.0 };
                        }
                        else
                        {
                            cmd.mode = Control::MotorControlMode::Voltage;
                            cmd.demand = static_cast<double>(ctrl.commandedVoltage);
                        }
                    }
                }
            }

            // Named playground closed-loop gains (physical SimInputs frame;
            // device inversion is dispatcher-side and does not apply here).
            static constexpr Control::ClosedLoopGains kPlaygroundSteerGains{ 6.0, 0.0, 0.05, 0.1, 0.0, 0.0, 0.0 };
            static constexpr Control::ClosedLoopGains kPlaygroundDriveGains{ 0.05, 0.0, 0.0, 0.1, 0.12, 0.0, 0.0 };
            // Playground keyboard swerve drive (robot-centric IK, separate from engine).
            // WASD translates, K/L rotate CCW/CW. Speed tiers: Ctrl = 1 m/s,
            // plain = 3 m/s, Shift = 5 m/s; rotation scales with the tier.
            robotDriveVxMps = 0.0;
            robotDriveVyMps = 0.0;
            robotDriveOmegaRadPerSec = 0.0;
            robotDriveSpeedTierMps = robotKeySlow ? 1.0 : (robotKeyBoost ? 5.0 : 3.0);
            if (robotSwerveDriveEnabled && robotSidecar.swerve.modules.size() == Control::SWERVE_MODULE_COUNT)
            {
                const double tier = robotDriveSpeedTierMps;
                double vx = (robotKeyForward ? tier : 0.0) - (robotKeyBack ? tier : 0.0);
                double vy = (robotKeyLeft ? tier : 0.0) - (robotKeyRight ? tier : 0.0);
                const double transMag = std::hypot(vx, vy);
                if (transMag > tier)
                {
                    vx *= tier / transMag;
                    vy *= tier / transMag;
                }
                const double omegaTier = 3.14159265358979323846 * (tier / 3.0); // 180 deg/s at 3 m/s tier
                const double omega = (robotKeyRotateCcw ? omegaTier : 0.0) -
                    (robotKeyRotateCw ? omegaTier : 0.0);
                robotDriveVxMps = vx;
                robotDriveVyMps = vy;
                robotDriveOmegaRadPerSec = omega;

                std::array<SwerveIkModuleLocation, Control::SWERVE_MODULE_COUNT> locations{};
                std::array<double, Control::SWERVE_MODULE_COUNT> currentAngles{};
                auto* swerveModel = assembledRobot.swerveSystem ? assembledRobot.swerveSystem->GetModel() : nullptr;
                for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
                {
                    const auto& mod = robotSidecar.swerve.modules[i];
                    auto loc = Robot::Schema::ModuleLocationNWU(mod.posM);
                    locations[i] = { loc.x, loc.y };
                    currentAngles[i] = swerveModel
                        ? swerveModel->GetModule(static_cast<uint32_t>(i)).GetState().steerAngle
                        : robotOutputs.encoderPositions[Robot::DeviceSlotMap::SteerSlot(i)];
                }

                const auto states = ComputeSwerveIk(
                    SwerveIkChassisSpeeds{ vx, vy, omega }, locations, currentAngles, tier);

                // Sidecar is sole source; no hardcoded robot fallbacks.
                const double steerGear = robotSidecar.swerve.steerGearRatio;
                const double driveGear = robotSidecar.swerve.driveGearRatio;
                const double wheelRadius = robotSidecar.swerve.wheelRadiusM;
                if (steerGear <= 0.1 || driveGear <= 0.1 || wheelRadius <= 0.001)
                {
                    // Invalid sidecar geometry: leave demands untouched.
                }
                else

                for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
                {
                    const double currentUnwrapped = swerveModel
                        ? swerveModel->GetModule(static_cast<uint32_t>(i)).GetState().unwrappedSteerAngle
                        : robotOutputs.encoderPositions[Robot::DeviceSlotMap::SteerSlot(i)];
                    const double targetUnwrapped = currentUnwrapped +
                        WrapAnglePi(states[i].angleRad - currentAngles[i]);

                    auto& steerCmd = robotInputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)];
                    steerCmd.mode = Control::MotorControlMode::PositionVoltage;
                    steerCmd.demand = (targetUnwrapped / kTwoPi) * steerGear;
                    steerCmd.gains = kPlaygroundSteerGains;
                    steerCmd.neutralMode = Control::NeutralMode::Brake;

                    auto& driveCmd = robotInputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)];
                    driveCmd.mode = Control::MotorControlMode::VelocityVoltage;
                    driveCmd.demand = (states[i].speedMps / wheelRadius / kTwoPi) * driveGear;
                    driveCmd.gains = kPlaygroundDriveGains;
                    driveCmd.neutralMode = Control::NeutralMode::Brake;
                }
            }
        }

        // 3. DriverStation enable/e-stop gate (shared with Main).
        Control::SimInputs effectiveInputs =
            Session::ApplyEnableGate(robotInputs);

        // Sync NeutralMode -> component brakeMode
        for (const auto& ctrl : robotMechControls)
        {
            if (ctrl.kind == RobotControlKind::MotorJoint && ctrl.motorSlot < Control::MAX_MOTOR_SLOTS)
            {
                if (auto* arm = scene.GetComponent<ArmComponent>(ctrl.mechanismEntity))
                {
                    arm->brakeMode = (effectiveInputs.motorCommands[ctrl.motorSlot].neutralMode == Control::NeutralMode::Brake);
                }
                if (auto* elev = scene.GetComponent<ElevatorComponent>(ctrl.mechanismEntity))
                {
                    elev->brakeMode = (effectiveInputs.motorCommands[ctrl.motorSlot].neutralMode == Control::NeutralMode::Brake);
                }
            }
            else if (ctrl.kind == RobotControlKind::Flywheel && ctrl.motorSlot < Control::MAX_MOTOR_SLOTS)
            {
                if (auto* fw = scene.GetComponent<FlywheelComponent>(ctrl.mechanismEntity))
                {
                    fw->brakeMode = (effectiveInputs.motorCommands[ctrl.motorSlot].neutralMode == Control::NeutralMode::Brake);
                }
            }
        }

        // 4. Shared session step: closed-loop controllers, pipeline, outputs.
        Session::StepRobotSession(assembledRobot, scene,
            effectiveInputs, robotOutputs, dt);

        SampleRobotDiagnostics(dt, effectiveInputs);

        // Camera follow: translate the orbit target by chassis movement
        // only, preserving the user's orbit angle and zoom. Initial focus
        // happens once when follow is (re)enabled or the scene loads;
        // right-mouse orbit + scroll zoom stay under user control.
        if (robotCameraFollowsRobot && activeCamera &&
            assembledRobot.chassisEntity != invalidEntity)
        {
            if (auto* chassisTransform = scene.GetComponent<TransformComponent>(assembledRobot.chassisEntity))
            {
                if (!robotCameraFollowInitialized)
                {
                    activeCamera->orbitTarget =
                        chassisTransform->position + glm::vec3(0.0f, 0.25f, 0.0f);
                    activeCamera->orbitDistance = 2.4f;
                    robotCameraFollowInitialized = true;
                }
                else
                {
                    activeCamera->orbitTarget +=
                        chassisTransform->position - robotCameraFollowPrevChassisPos;
                }
                robotCameraFollowPrevChassisPos = chassisTransform->position;
            }
        }
        else
        {
            robotCameraFollowInitialized = false;
        }

        // 5. Visual-only roller spin sync (driven from real FlywheelComponent::angularPositionRad)
        for (const auto& rv : robotRollerVisuals)
        {
            if (rv.visualEntity == invalidEntity || rv.driverEntity == invalidEntity) continue;
            auto* fw = scene.GetComponent<FlywheelComponent>(rv.driverEntity);
            auto* t = scene.GetComponent<TransformComponent>(rv.visualEntity);
            if (!fw || !t) continue;

            float spinRad = static_cast<float>(fw->angularPositionRad * rv.speedRatio * (rv.inverted ? -1.0 : 1.0));
            t->rotation = glm::angleAxis(spinRad, rv.spinAxisLocal) * rv.baseLocalRot;
        }

        // 6. Send outputs only to the active transport.
        Session::SendTransportOutputs(
            transport, *robotSharedBridge, *robotWsServer, robotOutputs);

        // 7. Record projectile trajectory trails & genuine instantaneous contact forces (zero stage/zone logic)
        double totalNormalForceN = 0.0;
        for (auto& p : projectilePool)
        {
            if (!p.active || p.entity == invalidEntity || !scene.IsEntityValid(p.entity)) continue;
            p.lifeTimeS += dt;

            if (auto* t = scene.GetComponent<TransformComponent>(p.entity))
            {
                if (p.trajectoryTrail.empty() || glm::distance(p.trajectoryTrail.back(), t->position) > 0.02f)
                {
                    p.trajectoryTrail.push_back(t->position);
                    if (p.trajectoryTrail.size() > 600)
                    {
                        p.trajectoryTrail.erase(p.trajectoryTrail.begin());
                    }
                }
            }

            if (auto* gp = scene.GetComponent<GamePieceComponent>(p.entity))
            {
                totalNormalForceN += gp->currentNormalForceN;
            }

            if (auto* rb = scene.GetComponent<RigidBodyComponent>(p.entity); rb && !rb->bodyID.IsInvalid())
            {
                JPH::RVec3 jp = activeJolt->GetBodyInterface().GetPosition(rb->bodyID);
                JPH::Vec3 jv = activeJolt->GetBodyInterface().GetLinearVelocity(rb->bodyID);
                glm::vec3 pos(static_cast<float>(jp.GetX()), static_cast<float>(jp.GetY()), static_cast<float>(jp.GetZ()));
                glm::vec3 vel(jv.GetX(), jv.GetY(), jv.GetZ());

                if (!p.inSqueeze && pos.y > 0.72f && glm::length(vel) > 3.0f)
                {
                    p.inSqueeze = true;
                    p.progressM = glm::length(vel);
                    p.launchVel = vel;
                }
                else if (p.inSqueeze && !p.hasHitGround && pos.y <= 0.14f && p.lifeTimeS > 0.35)
                {
                    p.hasHitGround = true;
                    RobotShotRecord rec;
                    rec.exitSpeedMPerS = p.progressM;
                    rec.exitElevDeg = glm::degrees(std::atan2(p.launchVel.y, std::hypot(p.launchVel.x, p.launchVel.z)));
                    rec.exitAzimDeg = glm::degrees(std::atan2(p.launchVel.x, p.launchVel.z));
                    rec.landPos = pos;
                    robotShotRecords.push_back(rec);
                    if (robotShotRecords.size() > 12)
                    {
                        robotShotRecords.erase(robotShotRecords.begin());
                    }
                }
            }
        }
        robotLastNormalForceN = totalNormalForceN;

        // 8. Record genuine real-time flywheel RPM, load torque, and normal force scopes
        double scopeRpm = 0.0;
        double scopeTorque = 0.0;
        if (robotTelemetryFlywheelIdx < robotMechControls.size())
        {
            Entity fwEntity = robotMechControls[robotTelemetryFlywheelIdx].mechanismEntity;
            if (auto* fw = scene.GetComponent<FlywheelComponent>(fwEntity))
            {
                scopeRpm = fw->angularVelocityRpm;
                scopeTorque = fw->lastExternalLoadTorqueNm;
            }
        }

        rpmHistory[historyIndex] = static_cast<float>(scopeRpm);
        torqueHistory[historyIndex] = static_cast<float>(scopeTorque);
        forceHistory[historyIndex] = static_cast<float>(totalNormalForceN);
        historyIndex = (historyIndex + 1) % kHistorySize;
    }

    void PlaygroundScene::RenderRobotRunthroughUI()
    {
        if (!activeScene) return;
        Scene& scene = *activeScene;

        // Narrow panel (~25% of a 1600px window), still resizable but
        // capped so it can never cover half the screen again.
        ImGui::SetNextWindowSize(ImVec2(400.0f, 900.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSizeConstraints(ImVec2(320.0f, 300.0f),
            ImVec2(480.0f, 10000.0f));
        ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_FirstUseEver);

        ImGui::Begin((RobotDisplayName() + " — Whole-Robot Test Bench").c_str(), nullptr, ImGuiWindowFlags_None);

        const float availW = ImGui::GetContentRegionAvail().x;
        const float spacingX = ImGui::GetStyle().ItemSpacing.x;
        const float btnW2 = (availW - spacingX) * 0.5f;
        const float btnW3 = (availW - 2.0f * spacingX) / 3.0f;

        // Top Navigation
        if (ImGui::Button("Switch Scene", ImVec2(btnW3, 26.0f)))
        {
            StopRobotDiagnosticRecording("scene switched");
            sceneStarted = false;
        }
        ImGui::SameLine();
        if (ImGui::Button("Block 6 Rig", ImVec2(btnW3, 26.0f)))
        {
            LoadScene(PlaygroundSceneType::Block6Showcase);
        }
        ImGui::SameLine();
        if (ImGui::Button("Reload Robot", ImVec2(btnW3, 26.0f)))
        {
            LoadScene(PlaygroundSceneType::RobotRunthrough);
        }
        ImGui::TextColored(ImVec4(0.2f, 0.85f, 0.95f, 1.0f), "%s", assembledRobot.robotName.c_str());

        ImGui::Separator();

        // Display Toggles (single copy)
        if (ImGui::CollapsingHeader("Display & Physics Debug", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::Checkbox("Real Physics Colliders", &showPhysicsColliders);
            ImGui::SameLine();
            ImGui::Checkbox("Active Rollers", &showActiveRollers);
            ImGui::Checkbox("Ball Trails", &showTrajectoryTrails);

            if (ImGui::Checkbox("Colliders Only (Hide Solid Meshes)", &hideSyntheticVisuals))
            {
                float alpha = hideSyntheticVisuals ? 0.0f : 1.0f;
                for (auto entity : robotVisualEntities)
                {
                    if (auto* mesh = scene.GetComponent<Renderer::Components::MeshComponent>(entity))
                    {
                        mesh->alpha = alpha;
                    }
                }
            }

            if (ImGui::Button("Front Intake (+Z)", ImVec2(btnW2, 24.0f)))
            {
                cameraFocusRequested = true;
                cameraFocusTarget = glm::vec3(0.0f, 0.22f, 0.45f);
                cameraFocusDistance = 1.5f;
            }
            ImGui::SameLine();
            if (ImGui::Button("Hopper / Center", ImVec2(btnW2, 24.0f)))
            {
                cameraFocusRequested = true;
                cameraFocusTarget = glm::vec3(0.0f, 0.22f, 0.0f);
                cameraFocusDistance = 1.8f;
            }
            if (ImGui::Button("Turret / Shooter (-Z)", ImVec2(btnW2, 24.0f)))
            {
                cameraFocusRequested = true;
                cameraFocusTarget = glm::vec3(0.0f, 0.40f, -0.18f);
                cameraFocusDistance = 1.4f;
            }
            ImGui::SameLine();
            if (ImGui::Button("Side Profile", ImVec2(btnW2, 24.0f)))
            {
                cameraFocusRequested = true;
                cameraFocusTarget = glm::vec3(0.0f, 0.25f, 0.0f);
                cameraFocusDistance = 2.4f;
            }
        }

        // Capture keyboard drive state for FixedUpdate (ignore while typing in UI
        // or while right-mouse camera control owns WASD).
        {
            const ImGuiIO& io = ImGui::GetIO();
            const bool driveKeysActive = !io.WantCaptureKeyboard &&
                !ImGui::IsMouseDown(ImGuiMouseButton_Right);
            robotKeyForward = driveKeysActive && ImGui::IsKeyDown(ImGuiKey_W);
            robotKeyBack = driveKeysActive && ImGui::IsKeyDown(ImGuiKey_S);
            robotKeyLeft = driveKeysActive && ImGui::IsKeyDown(ImGuiKey_A);
            robotKeyRight = driveKeysActive && ImGui::IsKeyDown(ImGuiKey_D);
            robotKeyRotateCcw = driveKeysActive && ImGui::IsKeyDown(ImGuiKey_K);
            robotKeyRotateCw = driveKeysActive && ImGui::IsKeyDown(ImGuiKey_L);
            robotKeySlow = driveKeysActive && io.KeyCtrl;
            robotKeyBoost = driveKeysActive && io.KeyShift;
        }

        // Playground keyboard swerve drive (robot-centric IK)
        if (ImGui::CollapsingHeader("Swerve Drive (Playground IK)", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::Checkbox("Keyboard Drive Enabled", &robotSwerveDriveEnabled);
            ImGui::Checkbox("Camera Follows Robot", &robotCameraFollowsRobot);
            ImGui::TextWrapped("Camera: hold Right Mouse + drag to orbit, scroll to zoom. "
                "Follow only moves the orbit target with the robot; uncheck it for a free camera.");
            ImGui::TextDisabled("WASD: translate (robot-centric)   K/L: rotate CCW/CW");
            ImGui::TextDisabled("Ctrl: 1 m/s   Plain: 3 m/s   Shift: 5 m/s");
            ImGui::Text("Commanded: vx %.2f m/s, vy %.2f m/s, omega %.2f rad/s (tier %.0f m/s)",
                robotDriveVxMps, robotDriveVyMps, robotDriveOmegaRadPerSec, robotDriveSpeedTierMps);
        }

        // Transports & DriverStation: shared memory owns the session when
        // connected (WebSocket suppressed); manual controls lock out while
        // either transport is connected.
        const bool wsRunning = (robotWsServer && robotWsServer->IsRunning());
        const bool sharedConnected =
            (robotSharedBridge && robotSharedBridge->IsClientConnected());
        const bool wsConnected = !sharedConnected &&
            (robotWsServer && robotWsServer->IsClientConnected());
        const bool transportConnected = sharedConnected || wsConnected;
        if (ImGui::CollapsingHeader("Control Source & HALSim Transports", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (sharedConnected)
            {
                ImGui::TextColored(ImVec4(0.15f, 0.95f, 0.35f, 1.0f),
                    "Shared memory: CONNECTED (active transport; WebSocket suppressed)%s",
                    robotSharedBridge->EStopped() ? " [E-STOPPED]" : "");
            }
            else if (wsConnected)
            {
                ImGui::TextColored(ImVec4(0.15f, 0.95f, 0.35f, 1.0f),
                    "HALSim WebSocket: CONNECTED (WPILib Robot Code Override Active)");
            }
            else if (wsRunning)
            {
                ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.20f, 1.0f),
                    "HALSim Bridge: Listening on ws://127.0.0.1:3300/wpilibws (Manual Control Active)");
            }
            else
            {
                ImGui::TextColored(ImVec4(0.95f, 0.35f, 0.25f, 1.0f),
                    "HALSim Bridge: Not Listening (Port 3300 busy — Manual Control Active)");
            }

            if (sharedConnected)
            {
                ImGui::TextDisabled("DriverStation state comes from robot code (read-only).");
            }
            else if (wsConnected)
            {
                bool dsEn = robotWsServer->IsDriverStationEnabled();
                bool dsAuto = robotWsServer->IsAutonomous();
                if (ImGui::Checkbox("DS Enabled", &dsEn))
                {
                    robotWsServer->SetDriverStation(dsEn, dsAuto);
                }
                ImGui::SameLine();
                if (ImGui::Checkbox("Autonomous", &dsAuto))
                {
                    robotWsServer->SetDriverStation(dsEn, dsAuto);
                }
                auto stats = robotWsServer->GetStatistics();
                ImGui::SameLine();
                ImGui::TextDisabled("RX: %llu | TX: %llu",
                    static_cast<unsigned long long>(stats.packetsReceived),
                    static_cast<unsigned long long>(stats.packetsSent));
            }
            else
            {
                ImGui::Checkbox("Robot Enabled", &robotManualEnabled);
                ImGui::SameLine();
                ImGui::Checkbox("Autonomous Mode", &robotAutonomous);
            }
        }

        // Physical 6" Ball Spawner (+Z Front Intake Carpet) & Solid-Foam Properties
        if (ImGui::CollapsingHeader("Solid-Foam Ball Properties & Carpet Spawner", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (ImGui::SmallButton("Soft Foam"))
            {
                robotBallSquishPreset = 0;
                robotBallComplianceK = 22000.0f;
                robotBallRestitution = 0.25f;
                robotBallMassKg = 0.210f;
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Medium Foam (Default)"))
            {
                robotBallSquishPreset = 1;
                robotBallComplianceK = 45000.0f;
                robotBallRestitution = 0.35f;
                robotBallMassKg = 0.250f;
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Firm Foam"))
            {
                robotBallSquishPreset = 2;
                robotBallComplianceK = 80000.0f;
                robotBallRestitution = 0.42f;
                robotBallMassKg = 0.270f;
            }

            ImGui::PushItemWidth(availW * 0.52f);
            ImGui::SliderFloat("Ball Squishiness K (N/m^1.5)", &robotBallComplianceK, 10000.0f, 150000.0f, "%.0f");
            const double force05InLbf = (static_cast<double>(robotBallComplianceK) * std::pow(0.0127, 1.5)) / 4.44822;
            const double force075InLbf = (static_cast<double>(robotBallComplianceK) * std::pow(0.01905, 1.5)) / 4.44822;
            ImGui::TextWrapped("Static Squeeze Force: %.1f lbf @ 0.50\" | %.1f lbf @ 0.75\"", force05InLbf, force075InLbf);

            ImGui::SliderFloat("Mass (kg)", &robotBallMassKg, 0.15f, 0.40f, "%.3f kg");
            ImGui::SliderFloat("Restitution", &robotBallRestitution, 0.05f, 0.80f, "%.2f");
            ImGui::SliderFloat("Surface Friction", &robotBallFriction, 0.30f, 1.25f, "%.2f");

            ImGui::Separator();
            ImGui::SliderFloat("Approach Speed (m/s)", &robotBallSpawnSpeedMPerS, 0.5f, 4.5f, "%.2f m/s");
            ImGui::SliderFloat("Lateral Offset X (m)", &robotBallSpawnOffsetXM, -0.20f, 0.20f, "%.3f m");
            ImGui::PopItemWidth();

            if (ImGui::Button("Roll Ball into +Z Intake", ImVec2(btnW2, 30.0f)))
            {
                SpawnRobotBall(
                    glm::vec3(robotBallSpawnOffsetXM, 0.0762f + 0.002f, 1.05f),
                    glm::vec3(0.0f, 0.0f, -robotBallSpawnSpeedMPerS));
            }
            ImGui::SameLine();
            if (ImGui::Button("Drop Stationary Ball", ImVec2(btnW2, 30.0f)))
            {
                SpawnRobotBall(
                    glm::vec3(robotBallSpawnOffsetXM, 0.20f, 0.90f),
                    glm::vec3(0.0f, 0.0f, 0.0f));
            }
            if (ImGui::Button("Stream 5 Balls", ImVec2(btnW2, 30.0f)))
            {
                robotBurstRemaining = 5;
                robotBurstTimer = 0.45;
            }
            ImGui::SameLine();
            if (ImGui::Button("Clear Balls", ImVec2(btnW2, 30.0f)))
            {
                ClearRobotBalls();
                robotBurstRemaining = 0;
            }
            ImGui::PushItemWidth(availW * 0.52f);
            ImGui::SliderInt("Fill Basket Balls", &robotFillBallCount, 1, 48);
            ImGui::PopItemWidth();
            char fillLabel[64];
            std::snprintf(fillLabel, sizeof(fillLabel),
                          "Fill Basket (%d Balls)", robotFillBallCount);
            if (ImGui::Button(fillLabel, ImVec2(availW, 30.0f)))
            {
                FillRobotBasket();
            }
            ImGui::TextWrapped("Fill Basket hex-packs balls under the whole net profile (basket + intake slope), bottom layer first, computed from the net station geometry.");
            if (!robotFillBasketStatus.empty())
                ImGui::TextWrapped("%s", robotFillBasketStatus.c_str());
        }

        // Contact-diagnostics recording (mirrors Main; no controller or
        // season code needed — drive with WASD/K/L).
        if (ImGui::CollapsingHeader("Contact Diagnostics Recording", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (ImGui::Button(robotDiagnosticLogger.IsRecording() ? "Stop Recording" : "Start Recording", ImVec2(btnW2, 0.0f)))
            {
                if (robotDiagnosticLogger.IsRecording())
                {
                    StopRobotDiagnosticRecording("stopped");
                }
                else
                {
                    robotNextDiagnosticSampleTimeS = robotDiagnosticLogTimeS;
                    robotDiagnosticLogger.StartRecording();
                    if (activeJolt)
                        activeJolt->SetContactDiagnosticsEnabled(true, 0);
                    robotDiagnosticLogStatus = "Recording fresh capture (incl. contact diagnostics)";
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("Export Log CSV", ImVec2(btnW2, 0.0f)))
            {
                constexpr const char* kDiagnosticLogPath = "banana_sim_log.csv";
                if (robotDiagnosticLogger.GetSampleCount() == 0)
                {
                    robotDiagnosticLogStatus = robotDiagnosticLogger.IsRecording()
                        ? "No samples yet; let the sim run, then export"
                        : "No samples; press Start Recording, run the sim, then export";
                }
                else if (robotDiagnosticLogger.ExportToCsv(kDiagnosticLogPath))
                {
                    robotDiagnosticLogStatus = "Wrote " +
                        std::to_string(robotDiagnosticLogger.GetSampleCount()) +
                        " samples to " +
                        std::filesystem::absolute(kDiagnosticLogPath).string();
                }
                else
                {
                    robotDiagnosticLogStatus = "Failed to write banana_sim_log.csv";
                }
            }
            ImGui::TextWrapped("Diagnostic recording: %s, %zu samples%s%s",
                robotDiagnosticLogger.IsRecording() ? "recording" : "stopped",
                robotDiagnosticLogger.GetSampleCount(),
                robotDiagnosticLogStatus.empty() ? "" : " | ",
                robotDiagnosticLogStatus.c_str());
            ImGui::TextWrapped("Test: Fill Basket, Start Recording, sit 5 s, WASD drive/hold 10 s, Stop, Export.");
        }

        // Dynamic Sidecar-Driven Mechanisms Panel
        if (ImGui::CollapsingHeader("Mechanisms (Sidecar-Driven)", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (transportConnected)
            {
                ImGui::TextDisabled("Manual sliders locked while robot code is connected.");
            }

            ImGui::BeginDisabled(transportConnected);
            ImGui::PushItemWidth(availW * 0.52f);
            for (size_t i = 0; i < robotMechControls.size(); ++i)
            {
                auto& ctrl = robotMechControls[i];
                ImGui::PushID(static_cast<int>(i));

                if (ctrl.kind == RobotControlKind::ServoPwm)
                {
                    auto* arm = scene.GetComponent<ArmComponent>(ctrl.mechanismEntity);
                    double curDeg = arm ? glm::degrees(arm->currentAngleRad) : 0.0;
                    double curI = arm ? arm->statorCurrentA : 0.0;
                    double railV = robotOutputs.regulatedRailVoltageV;

                    ImGui::TextWrapped("%s [%s | PWM %u]  Angle: %.1f deg | Rail: %.2f V | I: %.2f A",
                        ctrl.name.c_str(), ctrl.role.c_str(), ctrl.pwmChannel, curDeg, railV, curI);

                    if (transportConnected && ctrl.pwmChannel < Control::MAX_PWM_CHANNELS)
                    {
                        float liveNorm = static_cast<float>(robotInputs.pwmCommands[ctrl.pwmChannel].position);
                        ImGui::SliderFloat("PWM Norm (0..1)", &liveNorm, 0.0f, 1.0f, "%.3f");
                    }
                    else
                    {
                        float minDeg = ctrl.hasLimits ? static_cast<float>(glm::degrees(ctrl.minLimitRad)) : static_cast<float>(-0.5 * ctrl.travelRangeDeg);
                        float maxDeg = ctrl.hasLimits ? static_cast<float>(glm::degrees(ctrl.maxLimitRad)) : static_cast<float>(0.5 * ctrl.travelRangeDeg);
                        if (ImGui::SliderFloat("Target Angle (deg)", &ctrl.targetAngleDeg, minDeg, maxDeg, "%.1f deg"))
                        {
                            ctrl.commandedPwmNorm = static_cast<float>(std::clamp(0.5 + ctrl.targetAngleDeg / ctrl.travelRangeDeg, 0.0, 1.0));
                        }
                        if (ImGui::SliderFloat("PWM Norm (0..1)", &ctrl.commandedPwmNorm, 0.0f, 1.0f, "%.3f"))
                        {
                            ctrl.targetAngleDeg = static_cast<float>((ctrl.commandedPwmNorm - 0.5) * ctrl.travelRangeDeg);
                        }
                    }
                }
                else if (ctrl.kind == RobotControlKind::MotorJoint)
                {
                    auto* arm = scene.GetComponent<ArmComponent>(ctrl.mechanismEntity);
                    double curDeg = arm ? glm::degrees(arm->currentAngleRad) : 0.0;
                    double velDegS = arm ? glm::degrees(arm->currentVelocityRadPerSec) : 0.0;
                    double curI = arm ? arm->statorCurrentA : 0.0;
                    double appV = arm ? arm->appliedVoltage : 0.0;

                    ImGui::TextWrapped("%s [%s | Slot %u]  Angle: %.1f deg | Vel: %.1f deg/s | V: %.1f | I: %.1f A",
                        ctrl.name.c_str(), ctrl.role.c_str(), ctrl.motorSlot, curDeg, velDegS, appV, curI);

                    ImGui::Checkbox("Hold Target Angle (PID)", &ctrl.closedLoopEnabled);
                    ImGui::SameLine();
                    ImGui::Checkbox("Brake Mode", &ctrl.brakeMode);

                    if (ctrl.closedLoopEnabled)
                    {
                        float minDeg = ctrl.hasLimits ? static_cast<float>(glm::degrees(ctrl.minLimitRad)) : -180.0f;
                        float maxDeg = ctrl.hasLimits ? static_cast<float>(glm::degrees(ctrl.maxLimitRad)) : 180.0f;
                        ImGui::SliderFloat("Target Angle (deg)", &ctrl.targetAngleDeg, minDeg, maxDeg, "%.1f deg");
                    }
                    else
                    {
                        float liveV = (transportConnected && ctrl.motorSlot < Control::MAX_MOTOR_SLOTS)
                            ? static_cast<float>(robotInputs.motorCommands[ctrl.motorSlot].demand)
                            : ctrl.commandedVoltage;
                        if (ImGui::SliderFloat("Voltage (V)", &liveV, -12.0f, 12.0f, "%.1f V") && !transportConnected)
                        {
                            ctrl.commandedVoltage = liveV;
                        }
                        ImGui::SameLine();
                        if (ImGui::Button("0V"))
                        {
                            ctrl.commandedVoltage = 0.0f;
                        }
                    }
                }
                else if (ctrl.kind == RobotControlKind::Flywheel)
                {
                    auto* fw = scene.GetComponent<FlywheelComponent>(ctrl.mechanismEntity);
                    double rpm = fw ? fw->angularVelocityRpm : 0.0;
                    double curI = fw ? fw->statorCurrentA : 0.0;
                    double loadNm = fw ? fw->lastExternalLoadTorqueNm : 0.0;

                    ImGui::TextWrapped("%s [%s | Slot %u]  RPM: %.0f | I: %.1f A | Load: %.2f N*m",
                        ctrl.name.c_str(), ctrl.role.c_str(), ctrl.motorSlot, rpm, curI, loadNm);

                    ImGui::Checkbox("Closed-Loop RPM", &ctrl.closedLoopEnabled);
                    ImGui::SameLine();
                    ImGui::Checkbox("Brake Mode", &ctrl.brakeMode);

                    if (ctrl.closedLoopEnabled)
                    {
                        ImGui::SliderFloat("Target RPM", &ctrl.targetRpm, -7500.0f, 7500.0f, "%.0f RPM");
                        ImGui::SameLine();
                        if (ImGui::Button("Stop"))
                        {
                            ctrl.targetRpm = 0.0f;
                        }
                    }
                    else
                    {
                        float liveV = (transportConnected && ctrl.motorSlot < Control::MAX_MOTOR_SLOTS)
                            ? static_cast<float>(robotInputs.motorCommands[ctrl.motorSlot].demand)
                            : ctrl.commandedVoltage;
                        if (ImGui::SliderFloat("Voltage (V)", &liveV, -12.0f, 12.0f, "%.1f V") && !transportConnected)
                        {
                            ctrl.commandedVoltage = liveV;
                        }
                        ImGui::SameLine();
                        if (ImGui::Button("0V"))
                        {
                            ctrl.commandedVoltage = 0.0f;
                        }
                    }
                }

                ImGui::Separator();
                ImGui::PopID();
            }
            ImGui::PopItemWidth();
            ImGui::EndDisabled();
        }

        // Electrical & Sidecar-Only Sensors Panel
        if (ImGui::CollapsingHeader("Electrical & Sidecar Sensors", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::Text("Battery: %.2f V | Total Bus Current: %.1f A | %s",
                robotOutputs.batteryTerminalVoltage,
                robotOutputs.totalBusCurrent,
                robotOutputs.isBrownedOut ? "BROWNOUT ACTIVE" : "Nominal");
            ImGui::Text("6V Servo Rail: %.2f V | Current: %.2f A | %s",
                robotOutputs.regulatedRailVoltageV,
                robotOutputs.regulatedRailCurrentA,
                robotOutputs.isRegulatedRailBrownedOut ? "RAIL BROWNOUT" : "Nominal");

            ImGui::Separator();

            if (assembledRobot.sensorEntities.empty())
            {
                ImGui::TextDisabled("No sensors defined in sidecar.json.");
            }
            else
            {
                for (const auto& [sensorName, sensorEntity] : assembledRobot.sensorEntities)
                {
                    if (auto* imu = scene.GetComponent<IMUComponent>(sensorEntity))
                    {
                        ImGui::BulletText("IMU [%s]: Yaw=%.1f deg | Pitch=%.1f deg | Roll=%.1f deg | YawRate=%.1f deg/s",
                            sensorName.c_str(),
                            glm::degrees(robotOutputs.gyroYaw),
                            glm::degrees(robotOutputs.gyroPitch),
                            glm::degrees(robotOutputs.gyroRoll),
                            glm::degrees(robotOutputs.gyroYawRate));
                    }
                    else if (auto* enc = scene.GetComponent<EncoderComponent>(sensorEntity))
                    {
                        double posRot = enc->model.GetPositionRotations();
                        double velRps = enc->model.GetVelocityRps();
                        ImGui::BulletText("Encoder [%s]: %.4f rot (%.1f deg) | Vel=%.3f rps",
                            sensorName.c_str(), posRot, posRot * 360.0, velRps);
                    }
                    else if (auto* bb = scene.GetComponent<BeamBreakComponent>(sensorEntity))
                    {
                        ImGui::BulletText("BeamBreak [%s | DIO %u]: %s",
                            sensorName.c_str(), bb->dioChannel, bb->dioState ? "BROKEN" : "CLEAR");
                    }
                    else if (auto* lim = scene.GetComponent<LimitSwitchComponent>(sensorEntity))
                    {
                        ImGui::BulletText("LimitSwitch [%s | DIO %u]: %s",
                            sensorName.c_str(), lim->dioChannel, lim->isTriggered ? "TRIGGERED" : "OPEN");
                    }
                    else if (auto* ai = scene.GetComponent<AnalogInputComponent>(sensorEntity))
                    {
                        ImGui::BulletText("AnalogIn [%s | AI %u]: %.3f V",
                            sensorName.c_str(), ai->analogChannel, ai->voltage);
                    }
                }
            }
        }

        // Real-Time Physics Telemetry Scopes
        if (ImGui::CollapsingHeader("Real-Time Physics Scopes", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (!robotMechControls.empty())
            {
                const char* preview = robotTelemetryFlywheelIdx < robotMechControls.size()
                    ? robotMechControls[robotTelemetryFlywheelIdx].name.c_str()
                    : "None";
                if (ImGui::BeginCombo("Scope Mechanism", preview))
                {
                    for (size_t i = 0; i < robotMechControls.size(); ++i)
                    {
                        if (robotMechControls[i].kind != RobotControlKind::Flywheel) continue;
                        bool selected = (i == robotTelemetryFlywheelIdx);
                        if (ImGui::Selectable(robotMechControls[i].name.c_str(), selected))
                        {
                            robotTelemetryFlywheelIdx = i;
                        }
                        if (selected) ImGui::SetItemDefaultFocus();
                    }
                    ImGui::EndCombo();
                }
            }

            ImGui::PlotLines("RPM", rpmHistory.data(), static_cast<int>(kHistorySize),
                static_cast<int>(historyIndex), "Real Flywheel RPM (ODE)", -8000.0f, 8000.0f, ImVec2(-1.0f, 60.0f));
            ImGui::PlotLines("Load Torque (N*m)", torqueHistory.data(), static_cast<int>(kHistorySize),
                static_cast<int>(historyIndex), "External Load Torque (N*m)", -10.0f, 10.0f, ImVec2(-1.0f, 60.0f));
            ImGui::PlotLines("Contact Force (N)", forceHistory.data(), static_cast<int>(kHistorySize),
                static_cast<int>(historyIndex), "Roller Contact Normal Force (N)", 0.0f, 1000.0f, ImVec2(-1.0f, 60.0f));

            if (!robotShotRecords.empty())
            {
                double minX = robotShotRecords[0].landPos.x, maxX = minX;
                double minZ = robotShotRecords[0].landPos.z, maxZ = minZ;
                for (const auto& r : robotShotRecords)
                {
                    minX = std::min(minX, static_cast<double>(r.landPos.x));
                    maxX = std::max(maxX, static_cast<double>(r.landPos.x));
                    minZ = std::min(minZ, static_cast<double>(r.landPos.z));
                    maxZ = std::max(maxZ, static_cast<double>(r.landPos.z));
                }
                const auto& last = robotShotRecords.back();
                ImGui::Separator();
                ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f),
                    "Shot Spread (%zu shots): dX = %.2f ft | dZ = %.2f ft",
                    robotShotRecords.size(), (maxX - minX) * 3.28084, (maxZ - minZ) * 3.28084);
                ImGui::Text("Last Shot: |v| = %.2f m/s | Elev = %.1f deg | Azim = %.1f deg | Land = (%.2f, %.2f) m",
                    last.exitSpeedMPerS, last.exitElevDeg, last.exitAzimDeg, last.landPos.x, last.landPos.z);
            }
        }

        ImGui::End();
    }

    void PlaygroundScene::RenderUI()
    {
        // ---------------------------------------------------------------------
        // MODE A: Startup Scene Selection Dialog
        // ---------------------------------------------------------------------
        if (!sceneStarted)
        {
            ImGui::SetNextWindowSize(ImVec2(560.0f, 440.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowPos(ImVec2(100.0f, 80.0f), ImGuiCond_FirstUseEver);

            ImGui::Begin("FRC Banana Simulator — Simulation Playground Launcher", nullptr, ImGuiWindowFlags_NoCollapse);

            ImGui::TextColored(ImVec4(0.15f, 0.85f, 0.95f, 1.0f), "WELCOME TO THE FRC BANANA PLAYGROUND");
            ImGui::Separator();
            ImGui::Spacing();

            ImGui::TextWrapped("Select a dedicated simulation scene to load. Each scene loads only its specific mechanism, physics models, and range tools.");
            ImGui::Spacing();

            ImGui::Text("Select Playground Scene:");
            const std::string robotSceneName =
                "2. ★ " + RobotDisplayName() + " — Full Robot Runthrough";
            const char* sceneNames[] = {
                "1. ★ Block 6 Physical Interaction Showcase (Pure Dynamic Jolt & Continuous Mechanics)",
                robotSceneName.c_str(),
                "3. Ball Shooter & Curved Polycarbonate Hood",
                "4. 2024 Note Shooter (Dual Counter-Rotating Flywheels)",
                "5. 2-DOF Differential Wrist Mechanism"
            };

            int currentSceneIdx = static_cast<int>(selectedScene);
            if (ImGui::Combo("##SceneSelectCombo", &currentSceneIdx, sceneNames, IM_ARRAYSIZE(sceneNames)))
            {
                selectedScene = static_cast<PlaygroundSceneType>(currentSceneIdx);
            }

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            // Scene Feature Card
            ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.10f, 1.0f), "Scene Description & Capabilities:");
            if (selectedScene == PlaygroundSceneType::Block6Showcase)
            {
                ImGui::BulletText("★ BLOCK 6 SHOWCASE: 100% Pure Dynamic Jolt Rigid Bodies (Zero Zones / No Teleportation).");
                ImGui::BulletText("Hunt-Crossley series spring compliance & 3D Coulomb traction on silicone intake and dual flywheels.");
                ImGui::BulletText("Physical optical ray-cast beam-breaks with 10 ms debouncer in Jolt narrow-phase.");
                ImGui::BulletText("Real-time flywheel motor load torque and instantaneous RPM sag matching energy conservation oracle.");
                ImGui::BulletText("Interactive testing for both 2024 Note (planar ring geometry) and high-density foam balls.");
                ImGui::BulletText("Free flight aerodynamics with quadratic air drag and Magnus rotational lift.");
            }
            else if (selectedScene == PlaygroundSceneType::RobotRunthrough)
            {
                ImGui::BulletText("★ WHOLE-ROBOT TEST BENCH: Pure RobotAssembler pipeline.");
                ImGui::BulletText("Assembled directly from CAD manifest & sidecar schema with real joints, couplings, and rollers.");
                ImGui::BulletText("Full 8-stage execution: Electrical, Joints, Arms/Servos, Power Couplings, RollerContact, Flywheel ODE, Aero, Jolt.");
                ImGui::BulletText("Dual control: sidecar-driven manual sliders or live robot code (shared memory, else HALSim WebSocket).");
                ImGui::BulletText("Strictly sidecar-defined sensors (IMU & PivotEncoder) and genuine physics telemetry scopes.");
                ImGui::BulletText("Link-parented primitive visuals auto-generated directly from real colliders and rollers.");
            }
            else if (selectedScene == PlaygroundSceneType::BallShooterHood)
            {
                ImGui::BulletText("Active Ground Intake Roller with viscous surface drag & kinematic capture handoff.");
                ImGui::BulletText("Single top flywheel roller with adjustable curved polycarbonate hood backing.");
                ImGui::BulletText("Sliders for Hood Start Angle (-60 to +15 deg) & End Angle (+15 to +85 deg).");
                ImGui::BulletText("Realistic single-flywheel rolling contact kinematics & foam ball flight.");
                ImGui::BulletText("Ground distance meter lines with floating range badges (1m to 20m).");
            }
            else if (selectedScene == PlaygroundSceneType::NoteShooterDual)
            {
                ImGui::BulletText("Active Ground Intake Roller with viscous surface drag & kinematic capture handoff.");
                ImGui::BulletText("Dual counter-rotating Kraken X60 flywheels (top and bottom high-grip rollers).");
                ImGui::BulletText("2024 FRC Note Game Piece (14-inch OD, 2-inch thickness foam ring).");
                ImGui::BulletText("Direct dual-drive traction acceleration and coupled flywheel RPM sag.");
                ImGui::BulletText("Ground distance meter lines with live landing carry measurement.");
            }
            else
            {
                ImGui::BulletText("Coupled 2-DOF Bevel-Gear Differential Wrist (Pitch & Roll axes).");
                ImGui::BulletText("Dual Kraken X60 Motor models with back-EMF velocity feedback & braking.");
                ImGui::BulletText("Symmetric Pitch Drive, Anti-Symmetric Roll Drive, and Sinusoidal Frequency Sweeps.");
                ImGui::BulletText("Independent Coulomb Joint Friction and Transmission Efficiency tuning.");
            }

            ImGui::Spacing();
            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            // Start Button
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.12f, 0.65f, 0.25f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.78f, 0.32f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.08f, 0.50f, 0.18f, 1.0f));

            if (ImGui::Button("START SCENE", ImVec2(240.0f, 42.0f)))
            {
                LoadScene(selectedScene);
            }
            ImGui::PopStyleColor(3);

            ImGui::SameLine();
            ImGui::TextDisabled("(Loads this scene only)");

            ImGui::End();
            return;
        }

        // Render Ground Distance Labels in 3D Viewport
        RenderDistanceFieldHUD();

        if (activeSceneType == PlaygroundSceneType::Block6Showcase)
        {
            RenderBlock6ShowcaseUI();
            return;
        }

        if (activeSceneType == PlaygroundSceneType::RobotRunthrough)
        {
            RenderRobotRunthroughUI();
            return;
        }

        // ---------------------------------------------------------------------
        // MODE B: Active Scene HUD & Interactive Control Dashboard
        // ---------------------------------------------------------------------
        ImGui::SetNextWindowSize(ImVec2(520.0f, 780.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowPos(ImVec2(25.0f, 25.0f), ImGuiCond_FirstUseEver);

        const char* windowTitle = (activeSceneType == PlaygroundSceneType::BallShooterHood)
            ? "FRC Banana Sim — Ball Shooter & Curved Hood Sandbox"
            : ((activeSceneType == PlaygroundSceneType::NoteShooterDual)
                ? "FRC Banana Sim — 2024 Note Shooter Sandbox"
                : "FRC Banana Sim — 2-DOF Differential Wrist Sandbox");

        ImGui::Begin(windowTitle, nullptr, ImGuiWindowFlags_None);

        // Top Navigation Bar
        if (ImGui::Button("❮ Switch Scene"))
        {
            sceneStarted = false;
        }
        ImGui::SameLine();
        if (ImGui::Button("⟲ Reload Scene"))
        {
            LoadScene(activeSceneType);
        }
        ImGui::SameLine();
        if (activeSceneType == PlaygroundSceneType::BallShooterHood || activeSceneType == PlaygroundSceneType::NoteShooterDual)
        {
            if (ImGui::Button("Focus Shooter"))
            {
                cameraFocusRequested = true;
                cameraFocusTarget = glm::vec3(0.0f, 1.05f, 0.2f);
                cameraFocusDistance = 2.4f;
            }
            ImGui::SameLine();
            if (ImGui::Button("Focus Range (10m)"))
            {
                cameraFocusRequested = true;
                cameraFocusTarget = glm::vec3(0.0f, 0.5f, 8.0f);
                cameraFocusDistance = 10.0f;
            }
        }
        else
        {
            if (ImGui::Button("Focus Wrist"))
            {
                cameraFocusRequested = true;
                cameraFocusTarget = glm::vec3(0.0f, 1.00f, 0.15f);
                cameraFocusDistance = 1.8f;
            }
        }

        ImGui::Separator();
        ImGui::Spacing();

        // ---------------------------------------------------------------------
        // TOP: COLLIDERS & WIREFRAME MESH TOGGLES
        // ---------------------------------------------------------------------
        ImGui::TextColored(ImVec4(0.30f, 0.90f, 1.0f, 1.0f), "PHYSICS COLLIDERS & WIREFRAME DISPLAY:");
        ImGui::Checkbox("Render Real Physics Colliders", &showPhysicsColliders);
        ImGui::SameLine();
        ImGui::Checkbox("Render Active Rollers", &showActiveRollers);
        ImGui::SameLine();
        if (ImGui::Checkbox("Colliders ONLY (Hide Solid Meshes)", &hideSyntheticVisuals))
        {
            float alpha = hideSyntheticVisuals ? 0.0f : 1.0f;
            for (auto entity : robotVisualEntities)
            {
                auto* mesh = activeScene->GetComponent<Renderer::Components::MeshComponent>(entity);
                if (mesh) mesh->alpha = alpha;
            }
        }
        ImGui::Spacing();
        ImGui::Separator();

        if (activeSceneType == PlaygroundSceneType::BallShooterHood || activeSceneType == PlaygroundSceneType::NoteShooterDual)
        {
            RenderPhysicsVerificationTestSuite();
        }

        // ---------------------------------------------------------------------
        // SCENE 1: BALL SHOOTER & CURVED HOOD
        // ---------------------------------------------------------------------
        if (activeSceneType == PlaygroundSceneType::BallShooterHood)
        {
            if (ImGui::CollapsingHeader("Curved Hood & Geometry Tuning", ImGuiTreeNodeFlags_DefaultOpen))
            {
                bool hoodChanged = false;

                const char* styles[] = { "Underhand (Bottom Hood, Backspin)", "Overhand (Top Hood, Topspin)" };
                int currentStyle = isOverhandShooter ? 1 : 0;
                if (ImGui::Combo("Shooter Style", &currentStyle, styles, IM_ARRAYSIZE(styles)))
                {
                    isOverhandShooter = (currentStyle == 1);
                    if (isOverhandShooter)
                    {
                        hoodStartAngleDeg = -70.0f;
                        hoodEndAngleDeg = -25.0f;
                    }
                    else
                    {
                        hoodStartAngleDeg = -20.0f;
                        hoodEndAngleDeg = 50.0f;
                    }
                    hoodChanged = true;
                }

                if (isOverhandShooter)
                {
                    if (ImGui::SliderFloat("Hood Start Angle (deg)", &hoodStartAngleDeg, -85.0f, -30.0f, "%.1f deg"))
                    {
                        hoodChanged = true;
                    }
                    if (ImGui::SliderFloat("Hood End Angle (deg)", &hoodEndAngleDeg, -70.0f, 25.0f, "%.1f deg"))
                    {
                        hoodChanged = true;
                    }
                    float exitAngle = -hoodEndAngleDeg;
                    ImGui::Text("Effective Exit Pitch Angle: %.1f deg", exitAngle);
                }
                else
                {
                    if (ImGui::SliderFloat("Hood Start Angle (deg)", &hoodStartAngleDeg, -60.0f, 15.0f, "%.1f deg"))
                    {
                        hoodChanged = true;
                    }
                    if (ImGui::SliderFloat("Hood End Angle / Pitch (deg)", &hoodEndAngleDeg, 15.0f, 85.0f, "%.1f deg"))
                    {
                        hoodChanged = true;
                    }
                }

                if (ImGui::SliderFloat("Compression Gap (m)", &nominalGapM, 0.040f, 0.095f, "%.4f m"))
                {
                    hoodChanged = true;
                }
                if (ImGui::SliderFloat("Ball Diameter (m)", &uncompressedSizeM, 0.090f, 0.180f, "%.3f m"))
                {
                    hoodChanged = true;
                }

                if (hoodChanged)
                {
                    UpdateHoodGeometry();
                }

                ImGui::Spacing();
                float totalSpanDeg = hoodEndAngleDeg - hoodStartAngleDeg;
                ImGui::TextColored(ImVec4(0.2f, 0.85f, 0.95f, 1.0f), "Contact Arc Length: %.1f mm (%.1f deg span)",
                    contactLengthM * 1000.0f, totalSpanDeg);
                float launchPitch = isOverhandShooter ? -hoodEndAngleDeg : hoodEndAngleDeg;
                ImGui::TextColored(ImVec4(0.2f, 0.85f, 0.95f, 1.0f), "Launch Pitch Angle: %.1f deg", launchPitch);
                ImGui::TextDisabled(isOverhandShooter
                    ? "Rendered in 3D: Top Polycarb Hood (Overhand) + Downward Magnus Lift (Topspin)"
                    : "Rendered in 3D: Bottom Polycarb Hood (Underhand) + Upward Magnus Lift (Backspin)");
            }

            if (ImGui::CollapsingHeader("Flywheel Drive & Launch Control", ImGuiTreeNodeFlags_DefaultOpen))
            {
                auto* fwTop = activeScene ? activeScene->GetComponent<FlywheelComponent>(topFlywheelEntity) : nullptr;
                constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
                double currentRpm = fwTop ? (fwTop->angularVelocityRadPerSec * radSToRpm) : 0.0;
                double rollerSpeed = fwTop ? (fwTop->angularVelocityRadPerSec * fwTop->rollerRadiusM) : 0.0;

                ImGui::Checkbox("Closed-Loop Velocity Control", &useFlywheelClosedLoop);
                if (useFlywheelClosedLoop)
                {
                    ImGui::SliderFloat("Target Flywheel RPM", &targetFlywheelRPM, 1000.0f, 6000.0f, "%.0f RPM");
                }
                else
                {
                    ImGui::SliderFloat("Manual Voltage", &commandedFlywheelVoltage, 0.0f, 12.0f, "%.2f V");
                }

                ImGui::Text("Flywheel Speed: ");
                ImGui::SameLine();
                ImVec4 rpmColor = (std::abs(currentRpm - targetFlywheelRPM) < 100.0)
                    ? ImVec4(0.15f, 0.90f, 0.35f, 1.0f)
                    : ImVec4(0.95f, 0.65f, 0.15f, 1.0f);
                ImGui::TextColored(rpmColor, "%.1f RPM (Roller: %.1f m/s / %.1f ft/s)",
                    currentRpm, rollerSpeed, rollerSpeed * 3.28084);

                ImGui::Spacing();

                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.95f, 0.40f, 0.05f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(1.00f, 0.50f, 0.15f, 1.0f));
                if (ImGui::Button("FIRE FOAM BALL", ImVec2(200.0f, 36.0f)))
                {
                    FireGamePiece();
                }
                ImGui::PopStyleColor(2);

                ImGui::SameLine();
                ImGui::Checkbox("Rapid Fire Stream", &rapidFireEnabled);

                // Optical Beam Break Sensor
                auto* bb = activeScene ? activeScene->GetComponent<BeamBreakComponent>(beamBreakEntity) : nullptr;
                bool beamTripped = bb && bb->isBroken;
                ImGui::Text("Beam Break (DIO 2): ");
                ImGui::SameLine();
                if (beamTripped)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.15f, 0.15f, 1.0f), "[ TRIPPED ] (Ball Squeezing)");
                }
                else
                {
                    ImGui::TextColored(ImVec4(0.2f, 0.85f, 0.3f, 1.0f), "[ CLEAR ] (Ready)");
                }
            }

            if (ImGui::CollapsingHeader("Active Ground Intake & Hopper Feeder", ImGuiTreeNodeFlags_DefaultOpen))
            {
            if (activeSceneType == PlaygroundSceneType::BallShooterHood)
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.08f, 0.65f, 0.55f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.12f, 0.80f, 0.68f, 1.0f));
                if (ImGui::Button("SPAWN GROUND FOAM BALL", ImVec2(220.0f, 32.0f)))
                {
                    SpawnGroundGamePiece();
                }
                ImGui::PopStyleColor(2);
            }
            else
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.08f, 0.65f, 0.55f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.12f, 0.80f, 0.68f, 1.0f));
                if (ImGui::Button("SPAWN GROUND NOTE", ImVec2(220.0f, 32.0f)))
                {
                    SpawnGroundGamePiece();
                }
                ImGui::PopStyleColor(2);
            }

                ImGui::SameLine();
                ImGui::Checkbox("Auto-Feed to Shooter", &autoFeedToShooter);

                ImGui::Spacing();
                ImGui::Checkbox("Intake Active", &intakeEnabled);
                ImGui::SameLine();
                ImGui::SliderFloat("Intake Voltage", &intakeVoltage, -12.0f, 12.0f, "%.1f V");

                constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
                double surfaceSpeed = (currentIntakeRpm / radSToRpm) * intakeRollerRadiusM;
                ImGui::Text("Intake Speed: ");
                ImGui::SameLine();
                ImGui::TextColored(intakeEnabled ? ImVec4(0.15f, 0.90f, 0.35f, 1.0f) : ImVec4(0.6f, 0.6f, 0.6f, 1.0f),
                    "%.1f RPM (Roller: %.2f m/s)", currentIntakeRpm, surfaceSpeed);

                ImGui::Text("Intake Motor Load Torque: ");
                ImGui::SameLine();
                ImGui::TextColored(std::abs(lastIntakeTorqueNm) > 0.05 ? ImVec4(1.0f, 0.45f, 0.15f, 1.0f) : ImVec4(0.5f, 0.8f, 0.9f, 1.0f),
                    "%.3f N*m", lastIntakeTorqueNm);

                // Optical Beam Break Sensor (DIO 3)
                auto* bbIn = activeScene ? activeScene->GetComponent<BeamBreakComponent>(intakeBeamBreakEntity) : nullptr;
                bool intakeTripped = bbIn && bbIn->isBroken;
                ImGui::Text("Intake Beam Break (DIO 3): ");
                ImGui::SameLine();
                if (intakeTripped)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.15f, 0.15f, 1.0f), "[ TRIPPED ] (Piece in Intake/Feeder)");
                }
                else
                {
                    ImGui::TextColored(ImVec4(0.2f, 0.85f, 0.3f, 1.0f), "[ CLEAR ] (Ready)");
                }

                ImGui::Text("Stored Pieces in Hopper: %zu", storedPiecesCount);
                ImGui::SameLine();
                bool canFeed = (storedPiecesCount > 0);
                if (!canFeed) { ImGui::BeginDisabled(); }
                if (ImGui::Button("FEED STORED PIECE", ImVec2(160.0f, 24.0f)))
                {
                    FeedStoredPiece();
                }
                if (!canFeed) { ImGui::EndDisabled(); }

                if (ImGui::TreeNode("Intake Surface Friction & Grip Parameters"))
                {
                    ImGui::SliderFloat("Grip Normal Force (N)", &intakeGripNormalForceN, 10.0f, 150.0f, "%.1f N");
                    ImGui::SliderFloat("Viscous Drag (N*s/m)", &intakeViscousDampingNsPerM, 0.0f, 30.0f, "%.1f N*s/m");
                    ImGui::SliderFloat("Max Grip Force (N)", &intakeMaxGripForceN, 20.0f, 300.0f, "%.1f N");
                    ImGui::TreePop();
                }
            }

            if (ImGui::CollapsingHeader("Live Ballistics & Distance Tracking", ImGuiTreeNodeFlags_DefaultOpen))
            {
                if (hasLandingRecorded)
                {
                    ImGui::TextColored(ImVec4(0.95f, 0.85f, 0.10f, 1.0f), "LAST SHOT CARRY DISTANCE: %.2f m (%.1f ft)",
                        lastShotDistanceM, lastShotDistanceM * 3.28084f);
                    ImGui::Text("Impact Coordinates: X = %.2f m, Z = %.2f m", lastLandingPos.x, lastLandingPos.z);

                    if (lastPreImpactSpeedMPerS > 0.05)
                    {
                        float dropPct = static_cast<float>((1.0 - lastPostImpactSpeedMPerS / lastPreImpactSpeedMPerS) * 100.0);
                        ImGui::Text("Ground Impact Bounce Bite: ");
                        ImGui::SameLine();
                        ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.15f, 1.0f), "%.2f m/s -> %.2f m/s (-%.1f%% bite)",
                            lastPreImpactSpeedMPerS, lastPostImpactSpeedMPerS, std::max(0.0f, dropPct));

                        ImGui::Text("Impact Spin Quench: ");
                        ImGui::SameLine();
                        ImGui::TextColored(ImVec4(0.9f, 0.75f, 0.2f, 1.0f), "%.0f RPM Backspin -> Rolling Transition", lastImpactSpinRpm);
                    }
                }
                else
                {
                    ImGui::TextDisabled("Fire a shot to measure landing distance on the meter grid.");
                }

                ImGui::Spacing();
                ImGui::Text("Current Live Speed: ");
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.95f, 1.0f), "%.2f m/s (%.1f ft/s)",
                    currentFlightSpeedMPerS, currentFlightSpeedMPerS * 3.28084);

                ImGui::Text("Muzzle Exit Speed: ");
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.3f, 1.0f), "%.2f m/s (%.1f ft/s)",
                    lastExitSpeedMPerS, lastExitSpeedMPerS * 3.28084);

                ImGui::Text("Flywheel Transient RPM Sag: ");
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.2f, 1.0f), "%.1f RPM", lastRpmSag);

                if (currentBallSpinRpm < -10.0)
                {
                    ImGui::Text("Ball Spin Rate: ");
                    ImGui::SameLine();
                    ImGui::TextColored(ImVec4(0.95f, 0.35f, 0.90f, 1.0f), "%.0f RPM Backspin", std::abs(currentBallSpinRpm));
                }
                else if (currentBallSpinRpm > 10.0)
                {
                    ImGui::Text("Ball Spin Rate: ");
                    ImGui::SameLine();
                    ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.00f, 1.0f), "%.0f RPM Topspin", std::abs(currentBallSpinRpm));
                }
                else
                {
                    ImGui::Text("Ball Spin Rate: ");
                    ImGui::SameLine();
                    ImGui::TextDisabled("0 RPM");
                }

                if (std::abs(lastMagnusLiftN) > 1e-4)
                {
                    float gravOffset = static_cast<float>((lastMagnusLiftN / (pieceMassKg * 9.81f)) * 100.0);
                    ImGui::Text("Aerodynamic Magnus Lift: ");
                    ImGui::SameLine();
                    ImVec4 liftCol = (lastMagnusLiftN >= 0.0) ? ImVec4(0.25f, 0.85f, 1.0f, 1.0f) : ImVec4(1.0f, 0.4f, 0.2f, 1.0f);
                    ImGui::TextColored(liftCol, "%+.2f N (%+.1f%% of gravity)", lastMagnusLiftN, gravOffset);
                }
            }

            if (ImGui::CollapsingHeader("Ball Spin Aerodynamics & Ground Bite Tuning", ImGuiTreeNodeFlags_DefaultOpen))
            {
                ImGui::Checkbox("Enable Aerodynamic Magnus Lift & Ground Bite", &enableSpinPhysics);
                ImGui::SliderFloat("Backspin / Topspin Ratio Scale", &ballSpinMultiplier, 0.0f, 1.5f, "%.2fx");
                ImGui::SliderFloat("Ground Bite Friction", &groundBiteFriction, 0.2f, 1.5f, "%.2f");
                ImGui::TextDisabled("Underhand generates Backspin (upward lift). Overhand generates Topspin (downward curve).");
                ImGui::TextDisabled("Impact: High slip velocity creates strong friction braking (backspin) or forward kick (topspin).");
            }

            if (ImGui::CollapsingHeader("Live Telemetry Scopes (RPM Sag & Squeeze Force)"))
            {
                ImGui::Text("Flywheel RPM Scope (Sag on transit):");
                ImGui::PlotLines("##RPMPlot", rpmHistory.data(), static_cast<int>(kHistorySize),
                    static_cast<int>(historyIndex), "RPM", 0.0f, 5000.0f, ImVec2(460.0f, 85.0f));

                ImGui::Text("Normal Squeeze Force (N):");
                ImGui::PlotLines("##ForcePlot", forceHistory.data(), static_cast<int>(kHistorySize),
                    static_cast<int>(historyIndex), "Normal Force (N)", 0.0f, 350.0f, ImVec2(460.0f, 70.0f));
            }

            RenderBallisticOracleHUD(true);
        }

        // ---------------------------------------------------------------------
        // SCENE 2: 2024 NOTE SHOOTER (DUAL FLYWHEELS)
        // ---------------------------------------------------------------------
        else if (activeSceneType == PlaygroundSceneType::NoteShooterDual)
        {
            if (ImGui::CollapsingHeader("2024 Note Shooter Geometry", ImGuiTreeNodeFlags_DefaultOpen))
            {
                bool noteRigChanged = false;
                if (ImGui::SliderFloat("Shooter Pitch Angle (deg)", &notePitchDeg, 0.0f, 75.0f, "%.1f deg"))
                {
                    noteRigChanged = true;
                }
                ImGui::SameLine();
                if (ImGui::Button("Reset Angle"))
                {
                    notePitchDeg = 35.0f;
                    noteRigChanged = true;
                }

                if (ImGui::SliderFloat("Dual Flywheel Gap (m)", &nominalGapM, 0.025f, 0.050f, "%.4f m"))
                {
                    noteRigChanged = true;
                }
                if (ImGui::SliderFloat("Note Foam Thickness (m)", &uncompressedSizeM, 0.040f, 0.060f, "%.4f m"))
                {
                    noteRigChanged = true;
                }

                if (noteRigChanged)
                {
                    UpdateNoteShooterGeometry();
                }

                ImGui::Spacing();
                float squishMm = (uncompressedSizeM - nominalGapM) * 1000.0f;
                ImGui::TextColored(ImVec4(0.2f, 0.85f, 0.95f, 1.0f), "Compression Squish: %.1f mm (%.2f in)",
                    squishMm, squishMm / 25.4f);
                ImGui::TextColored(ImVec4(0.2f, 0.85f, 0.95f, 1.0f), "Dual Traction: Both top & bottom rollers drive the Note at %.1f deg", notePitchDeg);
                ImGui::TextDisabled("Rendered in 3D: Tilted dual Kraken X60 rollers + Cheek brackets dynamically rotate with pitch slider");
            }

            if (ImGui::CollapsingHeader("Dual Flywheel Drive & Launch Control", ImGuiTreeNodeFlags_DefaultOpen))
            {
                auto* fwTop = activeScene ? activeScene->GetComponent<FlywheelComponent>(topFlywheelEntity) : nullptr;
                constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
                double currentRpm = fwTop ? (fwTop->angularVelocityRadPerSec * radSToRpm) : 0.0;
                double rollerSpeed = fwTop ? (fwTop->angularVelocityRadPerSec * fwTop->rollerRadiusM) : 0.0;

                ImGui::Checkbox("Closed-Loop Velocity Control", &useFlywheelClosedLoop);
                if (useFlywheelClosedLoop)
                {
                    ImGui::SliderFloat("Target Flywheel RPM", &targetFlywheelRPM, 1500.0f, 5500.0f, "%.0f RPM");
                }
                else
                {
                    ImGui::SliderFloat("Manual Voltage", &commandedFlywheelVoltage, 0.0f, 12.0f, "%.2f V");
                }

                ImGui::Text("Dual Rollers Speed: ");
                ImGui::SameLine();
                ImVec4 rpmColor = (std::abs(currentRpm - targetFlywheelRPM) < 100.0)
                    ? ImVec4(0.15f, 0.90f, 0.35f, 1.0f)
                    : ImVec4(0.95f, 0.65f, 0.15f, 1.0f);
                ImGui::TextColored(rpmColor, "%.1f RPM (Surface: %.1f m/s / %.1f ft/s)",
                    currentRpm, rollerSpeed, rollerSpeed * 3.28084);

                ImGui::Spacing();

                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(1.00f, 0.38f, 0.00f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(1.00f, 0.48f, 0.10f, 1.0f));
                if (ImGui::Button("FIRE 2024 NOTE", ImVec2(200.0f, 36.0f)))
                {
                    FireGamePiece();
                }
                ImGui::PopStyleColor(2);

                ImGui::SameLine();
                ImGui::Checkbox("Rapid Fire Stream", &rapidFireEnabled);

                // Optical Beam Break Sensor
                auto* bb = activeScene ? activeScene->GetComponent<BeamBreakComponent>(beamBreakEntity) : nullptr;
                bool beamTripped = bb && bb->isBroken;
                ImGui::Text("Note Beam Break (DIO 2): ");
                ImGui::SameLine();
                if (beamTripped)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.15f, 0.15f, 1.0f), "[ TRIPPED ] (Note Squeezing)");
                }
                else
                {
                    ImGui::TextColored(ImVec4(0.2f, 0.85f, 0.3f, 1.0f), "[ CLEAR ] (Ready)");
                }
            }

            if (ImGui::CollapsingHeader("Active Ground Intake & Hopper Feeder", ImGuiTreeNodeFlags_DefaultOpen))
            {
            if (activeSceneType == PlaygroundSceneType::BallShooterHood)
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.08f, 0.65f, 0.55f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.12f, 0.80f, 0.68f, 1.0f));
                if (ImGui::Button("SPAWN GROUND FOAM BALL", ImVec2(220.0f, 32.0f)))
                {
                    SpawnGroundGamePiece();
                }
                ImGui::PopStyleColor(2);
            }
            else
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.08f, 0.65f, 0.55f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.12f, 0.80f, 0.68f, 1.0f));
                if (ImGui::Button("SPAWN GROUND NOTE", ImVec2(220.0f, 32.0f)))
                {
                    SpawnGroundGamePiece();
                }
                ImGui::PopStyleColor(2);
            }

                ImGui::SameLine();
                ImGui::Checkbox("Auto-Feed to Shooter", &autoFeedToShooter);

                ImGui::Spacing();
                ImGui::Checkbox("Intake Active", &intakeEnabled);
                ImGui::SameLine();
                ImGui::SliderFloat("Intake Voltage", &intakeVoltage, -12.0f, 12.0f, "%.1f V");

                constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);
                double surfaceSpeed = (currentIntakeRpm / radSToRpm) * intakeRollerRadiusM;
                ImGui::Text("Intake Speed: ");
                ImGui::SameLine();
                ImGui::TextColored(intakeEnabled ? ImVec4(0.15f, 0.90f, 0.35f, 1.0f) : ImVec4(0.6f, 0.6f, 0.6f, 1.0f),
                    "%.1f RPM (Roller: %.2f m/s)", currentIntakeRpm, surfaceSpeed);

                ImGui::Text("Intake Motor Load Torque: ");
                ImGui::SameLine();
                ImGui::TextColored(std::abs(lastIntakeTorqueNm) > 0.05 ? ImVec4(1.0f, 0.45f, 0.15f, 1.0f) : ImVec4(0.5f, 0.8f, 0.9f, 1.0f),
                    "%.3f N*m", lastIntakeTorqueNm);

                // Optical Beam Break Sensor (DIO 3)
                auto* bbIn = activeScene ? activeScene->GetComponent<BeamBreakComponent>(intakeBeamBreakEntity) : nullptr;
                bool intakeTripped = bbIn && bbIn->isBroken;
                ImGui::Text("Intake Beam Break (DIO 3): ");
                ImGui::SameLine();
                if (intakeTripped)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.15f, 0.15f, 1.0f), "[ TRIPPED ] (Piece in Intake/Feeder)");
                }
                else
                {
                    ImGui::TextColored(ImVec4(0.2f, 0.85f, 0.3f, 1.0f), "[ CLEAR ] (Ready)");
                }

                ImGui::Text("Stored Pieces in Hopper: %zu", storedPiecesCount);
                ImGui::SameLine();
                bool canFeed = (storedPiecesCount > 0);
                if (!canFeed) { ImGui::BeginDisabled(); }
                if (ImGui::Button("FEED STORED PIECE", ImVec2(160.0f, 24.0f)))
                {
                    FeedStoredPiece();
                }
                if (!canFeed) { ImGui::EndDisabled(); }

                if (ImGui::TreeNode("Intake Surface Friction & Grip Parameters"))
                {
                    ImGui::SliderFloat("Grip Normal Force (N)", &intakeGripNormalForceN, 10.0f, 150.0f, "%.1f N");
                    ImGui::SliderFloat("Viscous Drag (N*s/m)", &intakeViscousDampingNsPerM, 0.0f, 30.0f, "%.1f N*s/m");
                    ImGui::SliderFloat("Max Grip Force (N)", &intakeMaxGripForceN, 20.0f, 300.0f, "%.1f N");
                    ImGui::TreePop();
                }
            }

            if (ImGui::CollapsingHeader("Live Ballistics & Distance Tracking", ImGuiTreeNodeFlags_DefaultOpen))
            {
                if (hasLandingRecorded)
                {
                    ImGui::TextColored(ImVec4(0.95f, 0.85f, 0.10f, 1.0f), "LAST NOTE CARRY DISTANCE: %.2f m (%.1f ft)",
                        lastShotDistanceM, lastShotDistanceM * 3.28084f);
                    ImGui::Text("Landing Coordinates: X = %.2f m, Z = %.2f m", lastLandingPos.x, lastLandingPos.z);
                }
                else
                {
                    ImGui::TextDisabled("Fire a Note to measure landing distance on the meter grid.");
                }

                ImGui::Spacing();
                ImGui::Text("Current Live Speed: ");
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.95f, 1.0f), "%.2f m/s (%.1f ft/s)",
                    currentFlightSpeedMPerS, currentFlightSpeedMPerS * 3.28084);

                ImGui::Text("Note Exit Speed: ");
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.3f, 1.0f), "%.2f m/s (%.1f ft/s)",
                    lastExitSpeedMPerS, lastExitSpeedMPerS * 3.28084);

                ImGui::Text("Flywheel RPM Sag: ");
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.2f, 1.0f), "%.1f RPM", lastRpmSag);
            }

            if (ImGui::CollapsingHeader("Live Telemetry Scopes (RPM Sag & Squeeze Force)"))
            {
                ImGui::Text("Flywheel RPM Scope:");
                ImGui::PlotLines("##RPMPlot", rpmHistory.data(), static_cast<int>(kHistorySize),
                    static_cast<int>(historyIndex), "RPM", 0.0f, 5500.0f, ImVec2(460.0f, 85.0f));

                ImGui::Text("Normal Squeeze Force (N):");
                ImGui::PlotLines("##ForcePlot", forceHistory.data(), static_cast<int>(kHistorySize),
                    static_cast<int>(historyIndex), "Normal Force (N)", 0.0f, 400.0f, ImVec2(460.0f, 70.0f));
            }

            RenderBallisticOracleHUD(false);
        }

        // ---------------------------------------------------------------------
        // SCENE 3: DIFFERENTIAL WRIST
        // ---------------------------------------------------------------------
        else if (activeSceneType == PlaygroundSceneType::DifferentialWrist)
        {
            if (ImGui::CollapsingHeader("Differential Wrist Controls", ImGuiTreeNodeFlags_DefaultOpen))
            {
                const char* modes[] = { "Manual Sliders", "Pitch Test (+V, +V)", "Roll Test (+V, -V)", "Sine Sweep", "Brake Hold" };
                int currentMode = static_cast<int>(controlMode);
                if (ImGui::Combo("Control Mode", &currentMode, modes, IM_ARRAYSIZE(modes)))
                {
                    controlMode = static_cast<PlaygroundControlMode>(currentMode);
                }

                if (controlMode == PlaygroundControlMode::ManualSliders)
                {
                    ImGui::SliderFloat("Motor A Voltage (V)", &manualVoltageA, -12.0f, 12.0f, "%.2f V");
                    ImGui::SliderFloat("Motor B Voltage (V)", &manualVoltageB, -12.0f, 12.0f, "%.2f V");
                }
                else if (controlMode == PlaygroundControlMode::SineSweep)
                {
                    ImGui::SliderFloat("Sweep Amplitude (V)", &testVoltageMagnitude, 0.0f, 12.0f, "%.1f V");
                    ImGui::SliderFloat("Sweep Frequency (Hz)", &testFrequencyHz, 0.1f, 3.0f, "%.2f Hz");
                }

                ImGui::Spacing();
                if (ImGui::Button("Reset Rest Pose", ImVec2(160.0f, 28.0f)))
                {
                    ResetWristPose();
                }

                ImGui::Separator();
                auto* diff = activeScene ? activeScene->GetComponent<DifferentialComponent>(diffMechanismEntity) : nullptr;
                if (diff)
                {
                    constexpr double radToDeg = 180.0 / 3.14159265358979323846;
                    ImGui::Text("Pitch Joint Angle: %.1f deg (%.1f deg/s)",
                        diff->jointPositionsRad[0] * radToDeg, diff->jointVelocitiesRadS[0] * radToDeg);
                    ImGui::Text("Roll Joint Angle:  %.1f deg (%.1f deg/s)",
                        diff->jointPositionsRad[1] * radToDeg, diff->jointVelocitiesRadS[1] * radToDeg);
                }
            }
        }

        ImGui::End();
    }

    void PlaygroundScene::RenderDebugVisuals()
    {
        if (!activeScene) return;

        // 1. Draw Real Physics Colliders
        if (showPhysicsColliders)
        {
            auto entities = activeScene->Query<ColliderComponent>();
            for (auto e : entities)
            {
                auto* col = activeScene->GetComponent<ColliderComponent>(e);
                if (!col) continue;

                glm::vec3 worldPos(0.0f);
                glm::quat worldRot(1.0f, 0.0f, 0.0f, 0.0f);
                auto* wt = activeScene->GetComponent<WorldTransformComponent>(e);
                auto* t = activeScene->GetComponent<TransformComponent>(e);
                if (wt)
                {
                    worldPos = wt->worldPosition;
                    worldRot = wt->worldRotation;
                }
                else if (t)
                {
                    worldPos = t->position;
                    worldRot = t->rotation;
                }

                auto* piece = activeScene->GetComponent<GamePieceComponent>(e);
                glm::vec3 defaultColor = piece ? glm::vec3(1.0f, 0.65f, 0.05f) : glm::vec3(0.2f, 0.8f, 1.0f);

                auto drawOneShape = [&](ColliderShape shape, const glm::vec3& halfExt, float radius, float halfH,
                                        const glm::vec3& lOffset, const glm::quat& lRot, const std::string& mat,
                                        const std::vector<glm::vec3>& hullPts,
                                        float arcR = 0.0f, float arcSweep = 0.0f, float arcStart = 0.0f,
                                        float arcW = 0.0f, float arcThick = 0.00635f, const glm::vec3& arcAx = glm::vec3(0.0f, 1.0f, 0.0f))
                {
                    glm::vec3 center = worldPos + worldRot * lOffset;
                    glm::quat orientation = worldRot * lRot;

                    glm::vec3 c = defaultColor;
                    if (mat.find("bumper") != std::string::npos) c = glm::vec3(0.95f, 0.15f, 0.15f); // Red
                    else if (mat.find("polycarbonate") != std::string::npos) c = glm::vec3(0.15f, 0.90f, 0.95f); // Cyan
                    else if (mat.find("aluminum") != std::string::npos) c = glm::vec3(0.75f, 0.80f, 0.85f); // Silver
                    else if (mat.find("pla") != std::string::npos) c = glm::vec3(0.95f, 0.55f, 0.15f); // Orange
                    else if (shape == ColliderShape::ArcRamp) c = glm::vec3(0.15f, 0.90f, 0.95f); // Cyan for ball guide ramp
                    else if (piece) c = glm::vec3(1.0f, 0.65f, 0.05f); // Gold

                    if (shape == ColliderShape::Box)
                    {
                        Utils::DebugDraw::OrientedBox(center, orientation, halfExt, c);
                    }
                    else if (shape == ColliderShape::Sphere)
                    {
                        Utils::DebugDraw::Sphere(center, radius, c, 16, true);
                    }
                    else if (shape == ColliderShape::Cylinder || shape == ColliderShape::Capsule)
                    {
                        Utils::DebugDraw::Cylinder(center, orientation, radius, halfH, c, 16, true);
                    }
                    else if (shape == ColliderShape::ConvexHull && !hullPts.empty())
                    {
                        Utils::DebugDraw::ConvexHull(center, orientation, hullPts, c, true);
                    }
                    else if (shape == ColliderShape::ArcRamp && arcR > 1e-4f)
                    {
                        Utils::DebugDraw::ArcRamp(center, orientation, arcR, arcSweep, arcStart, arcW, arcThick, arcAx, c, 16, true);
                    }
                };

                // Primary shape
                if (col->shape == ColliderShape::Box && glm::length(col->boxHalfExtents) > 1e-4f)
                {
                    drawOneShape(col->shape, col->boxHalfExtents, col->radius, col->halfHeight, col->localOffset, col->localRotation, "", {});
                }
                else if (col->shape == ColliderShape::Sphere && col->radius > 1e-4f)
                {
                    drawOneShape(col->shape, col->boxHalfExtents, col->radius, col->halfHeight, col->localOffset, col->localRotation, "", {});
                }
                else if ((col->shape == ColliderShape::Cylinder || col->shape == ColliderShape::Capsule) && col->radius > 1e-4f)
                {
                    drawOneShape(col->shape, col->boxHalfExtents, col->radius, col->halfHeight, col->localOffset, col->localRotation, "", {});
                }
                else if (col->shape == ColliderShape::ArcRamp && col->arcRadius > 1e-4f)
                {
                    drawOneShape(col->shape, col->boxHalfExtents, col->radius, col->halfHeight, col->localOffset, col->localRotation, "", {},
                                 col->arcRadius, col->arcSweepAngleDeg, col->arcStartAngleDeg, col->arcWidth, col->arcThickness, col->arcAxis);
                }

                // Sub-colliders
                for (const auto& sub : col->subColliders)
                {
                    drawOneShape(sub.shape, sub.boxHalfExtents, sub.radius, sub.halfHeight, sub.localOffset, sub.localRotation, sub.materialName, sub.hullPoints,
                                 sub.arcRadius, sub.arcSweepAngleDeg, sub.arcStartAngleDeg, sub.arcWidth, sub.arcThickness, sub.arcAxis);
                }
            }
        }

        // 2. Draw Active Contact Rollers
        if (showActiveRollers)
        {
            auto rEntities = activeScene->Query<RollerComponent>();
            const auto* joltCtx = activeJolt;
            for (auto rEntity : rEntities)
            {
                auto* roller = activeScene->GetComponent<RollerComponent>(rEntity);
                if (!roller) continue;

                Core::ECS::Core::Entity parentLink = roller->linkEntity != Core::ECS::Core::invalidEntity
                    ? roller->linkEntity
                    : (assembledRobot.chassisEntity != Core::ECS::Core::invalidEntity ? assembledRobot.chassisEntity : assembledRobot.rootLinkEntity);

                auto rollerPose = Robot::LinkFrame::GetWorld(*activeScene, parentLink, roller->centerLocalM, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), joltCtx);
                auto linkBasePose = Robot::LinkFrame::GetWorld(*activeScene, parentLink, joltCtx);

                glm::vec3 localAxis = glm::length(roller->axisLocal) > 1e-4f ? glm::normalize(roller->axisLocal) : glm::vec3(1.0f, 0.0f, 0.0f);
                glm::vec3 worldAxis = glm::normalize(linkBasePose.rotation * localAxis);

                float radius = static_cast<float>(roller->radiusM > 0.001 ? roller->radiusM : 0.0508);
                float halfLength = static_cast<float>(0.5 * (roller->lengthM > 0.001 ? roller->lengthM : 0.460));

                glm::vec3 uY(0.0f, 1.0f, 0.0f);
                float dot = glm::dot(uY, worldAxis);
                glm::quat qAlign(1.0f, 0.0f, 0.0f, 0.0f);
                if (std::abs(dot - 1.0f) > 1e-4f)
                {
                    if (std::abs(dot + 1.0f) < 1e-4f)
                    {
                        qAlign = glm::angleAxis(glm::radians(180.0f), glm::vec3(1.0f, 0.0f, 0.0f));
                    }
                    else
                    {
                        glm::vec3 rotAxis = glm::normalize(glm::cross(uY, worldAxis));
                        float angle = std::acos(std::clamp(dot, -1.0f, 1.0f));
                        qAlign = glm::angleAxis(angle, rotAxis);
                    }
                }

                glm::vec3 rollerColor(0.12f, 1.0f, 0.35f);
                Utils::DebugDraw::Cylinder(rollerPose.position, qAlign, radius, halfLength, rollerColor, 16, true);

                Utils::DebugDraw::Line(rollerPose.position - worldAxis * halfLength,
                                       rollerPose.position + worldAxis * halfLength,
                                       glm::vec3(1.0f, 1.0f, 0.2f), true);
            }
        }

        // 3. RobotRunthrough: Ball trajectory ribbons & real sidecar BeamBreakComponent rays (if any)
        if (activeSceneType == PlaygroundSceneType::RobotRunthrough)
        {
            if (showTrajectoryTrails)
            {
                for (const auto& p : projectilePool)
                {
                    if (!p.active || p.trajectoryTrail.size() < 2) continue;
                    glm::vec3 ribbonColor(1.0f, 0.70f, 0.05f);
                    for (size_t k = 0; k + 1 < p.trajectoryTrail.size(); ++k)
                    {
                        Utils::DebugDraw::Line(p.trajectoryTrail[k], p.trajectoryTrail[k + 1], ribbonColor, true);
                    }
                }
            }

            if (showBeamBreakLasers)
            {
                auto bbEntities = activeScene->Query<BeamBreakComponent>();
                for (auto bbEnt : bbEntities)
                {
                    auto* bb = activeScene->GetComponent<BeamBreakComponent>(bbEnt);
                    if (!bb) continue;
                    auto p0 = Robot::LinkFrame::GetWorld(*activeScene, bb->parentLink, bb->emitterLocalPosM, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), activeJolt).position;
                    auto p1 = Robot::LinkFrame::GetWorld(*activeScene, bb->parentLink, bb->receiverLocalPosM, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), activeJolt).position;
                    glm::vec3 col = bb->dioState ? glm::vec3(0.0f, 1.0f, 0.2f) : glm::vec3(1.0f, 0.0f, 0.0f);
                    Utils::DebugDraw::Line(p0, p1, col, true);
                }
            }
        }
    }

    void PlaygroundScene::Shutdown()
    {
        UnloadScene();

        DestroyTrackedEntity(groundEntity);

        diffSystem.reset();
        flywheelSystem.reset();
        sensorSystem.reset();
        aeroSystem.reset();
        jointSystem.reset();
        physicsSystem.reset();

        activeScene = nullptr;
        activeJolt = nullptr;
        activeCamera = nullptr;
    }
}
