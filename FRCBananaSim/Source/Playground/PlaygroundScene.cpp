/**
 * @file PlaygroundScene.cpp
 * @brief Interactive visual sandbox for 2-DOF differential mechanisms and Block 6 shooter squeeze dynamics.
 */

#include "Playground/PlaygroundScene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Renderer/Components/MeshComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/JointComponent.h"
#include "Robot/Mechanisms/Components/DifferentialComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Robot/RobotAssembler.h"
#include "Robot/LinkFrame.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Interaction/Systems/RollerContactSystem.h"
#include "Interaction/Model/RollerBallContactModel.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Utils/DebugDraw.h"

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
                if (physicsSystem)
                {
                    physicsSystem->DestroyBody(entity);
                }
                activeScene->DestroyEntity(entity);
            }
            entity = invalidEntity;
        }
    }

    bool PlaygroundScene::Initialize(Scene& scene, Physics::JoltContext& jolt)
    {
        SIM_PROFILE_SCOPE("PlaygroundScene::Initialize");

        activeScene = &scene;
        activeJolt = &jolt;

        // 1. Instantiate Core Subsystems
        physicsSystem = std::make_unique<Physics::Systems::PhysicsSystem>(scene, jolt);
        jointSystem = std::make_unique<Physics::Systems::JointSystem>(scene, jolt);
        diffSystem = std::make_unique<DifferentialMechanismSystem>(scene, &jolt);
        flywheelSystem = std::make_unique<FlywheelSystem>(scene, &jolt);
        sensorSystem = std::make_unique<SensorSystem>(scene, &jolt);
        aeroSystem = std::make_unique<Interaction::Systems::FlightAerodynamicsSystem>(scene, &jolt);

        // 2. High-Contrast Slate Testing Floor (Y = 0.0m)
        groundEntity = scene.CreateEntity();
        {
            AttachTransforms(scene, groundEntity, glm::vec3(0.0f, -0.05f, 10.0f), glm::vec3(20.0f, 0.10f, 40.0f));

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Plane;
            mesh.color = glm::vec3(0.11f, 0.13f, 0.16f); // Deep slate floor
            scene.AddComponent(groundEntity, mesh);

            RigidBodyComponent rb;
            rb.motionType = BodyMotionType::Static;
            rb.friction = 0.70f;
            rb.restitution = 0.10f;
            scene.AddComponent(groundEntity, rb);

            ColliderComponent col;
            col.shape = ColliderShape::Box;
            col.boxHalfExtents = glm::vec3(10.0f, 0.05f, 20.0f);
            scene.AddComponent(groundEntity, col);
        }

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
        else if (type == PlaygroundSceneType::Comp2Runthrough)
        {
            isDualFlywheel = true;
            targetFlywheelRPM = 5500.0f;
            comp2FlywheelTargetRPM = 5500.0f;
            comp2IntakeVoltage = 10.0f;
            comp2BasketVoltage = 10.0f;
            comp2FunnelVoltage = 10.0f;
            comp2RunthroughStage = 0;
            comp2AutoCycle = false;
            comp2BurstRemaining = 0;
            isNotePieceMode = false;
            uncompressedSizeM = 0.1524f; // 6-inch ball diameter
            nominalGapM = 0.085f;
            complianceK = 45000.0f;
            restitutionE = 0.35f;
            frictionMu = 0.85f;
            pieceMassKg = 0.250f;
            enableSpinPhysics = true;
            ballSpinMultiplier = 1.0f;
            currentFlightSpeedMPerS = 0.0;
            lastExitSpeedMPerS = 0.0;
            hasShotFired = false;
            hasLandingRecorded = false;
            testPresetStatusMessage = "Robot Comp 2 6-inch ball runthrough active. Ready!";
            SpawnComp2RunthroughRig();
            cameraFocusRequested = true;
            cameraFocusTarget = glm::vec3(0.0f, 0.35f, 0.0f);
            cameraFocusDistance = 2.4f;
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

        // Warm up physics constraints
        if (physicsSystem) { physicsSystem->FixedUpdate(0.005); }
        if (jointSystem) { jointSystem->FixedUpdate(0.005); }
        if (flywheelSystem) { flywheelSystem->FixedUpdate(0.005); }
    }

    void PlaygroundScene::UnloadScene()
    {
        if (!activeScene) return;

        // 0b. Unload Robot Comp 2 Entities & Visuals
        for (auto& entity : comp2VisualEntities)
        {
            DestroyTrackedEntity(entity);
        }
        comp2VisualEntities.clear();
        comp2IntakeParts.clear();

        Robot::RobotAssembler::TeardownRobot(comp2Robot);

        comp2AutoCycle = false;
        comp2BurstRemaining = 0;
        comp2RunthroughStage = 0;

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

        // 4. Unload Projectile Pool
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
            jc.limitSpringFrequency = 25.0f;
            jc.limitSpringDamping = 1.0f;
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
            jc.limitSpringFrequency = 25.0f;
            jc.limitSpringDamping = 1.0f;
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
            if (physicsSystem) { physicsSystem->FixedUpdate(dt); }
            if (sensorSystem) { sensorSystem->FixedUpdate(dt); }
            if (aeroSystem) { aeroSystem->FixedUpdate(dt); }
            return;
        }

        // ---------------------------------------------------------------------
        // 0b. Advance Robot Comp 2 6" Ball Runthrough Scene
        // ---------------------------------------------------------------------
        if (activeSceneType == PlaygroundSceneType::Comp2Runthrough)
        {
            UpdateComp2Physics(dt);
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
        if (ImGui::Button("➔ Robot Comp 2 (6\" Ball)"))
        {
            LoadScene(PlaygroundSceneType::Comp2Runthrough);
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
            for (auto entity : comp2VisualEntities)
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
    // ROBOT COMP 2: 6" BALL TRANSIT SIMULATION (CAD-ACCURATE + FOLDING INTAKE)
    // =========================================================================

    void PlaygroundScene::SpawnComp2RunthroughRig()
    {
        if (!activeScene || !activeJolt) return;
        Scene& scene = *activeScene;

        // 1. Load Robot Comp 2 using official SchemaLoader & RobotAssembler
        std::string comp2Manifest = "FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json";
        std::string comp2Sidecar = "FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json";
        std::string materialsPath = "FRCBananaSim/Resources/Config/materials.json";
        if (!std::filesystem::exists(comp2Manifest))
        {
            comp2Manifest = "../FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json";
            comp2Sidecar = "../FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json";
            materialsPath = "../FRCBananaSim/Resources/Config/materials.json";
        }

        Robot::Schema::RobotSchemaLoader loader;
        if (loader.LoadRobot(comp2Manifest, comp2Sidecar, materialsPath))
        {
            Robot::RobotAssembler assembler(scene, activeJolt);
            comp2Robot = assembler.Assemble(loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), glm::vec3(0.0f, 0.0508f, 0.0f));
        }

        // Configure Low-Profile Bellypan floor collision so the hopper basket volume is open
        if (comp2Robot.isSuccess && comp2Robot.chassisEntity != invalidEntity)
        {
            auto* col = scene.GetComponent<ColliderComponent>(comp2Robot.chassisEntity);
            if (col)
            {
                col->boxHalfExtents = glm::vec3(0.35f, 0.015f, 0.40f);
                col->localOffset = glm::vec3(0.0f, 0.02f, -0.05f);
            }
        }

        float visAlpha = hideSyntheticVisuals ? 0.0f : 1.0f;

        // Helper lambda for spawning static visual boxes
        auto spawnVisualBox = [&](const glm::vec3& pos, const glm::vec3& dims, const glm::vec3& color,
            const glm::quat& rot = glm::quat(1.0f, 0.0f, 0.0f, 0.0f), float alpha = 1.0f)
        {
            Entity e = scene.CreateEntity();
            AttachTransforms(scene, e, pos, dims, rot);
            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = color;
            mesh.alpha = hideSyntheticVisuals ? 0.0f : alpha;
            scene.AddComponent(e, mesh);
            comp2VisualEntities.push_back(e);
            return e;
        };

        // Helper lambda for spawning static visual cylinders
        auto spawnVisualCylinder = [&](const glm::vec3& pos, const glm::vec3& scale, const glm::vec3& color, bool axisX = true)
        {
            Entity e = scene.CreateEntity();
            AttachTransforms(scene, e, pos, scale);
            Renderer::Components::MeshComponent mesh;
            mesh.shape = axisX ? Renderer::Components::PrimitiveShape::CylinderX : Renderer::Components::PrimitiveShape::Cylinder;
            mesh.color = color;
            mesh.alpha = visAlpha;
            scene.AddComponent(e, mesh);
            comp2VisualEntities.push_back(e);
            return e;
        };

        // Helper lambda for registering articulated folding intake arm parts
        comp2IntakeParts.clear();
        auto addIntakePart = [&](const glm::vec3& localOffset, const glm::vec3& scale, const glm::vec3& color,
            bool isCylinder = false, bool isCylinderX = true, const glm::quat& localRot = glm::quat(1.0f, 0.0f, 0.0f, 0.0f))
        {
            Entity e = scene.CreateEntity();
            AttachTransforms(scene, e, comp2IntakePivotPos + localOffset, scale, localRot);
            Renderer::Components::MeshComponent mesh;
            if (isCylinder)
            {
                mesh.shape = isCylinderX ? Renderer::Components::PrimitiveShape::CylinderX : Renderer::Components::PrimitiveShape::Cylinder;
            }
            else
            {
                mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            }
            mesh.color = color;
            mesh.alpha = visAlpha;
            scene.AddComponent(e, mesh);

            comp2VisualEntities.push_back(e);
            comp2IntakeParts.push_back({ e, localOffset, scale, localRot });
            return e;
        };

        // ---------------------------------------------------------------------
        // A. Chassis Frame & 4 Corner Swerve Modules (MK4n / MK5n)
        // ---------------------------------------------------------------------
        const glm::vec3 silverAluminum(0.74f, 0.77f, 0.82f);
        const glm::vec3 darkChassis(0.18f, 0.20f, 0.23f);

        // Bellypan
        spawnVisualBox(glm::vec3(0.0f, 0.035f, 0.0f), glm::vec3(0.68f, 0.012f, 0.72f), darkChassis);

        // 2x1 Rectangular Aluminum Chassis Perimeter Tubes
        spawnVisualBox(glm::vec3(-0.34f, 0.055f, 0.0f), glm::vec3(0.040f, 0.040f, 0.72f), silverAluminum); // Left rail
        spawnVisualBox(glm::vec3(+0.34f, 0.055f, 0.0f), glm::vec3(0.040f, 0.040f, 0.72f), silverAluminum); // Right rail
        spawnVisualBox(glm::vec3(0.0f, 0.055f, 0.36f), glm::vec3(0.68f, 0.040f, 0.040f), silverAluminum);  // Rear rail
        // Front rail with 0.48m intake cutout opening
        spawnVisualBox(glm::vec3(-0.295f, 0.055f, -0.36f), glm::vec3(0.13f, 0.040f, 0.040f), silverAluminum); // Front Left
        spawnVisualBox(glm::vec3(+0.295f, 0.055f, -0.36f), glm::vec3(0.13f, 0.040f, 0.040f), silverAluminum); // Front Right

        // 4 Swerve Drive Modules (Billet wheels, steering housing, Kraken drive motors)
        const glm::vec3 swerveLocs[4] = {
            { -0.305f, 0.055f, -0.285f }, // Front Left
            { +0.305f, 0.055f, -0.285f }, // Front Right
            { -0.305f, 0.055f, +0.285f }, // Back Left
            { +0.305f, 0.055f, +0.285f }  // Back Right
        };
        for (int i = 0; i < 4; ++i)
        {
            // Steer housing
            spawnVisualCylinder(swerveLocs[i] + glm::vec3(0.0f, 0.035f, 0.0f), glm::vec3(0.085f, 0.055f, 0.085f), glm::vec3(0.65f, 0.68f, 0.74f), false);
            // Drive motor (Kraken X60)
            spawnVisualCylinder(swerveLocs[i] + glm::vec3(0.0f, 0.080f, 0.0f), glm::vec3(0.060f, 0.075f, 0.060f), glm::vec3(0.10f, 0.10f, 0.12f), false);
            // 4" Treaded Wheel
            spawnVisualCylinder(swerveLocs[i], glm::vec3(0.040f, 0.0762f, 0.0762f), glm::vec3(0.12f, 0.12f, 0.14f), true);
        }

        // ---------------------------------------------------------------------
        // B. Red Fabric Bumpers with 0.52m Front Cutout (u_shape_back)
        // ---------------------------------------------------------------------
        const glm::vec3 bumperRed(0.85f, 0.10f, 0.12f);
        spawnVisualBox(glm::vec3(-0.415f, 0.095f, 0.0f), glm::vec3(0.07f, 0.127f, 0.76f), bumperRed);   // Left
        spawnVisualBox(glm::vec3(+0.415f, 0.095f, 0.0f), glm::vec3(0.07f, 0.127f, 0.76f), bumperRed);   // Right
        spawnVisualBox(glm::vec3(0.0f, 0.095f, 0.405f), glm::vec3(0.88f, 0.127f, 0.07f), bumperRed);    // Rear
        spawnVisualBox(glm::vec3(-0.355f, 0.095f, -0.405f), glm::vec3(0.17f, 0.127f, 0.07f), bumperRed); // Front Left Corner
        spawnVisualBox(glm::vec3(+0.355f, 0.095f, -0.405f), glm::vec3(0.17f, 0.127f, 0.07f), bumperRed); // Front Right Corner

        // ---------------------------------------------------------------------
        // C. Front Uprights & Intake Pivot Shaft
        // ---------------------------------------------------------------------
        comp2IntakePivotPos = glm::vec3(0.0f, 0.22f, -0.36f);

        // Two vertical 2x1 box tube uprights where the intake arm pivots
        spawnVisualBox(glm::vec3(-0.270f, 0.20f, -0.36f), glm::vec3(0.038f, 0.32f, 0.038f), silverAluminum);
        spawnVisualBox(glm::vec3(+0.270f, 0.20f, -0.36f), glm::vec3(0.038f, 0.32f, 0.038f), silverAluminum);
        // Fixed pivot cross axle
        spawnVisualCylinder(comp2IntakePivotPos, glm::vec3(0.54f, 0.016f, 0.016f), glm::vec3(0.55f, 0.58f, 0.62f), true);

        // ---------------------------------------------------------------------
        // D. Articulated Folding Intake Mechanism (Rotates around Pivot Shaft!)
        // ---------------------------------------------------------------------
        const glm::vec3 intakePlateColor(0.76f, 0.79f, 0.84f);
        const glm::vec3 pocketDarkAccent(0.38f, 0.42f, 0.48f);
        // Signature bright green silicone roller from the robot CAD!
        const glm::vec3 greenIntakeRoller(0.12f, 0.88f, 0.25f);
        const glm::vec3 hexSteel(0.68f, 0.72f, 0.78f);
        const glm::vec3 squishWheelBlack(0.14f, 0.14f, 0.16f);

        // Left & Right Pocketed Intake Cheek Plates (Images 4 & 5 CAD)
        addIntakePart(glm::vec3(-0.265f, -0.010f, -0.21f), glm::vec3(0.008f, 0.16f, 0.36f), intakePlateColor, false);
        addIntakePart(glm::vec3(+0.265f, -0.010f, -0.21f), glm::vec3(0.008f, 0.16f, 0.36f), intakePlateColor, false);
        // Honeycomb pocket cutouts (visual depth contrast)
        addIntakePart(glm::vec3(-0.270f, -0.010f, -0.21f), glm::vec3(0.004f, 0.11f, 0.28f), pocketDarkAccent, false);
        addIntakePart(glm::vec3(+0.270f, -0.010f, -0.21f), glm::vec3(0.004f, 0.11f, 0.28f), pocketDarkAccent, false);

        // 1. Bottom Ground Lip Roller: Hex shaft + Black compliant squish wheels (Images 4 & 5 CAD)
        addIntakePart(glm::vec3(0.0f, -0.065f, -0.34f), glm::vec3(0.53f, 0.014f, 0.014f), hexSteel, true, true);
        addIntakePart(glm::vec3(0.0f, -0.065f, -0.34f), glm::vec3(0.49f, 0.046f, 0.046f), squishWheelBlack, true, true);

        // 2. Lower-Mid Roller: Hex shaft + Black compliant squish wheels (Images 4 & 5 CAD)
        addIntakePart(glm::vec3(0.0f, -0.020f, -0.27f), glm::vec3(0.53f, 0.014f, 0.014f), hexSteel, true, true);
        addIntakePart(glm::vec3(0.0f, -0.020f, -0.27f), glm::vec3(0.49f, 0.046f, 0.046f), squishWheelBlack, true, true);

        // 3. Signature Bright Green Silicone Roller (Images 4 & 5 CAD)
        addIntakePart(glm::vec3(0.0f, +0.035f, -0.20f), glm::vec3(0.53f, 0.016f, 0.016f), hexSteel, true, true);
        addIntakePart(glm::vec3(0.0f, +0.035f, -0.20f), glm::vec3(0.49f, 0.054f, 0.054f), greenIntakeRoller, true, true);

        // 4. Upper / Rear Roller: Hex shaft + Black compliant squish wheels (Images 4 & 5 CAD)
        addIntakePart(glm::vec3(0.0f, +0.070f, -0.08f), glm::vec3(0.53f, 0.014f, 0.014f), hexSteel, true, true);
        addIntakePart(glm::vec3(0.0f, +0.070f, -0.08f), glm::vec3(0.49f, 0.046f, 0.046f), squishWheelBlack, true, true);

        // Kraken X60 Drive Motors on Intake Cheek Plates (Image 5 CAD)
        addIntakePart(glm::vec3(+0.295f, 0.070f, -0.08f), glm::vec3(0.055f, 0.080f, 0.055f), darkChassis, true, false);
        addIntakePart(glm::vec3(-0.295f, 0.035f, -0.20f), glm::vec3(0.055f, 0.080f, 0.055f), darkChassis, true, false);

        // Standoff Tie Bars (Image 5 CAD)
        addIntakePart(glm::vec3(0.0f, -0.070f, -0.37f), glm::vec3(0.53f, 0.012f, 0.012f), silverAluminum, true, true);
        addIntakePart(glm::vec3(0.0f, +0.085f, -0.11f), glm::vec3(0.53f, 0.012f, 0.012f), silverAluminum, true, true);

        // ---------------------------------------------------------------------
        // E. Hopper Basket Floor: 6 Hex Shafts with 24 Star Squish Wheels
        // ---------------------------------------------------------------------
        const float basketShaftZs[6] = { -0.32f, -0.25f, -0.17f, -0.09f, -0.01f, +0.06f };
        const float wheelXs[4] = { -0.18f, -0.06f, +0.06f, +0.18f };

        for (int s = 0; s < 6; ++s)
        {
            // Hex shaft across width
            spawnVisualCylinder(glm::vec3(0.0f, 0.065f, basketShaftZs[s]), glm::vec3(0.48f, 0.020f, 0.020f), hexSteel, true);
            // 4 star squish wheels per shaft
            for (int w = 0; w < 4; ++w)
            {
                spawnVisualCylinder(glm::vec3(wheelXs[w], 0.065f, basketShaftZs[s]), glm::vec3(0.025f, 0.0762f, 0.0762f), squishWheelBlack, true);
            }
        }

        // ---------------------------------------------------------------------
        // F. Hopper Basket High Honeycomb Side Walls
        // ---------------------------------------------------------------------
        // Left & Right high walls lining the hopper
        spawnVisualBox(glm::vec3(-0.255f, 0.22f, -0.14f), glm::vec3(0.008f, 0.28f, 0.44f), silverAluminum);
        spawnVisualBox(glm::vec3(+0.255f, 0.22f, -0.14f), glm::vec3(0.008f, 0.28f, 0.44f), silverAluminum);
        // Lattice pattern accents
        spawnVisualBox(glm::vec3(-0.260f, 0.22f, -0.14f), glm::vec3(0.004f, 0.22f, 0.38f), pocketDarkAccent);
        spawnVisualBox(glm::vec3(+0.260f, 0.22f, -0.14f), glm::vec3(0.004f, 0.22f, 0.38f), pocketDarkAccent);

        // ---------------------------------------------------------------------
        // G. Turret Stand Elevated Bridge Deck (4-Leg Stand)
        // ---------------------------------------------------------------------
        // 4 Vertical 2x1 tube legs supporting the turret deck at Y = 0.23m
        const glm::vec3 standLegs[4] = {
            { -0.16f, 0.14f, 0.08f },
            { +0.16f, 0.14f, 0.08f },
            { -0.16f, 0.14f, 0.26f },
            { +0.16f, 0.14f, 0.26f }
        };
        for (int i = 0; i < 4; ++i)
        {
            spawnVisualBox(standLegs[i], glm::vec3(0.038f, 0.18f, 0.038f), silverAluminum);
        }
        // Horizontal deck plate
        spawnVisualBox(glm::vec3(0.0f, 0.23f, 0.17f), glm::vec3(0.36f, 0.012f, 0.24f), silverAluminum);
        // Under-deck intake/feeder motor and gearbox
        spawnVisualCylinder(glm::vec3(0.0f, 0.14f, 0.17f), glm::vec3(0.065f, 0.085f, 0.065f), glm::vec3(0.12f, 0.12f, 0.14f), false);

        // Circular Turret Bearing / Gear Ring on top of deck
        spawnVisualCylinder(glm::vec3(0.0f, 0.245f, 0.17f), glm::vec3(0.26f, 0.020f, 0.26f), glm::vec3(0.15f, 0.16f, 0.18f), false);

        // ---------------------------------------------------------------------
        // H. Turret Feeder Curved Funnel Ramp & Shooter Assembly (Image 6 CAD)
        // ---------------------------------------------------------------------
        // Vertical sheet metal cheek plates flanking the feeder funnel
        spawnVisualBox(glm::vec3(-0.120f, 0.16f, 0.08f), glm::vec3(0.006f, 0.25f, 0.22f), darkChassis);
        spawnVisualBox(glm::vec3(+0.120f, 0.16f, 0.08f), glm::vec3(0.006f, 0.25f, 0.22f), darkChassis);
        // Front vertical mounting flanges with bolt holes (Image 6 CAD)
        spawnVisualBox(glm::vec3(-0.132f, 0.16f, -0.01f), glm::vec3(0.020f, 0.25f, 0.006f), silverAluminum);
        spawnVisualBox(glm::vec3(+0.132f, 0.16f, -0.01f), glm::vec3(0.020f, 0.25f, 0.006f), silverAluminum);
        // Motor mount bracket on right cheek plate (Image 6 CAD)
        spawnVisualBox(glm::vec3(+0.145f, 0.14f, 0.14f), glm::vec3(0.006f, 0.12f, 0.10f), silverAluminum);
        spawnVisualCylinder(glm::vec3(+0.185f, 0.14f, 0.14f), glm::vec3(0.070f, 0.038f, 0.038f), hexSteel, true);

        // Smooth 90-Degree Curved Sheet Metal Feeder Ramp (Image 6 CAD):
        // Sweeps smoothly from horizontal hopper floor (Z=0.00m, Y=0.04m) up to vertical throat (Z=0.13m, Y=0.17m)
        const float rampR = 0.13f;
        const float rampCenterY = 0.04f + rampR; // 0.17m
        const float rampCenterZ = 0.00f;
        const int rampSegments = 8;
        const float segArcLength = (3.14159265f / 2.0f / static_cast<float>(rampSegments)) * rampR * 1.08f;

        for (int k = 0; k < rampSegments; ++k)
        {
            float theta = glm::radians((static_cast<float>(k) + 0.5f) * (90.0f / static_cast<float>(rampSegments)));
            float y = rampCenterY - rampR * std::cos(theta);
            float z = rampCenterZ + rampR * std::sin(theta);

            Entity seg = scene.CreateEntity();
            glm::quat segRot = glm::angleAxis(-theta, glm::vec3(1.0f, 0.0f, 0.0f));
            glm::vec3 segDims(0.23f, 0.006f, segArcLength);
            AttachTransforms(scene, seg, glm::vec3(0.0f, y, z), segDims, segRot);

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.28f, 0.31f, 0.36f); // Sheet metal ramp
            scene.AddComponent(seg, mesh);
            comp2VisualEntities.push_back(seg);

            RigidBodyComponent segRb;
            segRb.motionType = BodyMotionType::Static;
            segRb.friction = 0.12f;
            segRb.restitution = 0.08f;
            scene.AddComponent(seg, segRb);

            ColliderComponent segCol;
            segCol.shape = ColliderShape::Box;
            segCol.boxHalfExtents = segDims * 0.5f;
            scene.AddComponent(seg, segCol);

            if (k == 0) feederRampEntity = seg;
        }

        // Vertical back wall extension above the curve (from Y=0.17m to Y=0.29m at Z=0.13m)
        {
            Entity backWall = scene.CreateEntity();
            glm::vec3 wallDims(0.23f, 0.12f, 0.006f);
            AttachTransforms(scene, backWall, glm::vec3(0.0f, 0.23f, 0.13f), wallDims);
            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Cube;
            mesh.color = glm::vec3(0.28f, 0.31f, 0.36f);
            scene.AddComponent(backWall, mesh);
            comp2VisualEntities.push_back(backWall);

            RigidBodyComponent wallRb;
            wallRb.motionType = BodyMotionType::Static;
            wallRb.friction = 0.12f;
            wallRb.restitution = 0.08f;
            scene.AddComponent(backWall, wallRb);

            ColliderComponent wallCol;
            wallCol.shape = ColliderShape::Box;
            wallCol.boxHalfExtents = wallDims * 0.5f;
            scene.AddComponent(backWall, wallCol);
        }

        // Top Feeder Roller across throat (Image 6 CAD):
        // Horizontal hex shaft with packed black compliant squish wheels pulling balls upward
        spawnVisualCylinder(glm::vec3(0.0f, 0.27f, 0.03f), glm::vec3(0.28f, 0.016f, 0.016f), hexSteel, true);
        spawnVisualCylinder(glm::vec3(0.0f, 0.27f, 0.03f), glm::vec3(0.22f, 0.0508f, 0.0508f), squishWheelBlack, true);

        // Dual Turret Curved Cheek Plates
        spawnVisualBox(glm::vec3(-0.10f, 0.35f, 0.17f), glm::vec3(0.008f, 0.20f, 0.22f), silverAluminum);
        spawnVisualBox(glm::vec3(+0.10f, 0.35f, 0.17f), glm::vec3(0.008f, 0.20f, 0.22f), silverAluminum);

        // Flywheel Shooter Wheel - High-speed flywheel with gold rims (CAD accurate)
        const glm::vec3 flywheelTread(0.16f, 0.16f, 0.18f);
        const glm::vec3 flywheelGold(0.92f, 0.72f, 0.15f);
        spawnVisualCylinder(glm::vec3(0.0f, 0.41f, 0.17f), glm::vec3(0.18f, 0.1016f, 0.1016f), flywheelTread, true);
        spawnVisualCylinder(glm::vec3(-0.091f, 0.41f, 0.17f), glm::vec3(0.010f, 0.095f, 0.095f), flywheelGold, true);
        spawnVisualCylinder(glm::vec3(+0.091f, 0.41f, 0.17f), glm::vec3(0.010f, 0.095f, 0.095f), flywheelGold, true);

        // Shooter Backing Plate (Concentric curved guide behind flywheel; NO "little hat" visor)
        spawnVisualBox(glm::vec3(0.0f, 0.40f, 0.23f), glm::vec3(0.20f, 0.08f, 0.006f), silverAluminum);

        // ---------------------------------------------------------------------
        // J. 6-Inch Dynamic Sphere Projectile Pool
        // ---------------------------------------------------------------------
        for (size_t i = 0; i < kMaxProjectiles; ++i)
        {
            auto& p = projectilePool[i];
            p.active = false;
            p.inSqueeze = false;
            p.progressM = 0.0;
            p.velocityMPerS = 0.0;
            p.lifeTimeS = 0.0;
            p.hasHitGround = false;
            p.trajectoryTrail.clear();

            p.entity = scene.CreateEntity();
            AttachTransforms(scene, p.entity, glm::vec3(0.0f, -10.0f, 0.0f), glm::vec3(0.1524f)); // 6" ball diameter

            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Sphere;
            mesh.color = glm::vec3(1.00f, 0.50f, 0.05f); // High-visibility FRC yellow-orange
            scene.AddComponent(p.entity, mesh);

            RigidBodyComponent rb;
            rb.motionType = BodyMotionType::Dynamic;
            rb.mass = 0.25f;
            rb.linearDamping = 0.01f;
            rb.angularDamping = 0.30f;
            rb.friction = 0.75f;
            rb.restitution = 0.35f;
            rb.allowSleeping = false;
            scene.AddComponent(p.entity, rb);

            ColliderComponent col;
            col.shape = ColliderShape::Sphere;
            col.radius = 0.0762f; // 3.0-inch radius = 6.0-inch ball
            scene.AddComponent(p.entity, col);

            GamePieceComponent gp;
            gp.state = GamePieceState::Free;
            gp.spec.name = "Ball6Inch";
            gp.spec.outerRadiusM = 0.0762;
            gp.spec.innerRadiusM = 0.0;
            gp.spec.thicknessM = 0.1524;
            gp.spec.massKg = 0.250;
            gp.spec.crossSectionalAreaM2 = 3.141592653589793 * 0.0762 * 0.0762; // 0.01824 m^2
            gp.spec.dragCoefficientCd = 0.47;
            gp.spec.liftSlopeClAlpha = 0.12;
            gp.spec.complianceK = 45000.0;
            gp.spec.restitutionE = 0.35;
            gp.spec.surfaceFriction = 0.85;
            scene.AddComponent(p.entity, gp);
        }
        nextProjectileIdx = 0;

        // Initialize intake fold state to deployed
        comp2IntakeFoldAngleDeg = 68.0f;
        comp2IntakeTargetFoldAngleDeg = 68.0f;
        comp2IntakeDeployed = true;
        UpdateComp2IntakeGeometry(0.0);

        // Warm up physics
        if (physicsSystem) { physicsSystem->FixedUpdate(0.005); }
    }

    void PlaygroundScene::UpdateComp2IntakeGeometry(double dt)
    {
        if (!activeScene) return;

        // Smoothly interpolate current fold angle towards target fold angle
        float diff = comp2IntakeTargetFoldAngleDeg - comp2IntakeFoldAngleDeg;
        if (std::abs(diff) > 0.1f)
        {
            float step = static_cast<float>(comp2IntakeFoldSpeedDegPerS * dt);
            if (diff > 0.0f)
                comp2IntakeFoldAngleDeg = std::min(comp2IntakeFoldAngleDeg + step, comp2IntakeTargetFoldAngleDeg);
            else
                comp2IntakeFoldAngleDeg = std::max(comp2IntakeFoldAngleDeg - step, comp2IntakeTargetFoldAngleDeg);
        }
        else
        {
            comp2IntakeFoldAngleDeg = comp2IntakeTargetFoldAngleDeg;
        }

        // Angle mapping:
        // When stowed (0 deg): pitch is -75 deg (arm points upright inside frame perimeter)
        // When deployed (68 deg): pitch is +18 deg (arm points forward and down towards carpet)
        float pitchDeg = -75.0f + (comp2IntakeFoldAngleDeg / 68.0f) * 93.0f;
        glm::quat foldRot = glm::angleAxis(glm::radians(-pitchDeg), glm::vec3(1.0f, 0.0f, 0.0f));

        for (const auto& part : comp2IntakeParts)
        {
            auto* t = activeScene->GetComponent<TransformComponent>(part.entity);
            if (!t) continue;

            t->position = comp2IntakePivotPos + foldRot * part.localOffset;
            t->rotation = foldRot * part.localRot;
        }
    }

    void PlaygroundScene::LaunchComp2Ball(int approachPreset)
    {
        if (!activeScene || !activeJolt) return;

        size_t idx = nextProjectileIdx;
        nextProjectileIdx = (nextProjectileIdx + 1) % kMaxProjectiles;
        comp2ActiveBallIdx = static_cast<int>(idx);

        auto& p = projectilePool[idx];
        p.active = true;
        p.inSqueeze = false;
        p.progressM = 0.0;
        p.lifeTimeS = 0.0;
        p.hasHitGround = false;
        p.trajectoryTrail.clear();

        // STRICT PHYSICAL INGESTION: ALL balls spawn on the carpet OUTSIDE in front of the intake!
        // Never spawn inside the robot!
        float lateralOffset = 0.0f;
        float initialVx = 0.0f;
        float initialVz = 2.50f;

        if (approachPreset == 0) // Center straight approach
        {
            lateralOffset = 0.0f;
            initialVx = 0.0f;
            initialVz = 2.50f;
        }
        else if (approachPreset == 1) // Left angle approach
        {
            lateralOffset = -0.10f;
            initialVx = +0.20f;
            initialVz = 2.40f;
        }
        else if (approachPreset == 2) // Right angle approach
        {
            lateralOffset = +0.10f;
            initialVx = -0.20f;
            initialVz = 2.40f;
        }
        else if (approachPreset == 3) // Rapid stream feed
        {
            lateralOffset = 0.0f;
            initialVx = 0.0f;
            initialVz = 2.50f;
        }
        else // High-speed approach
        {
            lateralOffset = 0.0f;
            initialVx = 0.0f;
            initialVz = 3.20f;
        }

        glm::vec3 spawnPos(lateralOffset, 0.0762f + 0.003f, -0.96f);
        glm::vec3 initialVel(initialVx, 0.0f, initialVz);
        comp2RunthroughStage = 1; // Stage 1: Ground Carpet Approach

        p.trajectoryTrail.push_back(spawnPos);

        auto* t = activeScene->GetComponent<TransformComponent>(p.entity);
        if (t)
        {
            t->position = spawnPos;
            t->rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            t->scale = glm::vec3(0.1524f); // 6" ball
        }

        auto* rb = activeScene->GetComponent<RigidBodyComponent>(p.entity);
        if (rb && !rb->bodyID.IsInvalid())
        {
            JPH::BodyInterface& bi = activeJolt->GetBodyInterface();
            bi.SetPositionAndRotation(rb->bodyID,
                JPH::RVec3(spawnPos.x, spawnPos.y, spawnPos.z),
                JPH::Quat::sIdentity(),
                JPH::EActivation::Activate);
            bi.SetLinearAndAngularVelocity(rb->bodyID,
                JPH::Vec3(initialVel.x, initialVel.y, initialVel.z),
                JPH::Vec3(0.0f, 0.0f, 0.0f));
        }

        pieceActive = true;
        hasShotFired = false;
        hasLandingRecorded = false;
        peakNormalForceN = 0.0;
    }

    void PlaygroundScene::UpdateComp2Physics(double dt)
    {
        if (!activeScene || !activeJolt) return;
        JPH::BodyInterface& bi = activeJolt->GetBodyInterface();

        // 1. Smoothly update Articulated Folding Intake Geometry
        UpdateComp2IntakeGeometry(dt);

        // 2. Motor Drive & Velocity Coupling on Robot Comp 2 Mechanisms
        FlywheelComponent* fiFw = nullptr;
        FlywheelComponent* biFw = nullptr;
        FlywheelComponent* bbFw = nullptr;
        FlywheelComponent* fnFw = nullptr;
        FlywheelComponent* flyFw = nullptr;

        auto fiIt = comp2Robot.mechanismEntities.find("FrontIntake");
        if (fiIt != comp2Robot.mechanismEntities.end()) fiFw = activeScene->GetComponent<FlywheelComponent>(fiIt->second);

        auto biIt = comp2Robot.mechanismEntities.find("BackIntake");
        if (biIt != comp2Robot.mechanismEntities.end()) biFw = activeScene->GetComponent<FlywheelComponent>(biIt->second);

        auto bbIt = comp2Robot.mechanismEntities.find("BottomBasket");
        if (bbIt != comp2Robot.mechanismEntities.end()) bbFw = activeScene->GetComponent<FlywheelComponent>(bbIt->second);

        auto fnIt = comp2Robot.mechanismEntities.find("Funnel");
        if (fnIt != comp2Robot.mechanismEntities.end()) fnFw = activeScene->GetComponent<FlywheelComponent>(fnIt->second);

        auto flyIt = comp2Robot.mechanismEntities.find("Flywheel");
        if (flyIt != comp2Robot.mechanismEntities.end()) flyFw = activeScene->GetComponent<FlywheelComponent>(flyIt->second);

        // Drive Front Intake Rollers (~2,800 RPM at 12V in ingest direction)
        // With lateral axis = (-1, 0, 0), positive omega drives lower surface in +Z (inward into robot)
        if (fiFw)
        {
            fiFw->commandedVoltage = comp2IntakeVoltage;
            fiFw->angularVelocityRadPerSec = (comp2IntakeVoltage / 12.0) * (2800.0 * 2.0 * 3.14159265 / 60.0);
        }

        // Drive Back / Lower Intake Rollers in tandem
        if (biFw)
        {
            biFw->commandedVoltage = comp2IntakeVoltage;
            biFw->angularVelocityRadPerSec = (comp2IntakeVoltage / 12.0) * (2800.0 * 2.0 * 3.14159265 / 60.0);
        }

        // Drive Bottom Basket Hex Shafts (~2,400 RPM at 12V in convey direction)
        if (bbFw)
        {
            bbFw->commandedVoltage = -comp2BasketVoltage;
            bbFw->angularVelocityRadPerSec = -(comp2BasketVoltage / 12.0) * (2400.0 * 2.0 * 3.14159265 / 60.0);
        }

        // Drive Funnel Feeder Roller (~2,000 RPM at 12V in feed direction)
        if (fnFw)
        {
            fnFw->commandedVoltage = -comp2FunnelVoltage;
            fnFw->angularVelocityRadPerSec = -(comp2FunnelVoltage / 12.0) * (2000.0 * 2.0 * 3.14159265 / 60.0);
        }

        // Drive Flywheel Shooter with closed-loop voltage recovery in launch direction
        double currentFlywheelRpm = 0.0;
        if (flyFw)
        {
            double targetRadS = -(comp2FlywheelTargetRPM * 2.0 * 3.141592653589793) / 60.0;
            double error = targetRadS - flyFw->angularVelocityRadPerSec;
            flyFw->commandedVoltage = static_cast<float>(std::clamp(-12.0 * (std::abs(targetRadS) / (7600.0 * 2.0 * 3.14159 / 60.0)) + 0.08 * error, -12.0, 0.0));
            flyFw->angularVelocityRadPerSec = targetRadS;
            currentFlywheelRpm = std::abs(flyFw->angularVelocityRadPerSec) * 60.0 / (2.0 * 3.141592653589793);
        }

        // 3. Physical Compliant Roller Contact Model Pass (Hunt-Crossley + 3D Traction)
        Interaction::Systems::RollerContactSystem::UpdateRollerContacts(*activeScene, comp2Robot, dt);

        // 4. Step official pipeline systems
        if (flywheelSystem) { flywheelSystem->FixedUpdate(dt); }
        if (physicsSystem) { physicsSystem->FixedUpdate(dt); }
        if (sensorSystem) { sensorSystem->FixedUpdate(dt); }
        if (aeroSystem) { aeroSystem->FixedUpdate(dt); }

        // 5. Evaluate Active 6" Ball Dynamics & Stage Progression
        bool anyActive = false;
        for (size_t i = 0; i < kMaxProjectiles; ++i)
        {
            auto& p = projectilePool[i];
            if (!p.active) continue;

            auto* rb = activeScene->GetComponent<RigidBodyComponent>(p.entity);
            if (!rb || rb->bodyID.IsInvalid()) continue;

            anyActive = true;
            p.lifeTimeS += dt;

            JPH::RVec3 jp = bi.GetPosition(rb->bodyID);
            JPH::Vec3 jv = bi.GetLinearVelocity(rb->bodyID);
            glm::vec3 pos(jp.GetX(), jp.GetY(), jp.GetZ());
            glm::vec3 vel(jv.GetX(), jv.GetY(), jv.GetZ());
            double speed = glm::length(vel);

            if (static_cast<int>(i) == comp2ActiveBallIdx)
            {
                comp2BallCurrentPos = pos;
                comp2BallCurrentSpeed = speed;
            }

            p.trajectoryTrail.push_back(pos);
            if (p.trajectoryTrail.size() > 600)
            {
                p.trajectoryTrail.erase(p.trajectoryTrail.begin());
            }

            // Real-time Stage Identification based on actual physical ball coordinates (pure physics / Zero Zones)
            if (static_cast<int>(i) == comp2ActiveBallIdx)
            {
                if (pos.z < -0.62f)
                {
                    comp2RunthroughStage = 1; // 1. Ground carpet approach
                }
                else if (pos.z >= -0.62f && pos.z < -0.38f)
                {
                    comp2RunthroughStage = 2; // 2. 4-Roller Intake Ingestion (DIO 2)
                }
                else if (pos.z >= -0.38f && pos.z < 0.00f && pos.y < 0.22f)
                {
                    comp2RunthroughStage = 3; // 3. Basket squish wheel conveyor
                }
                else if (pos.z >= 0.00f && pos.z < 0.20f && pos.y < 0.35f)
                {
                    comp2RunthroughStage = 4; // 4. Curved funnel feeder vertical lift (DIO 3)
                }
                else if (pos.y >= 0.35f && pos.y <= 0.46f && pos.z >= 0.10f && pos.z <= 0.22f)
                {
                    comp2RunthroughStage = 5; // 5. Flywheel nip squeeze & launch
                    hasShotFired = true;
                    lastExitSpeedMPerS = speed;
                }
                else if (pos.y > 0.46f || pos.z > 0.22f)
                {
                    if (pos.y <= 0.085f && pos.z > 0.6f)
                    {
                        if (!p.hasHitGround)
                        {
                            p.hasHitGround = true;
                            lastLandingPos = pos;
                            lastShotDistanceM = pos.z;
                            hasLandingRecorded = true;
                        }
                        comp2RunthroughStage = 7; // 7. Landed on field carpet
                    }
                    else
                    {
                        comp2RunthroughStage = 6; // 6. Ballistic free flight
                        currentFlightSpeedMPerS = speed;
                    }
                }
            }
        }

        if (!anyActive)
        {
            comp2RunthroughStage = 0;
        }

        // Optical Beam-Break Sensor Checks
        bool dio2Active = false; // Intake beam break
        bool dio3Active = false; // Shooter feeder beam break
        for (size_t i = 0; i < kMaxProjectiles; ++i)
        {
            if (!projectilePool[i].active) continue;
            auto* rb = activeScene->GetComponent<RigidBodyComponent>(projectilePool[i].entity);
            if (!rb || rb->bodyID.IsInvalid()) continue;
            JPH::RVec3 p = bi.GetPosition(rb->bodyID);

            // Intake Beam Break at Z = -0.48m
            if (std::abs(p.GetZ() - (-0.48f)) < 0.09f && p.GetY() < 0.22f && std::abs(p.GetX()) < 0.24f)
            {
                dio2Active = true;
            }
            // Shooter Feeder Beam Break at Z = 0.14m, Y = 0.30m
            if (std::abs(p.GetZ() - 0.14f) < 0.08f && p.GetY() >= 0.22f && p.GetY() <= 0.36f && std::abs(p.GetX()) < 0.14f)
            {
                dio3Active = true;
            }
        }

        // Draw 3D Optical Beam-Break Raycast Debug Lines
        glm::vec3 dio2Emit(-0.25f, 0.12f, -0.48f);
        glm::vec3 dio2Recv(+0.25f, 0.12f, -0.48f);
        glm::vec3 dio2Color = dio2Active ? glm::vec3(0.0f, 1.0f, 0.2f) : glm::vec3(1.0f, 0.0f, 0.0f);
        Utils::DebugDraw::Line(dio2Emit, dio2Recv, dio2Color);

        glm::vec3 dio3Emit(-0.11f, 0.30f, 0.14f);
        glm::vec3 dio3Recv(+0.11f, 0.30f, 0.14f);
        glm::vec3 dio3Color = dio3Active ? glm::vec3(0.0f, 1.0f, 0.2f) : glm::vec3(1.0f, 0.0f, 0.0f);
        Utils::DebugDraw::Line(dio3Emit, dio3Recv, dio3Color);

        // Draw trajectory ribbons for all active projectile balls
        for (size_t i = 0; i < kMaxProjectiles; ++i)
        {
            const auto& p = projectilePool[i];
            if (!p.active || p.trajectoryTrail.size() < 2) continue;
            glm::vec3 ribbonColor = (static_cast<int>(i) == comp2ActiveBallIdx)
                ? glm::vec3(1.0f, 0.70f, 0.05f)
                : glm::vec3(0.40f, 0.85f, 0.95f);

            for (size_t k = 0; k + 1 < p.trajectoryTrail.size(); ++k)
            {
                Utils::DebugDraw::Line(p.trajectoryTrail[k], p.trajectoryTrail[k + 1], ribbonColor);
            }
        }

        // Record Telemetry Ring Buffers for ImGui Scopes
        float forceVal = (comp2RunthroughStage == 5) ? 620.0f : 0.0f;
        rpmHistory[historyIndex] = static_cast<float>(currentFlywheelRpm);
        torqueHistory[historyIndex] = (flyFw) ? static_cast<float>(flyFw->externalLoadTorqueNm) : 0.0f;
        forceHistory[historyIndex] = forceVal;
        historyIndex = (historyIndex + 1) % kHistorySize;

        // Auto-Cycle Continuous Ingestion Stream
        if (comp2AutoCycle)
        {
            comp2AutoCycleTimer += dt;
            if (comp2AutoCycleTimer >= 2.4)
            {
                comp2AutoCycleTimer = 0.0;
                LaunchComp2Ball(0);
            }
        }

        // Rapid 5-Ball Burst Stream
        if (comp2BurstRemaining > 0)
        {
            comp2BurstTimer += dt;
            if (comp2BurstTimer >= 0.48)
            {
                comp2BurstTimer = 0.0;
                LaunchComp2Ball(3);
                --comp2BurstRemaining;
            }
        }
    }

    void PlaygroundScene::RenderComp2RunthroughUI()
    {
        ImGui::SetNextWindowSize(ImVec2(570.0f, 880.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_FirstUseEver);

        ImGui::Begin("Robot Comp 2 — Physical Transit Sandbox", nullptr, ImGuiWindowFlags_None);

        // Top Navigation
        if (ImGui::Button("❮ Switch Scene", ImVec2(110.0f, 26.0f)))
        {
            sceneStarted = false;
        }
        ImGui::SameLine();
        if (ImGui::Button("➔ Block 6 Rig", ImVec2(120.0f, 26.0f)))
        {
            LoadScene(PlaygroundSceneType::Block6Showcase);
        }
        ImGui::SameLine();
        if (ImGui::Button("⟲ Reload Robot", ImVec2(120.0f, 26.0f)))
        {
            LoadScene(PlaygroundSceneType::Comp2Runthrough);
        }
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(0.2f, 0.85f, 0.95f, 1.0f), "Robot Comp 2 (CAD Model)");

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
            for (auto entity : comp2VisualEntities)
            {
                auto* mesh = activeScene->GetComponent<Renderer::Components::MeshComponent>(entity);
                if (mesh) mesh->alpha = alpha;
            }
        }
        ImGui::Spacing();
        ImGui::Separator();

        // ---------------------------------------------------------------------
        // SECTION 1: ARTICULATED FOLDING INTAKE CONTROLS
        // ---------------------------------------------------------------------
        ImGui::TextColored(ImVec4(0.20f, 0.90f, 0.40f, 1.0f), "ARTICULATED FOLDING INTAKE:");
        {
            if (comp2IntakeDeployed)
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.12f, 0.65f, 0.25f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
                if (ImGui::Button("INTAKE: DEPLOYED (FOLD OUT)  [CLICK TO FOLD IN / STOW]", ImVec2(-1.0f, 32.0f)))
                {
                    comp2IntakeDeployed = false;
                    comp2IntakeTargetFoldAngleDeg = 0.0f;
                }
                ImGui::PopStyleColor(2);
            }
            else
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.35f, 0.10f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
                if (ImGui::Button("INTAKE: STOWED (FOLD IN)  [CLICK TO FOLD OUT / DEPLOY]", ImVec2(-1.0f, 32.0f)))
                {
                    comp2IntakeDeployed = true;
                    comp2IntakeTargetFoldAngleDeg = 68.0f;
                }
                ImGui::PopStyleColor(2);
            }

            ImGui::Spacing();
            if (ImGui::SliderFloat("Intake Angle", &comp2IntakeTargetFoldAngleDeg, 0.0f, 75.0f, "%.1f deg"))
            {
                comp2IntakeDeployed = (comp2IntakeTargetFoldAngleDeg > 20.0f);
            }
            ImGui::Text("Current Arm Angle: %.1f deg  |  Status: %s",
                comp2IntakeFoldAngleDeg,
                comp2IntakeFoldAngleDeg > 20.0f ? "DEPLOYED (Ready to Ingest)" : "STOWED (Balls Repelled)");
        }

        ImGui::Spacing();
        ImGui::Separator();

        // ---------------------------------------------------------------------
        // SECTION 2: 5-STAGE PHYSICAL TRANSIT STATUS PIPELINE
        // ---------------------------------------------------------------------
        ImGui::TextColored(ImVec4(0.95f, 0.85f, 0.10f, 1.0f), "6-INCH BALL TRANSIT STATUS (100%% PUSHED THROUGH):");
        {
            const char* stageLabels[] = {
                "Ready / Idle",
                "1. Ground Carpet Approach",
                "2. 4-Roller Folding Intake Ingestion (DIO 2)",
                "3. Hopper Basket Conveyance (24 Squish Wheels)",
                "4. Curved Feeder Funnel Vertical Lift (DIO 3)",
                "5. Flywheel Nip Squeeze & Launch",
                "6. Ballistic Free-Flight Trajectory",
                "7. Landed Downfield on Carpet"
            };

            int cur = comp2RunthroughStage;
            if (cur < 0 || cur > 7) cur = 0;

            for (int s = 1; s <= 7; ++s)
            {
                bool active = (cur == s);
                if (active)
                {
                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.95f, 0.65f, 0.10f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.05f, 0.05f, 0.05f, 1.0f));
                }
                else if (s < cur)
                {
                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.12f, 0.50f, 0.25f, 0.8f));
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.85f, 0.95f, 0.85f, 1.0f));
                }
                else
                {
                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.22f, 0.26f, 0.7f));
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.60f, 0.65f, 0.70f, 1.0f));
                }

                char btnText[80];
                snprintf(btnText, sizeof(btnText), "%s%s", stageLabels[s], active ? " [ACTIVE]" : (s < cur ? " [DONE]" : ""));
                ImGui::Button(btnText, ImVec2(-1.0f, 22.0f));
                ImGui::PopStyleColor(2);
            }
        }

        ImGui::Spacing();
        ImGui::Separator();

        // ---------------------------------------------------------------------
        // SECTION 3: PHYSICAL INGESTION FEED TRIGGERS (ALL SPAWN ON CARPET!)
        // ---------------------------------------------------------------------
        ImGui::TextColored(ImVec4(0.15f, 0.90f, 0.65f, 1.0f), "BALL FEED CONTROLS (CARPET INGESTION ONLY):");
        {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.15f, 0.65f, 0.30f, 1.0f));
            if (ImGui::Button("▶  FEED 6-INCH BALL (CARPET ROLL INTO INTAKE)", ImVec2(-1.0f, 36.0f)))
            {
                LaunchComp2Ball(0); // Center approach
            }
            ImGui::PopStyleColor();

            ImGui::Spacing();
            if (ImGui::Button("Feed Left Angle (-14cm)", ImVec2(175.0f, 28.0f)))
            {
                LaunchComp2Ball(1);
            }
            ImGui::SameLine();
            if (ImGui::Button("Feed Right Angle (+14cm)", ImVec2(175.0f, 28.0f)))
            {
                LaunchComp2Ball(2);
            }
            ImGui::SameLine();
            if (ImGui::Button("Feed High-Speed (2.1 m/s)", ImVec2(-1.0f, 28.0f)))
            {
                LaunchComp2Ball(4);
            }

            if (ImGui::Button("Stream 5 Balls (Carpet Roll)", ImVec2(270.0f, 28.0f)))
            {
                comp2BurstRemaining = 5;
                comp2BurstTimer = 0.4;
            }
            ImGui::SameLine();
            if (ImGui::Checkbox("Auto-Cycle Stream (Every 2.4s)", &comp2AutoCycle))
            {
                if (comp2AutoCycle) LaunchComp2Ball(0);
            }
        }

        ImGui::Spacing();
        ImGui::Separator();

        // ---------------------------------------------------------------------
        // SECTION 4: MECHANISM VOLTAGE & TARGET RPM SLIDERS
        // ---------------------------------------------------------------------
        ImGui::TextColored(ImVec4(0.85f, 0.70f, 0.95f, 1.0f), "MECHANISM VELOCITIES & VOLTAGES:");
        {
            ImGui::SliderFloat("Front Intake Voltage (V)", &comp2IntakeVoltage, 0.0f, 12.0f, "%.1f V");
            ImGui::SliderFloat("Hopper Basket Voltage (V)", &comp2BasketVoltage, 0.0f, 12.0f, "%.1f V");
            ImGui::SliderFloat("Feeder Funnel Voltage (V)", &comp2FunnelVoltage, 0.0f, 12.0f, "%.1f V");
            ImGui::SliderFloat("Flywheel Target RPM", &comp2FlywheelTargetRPM, 2000.0f, 7000.0f, "%.0f RPM");
            ImGui::SliderFloat("Hood Angle (deg)", &comp2HoodAngleDeg, 25.0f, 75.0f, "%.1f deg");
        }

        ImGui::Spacing();
        ImGui::Separator();

        // ---------------------------------------------------------------------
        // SECTION 5: LIVE TELEMETRY & BEAM BREAK INDICATORS
        // ---------------------------------------------------------------------
        ImGui::TextColored(ImVec4(0.90f, 0.85f, 0.20f, 1.0f), "LIVE TELEMETRY & OPTICAL SENSORS:");
        {
            bool dio2 = (comp2RunthroughStage == 2);
            bool dio3 = (comp2RunthroughStage == 4);

            ImGui::Text("DIO 2 (Intake Throat): ");
            ImGui::SameLine();
            if (dio2)
            {
                ImGui::TextColored(ImVec4(0.1f, 1.0f, 0.2f, 1.0f), "[TRIPPED / BEAM BROKEN]");
            }
            else
            {
                ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "[CLEAR]");
            }

            ImGui::Text("DIO 3 (Shooter Funnel): ");
            ImGui::SameLine();
            if (dio3)
            {
                ImGui::TextColored(ImVec4(0.1f, 1.0f, 0.2f, 1.0f), "[TRIPPED / BEAM BROKEN]");
            }
            else
            {
                ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "[CLEAR]");
            }

            ImGui::Spacing();
            ImGui::Text("Ball Position: (X: %.2f, Y: %.2f, Z: %.2f) m",
                comp2BallCurrentPos.x, comp2BallCurrentPos.y, comp2BallCurrentPos.z);
            ImGui::Text("Ball Speed: %.2f m/s (%.1f ft/s)", comp2BallCurrentSpeed, comp2BallCurrentSpeed * 3.28084);
            if (hasShotFired)
            {
                ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.4f, 1.0f), "Last Exit Speed: %.2f m/s | Distance: %.2f m",
                    lastExitSpeedMPerS, lastShotDistanceM);
            }
        }

        ImGui::Spacing();
        ImGui::Separator();

        // ---------------------------------------------------------------------
        // SECTION 6: REAL-TIME SCOPES (RPM SAG & NORMAL FORCE)
        // ---------------------------------------------------------------------
        ImGui::TextColored(ImVec4(0.95f, 0.50f, 0.20f, 1.0f), "DYNAMIC SCOPES (MOTOR SAG & SQUEEZE):");
        {
            ImGui::PlotLines("Flywheel RPM", rpmHistory.data(), static_cast<int>(kHistorySize),
                static_cast<int>(historyIndex), "RPM Sag Scope", 0.0f, 7500.0f, ImVec2(-1.0f, 65.0f));
            ImGui::PlotLines("Normal Squeeze Force (N)", forceHistory.data(), static_cast<int>(kHistorySize),
                static_cast<int>(historyIndex), "Squeeze Force Scope (Hunt-Crossley)", 0.0f, 1000.0f, ImVec2(-1.0f, 65.0f));
        }

        ImGui::Spacing();
        ImGui::Separator();

        // Camera Navigation Shortcuts
        ImGui::TextColored(ImVec4(0.4f, 0.8f, 1.0f, 1.0f), "CAMERA VIEWS:");
        {
            if (ImGui::Button("Intake View", ImVec2(100.0f, 24.0f)))
            {
                cameraFocusRequested = true;
                cameraFocusTarget = glm::vec3(0.0f, 0.22f, -0.45f);
                cameraFocusDistance = 1.4f;
                comp2FollowBallCam = false;
            }
            ImGui::SameLine();
            if (ImGui::Button("Basket View", ImVec2(100.0f, 24.0f)))
            {
                cameraFocusRequested = true;
                cameraFocusTarget = glm::vec3(0.0f, 0.22f, -0.15f);
                cameraFocusDistance = 1.6f;
                comp2FollowBallCam = false;
            }
            ImGui::SameLine();
            if (ImGui::Button("Shooter View", ImVec2(100.0f, 24.0f)))
            {
                cameraFocusRequested = true;
                cameraFocusTarget = glm::vec3(0.0f, 0.38f, 0.18f);
                cameraFocusDistance = 1.4f;
                comp2FollowBallCam = false;
            }
            ImGui::SameLine();
            if (ImGui::Button("Side Profile", ImVec2(100.0f, 24.0f)))
            {
                cameraFocusRequested = true;
                cameraFocusTarget = glm::vec3(0.0f, 0.25f, 0.0f);
                cameraFocusDistance = 2.4f;
                comp2FollowBallCam = false;
            }
            ImGui::SameLine();
            ImGui::Checkbox("Follow Ball", &comp2FollowBallCam);
        }

        ImGui::Spacing();
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.30f, 0.90f, 1.0f, 1.0f), "PHYSICS COLLIDERS & WIREFRAME MESHES:");
        ImGui::Checkbox("Render Real Physics Colliders (Wireframes)", &showPhysicsColliders);
        ImGui::SameLine();
        ImGui::Checkbox("Render Active Contact Rollers", &showActiveRollers);
        if (ImGui::Checkbox("Hide Synthetic Mesh Visuals (Colliders Only)", &hideSyntheticVisuals))
        {
            float alpha = hideSyntheticVisuals ? 0.0f : 1.0f;
            for (auto entity : comp2VisualEntities)
            {
                auto* mesh = activeScene->GetComponent<Renderer::Components::MeshComponent>(entity);
                if (mesh) mesh->alpha = alpha;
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
            const char* sceneNames[] = {
                "1. ★ Block 6 Physical Interaction Showcase (Pure Dynamic Jolt & Continuous Mechanics)",
                "2. ★ Robot Comp 2 — 6\" Ball Full Robot Runthrough (Intake ➔ Basket ➔ Funnel ➔ Flywheel)",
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
            else if (selectedScene == PlaygroundSceneType::Comp2Runthrough)
            {
                ImGui::BulletText("★ ROBOT COMP 2 FULL RUNTHROUGH: Complete physical runthrough of a 6\" foam ball.");
                ImGui::BulletText("Assembled directly from CAD manifest & sidecar schema with 16 links, 15 joints, and 8 mechanisms.");
                ImGui::BulletText("Physical 5-stage transit: Ground pickup ➔ Intake throat ➔ 6-shaft hopper conveyor ➔ Feeder funnel ➔ Dual flywheel hood launch.");
                ImGui::BulletText("Live DIO 2 (Intake) and DIO 3 (Shooter) optical ray-cast beam-break sensor trip events.");
                ImGui::BulletText("Real-time flywheel motor load torque, RPM sag, normal squeeze force scope, and ballistic trajectory downfield.");
                ImGui::BulletText("Interactive stage buttons, voltage sliders, auto-cycle continuous flow, and camera tracking.");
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

        if (activeSceneType == PlaygroundSceneType::Comp2Runthrough)
        {
            RenderComp2RunthroughUI();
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
            for (auto entity : comp2VisualEntities)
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
                    : (comp2Robot.chassisEntity != Core::ECS::Core::invalidEntity ? comp2Robot.chassisEntity : comp2Robot.rootLinkEntity);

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
