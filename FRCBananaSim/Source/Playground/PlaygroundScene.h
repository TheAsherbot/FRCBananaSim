/**
 * @file PlaygroundScene.h
 * @brief Interactive visual sandbox scene for prototyping differential mechanisms and shooter squeeze dynamics.
 */

#pragma once

#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Core/Entity.h"
#include "Physics/JoltContext.h"
#include "Physics/Systems/PhysicsSystem.h"
#include "Physics/Systems/JointKinematicsSystem.h"
#include "Robot/Mechanisms/Systems/DifferentialMechanismSystem.h"
#include "Robot/Mechanisms/Systems/FlywheelSystem.h"
#include "Robot/Sensors/Systems/SensorSystem.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Bridge/HALSimWebSocketServer.h"
#include "Bridge/SharedMemoryBridge.h"
#include "Playground/RobotSession.h"
#include "Control/SimControlBoundary.h"
#include "Interaction/Model/RollerBallContactModel.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Interaction/Systems/FlightAerodynamicsSystem.h"
#include "Renderer/Camera.h"
#include "Telemetry/DrivetrainLogger.h"

#include <memory>
#include <vector>
#include <array>
#include <string>

namespace FRCBananaSim::Playground
{
    /**
     * @enum PlaygroundSceneType
     * @brief Dedicated sandbox scenes available in the launcher.
     */
    enum class PlaygroundSceneType : int
    {
        Block6Showcase = 0,    ///< Dedicated Block 6 Pure Physical Interaction Showcase (Zero Zones / Pure Jolt Dynamics)
        RobotRunthrough = 1,   ///< Selected robot (CLI/config/discovery) full runthrough
        BallShooterHood = 2,   ///< Dedicated Ball Shooter with Curved Polycarbonate Hood
        NoteShooterDual = 3,   ///< Dedicated 2024 Note Shooter with Dual Counter-Rotating Flywheels
        DifferentialWrist = 4  ///< Dedicated 2-DOF Differential Wrist Mechanism
    };

    /**
     * @enum PlaygroundControlMode
     * @brief Drive command generation modes for differential wrist testing.
     */
    enum class PlaygroundControlMode : uint8_t
    {
        ManualSliders = 0, ///< Direct motor voltage sliders (-12V to +12V).
        PitchTest = 1,     ///< Coordinated symmetric pitch drive (+V, +V).
        RollTest = 2,      ///< Coordinated anti-symmetric roll drive (+V, -V).
        SineSweep = 3,     ///< Continuous sinusoidal oscillation test.
        BrakeHold = 4      ///< Zero volts with dynamic back-EMF brake active.
    };

    /**
     * @struct ProjectileInstance
     * @brief Managed physical projectile in the shooter pool (Ball or Note).
     */
    struct ProjectileInstance
    {
        Core::ECS::Core::Entity entity{ Core::ECS::Core::invalidEntity };
        bool active{ false };
        bool inSqueeze{ false };
        double progressM{ 0.0 };
        double velocityMPerS{ 2.5 };
        double lifeTimeS{ 0.0 };
        bool hasHitGround{ false };
        glm::vec3 landingPos{ 0.0f };
        glm::vec3 launchVel{ 0.0f };
        double preImpactSpeedMPerS{ 0.0 };
        double postImpactSpeedMPerS{ 0.0 };
        double spinRadPerSec{ 0.0 };
        std::vector<glm::vec3> trajectoryTrail; ///< High-contrast 3D flight path breadcrumbs
    };

    /**
     * @class PlaygroundScene
     * @brief Manages the 3D test rigs, physical mechanisms, and interactive HUD for differential wrists and shooter squeeze.
     */
    class PlaygroundScene
    {
    public:
        PlaygroundScene();
        ~PlaygroundScene();

        /**
         * @brief Initializes baseline physics and environment floor. Rigs are spawned when a scene is started.
         * @param scene Reference to governing ECS scene.
         * @param jolt Reference to initialized JoltContext.
         * @return True if setup succeeded.
         */
        bool Initialize(Core::ECS::Core::Scene& scene, Physics::JoltContext& jolt);

        /**
         * @brief Sets the selected robot paths (ResolveRobotSelection in
         * RobotSession.h) used by the robot runthrough scene. When unset,
         * that scene reports robotSelectionError instead of guessing a robot.
         */
        void SetRobotPaths(const Session::RobotPaths& paths) { robotPaths = paths; }
        void SetRobotSelectionError(const std::string& error) { robotSelectionError = error; }
        std::string RobotDisplayName() const
        {
            return robotPaths.displayName.empty() ? "Robot" : robotPaths.displayName;
        }

        /**
         * @brief Binds camera for screen-space meter marker projection.
         */
        void SetCamera(Renderer::Camera* cam) { activeCamera = cam; }

        /**
         * @brief Advances physics, evaluates controls, and steps mechanisms at 200 Hz.
         * @param dt Timestep in seconds (e.g. 0.005 for 200 Hz).
         */
        void FixedUpdate(double dt);

        /**
         * @brief Renders the interactive ImGui launcher dialog or active control panel, telemetry scopes, and ground distance labels.
         */
        void RenderUI();

        /**
         * @brief Submits 3D immediate-mode wireframe diagnostics (physics colliders, contact rollers, trajectory trails, and beam breaks).
         */
        void RenderDebugVisuals();

        /**
         * @brief Fires a game piece into the shooter compression zone.
         */
        void FireGamePiece();

        /**
         * @brief Resets the differential wrist joints and velocities back to zero rest pose.
         */
        void ResetWristPose();

        /**
         * @brief Loads the specified scene mode, spawning its entities and positioning the camera.
         */
        void LoadScene(PlaygroundSceneType type);

        /**
         * @brief Unloads current rig entities and clears projectile pool.
         */
        void UnloadScene();

        /**
         * @brief Cleans up entities and systems.
         */
        void Shutdown();

        // Scene Launcher State
        bool sceneStarted = false;
        PlaygroundSceneType selectedScene = PlaygroundSceneType::BallShooterHood;
        PlaygroundSceneType activeSceneType = PlaygroundSceneType::BallShooterHood;

        // Camera focus requests
        bool cameraFocusRequested = false;
        glm::vec3 cameraFocusTarget = { 0.0f, 1.0f, 0.2f };
        float cameraFocusDistance = 2.4f;

    private:
        void RegisterPlaygroundEntities();
        void SpawnBlock6ShowcaseRig();
        void LaunchBlock6Piece(bool isNote, bool rollFromGround, bool reverseIntake = false);
        void UpdateBlock6Physics(double dt);
        void RenderBlock6ShowcaseUI();
        struct RobotRollerVisual
        {
            Core::ECS::Core::Entity visualEntity{ Core::ECS::Core::invalidEntity };
            Core::ECS::Core::Entity driverEntity{ Core::ECS::Core::invalidEntity };
            Core::ECS::Core::Entity rollerEntity{ Core::ECS::Core::invalidEntity };
            glm::quat baseLocalRot{ 1.0f, 0.0f, 0.0f, 0.0f };
            glm::vec3 spinAxisLocal{ 1.0f, 0.0f, 0.0f };
            glm::vec3 baseLocalScale{ 1.0f, 1.0f, 1.0f };
            double baseRadiusM{ 0.0508 };
            double maxDiameterExpansionM{ 0.0 };
            double expansionRefRpm{ 1500.0 };
            double speedRatio{ 1.0 };
            bool inverted{ false };
        };

        enum class RobotControlKind : uint8_t
        {
            MotorJoint = 0,
            ServoPwm = 1,
            Flywheel = 2
        };

        struct RobotMechanismControl
        {
            std::string name;
            std::string role;
            RobotControlKind kind{ RobotControlKind::MotorJoint };
            Core::ECS::Core::Entity mechanismEntity{ Core::ECS::Core::invalidEntity };
            uint32_t motorSlot{ 0 };
            uint32_t pwmChannel{ 0 };
            float commandedVoltage{ 0.0f };
            float commandedPwmNorm{ 0.5f };
            bool brakeMode{ true };
            bool closedLoopEnabled{ false };
            float targetAngleDeg{ 0.0f };
            float targetRpm{ 0.0f };
            double minLimitRad{ -3.14159265 };
            double maxLimitRad{ 3.14159265 };
            bool hasLimits{ false };
            double gearRatio{ 1.0 };
            double travelRangeDeg{ 180.0 };
        };

        struct RobotShotRecord
        {
            double exitSpeedMPerS{ 0.0 };
            double exitElevDeg{ 0.0 };
            double exitAzimDeg{ 0.0 };
            glm::vec3 landPos{ 0.0f };
        };

        void SpawnRobotRunthroughRig();
        void BuildAutoVisualsForRobot(const Robot::AssembledRobot& robot);
        void SpawnRobotBall(const glm::vec3& pos, const glm::vec3& vel);
        void ClearRobotBalls();
        void FillRobotBasket();
        void StopRobotDiagnosticRecording(const char* reason);
        void SampleRobotDiagnostics(double dt, const Control::SimInputs& effectiveInputs);
        void UpdateRobotPhysics(double dt);
        void RenderRobotRunthroughUI();
        void SpawnBallShooterHoodRig();
        void SpawnNoteShooterDualRig();
        void SpawnDifferentialWristRig();
        void UpdateHoodGeometry();
        void UpdateNoteShooterGeometry();
        void DestroyTrackedEntity(Core::ECS::Core::Entity& entity);
        void DrawOrientedBox(const glm::vec3& center, const glm::quat& rot, const glm::vec3& halfExtents, const glm::vec3& color);
        void RenderDistanceFieldHUD();
        void RenderBallisticOracleHUD(bool isBallShooter);
        void RenderPhysicsVerificationTestSuite();

        Core::ECS::Core::Scene* activeScene;
        Physics::JoltContext* activeJolt;
        Renderer::Camera* activeCamera;

        // Shared Environment Entities
        Core::ECS::Core::Entity groundEntity;

        // 1. 2-DOF Differential Wrist Rig Entities
        Core::ECS::Core::Entity mountStandEntity;
        Core::ECS::Core::Entity pitchYokeEntity;
        Core::ECS::Core::Entity rollToolEntity;
        Core::ECS::Core::Entity pitchJointEntity;
        Core::ECS::Core::Entity rollJointEntity;
        Core::ECS::Core::Entity diffMechanismEntity;

        // 2. Shooter Rig Entities
        Core::ECS::Core::Entity shooterStandEntity;
        Core::ECS::Core::Entity topFlywheelEntity;
        Core::ECS::Core::Entity bottomFlywheelEntity;
        Core::ECS::Core::Entity beamBreakEntity;
        Core::ECS::Core::Entity feederRampEntity;

        // Active Intake Rig Entities & State
        Core::ECS::Core::Entity intakeRollerEntity;
        Core::ECS::Core::Entity intakeBeamBreakEntity;
        float intakeVoltage;
        float intakeRollerRadiusM;
        float intakeGripNormalForceN;
        float intakeViscousDampingNsPerM;
        float intakeMaxGripForceN;
        bool intakeEnabled;
        bool autoFeedToShooter;
        double lastIntakeTorqueNm;
        double currentIntakeRpm;
        size_t storedPiecesCount;

        void SpawnGroundGamePiece();
        void FeedStoredPiece();

        // Curved Hood Entities (Ball Shooter)
        static constexpr size_t kHoodSegments = 16;
        std::vector<Core::ECS::Core::Entity> hoodSegmentEntities;
        Core::ECS::Core::Entity hoodLeftCheekEntity;
        Core::ECS::Core::Entity hoodRightCheekEntity;

        // Projectile Pool (Multiple dynamic bouncing balls / notes)
        static constexpr size_t kMaxProjectiles = 64;
        std::array<ProjectileInstance, kMaxProjectiles> projectilePool{};
        size_t nextProjectileIdx = 0;

        // Dedicated Subsystem Pointers
        std::unique_ptr<Physics::Systems::PhysicsSystem> physicsSystem;
        std::unique_ptr<Physics::Systems::JointKinematicsSystem> jointSystem;
        std::unique_ptr<Robot::Mechanisms::Systems::DifferentialMechanismSystem> diffSystem;
        std::unique_ptr<Robot::Mechanisms::Systems::FlywheelSystem> flywheelSystem;
        std::unique_ptr<Robot::Sensors::Systems::SensorSystem> sensorSystem;
        std::unique_ptr<Interaction::Systems::FlightAerodynamicsSystem> aeroSystem;

        // Differential Wrist State
        PlaygroundControlMode controlMode;
        float manualVoltageA;
        float manualVoltageB;
        float testVoltageMagnitude;
        float testFrequencyHz;
        double testTimeSeconds;
        bool brakeModeA;
        bool brakeModeB;
        float gearRatioPitch;
        float gearRatioRoll;
        float transmissionEfficiency;
        float frictionPitchNm;
        float frictionRollNm;

        // Shooter Tuning Parameters
        float commandedFlywheelVoltage;
        float targetFlywheelRPM;
        bool useFlywheelClosedLoop;
        float complianceK;
        float restitutionE;
        float frictionMu;
        float hoodFrictionMu;
        float nominalGapM;
        float uncompressedSizeM;
        float contactLengthM;
        float pieceMassKg;
        float flywheelInertiaKgm2;
        float rollerRadiusM;
        bool isDualFlywheel;
        bool rapidFireEnabled;
        double rapidFireTimer;

        // Ball Shooter Curved Hood Angles
        bool isOverhandShooter;
        float hoodStartAngleDeg;
        float hoodEndAngleDeg;

        // Note Shooter Parameters
        float notePitchDeg;

        // Spin Aerodynamics & Ground Bite Physics
        bool enableSpinPhysics;
        float ballSpinMultiplier;
        float groundBiteFriction;
        double currentBallSpinRpm;
        double lastImpactSpinRpm;
        double lastPreImpactSpeedMPerS;
        double lastPostImpactSpeedMPerS;
        double lastMagnusLiftN;

        // Shot Telemetry & Distance Tracking
        bool pieceActive;
        double initialShotRpm;
        double lastExitSpeedMPerS;
        double currentFlightSpeedMPerS;
        double lastRpmSag;
        double peakNormalForceN;
        double peakTractionForceN;
        double currentSqueezeDepthM;
        double currentNormalForceN;
        double currentTractionForceN;
        double shotTransitTimeMs;
        Interaction::EnergyBalanceReport lastEnergyReport;
        bool hasShotFired;

        // Ground Landing & Carry Distance Tracking
        float lastShotDistanceM;
        glm::vec3 lastLandingPos;
        bool hasLandingRecorded;

        // Visual Overlays & Diagnostic Toggles
        bool showTrajectoryTrails = true;
        bool showBeamBreakLasers = true;
        bool showPhysicsColliders = true;
        bool showActiveRollers = true;
        bool hideSyntheticVisuals = false;

        // Interactive Block 6 Demonstration Presets
        int selectedTestPreset = -1;
        std::string testPresetStatusMessage;
        bool showGamePieceStateBadges = true;
        bool showAeroForceVectors = true;
        bool isNotePieceMode = false;
        bool autoCycleEnabled = false;
        double autoCycleTimer = 0.0;
        int rapidBurstRemaining = 0;
        double rapidBurstTimer = 0.0;
        double lastEnergyErrorPct = 0.0;
        bool lastOraclePassed = false;

        // Selected-robot whole-robot runthrough state (sidecar-driven)
        Robot::AssembledRobot assembledRobot;
        Robot::Schema::RobotSidecar robotSidecar;
        std::vector<Core::ECS::Core::Entity> robotVisualEntities;
        std::vector<RobotRollerVisual> robotRollerVisuals;
        std::vector<RobotMechanismControl> robotMechControls;
        std::unique_ptr<Bridge::HALSimWebSocketServer> robotWsServer;
        std::unique_ptr<Bridge::SharedMemoryBridge> robotSharedBridge;
        Session::RobotPaths robotPaths;
        std::string robotSelectionError;
        Control::SimInputs robotInputs{};
        Control::SimOutputs robotOutputs{};
        Session::TransportSession robotTransportSession{};
        bool robotManualEnabled = true;
        bool robotAutonomous = false;
        // Playground-only keyboard swerve drive (robot-centric IK, see SwerveIk.h)
        bool robotSwerveDriveEnabled = true;
        bool robotCameraFollowsRobot = true;
        bool robotCameraFollowInitialized = false;
        glm::vec3 robotCameraFollowPrevChassisPos{ 0.0f };
        bool robotKeyForward = false;
        bool robotKeyBack = false;
        bool robotKeyLeft = false;
        bool robotKeyRight = false;
        bool robotKeyRotateCcw = false;
        bool robotKeyRotateCw = false;
        bool robotKeySlow = false;
        bool robotKeyBoost = false;
        double robotDriveVxMps = 0.0;
        double robotDriveVyMps = 0.0;
        double robotDriveOmegaRadPerSec = 0.0;
        double robotDriveSpeedTierMps = 3.0;
        float robotBallSpawnSpeedMPerS = 2.5f;
        float robotBallSpawnOffsetXM = 0.0f;
        float robotBallComplianceK = 45000.0f;
        float robotBallRestitution = 0.35f;
        float robotBallFriction = 0.85f;
        float robotBallMassKg = 0.250f;
        float robotBallDiameterIn = 6.0f;
        int robotBallSquishPreset = 1; // 0=Soft, 1=Medium, 2=Firm
        int robotBurstRemaining = 0;
        int robotFillBallCount = 24;
        std::string robotFillBasketStatus;
        double robotBurstTimer = 0.0;
        size_t robotTelemetryFlywheelIdx = 0;
        double robotLastNormalForceN = 0.0;
        std::vector<RobotShotRecord> robotShotRecords;

        // Contact-diagnostics recording (mirrors Main; opt-in, same
        // banana_sim_log.csv format). Samples are kept across scene
        // switches so Export still works, but recording itself is
        // stopped and Jolt contact diagnostics disabled on unload.
        Telemetry::DrivetrainLogger robotDiagnosticLogger;
        double robotDiagnosticLogTimeS = 0.0;
        double robotNextDiagnosticSampleTimeS = 0.0;
        std::string robotDiagnosticLogStatus;

        // Ballistic Shot Oracle & Theoretical Energy Metrics
        double lastTheoreticalExitSpeedMPerS = 0.0;
        double lastTheoreticalRpmSag = 0.0;
        double lastTheoreticalEnergyTransferredJ = 0.0;
        double lastActualEnergyTransferredJ = 0.0;
        double lastRecoilImpulseNs = 0.0;

        // Telemetry Ring Buffers for ImGui Scopes
        static constexpr size_t kHistorySize = 150;
        std::array<float, kHistorySize> rpmHistory{};
        std::array<float, kHistorySize> torqueHistory{};
        std::array<float, kHistorySize> forceHistory{};
        size_t historyIndex = 0;
    };
}
