/**
 * @file CalibrationConfiguratorApp.h
 * @brief Interactive desktop Calibration Configurator application state, wizard workflow,
 *        parameter editor, auto-fit dispatch, passive BananaSimRecorder stream
 *        listener (/BananaSim v3), and side-by-side 3D + ImPlot view.
 */

#pragma once

#include "Calibration/CalibrationMenuBuilder.h"
#include "Calibration/CalibrationOverlay.h"
#include "Calibration/CalibrationParameterRegistry.h"
#include "Calibration/CalibrationPoseReconstructor.h"
#include "Calibration/CalibrationRunArchive.h"
#include "Calibration/LimelightFetch.h"
#include "Calibration/LogBundleImporter.h"
#include "Calibration/BananaSimStreamClient.h"
#include "Calibration/ReplayRunner.h"
#include "Calibration/SensorNoiseFit.h"
#include "Calibration/ReplayStreams.h"
#include "Calibration/StagedCalibrator.h"
#include "Core/ECS/Core/Scene.h"
#include "Field/FieldLoader.h"
#include "Field/FieldSchema.h"
#include "Recording/FitGates.h"
#include "Recording/RecordingAdapters.h"
#include "Recording/RecordingStore.h"
#include "Recording/RecordingTypes.h"
#include "Renderer/Renderer.h"
#include "Renderer/Scene/FieldVisualBuilder.h"
#include "Renderer/Scene/KinematicRobotPuppet.h"
#include "Renderer/Scene/RobotVisualBuilder.h"
#include "Renderer/Scene/ViewportCameraController.h"
#include "Renderer/Systems/RenderSystem.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"

#include "CalibrationPlotPanels.h"
#include "SimulatedRobotSession.h"

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#include <string>
#include <unordered_map>
#include <vector>

namespace FRCBananaSim::Tools::CalibrationConfigurator
{
    enum class CenterLayoutMode
    {
        SplitAndPlots = 0,
        Split3DOnly,
        PlotsOnly
    };

    enum class SimViewMode
    {
        Model = 0,
        Physics = 1
    };

    class CalibrationConfiguratorApp
    {
    public:
        CalibrationConfiguratorApp();

        bool Initialize();
        void Shutdown();

        void Tick(double wallDeltaS);
        void RenderUI();

        // Programmatic helpers (also used by headless verification smoke tests)
        bool LoadRobotDirectory(const std::string& robotDir, std::string* outError = nullptr);
        bool LoadBundleFile(const std::string& bundlePath, std::string* outError = nullptr);
        void LoadBundle(Calibration::CalibrationLogBundle bundle);
        void RunReplayNow();
        bool RunAutoFitNow(std::string* outError = nullptr);
        void ExportRealVsSimCsv();
        void SetDraftParamSI(const std::string& subsystem, const std::string& key, double siValue);
        void DiscardParamToPrior(const std::string& subsystem, const std::string& key);
        void RevertDraftToDisk();
        bool SaveDraftCalibratedOverlay(std::string* outError = nullptr);

        // Manual Comparison Mode
        void EnterManualCompareMode();
        void KeepManualChanges();
        void DiscardManualChanges();
        bool IsManualCompareActive() const { return m_manualCompareActive; }
        double GetCompareRmsDelta() const;

        bool HasBundle() const { return m_hasBundle; }
        const Calibration::CalibrationLogBundle& GetRealBundle() const { return m_realBundle; }
        const Calibration::CalibrationLogBundle& GetSimBundle() const { return m_simBundle; }
        const Calibration::ReplayRmsMetrics& GetFullRms() const { return m_fullRms; }
        const Calibration::ReplayRmsMetrics& GetHoldoutRms() const { return m_holdoutRms; }
        const Calibration::CalibrationOverlay& GetDraftOverlay() const { return m_draftOverlay; }

    private:
        void RenderLeftWizardPanel(float width);
        void RenderRightParamPanel(float width);
        void RenderCenterCompareArea();

        std::string GuessSubsystemForBundle(const Calibration::CalibrationLogBundle& b) const;
        std::string ActiveArchiveTargetId() const;
        Calibration::ReplayResult EvaluateReplayForOverlay(
            const Calibration::CalibrationOverlay& overlay,
            const Calibration::CalibrationLogBundle& bundle,
            bool onGround) const;
        double ComputePrimaryRms(
            const Calibration::CalibrationLogBundle& bundle,
            const Calibration::ReplayRmsMetrics& metrics) const;

        Robot::Drivetrain::Model::SwerveDrivetrainConfig BuildSwerveConfig(const Calibration::CalibrationOverlay* overlay) const;
        Actuation::BatteryModel BuildBatteryModel(const Calibration::CalibrationOverlay* overlay) const;
        Robot::Mechanisms::Model::FlywheelPlantParams BuildFlywheelParams(const std::string& mechSub, const Calibration::CalibrationOverlay* overlay) const;
        Robot::Mechanisms::Model::ArmPlantParams BuildArmParams(const std::string& mechSub, const Calibration::CalibrationOverlay* overlay) const;
        Robot::Mechanisms::Model::ElevatorPlantParams BuildElevatorParams(const std::string& mechSub, const Calibration::CalibrationOverlay* overlay) const;
        Robot::Mechanisms::Model::DifferentialPlantParams BuildDifferentialParams(const std::string& mechSub, const Calibration::CalibrationOverlay* overlay) const;
        Robot::Mechanisms::Model::CoupledPlantParams BuildCoupledParams(const std::string& coupSub, const Calibration::CalibrationOverlay* overlay) const;

        void RefreshRobotPresets();
        void RefreshAvailableFieldPacks();
        bool SelectFieldPack(const std::string& packName, bool persistForRobot = true);
        void RebuildViewScenes();
        void EnsureRenderer();
        void SyncLiveModelStreamFromDraft();
        void AdvanceLiveModelStream(const Recording::Frame& frame, const Recording::RecordingSchema& schema);
        void SyncPhysicsPlaybackToTime(double targetTimeS);
        void ResetOdometry();
        void UpdateOdometryFromFrame(const Recording::Frame& frame, const Recording::RecordingSchema& schema);
        struct ResolvedPoseSources
        {
            bool hasPoseChannel = false;
            glm::dvec3 poseChannel{ 0.0 };
            double poseYaw = 0.0;
            bool hasLimelight = false;
            glm::dvec3 llPose{ 0.0 };
            double llYaw = 0.0;
            bool hasSwerveOdom = false;
            glm::dvec3 odomPose{ 0.0 };
            double odomYaw = 0.0;
            glm::dvec3 spawnPose{ 0.0 };
            double spawnYaw = 0.0;
            glm::dvec3 chosenPose{ 0.0 };
            double chosenYaw = 0.0;
            std::string activeSourceLabel = "Spawn";
        };
        ResolvedPoseSources ResolvePoseForFrame(
            const Recording::Frame& frame,
            const Recording::RecordingSchema& schema,
            bool updateOdometry = false);
        void BuildPoseCompareTriangles(
            const ResolvedPoseSources& poses,
            std::vector<Renderer::SceneTriangleBatch>& outBatches) const;
        void RefreshDynamicPages();
        // True only when the connected robot's /BananaSim schema lists a
        // Limelight (AddLimelight registration). Sidecar cameras alone do
        // not create Vision pages.
        bool SchemaListsLimelight() const;
        // IMU names from AddIMU registration evidence only (connected
        // schema + loaded recording schemas, kind "imu"); sidecar
        // sensors alone never create Sensor Noise pages.
        std::vector<std::string> RegisteredImuNames() const;
        void RenderSensorNoisePage(const std::string& imuName);
        // Passive-recorder UI + pipeline (BananaSimRecorder P1).
        void RenderConnectionCard();
        void RenderMechanismCheck();
        void RenderRecordingsList();
        void RenderFitGroupingControls();
        void OnStreamRecordingStarted(const Recording::Recording& rec);
        void OnStreamRecordingFinished(const Recording::Recording& rec);
        void AdvanceRecordingPipeline();
        void StartGroupedFit(bool synchronous, std::string* outError);
        bool LoadRecordingDirectory(const std::string& dir, std::string* outError);
        // Auto-load every v3 recording folder under <robotDir>/calibration_runs
        // (skips backups/ and per-target archive folders without recording.json,
        // and folders already in the list). Called when a robot folder loads.
        void AutoLoadRecordings(const std::filesystem::path& robotDir);
        void RefreshFitGateNotes();
        std::string SaveRecordingEntry(size_t entryIdx, std::string* outError);
        void RefreshArchiveList();
        void ArchiveCurrentOrBundle(const Calibration::CalibrationLogBundle& bundle, const std::string& targetId);
        void LoadSettingsMRU();
        void SaveSettingsMRU();
        void RecordRecentRobot(const std::string& folderPath);
        void RenderMaterialsPage();
        void RenderLimelightFetchSection(const std::string& pageCameraName);
        void StartLimelightFetch(const std::string& cameraName);
        void ApplyFetchedLimelightCalibration(
            const std::string& cameraName,
            const Calibration::LimelightFetchedCalibration& fetched);
        void SetMaterialOverride(const std::string& matName, double density, double friction, double restitution);
        void SetMaterialPairOverride(const Calibration::MaterialPairOverride& pair);
        double GetPriorSI(const std::string& subsystem, const std::string& key) const;

        std::unique_ptr<Renderer::Renderer> m_renderer;
        std::unique_ptr<Core::ECS::Core::Scene> m_realScene;
        Renderer::KinematicRobotPuppet m_realPuppet;
        std::unique_ptr<Renderer::Systems::RenderSystem> m_realRenderSystem;
        std::vector<Core::ECS::Core::Entity> m_realFieldEntities;
        bool m_realFieldHasGlb = false;
        std::vector<std::pair<Core::ECS::Core::Entity, int>> m_realFieldIndicators;
        std::vector<Renderer::SceneTriangleBatch> m_realExtraTriangles;

        std::unique_ptr<Core::ECS::Core::Scene> m_simModelScene;
        Renderer::KinematicRobotPuppet m_simModelPuppet;
        std::unique_ptr<Renderer::Systems::RenderSystem> m_simModelRenderSystem;
        std::vector<Core::ECS::Core::Entity> m_simModelFieldEntities;
        bool m_simModelFieldHasGlb = false;
        std::vector<std::pair<Core::ECS::Core::Entity, int>> m_simModelFieldIndicators;

        std::unique_ptr<Renderer::Systems::RenderSystem> m_simPhysicsRenderSystem;
        Core::ECS::Core::Scene* m_lastSimPhysicsScenePtr = nullptr;

        Renderer::ViewportCameraController m_leftCam;
        Renderer::ViewportCameraController m_rightCam;
        int m_cameraPresetIdx = 0;
        bool m_syncCameras = true;
        bool m_showGhostOverlay = true;
        bool m_showGrid = true;
        bool m_shadowsEnabled = true;
        bool m_showCadMeshes = true;
        bool m_showBumpers = true;
        bool m_comparePoseSources = false;
        SimViewMode m_simViewMode = SimViewMode::Model;

        // Field pack selection & per-robot persistence (stored in configurator_settings.json)
        std::vector<std::string> m_availableFieldPacks;
        std::vector<std::filesystem::path> m_fieldPackDirs;
        std::string m_selectedFieldPack;
        bool m_hasFieldManifest = false;
        Field::FieldManifest m_fieldManifest{};
        std::filesystem::path m_fieldPackDir;
        std::unordered_map<std::string, std::string> m_robotFieldPacks;

        // Pose resolution (Q10) & swerve odometry integration state
        float m_spawnPoseX = 0.0f;
        float m_spawnPoseY = 0.0f;
        float m_spawnPoseYawDeg = 0.0f;
        bool m_odomInitialized = false;
        double m_odomX = 0.0;
        double m_odomY = 0.0;
        double m_odomYaw = 0.0;
        std::array<double, 4> m_odomPrevDriveRad{};
        bool m_odomHasPrevDrive = false;

        // Active v3 recording for full-robot puppet + Physics playback
        bool m_hasActiveRecording = false;
        Recording::Recording m_activeRecording;
        std::string m_activeRecordingMechName;

        // Live streaming Model replay (updated on incoming frames and draft edits)
        bool m_liveModelInitialized = false;
        bool m_liveModelDirty = false;
        uint32_t m_liveModelRecId = 0;
        std::string m_liveModelMechName;
        Calibration::LogTestType m_liveModelTestType = Calibration::LogTestType::Unknown;
        Recording::RecordingSchema m_liveModelSchema;
        std::vector<Recording::Frame> m_liveModelFrames;
        Calibration::BatteryReplayStream m_liveBatteryStream;
        Calibration::MechanismReplayStream m_liveMechStream;
        Calibration::SwerveReplayStream m_liveSwerveStream;
        Calibration::ReplayPredictedPoint m_liveLastPred{};
        double m_livePrevFrameTimeS = 0.0;

        // Physics playback scrubbing cursor (ExternalFrames mode)
        double m_physicsPlaybackTimeS = -1.0;
        size_t m_physicsPlaybackIdx = 0;

        CalibrationPlotPanels m_plotPanels;
        SimulatedRobotSession m_simSession;
        bool m_showLiveSimView = false;
        bool m_simNeedsRebuild = false;

        // Resizable Splitters & Dynamic Navigation
        float m_leftPanelWidth = 300.0f;
        float m_rightPanelWidth = 390.0f;
        std::vector<std::string> m_recentRobots;
        std::vector<Calibration::CalibrationPageDescriptor> m_pages;
        int m_selectedPageIdx = 0;
        bool m_showAllMaterials = false;
        char m_newPairMatA[64] = "game_piece_foam";
        char m_newPairMatB[64] = "polycarbonate";
        float m_newPairStaticMu = 0.75f;
        float m_newPairDynamicMu = 0.68f;
        float m_newPairRestitution = 0.22f;
        float m_newPairRollingRes = 0.0f;

        // Per-Robot Offline Calibration Run Archive & Non-Destructive Backup/Restore
        std::vector<Calibration::ArchivedRunEntry> m_archivedRuns;
        std::vector<Calibration::BackupBatchEntry> m_backupBatches;
        Calibration::RunReliabilityAssessment m_archiveReliability{};
        int m_selectedBackupIdx = 0;

        // Prior vs Auto-Fit vs Draft Manual Comparison + Manual Comparison Mode
        std::unordered_map<std::string, double> m_autoFitValuesSI;
        bool m_manualCompareActive = false;
        Calibration::CalibrationOverlay m_baselineCompareOverlay{};
        Calibration::CalibrationLogBundle m_baselineSimBundle{};
        Calibration::ReplayRmsMetrics m_baselineFullRms{};
        Calibration::ReplayRmsMetrics m_baselineHoldoutRms{};

        // Loaded Robot Context (Read-Only schema sources!)
        bool m_hasRobot = false;
        char m_robotDirBuf[512] = "FRCBananaSim/Resources/Robots/Reference2026";
        std::vector<std::string> m_robotPresetDirs;
        Robot::Schema::RobotManifest m_manifest{};
        Robot::Schema::RobotSidecar m_sidecar{};
        Robot::Schema::MaterialLibrary m_baseMaterials{};
        Calibration::CalibrationSourceHashes m_sourceHashes{};
        Calibration::CalibrationOverlay m_diskOverlay{};
        Calibration::CalibrationOverlay m_draftOverlay{};
        char m_exportPathBuf[512] = "calibrated_export.json";

        // Log Bundle & 1 kHz Sim Replay
        enum class TestSurfaceMode : int
        {
            FRCCarpet = 0,
            TileConcrete = 1,
            OffGround = 2
        };
        struct TileSurfacePreview
        {
            bool active = false;
            double muStatic = 0.55;
            double muKinetic = 0.50;
            double rollingResistance = 0.003;
            double scrubEffectiveRadius = 0.008;
            double scrubStaticToKineticRatio = 0.80;
        };

        bool m_hasBundle = false;
        char m_bundlePathBuf[512] = "";
        Calibration::CalibrationLogBundle m_realBundle{};
        Calibration::CalibrationLogBundle m_simBundle{};
        Calibration::ReplayResult m_replayResult{};
        Calibration::ReplayRmsMetrics m_fullRms{};
        Calibration::ReplayRmsMetrics m_holdoutRms{};
        TestSurfaceMode m_testSurface = TestSurfaceMode::FRCCarpet;
        bool m_protectCarpetSurfaceParams = true;
        TileSurfacePreview m_tilePreview{};
        bool m_replayOnGround = true;
        bool m_replayDirty = false;

        // Auto-Fit Report (fit runs on a worker thread so UI stays live)
        struct PendingFitResult
        {
            bool ok = false;
            std::string subsystem;
            size_t bundleCount = 0;
            TestSurfaceMode surfaceMode = TestSurfaceMode::FRCCarpet;
            bool protectCarpet = true;
            Calibration::FitReport report{};
            std::string error;
        };
        PendingFitResult ComputeAutoFitSnapshot(
            std::vector<Calibration::CalibrationLogBundle> fitBundles,
            TestSurfaceMode surfaceMode,
            bool protectCarpet,
            Calibration::CalibrationOverlay baseOverlay) const;
        void CommitFitResult(PendingFitResult result);

        std::thread m_fitThread;
        std::mutex m_fitMutex;
        std::vector<PendingFitResult> m_pendingFits;
        std::atomic<bool> m_fitRunning{false};
        std::atomic<bool> m_fitDone{false};
        std::chrono::steady_clock::time_point m_fitStart{};
        bool m_hasFitReport = false;
        Calibration::FitReport m_fitReport{};
        Calibration::FitReport m_baselineReport{};

        // Transport Scrubber
        double m_currentTimeS = 0.0;
        bool m_playing = false;
        bool m_loop = true;
        float m_playbackSpeed = 1.0f;
        int m_selectedModule = 0;
        CenterLayoutMode m_layoutMode = CenterLayoutMode::SplitAndPlots;

        // Passive BananaSimRecorder stream (/BananaSim v3). The robot drives
        // tests; this app only listens, labels, saves, and fits.
        Calibration::BananaSimStreamClient m_streamClient{"CalibrationConfigurator"};
        bool m_useTeamNumber = false;
        int m_teamNumber = 0;
        char m_hostBuf[128] = "127.0.0.1";
        int m_port = 5810;
        bool m_wasConnected = false;
        uint32_t m_lastSchemaHash = 0;
        uint32_t m_lastSchemaBootId = 0;
        size_t m_lastSchemaLimelightCount = 0;
        bool m_autoFitAfterTest = true;
        std::vector<Recording::Frame> m_liveFrames;
        std::unordered_map<uint64_t, bool> m_liveFrameKeys;
        std::string m_statusBanner = "Ready. Load a robot directory, then connect to the robot recorder stream.";

        struct RecordingEntry
        {
            Recording::Recording recording;
            uint32_t recordingId = 0; ///< Stream id (0 for disk-loaded recordings).
            bool live = false;
            bool includeInFit = true;
            bool gateOverride = false;
            std::string savedDir;
            std::string pipelineNote;
            char labelBuf[128] = "";
            bool labelDirty = false;
            bool confirmDelete = false;
            bool collapsed = true; ///< List shows only the name until expanded.
            // Per-mechanism fit-gate reasons (empty = passes), cached.
            std::unordered_map<std::string, std::vector<std::string>> gateReasons;
            size_t gateFrameCount = static_cast<size_t>(-1);
        };
        std::vector<RecordingEntry> m_recordings;
        // Sensor Noise page state (last Allan fit; measured only when ok)
        int m_sensorNoiseRecIdx = -1;
        int m_sensorNoiseAxis = 2; // 0 X, 1 Y, 2 Z (yaw rate)
        bool m_hasSensorNoiseFit = false;
        std::string m_sensorNoiseFitImu;
        std::string m_sensorNoiseFitLabel;
        double m_sensorNoiseFitRateHz = 0.0;
        Calibration::StationaryGyroFit m_sensorNoiseFit{};
        // Per-mechanism replay-input policy for grouped fits (Q15).
        std::unordered_map<std::string, int> m_replayPolicyIdx; // 0 Auto, 1 Applied V, 2 Command

        // Auto-pipeline on test end: backfill -> bundle verify -> save ->
        // optional auto-fit. Non-blocking state machine advanced in Tick().
        struct PipelineJob
        {
            uint32_t recordingId = 0;
            enum class Stage { BackfillWait, BundleWait, Save, Done } stage = Stage::BackfillWait;
            std::chrono::steady_clock::time_point stageDeadline{};
            int bundleRetries = 0;
            bool bundleRequested = false;
        };
        std::vector<PipelineJob> m_pipelineJobs;

        // Real-Limelight auto-fetch (worker thread; results applied to draft overlay)
        char m_limelightHostBuf[128] = "limelight.local";
        int m_limelightCamIdx = 0;
        std::thread m_llFetchThread;
        std::mutex m_llFetchMutex;
        std::atomic<bool> m_llFetchRunning{false};
        std::atomic<bool> m_llFetchDone{false};
        std::atomic<bool> m_llFetchCancel{false};
        std::string m_llFetchStatus;
        float m_llFetchProgress = 0.0f;
        bool m_llFetchOk = false;
        std::string m_llFetchError;
        std::string m_llFetchCameraName;
        Calibration::LimelightFetchedCalibration m_llFetched{};
        std::vector<std::string> m_llFetchSummary; // before -> after lines
        std::string m_llFetchHost;    // host of the last fetch attempt
        std::string m_llFetchResult;  // persistent success/failure line shown in the fetch section
        bool m_llFetchResultOk = false;
    };
}
