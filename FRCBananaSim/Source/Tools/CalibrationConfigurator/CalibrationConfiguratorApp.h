/**
 * @file CalibrationConfiguratorApp.h
 * @brief Interactive desktop Calibration Configurator application state, wizard workflow,
 *        parameter editor, auto-fit dispatch, live NT4 client, and side-by-side 3D + ImPlot view.
 */

#pragma once

#include "Calibration/CalibrationOverlay.h"
#include "Calibration/CalibrationParameterRegistry.h"
#include "Calibration/CalibrationPoseReconstructor.h"
#include "Calibration/LogBundleImporter.h"
#include "Calibration/NT4CalibrationBridge.h"
#include "Calibration/ReplayRunner.h"
#include "Calibration/StagedCalibrator.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"

#include "CalibrationPlotPanels.h"
#include "DualViewport3D.h"

#include <chrono>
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
        void SetDraftParamSI(const std::string& subsystem, const std::string& key, double siValue);
        void RevertDraftToDisk();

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
        Robot::Drivetrain::Model::SwerveDrivetrainConfig BuildSwerveConfig(bool applyDraftOverlay) const;
        Actuation::BatteryModel BuildBatteryModel(bool applyDraftOverlay) const;
        Robot::Mechanisms::Model::FlywheelPlantParams BuildFlywheelParams(const std::string& mechSub, bool applyDraftOverlay) const;
        Robot::Mechanisms::Model::ArmPlantParams BuildArmParams(const std::string& mechSub, bool applyDraftOverlay) const;
        Robot::Mechanisms::Model::ElevatorPlantParams BuildElevatorParams(const std::string& mechSub, bool applyDraftOverlay) const;

        void RefreshRobotPresets();
        void RefreshExampleBundles();
        double GetPriorSI(const std::string& subsystem, const std::string& key) const;
        void SyncActionArgDefaults();

        DualViewport3D m_viewport3D;
        CalibrationPlotPanels m_plotPanels;

        // Loaded Robot Context (Read-Only schema sources!)
        bool m_hasRobot = false;
        char m_robotDirBuf[512] = "FRCBananaSim/Resources/Robots/Reference2026";
        std::vector<std::string> m_robotPresetDirs;
        std::vector<std::string> m_exampleBundlePaths;
        Robot::Schema::RobotManifest m_manifest{};
        Robot::Schema::RobotSidecar m_sidecar{};
        Robot::Schema::MaterialLibrary m_baseMaterials{};
        Calibration::CalibrationSourceHashes m_sourceHashes{};
        Calibration::CalibrationOverlay m_diskOverlay{};
        Calibration::CalibrationOverlay m_draftOverlay{};
        char m_exportPathBuf[512] = "calibrated_export.json";

        // Log Bundle & 1 kHz Sim Replay
        bool m_hasBundle = false;
        char m_bundlePathBuf[512] = "";
        Calibration::CalibrationLogBundle m_realBundle{};
        Calibration::CalibrationLogBundle m_simBundle{};
        Calibration::ReplayResult m_replayResult{};
        Calibration::ReplayRmsMetrics m_fullRms{};
        Calibration::ReplayRmsMetrics m_holdoutRms{};
        bool m_replayOnGround = true;
        bool m_replayDirty = false;

        // Auto-Fit Report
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

        // Live NT4 Supervised Test Acquisition
        Calibration::CalibrationNT4Client m_ntClient{"CalibrationConfigurator"};
        bool m_useTeamNumber = false;
        int m_teamNumber = 0;
        char m_hostBuf[128] = "127.0.0.1";
        int m_port = 5810;
        std::vector<Calibration::CalibrationActionSpec> m_actions;
        int m_selectedActionIdx = 0;
        std::unordered_map<std::string, double> m_argDoubles;
        std::unordered_map<std::string, bool> m_argBools;
        Calibration::PreflightReport m_lastPreflight{};
        bool m_hasPreflight = false;
        std::vector<Calibration::CalibrationLogSample> m_liveSamples;
        std::chrono::steady_clock::time_point m_lastHeartbeatSent{};
        std::string m_statusBanner = "Ready. Load a robot directory and an example bundle (or connect via NT4).";
    };
}
