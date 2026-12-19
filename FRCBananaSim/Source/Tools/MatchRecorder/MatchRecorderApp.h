/**
 * @file MatchRecorderApp.h
 * @brief MatchRecorder desktop application (BananaSimRecorder P3).
 */

#pragma once

#include "Calibration/BananaSimStreamClient.h"
#include "Core/ECS/Core/Scene.h"
#include "Field/FieldSchema.h"
#include "MatchPlotPanel.h"
#include "Recording/MatchRecordSession.h"
#include "Recording/RecordingTypes.h"
#include "Renderer/Renderer.h"
#include "Renderer/Scene/KinematicRobotPuppet.h"
#include "Renderer/Scene/ViewportCameraController.h"
#include "Renderer/Systems/RenderSystem.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"

#include <glm/glm.hpp>

#include <deque>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace FRCBananaSim::Tools::MatchRecorder
{
    struct SavedMatchEntry
    {
        std::string folderName;
        std::string dirPath;
        std::string label;
        std::string recordedAtUtc;
        size_t frameCount = 0;
        double durationS = 0.0;
    };

    class MatchRecorderApp
    {
    public:
        MatchRecorderApp();
        ~MatchRecorderApp();

        bool Initialize();
        void Shutdown();
        void Tick(double dt);
        void RenderUI();

        bool LoadRobotDirectory(const std::string& robotDir, std::string* outError = nullptr);
        bool SelectFieldPack(const std::string& packName, bool persistForRobot = true);
        bool OpenPlaybackRecording(const std::string& dirPath, std::string* outError = nullptr);

        // Exposed for --smoke-test
        Recording::MatchRecordSession& GetSession() { return m_session; }
        MatchPlotPanel& GetPlotPanel() { return m_plotPanel; }

    private:
        enum class ViewMode { Live = 0, Playback };

        struct ResolvedPose
        {
            glm::dvec3 posNwu{ 0.0 };
            double yawRad = 0.0;
            std::string sourceLabel = "Spawn";
        };

        void EnsureRenderer();
        void RebuildScene();
        void RefreshRobotPresets();
        void RefreshAvailableFieldPacks();
        void RefreshSavedRecordings();
        void LoadSettings();
        void SaveSettings();
        void RecordRecentRobot(const std::string& dir);

        void SaveFinishedRecording(const Recording::FinishedMatchRecording& done);
        std::filesystem::path MatchRecordingsRoot() const;

        ResolvedPose ResolvePoseForFrame(const Recording::Frame& frame,
                                         const Recording::RecordingSchema& schema,
                                         bool updateOdometry);
        void UpdateOdometryFromFrame(const Recording::Frame& frame,
                                     const Recording::RecordingSchema& schema);
        void BuildPoseTrailTriangles(const std::vector<glm::dvec3>& trailNwu);

        void RenderStatusBar();
        void RenderLeftPanel(float width, float height);
        void RenderCenterArea(float width, float height);
        void RenderBottomTabs(float height);

        // Connection & stream
        Calibration::BananaSimStreamClient m_streamClient{ "MatchRecorder" };
        char m_hostBuf[128] = "127.0.0.1";
        int m_teamNumber = 0;
        bool m_connectByTeam = false;
        double m_elapsedS = 0.0;

        // Recording gating & session
        bool m_recordButtonOn = false;
        Recording::MatchRecordSession m_session;
        std::vector<Recording::Frame> m_liveWindowFrames; // rolling buffer for live plots
        Recording::Frame m_latestLiveFrame;
        bool m_hasLatestLiveFrame = false;
        uint32_t m_liveSchemaHash = 0;
        std::vector<glm::dvec3> m_livePoseTrailNwu;

        // Robot & field visuals
        bool m_hasRobot = false;
        char m_robotDirBuf[512]{};
        Robot::Schema::RobotManifest m_manifest;
        Robot::Schema::RobotSidecar m_sidecar;
        Robot::Schema::MaterialLibrary m_materials;
        std::vector<std::string> m_recentRobots;
        std::vector<std::string> m_robotPresetDirs;
        std::map<std::string, std::string> m_robotFieldPacks;

        std::vector<std::string> m_availableFieldPacks;
        std::vector<std::filesystem::path> m_fieldPackDirs;
        std::string m_selectedFieldPack;
        Field::FieldManifest m_fieldManifest;
        std::filesystem::path m_fieldPackDir;
        bool m_hasFieldManifest = false;

        std::unique_ptr<Renderer::Renderer> m_renderer;
        std::unique_ptr<Core::ECS::Core::Scene> m_scene;
        std::unique_ptr<Renderer::Systems::RenderSystem> m_renderSystem;
        Renderer::KinematicRobotPuppet m_puppet;
        std::vector<Core::ECS::Core::Entity> m_fieldEntities;
        bool m_fieldHasGlb = false;
        std::vector<std::pair<Core::ECS::Core::Entity, int>> m_fieldIndicators;
        std::vector<Renderer::SceneTriangleBatch> m_trailTriangles;
        Renderer::ViewportCameraController m_cam;
        bool m_showGrid = true;
        bool m_shadowsEnabled = true;
        bool m_showCadMeshes = true;
        bool m_showBumpers = true;
        bool m_showPoseTrail = true;

        // Spawn & swerve odometry fallback (Q10)
        float m_spawnPoseX = 1.5f;
        float m_spawnPoseY = 4.0f;
        float m_spawnPoseYawDeg = 0.0f;
        bool m_odomHasPrev = false;
        double m_odomX = 1.5;
        double m_odomY = 4.0;
        double m_odomYaw = 0.0;
        std::array<double, 4> m_odomPrevDriveRad{};

        // Saved recordings & playback
        ViewMode m_viewMode = ViewMode::Live;
        std::vector<SavedMatchEntry> m_savedRecordings;
        Recording::Recording m_playbackRec;
        std::string m_playbackDir;
        bool m_hasPlayback = false;
        double m_playbackTimeS = 0.0;
        double m_playbackDurationS = 0.0;
        bool m_playbackPlaying = false;
        float m_playbackSpeed = 1.0f;
        std::vector<glm::dvec3> m_playbackTrailNwu;

        // Plots & status
        MatchPlotPanel m_plotPanel;
        std::string m_statusBanner = "Ready. Connect to robot or open a saved match recording.";
    };
}
