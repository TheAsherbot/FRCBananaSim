/**
 * @file MatchRecorderApp.cpp
 * @brief MatchRecorder desktop application implementation (BananaSimRecorder P3).
 */

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <shlobj.h>
#endif

#include "MatchRecorderApp.h"

#include "Field/FieldLoader.h"
#include "Recording/RecordingStore.h"
#include "Renderer/Scene/FieldVisualBuilder.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#include <GLFW/glfw3.h>
#include <glm/gtc/quaternion.hpp>
#include <imgui.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <set>

namespace FRCBananaSim::Tools::MatchRecorder
{
    namespace
    {
        std::string ResolveSettingsFilePath()
        {
            std::error_code ec;
            for (const char* p : {
                "FRCBananaSim/Resources/Config/match_recorder_settings.json",
                "../FRCBananaSim/Resources/Config/match_recorder_settings.json",
                "../../FRCBananaSim/Resources/Config/match_recorder_settings.json" })
            {
                std::filesystem::path fp(p);
                if (std::filesystem::exists(fp.parent_path(), ec))
                {
                    return fp.generic_string();
                }
            }
            return "match_recorder_settings.json";
        }

        std::string ResolveDefaultMaterialsPath()
        {
            std::error_code ec;
            for (const char* p : {
                "FRCBananaSim/Resources/Config/materials.json",
                "../FRCBananaSim/Resources/Config/materials.json",
                "../../FRCBananaSim/Resources/Config/materials.json",
                "Resources/Config/materials.json" })
            {
                if (std::filesystem::exists(p, ec))
                {
                    return std::string(p);
                }
            }
            return {};
        }

        double ReadFrameChannel(
            const Recording::Frame& frame,
            const Recording::RecordingSchema& schema,
            const std::string& mech,
            const std::string& key,
            double fallback = std::numeric_limits<double>::quiet_NaN())
        {
            const int idx = schema.ChannelIndex(mech, key);
            if (idx < 0 || static_cast<size_t>(idx) >= frame.values.size()) return fallback;
            const float v = frame.values[static_cast<size_t>(idx)];
            return std::isfinite(v) ? static_cast<double>(v) : fallback;
        }

        Recording::Frame SampleRecordingAtTime(const Recording::Recording& rec, double relTimeS)
        {
            if (rec.frames.empty()) return {};
            if (rec.frames.size() == 1) return rec.frames.front();
            const double targetAbs = rec.frames.front().fpgaTimeS + relTimeS;
            if (targetAbs <= rec.frames.front().fpgaTimeS) return rec.frames.front();
            if (targetAbs >= rec.frames.back().fpgaTimeS) return rec.frames.back();

            auto it = std::lower_bound(
                rec.frames.begin(), rec.frames.end(), targetAbs,
                [](const Recording::Frame& f, double t) { return f.fpgaTimeS < t; });
            if (it == rec.frames.begin()) return rec.frames.front();
            if (it == rec.frames.end()) return rec.frames.back();
            const auto& b = *it;
            const auto& a = *(it - 1);
            const double dt = std::max(1e-9, b.fpgaTimeS - a.fpgaTimeS);
            const double alpha = std::clamp((targetAbs - a.fpgaTimeS) / dt, 0.0, 1.0);
            Recording::Frame out = a;
            out.fpgaTimeS = a.fpgaTimeS + alpha * (b.fpgaTimeS - a.fpgaTimeS);
            const size_t n = std::min(a.values.size(), b.values.size());
            out.values.resize(n);
            for (size_t i = 0; i < n; ++i)
            {
                if (std::isfinite(a.values[i]) && std::isfinite(b.values[i]))
                {
                    out.values[i] = static_cast<float>(a.values[i] + alpha * (b.values[i] - a.values[i]));
                }
                else
                {
                    out.values[i] = a.values[i];
                }
            }
            return out;
        }

#ifdef _WIN32
        int CALLBACK BrowseFolderCallback(HWND hwnd, UINT uMsg, LPARAM, LPARAM lpData)
        {
            if (uMsg == BFFM_INITIALIZED && lpData != 0)
            {
                SendMessageA(hwnd, BFFM_SETSELECTIONA, TRUE, lpData);
            }
            return 0;
        }

        std::string ShowBrowseFolderDialog(const char* title, const std::string& defaultDir)
        {
            std::string result;
            BROWSEINFOA bi{};
            bi.lpszTitle = title;
            bi.ulFlags = BIF_RETURNONLYFSDIRS | BIF_NEWDIALOGSTYLE;
            std::error_code ec;
            if (!defaultDir.empty() && std::filesystem::exists(defaultDir, ec))
            {
                bi.lpfn = BrowseFolderCallback;
                bi.lParam = reinterpret_cast<LPARAM>(defaultDir.c_str());
            }
            LPITEMIDLIST pidl = SHBrowseForFolderA(&bi);
            if (pidl != nullptr)
            {
                char path[MAX_PATH]{};
                if (SHGetPathFromIDListA(pidl, path))
                {
                    result = path;
                }
                CoTaskMemFree(pidl);
            }
            return result;
        }
#endif
    } // namespace

    MatchRecorderApp::MatchRecorderApp()
    {
        RefreshRobotPresets();
        RefreshAvailableFieldPacks();
        LoadSettings();
    }

    MatchRecorderApp::~MatchRecorderApp()
    {
        Shutdown();
    }

    bool MatchRecorderApp::Initialize()
    {
        EnsureRenderer();
        bool loaded = false;
        std::error_code ec;
        for (const auto& dir : m_recentRobots)
        {
            if (std::filesystem::exists(dir, ec) && LoadRobotDirectory(dir))
            {
                loaded = true;
                break;
            }
        }
        if (!loaded && !m_robotPresetDirs.empty())
        {
            LoadRobotDirectory(m_robotPresetDirs.front());
        }
        RefreshSavedRecordings();
        return true;
    }

    void MatchRecorderApp::Shutdown()
    {
        if (m_session.HasOpenRecording())
        {
            m_session.FinalizeNow("app-shutdown");
        }
        Recording::FinishedMatchRecording done;
        while (m_session.TakeFinished(done))
        {
            SaveFinishedRecording(done);
        }
        m_streamClient.Disconnect();
        m_puppet.Teardown();
        m_renderSystem.reset();
        m_scene.reset();
        m_renderer.reset();
    }

    void MatchRecorderApp::EnsureRenderer()
    {
        if (m_renderer) return;
        if (!glfwGetCurrentContext()) return;
        Renderer::ExternalContext ext;
        ext.window = glfwGetCurrentContext();
        auto r = std::make_unique<Renderer::Renderer>(ext);
        if (r->IsValid())
        {
            m_renderer = std::move(r);
            RebuildScene();
        }
    }

    void MatchRecorderApp::RefreshRobotPresets()
    {
        m_robotPresetDirs.clear();
        std::error_code ec;
        for (const char* root : {
            "FRCBananaSim/Resources/Robots",
            "Resources/Robots",
            "../FRCBananaSim/Resources/Robots" })
        {
            if (!std::filesystem::exists(root, ec)) continue;
            for (const auto& entry : std::filesystem::directory_iterator(root, ec))
            {
                if (entry.is_directory() &&
                    (std::filesystem::exists(entry.path() / "sidecar.json", ec) ||
                     std::filesystem::exists(entry.path() / "manifest.json", ec)))
                {
                    m_robotPresetDirs.push_back(entry.path().generic_string());
                }
            }
            if (!m_robotPresetDirs.empty()) break;
        }
        std::sort(m_robotPresetDirs.begin(), m_robotPresetDirs.end());
    }

    void MatchRecorderApp::RefreshAvailableFieldPacks()
    {
        m_availableFieldPacks.clear();
        m_fieldPackDirs.clear();
        std::set<std::string> seen;
        for (const char* root : {
            "FRCBananaSim/Resources",
            "Resources",
            "../FRCBananaSim/Resources",
            "../../FRCBananaSim/Resources" })
        {
            for (const auto& name : Field::ListFieldPacks(root))
            {
                if (seen.insert(name).second)
                {
                    m_availableFieldPacks.push_back(name);
                    m_fieldPackDirs.push_back(std::filesystem::path(root) / "Fields" / name);
                }
            }
        }
    }

    void MatchRecorderApp::LoadSettings()
    {
        m_recentRobots.clear();
        std::ifstream f(ResolveSettingsFilePath());
        if (!f.is_open()) return;
        try
        {
            nlohmann::json j;
            f >> j;
            if (j.contains("matchRecorderRecentFolders") && j["matchRecorderRecentFolders"].is_array())
            {
                for (const auto& item : j["matchRecorderRecentFolders"])
                {
                    if (item.is_string()) m_recentRobots.push_back(item.get<std::string>());
                }
            }
            if (j.contains("robotFieldPacks") && j["robotFieldPacks"].is_object())
            {
                for (auto it = j["robotFieldPacks"].begin(); it != j["robotFieldPacks"].end(); ++it)
                {
                    if (it.value().is_string())
                    {
                        m_robotFieldPacks[it.key()] = it.value().get<std::string>();
                    }
                }
            }
            if (j.contains("lastHost") && j["lastHost"].is_string())
            {
                std::snprintf(m_hostBuf, sizeof(m_hostBuf), "%s", j["lastHost"].get<std::string>().c_str());
            }
            if (j.contains("lastTeam") && j["lastTeam"].is_number_integer())
            {
                m_teamNumber = j["lastTeam"].get<int>();
            }
            if (j.contains("connectByTeam") && j["connectByTeam"].is_boolean())
            {
                m_connectByTeam = j["connectByTeam"].get<bool>();
            }
        }
        catch (...) {}
    }

    void MatchRecorderApp::SaveSettings()
    {
        const std::string path = ResolveSettingsFilePath();
        nlohmann::json j = nlohmann::json::object();
        {
            std::ifstream f(path);
            if (f.is_open())
            {
                try { f >> j; } catch (...) { j = nlohmann::json::object(); }
            }
        }
        j["matchRecorderRecentFolders"] = m_recentRobots;
        nlohmann::json fpObj = nlohmann::json::object();
        for (const auto& [robKey, pack] : m_robotFieldPacks)
        {
            fpObj[robKey] = pack;
        }
        j["robotFieldPacks"] = fpObj;
        j["lastHost"] = std::string(m_hostBuf);
        j["lastTeam"] = m_teamNumber;
        j["connectByTeam"] = m_connectByTeam;
        std::ofstream out(path, std::ios::trunc);
        if (out.is_open())
        {
            out << j.dump(2) << "\n";
        }
    }

    void MatchRecorderApp::RecordRecentRobot(const std::string& dir)
    {
        if (dir.empty()) return;
        m_recentRobots.erase(std::remove(m_recentRobots.begin(), m_recentRobots.end(), dir), m_recentRobots.end());
        m_recentRobots.insert(m_recentRobots.begin(), dir);
        if (m_recentRobots.size() > 6) m_recentRobots.resize(6);
        SaveSettings();
    }

    bool MatchRecorderApp::LoadRobotDirectory(const std::string& robotDir, std::string* outError)
    {
        Robot::Schema::RobotSchemaLoader loader;
        Robot::Schema::RobotManifest man;
        Robot::Schema::RobotSidecar side;
        Robot::Schema::MaterialLibrary mats;

        std::error_code ec;
        const std::filesystem::path dir(robotDir);
        const std::string defMat = ResolveDefaultMaterialsPath();
        if (!defMat.empty()) mats.LoadFromFile(defMat);
        if (std::filesystem::exists(dir / "materials.json", ec))
        {
            mats.LoadFromFile((dir / "materials.json").string());
        }
        if (std::filesystem::exists(dir / "manifest.json", ec))
        {
            if (!loader.LoadManifestFromFile((dir / "manifest.json").string()))
            {
                const std::string err = loader.HasErrors() ? loader.GetErrors().front() : "Unknown manifest error";
                if (outError) *outError = err;
                m_statusBanner = "Failed to load manifest.json: " + err;
                return false;
            }
            man = loader.GetManifest();
        }
        if (std::filesystem::exists(dir / "sidecar.json", ec))
        {
            if (!loader.LoadSidecarFromFile((dir / "sidecar.json").string()))
            {
                const std::string err = loader.HasErrors() ? loader.GetErrors().front() : "Unknown sidecar error";
                if (outError) *outError = err;
                m_statusBanner = "Failed to load sidecar.json: " + err;
                return false;
            }
            side = loader.GetSidecar();
        }

        m_manifest = std::move(man);
        m_sidecar = std::move(side);
        m_materials = std::move(mats);
        m_hasRobot = true;
        std::snprintf(m_robotDirBuf, sizeof(m_robotDirBuf), "%s", robotDir.c_str());
        RecordRecentRobot(robotDir);

        const std::string key = std::filesystem::path(robotDir).lexically_normal().generic_string();
        auto fpit = m_robotFieldPacks.find(key);
        if (fpit != m_robotFieldPacks.end())
        {
            SelectFieldPack(fpit->second, false);
        }
        else if (!m_availableFieldPacks.empty() && !m_hasFieldManifest)
        {
            SelectFieldPack(m_availableFieldPacks.front(), false);
        }

        RebuildScene();
        m_session.SetRecordingMeta(m_robotDirBuf, m_selectedFieldPack);
        RefreshSavedRecordings();
        m_statusBanner = "Loaded robot '" + (m_manifest.robotName.empty() ? robotDir : m_manifest.robotName) + "'.";
        return true;
    }

    bool MatchRecorderApp::SelectFieldPack(const std::string& packName, bool persistForRobot)
    {
        m_selectedFieldPack = packName;
        m_hasFieldManifest = false;
        m_fieldManifest = Field::FieldManifest{};
        m_fieldPackDir.clear();

        if (!packName.empty())
        {
            std::filesystem::path foundDir;
            for (size_t i = 0; i < m_availableFieldPacks.size(); ++i)
            {
                if (m_availableFieldPacks[i] == packName)
                {
                    foundDir = m_fieldPackDirs[i];
                    break;
                }
            }
            if (foundDir.empty())
            {
                for (const char* root : {
                    "FRCBananaSim/Resources",
                    "Resources",
                    "../FRCBananaSim/Resources",
                    "../../FRCBananaSim/Resources" })
                {
                    if (auto p = Field::DiscoverFieldPack(packName, root))
                    {
                        foundDir = *p;
                        break;
                    }
                }
            }
            if (!foundDir.empty())
            {
                std::string err;
                if (Field::LoadFieldManifest((foundDir / "field.json").string(), m_fieldManifest, err))
                {
                    m_hasFieldManifest = true;
                    m_fieldPackDir = foundDir;
                }
            }
        }

        if (persistForRobot && m_hasRobot)
        {
            const std::string key = std::filesystem::path(m_robotDirBuf).lexically_normal().generic_string();
            m_robotFieldPacks[key] = m_selectedFieldPack;
            SaveSettings();
        }

        m_puppet.SetFieldDimensions(m_hasFieldManifest, m_fieldManifest.fieldLengthM, m_fieldManifest.fieldWidthM);
        if (m_renderer && m_scene)
        {
            if (m_hasFieldManifest)
            {
                Renderer::BuildFieldVisuals(
                    *m_scene, *m_renderer, m_fieldManifest, m_fieldPackDir,
                    false, m_fieldEntities, m_fieldHasGlb, m_fieldIndicators);
            }
            else
            {
                for (auto e : m_fieldEntities)
                    if (e != Core::ECS::Core::invalidEntity && m_scene->IsEntityValid(e))
                        m_scene->DestroyEntity(e);
                m_fieldEntities.clear();
                m_fieldIndicators.clear();
                m_fieldHasGlb = false;
            }
            m_renderer->SetActiveAssetKeys(m_selectedFieldPack, m_manifest.robotName);
        }
        m_session.SetRecordingMeta(m_robotDirBuf, m_selectedFieldPack);
        return true;
    }

    void MatchRecorderApp::RebuildScene()
    {
        m_puppet.Teardown();
        m_renderSystem.reset();
        m_fieldEntities.clear();
        m_fieldIndicators.clear();
        m_fieldHasGlb = false;

        m_scene = std::make_unique<Core::ECS::Core::Scene>();
        if (m_renderer)
        {
            m_renderSystem = std::make_unique<Renderer::Systems::RenderSystem>(*m_scene, *m_renderer);
            m_renderSystem->SetExtraTriangles(&m_trailTriangles);
        }
        if (m_hasRobot)
        {
            std::string err;
            m_puppet.Build(*m_scene, m_manifest, m_sidecar, m_materials,
                           std::filesystem::path(m_robotDirBuf),
                           m_showCadMeshes, m_showBumpers, &err);
            m_puppet.SetFieldDimensions(m_hasFieldManifest, m_fieldManifest.fieldLengthM, m_fieldManifest.fieldWidthM);
        }
        if (m_renderer && m_hasFieldManifest)
        {
            Renderer::BuildFieldVisuals(
                *m_scene, *m_renderer, m_fieldManifest, m_fieldPackDir,
                false, m_fieldEntities, m_fieldHasGlb, m_fieldIndicators);
            m_renderer->SetActiveAssetKeys(m_selectedFieldPack, m_manifest.robotName);
        }
    }

    std::filesystem::path MatchRecorderApp::MatchRecordingsRoot() const
    {
        if (m_hasRobot && m_robotDirBuf[0] != '\0')
        {
            return std::filesystem::path(m_robotDirBuf) / "match_recordings";
        }
        return std::filesystem::path("match_recordings");
    }

    void MatchRecorderApp::RefreshSavedRecordings()
    {
        m_savedRecordings.clear();
        std::error_code ec;
        const auto root = MatchRecordingsRoot();
        if (!std::filesystem::exists(root, ec)) return;

        for (const auto& entry : std::filesystem::directory_iterator(root, ec))
        {
            if (!entry.is_directory()) continue;
            if (!std::filesystem::exists(entry.path() / "recording.json", ec)) continue;
            SavedMatchEntry item;
            item.folderName = entry.path().filename().generic_string();
            item.dirPath = entry.path().generic_string();
            item.label = item.folderName;
            try
            {
                std::ifstream f(entry.path() / "recording.json");
                if (f.is_open())
                {
                    nlohmann::json j;
                    f >> j;
                    if (j.contains("label") && j["label"].is_string()) item.label = j["label"].get<std::string>();
                    if (j.contains("recordedAtUtc") && j["recordedAtUtc"].is_string()) item.recordedAtUtc = j["recordedAtUtc"].get<std::string>();
                    if (j.contains("frameCount") && j["frameCount"].is_number_unsigned()) item.frameCount = j["frameCount"].get<size_t>();
                    if (j.contains("durationS") && j["durationS"].is_number()) item.durationS = j["durationS"].get<double>();
                }
            }
            catch (...) {}
            m_savedRecordings.push_back(std::move(item));
        }
        std::sort(m_savedRecordings.begin(), m_savedRecordings.end(),
            [](const SavedMatchEntry& a, const SavedMatchEntry& b) { return a.folderName > b.folderName; });
    }

    void MatchRecorderApp::SaveFinishedRecording(const Recording::FinishedMatchRecording& done)
    {
        if (done.recording.frames.empty()) return;
        const std::filesystem::path dir = MatchRecordingsRoot() / done.folderName;
        std::string err;
        if (Recording::SaveRecording(dir.string(), done.recording, &err))
        {
            m_statusBanner = "Saved match recording '" + done.folderName + "' (" +
                             std::to_string(done.recording.frames.size()) + " frames).";
            RefreshSavedRecordings();
        }
        else
        {
            m_statusBanner = "Failed to save recording '" + done.folderName + "': " + err;
        }
    }

    bool MatchRecorderApp::OpenPlaybackRecording(const std::string& dirPath, std::string* outError)
    {
        Recording::Recording rec;
        std::string err;
        if (!Recording::LoadRecording(dirPath, rec, &err))
        {
            if (outError) *outError = err;
            m_statusBanner = "Failed to load recording: " + err;
            return false;
        }
        m_playbackRec = std::move(rec);
        m_playbackDir = dirPath;
        m_hasPlayback = true;
        m_playbackTimeS = 0.0;
        m_playbackPlaying = false;
        m_playbackDurationS = (m_playbackRec.frames.size() >= 2)
            ? std::max(0.0, m_playbackRec.frames.back().fpgaTimeS - m_playbackRec.frames.front().fpgaTimeS)
            : 0.0;

        m_playbackTrailNwu.clear();
        m_odomHasPrev = false;
        for (const auto& f : m_playbackRec.frames)
        {
            const auto p = ResolvePoseForFrame(f, m_playbackRec.schema, true);
            if (m_playbackTrailNwu.empty() || glm::length(p.posNwu - m_playbackTrailNwu.back()) > 0.05)
            {
                m_playbackTrailNwu.push_back(p.posNwu);
            }
        }
        m_viewMode = ViewMode::Playback;
        m_statusBanner = "Opened playback: " + m_playbackRec.label + " (" +
                         std::to_string(m_playbackRec.frames.size()) + " frames).";
        return true;
    }

    void MatchRecorderApp::UpdateOdometryFromFrame(
        const Recording::Frame& frame,
        const Recording::RecordingSchema& schema)
    {
        std::string swerveName;
        for (const auto& m : schema.mechanisms)
        {
            if (m.kind == "swerve") { swerveName = m.name; break; }
        }
        if (swerveName.empty()) return;

        static constexpr const char* kMods[4] = { "FL", "FR", "BL", "BR" };
        std::array<double, 4> driveRad{};
        std::array<double, 4> steerRad{};
        for (int i = 0; i < 4; ++i)
        {
            const double d = ReadFrameChannel(frame, schema, swerveName, std::string(kMods[i]) + ".drive.pos");
            const double s = ReadFrameChannel(frame, schema, swerveName, std::string(kMods[i]) + ".steer.pos");
            if (!std::isfinite(d) || !std::isfinite(s)) return;
            driveRad[i] = d;
            steerRad[i] = s;
        }
        const double gyro = ReadFrameChannel(frame, schema, swerveName, "gyroYaw");
        if (!m_odomHasPrev)
        {
            m_odomX = static_cast<double>(m_spawnPoseX);
            m_odomY = static_cast<double>(m_spawnPoseY);
            m_odomYaw = std::isfinite(gyro) ? gyro : glm::radians(static_cast<double>(m_spawnPoseYawDeg));
            m_odomPrevDriveRad = driveRad;
            m_odomHasPrev = true;
            return;
        }

        const double wheelR = (m_sidecar.swerve.wheelRadiusM > 0.0) ? m_sidecar.swerve.wheelRadiusM : 0.0508;
        double vxRob = 0.0;
        double vyRob = 0.0;
        for (int i = 0; i < 4; ++i)
        {
            const double ds = (driveRad[i] - m_odomPrevDriveRad[i]) * wheelR;
            vxRob += ds * std::cos(steerRad[i]);
            vyRob += ds * std::sin(steerRad[i]);
        }
        vxRob *= 0.25;
        vyRob *= 0.25;
        m_odomPrevDriveRad = driveRad;

        if (std::isfinite(gyro)) m_odomYaw = gyro;
        const double c = std::cos(m_odomYaw);
        const double s = std::sin(m_odomYaw);
        m_odomX += vxRob * c - vyRob * s;
        m_odomY += vxRob * s + vyRob * c;
    }

    MatchRecorderApp::ResolvedPose MatchRecorderApp::ResolvePoseForFrame(
        const Recording::Frame& frame,
        const Recording::RecordingSchema& schema,
        bool updateOdometry)
    {
        if (updateOdometry) UpdateOdometryFromFrame(frame, schema);

        ResolvedPose out;
        out.posNwu = glm::dvec3(static_cast<double>(m_spawnPoseX), static_cast<double>(m_spawnPoseY), 0.0);
        out.yawRad = glm::radians(static_cast<double>(m_spawnPoseYawDeg));

        const double px = ReadFrameChannel(frame, schema, "Pose", "x");
        const double py = ReadFrameChannel(frame, schema, "Pose", "y");
        const double pz = ReadFrameChannel(frame, schema, "Pose", "z", 0.0);
        const double pyaw = ReadFrameChannel(frame, schema, "Pose", "yaw", 0.0);
        if (std::isfinite(px) && std::isfinite(py))
        {
            out.posNwu = glm::dvec3(px, py, std::isfinite(pz) ? pz : 0.0);
            out.yawRad = std::isfinite(pyaw) ? pyaw : 0.0;
            out.sourceLabel = "poseSource";
            return out;
        }

        for (const auto& mech : schema.mechanisms)
        {
            if (mech.kind != "limelight" && mech.name.rfind("limelight", 0) != 0) continue;
            const double lx = ReadFrameChannel(frame, schema, mech.name, "botpose_x",
                              ReadFrameChannel(frame, schema, mech.name, "x"));
            const double ly = ReadFrameChannel(frame, schema, mech.name, "botpose_y",
                              ReadFrameChannel(frame, schema, mech.name, "y"));
            const double lyaw = ReadFrameChannel(frame, schema, mech.name, "botpose_yaw",
                                ReadFrameChannel(frame, schema, mech.name, "yaw", 0.0));
            if (std::isfinite(lx) && std::isfinite(ly))
            {
                out.posNwu = glm::dvec3(lx, ly, 0.0);
                out.yawRad = std::isfinite(lyaw) ? lyaw : 0.0;
                out.sourceLabel = "Limelight";
                return out;
            }
        }

        if (m_odomHasPrev)
        {
            out.posNwu = glm::dvec3(m_odomX, m_odomY, 0.0);
            out.yawRad = m_odomYaw;
            out.sourceLabel = "Swerve Odom";
        }
        return out;
    }

    void MatchRecorderApp::BuildPoseTrailTriangles(const std::vector<glm::dvec3>& trailNwu)
    {
        m_trailTriangles.clear();
        if (!m_showPoseTrail || trailNwu.size() < 2) return;

        Renderer::SceneTriangleBatch batch;
        batch.color = glm::vec3(0.25f, 0.85f, 1.0f);
        auto toEng = [&](const glm::dvec3& p)
        {
            const glm::dvec3 e = m_hasFieldManifest
                ? Field::FieldCoords::WpiNwuToEngine(p, m_fieldManifest.fieldLengthM, m_fieldManifest.fieldWidthM)
                : Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(p);
            return glm::vec3(static_cast<float>(e.x), 0.03f, static_cast<float>(e.z));
        };
        constexpr float kHalfWidth = 0.04f;
        for (size_t i = 1; i < trailNwu.size(); ++i)
        {
            const glm::vec3 a = toEng(trailNwu[i - 1]);
            const glm::vec3 b = toEng(trailNwu[i]);
            glm::vec3 dir = b - a;
            dir.y = 0.0f;
            const float len = glm::length(dir);
            if (len < 1e-4f) continue;
            dir /= len;
            const glm::vec3 perp(-dir.z * kHalfWidth, 0.0f, dir.x * kHalfWidth);
            batch.positions.push_back(a - perp);
            batch.positions.push_back(a + perp);
            batch.positions.push_back(b + perp);
            batch.positions.push_back(a - perp);
            batch.positions.push_back(b + perp);
            batch.positions.push_back(b - perp);
        }
        if (!batch.positions.empty()) m_trailTriangles.push_back(std::move(batch));
    }

    void MatchRecorderApp::Tick(double dt)
    {
        m_elapsedS += dt;
        m_streamClient.Poll();

        const auto state = m_streamClient.GetState();
        const auto schema = m_streamClient.GetSchema();
        if (m_streamClient.HasSchema())
        {
            if (schema.hash != m_liveSchemaHash)
            {
                m_liveSchemaHash = schema.hash;
                m_liveWindowFrames.clear();
                m_livePoseTrailNwu.clear();
                m_hasLatestLiveFrame = false;
                m_odomHasPrev = false;
            }
            m_session.SetSchema(schema);
            m_session.SetClockOffset(m_streamClient.GetClockOffsetS());
        }

        auto drained = m_streamClient.DrainFrames();
        if (!drained.empty())
        {
            for (const auto& f : drained)
            {
                m_latestLiveFrame = f;
                m_hasLatestLiveFrame = true;
                m_liveWindowFrames.push_back(f);
                if (m_streamClient.HasSchema())
                {
                    const auto p = ResolvePoseForFrame(f, schema, m_viewMode == ViewMode::Live);
                    if (m_livePoseTrailNwu.empty() || glm::length(p.posNwu - m_livePoseTrailNwu.back()) > 0.06)
                    {
                        m_livePoseTrailNwu.push_back(p.posNwu);
                        if (m_livePoseTrailNwu.size() > 600)
                        {
                            m_livePoseTrailNwu.erase(m_livePoseTrailNwu.begin());
                        }
                    }
                }
            }
            if (m_liveWindowFrames.size() > 4000)
            {
                m_liveWindowFrames.erase(
                    m_liveWindowFrames.begin(),
                    m_liveWindowFrames.begin() + static_cast<std::ptrdiff_t>(m_liveWindowFrames.size() - 4000));
            }
        }

        Recording::MatchContext match;
        match.event = state.fmsEvent;
        match.matchType = state.fmsMatchType;
        match.matchNumber = state.fmsMatchNumber;
        match.alliance = state.fmsAlliance;

        m_session.Update(m_elapsedS, m_recordButtonOn, m_streamClient.IsRobotAlive(), drained, match);
        if (!state.events.empty()) m_session.AddEvents(state.events);

        const auto backfillReqs = m_session.TakeBackfillRequests();
        if (!backfillReqs.empty())
        {
            m_streamClient.RequestRollingBackfill(backfillReqs);
        }

        Recording::FinishedMatchRecording done;
        while (m_session.TakeFinished(done))
        {
            SaveFinishedRecording(done);
        }

        if (m_viewMode == ViewMode::Playback && m_hasPlayback && m_playbackPlaying)
        {
            m_playbackTimeS += dt * static_cast<double>(m_playbackSpeed);
            if (m_playbackTimeS >= m_playbackDurationS)
            {
                m_playbackTimeS = m_playbackDurationS;
                m_playbackPlaying = false;
            }
        }
    }

    void MatchRecorderApp::RenderStatusBar()
    {
        const auto st = m_streamClient.GetState();
        const bool alive = m_streamClient.IsRobotAlive();

        ImGui::BeginChild("##StatusBar", ImVec2(0.0f, 36.0f), true, ImGuiWindowFlags_NoScrollbar);
        if (m_session.IsGateOpen() && m_session.HasOpenRecording())
        {
            ImGui::TextColored(ImVec4(1.0f, 0.28f, 0.28f, 1.0f), "[REC %zu frames]", m_session.Current().frames.size());
        }
        else if (m_recordButtonOn)
        {
            ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.25f, 1.0f), "[ARMED: waiting for robot]");
        }
        else
        {
            ImGui::TextDisabled("[IDLE]");
        }
        ImGui::SameLine();
        ImGui::Text("| Link: %s", alive ? "ALIVE" : (m_streamClient.IsConnected() ? "NO HEARTBEAT" : "DISCONNECTED"));
        ImGui::SameLine();
        ImGui::Text("| Mode: %s (%s)", st.mode.empty() ? "--" : st.mode.c_str(), st.enabled ? "ENABLED" : "DISABLED");
        if (!st.fmsEvent.empty() || st.fmsMatchNumber > 0)
        {
            ImGui::SameLine();
            ImGui::Text("| FMS: %s %s #%d (%s)", st.fmsEvent.c_str(), st.fmsMatchType.c_str(),
                        st.fmsMatchNumber, st.fmsAlliance.c_str());
        }
        if (m_hasLatestLiveFrame && m_latestLiveFrame.matchTimeS >= 0.0f)
        {
            ImGui::SameLine();
            ImGui::Text("| T=%.1fs", static_cast<double>(m_latestLiveFrame.matchTimeS));
        }
        if (m_hasLatestLiveFrame && m_streamClient.HasSchema())
        {
            const double vbat = ReadFrameChannel(m_latestLiveFrame, m_streamClient.GetSchema(), "Battery", "vbat");
            if (std::isfinite(vbat))
            {
                ImGui::SameLine();
                ImGui::Text("| Vbat: %.2f V", vbat);
            }
        }
        ImGui::SameLine();
        ImGui::TextDisabled("| %s", m_statusBanner.c_str());
        ImGui::EndChild();
    }

    void MatchRecorderApp::RenderLeftPanel(float width, float height)
    {
        ImGui::BeginChild("##LeftPanel", ImVec2(width, height), true);

        if (ImGui::CollapsingHeader("Connection & Record", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::Checkbox("Connect by Team #", &m_connectByTeam);
            if (m_connectByTeam)
            {
                ImGui::InputInt("Team #", &m_teamNumber);
            }
            else
            {
                ImGui::InputText("Host", m_hostBuf, sizeof(m_hostBuf));
            }
            if (!m_streamClient.IsConnected())
            {
                if (ImGui::Button("Connect", ImVec2(-1.0f, 0.0f)))
                {
                    SaveSettings();
                    if (m_connectByTeam && m_teamNumber > 0)
                        m_streamClient.ConnectToTeam(static_cast<unsigned int>(m_teamNumber));
                    else
                        m_streamClient.ConnectToHost(m_hostBuf);
                }
            }
            else
            {
                if (ImGui::Button("Disconnect", ImVec2(-1.0f, 0.0f)))
                {
                    m_streamClient.Disconnect();
                }
            }

            ImGui::Spacing();
            const ImVec4 btnCol = m_recordButtonOn
                ? ImVec4(0.78f, 0.16f, 0.16f, 1.0f)
                : ImVec4(0.18f, 0.45f, 0.24f, 1.0f);
            ImGui::PushStyleColor(ImGuiCol_Button, btnCol);
            if (ImGui::Button(m_recordButtonOn ? "Stop Recording" : "Record", ImVec2(-1.0f, 34.0f)))
            {
                m_recordButtonOn = !m_recordButtonOn;
                if (!m_recordButtonOn && m_session.HasOpenRecording())
                {
                    // Closing button keeps short-pause semantics; Split Now forces immediate save.
                }
            }
            ImGui::PopStyleColor();
            if (m_session.HasOpenRecording())
            {
                ImGui::TextWrapped("Active: %s (%zu frames, %zu gaps, %zu pending backfill)",
                                   m_session.CurrentFolderName().c_str(),
                                   m_session.Current().frames.size(),
                                   m_session.Current().gaps.size(),
                                   m_session.PendingBackfillSeqCount());
                if (ImGui::Button("Save & Split Now", ImVec2(-1.0f, 0.0f)))
                {
                    m_session.FinalizeNow("user-split");
                    m_session.ResetSeries();
                }
            }
        }

        if (ImGui::CollapsingHeader("Robot & Field", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::TextWrapped("Robot: %s", m_hasRobot ? m_robotDirBuf : "(none)");
#ifdef _WIN32
            if (ImGui::Button("Browse Robot Folder...", ImVec2(-1.0f, 0.0f)))
            {
                const std::string picked = ShowBrowseFolderDialog("Select Robot Folder", m_robotDirBuf);
                if (!picked.empty()) LoadRobotDirectory(picked);
            }
#endif
            if (!m_robotPresetDirs.empty())
            {
                if (ImGui::BeginCombo("Preset Robot", m_manifest.robotName.empty() ? "Select..." : m_manifest.robotName.c_str()))
                {
                    for (const auto& dir : m_robotPresetDirs)
                    {
                        const bool sel = (dir == m_robotDirBuf);
                        if (ImGui::Selectable(std::filesystem::path(dir).filename().string().c_str(), sel))
                        {
                            LoadRobotDirectory(dir);
                        }
                    }
                    ImGui::EndCombo();
                }
            }
            if (ImGui::BeginCombo("Field Pack", m_selectedFieldPack.empty() ? "(None / Grid)" : m_selectedFieldPack.c_str()))
            {
                if (ImGui::Selectable("(None / Grid)", m_selectedFieldPack.empty()))
                {
                    SelectFieldPack("", true);
                }
                for (const auto& pack : m_availableFieldPacks)
                {
                    if (ImGui::Selectable(pack.c_str(), pack == m_selectedFieldPack))
                    {
                        SelectFieldPack(pack, true);
                    }
                }
                ImGui::EndCombo();
            }
            ImGui::Checkbox("Pose Trail", &m_showPoseTrail);
            ImGui::SameLine();
            ImGui::Checkbox("Grid", &m_showGrid);
            ImGui::Checkbox("Shadows", &m_shadowsEnabled);
        }

        if (ImGui::CollapsingHeader("Match Recordings", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (ImGui::SmallButton("Live View")) m_viewMode = ViewMode::Live;
            ImGui::SameLine();
            if (ImGui::SmallButton("Refresh")) RefreshSavedRecordings();
#ifdef _WIN32
            ImGui::SameLine();
            if (ImGui::SmallButton("Open Folder..."))
            {
                const std::string picked = ShowBrowseFolderDialog(
                    "Select Recording Folder (containing recording.json)",
                    MatchRecordingsRoot().string());
                if (!picked.empty()) OpenPlaybackRecording(picked);
            }
#endif
            ImGui::BeginChild("##SavedList", ImVec2(0.0f, 0.0f), false);
            for (const auto& item : m_savedRecordings)
            {
                const bool sel = (m_viewMode == ViewMode::Playback && m_playbackDir == item.dirPath);
                char buf[160];
                std::snprintf(buf, sizeof(buf), "%s (%zu f, %.1fs)",
                              item.folderName.c_str(), item.frameCount, item.durationS);
                if (ImGui::Selectable(buf, sel))
                {
                    OpenPlaybackRecording(item.dirPath);
                }
            }
            ImGui::EndChild();
        }

        ImGui::EndChild();
    }

    void MatchRecorderApp::RenderCenterArea(float width, float height)
    {
        ImGui::BeginChild("##CenterView", ImVec2(width, height), true, ImGuiWindowFlags_NoScrollbar);

        // Camera & mode bar
        if (ImGui::SmallButton("Follow")) m_cam.ApplyPreset(Renderer::ViewportCameraPreset::FollowRobot, m_puppet.GetChassisWorldPosEngine());
        ImGui::SameLine();
        if (ImGui::SmallButton("Field")) m_cam.ApplyPreset(Renderer::ViewportCameraPreset::FieldOverview, m_puppet.GetChassisWorldPosEngine());
        ImGui::SameLine();
        if (ImGui::SmallButton("DS Blue")) m_cam.ApplyPreset(Renderer::ViewportCameraPreset::DriverStationBlue, m_puppet.GetChassisWorldPosEngine());
        ImGui::SameLine();
        if (ImGui::SmallButton("DS Red")) m_cam.ApplyPreset(Renderer::ViewportCameraPreset::DriverStationRed, m_puppet.GetChassisWorldPosEngine());

        ResolvedPose pose;
        if (m_viewMode == ViewMode::Playback && m_hasPlayback && !m_playbackRec.frames.empty())
        {
            const Recording::Frame f = SampleRecordingAtTime(m_playbackRec, m_playbackTimeS);
            pose = ResolvePoseForFrame(f, m_playbackRec.schema, false);
            m_puppet.Apply(f, m_playbackRec.schema, m_sidecar, &pose.posNwu, &pose.yawRad);
            BuildPoseTrailTriangles(m_playbackTrailNwu);
        }
        else if (m_hasLatestLiveFrame && m_streamClient.HasSchema())
        {
            const auto schema = m_streamClient.GetSchema();
            pose = ResolvePoseForFrame(m_latestLiveFrame, schema, false);
            m_puppet.Apply(m_latestLiveFrame, schema, m_sidecar, &pose.posNwu, &pose.yawRad);
            BuildPoseTrailTriangles(m_livePoseTrailNwu);
        }
        else
        {
            m_trailTriangles.clear();
        }

        ImGui::SameLine();
        ImGui::TextDisabled("| %s | Pose: %s",
                            m_viewMode == ViewMode::Playback ? "PLAYBACK" : "LIVE",
                            pose.sourceLabel.c_str());

        if (m_viewMode == ViewMode::Playback && m_hasPlayback)
        {
            if (ImGui::SmallButton(m_playbackPlaying ? "Pause" : "Play")) m_playbackPlaying = !m_playbackPlaying;
            ImGui::SameLine();
            const char* speeds[] = { "0.25x", "0.5x", "1x", "2x", "4x" };
            const float speedVals[] = { 0.25f, 0.5f, 1.0f, 2.0f, 4.0f };
            int spIdx = 2;
            for (int i = 0; i < 5; ++i) if (std::abs(m_playbackSpeed - speedVals[i]) < 0.01f) spIdx = i;
            ImGui::SetNextItemWidth(70.0f);
            if (ImGui::Combo("##PlaySpeed", &spIdx, speeds, 5)) m_playbackSpeed = speedVals[spIdx];
            ImGui::SameLine();
            float tF = static_cast<float>(m_playbackTimeS);
            ImGui::SetNextItemWidth(-1.0f);
            if (ImGui::SliderFloat("##Scrub", &tF, 0.0f, static_cast<float>(std::max(0.01, m_playbackDurationS)), "%.2f s"))
            {
                m_playbackTimeS = static_cast<double>(tF);
            }
        }

        const ImVec2 imgSz = ImGui::GetContentRegionAvail();
        const int vpW = std::max(64, static_cast<int>(imgSz.x));
        const int vpH = std::max(64, static_cast<int>(imgSz.y));
        if (m_renderer && m_renderSystem)
        {
            m_cam.UpdateFollow(m_puppet.GetChassisWorldPosEngine());
            Renderer::RenderFrameSubmission sub;
            m_renderSystem->BuildSubmission(sub);
            Renderer::ViewportOptions opt;
            opt.showGrid = m_showGrid;
            opt.shadowsEnabled = m_shadowsEnabled;
            opt.gridHalfExtentM = m_hasFieldManifest ? static_cast<float>(m_fieldManifest.fieldLengthM * 0.6) : 10.0f;
            const uint32_t tex = m_renderer->RenderViewport("match_main", m_cam.GetCamera(), sub, vpW, vpH, opt);
            if (tex != 0u)
            {
                ImGui::Image(reinterpret_cast<ImTextureID>(static_cast<uintptr_t>(tex)),
                             ImVec2(static_cast<float>(vpW), static_cast<float>(vpH)),
                             ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
                m_cam.HandleImGuiInput(ImGui::IsItemHovered());
            }
        }
        else
        {
            ImGui::TextDisabled("3D renderer unavailable.");
        }

        ImGui::EndChild();
    }

    void MatchRecorderApp::RenderBottomTabs(float height)
    {
        ImGui::BeginChild("##BottomTabs", ImVec2(0.0f, height), true);
        if (ImGui::BeginTabBar("##MatchBottomBar"))
        {
            if (ImGui::BeginTabItem("Plots"))
            {
                if (m_viewMode == ViewMode::Playback && m_hasPlayback)
                {
                    bool changed = false;
                    m_plotPanel.RenderPlots(
                        m_playbackRec.schema, m_playbackRec.frames, m_playbackRec.events,
                        /*liveRolling*/ false, &m_playbackTimeS, &changed);
                    if (changed) m_playbackPlaying = false;
                }
                else
                {
                    m_plotPanel.RenderPlots(
                        m_streamClient.GetSchema(), m_liveWindowFrames, m_session.Current().events,
                        /*liveRolling*/ true);
                }
                ImGui::EndTabItem();
            }
            if (ImGui::BeginTabItem("Mechanisms"))
            {
                if (m_viewMode == ViewMode::Playback && m_hasPlayback && !m_playbackRec.frames.empty())
                {
                    const Recording::Frame f = SampleRecordingAtTime(m_playbackRec, m_playbackTimeS);
                    m_plotPanel.RenderMechanismReadout(m_playbackRec.schema, &f);
                }
                else
                {
                    m_plotPanel.RenderMechanismReadout(
                        m_streamClient.GetSchema(),
                        m_hasLatestLiveFrame ? &m_latestLiveFrame : nullptr);
                }
                ImGui::EndTabItem();
            }
            if (m_viewMode == ViewMode::Playback && m_hasPlayback && ImGui::BeginTabItem("Events & Gaps"))
            {
                const double t0 = m_playbackRec.frames.empty() ? 0.0 : m_playbackRec.frames.front().fpgaTimeS;
                ImGui::Text("Source: %s | Finalized by: %s | Gaps: %zu | Events: %zu",
                            m_playbackRec.source.c_str(),
                            m_playbackRec.finalizedBy.c_str(),
                            m_playbackRec.gaps.size(),
                            m_playbackRec.events.size());
                ImGui::Separator();
                for (const auto& ev : m_playbackRec.events)
                {
                    const double rel = std::max(0.0, ev.fpgaTimeS - t0);
                    char label[128];
                    std::snprintf(label, sizeof(label), "[%.2f s] %s", rel, ev.text.c_str());
                    if (ImGui::SmallButton(label))
                    {
                        m_playbackTimeS = std::clamp(rel, 0.0, m_playbackDurationS);
                        m_playbackPlaying = false;
                    }
                }
                for (const auto& g : m_playbackRec.gaps)
                {
                    ImGui::TextDisabled("Gap [%u .. %u]: %s", g.fromSeq, g.toSeq, g.reason.c_str());
                }
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
        }
        ImGui::EndChild();
    }

    void MatchRecorderApp::RenderUI()
    {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(vp->WorkPos);
        ImGui::SetNextWindowSize(vp->WorkSize);
        ImGui::Begin("##MatchRecorderRoot", nullptr,
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);

        RenderStatusBar();

        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float bottomH = std::clamp(avail.y * 0.34f, 180.0f, 340.0f);
        const float topH = std::max(220.0f, avail.y - bottomH - 6.0f);
        const float leftW = std::clamp(avail.x * 0.24f, 260.0f, 340.0f);
        const float centerW = std::max(300.0f, avail.x - leftW - 8.0f);

        RenderLeftPanel(leftW, topH);
        ImGui::SameLine();
        RenderCenterArea(centerW, topH);
        RenderBottomTabs(bottomH);

        ImGui::End();
    }
}
