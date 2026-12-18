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
#include "CalibrationConfiguratorApp.h"

#include "Robot/Schema/RobotSchemaLoader.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <ctime>
#include <map>
#include <set>

namespace FRCBananaSim::Tools::CalibrationConfigurator
{
    namespace
    {
        // --------------------------------------------------------------
        // BananaSimRecorder helpers
        // --------------------------------------------------------------
        std::string SanitizeLabelForPath(const std::string& label)
        {
            std::string out;
            for (char c : label)
            {
                const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                                (c >= '0' && c <= '9') || c == '_' || c == '-';
                out += ok ? c : '_';
            }
            if (out.empty()) out = "recording";
            if (out.size() > 64) out.resize(64);
            return out;
        }

        std::string UtcCompactNow()
        {
            const std::time_t t = std::time(nullptr);
            std::tm tm{};
#ifdef _WIN32
            gmtime_s(&tm, &t);
#else
            gmtime_r(&t, &tm);
#endif
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02dZ",
                          tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                          tm.tm_hour, tm.tm_min, tm.tm_sec);
            return buf;
        }

        std::string ToLowerStr(std::string v)
        {
            for (char& c : v) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            return v;
        }

        // Mechanism family for schema-kind vs sidecar-role compatibility.
        // Report-only: a mismatch is flagged, never written anywhere.
        std::string MechanismFamily(const std::string& kindOrRole)
        {
            const std::string k = ToLowerStr(kindOrRole);
            if (k == "arm" || k == "hood" || k == "wrist" || k == "turret" || k == "four_bar")
                return "arm";
            if (k == "flywheel" || k == "shooter") return "flywheel";
            if (k == "intake" || k == "roller") return "intake";
            if (k == "battery" || k == "electrical") return "electrical";
            return k; // elevator, differential, coupling, swerve, ...
        }

        Recording::ReplayInputPolicy PolicyFromIdx(int idx)
        {
            if (idx == 1) return Recording::ReplayInputPolicy::AppliedVoltage;
            if (idx == 2) return Recording::ReplayInputPolicy::Command;
            return Recording::ReplayInputPolicy::Auto;
        }

        const char* PolicyName(int idx)
        {
            if (idx == 1) return "Applied V";
            if (idx == 2) return "Command";
            return "Auto";
        }

        std::string ResolveMechInstanceName(const std::string& mechSub, const char* fallbackName)
        {
            constexpr const char* kPrefix = "mechanisms.";
            if (mechSub.rfind(kPrefix, 0) == 0 && mechSub.size() > 11)
            {
                return mechSub.substr(11);
            }
            return fallbackName;
        }

        Actuation::DCMotorModel CreateSwerveMotorFromPreset(
            const std::string& preset,
            double gearRatio,
            double efficiency,
            const Robot::Schema::CustomMotorSpec* customSpec = nullptr)
        {
            using namespace Actuation;
            if ((preset == "Custom" || preset == "custom") && customSpec != nullptr)
            {
                const double freeSpeedRadS = customSpec->freeSpeedRpm * (6.28318530717958647692 / 60.0);
                constexpr double defaultRotorInertiaKgm2 = 2.5e-5;
                return DCMotorModel(
                    customSpec->nominalVoltageV,
                    customSpec->stallTorqueNm,
                    customSpec->stallCurrentA,
                    freeSpeedRadS,
                    customSpec->freeCurrentA,
                    defaultRotorInertiaKgm2,
                    gearRatio,
                    efficiency);
            }
            if (preset == "KrakenX60FOC") return DCMotorModel::KrakenX60FOC(gearRatio, efficiency);
            if (preset == "KrakenX44")    return DCMotorModel::KrakenX44(gearRatio, efficiency);
            if (preset == "KrakenX44FOC") return DCMotorModel::KrakenX44FOC(gearRatio, efficiency);
            if (preset == "Falcon500")    return DCMotorModel::Falcon500(gearRatio, efficiency);
            if (preset == "NEO1" || preset == "NEO") return DCMotorModel::NEO1(gearRatio, efficiency);
            if (preset == "NEO2")         return DCMotorModel::NEO2(gearRatio, efficiency);
            if (preset == "NEO550")       return DCMotorModel::NEO550(gearRatio, efficiency);
            if (preset == "NEOVortex")    return DCMotorModel::NEOVortex(gearRatio, efficiency);
            if (preset == "Minion")       return DCMotorModel::Minion(gearRatio, efficiency);
            return DCMotorModel::KrakenX60(gearRatio, efficiency);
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

        std::string ResolveSettingsFilePath()
        {
            std::error_code ec;
            for (const char* p : {
                "FRCBananaSim/Resources/Config/configurator_settings.json",
                "../FRCBananaSim/Resources/Config/configurator_settings.json",
                "../../FRCBananaSim/Resources/Config/configurator_settings.json" })
            {
                std::filesystem::path fp(p);
                if (std::filesystem::exists(fp.parent_path(), ec))
                {
                    return fp.generic_string();
                }
            }
            return "configurator_settings.json";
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

        std::string ShowBrowseRobotFolderDialog(const std::string& defaultDir)
        {
            std::string result;
            BROWSEINFOA bi{};
            bi.lpszTitle = "Select Robot Folder (containing sidecar.json / manifest.json)";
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

    CalibrationConfiguratorApp::CalibrationConfiguratorApp()
    {
        m_streamClient.SetCallbacks(
            [this](const Recording::Recording& rec) { OnStreamRecordingStarted(rec); },
            [this](const Recording::Recording& rec) { OnStreamRecordingFinished(rec); });
        RefreshRobotPresets();
        RefreshExampleBundles();
        LoadSettingsMRU();
    }

    bool CalibrationConfiguratorApp::Initialize()
    {
        const bool ok3D = m_viewport3D.Initialize();
        bool loadedRecent = false;
        std::error_code ec;
        for (const auto& dir : m_recentRobots)
        {
            if (std::filesystem::exists(dir, ec) && LoadRobotDirectory(dir))
            {
                loadedRecent = true;
                break;
            }
        }
        if (!loadedRecent && !m_robotPresetDirs.empty())
        {
            LoadRobotDirectory(m_robotPresetDirs.front());
        }
        if (!m_exampleBundlePaths.empty())
        {
            LoadBundleFile(m_exampleBundlePaths.front());
        }
        return ok3D;
    }

    void CalibrationConfiguratorApp::Shutdown()
    {
        if (m_fitThread.joinable())
        {
            m_fitThread.join();
        }
        m_llFetchCancel.store(true);
        if (m_llFetchThread.joinable())
        {
            m_llFetchThread.join();
        }
        m_simSession.Stop();
        m_streamClient.Disconnect();
        m_viewport3D.Shutdown();
    }

    void CalibrationConfiguratorApp::RefreshRobotPresets()
    {
        m_robotPresetDirs.clear();
        std::error_code ec;
        for (const char* prefix : {
            "FRCBananaSim/Resources/Robots",
            "../FRCBananaSim/Resources/Robots",
            "../../FRCBananaSim/Resources/Robots",
            "Resources/Robots" })
        {
            const std::filesystem::path base(prefix);
            if (!std::filesystem::exists(base, ec)) continue;
            for (const auto& entry : std::filesystem::directory_iterator(base, ec))
            {
                if (entry.is_directory() &&
                    (std::filesystem::exists(entry.path() / "sidecar.json", ec) ||
                     std::filesystem::exists(entry.path() / "manifest.json", ec)))
                {
                    m_robotPresetDirs.push_back(entry.path().generic_string());
                }
            }
            if (!m_robotPresetDirs.empty())
            {
                break;
            }
        }
        std::sort(m_robotPresetDirs.begin(), m_robotPresetDirs.end());
    }

    void CalibrationConfiguratorApp::LoadSettingsMRU()
    {
        m_recentRobots.clear();
        std::ifstream f(ResolveSettingsFilePath());
        if (!f.is_open()) return;
        try
        {
            nlohmann::json j;
            f >> j;
            if (j.contains("calibrationRecentFolders") && j["calibrationRecentFolders"].is_array())
            {
                for (const auto& item : j["calibrationRecentFolders"])
                {
                    if (item.is_string()) m_recentRobots.push_back(item.get<std::string>());
                }
            }
            if (m_recentRobots.empty() && j.contains("recentFolders") && j["recentFolders"].is_array())
            {
                for (const auto& item : j["recentFolders"])
                {
                    if (item.is_string()) m_recentRobots.push_back(item.get<std::string>());
                }
            }
        }
        catch (...) {}
    }

    void CalibrationConfiguratorApp::SaveSettingsMRU()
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
        j["calibrationRecentFolders"] = m_recentRobots;
        std::ofstream out(path, std::ios::trunc);
        if (out.is_open())
        {
            out << j.dump(2) << "\n";
        }
    }

    void CalibrationConfiguratorApp::RecordRecentRobot(const std::string& folderPath)
    {
        if (folderPath.empty()) return;
        m_recentRobots.erase(std::remove(m_recentRobots.begin(), m_recentRobots.end(), folderPath), m_recentRobots.end());
        m_recentRobots.insert(m_recentRobots.begin(), folderPath);
        if (m_recentRobots.size() > 6)
        {
            m_recentRobots.resize(6);
        }
        SaveSettingsMRU();
    }

    void CalibrationConfiguratorApp::RefreshDynamicPages()
    {
        std::string prevId;
        if (m_selectedPageIdx >= 0 && m_selectedPageIdx < static_cast<int>(m_pages.size()))
        {
            prevId = m_pages[m_selectedPageIdx].id;
        }
        m_pages = Calibration::CalibrationMenuBuilder::BuildPages(
            m_manifest, m_sidecar, m_baseMaterials, SchemaListsLimelight());
        m_selectedPageIdx = 0;
        for (int i = 0; i < static_cast<int>(m_pages.size()); ++i)
        {
            if (m_pages[i].id == prevId)
            {
                m_selectedPageIdx = i;
                break;
            }
        }
    }

    bool CalibrationConfiguratorApp::SchemaListsLimelight() const
    {
        // Vision pages come from registration: the robot schema listing a
        // Limelight (AddLimelight in season code), never from sidecar
        // cameras alone.
        return m_streamClient.HasSchema() &&
               !m_streamClient.GetSchema().limelights.empty();
    }

    void CalibrationConfiguratorApp::RefreshExampleBundles()
    {
        m_exampleBundlePaths.clear();
        std::error_code ec;
        const std::filesystem::path base("FRCBananaSim/Resources/CalibrationExamples");
        if (std::filesystem::exists(base, ec))
        {
            for (const auto& entry : std::filesystem::directory_iterator(base, ec))
            {
                if (entry.is_regular_file() && entry.path().extension() == ".json")
                {
                    m_exampleBundlePaths.push_back(entry.path().generic_string());
                }
                else if (entry.is_directory() && std::filesystem::exists(entry.path() / "bundle_meta.json", ec))
                {
                    m_exampleBundlePaths.push_back(entry.path().generic_string());
                }
            }
        }
    }

    bool CalibrationConfiguratorApp::LoadRobotDirectory(const std::string& robotDir, std::string* outError)
    {
        Robot::Schema::RobotSchemaLoader loader;
        Robot::Schema::RobotManifest man;
        Robot::Schema::RobotSidecar side;
        Robot::Schema::MaterialLibrary mats;

        std::error_code ec;
        const std::filesystem::path dir(robotDir);
        const std::string defaultMatPath = ResolveDefaultMaterialsPath();
        if (!defaultMatPath.empty())
        {
            mats.LoadFromFile(defaultMatPath);
        }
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
        m_baseMaterials = std::move(mats);
        m_sourceHashes = Calibration::CalibrationOverlay::ComputeSourceHashes(m_manifest, m_sidecar, m_baseMaterials);

        m_diskOverlay.Clear();
        const std::filesystem::path calPath = dir / "calibrated.json";
        if (std::filesystem::exists(calPath, ec))
        {
            m_diskOverlay.LoadFromFile(calPath.string());
        }
        else
        {
            m_diskOverlay.robotName = m_manifest.robotName;
        }
        m_draftOverlay = m_diskOverlay;
        m_hasRobot = true;
        m_manualCompareActive = false;
        m_autoFitValuesSI.clear();
        std::snprintf(m_robotDirBuf, sizeof(m_robotDirBuf), "%s", robotDir.c_str());
        std::snprintf(m_exportPathBuf, sizeof(m_exportPathBuf), "%s", (dir / "calibrated.json").generic_string().c_str());
        RecordRecentRobot(robotDir);
        RefreshDynamicPages();
        RefreshArchiveList();
        m_viewport3D.LoadRobotMeshes(dir, m_manifest);

        if (m_simSession.IsRunning())
        {
            std::string simErr;
            Robot::Schema::MaterialLibrary effMats = m_baseMaterials;
            m_draftOverlay.ApplyToMaterialLibrary(effMats, m_sourceHashes, true);
            m_simSession.Rebuild(m_manifest, m_sidecar, effMats, m_draftOverlay, m_sourceHashes, simErr);
        }

        if (m_hasBundle)
        {
            m_replayDirty = true;
            RunReplayNow();
        }
        m_statusBanner = "Loaded robot '" + (m_manifest.robotName.empty() ? robotDir : m_manifest.robotName) + "' (read-only schema).";
        return true;
    }

    bool CalibrationConfiguratorApp::LoadBundleFile(const std::string& bundlePath, std::string* outError)
    {
        // v3 recording folder (recording.json + frames.csv) or a direct
        // recording.json path: --fit-headless accepts these and legacy
        // bundles through this one entry point.
        std::error_code ec;
        const std::filesystem::path path(bundlePath);
        const bool isV3Dir = std::filesystem::is_directory(path, ec) &&
                             std::filesystem::exists(path / "recording.json", ec);
        const bool isV3File = path.filename() == "recording.json";
        if (isV3Dir || isV3File)
        {
            const std::string dir = isV3Dir ? bundlePath : path.parent_path().string();
            if (!LoadRecordingDirectory(dir, outError))
            {
                return false;
            }
            std::snprintf(m_bundlePathBuf, sizeof(m_bundlePathBuf), "%s", bundlePath.c_str());
            return true;
        }
        Calibration::CalibrationLogBundle bundle;
        std::string err;
        if (!Calibration::LogBundleImporter::LoadFromPath(bundlePath, bundle, &err))
        {
            if (outError) *outError = err;
            m_statusBanner = "Bundle load failed: " + err;
            return false;
        }
        std::snprintf(m_bundlePathBuf, sizeof(m_bundlePathBuf), "%s", bundlePath.c_str());
        LoadBundle(std::move(bundle));
        return true;
    }

    bool CalibrationConfiguratorApp::LoadRecordingDirectory(const std::string& dir, std::string* outError)
    {
        Recording::Recording rec;
        std::string err;
        if (!Recording::LoadRecording(dir, rec, &err))
        {
            if (outError) *outError = err;
            m_statusBanner = "Recording load failed: " + err;
            return false;
        }
        RecordingEntry entry;
        entry.recording = rec;
        entry.savedDir = dir;
        entry.includeInFit = true;
        std::snprintf(entry.labelBuf, sizeof(entry.labelBuf), "%s", rec.label.c_str());
        m_recordings.push_back(std::move(entry));
        RefreshFitGateNotes();

        // Project the first active mechanism onto a legacy bundle so the
        // existing replay/plots show this recording immediately.
        std::string mechName;
        if (!rec.active.empty()) mechName = rec.active.front();
        else if (!rec.schema.mechanisms.empty()) mechName = rec.schema.mechanisms.front().name;
        if (!mechName.empty())
        {
            std::string warn;
            auto bundle = Recording::ToLegacyBundle(
                rec, mechName, m_sidecar, Recording::ReplayInputPolicy::Auto, &warn);
            if (!bundle.samples.empty())
            {
                LoadBundle(std::move(bundle));
            }
            if (!warn.empty())
            {
                m_statusBanner = "Loaded recording '" + rec.label + "' (" +
                                 std::to_string(rec.frames.size()) + " frames). " + warn;
                return true;
            }
        }
        m_statusBanner = "Loaded recording '" + rec.label + "' (" +
                         std::to_string(rec.frames.size()) + " frames, " +
                         std::to_string(rec.gaps.size()) + " gap span(s), bundle " +
                         (rec.bundleVerified ? "verified" : "UNVERIFIED") + ").";
        return true;
    }

    void CalibrationConfiguratorApp::LoadBundle(Calibration::CalibrationLogBundle bundle)
    {
        m_realBundle = std::move(bundle);
        m_hasBundle = !m_realBundle.samples.empty();
        m_hasFitReport = false;
        m_manualCompareActive = false;
        const bool defaultOnGround = (m_realBundle.testType != Calibration::LogTestType::BatteryLoad &&
                                      m_realBundle.testType != Calibration::LogTestType::Flywheel &&
                                      m_realBundle.testType != Calibration::LogTestType::Intake);
        if (!defaultOnGround)
        {
            m_testSurface = TestSurfaceMode::OffGround;
        }
        else if (m_testSurface == TestSurfaceMode::OffGround)
        {
            // Preserve TileConcrete if the user already selected it for their test session
            m_testSurface = TestSurfaceMode::FRCCarpet;
        }
        m_replayOnGround = (m_testSurface != TestSurfaceMode::OffGround);
        if (m_hasBundle)
        {
            m_currentTimeS = m_realBundle.samples.front().timestampS;
        }
        m_replayDirty = true;
        RunReplayNow();
        m_statusBanner = "Loaded bundle (" + std::to_string(m_realBundle.samples.size()) + " samples, test=" +
                         Calibration::LogBundleImporter::TestTypeToString(m_realBundle.testType) + ").";
    }

    std::string CalibrationConfiguratorApp::GuessSubsystemForBundle(const Calibration::CalibrationLogBundle& b) const
    {
        // Recording-derived bundles carry the real mechanism name
        // (mechanisms.<Name> / couplings.<Name>); trust it when it names an
        // actual sidecar entry. Legacy bundles fall through to the guess.
        if (b.subsystem == "electrical" || b.subsystem == "swerve")
        {
            return b.subsystem;
        }
        if (b.subsystem.rfind("mechanisms.", 0) == 0)
        {
            const std::string name = b.subsystem.substr(11);
            for (const auto& m : m_sidecar.mechanisms)
            {
                if (m.name == name) return b.subsystem;
            }
        }
        if (b.subsystem.rfind("couplings.", 0) == 0)
        {
            const std::string name = b.subsystem.substr(10);
            for (const auto& c : m_sidecar.couplings)
            {
                if (c.name == name) return b.subsystem;
            }
        }
        switch (b.testType)
        {
        case Calibration::LogTestType::BatteryLoad: return "electrical";
        case Calibration::LogTestType::SteerScrub:
        case Calibration::LogTestType::DriveCoast:
        case Calibration::LogTestType::DriveTraction:
        case Calibration::LogTestType::FullSwerve: return "swerve";
        case Calibration::LogTestType::Flywheel: return "mechanisms.shooter";
        case Calibration::LogTestType::Intake: return "mechanisms.intake";
        case Calibration::LogTestType::Arm: return "mechanisms.arm";
        case Calibration::LogTestType::Elevator: return "mechanisms.elevator";
        case Calibration::LogTestType::Differential: return "mechanisms.differential";
        case Calibration::LogTestType::Coupled: return "couplings.coupled";
        default:
            return (!b.subsystem.empty() && b.subsystem != "unknown") ? b.subsystem : "swerve";
        }
    }

    std::string CalibrationConfiguratorApp::ActiveArchiveTargetId() const
    {
        if (!m_pages.empty() && m_selectedPageIdx >= 0 && m_selectedPageIdx < static_cast<int>(m_pages.size()))
        {
            return m_pages[m_selectedPageIdx].targetId;
        }
        return m_hasBundle ? GuessSubsystemForBundle(m_realBundle) : "swerve_steering";
    }

    void CalibrationConfiguratorApp::RefreshArchiveList()
    {
        m_archivedRuns.clear();
        m_backupBatches.clear();
        const std::string targetId = ActiveArchiveTargetId();
        if (m_hasRobot && !targetId.empty())
        {
            m_archivedRuns = Calibration::CalibrationRunArchive::ListRuns(std::filesystem::path(m_robotDirBuf), targetId);
            m_backupBatches = Calibration::CalibrationRunArchive::ListBackups(std::filesystem::path(m_robotDirBuf));
        }
        // 3/5/10 confidence is per individual test, never pooled across
        // tests: swerve runs must not make an unrun intake look calibrated.
        if (m_hasBundle)
        {
            m_archiveReliability = Calibration::CalibrationRunArchive::EvaluateReliabilityForTest(
                m_archivedRuns, m_realBundle.testId, m_realBundle.testType);
        }
        else if (!m_archivedRuns.empty())
        {
            const auto& latest = m_archivedRuns.back();
            m_archiveReliability = Calibration::CalibrationRunArchive::EvaluateReliabilityForTest(
                m_archivedRuns, latest.testId, latest.testType);
        }
        else
        {
            m_archiveReliability = Calibration::CalibrationRunArchive::EvaluateReliability(0);
        }
    }

    void CalibrationConfiguratorApp::ArchiveCurrentOrBundle(const Calibration::CalibrationLogBundle& bundle, const std::string& /*targetId*/)
    {
        if (!m_hasRobot || bundle.samples.empty()) return;
        // Archive under the bundle's own subsystem/test type, not whichever
        // page is selected (that filed every run under electrical).
        const std::string targetId = GuessSubsystemForBundle(bundle);
        std::filesystem::path saved;
        std::string err;
        if (Calibration::CalibrationRunArchive::SaveRun(std::filesystem::path(m_robotDirBuf), targetId, bundle, &saved, &err))
        {
            RefreshArchiveList();
            m_statusBanner = "Archived run to " + saved.filename().string() + " (" + m_archiveReliability.message + ")";
        }
        else
        {
            m_statusBanner = "Archive failed: " + err;
        }
    }

    Actuation::BatteryModel CalibrationConfiguratorApp::BuildBatteryModel(const Calibration::CalibrationOverlay* overlay) const
    {
        const auto elec = overlay
            ? overlay->ResolveElectrical(m_sidecar.electrical, m_sourceHashes, true)
            : m_sidecar.electrical;
        return Actuation::BatteryModel(
            elec.openCircuitVoltageV,
            elec.internalResistanceOhm,
            elec.quiescentCurrentA,
            60.0,
            40.0,
            elec.brownoutWarningV,
            elec.brownoutShutoffV,
            elec.brownoutRecoveryV);
    }

    Robot::Drivetrain::Model::SwerveDrivetrainConfig CalibrationConfiguratorApp::BuildSwerveConfig(const Calibration::CalibrationOverlay* overlay) const
    {
        auto cfg = Robot::Drivetrain::Model::SwerveDrivetrainConfig::CreateMK5nR3Reference();
        if (!m_hasRobot)
        {
            if (overlay)
            {
                overlay->ApplyToSwerveConfig(cfg, m_sourceHashes, true);
            }
            return cfg;
        }

        const double massMult = (m_sidecar.massReconciliation.linkMassMultiplier > 0.01)
            ? m_sidecar.massReconciliation.linkMassMultiplier
            : 1.0;

        // Compute composite mass, NWU center of mass, and Parallel-Axis NWU inertia tensor
        // from manifest links + ballast + bumpers to match CompositeMassSystem in live sim.
        struct MassPart
        {
            double mass = 0.0;
            glm::dvec3 comNWU{ 0.0 };
            glm::dmat3 inertiaNWU{ 0.0 };
        };
        std::vector<MassPart> parts;
        parts.reserve(m_manifest.links.size() + 2);
        double totalMassKg = 0.0;
        glm::dvec3 firstMomentNWU(0.0);
        for (const auto& l : m_manifest.links)
        {
            const double m = std::max(0.0, l.massKg * massMult);
            if (m <= 1e-6) continue;
            MassPart mp;
            mp.mass = m;
            mp.comNWU = l.centerOfMassM;
            mp.inertiaNWU = l.inertiaTensor.IsPositiveDefinite()
                ? (l.inertiaTensor.ToMatrix() * massMult)
                : glm::dmat3(0.05 * m);
            parts.push_back(mp);
            totalMassKg += m;
            firstMomentNWU += m * mp.comNWU;
        }
        if (m_sidecar.massReconciliation.unmodeledBallast.massKg > 1e-6)
        {
            MassPart mp;
            mp.mass = m_sidecar.massReconciliation.unmodeledBallast.massKg;
            const auto& bo = m_sidecar.massReconciliation.unmodeledBallast.offsetM;
            mp.comNWU = glm::dvec3(bo.z, -bo.x, bo.y);
            mp.inertiaNWU = glm::dmat3(0.02 * mp.mass);
            parts.push_back(mp);
            totalMassKg += mp.mass;
            firstMomentNWU += mp.mass * mp.comNWU;
        }
        if (m_sidecar.bumpers.enabled && m_sidecar.bumpers.massKg > 1e-6)
        {
            MassPart mp;
            mp.mass = m_sidecar.bumpers.massKg;
            const auto& bo = m_sidecar.bumpers.offsetM;
            mp.comNWU = glm::dvec3(bo.z, -bo.x, bo.y);
            const double L = std::max(0.3, m_sidecar.bumpers.lengthM);
            const double W = std::max(0.3, m_sidecar.bumpers.widthM);
            const double H = std::max(0.05, m_sidecar.bumpers.heightM);
            const double ixx = mp.mass * (W * W / 6.0 + H * H / 12.0);
            const double iyy = mp.mass * (L * L / 6.0 + H * H / 12.0);
            const double izz = mp.mass * (L * L + W * W) / 6.0;
            mp.inertiaNWU = glm::dmat3(ixx, 0.0, 0.0, 0.0, iyy, 0.0, 0.0, 0.0, izz);
            parts.push_back(mp);
            totalMassKg += mp.mass;
            firstMomentNWU += mp.mass * mp.comNWU;
        }
        if (totalMassKg > 5.0)
        {
            const glm::dvec3 compComNWU = firstMomentNWU / totalMassKg;
            glm::dmat3 compInertiaNWU(0.0);
            for (const auto& mp : parts)
            {
                const glm::dvec3 d = mp.comNWU - compComNWU;
                const double dSq = glm::dot(d, d);
                const glm::dmat3 iPar(
                    mp.mass * (dSq - d.x * d.x), -mp.mass * d.x * d.y, -mp.mass * d.x * d.z,
                    -mp.mass * d.x * d.y, mp.mass * (dSq - d.y * d.y), -mp.mass * d.y * d.z,
                    -mp.mass * d.x * d.z, -mp.mass * d.y * d.z, mp.mass * (dSq - d.z * d.z));
                compInertiaNWU += mp.inertiaNWU + iPar;
            }
            const double prevMass = std::max(1.0, cfg.chassis.mass);
            cfg.chassis.mass = totalMassKg;
            if (compInertiaNWU[0][0] > 0.2 && compInertiaNWU[1][1] > 0.2 && compInertiaNWU[2][2] > 0.2)
            {
                cfg.chassis.inertiaTensor = glm::mat3(compInertiaNWU);
            }
            else
            {
                cfg.chassis.inertiaTensor *= static_cast<float>(totalMassKg / prevMass);
            }
            if (compComNWU.z > 0.03)
            {
                cfg.chassis.centerOfMassOffset = glm::vec3(compComNWU);
                cfg.chassis.centerOfMassHeight = compComNWU.z;
            }
            cfg.tire.referenceNormalLoad = (totalMassKg * 9.80665) / 4.0;
            cfg.tire.effectiveQuarterMass = totalMassKg / 4.0;
        }

        if (m_sidecar.swerve.steerActuatorType == "servo")
        {
            cfg.steer.actuatorType = Robot::Drivetrain::Model::ModuleActuatorType::Servo;
            cfg.steer.servo = Actuation::ServoModel::FromPreset(
                m_sidecar.swerve.steerServoPreset, Actuation::ServoMode::Positional);
        }
        if (m_sidecar.swerve.driveActuatorType == "servo")
        {
            cfg.drive.actuatorType = Robot::Drivetrain::Model::ModuleActuatorType::Servo;
            cfg.drive.servo = Actuation::ServoModel::FromPreset(
                m_sidecar.swerve.driveServoPreset, Actuation::ServoMode::Continuous);
        }
        if (m_sidecar.swerve.driveGearRatio > 0.1 && m_sidecar.swerve.driveEfficiency > 0.0)
        {
            cfg.drive.motor = CreateSwerveMotorFromPreset(
                m_sidecar.swerve.driveMotorPreset,
                m_sidecar.swerve.driveGearRatio,
                m_sidecar.swerve.driveEfficiency,
                &m_sidecar.swerve.customDriveMotor);
        }
        if (m_sidecar.swerve.steerGearRatio > 0.1 && m_sidecar.swerve.steerEfficiency > 0.0)
        {
            cfg.steer.motor = CreateSwerveMotorFromPreset(
                m_sidecar.swerve.steerMotorPreset,
                m_sidecar.swerve.steerGearRatio,
                m_sidecar.swerve.steerEfficiency,
                &m_sidecar.swerve.customSteerMotor);
        }

        cfg.steer.statorCurrentLimitA = m_sidecar.swerve.steerStatorLimitA;
        cfg.drive.statorCurrentLimitA = m_sidecar.swerve.driveStatorLimitA;
        if (m_sidecar.swerve.wheelRadiusM > 0.01)
        {
            cfg.tire.wheelRadius = m_sidecar.swerve.wheelRadiusM;
        }

        // Resolve base MaterialLibrary tire-carpet contact pair before applying calibrated overlay
        const Robot::Schema::MaterialPairProperties* tirePair = m_baseMaterials.GetMaterialPair("tire", "carpet");
        if (!tirePair) tirePair = m_baseMaterials.GetMaterialPair("colson_performa", "bilinear_carpet");
        if (tirePair)
        {
            cfg.tire.muStatic = tirePair->staticFriction;
            cfg.tire.muKinetic = tirePair->dynamicFriction;
            if (tirePair->rollingResistance > 0.0)
            {
                cfg.tire.rollingResistance = tirePair->rollingResistance;
            }
        }

        for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT && i < m_sidecar.swerve.modules.size(); ++i)
        {
            const auto& mod = m_sidecar.swerve.modules[i];
            const auto loc = Robot::Schema::ModuleLocationNWU(mod.posM);
            cfg.modules[i].locationOnChassis = glm::vec2(static_cast<float>(loc.x), static_cast<float>(loc.y));
            cfg.modules[i].driveMotorInverted = mod.driveMotorInverted;
        }
        if (overlay)
        {
            overlay->ApplyToSwerveConfig(cfg, m_sourceHashes, true);
        }
        return cfg;
    }

    Robot::Mechanisms::Model::FlywheelPlantParams CalibrationConfiguratorApp::BuildFlywheelParams(
        const std::string& mechSub, const Calibration::CalibrationOverlay* overlay) const
    {
        Robot::Mechanisms::Model::FlywheelPlantParams p;
        const std::string inst = ResolveMechInstanceName(mechSub, "");
        for (const auto& m : m_sidecar.mechanisms)
        {
            const bool nameMatch = !inst.empty() && m.name == inst;
            const bool roleMatch = (m.role == "flywheel" || m.role == "shooter" || m.role == "intake");
            if (nameMatch || (inst.empty() && roleMatch))
            {
                p.gearRatio = (m.gearRatio > 0.05) ? m.gearRatio : 1.0;
                p.efficiency = (m.efficiency > 0.1) ? m.efficiency : 1.0;
                p.flywheelInertiaKgm2 = (m.flywheelInertiaKgm2 > 1e-5) ? m.flywheelInertiaKgm2 : 0.0035;
                p.coulombFrictionNm = m.coulombFriction;
                p.viscousDampingNms = m.viscousDamping;
                // Leader + followers: sidecar lists every controller;
                // streamed currents are summed totals, plant scales by count.
                p.motorCount = static_cast<uint32_t>(
                    m.controllers.empty() ? 1 : m.controllers.size());
                if (m.statorCurrentLimitA > 0.0)
                {
                    p.statorCurrentLimitA = m.statorCurrentLimitA *
                                            static_cast<double>(p.motorCount);
                }
                break;
            }
        }
        if (overlay)
        {
            double val = 0.0;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".momentOfInertiaKgM2", m_sourceHashes, val, true)) p.flywheelInertiaKgm2 = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".coulombFrictionTorqueNm", m_sourceHashes, val, true)) p.coulombFrictionNm = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".viscousDampingNmsPerRad", m_sourceHashes, val, true)) p.viscousDampingNms = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".efficiency", m_sourceHashes, val, true)) p.efficiency = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".rollerInertiaKgM2", m_sourceHashes, val, true)) p.rollerInertiaKgm2 = val;
        }
        return p;
    }

    Robot::Mechanisms::Model::ArmPlantParams CalibrationConfiguratorApp::BuildArmParams(
        const std::string& mechSub, const Calibration::CalibrationOverlay* overlay) const
    {
        Robot::Mechanisms::Model::ArmPlantParams p;
        const std::string inst = ResolveMechInstanceName(mechSub, "");
        for (const auto& m : m_sidecar.mechanisms)
        {
            const bool nameMatch = !inst.empty() && m.name == inst;
            const bool roleMatch = (m.role == "arm" || m.role == "wrist" || m.role == "hood" || m.role == "turret" || m.role == "four_bar");
            if (nameMatch || (inst.empty() && roleMatch))
            {
                p.gearRatio = (m.gearRatio > 0.05) ? m.gearRatio : 50.0;
                p.efficiency = (m.efficiency > 0.1) ? m.efficiency : 0.90;
                p.constantSpringPreloadNm = m.springAssist.forceN;
                p.useGasStrutCosine = (m.springAssist.type == "gas_strut");
                p.coulombFrictionNm = m.coulombFriction;
                p.viscousDampingNms = m.viscousDamping;
                // Leader + followers: sidecar lists every controller;
                // streamed currents are summed totals, plant scales by count.
                p.motorCount = static_cast<uint32_t>(
                    m.controllers.empty() ? 1 : m.controllers.size());
                if (m.statorCurrentLimitA > 0.0)
                {
                    p.statorCurrentLimitA = m.statorCurrentLimitA *
                                            static_cast<double>(p.motorCount);
                }
                break;
            }
        }
        if (overlay)
        {
            double val = 0.0;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".effectiveInertiaKgM2", m_sourceHashes, val, true)) p.effectiveInertiaKgm2 = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".gravityTorquePeakNm", m_sourceHashes, val, true)) p.gravityTorquePeakNm = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".comAngleOffsetRad", m_sourceHashes, val, true)) p.comAngleOffsetRad = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".coulombFrictionTorqueNm", m_sourceHashes, val, true)) p.coulombFrictionNm = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".viscousDampingNmsPerRad", m_sourceHashes, val, true)) p.viscousDampingNms = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".springStiffnessNmPerRad", m_sourceHashes, val, true)) p.springStiffnessNmPerRad = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".springZeroAngleRad", m_sourceHashes, val, true)) p.springZeroAngleRad = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".constantSpringPreloadNm", m_sourceHashes, val, true)) p.constantSpringPreloadNm = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".efficiency", m_sourceHashes, val, true)) p.efficiency = val;
        }
        return p;
    }

    Robot::Mechanisms::Model::ElevatorPlantParams CalibrationConfiguratorApp::BuildElevatorParams(
        const std::string& mechSub, const Calibration::CalibrationOverlay* overlay) const
    {
        Robot::Mechanisms::Model::ElevatorPlantParams p;
        const std::string inst = ResolveMechInstanceName(mechSub, "");
        for (const auto& m : m_sidecar.mechanisms)
        {
            const bool nameMatch = !inst.empty() && m.name == inst;
            if (nameMatch || (inst.empty() && m.role == "elevator"))
            {
                p.gearRatio = (m.gearRatio > 0.05) ? m.gearRatio : 10.0;
                p.efficiency = (m.efficiency > 0.1) ? m.efficiency : 0.90;
                p.drumRadiusM = (m.drumRadiusM > 0.005) ? m.drumRadiusM : 0.025;
                p.springPreloadForceN = m.springAssist.forceN;
                p.staticFrictionN = m.coulombFriction;
                p.viscousDampingNspm = m.viscousDamping;
                // Leader + followers: sidecar lists every controller;
                // streamed currents are summed totals, plant scales by count.
                p.motorCount = static_cast<uint32_t>(
                    m.controllers.empty() ? 1 : m.controllers.size());
                if (m.statorCurrentLimitA > 0.0)
                {
                    p.statorCurrentLimitA = m.statorCurrentLimitA *
                                            static_cast<double>(p.motorCount);
                }
                break;
            }
        }
        if (overlay)
        {
            double val = 0.0;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".effectiveMassKg", m_sourceHashes, val, true))
            {
                p.effectiveMassKg = val;
                p.gravityMassKg = val;
            }
            if (overlay->TryGetValidSI(mechSub, mechSub + ".gravityScale", m_sourceHashes, val, true)) p.gravityScale = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".staticFrictionN", m_sourceHashes, val, true)) p.staticFrictionN = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".viscousDampingNsPerM", m_sourceHashes, val, true)) p.viscousDampingNspm = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".drumRadiusM", m_sourceHashes, val, true)) p.drumRadiusM = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".springPreloadForceN", m_sourceHashes, val, true)) p.springPreloadForceN = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".efficiency", m_sourceHashes, val, true)) p.efficiency = val;
        }
        return p;
    }

    Robot::Mechanisms::Model::DifferentialPlantParams CalibrationConfiguratorApp::BuildDifferentialParams(
        const std::string& mechSub, const Calibration::CalibrationOverlay* overlay) const
    {
        Robot::Mechanisms::Model::DifferentialPlantParams p;
        const std::string inst = ResolveMechInstanceName(mechSub, "");
        for (const auto& m : m_sidecar.mechanisms)
        {
            if (m.name == inst || (inst.empty() && m.role == "differential"))
            {
                if (m.gearRatios.size() >= 2)
                {
                    p.gearRatioA = m.gearRatios[0];
                    p.gearRatioB = m.gearRatios[1];
                }
                else if (m.gearRatio > 0.05)
                {
                    p.gearRatioA = m.gearRatio;
                    p.gearRatioB = m.gearRatio;
                }
                if (m.efficiency > 0.1) p.efficiency = m.efficiency;
                if (m.coulombFrictions.size() >= 2)
                {
                    p.coulombFrictionANm = m.coulombFrictions[0];
                    p.coulombFrictionBNm = m.coulombFrictions[1];
                }
                if (m.viscousDampings.size() >= 2)
                {
                    p.viscousDampingANms = m.viscousDampings[0];
                    p.viscousDampingBNms = m.viscousDampings[1];
                }
                break;
            }
        }
        if (overlay)
        {
            double val = 0.0;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".coulombFrictionANm", m_sourceHashes, val, true)) p.coulombFrictionANm = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".coulombFrictionBNm", m_sourceHashes, val, true)) p.coulombFrictionBNm = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".viscousDampingANmsPerRad", m_sourceHashes, val, true)) p.viscousDampingANms = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".viscousDampingBNmsPerRad", m_sourceHashes, val, true)) p.viscousDampingBNms = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".crossAxisFrictionCoupling", m_sourceHashes, val, true)) p.crossAxisFrictionCoupling = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".crossAxisViscousDragNmsPerRad", m_sourceHashes, val, true)) p.crossAxisViscousDragNmsPerRad = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".meshEfficiencyLoss", m_sourceHashes, val, true)) p.meshEfficiencyLoss = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".inertiaAKgM2", m_sourceHashes, val, true)) p.inertiaAKgM2 = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".inertiaBKgM2", m_sourceHashes, val, true)) p.inertiaBKgM2 = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".efficiency", m_sourceHashes, val, true)) p.efficiency = val;
            if (overlay->TryGetValidSI(mechSub, mechSub + ".backlashRad", m_sourceHashes, val, true)) p.backlashRad = val;
        }
        return p;
    }

    Robot::Mechanisms::Model::CoupledPlantParams CalibrationConfiguratorApp::BuildCoupledParams(
        const std::string& coupSub, const Calibration::CalibrationOverlay* overlay) const
    {
        Robot::Mechanisms::Model::CoupledPlantParams p;
        const std::string cName = (coupSub.rfind("couplings.", 0) == 0) ? coupSub.substr(10) : coupSub;
        for (const auto& c : m_sidecar.couplings)
        {
            if (c.name == cName)
            {
                if (c.type == "power_coupling")
                {
                    p.transmissionEfficiency = c.powerCoupling.efficiency;
                    p.backlashRad = c.powerCoupling.backlashRad;
                    p.kinematicRatio = c.powerCoupling.inverted ? -c.powerCoupling.ratio : c.powerCoupling.ratio;
                }
                break;
            }
        }
        if (overlay)
        {
            double val = 0.0;
            if (overlay->TryGetValidSI(coupSub, coupSub + ".efficiency", m_sourceHashes, val, true)) p.transmissionEfficiency = val;
            if (overlay->TryGetValidSI(coupSub, coupSub + ".couplingDampingNmsPerRad", m_sourceHashes, val, true)) p.couplingDampingNmsPerRad = val;
            if (overlay->TryGetValidSI(coupSub, coupSub + ".coaxialBearingDragNm", m_sourceHashes, val, true)) p.coaxialBearingDragNm = val;
            if (overlay->TryGetValidSI(coupSub, coupSub + ".coaxialViscousCouplingNmsPerRad", m_sourceHashes, val, true)) p.coaxialViscousCouplingNmsPerRad = val;
            if (overlay->TryGetValidSI(coupSub, coupSub + ".loadTransferFrictionCoeff", m_sourceHashes, val, true)) p.loadTransferFrictionCoeff = val;
            if (overlay->TryGetValidSI(coupSub, coupSub + ".backlashRad", m_sourceHashes, val, true)) p.backlashRad = val;
            if (overlay->TryGetValidSI(coupSub, coupSub + ".couplingStiffnessNmPerRad", m_sourceHashes, val, true)) p.couplingStiffnessNmPerRad = val;
        }
        return p;
    }

    Calibration::ReplayResult CalibrationConfiguratorApp::EvaluateReplayForOverlay(
        const Calibration::CalibrationOverlay& overlay,
        const Calibration::CalibrationLogBundle& bundle,
        bool onGround) const
    {
        const auto battery = BuildBatteryModel(&overlay);
        const std::string sub = GuessSubsystemForBundle(bundle);
        switch (bundle.testType)
        {
        case Calibration::LogTestType::BatteryLoad:
            return Calibration::ReplayRunner::ReplayBattery(battery, bundle);
        case Calibration::LogTestType::Flywheel:
        case Calibration::LogTestType::Intake:
            return Calibration::ReplayRunner::ReplayFlywheel(BuildFlywheelParams(sub, &overlay), battery, bundle);
        case Calibration::LogTestType::Arm:
            return Calibration::ReplayRunner::ReplayArm(BuildArmParams(sub, &overlay), battery, bundle);
        case Calibration::LogTestType::Elevator:
            return Calibration::ReplayRunner::ReplayElevator(BuildElevatorParams(sub, &overlay), battery, bundle);
        case Calibration::LogTestType::Differential:
            return Calibration::ReplayRunner::ReplayDifferential(BuildDifferentialParams(sub, &overlay), battery, bundle);
        case Calibration::LogTestType::Coupled:
            return Calibration::ReplayRunner::ReplayCoupled(BuildCoupledParams(sub, &overlay), battery, bundle);
        default:
        {
            auto cfg = BuildSwerveConfig(&overlay);
            if (onGround && m_testSurface == TestSurfaceMode::TileConcrete && m_protectCarpetSurfaceParams)
            {
                // Replay tile/concrete logs using tile contact physics (fitted preview or tile priors)
                // while keeping FRC carpet tire/scrub values untouched in m_draftOverlay.
                cfg.tire.muStatic = m_tilePreview.muStatic;
                cfg.tire.muKinetic = m_tilePreview.muKinetic;
                cfg.tire.rollingResistance = m_tilePreview.rollingResistance;
                cfg.steer.scrubEffectiveRadius = m_tilePreview.scrubEffectiveRadius;
                cfg.steer.scrubStaticToKineticRatio = m_tilePreview.scrubStaticToKineticRatio;
            }
            return Calibration::ReplayRunner::ReplaySwerve(cfg, battery, bundle, onGround);
        }
        }
    }

    double CalibrationConfiguratorApp::ComputePrimaryRms(
        const Calibration::CalibrationLogBundle& bundle,
        const Calibration::ReplayRmsMetrics& m) const
    {
        switch (bundle.testType)
        {
        case Calibration::LogTestType::BatteryLoad:
            return m.batteryVoltageRmsV;
        case Calibration::LogTestType::SteerScrub:
            return m.steerVelRmsDegps;
        case Calibration::LogTestType::DriveCoast:
        case Calibration::LogTestType::DriveTraction:
        case Calibration::LogTestType::FullSwerve:
            return m.driveVelRmsRadps;
        case Calibration::LogTestType::Flywheel:
        case Calibration::LogTestType::Intake:
            return m.mechVelRmsSI;
        case Calibration::LogTestType::Arm:
        case Calibration::LogTestType::Elevator:
            return m.mechPosRmsSI;
        case Calibration::LogTestType::Differential:
        case Calibration::LogTestType::Coupled:
            return m.mechPosRmsSI + m.mechBPosRmsSI;
        default:
            return m.steerVelRmsDegps + m.driveVelRmsRadps;
        }
    }

    void CalibrationConfiguratorApp::RunReplayNow()
    {
        m_replayDirty = false;
        if (!m_hasBundle)
        {
            return;
        }

        m_replayResult = EvaluateReplayForOverlay(m_draftOverlay, m_realBundle, m_replayOnGround);
        m_simBundle = Calibration::CalibrationPoseReconstructor::ReplayResultToBundle(m_realBundle, m_replayResult);
        m_fullRms = m_replayResult.metrics;
        const size_t split = m_realBundle.GetTrainEndIndex();
        const size_t actualSplit = std::min(split, m_replayResult.predicted.size());
        std::vector<Calibration::ReplayPredictedPoint> holdoutSlice(
            m_replayResult.predicted.begin() + actualSplit,
            m_replayResult.predicted.end());
        m_holdoutRms = Calibration::ReplayRunner::ComputeRms(m_realBundle, holdoutSlice, actualSplit);
    }

    void CalibrationConfiguratorApp::ExportRealVsSimCsv()
    {
        if (!m_hasBundle || m_realBundle.samples.empty() || m_replayResult.predicted.empty())
        {
            m_statusBanner = "Export failed: load a bundle and run replay first.";
            return;
        }
        std::filesystem::path dir = std::filesystem::path(m_robotDirBuf) / "calibration_exports";
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        const std::string testId = m_realBundle.testId.empty() ? "bundle" : m_realBundle.testId;
        std::filesystem::path out = dir / (testId + "_real_vs_sim.csv");
        std::ofstream f(out, std::ios::binary | std::ios::trunc);
        if (!f.is_open())
        {
            m_statusBanner = "Export failed: cannot write " + out.string();
            return;
        }
        auto wrapDeg = [](double rad) {
            double d = std::fmod(rad * 57.29577951308232 + 180.0, 360.0);
            if (d < 0.0) d += 360.0;
            return d - 180.0;
        };
        f << std::fixed << std::setprecision(6);
        f << "t_s,real_battery_v,sim_battery_v,real_x_m,sim_x_m,real_y_m,sim_y_m,"
             "real_yaw_deg,sim_yaw_deg,yaw_diff_deg,real_vx_mps,sim_vx_mps,"
             "real_vy_mps,sim_vy_mps,real_omega_radps,sim_omega_radps,pos_diff_mm";
        for (int m = 0; m < 4; ++m)
            f << ",m" << m << "_real_steer_deg,m" << m << "_sim_steer_deg,m" << m
              << "_steer_diff_deg,m" << m << "_real_drive_vel_radps,m" << m
              << "_sim_drive_vel_radps,m" << m << "_real_steer_cmd_v,m" << m
              << "_real_drive_cmd_v";
        f << ",real_mech_pos,sim_mech_pos,real_mech_vel,sim_mech_vel\n";
        const size_t n = std::min(m_realBundle.samples.size(), m_replayResult.predicted.size());
        for (size_t i = 0; i < n; ++i)
        {
            const auto& r = m_realBundle.samples[i];
            const auto& p = m_replayResult.predicted[i];
            const double dx = p.chassisX_m - r.chassisX_m;
            const double dy = p.chassisY_m - r.chassisY_m;
            f << r.timestampS << ',' << r.batteryVoltageV << ',' << p.batteryVoltageV << ','
              << r.chassisX_m << ',' << p.chassisX_m << ',' << r.chassisY_m << ',' << p.chassisY_m << ','
              << wrapDeg(r.chassisYawRad) << ',' << wrapDeg(p.chassisYawRad) << ','
              << wrapDeg(p.chassisYawRad - r.chassisYawRad) << ','
              << r.chassisVxMps << ',' << p.chassisVxMps << ','
              << r.chassisVyMps << ',' << p.chassisVyMps << ','
              << r.chassisOmegaRadps << ',' << p.chassisOmegaRadps << ','
              << std::sqrt(dx * dx + dy * dy) * 1000.0;
            for (int m = 0; m < 4; ++m)
            {
                f << ',' << wrapDeg(r.steerPosRad[m]) << ',' << wrapDeg(p.steerPosRad[m]) << ','
                  << wrapDeg(p.steerPosRad[m] - r.steerPosRad[m]) << ','
                  << r.driveVelRadps[m] << ',' << p.driveVelRadps[m] << ','
                  << r.steerCmds[m].demand << ',' << r.driveCmds[m].demand;
            }
            f << ',' << r.mechPosSI << ',' << p.mechPosSI << ','
              << r.mechVelSI << ',' << p.mechVelSI << '\n';
        }
        m_statusBanner = "Exported " + std::to_string(n) + " rows to " + out.string();
    }

    CalibrationConfiguratorApp::PendingFitResult CalibrationConfiguratorApp::ComputeAutoFitSnapshot(
        std::vector<Calibration::CalibrationLogBundle> fitBundles,
        TestSurfaceMode surfaceMode,
        bool protectCarpet,
        Calibration::CalibrationOverlay baseOverlay) const
    {
        PendingFitResult out;
        out.surfaceMode = surfaceMode;
        out.protectCarpet = protectCarpet;
        if (fitBundles.empty())
        {
            out.error = "No bundle loaded or archived to fit.";
            return out;
        }

        const bool replayOnGround = (surfaceMode != TestSurfaceMode::OffGround);
        auto applyTilePriorsIfNeeded = [&](Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfg)
        {
            if (surfaceMode == TestSurfaceMode::TileConcrete)
            {
                cfg.tire.muStatic = 0.55;
                cfg.tire.muKinetic = 0.50;
                cfg.tire.rollingResistance = 0.003;
                cfg.steer.scrubEffectiveRadius = 0.008;
                cfg.steer.scrubStaticToKineticRatio = 0.80;
            }
        };

        const auto& refBundle = fitBundles.front();
        const std::string sub = GuessSubsystemForBundle(refBundle);
        const auto battery = BuildBatteryModel(&baseOverlay);
        out.subsystem = sub;
        out.bundleCount = fitBundles.size();

        if (refBundle.testType == Calibration::LogTestType::BatteryLoad)
        {
            const auto elec = baseOverlay.ResolveElectrical(m_sidecar.electrical, m_sourceHashes, true);
            out.report = Calibration::StagedCalibrator::FitBattery(elec, fitBundles, m_sourceHashes);
        }
        else if (refBundle.testType == Calibration::LogTestType::SteerScrub)
        {
            auto cfg = BuildSwerveConfig(&baseOverlay);
            applyTilePriorsIfNeeded(cfg);
            std::vector<Calibration::SwerveDatasetEntry> ds;
            bool hasDrivingExcitation = false;
            for (const auto& b : fitBundles)
            {
                ds.push_back({b, replayOnGround});
                for (const auto& smp : b.samples)
                {
                    for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
                    {
                        if (std::abs(smp.driveCmds[m].demand) > 0.5)
                        {
                            hasDrivingExcitation = true;
                            break;
                        }
                    }
                    if (hasDrivingExcitation) break;
                }
            }
            if (replayOnGround && hasDrivingExcitation)
            {
                // Driving steer-step runs excite both steer/bevel coupling and drive/tire traction;
                // solve them jointly so drive slip and bevel reaction torque remain self-consistent.
                const std::vector<std::string> keys = {
                    "swerve.steer.coulombFrictionTorqueNm", "swerve.steer.viscousDampingNmsPerRad",
                    "swerve.steer.housingInertiaKgM2", "swerve.steer.scrubEffectiveRadiusM",
                    "swerve.steer.scrubStaticToKineticRatio", "swerve.steer.coupleRatio",
                    "swerve.steer.voltageDeadbandV",
                    "swerve.drive.coulombFrictionTorqueNm", "swerve.drive.viscousDampingNmsPerRad",
                    "swerve.drive.voltageDeadbandV",
                    "swerve.tire.rollingResistanceCoeff", "swerve.tire.muStatic", "swerve.tire.muKinetic"};
                out.report = Calibration::StagedCalibrator::FitSwerveJoint(cfg, battery, ds, keys, m_sourceHashes);
            }
            else
            {
                const std::vector<std::string> keys = replayOnGround
                    ? std::vector<std::string>{
                        "swerve.steer.coulombFrictionTorqueNm", "swerve.steer.viscousDampingNmsPerRad",
                        "swerve.steer.housingInertiaKgM2", "swerve.steer.scrubEffectiveRadiusM",
                        "swerve.steer.scrubStaticToKineticRatio", "swerve.steer.coupleRatio",
                        "swerve.steer.voltageDeadbandV"}
                    : std::vector<std::string>{
                        "swerve.steer.coulombFrictionTorqueNm", "swerve.steer.viscousDampingNmsPerRad",
                        "swerve.steer.housingInertiaKgM2", "swerve.steer.coupleRatio",
                        "swerve.steer.voltageDeadbandV"};
                out.report = Calibration::StagedCalibrator::FitSwerveSteerAndScrub(cfg, battery, ds, keys, m_sourceHashes);
            }
        }
        else if (refBundle.testType == Calibration::LogTestType::DriveCoast ||
                 refBundle.testType == Calibration::LogTestType::DriveTraction ||
                 refBundle.testType == Calibration::LogTestType::FullSwerve)
        {
            auto cfg = BuildSwerveConfig(&baseOverlay);
            applyTilePriorsIfNeeded(cfg);
            std::vector<Calibration::SwerveDatasetEntry> ds;
            for (const auto& b : fitBundles) ds.push_back({b, replayOnGround});
            const std::vector<std::string> keys = replayOnGround
                ? std::vector<std::string>{
                    "swerve.drive.coulombFrictionTorqueNm", "swerve.drive.viscousDampingNmsPerRad",
                    "swerve.drive.voltageDeadbandV",
                    "swerve.tire.rollingResistanceCoeff", "swerve.tire.muStatic", "swerve.tire.muKinetic"}
                : std::vector<std::string>{
                    "swerve.drive.coulombFrictionTorqueNm", "swerve.drive.viscousDampingNmsPerRad",
                    "swerve.drive.voltageDeadbandV"};
            out.report = Calibration::StagedCalibrator::FitSwerveDriveAndTire(cfg, battery, ds, keys, m_sourceHashes);
        }
        else if (refBundle.testType == Calibration::LogTestType::Flywheel ||
                 refBundle.testType == Calibration::LogTestType::Intake)
        {
            const std::string inst = ResolveMechInstanceName(sub, refBundle.testType == Calibration::LogTestType::Intake ? "intake" : "shooter");
            out.report = Calibration::StagedCalibrator::FitFlywheel(
                inst, BuildFlywheelParams(sub, nullptr), battery, fitBundles,
                {"momentOfInertiaKgM2", "coulombFrictionTorqueNm", "viscousDampingNmsPerRad"},
                m_sourceHashes);
        }
        else if (refBundle.testType == Calibration::LogTestType::Arm)
        {
            const std::string inst = ResolveMechInstanceName(sub, "arm");
            out.report = Calibration::StagedCalibrator::FitArm(
                inst, BuildArmParams(sub, nullptr), battery, fitBundles,
                {"effectiveInertiaKgM2", "gravityTorquePeakNm", "coulombFrictionTorqueNm", "viscousDampingNmsPerRad"},
                m_sourceHashes);
        }
        else if (refBundle.testType == Calibration::LogTestType::Elevator)
        {
            const std::string inst = ResolveMechInstanceName(sub, "elevator");
            out.report = Calibration::StagedCalibrator::FitElevator(
                inst, BuildElevatorParams(sub, nullptr), battery, fitBundles,
                {"effectiveMassKg", "staticFrictionN", "viscousDampingNsPerM"},
                m_sourceHashes);
        }
        else if (refBundle.testType == Calibration::LogTestType::Differential)
        {
            const std::string inst = ResolveMechInstanceName(sub, "differential");
            out.report = Calibration::StagedCalibrator::FitDifferential(
                inst, BuildDifferentialParams(sub, nullptr), battery, fitBundles,
                {"coulombFrictionANm", "coulombFrictionBNm", "viscousDampingANmsPerRad", "viscousDampingBNmsPerRad",
                 "crossAxisFrictionCoupling", "crossAxisViscousDragNmsPerRad"},
                m_sourceHashes);
        }
        else if (refBundle.testType == Calibration::LogTestType::Coupled)
        {
            const std::string inst = (sub.rfind("couplings.", 0) == 0) ? sub.substr(10) : "coupled";
            out.report = Calibration::StagedCalibrator::FitCoupled(
                inst, BuildCoupledParams(sub, nullptr), battery, fitBundles,
                {"efficiency", "couplingDampingNmsPerRad", "coaxialBearingDragNm", "coaxialViscousCouplingNmsPerRad"},
                m_sourceHashes);
        }
        out.ok = true;
        return out;
    }

    void CalibrationConfiguratorApp::CommitFitResult(PendingFitResult result)
    {
        if (!result.ok)
        {
            if (!result.error.empty())
            {
                m_statusBanner = "Auto-fit failed: " + result.error;
            }
            return;
        }
        m_fitReport = std::move(result.report);
        m_hasFitReport = true;

        auto isSurfaceKey = [](const std::string& k) -> bool
        {
            return k == "swerve.tire.muStatic" ||
                   k == "swerve.tire.muKinetic" ||
                   k == "swerve.tire.rollingResistanceCoeff" ||
                   k == "swerve.steer.scrubEffectiveRadiusM" ||
                   k == "swerve.steer.scrubStaticToKineticRatio";
        };

        const bool filterTileSurface =
            (result.subsystem == "swerve" &&
             result.surfaceMode == TestSurfaceMode::TileConcrete &&
             result.protectCarpet);

        Calibration::SubsystemCalibration subToCommit = m_fitReport.toSubsystemCalibration;
        if (filterTileSurface)
        {
            m_tilePreview.active = true;
            for (const auto& pf : m_fitReport.parameters)
            {
                if (pf.key == "swerve.tire.muStatic") m_tilePreview.muStatic = pf.valueSI;
                else if (pf.key == "swerve.tire.muKinetic") m_tilePreview.muKinetic = pf.valueSI;
                else if (pf.key == "swerve.tire.rollingResistanceCoeff") m_tilePreview.rollingResistance = pf.valueSI;
                else if (pf.key == "swerve.steer.scrubEffectiveRadiusM") m_tilePreview.scrubEffectiveRadius = pf.valueSI;
                else if (pf.key == "swerve.steer.scrubStaticToKineticRatio") m_tilePreview.scrubStaticToKineticRatio = pf.valueSI;
                else m_autoFitValuesSI[pf.key] = pf.valueSI;
            }
            for (auto it = subToCommit.parameters.begin(); it != subToCommit.parameters.end(); )
            {
                if (isSurfaceKey(it->first)) it = subToCommit.parameters.erase(it);
                else ++it;
            }
            m_fitReport.warnings.push_back(
                "Tile/Concrete mode: saved internal drivetrain params only; FRC carpet tire/scrub values preserved in draft overlay (fitted tile surface kept for replay preview).");
        }
        else
        {
            if (result.surfaceMode == TestSurfaceMode::FRCCarpet)
            {
                m_tilePreview.active = false;
            }
            for (const auto& pf : m_fitReport.parameters)
            {
                m_autoFitValuesSI[pf.key] = pf.valueSI;
            }
        }

        m_draftOverlay.MergeSubsystemCalibration(result.subsystem, subToCommit, m_sourceHashes);
        m_replayDirty = true;
        m_simNeedsRebuild = true;
        RunReplayNow();

        m_statusBanner = "Auto-fit (" + std::to_string(result.bundleCount) + " run(s)) converged=" +
                         std::string(m_fitReport.converged ? "true" : "false") +
                         " in " + std::to_string(m_fitReport.iterations) + " iters" +
                         (filterTileSurface ? " [Tile: carpet tire/scrub protected]." : ".");
    }

    void CalibrationConfiguratorApp::RefreshFitGateNotes()
    {
        for (auto& entry : m_recordings)
        {
            if (entry.live) continue; // gates are for finished recordings
            if (entry.gateFrameCount == entry.recording.frames.size() &&
                !entry.gateReasons.empty())
            {
                continue;
            }
            entry.gateReasons.clear();
            std::vector<std::string> mechs = entry.recording.active;
            if (mechs.empty())
            {
                for (const auto& m : entry.recording.schema.mechanisms)
                {
                    mechs.push_back(m.name);
                }
            }
            for (const auto& mech : mechs)
            {
                auto gate = Recording::EvaluateFitGates(entry.recording, mech, m_sidecar);
                entry.gateReasons[mech] = gate.pass
                                              ? std::vector<std::string>{}
                                              : gate.reasons;
            }
            entry.gateFrameCount = entry.recording.frames.size();
        }
    }

    void CalibrationConfiguratorApp::StartGroupedFit(bool synchronous, std::string* outError)
    {
        // Group selected recordings by active mechanism; dispatch each group
        // to the existing Fit* for its sidecar role (via the legacy-bundle
        // projection + ComputeAutoFitSnapshot). Fit gates exclude garbage
        // from auto-fit with reasons; per-recording override re-includes.
        RefreshFitGateNotes();
        std::map<std::string, std::vector<Calibration::CalibrationLogBundle>> jobs;
        std::map<std::string, std::vector<std::string>> jobNotes;
        std::vector<std::string> exclusions;
        bool anySelected = false;
        for (auto& entry : m_recordings)
        {
            if (!entry.includeInFit || entry.live) continue;
            anySelected = true;
            std::vector<std::string> mechs = entry.recording.active;
            if (mechs.empty())
            {
                for (const auto& m : entry.recording.schema.mechanisms)
                {
                    mechs.push_back(m.name);
                }
            }
            for (const auto& mech : mechs)
            {
                const auto gateIt = entry.gateReasons.find(mech);
                const bool gatePass = gateIt == entry.gateReasons.end() ||
                                      gateIt->second.empty();
                if (!gatePass && !entry.gateOverride)
                {
                    std::string why;
                    for (const auto& r : gateIt->second)
                    {
                        if (!why.empty()) why += "; ";
                        why += r;
                    }
                    exclusions.push_back("'" + entry.recording.label + "' / " + mech +
                                         " excluded by fit gates: " + why);
                    continue;
                }
                const int policyIdx = m_replayPolicyIdx.count(mech)
                                          ? m_replayPolicyIdx[mech]
                                          : 0;
                std::string warn;
                auto bundle = Recording::ToLegacyBundle(
                    entry.recording, mech, m_sidecar, PolicyFromIdx(policyIdx), &warn);
                if (bundle.samples.empty())
                {
                    exclusions.push_back("'" + entry.recording.label + "' / " + mech +
                                         " produced no fit samples" +
                                         (warn.empty() ? "." : ": " + warn));
                    continue;
                }
                jobs[mech].push_back(std::move(bundle));
                jobNotes[mech].push_back(
                    "Replay input for " + mech + ": " + PolicyName(policyIdx) +
                    (policyIdx == 1
                         ? " (recorded applied voltage already includes battery sag; "
                           "the battery model does not re-sag it)"
                         : "") +
                    (warn.empty() ? "" : " | " + warn));
                if (!gatePass && entry.gateOverride)
                {
                    jobNotes[mech].push_back(
                        "'" + entry.recording.label + "' included despite fit-gate "
                        "failure (user override).");
                }
            }
        }

        if (jobs.empty())
        {
            if (anySelected)
            {
                std::string msg = "No recording passed the fit gates.";
                for (const auto& e : exclusions) msg += " " + e;
                m_statusBanner = msg;
                if (outError) *outError = msg;
                return;
            }
            // Legacy path: archived runs / loaded bundle.
            std::vector<Calibration::CalibrationLogBundle> fitBundles =
                Calibration::CalibrationRunArchive::LoadSelectedBundles(m_archivedRuns, nullptr);
            if (fitBundles.empty() && m_hasBundle)
            {
                fitBundles.push_back(m_realBundle);
            }
            else if (!fitBundles.empty() && m_hasBundle)
            {
                std::vector<Calibration::CalibrationLogBundle> matching;
                for (auto& b : fitBundles)
                {
                    if (b.testType == m_realBundle.testType) matching.push_back(std::move(b));
                }
                if (!matching.empty()) fitBundles = std::move(matching);
                else fitBundles = {m_realBundle};
            }
            if (fitBundles.empty())
            {
                m_statusBanner = "Nothing to fit: select a recording or load a bundle.";
                if (outError) *outError = m_statusBanner;
                return;
            }
            jobs["__legacy__"] = std::move(fitBundles);
        }

        for (const auto& e : exclusions)
        {
            // Surface exclusions on the first job's report too, so they are
            // not lost when the banner scrolls away.
            if (!jobs.empty())
            {
                jobNotes[jobs.begin()->first].push_back(e);
            }
        }

        const TestSurfaceMode surfaceSnap = m_testSurface;
        const bool protectSnap = m_protectCarpetSurfaceParams;
        const Calibration::CalibrationOverlay overlaySnap = m_draftOverlay;
        auto computeAll = [this, jobs = std::move(jobs), jobNotes,
                           surfaceSnap, protectSnap, overlaySnap]() mutable {
            std::vector<PendingFitResult> results;
            for (auto& [mech, bundles] : jobs)
            {
                PendingFitResult res = ComputeAutoFitSnapshot(
                    std::move(bundles), surfaceSnap, protectSnap, overlaySnap);
                for (const auto& note : jobNotes[mech])
                {
                    res.report.warnings.push_back(note);
                }
                results.push_back(std::move(res));
            }
            return results;
        };

        if (synchronous)
        {
            auto results = computeAll();
            bool anyOk = false;
            std::string firstErr;
            for (auto& res : results)
            {
                if (res.ok) anyOk = true;
                else if (firstErr.empty()) firstErr = res.error;
                CommitFitResult(std::move(res));
            }
            if (!anyOk && outError)
            {
                *outError = firstErr.empty() ? "Auto-fit failed." : firstErr;
            }
            return;
        }

        m_fitDone.store(false);
        m_fitRunning.store(true);
        m_fitStart = std::chrono::steady_clock::now();
        m_statusBanner = "Auto-fit running...";
        if (m_fitThread.joinable()) m_fitThread.join();
        m_fitThread = std::thread([this, computeAll = std::move(computeAll)]() mutable {
            auto results = computeAll();
            {
                std::lock_guard<std::mutex> lock(m_fitMutex);
                m_pendingFits = std::move(results);
            }
            m_fitDone.store(true);
            m_fitRunning.store(false);
        });
    }

    bool CalibrationConfiguratorApp::RunAutoFitNow(std::string* outError)
    {
        // Recordings (v3, incl. --fit-headless folders) and legacy bundles
        // share this entry; StartGroupedFit picks the right source.
        std::string err;
        StartGroupedFit(true, &err);
        if (!err.empty())
        {
            if (outError) *outError = err;
            return false;
        }
        return true;
    }

    double CalibrationConfiguratorApp::GetPriorSI(const std::string& subsystem, const std::string& key) const
    {
        if (const auto* spec = Calibration::CalibrationParameterRegistry::FindSpec(key))
        {
            if (subsystem == "electrical")
            {
                if (key == "electrical.openCircuitVoltageV") return m_hasRobot ? m_sidecar.electrical.openCircuitVoltageV : spec->priorMean;
                if (key == "electrical.internalResistanceOhm") return m_hasRobot ? m_sidecar.electrical.internalResistanceOhm : spec->priorMean;
                if (key == "electrical.quiescentCurrentA") return m_hasRobot ? m_sidecar.electrical.quiescentCurrentA : spec->priorMean;
                if (key == "electrical.brownoutWarningV") return m_hasRobot ? m_sidecar.electrical.brownoutWarningV : spec->priorMean;
                if (key == "electrical.brownoutShutoffV") return m_hasRobot ? m_sidecar.electrical.brownoutShutoffV : spec->priorMean;
                if (key == "electrical.brownoutRecoveryV") return m_hasRobot ? m_sidecar.electrical.brownoutRecoveryV : spec->priorMean;
                if (key == "electrical.regulatedRailVoltageV") return m_hasRobot ? m_sidecar.electrical.regulatedRailVoltageV : spec->priorMean;
                if (key == "electrical.regulatedRailCurrentLimitA") return m_hasRobot ? m_sidecar.electrical.regulatedRailCurrentLimitA : spec->priorMean;
                if (key == "electrical.regulatedRailEfficiency") return m_hasRobot ? m_sidecar.electrical.regulatedRailEfficiency : spec->priorMean;
                return spec->priorMean;
            }
            if (subsystem == "swerve")
            {
                const auto baseCfg = BuildSwerveConfig(nullptr);
                if (key == "swerve.steer.coulombFrictionTorqueNm") return baseCfg.steer.coulombFrictionTorque;
                if (key == "swerve.steer.viscousDampingNmsPerRad") return baseCfg.steer.viscousDamping;
                if (key == "swerve.steer.housingInertiaKgM2") return baseCfg.steer.steerHousingInertia;
                if (key == "swerve.steer.scrubEffectiveRadiusM") return baseCfg.steer.scrubEffectiveRadius;
                if (key == "swerve.steer.scrubStaticToKineticRatio") return baseCfg.steer.scrubStaticToKineticRatio;
                if (key == "swerve.steer.coupleRatio") return baseCfg.steer.coupleRatio;
                if (key == "swerve.steer.voltageDeadbandV") return baseCfg.steer.voltageDeadbandV;
                if (key == "swerve.steer.efficiency") return m_hasRobot ? m_sidecar.swerve.steerEfficiency : spec->priorMean;
                if (key == "swerve.drive.coulombFrictionTorqueNm") return baseCfg.drive.coulombFrictionTorque;
                if (key == "swerve.drive.viscousDampingNmsPerRad") return baseCfg.drive.viscousDamping;
                if (key == "swerve.drive.voltageDeadbandV") return baseCfg.drive.voltageDeadbandV;
                if (key == "swerve.drive.efficiency") return m_hasRobot ? m_sidecar.swerve.driveEfficiency : spec->priorMean;
                if (key == "swerve.tire.rollingResistanceCoeff") return baseCfg.tire.rollingResistance;
                if (key == "swerve.tire.muStatic") return baseCfg.tire.muStatic;
                if (key == "swerve.tire.muKinetic") return baseCfg.tire.muKinetic;
                if (key == "swerve.tire.lateralFrictionRatio") return baseCfg.tire.lateralFrictionRatio;
                if (key == "swerve.tire.wheelRadiusM") return baseCfg.tire.wheelRadius;
                if (key == "swerve.tire.loadSensitivityBeta") return baseCfg.tire.loadSensitivityBeta;
                if (key == "swerve.tire.stribeckVelocityMps") return baseCfg.tire.stribeckVelocity;
                return spec->priorMean;
            }
            if (subsystem.rfind("mechanisms.", 0) == 0 && m_hasRobot)
            {
                const std::string mechName = subsystem.substr(11);
                for (const auto& m : m_sidecar.mechanisms)
                {
                    if (m.name != mechName) continue;
                    if (key.find(".efficiency") != std::string::npos && m.efficiency > 0.01) return m.efficiency;
                    if (key.find(".coulombFrictionTorqueNm") != std::string::npos) return m.coulombFriction;
                    if (key.find(".staticFrictionN") != std::string::npos) return m.coulombFriction;
                    if (key.find(".viscousDampingNmsPerRad") != std::string::npos) return m.viscousDamping;
                    if (key.find(".viscousDampingNsPerM") != std::string::npos) return m.viscousDamping;
                    if (key.find(".momentOfInertiaKgM2") != std::string::npos && m.flywheelInertiaKgm2 > 1e-6) return m.flywheelInertiaKgm2;
                    if (key.find(".drumRadiusM") != std::string::npos && m.drumRadiusM > 1e-4) return m.drumRadiusM;
                    break;
                }
            }
            if (subsystem.rfind("cameras.", 0) == 0 && m_hasRobot)
            {
                const std::string camName = subsystem.substr(8);
                for (const auto& cam : m_sidecar.cameras)
                {
                    if (cam.name != camName) continue;
                    const Robot::Schema::VisionPipelineConfig* activePipe = nullptr;
                    for (const auto& p : cam.pipelines)
                    {
                        if (p.index == cam.activePipeline) { activePipe = &p; break; }
                    }
                    if (!activePipe && !cam.pipelines.empty()) activePipe = &cam.pipelines[0];
                    if (key.find(".pipelineFpsCap") != std::string::npos)
                    {
                        return Robot::Schema::EstimatePipelineFpsCap(cam, activePipe);
                    }
                    if (key.find(".intrinsics.widthPx") != std::string::npos) return cam.intrinsics.widthPx;
                    if (key.find(".intrinsics.heightPx") != std::string::npos) return cam.intrinsics.heightPx;
                    if (key.find(".intrinsics.fx") != std::string::npos)
                        return cam.intrinsics.fx > 0.0 ? cam.intrinsics.fx
                            : (cam.intrinsics.widthPx * 0.5) / std::tan(cam.intrinsics.horizontalFovDeg * 3.141592653589793 / 360.0);
                    if (key.find(".intrinsics.fy") != std::string::npos)
                        return cam.intrinsics.fy > 0.0 ? cam.intrinsics.fy
                            : (cam.intrinsics.heightPx * 0.5) / std::tan(cam.intrinsics.verticalFovDeg * 3.141592653589793 / 360.0);
                    if (key.find(".intrinsics.cx") != std::string::npos)
                        return cam.intrinsics.cx > 0.0 ? cam.intrinsics.cx : cam.intrinsics.widthPx * 0.5;
                    if (key.find(".intrinsics.cy") != std::string::npos)
                        return cam.intrinsics.cy > 0.0 ? cam.intrinsics.cy : cam.intrinsics.heightPx * 0.5;
                    if (key.find(".intrinsics.k1") != std::string::npos) return cam.intrinsics.k1;
                    if (key.find(".intrinsics.k2") != std::string::npos) return cam.intrinsics.k2;
                    if (key.find(".intrinsics.k3") != std::string::npos) return cam.intrinsics.k3;
                    if (key.find(".intrinsics.p1") != std::string::npos) return cam.intrinsics.p1;
                    if (key.find(".intrinsics.p2") != std::string::npos) return cam.intrinsics.p2;
                    if (key.find(".exposureTimeMs") != std::string::npos) return cam.optics.exposureTimeMs;
                    if (key.find(".gain") != std::string::npos) return cam.optics.gain;
                    break;
                }
            }
            return spec->priorMean;
        }
        return 0.0;
    }

    void CalibrationConfiguratorApp::SetMaterialOverride(
        const std::string& matName, double density, double friction, double restitution)
    {
        auto& subCal = m_draftOverlay.subsystems["materials"];
        subCal.enabled = true;
        subCal.fitMode = "interactive_draft";
        subCal.sourceSha256 = m_sourceHashes.GetSubsystemHash("materials");
        for (auto& mo : subCal.materialOverrides)
        {
            if (mo.name == matName)
            {
                mo.densityKgM3 = density;
                mo.friction = friction;
                mo.restitution = restitution;
                m_draftOverlay.SetSubsystemCalibration("materials", subCal, m_sourceHashes);
                m_simNeedsRebuild = true;
                return;
            }
        }
        Calibration::MaterialScalarOverride mo;
        mo.name = matName;
        mo.densityKgM3 = density;
        mo.friction = friction;
        mo.restitution = restitution;
        subCal.materialOverrides.push_back(std::move(mo));
        m_draftOverlay.SetSubsystemCalibration("materials", subCal, m_sourceHashes);
        m_simNeedsRebuild = true;
    }

    void CalibrationConfiguratorApp::SetMaterialPairOverride(const Calibration::MaterialPairOverride& pair)
    {
        auto& subCal = m_draftOverlay.subsystems["materials"];
        subCal.enabled = true;
        subCal.fitMode = "interactive_draft";
        subCal.sourceSha256 = m_sourceHashes.GetSubsystemHash("materials");
        auto samePair = [&](const Calibration::MaterialPairOverride& p) {
            return (p.materialA == pair.materialA && p.materialB == pair.materialB) ||
                   (p.materialA == pair.materialB && p.materialB == pair.materialA);
        };
        for (auto& existing : subCal.materialPairs)
        {
            if (samePair(existing))
            {
                existing = pair;
                m_draftOverlay.SetSubsystemCalibration("materials", subCal, m_sourceHashes);
                m_simNeedsRebuild = true;
                return;
            }
        }
        subCal.materialPairs.push_back(pair);
        m_draftOverlay.SetSubsystemCalibration("materials", subCal, m_sourceHashes);
        m_simNeedsRebuild = true;
    }

    void CalibrationConfiguratorApp::SetDraftParamSI(const std::string& subsystem, const std::string& key, double siValue)
    {
        const double clamped = Calibration::CalibrationParameterRegistry::ClampToBounds(key, siValue);
        auto subCal = m_draftOverlay.subsystems[subsystem];
        subCal.enabled = true;
        subCal.fitMode = "interactive_draft";
        subCal.sourceSha256 = m_sourceHashes.GetSubsystemHash(subsystem);

        Calibration::CalibratedParamEntry entry;
        entry.siValue = clamped;
        entry.value = clamped;
        if (const auto* spec = Calibration::CalibrationParameterRegistry::FindSpec(key))
        {
            entry.unit = spec->unit;
        }
        subCal.parameters[key] = entry;
        m_draftOverlay.SetSubsystemCalibration(subsystem, subCal, m_sourceHashes);
        m_replayDirty = true;
        m_simNeedsRebuild = true;
        RunReplayNow();
    }

    void CalibrationConfiguratorApp::DiscardParamToPrior(const std::string& subsystem, const std::string& key)
    {
        auto it = m_draftOverlay.subsystems.find(subsystem);
        if (it != m_draftOverlay.subsystems.end())
        {
            it->second.parameters.erase(key);
            if (it->second.parameters.empty() && it->second.materialOverrides.empty() && it->second.materialPairs.empty())
            {
                m_draftOverlay.subsystems.erase(it);
            }
        }
        m_replayDirty = true;
        m_simNeedsRebuild = true;
        RunReplayNow();
    }

    bool CalibrationConfiguratorApp::SaveDraftCalibratedOverlay(std::string* outError)
    {
        std::string err;
        if (m_draftOverlay.SaveToFile(m_exportPathBuf, &err))
        {
            m_diskOverlay = m_draftOverlay;
            m_statusBanner = "Saved calibrated.json atomically to " + std::string(m_exportPathBuf);
            return true;
        }
        if (outError) *outError = err;
        m_statusBanner = "Save failed: " + err;
        return false;
    }

    void CalibrationConfiguratorApp::EnterManualCompareMode()
    {
        if (!m_hasBundle)
        {
            m_statusBanner = "Load or run a calibration bundle first to enter Manual Comparison Mode.";
            return;
        }
        m_baselineCompareOverlay = m_draftOverlay;
        const auto baseRes = EvaluateReplayForOverlay(m_baselineCompareOverlay, m_realBundle, m_replayOnGround);
        m_baselineSimBundle = Calibration::CalibrationPoseReconstructor::ReplayResultToBundle(m_realBundle, baseRes);
        m_baselineFullRms = baseRes.metrics;
        const size_t split = m_realBundle.GetTrainEndIndex();
        const size_t actualSplit = std::min(split, baseRes.predicted.size());
        std::vector<Calibration::ReplayPredictedPoint> holdSlice(
            baseRes.predicted.begin() + actualSplit,
            baseRes.predicted.end());
        m_baselineHoldoutRms = Calibration::ReplayRunner::ComputeRms(m_realBundle, holdSlice, actualSplit);
        m_manualCompareActive = true;
        RunReplayNow();
        m_statusBanner = "Manual Comparison Mode active: edit Draft Manual parameters and check Closer/Farther RMS delta.";
    }

    void CalibrationConfiguratorApp::KeepManualChanges()
    {
        m_manualCompareActive = false;
        m_statusBanner = "Kept manual draft changes.";
    }

    void CalibrationConfiguratorApp::DiscardManualChanges()
    {
        if (m_manualCompareActive)
        {
            m_draftOverlay = m_baselineCompareOverlay;
            m_manualCompareActive = false;
            m_replayDirty = true;
            m_simNeedsRebuild = true;
            RunReplayNow();
            m_statusBanner = "Discarded manual edits back to pre-compare baseline.";
        }
    }

    double CalibrationConfiguratorApp::GetCompareRmsDelta() const
    {
        if (!m_manualCompareActive || !m_hasBundle) return 0.0;
        return ComputePrimaryRms(m_realBundle, m_fullRms) - ComputePrimaryRms(m_realBundle, m_baselineFullRms);
    }

    void CalibrationConfiguratorApp::RevertDraftToDisk()
    {
        m_draftOverlay = m_diskOverlay;
        m_hasFitReport = false;
        m_manualCompareActive = false;
        m_autoFitValuesSI.clear();
        m_replayDirty = true;
        m_simNeedsRebuild = true;
        RunReplayNow();
        m_statusBanner = "Reverted draft parameters back to saved calibrated.json.";
    }

    void CalibrationConfiguratorApp::OnStreamRecordingStarted(const Recording::Recording& rec)
    {
        const auto state = m_streamClient.GetState();
        RecordingEntry entry;
        entry.recording = rec;
        entry.recordingId = state.recordingId;
        entry.live = true;
        entry.includeInFit = true;
        std::snprintf(entry.labelBuf, sizeof(entry.labelBuf), "%s", rec.label.c_str());
        m_recordings.push_back(std::move(entry));
        m_statusBanner = "Recording '" + rec.label + "' started (robot-driven test).";
    }

    void CalibrationConfiguratorApp::OnStreamRecordingFinished(const Recording::Recording& rec)
    {
        // Find the live entry (or append if we connected mid-test).
        size_t idx = m_recordings.size();
        for (size_t i = 0; i < m_recordings.size(); ++i)
        {
            if (m_recordings[i].live)
            {
                idx = i;
                break;
            }
        }
        if (idx == m_recordings.size())
        {
            RecordingEntry entry;
            entry.recordingId = m_streamClient.GetState().recordingId;
            m_recordings.push_back(std::move(entry));
            idx = m_recordings.size() - 1;
        }
        auto& entry = m_recordings[idx];
        const std::string editedLabel = entry.labelDirty ? entry.labelBuf : "";
        entry.recording = rec;
        if (!editedLabel.empty())
        {
            entry.recording.label = editedLabel;
        }
        entry.live = false;
        entry.gateFrameCount = static_cast<size_t>(-1);
        std::snprintf(entry.labelBuf, sizeof(entry.labelBuf), "%s",
                      entry.recording.label.c_str());
        entry.labelDirty = false;
        RefreshFitGateNotes();

        // Auto-pipeline: backfill -> bundle verify -> save -> optional fit.
        // Crash/disconnect-finalized recordings skip transfers (robot gone);
        // FMS-enabled skips them too (never transfer at an event).
        PipelineJob job;
        job.recordingId = entry.recordingId;
        const bool robotGone = rec.finalizedBy.rfind("desktop-", 0) == 0;
        if (robotGone)
        {
            entry.pipelineNote = "Finalized by " + rec.finalizedBy +
                                 "; bundle unverified, still fittable.";
            job.stage = PipelineJob::Stage::Save;
        }
        else if (m_streamClient.IsFmsEnabled())
        {
            entry.pipelineNote = "FMS-enabled: backfill/bundle skipped; saved "
                                 "live copy unverified.";
            job.stage = PipelineJob::Stage::Save;
        }
        else
        {
            job.stage = PipelineJob::Stage::BackfillWait;
            job.stageDeadline = std::chrono::steady_clock::now() +
                                std::chrono::milliseconds(2500);
            std::vector<std::pair<uint32_t, uint32_t>> ranges;
            for (const auto& gap : rec.gaps)
            {
                ranges.push_back({gap.fromSeq, gap.toSeq});
            }
            std::string err;
            if (!ranges.empty() &&
                !m_streamClient.RequestBackfill(ranges, entry.recordingId, &err))
            {
                entry.pipelineNote = "Backfill not sent: " + err;
                job.stage = PipelineJob::Stage::BundleWait;
                job.stageDeadline = std::chrono::steady_clock::now() +
                                    std::chrono::milliseconds(6000);
            }
            else if (ranges.empty())
            {
                job.stage = PipelineJob::Stage::BundleWait;
                job.stageDeadline = std::chrono::steady_clock::now() +
                                    std::chrono::milliseconds(6000);
            }
        }
        m_pipelineJobs.push_back(job);
        m_statusBanner = "Recording '" + entry.recording.label + "' finished (" +
                         std::to_string(rec.frames.size()) + " frames, " +
                         std::to_string(rec.gaps.size()) + " gap span(s)). " +
                         entry.pipelineNote;
    }

    std::string CalibrationConfiguratorApp::SaveRecordingEntry(size_t entryIdx, std::string* outError)
    {
        if (entryIdx >= m_recordings.size())
        {
            if (outError) *outError = "No such recording.";
            return {};
        }
        auto& entry = m_recordings[entryIdx];
        entry.recording.robotDir = m_robotDirBuf;
        std::filesystem::path dir;
        if (!entry.savedDir.empty())
        {
            dir = entry.savedDir; // rename/re-save in place
        }
        else
        {
            const std::filesystem::path base =
                std::filesystem::path(m_robotDirBuf) / "calibration_runs";
            dir = base / (SanitizeLabelForPath(entry.recording.label) + "_" +
                          UtcCompactNow());
            std::error_code ec;
            int suffix = 2;
            while (std::filesystem::exists(dir, ec))
            {
                dir = base / (SanitizeLabelForPath(entry.recording.label) + "_" +
                              UtcCompactNow() + "_" + std::to_string(suffix++));
            }
        }
        std::string err;
        if (!Recording::SaveRecording(dir.string(), entry.recording, &err))
        {
            if (outError) *outError = err;
            return {};
        }
        entry.savedDir = dir.string();
        return entry.savedDir;
    }

    void CalibrationConfiguratorApp::AdvanceRecordingPipeline()
    {
        if (m_pipelineJobs.empty()) return;
        const auto now = std::chrono::steady_clock::now();
        std::vector<PipelineJob> remaining;
        for (auto job : m_pipelineJobs)
        {
            size_t idx = m_recordings.size();
            for (size_t i = m_recordings.size(); i-- > 0;)
            {
                if (m_recordings[i].recordingId == job.recordingId &&
                    !m_recordings[i].live)
                {
                    idx = i;
                    break;
                }
            }
            if (idx == m_recordings.size())
            {
                continue; // entry deleted; drop the job
            }
            auto& entry = m_recordings[idx];
            bool keep = true;
            switch (job.stage)
            {
            case PipelineJob::Stage::BackfillWait:
            {
                // Backfill frames merge into the client's retained copy;
                // pull the freshest gaps/frames from it.
                Recording::Recording fresh;
                if (m_streamClient.GetLiveRecording(fresh) &&
                    fresh.frames.size() >= entry.recording.frames.size())
                {
                    const std::string label = entry.recording.label;
                    entry.recording = fresh;
                    entry.recording.label = label;
                }
                if (m_streamClient.GetCurrentGaps().empty() || now >= job.stageDeadline)
                {
                    if (!m_streamClient.GetCurrentGaps().empty())
                    {
                        entry.pipelineNote =
                            "Backfill incomplete; remaining gaps stay marked dropped.";
                    }
                    job.stage = PipelineJob::Stage::BundleWait;
                    job.stageDeadline = now + std::chrono::milliseconds(6000);
                }
                break;
            }
            case PipelineJob::Stage::BundleWait:
            {
                if (m_streamClient.IsFmsEnabled())
                {
                    entry.pipelineNote = "FMS-enabled: bundle download skipped; "
                                         "saved live copy unverified.";
                    job.stage = PipelineJob::Stage::Save;
                    break;
                }
                if (!job.bundleRequested)
                {
                    std::string err;
                    if (!m_streamClient.StartBundleDownload(job.recordingId, &err))
                    {
                        entry.pipelineNote = "Bundle not requested: " + err;
                        job.stage = PipelineJob::Stage::Save;
                        break;
                    }
                    job.bundleRequested = true;
                }
                const auto status = m_streamClient.GetBundleDownloadStatus();
                if (status == Calibration::BananaSimStreamClient::BundleDownloadStatus::Complete)
                {
                    Recording::Recording verified;
                    std::string err;
                    const std::string label = entry.recording.label;
                    if (m_streamClient.TakeDownloadedBundle(verified, &err))
                    {
                        entry.recording = verified;
                        entry.recording.label = label;
                        entry.pipelineNote = "Bundle SHA-256 verified.";
                        if (!entry.recording.gaps.empty())
                        {
                            entry.pipelineNote +=
                                " Truncated/gapped: " +
                                std::to_string(entry.recording.gaps.size()) +
                                " gap span(s) remain marked dropped.";
                        }
                    }
                    else
                    {
                        if (!verified.frames.empty())
                        {
                            entry.recording = verified;
                            entry.recording.label = label;
                        }
                        entry.pipelineNote = "Bundle unverified: " + err;
                    }
                    entry.gateFrameCount = static_cast<size_t>(-1);
                    RefreshFitGateNotes();
                    job.stage = PipelineJob::Stage::Save;
                }
                else if (now >= job.stageDeadline)
                {
                    if (job.bundleRetries < 2)
                    {
                        ++job.bundleRetries;
                        job.stageDeadline = now + std::chrono::milliseconds(4000);
                        std::string err;
                        // Whole-bundle re-request recovers missing chunks.
                        m_streamClient.StartBundleDownload(job.recordingId, &err);
                    }
                    else
                    {
                        Recording::Recording unverified;
                        std::string err;
                        const std::string label = entry.recording.label;
                        m_streamClient.TakeDownloadedBundle(unverified, &err);
                        if (!unverified.frames.empty())
                        {
                            entry.recording = unverified;
                            entry.recording.label = label;
                        }
                        entry.pipelineNote =
                            "Bundle download timed out; saved live copy unverified.";
                        job.stage = PipelineJob::Stage::Save;
                    }
                }
                break;
            }
            case PipelineJob::Stage::Save:
            {
                std::string err;
                const std::string saved = SaveRecordingEntry(idx, &err);
                if (saved.empty())
                {
                    entry.pipelineNote += " Save failed: " + err;
                    m_statusBanner = "Recording save failed: " + err;
                }
                else
                {
                    m_statusBanner = "Saved recording '" + entry.recording.label +
                                     "' to " + saved + " (" +
                                     (entry.recording.bundleVerified
                                          ? "bundle verified"
                                          : "UNVERIFIED") +
                                     ").";
                }
                job.stage = PipelineJob::Stage::Done;
                keep = false;
                if (m_autoFitAfterTest && entry.includeInFit &&
                    !m_fitRunning.load())
                {
                    std::string fitErr;
                    StartGroupedFit(false, &fitErr);
                }
                break;
            }
            case PipelineJob::Stage::Done:
                keep = false;
                break;
            }
            if (keep)
            {
                remaining.push_back(job);
            }
        }
        m_pipelineJobs = std::move(remaining);
    }

    void CalibrationConfiguratorApp::Tick(double wallDeltaS)
    {
        if (m_simSession.IsRunning())
        {
            if (m_simNeedsRebuild && m_hasRobot)
            {
                std::string simErr;
                Robot::Schema::MaterialLibrary effMats = m_baseMaterials;
                m_draftOverlay.ApplyToMaterialLibrary(effMats, m_sourceHashes, true);
                m_simSession.Rebuild(m_manifest, m_sidecar, effMats, m_draftOverlay, m_sourceHashes, simErr);
                m_simNeedsRebuild = false;
            }
            m_simSession.StepFrame(wallDeltaS);
        }

        m_streamClient.Poll();

        const bool connected = m_streamClient.IsConnected();
        if (connected != m_wasConnected)
        {
            m_wasConnected = connected;
            RefreshDynamicPages();
        }
        // Vision pages follow schema registration; refresh when it changes.
        if (m_streamClient.HasSchema())
        {
            const auto schema = m_streamClient.GetSchema();
            if (schema.hash != m_lastSchemaHash ||
                schema.bootId != m_lastSchemaBootId ||
                schema.limelights.size() != m_lastSchemaLimelightCount)
            {
                m_lastSchemaHash = schema.hash;
                m_lastSchemaBootId = schema.bootId;
                m_lastSchemaLimelightCount = schema.limelights.size();
                RefreshDynamicPages();
            }
        }
        // Live frames for plots (dedupe backfill re-sends by recording+seq).
        for (auto& frame : m_streamClient.DrainFrames())
        {
            const uint64_t key = (static_cast<uint64_t>(frame.recordingId) << 32) |
                                 frame.seq;
            if (m_liveFrameKeys.count(key)) continue;
            m_liveFrameKeys[key] = true;
            m_liveFrames.push_back(std::move(frame));
        }
        if (m_liveFrames.size() > 20000)
        {
            const size_t drop = m_liveFrames.size() - 20000;
            for (size_t i = 0; i < drop; ++i)
            {
                m_liveFrameKeys.erase(
                    (static_cast<uint64_t>(m_liveFrames[i].recordingId) << 32) |
                    m_liveFrames[i].seq);
            }
            m_liveFrames.erase(m_liveFrames.begin(), m_liveFrames.begin() + drop);
        }
        // Keep the live entry's frame count/gaps current for the list UI.
        if (m_streamClient.HasLiveRecording())
        {
            Recording::Recording live;
            if (m_streamClient.GetLiveRecording(live))
            {
                for (auto& entry : m_recordings)
                {
                    if (entry.live &&
                        (entry.recording.frames.size() != live.frames.size() ||
                         entry.recording.label != live.label ||
                         entry.recording.active != live.active))
                    {
                        entry.recording = live;
                        if (!entry.labelDirty)
                        {
                            std::snprintf(entry.labelBuf, sizeof(entry.labelBuf),
                                          "%s", live.label.c_str());
                        }
                        break;
                    }
                }
            }
        }
        AdvanceRecordingPipeline();

        if (m_playing && m_hasBundle && m_realBundle.samples.size() >= 2)
        {
            const double tStart = m_realBundle.samples.front().timestampS;
            const double tEnd = m_realBundle.samples.back().timestampS;
            m_currentTimeS += wallDeltaS * static_cast<double>(m_playbackSpeed);
            if (m_currentTimeS > tEnd)
            {
                if (m_loop)
                {
                    m_currentTimeS = tStart;
                }
                else
                {
                    m_currentTimeS = tEnd;
                    m_playing = false;
                }
            }
        }

        if (m_llFetchDone.exchange(false))
        {
            if (m_llFetchThread.joinable()) m_llFetchThread.join();
            bool ok = false;
            std::string err, camName;
            Calibration::LimelightFetchedCalibration fetched;
            {
                std::lock_guard<std::mutex> lock(m_llFetchMutex);
                ok = m_llFetchOk;
                err = m_llFetchError;
                camName = m_llFetchCameraName;
                fetched = m_llFetched;
            }
            if (ok)
            {
                m_llFetchResultOk = true;
                m_llFetchResult = "Fetched from " + m_llFetchHost + ":5807" +
                    (fetched.calSource.empty() ? std::string()
                                               : " (lens calibration: " + fetched.calSource + ")") +
                    ". Values below are in the draft; Accept & Save writes them.";
                ApplyFetchedLimelightCalibration(camName, fetched);
            }
            else
            {
                m_llFetchResultOk = false;
                m_llFetchResult = "Could not reach " + m_llFetchHost +
                    ":5807 - no values changed. Draft values are only what you "
                    "fetched or set manually; the Preset Prior column is an "
                    "estimate, not a measurement. (" + err + ")";
                m_llFetchSummary.clear();
                m_statusBanner = "Limelight fetch failed: " + err;
            }
        }

        if (m_fitDone.exchange(false))
        {
            if (m_fitThread.joinable()) m_fitThread.join();
            std::vector<PendingFitResult> completed;
            {
                std::lock_guard<std::mutex> lock(m_fitMutex);
                completed = std::move(m_pendingFits);
                m_pendingFits.clear();
            }
            for (auto& res : completed)
            {
                CommitFitResult(std::move(res));
            }
        }

        if (m_replayDirty)
        {
            RunReplayNow();
        }
    }


    void CalibrationConfiguratorApp::RenderConnectionCard()
    {
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f), "CONNECTION");
        ImGui::Checkbox("Connect by Team #", &m_useTeamNumber);
        if (m_useTeamNumber)
        {
            ImGui::SetNextItemWidth(140.0f);
            ImGui::InputInt("Team", &m_teamNumber);
        }
        else
        {
            ImGui::SetNextItemWidth(140.0f);
            ImGui::InputText("Host", m_hostBuf, sizeof(m_hostBuf));
            ImGui::SameLine();
            ImGui::SetNextItemWidth(70.0f);
            ImGui::InputInt("Port", &m_port, 0);
        }
        if (ImGui::Button(m_streamClient.IsConnected() ? "Reconnect" : "Connect"))
        {
            if (m_useTeamNumber)
            {
                m_streamClient.ConnectToTeam(
                    static_cast<unsigned int>(std::max(0, m_teamNumber)));
            }
            else
            {
                m_streamClient.ConnectToHost(
                    m_hostBuf, static_cast<unsigned int>(std::max(1, m_port)));
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Disconnect"))
        {
            m_streamClient.Disconnect();
        }
        ImGui::SameLine();
        const bool alive = m_streamClient.IsRobotAlive();
        ImGui::TextColored(
            alive ? ImVec4(0.35f, 0.95f, 0.45f, 1.0f)
                  : ImVec4(0.75f, 0.50f, 0.45f, 1.0f),
            "%s", alive ? "ROBOT ALIVE" : (m_streamClient.IsConnected()
                                               ? "CONNECTED, NO STREAM"
                                               : "OFFLINE"));

        const auto state = m_streamClient.GetState();
        if (m_streamClient.HasSchema())
        {
            const auto schema = m_streamClient.GetSchema();
            ImGui::TextWrapped("Robot: %s  |  schema hash %08x  |  boot %u",
                               schema.robotName.c_str(), schema.hash,
                               schema.bootId);
            ImGui::TextDisabled("%zu mechanism(s), %zu channel(s)%s, %zu limelight(s)",
                                schema.mechanisms.size(), schema.ChannelCount(),
                                schema.hasPose ? ", pose" : "",
                                schema.limelights.size());
        }
        else
        {
            ImGui::TextDisabled("No schema yet (robot recorder not streaming).");
        }
        if (state.hasState)
        {
            const char* recState =
                state.recordingState == Calibration::BananaSimStreamState::RecordingState::Recording
                    ? "RECORDING"
                    : (state.recordingState == Calibration::BananaSimStreamState::RecordingState::Ready
                           ? "READY"
                           : "IDLE");
            ImGui::TextWrapped("Mode: %s (%s)  |  recording: %s%s",
                               state.mode.empty() ? "?" : state.mode.c_str(),
                               state.enabled ? "enabled" : "disabled", recState,
                               state.recordingLabel.empty()
                                   ? ""
                                   : (" '" + state.recordingLabel + "'").c_str());
            if (state.fmsConnected)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.20f, 1.0f),
                                   "FMS connected%s: %s match %d (%s)%s",
                                   state.fmsEnabled ? " + ENABLED" : "",
                                   state.fmsMatchType.c_str(), state.fmsMatchNumber,
                                   state.fmsAlliance.c_str(),
                                   state.fmsEnabled
                                       ? " - transfers paused"
                                       : "");
            }
            for (const auto& flag : state.softLimitFlags)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.20f, 1.0f),
                                   "Soft limit: %s (flagged only, robot owns safety)",
                                   flag.c_str());
            }
        }
        if (m_streamClient.HasClockOffset())
        {
            ImGui::TextDisabled("Clock offset estimate: %+.3f s (desktop - robot FPGA)",
                                m_streamClient.GetClockOffsetS());
        }
        const std::string streamErr = m_streamClient.GetLastError();
        if (!streamErr.empty())
        {
            ImGui::TextWrapped("Stream: %s", streamErr.c_str());
        }
        ImGui::Checkbox("Auto-fit after each test", &m_autoFitAfterTest);
        ImGui::TextDisabled("Tests run from robot code (Test mode). This app only listens.");
    }

    void CalibrationConfiguratorApp::RenderMechanismCheck()
    {
        if (!m_streamClient.HasSchema())
        {
            return;
        }
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f),
                           "MECHANISM CHECK (report only)");
        const auto schema = m_streamClient.GetSchema();
        for (const auto& mech : schema.mechanisms)
        {
            const std::string family = MechanismFamily(mech.kind);
            std::string verdict;
            ImVec4 color(0.35f, 0.95f, 0.45f, 1.0f);
            if (family == "electrical")
            {
                verdict = "OK - electrical";
            }
            else if (family == "pose")
            {
                verdict = "OK - pose";
            }
            else if (family == "limelight")
            {
                bool found = false;
                for (const auto& c : m_sidecar.cameras)
                {
                    if (c.name == mech.name) found = true;
                }
                verdict = found ? "OK - limelight"
                                : "WARN - no sidecar camera with this name";
                if (!found) color = ImVec4(1.0f, 0.72f, 0.20f, 1.0f);
            }
            else if (family == "swerve")
            {
                if (!m_sidecar.swerve.modules.empty())
                {
                    verdict = "OK - swerve";
                }
                else
                {
                    verdict = "WARN - no swerve modules in sidecar";
                    color = ImVec4(1.0f, 0.72f, 0.20f, 1.0f);
                }
            }
            else if (family == "coupling")
            {
                bool found = false;
                for (const auto& c : m_sidecar.couplings)
                {
                    if (c.name == mech.name) found = true;
                }
                verdict = found ? "OK - coupling"
                                : "WARN - name not in sidecar couplings";
                if (!found) color = ImVec4(1.0f, 0.72f, 0.20f, 1.0f);
            }
            else
            {
                const Robot::Schema::MechanismConfig* match = nullptr;
                for (const auto& m : m_sidecar.mechanisms)
                {
                    if (m.name == mech.name)
                    {
                        match = &m;
                        break;
                    }
                }
                if (!match)
                {
                    verdict = "WARN - unknown name (not in sidecar.json)";
                    color = ImVec4(1.0f, 0.72f, 0.20f, 1.0f);
                }
                else if (MechanismFamily(match->role) != family)
                {
                    verdict = "WARN - role mismatch: schema kind '" + mech.kind +
                              "' vs sidecar role '" + match->role + "'";
                    color = ImVec4(1.0f, 0.72f, 0.20f, 1.0f);
                }
                else
                {
                    verdict = "OK - " + match->role;
                }
            }
            ImGui::PushStyleColor(ImGuiCol_Text, color);
            ImGui::TextWrapped("%s %s (%s)", verdict.c_str(),
                               mech.name.c_str(), mech.kind.c_str());
            ImGui::PopStyleColor();
        }
        std::string missingNames;
        for (const auto& m : m_sidecar.mechanisms)
        {
            bool registered = false;
            for (const auto& mech : schema.mechanisms)
            {
                if (mech.name == m.name) registered = true;
            }
            if (!registered)
            {
                if (!missingNames.empty()) missingNames += ", ";
                missingNames += m.name;
            }
        }
        for (const auto& c : m_sidecar.cameras)
        {
            bool registered = false;
            for (const auto& mech : schema.mechanisms)
            {
                if (mech.name == c.name) registered = true;
            }
            if (!registered)
            {
                if (!missingNames.empty()) missingNames += ", ";
                missingNames += c.name + " (camera)";
            }
        }
        if (!missingNames.empty())
        {
            ImGui::PushStyleColor(ImGuiCol_Text,
                                  ImVec4(1.0f, 0.72f, 0.20f, 1.0f));
            ImGui::TextWrapped(
                "WARN - in sidecar but not registered in robot code: %s",
                missingNames.c_str());
            ImGui::PopStyleColor();
        }
        ImGui::TextDisabled("Nothing is written to the sidecar; fix names/roles in robot code or the configurator.");
    }

    void CalibrationConfiguratorApp::RenderRecordingsList()
    {
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f),
                           "RECORDINGS (%zu)", m_recordings.size());
        if (m_recordings.empty())
        {
            ImGui::TextWrapped("No recordings yet. Enable Test mode on the robot; "
                               "each enable becomes one labeled recording here. "
                               "Or load a v3 recording folder / legacy bundle below.");
            return;
        }
        RefreshFitGateNotes();
        const float listH = std::min(360.0f, 108.0f * static_cast<float>(m_recordings.size()) + 8.0f);
        ImGui::BeginChild("##RecordingsList", ImVec2(-1.0f, listH), true);
        int deleteIdx = -1;
        for (size_t i = 0; i < m_recordings.size(); ++i)
        {
            auto& entry = m_recordings[i];
            ImGui::PushID(static_cast<int>(i));
            if (entry.live)
            {
                ImGui::TextColored(ImVec4(0.95f, 0.35f, 0.35f, 1.0f), "LIVE");
                ImGui::SameLine();
            }
            ImGui::Checkbox("include in fit", &entry.includeInFit);
            ImGui::SetNextItemWidth(-1.0f);
            if (ImGui::InputText("##label", entry.labelBuf, sizeof(entry.labelBuf)))
            {
                entry.labelDirty = true;
            }
            if (entry.labelDirty && !entry.live)
            {
                if (ImGui::Button("Rename"))
                {
                    entry.recording.label = entry.labelBuf;
                    entry.labelDirty = false;
                    if (!entry.savedDir.empty())
                    {
                        std::string err;
                        if (SaveRecordingEntry(i, &err).empty())
                        {
                            m_statusBanner = "Rename save failed: " + err;
                        }
                        else
                        {
                            m_statusBanner = "Renamed recording to '" +
                                             entry.recording.label + "'.";
                        }
                    }
                }
                ImGui::SameLine();
            }
            std::string active;
            for (const auto& a : entry.recording.active)
            {
                if (!active.empty()) active += ", ";
                active += a;
            }
            ImGui::TextWrapped("active: %s", active.empty() ? "(all)" : active.c_str());
            ImGui::TextWrapped("%zu frames, %zu gap span(s), %s, finalized by %s",
                               entry.recording.frames.size(),
                               entry.recording.gaps.size(),
                               entry.recording.bundleVerified ? "bundle VERIFIED"
                                                              : "bundle unverified",
                               entry.recording.finalizedBy.empty()
                                   ? "-"
                                   : entry.recording.finalizedBy.c_str());
            if (!entry.savedDir.empty())
            {
                ImGui::TextDisabled("%s", entry.savedDir.c_str());
            }
            if (!entry.pipelineNote.empty())
            {
                ImGui::TextWrapped("%s", entry.pipelineNote.c_str());
            }
            bool anyGateFail = false;
            std::string excludedNames;
            int excludedCount = 0;
            for (const auto& [mech, reasons] : entry.gateReasons)
            {
                if (!reasons.empty())
                {
                    anyGateFail = true;
                    ++excludedCount;
                    if (!excludedNames.empty()) excludedNames += ", ";
                    excludedNames += mech;
                }
            }
            if (anyGateFail)
            {
                ImGui::PushStyleColor(ImGuiCol_Text,
                                      ImVec4(1.0f, 0.72f, 0.20f, 1.0f));
                ImGui::TextWrapped(
                    "Fit gates excluded %d mechanism(s) (did not move "
                    "enough to fit): %s",
                    excludedCount, excludedNames.c_str());
                ImGui::PopStyleColor();
                if (ImGui::CollapsingHeader("Fit gate details"))
                {
                    for (const auto& [mech, reasons] : entry.gateReasons)
                    {
                        for (const auto& reason : reasons)
                        {
                            ImGui::TextWrapped("%s: %s", mech.c_str(),
                                               reason.c_str());
                        }
                    }
                }
            }
            if (anyGateFail && !entry.live)
            {
                ImGui::Checkbox("Override fit gates for this recording",
                                &entry.gateOverride);
            }
            if (!entry.live)
            {
                if (ImGui::Button("Load for replay"))
                {
                    std::string mechName = entry.recording.active.empty()
                                               ? std::string{}
                                               : entry.recording.active.front();
                    if (mechName.empty() &&
                        !entry.recording.schema.mechanisms.empty())
                    {
                        mechName = entry.recording.schema.mechanisms.front().name;
                    }
                    if (!mechName.empty())
                    {
                        std::string warn;
                        auto bundle = Recording::ToLegacyBundle(
                            entry.recording, mechName, m_sidecar,
                            Recording::ReplayInputPolicy::Auto, &warn);
                        if (!bundle.samples.empty())
                        {
                            LoadBundle(std::move(bundle));
                        }
                        if (!warn.empty()) m_statusBanner = warn;
                    }
                }
                ImGui::SameLine();
                if (!entry.confirmDelete)
                {
                    if (ImGui::Button("Delete"))
                    {
                        entry.confirmDelete = true;
                    }
                }
                else
                {
                    ImGui::TextWrapped("Move to calibration_runs/backups/?");
                    if (ImGui::Button("Confirm delete-to-backup"))
                    {
                        deleteIdx = static_cast<int>(i);
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Cancel"))
                    {
                        entry.confirmDelete = false;
                    }
                }
            }
            ImGui::Separator();
            ImGui::PopID();
        }
        ImGui::EndChild();
        if (deleteIdx >= 0)
        {
            auto& entry = m_recordings[deleteIdx];
            if (!entry.savedDir.empty())
            {
                std::error_code ec;
                const std::filesystem::path src(entry.savedDir);
                const std::filesystem::path backupBase =
                    std::filesystem::path(m_robotDirBuf) / "calibration_runs" / "backups";
                std::filesystem::create_directories(backupBase, ec);
                std::filesystem::path dst =
                    backupBase / (src.filename().string() + "_" + UtcCompactNow());
                std::filesystem::rename(src, dst, ec);
                if (ec)
                {
                    m_statusBanner = "Delete-to-backup failed: " + ec.message();
                    entry.confirmDelete = false;
                    return;
                }
                m_statusBanner = "Moved recording to backup " + dst.string();
            }
            m_recordings.erase(m_recordings.begin() + deleteIdx);
        }
    }

    void CalibrationConfiguratorApp::RenderFitGroupingControls()
    {
        // Per-mechanism replay-input selector for grouped fits (Q15).
        std::set<std::string> mechs;
        for (const auto& entry : m_recordings)
        {
            if (!entry.includeInFit) continue;
            if (!entry.recording.active.empty())
            {
                for (const auto& a : entry.recording.active) mechs.insert(a);
            }
            else
            {
                for (const auto& m : entry.recording.schema.mechanisms)
                {
                    mechs.insert(m.name);
                }
            }
        }
        if (mechs.empty())
        {
            return;
        }
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f),
                           "FIT GROUPING (by active mechanism)");
        for (const auto& mech : mechs)
        {
            int& policyIdx = m_replayPolicyIdx[mech];
            ImGui::TextWrapped("%s", mech.c_str());
            ImGui::SetNextItemWidth(-1.0f);
            ImGui::Combo(("##policy_" + mech).c_str(), &policyIdx,
                         "Auto\0Applied V (measured, no re-sag)\0Command\0");
        }
        ImGui::TextDisabled("Fitted values come from recordings. The Preset Prior "
                            "column is an estimate, not a measurement.");
    }

    void CalibrationConfiguratorApp::RenderLeftWizardPanel(float width)
    {
        ImGui::BeginChild("##LeftWizard", ImVec2(width, 0.0f), true);
        ImGui::PushTextWrapPos(0.0f);

        ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f), "1. ROBOT TARGET (Read-Only)");
        ImGui::SetNextItemWidth(-125.0f);
        ImGui::InputText("##RobotDir", m_robotDirBuf, sizeof(m_robotDirBuf));
        ImGui::SameLine();
        if (ImGui::Button("Load##LoadRob"))
        {
            LoadRobotDirectory(m_robotDirBuf);
        }
#ifdef _WIN32
        ImGui::SameLine();
        if (ImGui::Button("Browse"))
        {
            const std::string chosen = ShowBrowseRobotFolderDialog(m_robotDirBuf);
            if (!chosen.empty())
            {
                LoadRobotDirectory(chosen);
            }
        }
#endif
        if (!m_robotPresetDirs.empty())
        {
            const char* curLabel = m_hasRobot && !m_manifest.robotName.empty() ? m_manifest.robotName.c_str() : "Select Robot";
            ImGui::SetNextItemWidth(-1.0f);
            if (ImGui::BeginCombo("##RobPresets", curLabel))
            {
                for (const auto& dir : m_robotPresetDirs)
                {
                    const bool sel = (dir == std::string(m_robotDirBuf));
                    const std::string leaf = std::filesystem::path(dir).filename().string();
                    if (ImGui::Selectable((leaf + "  (" + dir + ")").c_str(), sel))
                    {
                        LoadRobotDirectory(dir);
                    }
                }
                ImGui::EndCombo();
            }
        }
        if (!m_recentRobots.empty() && ImGui::BeginCombo("##RecentRobots", "Recent Robots..."))
        {
            for (const auto& dir : m_recentRobots)
            {
                if (ImGui::Selectable(dir.c_str(), dir == std::string(m_robotDirBuf)))
                {
                    LoadRobotDirectory(dir);
                }
            }
            ImGui::EndCombo();
        }

        if (m_hasRobot && !m_pages.empty())
        {
            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.45f, 0.90f, 0.72f, 1.0f), "CALIBRATION PAGES (%zu)", m_pages.size());
            const float listH = std::min(340.0f, 24.0f * static_cast<float>(m_pages.size()) + 8.0f);
            ImGui::BeginChild("##DynamicPageList", ImVec2(-1.0f, listH), true);
            for (int i = 0; i < static_cast<int>(m_pages.size()); ++i)
            {
                const auto& pg = m_pages[i];
                const bool selected = (i == m_selectedPageIdx);
                std::string label = pg.title;
                if (!pg.childRollers.empty())
                {
                    label += " [+" + std::to_string(pg.childRollers.size()) + " rollers]";
                }
                if (ImGui::Selectable(label.c_str(), selected))
                {
                    m_selectedPageIdx = i;
                    RefreshArchiveList();
                }
            }
            ImGui::EndChild();
            bool hasVisionPage = false;
            for (int i = 0; i < static_cast<int>(m_pages.size()); ++i)
            {
                if (m_pages[i].kind == Calibration::CalibrationPageKind::CameraVision)
                {
                    hasVisionPage = true;
                    if (ImGui::Button("Vision / Limelight Fetch...", ImVec2(-1.0f, 0.0f)))
                    {
                        m_selectedPageIdx = i;
                        RefreshArchiveList();
                    }
                    break;
                }
            }
            if (!hasVisionPage)
            {
                bool sidecarHasCamera = false;
                for (const auto& cam : m_sidecar.cameras)
                    if (!cam.name.empty() && cam.cameraKind != "driver_usb") sidecarHasCamera = true;
                if (sidecarHasCamera)
                {
                    ImGui::TextWrapped(
                        "Vision / Limelight pages are hidden: the robot schema lists "
                        "no Limelight. Register one in season code "
                        "(BananaSimRecorder::AddLimelight) and connect; sidecar "
                        "cameras alone do not create Vision pages.");
                }
            }
        }

        if (m_hasRobot)
        {
            ImGui::TextDisabled("Overlay Status (calibrated.json vs sidecar):");
            const auto statuses = m_draftOverlay.EvaluateStatuses(m_sourceHashes);
            for (const auto& st : statuses)
            {
                if (!st.present) continue;
                const ImVec4 col = st.stale ? ImVec4(1.0f, 0.45f, 0.25f, 1.0f) : ImVec4(0.40f, 0.90f, 0.45f, 1.0f);
                ImGui::TextColored(col, "  %s: %s", st.subsystem.c_str(), st.stale ? "STALE" : "VALID");
            }
        }

        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.35f, 1.0f), "2. RECORDER STREAM (PASSIVE) / SIM ENGINE");
        if (m_hasRobot)
        {
            if (!m_simSession.IsRunning())
            {
                if (ImGui::Button("Start Sim Engine (127.0.0.1)", ImVec2(-1.0f, 0.0f)))
                {
                    std::string simErr;
                    Robot::Schema::MaterialLibrary effMats = m_baseMaterials;
                    m_draftOverlay.ApplyToMaterialLibrary(effMats, m_sourceHashes, true);
                    if (m_simSession.Start(m_manifest, m_sidecar, effMats, m_draftOverlay, m_sourceHashes, simErr))
                    {
                        m_showLiveSimView = true;
                        m_useTeamNumber = false;
                        std::snprintf(m_hostBuf, sizeof(m_hostBuf), "127.0.0.1");
                        m_streamClient.ConnectToHost("127.0.0.1", static_cast<unsigned int>(std::max(1, m_port)));
                        m_statusBanner = "Embedded Sim Engine started (HALSim SHM + WS:3300).";
                    }
                    else
                    {
                        m_statusBanner = "Sim Engine start failed: " + simErr;
                    }
                }
            }
            else
            {
                if (ImGui::Button("Stop Sim Engine"))
                {
                    m_simSession.Stop();
                    m_showLiveSimView = false;
                    m_statusBanner = "Stopped embedded Sim Engine.";
                }
                ImGui::SameLine();
                if (ImGui::Button("Reset Pose"))
                {
                    m_simNeedsRebuild = true;
                }
                if (ImGui::Button("Spawn Game Piece"))
                {
                    m_simSession.SpawnGamePieceBall();
                }
                ImGui::SameLine();
                if (ImGui::Button("Clear Pieces"))
                {
                    m_simSession.ClearGamePieces();
                }
                ImGui::TextDisabled("Bridge: %s | %s",
                                    m_simSession.GetTransportLabel().c_str(),
                                    m_simSession.IsRobotEnabled() ? "ENABLED" : "DISABLED");
                ImGui::Checkbox("Show Live Sim 3D Viewport", &m_showLiveSimView);
            }
        }
        RenderConnectionCard();
        RenderMechanismCheck();
        RenderRecordingsList();
        RenderFitGroupingControls();

        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.55f, 0.90f, 0.65f, 1.0f), "3. RUN ARCHIVE & AUTO-FIT");
        ImGui::SetNextItemWidth(-125.0f);
        ImGui::InputText("##BundlePath", m_bundlePathBuf, sizeof(m_bundlePathBuf));
        ImGui::SameLine();
        if (ImGui::Button("Load##LoadBun"))
        {
            LoadBundleFile(m_bundlePathBuf);
        }
        ImGui::SameLine();
        if (ImGui::Button("Save Run") && m_hasBundle && m_hasRobot)
        {
            ArchiveCurrentOrBundle(m_realBundle, ActiveArchiveTargetId());
        }
        if (!m_exampleBundlePaths.empty() && ImGui::BeginCombo("Examples##BunEx", "Load Example Bundle..."))
        {
            for (const auto& bp : m_exampleBundlePaths)
            {
                if (ImGui::Selectable(bp.c_str(), bp == std::string(m_bundlePathBuf)))
                {
                    LoadBundleFile(bp);
                }
            }
            ImGui::EndCombo();
        }

        if (m_hasRobot)
        {
            // Reliability Tier Warning Banner (<3 Important, <5 Warning, <10 Notice, >=10 High)
            ImVec4 tierCol(0.5f, 0.55f, 0.6f, 1.0f);
            switch (m_archiveReliability.tier)
            {
            case Calibration::RunReliabilityTier::ImportantWarning: tierCol = ImVec4(1.0f, 0.30f, 0.30f, 1.0f); break;
            case Calibration::RunReliabilityTier::Warning:          tierCol = ImVec4(1.0f, 0.72f, 0.20f, 1.0f); break;
            case Calibration::RunReliabilityTier::Notice:           tierCol = ImVec4(0.55f, 0.85f, 1.0f, 1.0f); break;
            case Calibration::RunReliabilityTier::HighConfidence:   tierCol = ImVec4(0.35f, 0.95f, 0.45f, 1.0f); break;
            default: break;
            }
            ImGui::PushStyleColor(ImGuiCol_Text, tierCol); ImGui::TextWrapped("%s", m_archiveReliability.message.c_str()); ImGui::PopStyleColor();

            if (!m_archivedRuns.empty())
            {
                const float archH = std::min(120.0f, 22.0f * static_cast<float>(m_archivedRuns.size()) + 8.0f);
                ImGui::BeginChild("##ArchiveRunList", ImVec2(-1.0f, archH), true);
                for (size_t i = 0; i < m_archivedRuns.size(); ++i)
                {
                    auto& r = m_archivedRuns[i];
                    ImGui::PushID(static_cast<int>(i));
                    ImGui::Checkbox("##selRun", &r.selectedForFit);
                    ImGui::SameLine();
                    std::string rLbl = r.runId + " (" + std::to_string(r.sampleCount) + " pts" + (r.isSimulated ? ", SIM" : ", REAL") + ")";
                    if (ImGui::Selectable(rLbl.c_str(), false))
                    {
                        LoadBundleFile(r.filePath.string());
                    }
                    ImGui::PopID();
                }
                ImGui::EndChild();

                if (ImGui::Button("Move Selected -> Backup"))
                {
                    std::vector<std::filesystem::path> toMove;
                    for (const auto& r : m_archivedRuns)
                    {
                        if (r.selectedForFit) toMove.push_back(r.filePath);
                    }
                    std::filesystem::path bDir;
                    std::string err;
                    if (Calibration::CalibrationRunArchive::MoveRunsToBackup(
                            std::filesystem::path(m_robotDirBuf), ActiveArchiveTargetId(), toMove, &bDir, &err))
                    {
                        RefreshArchiveList();
                        m_statusBanner = "Moved " + std::to_string(toMove.size()) + " run(s) to backup " + bDir.filename().string();
                    }
                    else
                    {
                        m_statusBanner = "Backup move failed: " + err;
                    }
                }
                ImGui::SameLine();
                if (ImGui::Button("Erase All -> Backup"))
                {
                    std::filesystem::path bDir;
                    std::string err;
                    if (Calibration::CalibrationRunArchive::ArchiveAllTargetRunsToBackup(
                            std::filesystem::path(m_robotDirBuf), ActiveArchiveTargetId(), &bDir, &err))
                    {
                        RefreshArchiveList();
                        m_statusBanner = "Archived all target runs safely into backups/.";
                    }
                }
            }

            if (ImGui::Button("Erase Whole Robot -> Backup"))
            {
                std::filesystem::path bDir;
                std::string err;
                if (Calibration::CalibrationRunArchive::ArchiveAllRobotRunsToBackup(
                        std::filesystem::path(m_robotDirBuf), &bDir, &err))
                {
                    RefreshArchiveList();
                    m_statusBanner = "Archived all robot runs safely into backups/.";
                }
                else
                {
                    m_statusBanner = "Whole-robot backup move failed: " + err;
                }
            }

            if (!m_backupBatches.empty())
            {
                m_selectedBackupIdx = std::clamp(m_selectedBackupIdx, 0, static_cast<int>(m_backupBatches.size()) - 1);
                const auto& curB = m_backupBatches[m_selectedBackupIdx];
                ImGui::SetNextItemWidth(-80.0f);
                if (ImGui::BeginCombo("##RestoreCombo", (curB.timestampId + " (" + std::to_string(curB.runFileCount) + " files)").c_str()))
                {
                    for (int i = 0; i < static_cast<int>(m_backupBatches.size()); ++i)
                    {
                        const auto& bb = m_backupBatches[i];
                        if (ImGui::Selectable((bb.timestampId + " (" + std::to_string(bb.runFileCount) + ")").c_str(), i == m_selectedBackupIdx))
                        {
                            m_selectedBackupIdx = i;
                        }
                    }
                    ImGui::EndCombo();
                }
                ImGui::SameLine();
                if (ImGui::Button("Restore"))
                {
                    size_t restored = 0;
                    std::string err;
                    if (Calibration::CalibrationRunArchive::RestoreBackupBatch(
                            std::filesystem::path(m_robotDirBuf), curB.timestampId, "", &restored, &err))
                    {
                        RefreshArchiveList();
                        m_statusBanner = "Restored " + std::to_string(restored) + " archived run(s) from backup.";
                    }
                }
            }
        }

        if (m_hasBundle || !m_archivedRuns.empty() || !m_recordings.empty())
        {
            int surfaceIdx = static_cast<int>(m_testSurface);
            ImGui::SetNextItemWidth(-1.0f);
            if (ImGui::Combo("##TestSurface", &surfaceIdx,
                             "Test Surface: FRC Carpet\0Test Surface: Tile / Concrete (Non-Carpet)\0Test Surface: Off-Ground (On Blocks)\0"))
            {
                m_testSurface = static_cast<TestSurfaceMode>(surfaceIdx);
                m_replayOnGround = (m_testSurface != TestSurfaceMode::OffGround);
                m_replayDirty = true;
            }
            if (m_testSurface == TestSurfaceMode::TileConcrete)
            {
                if (ImGui::Checkbox("Protect Carpet Tire/Scrub Params", &m_protectCarpetSurfaceParams))
                {
                    m_replayDirty = true;
                }
                if (m_protectCarpetSurfaceParams)
                {
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.75f, 0.85f, 1.0f, 1.0f));
                    ImGui::TextWrapped("Fits tile traction for replay, but keeps carpet mu/Crr/scrub in calibrated.json.");
                    ImGui::PopStyleColor();
                }
                else
                {
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.70f, 0.35f, 1.0f));
                    ImGui::TextWrapped("Warning: tile traction (mu ~0.5) will overwrite carpet params in calibrated.json.");
                    ImGui::PopStyleColor();
                }
            }
            if (m_fitRunning.load())
            {
                const double elapsed = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - m_fitStart).count();
                char label[64];
                std::snprintf(label, sizeof(label), "Auto-fitting... %.0f s", elapsed);
                // Indeterminate bar: LM iteration count is not known up front.
                ImGui::ProgressBar(static_cast<float>(std::fmod(elapsed * 0.25, 1.0)),
                                   ImVec2(-1.0f, 32.0f), label);
            }
            else if (ImGui::Button("Run Joint Multi-Run Auto-Fit", ImVec2(-1.0f, 32.0f)))
            {
                std::string fitErr;
                StartGroupedFit(false, &fitErr);
            }
            if (ImGui::Button("Export Real vs Sim CSV", ImVec2(-1.0f, 32.0f)))
            {
                ExportRealVsSimCsv();
            }
        }

        ImGui::PopTextWrapPos();
        ImGui::EndChild();
    }

    void CalibrationConfiguratorApp::RenderMaterialsPage()
    {
        Robot::Schema::MaterialLibrary effMats = m_baseMaterials;
        m_draftOverlay.ApplyToMaterialLibrary(effMats, m_sourceHashes, true);

        ImGui::TextWrapped("Edit bulk material friction/restitution/density or pairwise contact parameters. Changes apply in-memory & to calibrated.json; optionally save to robot materials.json.");
        if (m_hasRobot && ImGui::Button("Save to Robot materials.json"))
        {
            const std::filesystem::path matPath = std::filesystem::path(m_robotDirBuf) / "materials.json";
            std::error_code backupEc;
            bool backupOk = true;
            if (std::filesystem::exists(matPath, backupEc))
            {
                std::filesystem::path backupPath = matPath.string() + ".bak";
                for (int suffix = 1; std::filesystem::exists(backupPath, backupEc); ++suffix)
                {
                    backupPath = matPath.string() + ".bak." + std::to_string(suffix);
                }
                backupOk = std::filesystem::copy_file(matPath, backupPath, backupEc);
            }
            if (backupOk && effMats.SaveToFile(matPath.string()))
            {
                m_baseMaterials = effMats;
                m_sourceHashes = Calibration::CalibrationOverlay::ComputeSourceHashes(m_manifest, m_sidecar, m_baseMaterials);
                m_statusBanner = "Saved effective materials to " + matPath.string();
            }
            else
            {
                m_statusBanner = "Failed to save " + matPath.string();
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Reset Material Overrides"))
        {
            m_draftOverlay.subsystems.erase("materials");
            m_simNeedsRebuild = true;
            m_statusBanner = "Cleared material & pair overrides back to base library.";
        }
        ImGui::Checkbox("Show All Library Materials", &m_showAllMaterials);

        const auto activeNames = Calibration::CalibrationMenuBuilder::CollectActiveMaterialNames(m_manifest, m_sidecar);
        std::vector<std::string> displayMats;
        if (m_showAllMaterials)
        {
            for (const auto& [k, _] : effMats.GetAllMaterials()) displayMats.push_back(k);
            std::sort(displayMats.begin(), displayMats.end());
        }
        else
        {
            displayMats = activeNames;
        }

        if (ImGui::CollapsingHeader("Bulk Materials", ImGuiTreeNodeFlags_DefaultOpen))
        {
            for (const auto& name : displayMats)
            {
                const auto* mat = effMats.GetMaterial(name);
                if (!mat) continue;
                ImGui::PushID(("mat_" + name).c_str());
                ImGui::TextColored(ImVec4(0.60f, 0.88f, 1.0f, 1.0f), "%s", name.c_str());
                float dens = static_cast<float>(mat->densityKgM3);
                float mu = static_cast<float>(mat->friction);
                float rest = static_cast<float>(mat->restitution);
                bool changed = false;
                ImGui::SetNextItemWidth(110.0f);
                changed |= ImGui::DragFloat("Density (kg/m^3)", &dens, 10.0f, 10.0f, 20000.0f, "%.1f");
                ImGui::SetNextItemWidth(110.0f);
                changed |= ImGui::DragFloat("Friction (mu)", &mu, 0.01f, 0.0f, 3.0f, "%.3f");
                ImGui::SetNextItemWidth(110.0f);
                changed |= ImGui::DragFloat("Restitution (e)", &rest, 0.01f, 0.0f, 1.0f, "%.3f");
                if (changed)
                {
                    SetMaterialOverride(name, dens, mu, rest);
                }
                ImGui::Separator();
                ImGui::PopID();
            }
        }

        if (ImGui::CollapsingHeader("Material Contact Pairs", ImGuiTreeNodeFlags_DefaultOpen))
        {
            const auto& pairs = effMats.GetAllMaterialPairs();
            std::vector<std::string> keys;
            keys.reserve(pairs.size());
            for (const auto& [k, _] : pairs) keys.push_back(k);
            std::sort(keys.begin(), keys.end());

            for (const auto& pk : keys)
            {
                const auto& pair = pairs.at(pk);
                ImGui::PushID(("pair_" + pk).c_str());
                ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.35f, 1.0f), "%s <-> %s",
                                   pair.materialA.c_str(), pair.materialB.c_str());
                float muS = static_cast<float>(pair.staticFriction);
                float muD = static_cast<float>(pair.dynamicFriction);
                float rest = static_cast<float>(pair.restitution);
                float rr = static_cast<float>(pair.rollingResistance);
                bool changed = false;
                ImGui::SetNextItemWidth(100.0f);
                changed |= ImGui::DragFloat("Static mu", &muS, 0.01f, 0.0f, 3.0f, "%.3f");
                ImGui::SetNextItemWidth(100.0f);
                changed |= ImGui::DragFloat("Dynamic mu", &muD, 0.01f, 0.0f, 3.0f, "%.3f");
                ImGui::SetNextItemWidth(100.0f);
                changed |= ImGui::DragFloat("Restitution", &rest, 0.01f, 0.0f, 1.0f, "%.3f");
                ImGui::SetNextItemWidth(100.0f);
                changed |= ImGui::DragFloat("Rolling Res", &rr, 0.001f, 0.0f, 0.5f, "%.4f");
                if (changed)
                {
                    Calibration::MaterialPairOverride po;
                    po.materialA = pair.materialA;
                    po.materialB = pair.materialB;
                    po.staticFriction = muS;
                    po.dynamicFriction = muD;
                    po.restitution = rest;
                    po.rollingResistance = rr;
                    SetMaterialPairOverride(po);
                }
                ImGui::Separator();
                ImGui::PopID();
            }

            ImGui::TextColored(ImVec4(0.50f, 0.95f, 0.60f, 1.0f), "+ Add / Override Contact Pair");
            ImGui::SetNextItemWidth(140.0f); ImGui::InputText("Mat A", m_newPairMatA, sizeof(m_newPairMatA));
            ImGui::SetNextItemWidth(140.0f); ImGui::InputText("Mat B", m_newPairMatB, sizeof(m_newPairMatB));
            ImGui::SetNextItemWidth(95.0f); ImGui::DragFloat("mu_s##newP", &m_newPairStaticMu, 0.01f, 0.0f, 3.0f);
            ImGui::SetNextItemWidth(95.0f); ImGui::DragFloat("mu_k##newP", &m_newPairDynamicMu, 0.01f, 0.0f, 3.0f);
            ImGui::SetNextItemWidth(95.0f); ImGui::DragFloat("e##newP", &m_newPairRestitution, 0.01f, 0.0f, 1.0f);
            ImGui::SetNextItemWidth(95.0f); ImGui::DragFloat("Crr##newP", &m_newPairRollingRes, 0.001f, 0.0f, 0.5f);
            if (ImGui::Button("Apply Pair Override"))
            {
                Calibration::MaterialPairOverride po;
                po.materialA = m_newPairMatA;
                po.materialB = m_newPairMatB;
                po.staticFriction = m_newPairStaticMu;
                po.dynamicFriction = m_newPairDynamicMu;
                po.restitution = m_newPairRestitution;
                po.rollingResistance = m_newPairRollingRes;
                SetMaterialPairOverride(po);
                m_statusBanner = "Applied contact pair override for " + po.materialA + " <-> " + po.materialB;
            }
        }
    }


    void CalibrationConfiguratorApp::StartLimelightFetch(const std::string& cameraName)
    {
        if (m_llFetchRunning.load() || cameraName.empty()) return;
        if (m_llFetchThread.joinable()) m_llFetchThread.join();
        const std::string host = m_limelightHostBuf;
        {
            std::lock_guard<std::mutex> lock(m_llFetchMutex);
            m_llFetchStatus = "Connecting to " + host + ":5807...";
            m_llFetchProgress = 0.0f;
            m_llFetchOk = false;
            m_llFetchError.clear();
            m_llFetchCameraName = cameraName;
            m_llFetched = Calibration::LimelightFetchedCalibration{};
        }
        m_llFetchSummary.clear();
        m_llFetchHost = host;
        m_llFetchResult.clear();
        m_llFetchResultOk = false;
        m_llFetchCancel.store(false);
        m_llFetchDone.store(false);
        m_llFetchRunning.store(true);
        m_llFetchThread = std::thread([this, host]() {
            Calibration::LimelightFetchOptions opts;
            opts.sampleSeconds = 10.0;
            opts.cancel = &m_llFetchCancel;
            opts.progress = [this](const std::string& msg, double frac) {
                std::lock_guard<std::mutex> lock(m_llFetchMutex);
                m_llFetchStatus = msg;
                m_llFetchProgress = static_cast<float>(frac);
            };
            Calibration::LimelightFetchedCalibration fetched;
            std::string err;
            const bool ok = Calibration::FetchLimelightCalibration(host, opts, fetched, &err);
            {
                std::lock_guard<std::mutex> lock(m_llFetchMutex);
                m_llFetchOk = ok;
                m_llFetchError = err;
                m_llFetched = fetched;
                m_llFetchStatus = ok ? "Fetch complete." : ("Failed: " + err);
                m_llFetchProgress = 1.0f;
            }
            m_llFetchRunning.store(false);
            m_llFetchDone.store(true);
        });
    }

    void CalibrationConfiguratorApp::ApplyFetchedLimelightCalibration(
        const std::string& cameraName,
        const Calibration::LimelightFetchedCalibration& fetched)
    {
        const std::string sub = "cameras." + cameraName;
        Calibration::SubsystemCalibration subCal;
        subCal.enabled = true;
        subCal.fitMode = "limelight_fetch";
        m_llFetchSummary.clear();
        auto addParam = [&](const std::string& field, double value, const char* label, const char* fmt) {
            const std::string key = sub + field;
            const double clamped = Calibration::CalibrationParameterRegistry::ClampToBounds(key, value);
            const double before = GetPriorSI(sub, key);
            double draftBefore = before;
            const bool hadDraft = m_draftOverlay.TryGetValidSI(sub, key, m_sourceHashes, draftBefore, true);
            Calibration::CalibratedParamEntry entry;
            entry.siValue = clamped;
            entry.value = clamped;
            if (const auto* spec = Calibration::CalibrationParameterRegistry::FindSpec(key))
            {
                entry.unit = spec->unit;
            }
            subCal.parameters[key] = entry;
            char buf[256];
            std::snprintf(buf, sizeof(buf), "%s: ", label);
            std::string line = buf;
            char num[128];
            if (!hadDraft) line += "(preset estimate) ";
            std::snprintf(num, sizeof(num), fmt, draftBefore);
            line += num;
            line += " -> ";
            std::snprintf(num, sizeof(num), fmt, clamped);
            line += num;
            m_llFetchSummary.push_back(line);
        };

        if (fetched.hasIntrinsics)
        {
            const auto& in = fetched.intrinsics;
            m_llFetchSummary.push_back("Lens calibration source: " + fetched.calSource);
            addParam(".intrinsics.widthPx", in.width, "Intrinsics width (px)", "%.0f");
            addParam(".intrinsics.heightPx", in.height, "Intrinsics height (px)", "%.0f");
            addParam(".intrinsics.fx", in.fx, "fx (px)", "%.2f");
            addParam(".intrinsics.fy", in.fy, "fy (px)", "%.2f");
            addParam(".intrinsics.cx", in.cx, "cx (px)", "%.2f");
            addParam(".intrinsics.cy", in.cy, "cy (px)", "%.2f");
            addParam(".intrinsics.k1", in.k1, "k1", "%.5f");
            addParam(".intrinsics.k2", in.k2, "k2", "%.5f");
            addParam(".intrinsics.k3", in.k3, "k3", "%.5f");
            addParam(".intrinsics.p1", in.p1, "p1", "%.5f");
            addParam(".intrinsics.p2", in.p2, "p2", "%.5f");
        }
        if (fetched.hasFps)
        {
            addParam(".pipelineFpsCap", fetched.fps, "Pipeline FPS cap (Hz)", "%.2f");
        }
        if (fetched.hasLatency)
        {
            if (fetched.captureLatencyMs > 0.0)
                addParam(".captureLatencyMs", fetched.captureLatencyMs, "Capture latency cl (ms)", "%.2f");
            if (fetched.pipelineLatencyMs > 0.0)
                addParam(".pipelineLatencyMs", fetched.pipelineLatencyMs, "Pipeline latency tl (ms)", "%.2f");
        }
        if (fetched.hasExposure)
        {
            addParam(".exposureTimeMs", fetched.exposureTimeMs, "Exposure (ms)", "%.3f");
        }
        if (fetched.hasGain)
        {
            addParam(".gain", fetched.gain, "Gain (x)", "%.3f");
        }
        for (const auto& w : fetched.warnings)
        {
            m_llFetchSummary.push_back("! " + w);
        }

        if (!subCal.parameters.empty())
        {
            m_draftOverlay.MergeSubsystemCalibration(sub, subCal, m_sourceHashes);
            m_replayDirty = true;
            m_simNeedsRebuild = true;
            m_statusBanner = "Fetched Limelight calibration for " + cameraName +
                " into the draft overlay. Review below, then Accept & Save calibrated.json.";
        }
        else
        {
            m_statusBanner = "Limelight fetch returned no usable calibration values for " + cameraName + ".";
        }
    }

    void CalibrationConfiguratorApp::RenderLimelightFetchSection(const std::string& pageCameraName)
    {
        ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.55f, 1.0f), "FETCH FROM REAL LIMELIGHT (:5807)");
        ImGui::TextWrapped("Pulls lens calibration, sampled pipeline FPS + cl/tl latency (~10 s), and "
                           "active-pipeline exposure/gain into the draft calibrated.json overlay. "
                           "The sidecar is never written.");
        std::vector<std::string> camNames;
        for (const auto& cam : m_sidecar.cameras)
        {
            if (!cam.name.empty() && cam.cameraKind != "driver_usb") camNames.push_back(cam.name);
        }
        if (camNames.empty()) camNames.push_back(pageCameraName);
        m_limelightCamIdx = std::clamp(m_limelightCamIdx, 0, static_cast<int>(camNames.size()) - 1);
        if (m_streamClient.HasSchema() &&
            !m_streamClient.GetSchema().limelights.empty())
        {
            std::string names;
            for (const auto& ll : m_streamClient.GetSchema().limelights)
            {
                if (!names.empty()) names += ", ";
                names += ll;
            }
            ImGui::TextWrapped("Registered in robot schema (AddLimelight): %s",
                               names.c_str());
            ImGui::Separator();
        }
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::InputText("Limelight Host/IP", m_limelightHostBuf, sizeof(m_limelightHostBuf));
        if (ImGui::BeginCombo("Camera", camNames[m_limelightCamIdx].c_str()))
        {
            for (size_t i = 0; i < camNames.size(); ++i)
            {
                if (ImGui::Selectable(camNames[i].c_str(), static_cast<int>(i) == m_limelightCamIdx))
                {
                    m_limelightCamIdx = static_cast<int>(i);
                }
            }
            ImGui::EndCombo();
        }
        const bool running = m_llFetchRunning.load();
        if (running) ImGui::BeginDisabled();
        if (ImGui::Button("Fetch from Limelight", ImVec2(-1.0f, 0.0f)))
        {
            StartLimelightFetch(camNames[m_limelightCamIdx]);
        }
        if (running) ImGui::EndDisabled();
        if (running)
        {
            std::string status;
            float frac = 0.0f;
            {
                std::lock_guard<std::mutex> lock(m_llFetchMutex);
                status = m_llFetchStatus;
                frac = m_llFetchProgress;
            }
            ImGui::ProgressBar(frac, ImVec2(-1.0f, 0.0f));
            ImGui::TextWrapped("%s", status.c_str());
            if (ImGui::Button("Cancel Fetch"))
            {
                m_llFetchCancel.store(true);
            }
        }
        if (!m_llFetchResult.empty())
        {
            ImGui::TextColored(m_llFetchResultOk ? ImVec4(0.45f, 0.95f, 0.55f, 1.0f)
                                                 : ImVec4(1.0f, 0.45f, 0.35f, 1.0f),
                               "%s", m_llFetchResult.c_str());
        }
        for (const auto& line : m_llFetchSummary)
        {
            if (!line.empty() && line[0] == '!')
            {
                ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "%s", line.c_str());
            }
            else
            {
                ImGui::TextWrapped("%s", line.c_str());
            }
        }
    }

    void CalibrationConfiguratorApp::RenderRightParamPanel(float width)
    {
        ImGui::BeginChild("##RightParams", ImVec2(width, 0.0f), true);

        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.78f, 0.30f, 1.0f)); ImGui::TextWrapped("PARAMETER EDITOR & 1 kHz REPLAY"); ImGui::PopStyleColor();
        if (m_hasBundle)
        {
            ImGui::Text("Test: %s  (%s)",
                        Calibration::LogBundleImporter::TestTypeToString(m_realBundle.testType).c_str(),
                        GuessSubsystemForBundle(m_realBundle).c_str());
        }

        if (ImGui::Button("Revert to Saved", ImVec2(-1.0f, 0.0f)))
        {
            RevertDraftToDisk();
        }
        if (ImGui::Button("Accept & Save calibrated.json", ImVec2(-1.0f, 0.0f)))
        {
            SaveDraftCalibratedOverlay();
        }
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::InputText("##ExportPath", m_exportPathBuf, sizeof(m_exportPathBuf));

        // Manual Comparison Mode Controls + Green/Red Closer/Farther RMS Delta Badge
        if (m_hasBundle)
        {
            if (!m_manualCompareActive)
            {
                if (ImGui::Button("Enter Manual Comparison Mode", ImVec2(-1.0f, 0.0f)))
                {
                    EnterManualCompareMode();
                }
            }
            else
            {
                const double delta = GetCompareRmsDelta();
                const bool closer = (delta < -1e-6);
                const bool farther = (delta > 1e-6);
                const ImVec4 badgeCol = closer
                    ? ImVec4(0.25f, 0.95f, 0.45f, 1.0f)
                    : (farther ? ImVec4(1.0f, 0.30f, 0.30f, 1.0f) : ImVec4(0.75f, 0.78f, 0.82f, 1.0f));
                ImGui::TextColored(badgeCol, "Manual Compare: %s (dRMS = %+.5g)",
                                   closer ? "CLOSER to Real" : (farther ? "FARTHER from Real" : "NO CHANGE"),
                                   delta);
                if (ImGui::Button("Keep Manual Changes"))
                {
                    KeepManualChanges();
                }
                ImGui::SameLine();
                if (ImGui::Button("Discard Manual Changes"))
                {
                    DiscardManualChanges();
                }
            }
        }

        ImGui::Separator();
        if (m_hasFitReport)
        {
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.55f, 1.0f),
                               "Auto-Fit (%zu runs, iters=%d, cond=%.1f, spread=%.4g)",
                               m_fitReport.runCount,
                               m_fitReport.iterations,
                               m_fitReport.conditionNumber,
                               m_fitReport.perRunPrimaryRmsStdDev);
            for (const auto& rb : m_fitReport.runBreakdowns)
            {
                ImGui::TextDisabled("  %s: %.4g -> %.4g", rb.runId.c_str(), rb.beforePrimaryRms, rb.afterPrimaryRms);
            }
            for (const auto& w : m_fitReport.warnings)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "  ! %s", w.c_str());
            }
        }

        if (m_pages.empty())
        {
            ImGui::TextDisabled("Load a robot directory to view calibration pages.");
            ImGui::EndChild();
            return;
        }

        m_selectedPageIdx = std::clamp(m_selectedPageIdx, 0, static_cast<int>(m_pages.size()) - 1);
        const auto& page = m_pages[m_selectedPageIdx];
        ImGui::TextColored(ImVec4(0.45f, 0.90f, 1.0f, 1.0f), "%s", page.title.c_str());
        if (!page.childRollers.empty())
        {
            ImGui::TextDisabled("Owned rollers grouped below: %zu", page.childRollers.size());
        }
        ImGui::Separator();

        if (page.kind == Calibration::CalibrationPageKind::Materials)
        {
            RenderMaterialsPage();
            ImGui::EndChild();
            return;
        }

        if (page.kind == Calibration::CalibrationPageKind::CameraVision)
        {
            RenderLimelightFetchSection(page.mechanismName);
            ImGui::Separator();
        }

        // Persistent 3-Column Comparison Table (Prior | Auto-Fit | Draft Manual) + Per-Param Controls
        constexpr ImGuiTableFlags tblFlags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp;
        if (ImGui::BeginTable("##Param3ColTable", 4, tblFlags))
        {
            ImGui::TableSetupColumn("Parameter", ImGuiTableColumnFlags_WidthStretch, 1.5f);
            ImGui::TableSetupColumn("Preset Prior", ImGuiTableColumnFlags_WidthStretch, 0.7f);
            ImGui::TableSetupColumn("Auto-Fit", ImGuiTableColumnFlags_WidthStretch, 0.7f);
            ImGui::TableSetupColumn("Draft Manual", ImGuiTableColumnFlags_WidthStretch, 1.5f);
            ImGui::TableHeadersRow();

            auto renderParamTableRow = [&](const std::string& overlaySub, const std::string& concreteKey) {
                const auto* spec = Calibration::CalibrationParameterRegistry::FindSpec(concreteKey);
                if (!spec) return;

                const double priorSI = GetPriorSI(overlaySub, concreteKey);
                double curSI = priorSI;
                const bool hasOverride = m_draftOverlay.TryGetValidSI(overlaySub, concreteKey, m_sourceHashes, curSI, true);
                auto fitIt = m_autoFitValuesSI.find(concreteKey);
                const bool hasFit = (fitIt != m_autoFitValuesSI.end());

                ImGui::TableNextRow();
                ImGui::PushID(concreteKey.c_str());

                // Col 0: Parameter name + unit + tooltip/hint
                ImGui::TableSetColumnIndex(0);
                const char* label = spec->displayName.empty() ? concreteKey.c_str() : spec->displayName.c_str();
                ImGui::TextWrapped("%s (%s)", label, spec->unit.c_str());
                if (ImGui::IsItemHovered() && (!spec->description.empty() || !spec->quickMeasureHint.empty()))
                {
                    ImGui::BeginTooltip();
                    ImGui::PushTextWrapPos(340.0f);
                    ImGui::Text("Key: %s  [%.4g .. %.4g]", concreteKey.c_str(), spec->minBound, spec->maxBound);
                    if (!spec->description.empty()) ImGui::TextWrapped("%s", spec->description.c_str());
                    if (!spec->quickMeasureHint.empty()) ImGui::TextColored(ImVec4(0.6f, 0.95f, 0.7f, 1.0f), "Measure: %s", spec->quickMeasureHint.c_str());
                    ImGui::PopTextWrapPos();
                    ImGui::EndTooltip();
                }

                // Col 1: Prior (+ Revert button)
                ImGui::TableSetColumnIndex(1);
                ImGui::Text("%.4g", priorSI);
                if (hasOverride && ImGui::SmallButton("Discard##P"))
                {
                    DiscardParamToPrior(overlaySub, concreteKey);
                }

                // Col 2: Auto-Fit (+ Apply button)
                ImGui::TableSetColumnIndex(2);
                if (hasFit)
                {
                    ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.55f, 1.0f), "%.4g", fitIt->second);
                    if (ImGui::SmallButton("Use##F"))
                    {
                        SetDraftParamSI(overlaySub, concreteKey, fitIt->second);
                    }
                }
                else
                {
                    ImGui::TextDisabled("--");
                }

                // Col 3: Draft value ONLY if actually fetched/fitted/set.
                // Never seed this column with the preset prior: that made
                // unfetched estimates look like measured draft values.
                ImGui::TableSetColumnIndex(3);
                if (!hasOverride)
                {
                    ImGui::TextDisabled("--");
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Set##manual"))
                    {
                        // Explicit manual entry, seeded from the preset prior.
                        SetDraftParamSI(overlaySub, concreteKey, priorSI);
                    }
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip("No draft value. Set starts a manual value from the preset prior.");
                }
                else
                {
                    float fVal = static_cast<float>(curSI);
                    const float speed = std::max(1e-5f, static_cast<float>(spec->maxBound - spec->minBound) * 0.002f);
                    ImGui::SetNextItemWidth(-1.0f);
                    if (ImGui::DragFloat("##val", &fVal, speed, static_cast<float>(spec->minBound), static_cast<float>(spec->maxBound), "%.5g"))
                    {
                        SetDraftParamSI(overlaySub, concreteKey, static_cast<double>(fVal));
                    }
                }

                ImGui::PopID();
            };

            std::string activeRollerHeader;
            for (const auto& concreteKey : page.paramKeys)
            {
                if (concreteKey.rfind("rollers.", 0) == 0)
                {
                    const size_t dot2 = concreteKey.find('.', 8);
                    const std::string rSub = (dot2 != std::string::npos) ? concreteKey.substr(0, dot2) : "rollers";
                    if (rSub != activeRollerHeader)
                    {
                        activeRollerHeader = rSub;
                        ImGui::TableNextRow();
                        ImGui::TableSetColumnIndex(0);
                        ImGui::TextColored(ImVec4(0.55f, 0.90f, 0.60f, 1.0f), "Child Roller: %s", rSub.substr(8).c_str());
                    }
                    renderParamTableRow(rSub, concreteKey);
                }
                else
                {
                    renderParamTableRow(page.overlaySubsystem, concreteKey);
                }
            }
            ImGui::EndTable();
        }

        ImGui::EndChild();
    }

    void CalibrationConfiguratorApp::RenderCenterCompareArea()
    {
        ImGui::BeginChild("##CenterPane", ImVec2(0.0f, 0.0f), false);

        if (ImGui::Button(m_playing ? "Pause" : "Play"))
        {
            m_playing = !m_playing;
        }
        ImGui::SameLine();
        if (ImGui::Button("-10ms") && m_hasBundle)
        {
            m_playing = false;
            m_currentTimeS = std::max(m_realBundle.samples.front().timestampS, m_currentTimeS - 0.01);
        }
        ImGui::SameLine();
        if (ImGui::Button("+10ms") && m_hasBundle)
        {
            m_playing = false;
            m_currentTimeS = std::min(m_realBundle.samples.back().timestampS, m_currentTimeS + 0.01);
        }
        ImGui::SameLine();
        ImGui::Checkbox("Loop", &m_loop);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(80.0f);
        ImGui::SliderFloat("Speed", &m_playbackSpeed, 0.1f, 2.0f, "%.1fx");
        ImGui::SameLine();

        const double minT = m_hasBundle ? m_realBundle.samples.front().timestampS : 0.0;
        const double maxT = m_hasBundle ? m_realBundle.samples.back().timestampS : 1.0;
        float tSlider = static_cast<float>(m_currentTimeS);
        ImGui::SetNextItemWidth(std::max(140.0f, ImGui::GetContentRegionAvail().x - 280.0f));
        if (ImGui::SliderFloat("##TimeScrubber", &tSlider, static_cast<float>(minT), static_cast<float>(maxT), "t = %.3f s"))
        {
            m_currentTimeS = static_cast<double>(tSlider);
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("3D+Plots")) m_layoutMode = CenterLayoutMode::SplitAndPlots;
        ImGui::SameLine();
        if (ImGui::SmallButton("3D Only")) m_layoutMode = CenterLayoutMode::Split3DOnly;
        ImGui::SameLine();
        if (ImGui::SmallButton("Plots Only")) m_layoutMode = CenterLayoutMode::PlotsOnly;

        if (m_simSession.IsRunning() && (m_showLiveSimView || !m_hasBundle))
        {
            Calibration::ReconstructedRobotScene liveSimScene;
            m_simSession.ExtractSceneSnapshot(m_hasRobot ? &m_manifest : nullptr, liveSimScene);
            char liveHdr[192];
            std::snprintf(liveHdr, sizeof(liveHdr),
                          "LIVE SIMULATED ROBOT (Embedded Jolt 1 kHz) | t = %.2f s | HALSim: %s | %s",
                          m_simSession.GetSimTimeS(),
                          m_simSession.GetTransportLabel().c_str(),
                          m_simSession.IsRobotEnabled() ? "ENABLED" : "DISABLED");
            const float totalH = ImGui::GetContentRegionAvail().y;
            const bool liveRecording =
                m_streamClient.GetState().recordingState ==
                Calibration::BananaSimStreamState::RecordingState::Recording;
            if (!m_liveFrames.empty() && liveRecording)
            {
                ImGui::BeginChild("##TopLiveSim3D", ImVec2(0.0f, totalH * 0.56f), false);
                m_viewport3D.RenderSingleViewportUI(liveHdr, liveSimScene);
                ImGui::EndChild();
                ImGui::BeginChild("##BottomLiveSimPlots", ImVec2(0.0f, 0.0f), false);
                m_plotPanels.RenderLiveMechanismPlots(
                    m_streamClient.GetSchema(), m_liveFrames,
                    m_streamClient.GetState().activeMechanisms,
                    m_hasRobot ? &m_sidecar : nullptr);
                ImGui::EndChild();
            }
            else
            {
                m_viewport3D.RenderSingleViewportUI(liveHdr, liveSimScene);
            }
            ImGui::EndChild();
            return;
        }

        const Calibration::CalibrationLogSample realSample = m_hasBundle
            ? Calibration::CalibrationPoseReconstructor::SampleBundleAtTime(m_realBundle, m_currentTimeS)
            : Calibration::CalibrationLogSample{};
        const Calibration::CalibrationLogSample simSample = (m_hasBundle && !m_simBundle.samples.empty())
            ? Calibration::CalibrationPoseReconstructor::SampleBundleAtTime(m_simBundle, m_currentTimeS)
            : realSample;

        const Calibration::LogTestType testType = m_hasBundle ? m_realBundle.testType : Calibration::LogTestType::Unknown;
        const auto realScene = Calibration::CalibrationPoseReconstructor::ReconstructScene(
            m_hasRobot ? &m_manifest : nullptr,
            m_hasRobot ? &m_sidecar : nullptr,
            realSample,
            testType,
            m_replayOnGround);
        const auto simScene = Calibration::CalibrationPoseReconstructor::ReconstructScene(
            m_hasRobot ? &m_manifest : nullptr,
            m_hasRobot ? &m_sidecar : nullptr,
            simSample,
            testType,
            m_replayOnGround);

        const float totalH = ImGui::GetContentRegionAvail().y;
        if (m_layoutMode == CenterLayoutMode::SplitAndPlots)
        {
            const float topH = totalH * 0.52f;
            ImGui::BeginChild("##TopSplit3D", ImVec2(0.0f, topH), false);
            m_viewport3D.RenderSideBySideUI(realScene, simScene, m_currentTimeS, realSample, simSample);
            ImGui::EndChild();

            ImGui::BeginChild("##BottomPlots", ImVec2(0.0f, 0.0f), false);
            if (!m_liveFrames.empty() &&
                m_streamClient.GetState().recordingState ==
                    Calibration::BananaSimStreamState::RecordingState::Recording)
            {
                m_plotPanels.RenderLiveMechanismPlots(
                    m_streamClient.GetSchema(), m_liveFrames,
                    m_streamClient.GetState().activeMechanisms,
                    m_hasRobot ? &m_sidecar : nullptr);
            }
            else
            {
                m_plotPanels.RenderComparisonPlots(
                    m_realBundle,
                    m_hasBundle ? &m_simBundle : nullptr,
                    m_hasBundle ? &m_fullRms : nullptr,
                    m_hasBundle ? &m_holdoutRms : nullptr,
                    m_currentTimeS,
                    m_selectedModule,
                    m_manualCompareActive ? &m_baselineSimBundle : nullptr);
            }
            ImGui::EndChild();
        }
        else if (m_layoutMode == CenterLayoutMode::Split3DOnly)
        {
            m_viewport3D.RenderSideBySideUI(realScene, simScene, m_currentTimeS, realSample, simSample);
        }
        else
        {
            m_plotPanels.RenderComparisonPlots(
                m_realBundle,
                m_hasBundle ? &m_simBundle : nullptr,
                m_hasBundle ? &m_fullRms : nullptr,
                m_hasBundle ? &m_holdoutRms : nullptr,
                m_currentTimeS,
                m_selectedModule,
                m_manualCompareActive ? &m_baselineSimBundle : nullptr);
        }

        ImGui::EndChild();
    }

    void CalibrationConfiguratorApp::RenderUI()
    {
        if (m_fitDone.load() && m_fitThread.joinable())
        {
            m_fitThread.join();
            m_fitDone.store(false);
        }
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(vp->WorkPos);
        ImGui::SetNextWindowSize(vp->WorkSize);
        constexpr ImGuiWindowFlags rootFlags =
            ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
            ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoBringToFrontOnFocus;

        if (ImGui::Begin("##CalibrationConfiguratorRoot", nullptr, rootFlags))
        {
            ImGui::TextColored(ImVec4(0.95f, 0.85f, 0.30f, 1.0f), "FRC BananaSim Calibration Configurator");
            ImGui::TextWrapped("%s", m_statusBanner.c_str());
            ImGui::Separator();

            const float availW = ImGui::GetContentRegionAvail().x;
            const float availH = ImGui::GetContentRegionAvail().y;
            constexpr float splitterW = 6.0f;
            const float spacing = ImGui::GetStyle().ItemSpacing.x;
            const float gapsW = 2.0f * splitterW + 4.0f * spacing;
            const float minCenter = 320.0f;
            m_leftPanelWidth = std::clamp(m_leftPanelWidth, 230.0f,
                                          std::max(230.0f, availW - gapsW - minCenter - 270.0f));
            m_rightPanelWidth = std::clamp(m_rightPanelWidth, 270.0f,
                                           std::max(270.0f, availW - gapsW - minCenter - m_leftPanelWidth));
            const float centerW = std::max(200.0f, availW - gapsW - m_leftPanelWidth - m_rightPanelWidth);

            RenderLeftWizardPanel(m_leftPanelWidth);
            ImGui::SameLine();
            ImGui::InvisibleButton("##SplitterLeft", ImVec2(splitterW, availH));
            if (ImGui::IsItemHovered() || ImGui::IsItemActive())
            {
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            }
            if (ImGui::IsItemActive())
            {
                m_leftPanelWidth += ImGui::GetIO().MouseDelta.x;
            }
            ImGui::SameLine();
            ImGui::BeginChild("##CenterWrap", ImVec2(centerW, 0.0f), false);
            RenderCenterCompareArea();
            ImGui::EndChild();
            ImGui::SameLine();
            ImGui::InvisibleButton("##SplitterRight", ImVec2(splitterW, availH));
            if (ImGui::IsItemHovered() || ImGui::IsItemActive())
            {
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            }
            if (ImGui::IsItemActive())
            {
                m_rightPanelWidth -= ImGui::GetIO().MouseDelta.x;
            }
            ImGui::SameLine();
            RenderRightParamPanel(m_rightPanelWidth);
        }
        ImGui::End();
    }
}
