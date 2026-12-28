/**
 * @file FleetApp.cpp
 * @brief Block 8C-3/8C-4: Fleet GUI (config, run control,
 *        benchmark/profile, 2D watched view).
 */
#include "FleetApp.h"

#include <imgui.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace FRCBananaSim::Tools::Fleet
{
    namespace
    {
        using namespace FRCBananaSim::Fleet;
        namespace Headless = FRCBananaSim::Headless;
        namespace fs = std::filesystem;

        const char* kFieldExtentLabels[] = { "none", "quarter", "half", "full" };
        const char* kBallLabels[] = { "none", "few", "half", "full" };
        const char* kLimelightLabels[] = { "none", "analytical", "hybrid", "full" };
        const char* kRobotsPerWorkerLabels[] = { "1", "6" };
        const char* kPhaseLabels[] = { "auto", "teleop", "full" };
        const char* kBatteryLabels[] = { "fresh", "sagging" };
        const char* kOnOffLabels[] = { "off", "on" };
        const char* kThreadingLabels[] = {
            "Auto (recommended)", "Core budget (hw/W)", "1 thread/worker", "Headless default"
        };
        const char* kThreadingKeys[] = { "auto", "budget", "single", "default" };
        const char* kAffinityLabels[] = {
            "Auto (pin >= hw)", "Unpinned", "Physical-first", "Core-pair (SMT)"
        };
        const char* kAffinityKeys[] = { "auto", "none", "logical", "core-pair" };

        void CopyToBuf(char* buf, size_t bufSize, const std::string& s)
        {
            std::snprintf(buf, bufSize, "%s", s.c_str());
        }

        std::string Trim(const std::string& s)
        {
            const size_t b = s.find_first_not_of(" \t\r\n");
            if (b == std::string::npos) return {};
            const size_t e = s.find_last_not_of(" \t\r\n");
            return s.substr(b, e - b + 1);
        }

        std::vector<std::string> SplitCommaList(const char* text)
        {
            std::vector<std::string> out;
            std::string cur;
            for (const char* p = text; ; ++p)
            {
                if (*p == ',' || *p == '\0')
                {
                    std::string v = Trim(cur);
                    if (!v.empty()) out.push_back(v);
                    cur.clear();
                    if (*p == '\0') break;
                }
                else
                {
                    cur += *p;
                }
            }
            return out;
        }

        bool Combo(const char* label, int& idx, const char* const* items, int count)
        {
            idx = std::clamp(idx, 0, count - 1);
            return ImGui::Combo(label, &idx, items, count);
        }

        void HelpText(const char* text)
        {
            ImGui::TextDisabled("%s", text);
        }

        void HelpTextWrapped(const char* text)
        {
            ImGui::PushStyleColor(ImGuiCol_Text,
                                  ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            ImGui::TextWrapped("%s", text);
            ImGui::PopStyleColor();
        }

        // Tolerant last-run JSON readers: a missing or wrong-typed
        // key leaves the current (default/profile-seeded) value
        // alone instead of failing the whole restore, so an old
        // or hand-edited file still restores what it can.
        bool JsonString(const nlohmann::json& j, const char* key, std::string& out)
        {
            if (!j.is_object() || !j.contains(key) || !j[key].is_string())
                return false;
            out = j[key].get<std::string>();
            return true;
        }

        bool JsonDouble(const nlohmann::json& j, const char* key, double& out)
        {
            if (!j.is_object() || !j.contains(key) || !j[key].is_number())
                return false;
            out = j[key].get<double>();
            return std::isfinite(out);
        }

        bool JsonInt(const nlohmann::json& j, const char* key, int& out)
        {
            double v = 0.0;
            if (!JsonDouble(j, key, v)) return false;
            out = static_cast<int>(v);
            return true;
        }

        bool JsonBool(const nlohmann::json& j, const char* key, bool& out)
        {
            if (!j.is_object() || !j.contains(key) || !j[key].is_boolean())
                return false;
            out = j[key].get<bool>();
            return true;
        }

        bool JsonUInt64(const nlohmann::json& j, const char* key, uint64_t& out)
        {
            if (!j.is_object() || !j.contains(key)) return false;
            const nlohmann::json& v = j[key];
            if (v.is_number_unsigned())
            {
                out = v.get<uint64_t>();
                return true;
            }
            if (v.is_number_integer() && v.get<int64_t>() >= 0)
            {
                out = static_cast<uint64_t>(v.get<int64_t>());
                return true;
            }
            return false;
        }

        // Dropdowns persist as their label strings ("full",
        // "analytical", ...), not indices, so reordering a
        // dropdown later cannot silently restore a different
        // selection. Unknown label keeps the fallback.
        int IndexOfLabel(const char* const* labels, int count,
                         const std::string& value, int fallback)
        {
            for (int i = 0; i < count; ++i)
                if (value == labels[i]) return i;
            return fallback;
        }
    } // namespace

    FleetApp::FleetApp(fs::path exeDir)
        : m_exeDir(std::move(exeDir))
    {
        // Default headless exe: sibling of the Fleet exe.
        const fs::path sibling = m_exeDir.empty()
            ? fs::path("FRCBananaSimHeadless.exe")
            : m_exeDir / "FRCBananaSimHeadless.exe";
        CopyToBuf(m_headlessExeBuf, sizeof(m_headlessExeBuf), sibling.string());
        m_profilePath = ResolveProfilePath();
        m_lastRunPath = LastRunPathFromProfile();
    }

    FleetApp::~FleetApp()
    {
        Shutdown();
    }

    void FleetApp::Initialize()
    {
        DiscoverFieldPacks();
        DiscoverRobotProfiles();
        m_profilePath = ResolveProfilePath();
        m_lastRunPath = LastRunPathFromProfile();
        // Profile first (benchmark overrides seed worker/speed/
        // watch), then the last run over it: the exact GUI state
        // from last time always wins, so nothing needs retyping.
        LoadProfileFromDisk();
        LoadLastRunFromDisk();
        m_lastRunSavedJson = SerializeLastRun();
        m_lastRunPendingJson = m_lastRunSavedJson;
        m_lastRunPendingSinceS = m_elapsedS;
        m_lastRunTracking = true;
        RefreshFieldDimsIfNeeded();
    }

    void FleetApp::Shutdown()
    {
        // Flush any debounced last-run change before closing, so
        // quitting right after an edit still remembers it.
        if (m_lastRunTracking &&
            SerializeLastRun() != m_lastRunSavedJson)
            SaveLastRunNow();
        m_benchCancel.store(true);
        if (m_benchThread.joinable()) m_benchThread.join();
        m_benchRunning.store(false);
        if (m_fleetStarted)
        {
            m_coordinator.Stop();
            m_fleetStarted = false;
        }
    }

    // ------------------------------------------------------------------
    // Paths, field packs, profile
    // ------------------------------------------------------------------

    fs::path FleetApp::ResolveProfilePath() const
    {
        // FRCBananaSim/Saved under the cwd, or under exeDir/...
        // (exe usually lives in a build dir next to the repo root).
        std::error_code ec;
        const fs::path cwd = fs::current_path(ec);
        std::vector<fs::path> candidates;
        if (!cwd.empty())
        {
            candidates.push_back(cwd / "FRCBananaSim" / "Saved" / "fleet_profile.json");
            candidates.push_back(cwd / "Saved" / "fleet_profile.json");
        }
        if (!m_exeDir.empty())
        {
            candidates.push_back(m_exeDir / ".." / "FRCBananaSim" / "Saved" / "fleet_profile.json");
            candidates.push_back(m_exeDir / ".." / ".." / "FRCBananaSim" / "Saved" / "fleet_profile.json");
            candidates.push_back(m_exeDir / "Saved" / "fleet_profile.json");
        }
        // Prefer the first candidate whose FRCBananaSim (or Saved
        // parent) directory already exists; otherwise the first
        // candidate (SaveProfileToDisk creates the directory).
        for (const auto& c : candidates)
        {
            const fs::path root = c.parent_path().parent_path();
            if (fs::is_directory(root, ec)) return c.lexically_normal();
        }
        return candidates.empty() ? fs::path("Saved/fleet_profile.json")
                                  : candidates.front().lexically_normal();
    }

    void FleetApp::DiscoverFieldPacks()
    {
        m_fieldPacks.clear();
        std::error_code ec;
        const fs::path cwd = fs::current_path(ec);
        std::vector<fs::path> roots;
        if (!cwd.empty())
        {
            roots.push_back(cwd / "FRCBananaSim" / "Resources" / "Fields");
            roots.push_back(cwd / "Resources" / "Fields");
        }
        if (!m_exeDir.empty())
        {
            roots.push_back(m_exeDir / ".." / "FRCBananaSim" / "Resources" / "Fields");
            roots.push_back(m_exeDir / ".." / ".." / "FRCBananaSim" / "Resources" / "Fields");
            roots.push_back(m_exeDir / "Resources" / "Fields");
        }
        for (const auto& root : roots)
        {
            if (!fs::is_directory(root, ec)) continue;
            for (const auto& entry : fs::directory_iterator(root, ec))
            {
                if (!entry.is_directory(ec)) continue;
                if (!fs::is_regular_file(entry.path() / "field.json", ec)) continue;
                const std::string name = entry.path().filename().string();
                const bool seen = std::any_of(m_fieldPacks.begin(), m_fieldPacks.end(),
                    [&](const auto& p) { return p.first == name; });
                if (!seen) m_fieldPacks.push_back({ name, entry.path() });
            }
        }
        std::sort(m_fieldPacks.begin(), m_fieldPacks.end(),
                  [](const auto& a, const auto& b) { return a.first < b.first; });
    }

    void FleetApp::DiscoverRobotProfiles()
    {
        m_robotProfiles.clear();
        std::error_code ec;
        const fs::path cwd = fs::current_path(ec);
        std::vector<fs::path> roots;
        if (!cwd.empty())
        {
            roots.push_back(cwd / "FRCBananaSim" / "Resources" / "Robots");
            roots.push_back(cwd / "Resources" / "Robots");
        }
        if (!m_exeDir.empty())
        {
            roots.push_back(m_exeDir / ".." / "FRCBananaSim" / "Resources" / "Robots");
            roots.push_back(m_exeDir / ".." / ".." / "FRCBananaSim" / "Resources" / "Robots");
            roots.push_back(m_exeDir / "Resources" / "Robots");
        }
        for (const auto& root : roots)
        {
            if (!fs::is_directory(root, ec)) continue;
            for (const auto& entry : fs::directory_iterator(root, ec))
            {
                if (!entry.is_directory(ec)) continue;
                const bool hasSidecar =
                    fs::is_regular_file(entry.path() / "sidecar.json", ec);
                const bool hasManifest =
                    fs::is_regular_file(entry.path() / "manifest.json", ec);
                if (!hasSidecar && !hasManifest) continue;
                const std::string name = entry.path().filename().string();
                const bool seen = std::any_of(
                    m_robotProfiles.begin(), m_robotProfiles.end(),
                    [&](const auto& p) { return std::get<0>(p) == name; });
                if (!seen)
                    m_robotProfiles.push_back({ name, entry.path(), hasManifest });
            }
        }
        std::sort(m_robotProfiles.begin(), m_robotProfiles.end(),
                  [](const auto& a, const auto& b) {
                      return std::get<0>(a) < std::get<0>(b);
                  });
    }

    void FleetApp::LoadProfileFromDisk()
    {
        m_hasProfile = false;
        std::error_code ec;
        if (!fs::is_regular_file(m_profilePath, ec))
        {
            m_profileStatusText = "No profile at " + m_profilePath.string() +
                                  " (run the benchmark to create one).";
            return;
        }
        std::string error;
        FleetProfile loaded;
        if (!LoadProfile(m_profilePath.string(), loaded, error))
        {
            m_profileStatusText = "Profile load failed: " + error;
            return;
        }
        m_profile = loaded;
        m_hasProfile = true;
        // User overrides from the profile seed the controls; the
        // recommendation itself is only applied on request.
        m_workerCount = std::clamp(m_profile.configuredInstances, 1, kMaxWorkers);
        m_speedX = static_cast<float>(std::clamp(m_profile.configuredSpeedX, 1.0, 20.0));
        m_watchEnabled = m_profile.watchEnabled;
        m_watchRenderFps = static_cast<float>(std::clamp(m_profile.watchRenderFps, 1.0, 120.0));
        m_profileStatusText = "Loaded profile from " + m_profilePath.string();
    }

    void FleetApp::ApplyOverridesToProfile()
    {
        m_profile.configuredInstances = m_workerCount;
        m_profile.configuredSpeedX = m_speedX;
        m_profile.watchEnabled = m_watchEnabled;
        m_profile.watchRenderFps = m_watchRenderFps;
    }

    bool FleetApp::SaveProfileToDisk(std::string& error)
    {
        std::error_code ec;
        const fs::path parent = m_profilePath.parent_path();
        if (!parent.empty()) fs::create_directories(parent, ec);
        if (ec)
        {
            error = "cannot create " + parent.string() + ": " + ec.message();
            return false;
        }
        ApplyOverridesToProfile();
        if (!SaveProfile(m_profilePath.string(), m_profile, error)) return false;
        m_hasProfile = true;
        m_profileStatusText = "Saved profile to " + m_profilePath.string();
        return true;
    }

    // ------------------------------------------------------------------
    // Last-run persistence (Saved/fleet_last_run.json)
    // ------------------------------------------------------------------

    fs::path FleetApp::LastRunPathFromProfile() const
    {
        // Same Saved folder the profile resolved to, so the two
        // per-machine files always sit side by side wherever
        // Fleet was launched from.
        const fs::path parent = m_profilePath.parent_path();
        return parent.empty() ? fs::path("Saved/fleet_last_run.json")
                              : parent / "fleet_last_run.json";
    }

    std::string FleetApp::SerializeLastRun() const
    {
        nlohmann::json j;
        j["version"] = 1;
        j["workers"] = m_workerCount;
        j["speedX"] = m_speedX;
        j["durationSimS"] = m_durationSimS;
        j["headlessExe"] = m_headlessExeBuf;
        j["robotExe"] = m_robotExeBuf;
        j["robotArgs"] = m_robotArgsBuf;
        j["robotProfile"] = m_robotFolderBuf;
        j["fieldPack"] = m_fieldPackBuf;
        j["environment"] = {
            { "field", kFieldExtentLabels[std::clamp(m_fieldExtentIdx, 0, 3)] },
            { "balls", kBallLabels[std::clamp(m_ballsIdx, 0, 3)] },
            { "limelight", kLimelightLabels[std::clamp(m_limelightIdx, 0, 3)] },
            { "robotsPerWorker", (m_robotsPerWorkerIdx == 1) ? 6 : 1 },
            { "mechanisms", m_mechanisms },
            { "phase", kPhaseLabels[std::clamp(m_phaseIdx, 0, 2)] },
            { "poseJitterPosM", m_poseJitterPosM },
            { "poseJitterHeadingDeg", m_poseJitterHeadingDeg },
            { "seed", m_seedBase },
            { "battery", kBatteryLabels[std::clamp(m_batteryIdx, 0, 1)] },
            { "sensorNoise", m_sensorNoise },
            { "sensorNoiseScale", m_sensorNoiseScale },
        };
        j["sweep"] = {
            { "envVar", m_sweepEnvVarBuf },
            { "ntTopic", m_sweepNtTopicBuf },
            { "values", m_sweepValuesBuf },
        };
        j["watch"] = {
            { "enabled", m_watchEnabled },
            { "index", m_watchIndex },
            { "renderFps", m_watchRenderFps },
        };
        j["benchmark"] = {
            { "minAcceptableSpeedX", m_benchMinAcceptableSpeedX },
            { "maxProbe", m_benchMaxProbe },
            { "trialDurationSimS", m_benchTrialDurationSimS },
        };
        j["scheduling"] = {
            { "threading", kThreadingKeys[std::clamp(m_threadingStrategyIdx, 0, 3)] },
            { "affinity", kAffinityKeys[std::clamp(m_affinityModeIdx, 0, 3)] },
            { "belowNormalPriority", m_belowNormalPriority },
        };
        return j.dump(2) + "\n";
    }

    void FleetApp::LoadLastRunFromDisk()
    {
        std::error_code ec;
        if (!fs::is_regular_file(m_lastRunPath, ec))
        {
            m_lastRunStatusText =
                "Settings auto-save to Saved/fleet_last_run.json and "
                "restore on launch.";
            return;
        }
        std::ifstream in(m_lastRunPath);
        nlohmann::json j;
        try
        {
            if (!in) throw std::runtime_error("cannot open file");
            in >> j;
            if (!j.is_object()) throw std::runtime_error("not a JSON object");
        }
        catch (const std::exception& ex)
        {
            // Keep defaults/profile seeding and do not overwrite
            // the unreadable file until the user actually changes
            // a setting or presses Start (baseline is set by the
            // caller from the un-restored state).
            m_lastRunStatusText =
                std::string("Could not restore last run from ") +
                m_lastRunPath.string() + " (" + ex.what() +
                "); using defaults. It will be overwritten when "
                "settings change or on Start.";
            return;
        }

        std::string s;
        double d = 0.0;
        int i = 0;
        bool b = false;
        if (JsonInt(j, "workers", i))
            m_workerCount = std::clamp(i, 1, kMaxWorkers);
        if (JsonDouble(j, "speedX", d))
            m_speedX = static_cast<float>(std::clamp(d, 1.0, 20.0));
        if (JsonDouble(j, "durationSimS", d))
            m_durationSimS = std::max(0.1f, static_cast<float>(d));
        if (JsonString(j, "headlessExe", s))
            CopyToBuf(m_headlessExeBuf, sizeof(m_headlessExeBuf), s);
        if (JsonString(j, "robotExe", s))
            CopyToBuf(m_robotExeBuf, sizeof(m_robotExeBuf), s);
        if (JsonString(j, "robotArgs", s))
            CopyToBuf(m_robotArgsBuf, sizeof(m_robotArgsBuf), s);
        if (JsonString(j, "robotProfile", s))
            CopyToBuf(m_robotFolderBuf, sizeof(m_robotFolderBuf), s);
        if (JsonString(j, "fieldPack", s))
            CopyToBuf(m_fieldPackBuf, sizeof(m_fieldPackBuf), s);

        if (j.contains("environment") && j["environment"].is_object())
        {
            const nlohmann::json& e = j["environment"];
            if (JsonString(e, "field", s))
                m_fieldExtentIdx = IndexOfLabel(kFieldExtentLabels, 4, s, m_fieldExtentIdx);
            if (JsonString(e, "balls", s))
                m_ballsIdx = IndexOfLabel(kBallLabels, 4, s, m_ballsIdx);
            if (JsonString(e, "limelight", s))
                m_limelightIdx = (s == "fast") ? 1 : ((s == "vision" || s == "vision-only") ? 3 : IndexOfLabel(kLimelightLabels, 4, s, m_limelightIdx));
            if (JsonInt(e, "robotsPerWorker", i))
                m_robotsPerWorkerIdx = (i == 6) ? 1 : 0;
            if (JsonBool(e, "mechanisms", b)) m_mechanisms = b;
            if (JsonString(e, "phase", s))
                m_phaseIdx = IndexOfLabel(kPhaseLabels, 3, s, m_phaseIdx);
            if (JsonDouble(e, "poseJitterPosM", d))
                m_poseJitterPosM = std::max(0.0f, static_cast<float>(d));
            if (JsonDouble(e, "poseJitterHeadingDeg", d))
                m_poseJitterHeadingDeg = std::max(0.0f, static_cast<float>(d));
            JsonUInt64(e, "seed", m_seedBase);
            if (JsonString(e, "battery", s))
                m_batteryIdx = IndexOfLabel(kBatteryLabels, 2, s, m_batteryIdx);
            if (JsonBool(e, "sensorNoise", b)) m_sensorNoise = b;
            if (JsonDouble(e, "sensorNoiseScale", d)) m_sensorNoiseScale = std::clamp(float(d),0.0f,2.0f);
        }
        if (j.contains("sweep") && j["sweep"].is_object())
        {
            const nlohmann::json& sw = j["sweep"];
            if (JsonString(sw, "envVar", s))
                CopyToBuf(m_sweepEnvVarBuf, sizeof(m_sweepEnvVarBuf), s);
            if (JsonString(sw, "ntTopic", s))
                CopyToBuf(m_sweepNtTopicBuf, sizeof(m_sweepNtTopicBuf), s);
            if (JsonString(sw, "values", s))
                CopyToBuf(m_sweepValuesBuf, sizeof(m_sweepValuesBuf), s);
        }
        if (j.contains("watch") && j["watch"].is_object())
        {
            const nlohmann::json& w = j["watch"];
            if (JsonBool(w, "enabled", b)) m_watchEnabled = b;
            if (JsonInt(w, "index", i))
                m_watchIndex = std::clamp(i, 0, kMaxWorkers - 1);
            if (JsonDouble(w, "renderFps", d))
                m_watchRenderFps = static_cast<float>(std::clamp(d, 1.0, 120.0));
        }
        if (j.contains("benchmark") && j["benchmark"].is_object())
        {
            const nlohmann::json& bn = j["benchmark"];
            if (JsonDouble(bn, "minAcceptableSpeedX", d))
                m_benchMinAcceptableSpeedX =
                    static_cast<float>(std::clamp(d, 0.1, 20.0));
            if (JsonInt(bn, "maxProbe", i))
                m_benchMaxProbe = std::clamp(i, 1, kMaxWorkers);
            if (JsonDouble(bn, "trialDurationSimS", d))
                m_benchTrialDurationSimS = std::max(0.1f, static_cast<float>(d));
        }
        if (j.contains("scheduling") && j["scheduling"].is_object())
        {
            const nlohmann::json& sc = j["scheduling"];
            if (JsonString(sc, "threading", s))
            {
                for (int k = 0; k < 4; ++k)
                    if (s == kThreadingKeys[k]) m_threadingStrategyIdx = k;
            }
            if (JsonString(sc, "affinity", s))
            {
                for (int k = 0; k < 4; ++k)
                    if (s == kAffinityKeys[k]) m_affinityModeIdx = k;
            }
            if (JsonBool(sc, "belowNormalPriority", b))
                m_belowNormalPriority = b;
        }
        m_lastRunStatusText =
            "Restored last run settings from Saved/fleet_last_run.json "
            "(auto-saves on change and on Start).";
    }

    bool FleetApp::SaveLastRunToDisk(std::string& error)
    {
        std::error_code ec;
        const fs::path parent = m_lastRunPath.parent_path();
        if (!parent.empty()) fs::create_directories(parent, ec);
        if (ec)
        {
            error = "cannot create " + parent.string() + ": " + ec.message();
            return false;
        }
        // Write to a temp sibling, then rename over the target,
        // so a crash mid-write cannot leave a truncated file
        // that the next launch would fail to restore.
        const fs::path tmpPath = m_lastRunPath.string() + ".tmp";
        {
            std::ofstream out(tmpPath, std::ios::trunc);
            if (!out)
            {
                error = "cannot write " + tmpPath.string();
                return false;
            }
            out << SerializeLastRun();
            out.flush();
            if (!out)
            {
                error = "cannot write " + tmpPath.string();
                return false;
            }
        }
        fs::rename(tmpPath, m_lastRunPath, ec);
        if (ec)
        {
            // Windows rename does not replace an existing file;
            // remove the target and retry once.
            std::error_code removeEc;
            fs::remove(m_lastRunPath, removeEc);
            ec.clear();
            fs::rename(tmpPath, m_lastRunPath, ec);
        }
        if (ec)
        {
            error = "cannot replace " + m_lastRunPath.string() + ": " +
                    ec.message();
            return false;
        }
        m_lastRunSavedJson = SerializeLastRun();
        m_lastRunPendingJson = m_lastRunSavedJson;
        m_lastRunStatusText =
            "Saved last run settings to Saved/fleet_last_run.json.";
        return true;
    }

    void FleetApp::SaveLastRunNow()
    {
        if (!m_lastRunTracking) return;
        std::string error;
        if (!SaveLastRunToDisk(error))
            m_lastRunStatusText = "Last run auto-save failed: " + error;
    }

    void FleetApp::TrackLastRunChanges()
    {
        if (!m_lastRunTracking) return;
        const std::string current = SerializeLastRun();
        if (current != m_lastRunPendingJson)
        {
            // Still being edited (typing, slider drag): restart
            // the debounce window instead of writing per frame.
            m_lastRunPendingJson = current;
            m_lastRunPendingSinceS = m_elapsedS;
            return;
        }
        if (current != m_lastRunSavedJson &&
            m_elapsedS - m_lastRunPendingSinceS >= 0.5)
            SaveLastRunNow();
    }

    // ------------------------------------------------------------------
    // Config assembly
    // ------------------------------------------------------------------

    FleetConfig FleetApp::BuildConfig() const
    {
        FleetConfig c;
        c.workerCount = m_workerCount;
        c.speedX = m_speedX;
        c.durationSimS = m_durationSimS;
        c.headlessExe = Trim(m_headlessExeBuf);
        c.robotExe = Trim(m_robotExeBuf);
        c.robotArgs = m_robotArgsBuf;
        c.robotFolder = Trim(m_robotFolderBuf);
        c.fieldPack = Trim(m_fieldPackBuf);
        // Lockstep needs a robot-code client to ack each slice;
        // headless-only runs (synthetic/benchmark) free-run.
        c.lockstep = !c.robotExe.empty();
        c.seedBase = m_seedBase;
        c.sweepEnvVar = Trim(m_sweepEnvVarBuf);
        c.sweepNtTopic = Trim(m_sweepNtTopicBuf);
        c.sweepValues = (c.sweepEnvVar.empty() && c.sweepNtTopic.empty())
            ? std::vector<std::string>{}
            : SplitCommaList(m_sweepValuesBuf);
        c.watchEnabled = m_watchEnabled;
        c.watchIndex = m_watchIndex;
        c.watchRenderFps = m_watchRenderFps;

        Headless::EnvironmentOptions& env = c.env;
        env.lockstep = c.lockstep;
        env.speedX = c.speedX;
        env.fieldExtent = static_cast<Headless::FieldExtent>(m_fieldExtentIdx);
        env.balls = static_cast<Headless::BallCount>(m_ballsIdx);
        env.limelight = static_cast<Headless::LimelightMode>(m_limelightIdx);
        env.robotsPerWorker = (m_robotsPerWorkerIdx == 1) ? 6 : 1;
        env.mechanisms = m_mechanisms;
        env.phase = static_cast<Headless::MatchPhase>(m_phaseIdx);
        env.phaseExplicit = true;
        env.poseJitterPosM = m_poseJitterPosM;
        env.poseJitterHeadingDeg = m_poseJitterHeadingDeg;
        env.seed = m_seedBase;
        env.battery = static_cast<Headless::BatteryMode>(m_batteryIdx);
        env.sensorNoise = m_sensorNoise;
        env.sensorNoiseScale = m_sensorNoiseScale;
        switch (std::clamp(m_threadingStrategyIdx, 0, 3))
        {
        case 1: c.threadingStrategy = ThreadingStrategy::CoreBudget; break;
        case 2: c.threadingStrategy = ThreadingStrategy::SingleThread; break;
        case 3: c.threadingStrategy = ThreadingStrategy::HeadlessDefault; break;
        default: c.threadingStrategy = ThreadingStrategy::Auto; break;
        }
        switch (std::clamp(m_affinityModeIdx, 0, 3))
        {
        case 1: c.affinityMode = AffinityMode::Unpinned; break;
        case 2: c.affinityMode = AffinityMode::PhysicalFirst; break;
        case 3: c.affinityMode = AffinityMode::CorePair; break;
        default: c.affinityMode = AffinityMode::Auto; break;
        }
        c.belowNormalPriority = m_belowNormalPriority;
        return c;
    }

    // ------------------------------------------------------------------
    // Run control
    // ------------------------------------------------------------------

    void FleetApp::StartFleet()
    {
        m_errorText.clear();
        // Remember exactly what was started (even if validation
        // then rejects it, it is still the last configuration).
        SaveLastRunNow();
        const FleetConfig config = BuildConfig();
        std::string error;
        if (!ValidateFleetConfig(config, error))
        {
            m_errorText = error;
            m_statusText = "Not started: invalid configuration.";
            return;
        }
        if (!m_coordinator.Start(config, error))
        {
            m_errorText = error;
            m_statusText = "Start failed (all workers torn down).";
            m_fleetStarted = false;
            return;
        }
        m_fleetStarted = true;
        m_watchTrail.clear();
        m_watchHasPose = false;
        m_lastWatchSampleS = -1e9;
        m_statusText = "Running " + std::to_string(config.workerCount) +
                       " worker(s) at " + std::to_string(config.speedX) + "x.";
    }

    void FleetApp::Tick(double dt)
    {
        m_elapsedS += dt;
        TrackLastRunChanges();
        if (m_fleetStarted) m_coordinator.Poll();
        ReapBenchmarkIfDone();

        // Watched-pose sampling is throttled to the watch render
        // rate, independent of sim speed and of the GUI frame rate.
        if (m_watchEnabled && m_fleetStarted)
        {
            const double interval = 1.0 / std::max(1.0f, m_watchRenderFps);
            if (m_elapsedS - m_lastWatchSampleS >= interval)
            {
                m_lastWatchSampleS = m_elapsedS;
                const auto& statuses = m_coordinator.Statuses();
                if (m_watchIndex >= 0 &&
                    m_watchIndex < static_cast<int>(statuses.size()) &&
                    statuses[static_cast<size_t>(m_watchIndex)].hasPose)
                {
                    const WorkerStatus& s = statuses[static_cast<size_t>(m_watchIndex)];
                    m_watchHasPose = true;
                    m_watchPosXM = s.posXM;
                    m_watchPosYM = s.posYM;
                    m_watchHeadingDeg = s.headingDeg;
                    if (m_watchTrail.empty() ||
                        std::hypot(s.posXM - m_watchTrail.back().first,
                                   s.posYM - m_watchTrail.back().second) > 0.02)
                    {
                        m_watchTrail.push_back({ s.posXM, s.posYM });
                        while (m_watchTrail.size() > 2000) m_watchTrail.pop_front();
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------
    // Benchmark (worker thread; progress via mutex/atomic)
    // ------------------------------------------------------------------

    void FleetApp::StartBenchmark()
    {
        if (m_benchRunning.load()) return;
        m_errorText.clear();
        SaveLastRunNow();
        const FleetConfig config = BuildConfig();
        std::string error;
        if (!ValidateFleetConfig(config, error))
        {
            m_errorText = error;
            m_statusText = "Benchmark not started: invalid configuration.";
            return;
        }
        const std::vector<int> probes = DefaultProbeCounts(
            std::clamp(m_benchMaxProbe, 1, kMaxWorkers));
        const double trialDuration = m_benchTrialDurationSimS;
        const double minAcceptable = m_benchMinAcceptableSpeedX;

        {
            std::lock_guard<std::mutex> lock(m_benchMutex);
            m_benchTrials.clear();
            m_benchResultError.clear();
            m_benchResultOk = false;
        }
        m_benchCancel.store(false);
        m_benchDone.store(false);
        m_benchRunning.store(true);
        m_statusText = "Benchmark running (" + std::to_string(probes.size()) +
                       " probe count(s))...";

        m_benchThread = std::thread([this, config, probes, trialDuration, minAcceptable]()
        {
            FleetProfile profile;
            std::string benchError;
            const bool ok = RunBenchmark(
                config, probes, trialDuration, minAcceptable,
                [this](const BenchmarkTrial& trial)
                {
                    {
                        std::lock_guard<std::mutex> lock(m_benchMutex);
                        m_benchTrials.push_back(trial);
                    }
                    return !m_benchCancel.load();
                },
                profile, benchError);
            {
                std::lock_guard<std::mutex> lock(m_benchMutex);
                m_benchResultProfile = profile;
                m_benchResultError = benchError;
                m_benchResultOk = ok;
            }
            m_benchDone.store(true);
            m_benchRunning.store(false);
        });
    }

    void FleetApp::ReapBenchmarkIfDone()
    {
        if (!m_benchDone.load() || !m_benchThread.joinable()) return;
        m_benchThread.join();
        m_benchDone.store(false);

        FleetProfile result;
        std::string benchError;
        bool ok = false;
        {
            std::lock_guard<std::mutex> lock(m_benchMutex);
            result = m_benchResultProfile;
            benchError = m_benchResultError;
            ok = m_benchResultOk;
        }
        if (m_benchCancel.load())
        {
            m_statusText = "Benchmark cancelled; profile not updated.";
            return;
        }
        if (!ok)
        {
            m_errorText = benchError.empty() ? "Benchmark failed." : benchError;
            m_statusText = "Benchmark failed; profile not updated.";
            return;
        }
        m_profile = result;
        m_hasProfile = true;
        std::string saveError;
        if (!SaveProfileToDisk(saveError))
        {
            m_errorText = "Benchmark done, but profile save failed: " + saveError;
        }
        char speedBuf[32];
        std::snprintf(speedBuf, sizeof(speedBuf), "%.1f",
                      m_profile.recommendedSpeedX);
        m_statusText = "Benchmark done: recommended " +
                       std::to_string(m_profile.recommendedInstances) +
                       " worker(s) at " + speedBuf +
                       "x (measured sustainable speed" +
                       (m_profile.recommendationMeetsFloor
                            ? std::string{}
                            : ", below your min acceptable speed") +
                       ") for: " + m_profile.environmentLabel;
    }

    // ------------------------------------------------------------------
    // Watched-view field dimensions (field.json read-only)
    // ------------------------------------------------------------------

    void FleetApp::RefreshFieldDimsIfNeeded()
    {
        const std::string pack = Trim(m_fieldPackBuf);
        if (pack == m_fieldDimsPackKey) return;
        m_fieldDimsPackKey = pack;
        m_fieldLengthM = 16.0;
        m_fieldWidthM = 8.0;
        m_fieldDimsFromPack = false;

        // Resolve the pack directory: direct path, or a discovered
        // pack by name. field.json is only ever read here.
        std::error_code ec;
        fs::path fieldJson;
        const fs::path asPath(pack);
        if (fs::is_regular_file(asPath / "field.json", ec))
            fieldJson = asPath / "field.json";
        else if (fs::is_regular_file(asPath, ec) && asPath.filename() == "field.json")
            fieldJson = asPath;
        else
        {
            for (const auto& p : m_fieldPacks)
            {
                if (p.first == pack)
                {
                    fieldJson = p.second / "field.json";
                    break;
                }
            }
        }
        if (fieldJson.empty()) return;

        std::ifstream in(fieldJson);
        if (!in) return;
        try
        {
            nlohmann::json j;
            in >> j;
            const double length = j.value("fieldLengthM", 0.0);
            const double width = j.value("fieldWidthM", 0.0);
            if (length > 0.0 && width > 0.0)
            {
                m_fieldLengthM = length;
                m_fieldWidthM = width;
                m_fieldDimsFromPack = true;
            }
        }
        catch (const std::exception&)
        {
            // Unreadable pack: keep the generic 2:1 rectangle and
            // say so in the watched view label.
        }
    }

    // ------------------------------------------------------------------
    // UI
    // ------------------------------------------------------------------

    void FleetApp::RenderUI()
    {
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(viewport->WorkPos);
        ImGui::SetNextWindowSize(viewport->WorkSize);
        ImGui::Begin("Fleet", nullptr,
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);

        ImGui::BeginChild("FleetConfig", ImVec2(470.0f, 0.0f), true);
        RenderConfigPanel();
        ImGui::EndChild();

        ImGui::SameLine();
        ImGui::BeginChild("FleetRun", ImVec2(0.0f, 0.0f), false);
        RenderRunPanel();
        ImGui::Separator();
        RenderBenchmarkPanel();
        ImGui::Separator();
        if (m_watchEnabled) RenderWatchedView();
        RenderStatusTables();
        ImGui::EndChild();

        ImGui::End();
    }

    void FleetApp::RenderConfigPanel()
    {
        const bool busy = m_coordinator.IsRunning() || m_benchRunning.load();
        ImGui::BeginDisabled(busy);

        ImGui::TextUnformatted("Fleet");
        ImGui::SliderInt("Workers", &m_workerCount, 1, kMaxWorkers);
        ImGui::SliderFloat("Speed (x)", &m_speedX, 1.0f, 20.0f, "%.1f");
        ImGui::InputFloat("Duration (sim s)", &m_durationSimS, 1.0f, 15.0f, "%.1f");
        m_durationSimS = std::max(0.1f, m_durationSimS);

        ImGui::SeparatorText("Processes");
        ImGui::InputText("Headless exe", m_headlessExeBuf, sizeof(m_headlessExeBuf));
        ImGui::InputText("Robot exe", m_robotExeBuf, sizeof(m_robotExeBuf));
        HelpText("Empty robot exe = headless-only (free-running, no lockstep).");
        ImGui::InputText("Robot args", m_robotArgsBuf, sizeof(m_robotArgsBuf));
        {
            // Robot profile dropdown: folders under
            // Resources/Robots (sidecar/manifest), never free text.
            // Empty selection = default robot from banana_sim.cfg.
            const std::string current = Trim(m_robotFolderBuf);
            const char* preview = current.empty()
                ? "(default from banana_sim.cfg)"
                : m_robotFolderBuf;
            if (ImGui::BeginCombo("Robot profile", preview))
            {
                const bool defaultSelected = current.empty();
                if (ImGui::Selectable("(default from banana_sim.cfg)",
                                      defaultSelected))
                    CopyToBuf(m_robotFolderBuf, sizeof(m_robotFolderBuf), "");
                if (defaultSelected) ImGui::SetItemDefaultFocus();
                for (const auto& profile : m_robotProfiles)
                {
                    const std::string& name = std::get<0>(profile);
                    const bool hasManifest = std::get<2>(profile);
                    const std::string label = hasManifest
                        ? name
                        : name + " (no manifest.json)";
                    const bool isSelected = (name == current);
                    if (ImGui::Selectable(label.c_str(), isSelected))
                        CopyToBuf(m_robotFolderBuf, sizeof(m_robotFolderBuf),
                                  name);
                    if (isSelected) ImGui::SetItemDefaultFocus();
                }
                ImGui::EndCombo();
            }
            if (m_robotProfiles.empty())
                HelpText("No robot profiles discovered under Resources/Robots "
                         "near the cwd or exe; default robot will be used.");
        }

        ImGui::SeparatorText("Field pack");
        if (!m_fieldPacks.empty())
        {
            const std::string current = Trim(m_fieldPackBuf);
            int selected = -1;
            for (int i = 0; i < static_cast<int>(m_fieldPacks.size()); ++i)
                if (m_fieldPacks[static_cast<size_t>(i)].first == current) selected = i;
            const char* preview = selected >= 0
                ? m_fieldPacks[static_cast<size_t>(selected)].first.c_str()
                : "(custom, see text below)";
            if (ImGui::BeginCombo("Discovered packs", preview))
            {
                for (int i = 0; i < static_cast<int>(m_fieldPacks.size()); ++i)
                {
                    const bool isSelected = (i == selected);
                    if (ImGui::Selectable(m_fieldPacks[static_cast<size_t>(i)].first.c_str(), isSelected))
                        CopyToBuf(m_fieldPackBuf, sizeof(m_fieldPackBuf),
                                  m_fieldPacks[static_cast<size_t>(i)].first);
                    if (isSelected) ImGui::SetItemDefaultFocus();
                }
                ImGui::EndCombo();
            }
        }
        else
        {
            HelpText("No field packs discovered under Resources/Fields near the cwd or exe.");
        }
        ImGui::InputText("Field pack (name or path)", m_fieldPackBuf, sizeof(m_fieldPackBuf));

        ImGui::SeparatorText("Environment");
        Combo("Field", m_fieldExtentIdx, kFieldExtentLabels, 4);
        Combo("Balls", m_ballsIdx, kBallLabels, 4);
        Combo("Limelight", m_limelightIdx, kLimelightLabels, 4);
        if (m_limelightIdx == 2)
            HelpText("Hybrid uses Jolt raycast occlusion against field walls & robots + analytical pose.");
        else if (m_limelightIdx == 3)
            HelpText("Limelight full needs a GL renderer; headless workers will reject it.");
        Combo("Robots per worker", m_robotsPerWorkerIdx, kRobotsPerWorkerLabels, 2);
        {
            int idx = m_mechanisms ? 1 : 0;
            if (Combo("Mechanisms", idx, kOnOffLabels, 2)) m_mechanisms = (idx == 1);
        }
        Combo("Phase", m_phaseIdx, kPhaseLabels, 3);
        ImGui::InputFloat("Pose jitter pos (+/- m)", &m_poseJitterPosM, 0.01f, 0.1f, "%.3f");
        m_poseJitterPosM = std::max(0.0f, m_poseJitterPosM);
        ImGui::InputFloat("Pose jitter heading (+/- deg)", &m_poseJitterHeadingDeg, 0.5f, 5.0f, "%.1f");
        m_poseJitterHeadingDeg = std::max(0.0f, m_poseJitterHeadingDeg);
        ImGui::InputScalar("Seed (worker i = seed + i)", ImGuiDataType_U64, &m_seedBase);
        Combo("Battery", m_batteryIdx, kBatteryLabels, 2);
        {
            int idx = m_sensorNoise ? 1 : 0;
            if (Combo("Sensor noise", idx, kOnOffLabels, 2)) m_sensorNoise = (idx == 1);
        }
        ImGui::SliderFloat("Noise scale", &m_sensorNoiseScale, 0.0f, 2.0f, "%.2fx");

        ImGui::SeparatorText("Threading & CPU scheduling");
        Combo("Jolt threads", m_threadingStrategyIdx, kThreadingLabels, 4);
        Combo("CPU affinity", m_affinityModeIdx, kAffinityLabels, 4);
        ImGui::Checkbox("Below-normal worker priority", &m_belowNormalPriority);
        HelpText("Auto uses 1T Jolt for 1R lockstep or >hw/2 workers, scales hw/W for 6R matches, and pins physical cores first once workers >= hw.");

        ImGui::SeparatorText("Per-worker sweep (optional)");
        ImGui::InputText("Sweep env var", m_sweepEnvVarBuf, sizeof(m_sweepEnvVarBuf));
        ImGui::InputText("Sweep NT topic", m_sweepNtTopicBuf, sizeof(m_sweepNtTopicBuf));
        ImGui::InputText("Sweep values (comma list)", m_sweepValuesBuf, sizeof(m_sweepValuesBuf));
        HelpText("Worker i gets values[i % count] via env var and/or NT topic (e.g. /BananaSim/Fleet/SweepValue, published to each worker NT server before enable; numeric values also at <topic>Numeric). Both empty = sweep off.");

        ImGui::SeparatorText("Watched member");
        ImGui::Checkbox("Watch enabled", &m_watchEnabled);
        ImGui::InputInt("Watch index", &m_watchIndex);
        m_watchIndex = std::clamp(m_watchIndex, 0, kMaxWorkers - 1);
        ImGui::SliderFloat("Watch render FPS", &m_watchRenderFps, 1.0f, 120.0f, "%.0f");
        HelpText("2D watched view refreshes at this rate, independent of sim speed.");

        ImGui::EndDisabled();

        if (!m_lastRunStatusText.empty())
        {
            ImGui::Separator();
            HelpTextWrapped(m_lastRunStatusText.c_str());
        }
    }

    void FleetApp::RenderRunPanel()
    {
        const bool running = m_coordinator.IsRunning();
        const bool paused = m_coordinator.IsPaused();
        const bool bench = m_benchRunning.load();

        ImGui::BeginDisabled(running || bench);
        if (ImGui::Button("Start")) StartFleet();
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!running || paused);
        if (ImGui::Button("Pause"))
        {
            m_coordinator.Pause();
            m_statusText = "Paused (headless workers suspended; robot clocks held).";
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!running || !paused);
        if (ImGui::Button("Resume"))
        {
            m_coordinator.Resume();
            m_statusText = "Resumed.";
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!m_fleetStarted);
        if (ImGui::Button("Stop"))
        {
            m_coordinator.Stop();
            m_statusText = "Stopped.";
        }
        ImGui::EndDisabled();

        ImGui::SameLine();
        ImGui::TextUnformatted(m_statusText.c_str());
        if (!m_errorText.empty())
            ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "%s", m_errorText.c_str());
    }

    void FleetApp::RenderBenchmarkPanel()
    {
        ImGui::SeparatorText("Benchmark");
        const bool bench = m_benchRunning.load();
        const bool running = m_coordinator.IsRunning();

        ImGui::BeginDisabled(bench || running);
        ImGui::InputFloat("Min acceptable speed (x)", &m_benchMinAcceptableSpeedX, 0.5f, 1.0f, "%.1f");
        m_benchMinAcceptableSpeedX = std::clamp(m_benchMinAcceptableSpeedX, 0.1f, 20.0f);
        ImGui::InputInt("Max probe (workers)", &m_benchMaxProbe);
        m_benchMaxProbe = std::clamp(m_benchMaxProbe, 1, kMaxWorkers);
        ImGui::InputFloat("Trial duration (sim s)", &m_benchTrialDurationSimS, 1.0f, 5.0f, "%.1f");
        m_benchTrialDurationSimS = std::max(0.1f, m_benchTrialDurationSimS);
        if (ImGui::Button("Run benchmark")) StartBenchmark();
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!bench);
        if (ImGui::Button("Cancel benchmark")) m_benchCancel.store(true);
        ImGui::EndDisabled();
        if (bench) ImGui::SameLine(), ImGui::TextUnformatted("Benchmark running...");
        HelpText("Sweep runs the environment exactly as selected above and "
                 "labels the recommendation with that selection. Probes "
                 "always request 20x (your Speed slider is ignored while "
                 "benchmarking) so achieved speed measures this PC; the "
                 "recommended speed is what the slowest worker at the "
                 "recommended count actually sustained.");

        // Live/final trial table (snapshot under the mutex).
        std::vector<BenchmarkTrial> trials;
        {
            std::lock_guard<std::mutex> lock(m_benchMutex);
            trials = m_benchTrials;
        }
        if (trials.empty() && m_hasProfile) trials = m_profile.trials;
        if (!trials.empty() &&
            ImGui::BeginTable("BenchTrials", 6,
                              ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                              ImGuiTableFlags_SizingStretchProp))
        {
            ImGui::TableSetupColumn("Workers");
            ImGui::TableSetupColumn("Wall s");
            ImGui::TableSetupColumn("Sim s / worker");
            ImGui::TableSetupColumn("Aggregate sim s / wall s");
            ImGui::TableSetupColumn("Min achieved (x)");
            ImGui::TableSetupColumn("Status");
            ImGui::TableHeadersRow();
            for (const auto& t : trials)
            {
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::Text("%d", t.instances);
                ImGui::TableNextColumn(); ImGui::Text("%.2f", t.wallS);
                ImGui::TableNextColumn(); ImGui::Text("%.2f", t.simSPerInstance);
                ImGui::TableNextColumn(); ImGui::Text("%.2f", t.aggregateSimSPerWallS);
                ImGui::TableNextColumn(); ImGui::Text("%.2f", t.minAchievedSpeedX);
                ImGui::TableNextColumn();
                if (t.ok) ImGui::TextUnformatted("ok");
                else ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "%s", t.error.c_str());
            }
            ImGui::EndTable();
        }

        // Recommendation, labeled with the measured environment.
        if (!m_profileStatusText.empty()) HelpText(m_profileStatusText.c_str());
        if (m_hasProfile && m_profile.recommendedInstances > 0)
        {
            const FleetConfig config = BuildConfig();
            if (ProfileMatchesEnvironment(m_profile, config))
            {
                ImGui::Text("Recommended: %d worker(s) at %.1fx",
                            m_profile.recommendedInstances, m_profile.recommendedSpeedX);
                if (!m_profile.recommendationMeetsFloor)
                    ImGui::TextColored(
                        ImVec4(1.0f, 0.75f, 0.35f, 1.0f),
                        "Below your min acceptable speed (%.1fx): no probed "
                        "count sustained it; this is the best measured.",
                        m_profile.benchmarkMinAcceptableSpeedX);
                ImGui::TextWrapped("Measured under: %s", m_profile.environmentLabel.c_str());
                if (!m_profile.cpuBrand.empty())
                    HelpText((m_profile.cpuBrand + ", " +
                              std::to_string(m_profile.coreCount) + " cores, " +
                              std::to_string(m_profile.ramGB) + " GB RAM, " +
                              m_profile.timestampUtc).c_str());
                ImGui::BeginDisabled(running || bench);
                if (ImGui::Button("Apply recommendation"))
                {
                    m_workerCount = std::clamp(m_profile.recommendedInstances, 1, kMaxWorkers);
                    m_speedX = static_cast<float>(
                        std::clamp(m_profile.recommendedSpeedX, 1.0, 20.0));
                    m_statusText = "Applied benchmark recommendation (override any time).";
                }
                ImGui::EndDisabled();
            }
            else
            {
                ImGui::TextWrapped("not benchmarked for this environment "
                                   "(profile was measured under: %s)",
                                   m_profile.environmentLabel.c_str());
            }
        }
        else if (m_hasProfile)
        {
            HelpText("Profile has no recommendation yet; run the benchmark.");
        }

        ImGui::SameLine();
        if (ImGui::Button("Save overrides"))
        {
            std::string error;
            if (!SaveProfileToDisk(error))
                m_errorText = "Profile save failed: " + error;
            else
                m_statusText = "Saved worker/speed/watch overrides to profile.";
        }
        HelpText("Overrides always win over the recommendation; cap stays 50.");
    }

    void FleetApp::RenderWatchedView()
    {
        RefreshFieldDimsIfNeeded();
        ImGui::SeparatorText("Watched member (2D top-down)");
        ImGui::Text("Worker %d, refresh %.0f FPS (independent of sim speed)%s",
                    m_watchIndex, m_watchRenderFps,
                    m_fieldDimsFromPack ? "" : " - generic 2:1 field (pack field.json not found)");

        const float availW = ImGui::GetContentRegionAvail().x;
        const float aspect = static_cast<float>(m_fieldLengthM / m_fieldWidthM);
        const float canvasW = std::max(200.0f, availW);
        const float canvasH = std::clamp(canvasW / aspect, 120.0f, 420.0f);
        const ImVec2 origin = ImGui::GetCursorScreenPos();
        ImGui::InvisibleButton("WatchedCanvas", ImVec2(canvasW, canvasH));

        ImDrawList* draw = ImGui::GetWindowDrawList();
        const ImVec2 rectMin = origin;
        const ImVec2 rectMax(origin.x + canvasW, origin.y + canvasH);
        draw->AddRectFilled(rectMin, rectMax, IM_COL32(24, 42, 32, 255));
        draw->AddRect(rectMin, rectMax, IM_COL32(200, 210, 200, 255), 0.0f, 0, 2.0f);
        // Center line + quarter lines for orientation.
        for (int i = 1; i < 4; ++i)
        {
            const float x = origin.x + canvasW * (0.25f * static_cast<float>(i));
            draw->AddLine(ImVec2(x, origin.y), ImVec2(x, origin.y + canvasH),
                          IM_COL32(120, 140, 120, i == 2 ? 200 : 90), 1.0f);
        }
        draw->AddText(ImVec2(origin.x + 6.0f, origin.y + 4.0f),
                      IM_COL32(200, 210, 200, 255), "Blue");
        draw->AddText(ImVec2(rectMax.x - 34.0f, origin.y + 4.0f),
                      IM_COL32(200, 210, 200, 255), "Red");

        auto toCanvas = [&](double posXM, double posYM)
        {
            const double fx = std::clamp(posXM / m_fieldLengthM, 0.0, 1.0);
            const double fy = std::clamp(posYM / m_fieldWidthM, 0.0, 1.0);
            return ImVec2(origin.x + static_cast<float>(fx) * canvasW,
                          origin.y + (1.0f - static_cast<float>(fy)) * canvasH);
        };

        if (m_watchTrail.size() > 1)
        {
            for (size_t i = 1; i < m_watchTrail.size(); ++i)
            {
                draw->AddLine(toCanvas(m_watchTrail[i - 1].first, m_watchTrail[i - 1].second),
                              toCanvas(m_watchTrail[i].first, m_watchTrail[i].second),
                              IM_COL32(90, 180, 255, 160), 2.0f);
            }
        }

        if (m_watchHasPose)
        {
            const ImVec2 dot = toCanvas(m_watchPosXM, m_watchPosYM);
            const double headingRad = m_watchHeadingDeg * 3.141592653589793 / 180.0;
            const ImVec2 nose(dot.x + static_cast<float>(std::cos(headingRad)) * 16.0f,
                              dot.y - static_cast<float>(std::sin(headingRad)) * 16.0f);
            draw->AddLine(dot, nose, IM_COL32(255, 220, 90, 255), 3.0f);
            draw->AddCircleFilled(dot, 7.0f, IM_COL32(255, 220, 90, 255));
            draw->AddCircle(dot, 7.0f, IM_COL32(40, 40, 40, 255), 0, 2.0f);
            ImGui::Text("Pose: x %.2f m, y %.2f m, heading %.1f deg",
                        m_watchPosXM, m_watchPosYM, m_watchHeadingDeg);
        }
        else
        {
            if (m_fleetStarted)
            {
                const auto& statuses = m_coordinator.Statuses();
                if (m_watchIndex >= 0 &&
                    m_watchIndex < static_cast<int>(statuses.size()))
                    ImGui::TextWrapped(
                        "No pose telemetry yet - watched worker: %s "
                        "(see Worker log below)",
                        statuses[static_cast<size_t>(m_watchIndex)]
                            .detail.c_str());
                else
                    ImGui::TextUnformatted(
                        "No pose telemetry from the watched worker yet.");
            }
            else
                ImGui::TextUnformatted("Start the fleet to watch this worker.");
        }
    }

    void FleetApp::RenderStatusTables()
    {
        const auto& statuses = m_coordinator.Statuses();
        ImGui::SeparatorText("Workers");
        if (statuses.empty())
        {
            HelpText("No workers yet. Configure on the left, then Start.");
            return;
        }
        if (ImGui::BeginTable("WorkerStatus", 11,
                              ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                              ImGuiTableFlags_SizingStretchProp |
                              ImGuiTableFlags_ScrollY, ImVec2(0.0f, 200.0f)))
        {
            ImGui::TableSetupColumn("#");
            ImGui::TableSetupColumn("State");
            ImGui::TableSetupColumn("Detail", ImGuiTableColumnFlags_WidthStretch, 3.0f);
            ImGui::TableSetupColumn("Sim s");
            ImGui::TableSetupColumn("Achieved (x)");
            ImGui::TableSetupColumn("CPU ms/step");
            ImGui::TableSetupColumn("Ack ms/step");
            ImGui::TableSetupColumn("Pose (x, y, deg)");
            ImGui::TableSetupColumn("Score B-R");
            ImGui::TableSetupColumn("Seed");
            ImGui::TableSetupColumn("Sweep");
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            for (const auto& s : statuses)
            {
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::Text("%d", s.alloc.index);
                ImGui::TableNextColumn(); ImGui::TextUnformatted(ToString(s.state));
                ImGui::TableNextColumn();
                if (s.state == WorkerState::Failed)
                    ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                                       "%s", s.detail.c_str());
                else
                    ImGui::TextWrapped("%s", s.detail.c_str());
                ImGui::TableNextColumn(); ImGui::Text("%.2f", s.simTimeS);
                ImGui::TableNextColumn(); ImGui::Text("%.2f", s.achievedSpeedX);
                ImGui::TableNextColumn(); ImGui::Text("%.2f", s.cpuMsPerStep);
                ImGui::TableNextColumn(); ImGui::Text("%.2f", s.ackWaitMsPerStep);
                ImGui::TableNextColumn();
                if (s.hasPose) ImGui::Text("%.2f, %.2f, %.0f", s.posXM, s.posYM, s.headingDeg);
                else ImGui::TextUnformatted("-");
                ImGui::TableNextColumn(); ImGui::Text("%d-%d", s.blueScore, s.redScore);
                ImGui::TableNextColumn(); ImGui::Text("%llu",
                    static_cast<unsigned long long>(s.alloc.seed));
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(s.alloc.sweepValue.empty() ? "-" : s.alloc.sweepValue.c_str());
            }
            ImGui::EndTable();
        }

        // Per-worker log tail: both processes' output, prefixed
        // [fleet] spawn config / [sim] headless / [robot] robot
        // code. This is where a worker stuck at sim 0 explains
        // itself (waiting for lockstep client, robot code exit,
        // missing DLL, connect timeout).
        ImGui::SeparatorText("Worker log");
        m_logWorkerIndex = std::clamp(
            m_logWorkerIndex, 0,
            static_cast<int>(statuses.size()) - 1);
        {
            const auto& sel =
                statuses[static_cast<size_t>(m_logWorkerIndex)];
            const std::string preview =
                "Worker " + std::to_string(sel.alloc.index) + " - " +
                ToString(sel.state) + " - " + sel.detail;
            if (ImGui::BeginCombo("Log worker", preview.c_str()))
            {
                for (const auto& s : statuses)
                {
                    const std::string label =
                        "Worker " + std::to_string(s.alloc.index) +
                        " - " + ToString(s.state) + " - " + s.detail;
                    const bool isSelected =
                        s.alloc.index == m_logWorkerIndex;
                    if (ImGui::Selectable(label.c_str(), isSelected))
                        m_logWorkerIndex = s.alloc.index;
                    if (isSelected) ImGui::SetItemDefaultFocus();
                }
                ImGui::EndCombo();
            }
            if (ImGui::BeginChild("WorkerLogTail", ImVec2(0.0f, 170.0f),
                                  true,
                                  ImGuiWindowFlags_HorizontalScrollbar))
            {
                if (sel.logTail.empty())
                    HelpText("No output from this worker yet.");
                for (const auto& line : sel.logTail)
                    ImGui::TextUnformatted(line.c_str());
                // Follow new output while already at the bottom.
                if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 4.0f)
                    ImGui::SetScrollHereY(1.0f);
            }
            ImGui::EndChild();
        }

        ImGui::SeparatorText("Results");
        bool anyResult = false;
        for (const auto& s : statuses)
            anyResult = anyResult || s.hasResult || s.headlessExited;
        if (!anyResult)
        {
            HelpText("No finished workers yet.");
            return;
        }
        if (ImGui::BeginTable("WorkerResults", 7,
                              ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                              ImGuiTableFlags_SizingStretchProp))
        {
            ImGui::TableSetupColumn("#");
            ImGui::TableSetupColumn("State");
            ImGui::TableSetupColumn("Exit code");
            ImGui::TableSetupColumn("Sim s");
            ImGui::TableSetupColumn("Achieved (x)");
            ImGui::TableSetupColumn("Score B-R");
            ImGui::TableSetupColumn("Last line");
            ImGui::TableHeadersRow();
            for (const auto& s : statuses)
            {
                if (!s.hasResult && !s.headlessExited) continue;
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::Text("%d", s.alloc.index);
                ImGui::TableNextColumn(); ImGui::TextUnformatted(ToString(s.state));
                ImGui::TableNextColumn(); ImGui::Text("%d", s.exitCode);
                ImGui::TableNextColumn(); ImGui::Text("%.2f", s.simTimeS);
                ImGui::TableNextColumn(); ImGui::Text("%.2f", s.achievedSpeedX);
                ImGui::TableNextColumn(); ImGui::Text("%d-%d", s.blueScore, s.redScore);
                ImGui::TableNextColumn(); ImGui::TextUnformatted(s.lastLine.c_str());
            }
            ImGui::EndTable();
        }
    }
}
