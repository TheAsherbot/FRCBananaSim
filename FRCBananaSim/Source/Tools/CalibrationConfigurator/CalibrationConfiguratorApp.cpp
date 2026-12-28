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

#include "Core/ECS/Components/TransformComponent.h"
#include "Recording/UnitConversion.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#include <GLFW/glfw3.h>
#include <imgui/imgui.h>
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

        double WrapAngleRad(double a)
        {
            constexpr double kPi = 3.14159265358979323846;
            constexpr double kTwoPi = 2.0 * kPi;
            double v = std::fmod(a + kPi, kTwoPi);
            if (v < 0.0) v += kTwoPi;
            return v - kPi;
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
            const double t0 = rec.frames.front().fpgaTimeS;
            const double targetAbs = t0 + relTimeS;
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

        void BundleSampleToFrame(
            const Calibration::CalibrationLogBundle& bundle,
            const Calibration::CalibrationLogSample& sample,
            const std::string& preferredMechName,
            Recording::RecordingSchema& outSchema,
            Recording::Frame& outFrame)
        {
            outSchema = Recording::RecordingSchema{};
            outSchema.hasPose = true;

            Recording::MechanismChannels sw;
            sw.name = "Swerve";
            sw.kind = "swerve";
            static constexpr const char* kMods[4] = { "FL", "FR", "BL", "BR" };
            for (int m = 0; m < 4; ++m)
            {
                sw.channels.push_back({ std::string(kMods[m]) + ".steer.pos", "rad", Recording::kUnitKindMechanismSI });
                sw.channels.push_back({ std::string(kMods[m]) + ".drive.pos", "rad", Recording::kUnitKindMechanismSI });
                sw.channels.push_back({ std::string(kMods[m]) + ".steer.appliedV", "V", Recording::kUnitKindMechanismSI });
                sw.channels.push_back({ std::string(kMods[m]) + ".drive.appliedV", "V", Recording::kUnitKindMechanismSI });
            }
            outSchema.mechanisms.push_back(sw);

            std::string mechName = preferredMechName;
            if (mechName.empty())
            {
                if (bundle.subsystem.rfind("mechanisms.", 0) == 0) mechName = bundle.subsystem.substr(11);
                else if (bundle.subsystem.rfind("couplings.", 0) == 0) mechName = bundle.subsystem.substr(10);
                else mechName = "Mechanism";
            }
            const bool twoAxis = (bundle.testType == Calibration::LogTestType::Differential ||
                                  bundle.testType == Calibration::LogTestType::Coupled);
            Recording::MechanismChannels mc;
            mc.name = mechName;
            if (bundle.testType == Calibration::LogTestType::Elevator) mc.kind = "elevator";
            else if (bundle.testType == Calibration::LogTestType::Flywheel) mc.kind = "flywheel";
            else if (bundle.testType == Calibration::LogTestType::Differential) mc.kind = "differential";
            else if (bundle.testType == Calibration::LogTestType::Coupled) mc.kind = "coupling";
            else mc.kind = "arm";

            if (twoAxis)
            {
                mc.channels.push_back({ "A.pos", "rad", Recording::kUnitKindMechanismSI });
                mc.channels.push_back({ "A.vel", "rad/s", Recording::kUnitKindMechanismSI });
                mc.channels.push_back({ "B.pos", "rad", Recording::kUnitKindMechanismSI });
                mc.channels.push_back({ "B.vel", "rad/s", Recording::kUnitKindMechanismSI });
            }
            else
            {
                mc.channels.push_back({ "pos", "SI", Recording::kUnitKindMechanismSI });
                mc.channels.push_back({ "vel", "SI/s", Recording::kUnitKindMechanismSI });
                mc.channels.push_back({ "appliedV", "V", Recording::kUnitKindMechanismSI });
            }
            outSchema.mechanisms.push_back(mc);

            outFrame = Recording::Frame{};
            outFrame.fpgaTimeS = sample.timestampS;
            outFrame.flags = Recording::kFrameEnabled;
            outFrame.values.assign(outSchema.ChannelCount(), std::numeric_limits<float>::quiet_NaN());

            auto setVal = [&](const std::string& m, const std::string& k, double v)
            {
                const int idx = outSchema.ChannelIndex(m, k);
                if (idx >= 0) outFrame.values[static_cast<size_t>(idx)] = static_cast<float>(v);
            };
            setVal("Pose", "x", sample.chassisX_m);
            setVal("Pose", "y", sample.chassisY_m);
            setVal("Pose", "z", 0.0);
            setVal("Pose", "roll", 0.0);
            setVal("Pose", "pitch", 0.0);
            setVal("Pose", "yaw", sample.chassisYawRad);

            for (int m = 0; m < 4; ++m)
            {
                setVal("Swerve", std::string(kMods[m]) + ".steer.pos", sample.steerPosRad[m]);
                setVal("Swerve", std::string(kMods[m]) + ".drive.pos", sample.drivePosRad[m]);
                setVal("Swerve", std::string(kMods[m]) + ".steer.appliedV", sample.steerCmds[m].demand);
                setVal("Swerve", std::string(kMods[m]) + ".drive.appliedV", sample.driveCmds[m].demand);
            }
            if (twoAxis)
            {
                setVal(mechName, "A.pos", sample.mechPosSI);
                setVal(mechName, "A.vel", sample.mechVelSI);
                setVal(mechName, "B.pos", sample.mechPosBSI);
                setVal(mechName, "B.vel", sample.mechVelBSI);
            }
            else
            {
                setVal(mechName, "pos", sample.mechPosSI);
                setVal(mechName, "vel", sample.mechVelSI);
                setVal(mechName, "appliedV", sample.mechCmd.demand);
            }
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
        RefreshAvailableFieldPacks();
        LoadSettingsMRU();
    }

    void CalibrationConfiguratorApp::EnsureRenderer()
    {
        if (m_renderer) return;
        if (!glfwGetCurrentContext()) return;
        Renderer::ExternalContext ext;
        ext.window = glfwGetCurrentContext();
        auto r = std::make_unique<Renderer::Renderer>(ext);
        if (r->IsValid())
        {
            m_renderer = std::move(r);
            RebuildViewScenes();
        }
    }

    void CalibrationConfiguratorApp::RefreshAvailableFieldPacks()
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
            const auto packs = Field::ListFieldPacks(root);
            for (const auto& name : packs)
            {
                if (seen.insert(name).second)
                {
                    m_availableFieldPacks.push_back(name);
                    m_fieldPackDirs.push_back(std::filesystem::path(root) / "Fields" / name);
                }
            }
        }
    }

    bool CalibrationConfiguratorApp::SelectFieldPack(const std::string& packName, bool persistForRobot)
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
            SaveSettingsMRU();
        }

        m_realPuppet.SetFieldDimensions(m_hasFieldManifest, m_fieldManifest.fieldLengthM, m_fieldManifest.fieldWidthM);
        m_simModelPuppet.SetFieldDimensions(m_hasFieldManifest, m_fieldManifest.fieldLengthM, m_fieldManifest.fieldWidthM);

        if (m_renderer)
        {
            if (m_realScene)
            {
                if (m_hasFieldManifest)
                {
                    Renderer::BuildFieldVisuals(
                        *m_realScene, *m_renderer, m_fieldManifest, m_fieldPackDir,
                        false, m_realFieldEntities, m_realFieldHasGlb, m_realFieldIndicators);
                }
                else
                {
                    for (auto e : m_realFieldEntities)
                        if (e != Core::ECS::Core::invalidEntity && m_realScene->IsEntityValid(e))
                            m_realScene->DestroyEntity(e);
                    m_realFieldEntities.clear();
                    m_realFieldIndicators.clear();
                    m_realFieldHasGlb = false;
                }
            }
            if (m_simModelScene)
            {
                if (m_hasFieldManifest)
                {
                    Renderer::BuildFieldVisuals(
                        *m_simModelScene, *m_renderer, m_fieldManifest, m_fieldPackDir,
                        false, m_simModelFieldEntities, m_simModelFieldHasGlb, m_simModelFieldIndicators);
                }
                else
                {
                    for (auto e : m_simModelFieldEntities)
                        if (e != Core::ECS::Core::invalidEntity && m_simModelScene->IsEntityValid(e))
                            m_simModelScene->DestroyEntity(e);
                    m_simModelFieldEntities.clear();
                    m_simModelFieldIndicators.clear();
                    m_simModelFieldHasGlb = false;
                }
            }
            if (m_simSession.IsRunning())
            {
                if (m_hasFieldManifest)
                    m_simSession.LoadField(m_fieldManifest, m_fieldPackDir, m_renderer.get(), false);
                else
                    m_simSession.ClearField();
            }
            m_renderer->SetActiveAssetKeys(m_selectedFieldPack, m_manifest.robotName);
        }
        return true;
    }

    void CalibrationConfiguratorApp::RebuildViewScenes()
    {
        m_realPuppet.Teardown();
        m_simModelPuppet.Teardown();
        m_realRenderSystem.reset();
        m_simModelRenderSystem.reset();
        m_realFieldEntities.clear();
        m_realFieldIndicators.clear();
        m_realFieldHasGlb = false;
        m_simModelFieldEntities.clear();
        m_simModelFieldIndicators.clear();
        m_simModelFieldHasGlb = false;

        m_realScene = std::make_unique<Core::ECS::Core::Scene>();
        m_simModelScene = std::make_unique<Core::ECS::Core::Scene>();

        if (m_renderer)
        {
            m_realRenderSystem = std::make_unique<Renderer::Systems::RenderSystem>(*m_realScene, *m_renderer);
            m_realRenderSystem->SetExtraTriangles(&m_realExtraTriangles);
            m_simModelRenderSystem = std::make_unique<Renderer::Systems::RenderSystem>(*m_simModelScene, *m_renderer);
        }

        if (m_hasRobot)
        {
            Robot::Schema::MaterialLibrary effMats = m_baseMaterials;
            m_draftOverlay.ApplyToMaterialLibrary(effMats, m_sourceHashes, true);
            const std::filesystem::path robDir(m_robotDirBuf);
            std::string err;
            m_realPuppet.Build(*m_realScene, m_manifest, m_sidecar, effMats, robDir, m_showCadMeshes, m_showBumpers, &err);
            m_simModelPuppet.Build(*m_simModelScene, m_manifest, m_sidecar, effMats, robDir, m_showCadMeshes, m_showBumpers, &err);
            m_realPuppet.SetFieldDimensions(m_hasFieldManifest, m_fieldManifest.fieldLengthM, m_fieldManifest.fieldWidthM);
            m_simModelPuppet.SetFieldDimensions(m_hasFieldManifest, m_fieldManifest.fieldLengthM, m_fieldManifest.fieldWidthM);
        }

        if (m_renderer && m_hasFieldManifest)
        {
            Renderer::BuildFieldVisuals(
                *m_realScene, *m_renderer, m_fieldManifest, m_fieldPackDir,
                false, m_realFieldEntities, m_realFieldHasGlb, m_realFieldIndicators);
            Renderer::BuildFieldVisuals(
                *m_simModelScene, *m_renderer, m_fieldManifest, m_fieldPackDir,
                false, m_simModelFieldEntities, m_simModelFieldHasGlb, m_simModelFieldIndicators);
            m_renderer->SetActiveAssetKeys(m_selectedFieldPack, m_manifest.robotName);
        }
    }

    bool CalibrationConfiguratorApp::Initialize()
    {
        EnsureRenderer();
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
        return !glfwGetCurrentContext() || (m_renderer && m_renderer->IsValid());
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
        m_simPhysicsRenderSystem.reset();
        m_lastSimPhysicsScenePtr = nullptr;
        m_simSession.Stop();
        m_streamClient.Disconnect();
        m_realPuppet.Teardown();
        m_simModelPuppet.Teardown();
        m_realRenderSystem.reset();
        m_simModelRenderSystem.reset();
        m_realScene.reset();
        m_simModelScene.reset();
        m_renderer.reset();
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
            m_robotFieldPacks.clear();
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
        nlohmann::json fpObj = nlohmann::json::object();
        for (const auto& [robKey, pack] : m_robotFieldPacks)
        {
            fpObj[robKey] = pack;
        }
        j["robotFieldPacks"] = fpObj;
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
            m_manifest, m_sidecar, m_baseMaterials, SchemaListsLimelight(),
            RegisteredImuNames());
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



    std::vector<std::string> CalibrationConfiguratorApp::RegisteredImuNames() const
    {
        std::vector<std::string> names;
        auto addFrom = [&](const Recording::RecordingSchema& schema) {
            for (const auto& mech : schema.mechanisms)
            {
                if (mech.kind == "imu" && !mech.name.empty() &&
                    std::find(names.begin(), names.end(), mech.name) == names.end())
                    names.push_back(mech.name);
            }
        };
        if (m_streamClient.HasSchema()) addFrom(m_streamClient.GetSchema());
        for (const auto& entry : m_recordings) addFrom(entry.recording.schema);
        return names;
    }

    void CalibrationConfiguratorApp::RenderSensorNoisePage(const std::string& imuName)
    {
        ImGui::TextWrapped(
            "Stationary Allan fit for '%s'. Record 60-120 s with the robot "
            "still and disabled (AddIMU registered in season code), then fit. "
            "Allan deviation separates white noise (density, -1/2 slope) from "
            "bias instability (floor). Match/teleop recordings are never fit.",
            imuName.c_str());

        // Eligible recordings: carry this IMU's gyro channels.
        std::vector<int> eligible;
        for (int i = 0; i < static_cast<int>(m_recordings.size()); ++i)
        {
            const auto& rec = m_recordings[i].recording;
            if (rec.schema.ChannelIndex(imuName, "gyroRateZ") >= 0)
                eligible.push_back(i);
        }
        if (eligible.empty())
        {
            ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f),
                "No recording with %s gyro channels yet. Connect and record a stationary test.", imuName.c_str());
            return;
        }
        if (std::find(eligible.begin(), eligible.end(), m_sensorNoiseRecIdx) == eligible.end())
            m_sensorNoiseRecIdx = eligible.back();

        const auto& selRec = m_recordings[m_sensorNoiseRecIdx].recording;
        std::string selLabel = selRec.label.empty() ? "(unlabeled)" : selRec.label;
        selLabel += " (" + std::to_string(selRec.frames.size()) + " frames, " + selRec.source + ")";
        if (ImGui::BeginCombo("Stationary recording", selLabel.c_str()))
        {
            for (int idx : eligible)
            {
                const auto& rec = m_recordings[idx].recording;
                std::string label = rec.label.empty() ? "(unlabeled)" : rec.label;
                label += " (" + std::to_string(rec.frames.size()) + " frames, " + rec.source + ")";
                if (ImGui::Selectable(label.c_str(), idx == m_sensorNoiseRecIdx))
                    m_sensorNoiseRecIdx = idx;
            }
            ImGui::EndCombo();
        }
        const char* axes[3] = { "gyroRateX", "gyroRateY", "gyroRateZ (yaw)" };
        ImGui::Combo("Gyro axis", &m_sensorNoiseAxis, axes, 3);

        if (ImGui::Button("Fit stationary Allan", ImVec2(-1.0f, 0.0f)))
        {
            const auto& rec = m_recordings[m_sensorNoiseRecIdx].recording;
            const char* chan[3] = { "gyroRateX", "gyroRateY", "gyroRateZ" };
            const int ci = rec.schema.ChannelIndex(imuName, chan[m_sensorNoiseAxis]);
            m_sensorNoiseFit = Calibration::StationaryGyroFit{};
            m_sensorNoiseFitImu = imuName;
            m_sensorNoiseFitLabel = rec.label;
            m_hasSensorNoiseFit = true;
            if (rec.source == "match")
            {
                m_sensorNoiseFit.gateFailure = "match/teleop recording: never fit from these";
            }
            else if (!rec.gaps.empty())
            {
                m_sensorNoiseFit.gateFailure = "recording has frame gaps; re-record stationary test";
            }
            else if (ci < 0)
            {
                m_sensorNoiseFit.gateFailure = "gyro channel missing in recording schema";
            }
            else
            {
                std::vector<double> rate;
                std::vector<double> dts;
                rate.reserve(rec.frames.size());
                size_t nanCount = 0;
                double prevT = 0.0; bool havePrev = false;
                for (const auto& frame : rec.frames)
                {
                    if (ci >= static_cast<int>(frame.values.size())) continue;
                    const double v = frame.values[ci];
                    if (!std::isfinite(v)) { ++nanCount; continue; }
                    rate.push_back(v);
                    if (havePrev && frame.fpgaTimeS > prevT)
                        dts.push_back(frame.fpgaTimeS - prevT);
                    prevT = frame.fpgaTimeS; havePrev = true;
                }
                double dt = 0.0;
                if (!dts.empty())
                {
                    std::sort(dts.begin(), dts.end());
                    dt = dts[dts.size() / 2];
                }
                m_sensorNoiseFitRateHz = dt > 0.0 ? 1.0 / dt : 0.0;
                if (!rec.frames.empty() && nanCount > rec.frames.size() / 100)
                    m_sensorNoiseFit.gateFailure = "too many missing (NaN) gyro samples";
                else
                    m_sensorNoiseFit = Calibration::FitStationaryGyro(rate, dt);
            }
        }

        if (!m_hasSensorNoiseFit || m_sensorNoiseFitImu != imuName) return;
        const auto& fit = m_sensorNoiseFit;
        if (!fit.ok)
        {
            ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                "Gate refused fit: %s", fit.gateFailure.c_str());
            return;
        }
        ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.55f, 1.0f),
            "Measured (%.4g Hz samples): density %.4g rad/s/sqrt(Hz), bias instability %.4g rad/s, "
            "correlation %.4g s, drift %.3f deg/min, holdout Allan error %.1f%%",
            m_sensorNoiseFitRateHz, fit.whiteNoiseDensity, fit.biasInstability,
            fit.biasCorrelationTimeS, fit.driftSlopeRadS * 57.2957795 * 60.0,
            fit.holdoutAdevError * 100.0);

        // Allan deviation log-log plot (tau vs adev), fitted floor marked.
        if (fit.allan.size() >= 2)
        {
            const ImVec2 origin = ImGui::GetCursorScreenPos();
            const float w = std::max(220.0f, ImGui::GetContentRegionAvail().x);
            const float h = 160.0f;
            ImDrawList* dl = ImGui::GetWindowDrawList();
            dl->AddRect(origin, ImVec2(origin.x + w, origin.y + h),
                        ImGui::GetColorU32(ImGuiCol_Border));
            double ltMin = 1e30, ltMax = -1e30, laMin = 1e30, laMax = -1e30;
            for (const auto& pt : fit.allan)
            {
                if (pt.tauS <= 0 || pt.adev <= 0) continue;
                ltMin = std::min(ltMin, std::log10(pt.tauS));
                ltMax = std::max(ltMax, std::log10(pt.tauS));
                laMin = std::min(laMin, std::log10(pt.adev));
                laMax = std::max(laMax, std::log10(pt.adev));
            }
            if (ltMax > ltMin && laMax > laMin)
            {
                ImVec2 prev{}; bool havePrev = false;
                for (const auto& pt : fit.allan)
                {
                    if (pt.tauS <= 0 || pt.adev <= 0) continue;
                    const float x = origin.x + 6.0f + (w - 12.0f) *
                        static_cast<float>((std::log10(pt.tauS) - ltMin) / (ltMax - ltMin));
                    const float y = origin.y + h - 6.0f - (h - 12.0f) *
                        static_cast<float>((std::log10(pt.adev) - laMin) / (laMax - laMin));
                    dl->AddCircleFilled(ImVec2(x, y), 2.5f,
                        ImGui::GetColorU32(ImVec4(0.45f, 0.90f, 1.0f, 1.0f)));
                    if (havePrev)
                        dl->AddLine(prev, ImVec2(x, y),
                            ImGui::GetColorU32(ImVec4(0.45f, 0.90f, 1.0f, 0.7f)));
                    prev = ImVec2(x, y); havePrev = true;
                }
            }
            ImGui::Dummy(ImVec2(w, h));
            ImGui::TextDisabled("Allan deviation vs tau (log-log): %.3g s .. %.3g s",
                fit.allan.front().tauS, fit.allan.back().tauS);
        }

        const std::string sub = "sensors." + imuName;
        if (ImGui::Button("Apply fit to draft (measured)", ImVec2(-1.0f, 0.0f)))
        {
            const std::pair<const char*, double> vals[3] = {
                { "gyroWhiteNoiseDensity", fit.whiteNoiseDensity },
                { "gyroBiasInstability", fit.biasInstability },
                { "gyroBiasCorrelationTimeS", fit.biasCorrelationTimeS },
            };
            for (const auto& [field, value] : vals)
            {
                const std::string key = sub + "." + field;
                m_autoFitValuesSI[key] = value;
                SetDraftParamSI(sub, key, value);
            }
            m_statusBanner = "Sensor noise fit applied to draft for " + imuName +
                " (measured). Review below, then Accept & Save.";
        }
        if (ImGui::Button("Accept & Save calibrated.json", ImVec2(-1.0f, 0.0f)))
            SaveDraftCalibratedOverlay();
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
        AutoLoadRecordings(dir);

        m_simSession.SetRobotDirectory(dir);
        m_simSession.SetVisualVisibility(false, m_showCadMeshes, m_showBumpers);

        // Restore remembered field pack for this robot folder (never stored in sidecar.json)
        {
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
        }
        RebuildViewScenes();

        if (m_simSession.IsRunning())
        {
            std::string simErr;
            Robot::Schema::MaterialLibrary effMats = m_baseMaterials;
            m_draftOverlay.ApplyToMaterialLibrary(effMats, m_sourceHashes, true);
            m_simSession.Rebuild(m_manifest, m_sidecar, effMats, m_draftOverlay, m_sourceHashes, simErr);
            if (m_hasFieldManifest && m_renderer)
            {
                m_simSession.LoadField(m_fieldManifest, m_fieldPackDir, m_renderer.get(), false);
            }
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
        // v3 recording folder (recording.json + frames.csv), a direct
        // recording.json path, or an archived run saved from a v3 recording
        // (schemaVersion 3.0.0). Old v2 bundles are not loaded.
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
        if (!Calibration::LogBundleImporter::LoadFromPath(bundlePath, bundle, &err) ||
            bundle.schemaVersion != "3.0.0")
        {
            if (err.empty()) err = "not a v3 recording (old v2 bundles are no longer supported)";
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
        RefreshDynamicPages(); // recording schema may register an IMU
        RefreshFitGateNotes();

        // Project the first active mechanism onto a fit bundle so the
        // existing replay/plots show this recording immediately.
        std::string mechName;
        if (!rec.active.empty()) mechName = rec.active.front();
        else if (!rec.schema.mechanisms.empty()) mechName = rec.schema.mechanisms.front().name;
        if (!mechName.empty())
        {
            std::string warn;
            auto bundle = Recording::ToFitBundle(
                rec, mechName, m_sidecar, Recording::ReplayInputPolicy::Auto, &warn);
            if (!bundle.samples.empty())
            {
                LoadBundle(std::move(bundle));
            }
            m_hasActiveRecording = true;
            m_activeRecording = rec;
            m_activeRecordingMechName = mechName;
            m_physicsPlaybackTimeS = -1.0;
            m_physicsPlaybackIdx = 0;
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

    void CalibrationConfiguratorApp::AutoLoadRecordings(const std::filesystem::path& robotDir)
    {
        const std::filesystem::path base = robotDir / "calibration_runs";
        std::error_code ec;
        if (!std::filesystem::is_directory(base, ec)) return;
        std::vector<std::filesystem::path> dirs;
        for (const auto& entry : std::filesystem::directory_iterator(base, ec))
        {
            if (!entry.is_directory(ec)) continue;
            if (entry.path().filename() == "backups") continue;
            if (!std::filesystem::exists(entry.path() / "recording.json", ec)) continue;
            dirs.push_back(entry.path());
        }
        std::sort(dirs.begin(), dirs.end());
        int loaded = 0;
        for (const auto& dir : dirs)
        {
            const std::string dirStr = dir.string();
            bool already = false;
            for (const auto& existing : m_recordings)
            {
                if (existing.savedDir == dirStr) { already = true; break; }
            }
            if (already) continue;
            Recording::Recording rec;
            std::string err;
            if (!Recording::LoadRecording(dirStr, rec, &err)) continue;
            RecordingEntry entry;
            entry.recording = rec;
            entry.savedDir = dirStr;
            entry.includeInFit = true;
            std::snprintf(entry.labelBuf, sizeof(entry.labelBuf), "%s", rec.label.c_str());
            m_recordings.push_back(std::move(entry));
            ++loaded;
        }
        if (loaded > 0)
        {
            RefreshDynamicPages();
            RefreshFitGateNotes();
        }
    }

    void CalibrationConfiguratorApp::LoadBundle(Calibration::CalibrationLogBundle bundle)
    {
        m_hasActiveRecording = false;
        m_activeRecording = Recording::Recording{};
        m_activeRecordingMechName.clear();
        m_physicsPlaybackTimeS = -1.0;
        m_physicsPlaybackIdx = 0;
        ResetOdometry();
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
        // actual sidecar entry.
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
        m_liveModelDirty = true;
        m_simNeedsRebuild = true;
        m_physicsPlaybackTimeS = -1.0;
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
        // to the existing Fit* for its sidecar role (via the fit-bundle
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
                auto bundle = Recording::ToFitBundle(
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
                std::string msg = "No recording passed the fit gates (" +
                                  std::to_string(exclusions.size()) +
                                  " exclusion(s); expand Details or a recording for reasons).";
                for (const auto& e : exclusions) msg += "\n" + e;
                m_statusBanner = msg;
                if (outError) *outError = msg;
                return;
            }
            // Archived v3 runs / loaded bundle.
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
            jobs["__archive__"] = std::move(fitBundles);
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
        // v3 recordings (incl. --fit-headless folders) and archived v3 runs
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
            if (subsystem.rfind("rollers.", 0) == 0 && m_hasRobot)
            {
                const std::string rollerName = subsystem.substr(8);
                const auto resolvedRollers = Robot::Schema::ResolveDeclaredRollers(m_sidecar);
                for (const auto& r : resolvedRollers.rollers)
                {
                    if (r.name != rollerName) continue;
                    if (key.find(".complianceK") != std::string::npos && r.complianceK > 0.0) return r.complianceK;
                    if (key.find(".speedRatio") != std::string::npos && r.speedRatio > 0.0) return r.speedRatio;
                    if (key.find(".maxDiameterExpansionM") != std::string::npos) return r.maxDiameterExpansionM;
                    if (key.find(".expansionRefRadPerSec") != std::string::npos)
                    {
                        const double rpm = (r.expansionRefRpm > 1.0) ? r.expansionRefRpm : 1500.0;
                        return rpm * (2.0 * 3.14159265358979323846 / 60.0);
                    }
                    if (key.find(".coreRadiusM") != std::string::npos) return r.coreRadiusM;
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
        m_liveModelDirty = true;
        m_simNeedsRebuild = true;
        m_physicsPlaybackTimeS = -1.0;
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
        m_liveModelDirty = true;
        m_simNeedsRebuild = true;
        m_physicsPlaybackTimeS = -1.0;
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
        m_liveModelDirty = true;
        m_simNeedsRebuild = true;
        m_physicsPlaybackTimeS = -1.0;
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
        m_liveModelDirty = true;
        m_simNeedsRebuild = true;
        m_physicsPlaybackTimeS = -1.0;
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
            m_liveModelDirty = true;
            m_simNeedsRebuild = true;
            m_physicsPlaybackTimeS = -1.0;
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
        m_liveModelDirty = true;
        m_simNeedsRebuild = true;
        m_physicsPlaybackTimeS = -1.0;
        RunReplayNow();
        m_statusBanner = "Reverted draft parameters back to saved calibrated.json.";
    }

    void CalibrationConfiguratorApp::ResetOdometry()
    {
        m_odomInitialized = true;
        m_odomX = static_cast<double>(m_spawnPoseX);
        m_odomY = static_cast<double>(m_spawnPoseY);
        m_odomYaw = glm::radians(static_cast<double>(m_spawnPoseYawDeg));
        m_odomHasPrevDrive = false;
        m_odomPrevDriveRad.fill(0.0);
    }

    void CalibrationConfiguratorApp::UpdateOdometryFromFrame(
        const Recording::Frame& frame,
        const Recording::RecordingSchema& schema)
    {
        if (!m_odomInitialized) ResetOdometry();

        std::string swerveName;
        for (const auto& mech : schema.mechanisms)
        {
            if (mech.kind == "swerve") { swerveName = mech.name; break; }
        }
        if (swerveName.empty()) return;

        const double wheelR = (m_sidecar.swerve.wheelRadiusM > 0.005) ? m_sidecar.swerve.wheelRadiusM : 0.0508;
        const double gearR = (m_sidecar.swerve.driveGearRatio > 0.1) ? m_sidecar.swerve.driveGearRatio : 6.75;
        const double steerR = (m_sidecar.swerve.steerGearRatio > 0.1) ? m_sidecar.swerve.steerGearRatio : 12.8;
        constexpr double kTwoPi = 6.283185307179586;

        static constexpr const char* kModNames[4] = { "FL", "FR", "BL", "BR" };
        std::array<double, 4> steerPos{};
        std::array<double, 4> drivePos{};
        for (int m = 0; m < 4; ++m)
        {
            const std::string p(kModNames[m]);
            const int sIdx = schema.ChannelIndex(swerveName, p + ".steer.pos");
            const int dIdx = schema.ChannelIndex(swerveName, p + ".drive.pos");
            if (sIdx < 0 || dIdx < 0 ||
                static_cast<size_t>(sIdx) >= frame.values.size() ||
                static_cast<size_t>(dIdx) >= frame.values.size())
            {
                return;
            }
            float sv = frame.values[static_cast<size_t>(sIdx)];
            float dv = frame.values[static_cast<size_t>(dIdx)];
            if (!std::isfinite(sv) || !std::isfinite(dv)) return;
            if (schema.mechanisms[0].channels.size() > 0)
            {
                for (const auto& mech : schema.mechanisms)
                {
                    if (mech.name == swerveName)
                    {
                        for (const auto& ch : mech.channels)
                        {
                            if (ch.key == p + ".steer.pos" && ch.IsMotorRotations())
                                sv = static_cast<float>(sv * kTwoPi / steerR);
                            if (ch.key == p + ".drive.pos" && ch.IsMotorRotations())
                                dv = static_cast<float>(dv * kTwoPi / gearR);
                        }
                        break;
                    }
                }
            }
            steerPos[m] = static_cast<double>(sv);
            drivePos[m] = static_cast<double>(dv);
        }

        if (!m_odomHasPrevDrive)
        {
            m_odomPrevDriveRad = drivePos;
            m_odomHasPrevDrive = true;
            return;
        }

        double vxRobot = 0.0;
        double vyRobot = 0.0;
        double dYawSum = 0.0;
        int validMods = 0;
        for (int m = 0; m < 4; ++m)
        {
            const double dWheel = drivePos[m] - m_odomPrevDriveRad[m];
            const double dist = dWheel * wheelR;
            const double dx = dist * std::cos(steerPos[m]);
            const double dy = dist * std::sin(steerPos[m]);
            vxRobot += dx;
            vyRobot += dy;
            if (m < static_cast<int>(m_sidecar.swerve.modules.size()))
            {
                const glm::dvec2 loc = Robot::Schema::ModuleLocationNWU(m_sidecar.swerve.modules[m].posM);
                const double r2 = loc.x * loc.x + loc.y * loc.y;
                if (r2 > 1e-4)
                {
                    dYawSum += (loc.x * dy - loc.y * dx) / r2;
                    ++validMods;
                }
            }
        }
        vxRobot *= 0.25;
        vyRobot *= 0.25;
        const double dYaw = (validMods > 0) ? (dYawSum / static_cast<double>(validMods)) : 0.0;

        const double cy = std::cos(m_odomYaw + 0.5 * dYaw);
        const double sy = std::sin(m_odomYaw + 0.5 * dYaw);
        m_odomX += cy * vxRobot - sy * vyRobot;
        m_odomY += sy * vxRobot + cy * vyRobot;
        m_odomYaw = WrapAngleRad(m_odomYaw + dYaw);
        m_odomPrevDriveRad = drivePos;
    }

    CalibrationConfiguratorApp::ResolvedPoseSources CalibrationConfiguratorApp::ResolvePoseForFrame(
        const Recording::Frame& frame,
        const Recording::RecordingSchema& schema,
        bool updateOdometry)
    {
        if (updateOdometry)
        {
            UpdateOdometryFromFrame(frame, schema);
        }

        ResolvedPoseSources out;
        out.spawnPose = glm::dvec3(static_cast<double>(m_spawnPoseX), static_cast<double>(m_spawnPoseY), 0.0);
        out.spawnYaw = glm::radians(static_cast<double>(m_spawnPoseYawDeg));

        const double px = ReadFrameChannel(frame, schema, "Pose", "x");
        const double py = ReadFrameChannel(frame, schema, "Pose", "y");
        const double pz = ReadFrameChannel(frame, schema, "Pose", "z", 0.0);
        const double pyaw = ReadFrameChannel(frame, schema, "Pose", "yaw", 0.0);
        if (std::isfinite(px) && std::isfinite(py))
        {
            out.hasPoseChannel = true;
            out.poseChannel = glm::dvec3(px, py, std::isfinite(pz) ? pz : 0.0);
            out.poseYaw = std::isfinite(pyaw) ? pyaw : 0.0;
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
                out.hasLimelight = true;
                out.llPose = glm::dvec3(lx, ly, 0.0);
                out.llYaw = std::isfinite(lyaw) ? lyaw : 0.0;
                break;
            }
        }

        if (m_odomHasPrevDrive)
        {
            out.hasSwerveOdom = true;
            out.odomPose = glm::dvec3(m_odomX, m_odomY, 0.0);
            out.odomYaw = m_odomYaw;
        }

        // Priority Q10: poseSource -> Limelight botpose -> swerve odometry -> spawn pose
        if (out.hasPoseChannel)
        {
            out.chosenPose = out.poseChannel;
            out.chosenYaw = out.poseYaw;
            out.activeSourceLabel = "poseSource";
        }
        else if (out.hasLimelight)
        {
            out.chosenPose = out.llPose;
            out.chosenYaw = out.llYaw;
            out.activeSourceLabel = "Limelight";
        }
        else if (out.hasSwerveOdom)
        {
            out.chosenPose = out.odomPose;
            out.chosenYaw = out.odomYaw;
            out.activeSourceLabel = "Swerve Odom";
        }
        else
        {
            out.chosenPose = out.spawnPose;
            out.chosenYaw = out.spawnYaw;
            out.activeSourceLabel = "Spawn";
        }
        return out;
    }

    void CalibrationConfiguratorApp::BuildPoseCompareTriangles(
        const ResolvedPoseSources& poses,
        std::vector<Renderer::SceneTriangleBatch>& outBatches) const
    {
        outBatches.clear();
        if (!m_comparePoseSources) return;

        auto emitMarker = [&](const glm::dvec3& pNwu, double yawRad, const glm::vec3& color)
        {
            const glm::dvec3 engD = m_hasFieldManifest
                ? Field::FieldCoords::WpiNwuToEngine(pNwu, m_fieldManifest.fieldLengthM, m_fieldManifest.fieldWidthM)
                : Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(pNwu);
            const glm::vec3 center(static_cast<float>(engD.x), 0.06f, static_cast<float>(engD.z));
            const glm::quat rot(Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToEngine(
                glm::angleAxis(yawRad, glm::dvec3(0.0, 0.0, 1.0))));

            const glm::vec3 tip = center + rot * glm::vec3(0.0f, 0.0f, 0.35f);
            const glm::vec3 left = center + rot * glm::vec3(0.16f, 0.0f, -0.18f);
            const glm::vec3 right = center + rot * glm::vec3(-0.16f, 0.0f, -0.18f);

            Renderer::SceneTriangleBatch batch;
            batch.color = color;
            batch.positions = { tip, left, right, tip, right, left };
            outBatches.push_back(std::move(batch));
        };

        if (poses.hasPoseChannel) emitMarker(poses.poseChannel, poses.poseYaw, glm::vec3(0.95f, 0.95f, 0.95f));
        if (poses.hasLimelight)   emitMarker(poses.llPose, poses.llYaw, glm::vec3(0.20f, 0.95f, 0.35f));
        if (poses.hasSwerveOdom)  emitMarker(poses.odomPose, poses.odomYaw, glm::vec3(0.95f, 0.85f, 0.20f));
        emitMarker(poses.spawnPose, poses.spawnYaw, glm::vec3(0.90f, 0.30f, 0.95f));
    }

    void CalibrationConfiguratorApp::SyncLiveModelStreamFromDraft()
    {
        if (m_liveModelFrames.empty()) return;

        // Determine active mechanism name for live Model stream
        std::string mechName = m_liveModelMechName;
        if (mechName.empty())
        {
            for (const auto& m : m_liveModelSchema.mechanisms)
            {
                if (m.name != "Pose" && m.name != "Battery" && m.kind != "limelight")
                {
                    mechName = m.name;
                    break;
                }
            }
        }
        if (mechName.empty()) return;
        m_liveModelMechName = mechName;

        Recording::Recording tmpRec;
        tmpRec.schema = m_liveModelSchema;
        tmpRec.frames = m_liveModelFrames;
        const int polIdx = m_replayPolicyIdx.count(mechName) ? m_replayPolicyIdx.at(mechName) : 0;
        std::string warn;
        const auto bundle = Recording::ToFitBundle(tmpRec, mechName, m_sidecar, PolicyFromIdx(polIdx), &warn);
        if (bundle.samples.empty()) return;

        m_liveModelTestType = bundle.testType;
        const size_t seedIdx = Calibration::ReplayRunner::FindFirstValidSampleIndex(bundle);
        const Actuation::BatteryModel battery = BuildBatteryModel(&m_draftOverlay);
        const std::string mechSub = GuessSubsystemForBundle(bundle);

        switch (bundle.testType)
        {
        case Calibration::LogTestType::BatteryLoad:
            m_liveBatteryStream.Reset(battery, bundle.samples[seedIdx]);
            m_liveLastPred = m_liveBatteryStream.CurrentPoint(bundle.samples.back().timestampS);
            for (size_t k = seedIdx; k + 1 < bundle.samples.size(); ++k)
            {
                m_liveLastPred = m_liveBatteryStream.Advance(
                    bundle.samples[k],
                    std::max(0.0, bundle.samples[k + 1].timestampS - bundle.samples[k].timestampS),
                    bundle.samples[k + 1].timestampS);
            }
            break;
        case Calibration::LogTestType::Flywheel:
        case Calibration::LogTestType::Intake:
            m_liveMechStream.Reset(BuildFlywheelParams(mechSub, &m_draftOverlay), battery, bundle.samples[seedIdx]);
            break;
        case Calibration::LogTestType::Arm:
            m_liveMechStream.Reset(BuildArmParams(mechSub, &m_draftOverlay), battery, bundle.samples[seedIdx]);
            break;
        case Calibration::LogTestType::Elevator:
            m_liveMechStream.Reset(BuildElevatorParams(mechSub, &m_draftOverlay), battery, bundle.samples[seedIdx]);
            break;
        case Calibration::LogTestType::Differential:
            m_liveMechStream.Reset(BuildDifferentialParams(mechSub, &m_draftOverlay), battery, bundle.samples[seedIdx]);
            break;
        case Calibration::LogTestType::Coupled:
            m_liveMechStream.Reset(BuildCoupledParams(mechSub, &m_draftOverlay), battery, bundle.samples[seedIdx]);
            break;
        case Calibration::LogTestType::SteerScrub:
        case Calibration::LogTestType::DriveCoast:
        case Calibration::LogTestType::DriveTraction:
        case Calibration::LogTestType::FullSwerve:
        default:
        {
            auto cfg = BuildSwerveConfig(&m_draftOverlay);
            m_liveSwerveStream.Reset(cfg, battery, bundle, seedIdx, m_replayOnGround);
            m_liveLastPred = m_liveSwerveStream.CurrentPoint(bundle.samples[seedIdx].timestampS);
            for (size_t k = seedIdx; k + 1 < bundle.samples.size(); ++k)
            {
                m_liveLastPred = m_liveSwerveStream.Advance(
                    bundle.samples[k],
                    std::max(0.0, bundle.samples[k + 1].timestampS - bundle.samples[k].timestampS),
                    bundle.samples[k + 1].timestampS);
            }
            m_livePrevFrameTimeS = bundle.samples.back().timestampS;
            m_liveModelInitialized = true;
            m_liveModelDirty = false;
            return;
        }
        }

        if (bundle.testType != Calibration::LogTestType::BatteryLoad)
        {
            m_liveLastPred = m_liveMechStream.CurrentPoint(
                bundle.samples[seedIdx].timestampS, bundle.samples[seedIdx].batteryVoltageV);
            for (size_t k = seedIdx; k + 1 < bundle.samples.size(); ++k)
            {
                m_liveLastPred = m_liveMechStream.Advance(
                    bundle.samples[k],
                    std::max(0.0, bundle.samples[k + 1].timestampS - bundle.samples[k].timestampS),
                    bundle.samples[k + 1].timestampS);
            }
        }
        m_livePrevFrameTimeS = bundle.samples.back().timestampS;
        m_liveModelInitialized = true;
        m_liveModelDirty = false;
    }

    void CalibrationConfiguratorApp::AdvanceLiveModelStream(
        const Recording::Frame& frame,
        const Recording::RecordingSchema& schema)
    {
        m_liveModelSchema = schema;
        m_liveModelFrames.push_back(frame);
        if (m_liveModelFrames.size() > 20000)
        {
            m_liveModelFrames.erase(m_liveModelFrames.begin());
        }

        if (!m_liveModelInitialized || m_liveModelDirty)
        {
            SyncLiveModelStreamFromDraft();
            return;
        }

        // Convert just the last pair (prevFrame, curFrame) into a 2-sample bundle step
        Recording::Recording stepRec;
        stepRec.schema = schema;
        stepRec.frames = { m_liveModelFrames[m_liveModelFrames.size() - 2], frame };
        const int polIdx = m_replayPolicyIdx.count(m_liveModelMechName) ? m_replayPolicyIdx.at(m_liveModelMechName) : 0;
        std::string warn;
        const auto bundle = Recording::ToFitBundle(stepRec, m_liveModelMechName, m_sidecar, PolicyFromIdx(polIdx), &warn);
        if (bundle.samples.size() < 2) return;

        const double dt = std::max(0.0, bundle.samples[1].timestampS - bundle.samples[0].timestampS);
        if (m_liveModelTestType == Calibration::LogTestType::BatteryLoad)
        {
            m_liveLastPred = m_liveBatteryStream.Advance(bundle.samples[0], dt, bundle.samples[1].timestampS);
        }
        else if (m_liveModelTestType == Calibration::LogTestType::SteerScrub ||
                 m_liveModelTestType == Calibration::LogTestType::DriveCoast ||
                 m_liveModelTestType == Calibration::LogTestType::DriveTraction ||
                 m_liveModelTestType == Calibration::LogTestType::FullSwerve)
        {
            m_liveLastPred = m_liveSwerveStream.Advance(bundle.samples[0], dt, bundle.samples[1].timestampS);
        }
        else if (m_liveMechStream.IsInitialized())
        {
            m_liveLastPred = m_liveMechStream.Advance(bundle.samples[0], dt, bundle.samples[1].timestampS);
        }
    }

    void CalibrationConfiguratorApp::SyncPhysicsPlaybackToTime(double targetTimeS)
    {
        if (!m_hasRobot) return;
        const bool hasRecFrames = m_hasActiveRecording && !m_activeRecording.frames.empty();
        const bool hasBundleSamples = m_hasBundle && !m_realBundle.samples.empty();
        if (!hasRecFrames && !hasBundleSamples) return;

        const double t0 = hasRecFrames ? m_activeRecording.frames.front().fpgaTimeS : 0.0;
        const double absTarget = hasRecFrames ? (t0 + targetTimeS) : targetTimeS;

        const bool needReset =
            !m_simSession.IsRunning() ||
            m_simSession.GetInputSource() != SimulatedRobotSession::InputSource::ExternalFrames ||
            m_simNeedsRebuild ||
            m_physicsPlaybackTimeS < 0.0 ||
            targetTimeS < m_physicsPlaybackTimeS - 1e-6;

        if (needReset)
        {
            m_simSession.SetInputSource(SimulatedRobotSession::InputSource::ExternalFrames);
            m_simSession.SetRobotDirectory(std::filesystem::path(m_robotDirBuf));
            m_simSession.SetVisualVisibility(false, m_showCadMeshes, m_showBumpers);
            const std::string activeMech = !m_activeRecordingMechName.empty()
                ? m_activeRecordingMechName
                : GuessSubsystemForBundle(m_realBundle);
            const int polIdx = m_replayPolicyIdx.count(activeMech) ? m_replayPolicyIdx.at(activeMech) : 0;
            m_simSession.SetReplayInputPolicy(PolicyFromIdx(polIdx));

            std::string simErr;
            Robot::Schema::MaterialLibrary effMats = m_baseMaterials;
            m_draftOverlay.ApplyToMaterialLibrary(effMats, m_sourceHashes, true);
            if (!m_simSession.IsRunning() || m_simNeedsRebuild)
            {
                m_simSession.Rebuild(m_manifest, m_sidecar, effMats, m_draftOverlay, m_sourceHashes, simErr);
                m_simNeedsRebuild = false;
                if (m_hasFieldManifest && m_renderer)
                {
                    m_simSession.LoadField(m_fieldManifest, m_fieldPackDir, m_renderer.get(), false);
                }
            }

            if (hasRecFrames)
            {
                const auto p0 = ResolvePoseForFrame(m_activeRecording.frames.front(), m_activeRecording.schema, false);
                m_simSession.ResetToPose(p0.chosenPose.x, p0.chosenPose.y, p0.chosenYaw);
            }
            else
            {
                const auto& s0 = m_realBundle.samples.front();
                m_simSession.ResetToPose(s0.chassisX_m, s0.chassisY_m, s0.chassisYawRad);
            }
            m_physicsPlaybackIdx = 0;
            m_physicsPlaybackTimeS = 0.0;
        }

        if (hasRecFrames)
        {
            while (m_physicsPlaybackIdx < m_activeRecording.frames.size() &&
                   m_activeRecording.frames[m_physicsPlaybackIdx].fpgaTimeS <= absTarget + 1e-6)
            {
                m_simSession.InjectFrame(m_activeRecording.frames[m_physicsPlaybackIdx], m_activeRecording.schema);
                ++m_physicsPlaybackIdx;
            }
        }
        else
        {
            Recording::RecordingSchema tmpSchema;
            Recording::Frame tmpFrame;
            while (m_physicsPlaybackIdx < m_realBundle.samples.size() &&
                   m_realBundle.samples[m_physicsPlaybackIdx].timestampS <= absTarget + 1e-6)
            {
                BundleSampleToFrame(m_realBundle, m_realBundle.samples[m_physicsPlaybackIdx],
                                    m_activeRecordingMechName, tmpSchema, tmpFrame);
                m_simSession.InjectFrame(tmpFrame, tmpSchema);
                ++m_physicsPlaybackIdx;
            }
        }
        m_physicsPlaybackTimeS = targetTimeS;
        m_simSession.UpdateVisualsBeforeRender();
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

        // Reset live Model + Physics + Odometry state for the new Test-mode recording
        ResetOdometry();
        m_liveModelInitialized = false;
        m_liveModelDirty = false;
        m_liveModelRecId = state.recordingId;
        m_liveModelMechName = rec.active.empty() ? std::string{} : rec.active.front();
        m_liveModelSchema = rec.schema;
        m_liveModelFrames.clear();
        m_liveLastPred = Calibration::ReplayPredictedPoint{};

        if (m_hasRobot && m_simViewMode == SimViewMode::Physics &&
            m_simSession.GetInputSource() == SimulatedRobotSession::InputSource::ExternalFrames)
        {
            std::string simErr;
            Robot::Schema::MaterialLibrary effMats = m_baseMaterials;
            m_draftOverlay.ApplyToMaterialLibrary(effMats, m_sourceHashes, true);
            m_simSession.Rebuild(m_manifest, m_sidecar, effMats, m_draftOverlay, m_sourceHashes, simErr);
            if (m_hasFieldManifest && m_renderer)
            {
                m_simSession.LoadField(m_fieldManifest, m_fieldPackDir, m_renderer.get(), false);
            }
            m_simSession.ResetToPose(
                static_cast<double>(m_spawnPoseX),
                static_cast<double>(m_spawnPoseY),
                glm::radians(static_cast<double>(m_spawnPoseYawDeg)));
        }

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
        // Make the just-finished test immediately scrubbable in the dual 3D view.
        if (!entry.recording.frames.empty())
        {
            std::string mechName = entry.recording.active.empty()
                ? std::string{}
                : entry.recording.active.front();
            if (mechName.empty())
            {
                for (const auto& m : entry.recording.schema.mechanisms)
                {
                    if (m.name != "Pose" && m.name != "Battery" && m.kind != "limelight")
                    {
                        mechName = m.name;
                        break;
                    }
                }
            }
            if (!mechName.empty())
            {
                std::string warn;
                const int polIdx = m_replayPolicyIdx.count(mechName) ? m_replayPolicyIdx.at(mechName) : 0;
                auto bundle = Recording::ToFitBundle(
                    entry.recording, mechName, m_sidecar, PolicyFromIdx(polIdx), &warn);
                if (!bundle.samples.empty())
                {
                    LoadBundle(std::move(bundle));
                }
                m_hasActiveRecording = true;
                m_activeRecording = entry.recording;
                m_activeRecordingMechName = mechName;
                m_physicsPlaybackTimeS = -1.0;
                m_physicsPlaybackIdx = 0;
            }
        }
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
            dir = entry.savedDir;
            // Rename also renames the folder to match the label, keeping the
            // trailing timestamp suffix when the folder has one.
            const std::string folderName = dir.filename().string();
            const std::string wantedPrefix = SanitizeLabelForPath(entry.recording.label);
            if (folderName.rfind(wantedPrefix + "_", 0) != 0 && folderName != wantedPrefix)
            {
                std::string suffix;
                // Keep a trailing _YYYYMMDD_HHMMSSZ timestamp when present.
                if (folderName.size() > 17)
                {
                    const std::string tail = folderName.substr(folderName.size() - 17);
                    bool stamp = tail[0] == '_' && tail[9] == '_' && tail[16] == 'Z';
                    for (size_t i = 1; stamp && i < 16; ++i)
                        if (i != 9 && (tail[i] < '0' || tail[i] > '9')) stamp = false;
                    if (stamp) suffix = tail;
                }
                std::filesystem::path target = dir.parent_path() / (wantedPrefix + suffix);
                std::error_code ec;
                int disambig = 2;
                while (std::filesystem::exists(target, ec))
                {
                    target = dir.parent_path() /
                             (wantedPrefix + suffix + "_" + std::to_string(disambig++));
                }
                std::filesystem::rename(dir, target, ec);
                if (!ec) dir = target;
            }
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
        // Live frames for plots & live dual view (dedupe backfill re-sends by recording+seq).
        const bool isLiveRecording =
            m_streamClient.GetState().recordingState ==
            Calibration::BananaSimStreamState::RecordingState::Recording;
        const auto schemaNow = m_streamClient.HasSchema() ? m_streamClient.GetSchema() : Recording::RecordingSchema{};

        for (auto& frame : m_streamClient.DrainFrames())
        {
            const uint64_t key = (static_cast<uint64_t>(frame.recordingId) << 32) |
                                 frame.seq;
            if (m_liveFrameKeys.count(key)) continue;
            m_liveFrameKeys[key] = true;

            if (isLiveRecording && m_streamClient.HasSchema())
            {
                const auto poseNow = ResolvePoseForFrame(frame, schemaNow, true);
                AdvanceLiveModelStream(frame, schemaNow);
                if (m_hasRobot && m_simViewMode == SimViewMode::Physics &&
                    (!m_simSession.IsRunning() ||
                     m_simSession.GetInputSource() == SimulatedRobotSession::InputSource::ExternalFrames))
                {
                    if (!m_simSession.IsRunning())
                    {
                        m_simSession.SetInputSource(SimulatedRobotSession::InputSource::ExternalFrames);
                        m_simSession.SetRobotDirectory(std::filesystem::path(m_robotDirBuf));
                        std::string simErr;
                        Robot::Schema::MaterialLibrary effMats = m_baseMaterials;
                        m_draftOverlay.ApplyToMaterialLibrary(effMats, m_sourceHashes, true);
                        m_simSession.Start(m_manifest, m_sidecar, effMats, m_draftOverlay, m_sourceHashes, simErr);
                        if (m_hasFieldManifest && m_renderer)
                        {
                            m_simSession.LoadField(m_fieldManifest, m_fieldPackDir, m_renderer.get(), false);
                        }
                        m_simSession.ResetToPose(poseNow.chosenPose.x, poseNow.chosenPose.y, poseNow.chosenYaw);
                    }
                    m_simSession.InjectFrame(frame, schemaNow);
                }
            }

            m_liveFrames.push_back(std::move(frame));
        }

        if (isLiveRecording && m_liveModelDirty && m_liveModelFrames.size() >= 2)
        {
            SyncLiveModelStreamFromDraft();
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
        if (!ImGui::CollapsingHeader("CONNECTION", ImGuiTreeNodeFlags_DefaultOpen))
        {
            return;
        }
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
        if (!ImGui::CollapsingHeader("MECHANISM CHECK (report only)",
                                     ImGuiTreeNodeFlags_DefaultOpen))
        {
            return;
        }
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
        char header[64];
        std::snprintf(header, sizeof(header), "RECORDINGS (%zu)###RecordingsHeader",
                      m_recordings.size());
        if (!ImGui::CollapsingHeader(header, ImGuiTreeNodeFlags_DefaultOpen))
        {
            return;
        }
        if (m_recordings.empty())
        {
            ImGui::TextWrapped("No recordings yet. Enable Test mode on the robot; "
                               "each enable becomes one labeled recording here. "
                               "Or load a v3 recording folder below.");
            return;
        }
        RefreshFitGateNotes();
        // Collapsed recordings are one line each; the list grows with the
        // window instead of capping at a small fixed height.
        const float availH = ImGui::GetContentRegionAvail().y;
        const float listH = std::clamp(availH * 0.55f, 160.0f, 720.0f);
        ImGui::BeginChild("##RecordingsList", ImVec2(-1.0f, listH), true);
        int deleteIdx = -1;
        for (size_t i = 0; i < m_recordings.size(); ++i)
        {
            auto& entry = m_recordings[i];
            ImGui::PushID(static_cast<int>(i));
            // Sidecar-style card: CollapsingHeader with the recording name,
            // closed by default so the list is just names. The include-in-fit
            // checkbox sits on the header row.
            const std::string name = entry.labelBuf[0] ? entry.labelBuf
                                                       : entry.recording.label;
            const std::string headerLabel =
                (entry.live ? "LIVE  " : "") + name + "###recording";
            const bool open = ImGui::CollapsingHeader(headerLabel.c_str(),
                                                      ImGuiTreeNodeFlags_None);
            ImGui::SameLine(ImGui::GetContentRegionAvail().x - 24.0f);
            ImGui::Checkbox("##include", &entry.includeInFit);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("include in fit");
            if (!open)
            {
                ImGui::PopID();
                continue;
            }
            ImGui::Indent();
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
                        auto bundle = Recording::ToFitBundle(
                            entry.recording, mechName, m_sidecar,
                            Recording::ReplayInputPolicy::Auto, &warn);
                        if (!bundle.samples.empty())
                        {
                            LoadBundle(std::move(bundle));
                        }
                        m_hasActiveRecording = true;
                        m_activeRecording = entry.recording;
                        m_activeRecordingMechName = mechName;
                        m_physicsPlaybackTimeS = -1.0;
                        m_physicsPlaybackIdx = 0;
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
            ImGui::Unindent();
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
        if (!ImGui::CollapsingHeader("FIT GROUPING (by active mechanism)",
                                     ImGuiTreeNodeFlags_DefaultOpen))
        {
            return;
        }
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

        // Field Pack selector (persisted per robot folder in configurator_settings.json)
        {
            const char* curField = m_selectedFieldPack.empty() ? "None (Grid Only)" : m_selectedFieldPack.c_str();
            ImGui::SetNextItemWidth(-1.0f);
            if (ImGui::BeginCombo("##FieldPackLeft", curField))
            {
                if (ImGui::Selectable("None (Grid Only)", m_selectedFieldPack.empty()))
                {
                    SelectFieldPack("", true);
                }
                for (const auto& packName : m_availableFieldPacks)
                {
                    const bool sel = (packName == m_selectedFieldPack);
                    if (ImGui::Selectable(packName.c_str(), sel))
                    {
                        SelectFieldPack(packName, true);
                    }
                }
                ImGui::EndCombo();
            }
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
            bool hasSensorNoisePage = false;
            for (const auto& pg : m_pages)
                if (pg.kind == Calibration::CalibrationPageKind::SensorNoise) hasSensorNoisePage = true;
            if (!hasSensorNoisePage)
            {
                bool sidecarHasImu = false;
                for (const auto& s : m_sidecar.sensors)
                    if (s.type.rfind("imu", 0) == 0) sidecarHasImu = true;
                if (sidecarHasImu)
                    ImGui::TextWrapped(
                        "Sensor Noise pages are hidden: no IMU is registered. "
                        "Register one in season code (BananaSimRecorder::AddIMU) "
                        "and connect or load a stationary recording; sidecar "
                        "sensors alone do not create Sensor Noise pages.");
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
                    m_simSession.SetInputSource(SimulatedRobotSession::InputSource::HalTransport);
                    m_simSession.SetRobotDirectory(std::filesystem::path(m_robotDirBuf));
                    m_simSession.SetVisualVisibility(false, m_showCadMeshes, m_showBumpers);
                    if (m_simSession.Start(m_manifest, m_sidecar, effMats, m_draftOverlay, m_sourceHashes, simErr))
                    {
                        if (m_hasFieldManifest && m_renderer)
                        {
                            m_simSession.LoadField(m_fieldManifest, m_fieldPackDir, m_renderer.get(), false);
                        }
                        m_simViewMode = SimViewMode::Physics;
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

                if (ImGui::Button("Archive Selected"))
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
                if (ImGui::Button("Archive All"))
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

            if (ImGui::Button("Archive Robot"))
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
        std::string host = m_limelightHostBuf;
        // A renamed Limelight answers mDNS at <name>.local, not limelight.local.
        if (host == "limelight.local" && cameraName != "limelight")
        {
            host = cameraName + ".local";
            std::snprintf(m_limelightHostBuf, sizeof(m_limelightHostBuf), "%s", host.c_str());
        }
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

        if (page.kind == Calibration::CalibrationPageKind::SensorNoise)
        {
            RenderSensorNoisePage(page.mechanismName);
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
        EnsureRenderer();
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

        const bool liveRecording =
            m_streamClient.GetState().recordingState ==
            Calibration::BananaSimStreamState::RecordingState::Recording;

        // 3D Viewport toolbar (Model <-> Physics toggle, ghost, field, camera presets, pose fallback)
        if (m_layoutMode != CenterLayoutMode::PlotsOnly)
        {
            ImGui::Separator();
            int simModeInt = static_cast<int>(m_simViewMode);
            if (ImGui::RadioButton("Model##SimMode", &simModeInt, 0))
            {
                m_simViewMode = SimViewMode::Model;
            }
            ImGui::SameLine();
            if (ImGui::RadioButton("Physics (Jolt)##SimMode", &simModeInt, 1))
            {
                m_simViewMode = SimViewMode::Physics;
                m_physicsPlaybackTimeS = -1.0;
            }
            ImGui::SameLine();
            ImGui::Checkbox("Ghost Real", &m_showGhostOverlay);
            ImGui::SameLine();
            ImGui::Checkbox("Sync Cams", &m_syncCameras);
            ImGui::SameLine();
            ImGui::Checkbox("Grid", &m_showGrid);
            ImGui::SameLine();
            ImGui::Checkbox("Shadows", &m_shadowsEnabled);
            ImGui::SameLine();
            if (ImGui::Checkbox("CAD", &m_showCadMeshes) || ImGui::Checkbox("Bumpers", &m_showBumpers))
            {
                m_realPuppet.SetVisualVisibility(false, m_showCadMeshes, m_showBumpers);
                m_simModelPuppet.SetVisualVisibility(false, m_showCadMeshes, m_showBumpers);
                m_simSession.SetVisualVisibility(false, m_showCadMeshes, m_showBumpers);
            }
            ImGui::SameLine();
            static constexpr const char* kCamPresets[] = {
                "Follow Robot", "Field Overview", "DS Blue", "DS Red",
                "Iso Local", "Top Down", "Front", "Side"
            };
            ImGui::SetNextItemWidth(120.0f);
            if (ImGui::Combo("##CamPreset", &m_cameraPresetIdx, kCamPresets, IM_ARRAYSIZE(kCamPresets)))
            {
                const auto preset = static_cast<Renderer::ViewportCameraPreset>(m_cameraPresetIdx);
                const float fLen = m_hasFieldManifest ? static_cast<float>(m_fieldManifest.fieldLengthM) : 16.54f;
                const float fWid = m_hasFieldManifest ? static_cast<float>(m_fieldManifest.fieldWidthM) : 8.21f;
                m_leftCam.ApplyPreset(preset, m_realPuppet.GetChassisWorldPosEngine(), fLen, fWid);
                m_rightCam.ApplyPreset(preset, m_simModelPuppet.GetChassisWorldPosEngine(), fLen, fWid);
            }

            // Spawn Pose (Q10 fallback) & Pose comparison markers
            ImGui::TextDisabled("Spawn Pose (NWU m, deg):");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(65.0f);
            ImGui::DragFloat("X##SpX", &m_spawnPoseX, 0.05f, -20.0f, 20.0f, "%.2f");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(65.0f);
            ImGui::DragFloat("Y##SpY", &m_spawnPoseY, 0.05f, -20.0f, 20.0f, "%.2f");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(65.0f);
            ImGui::DragFloat("Yaw##SpYaw", &m_spawnPoseYawDeg, 1.0f, -180.0f, 180.0f, "%.0f");
            ImGui::SameLine();
            ImGui::Checkbox("Compare Poses", &m_comparePoseSources);
        }

        auto renderDual3D = [&](float areaHeight)
        {
            if (!m_renderer || !m_renderer->IsValid())
            {
                ImGui::BeginChild("##NoGl3D", ImVec2(0.0f, areaHeight), true);
                ImGui::TextDisabled("OpenGL 3.3 viewport unavailable in headless mode.");
                ImGui::EndChild();
                return;
            }

            // 1. Update Left (Real) & Right (Sim) scene states
            ResolvedPoseSources activePoses;
            std::string realPoseLabel = "Spawn";

            if (liveRecording && !m_liveFrames.empty() && m_streamClient.HasSchema())
            {
                const auto& latestF = m_liveFrames.back();
                const auto schemaNow = m_streamClient.GetSchema();
                activePoses = ResolvePoseForFrame(latestF, schemaNow, false);
                realPoseLabel = activePoses.activeSourceLabel;
                m_realPuppet.Apply(latestF, schemaNow, m_sidecar, &activePoses.chosenPose, &activePoses.chosenYaw);

                if (m_simViewMode == SimViewMode::Model)
                {
                    m_simModelPuppet.ApplyReplayPoint(m_liveModelMechName, m_liveLastPred, m_sidecar);
                }
                else
                {
                    m_simSession.UpdateVisualsBeforeRender();
                }
            }
            else if (m_simSession.IsRunning() && m_showLiveSimView &&
                     m_simSession.GetInputSource() == SimulatedRobotSession::InputSource::HalTransport)
            {
                // Embedded HALSim live mode: show live HALSim robot on right (or both)
                m_simSession.UpdateVisualsBeforeRender();
                if (m_hasActiveRecording && !m_activeRecording.frames.empty())
                {
                    const auto f = SampleRecordingAtTime(m_activeRecording, m_currentTimeS);
                    activePoses = ResolvePoseForFrame(f, m_activeRecording.schema, false);
                    realPoseLabel = activePoses.activeSourceLabel;
                    m_realPuppet.Apply(f, m_activeRecording.schema, m_sidecar, &activePoses.chosenPose, &activePoses.chosenYaw);
                }
            }
            else if (m_hasActiveRecording && !m_activeRecording.frames.empty())
            {
                const auto realFrame = SampleRecordingAtTime(m_activeRecording, m_currentTimeS);
                activePoses = ResolvePoseForFrame(realFrame, m_activeRecording.schema, false);
                realPoseLabel = activePoses.activeSourceLabel;
                m_realPuppet.Apply(realFrame, m_activeRecording.schema, m_sidecar, &activePoses.chosenPose, &activePoses.chosenYaw);

                if (m_simViewMode == SimViewMode::Model)
                {
                    const Calibration::CalibrationLogSample simSample = (m_hasBundle && !m_simBundle.samples.empty())
                        ? Calibration::CalibrationPoseReconstructor::SampleBundleAtTime(m_simBundle, m_currentTimeS)
                        : Calibration::CalibrationLogSample{};
                    Calibration::ReplayPredictedPoint simPt;
                    simPt.timestampS = simSample.timestampS;
                    simPt.chassisX_m = simSample.chassisX_m;
                    simPt.chassisY_m = simSample.chassisY_m;
                    simPt.chassisYawRad = simSample.chassisYawRad;
                    simPt.steerPosRad = simSample.steerPosRad;
                    simPt.drivePosRad = simSample.drivePosRad;
                    simPt.mechPosSI = simSample.mechPosSI;
                    simPt.mechVelSI = simSample.mechVelSI;
                    simPt.mechPosBSI = simSample.mechPosBSI;
                    simPt.mechVelBSI = simSample.mechVelBSI;
                    // If the active recording didn't use poseSource and bundle has 0 pose, anchor sim to resolved pose
                    if (!activePoses.hasPoseChannel &&
                        m_realBundle.testType != Calibration::LogTestType::FullSwerve &&
                        m_realBundle.testType != Calibration::LogTestType::DriveCoast)
                    {
                        simPt.chassisX_m = activePoses.chosenPose.x;
                        simPt.chassisY_m = activePoses.chosenPose.y;
                        simPt.chassisYawRad = activePoses.chosenYaw;
                    }
                    m_simModelPuppet.ApplyReplayPoint(m_activeRecordingMechName, simPt, m_sidecar);
                }
                else
                {
                    SyncPhysicsPlaybackToTime(m_currentTimeS);
                }
            }
            else if (m_hasBundle)
            {
                const auto realSample = Calibration::CalibrationPoseReconstructor::SampleBundleAtTime(m_realBundle, m_currentTimeS);
                const auto simSample = (!m_simBundle.samples.empty())
                    ? Calibration::CalibrationPoseReconstructor::SampleBundleAtTime(m_simBundle, m_currentTimeS)
                    : realSample;

                Recording::RecordingSchema realSchema;
                Recording::Frame realFrame;
                BundleSampleToFrame(m_realBundle, realSample, m_activeRecordingMechName, realSchema, realFrame);
                activePoses = ResolvePoseForFrame(realFrame, realSchema, false);
                realPoseLabel = activePoses.activeSourceLabel;
                m_realPuppet.Apply(realFrame, realSchema, m_sidecar, &activePoses.chosenPose, &activePoses.chosenYaw);

                if (m_simViewMode == SimViewMode::Model)
                {
                    Recording::RecordingSchema simSchema;
                    Recording::Frame simFrame;
                    BundleSampleToFrame(m_simBundle.samples.empty() ? m_realBundle : m_simBundle,
                                        simSample, m_activeRecordingMechName, simSchema, simFrame);
                    m_simModelPuppet.Apply(simFrame, simSchema, m_sidecar);
                }
                else
                {
                    SyncPhysicsPlaybackToTime(m_currentTimeS);
                }
            }

            BuildPoseCompareTriangles(activePoses, m_realExtraTriangles);

            // Follow camera updates
            m_leftCam.UpdateFollow(m_realPuppet.GetChassisWorldPosEngine());
            const glm::vec3 rightTarget = (m_simViewMode == SimViewMode::Physics && m_simSession.IsRunning())
                ? m_simSession.GetChassisWorldPosEngine()
                : m_simModelPuppet.GetChassisWorldPosEngine();
            m_rightCam.UpdateFollow(rightTarget);

            // Build RenderFrameSubmissions
            Renderer::RenderFrameSubmission realSub;
            if (m_realRenderSystem)
            {
                m_realRenderSystem->BuildSubmission(realSub);
            }

            Renderer::RenderFrameSubmission simSub;
            if (m_simViewMode == SimViewMode::Physics && m_simSession.IsRunning() && m_simSession.GetScene())
            {
                auto* physScene = m_simSession.GetScene();
                if (!m_simPhysicsRenderSystem || m_lastSimPhysicsScenePtr != physScene)
                {
                    m_simPhysicsRenderSystem = std::make_unique<Renderer::Systems::RenderSystem>(*physScene, *m_renderer);
                    m_lastSimPhysicsScenePtr = physScene;
                }
                m_simPhysicsRenderSystem->BuildSubmission(simSub);
            }
            else if (m_simModelRenderSystem)
            {
                m_simModelRenderSystem->BuildSubmission(simSub);
            }

            // Render side-by-side ImGui panes
            ImGui::BeginChild("##DualViewportContainer", ImVec2(0.0f, areaHeight), false);
            const ImVec2 avail = ImGui::GetContentRegionAvail();
            const float halfW = std::max(120.0f, (avail.x - 8.0f) * 0.5f);
            const float paneH = std::max(120.0f, avail.y);

            Renderer::ViewportOptions leftOpt;
            leftOpt.showGrid = m_showGrid;
            leftOpt.shadowsEnabled = m_shadowsEnabled;
            leftOpt.gridHalfExtentM = m_hasFieldManifest ? static_cast<float>(m_fieldManifest.fieldLengthM * 0.6) : 10.0f;

            Renderer::ViewportOptions rightOpt = leftOpt;
            if (m_showGhostOverlay)
            {
                rightOpt.ghostOverlay = &realSub;
                rightOpt.ghostTint = glm::vec4(0.15f, 0.85f, 1.0f, 0.35f);
            }

            // Left pane: Real
            ImGui::BeginChild("##LeftRealVP", ImVec2(halfW, paneH), true, ImGuiWindowFlags_NoScrollbar);
            ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f),
                "REAL ROBOT (%s | Pose: %s | Field: %s)",
                liveRecording ? "LIVE" : "Replay",
                realPoseLabel.c_str(),
                m_selectedFieldPack.empty() ? "Grid" : m_selectedFieldPack.c_str());
            const ImVec2 lImgSz = ImGui::GetContentRegionAvail();
            const int lW = std::max(64, static_cast<int>(lImgSz.x));
            const int lH = std::max(64, static_cast<int>(lImgSz.y));
            const uint32_t leftTex = m_renderer->RenderViewport("real", m_leftCam.GetCamera(), realSub, lW, lH, leftOpt);
            if (leftTex != 0u)
            {
                ImGui::Image(reinterpret_cast<ImTextureID>(static_cast<uintptr_t>(leftTex)),
                             ImVec2(static_cast<float>(lW), static_cast<float>(lH)),
                             ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
                if (m_leftCam.HandleImGuiInput(ImGui::IsItemHovered()) && m_syncCameras)
                {
                    m_rightCam.SyncFrom(m_leftCam);
                }
            }
            ImGui::EndChild();

            ImGui::SameLine();

            // Right pane: Sim (Model or Physics)
            ImGui::BeginChild("##RightSimVP", ImVec2(0.0f, paneH), true, ImGuiWindowFlags_NoScrollbar);
            if (m_simViewMode == SimViewMode::Physics)
            {
                ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.35f, 1.0f),
                    "SIM PHYSICS (Jolt 1 kHz | t = %.2f s | %s)",
                    m_simSession.GetSimTimeS(),
                    m_simSession.GetTransportLabel().c_str());
            }
            else
            {
                ImGui::TextColored(ImVec4(0.55f, 0.92f, 0.65f, 1.0f),
                    "SIM MODEL (1 kHz ODE%s)",
                    m_showGhostOverlay ? " + Real Ghost" : "");
            }
            const ImVec2 rImgSz = ImGui::GetContentRegionAvail();
            const int rW = std::max(64, static_cast<int>(rImgSz.x));
            const int rH = std::max(64, static_cast<int>(rImgSz.y));
            const uint32_t rightTex = m_renderer->RenderViewport("sim", m_rightCam.GetCamera(), simSub, rW, rH, rightOpt);
            if (rightTex != 0u)
            {
                ImGui::Image(reinterpret_cast<ImTextureID>(static_cast<uintptr_t>(rightTex)),
                             ImVec2(static_cast<float>(rW), static_cast<float>(rH)),
                             ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
                if (m_rightCam.HandleImGuiInput(ImGui::IsItemHovered()) && m_syncCameras)
                {
                    m_leftCam.SyncFrom(m_rightCam);
                }
            }
            ImGui::EndChild();
            ImGui::EndChild();
        };

        const float totalH = ImGui::GetContentRegionAvail().y;
        if (m_layoutMode == CenterLayoutMode::SplitAndPlots)
        {
            renderDual3D(totalH * 0.54f);
            ImGui::BeginChild("##BottomPlots", ImVec2(0.0f, 0.0f), false);
            if (!m_liveFrames.empty() && liveRecording)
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
            renderDual3D(0.0f);
        }
        else
        {
            if (!m_liveFrames.empty() && liveRecording)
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
            // Status stays one short line; long detail (e.g. every fit-gate
            // exclusion) hides behind a toggle instead of eating the screen.
            {
                const size_t nl = m_statusBanner.find('\n');
                std::string firstLine = m_statusBanner.substr(0, nl);
                const bool longBanner = firstLine.size() > 160 || nl != std::string::npos;
                if (firstLine.size() > 160) firstLine = firstLine.substr(0, 157) + "...";
                ImGui::TextWrapped("%s", firstLine.c_str());
                if (longBanner && ImGui::CollapsingHeader("Details##StatusBanner"))
                {
                    ImGui::BeginChild("##StatusBannerDetails", ImVec2(-1.0f, 120.0f), true);
                    ImGui::TextWrapped("%s", m_statusBanner.c_str());
                    ImGui::EndChild();
                }
            }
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
