#include "CalibrationConfiguratorApp.h"

#include "Robot/Schema/RobotSchemaLoader.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>

namespace FRCBananaSim::Tools::CalibrationConfigurator
{
    namespace
    {
        std::string SerializeActionArgs(
            const Calibration::CalibrationActionSpec& spec,
            const std::unordered_map<std::string, double>& doubles,
            const std::unordered_map<std::string, bool>& bools)
        {
            nlohmann::json j = nlohmann::json::object();
            for (const auto& a : spec.args)
            {
                if (a.type == Calibration::CalibrationArgType::Double)
                {
                    auto it = doubles.find(a.name);
                    j[a.name] = (it != doubles.end()) ? it->second : a.defaultDouble;
                }
                else if (a.type == Calibration::CalibrationArgType::Bool)
                {
                    auto it = bools.find(a.name);
                    j[a.name] = (it != bools.end()) ? it->second : a.defaultBool;
                }
            }
            return j.dump();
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

        std::string ConcreteKeyForGroup(const std::string& canonicalKey, const std::string& groupSub)
        {
            constexpr std::string_view kPlaceholder = "mechanisms.<name>";
            if (canonicalKey.rfind(kPlaceholder, 0) == 0)
            {
                return groupSub + std::string(canonicalKey.substr(kPlaceholder.size()));
            }
            return canonicalKey;
        }
    } // namespace

    CalibrationConfiguratorApp::CalibrationConfiguratorApp()
    {
        Calibration::RobotCalibrationSupervisor offlineTemplate;
        offlineTemplate.RegisterStandardActions();
        m_actions = offlineTemplate.ListActions();
        SyncActionArgDefaults();
        RefreshRobotPresets();
        RefreshExampleBundles();
    }

    bool CalibrationConfiguratorApp::Initialize()
    {
        const bool ok3D = m_viewport3D.Initialize();
        if (!m_robotPresetDirs.empty())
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
        m_ntClient.Disconnect();
        m_viewport3D.Shutdown();
    }

    void CalibrationConfiguratorApp::RefreshRobotPresets()
    {
        m_robotPresetDirs.clear();
        std::error_code ec;
        const std::filesystem::path base("FRCBananaSim/Resources/Robots");
        if (std::filesystem::exists(base, ec))
        {
            for (const auto& entry : std::filesystem::directory_iterator(base, ec))
            {
                if (entry.is_directory() && std::filesystem::exists(entry.path() / "sidecar.json", ec))
                {
                    m_robotPresetDirs.push_back(entry.path().generic_string());
                }
            }
        }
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

    void CalibrationConfiguratorApp::SyncActionArgDefaults()
    {
        m_argDoubles.clear();
        m_argBools.clear();
        if (m_selectedActionIdx < 0 || m_selectedActionIdx >= static_cast<int>(m_actions.size()))
        {
            return;
        }
        for (const auto& a : m_actions[m_selectedActionIdx].args)
        {
            if (a.type == Calibration::CalibrationArgType::Double)
            {
                m_argDoubles[a.name] = a.defaultDouble;
            }
            else if (a.type == Calibration::CalibrationArgType::Bool)
            {
                m_argBools[a.name] = a.defaultBool;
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
        const std::filesystem::path matPath = "FRCBananaSim/Resources/Materials/default_materials.json";
        if (std::filesystem::exists(matPath, ec))
        {
            mats.LoadFromFile(matPath.string());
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
        std::snprintf(m_robotDirBuf, sizeof(m_robotDirBuf), "%s", robotDir.c_str());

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

    void CalibrationConfiguratorApp::LoadBundle(Calibration::CalibrationLogBundle bundle)
    {
        m_realBundle = std::move(bundle);
        m_hasBundle = !m_realBundle.samples.empty();
        m_hasFitReport = false;
        m_replayOnGround = (m_realBundle.testType != Calibration::LogTestType::BatteryLoad &&
                            m_realBundle.testType != Calibration::LogTestType::Flywheel);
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
        if (!b.subsystem.empty() && b.subsystem != "unknown")
        {
            return b.subsystem;
        }
        switch (b.testType)
        {
        case Calibration::LogTestType::BatteryLoad: return "electrical";
        case Calibration::LogTestType::SteerScrub:
        case Calibration::LogTestType::DriveCoast:
        case Calibration::LogTestType::DriveTraction:
        case Calibration::LogTestType::FullSwerve: return "swerve";
        case Calibration::LogTestType::Flywheel: return "mechanisms.shooter";
        case Calibration::LogTestType::Arm: return "mechanisms.arm";
        case Calibration::LogTestType::Elevator: return "mechanisms.elevator";
        default: return "swerve";
        }
    }

    Actuation::BatteryModel CalibrationConfiguratorApp::BuildBatteryModel(bool applyDraftOverlay) const
    {
        const auto elec = applyDraftOverlay
            ? m_draftOverlay.ResolveElectrical(m_sidecar.electrical, m_sourceHashes, true)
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

    Robot::Drivetrain::Model::SwerveDrivetrainConfig CalibrationConfiguratorApp::BuildSwerveConfig(bool applyDraftOverlay) const
    {
        auto cfg = Robot::Drivetrain::Model::SwerveDrivetrainConfig::CreateMK5nR3Reference();
        if (!m_hasRobot)
        {
            if (applyDraftOverlay)
            {
                m_draftOverlay.ApplyToSwerveConfig(cfg, m_sourceHashes, true);
            }
            return cfg;
        }

        double totalMassKg = 0.0;
        for (const auto& l : m_manifest.links)
        {
            totalMassKg += l.massKg;
        }
        if (totalMassKg > 5.0)
        {
            cfg.chassis.mass = totalMassKg;
        }
        if (m_sidecar.swerve.wheelRadiusM > 0.01)
        {
            cfg.tire.wheelRadius = m_sidecar.swerve.wheelRadiusM;
        }
        for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT && i < m_sidecar.swerve.modules.size(); ++i)
        {
            const auto& pRob = m_sidecar.swerve.modules[i].posM;
            // Convert GL/Robot frame (+X Right, +Y Up, +Z Front) to NWU chassis (+X Front, +Y Left)
            cfg.modules[i].locationOnChassis = glm::vec2(static_cast<float>(pRob.z), static_cast<float>(-pRob.x));
        }
        if (applyDraftOverlay)
        {
            m_draftOverlay.ApplyToSwerveConfig(cfg, m_sourceHashes, true);
        }
        return cfg;
    }

    Robot::Mechanisms::Model::FlywheelPlantParams CalibrationConfiguratorApp::BuildFlywheelParams(
        const std::string& mechSub, bool applyDraftOverlay) const
    {
        Robot::Mechanisms::Model::FlywheelPlantParams p;
        for (const auto& m : m_sidecar.mechanisms)
        {
            if (m.role == "flywheel" || m.role == "shooter")
            {
                p.gearRatio = (m.gearRatio > 0.05) ? m.gearRatio : 1.0;
                p.efficiency = (m.efficiency > 0.1) ? m.efficiency : 1.0;
                p.flywheelInertiaKgm2 = (m.flywheelInertiaKgm2 > 1e-5) ? m.flywheelInertiaKgm2 : 0.0035;
                p.coulombFrictionNm = m.coulombFriction;
                p.viscousDampingNms = m.viscousDamping;
                break;
            }
        }
        if (applyDraftOverlay)
        {
            double val = 0.0;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".momentOfInertiaKgM2", m_sourceHashes, val, true)) p.flywheelInertiaKgm2 = val;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".coulombFrictionTorqueNm", m_sourceHashes, val, true)) p.coulombFrictionNm = val;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".viscousDampingNmsPerRad", m_sourceHashes, val, true)) p.viscousDampingNms = val;
        }
        return p;
    }

    Robot::Mechanisms::Model::ArmPlantParams CalibrationConfiguratorApp::BuildArmParams(
        const std::string& mechSub, bool applyDraftOverlay) const
    {
        Robot::Mechanisms::Model::ArmPlantParams p;
        for (const auto& m : m_sidecar.mechanisms)
        {
            if (m.role == "arm" || m.role == "wrist" || m.role == "hood")
            {
                p.gearRatio = (m.gearRatio > 0.05) ? m.gearRatio : 50.0;
                p.efficiency = (m.efficiency > 0.1) ? m.efficiency : 0.90;
                p.coulombFrictionNm = m.coulombFriction;
                p.viscousDampingNms = m.viscousDamping;
                break;
            }
        }
        if (applyDraftOverlay)
        {
            double val = 0.0;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".effectiveInertiaKgM2", m_sourceHashes, val, true)) p.effectiveInertiaKgm2 = val;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".gravityTorquePeakNm", m_sourceHashes, val, true)) p.gravityTorquePeakNm = val;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".comAngleOffsetRad", m_sourceHashes, val, true)) p.comAngleOffsetRad = val;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".coulombFrictionTorqueNm", m_sourceHashes, val, true)) p.coulombFrictionNm = val;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".viscousDampingNmsPerRad", m_sourceHashes, val, true)) p.viscousDampingNms = val;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".springStiffnessNmPerRad", m_sourceHashes, val, true)) p.springStiffnessNmPerRad = val;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".springZeroAngleRad", m_sourceHashes, val, true)) p.springZeroAngleRad = val;
        }
        return p;
    }

    Robot::Mechanisms::Model::ElevatorPlantParams CalibrationConfiguratorApp::BuildElevatorParams(
        const std::string& mechSub, bool applyDraftOverlay) const
    {
        Robot::Mechanisms::Model::ElevatorPlantParams p;
        for (const auto& m : m_sidecar.mechanisms)
        {
            if (m.role == "elevator")
            {
                p.gearRatio = (m.gearRatio > 0.05) ? m.gearRatio : 10.0;
                p.efficiency = (m.efficiency > 0.1) ? m.efficiency : 0.90;
                p.drumRadiusM = (m.drumRadiusM > 0.005) ? m.drumRadiusM : 0.025;
                p.staticFrictionN = m.coulombFriction;
                p.viscousDampingNspm = m.viscousDamping;
                break;
            }
        }
        if (applyDraftOverlay)
        {
            double val = 0.0;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".effectiveMassKg", m_sourceHashes, val, true))
            {
                p.effectiveMassKg = val;
                p.gravityMassKg = val;
            }
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".gravityScale", m_sourceHashes, val, true)) p.gravityScale = val;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".staticFrictionN", m_sourceHashes, val, true)) p.staticFrictionN = val;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".viscousDampingNsPerM", m_sourceHashes, val, true)) p.viscousDampingNspm = val;
            if (m_draftOverlay.TryGetValidSI(mechSub, mechSub + ".drumRadiusM", m_sourceHashes, val, true)) p.drumRadiusM = val;
        }
        return p;
    }

    void CalibrationConfiguratorApp::RunReplayNow()
    {
        m_replayDirty = false;
        if (!m_hasBundle)
        {
            return;
        }

        const auto battery = BuildBatteryModel(true);
        const std::string sub = GuessSubsystemForBundle(m_realBundle);

        switch (m_realBundle.testType)
        {
        case Calibration::LogTestType::BatteryLoad:
            m_replayResult = Calibration::ReplayRunner::ReplayBattery(battery, m_realBundle);
            break;
        case Calibration::LogTestType::Flywheel:
            m_replayResult = Calibration::ReplayRunner::ReplayFlywheel(BuildFlywheelParams(sub, true), battery, m_realBundle);
            break;
        case Calibration::LogTestType::Arm:
            m_replayResult = Calibration::ReplayRunner::ReplayArm(BuildArmParams(sub, true), battery, m_realBundle);
            break;
        case Calibration::LogTestType::Elevator:
            m_replayResult = Calibration::ReplayRunner::ReplayElevator(BuildElevatorParams(sub, true), battery, m_realBundle);
            break;
        default:
            m_replayResult = Calibration::ReplayRunner::ReplaySwerve(BuildSwerveConfig(true), battery, m_realBundle, m_replayOnGround);
            break;
        }

        m_simBundle = Calibration::CalibrationPoseReconstructor::ReplayResultToBundle(m_realBundle, m_replayResult);
        m_fullRms = m_replayResult.metrics;
        const size_t split = m_realBundle.GetTrainEndIndex();
        const size_t actualSplit = std::min(split, m_replayResult.predicted.size());
        std::vector<Calibration::ReplayPredictedPoint> holdoutSlice(
            m_replayResult.predicted.begin() + actualSplit,
            m_replayResult.predicted.end());
        m_holdoutRms = Calibration::ReplayRunner::ComputeRms(m_realBundle, holdoutSlice, actualSplit);
    }

    bool CalibrationConfiguratorApp::RunAutoFitNow(std::string* outError)
    {
        if (!m_hasBundle)
        {
            if (outError) *outError = "No bundle loaded to fit.";
            return false;
        }

        const std::string sub = GuessSubsystemForBundle(m_realBundle);
        const auto battery = BuildBatteryModel(true);

        if (m_realBundle.testType == Calibration::LogTestType::BatteryLoad)
        {
            const auto elec = m_draftOverlay.ResolveElectrical(m_sidecar.electrical, m_sourceHashes, true);
            m_fitReport = Calibration::StagedCalibrator::FitBattery(elec, m_realBundle, m_sourceHashes);
        }
        else if (m_realBundle.testType == Calibration::LogTestType::SteerScrub)
        {
            const auto cfg = BuildSwerveConfig(false);
            const std::vector<Calibration::SwerveDatasetEntry> ds = {{m_realBundle, m_replayOnGround}};
            const std::vector<std::string> keys = m_replayOnGround
                ? std::vector<std::string>{
                    "swerve.steer.coulombFrictionTorqueNm", "swerve.steer.viscousDampingNmsPerRad",
                    "swerve.steer.housingInertiaKgM2", "swerve.steer.scrubEffectiveRadiusM",
                    "swerve.steer.scrubStaticToKineticRatio"}
                : std::vector<std::string>{
                    "swerve.steer.coulombFrictionTorqueNm", "swerve.steer.viscousDampingNmsPerRad",
                    "swerve.steer.housingInertiaKgM2"};
            m_fitReport = Calibration::StagedCalibrator::FitSwerveSteerAndScrub(cfg, battery, ds, keys, m_sourceHashes);
        }
        else if (m_realBundle.testType == Calibration::LogTestType::DriveCoast ||
                 m_realBundle.testType == Calibration::LogTestType::DriveTraction ||
                 m_realBundle.testType == Calibration::LogTestType::FullSwerve)
        {
            const auto cfg = BuildSwerveConfig(false);
            const std::vector<Calibration::SwerveDatasetEntry> ds = {{m_realBundle, true}};
            const std::vector<std::string> keys = {
                "swerve.drive.coulombFrictionTorqueNm", "swerve.drive.viscousDampingNmsPerRad",
                "swerve.tire.rollingResistanceCoeff", "swerve.tire.muStatic", "swerve.tire.muKinetic"};
            m_fitReport = Calibration::StagedCalibrator::FitSwerveDriveAndTire(cfg, battery, ds, keys, m_sourceHashes);
        }
        else if (m_realBundle.testType == Calibration::LogTestType::Flywheel)
        {
            const std::string inst = ResolveMechInstanceName(sub, "shooter");
            m_fitReport = Calibration::StagedCalibrator::FitFlywheel(
                inst, BuildFlywheelParams(sub, false), battery, {m_realBundle},
                {"momentOfInertiaKgM2", "coulombFrictionTorqueNm", "viscousDampingNmsPerRad"},
                m_sourceHashes);
        }
        else if (m_realBundle.testType == Calibration::LogTestType::Arm)
        {
            const std::string inst = ResolveMechInstanceName(sub, "arm");
            m_fitReport = Calibration::StagedCalibrator::FitArm(
                inst, BuildArmParams(sub, false), battery, {m_realBundle},
                {"effectiveInertiaKgM2", "gravityTorquePeakNm", "coulombFrictionTorqueNm", "viscousDampingNmsPerRad"},
                m_sourceHashes);
        }
        else if (m_realBundle.testType == Calibration::LogTestType::Elevator)
        {
            const std::string inst = ResolveMechInstanceName(sub, "elevator");
            m_fitReport = Calibration::StagedCalibrator::FitElevator(
                inst, BuildElevatorParams(sub, false), battery, {m_realBundle},
                {"effectiveMassKg", "staticFrictionN", "viscousDampingNsPerM"},
                m_sourceHashes);
        }

        m_hasFitReport = true;
        m_draftOverlay.SetSubsystemCalibration(sub, m_fitReport.toSubsystemCalibration, m_sourceHashes);
        m_replayDirty = true;
        RunReplayNow();

        m_statusBanner = "Auto-fit converged=" + std::string(m_fitReport.converged ? "true" : "false") +
                         " in " + std::to_string(m_fitReport.iterations) + " iters. Review parameters & Export calibrated.json when ready.";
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
                return spec->priorMean;
            }
            if (subsystem == "swerve")
            {
                const auto baseCfg = BuildSwerveConfig(false);
                if (key == "swerve.steer.coulombFrictionTorqueNm") return baseCfg.steer.coulombFrictionTorque;
                if (key == "swerve.steer.viscousDampingNmsPerRad") return baseCfg.steer.viscousDamping;
                if (key == "swerve.steer.housingInertiaKgM2") return baseCfg.steer.steerHousingInertia;
                if (key == "swerve.steer.scrubEffectiveRadiusM") return baseCfg.steer.scrubEffectiveRadius;
                if (key == "swerve.steer.scrubStaticToKineticRatio") return baseCfg.steer.scrubStaticToKineticRatio;
                if (key == "swerve.drive.coulombFrictionTorqueNm") return baseCfg.drive.coulombFrictionTorque;
                if (key == "swerve.drive.viscousDampingNmsPerRad") return baseCfg.drive.viscousDamping;
                if (key == "swerve.tire.rollingResistanceCoeff") return baseCfg.tire.rollingResistance;
                if (key == "swerve.tire.muStatic") return baseCfg.tire.muStatic;
                if (key == "swerve.tire.muKinetic") return baseCfg.tire.muKinetic;
                if (key == "swerve.tire.lateralFrictionRatio") return baseCfg.tire.lateralFrictionRatio;
                return spec->priorMean;
            }
            return spec->priorMean;
        }
        return 0.0;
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
        RunReplayNow();
    }

    void CalibrationConfiguratorApp::RevertDraftToDisk()
    {
        m_draftOverlay = m_diskOverlay;
        m_hasFitReport = false;
        m_replayDirty = true;
        RunReplayNow();
        m_statusBanner = "Reverted draft parameters back to loaded overlay/baseline.";
    }

    void CalibrationConfiguratorApp::Tick(double wallDeltaS)
    {
        m_ntClient.Poll();
        std::vector<Calibration::CalibrationLogSample> drained;
        m_ntClient.DrainLiveSamples(drained);
        if (!drained.empty())
        {
            m_liveSamples.insert(m_liveSamples.end(), drained.begin(), drained.end());
            if (m_liveSamples.size() > 8000)
            {
                m_liveSamples.erase(m_liveSamples.begin(), m_liveSamples.begin() + (m_liveSamples.size() - 8000));
            }
        }

        if (m_ntClient.IsConnected() && m_ntClient.HasStatus() &&
            m_ntClient.GetLatestStatus().state == Calibration::SupervisorState::Running)
        {
            const auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration<double>(now - m_lastHeartbeatSent).count() >= 0.1)
            {
                m_ntClient.SendHeartbeat();
                m_lastHeartbeatSent = now;
            }
        }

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

        if (m_replayDirty)
        {
            RunReplayNow();
        }
    }

    void CalibrationConfiguratorApp::RenderLeftWizardPanel(float width)
    {
        ImGui::BeginChild("##LeftWizard", ImVec2(width, 0.0f), true);

        ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f), "1. ROBOT TARGET (Read-Only)");
        ImGui::SetNextItemWidth(-70.0f);
        ImGui::InputText("##RobotDir", m_robotDirBuf, sizeof(m_robotDirBuf));
        ImGui::SameLine();
        if (ImGui::Button("Load##LoadRob"))
        {
            LoadRobotDirectory(m_robotDirBuf);
        }
        if (!m_robotPresetDirs.empty() && ImGui::BeginCombo("Presets##RobPresets", m_hasRobot ? m_manifest.robotName.c_str() : "Select Robot"))
        {
            for (const auto& dir : m_robotPresetDirs)
            {
                const bool sel = (dir == std::string(m_robotDirBuf));
                if (ImGui::Selectable(dir.c_str(), sel))
                {
                    LoadRobotDirectory(dir);
                }
            }
            ImGui::EndCombo();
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
        ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.35f, 1.0f), "2. LIVE ROBOT (NT4 /BananaCal)");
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
        if (ImGui::Button(m_ntClient.IsConnected() ? "Reconnect" : "Connect"))
        {
            if (m_useTeamNumber)
            {
                m_ntClient.ConnectToTeam(static_cast<unsigned int>(std::max(0, m_teamNumber)));
            }
            else
            {
                m_ntClient.ConnectToHost(m_hostBuf, static_cast<unsigned int>(std::max(1, m_port)));
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Disconnect"))
        {
            m_ntClient.Disconnect();
        }
        ImGui::SameLine();
        ImGui::TextColored(m_ntClient.IsConnected() ? ImVec4(0.35f, 0.95f, 0.45f, 1.0f) : ImVec4(0.75f, 0.50f, 0.45f, 1.0f),
                           m_ntClient.IsConnected() ? "ONLINE" : "OFFLINE");

        if (m_ntClient.IsConnected() && ImGui::Button("Sync Actions from Robot"))
        {
            std::vector<Calibration::CalibrationActionSpec> fetched;
            std::string err;
            if (m_ntClient.RequestActionsBlocking(1200, fetched, &err) && !fetched.empty())
            {
                m_actions = std::move(fetched);
                m_selectedActionIdx = 0;
                SyncActionArgDefaults();
                m_statusBanner = "Fetched " + std::to_string(m_actions.size()) + " actions from robot.";
            }
            else
            {
                m_statusBanner = "Action fetch failed: " + err;
            }
        }

        if (!m_actions.empty())
        {
            const auto& curAct = m_actions[std::clamp(m_selectedActionIdx, 0, static_cast<int>(m_actions.size()) - 1)];
            if (ImGui::BeginCombo("Action##ActSel", curAct.displayName.c_str()))
            {
                for (int i = 0; i < static_cast<int>(m_actions.size()); ++i)
                {
                    if (ImGui::Selectable(m_actions[i].displayName.c_str(), i == m_selectedActionIdx))
                    {
                        m_selectedActionIdx = i;
                        SyncActionArgDefaults();
                        m_hasPreflight = false;
                    }
                }
                ImGui::EndCombo();
            }

            ImGui::TextWrapped("Expected Motion: %s", curAct.expectedMotionSummary.c_str());
            if (curAct.requiresWheelsOffGround)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.25f, 1.0f), "Requires Wheels Lifted Off Ground!");
            }
            for (const auto& a : curAct.args)
            {
                if (a.type == Calibration::CalibrationArgType::Double)
                {
                    float val = static_cast<float>(m_argDoubles[a.name]);
                    std::string label = a.name + " (" + a.unit + ")";
                    if (ImGui::SliderFloat(label.c_str(), &val, static_cast<float>(a.minValue), static_cast<float>(a.maxValue), "%.2f"))
                    {
                        m_argDoubles[a.name] = static_cast<double>(val);
                    }
                }
                else if (a.type == Calibration::CalibrationArgType::Bool)
                {
                    ImGui::Checkbox(a.name.c_str(), &m_argBools[a.name]);
                }
            }

            if (m_ntClient.IsConnected())
            {
                const std::string argsJson = SerializeActionArgs(curAct, m_argDoubles, m_argBools);
                if (ImGui::Button("Preflight Check"))
                {
                    std::string err;
                    m_ntClient.RunPreflightBlocking(curAct.actionId, argsJson, 1200, m_lastPreflight, &err);
                    m_hasPreflight = true;
                }
                ImGui::SameLine();
                if (ImGui::Button("Arm & Run"))
                {
                    std::string err;
                    m_liveSamples.clear();
                    if (m_ntClient.StartActionBlocking(curAct.actionId, argsJson, 1200, &err))
                    {
                        m_lastHeartbeatSent = std::chrono::steady_clock::now();
                        m_statusBanner = "Running " + curAct.actionId + " (heartbeat active)...";
                    }
                    else
                    {
                        m_statusBanner = "Start rejected: " + err;
                    }
                }
                ImGui::SameLine();
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.80f, 0.14f, 0.14f, 1.0f));
                if (ImGui::Button("ABORT"))
                {
                    std::string err;
                    m_ntClient.AbortActionBlocking(800, &err);
                    m_statusBanner = "ABORT command sent (SafeStop engaged).";
                }
                ImGui::PopStyleColor();

                if (m_hasPreflight)
                {
                    for (const auto& c : m_lastPreflight.checks)
                    {
                        ImGui::TextColored(c.passed ? ImVec4(0.35f, 0.90f, 0.45f, 1.0f) : ImVec4(0.95f, 0.35f, 0.35f, 1.0f),
                                           "  [%s] %s: %s", c.passed ? "OK" : "FAIL", c.name.c_str(), c.detail.c_str());
                    }
                }
                if (m_ntClient.HasStatus())
                {
                    const auto& st = m_ntClient.GetLatestStatus();
                    ImGui::Text("Robot State: %s  |  Samples: %llu",
                                Calibration::CalibrationProtocolCodec::SupervisorStateToString(st.state).c_str(),
                                static_cast<unsigned long long>(st.sampleCount));
                    if (st.bundleAvailable)
                    {
                        if (ImGui::Button(st.bundleAcked ? "Re-Download Verified Bundle" : "Download & Verify Bundle (ACK)"))
                        {
                            Calibration::CalibrationLogBundle dl;
                            std::string err;
                            if (m_ntClient.DownloadBundleWithRetriesBlocking(3000, 4, dl, &err))
                            {
                                LoadBundle(std::move(dl));
                                m_statusBanner = "Downloaded & SHA-256 ACK verified!";
                            }
                            else
                            {
                                m_statusBanner = "Bundle download failed: " + err;
                            }
                        }
                    }
                }
            }
        }

        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.55f, 0.90f, 0.65f, 1.0f), "3. OFFLINE LOG BUNDLES");
        ImGui::SetNextItemWidth(-70.0f);
        ImGui::InputText("##BundlePath", m_bundlePathBuf, sizeof(m_bundlePathBuf));
        ImGui::SameLine();
        if (ImGui::Button("Load##LoadBun"))
        {
            LoadBundleFile(m_bundlePathBuf);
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

        if (m_hasBundle)
        {
            if (ImGui::Checkbox("On Carpet (vs Lifted on Blocks)", &m_replayOnGround))
            {
                m_replayDirty = true;
            }
            if (ImGui::Button("Run Auto-Fit (Staged Calibrator)", ImVec2(-1.0f, 32.0f)))
            {
                RunAutoFitNow();
            }
        }

        ImGui::EndChild();
    }

    void CalibrationConfiguratorApp::RenderRightParamPanel(float width)
    {
        ImGui::BeginChild("##RightParams", ImVec2(width, 0.0f), true);

        ImGui::TextColored(ImVec4(0.95f, 0.78f, 0.30f, 1.0f), "PARAMETER EDITOR & 1 kHz REPLAY");
        if (m_hasBundle)
        {
            ImGui::Text("Test: %s  (%s)",
                        Calibration::LogBundleImporter::TestTypeToString(m_realBundle.testType).c_str(),
                        GuessSubsystemForBundle(m_realBundle).c_str());
        }

        if (ImGui::Button("Revert Draft"))
        {
            RevertDraftToDisk();
        }
        ImGui::SameLine();
        if (ImGui::Button("Export calibrated.json"))
        {
            std::string err;
            if (m_draftOverlay.SaveToFile(m_exportPathBuf, &err))
            {
                m_statusBanner = "Exported draft calibrated.json to " + std::string(m_exportPathBuf);
            }
            else
            {
                m_statusBanner = "Export failed: " + err;
            }
        }
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::InputText("##ExportPath", m_exportPathBuf, sizeof(m_exportPathBuf));

        ImGui::Separator();
        if (m_hasFitReport)
        {
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.55f, 1.0f), "Auto-Fit Report (iters=%d, cond=%.1f)",
                               m_fitReport.iterations, m_fitReport.conditionNumber);
            for (const auto& w : m_fitReport.warnings)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "  ! %s", w.c_str());
            }
        }

        const auto& allSpecs = Calibration::CalibrationParameterRegistry::GetAllSpecs();
        const std::string activeSub = m_hasBundle ? GuessSubsystemForBundle(m_realBundle) : "";

        struct GroupMapping
        {
            const char* label;
            const char* specSub;
            const char* overlaySub;
        };
        const GroupMapping groups[] = {
            {"electrical", "electrical", "electrical"},
            {"swerve", "swerve", "swerve"},
            {"mechanisms.shooter (flywheel)", "mechanisms.flywheel", "mechanisms.shooter"},
            {"mechanisms.arm", "mechanisms.arm", "mechanisms.arm"},
            {"mechanisms.elevator", "mechanisms.elevator", "mechanisms.elevator"}
        };

        for (const auto& gm : groups)
        {
            const bool openDefault = (gm.overlaySub == activeSub);
            if (ImGui::CollapsingHeader(gm.label, openDefault ? ImGuiTreeNodeFlags_DefaultOpen : 0))
            {
                for (const auto& spec : allSpecs)
                {
                    if (spec.subsystem != gm.specSub || !spec.fittable)
                    {
                        continue;
                    }

                    const std::string concreteKey = ConcreteKeyForGroup(spec.canonicalKey, gm.overlaySub);
                    const double priorSI = GetPriorSI(gm.overlaySub, concreteKey);
                    double curSI = priorSI;
                    double sigmaSI = 0.0;
                    const bool hasOverride = m_draftOverlay.TryGetValidSI(gm.overlaySub, concreteKey, m_sourceHashes, curSI, true);
                    if (hasOverride)
                    {
                        auto sIt = m_draftOverlay.subsystems.find(gm.overlaySub);
                        if (sIt != m_draftOverlay.subsystems.end())
                        {
                            auto pIt = sIt->second.parameters.find(concreteKey);
                            if (pIt != sIt->second.parameters.end()) sigmaSI = pIt->second.sigma;
                        }
                    }

                    ImGui::PushID(concreteKey.c_str());
                    ImGui::Text("%s (%s)", concreteKey.c_str(), spec.unit.c_str());
                    float fVal = static_cast<float>(curSI);
                    const float speed = std::max(1e-5f, static_cast<float>(spec.maxBound - spec.minBound) * 0.002f);
                    ImGui::SetNextItemWidth(-70.0f);
                    if (ImGui::DragFloat("##val", &fVal, speed, static_cast<float>(spec.minBound), static_cast<float>(spec.maxBound), "%.5g"))
                    {
                        SetDraftParamSI(gm.overlaySub, concreteKey, static_cast<double>(fVal));
                    }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Prior"))
                    {
                        SetDraftParamSI(gm.overlaySub, concreteKey, priorSI);
                    }
                    if (sigmaSI > 0.0)
                    {
                        ImGui::TextDisabled("  prior=%.4g  fit_sigma=+-%.3g", priorSI, sigmaSI);
                    }
                    else
                    {
                        ImGui::TextDisabled("  prior=%.4g%s", priorSI, hasOverride ? " (draft edited)" : "");
                    }
                    ImGui::PopID();
                }
            }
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
            if (!m_liveSamples.empty() && m_ntClient.HasStatus() &&
                m_ntClient.GetLatestStatus().state == Calibration::SupervisorState::Running)
            {
                m_plotPanels.RenderLiveTelemetryPlots(m_liveSamples);
            }
            else
            {
                m_plotPanels.RenderComparisonPlots(
                    m_realBundle,
                    m_hasBundle ? &m_simBundle : nullptr,
                    m_hasBundle ? &m_fullRms : nullptr,
                    m_hasBundle ? &m_holdoutRms : nullptr,
                    m_currentTimeS,
                    m_selectedModule);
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
                m_selectedModule);
        }

        ImGui::EndChild();
    }

    void CalibrationConfiguratorApp::RenderUI()
    {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(vp->WorkPos);
        ImGui::SetNextWindowSize(vp->WorkSize);
        constexpr ImGuiWindowFlags rootFlags =
            ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
            ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoBringToFrontOnFocus;

        if (ImGui::Begin("##CalibrationConfiguratorRoot", nullptr, rootFlags))
        {
            ImGui::TextColored(ImVec4(0.95f, 0.85f, 0.30f, 1.0f), "FRC BananaSim Calibration Configurator");
            ImGui::SameLine();
            ImGui::TextDisabled(" | %s", m_statusBanner.c_str());
            ImGui::Separator();

            const float availW = ImGui::GetContentRegionAvail().x;
            const float leftW = std::clamp(availW * 0.21f, 270.0f, 360.0f);
            const float rightW = std::clamp(availW * 0.23f, 290.0f, 390.0f);
            const float centerW = std::max(360.0f, availW - leftW - rightW - 12.0f);

            RenderLeftWizardPanel(leftW);
            ImGui::SameLine();
            ImGui::BeginChild("##CenterWrap", ImVec2(centerW, 0.0f), false);
            RenderCenterCompareArea();
            ImGui::EndChild();
            ImGui::SameLine();
            RenderRightParamPanel(rightW);
        }
        ImGui::End();
    }
}
