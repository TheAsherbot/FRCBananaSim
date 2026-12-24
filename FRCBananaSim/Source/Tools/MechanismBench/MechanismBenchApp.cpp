/**
 * @file MechanismBenchApp.cpp
 * @brief Top-level application state and orchestration for MechanismBench.
 */

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <commdlg.h>
#include <shlobj.h>
#endif

#include "Tools/MechanismBench/MechanismBenchApp.h"

#include "Core/ECS/Components/HierarchyComponent.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/JointComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Renderer/Components/MeshComponent.h"
#include "Robot/LinkFrame.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/DifferentialComponent.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Utils/DebugDraw.h"
#include "Utils/Log.h"

#include <GLFW/glfw3.h>
#include <imgui/imgui.h>

#include <algorithm>
#include <cmath>
#include <system_error>

namespace FRCBananaSim::Tools::MechanismBench
{
    namespace
    {
#ifdef _WIN32
        std::string Win32BrowseFolder(const char* title, const std::string& initialDir)
        {
            std::string result;
            BROWSEINFOA bi{};
            bi.lpszTitle = title;
            bi.ulFlags = BIF_RETURNONLYFSDIRS | BIF_NEWDIALOGSTYLE;
            if (!initialDir.empty() && std::filesystem::exists(initialDir))
            {
                bi.lpfn = [](HWND hwnd, UINT msg, LPARAM, LPARAM data) -> int {
                    if (msg == BFFM_INITIALIZED && data)
                        SendMessageA(hwnd, BFFM_SETSELECTIONA, TRUE, data);
                    return 0;
                };
                bi.lParam = reinterpret_cast<LPARAM>(initialDir.c_str());
            }
            if (LPITEMIDLIST pidl = SHBrowseForFolderA(&bi))
            {
                char buf[MAX_PATH] = {};
                if (SHGetPathFromIDListA(pidl, buf)) result = buf;
                CoTaskMemFree(pidl);
            }
            return result;
        }

        std::string Win32FileDialog(bool save, const char* filter, const char* defExt, const char* title)
        {
            char buf[MAX_PATH] = {};
            OPENFILENAMEA ofn{};
            ofn.lStructSize = sizeof(ofn);
            ofn.lpstrFilter = filter;
            ofn.lpstrFile = buf;
            ofn.nMaxFile = MAX_PATH;
            ofn.lpstrDefExt = defExt;
            ofn.lpstrTitle = title;
            ofn.Flags = OFN_NOCHANGEDIR | (save ? OFN_OVERWRITEPROMPT : (OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST));
            const BOOL ok = save ? GetSaveFileNameA(&ofn) : GetOpenFileNameA(&ofn);
            return ok ? std::string(buf) : std::string();
        }
#endif

        glm::quat EulerDegToQuat(const glm::vec3& yprDeg)
        {
            const glm::quat qY = glm::angleAxis(glm::radians(yprDeg.x), glm::vec3(0.0f, 1.0f, 0.0f));
            const glm::quat qP = glm::angleAxis(glm::radians(yprDeg.y), glm::vec3(1.0f, 0.0f, 0.0f));
            const glm::quat qR = glm::angleAxis(glm::radians(yprDeg.z), glm::vec3(0.0f, 0.0f, 1.0f));
            return qY * qP * qR;
        }
    }

    MechanismBenchApp::MechanismBenchApp()
    {
        piecePool_.resize(kMaxPieces);
    }

    MechanismBenchApp::~MechanismBenchApp()
    {
        Shutdown();
    }

    bool MechanismBenchApp::Initialize(
        Core::ECS::Core::Scene& scene,
        Physics::JoltContext& jolt,
        const Session::RobotSelection& initialSelection,
        const std::string& presetPath)
    {
        scene_ = &scene;
        jolt_ = &jolt;

        RefreshAvailableRobots();
        CreateOrDestroyGround();

        wsServer_ = std::make_unique<Bridge::HALSimWebSocketServer>();
        sharedBridge_ = std::make_unique<Bridge::SharedMemoryBridge>();
        wsServer_->Start();
        sharedBridge_->Start();

        if (!presetPath.empty())
        {
            BenchPreset preset;
            std::string err;
            if (LoadBenchPreset(presetPath, preset, err))
            {
                return ApplyBenchPreset(preset);
            }
            loadStatus_ = "Preset load failed: " + err;
        }

        if (initialSelection.ok)
        {
            return LoadRobotFromPaths(initialSelection.paths);
        }

        if (!availableRobots_.empty())
        {
            return LoadRobotFolder(availableRobots_.front().second);
        }

        loadStatus_ = initialSelection.error.empty()
            ? "Select or browse to a robot CAD folder to begin."
            : initialSelection.error;
        return true;
    }

    void MechanismBenchApp::Shutdown()
    {
        ClearAllPieces();
        if (wsServer_) { wsServer_->Stop(); wsServer_.reset(); }
        if (sharedBridge_) { sharedBridge_->Stop(); sharedBridge_.reset(); }

        if (scene_)
        {
            for (auto vis : visualSets_.allEntities)
            {
                if (scene_->IsEntityValid(vis)) scene_->DestroyEntity(vis);
            }
            visualSets_ = Renderer::RobotVisualSets{};
            rollerVisuals_.clear();
            Robot::RobotAssembler::TeardownRobot(assembledRobot_);
            if (groundEntity_ != Core::ECS::Core::invalidEntity && scene_->IsEntityValid(groundEntity_))
            {
                if (jolt_ && jolt_->IsInitialized())
                {
                    if (auto* rb = scene_->GetComponent<Physics::Components::RigidBodyComponent>(groundEntity_))
                    {
                        if (rb->isCreated && !rb->bodyID.IsInvalid())
                        {
                            auto& bi = jolt_->GetPhysicsSystem().GetBodyInterface();
                            if (bi.IsAdded(rb->bodyID)) bi.RemoveBody(rb->bodyID);
                            bi.DestroyBody(rb->bodyID);
                        }
                    }
                }
                scene_->DestroyEntity(groundEntity_);
            }
            groundEntity_ = Core::ECS::Core::invalidEntity;
            scene_ = nullptr;
        }
    }

    void MechanismBenchApp::RefreshAvailableRobots()
    {
        namespace fs = std::filesystem;
        availableRobots_.clear();
        const fs::path resDir = Session::Detail::FindResourcesDir();
        if (resDir.empty()) return;
        const fs::path robotsDir = resDir / "Robots";
        std::error_code ec;
        if (!fs::is_directory(robotsDir, ec)) return;
        for (const auto& entry : fs::directory_iterator(robotsDir, ec))
        {
            if (!entry.is_directory()) continue;
            if (fs::is_regular_file(entry.path() / "manifest.json", ec))
            {
                availableRobots_.push_back({ entry.path().filename().string(), entry.path().string() });
            }
        }
        std::sort(availableRobots_.begin(), availableRobots_.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
    }

    void MechanismBenchApp::CreateOrDestroyGround()
    {
        if (!scene_) return;
        if (carpetFloorEnabled_)
        {
            if (groundEntity_ == Core::ECS::Core::invalidEntity || !scene_->IsEntityValid(groundEntity_))
            {
                groundEntity_ = Session::CreateFieldGround(
                    *scene_,
                    glm::vec3(0.0f, 0.0f, 0.0f),
                    glm::vec2(12.0f, 12.0f),
                    glm::vec3(0.18f, 0.21f, 0.24f),
                    true);
            }
        }
        else if (groundEntity_ != Core::ECS::Core::invalidEntity)
        {
            if (scene_->IsEntityValid(groundEntity_))
            {
                if (jolt_ && jolt_->IsInitialized())
                {
                    if (auto* rb = scene_->GetComponent<Physics::Components::RigidBodyComponent>(groundEntity_))
                    {
                        if (!rb->bodyID.IsInvalid())
                        {
                            auto& bi = jolt_->GetPhysicsSystem().GetBodyInterface();
                            if (bi.IsAdded(rb->bodyID)) bi.RemoveBody(rb->bodyID);
                            bi.DestroyBody(rb->bodyID);
                        }
                    }
                }
                scene_->DestroyEntity(groundEntity_);
            }
            groundEntity_ = Core::ECS::Core::invalidEntity;
        }
    }

    bool MechanismBenchApp::LoadRobotFolder(const std::string& folderPath)
    {
        namespace fs = std::filesystem;
        const fs::path dir(folderPath);
        const fs::path resDir = Session::Detail::FindResourcesDir();
        Session::RobotPaths paths = Session::Detail::PathsForRobotDir(dir, resDir, "");
        return LoadRobotFromPaths(paths);
    }

    bool MechanismBenchApp::LoadRobotFromPaths(const Session::RobotPaths& paths)
    {
        namespace fs = std::filesystem;
        manifestPath_ = paths.manifestPath;
        sidecarPath_ = paths.sidecarPath;
        materialsPath_ = paths.materialsPath;
        currentRobotDir_ = fs::path(manifestPath_).parent_path().string();

        const fs::path calCandidate = fs::path(currentRobotDir_) / "calibrated.json";
        std::error_code ec;
        calibratedPath_ = fs::is_regular_file(calCandidate, ec) ? calCandidate.string() : "";

        Robot::Schema::RobotSchemaLoader loader;
        if (!loader.LoadManifestFromFile(manifestPath_))
        {
            loadStatus_ = "Failed to load manifest.json";
            return false;
        }

        const bool hasSidecarFile = !sidecarPath_.empty() && fs::is_regular_file(sidecarPath_, ec);
        if (hasSidecarFile)
        {
            if (!loader.LoadSidecarFromFile(sidecarPath_))
            {
                loadStatus_ = "Failed to parse sidecar.json — click 'Launch SidecarConfigurator' to fix or recreate.";
                fullManifest_ = loader.GetManifest();
                fullSidecar_ = Robot::Schema::RobotSidecar{};
                hasLastSidecarWriteTime_ = false;
                return false;
            }
            lastSidecarWriteTime_ = fs::last_write_time(sidecarPath_, ec);
            hasLastSidecarWriteTime_ = !ec;
        }
        else
        {
            fullManifest_ = loader.GetManifest();
            fullSidecar_ = Robot::Schema::RobotSidecar{};
            hasLastSidecarWriteTime_ = false;
            loadStatus_ = "No sidecar.json found in folder. Click 'Launch SidecarConfigurator' to create a Mechanism-Only sidecar.";
            return RebuildIsolatedRig();
        }

        if (!materialsPath_.empty())
        {
            loader.LoadMaterialsFromFile(materialsPath_);
        }
        if (!calibratedPath_.empty())
        {
            loader.LoadRobot(manifestPath_, sidecarPath_, materialsPath_, calibratedPath_);
        }

        fullManifest_ = loader.GetManifest();
        fullSidecar_ = loader.GetSidecar();
        materials_ = loader.GetMaterials();
        calibrationOverlay_ = loader.GetCalibrationOverlay();
        baseSourceHashes_ = loader.GetBaseSourceHashes();

        // Preserve valid previously selected mechanisms; otherwise default to first mechanism
        std::vector<std::string> validSelected;
        for (const auto& name : isolationOptions_.selectedMechanisms)
        {
            if (fullSidecar_.FindMechanism(name)) validSelected.push_back(name);
        }
        if (validSelected.empty() && !fullSidecar_.mechanisms.empty())
        {
            validSelected.push_back(fullSidecar_.mechanisms.front().name);
        }
        isolationOptions_.selectedMechanisms = std::move(validSelected);

        if (!RebuildIsolatedRig())
        {
            return false;
        }

        loadStatus_ = "Loaded " + fullManifest_.robotName + " (" +
            std::to_string(fullSidecar_.mechanisms.size()) + " mechanism(s) in sidecar).";
        return true;
    }

    bool MechanismBenchApp::RebuildIsolatedRig()
    {
        if (!scene_ || !jolt_) return false;

        for (auto vis : visualSets_.allEntities)
        {
            if (scene_->IsEntityValid(vis)) scene_->DestroyEntity(vis);
        }
        visualSets_ = Renderer::RobotVisualSets{};
        rollerVisuals_.clear();
        Robot::RobotAssembler::TeardownRobot(assembledRobot_);
        telemetryPanel_.Clear();

        if (fullSidecar_.mechanisms.empty())
        {
            isolationReport_ = Robot::MechanismIsolationReport{};
            return true;
        }

        if (!Robot::BuildIsolatedManifestAndSidecar(
                fullManifest_, fullSidecar_, isolationOptions_,
                isolatedManifest_, isolatedSidecar_, isolationReport_))
        {
            loadStatus_ = isolationReport_.errorMessage;
            return false;
        }

        Robot::AssembleOptions asmOpts;
        asmOpts.pinRootKinematic = pinBaseRigidly_;
        asmOpts.disableSwerve = true;

        const Calibration::CalibrationOverlay* calPtr =
            calibrationOverlay_.IsEmpty() ? nullptr : &calibrationOverlay_;

        Robot::RobotAssembler assembler(*scene_, jolt_);
        assembledRobot_ = assembler.Assemble(
            isolatedManifest_,
            isolatedSidecar_,
            materials_,
            mountOffsetEngine_,
            EulerDegToQuat(mountTiltDeg_),
            calPtr,
            &baseSourceHashes_,
            nullptr,
            0,
            nullptr,
            asmOpts);

        if (!assembledRobot_.isSuccess)
        {
            loadStatus_ = "Assembly failed: " + assembledRobot_.errorMessage;
            return false;
        }

        manualInputs_ = Control::SimInputs{};
        transportInputs_ = Control::SimInputs{};
        robotOutputs_ = Control::SimOutputs{};
        if (assembledRobot_.dispatcher)
        {
            assembledRobot_.dispatcher->SeedInputLimits(manualInputs_);
            assembledRobot_.dispatcher->SeedInputLimits(transportInputs_);
            if (wsServer_) wsServer_->SetDispatcher(assembledRobot_.dispatcher);
            if (sharedBridge_) sharedBridge_->SetDispatcher(assembledRobot_.dispatcher);
        }
        if (assembledRobot_.electricalSystem) assembledRobot_.electricalSystem->SetOutputs(&robotOutputs_);
        if (assembledRobot_.sensorSystem) assembledRobot_.sensorSystem->SetOutputs(&robotOutputs_);

        // Re-register any existing active game pieces with the new PhysicsSystem
        std::vector<Core::ECS::Core::Entity> activePieces;
        for (const auto& p : piecePool_)
        {
            if (p.active && scene_->IsEntityValid(p.entity))
            {
                activePieces.push_back(p.entity);
            }
        }
        if (!activePieces.empty() && assembledRobot_.physicsSystem)
        {
            assembledRobot_.physicsSystem->RegisterExternalEntities(activePieces);
        }

        Renderer::BuildAutoVisualsForRobot(
            *scene_,
            assembledRobot_,
            std::filesystem::path(currentRobotDir_),
            hideSolidMeshes_,
            showGlbMeshes_,
            isolationOptions_.includeBumpers,
            visualSets_,
            rollerVisuals_,
            true);

        controlPanel_.RebuildControls(*scene_, assembledRobot_, isolatedSidecar_, manualInputs_);
        return true;
    }

    void MechanismBenchApp::SpawnFromConfig(const SpawnerConfig& spawner)
    {
        if (!scene_ || !assembledRobot_.isSuccess) return;

        auto& rec = piecePool_[nextPieceIdx_];
        nextPieceIdx_ = (nextPieceIdx_ + 1) % kMaxPieces;
        DestroyPieceEntity(rec.entity);

        const glm::vec3 vel = spawner.ComputeLaunchVelocity();
        const glm::quat rot = spawner.ComputeLaunchRotation();
        const glm::vec3 angVel = spawner.ComputeLaunchAngularVelocity();
        const Session::BallParams params = spawner.piece.ToBallParams(
            spawner.EffectiveGravityFactor(),
            spawner.aerodynamicsEnabled,
            rot,
            angVel);

        rec.entity = Session::SpawnGamePieceBall(
            *scene_, assembledRobot_, spawner.positionEngine, vel, params, true);
        rec.active = (rec.entity != Core::ECS::Core::invalidEntity);
        rec.name = spawner.piece.name;
        rec.spawnPos = spawner.positionEngine;
        rec.wasLaunched = false;
        rec.hasHitGround = false;
        rec.exitSpeedMps = glm::length(vel);
        rec.exitElevDeg = 0.0;
        rec.exitAzimDeg = 0.0;
        rec.trail.clear();
        if (rec.active) rec.trail.push_back(spawner.positionEngine);
    }

    void MechanismBenchApp::DestroyPieceEntity(Core::ECS::Core::Entity& entity)
    {
        if (!scene_ || entity == Core::ECS::Core::invalidEntity) return;
        if (scene_->IsEntityValid(entity))
        {
            if (auto* hc = scene_->GetComponent<Core::ECS::Components::HierarchyComponent>(entity))
            {
                for (auto child : hc->children)
                {
                    if (scene_->IsEntityValid(child)) scene_->DestroyEntity(child);
                }
            }
            if (assembledRobot_.physicsSystem)
            {
                assembledRobot_.physicsSystem->DestroyBody(entity);
            }
            else if (jolt_ && jolt_->IsInitialized())
            {
                if (auto* rb = scene_->GetComponent<Physics::Components::RigidBodyComponent>(entity))
                {
                    if (rb->isCreated && !rb->bodyID.IsInvalid())
                    {
                        auto& bi = jolt_->GetPhysicsSystem().GetBodyInterface();
                        if (bi.IsAdded(rb->bodyID)) bi.RemoveBody(rb->bodyID);
                        bi.DestroyBody(rb->bodyID);
                    }
                }
            }
            scene_->DestroyEntity(entity);
        }
        entity = Core::ECS::Core::invalidEntity;
    }

    void MechanismBenchApp::ClearAllPieces()
    {
        for (auto& p : piecePool_)
        {
            DestroyPieceEntity(p.entity);
            p.active = false;
            p.trail.clear();
        }
        nextPieceIdx_ = 0;
    }

    void MechanismBenchApp::UpdateMountPose()
    {
        if (!scene_ || assembledRobot_.chassisEntity == Core::ECS::Core::invalidEntity) return;
        if (!pinBaseRigidly_) return;
        if (auto* tc = scene_->GetComponent<Core::ECS::Components::TransformComponent>(assembledRobot_.chassisEntity))
        {
            tc->position = mountOffsetEngine_;
            tc->rotation = EulerDegToQuat(mountTiltDeg_);
        }
    }

    void MechanismBenchApp::UpdateSidecarWatcher(double dt)
    {
        if (!autoReloadSidecar_ || sidecarPath_.empty()) return;
        watcherAccumS_ += dt;
        if (watcherAccumS_ < 0.5) return;
        watcherAccumS_ = 0.0;

        std::error_code ec;
        if (!std::filesystem::is_regular_file(sidecarPath_, ec)) return;
        const auto mtime = std::filesystem::last_write_time(sidecarPath_, ec);
        if (ec) return;
        if (!hasLastSidecarWriteTime_ || mtime != lastSidecarWriteTime_)
        {
            lastSidecarWriteTime_ = mtime;
            hasLastSidecarWriteTime_ = true;
            LoadRobotFromPaths({ manifestPath_, sidecarPath_, materialsPath_, std::filesystem::path(currentRobotDir_).filename().string() });
        }
    }

    void MechanismBenchApp::UpdateSpawnedPieces(double dt)
    {
        (void)dt;
        if (!scene_) return;
        for (auto& p : piecePool_)
        {
            if (!p.active || !scene_->IsEntityValid(p.entity)) continue;
            auto* tc = scene_->GetComponent<Core::ECS::Components::TransformComponent>(p.entity);
            auto* gp = scene_->GetComponent<Interaction::Components::GamePieceComponent>(p.entity);
            if (!tc || !gp) continue;

            if (p.trail.empty() || glm::distance(p.trail.back(), tc->position) > 0.025f)
            {
                p.trail.push_back(tc->position);
                if (p.trail.size() > 160) p.trail.erase(p.trail.begin());
            }

            if (gp->state == Interaction::Components::GamePieceState::Launched && !p.wasLaunched)
            {
                p.wasLaunched = true;
                const glm::vec3 v = gp->linearVelocity;
                p.exitSpeedMps = glm::length(v);
                const float horiz = std::hypot(v.x, v.z);
                p.exitElevDeg = glm::degrees(std::atan2(v.y, horiz));
                p.exitAzimDeg = glm::degrees(std::atan2(v.x, v.z));
            }

            const float restH = 0.5f * static_cast<float>(std::max(0.02, gp->spec.thicknessM));
            if (p.wasLaunched && !p.hasHitGround && tc->position.y <= restH + 0.03f && gp->linearVelocity.y <= 0.05f)
            {
                p.hasHitGround = true;
                BenchShotRecord shot;
                shot.pieceName = p.name;
                shot.exitSpeedMps = p.exitSpeedMps;
                shot.exitElevDeg = p.exitElevDeg;
                shot.exitAzimDeg = p.exitAzimDeg;
                shot.landingPos = tc->position;
                shot.carryDistanceM = std::hypot(tc->position.x - p.spawnPos.x, tc->position.z - p.spawnPos.z);
                telemetryPanel_.RecordShot(shot);
            }
        }
    }

    void MechanismBenchApp::UpdateRollerVisuals(double dt)
    {
        if (!scene_) return;
        for (const auto& rv : rollerVisuals_)
        {
            if (rv.visualEntity == Core::ECS::Core::invalidEntity || rv.driverEntity == Core::ECS::Core::invalidEntity)
                continue;
            double omega = 0.0;
            if (const auto* fw = scene_->GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(rv.driverEntity))
                omega = fw->angularVelocityRadPerSec;
            else if (const auto* arm = scene_->GetComponent<Robot::Mechanisms::Components::ArmComponent>(rv.driverEntity))
                omega = arm->currentVelocityRadPerSec;

            if (std::abs(omega) < 1e-4) continue;
            if (auto* tc = scene_->GetComponent<Core::ECS::Components::TransformComponent>(rv.visualEntity))
            {
                const float sign = rv.inverted ? -1.0f : 1.0f;
                const float dAngle = static_cast<float>(omega * rv.speedRatio * dt) * sign;
                tc->rotation = tc->rotation * glm::angleAxis(dAngle, rv.spinAxisLocal);
            }
        }
    }

    void MechanismBenchApp::ResetMechanismPoses()
    {
        if (!scene_) return;
        for (const auto& [name, ent] : assembledRobot_.mechanismEntities)
        {
            (void)name;
            if (auto* arm = scene_->GetComponent<Robot::Mechanisms::Components::ArmComponent>(ent))
            {
                arm->plantState = {};
                arm->currentAngleRad = 0.0;
                arm->currentVelocityRadPerSec = 0.0;
            }
            if (auto* elev = scene_->GetComponent<Robot::Mechanisms::Components::ElevatorComponent>(ent))
            {
                elev->plantState = {};
                elev->plantState.positionM = elev->minHeightM;
                elev->totalCarriageHeightM = elev->minHeightM;
                elev->totalCarriageVelocityMps = 0.0;
            }
            if (auto* fw = scene_->GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(ent))
            {
                fw->angularVelocityRadPerSec = 0.0;
                fw->angularVelocityRpm = 0.0;
            }
            if (auto* diff = scene_->GetComponent<Robot::Mechanisms::Components::DifferentialComponent>(ent))
            {
                diff->plantState = {};
                diff->jointPositionsRad = { 0.0, 0.0 };
                diff->jointVelocitiesRadS = { 0.0, 0.0 };
            }
        }
    }

    void MechanismBenchApp::LaunchExternalSidecarConfigurator()
    {
#ifdef _WIN32
        namespace fs = std::filesystem;
        char selfPath[MAX_PATH] = {};
        GetModuleFileNameA(nullptr, selfPath, MAX_PATH);
        fs::path exeDir = fs::path(selfPath).parent_path();
        fs::path cfgExe = exeDir / "SidecarConfigurator.exe";
        if (!fs::exists(cfgExe))
        {
            cfgExe = "SidecarConfigurator.exe";
        }

        std::string cmdLine = "\"" + cfgExe.string() + "\"";
        if (!currentRobotDir_.empty())
        {
            cmdLine += " --folder \"" + currentRobotDir_ + "\"";
        }
        std::error_code ec;
        if (sidecarPath_.empty() || !fs::is_regular_file(sidecarPath_, ec))
        {
            cmdLine += " --no-swerve";
        }

        STARTUPINFOA si{};
        si.cb = sizeof(si);
        PROCESS_INFORMATION pi{};
        std::string mutableCmd = cmdLine;
        if (CreateProcessA(
                nullptr,
                mutableCmd.data(),
                nullptr,
                nullptr,
                FALSE,
                0,
                nullptr,
                nullptr,
                &si,
                &pi))
        {
            CloseHandle(pi.hThread);
            CloseHandle(pi.hProcess);
            loadStatus_ = "Launched SidecarConfigurator (auto-reload active on save).";
        }
        else
        {
            loadStatus_ = "Failed to launch SidecarConfigurator.exe (build it alongside MechanismBench).";
        }
#else
        loadStatus_ = "External launch is supported on Windows builds.";
#endif
    }

    void MechanismBenchApp::FixedUpdate(double dt)
    {
        if (!scene_) return;
        simTimeS_ += dt;

        UpdateSidecarWatcher(dt);

        if (assembledRobot_.isSuccess)
        {
            spawnerPanel_.UpdateTimers(dt, [this](const SpawnerConfig& sp) { SpawnFromConfig(sp); });
            UpdateMountPose();

            if (wsServer_ && transportState_.active == Session::ActiveTransport::WebSocket)
            {
                wsServer_->SetDriverStation(wsDsEnabled_, wsDsAuto_);
            }
            if (sharedBridge_)
            {
                transportState_ = Session::PollTransports(transportSession_, *sharedBridge_, wsServer_.get(), transportInputs_);
            }

            if (!transportState_.Connected())
            {
                manualInputs_.robotEnabled = manualEnabled_;
                manualInputs_.isAutonomous = manualAutonomous_;
                controlPanel_.ApplyManualInputs(simTimeS_, assembledRobot_, manualInputs_);
            }

            const Control::SimInputs& activeInputs = transportState_.Connected() ? transportInputs_ : manualInputs_;
            const Control::SimInputs effective = Session::ApplyEnableGate(activeInputs);

            if (assembledRobot_.dispatcher)
            {
                assembledRobot_.dispatcher->SeedInputLimits(const_cast<Control::SimInputs&>(effective));
            }

            // 1 kHz plant substeps (5x per 200 Hz outer tick)
            for (int sub = 0; sub < Session::kPlantSubstepsPerOuterStep; ++sub)
            {
                Control::SimInputs stepInputs = effective;
                const bool runJolt = (sub == Session::kPlantSubstepsPerOuterStep - 1);
                const double rollerDt = runJolt ? dt : 0.0;

                if (assembledRobot_.dispatcher)
                    assembledRobot_.dispatcher->StepClosedLoopControllers(stepInputs, robotOutputs_, Session::kPlantStepDt);
                Robot::RobotAssembler::ApplyInputs(assembledRobot_, stepInputs, *scene_);
                Robot::RobotAssembler::StepPrePhysicsPipeline(assembledRobot_, Session::kPlantStepDt, rollerDt);
                if (runJolt && assembledRobot_.physicsSystem)
                {
                    assembledRobot_.physicsSystem->FixedUpdate(dt);
                }
                if (runJolt && assembledRobot_.flightAerodynamicsSystem)
                {
                    assembledRobot_.flightAerodynamicsSystem->FixedUpdate(dt);
                }
                Robot::RobotAssembler::StepPostPhysicsPipeline(assembledRobot_, Session::kPlantStepDt, runJolt);
                Robot::RobotAssembler::AssembleOutputs(assembledRobot_, robotOutputs_);
            }

            Session::SendTransportOutputs(transportState_, *sharedBridge_, wsServer_.get(), robotOutputs_);
            UpdateRollerVisuals(dt);
            UpdateSpawnedPieces(dt);
            telemetryPanel_.Sample(simTimeS_, *scene_, assembledRobot_, controlPanel_.Entries(), robotOutputs_);
        }
    }

    void MechanismBenchApp::RenderUpdate(const Renderer::Camera& camera, GLFWwindow* window, double dt)
    {
        (void)dt;
        if (!scene_) return;

        spawnerPanel_.HandleViewportPlacement(camera, window, jolt_);

        const ImGuiIO& io = ImGui::GetIO();
        const bool spaceDown = window && !io.WantCaptureKeyboard &&
                               (glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS);
        if (spaceDown && !prevSpaceDown_)
        {
            SpawnFromConfig(spawnerPanel_.ActiveSpawner());
        }
        prevSpaceDown_ = spaceDown;

        Renderer::ApplyRobotVisualVisibility(
            *scene_,
            visualSets_,
            hideSolidMeshes_,
            showGlbMeshes_,
            isolationOptions_.includeBumpers);
    }

    void MechanismBenchApp::RenderDebugVisuals()
    {
        spawnerPanel_.RenderDebugVisuals();
        if (!scene_) return;

        if (showPhysicsColliders_)
        {
            auto entities = scene_->Query<Physics::Components::ColliderComponent>();
            for (auto ent : entities)
            {
                auto* col = scene_->GetComponent<Physics::Components::ColliderComponent>(ent);
                if (!col || col->isGround) continue;
                const auto* piece = scene_->GetComponent<Interaction::Components::GamePieceComponent>(ent);
                const auto pose = Robot::LinkFrame::GetWorld(*scene_, ent, jolt_);

                auto drawShape = [&](Physics::Components::ColliderShape shape,
                                     const glm::vec3& halfExt, float radius, float halfH,
                                     const glm::vec3& offset, const glm::quat& localRot,
                                     const std::vector<glm::vec3>& hullPts,
                                     float arcR, float arcSweep, float arcStart, float arcW, float arcThick, const glm::vec3& arcAx)
                {
                    const glm::vec3 center = pose.position + pose.rotation * offset;
                    const glm::quat rot = pose.rotation * localRot;
                    const glm::vec3 c = piece ? glm::vec3(1.0f, 0.72f, 0.12f) : glm::vec3(0.25f, 0.85f, 0.95f);
                    if (shape == Physics::Components::ColliderShape::Box)
                        Utils::DebugDraw::OrientedBox(center, rot, halfExt, c);
                    else if (shape == Physics::Components::ColliderShape::Sphere)
                        Utils::DebugDraw::Sphere(center, radius, c, 16, true);
                    else if (shape == Physics::Components::ColliderShape::Cylinder || shape == Physics::Components::ColliderShape::Capsule)
                        Utils::DebugDraw::Cylinder(center, rot, radius, halfH, c, 16, true);
                    else if (shape == Physics::Components::ColliderShape::ConvexHull && !hullPts.empty())
                        Utils::DebugDraw::ConvexHull(center, rot, hullPts, c, true);
                    else if (shape == Physics::Components::ColliderShape::ArcRamp && arcR > 1e-4f)
                        Utils::DebugDraw::ArcRamp(center, rot, arcR, arcSweep, arcStart, arcW, arcThick, arcAx, c, 16, true);
                };

                drawShape(col->shape, col->boxHalfExtents, col->radius, col->halfHeight, col->localOffset, col->localRotation,
                    col->hullPoints, col->arcRadius, col->arcSweepAngleDeg, col->arcStartAngleDeg, col->arcWidth, col->arcThickness, col->arcAxis);
                for (const auto& sub : col->subColliders)
                {
                    drawShape(sub.shape, sub.boxHalfExtents, sub.radius, sub.halfHeight, sub.localOffset, sub.localRotation,
                        sub.hullPoints, sub.arcRadius, sub.arcSweepAngleDeg, sub.arcStartAngleDeg, sub.arcWidth, sub.arcThickness, sub.arcAxis);
                }
            }
        }

        if (showActiveRollers_)
        {
            auto rEntities = scene_->Query<Robot::Mechanisms::Components::RollerComponent>();
            for (auto rEnt : rEntities)
            {
                const auto* roller = scene_->GetComponent<Robot::Mechanisms::Components::RollerComponent>(rEnt);
                if (!roller) continue;
                const auto parentLink = roller->linkEntity != Core::ECS::Core::invalidEntity
                    ? roller->linkEntity
                    : assembledRobot_.chassisEntity;
                const auto rollerPose = Robot::LinkFrame::GetWorld(*scene_, parentLink, roller->centerLocalM, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), jolt_);
                const auto linkBasePose = Robot::LinkFrame::GetWorld(*scene_, parentLink, jolt_);
                const glm::vec3 localAxis = glm::length(roller->axisLocal) > 1e-4f ? glm::normalize(roller->axisLocal) : glm::vec3(1.0f, 0.0f, 0.0f);
                const glm::vec3 worldAxis = glm::normalize(linkBasePose.rotation * localAxis);

                glm::quat qAlign(1.0f, 0.0f, 0.0f, 0.0f);
                const float dot = glm::dot(glm::vec3(0.0f, 1.0f, 0.0f), worldAxis);
                if (std::abs(dot - 1.0f) > 1e-4f)
                {
                    qAlign = (std::abs(dot + 1.0f) < 1e-4f)
                        ? glm::angleAxis(glm::radians(180.0f), glm::vec3(1.0f, 0.0f, 0.0f))
                        : glm::angleAxis(std::acos(std::clamp(dot, -1.0f, 1.0f)), glm::normalize(glm::cross(glm::vec3(0.0f, 1.0f, 0.0f), worldAxis)));
                }
                Utils::DebugDraw::Cylinder(rollerPose.position, qAlign,
                    static_cast<float>(roller->radiusM), static_cast<float>(0.5 * roller->lengthM),
                    glm::vec3(0.12f, 1.0f, 0.35f), 16, true);
            }
        }

        if (showTrajectoryTrails_)
        {
            for (const auto& p : piecePool_)
            {
                if (!p.active || p.trail.size() < 2) continue;
                for (size_t k = 0; k + 1 < p.trail.size(); ++k)
                {
                    Utils::DebugDraw::Line(p.trail[k], p.trail[k + 1], glm::vec3(1.0f, 0.72f, 0.05f), true);
                }
            }
        }
    }

    BenchPreset MechanismBenchApp::CaptureBenchPreset() const
    {
        BenchPreset p;
        p.robotFolder = currentRobotDir_;
        p.manifestPath = manifestPath_;
        p.sidecarPath = sidecarPath_;
        p.materialsPath = materialsPath_;
        p.isolation = isolationOptions_;
        p.mountOffsetEngine = mountOffsetEngine_;
        p.mountTiltDeg = mountTiltDeg_;
        p.pinBaseRigidly = pinBaseRigidly_;
        p.carpetFloorEnabled = carpetFloorEnabled_;
        p.spawners = spawnerPanel_.Spawners();
        p.activeSpawnerIdx = spawnerPanel_.ActiveSpawnerIndex();
        p.customPieces = spawnerPanel_.CustomPieces();
        return p;
    }

    bool MechanismBenchApp::ApplyBenchPreset(const BenchPreset& preset)
    {
        isolationOptions_ = preset.isolation;
        mountOffsetEngine_ = preset.mountOffsetEngine;
        mountTiltDeg_ = preset.mountTiltDeg;
        pinBaseRigidly_ = preset.pinBaseRigidly;
        carpetFloorEnabled_ = preset.carpetFloorEnabled;
        CreateOrDestroyGround();

        if (!preset.spawners.empty())
        {
            spawnerPanel_.Spawners() = preset.spawners;
            spawnerPanel_.ActiveSpawnerIndex() = preset.activeSpawnerIdx;
        }
        spawnerPanel_.CustomPieces() = preset.customPieces;

        Session::RobotPaths paths;
        paths.manifestPath = preset.manifestPath;
        paths.sidecarPath = preset.sidecarPath;
        paths.materialsPath = preset.materialsPath;
        if (paths.manifestPath.empty() && !preset.robotFolder.empty())
        {
            return LoadRobotFolder(preset.robotFolder);
        }
        return LoadRobotFromPaths(paths);
    }

    void MechanismBenchApp::RenderUI()
    {
        BenchAppCallbacks ctrlCb;
        ctrlCb.openRobotFolder = [this](const std::string& folder) { LoadRobotFolder(folder); };
        ctrlCb.browseRobotFolder = [this]() {
#ifdef _WIN32
            const std::string picked = Win32BrowseFolder("Select Robot / Mechanism CAD Folder", currentRobotDir_);
            if (!picked.empty()) LoadRobotFolder(picked);
#endif
        };
        ctrlCb.launchSidecarConfigurator = [this]() { LaunchExternalSidecarConfigurator(); };
        ctrlCb.reloadFromDisk = [this]() {
            if (!manifestPath_.empty())
            {
                LoadRobotFromPaths({ manifestPath_, sidecarPath_, materialsPath_, std::filesystem::path(currentRobotDir_).filename().string() });
            }
        };
        ctrlCb.rebuildIsolation = [this]() { RebuildIsolatedRig(); };
        ctrlCb.toggleCarpetFloor = [this]() { CreateOrDestroyGround(); };
        ctrlCb.resetMechanismPoses = [this]() { ResetMechanismPoses(); };
        ctrlCb.savePresetDialog = [this]() {
#ifdef _WIN32
            const std::string path = Win32FileDialog(true, "Bench Preset (*.bench.json)\0*.bench.json\0JSON (*.json)\0*.json\0", "bench.json", "Save MechanismBench Preset");
            if (!path.empty())
            {
                std::string err;
                loadStatus_ = SaveBenchPreset(path, CaptureBenchPreset(), err)
                    ? ("Saved preset: " + path)
                    : ("Save failed: " + err);
            }
#endif
        };
        ctrlCb.loadPresetDialog = [this]() {
#ifdef _WIN32
            const std::string path = Win32FileDialog(false, "Bench Preset (*.bench.json)\0*.bench.json\0JSON (*.json)\0*.json\0", "bench.json", "Load MechanismBench Preset");
            if (!path.empty())
            {
                BenchPreset preset;
                std::string err;
                if (LoadBenchPreset(path, preset, err))
                {
                    ApplyBenchPreset(preset);
                    loadStatus_ = "Loaded preset: " + path;
                }
                else
                {
                    loadStatus_ = "Load preset failed: " + err;
                }
            }
#endif
        };

        controlPanel_.Render(
            *scene_,
            assembledRobot_,
            fullManifest_,
            fullSidecar_,
            isolationReport_,
            isolationOptions_,
            availableRobots_,
            currentRobotDir_,
            loadStatus_,
            autoReloadSidecar_,
            pinBaseRigidly_,
            carpetFloorEnabled_,
            mountOffsetEngine_,
            mountTiltDeg_,
            manualEnabled_,
            manualAutonomous_,
            sharedBridge_ && sharedBridge_->IsClientConnected(),
            sharedBridge_ && sharedBridge_->EStopped(),
            wsServer_ && wsServer_->IsRunning(),
            wsServer_ && wsServer_->IsClientConnected(),
            wsDsEnabled_,
            wsDsAuto_,
            showPhysicsColliders_,
            showActiveRollers_,
            hideSolidMeshes_,
            showGlbMeshes_,
            ctrlCb);

        SpawnerCallbacks spCb;
        spCb.spawnOne = [this](const SpawnerConfig& sp) { SpawnFromConfig(sp); };
        spCb.clearAllPieces = [this]() { ClearAllPieces(); };
        spCb.browseFieldPack = [this]() {
#ifdef _WIN32
            const std::string path = Win32FileDialog(false, "Field Manifest (field.json)\0*.json\0", "json", "Select Field Pack field.json");
            if (!path.empty())
            {
                std::vector<GamePieceConfig> pcs;
                std::string err;
                if (LoadFieldPackPiecesFromFile(path, pcs, err) && !pcs.empty())
                {
                    spawnerPanel_.ActiveSpawner().piece = pcs.front();
                    loadStatus_ = "Loaded piece '" + pcs.front().name + "' from field.json";
                }
                else
                {
                    loadStatus_ = "Field piece load failed: " + err;
                }
            }
#endif
        };
        spCb.saveCustomPiece = [this]() {
#ifdef _WIN32
            const std::string path = Win32FileDialog(true, "Game Piece JSON (*.piece.json)\0*.piece.json\0JSON (*.json)\0*.json\0", "piece.json", "Save Game Piece Preset");
            if (!path.empty())
            {
                std::string err;
                loadStatus_ = SaveGamePiecePreset(path, spawnerPanel_.ActiveSpawner().piece, err)
                    ? ("Saved piece preset: " + path)
                    : ("Save piece failed: " + err);
            }
#endif
        };
        spCb.loadCustomPiece = [this]() {
#ifdef _WIN32
            const std::string path = Win32FileDialog(false, "Game Piece JSON (*.piece.json)\0*.piece.json\0JSON (*.json)\0*.json\0", "piece.json", "Load Game Piece Preset");
            if (!path.empty())
            {
                GamePieceConfig piece;
                std::string err;
                if (LoadGamePiecePreset(path, piece, err))
                {
                    spawnerPanel_.ActiveSpawner().piece = piece;
                    loadStatus_ = "Loaded piece preset: " + piece.name;
                }
                else
                {
                    loadStatus_ = "Load piece failed: " + err;
                }
            }
#endif
        };
        spCb.getMechanismFocusCenter = [this]() -> glm::vec3 {
            if (!scene_) return mountOffsetEngine_;
            glm::vec3 sum(0.0f);
            int count = 0;
            for (const auto& [name, ent] : assembledRobot_.linkEntities)
            {
                if (name == "base_link") continue;
                if (const auto* tc = scene_->GetComponent<Core::ECS::Components::TransformComponent>(ent))
                {
                    sum += tc->position;
                    ++count;
                }
            }
            return count > 0 ? (sum / static_cast<float>(count)) : mountOffsetEngine_;
        };
        spawnerPanel_.Render(spCb);

        int activePieceCount = 0;
        for (const auto& p : piecePool_)
        {
            if (p.active) ++activePieceCount;
        }
        telemetryPanel_.Render(*scene_, assembledRobot_, robotOutputs_, activePieceCount, showTrajectoryTrails_);
    }
}
