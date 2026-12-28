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
#include "Renderer/Renderer.h"
#include "Renderer/Scene/FieldVisualBuilder.h"
#include "Robot/LinkFrame.h"
#include "Tools/Shared/DirectInputWidgets.h"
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
        const std::string& presetPath,
        Renderer::Renderer* renderer)
    {
        scene_ = &scene;
        jolt_ = &jolt;
        renderer_ = renderer;
        lastHideSolidMeshes_ = hideSolidMeshes_;

        RefreshAvailableRobots();
        availableFieldPacks_ = DiscoverFieldPacks();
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
        ClearField();
        renderer_ = nullptr;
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
        if (carpetFloorEnabled_ && !fieldLoaded_)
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

    void MechanismBenchApp::SetRenderer(Renderer::Renderer* renderer)
    {
        if (renderer_ == renderer) return;
        renderer_ = renderer;
        if (fieldLoaded_) RebuildFieldVisuals();
    }

    void MechanismBenchApp::DestroyFieldVisuals()
    {
        if (scene_)
        {
            for (auto vis : fieldVisualEntities_)
            {
                if (vis != Core::ECS::Core::invalidEntity && scene_->IsEntityValid(vis))
                    scene_->DestroyEntity(vis);
            }
            Renderer::SetGroundVisualAlpha(*scene_, 1.0f);
        }
        fieldVisualEntities_.clear();
        fieldIndicators_.clear();
        fieldHasGlb_ = false;
    }

    void MechanismBenchApp::RebuildFieldVisuals()
    {
        DestroyFieldVisuals();
        if (!fieldLoaded_ || !scene_ || !renderer_) return;
        Renderer::BuildFieldVisuals(
            *scene_, *renderer_, fieldManifest_, fieldPackDir_,
            hideSolidMeshes_, fieldVisualEntities_, fieldHasGlb_, fieldIndicators_);
        lastHideSolidMeshes_ = hideSolidMeshes_;
    }

    void MechanismBenchApp::ClearField()
    {
        if (jolt_ && jolt_->IsInitialized() && !fieldBodies_.Empty())
            Physics::RemoveFieldColliderBodies(*jolt_, fieldBodies_);
        fieldBodies_ = Physics::FieldBodies{};
        DestroyFieldVisuals();
        const bool wasLoaded = fieldLoaded_;
        fieldLoaded_ = false;
        fieldJsonPath_.clear();
        fieldName_.clear();
        fieldManifest_ = Field::FieldManifest{};
        fieldPackDir_.clear();
        fieldStatus_ = "No field loaded.";
        if (wasLoaded) CreateOrDestroyGround(); // restore bench carpet per its toggle
    }

    void MechanismBenchApp::FocusCameraOnField()
    {
        if (!fieldLoaded_) return;
        // Field is centered on the engine origin; the mechanism sits at the mount.
        cameraFocusTarget = mountOffsetEngine_ * 0.5f + glm::vec3(0.0f, 0.5f, 0.0f);
        const float span = static_cast<float>(
            std::max(fieldManifest_.fieldLengthM, fieldManifest_.fieldWidthM));
        cameraFocusDistance = std::clamp(span * 0.65f, 4.0f, 14.0f);
        cameraFocusRequested = true;
    }

    bool MechanismBenchApp::LoadFieldPack(const std::string& fieldJsonPath, bool focusCamera)
    {
        namespace fs = std::filesystem;
        Field::FieldManifest manifest;
        std::string err;
        if (!Field::LoadFieldManifest(fieldJsonPath, manifest, err))
        {
            fieldStatus_ = "Field load failed: " + err;
            loadStatus_ = fieldStatus_;
            return false; // previous field (if any) stays loaded
        }
        // Bench spawner owns pieces: never auto-spawn the pack's placed pieces,
        // and no scoring/match logic runs in the bench.
        manifest.spawnPiecesOnLoad = false;

        ClearField();
        fieldManifest_ = std::move(manifest);
        fieldJsonPath_ = fieldJsonPath;
        fieldPackDir_ = fs::path(fieldJsonPath).parent_path();
        fieldName_ = !fieldManifest_.seasonName.empty()
            ? fieldManifest_.seasonName
            : fieldPackDir_.filename().string();
        fieldLoaded_ = true;

        if (jolt_ && jolt_->IsInitialized())
            fieldBodies_ = Physics::CreateFieldColliderBodies(*jolt_, fieldManifest_);
        RebuildFieldVisuals();
        CreateOrDestroyGround(); // field ground replaces the bench carpet

        // Make the pack's piece types available in the spawner and apply the
        // first one, matching the old Browse field.json behavior.
        std::vector<GamePieceConfig> pieces;
        for (const auto& pt : fieldManifest_.pieceTypes)
            pieces.push_back(GamePieceConfig::FromFieldPieceType(pt));
        spawnerPanel_.SelectFieldPack(
            fieldPackDir_.filename().string(), fieldJsonPath, pieces, true);
        for (int i = 0; i < static_cast<int>(availableFieldPacks_.size()); ++i)
        {
            if (availableFieldPacks_[static_cast<size_t>(i)].fieldJsonPath == fieldJsonPath)
                selectedFieldPackIdx_ = i;
        }

        fieldStatus_ = "Field '" + fieldName_ + "' loaded: " +
            std::to_string(fieldBodies_.colliders.size()) + " collider bodies, " +
            (renderer_ ? (fieldHasGlb_ ? "GLB visual." : "collider-primitive visuals.")
                       : "colliders only (no renderer).") +
            " Field pieces are not auto-spawned; use the spawner.";
        loadStatus_ = fieldStatus_;
        if (focusCamera) FocusCameraOnField();
        return true;
    }

    void MechanismBenchApp::RenderFieldUI()
    {
        ImGui::SetNextWindowPos(ImVec2(16.0f, 560.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(420.0f, 0.0f), ImGuiCond_FirstUseEver);
        if (!ImGui::Begin("MechanismBench — Field Reference"))
        {
            ImGui::End();
            return;
        }
        ImGui::TextWrapped(
            "Load a full field pack to judge shots against the real field "
            "visuals and colliders. Scoring/match logic does not run, and "
            "field pieces are not auto-spawned.");
        if (!availableFieldPacks_.empty())
        {
            selectedFieldPackIdx_ = std::clamp(
                selectedFieldPackIdx_, 0,
                static_cast<int>(availableFieldPacks_.size()) - 1);
            const char* label =
                availableFieldPacks_[static_cast<size_t>(selectedFieldPackIdx_)].displayName.c_str();
            if (ImGui::BeginCombo("Field Pack", label))
            {
                for (int i = 0; i < static_cast<int>(availableFieldPacks_.size()); ++i)
                {
                    const bool sel = (i == selectedFieldPackIdx_);
                    if (ImGui::Selectable(
                            availableFieldPacks_[static_cast<size_t>(i)].displayName.c_str(), sel))
                        selectedFieldPackIdx_ = i;
                    if (sel) ImGui::SetItemDefaultFocus();
                }
                ImGui::EndCombo();
            }
            if (ImGui::Button("Load Field"))
            {
                LoadFieldPack(
                    availableFieldPacks_[static_cast<size_t>(selectedFieldPackIdx_)].fieldJsonPath,
                    true);
            }
            ImGui::SameLine();
        }
        if (ImGui::Button("Browse field.json..."))
        {
#ifdef _WIN32
            const std::string path = Win32FileDialog(
                false, "Field Manifest (field.json)\0*.json\0", "json",
                "Select Field Pack field.json");
            if (!path.empty()) LoadFieldPack(path, true);
#endif
        }
        ImGui::SameLine();
        if (ImGui::Button("Refresh Packs"))
            availableFieldPacks_ = DiscoverFieldPacks();
        if (fieldLoaded_)
        {
            if (ImGui::Button("Unload Field")) ClearField();
            ImGui::SameLine();
            if (ImGui::Button("Focus Field")) FocusCameraOnField();
            ImGui::TextWrapped("Loaded: %s", fieldName_.c_str());
            ImGui::TextWrapped("Colliders: %zu bodies (%zu in pack)",
                fieldBodies_.colliders.size(), fieldManifest_.colliders.size());
            ImGui::TextWrapped(
                "Bench carpet is replaced by the field while it is loaded; "
                "unloading restores the carpet toggle. Move the mount offset "
                "to place the mechanism on the field (field center = origin).");
        }
        ImGui::TextWrapped("%s", fieldStatus_.c_str());
        ImGui::End();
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
        newestPieceIdx_ = nextPieceIdx_;
        hasNewestPiece_ = true;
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
        const glm::quat rot = EulerDegToQuat(mountTiltDeg_);
        if (auto* tc = scene_->GetComponent<Core::ECS::Components::TransformComponent>(assembledRobot_.chassisEntity))
        {
            tc->position = mountOffsetEngine_;
            tc->rotation = rot;
        }
        if (auto* wt = scene_->GetComponent<Core::ECS::Components::WorldTransformComponent>(assembledRobot_.chassisEntity))
        {
            wt->worldPosition = mountOffsetEngine_;
            wt->worldRotation = rot;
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
        (void)dt;
        if (!scene_) return;
        for (const auto& rv : rollerVisuals_)
        {
            if (rv.visualEntity == Core::ECS::Core::invalidEntity || rv.driverEntity == Core::ECS::Core::invalidEntity)
                continue;
            // Absolute spin angle about the link-frame axis, premultiplied
            // onto the cylinder alignment rotation, exactly like Main.
            // Accumulating tc->rotation * angleAxis(axis) instead rotates
            // about the cylinder's local frame and tumbles the visual
            // whenever the roller axis is not local +Y.
            double angle = 0.0;
            double omega = 0.0;
            if (const auto* fw = scene_->GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(rv.driverEntity))
            {
                angle = fw->angularPositionRad;
                omega = fw->angularVelocityRadPerSec;
            }
            else if (const auto* arm = scene_->GetComponent<Robot::Mechanisms::Components::ArmComponent>(rv.driverEntity))
            {
                angle = arm->currentAngleRad;
                omega = arm->currentVelocityRadPerSec;
            }
            else
                continue;

            if (auto* tc = scene_->GetComponent<Core::ECS::Components::TransformComponent>(rv.visualEntity))
            {
                const double dirScale = rv.speedRatio * (rv.inverted ? -1.0 : 1.0);
                const float spin = static_cast<float>(angle * dirScale);
                tc->rotation = glm::angleAxis(spin, rv.spinAxisLocal) * rv.baseLocalRot;
                if (rv.maxDiameterExpansionM > 1e-6 && rv.baseRadiusM > 1e-6)
                {
                    const double effR = Robot::Mechanisms::Components::RollerComponent::ComputeEffectiveRadiusM(
                        rv.baseRadiusM, rv.maxDiameterExpansionM, rv.expansionRefRpm, omega * dirScale);
                    const float radialScale = static_cast<float>(effR / rv.baseRadiusM);
                    tc->scale = glm::vec3(
                        rv.baseLocalScale.x * radialScale,
                        rv.baseLocalScale.y,
                        rv.baseLocalScale.z * radialScale);
                }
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
        // Sidecar auto-reload keeps working while paused.
        UpdateSidecarWatcher(dt);

        if (paused_)
        {
            while (queuedSteps_ > 0)
            {
                --queuedSteps_;
                StepSimulation(dt);
            }
            return;
        }

        // Whole fixed steps only: speed changes how many 5 ms steps run
        // per tick, never the step size, so physics stays identical.
        speedCredit_ += simSpeed_;
        int steps = static_cast<int>(speedCredit_);
        speedCredit_ -= steps;
        steps = std::min(steps, 20); // cap catch-up at 4x of a 200 Hz tick
        for (int i = 0; i < steps; ++i)
            StepSimulation(dt);
    }

    void MechanismBenchApp::StepSimulation(double dt)
    {
        simTimeS_ += dt;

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
                if (runJolt && assembledRobot_.flightAerodynamicsSystem)
                {
                    assembledRobot_.flightAerodynamicsSystem->FixedUpdate(dt);
                }
                if (runJolt && assembledRobot_.physicsSystem)
                {
                    assembledRobot_.physicsSystem->FixedUpdate(dt);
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

        if (paused_ && assembledRobot_.isSuccess)
        {
            UpdateMountPose();
            if (assembledRobot_.jointKinematicsSystem)
            {
                assembledRobot_.jointKinematicsSystem->FixedUpdate(0.0);
            }
        }

        spawnerPanel_.HandleViewportPlacement(camera, window, jolt_);

        const ImGuiIO& io = ImGui::GetIO();
        const bool spaceDown = window && !io.WantCaptureKeyboard &&
                               (glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS);
        if (spaceDown && !prevSpaceDown_)
        {
            SpawnFromConfig(spawnerPanel_.ActiveSpawner());
        }
        prevSpaceDown_ = spaceDown;

        if (window && !io.WantCaptureKeyboard)
        {
            static bool prevPauseDown = false;
            const bool pauseDown = glfwGetKey(window, GLFW_KEY_P) == GLFW_PRESS;
            if (pauseDown && !prevPauseDown) paused_ = !paused_;
            prevPauseDown = pauseDown;
            static bool prevStepDown = false;
            const bool stepDown = glfwGetKey(window, GLFW_KEY_PERIOD) == GLFW_PRESS;
            if (stepDown && !prevStepDown)
            {
                paused_ = true;
                QueueSteps(1);
            }
            prevStepDown = stepDown;
        }

        if (fieldLoaded_ && renderer_ && hideSolidMeshes_ != lastHideSolidMeshes_)
            RebuildFieldVisuals();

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


            // Field colliders are Jolt bodies, not ECS entities: draw them
            // from the manifest with the same NWU->engine transform the
            // physics bodies use, so "show all colliders" really is all.
            if (showPhysicsColliders_ && fieldLoaded_)
            {
                const glm::vec3 fc(0.95f, 0.45f, 0.85f);
                auto engLocal = [](const glm::dvec3& v) {
                    return glm::vec3(static_cast<float>(v.y), static_cast<float>(v.z), static_cast<float>(v.x));
                };
                for (const auto& c : fieldManifest_.colliders)
                {
                    if (c.hidden) continue;
                    const glm::dvec3 e = Field::FieldCoords::WpiNwuToEngine(
                        c.centerM, fieldManifest_.fieldLengthM, fieldManifest_.fieldWidthM);
                    const glm::vec3 center(static_cast<float>(e.x), static_cast<float>(e.y), static_cast<float>(e.z));
                    glm::quat rot = glm::angleAxis(glm::radians(static_cast<float>(c.yawDeg)), glm::vec3(0, 1, 0))
                        * glm::angleAxis(glm::radians(static_cast<float>(-c.pitchDeg)), glm::vec3(1, 0, 0))
                        * glm::angleAxis(glm::radians(static_cast<float>(c.rollDeg)), glm::vec3(0, 0, 1));
                    const glm::dvec3 h = c.halfExtentsM;
                    if (c.shape == "Compound" && !c.subHullsM.empty())
                    {
                        for (const auto& part : c.subHullsM)
                        {
                            std::vector<glm::vec3> pts;
                            for (const auto& v : part) pts.push_back(engLocal(v));
                            if (pts.size() >= 4)
                                Utils::DebugDraw::ConvexHull(center, rot, pts, fc, true);
                        }
                    }
                    else if (c.shape == "Hull" && c.hullVerticesM.size() >= 4)
                    {
                        std::vector<glm::vec3> pts;
                        for (const auto& v : c.hullVerticesM) pts.push_back(engLocal(v));
                        Utils::DebugDraw::ConvexHull(center, rot, pts, fc, true);
                    }
                    else if (c.shape == "Wedge" || c.shape == "Ramp")
                    {
                        std::vector<glm::vec3> pts = {
                            engLocal({-h.x, -h.y, -h.z}), engLocal({h.x, -h.y, -h.z}),
                            engLocal({h.x, h.y, -h.z}),   engLocal({-h.x, h.y, -h.z}),
                            engLocal({h.x, -h.y, h.z}),   engLocal({h.x, h.y, h.z}) };
                        Utils::DebugDraw::ConvexHull(center, rot, pts, fc, true);
                    }
                    else if (c.shape == "Cylinder" || c.shape == "Capsule" || c.shape == "Bar")
                    {
                        if (c.shape == "Bar")
                            rot = rot * glm::angleAxis(1.5707963f, glm::vec3(0, 0, 1));
                        const float r = static_cast<float>(c.radiusM > 0 ? c.radiusM : std::max(h.x, h.y));
                        const float hh = static_cast<float>(c.halfHeightM > 0 ? c.halfHeightM : h.z);
                        Utils::DebugDraw::Cylinder(center, rot, r, hh, fc, 16, true);
                    }
                    else if (c.shape == "Sphere")
                    {
                        const float r = static_cast<float>(c.radiusM > 0 ? c.radiusM : std::max({h.x, h.y, h.z}));
                        Utils::DebugDraw::Sphere(center, r, fc, 16, true);
                    }
                    else
                    {
                        Utils::DebugDraw::OrientedBox(center, rot,
                            glm::vec3(static_cast<float>(h.y), static_cast<float>(h.z), static_cast<float>(h.x)), fc);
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
        p.fieldEnabled = fieldLoaded_;
        p.fieldJsonPath = fieldJsonPath_;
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
        // Load the field before restoring spawners so the preset's saved
        // piece wins over the field pack's first piece. No camera yank on
        // preset reload; the Focus Field button is there when wanted.
        if (preset.fieldEnabled && !preset.fieldJsonPath.empty())
        {
            if (!LoadFieldPack(preset.fieldJsonPath, false))
                loadStatus_ = fieldStatus_; // robot still loads below
        }
        else
        {
            ClearField();
        }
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


    void MechanismBenchApp::RenderSimulationUI()
    {
        ImGui::SetNextWindowPos(ImVec2(430.0f, 12.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(340.0f, 0.0f), ImGuiCond_FirstUseEver);
        ImGui::Begin("Simulation", nullptr, ImGuiWindowFlags_AlwaysAutoResize);

        if (ImGui::Button(paused_ ? "Resume" : "Pause"))
            paused_ = !paused_;
        ImGui::SameLine();
        if (ImGui::Button("Step 1"))
        {
            paused_ = true;
            QueueSteps(1);
        }
        ImGui::SameLine();
        if (ImGui::Button("Step 10"))
        {
            paused_ = true;
            QueueSteps(10);
        }
        ImGui::SameLine();
        ImGui::Text("t = %.3f s%s", simTimeS_, paused_ ? " (paused)" : "");

        float speed = static_cast<float>(simSpeed_);
        if (Widgets::SliderWithDirectInput("Sim Speed (x)", &speed, 0.05f, 4.0f, "%.2fx", 170.0f))
            simSpeed_ = speed;
        const float presets[] = { 0.1f, 0.25f, 0.5f, 1.0f, 2.0f };
        for (float preset : presets)
        {
            char label[16];
            snprintf(label, sizeof(label), "%.2gx", static_cast<double>(preset));
            if (ImGui::SmallButton(label))
                simSpeed_ = preset;
            ImGui::SameLine();
        }
        ImGui::NewLine();

        bool showAll = showPhysicsColliders_ && showActiveRollers_;
        if (ImGui::Checkbox("Show All Colliders", &showAll))
        {
            showPhysicsColliders_ = showAll;
            showActiveRollers_ = showAll;
        }
        ImGui::TextDisabled("Robot + pieces + rollers + field colliders.");

        if (ImGui::CollapsingHeader("Newest Game Element", ImGuiTreeNodeFlags_DefaultOpen))
        {
            const SpawnedPieceRecord* newest = nullptr;
            if (hasNewestPiece_ && newestPieceIdx_ < piecePool_.size() &&
                piecePool_[newestPieceIdx_].active)
                newest = &piecePool_[newestPieceIdx_];
            const auto* gp = (newest && scene_)
                ? scene_->GetComponent<Interaction::Components::GamePieceComponent>(newest->entity)
                : nullptr;
            if (newest && gp)
            {
                const glm::vec3 v = gp->linearVelocity;
                const glm::vec3 w = gp->angularVelocity;
                ImGui::Text("%s", newest->name.c_str());
                ImGui::Text("Linear vel:  %.2f, %.2f, %.2f m/s", v.x, v.y, v.z);
                ImGui::Text("Speed: %.2f m/s", glm::length(v));
                ImGui::Text("Angular vel: %.1f, %.1f, %.1f rad/s", w.x, w.y, w.z);
                ImGui::Text("Spin: %.0f RPM", glm::length(w) * 60.0f / 6.2831853f);
            }
            else
            {
                ImGui::TextDisabled("No game element spawned yet.");
            }
        }

        if (ImGui::CollapsingHeader("Mechanism Velocities", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (controlPanel_.Entries().empty())
                ImGui::TextDisabled("No mechanisms selected.");
            for (const auto& e : controlPanel_.Entries())
            {
                auto it = assembledRobot_.mechanismEntities.find(e.name);
                if (it == assembledRobot_.mechanismEntities.end() || !scene_) continue;
                if (const auto* fw = scene_->GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(it->second))
                    ImGui::Text("%s: %.0f RPM (%.1f rad/s)", e.name.c_str(),
                        fw->angularVelocityRpm, fw->angularVelocityRadPerSec);
                else if (const auto* arm = scene_->GetComponent<Robot::Mechanisms::Components::ArmComponent>(it->second))
                    ImGui::Text("%s: %.1f deg/s (%.2f rad/s)", e.name.c_str(),
                        glm::degrees(arm->currentVelocityRadPerSec), arm->currentVelocityRadPerSec);
                else if (const auto* elev = scene_->GetComponent<Robot::Mechanisms::Components::ElevatorComponent>(it->second))
                    ImGui::Text("%s: %.2f m/s", e.name.c_str(), elev->totalCarriageVelocityMps);
                else if (const auto* diff = scene_->GetComponent<Robot::Mechanisms::Components::DifferentialComponent>(it->second))
                    ImGui::Text("%s: %.1f, %.1f deg/s", e.name.c_str(),
                        glm::degrees(diff->jointVelocitiesRadS.x),
                        glm::degrees(diff->jointVelocitiesRadS.y));
            }
        }
        ImGui::End();
    }

    void MechanismBenchApp::RenderUI()
    {
        RenderSimulationUI();
        if (scene_) RenderFieldUI();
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
            ctrlCb,
            fieldLoaded_ ? fieldManifest_.fieldLengthM : 0.0,
            fieldLoaded_ ? fieldManifest_.fieldWidthM : 0.0);

        SpawnerCallbacks spCb;
        spCb.spawnOne = [this](const SpawnerConfig& sp) { SpawnFromConfig(sp); };
        spCb.clearAllPieces = [this]() { ClearAllPieces(); };
        spCb.browseFieldPack = [this]() {
#ifdef _WIN32
            const std::string path = Win32FileDialog(false, "Field Manifest (field.json)\0*.json\0", "json", "Select Field Pack field.json");
            if (!path.empty()) LoadFieldPack(path, true);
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
