/**
 * @file GamePieceSpawnerPanel.cpp
 * @brief Configurable multi-shape game-element spawner UI, 3D raycast placement, and trajectory preview.
 */

#include "Tools/MechanismBench/GamePieceSpawnerPanel.h"

#include "Utils/DebugDraw.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/RayCast.h>

#include <GLFW/glfw3.h>
#include <glm/gtc/matrix_inverse.hpp>
#include "Tools/Shared/DirectInputWidgets.h"
#include <imgui/imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace FRCBananaSim::Tools::MechanismBench
{
    namespace
    {
        void SyncPolarFromCartesian(SpawnerConfig& sp)
        {
            const glm::vec3 v = sp.velocityEngine;
            const float speed = glm::length(v);
            sp.speedMps = speed;
            if (speed > 1e-4f)
            {
                const float horiz = std::hypot(v.x, v.z);
                sp.elevationDeg = glm::degrees(std::atan2(v.y, horiz));
                if (horiz > 1e-4f)
                {
                    sp.azimuthDeg = glm::degrees(std::atan2(v.x, v.z));
                }
            }
        }

        void SyncCartesianFromPolar(SpawnerConfig& sp)
        {
            sp.velocityEngine = sp.ComputeLaunchVelocity();
        }
    }

    GamePieceSpawnerPanel::GamePieceSpawnerPanel()
    {
        builtInPresets_ = BuiltInGamePiecePresets();
        RefreshFieldPacks();
        InitializeDefaultSpawner();
    }

    void GamePieceSpawnerPanel::InitializeDefaultSpawner()
    {
        spawners_.clear();
        SpawnerConfig def;
        def.name = "Intake / Feed Spawner";
        def.positionEngine = { 0.0f, 0.25f, 0.90f };
        def.usePolarVelocity = true;
        def.speedMps = 2.5f;
        def.azimuthDeg = 180.0f;
        def.elevationDeg = 0.0f;
        def.velocityEngine = def.ComputeLaunchVelocity();
        def.applyGravity = true;
        def.gravityScale = 1.0f;
        def.aerodynamicsEnabled = true;
        def.piece = builtInPresets_.empty() ? GamePieceConfig{} : builtInPresets_.front();
        spawners_.push_back(std::move(def));
        activeIdx_ = 0;
    }

    void GamePieceSpawnerPanel::SelectFieldPack(
        const std::string& displayName, const std::string& fieldJsonPath,
        const std::vector<GamePieceConfig>& pieces, bool applyFirstPiece)
    {
        int idx = -1;
        for (int i = 0; i < static_cast<int>(fieldPacks_.size()); ++i)
        {
            if (fieldPacks_[static_cast<size_t>(i)].fieldJsonPath == fieldJsonPath) { idx = i; break; }
        }
        if (idx < 0)
        {
            DiscoveredFieldPack pack;
            pack.displayName = displayName;
            pack.fieldJsonPath = fieldJsonPath;
            pack.pieces = pieces;
            fieldPacks_.push_back(std::move(pack));
            idx = static_cast<int>(fieldPacks_.size()) - 1;
        }
        else if (!pieces.empty())
        {
            fieldPacks_[static_cast<size_t>(idx)].pieces = pieces;
        }
        selectedFieldPackIdx_ = idx;
        selectedFieldPieceIdx_ = 0;
        if (applyFirstPiece && !pieces.empty())
        {
            ActiveSpawner().piece = pieces.front();
        }
    }

    void GamePieceSpawnerPanel::RefreshFieldPacks()
    {
        fieldPacks_ = DiscoverFieldPackPieces();
        if (selectedFieldPackIdx_ >= static_cast<int>(fieldPacks_.size()))
        {
            selectedFieldPackIdx_ = 0;
            selectedFieldPieceIdx_ = 0;
        }
    }

    SpawnerConfig& GamePieceSpawnerPanel::ActiveSpawner()
    {
        if (spawners_.empty()) InitializeDefaultSpawner();
        activeIdx_ = std::clamp(activeIdx_, 0, static_cast<int>(spawners_.size()) - 1);
        return spawners_[static_cast<size_t>(activeIdx_)];
    }

    const SpawnerConfig& GamePieceSpawnerPanel::ActiveSpawner() const
    {
        static const SpawnerConfig kFallback;
        if (spawners_.empty()) return kFallback;
        const int idx = std::clamp(activeIdx_, 0, static_cast<int>(spawners_.size()) - 1);
        return spawners_[static_cast<size_t>(idx)];
    }

    void GamePieceSpawnerPanel::UpdateTimers(double dt, const std::function<void(const SpawnerConfig&)>& spawnOne)
    {
        if (!spawnOne || spawners_.empty()) return;
        const auto& sp = ActiveSpawner();

        if (burstRemaining_ > 0)
        {
            burstTimerS_ -= dt;
            if (burstTimerS_ <= 0.0)
            {
                spawnOne(sp);
                --burstRemaining_;
                burstTimerS_ = std::max(0.05, static_cast<double>(sp.burstIntervalS));
            }
        }

        if (sp.autoFeed)
        {
            autoFeedTimerS_ -= dt;
            if (autoFeedTimerS_ <= 0.0)
            {
                spawnOne(sp);
                autoFeedTimerS_ = std::max(0.05, static_cast<double>(sp.burstIntervalS));
            }
        }
    }

    void GamePieceSpawnerPanel::HandleViewportPlacement(
        const Renderer::Camera& camera,
        GLFWwindow* window,
        Physics::JoltContext* jolt)
    {
        if (!shiftClickPlacementEnabled || !window) return;

        const ImGuiIO& io = ImGui::GetIO();
        if (io.WantCaptureMouse)
        {
            prevShiftLeftDown_ = false;
            return;
        }

        const bool shiftHeld = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS) ||
                               (glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);
        const bool leftDown = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
        const bool clicked = shiftHeld && leftDown && !prevShiftLeftDown_;
        prevShiftLeftDown_ = leftDown;

        if (!clicked) return;

        int winW = 1, winH = 1;
        glfwGetWindowSize(window, &winW, &winH);
        if (winW <= 0 || winH <= 0) return;

        double mx = 0.0, my = 0.0;
        glfwGetCursorPos(window, &mx, &my);

        const float ndcX = (2.0f * static_cast<float>(mx) / static_cast<float>(winW)) - 1.0f;
        const float ndcY = 1.0f - (2.0f * static_cast<float>(my) / static_cast<float>(winH));

        const float aspect = static_cast<float>(winW) / static_cast<float>(winH);
        const glm::mat4 proj = camera.GetProjectionMatrix(aspect);
        const glm::mat4 view = camera.GetViewMatrix();
        const glm::mat4 invVP = glm::inverse(proj * view);

        glm::vec4 nearWorld = invVP * glm::vec4(ndcX, ndcY, -1.0f, 1.0f);
        glm::vec4 farWorld = invVP * glm::vec4(ndcX, ndcY, 1.0f, 1.0f);
        if (std::abs(nearWorld.w) > 1e-6f) nearWorld /= nearWorld.w;
        if (std::abs(farWorld.w) > 1e-6f) farWorld /= farWorld.w;

        const glm::vec3 rayOrigin(nearWorld);
        const glm::vec3 rayDir = glm::normalize(glm::vec3(farWorld - nearWorld));

        auto& sp = ActiveSpawner();
        const float pieceHalfHeight = 0.5f * std::max(0.02f, sp.piece.sizeNwuM.z);

        bool placed = false;
        if (jolt && jolt->IsInitialized())
        {
            constexpr float kMaxRayDist = 30.0f;
            const JPH::RRayCast ray(
                JPH::RVec3(rayOrigin.x, rayOrigin.y, rayOrigin.z),
                JPH::Vec3(rayDir.x * kMaxRayDist, rayDir.y * kMaxRayDist, rayDir.z * kMaxRayDist));

            class BenchBPLayerFilter final : public JPH::BroadPhaseLayerFilter
            {
            public:
                bool ShouldCollide(JPH::BroadPhaseLayer inLayer) const override
                {
                    return inLayer != Physics::BroadPhaseLayers::Sensor;
                }
            } bpFilter;

            class BenchObjLayerFilter final : public JPH::ObjectLayerFilter
            {
            public:
                bool ShouldCollide(JPH::ObjectLayer inLayer) const override
                {
                    return inLayer == Physics::ObjectLayers::Ground ||
                           inLayer == Physics::ObjectLayers::NonMoving ||
                           inLayer == Physics::ObjectLayers::Moving;
                }
            } objFilter;

            JPH::RayCastResult hit;
            if (jolt->GetPhysicsSystem().GetNarrowPhaseQueryNoLock().CastRay(ray, hit, bpFilter, objFilter))
            {
                const JPH::RVec3 hp = ray.GetPointOnRay(hit.mFraction);
                sp.positionEngine = glm::vec3(
                    static_cast<float>(hp.GetX()),
                    static_cast<float>(hp.GetY()) + pieceHalfHeight + 0.01f,
                    static_cast<float>(hp.GetZ()));
                placed = true;
            }
        }

        if (!placed && std::abs(rayDir.y) > 1e-4f)
        {
            const float planeY = sp.positionEngine.y;
            const float t = (planeY - rayOrigin.y) / rayDir.y;
            if (t > 0.05f && t < 40.0f)
            {
                sp.positionEngine = rayOrigin + rayDir * t;
                sp.positionEngine.y = planeY;
            }
        }
    }

    void GamePieceSpawnerPanel::RenderDebugVisuals() const
    {
        for (size_t i = 0; i < spawners_.size(); ++i)
        {
            const auto& sp = spawners_[i];
            const bool isActive = (static_cast<int>(i) == activeIdx_);
            const glm::vec3 col = isActive ? glm::vec3(0.25f, 0.95f, 1.0f) : glm::vec3(0.45f, 0.65f, 0.75f);

            const glm::vec3 pos = sp.positionEngine;
            const glm::quat rot = sp.ComputeLaunchRotation();
            const glm::vec3 sz = glm::max(sp.piece.sizeNwuM, glm::vec3(0.02f));
            const glm::vec3 engScale(sz.y, sz.z, sz.x);

            if (sp.piece.shape == "Sphere")
            {
                Utils::DebugDraw::Sphere(pos, 0.5f * engScale.y, col, 16, true);
            }
            else if (sp.piece.shape == "Cylinder" || sp.piece.shape == "Capsule" ||
                     sp.piece.shape == "Cone" || sp.piece.shape == "Torus")
            {
                const float rad = 0.5f * std::max(engScale.x, engScale.z);
                Utils::DebugDraw::Cylinder(pos, rot, rad, 0.5f * engScale.y, col, 16, true);
            }
            else
            {
                Utils::DebugDraw::OrientedBox(pos, rot, 0.5f * engScale, col, true);
            }

            // Velocity vector arrow & ballistic preview curve
            const glm::vec3 v0 = sp.ComputeLaunchVelocity();
            const float speed = glm::length(v0);
            if (speed > 1e-3f)
            {
                const glm::vec3 dir = v0 / speed;
                const glm::vec3 arrowTip = pos + dir * std::clamp(0.25f + speed * 0.12f, 0.25f, 1.5f);
                Utils::DebugDraw::Line(pos, arrowTip, glm::vec3(1.0f, 0.85f, 0.15f), true);

                // Analytical trajectory curve (1.2 seconds preview)
                const float g = -9.80665f * sp.EffectiveGravityFactor();
                constexpr int kSteps = 20;
                constexpr float kDt = 0.06f;
                glm::vec3 prev = pos;
                for (int s = 1; s <= kSteps; ++s)
                {
                    const float t = static_cast<float>(s) * kDt;
                    glm::vec3 next = pos + v0 * t + glm::vec3(0.0f, 0.5f * g * t * t, 0.0f);
                    if (next.y < 0.0f && prev.y >= 0.0f)
                    {
                        const float frac = (prev.y > next.y + 1e-5f) ? (prev.y / (prev.y - next.y)) : 0.0f;
                        next = glm::mix(prev, next, frac);
                        Utils::DebugDraw::Line(prev, next, glm::vec3(1.0f, 0.55f, 0.15f), true);
                        break;
                    }
                    Utils::DebugDraw::Line(prev, next, glm::vec3(1.0f, 0.55f, 0.15f), true);
                    prev = next;
                }
            }
        }
    }

    void GamePieceSpawnerPanel::Render(const SpawnerCallbacks& callbacks)
    {
        ImGui::SetNextWindowPos(ImVec2(1186.0f, 14.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(400.0f, 520.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSizeConstraints(ImVec2(320.0f, 260.0f), ImVec2(540.0f, 10000.0f));

        ImGui::Begin("Game Element Spawner & Config", nullptr);

        const float availW = ImGui::GetContentRegionAvail().x;
        const float spX = ImGui::GetStyle().ItemSpacing.x;
        const float btnW2 = (availW - spX) * 0.5f;

        // 1. Spawner Selector
        if (ImGui::CollapsingHeader("Spawners", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (ImGui::BeginCombo("Active Spawner", ActiveSpawner().name.c_str()))
            {
                for (int i = 0; i < static_cast<int>(spawners_.size()); ++i)
                {
                    const bool sel = (i == activeIdx_);
                    ImGui::PushID(i);
                    if (ImGui::Selectable(spawners_[static_cast<size_t>(i)].name.c_str(), sel))
                    {
                        activeIdx_ = i;
                    }
                    if (sel) ImGui::SetItemDefaultFocus();
                    ImGui::PopID();
                }
                ImGui::EndCombo();
            }

            if (ImGui::Button("+ Add Spawner", ImVec2(btnW2, 0.0f)))
            {
                SpawnerConfig copy = ActiveSpawner();
                copy.name = "Spawner " + std::to_string(spawners_.size() + 1);
                copy.autoFeed = false;
                spawners_.push_back(std::move(copy));
                activeIdx_ = static_cast<int>(spawners_.size()) - 1;
            }
            ImGui::SameLine();
            ImGui::BeginDisabled(spawners_.size() <= 1);
            if (ImGui::Button("Remove Spawner", ImVec2(btnW2, 0.0f)))
            {
                spawners_.erase(spawners_.begin() + activeIdx_);
                activeIdx_ = std::clamp(activeIdx_, 0, static_cast<int>(spawners_.size()) - 1);
            }
            ImGui::EndDisabled();

            auto& sp = ActiveSpawner();
            char nameBuf[64];
            std::snprintf(nameBuf, sizeof(nameBuf), "%s", sp.name.c_str());
            if (ImGui::InputText("Spawner Name", nameBuf, sizeof(nameBuf)))
            {
                sp.name = nameBuf;
            }
        }

        auto& sp = ActiveSpawner();

        // 2. Quick Fire Controls
        if (ImGui::CollapsingHeader("Fire & Feed", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (ImGui::Button("Spawn 1 (Space)", ImVec2(btnW2, 30.0f)))
            {
                if (callbacks.spawnOne) callbacks.spawnOne(sp);
            }
            ImGui::SameLine();
            if (ImGui::Button("Clear All Pieces", ImVec2(btnW2, 30.0f)))
            {
                CancelBurst();
                if (callbacks.clearAllPieces) callbacks.clearAllPieces();
            }

            if (ImGui::Button("Burst", ImVec2(btnW2, 0.0f)))
            {
                TriggerBurst();
            }
            ImGui::SameLine();
            ImGui::Checkbox("Continuous Auto-Feed", &sp.autoFeed);

            ImGui::PushItemWidth(availW * 0.50f);
            Widgets::SliderIntWithDirectInput("Burst Count", &sp.burstCount, 1, 30, 170.0f);
            Widgets::SliderWithDirectInput("Feed Interval (s)", &sp.burstIntervalS, 0.05f, 2.0f, "%.2f s", 170.0f);
            ImGui::PopItemWidth();
        }

        // 3. Position, Velocity, Gravity & Aero
        if (ImGui::CollapsingHeader("Spawn Pose, Velocity & Gravity", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::Checkbox("Shift + Left-Click in 3D to Place Spawn", &shiftClickPlacementEnabled);

            ImGui::PushItemWidth(availW * 0.58f);
            Widgets::SliderFloat3WithDirectInput("Spawn XYZ (m)", &sp.positionEngine.x, -5.0f, 5.0f, "%.3f");
            Widgets::SliderFloat3WithDirectInput("Orientation Y/P/R (deg)", &sp.orientationDeg.x, -180.0f, 180.0f, "%.1f");

            if (ImGui::SmallButton("Aim at Mechanism Center") && callbacks.getMechanismFocusCenter)
            {
                const glm::vec3 target = callbacks.getMechanismFocusCenter();
                const glm::vec3 diff = target - sp.positionEngine;
                const float dist = glm::length(diff);
                if (dist > 1e-4f)
                {
                    const float speed = std::max(0.5f, sp.speedMps);
                    glm::vec3 launchDir = diff / dist;
                    const float g = 9.81f * sp.EffectiveGravityFactor();
                    const float dx = std::hypot(diff.x, diff.z);
                    if (g > 1e-4f && dx > 1e-4f)
                    {
                        const float v2 = speed * speed;
                        const float disc = v2 * v2 - g * (g * dx * dx + 2.0f * diff.y * v2);
                        if (disc >= 0.0f)
                        {
                            const float tanTheta = (v2 - std::sqrt(disc)) / (g * dx);
                            const float cosTheta = 1.0f / std::sqrt(1.0f + tanTheta * tanTheta);
                            const float sinTheta = tanTheta * cosTheta;
                            launchDir = glm::vec3((diff.x / dx) * cosTheta, sinTheta, (diff.z / dx) * cosTheta);
                        }
                    }
                    sp.velocityEngine = launchDir * speed;
                    SyncPolarFromCartesian(sp);
                }
            }

            int velMode = sp.usePolarVelocity ? 0 : 1;
            if (ImGui::RadioButton("Speed + Azimuth/Elev", &velMode, 0))
            {
                sp.usePolarVelocity = true;
                SyncPolarFromCartesian(sp);
            }
            ImGui::SameLine();
            if (ImGui::RadioButton("Vx / Vy / Vz", &velMode, 1))
            {
                sp.usePolarVelocity = false;
                SyncCartesianFromPolar(sp);
            }

            if (sp.usePolarVelocity)
            {
                bool changed = false;
                changed |= Widgets::SliderWithDirectInput("Launch Speed (m/s)", &sp.speedMps, 0.0f, 25.0f, "%.2f", 170.0f);
                changed |= Widgets::SliderWithDirectInput("Azimuth (deg)", &sp.azimuthDeg, -180.0f, 180.0f, "%.1f", 170.0f);
                changed |= Widgets::SliderWithDirectInput("Elevation (deg)", &sp.elevationDeg, -89.0f, 89.0f, "%.1f", 170.0f);
                if (changed) SyncCartesianFromPolar(sp);
            }
            else
            {
                if (Widgets::SliderFloat3WithDirectInput("Velocity XYZ (m/s)", &sp.velocityEngine.x, -25.0f, 25.0f, "%.2f"))
                {
                    SyncPolarFromCartesian(sp);
                }
            }

            Widgets::SliderWithDirectInput("Initial Spin (RPM)", &sp.spinRpm, -6000.0f, 6000.0f, "%.0f RPM", 170.0f);
            Widgets::SliderFloat3WithDirectInput("Spin Axis (Local)", &sp.spinAxisLocal.x, -1.0f, 1.0f, "%.2f");
            ImGui::PopItemWidth();

            ImGui::Separator();
            ImGui::Checkbox("Apply Gravity", &sp.applyGravity);
            if (sp.applyGravity)
            {
                ImGui::SameLine();
                ImGui::SetNextItemWidth(availW * 0.40f);
                Widgets::SliderWithDirectInput("Scale", &sp.gravityScale, 0.0f, 2.0f, "%.2fx", 170.0f);
            }
            ImGui::Checkbox("Apply Air Drag & Magnus Lift", &sp.aerodynamicsEnabled);
        }

        // 4. Game Element Configuration (Not Just Balls)
        if (ImGui::CollapsingHeader("Game Element Type & Properties", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::TextDisabled("Built-In Presets:");
            for (size_t pi = 0; pi < builtInPresets_.size(); ++pi)
            {
                if (pi > 0 && (pi % 2) != 0) ImGui::SameLine();
                if (ImGui::SmallButton(builtInPresets_[pi].name.c_str()))
                {
                    sp.piece = builtInPresets_[pi];
                }
            }

            ImGui::Separator();
            if (!fieldPacks_.empty())
            {
                const char* packLabel = fieldPacks_[static_cast<size_t>(selectedFieldPackIdx_)].displayName.c_str();
                ImGui::SetNextItemWidth(availW * 0.55f);
                if (ImGui::BeginCombo("Field Pack", packLabel))
                {
                    for (int fi = 0; fi < static_cast<int>(fieldPacks_.size()); ++fi)
                    {
                        const bool sel = (fi == selectedFieldPackIdx_);
                        if (ImGui::Selectable(fieldPacks_[static_cast<size_t>(fi)].displayName.c_str(), sel))
                        {
                            selectedFieldPackIdx_ = fi;
                            selectedFieldPieceIdx_ = 0;
                        }
                        if (sel) ImGui::SetItemDefaultFocus();
                    }
                    ImGui::EndCombo();
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("Browse field.json") && callbacks.browseFieldPack)
                {
                    callbacks.browseFieldPack();
                }

                const auto& packPieces = fieldPacks_[static_cast<size_t>(selectedFieldPackIdx_)].pieces;
                if (!packPieces.empty())
                {
                    selectedFieldPieceIdx_ = std::clamp(selectedFieldPieceIdx_, 0, static_cast<int>(packPieces.size()) - 1);
                    ImGui::SetNextItemWidth(availW * 0.62f);
                    if (ImGui::BeginCombo("Pack Piece", packPieces[static_cast<size_t>(selectedFieldPieceIdx_)].name.c_str()))
                    {
                        for (int k = 0; k < static_cast<int>(packPieces.size()); ++k)
                        {
                            const bool sel = (k == selectedFieldPieceIdx_);
                            if (ImGui::Selectable(packPieces[static_cast<size_t>(k)].name.c_str(), sel))
                            {
                                selectedFieldPieceIdx_ = k;
                            }
                            if (sel) ImGui::SetItemDefaultFocus();
                        }
                        ImGui::EndCombo();
                    }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Use Pack Piece"))
                    {
                        sp.piece = packPieces[static_cast<size_t>(selectedFieldPieceIdx_)];
                    }
                }
            }
            else if (ImGui::Button("Load PieceTypes from field.json...", ImVec2(availW, 0.0f)))
            {
                if (callbacks.browseFieldPack) callbacks.browseFieldPack();
            }

            ImGui::Separator();
            char pieceNameBuf[64];
            std::snprintf(pieceNameBuf, sizeof(pieceNameBuf), "%s", sp.piece.name.c_str());
            if (ImGui::InputText("Piece Name", pieceNameBuf, sizeof(pieceNameBuf)))
            {
                sp.piece.name = pieceNameBuf;
            }

            const char* shapes[] = { "Sphere", "Box", "Cylinder", "Capsule", "Cone", "Torus", "Compound" };
            int shapeIdx = 0;
            for (int si = 0; si < IM_ARRAYSIZE(shapes); ++si)
            {
                if (sp.piece.shape == shapes[si]) { shapeIdx = si; break; }
            }
            if (ImGui::Combo("Shape", &shapeIdx, shapes, IM_ARRAYSIZE(shapes)))
            {
                sp.piece.shape = shapes[shapeIdx];
                if (sp.piece.shape == "Torus")
                {
                    const float od = std::max(sp.piece.sizeNwuM.x, sp.piece.sizeNwuM.y);
                    if (sp.piece.innerRadiusM <= 1e-4f || sp.piece.innerRadiusM >= od * 0.45f)
                        sp.piece.innerRadiusM = od * 0.34f;
                }
                else
                {
                    sp.piece.innerRadiusM = 0.0f;
                }
                if (sp.piece.shape == "Compound" && sp.piece.subShapes.empty())
                {
                    Field::PieceSubShape s;
                    s.shape = "Box";
                    s.sizeM = { 0.15, 0.15, 0.15 };
                    sp.piece.subShapes.push_back(s);
                }
            }

            ImGui::PushItemWidth(availW * 0.56f);
            if (sp.piece.shape == "Sphere")
            {
                float d = sp.piece.sizeNwuM.x;
                if (Widgets::SliderWithDirectInput("Diameter (m)", &d, 0.03f, 0.60f, "%.4f m", 170.0f))
                {
                    sp.piece.sizeNwuM = glm::vec3(d);
                }
            }
            else if (sp.piece.shape == "Torus")
            {
                float od = std::max(sp.piece.sizeNwuM.x, sp.piece.sizeNwuM.y);
                float thick = sp.piece.sizeNwuM.z;
                if (Widgets::SliderWithDirectInput("Outer Diam (m)", &od, 0.08f, 0.60f, "%.4f m", 170.0f))
                {
                    sp.piece.sizeNwuM.x = od;
                    sp.piece.sizeNwuM.y = od;
                    sp.piece.innerRadiusM = std::min(sp.piece.innerRadiusM, od * 0.45f);
                }
                Widgets::SliderWithDirectInput("Inner Radius (m)", &sp.piece.innerRadiusM, 0.01f, std::max(0.02f, od * 0.45f), "%.4f m", 170.0f);
                if (Widgets::SliderWithDirectInput("Thickness (m)", &thick, 0.01f, 0.25f, "%.4f m", 170.0f))
                {
                    sp.piece.sizeNwuM.z = thick;
                }
            }
            else
            {
                Widgets::SliderFloat3WithDirectInput("Size NWU X/Y/Z (m)", &sp.piece.sizeNwuM.x, 0.02f, 0.80f, "%.4f");
            }

            Widgets::SliderWithDirectInput("Mass (kg)", &sp.piece.massKg, 0.02f, 2.0f, "%.3f kg", 170.0f);
            Widgets::SliderWithDirectInput("Friction", &sp.piece.friction, 0.05f, 1.50f, "%.2f", 170.0f);
            Widgets::SliderWithDirectInput("Restitution", &sp.piece.restitution, 0.0f, 0.95f, "%.2f", 170.0f);
            Widgets::SliderWithDirectInput("Compliance K", &sp.piece.complianceK, 5000.0f, 150000.0f, "%.0f", 170.0f);
            ImGui::ColorEdit3("Color", &sp.piece.colorRgb.x);
            ImGui::PopItemWidth();

            if (sp.piece.shape == "Compound" && ImGui::TreeNode("Compound Sub-Shapes"))
            {
                for (size_t si = 0; si < sp.piece.subShapes.size(); ++si)
                {
                    auto& sub = sp.piece.subShapes[si];
                    ImGui::PushID(static_cast<int>(si));
                    ImGui::Text("Sub-Shape %zu (%s)", si + 1, sub.shape.c_str());
                    const char* subShapes[] = { "Box", "Sphere", "Cylinder", "Cone", "Frustum", "Wedge" };
                    int sIdx = 0;
                    for (int k = 0; k < IM_ARRAYSIZE(subShapes); ++k)
                        if (sub.shape == subShapes[k]) { sIdx = k; break; }
                    if (ImGui::Combo("Type", &sIdx, subShapes, IM_ARRAYSIZE(subShapes)))
                        sub.shape = subShapes[sIdx];
                    float off[3] = { (float)sub.offsetM.x, (float)sub.offsetM.y, (float)sub.offsetM.z };
                    if (Widgets::SliderFloat3WithDirectInput("Offset NWU (m)", off, -0.5f, 0.5f, "%.3f"))
                        sub.offsetM = { off[0], off[1], off[2] };
                    float sz[3] = { (float)sub.sizeM.x, (float)sub.sizeM.y, (float)sub.sizeM.z };
                    if (Widgets::SliderFloat3WithDirectInput("Size NWU (m)", sz, 0.01f, 0.8f, "%.3f"))
                        sub.sizeM = { sz[0], sz[1], sz[2] };
                    if (sub.shape == "Sphere" || sub.shape == "Cylinder" || sub.shape == "Cone" || sub.shape == "Frustum")
                    {
                        float r = (float)sub.radiusM;
                        if (Widgets::SliderWithDirectInput("Radius (m)", &r, 0.005f, 0.5f, "%.3f", 170.0f)) sub.radiusM = r;
                    }
                    if (ImGui::SmallButton("Remove") && sp.piece.subShapes.size() > 1)
                    {
                        sp.piece.subShapes.erase(sp.piece.subShapes.begin() + static_cast<ptrdiff_t>(si));
                        ImGui::PopID();
                        break;
                    }
                    ImGui::Separator();
                    ImGui::PopID();
                }
                if (ImGui::SmallButton("+ Add Sub-Shape"))
                {
                    Field::PieceSubShape sub;
                    sub.shape = "Box";
                    sub.sizeM = { 0.10, 0.10, 0.10 };
                    sp.piece.subShapes.push_back(sub);
                }
                ImGui::TreePop();
            }

            if (ImGui::Button("Save Piece JSON...", ImVec2(btnW2, 0.0f)) && callbacks.saveCustomPiece)
            {
                callbacks.saveCustomPiece();
            }
            ImGui::SameLine();
            if (ImGui::Button("Load Piece JSON...", ImVec2(btnW2, 0.0f)) && callbacks.loadCustomPiece)
            {
                callbacks.loadCustomPiece();
            }
        }

        ImGui::End();
    }
}
