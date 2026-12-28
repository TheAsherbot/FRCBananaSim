/**
 * @file GamePieceSpawnerPanel.h
 * @brief Configurable multi-shape game-element spawner UI, 3D raycast placement, and trajectory preview.
 */

#pragma once

#include "Physics/JoltContext.h"
#include "Renderer/Camera.h"
#include "Tools/MechanismBench/BenchPreset.h"

#include <functional>
#include <string>
#include <vector>

struct GLFWwindow;

namespace FRCBananaSim::Tools::MechanismBench
{
    struct SpawnerCallbacks
    {
        std::function<void(const SpawnerConfig& spawner)> spawnOne;
        std::function<void()> clearAllPieces;
        std::function<void()> browseFieldPack;
        std::function<void()> saveCustomPiece;
        std::function<void()> loadCustomPiece;
        std::function<glm::vec3()> getMechanismFocusCenter;
    };

    class GamePieceSpawnerPanel
    {
    public:
        GamePieceSpawnerPanel();

        void InitializeDefaultSpawner();
        void RefreshFieldPacks();
        /** @brief Select (adding if needed) a field pack so its pieces are available;
         *  optionally apply its first piece to the active spawner. */
        void SelectFieldPack(const std::string& displayName, const std::string& fieldJsonPath,
                             const std::vector<GamePieceConfig>& pieces, bool applyFirstPiece);

        SpawnerConfig& ActiveSpawner();
        const SpawnerConfig& ActiveSpawner() const;

        std::vector<SpawnerConfig>& Spawners() { return spawners_; }
        const std::vector<SpawnerConfig>& Spawners() const { return spawners_; }
        int& ActiveSpawnerIndex() { return activeIdx_; }
        int ActiveSpawnerIndex() const { return activeIdx_; }

        std::vector<GamePieceConfig>& CustomPieces() { return customPieces_; }
        const std::vector<GamePieceConfig>& CustomPieces() const { return customPieces_; }

        /** @brief Steps burst & auto-feed timers at fixed dt, invoking spawnOne when ready. */
        void UpdateTimers(double dt, const std::function<void(const SpawnerConfig&)>& spawnOne);

        /** @brief Handles Shift+Left-Click in the 3D viewport to place the active spawner. */
        void HandleViewportPlacement(
            const Renderer::Camera& camera,
            GLFWwindow* window,
            Physics::JoltContext* jolt);

        /** @brief Submits 3D ghost shape, velocity arrow, and trajectory curve via DebugDraw. */
        void RenderDebugVisuals() const;

        void Render(const SpawnerCallbacks& callbacks);

        void TriggerBurst()
        {
            burstRemaining_ = std::max(1, ActiveSpawner().burstCount);
            burstTimerS_ = 0.0;
        }

        void CancelBurst() { burstRemaining_ = 0; }

        bool shiftClickPlacementEnabled = true;

    private:
        std::vector<SpawnerConfig> spawners_;
        int activeIdx_ = 0;

        std::vector<GamePieceConfig> builtInPresets_;
        std::vector<DiscoveredFieldPack> fieldPacks_;
        std::vector<GamePieceConfig> customPieces_;
        int selectedFieldPackIdx_ = 0;
        int selectedFieldPieceIdx_ = 0;

        int burstRemaining_ = 0;
        double burstTimerS_ = 0.0;
        double autoFeedTimerS_ = 0.0;
        bool prevShiftLeftDown_ = false;
    };
}
