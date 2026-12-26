/**
 * @file BenchPreset.h
 * @brief Data structures, built-in game-piece presets, field-pack importer, and JSON persistence for MechanismBench.
 */

#pragma once

#include "Field/FieldSchema.h"
#include "Playground/RobotSession.h"
#include "Robot/MechanismIsolation.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>
#include <string>
#include <vector>

namespace FRCBananaSim::Tools::MechanismBench
{
    /**
     * @struct GamePieceConfig
     * @brief Editable game-piece definition (presets, field.json PieceType, or custom inline).
     */
    struct GamePieceConfig
    {
        std::string id = "ball_6in";
        std::string name = "6\" Foam Ball";
        std::string shape = "Sphere"; ///< "Sphere", "Box", "Cylinder", "Capsule", "Cone", "Torus", "Compound"
        glm::vec3 sizeNwuM{ 0.1524f, 0.1524f, 0.1524f }; ///< Full dimensions in NWU meters (X=length, Y=width, Z=height)
        float innerRadiusM = 0.0f; ///< Used only when shape == "Torus" (e.g. 2024 Note 10" ID = 0.127 m)
        float massKg = 0.250f;
        float friction = 0.75f;
        float restitution = 0.35f;
        float complianceK = 45000.0f;
        glm::vec3 colorRgb{ 1.00f, 0.50f, 0.05f };
        double dragCoefficientCd = 0.47;
        double liftSlopeClAlpha = 0.12;
        std::vector<Field::PieceSubShape> subShapes;

        Session::BallParams ToBallParams(
            float gravityFactor,
            bool aerodynamicsEnabled,
            const glm::quat& rot,
            const glm::vec3& angularVel) const;

        static GamePieceConfig FromFieldPieceType(const Field::PieceType& pt);
    };

    /**
     * @struct SpawnerConfig
     * @brief Configurable game-element spawner with pose, velocity mode, gravity/aero toggles, and burst/auto-feed.
     */
    struct SpawnerConfig
    {
        std::string name = "Spawner 1";
        glm::vec3 positionEngine{ 0.0f, 0.35f, 0.90f };
        glm::vec3 orientationDeg{ 0.0f, 0.0f, 0.0f }; ///< Yaw (Y), Pitch (X), Roll (Z) in degrees
        bool usePolarVelocity = true;
        float speedMps = 2.5f;
        float azimuthDeg = 180.0f; ///< 0=+Z, 90=+X, 180=-Z (toward origin from +Z)
        float elevationDeg = 0.0f;
        glm::vec3 velocityEngine{ 0.0f, 0.0f, -2.5f };
        float spinRpm = 0.0f;
        glm::vec3 spinAxisLocal{ 1.0f, 0.0f, 0.0f };
        bool applyGravity = true;
        float gravityScale = 1.0f; ///< Multiplier when applyGravity is true (0.0 when false)
        bool aerodynamicsEnabled = true;
        int burstCount = 5;
        float burstIntervalS = 0.35f;
        bool autoFeed = false;
        GamePieceConfig piece;

        glm::vec3 ComputeLaunchVelocity() const;
        glm::quat ComputeLaunchRotation() const;
        glm::vec3 ComputeLaunchAngularVelocity() const;
        float EffectiveGravityFactor() const { return applyGravity ? gravityScale : 0.0f; }
    };

    /**
     * @struct BenchPreset
     * @brief Full serializable MechanismBench workspace preset (.bench.json).
     */
    struct BenchPreset
    {
        std::string robotFolder;
        std::string manifestPath;
        std::string sidecarPath;
        std::string materialsPath;
        Robot::MechanismIsolationOptions isolation;
        glm::vec3 mountOffsetEngine{ 0.0f, 0.0f, 0.0f };
        glm::vec3 mountTiltDeg{ 0.0f, 0.0f, 0.0f }; ///< Yaw, Pitch, Roll (deg)
        bool pinBaseRigidly = true;
        bool carpetFloorEnabled = true;
        bool fieldEnabled = false; ///< Full field reference (visuals + colliders) loaded.
        std::string fieldJsonPath; ///< field.json of the loaded pack (empty when none).
        std::vector<SpawnerConfig> spawners;
        int activeSpawnerIdx = 0;
        std::vector<GamePieceConfig> customPieces;
    };

    std::vector<GamePieceConfig> BuiltInGamePiecePresets();

    struct DiscoveredFieldPack
    {
        std::string displayName;
        std::string fieldJsonPath;
        std::vector<GamePieceConfig> pieces;
    };

    std::vector<DiscoveredFieldPack> DiscoverFieldPackPieces();
    /** @brief Every Resources/Fields pack with a field.json (pieces best-effort, may be empty). */
    std::vector<DiscoveredFieldPack> DiscoverFieldPacks();
    bool LoadFieldPackPiecesFromFile(const std::string& fieldJsonPath, std::vector<GamePieceConfig>& outPieces, std::string& outError);

    bool SaveBenchPreset(const std::string& filePath, const BenchPreset& preset, std::string& outError);
    bool LoadBenchPreset(const std::string& filePath, BenchPreset& outPreset, std::string& outError);

    bool SaveGamePiecePreset(const std::string& filePath, const GamePieceConfig& piece, std::string& outError);
    bool LoadGamePiecePreset(const std::string& filePath, GamePieceConfig& outPiece, std::string& outError);
}
