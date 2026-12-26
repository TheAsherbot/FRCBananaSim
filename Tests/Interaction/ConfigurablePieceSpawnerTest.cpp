/**
 * @file ConfigurablePieceSpawnerTest.cpp
 * @brief Tests non-ball piece physics (Box, Cylinder, Torus), gravity ON/OFF, aero ON/OFF, and BenchPreset JSON.
 */

#include "Interaction/ConfigurablePieceSpawnerTest.h"

#include <Jolt/Jolt.h>
#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Systems/TransformPropagationSystem.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Interaction/Systems/FlightAerodynamicsSystem.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/JoltContext.h"
#include "Physics/Systems/PhysicsSystem.h"
#include "Playground/RobotSession.h"
#include "Robot/RobotAssembler.h"
#include "Tools/MechanismBench/BenchPreset.h"

#include <filesystem>
#include <fstream>
#include <iostream>

namespace FRCBananaSim::Tests
{
    using namespace FRCBananaSim::Tools::MechanismBench;

    void RunConfigurablePieceSpawnerTest(TestContext& ctx)
    {
        std::cout << "[Test] Running ConfigurablePieceSpawnerTest...\n";

        // 1. Verify built-in presets cover non-ball shapes (Torus, Cylinder, Box, Cone, Sphere)
        const auto presets = BuiltInGamePiecePresets();
        TEST_EXPECT_TRUE(ctx, presets.size() >= 6);

        bool hasTorus = false, hasCylinder = false, hasBox = false, hasCone = false;
        for (const auto& p : presets)
        {
            if (p.shape == "Torus") hasTorus = true;
            if (p.shape == "Cylinder") hasCylinder = true;
            if (p.shape == "Box") hasBox = true;
            if (p.shape == "Cone") hasCone = true;
        }
        TEST_EXPECT_TRUE(ctx, hasTorus);
        TEST_EXPECT_TRUE(ctx, hasCylinder);
        TEST_EXPECT_TRUE(ctx, hasBox);
        TEST_EXPECT_TRUE(ctx, hasCone);

        // 2. Verify gravity=OFF + aero=OFF preserves straight-line velocity for a non-ball (Torus & Cylinder)
        {
            Physics::JoltContext jolt;
            TEST_EXPECT_TRUE(ctx, jolt.Initialize());
            Core::ECS::Core::Scene scene;
            scene.SetFixedDeltaTime(0.005);
            scene.AddSystem(std::make_unique<Core::ECS::Systems::TransformPropagationSystem>(scene));

            Robot::AssembledRobot dummyRobot;
            dummyRobot.physicsSystem = std::make_shared<Physics::Systems::PhysicsSystem>(scene, jolt);
            dummyRobot.flightAerodynamicsSystem = std::make_shared<Interaction::Systems::FlightAerodynamicsSystem>(scene, &jolt);

            SpawnerConfig spNoGrav;
            spNoGrav.positionEngine = { 0.0f, 1.5f, 0.0f };
            spNoGrav.usePolarVelocity = false;
            spNoGrav.velocityEngine = { 0.0f, 0.0f, -4.0f };
            spNoGrav.applyGravity = false;
            spNoGrav.aerodynamicsEnabled = false;
            spNoGrav.piece = presets.at(1); // 2024 Note (Torus)

            const auto noteEnt = Session::SpawnGamePieceBall(
                scene, dummyRobot,
                spNoGrav.positionEngine,
                spNoGrav.ComputeLaunchVelocity(),
                spNoGrav.piece.ToBallParams(
                    spNoGrav.EffectiveGravityFactor(),
                    spNoGrav.aerodynamicsEnabled,
                    spNoGrav.ComputeLaunchRotation(),
                    spNoGrav.ComputeLaunchAngularVelocity()),
                false);

            TEST_EXPECT_TRUE(ctx, noteEnt != Core::ECS::Core::invalidEntity);
            const auto* noteCol = scene.GetComponent<Physics::Components::ColliderComponent>(noteEnt);
            TEST_EXPECT_TRUE(ctx, noteCol && noteCol->subColliders.size() == 11); // 12-segment annular ring

            SpawnerConfig spWithGrav = spNoGrav;
            spWithGrav.positionEngine = { 1.0f, 1.5f, 0.0f };
            spWithGrav.applyGravity = true;
            spWithGrav.gravityScale = 1.0f;
            spWithGrav.piece = presets.at(2); // 2025 Coral (Cylinder)

            const auto coralEnt = Session::SpawnGamePieceBall(
                scene, dummyRobot,
                spWithGrav.positionEngine,
                spWithGrav.ComputeLaunchVelocity(),
                spWithGrav.piece.ToBallParams(
                    spWithGrav.EffectiveGravityFactor(),
                    spWithGrav.aerodynamicsEnabled,
                    spWithGrav.ComputeLaunchRotation(),
                    spWithGrav.ComputeLaunchAngularVelocity()),
                false);
            TEST_EXPECT_TRUE(ctx, coralEnt != Core::ECS::Core::invalidEntity);

            // Step 50 ticks (0.25 s) at 200 Hz
            for (int i = 0; i < 50; ++i)
            {
                dummyRobot.physicsSystem->FixedUpdate(0.005);
                dummyRobot.flightAerodynamicsSystem->FixedUpdate(0.005);
            }

            const auto* noteTc = scene.GetComponent<Core::ECS::Components::TransformComponent>(noteEnt);
            const auto* coralTc = scene.GetComponent<Core::ECS::Components::TransformComponent>(coralEnt);
            TEST_EXPECT_TRUE(ctx, noteTc != nullptr && coralTc != nullptr);
            if (noteTc && coralTc)
            {
                // Gravity-free piece stays at y == 1.50 m and advances along -Z
                TEST_EXPECT_NEAR(ctx, noteTc->position.y, 1.50, 1e-3);
                TEST_EXPECT_TRUE(ctx, noteTc->position.z < -0.9);
                // Gravity-enabled piece drops ~ 0.5 * 9.81 * 0.25^2 = 0.306 m
                TEST_EXPECT_NEAR(ctx, coralTc->position.y, 1.50 - 0.306, 0.03);
            }
        }

        // 3. BenchPreset JSON round-trip
        {
            BenchPreset p;
            p.robotFolder = "FRCBananaSim/Resources/Robots/Reference2026";
            p.isolation.selectedMechanisms = { "Shooter", "Hood" };
            p.mountOffsetEngine = { 0.0f, 0.45f, 0.0f };
            p.carpetFloorEnabled = false;
            p.fieldEnabled = true;
            p.fieldJsonPath = "FRCBananaSim/Resources/Fields/Block_Field/field.json";
            SpawnerConfig sp;
            sp.name = "Straight Note Feed";
            sp.applyGravity = false;
            sp.aerodynamicsEnabled = false;
            sp.piece = presets.at(1);
            p.spawners.push_back(sp);

            const auto tmp = std::filesystem::temp_directory_path() / "bananasim_piece_spawner_test.bench.json";
            std::string err;
            TEST_EXPECT_TRUE(ctx, SaveBenchPreset(tmp.string(), p, err));

            BenchPreset loaded;
            TEST_EXPECT_TRUE(ctx, LoadBenchPreset(tmp.string(), loaded, err));
            TEST_EXPECT_EQ(ctx, loaded.isolation.selectedMechanisms.size(), size_t(2));
            TEST_EXPECT_FALSE(ctx, loaded.carpetFloorEnabled);
            TEST_EXPECT_EQ(ctx, loaded.spawners.size(), size_t(1));
            TEST_EXPECT_FALSE(ctx, loaded.spawners.front().applyGravity);
            TEST_EXPECT_TRUE(ctx, loaded.spawners.front().piece.shape == "Torus");
            TEST_EXPECT_TRUE(ctx, loaded.fieldEnabled);
            TEST_EXPECT_TRUE(ctx, loaded.fieldJsonPath == p.fieldJsonPath);
            std::filesystem::remove(tmp);

            // Old presets without a field section load with no field.
            {
                std::ofstream old(tmp);
                old << "{\"robotFolder\": \"x\"}";
                old.close();
                BenchPreset oldLoaded;
                TEST_EXPECT_TRUE(ctx, LoadBenchPreset(tmp.string(), oldLoaded, err));
                TEST_EXPECT_FALSE(ctx, oldLoaded.fieldEnabled);
                TEST_EXPECT_TRUE(ctx, oldLoaded.fieldJsonPath.empty());
                std::filesystem::remove(tmp);
            }

            // Field-pack sphere named "Game Piece" must have innerRadiusM == 0 (never misclassified as a Torus/Note),
            // and legacy saved Sphere presets with stale innerRadiusM must be sanitized on load.
            {
                Field::PieceType pt;
                pt.id = "game_piece";
                pt.name = "Game Piece";
                pt.shape = "Sphere";
                pt.diameterM = 0.0910;
                pt.sizeM = { 0.0910, 0.0910, 0.0910 };
                pt.massKg = 0.220;
                const GamePieceConfig cfg = GamePieceConfig::FromFieldPieceType(pt);
                TEST_EXPECT_NEAR(ctx, cfg.innerRadiusM, 0.0, 1e-6);
                const Session::BallParams bp = cfg.ToBallParams(1.0f, true, glm::quat(1, 0, 0, 0), glm::vec3(0.0f));
                TEST_EXPECT_NEAR(ctx, bp.innerRadiusM, 0.0, 1e-6);

                const auto tmpPiece = std::filesystem::temp_directory_path() / "bananasim_stale_sphere.piece.json";
                {
                    std::ofstream pf(tmpPiece);
                    pf << "{\"name\":\"Game Piece\",\"shape\":\"Sphere\",\"sizeNwuM\":[0.091,0.091,0.091],\"innerRadiusM\":0.127}";
                }
                GamePieceConfig loadedPiece;
                TEST_EXPECT_TRUE(ctx, LoadGamePiecePreset(tmpPiece.string(), loadedPiece, err));
                TEST_EXPECT_NEAR(ctx, loadedPiece.innerRadiusM, 0.0, 1e-6);
                std::filesystem::remove(tmpPiece);
            }
        }
    }
}
