/**
 * @file MultiRobotWorldTest.cpp
 * @brief Implementation of 6-robot SimulationWorld verification tests (Block 8B).
 */

#include "Robot/MultiRobotWorldTest.h"
#include "Core/SimulationWorld.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/PhysicsConfig.h"
#include "Physics/Components/ColliderComponent.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Robot/RobotOwnershipComponent.h"
#include "Robot/DeviceSlotMap.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyInterface.h>

#include <cmath>
#include <filesystem>
#include <iostream>
#include <numbers>
#include <string>

namespace FRCBananaSim::Tests
{
    namespace
    {
        bool LocateReferenceRobotPaths(Session::RobotPaths& outPaths)
        {
            const std::string prefixes[] = { "", "../", "../../" };
            for (const auto& prefix : prefixes)
            {
                std::filesystem::path dir = std::filesystem::path(prefix) / "FRCBananaSim/Resources/Robots/Reference2026";
                std::filesystem::path mat = std::filesystem::path(prefix) / "FRCBananaSim/Resources/Config/materials.json";
                if (std::filesystem::exists(dir / "manifest.json") &&
                    std::filesystem::exists(dir / "sidecar.json") &&
                    std::filesystem::exists(mat))
                {
                    outPaths.manifestPath = (dir / "manifest.json").string();
                    outPaths.sidecarPath = (dir / "sidecar.json").string();
                    outPaths.materialsPath = mat.string();
                    outPaths.displayName = "Reference2026";
                    return true;
                }
            }
            return false;
        }

        Field::FieldManifest BuildSyntheticMultiRobotField()
        {
            Field::FieldManifest m;
            m.seasonName = "SyntheticMultiRobot2026";
            m.fieldLengthM = 16.54;
            m.fieldWidthM = 8.21;
            m.matchTiming.autoDurationS = 20.0;
            m.matchTiming.postAutoGraceS = 3.0;
            m.matchTiming.teleopDurationS = 137.0;

            m.allianceStations["Blue1"] = { 2.5, 6.0, 0.0 };
            m.allianceStations["Blue2"] = { 2.5, 4.1, 0.0 };
            m.allianceStations["Blue3"] = { 2.5, 2.2, 0.0 };
            m.allianceStations["Red1"]  = { 14.0, 2.2, 180.0 };
            m.allianceStations["Red2"]  = { 14.0, 4.1, 180.0 };
            m.allianceStations["Red3"]  = { 14.0, 6.0, 180.0 };

            Field::PieceType ballType;
            ballType.id = "fuel";
            ballType.name = "FuelBall";
            ballType.shape = "Sphere";
            ballType.diameterM = 0.15;
            ballType.massKg = 0.22;
            m.pieceTypes.push_back(ballType);

            Field::PieceSpawn sp;
            sp.typeId = "fuel";
            sp.positionM = { 8.27, 4.10, 0.075 };
            m.pieceSpawns.push_back(sp);

            Field::ScoringZone blueHub;
            blueHub.id = "blue_hub";
            blueHub.alliance = "Blue";
            blueHub.type = "PieceEntersZone";
            blueHub.shape = "Box";
            blueHub.centerM = { 12.0, 4.1, 0.5 };
            blueHub.halfExtentsM = { 0.5, 0.5, 0.5 };
            blueHub.pointsAuto = 2;
            blueHub.pointsTeleop = 1;
            m.scoringZones.push_back(blueHub);

            Field::ScoringZone blueClimb;
            blueClimb.id = "blue_climb";
            blueClimb.alliance = "Blue";
            blueClimb.type = "RobotInZone";
            blueClimb.shape = "Box";
            blueClimb.centerM = { 6.0, 6.5, 0.5 };
            blueClimb.halfExtentsM = { 0.8, 0.8, 1.0 };
            blueClimb.minRobotZHeightM = 0.0;
            blueClimb.pointsAuto = 0;
            blueClimb.pointsTeleop = 10;
            m.scoringZones.push_back(blueClimb);

            return m;
        }
    }

    void RunMultiRobotWorldTest(TestContext& ctx)
    {
        std::cout << "[RUN ] MultiRobotWorldTest (Block 8B)\n";

        Session::RobotPaths paths;
        TEST_EXPECT_TRUE(ctx, LocateReferenceRobotPaths(paths));
        if (!LocateReferenceRobotPaths(paths))
        {
            return;
        }

        Robot::Schema::RobotSchemaLoader loader;
        TEST_EXPECT_TRUE(ctx, loader.LoadRobot(paths.manifestPath, paths.sidecarPath, paths.materialsPath));
        if (loader.HasErrors())
        {
            return;
        }

        // =============================================================
        // MR1: Default SHM / WS Slot Naming & 6 Concurrent Robots
        // =============================================================
        std::cout << "  -> MR1: 6 concurrent Reference2026 robots in one SimulationWorld\n";
        TEST_EXPECT_EQ(ctx, Core::SimulationWorld::DefaultShmNameForSlot(0), std::string("Local\\BananaSimSharedStateV4"));
        TEST_EXPECT_EQ(ctx, Core::SimulationWorld::DefaultShmNameForSlot(1), std::string("Local\\BananaSimSharedStateV4_slot1"));
        TEST_EXPECT_EQ(ctx, Core::SimulationWorld::DefaultShmNameForSlot(5), std::string("Local\\BananaSimSharedStateV4_slot5"));
        TEST_EXPECT_EQ(ctx, Core::SimulationWorld::DefaultWsPortForSlot(0), static_cast<uint16_t>(3300));
        TEST_EXPECT_EQ(ctx, Core::SimulationWorld::DefaultWsPortForSlot(5), static_cast<uint16_t>(3305));

        Core::SimulationWorld world;
        TEST_EXPECT_TRUE(ctx, world.Initialize(true));
        TEST_EXPECT_TRUE(ctx, world.LoadField(BuildSyntheticMultiRobotField()));

        const Control::AllianceStation stations[6] = {
            Control::AllianceStation::Blue1,
            Control::AllianceStation::Blue2,
            Control::AllianceStation::Blue3,
            Control::AllianceStation::Red1,
            Control::AllianceStation::Red2,
            Control::AllianceStation::Red3
        };

        for (uint32_t s = 0; s < Core::SimulationWorld::kMaxRobots; ++s)
        {
            Core::RobotSlotConfig cfg;
            cfg.enabled = true;
            cfg.allianceStation = stations[s];
            cfg.hasExplicitStartPose = false; // auto-seed from FieldManifest::allianceStations
            cfg.enableTransports = false;

            std::string err;
            const bool ok = world.AssembleRobotSlotFromData(
                s, loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), cfg, err);
            TEST_EXPECT_TRUE(ctx, ok);

            const auto* slot = world.GetSlot(s);
            TEST_EXPECT_TRUE(ctx, slot != nullptr && slot->active);
            TEST_EXPECT_EQ(ctx, slot->robot.slotIndex, s);
            TEST_EXPECT_TRUE(ctx, slot->robot.usesExternalPhysics);
            TEST_EXPECT_TRUE(ctx, slot->robot.physicsSystem.get() == world.GetPhysicsSystem());

            auto* rb = world.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(slot->robot.chassisEntity);
            TEST_EXPECT_TRUE(ctx, rb != nullptr);
            if (rb)
            {
                TEST_EXPECT_EQ(ctx, rb->collisionGroupID, 1u + s);
            }
            auto* own = world.GetScene().GetComponent<Robot::RobotOwnershipComponent>(slot->robot.chassisEntity);
            TEST_EXPECT_TRUE(ctx, own != nullptr && own->slotIndex == s);
        }

        TEST_EXPECT_EQ(ctx, world.ActiveSlotIndices().size(), static_cast<size_t>(6));

        // Verify Blue1 auto-seeded to (2.5, 6.0) NWU
        {
            const auto* s0 = world.GetSlot(0);
            auto* t0 = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(s0->robot.chassisEntity);
            TEST_EXPECT_TRUE(ctx, t0 != nullptr);
            if (t0)
            {
                const glm::dvec3 nwu0 = Field::FieldCoords::EngineToWpiNwu(
                    glm::dvec3(t0->position), 16.54, 8.21);
                TEST_EXPECT_NEAR(ctx, nwu0.x, 2.5, 0.05);
                TEST_EXPECT_NEAR(ctx, nwu0.y, 6.0, 0.05);
            }
        }

        // =============================================================
        // MR2: Bumper-to-Bumper Collision (Robot 0 drives into disabled Robot 1)
        // =============================================================
        std::cout << "  -> MR2: Bumper-to-bumper Jolt collision between Slot 0 and Slot 1\n";
        world.TeleportRobot(0, glm::dvec3(4.0, 4.0, 0.002), 0.0, true);
        world.TeleportRobot(1, glm::dvec3(5.25, 4.0, 0.002), 0.0, true);

        Control::SimInputs drive0;
        drive0.robotEnabled = true;
        for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
        {
            drive0.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode = Control::MotorControlMode::Voltage;
            drive0.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = 0.0;
            drive0.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Voltage;
            drive0.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = 12.0;
        }
        world.SetSlotDirectInputs(0, drive0);

        Control::SimInputs idle1;
        idle1.robotEnabled = false;
        world.SetSlotDirectInputs(1, idle1);

        for (int step = 0; step < 300; ++step)
        {
            world.Step(0.005); // 1.5 s total
        }

        auto* t0After = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
            world.GetSlot(0)->robot.chassisEntity);
        auto* t1After = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
            world.GetSlot(1)->robot.chassisEntity);
        TEST_EXPECT_TRUE(ctx, t0After != nullptr && t1After != nullptr);
        if (t0After && t1After)
        {
            const glm::dvec3 nwu0 = Field::FieldCoords::EngineToWpiNwu(glm::dvec3(t0After->position), 16.54, 8.21);
            const glm::dvec3 nwu1 = Field::FieldCoords::EngineToWpiNwu(glm::dvec3(t1After->position), 16.54, 8.21);
            // Robot 0 moved forward (+X) and physically shoved disabled Robot 1 past 5.4 m without tunneling past it
            TEST_EXPECT_TRUE(ctx, nwu0.x > 4.3);
            TEST_EXPECT_TRUE(ctx, nwu1.x > 5.4);
            TEST_EXPECT_TRUE(ctx, nwu1.x > nwu0.x + 0.45);
        }

        // =============================================================
        // MR3: Electrical, Mechanism, & Input Isolation Across Slots
        // =============================================================
        std::cout << "  -> MR3: Input, electrical, and sensor isolation across all 6 slots\n";
        // Slot 0 has active drive load; Slots 2..5 stay disabled and idle
        const double slot0Current = world.GetSlot(0)->outputs.totalBusCurrent;
        const double slot2Current = world.GetSlot(2)->outputs.totalBusCurrent;
        const double slot5Current = world.GetSlot(5)->outputs.totalBusCurrent;
        TEST_EXPECT_TRUE(ctx, slot0Current > 10.0);
        TEST_EXPECT_TRUE(ctx, slot2Current < 5.0);
        TEST_EXPECT_TRUE(ctx, slot5Current < 5.0);

        // Drive Slot 2 independently with reverse drive and verify Slot 3 remains stationary
        Control::SimInputs drive2;
        drive2.robotEnabled = true;
        for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
        {
            drive2.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode = Control::MotorControlMode::Voltage;
            drive2.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = 0.0;
            drive2.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Voltage;
            drive2.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = 6.0;
        }
        world.SetSlotDirectInputs(2, drive2);

        const glm::vec3 s3Before = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
            world.GetSlot(3)->robot.chassisEntity)->position;
        for (int step = 0; step < 80; ++step)
        {
            world.Step(0.005);
        }
        const glm::vec3 s3After = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
            world.GetSlot(3)->robot.chassisEntity)->position;
        TEST_EXPECT_TRUE(ctx, world.GetSlot(2)->outputs.totalBusCurrent > 5.0);
        TEST_EXPECT_NEAR(ctx, glm::distance(s3Before, s3After), 0.0f, 0.02f);

        // =============================================================
        // MR4: TeleportRobot Pose/Velocity Reset, Re-zero vs Field-Absolute Gyro, & Piece Release
        // =============================================================
        std::cout << "  -> MR4: TeleportRobot resets pose, velocity, IMU gyro, and captured pieces\n";
        // Bind a managed piece to slot 0 to verify TeleportRobot releases it cleanly
        if (!world.GetManagedPieceEntities().empty())
        {
            auto pieceEnt = world.GetManagedPieceEntities()[0];
            if (auto* gp = world.GetScene().GetComponent<Interaction::Components::GamePieceComponent>(pieceEnt))
            {
                gp->state = Interaction::Components::GamePieceState::Stored;
                gp->ownerRobotSlot = 0;
                gp->capturingRobot = world.GetSlot(0)->robot.chassisEntity;
            }
        }

        // Disable Slot 0 motors before teleport and verify rezeroGyro=true reads ~0 deg at 90 deg heading
        Control::SimInputs stop0;
        stop0.robotEnabled = false;
        world.SetSlotDirectInputs(0, stop0);
        world.TeleportRobot(0, glm::dvec3(6.0, 6.5, 0.002), std::numbers::pi * 0.5, true);

        const auto* slot0Post = world.GetSlot(0);
        auto* t0Post = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(slot0Post->robot.chassisEntity);
        TEST_EXPECT_TRUE(ctx, t0Post != nullptr);
        if (t0Post)
        {
            const glm::dvec3 nwuPost = Field::FieldCoords::EngineToWpiNwu(glm::dvec3(t0Post->position), 16.54, 8.21);
            TEST_EXPECT_NEAR(ctx, nwuPost.x, 6.0, 0.02);
            TEST_EXPECT_NEAR(ctx, nwuPost.y, 6.5, 0.02);
        }
        TEST_EXPECT_NEAR(ctx, slot0Post->outputs.gyroYaw, 0.0, 0.02);

        if (!world.GetManagedPieceEntities().empty())
        {
            auto pieceEnt = world.GetManagedPieceEntities()[0];
            auto* gp = world.GetScene().GetComponent<Interaction::Components::GamePieceComponent>(pieceEnt);
            TEST_EXPECT_TRUE(ctx, gp != nullptr && gp->state == Interaction::Components::GamePieceState::Free);
            TEST_EXPECT_EQ(ctx, gp->ownerRobotSlot, -1);
        }

        // Step once and confirm Blue0 inside blue_climb scored 10 points and velocity stayed zero
        world.Step(0.005);
        TEST_EXPECT_EQ(ctx, world.GetMatchController()->Scoring().BlueScore(), 10);

        // Teleport with rezeroGyro=false at +90 deg and verify field-absolute yaw (~pi/2)
        world.TeleportRobot(0, glm::dvec3(6.0, 6.5, 0.002), std::numbers::pi * 0.5, false);
        TEST_EXPECT_NEAR(ctx, world.GetSlot(0)->outputs.gyroYaw, std::numbers::pi * 0.5, 0.02);

        world.Shutdown();

        // =============================================================
        // MR5: LoadField TeleportRobot Syncs Kinematic Links & Resting Pieces Stay Asleep
        // =============================================================
        std::cout << "  -> MR5: LoadField after ConfigureRobotSlot syncs kinematic links and keeps center pieces undisturbed\n";
        {
            Core::SimulationWorld fieldWorld;
            TEST_EXPECT_TRUE(ctx, fieldWorld.Initialize(true));

            Core::RobotSlotConfig cfg;
            cfg.enabled = true;
            cfg.allianceStation = Control::AllianceStation::Blue2;
            cfg.hasExplicitStartPose = false;
            cfg.enableTransports = false;

            std::string err;
            TEST_EXPECT_TRUE(ctx, fieldWorld.AssembleRobotSlotFromData(
                0, loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), cfg, err));

            Field::FieldManifest centerField = BuildSyntheticMultiRobotField();
            centerField.pieceSpawns.clear();
            Field::SpawnGrid centerGrid;
            centerGrid.name = "CenterGrid";
            centerGrid.typeId = "fuel";
            centerGrid.positionM = { centerField.fieldLengthM * 0.5, centerField.fieldWidthM * 0.5, 0.0 };
            centerGrid.anchor = "Center";
            centerGrid.spacingXM = 0.155;
            centerGrid.spacingYM = 0.155;
            centerGrid.countX = 5;
            centerGrid.countY = 5;
            centerField.spawnGrids.push_back(centerGrid);

            TEST_EXPECT_TRUE(ctx, fieldWorld.LoadField(centerField));

            auto& bi = fieldWorld.GetJoltContext().GetBodyInterface();
            auto& fScene = fieldWorld.GetScene();
            const auto* slot0 = fieldWorld.GetSlot(0);
            TEST_EXPECT_TRUE(ctx, slot0 != nullptr && slot0->active);
            if (slot0)
            {
                const auto* chassisT = fScene.GetComponent<Core::ECS::Components::TransformComponent>(
                    slot0->robot.chassisEntity);
                TEST_EXPECT_TRUE(ctx, chassisT != nullptr);
                for (const auto& [linkName, linkEnt] : slot0->robot.linkEntities)
                {
                    auto* rb = fScene.GetComponent<Physics::Components::RigidBodyComponent>(linkEnt);
                    auto* tc = fScene.GetComponent<Core::ECS::Components::TransformComponent>(linkEnt);
                    if (!rb || !tc || rb->bodyID.IsInvalid()) continue;
                    const JPH::RVec3 jPos = bi.GetPosition(rb->bodyID);
                    const double dx = static_cast<double>(jPos.GetX()) - tc->position.x;
                    const double dy = static_cast<double>(jPos.GetY()) - tc->position.y;
                    const double dz = static_cast<double>(jPos.GetZ()) - tc->position.z;
                    TEST_EXPECT_NEAR(ctx, std::sqrt(dx * dx + dy * dy + dz * dz), 0.0, 1e-4);
                }
            }

            for (int step = 0; step < 200; ++step)
            {
                fieldWorld.Step(0.005);
            }

            const auto& pieces = fieldWorld.GetManagedPieceEntities();
            TEST_EXPECT_EQ(ctx, pieces.size(), static_cast<size_t>(25));
            for (auto pEnt : pieces)
            {
                auto* rb = fScene.GetComponent<Physics::Components::RigidBodyComponent>(pEnt);
                TEST_EXPECT_TRUE(ctx, rb != nullptr && !rb->bodyID.IsInvalid());
                if (!rb || rb->bodyID.IsInvalid()) continue;
                TEST_EXPECT_FALSE(ctx, bi.IsActive(rb->bodyID));
                const JPH::Vec3 v = bi.GetLinearVelocity(rb->bodyID);
                TEST_EXPECT_NEAR(ctx, v.Length(), 0.0f, 1e-4f);
            }

            // Wake one resting piece and verify aerodynamic pass does not keep it awake indefinitely
            if (!pieces.empty())
            {
                auto* rb0 = fScene.GetComponent<Physics::Components::RigidBodyComponent>(pieces[0]);
                bi.ActivateBody(rb0->bodyID);
                for (int step = 0; step < 200; ++step)
                {
                    fieldWorld.Step(0.005);
                }
                TEST_EXPECT_FALSE(ctx, bi.IsActive(rb0->bodyID));
                TEST_EXPECT_NEAR(ctx, bi.GetLinearVelocity(rb0->bodyID).Length(), 0.0f, 1e-4f);
            }

            fieldWorld.Shutdown();
        }

        // MR6: Default spawn avoids field obstacles (e.g. Block_Field Blue Hub near L/4)
        {
            std::cout << "  -> MR6: Default field spawn avoids overlapping field colliders\n";
            const char* blockFieldPath = "FRCBananaSim/Resources/Fields/Block_Field/field.json";
            if (std::filesystem::exists(blockFieldPath))
            {
                auto sel = Session::ResolveRobotSelection(0, nullptr);
                if (sel.ok)
                {
                    Core::SimulationWorld blockWorld;
                    TEST_EXPECT_TRUE(ctx, blockWorld.Initialize(true));
                    Core::RobotSlotConfig cfg;
                    cfg.enabled = true;
                    cfg.paths = sel.paths;
                    cfg.hasExplicitStartPose = false;
                    cfg.enableTransports = false;
                    std::string err;
                    TEST_EXPECT_TRUE(ctx, blockWorld.ConfigureRobotSlot(0, cfg, err));
                    TEST_EXPECT_TRUE(ctx, blockWorld.LoadFieldFromFile(blockFieldPath, err));

                    for (int step = 0; step < 50; ++step)
                    {
                        blockWorld.Step(0.005);
                    }

                    auto* slot = blockWorld.GetSlot(0);
                    auto* rb = blockWorld.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(slot->robot.chassisEntity);
                    TEST_EXPECT_TRUE(ctx, rb != nullptr && !rb->bodyID.IsInvalid());
                    if (rb && !rb->bodyID.IsInvalid())
                    {
                        const JPH::RVec3 jPos = blockWorld.GetJoltContext().GetBodyInterface().GetPosition(rb->bodyID);
                        TEST_EXPECT_TRUE(ctx, jPos.GetY() >= -0.02);
                    }
                    blockWorld.Shutdown();
                }
            }
        }

        // MR7: Driving Robot Comp 2 at speed into dense Block_Field balls does not launch balls violently
        {
            std::cout << "  -> MR7: Driving Robot Comp 2 into Block_Field ball grid stays bounded\n";
            const std::filesystem::path comp2Dir = "FRCBananaSim/Resources/Robots/Robot Comp 2";
            const std::filesystem::path matPath = "FRCBananaSim/Resources/Config/materials.json";
            const char* blockFieldPath = "FRCBananaSim/Resources/Fields/Block_Field/field.json";
            if (std::filesystem::exists(comp2Dir / "manifest.json") &&
                std::filesystem::exists(comp2Dir / "sidecar.json") &&
                std::filesystem::exists(blockFieldPath))
            {
                Core::SimulationWorld impactWorld;
                TEST_EXPECT_TRUE(ctx, impactWorld.Initialize(true));
                std::string err;
                TEST_EXPECT_TRUE(ctx, impactWorld.LoadFieldFromFile(blockFieldPath, err));

                Core::RobotSlotConfig cfg;
                cfg.enabled = true;
                cfg.paths.manifestPath = (comp2Dir / "manifest.json").string();
                cfg.paths.sidecarPath = (comp2Dir / "sidecar.json").string();
                cfg.paths.materialsPath = std::filesystem::exists(matPath) ? matPath.string() : "";
                cfg.paths.displayName = "Robot Comp 2";
                cfg.hasExplicitStartPose = false;
                cfg.enableTransports = false;
                TEST_EXPECT_TRUE(ctx, impactWorld.ConfigureRobotSlot(0, cfg, err));

                impactWorld.TeleportRobot(0, glm::dvec3(6.30, 2.75, 0.002), 0.0, true);
                Control::SimInputs drive;
                drive.robotEnabled = true;
                for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
                {
                    drive.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode = Control::MotorControlMode::Voltage;
                    drive.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = 0.0;
                    drive.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Voltage;
                    drive.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = 8.0;
                }
                impactWorld.SetSlotDirectInputs(0, drive);

                double maxBallSpeedMps = 0.0;
                double maxBallHeightM = 0.0;
                const auto& lockIf = impactWorld.GetJoltContext().GetPhysicsSystem().GetBodyLockInterfaceNoLock();
                for (int step = 0; step < 500; ++step) // 2.5 s through dense grid
                {
                    impactWorld.Step(0.005);
                    for (auto pe : impactWorld.GetScene().Query<Interaction::Components::GamePieceComponent>())
                    {
                        auto* rb = impactWorld.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(pe);
                        if (!rb || rb->bodyID.IsInvalid()) continue;
                        if (const JPH::Body* jb = lockIf.TryGetBody(rb->bodyID))
                        {
                            if (!jb->IsActive()) continue;
                            const JPH::Vec3 v = jb->GetLinearVelocity();
                            const double spd = std::sqrt(double(v.GetX()) * v.GetX() + double(v.GetY()) * v.GetY() + double(v.GetZ()) * v.GetZ());
                            maxBallSpeedMps = std::max(maxBallSpeedMps, spd);
                            maxBallHeightM = std::max(maxBallHeightM, static_cast<double>(jb->GetPosition().GetY()));
                        }
                    }
                }
                TEST_EXPECT_TRUE(ctx, maxBallSpeedMps < 8.0);
                TEST_EXPECT_TRUE(ctx, maxBallHeightM < 1.5);
                impactWorld.Shutdown();
            }
        }

        // MR8: Field-centric drive facing 180 deg translates +X world (not -X robot-centric)
        {
            std::cout << "  -> MR8: Field-centric swerve command at 180 deg heading\n";
            Core::SimulationWorld fcWorld;
            TEST_EXPECT_TRUE(ctx, fcWorld.Initialize(true));
            Core::RobotSlotConfig cfg;
            cfg.enabled = true;
            cfg.paths = paths;
            cfg.hasExplicitStartPose = false;
            cfg.enableTransports = false;
            std::string err;
            TEST_EXPECT_TRUE(ctx, fcWorld.ConfigureRobotSlot(0, cfg, err));

            constexpr double kPi = std::numbers::pi;
            fcWorld.TeleportRobot(0, glm::dvec3(0.0, 0.0, 0.002), kPi, false);
            const auto* slot = fcWorld.GetSlot(0);
            TEST_EXPECT_NEAR(ctx, slot->outputs.gyroYaw, kPi, 0.02);

            Control::SimInputs inputs;
            inputs.robotEnabled = true;
            for (int step = 0; step < 250; ++step)
            {
                const double yaw = slot->outputs.gyroYaw;
                const double c = std::cos(yaw);
                const double s = std::sin(yaw);
                const double rvx = 3.0 * c + 0.0 * s;
                const double rvy = -3.0 * s + 0.0 * c;
                const double targetAng = std::atan2(rvy, rvx);
                const double speed = std::hypot(rvx, rvy);
                for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
                {
                    const double cur = slot->outputs.cancoderPositionsRot[Robot::DeviceSlotMap::CancoderSlot(m)] * 2.0 * kPi;
                    double errAng = targetAng - cur;
                    while (errAng > kPi) errAng -= 2.0 * kPi;
                    while (errAng < -kPi) errAng += 2.0 * kPi;
                    double driveSign = 1.0;
                    if (std::abs(errAng) > kPi * 0.5)
                    {
                        errAng += (errAng > 0.0) ? -kPi : kPi;
                        driveSign = -1.0;
                    }
                    inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode = Control::MotorControlMode::Voltage;
                    inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = std::clamp(errAng * 10.0, -12.0, 12.0);
                    inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Voltage;
                    inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = std::clamp(driveSign * speed * (12.0 / 5.5) * std::max(0.0, std::cos(errAng)), -12.0, 12.0);
                }
                fcWorld.SetSlotDirectInputs(0, inputs);
                fcWorld.Step(0.005);
            }

            const auto* tc = fcWorld.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(slot->robot.chassisEntity);
            TEST_EXPECT_TRUE(ctx, tc != nullptr);
            if (tc)
            {
                const glm::dvec3 nwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(tc->position));
                TEST_EXPECT_TRUE(ctx, nwu.x > 1.5);
                TEST_EXPECT_TRUE(ctx, std::abs(nwu.y) < 0.5);
            }
            fcWorld.Shutdown();
        }

        // MR9: Robot Comp 2 multi-ball intake -> basket -> funnel -> shooter transit without jamming on Turret_Plate__ignore_ball
        {
            std::cout << "  -> MR9: Robot Comp 2 multi-ball intake -> funnel -> shooter transit\n";
            const std::filesystem::path comp2Dir = "FRCBananaSim/Resources/Robots/Robot Comp 2";
            const std::filesystem::path matPath = "FRCBananaSim/Resources/Config/materials.json";
            if (std::filesystem::exists(comp2Dir / "manifest.json") &&
                std::filesystem::exists(comp2Dir / "sidecar.json") &&
                std::filesystem::exists(matPath))
            {
                Session::RobotPaths c2Paths;
                c2Paths.manifestPath = (comp2Dir / "manifest.json").string();
                c2Paths.sidecarPath = (comp2Dir / "sidecar.json").string();
                c2Paths.materialsPath = matPath.string();
                c2Paths.displayName = "Robot Comp 2";

                Core::SimulationWorld shootWorld;
                // Deterministic single-thread Jolt: multithreaded contact ordering
                // made ball transit run-to-run nondeterministic (MR9 flake).
                TEST_EXPECT_TRUE(ctx, shootWorld.Initialize(true, true));
                Core::RobotSlotConfig cfg;
                cfg.enabled = true;
                cfg.paths = c2Paths;
                cfg.hasExplicitStartPose = false;
                cfg.enableTransports = false;
                std::string err;
                TEST_EXPECT_TRUE(ctx, shootWorld.ConfigureRobotSlot(0, cfg, err));
                shootWorld.TeleportRobot(0, glm::dvec3(0.0, 0.0, 0.002), 0.0, true);

                auto* slot = shootWorld.GetSlot(0);
                auto& scene = shootWorld.GetScene();
                auto* baseCol = slot ? scene.GetComponent<Physics::Components::ColliderComponent>(slot->robot.chassisEntity) : nullptr;
                TEST_EXPECT_TRUE(ctx, baseCol != nullptr);
                bool hasIgnoreBallRole = false;
                if (baseCol)
                {
                    for (const auto& sc : baseCol->subColliders)
                    {
                        if ((sc.GetEffectiveRoleFlags() & static_cast<uint32_t>(Physics::Components::ColliderRoleFlags::IgnoreBall)) != 0)
                        {
                            hasIgnoreBallRole = true;
                            break;
                        }
                    }
                }
                TEST_EXPECT_TRUE(ctx, hasIgnoreBallRole);

                Control::SimInputs inputs;
                inputs.robotEnabled = true;
                // Robot Comp 2 slots: Flywheel(11)=+12, Funnel(12)=+9, BottomBasket(13)=-9.6, FrontIntake(14)=+6, BackIntake(15)=-12
                inputs.motorCommands[8].mode = Control::MotorControlMode::Voltage;  inputs.motorCommands[8].demand = 0.0;
                inputs.motorCommands[10].mode = Control::MotorControlMode::Voltage; inputs.motorCommands[10].demand = 0.0;
                inputs.motorCommands[11].mode = Control::MotorControlMode::Voltage; inputs.motorCommands[11].demand = 12.0;
                inputs.motorCommands[12].mode = Control::MotorControlMode::Voltage; inputs.motorCommands[12].demand = 9.0;
                inputs.motorCommands[13].mode = Control::MotorControlMode::Voltage; inputs.motorCommands[13].demand = -9.6;
                inputs.motorCommands[14].mode = Control::MotorControlMode::Voltage; inputs.motorCommands[14].demand = 6.0;
                inputs.motorCommands[15].mode = Control::MotorControlMode::Voltage; inputs.motorCommands[15].demand = -12.0;
                for (uint32_t sw = 0; sw < Control::SWERVE_MODULE_COUNT; ++sw)
                {
                    inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(sw)].mode = Control::MotorControlMode::Voltage;
                    inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(sw)].demand = 0.0;
                    inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(sw)].mode = Control::MotorControlMode::Voltage;
                    inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(sw)].demand = 0.0;
                }

                for (int w = 0; w < 100; ++w)
                {
                    shootWorld.SetSlotDirectInputs(0, inputs);
                    shootWorld.Step(0.005);
                }

                for (uint32_t sw = 0; sw < Control::SWERVE_MODULE_COUNT; ++sw)
                {
                    inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(sw)].demand = 4.0;
                }

                const glm::dvec3 floorBallsNwu[] = {
                    { 1.00,  0.00, 0.076 },
                    { 1.30, -0.12, 0.076 },
                    { 1.30,  0.12, 0.076 },
                    { 1.65, -0.04, 0.076 },
                };
                std::vector<Core::ECS::Core::Entity> balls;
                for (const auto& p : floorBallsNwu)
                {
                    const glm::vec3 eng = glm::vec3(Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(p));
                    balls.push_back(shootWorld.SpawnFreeGamePiece(eng, glm::vec3(0.0f)));
                }

                std::vector<double> maxZ(balls.size(), 0.0);
                for (int s = 0; s < 800; ++s)
                {
                    if (s == 360)
                    {
                        for (uint32_t sw = 0; sw < Control::SWERVE_MODULE_COUNT; ++sw)
                            inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(sw)].demand = 0.0;
                    }
                    shootWorld.SetSlotDirectInputs(0, inputs);
                    shootWorld.Step(0.005);
                    for (size_t bi = 0; bi < balls.size(); ++bi)
                    {
                        auto* bRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(balls[bi]);
                        if (!bRb || bRb->bodyID.IsInvalid()) continue;
                        const JPH::RVec3 jp = shootWorld.GetJoltContext().GetBodyInterface().GetPosition(bRb->bodyID);
                        const glm::dvec3 nwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(
                            glm::dvec3(jp.GetX(), jp.GetY(), jp.GetZ()));
                        maxZ[bi] = std::max(maxZ[bi], nwu.z);
                    }
                }

                for (size_t bi = 0; bi < maxZ.size(); ++bi)
                {
                    std::cout << "  MR9 ball " << bi << " maxZ=" << maxZ[bi] << " m\n";
                    TEST_EXPECT_TRUE(ctx, maxZ[bi] >= 1.0);
                }
                shootWorld.Shutdown();
            }
        }


        // =============================================================
        // MR10: Roster setup mode - collision off while configuring
        // match start, restored on start/reset. Slot 0 drives
        // straight through slot 1 with setup mode on (slot 1 must
        // not move), then shoves it after collision is restored.
        // =============================================================
        std::cout << "  -> MR10: Setup collision mode drive-through + restore\n";
        {
            Core::SimulationWorld setupWorld;
            TEST_EXPECT_TRUE(ctx, setupWorld.Initialize(true));
            TEST_EXPECT_TRUE(ctx, setupWorld.LoadField(BuildSyntheticMultiRobotField()));
            // On before assembling: slots assembled while setup mode
            // is on must spawn collision-off too.
            setupWorld.SetSetupCollisionMode(true);
            TEST_EXPECT_TRUE(ctx, setupWorld.SetupCollisionMode());

            const struct { Control::AllianceStation station; double x; } setupSlots[2] = {
                { Control::AllianceStation::Blue2, 4.0 },
                { Control::AllianceStation::Red2, 5.25 },
            };
            for (uint32_t sl = 0; sl < 2; ++sl)
            {
                Core::RobotSlotConfig cfg;
                cfg.enabled = true;
                cfg.allianceStation = setupSlots[sl].station;
                cfg.hasExplicitStartPose = true;
                cfg.startXM = setupSlots[sl].x;
                cfg.startYM = 4.0;
                cfg.startHeadingDeg = 0.0;
                cfg.enableTransports = false;
                std::string err;
                TEST_EXPECT_TRUE(ctx, setupWorld.AssembleRobotSlotFromData(
                    sl, loader.GetManifest(), loader.GetSidecar(),
                    loader.GetMaterials(), cfg, err));
                auto* rb = setupWorld.GetScene()
                    .GetComponent<Physics::Components::RigidBodyComponent>(
                        setupWorld.GetSlot(sl)->robot.chassisEntity);
                TEST_EXPECT_TRUE(ctx, rb != nullptr && !rb->bodyID.IsInvalid());
                if (rb && !rb->bodyID.IsInvalid())
                    TEST_EXPECT_EQ(ctx,
                        setupWorld.GetJoltContext().GetBodyInterface()
                            .GetObjectLayer(rb->bodyID),
                        Physics::ObjectLayers::SetupRobot);
                TEST_EXPECT_TRUE(ctx,
                    !setupWorld.GetSlot(sl)->robot.collisionEnabled);
            }

            Control::SimInputs driveSetup;
            driveSetup.robotEnabled = true;
            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
            {
                driveSetup.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode =
                    Control::MotorControlMode::Voltage;
                driveSetup.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = 0.0;
                driveSetup.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode =
                    Control::MotorControlMode::Voltage;
                driveSetup.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = 12.0;
            }
            Control::SimInputs idleSetup;
            idleSetup.robotEnabled = false;
            setupWorld.SetSlotDirectInputs(0, driveSetup);
            setupWorld.SetSlotDirectInputs(1, idleSetup);
            for (int step = 0; step < 500; ++step)
                setupWorld.Step(0.005); // 2.5 s: through slot 1

            auto nwuOf = [&](uint32_t sl) {
                auto* t = setupWorld.GetScene()
                    .GetComponent<Core::ECS::Components::TransformComponent>(
                        setupWorld.GetSlot(sl)->robot.chassisEntity);
                return Field::FieldCoords::EngineToWpiNwu(
                    glm::dvec3(t->position), 16.54, 8.21);
            };
            const glm::dvec3 through0 = nwuOf(0);
            const glm::dvec3 through1 = nwuOf(1);
            std::cout << "  MR10 setup drive-through: slot0 x=" << through0.x
                      << " slot1 x=" << through1.x << "\n";
            TEST_EXPECT_TRUE(ctx, through0.x > 5.7); // past slot 1
            TEST_EXPECT_NEAR(ctx, through1.x, 5.25, 0.05); // unmoved
            TEST_EXPECT_NEAR(ctx, through1.y, 4.0, 0.05);

            // Restore (match start / reset path): full collision.
            setupWorld.SetSetupCollisionMode(false);
            TEST_EXPECT_TRUE(ctx, !setupWorld.SetupCollisionMode());
            auto* rb0 = setupWorld.GetScene()
                .GetComponent<Physics::Components::RigidBodyComponent>(
                    setupWorld.GetSlot(0)->robot.chassisEntity);
            TEST_EXPECT_TRUE(ctx, rb0 != nullptr && !rb0->bodyID.IsInvalid());
            if (rb0 && !rb0->bodyID.IsInvalid())
                TEST_EXPECT_EQ(ctx,
                    setupWorld.GetJoltContext().GetBodyInterface()
                        .GetObjectLayer(rb0->bodyID),
                    Physics::ObjectLayers::Moving);
            TEST_EXPECT_TRUE(ctx,
                setupWorld.GetSlot(0)->robot.collisionEnabled);

            setupWorld.TeleportRobot(0, glm::dvec3(4.0, 4.0, 0.002), 0.0, true);
            setupWorld.TeleportRobot(1, glm::dvec3(5.25, 4.0, 0.002), 0.0, true);
            setupWorld.SetSlotDirectInputs(0, driveSetup);
            setupWorld.SetSlotDirectInputs(1, idleSetup);
            for (int step = 0; step < 300; ++step)
                setupWorld.Step(0.005); // MR2 conditions
            const glm::dvec3 restored1 = nwuOf(1);
            std::cout << "  MR10 restored collision: slot1 x=" << restored1.x
                      << "\n";
            TEST_EXPECT_TRUE(ctx, restored1.x > 5.4); // shoved again
            setupWorld.Shutdown();
        }

        std::cout << "[PASS] MultiRobotWorldTest\n";
    }
}
