/**
 * @file ConfiguratorTest.cpp
 * @brief Implementation of test suite for SidecarConfigurator document model, auto-generator, and linter.
 */

#include "ConfiguratorTest.h"
#include "TestFramework.h"
#include "Tools/Configurator/ConfiguratorState.h"
#include "Tools/Configurator/Panels/ConfiguratorWidgets.h"
#include "Tools/Configurator/Panels/CADViewportPanel.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Schema/RobotSidecarSerializer.h"
#include "Core/ECS/Core/Scene.h"
#include "Physics/JoltContext.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Physics/Components/JointComponent.h"

#include <filesystem>
#include <fstream>
#include <iostream>

namespace FRCBananaSim::Tests
{
    using namespace Tools::Configurator;
    using namespace Robot::Schema;

    void RunConfiguratorTest(TestContext& ctx)
    {
        std::cout << "[RUN ] ConfiguratorTest\n";

        std::string refPath = "FRCBananaSim/Resources/Robots/Reference2026";
        if (!std::filesystem::exists(refPath))
        {
            refPath = "../FRCBananaSim/Resources/Robots/Reference2026";
        }

        // =============================================================
        // 1. CF1: CAD Folder Ingestion & Model Binding
        // =============================================================
        {
            std::cout << "  -> CF1: CAD Folder Ingestion & Model Binding\n";

            ConfiguratorState state;
            bool ok = state.LoadCADFolder(refPath);
            TEST_EXPECT_TRUE(ctx, ok);
            TEST_EXPECT_TRUE(ctx, state.isCadLoaded);
            TEST_EXPECT_TRUE(ctx, state.isSidecarLoaded);

            TEST_EXPECT_EQ(ctx, state.manifest.links.size(), static_cast<size_t>(9));
            TEST_EXPECT_EQ(ctx, state.manifest.joints.size(), static_cast<size_t>(7));

            // Reference2026 has zero linter errors
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // TestAssembly2026 Ingestion (Verifies small component inertia tensors like 'wheels')
            std::string testPath = "FRCBananaSim/Resources/Robots/TestAssembly2026";
            if (!std::filesystem::exists(testPath))
            {
                testPath = "../FRCBananaSim/Resources/Robots/TestAssembly2026";
            }
            if (std::filesystem::exists(testPath))
            {
                ConfiguratorState testState;
                bool testOk = testState.LoadCADFolder(testPath);
                TEST_EXPECT_TRUE(ctx, testOk);
                TEST_EXPECT_TRUE(ctx, testState.isCadLoaded);
                TEST_EXPECT_TRUE(ctx, testState.manifest.FindLink("wheels") != nullptr);

                // Auto-generate clean starter sidecar specifically matching TestAssembly2026
                testState.AutoGenerateStarterSidecar();
                testState.SaveSidecar(testPath + "/sidecar.json");

                // Reload and verify 0 linter errors
                ConfiguratorState verifyState;
                bool verifyOk = verifyState.LoadCADFolder(testPath);
                TEST_EXPECT_TRUE(ctx, verifyOk);
                TEST_EXPECT_TRUE(ctx, verifyState.linterErrors.empty());
            }
        }

        // =============================================================
        // 2. CF2: Auto-Generate Starter Sidecar Bootstrap
        // =============================================================
        {
            std::cout << "  -> CF2: Auto-Generate Starter Sidecar Bootstrap\n";

            ConfiguratorState state;
            std::string manifestFile = refPath + "/manifest.json";
            bool ok = state.LoadManifest(manifestFile);
            TEST_EXPECT_TRUE(ctx, ok);
            TEST_EXPECT_TRUE(ctx, state.isCadLoaded);
            TEST_EXPECT_FALSE(ctx, state.isSidecarLoaded);

            state.AutoGenerateStarterSidecar();
            TEST_EXPECT_TRUE(ctx, state.isSidecarLoaded);

            // Verify Swerve Generation
            TEST_EXPECT_EQ(ctx, state.sidecar.swerve.modules.size(), static_cast<size_t>(4));
            TEST_EXPECT_EQ(ctx, state.sidecar.swerve.driveMotorPreset, "KrakenX60");
            TEST_EXPECT_EQ(ctx, state.sidecar.swerve.steerMotorPreset, "KrakenX44");

            // Verify Mechanism Generation
            TEST_EXPECT_TRUE(ctx, !state.sidecar.mechanisms.empty());
            bool foundArm = false;
            bool foundElev = false;
            for (const auto& mech : state.sidecar.mechanisms)
            {
                if (mech.role == "arm" || mech.role == "wrist") foundArm = true;
                if (mech.role == "elevator") foundElev = true;
            }
            TEST_EXPECT_TRUE(ctx, foundArm);
            TEST_EXPECT_TRUE(ctx, foundElev);

            // Verify IMU Sensor Generation
            TEST_EXPECT_TRUE(ctx, !state.sidecar.sensors.empty());
            TEST_EXPECT_EQ(ctx, state.sidecar.sensors[0].type, "imu_pigeon2");

            // Auto-generated sidecar must pass live linter with 0 errors
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());
        }

        // =============================================================
        // 3. CF3: Live Schema Linter Diagnostics
        // =============================================================
        {
            std::cout << "  -> CF3: Live Schema Linter Diagnostics\n";

            ConfiguratorState state;
            state.LoadCADFolder(refPath);
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // A. Trigger CAN ID Collision
            uint32_t origCanId = state.sidecar.sensors[0].canId;
            state.sidecar.sensors[0].canId = state.sidecar.swerve.modules[0].cancoderId;
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());
            bool foundCanCollision = false;
            for (const auto& err : state.linterErrors)
            {
                if (err.find("CAN ID Collision") != std::string::npos) foundCanCollision = true;
            }
            TEST_EXPECT_TRUE(ctx, foundCanCollision);

            // Revert CAN collision
            state.sidecar.sensors[0].canId = origCanId;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // B. Trigger Orphan Joint Reference
            state.sidecar.mechanisms[0].targetJoint = "non_existent_joint_xyz";
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());
            bool foundOrphan = false;
            for (const auto& err : state.linterErrors)
            {
                if (err.find("Orphan Joint Reference") != std::string::npos) foundOrphan = true;
            }
            TEST_EXPECT_TRUE(ctx, foundOrphan);

            // Revert orphan joint
            state.sidecar.mechanisms[0].targetJoint = state.manifest.joints[0].name;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // C. Trigger Differential Wrist Non-Revolute Joint Error
            MechanismConfig diffMech;
            diffMech.name = "invalid_diff";
            diffMech.role = "differential";
            diffMech.targetJoints = { "elevator_stage1_slider", "arm_shoulder_hinge" }; // Prismatic + Revolute
            state.sidecar.mechanisms.push_back(diffMech);

            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());
            bool foundDiffError = false;
            for (const auto& err : state.linterErrors)
            {
                if (err.find("must be revolute") != std::string::npos) foundDiffError = true;
            }
            TEST_EXPECT_TRUE(ctx, foundDiffError);
        }

        // =============================================================
        // 4. CF4: Save and Reload Round-Trip Serialization
        // =============================================================
        {
            std::cout << "  -> CF4: Save and Reload Round-Trip Serialization\n";

            ConfiguratorState state;
            state.LoadCADFolder(refPath);
            state.AutoGenerateStarterSidecar();

            std::string tempOut = "test_starter_sidecar.json";
            bool saved = state.SaveSidecar(tempOut);
            TEST_EXPECT_TRUE(ctx, saved);
            TEST_EXPECT_TRUE(ctx, std::filesystem::exists(tempOut));

            // Reload via standard loader
            RobotSchemaLoader loader;
            bool reloaded = loader.LoadSidecarFromFile(tempOut);
            TEST_EXPECT_TRUE(ctx, reloaded);

            const auto& loadedSidecar = loader.GetSidecar();
            TEST_EXPECT_EQ(ctx, loadedSidecar.swerve.modules.size(), static_cast<size_t>(4));
            TEST_EXPECT_EQ(ctx, loadedSidecar.mechanisms.size(), state.sidecar.mechanisms.size());
            TEST_EXPECT_EQ(ctx, loadedSidecar.sensors.size(), state.sidecar.sensors.size());

            // Cleanup
            std::filesystem::remove(tempOut);
        }

        // =============================================================
        // 5. CF5: Load and Validate TestAssembly2026 (User Robot)
        // =============================================================
        {
            std::cout << "  -> CF5: Load and Validate TestAssembly2026 (User Robot)\n";

            std::string testPath = "FRCBananaSim/Resources/Robots/TestAssembly2026";
            if (!std::filesystem::exists(testPath))
            {
                testPath = "../FRCBananaSim/Resources/Robots/TestAssembly2026";
            }

            ConfiguratorState state;
            bool loaded = state.LoadCADFolder(testPath);
            TEST_EXPECT_TRUE(ctx, loaded);
            TEST_EXPECT_TRUE(ctx, state.isCadLoaded);
            TEST_EXPECT_TRUE(ctx, state.isSidecarLoaded);
            TEST_EXPECT_TRUE(ctx, state.manifest.links.size() >= 14);
            TEST_EXPECT_TRUE(ctx, state.manifest.joints.size() >= 13);

            state.RunLinter();
            if (!state.linterErrors.empty())
            {
                std::cout << "Linter errors for TestAssembly2026:\n";
                for (const auto& err : state.linterErrors)
                {
                    std::cout << "  - " << err << "\n";
                }
            }
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());
        }

        // =============================================================
        // 5b. CF5b: Load and Validate Robot Comp 2
        // =============================================================
        {
            std::cout << "  -> CF5b: Load and Validate Robot Comp 2\n";

            std::string comp2Path = "FRCBananaSim/Resources/Robots/Robot Comp 2";
            if (!std::filesystem::exists(comp2Path))
            {
                comp2Path = "../FRCBananaSim/Resources/Robots/Robot Comp 2";
            }

            if (std::filesystem::exists(comp2Path))
            {
                ConfiguratorState state;
                bool loaded = state.LoadCADFolder(comp2Path);
                TEST_EXPECT_TRUE(ctx, loaded);
                TEST_EXPECT_TRUE(ctx, state.isCadLoaded);
                TEST_EXPECT_TRUE(ctx, state.isSidecarLoaded);

                state.RunLinter();
                if (!state.linterErrors.empty())
                {
                    std::cout << "Linter errors for Robot Comp 2:\n";
                    for (const auto& err : state.linterErrors)
                    {
                        std::cout << "  - " << err << "\n";
                    }
                }
                TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());
            }
        }

        // =============================================================
        // 6. CF6: Swerve Drivetrain Configuration & Caliper Calculator
        // =============================================================
        {
            std::cout << "  -> CF6: Swerve Drivetrain Configuration & Caliper Calculator\n";

            ConfiguratorState state;
            state.LoadCADFolder(refPath);
            state.AutoGenerateStarterSidecar();

            // Calibrate swerve to SDS MK4i L2
            state.sidecar.swerve.driveGearRatio = 6.75;
            state.sidecar.swerve.steerGearRatio = 21.428;
            state.sidecar.swerve.driveMotorPreset = "Falcon500";
            state.sidecar.swerve.steerMotorPreset = "KrakenX44";

            // Caliper wear measurement: 3.92 inches measured on worn tread
            double caliperInches = 3.92;
            state.sidecar.swerve.wheelRadiusM = (caliperInches * 0.0254) / 2.0;
            TEST_EXPECT_NEAR(ctx, state.sidecar.swerve.wheelRadiusM, 0.049784, 1e-4);

            // Re-run linter, must be valid
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // Introduce deliberate CAN collision on swerve modules
            state.sidecar.swerve.modules[0].driveCanId = state.sidecar.swerve.modules[1].driveCanId;
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());

            // Revert CAN collision
            state.sidecar.swerve.modules[0].driveCanId = 1;
            state.sidecar.swerve.modules[1].driveCanId = 3;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());
        }

        // =============================================================
        // 7. CF7: Mass Reconciliation & Ballast Calibration
        // =============================================================
        {
            std::cout << "  -> CF7: Mass Reconciliation & Ballast Calibration\n";

            ConfiguratorState state;
            state.LoadCADFolder(refPath);
            state.AutoGenerateStarterSidecar();

            // Enable mass reconciliation
            state.sidecar.massReconciliation.enabled = true;
            state.sidecar.massReconciliation.linkMassMultiplier = 1.05;
            state.sidecar.massReconciliation.unmodeledBallast.targetLink = "base_link";
            state.sidecar.massReconciliation.unmodeledBallast.massKg = 3.25;
            state.sidecar.massReconciliation.unmodeledBallast.offsetM = { 0.05, 0.0, -0.02 };

            // Save to temporary file
            std::string tempSidecar = "test_reconciled_sidecar.json";
            bool saved = state.SaveSidecar(tempSidecar);
            TEST_EXPECT_TRUE(ctx, saved);

            // Reload via RobotSchemaLoader
            RobotSchemaLoader loader;
            bool reloaded = loader.LoadSidecarFromFile(tempSidecar);
            TEST_EXPECT_TRUE(ctx, reloaded);

            const auto& sidecar = loader.GetSidecar();
            TEST_EXPECT_TRUE(ctx, sidecar.massReconciliation.enabled);
            TEST_EXPECT_NEAR(ctx, sidecar.massReconciliation.linkMassMultiplier, 1.05, 1e-6);
            TEST_EXPECT_EQ(ctx, sidecar.massReconciliation.unmodeledBallast.targetLink, "base_link");
            TEST_EXPECT_NEAR(ctx, sidecar.massReconciliation.unmodeledBallast.massKg, 3.25, 1e-6);
            TEST_EXPECT_NEAR(ctx, sidecar.massReconciliation.unmodeledBallast.offsetM.x, 0.05, 1e-6);

            // Test linter error on invalid ballast target link
            state.sidecar.massReconciliation.unmodeledBallast.targetLink = "non_existent_link";
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());

            // Cleanup
            std::filesystem::remove(tempSidecar);
        }

        // =============================================================
        // 8. CF8: Mechanism Configuration, Multi-Controller & Round-Trip
        // =============================================================
        {
            std::cout << "  -> CF8: Mechanism Configuration, Multi-Controller & Round-Trip\n";

            ConfiguratorState state;
            state.LoadCADFolder(refPath);
            state.AutoGenerateStarterSidecar();

            // Clear auto-generated mechanisms to test manual authoring
            state.sidecar.mechanisms.clear();

            // 1. Arm with multi-controller
            MechanismConfig arm;
            arm.name = "arm";
            arm.role = "arm";
            arm.targetJoint = "arm_shoulder_hinge";
            arm.gearRatio = 64.0;
            arm.efficiency = 0.95;
            arm.coulombFriction = 0.15;
            arm.viscousDamping = 0.05;
            arm.motorPreset = "KrakenX60";
            arm.statorCurrentLimitA = 80.0;
            arm.supplyCurrentLimitA = 40.0;
            arm.controllers = {
                { "CTRE_TalonFX", 11, "rio", false, "leader" },
                { "CTRE_TalonFX", 12, "rio", true, "follower" }
            };
            state.sidecar.mechanisms.push_back(arm);

            // 2. Add dynamic flywheel mechanism (Q4 Fix)
            MechanismConfig flywheel;
            flywheel.name = "shooter_flywheel";
            flywheel.role = "flywheel";
            flywheel.parentLink = "wrist_link";
            flywheel.visualLink = "wrist_link";
            flywheel.flywheelInertiaKgm2 = 0.0035;
            flywheel.spinAxis = { 0.0, 1.0, 0.0 };
            flywheel.mountOffsetM = { 0.04, 0.02, -0.01 };
            flywheel.controllers = {
                { "CTRE_TalonFX", 15, "rio", false, "leader" }
            };
            state.sidecar.mechanisms.push_back(flywheel);

            // 3. Add elevator with spool and spring assist
            MechanismConfig elevator;
            elevator.name = "climber_elevator";
            elevator.role = "elevator";
            elevator.targetJoint = "elevator_stage1_slider";
            elevator.gearRatio = 12.0;
            elevator.drumRadiusM = 0.022;
            elevator.springAssist.type = "constant_force";
            elevator.springAssist.forceN = 55.0;
            elevator.controllers = {
                { "REV_SparkMax", 16, "rio", false, "leader" }
            };
            state.sidecar.mechanisms.push_back(elevator);

            // Run linter - must be valid
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // Deliberate orphan joint error check
            MechanismConfig orphanMech;
            orphanMech.name = "orphan_arm";
            orphanMech.role = "arm";
            orphanMech.targetJoint = "non_existent_hinge";
            state.sidecar.mechanisms.push_back(orphanMech);
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());

            // Remove orphan
            state.sidecar.mechanisms.pop_back();
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // Save to temp file
            std::string tempSidecar = "test_mechanisms_sidecar.json";
            bool saved = state.SaveSidecar(tempSidecar);
            TEST_EXPECT_TRUE(ctx, saved);

            // Reload via RobotSchemaLoader
            RobotSchemaLoader loader;
            bool reloaded = loader.LoadSidecarFromFile(tempSidecar);
            TEST_EXPECT_TRUE(ctx, reloaded);

            const auto* loadedArm = loader.GetSidecar().FindMechanism("arm");
            TEST_EXPECT_TRUE(ctx, loadedArm != nullptr);
            if (loadedArm)
            {
                TEST_EXPECT_NEAR(ctx, loadedArm->gearRatio, 64.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, loadedArm->efficiency, 0.95, 1e-6);
                TEST_EXPECT_NEAR(ctx, loadedArm->coulombFriction, 0.15, 1e-6);
                TEST_EXPECT_EQ(ctx, loadedArm->controllers.size(), 2);
                if (loadedArm->controllers.size() == 2)
                {
                    TEST_EXPECT_EQ(ctx, loadedArm->controllers[0].canId, 11);
                    TEST_EXPECT_EQ(ctx, loadedArm->controllers[1].canId, 12);
                    TEST_EXPECT_TRUE(ctx, loadedArm->controllers[1].inverted);
                }
            }

            const auto* loadedFlywheel = loader.GetSidecar().FindMechanism("shooter_flywheel");
            TEST_EXPECT_TRUE(ctx, loadedFlywheel != nullptr);
            if (loadedFlywheel)
            {
                TEST_EXPECT_NEAR(ctx, loadedFlywheel->flywheelInertiaKgm2, 0.0035, 1e-6);
                TEST_EXPECT_NEAR(ctx, loadedFlywheel->mountOffsetM.x, 0.04, 1e-6);
                TEST_EXPECT_NEAR(ctx, loadedFlywheel->mountOffsetM.y, 0.02, 1e-6);
                TEST_EXPECT_NEAR(ctx, loadedFlywheel->mountOffsetM.z, -0.01, 1e-6);
            }

            const auto* loadedElevator = loader.GetSidecar().FindMechanism("climber_elevator");
            TEST_EXPECT_TRUE(ctx, loadedElevator != nullptr);
            if (loadedElevator)
            {
                TEST_EXPECT_NEAR(ctx, loadedElevator->drumRadiusM, 0.022, 1e-6);
                TEST_EXPECT_NEAR(ctx, loadedElevator->springAssist.forceN, 55.0, 1e-6);
            }

            // Cleanup
            std::filesystem::remove(tempSidecar);
        }

        // =============================================================
        // 9. CF9: Recent Robots History MRU & Persistence
        // =============================================================
        {
            std::cout << "  -> CF9: Recent Robots History MRU & Persistence\n";

            // Path equivalence tests
            TEST_EXPECT_TRUE(ctx, ConfiguratorState::ArePathsEquivalent("C:/Robots/Alpha", "C:\\Robots\\Alpha"));
            TEST_EXPECT_TRUE(ctx, ConfiguratorState::ArePathsEquivalent("C:/Robots/Alpha/", "C:/Robots/Alpha"));
            TEST_EXPECT_TRUE(ctx, ConfiguratorState::ArePathsEquivalent("C:/Robots/alpha", "C:/Robots/ALPHA"));
            TEST_EXPECT_FALSE(ctx, ConfiguratorState::ArePathsEquivalent("C:/Robots/Alpha", "C:/Robots/Beta"));

            std::string tempSettings = "test_configurator_settings.json";
            std::filesystem::remove(tempSettings);

            // Initially empty
            auto recents = ConfiguratorState::GetRecentRobots(tempSettings);
            TEST_EXPECT_EQ(ctx, recents.size(), static_cast<size_t>(0));

            // Add 1st robot
            ConfiguratorState::AddRecentRobot("C:/Robots/Robot1", tempSettings);
            recents = ConfiguratorState::GetRecentRobots(tempSettings);
            TEST_EXPECT_EQ(ctx, recents.size(), static_cast<size_t>(1));
            TEST_EXPECT_EQ(ctx, recents[0], std::string("C:/Robots/Robot1"));

            // Add 2nd robot
            ConfiguratorState::AddRecentRobot("C:/Robots/Robot2", tempSettings);
            recents = ConfiguratorState::GetRecentRobots(tempSettings);
            TEST_EXPECT_EQ(ctx, recents.size(), static_cast<size_t>(2));
            TEST_EXPECT_EQ(ctx, recents[0], std::string("C:/Robots/Robot2"));
            TEST_EXPECT_EQ(ctx, recents[1], std::string("C:/Robots/Robot1"));

            // Add 3rd robot
            ConfiguratorState::AddRecentRobot("C:/Robots/Robot3", tempSettings);
            recents = ConfiguratorState::GetRecentRobots(tempSettings);
            TEST_EXPECT_EQ(ctx, recents.size(), static_cast<size_t>(3));
            TEST_EXPECT_EQ(ctx, recents[0], std::string("C:/Robots/Robot3"));
            TEST_EXPECT_EQ(ctx, recents[1], std::string("C:/Robots/Robot2"));
            TEST_EXPECT_EQ(ctx, recents[2], std::string("C:/Robots/Robot1"));

            // Re-add 2nd robot (with backslashes) -> should move to front without duplicating
            ConfiguratorState::AddRecentRobot("C:\\Robots\\Robot2", tempSettings);
            recents = ConfiguratorState::GetRecentRobots(tempSettings);
            TEST_EXPECT_EQ(ctx, recents.size(), static_cast<size_t>(3));
            TEST_EXPECT_TRUE(ctx, ConfiguratorState::ArePathsEquivalent(recents[0], "C:/Robots/Robot2"));
            TEST_EXPECT_TRUE(ctx, ConfiguratorState::ArePathsEquivalent(recents[1], "C:/Robots/Robot3"));
            TEST_EXPECT_TRUE(ctx, ConfiguratorState::ArePathsEquivalent(recents[2], "C:/Robots/Robot1"));

            // Add 4th robot -> should truncate to 3, dropping Robot1
            ConfiguratorState::AddRecentRobot("C:/Robots/Robot4", tempSettings);
            recents = ConfiguratorState::GetRecentRobots(tempSettings);
            TEST_EXPECT_EQ(ctx, recents.size(), static_cast<size_t>(3));
            TEST_EXPECT_TRUE(ctx, ConfiguratorState::ArePathsEquivalent(recents[0], "C:/Robots/Robot4"));
            TEST_EXPECT_TRUE(ctx, ConfiguratorState::ArePathsEquivalent(recents[1], "C:/Robots/Robot2"));
            TEST_EXPECT_TRUE(ctx, ConfiguratorState::ArePathsEquivalent(recents[2], "C:/Robots/Robot3"));

            // Real robot paths equivalence with relative prefixes (e.g. ../ and ../../)
            TEST_EXPECT_TRUE(ctx, ConfiguratorState::ArePathsEquivalent(
                "FRCBananaSim/Resources/Robots/Reference2026",
                "../../FRCBananaSim/Resources/Robots/Reference2026"));

            // Cleanup
            std::filesystem::remove(tempSettings);
        }

        // =============================================================
        // 10. CF10: 2-DOF Differential Wrists, Couplings & Schema Serialization
        // =============================================================
        {
            std::cout << "  -> CF10: 2-DOF Differential Wrists, Couplings & Schema Serialization\n";

            ConfiguratorState state;
            bool ok = state.LoadCADFolder(refPath);
            TEST_EXPECT_TRUE(ctx, ok);

            // 1. Differential Mechanism Validation
            MechanismConfig diffWrist;
            diffWrist.name = "diff_wrist";
            diffWrist.role = "differential";
            diffWrist.differentialType = "symmetric_bevel";
            diffWrist.gearRatios = { 45.0, 35.0 };
            diffWrist.coulombFrictions = { 0.12, 0.10 };
            diffWrist.viscousDampings = { 0.04, 0.03 };
            diffWrist.motorPresets = { "KrakenX60", "Falcon500" };
            diffWrist.actuatorTypes = { "can_motor", "can_motor" };
            diffWrist.statorCurrentLimits = { 65.0, 55.0 };
            diffWrist.supplyCurrentLimits = { 40.0, 35.0 };

            // Deliberate invalid test: targetJoints with a prismatic joint
            diffWrist.targetJoints = { "elevator_stage1_slider", "arm_wrist_hinge" };
            state.sidecar.mechanisms.push_back(diffWrist);
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty()); // Must fail because elevator_stage1_slider is not revolute

            // Fix with valid revolute joints
            state.sidecar.mechanisms.back().targetJoints = { "arm_shoulder_hinge", "arm_wrist_hinge" };
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // Add dual controllers
            ControllerConfig ctrlA;
            ctrlA.canId = 15;
            ctrlA.vendor = "CTRE_TalonFX";
            ctrlA.canBus = "rio";
            ctrlA.role = "leader";
            ControllerConfig ctrlB;
            ctrlB.canId = 16;
            ctrlB.vendor = "CTRE_TalonFX";
            ctrlB.canBus = "rio";
            ctrlB.role = "follower";
            ctrlB.inverted = true;
            state.sidecar.mechanisms.back().controllers = { ctrlA, ctrlB };

            // 2. Power Coupling
            state.sidecar.couplings.clear(); // Clear initial couplings to test dedicated authoring and reload
            CouplingConfig pCoup;
            pCoup.name = "intake_sync";
            pCoup.type = "power_coupling";
            pCoup.powerCoupling.transmissionType = "belt";
            pCoup.powerCoupling.masterJoint = "arm_shoulder_hinge";
            pCoup.powerCoupling.slaveJoint = "arm_shoulder_hinge"; // Deliberate self-coupling error
            state.sidecar.couplings.push_back(pCoup);
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());

            // Fix slave joint
            state.sidecar.couplings.back().powerCoupling.slaveJoint = "arm_wrist_hinge";
            state.sidecar.couplings.back().powerCoupling.ratio = 2.5;
            state.sidecar.couplings.back().powerCoupling.inverted = true;
            state.sidecar.couplings.back().powerCoupling.efficiency = 0.97;
            state.sidecar.couplings.back().powerCoupling.backlashRad = 0.005;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 3. Elevator Cascade Coupling
            CouplingConfig cCoup;
            cCoup.name = "rigged_elevator";
            cCoup.type = "elevator_cascade";

            // Deliberate invalid test: non-prismatic joint in cascade
            StageCouplingConfig badStage;
            badStage.joint = "arm_shoulder_hinge";
            badStage.multiplier = 1.0;
            cCoup.cascadeStages.push_back(badStage);
            state.sidecar.couplings.push_back(cCoup);
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());

            // Fix with valid prismatic joints
            state.sidecar.couplings.back().cascadeStages.clear();
            StageCouplingConfig stage1{ "elevator_stage1_slider", 1.0 };
            StageCouplingConfig stage2{ "elevator_carriage_slider", 2.0 };
            state.sidecar.couplings.back().cascadeStages = { stage1, stage2 };
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 4. Four-Bar Linkage Loop
            CouplingConfig fbCoup;
            fbCoup.name = "intake_fourbar";
            fbCoup.type = "four_bar_loop";
            fbCoup.fourBar.crankJoint = "fourbar_crank_hinge";
            fbCoup.fourBar.couplerJoint = "fourbar_coupler_hinge";
            fbCoup.fourBar.followerJoint = "fourbar_follower_hinge";
            fbCoup.fourBar.closureParentLink = "base_link";
            fbCoup.fourBar.closureChildLink = "intake_coupler_link";
            fbCoup.fourBar.closureParentAnchorM = { 0.15, 0.0, 0.25 };
            fbCoup.fourBar.closureChildAnchorM = { 0.05, 0.0, 0.0 };
            fbCoup.fourBar.closureAxis = { 0.0, 1.0, 0.0 };
            state.sidecar.couplings.push_back(fbCoup);
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 5. Round-Trip Serialization & Verification
            std::string tempSidecar = "test_cf10_sidecar.json";
            bool saved = state.SaveSidecar(tempSidecar);
            TEST_EXPECT_TRUE(ctx, saved);

            RobotSchemaLoader loader;
            bool reloaded = loader.LoadSidecarFromFile(tempSidecar);
            TEST_EXPECT_TRUE(ctx, reloaded);

            // Verify Differential
            const auto* loadedDiff = loader.GetSidecar().FindMechanism("diff_wrist");
            TEST_EXPECT_TRUE(ctx, loadedDiff != nullptr);
            if (loadedDiff)
            {
                TEST_EXPECT_EQ(ctx, loadedDiff->role, std::string("differential"));
                TEST_EXPECT_EQ(ctx, loadedDiff->differentialType, std::string("symmetric_bevel"));
                TEST_EXPECT_EQ(ctx, loadedDiff->targetJoints.size(), static_cast<size_t>(2));
                if (loadedDiff->targetJoints.size() == 2)
                {
                    TEST_EXPECT_EQ(ctx, loadedDiff->targetJoints[0], std::string("arm_shoulder_hinge"));
                    TEST_EXPECT_EQ(ctx, loadedDiff->targetJoints[1], std::string("arm_wrist_hinge"));
                }
                TEST_EXPECT_EQ(ctx, loadedDiff->gearRatios.size(), static_cast<size_t>(2));
                if (loadedDiff->gearRatios.size() == 2)
                {
                    TEST_EXPECT_NEAR(ctx, loadedDiff->gearRatios[0], 45.0, 1e-6);
                    TEST_EXPECT_NEAR(ctx, loadedDiff->gearRatios[1], 35.0, 1e-6);
                }
                TEST_EXPECT_EQ(ctx, loadedDiff->controllers.size(), static_cast<size_t>(2));
                if (loadedDiff->controllers.size() == 2)
                {
                    TEST_EXPECT_EQ(ctx, loadedDiff->controllers[0].canId, 15);
                    TEST_EXPECT_EQ(ctx, loadedDiff->controllers[1].canId, 16);
                    TEST_EXPECT_TRUE(ctx, loadedDiff->controllers[1].inverted);
                }
                TEST_EXPECT_EQ(ctx, loadedDiff->motorPresets.size(), static_cast<size_t>(2));
                if (loadedDiff->motorPresets.size() == 2)
                {
                    TEST_EXPECT_EQ(ctx, loadedDiff->motorPresets[0], std::string("KrakenX60"));
                    TEST_EXPECT_EQ(ctx, loadedDiff->motorPresets[1], std::string("Falcon500"));
                }
                TEST_EXPECT_EQ(ctx, loadedDiff->statorCurrentLimits.size(), static_cast<size_t>(2));
                if (loadedDiff->statorCurrentLimits.size() == 2)
                {
                    TEST_EXPECT_NEAR(ctx, loadedDiff->statorCurrentLimits[0], 65.0, 1e-6);
                    TEST_EXPECT_NEAR(ctx, loadedDiff->statorCurrentLimits[1], 55.0, 1e-6);
                }
                TEST_EXPECT_EQ(ctx, loadedDiff->supplyCurrentLimits.size(), static_cast<size_t>(2));
                if (loadedDiff->supplyCurrentLimits.size() == 2)
                {
                    TEST_EXPECT_NEAR(ctx, loadedDiff->supplyCurrentLimits[0], 40.0, 1e-6);
                    TEST_EXPECT_NEAR(ctx, loadedDiff->supplyCurrentLimits[1], 35.0, 1e-6);
                }
            }

            // Verify Couplings
            TEST_EXPECT_EQ(ctx, loader.GetSidecar().couplings.size(), static_cast<size_t>(3));
            const auto* loadedPower = loader.GetSidecar().FindCoupling("intake_sync");
            TEST_EXPECT_TRUE(ctx, loadedPower != nullptr);
            if (loadedPower)
            {
                TEST_EXPECT_EQ(ctx, loadedPower->type, std::string("power_coupling"));
                TEST_EXPECT_EQ(ctx, loadedPower->powerCoupling.masterJoint, std::string("arm_shoulder_hinge"));
                TEST_EXPECT_EQ(ctx, loadedPower->powerCoupling.slaveJoint, std::string("arm_wrist_hinge"));
                TEST_EXPECT_NEAR(ctx, loadedPower->powerCoupling.ratio, 2.5, 1e-6);
                TEST_EXPECT_TRUE(ctx, loadedPower->powerCoupling.inverted);
                TEST_EXPECT_NEAR(ctx, loadedPower->powerCoupling.efficiency, 0.97, 1e-6);
                TEST_EXPECT_NEAR(ctx, loadedPower->powerCoupling.backlashRad, 0.005, 1e-6);
            }

            const auto* loadedCascade = loader.GetSidecar().FindCoupling("rigged_elevator");
            TEST_EXPECT_TRUE(ctx, loadedCascade != nullptr);
            if (loadedCascade)
            {
                TEST_EXPECT_EQ(ctx, loadedCascade->type, std::string("elevator_cascade"));
                TEST_EXPECT_EQ(ctx, loadedCascade->cascadeStages.size(), static_cast<size_t>(2));
                if (loadedCascade->cascadeStages.size() == 2)
                {
                    TEST_EXPECT_EQ(ctx, loadedCascade->cascadeStages[0].joint, std::string("elevator_stage1_slider"));
                    TEST_EXPECT_NEAR(ctx, loadedCascade->cascadeStages[0].multiplier, 1.0, 1e-6);
                    TEST_EXPECT_EQ(ctx, loadedCascade->cascadeStages[1].joint, std::string("elevator_carriage_slider"));
                    TEST_EXPECT_NEAR(ctx, loadedCascade->cascadeStages[1].multiplier, 2.0, 1e-6);
                }
            }

            const auto* loadedFB = loader.GetSidecar().FindCoupling("intake_fourbar");
            TEST_EXPECT_TRUE(ctx, loadedFB != nullptr);
            if (loadedFB)
            {
                TEST_EXPECT_EQ(ctx, loadedFB->type, std::string("four_bar_loop"));
                TEST_EXPECT_EQ(ctx, loadedFB->fourBar.crankJoint, std::string("fourbar_crank_hinge"));
                TEST_EXPECT_EQ(ctx, loadedFB->fourBar.couplerJoint, std::string("fourbar_coupler_hinge"));
                TEST_EXPECT_EQ(ctx, loadedFB->fourBar.followerJoint, std::string("fourbar_follower_hinge"));
                TEST_EXPECT_EQ(ctx, loadedFB->fourBar.closureParentLink, std::string("base_link"));
                TEST_EXPECT_EQ(ctx, loadedFB->fourBar.closureChildLink, std::string("intake_coupler_link"));
                TEST_EXPECT_NEAR(ctx, loadedFB->fourBar.closureParentAnchorM.x, 0.15, 1e-6);
                TEST_EXPECT_NEAR(ctx, loadedFB->fourBar.closureAxis.y, 1.0, 1e-6);
            }

            // Cleanup
            std::filesystem::remove(tempSidecar);
        }

        // =============================================================
        // 11. CF11: Sensor Suite Panel, Multi-Bus IMU/DIO/Analog & Linter Diagnostics
        // =============================================================
        {
            std::cout << "  -> CF11: Sensor Suite Panel, Multi-Bus IMU/DIO/Analog & Linter Diagnostics\n";

            ConfiguratorState state;
            bool ok = state.LoadCADFolder(refPath);
            TEST_EXPECT_TRUE(ctx, ok);

            state.sidecar.sensors.clear();

            // 1. CANcoder with deliberate orphan joint
            SensorConfig badCancoder;
            badCancoder.name = "wrist_encoder";
            badCancoder.type = "cancoder";
            badCancoder.canId = 22;
            badCancoder.bus = "rio";
            badCancoder.targetJoint = "non_existent_joint_xyz";
            state.sidecar.sensors.push_back(badCancoder);
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty()); // Must fail orphan joint check

            // Fix target joint to valid revolute joint
            state.sidecar.sensors.back().targetJoint = "arm_wrist_hinge";
            state.sidecar.sensors.back().sensorToMechanismRatio = 1.5;
            state.sidecar.sensors.back().offsetRad = 0.25;
            state.sidecar.sensors.back().inverted = true;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 2. Optical Beam Break with deliberate orphan parent link
            SensorConfig badBeamBreak;
            badBeamBreak.name = "intake_sensor";
            badBeamBreak.type = "beam_break";
            badBeamBreak.dioChannel = 0;
            badBeamBreak.parentLink = "invalid_link_404";
            state.sidecar.sensors.push_back(badBeamBreak);
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty()); // Must fail orphan link check

            // Fix parent link (Reference2026 defines intake_coupler_link)
            state.sidecar.sensors.back().parentLink = "intake_coupler_link";
            state.sidecar.sensors.back().normallyClosed = true;
            state.sidecar.sensors.back().debounceTimeS = 0.015;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 3. Limit Switch with deliberate DIO collision (both using DIO 0)
            SensorConfig badLimit;
            badLimit.name = "elevator_top_limit";
            badLimit.type = "limit_switch";
            badLimit.dioChannel = 0; // Collision with intake_sensor DIO 0!
            badLimit.targetJoint = "elevator_stage1_slider";
            badLimit.limitDirection = "forward";
            badLimit.triggerMin = 0.45;
            badLimit.triggerMax = 0.50;
            state.sidecar.sensors.push_back(badLimit);
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty()); // Must catch DIO collision

            // Fix DIO channel to unique channel 1
            state.sidecar.sensors.back().dioChannel = 1;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 4. Analog Input with deliberate duplicate analog channel
            SensorConfig pot1;
            pot1.name = "pot_shoulder";
            pot1.type = "analog_input";
            pot1.analogChannel = 0;
            pot1.targetJoint = "arm_shoulder_hinge";
            pot1.triggerMin = 0.0;
            pot1.triggerMax = 2.5;
            state.sidecar.sensors.push_back(pot1);

            SensorConfig badPot2;
            badPot2.name = "pot_duplicate";
            badPot2.type = "analog_input";
            badPot2.analogChannel = 0; // Collision on analog channel 0!
            badPot2.targetJoint = "arm_shoulder_hinge";
            state.sidecar.sensors.push_back(badPot2);
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty()); // Must catch Analog collision

            // Remove duplicate pot
            state.sidecar.sensors.pop_back();
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 5. Add Pigeon 2.0 IMU
            SensorConfig pige;
            pige.name = "chassis_imu";
            pige.type = "imu_pigeon2";
            pige.canId = 25;
            pige.bus = "rio";
            pige.parentLink = "base_link";
            pige.mountOffsetM = { 0.05, -0.02, 0.12 };
            pige.gyroNoiseStdDevRadS = 0.002;
            pige.gyroBiasRandomWalkRadS2 = 0.00005;
            pige.accelNoiseStdDevMS2 = 0.015;
            state.sidecar.sensors.push_back(pige);
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 6. REV Through Bore Encoder Validation (Dual-channel quadrature and collision)
            SensorConfig revEnc;
            revEnc.name = "arm_through_bore";
            revEnc.type = "rev_through_bore";
            revEnc.dioChannel = 2;
            revEnc.secondaryDioChannel = 2; // Deliberate Channel A == Channel B collision!
            revEnc.customStringParams["encoderMode"] = "quadrature";
            revEnc.targetJoint = "arm_shoulder_hinge";
            revEnc.sensorToMechanismRatio = 1.0;
            revEnc.cpr = 8192;
            revEnc.offsetRad = 0.0;
            state.sidecar.sensors.push_back(revEnc);
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty()); // Must detect Channel A == Channel B collision!

            // Fix Channel B to unique DIO channel 3
            state.sidecar.sensors.back().secondaryDioChannel = 3;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 7. AndyMark LIDAR-3 / CAN Lidar Validation
            SensorConfig lidar;
            lidar.name = "intake_lidar";
            lidar.type = "andymark_lidar3";
            lidar.bus = "rio";
            lidar.canId = 35;
            lidar.parentLink = "base_link";
            lidar.triggerMin = 5.0;  // Deliberate min > max error!
            lidar.triggerMax = 4.0;
            lidar.mountOffsetM = { 0.10, 0.05, 0.20 };
            lidar.customNumericParams["noiseStdDevM"] = 0.005;
            state.sidecar.sensors.push_back(lidar);
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty()); // Must catch Min Range >= Max Range error!

            // Fix LIDAR min range to 0.03m
            state.sidecar.sensors.back().triggerMin = 0.03;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // REV route/mode stale fields: serializer must emit only the
            // fields belonging to the selected route, even if in-memory
            // state still carries values from a previous route. Loader
            // validation itself remains strict.
            SensorConfig revDutyStale;
            revDutyStale.name = "pivot_encoder";
            revDutyStale.type = "rev_through_bore";
            revDutyStale.bus = "rio";
            // DIO 0 is already claimed by intake_sensor (beam break);
            // SaveSidecar refuses linter errors, so use a free channel.
            revDutyStale.dioChannel = 8;
            revDutyStale.secondaryDioChannel = 3;
            revDutyStale.i2cAddress = 1;
            revDutyStale.customStringParams["encoderMode"] = "duty_cycle";
            revDutyStale.targetJoint = "arm_shoulder_hinge";
            state.sidecar.sensors.push_back(revDutyStale);

            SensorConfig revI2cStale = revDutyStale;
            revI2cStale.name = "rev_i2c_encoder";
            revI2cStale.bus = "i2c_onboard";
            revI2cStale.dioChannel = 4;
            revI2cStale.i2cAddress = 0x36;
            revI2cStale.attachToControllerCanId = 9;
            state.sidecar.sensors.push_back(revI2cStale);

            SensorConfig revSparkStale = revDutyStale;
            revSparkStale.name = "rev_spark_encoder";
            revSparkStale.dioChannel = 5;
            revSparkStale.attachToControllerCanId = 9;
            state.sidecar.sensors.push_back(revSparkStale);

            SensorConfig revQuadStale = revDutyStale;
            revQuadStale.name = "rev_quad_encoder";
            revQuadStale.bus = "i2c_mxp";
            revQuadStale.dioChannel = 6;
            revQuadStale.secondaryDioChannel = 7;
            revQuadStale.attachToControllerCanId = 9;
            revQuadStale.customStringParams["encoderMode"] = "quadrature";
            state.sidecar.sensors.push_back(revQuadStale);

            // 8. Round-trip serialization & reload
            std::string tempSidecar = "test_cf11_sidecar.json";
            bool saved = state.SaveSidecar(tempSidecar);
            TEST_EXPECT_TRUE(ctx, saved);

            RobotSchemaLoader loader;
            bool reloaded = loader.LoadSidecarFromFile(tempSidecar);
            TEST_EXPECT_TRUE(ctx, reloaded);

            const auto& loadedSensors = loader.GetSidecar().sensors;
            TEST_EXPECT_EQ(ctx, loadedSensors.size(), static_cast<size_t>(11));

            // Verify CANcoder
            const auto* sCancoder = loader.GetSidecar().FindSensor("wrist_encoder");
            TEST_EXPECT_TRUE(ctx, sCancoder != nullptr);
            if (sCancoder)
            {
                TEST_EXPECT_EQ(ctx, sCancoder->type, std::string("cancoder"));
                TEST_EXPECT_EQ(ctx, sCancoder->canId, 22);
                TEST_EXPECT_EQ(ctx, sCancoder->bus, std::string("rio"));
                TEST_EXPECT_EQ(ctx, sCancoder->targetJoint, std::string("arm_wrist_hinge"));
                TEST_EXPECT_NEAR(ctx, sCancoder->sensorToMechanismRatio, 1.5, 1e-6);
                TEST_EXPECT_NEAR(ctx, sCancoder->offsetRad, 0.25, 1e-6);
                TEST_EXPECT_TRUE(ctx, sCancoder->inverted);
            }

            // Verify Beam Break
            const auto* sBeam = loader.GetSidecar().FindSensor("intake_sensor");
            TEST_EXPECT_TRUE(ctx, sBeam != nullptr);
            if (sBeam)
            {
                TEST_EXPECT_EQ(ctx, sBeam->type, std::string("beam_break"));
                TEST_EXPECT_EQ(ctx, sBeam->dioChannel, 0);
                TEST_EXPECT_EQ(ctx, sBeam->parentLink, std::string("intake_coupler_link"));
                TEST_EXPECT_TRUE(ctx, sBeam->normallyClosed);
                TEST_EXPECT_NEAR(ctx, sBeam->debounceTimeS, 0.015, 1e-6);
            }

            // Verify Limit Switch
            const auto* sLimit = loader.GetSidecar().FindSensor("elevator_top_limit");
            TEST_EXPECT_TRUE(ctx, sLimit != nullptr);
            if (sLimit)
            {
                TEST_EXPECT_EQ(ctx, sLimit->type, std::string("limit_switch"));
                TEST_EXPECT_EQ(ctx, sLimit->dioChannel, 1);
                TEST_EXPECT_EQ(ctx, sLimit->limitDirection, std::string("forward"));
                TEST_EXPECT_EQ(ctx, sLimit->targetJoint, std::string("elevator_stage1_slider"));
                TEST_EXPECT_NEAR(ctx, sLimit->triggerMin, 0.45, 1e-6);
                TEST_EXPECT_NEAR(ctx, sLimit->triggerMax, 0.50, 1e-6);
            }

            // Verify Analog Input
            const auto* sPot = loader.GetSidecar().FindSensor("pot_shoulder");
            TEST_EXPECT_TRUE(ctx, sPot != nullptr);
            if (sPot)
            {
                TEST_EXPECT_EQ(ctx, sPot->type, std::string("analog_input"));
                TEST_EXPECT_EQ(ctx, sPot->analogChannel, 0);
                TEST_EXPECT_EQ(ctx, sPot->targetJoint, std::string("arm_shoulder_hinge"));
                TEST_EXPECT_NEAR(ctx, sPot->triggerMin, 0.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, sPot->triggerMax, 2.5, 1e-6);
            }

            // Verify IMU
            const auto* sImu = loader.GetSidecar().FindSensor("chassis_imu");
            TEST_EXPECT_TRUE(ctx, sImu != nullptr);
            if (sImu)
            {
                TEST_EXPECT_EQ(ctx, sImu->type, std::string("imu_pigeon2"));
                TEST_EXPECT_EQ(ctx, sImu->canId, 25);
                TEST_EXPECT_EQ(ctx, sImu->bus, std::string("rio"));
                TEST_EXPECT_EQ(ctx, sImu->parentLink, std::string("base_link"));
                TEST_EXPECT_NEAR(ctx, sImu->mountOffsetM.x, 0.05, 1e-6);
                TEST_EXPECT_NEAR(ctx, sImu->mountOffsetM.y, -0.02, 1e-6);
                TEST_EXPECT_NEAR(ctx, sImu->mountOffsetM.z, 0.12, 1e-6);
                TEST_EXPECT_NEAR(ctx, sImu->gyroNoiseStdDevRadS, 0.002, 1e-6);
                TEST_EXPECT_NEAR(ctx, sImu->gyroBiasRandomWalkRadS2, 0.00005, 1e-6);
                TEST_EXPECT_NEAR(ctx, sImu->accelNoiseStdDevMS2, 0.015, 1e-6);
            }

            // Verify REV Through Bore Encoder
            const auto* sRev = loader.GetSidecar().FindSensor("arm_through_bore");
            TEST_EXPECT_TRUE(ctx, sRev != nullptr);
            if (sRev)
            {
                TEST_EXPECT_EQ(ctx, sRev->type, std::string("rev_through_bore"));
                TEST_EXPECT_EQ(ctx, sRev->dioChannel, 2);
                TEST_EXPECT_EQ(ctx, sRev->secondaryDioChannel, 3);
                TEST_EXPECT_EQ(ctx, sRev->targetJoint, std::string("arm_shoulder_hinge"));
                TEST_EXPECT_EQ(ctx, sRev->cpr, 8192);
                TEST_EXPECT_NEAR(ctx, sRev->sensorToMechanismRatio, 1.0, 1e-6);
            }

            // Verify stale REV fields were not serialized/reloaded.
            const auto* sPivot = loader.GetSidecar().FindSensor("pivot_encoder");
            TEST_EXPECT_TRUE(ctx, sPivot != nullptr);
            if (sPivot)
            {
                TEST_EXPECT_EQ(ctx, sPivot->bus, std::string("rio"));
                TEST_EXPECT_EQ(ctx, sPivot->dioChannel, 8);
                TEST_EXPECT_EQ(ctx, sPivot->secondaryDioChannel, 0);
                TEST_EXPECT_EQ(ctx, sPivot->i2cAddress, 0);
                TEST_EXPECT_EQ(ctx, sPivot->attachToControllerCanId, 0);
            }
            const auto* sRevI2c = loader.GetSidecar().FindSensor("rev_i2c_encoder");
            TEST_EXPECT_TRUE(ctx, sRevI2c != nullptr);
            if (sRevI2c)
            {
                TEST_EXPECT_EQ(ctx, sRevI2c->dioChannel, 0);
                TEST_EXPECT_EQ(ctx, sRevI2c->secondaryDioChannel, 0);
                TEST_EXPECT_EQ(ctx, sRevI2c->i2cAddress, 0x36);
                TEST_EXPECT_EQ(ctx, sRevI2c->attachToControllerCanId, 0);
            }
            const auto* sRevSpark = loader.GetSidecar().FindSensor("rev_spark_encoder");
            TEST_EXPECT_TRUE(ctx, sRevSpark != nullptr);
            if (sRevSpark)
            {
                TEST_EXPECT_EQ(ctx, sRevSpark->dioChannel, 0);
                TEST_EXPECT_EQ(ctx, sRevSpark->secondaryDioChannel, 0);
                TEST_EXPECT_EQ(ctx, sRevSpark->i2cAddress, 0);
                TEST_EXPECT_EQ(ctx, sRevSpark->attachToControllerCanId, 9);
            }
            const auto* sRevQuad = loader.GetSidecar().FindSensor("rev_quad_encoder");
            TEST_EXPECT_TRUE(ctx, sRevQuad != nullptr);
            if (sRevQuad)
            {
                TEST_EXPECT_EQ(ctx, sRevQuad->bus, std::string("rio"));
                TEST_EXPECT_EQ(ctx, sRevQuad->dioChannel, 6);
                TEST_EXPECT_EQ(ctx, sRevQuad->secondaryDioChannel, 7);
                TEST_EXPECT_EQ(ctx, sRevQuad->i2cAddress, 0);
                TEST_EXPECT_EQ(ctx, sRevQuad->attachToControllerCanId, 0);
            }

            // Verify AndyMark LIDAR 3
            const auto* sLidar = loader.GetSidecar().FindSensor("intake_lidar");
            TEST_EXPECT_TRUE(ctx, sLidar != nullptr);
            if (sLidar)
            {
                TEST_EXPECT_EQ(ctx, sLidar->type, std::string("andymark_lidar3"));
                TEST_EXPECT_EQ(ctx, sLidar->canId, 35);
                TEST_EXPECT_EQ(ctx, sLidar->bus, std::string("rio"));
                TEST_EXPECT_EQ(ctx, sLidar->parentLink, std::string("base_link"));
                TEST_EXPECT_NEAR(ctx, sLidar->triggerMin, 0.03, 1e-6);
                TEST_EXPECT_NEAR(ctx, sLidar->triggerMax, 4.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, sLidar->mountOffsetM.x, 0.10, 1e-6);
                TEST_EXPECT_NEAR(ctx, sLidar->mountOffsetM.y, 0.05, 1e-6);
                TEST_EXPECT_NEAR(ctx, sLidar->mountOffsetM.z, 0.20, 1e-6);
            }

            // Cleanup
            std::filesystem::remove(tempSidecar);
        }

        // =============================================================
        // 9. CF9: Intelligent Unit Parsing & Auto-Conversion
        // =============================================================
        {
            std::cout << "  -> CF9: Intelligent Unit Parsing & Auto-Conversion\n";

            float val = 0.0f;

            // 1. Length in meters: user types inches with quote "
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("24\"", "Wheelbase (m)", val));
            TEST_EXPECT_NEAR(ctx, val, 0.6096, 1e-4);

            // 2. Length in meters: user types "in" or "inch"
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("24 in", "Wheelbase (m)", val));
            TEST_EXPECT_NEAR(ctx, val, 0.6096, 1e-4);
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("24inch", "Trackwidth (m)", val));
            TEST_EXPECT_NEAR(ctx, val, 0.6096, 1e-4);

            // 3. Length in meters: user types millimeters and centimeters
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("600 mm", "Wheelbase (m)", val));
            TEST_EXPECT_NEAR(ctx, val, 0.6000, 1e-4);
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("60 cm", "Wheelbase (m)", val));
            TEST_EXPECT_NEAR(ctx, val, 0.6000, 1e-4);

            // 4. Length in meters: user types feet ' or ft
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("2.5 ft", "Wheelbase (m)", val));
            TEST_EXPECT_NEAR(ctx, val, 0.7620, 1e-4);
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("2.5'", "Wheelbase (m)", val));
            TEST_EXPECT_NEAR(ctx, val, 0.7620, 1e-4);

            // 5. Length in meters: raw value or m
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("0.884 m", "Wheelbase (m)", val));
            TEST_EXPECT_NEAR(ctx, val, 0.8840, 1e-4);
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("0.884", "Wheelbase (m)", val));
            TEST_EXPECT_NEAR(ctx, val, 0.8840, 1e-4);

            // 6. Target Inches: user types millimeters
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("100 mm", "Caliper Diam (in)", val));
            TEST_EXPECT_NEAR(ctx, val, 3.9370, 1e-3);

            // 7. Target Millimeters: user types inches
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("4\"", "Caliper Diam (mm)", val));
            TEST_EXPECT_NEAR(ctx, val, 101.60, 1e-2);

            // 8. Mass in kg: user types lbs or #
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("120 lbs", "Bench Scale Mass (kg)", val));
            TEST_EXPECT_NEAR(ctx, val, 54.431, 1e-3);
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("120#", "Ballast Mass (kg)", val));
            TEST_EXPECT_NEAR(ctx, val, 54.431, 1e-3);

            // 9. Angle in radians: user types deg or °
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("90 deg", "Magnet Offset (rad)##CANcoder", val));
            TEST_EXPECT_NEAR(ctx, val, 1.570796, 1e-4);
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("180°", "Magnet Offset (rad)", val));
            TEST_EXPECT_NEAR(ctx, val, 3.141592, 1e-4);

            // 10. Angle in degrees: user types rad
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("3.14159 rad", "Travel Range (deg)", val));
            TEST_EXPECT_NEAR(ctx, val, 180.0, 1e-2);

            // 11. Servo Speed (s/60 deg) <-> RPM
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("100 rpm", "Speed (s/60 deg)", val));
            TEST_EXPECT_NEAR(ctx, val, 0.100, 1e-4);
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("0.100 s/60", "Free Speed (RPM)", val));
            TEST_EXPECT_NEAR(ctx, val, 100.0, 1e-2);

            // 12. Torque in N*m: user types kg*cm
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("20 kg*cm", "Stall Torque (N*m)", val));
            TEST_EXPECT_NEAR(ctx, val, 1.9613, 1e-3);

            // 13. Expressions / Fractions: 12/60
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("12 / 60", "Drive Gear Reduction", val));
            TEST_EXPECT_NEAR(ctx, val, 0.200, 1e-4);

            // 14. Fraction with unit: 24/2" -> 12" -> 0.3048 m
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("24/2\"", "Trackwidth (m)", val));
            TEST_EXPECT_NEAR(ctx, val, 0.3048, 1e-4);

            // 15. Gearbox reduction fraction on ratio field: 1/9
            TEST_EXPECT_TRUE(ctx, ParseUnitExpression("1/9", "Velocity Ratio (slave / master)##CoupRatio", val));
            TEST_EXPECT_NEAR(ctx, val, 1.0 / 9.0, 1e-4);
        }

        // =============================================================
        // 10. CF10: Joint Limit Overrides and Linter Validation
        // =============================================================
        {
            std::cout << "  -> CF10: Joint Limit Overrides and Linter Validation\n";

            ConfiguratorState state;
            bool ok = state.LoadCADFolder(refPath);
            TEST_EXPECT_TRUE(ctx, ok);

            // Initially Reference2026 has zero errors
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 1. Add valid override for an existing joint
            JointLimitOverride validOv;
            validOv.hasLimits = true;
            validOv.lower = -1.57;
            validOv.upper = 1.57;
            validOv.unit = "rad";
            state.sidecar.jointOverrides["arm_shoulder_hinge"] = validOv;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // Verify effective limits reflects the override
            auto eff = state.sidecar.GetEffectiveLimits("arm_shoulder_hinge", state.manifest);
            TEST_EXPECT_TRUE(ctx, eff.hasLimits);
            TEST_EXPECT_NEAR(ctx, eff.lower, -1.57, 1e-4);
            TEST_EXPECT_NEAR(ctx, eff.upper, 1.57, 1e-4);

            // 2. Add invalid limits: lower > upper
            JointLimitOverride invalidOv;
            invalidOv.hasLimits = true;
            invalidOv.lower = 2.5;
            invalidOv.upper = 0.5;
            state.sidecar.jointOverrides["arm_shoulder_hinge"] = invalidOv;
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());
            bool foundLimitError = false;
            for (const auto& err : state.linterErrors)
            {
                if (err.find("Joint Limits Error") != std::string::npos) foundLimitError = true;
            }
            TEST_EXPECT_TRUE(ctx, foundLimitError);

            // Revert back to valid
            state.sidecar.jointOverrides["arm_shoulder_hinge"] = validOv;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 3. Add orphan joint override
            JointLimitOverride orphanOv;
            orphanOv.hasLimits = true;
            state.sidecar.jointOverrides["non_existent_joint_xyz"] = orphanOv;
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());
            bool foundOrphanError = false;
            for (const auto& err : state.linterErrors)
            {
                if (err.find("Orphan Joint Override") != std::string::npos) foundOrphanError = true;
            }
            TEST_EXPECT_TRUE(ctx, foundOrphanError);

            // Remove orphan override
            state.sidecar.jointOverrides.erase("non_existent_joint_xyz");
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 4. Test Save and Reload of sidecar with jointOverrides
            std::string tempSidecar = (std::filesystem::temp_directory_path() / "test_sidecar_limits.json").string();
            bool saveOk = state.SaveSidecar(tempSidecar);
            TEST_EXPECT_TRUE(ctx, saveOk);

            ConfiguratorState reloadState;
            reloadState.manifest = state.manifest;
            reloadState.isCadLoaded = true;
            bool reloadOk = reloadState.LoadSidecar(tempSidecar);
            TEST_EXPECT_TRUE(ctx, reloadOk);
            TEST_EXPECT_TRUE(ctx, reloadState.sidecar.FindJointOverride("arm_shoulder_hinge") != nullptr);
            const auto* reloadedArmOv = reloadState.sidecar.FindJointOverride("arm_shoulder_hinge");
            TEST_EXPECT_TRUE(ctx, reloadedArmOv->hasLimits);
            TEST_EXPECT_NEAR(ctx, reloadedArmOv->lower, -1.57, 1e-4);
            TEST_EXPECT_NEAR(ctx, reloadedArmOv->upper, 1.57, 1e-4);

            std::filesystem::remove(tempSidecar);
        }

        // =============================================================
        // 11. CF12: Bumper Configuration and Linter Validation
        // =============================================================
        {
            std::cout << "  -> CF12: Bumper Configuration and Linter Validation\n";

            ConfiguratorState state;
            bool ok = state.LoadCADFolder(refPath);
            TEST_EXPECT_TRUE(ctx, ok);

            // Initially Reference2026 has zero errors
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 1. Configure valid perimeter bumpers
            state.sidecar.bumpers.enabled = true;
            state.sidecar.bumpers.targetLink = "base_link";
            state.sidecar.bumpers.shape = "perimeter";
            state.sidecar.bumpers.lengthM = 0.85;
            state.sidecar.bumpers.widthM = 0.85;
            state.sidecar.bumpers.heightM = 0.127;
            state.sidecar.bumpers.thicknessM = 0.0825;
            state.sidecar.bumpers.massKg = 6.0;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 2. Invalid target link
            state.sidecar.bumpers.targetLink = "missing_chassis_link";
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());
            bool foundTargetError = false;
            for (const auto& err : state.linterErrors)
            {
                if (err.find("Bumper Target Link Error") != std::string::npos) foundTargetError = true;
            }
            TEST_EXPECT_TRUE(ctx, foundTargetError);

            // Revert target link
            state.sidecar.bumpers.targetLink = "base_link";
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 3. Non-positive dimensions error
            state.sidecar.bumpers.lengthM = -0.5;
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());
            state.sidecar.bumpers.lengthM = 0.85;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 4. Excessive wall thickness error
            state.sidecar.bumpers.thicknessM = 0.50; // 0.50 * 2 = 1.0 > 0.85
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());
            state.sidecar.bumpers.thicknessM = 0.0825;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 5. Overweight warning (> 15 lbs / 6.804 kg)
            state.sidecar.bumpers.massKg = 8.0;
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty()); // No hard error
            bool foundWeightWarn = false;
            for (const auto& w : state.linterWarnings)
            {
                if (w.find("Bumper Rule Warning") != std::string::npos) foundWeightWarn = true;
            }
            TEST_EXPECT_TRUE(ctx, foundWeightWarn);
            state.sidecar.bumpers.massKg = 6.0;
            state.RunLinter();

            // 6. Test Save and Reload of sidecar with bumpers
            std::string tempSidecar = (std::filesystem::temp_directory_path() / "test_sidecar_bumpers.json").string();
            bool saveOk = state.SaveSidecar(tempSidecar);
            TEST_EXPECT_TRUE(ctx, saveOk);

            ConfiguratorState reloadState;
            reloadState.manifest = state.manifest;
            reloadState.isCadLoaded = true;
            bool reloadOk = reloadState.LoadSidecar(tempSidecar);
            TEST_EXPECT_TRUE(ctx, reloadOk);
            TEST_EXPECT_TRUE(ctx, reloadState.sidecar.bumpers.enabled);
            TEST_EXPECT_EQ(ctx, reloadState.sidecar.bumpers.targetLink, "base_link");
            TEST_EXPECT_EQ(ctx, reloadState.sidecar.bumpers.shape, "perimeter");
            TEST_EXPECT_NEAR(ctx, reloadState.sidecar.bumpers.lengthM, 0.85, 1e-4);
            TEST_EXPECT_NEAR(ctx, reloadState.sidecar.bumpers.widthM, 0.85, 1e-4);
            TEST_EXPECT_NEAR(ctx, reloadState.sidecar.bumpers.heightM, 0.127, 1e-4);
            TEST_EXPECT_NEAR(ctx, reloadState.sidecar.bumpers.thicknessM, 0.0825, 1e-4);
            TEST_EXPECT_NEAR(ctx, reloadState.sidecar.bumpers.massKg, 6.0, 1e-4);

            std::filesystem::remove(tempSidecar);
        }

        // =============================================================
        // 11. CF11: Beam Break Optical Ray Cast Configuration & Coordinates Persistence
        // =============================================================
        {
            std::cout << "  -> CF11: Beam Break Optical Ray Cast Configuration & Coordinates Persistence\n";

            ConfiguratorState state;
            bool ok = state.LoadCADFolder(refPath);
            TEST_EXPECT_TRUE(ctx, ok);
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 1. Add valid optical beam break
            SensorConfig beamBreak;
            beamBreak.name = "feeder_beam_break";
            beamBreak.type = "beam_break";
            beamBreak.dioChannel = 15;
            beamBreak.parentLink = "base_link";
            beamBreak.emitterM = { 0.10, -0.20, 0.05 };
            beamBreak.receiverM = { 0.10, 0.20, 0.05 };
            beamBreak.debounceTimeS = 0.012;
            beamBreak.normallyClosed = true;
            state.sidecar.sensors.push_back(beamBreak);

            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 2. Non-existent parent link error
            state.sidecar.sensors.back().parentLink = "non_existent_link_xyz";
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());
            state.sidecar.sensors.back().parentLink = "base_link";
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // 3. Save and reload sidecar with optical beam break
            std::string tempSidecar = (std::filesystem::temp_directory_path() / "test_sidecar_beambreak.json").string();
            bool saveOk = state.SaveSidecar(tempSidecar);
            TEST_EXPECT_TRUE(ctx, saveOk);

            ConfiguratorState reloadState;
            reloadState.manifest = state.manifest;
            reloadState.isCadLoaded = true;
            bool reloadOk = reloadState.LoadSidecar(tempSidecar);
            TEST_EXPECT_TRUE(ctx, reloadOk);
            const auto* reloadedBb = reloadState.sidecar.FindSensor("feeder_beam_break");
            TEST_EXPECT_TRUE(ctx, reloadedBb != nullptr);
            if (reloadedBb)
            {
                TEST_EXPECT_EQ(ctx, reloadedBb->parentLink, "base_link");
                TEST_EXPECT_NEAR(ctx, reloadedBb->emitterM.x, 0.10, 1e-4);
                TEST_EXPECT_NEAR(ctx, reloadedBb->emitterM.y, -0.20, 1e-4);
                TEST_EXPECT_NEAR(ctx, reloadedBb->emitterM.z, 0.05, 1e-4);
                TEST_EXPECT_NEAR(ctx, reloadedBb->receiverM.x, 0.10, 1e-4);
                TEST_EXPECT_NEAR(ctx, reloadedBb->receiverM.y, 0.20, 1e-4);
                TEST_EXPECT_NEAR(ctx, reloadedBb->receiverM.z, 0.05, 1e-4);
                TEST_EXPECT_NEAR(ctx, reloadedBb->debounceTimeS, 0.012, 1e-4);
                TEST_EXPECT_TRUE(ctx, reloadedBb->normallyClosed);
            }

            std::filesystem::remove(tempSidecar);
        }

        // =============================================================
        // 12. CF12: Interactive CAD Viewport Canonical Views, Orthographic Projection & Camera Preferences Persistence
        // =============================================================
        {
            std::cout << "  -> CF12: Interactive CAD Viewport Canonical Views, Ortho Projection & Camera Preferences\n";

            bool createdImGui = false;
            if (ImGui::GetCurrentContext() == nullptr)
            {
                ImGui::CreateContext();
                createdImGui = true;
            }

            CADViewportPanel viewport;

            // 1. Initial Default State
            viewport.ResetCamera();
            TEST_EXPECT_FALSE(ctx, viewport.IsOrthographic());
            TEST_EXPECT_NEAR(ctx, viewport.GetDistance(), 2.2f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, viewport.GetYaw(), 215.0f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, viewport.GetPitch(), 25.0f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, viewport.GetTarget().y, 0.25f, 1e-3f);
            TEST_EXPECT_TRUE(ctx, viewport.GetCurrentViewName().find("Perspective") != std::string::npos);

            // 2. Canonical Views & Auto-Ortho Snapping
            // Right (+X)
            viewport.SetCanonicalView(CanonicalView::Right, /*makeOrtho=*/true);
            TEST_EXPECT_TRUE(ctx, viewport.IsOrthographic());
            TEST_EXPECT_NEAR(ctx, viewport.GetYaw(), 90.0f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, viewport.GetPitch(), 0.0f, 1e-3f);
            TEST_EXPECT_EQ(ctx, viewport.GetCurrentViewName(), "Right (+X) [Orthographic]");

            // Left (-X)
            viewport.SetCanonicalView(CanonicalView::Left, /*makeOrtho=*/true);
            TEST_EXPECT_TRUE(ctx, viewport.IsOrthographic());
            TEST_EXPECT_NEAR(ctx, viewport.GetYaw(), 270.0f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, viewport.GetPitch(), 0.0f, 1e-3f);
            TEST_EXPECT_EQ(ctx, viewport.GetCurrentViewName(), "Left (-X) [Orthographic]");

            // Top (+Y)
            viewport.SetCanonicalView(CanonicalView::Top, /*makeOrtho=*/true);
            TEST_EXPECT_TRUE(ctx, viewport.IsOrthographic());
            TEST_EXPECT_NEAR(ctx, viewport.GetYaw(), 180.0f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, viewport.GetPitch(), 89.99f, 1e-2f);
            TEST_EXPECT_EQ(ctx, viewport.GetCurrentViewName(), "Top (+Y) [Orthographic]");

            // Bottom (-Y)
            viewport.SetCanonicalView(CanonicalView::Bottom, /*makeOrtho=*/true);
            TEST_EXPECT_TRUE(ctx, viewport.IsOrthographic());
            TEST_EXPECT_NEAR(ctx, viewport.GetYaw(), 180.0f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, viewport.GetPitch(), -89.99f, 1e-2f);
            TEST_EXPECT_EQ(ctx, viewport.GetCurrentViewName(), "Bottom (-Y) [Orthographic]");

            // Front (+Z)
            viewport.SetCanonicalView(CanonicalView::Front, /*makeOrtho=*/true);
            TEST_EXPECT_TRUE(ctx, viewport.IsOrthographic());
            TEST_EXPECT_NEAR(ctx, viewport.GetYaw(), 0.0f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, viewport.GetPitch(), 0.0f, 1e-3f);
            TEST_EXPECT_EQ(ctx, viewport.GetCurrentViewName(), "Front (+Z) [Orthographic]");

            // Back (-Z)
            viewport.SetCanonicalView(CanonicalView::Back, /*makeOrtho=*/true);
            TEST_EXPECT_TRUE(ctx, viewport.IsOrthographic());
            TEST_EXPECT_NEAR(ctx, viewport.GetYaw(), 180.0f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, viewport.GetPitch(), 0.0f, 1e-3f);
            TEST_EXPECT_EQ(ctx, viewport.GetCurrentViewName(), "Back (-Z) [Orthographic]");

            // 3. Orthographic Toggle
            viewport.ToggleOrthographic();
            TEST_EXPECT_FALSE(ctx, viewport.IsOrthographic());
            TEST_EXPECT_EQ(ctx, viewport.GetCurrentViewName(), "Back (-Z) [Perspective]");
            viewport.ToggleOrthographic();
            TEST_EXPECT_TRUE(ctx, viewport.IsOrthographic());

            // 4. Persistence of Preferences to JSON
            std::string tempSettings = (std::filesystem::temp_directory_path() / "test_configurator_cam_settings.json").string();
            viewport.SetPreset(CameraPreset::Blender);
            viewport.GetCameraConfig().invertScrollZoom = false;
            viewport.GetCameraConfig().invertOrbitX = true;
            viewport.GetCameraConfig().invertOrbitY = true;
            viewport.GetCameraConfig().orbitSensitivity = 0.55f;
            viewport.GetCameraConfig().panSensitivity = 0.0042f;
            viewport.GetCameraConfig().zoomSensitivity = 0.35f;
            viewport.GetCameraConfig().fovDegrees = 60.0f;
            viewport.SetYaw(135.0f);
            viewport.SetPitch(40.0f);
            viewport.SetDistance(3.75f);
            viewport.SetTarget(glm::vec3(0.12f, 0.45f, -0.22f));

            viewport.SaveSettings(tempSettings);
            TEST_EXPECT_TRUE(ctx, std::filesystem::exists(tempSettings));

            // Reload into fresh panel
            CADViewportPanel loadedPanel;
            loadedPanel.LoadSettings(tempSettings);

            TEST_EXPECT_TRUE(ctx, loadedPanel.GetCameraConfig().preset == CameraPreset::Blender);
            TEST_EXPECT_FALSE(ctx, loadedPanel.GetCameraConfig().invertScrollZoom);
            TEST_EXPECT_TRUE(ctx, loadedPanel.GetCameraConfig().invertOrbitX);
            TEST_EXPECT_TRUE(ctx, loadedPanel.GetCameraConfig().invertOrbitY);
            TEST_EXPECT_NEAR(ctx, loadedPanel.GetCameraConfig().orbitSensitivity, 0.55f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, loadedPanel.GetCameraConfig().panSensitivity, 0.0042f, 1e-4f);
            TEST_EXPECT_NEAR(ctx, loadedPanel.GetCameraConfig().zoomSensitivity, 0.35f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, loadedPanel.GetCameraConfig().fovDegrees, 60.0f, 1e-3f);
            TEST_EXPECT_TRUE(ctx, loadedPanel.IsOrthographic());
            TEST_EXPECT_NEAR(ctx, loadedPanel.GetYaw(), 135.0f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, loadedPanel.GetPitch(), 40.0f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, loadedPanel.GetDistance(), 3.75f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, loadedPanel.GetTarget().x, 0.12f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, loadedPanel.GetTarget().y, 0.45f, 1e-3f);
            TEST_EXPECT_NEAR(ctx, loadedPanel.GetTarget().z, -0.22f, 1e-3f);

            // Cleanup
            std::filesystem::remove(tempSettings);
            if (createdImGui)
            {
                ImGui::DestroyContext();
            }
        }

        // =============================================================
        // 13. CF13: Collision Overrides & Custom Arc Ramp Serialization
        // =============================================================
        {
            std::cout << "  -> CF13: Collision Overrides & Custom Arc Ramp Serialization\n";

            ConfiguratorState state;
            state.sidecar.schemaVersion = "1.2.0";

            // Add a collision override with an arc ramp and a box
            CollisionOverrideConfig co;
            co.link = "intake_link";
            co.mode = "auto_hulls";

            ColliderDefinition arcCol;
            arcCol.name = "intake_arc_feeder";
            arcCol.type = "arc_ramp";
            arcCol.roles = { "ball_guide" };
            arcCol.material = "polycarbonate";
            arcCol.source = "manual";
            arcCol.originM = glm::dvec3(0.05, 0.0, 0.15);
            arcCol.radiusM = 0.22;
            arcCol.sweepAngleDeg = 70.0;
            arcCol.startAngleDeg = -10.0;
            arcCol.widthM = 0.35;
            arcCol.thicknessM = 0.00635;
            arcCol.axis = glm::dvec3(0.0, 1.0, 0.0);
            co.extra.push_back(arcCol);

            ColliderDefinition boxCol;
            boxCol.name = "intake_deflector_plate";
            boxCol.type = "box";
            boxCol.roles = { "structure" };
            boxCol.material = "aluminum_6061";
            boxCol.source = "manual";
            boxCol.originM = glm::dvec3(0.10, 0.02, 0.05);
            boxCol.dimensionsM = glm::dvec3(0.30, 0.005, 0.12);
            co.extra.push_back(boxCol);

            ColliderDefinition cylCol;
            cylCol.name = "intake_roller_proxy";
            cylCol.type = "cylinder";
            cylCol.roles = { "structure" };
            cylCol.material = "polycarbonate";
            cylCol.source = "manual";
            cylCol.originM = glm::dvec3(0.15, 0.0, 0.10);
            cylCol.dimensionsM = glm::dvec3(0.05, 0.30, 0.0);
            cylCol.axis = glm::dvec3(0.0, 1.0, 0.0);
            co.extra.push_back(cylCol);

            state.sidecar.collisionOverrides.push_back(co);

            // Serialize and Save
            std::string tempSidecar = (std::filesystem::temp_directory_path() / "test_sidecar_arc_overrides.json").string();
            bool saved = state.SaveSidecar(tempSidecar);
            TEST_EXPECT_TRUE(ctx, saved);
            TEST_EXPECT_TRUE(ctx, std::filesystem::exists(tempSidecar));

            // Reload via SchemaLoader
            RobotSchemaLoader loader;
            bool loaded = loader.LoadSidecarFromFile(tempSidecar);
            TEST_EXPECT_TRUE(ctx, loaded);
            TEST_EXPECT_EQ(ctx, loader.GetSidecar().collisionOverrides.size(), static_cast<size_t>(1));

            if (!loader.GetSidecar().collisionOverrides.empty())
            {
                const auto& loadedCo = loader.GetSidecar().collisionOverrides[0];
                TEST_EXPECT_EQ(ctx, loadedCo.link, std::string("intake_link"));
                TEST_EXPECT_EQ(ctx, loadedCo.mode, std::string("auto_hulls"));
                TEST_EXPECT_EQ(ctx, loadedCo.extra.size(), static_cast<size_t>(3));

                if (loadedCo.extra.size() == 3)
                {
                    const auto& a = loadedCo.extra[0];
                    TEST_EXPECT_EQ(ctx, a.name, std::string("intake_arc_feeder"));
                    TEST_EXPECT_EQ(ctx, a.type, std::string("arc_ramp"));
                    TEST_EXPECT_TRUE(ctx, a.HasRoleFlag("ball_guide"));
                    TEST_EXPECT_EQ(ctx, a.material, std::string("polycarbonate"));
                    TEST_EXPECT_NEAR(ctx, a.radiusM, 0.22, 1e-6);
                    TEST_EXPECT_NEAR(ctx, a.sweepAngleDeg, 70.0, 1e-6);
                    TEST_EXPECT_NEAR(ctx, a.startAngleDeg, -10.0, 1e-6);
                    TEST_EXPECT_NEAR(ctx, a.widthM, 0.35, 1e-6);
                    TEST_EXPECT_NEAR(ctx, a.thicknessM, 0.00635, 1e-6);
                    TEST_EXPECT_NEAR(ctx, a.axis.y, 1.0, 1e-6);

                    const auto& b = loadedCo.extra[1];
                    TEST_EXPECT_EQ(ctx, b.name, std::string("intake_deflector_plate"));
                    TEST_EXPECT_EQ(ctx, b.type, std::string("box"));
                    TEST_EXPECT_NEAR(ctx, b.dimensionsM.x, 0.30, 1e-6);
                    TEST_EXPECT_NEAR(ctx, b.dimensionsM.y, 0.005, 1e-6);
                    TEST_EXPECT_NEAR(ctx, b.dimensionsM.z, 0.12, 1e-6);

                    const auto& c = loadedCo.extra[2];
                    TEST_EXPECT_EQ(ctx, c.name, std::string("intake_roller_proxy"));
                    TEST_EXPECT_EQ(ctx, c.type, std::string("cylinder"));
                    TEST_EXPECT_NEAR(ctx, c.dimensionsM.x, 0.05, 1e-6);
                    TEST_EXPECT_NEAR(ctx, c.dimensionsM.y, 0.30, 1e-6);
                    TEST_EXPECT_NEAR(ctx, c.axis.y, 1.0, 1e-6);
                }
            }

            // Cleanup
            std::filesystem::remove(tempSidecar);
        }

        // =============================================================
        // 19. CF19: CAD Collider Editing, Modification Tracking, Reverting, and Manifest Saving
        // =============================================================
        {
            std::cout << "  -> CF19: CAD Collider Editing, Modification Tracking, Reverting, and Manifest Saving\n";

            ConfiguratorState state;
            bool ok = state.LoadCADFolder(refPath);
            TEST_EXPECT_TRUE(ctx, ok);
            TEST_EXPECT_TRUE(ctx, state.isCadLoaded);

            // Find a link with colliders
            std::string testLinkName;
            for (const auto& link : state.manifest.links)
            {
                if (!link.colliders.empty())
                {
                    testLinkName = link.name;
                    break;
                }
            }
            TEST_EXPECT_FALSE(ctx, testLinkName.empty());

            const auto* link = state.manifest.FindLink(testLinkName);
            TEST_EXPECT_TRUE(ctx, link != nullptr);
            const std::string colName = link->colliders[0].name;

            TEST_EXPECT_FALSE(ctx, state.IsLinkCADModified(testLinkName));
            TEST_EXPECT_FALSE(ctx, state.IsCADColliderModified(testLinkName, colName));
            TEST_EXPECT_FALSE(ctx, state.IsCADColliderRemoved(testLinkName, colName));

            // Modify collider via manifestOverrides
            auto modCol = link->colliders[0];
            modCol.dimensionsM.x += 0.05;
            state.sidecar.manifestOverrides.ModifyCADCollider(testLinkName, modCol);

            TEST_EXPECT_TRUE(ctx, state.IsCADColliderModified(testLinkName, colName));
            TEST_EXPECT_TRUE(ctx, state.IsLinkCADModified(testLinkName));

            // Revert single collider
            state.RevertCADCollider(testLinkName, colName);
            TEST_EXPECT_FALSE(ctx, state.IsCADColliderModified(testLinkName, colName));
            TEST_EXPECT_FALSE(ctx, state.IsLinkCADModified(testLinkName));

            // Remove CAD collider
            state.RemoveCADCollider(testLinkName, colName);
            TEST_EXPECT_TRUE(ctx, state.IsCADColliderRemoved(testLinkName, colName));
            TEST_EXPECT_TRUE(ctx, state.IsLinkCADModified(testLinkName));

            // Restore CAD collider
            state.RestoreCADCollider(testLinkName, colName);
            TEST_EXPECT_FALSE(ctx, state.IsCADColliderRemoved(testLinkName, colName));
            TEST_EXPECT_FALSE(ctx, state.IsLinkCADModified(testLinkName));

            // Test multiple removals and restoring to empty
            if (link->colliders.size() >= 2)
            {
                const std::string colName2 = link->colliders[1].name;
                state.RemoveCADCollider(testLinkName, colName);
                state.RemoveCADCollider(testLinkName, colName2);
                TEST_EXPECT_TRUE(ctx, state.IsCADColliderRemoved(testLinkName, colName));
                TEST_EXPECT_TRUE(ctx, state.IsCADColliderRemoved(testLinkName, colName2));

                state.RestoreCADCollider(testLinkName, colName);
                TEST_EXPECT_FALSE(ctx, state.IsCADColliderRemoved(testLinkName, colName));
                TEST_EXPECT_TRUE(ctx, state.IsCADColliderRemoved(testLinkName, colName2));

                state.RestoreCADCollider(testLinkName, colName2);
                TEST_EXPECT_FALSE(ctx, state.IsCADColliderRemoved(testLinkName, colName2));
                TEST_EXPECT_FALSE(ctx, state.IsLinkCADModified(testLinkName));
            }

            // Modify multiple and test RevertLinkCADColliders
            modCol.originM.y += 0.10;
            modCol.roles = { "ball_guide" };
            state.sidecar.manifestOverrides.ModifyCADCollider(testLinkName, modCol);
            TEST_EXPECT_TRUE(ctx, state.IsLinkCADModified(testLinkName));

            state.RevertLinkCADColliders(testLinkName);
            TEST_EXPECT_FALSE(ctx, state.IsCADColliderModified(testLinkName, colName));
            TEST_EXPECT_FALSE(ctx, state.IsLinkCADModified(testLinkName));

            // Test Sidecar Saving with manifestOverrides in temporary file
            std::string tempSidecar = (std::filesystem::temp_directory_path() / "test_sidecar_manifest_overrides.json").string();
            modCol.dimensionsM.x = 0.999;
            state.sidecar.manifestOverrides.ModifyCADCollider(testLinkName, modCol);
            TEST_EXPECT_TRUE(ctx, state.SaveSidecar(tempSidecar));

            // Reload and verify persisted manifestOverrides in sidecar
            RobotSchemaLoader loader;
            TEST_EXPECT_TRUE(ctx, loader.LoadSidecarFromFile(tempSidecar));
            const auto& reloadedSidecar = loader.GetSidecar();
            const auto* reloadedModCol = reloadedSidecar.manifestOverrides.FindModifiedCollider(testLinkName, colName);
            TEST_EXPECT_TRUE(ctx, reloadedModCol != nullptr);
            TEST_EXPECT_NEAR(ctx, reloadedModCol->dimensionsM.x, 0.999, 1e-5);

            // Test Collider Selection State
            state.selectedCollider = link->colliders[0].name;
            TEST_EXPECT_EQ(ctx, state.selectedCollider, link->colliders[0].name);
            state.Clear();
            TEST_EXPECT_TRUE(ctx, state.selectedCollider.empty());

            // Cleanup
            if (std::filesystem::exists(tempSidecar))
            {
                std::filesystem::remove(tempSidecar);
            }
        }

        // =============================================================
        // 27. CF27: Moving Colliders Across Links (MoveColliderToLink)
        // =============================================================
        {
            std::cout << "  -> CF27: Moving Colliders Across Links (MoveColliderToLink)\n";

            ConfiguratorState state;
            TEST_EXPECT_TRUE(ctx, state.LoadCADFolder(refPath));

            std::string sourceLinkName;
            for (const auto& l : state.manifest.links)
            {
                if (!l.colliders.empty())
                {
                    sourceLinkName = l.name;
                    break;
                }
            }
            TEST_EXPECT_FALSE(ctx, sourceLinkName.empty());

            std::string targetLinkName;
            for (const auto& l : state.manifest.links)
            {
                if (l.name != sourceLinkName)
                {
                    targetLinkName = l.name;
                    break;
                }
            }
            TEST_EXPECT_FALSE(ctx, targetLinkName.empty());

            const auto* srcLink = state.manifest.FindLink(sourceLinkName);
            TEST_EXPECT_TRUE(ctx, srcLink != nullptr);
            TEST_EXPECT_TRUE(ctx, !srcLink->colliders.empty());

            std::string sourceColName = srcLink->colliders[0].name;
            glm::dvec3 origPos = srcLink->colliders[0].originM;

            // Move from sourceLinkName to targetLinkName
            bool ok = state.MoveColliderToLink(sourceLinkName, targetLinkName, sourceColName);
            TEST_EXPECT_TRUE(ctx, ok);
            TEST_EXPECT_TRUE(ctx, state.sidecar.manifestOverrides.IsColliderRemoved(sourceLinkName, sourceColName));

            // Check that targetLink has it in collisionOverrides extra
            const CollisionOverrideConfig* targetCo = nullptr;
            for (const auto& co : state.sidecar.collisionOverrides)
            {
                if (co.link == targetLinkName) { targetCo = &co; break; }
            }
            TEST_EXPECT_TRUE(ctx, targetCo != nullptr);
            bool foundInTarget = false;
            for (const auto& extraCol : targetCo->extra)
            {
                if (extraCol.name == sourceColName)
                {
                    foundInTarget = true;
                    // Ensure origin was transformed relative to joint pose
                    auto poses = state.ComputeLinkPosesNWU();
                    glm::dvec3 srcPosNWU = poses[sourceLinkName].first;
                    glm::dvec3 targetPosNWU = poses[targetLinkName].first;
                    glm::dvec3 worldPos = srcPosNWU + origPos;
                    glm::dvec3 expectedLocal = worldPos - targetPosNWU;
                    TEST_EXPECT_NEAR(ctx, extraCol.originM.x, expectedLocal.x, 1e-4);
                    TEST_EXPECT_NEAR(ctx, extraCol.originM.y, expectedLocal.y, 1e-4);
                    TEST_EXPECT_NEAR(ctx, extraCol.originM.z, expectedLocal.z, 1e-4);
                    break;
                }
            }
            TEST_EXPECT_TRUE(ctx, foundInTarget);

            // Move back to sourceLinkName
            bool okBack = state.MoveColliderToLink(targetLinkName, sourceLinkName, sourceColName);
            TEST_EXPECT_TRUE(ctx, okBack);
            TEST_EXPECT_FALSE(ctx, state.sidecar.manifestOverrides.IsColliderRemoved(sourceLinkName, sourceColName));
        }

        // =========================================================================
        // CF28: Joint-Relative Flywheel & Intake Wheel Placement
        // =========================================================================
        {
            std::cout << "  -> CF28: Joint-Relative Flywheel & Intake Wheel Placement" << std::endl;
            using namespace FRCBananaSim::Core::ECS::Core;
            using namespace FRCBananaSim::Robot;
            using namespace FRCBananaSim::Robot::Mechanisms::Components;

            ConfiguratorState state;
            TEST_EXPECT_TRUE(ctx, state.LoadCADFolder(refPath));

            // Find a revolute joint from manifest
            const JointDefinition* revJoint = nullptr;
            for (const auto& j : state.manifest.joints)
            {
                if (j.type == "revolute" || j.type == "continuous")
                {
                    revJoint = &j;
                    break;
                }
            }
            TEST_EXPECT_TRUE(ctx, revJoint != nullptr);

            if (revJoint)
            {
                // 1. Mechanism with targetJoint, custom length and zero mountOffsetM
                MechanismConfig mech;
                mech.name = "TestRollerJointAnchored";
                mech.role = "intake";
                mech.targetJoint = revJoint->name;
                mech.parentLink = revJoint->parentLink;
                mech.mountOffsetM = glm::dvec3(0.0, 0.0, 0.0);
                mech.spinAxis = revJoint->axis;
                state.sidecar.mechanisms.push_back(mech);
                RollerConfig explicitRoller;
                explicitRoller.name = mech.name;
                explicitRoller.mechanism = mech.name;
                explicitRoller.link = revJoint->parentLink;
                explicitRoller.targetJoint = revJoint->name;
                explicitRoller.axisLocal = revJoint->axis;
                explicitRoller.radiusM = 0.0254;
                explicitRoller.lengthM = 0.4200;
                state.sidecar.rollers.push_back(explicitRoller);

                Physics::JoltContext jolt;
                TEST_EXPECT_TRUE(ctx, jolt.Initialize());

                Scene scene;
                RobotAssembler assembler(scene, &jolt);
                auto res = assembler.Assemble(state.manifest, state.sidecar, state.materials);

                auto rIt = res.rollerEntities.find(mech.name);
                TEST_EXPECT_TRUE(ctx, rIt != res.rollerEntities.end());
                if (rIt != res.rollerEntities.end())
                {
                    auto* roller = scene.GetComponent<RollerComponent>(rIt->second);
                    TEST_EXPECT_TRUE(ctx, roller != nullptr);
                    if (roller)
                    {
                        glm::vec3 expectedJointOrigin = RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(revJoint->originM));
                        TEST_EXPECT_NEAR(ctx, roller->centerLocalM.x, expectedJointOrigin.x, 1e-4);
                        TEST_EXPECT_NEAR(ctx, roller->centerLocalM.y, expectedJointOrigin.y, 1e-4);
                        TEST_EXPECT_NEAR(ctx, roller->centerLocalM.z, expectedJointOrigin.z, 1e-4);
                        TEST_EXPECT_NEAR(ctx, roller->lengthM, 0.4200, 1e-4);
                    }
                }

                // 2. Mechanism with targetJoint and user mountOffsetM
                glm::dvec3 userOffsetNWU(0.03, -0.02, 0.01);
                state.sidecar.rollers.back().mountOffsetM = userOffsetNWU;

                Scene scene2;
                RobotAssembler assembler2(scene2, &jolt);
                auto res2 = assembler2.Assemble(state.manifest, state.sidecar, state.materials);
                auto rIt2 = res2.rollerEntities.find(mech.name);
                TEST_EXPECT_TRUE(ctx, rIt2 != res2.rollerEntities.end());
                if (rIt2 != res2.rollerEntities.end())
                {
                    auto* roller2 = scene2.GetComponent<RollerComponent>(rIt2->second);
                    TEST_EXPECT_TRUE(ctx, roller2 != nullptr);
                    if (roller2)
                    {
                        glm::vec3 expectedOffset = RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(revJoint->originM + userOffsetNWU));
                        TEST_EXPECT_NEAR(ctx, roller2->centerLocalM.x, expectedOffset.x, 1e-4);
                        TEST_EXPECT_NEAR(ctx, roller2->centerLocalM.y, expectedOffset.y, 1e-4);
                        TEST_EXPECT_NEAR(ctx, roller2->centerLocalM.z, expectedOffset.z, 1e-4);
                    }
                }

                // 3. No explicit roller: mechanism alone creates no roller
                MechanismConfig noRollerMech;
                noRollerMech.name = "TestRollerAbsent";
                noRollerMech.role = "intake";
                noRollerMech.parentLink = revJoint->parentLink;
                noRollerMech.mountOffsetM = userOffsetNWU;
                state.sidecar.mechanisms.push_back(noRollerMech);

                Scene scene3;
                RobotAssembler assembler3(scene3, &jolt);
                auto res3 = assembler3.Assemble(state.manifest, state.sidecar, state.materials);
                TEST_EXPECT_TRUE(ctx, res3.rollerEntities.find(noRollerMech.name) == res3.rollerEntities.end());
            }
        }

        // =========================================================================
        // CF29: Multi-Shaft Mechanism Gearing & Declarative Roller Assembly
        // =========================================================================
        {
            std::cout << "  -> CF29: Multi-Shaft Mechanism Gearing & Declarative Roller Assembly" << std::endl;
            using namespace FRCBananaSim::Core::ECS::Core;
            using namespace FRCBananaSim::Robot;
            using namespace FRCBananaSim::Robot::Mechanisms::Components;

            ConfiguratorState state;
            bool loaded = state.LoadCADFolder(refPath);
            TEST_EXPECT_TRUE(ctx, loaded);

            Physics::JoltContext jolt;
            jolt.Initialize();

            // 1. Configure an Intake Mechanism driving 6 interconnected shafts
            MechanismConfig intakeMech;
            intakeMech.name = "SixShaftIntake";
            intakeMech.role = "intake";
            intakeMech.motorPreset = "KrakenX44";
            intakeMech.gearRatio = 2.5;
            state.sidecar.mechanisms.push_back(intakeMech);

            const size_t kNumShafts = 6;
            for (size_t k = 0; k < kNumShafts; ++k)
            {
                RollerConfig shaft;
                shaft.name = "Intake_Shaft_" + std::to_string(k + 1);
                shaft.mechanism = "SixShaftIntake";
                if (!state.manifest.joints.empty())
                {
                    shaft.targetJoint = state.manifest.joints[k % state.manifest.joints.size()].name;
                }
                shaft.mountOffsetM = glm::dvec3(0.01 * (k + 1), -0.005 * (k + 1), 0.002 * (k + 1));
                shaft.radiusM = 0.0254 * (1.0 + 0.1 * k);
                shaft.lengthM = 0.3000 + 0.02 * k;
                shaft.speedRatio = 1.0 + 0.25 * k; // 1.0, 1.25, 1.5, 1.75, 2.0, 2.25
                shaft.inverted = (k % 2 == 1);     // Alternating rotation
                shaft.surface = (k % 2 == 0) ? "silicone_green" : "neoprene_black";
                shaft.rigid = (k == 5);

                state.sidecar.rollers.push_back(shaft);
            }

            // 2. Test Round-Trip Serialization to JSON
            std::string jsonOut = RobotSidecarSerializer::SerializeToString(state.sidecar);
            nlohmann::json parsedJson = nlohmann::json::parse(jsonOut);
            RobotSchemaLoader loader;
            bool sidecarOk = loader.LoadSidecarFromJson(parsedJson);
            TEST_EXPECT_TRUE(ctx, sidecarOk);
            const auto& deserializedSidecar = loader.GetSidecar();

            TEST_EXPECT_EQ(ctx, deserializedSidecar.rollers.size(), kNumShafts);
            for (size_t k = 0; k < kNumShafts; ++k)
            {
                const auto& orig = state.sidecar.rollers[k];
                const auto& parsed = deserializedSidecar.rollers[k];
                TEST_EXPECT_EQ(ctx, parsed.name, orig.name);
                TEST_EXPECT_EQ(ctx, parsed.mechanism, orig.mechanism);
                TEST_EXPECT_EQ(ctx, parsed.targetJoint, orig.targetJoint);
                TEST_EXPECT_NEAR(ctx, parsed.speedRatio, orig.speedRatio, 1e-4);
                TEST_EXPECT_EQ(ctx, parsed.inverted, orig.inverted);
                TEST_EXPECT_NEAR(ctx, parsed.radiusM, orig.radiusM, 1e-4);
                TEST_EXPECT_NEAR(ctx, parsed.lengthM, orig.lengthM, 1e-4);
                TEST_EXPECT_NEAR(ctx, parsed.mountOffsetM.x, orig.mountOffsetM.x, 1e-4);
                TEST_EXPECT_NEAR(ctx, parsed.mountOffsetM.y, orig.mountOffsetM.y, 1e-4);
                TEST_EXPECT_NEAR(ctx, parsed.mountOffsetM.z, orig.mountOffsetM.z, 1e-4);
            }

            // 3. Assemble and verify all 6 shaft entities instantiate in scene
            Scene scene;
            RobotAssembler assembler(scene, &jolt);
            auto res = assembler.Assemble(state.manifest, state.sidecar, state.materials);

            auto mechIt = res.mechanismEntities.find("SixShaftIntake");
            TEST_EXPECT_TRUE(ctx, mechIt != res.mechanismEntities.end());
            Entity driverEntity = (mechIt != res.mechanismEntities.end()) ? mechIt->second : invalidEntity;

            for (size_t k = 0; k < kNumShafts; ++k)
            {
                std::string shaftName = "Intake_Shaft_" + std::to_string(k + 1);
                auto rIt = res.rollerEntities.find(shaftName);
                TEST_EXPECT_TRUE(ctx, rIt != res.rollerEntities.end());

                if (rIt != res.rollerEntities.end())
                {
                    auto* roller = scene.GetComponent<RollerComponent>(rIt->second);
                    TEST_EXPECT_TRUE(ctx, roller != nullptr);
                    if (roller)
                    {
                        TEST_EXPECT_EQ(ctx, roller->driverMechanism, "SixShaftIntake");
                        TEST_EXPECT_EQ(ctx, roller->driverEntity, driverEntity);
                        TEST_EXPECT_NEAR(ctx, roller->speedRatio, 1.0 + 0.25 * k, 1e-4);
                        TEST_EXPECT_EQ(ctx, roller->inverted, (k % 2 == 1));
                        TEST_EXPECT_NEAR(ctx, roller->radiusM, 0.0254 * (1.0 + 0.1 * k), 1e-4);
                        TEST_EXPECT_NEAR(ctx, roller->lengthM, 0.3000 + 0.02 * k, 1e-4);

                        // Check joint-relative centerLocalM
                        const auto* jPtr = state.manifest.FindJoint(state.sidecar.rollers[k].targetJoint);
                        if (jPtr)
                        {
                            glm::vec3 expectedCenter = RobotSchemaLoader::ConvertNWUVectorToEngine(
                                glm::vec3(jPtr->originM + state.sidecar.rollers[k].mountOffsetM));
                            TEST_EXPECT_NEAR(ctx, roller->centerLocalM.x, expectedCenter.x, 1e-4);
                            TEST_EXPECT_NEAR(ctx, roller->centerLocalM.y, expectedCenter.y, 1e-4);
                            TEST_EXPECT_NEAR(ctx, roller->centerLocalM.z, expectedCenter.z, 1e-4);
                        }
                    }
                }
            }
        }

        // =============================================================
        // Preserve World Position When Re-Parenting Mechanisms, Rollers, Sensors
        // =============================================================
        {
            std::cout << "  -> Link Re-Parenting World Position Preservation\n";

            ConfiguratorState state;
            state.isCadLoaded = true;

            LinkDefinition rootLink;
            rootLink.name = "base_link";
            rootLink.isRoot = true;

            LinkDefinition turretLink;
            turretLink.name = "gear";

            JointDefinition turretJoint;
            turretJoint.name = "turret_yaw";
            turretJoint.type = "revolute";
            turretJoint.parentLink = "base_link";
            turretJoint.childLink = "gear";
            turretJoint.originM = glm::dvec3(0.25, -0.10, 0.40);
            turretJoint.axis = glm::dvec3(0.0, 0.0, 1.0);

            JointDefinition wheelJoint;
            wheelJoint.name = "flywheel_spin";
            wheelJoint.type = "continuous";
            wheelJoint.parentLink = "base_link";
            wheelJoint.childLink = "flywheel_wheel";
            wheelJoint.originM = glm::dvec3(0.30, 0.05, 0.55);
            wheelJoint.axis = glm::dvec3(0.0, 1.0, 0.0);

            state.manifest.links = { rootLink, turretLink };
            state.manifest.joints = { turretJoint, wheelJoint };

            const auto poses = state.ComputeLinkPosesNWU();
            const glm::dvec3 basePos = poses.at("base_link").first;
            const glm::dquat baseRot = poses.at("base_link").second;
            const glm::dvec3 gearPos = poses.at("gear").first;
            const glm::dquat gearRot = poses.at("gear").second;

            // 1. Flywheel mechanism with targetJoint + mountOffsetM moved from base_link -> gear -> base_link
            MechanismConfig flywheel;
            flywheel.name = "Flywheel";
            flywheel.role = "flywheel";
            flywheel.parentLink = "base_link";
            flywheel.targetJoint = "flywheel_spin";
            flywheel.mountOffsetM = glm::dvec3(0.01, -0.02, 0.03);
            flywheel.spinAxis = glm::dvec3(0.0, 1.0, 0.0);

            const glm::dvec3 origWorld = basePos + (baseRot * (wheelJoint.originM + flywheel.mountOffsetM));

            TEST_EXPECT_TRUE(ctx, state.SetMechanismParentLinkPreserveWorld(flywheel, "gear"));
            TEST_EXPECT_EQ(ctx, flywheel.parentLink, "gear");
            const glm::dvec3 reparentedWorld = gearPos + (gearRot * (wheelJoint.originM + flywheel.mountOffsetM));
            TEST_EXPECT_NEAR(ctx, reparentedWorld.x, origWorld.x, 1e-6);
            TEST_EXPECT_NEAR(ctx, reparentedWorld.y, origWorld.y, 1e-6);
            TEST_EXPECT_NEAR(ctx, reparentedWorld.z, origWorld.z, 1e-6);
            // Relative mountOffsetM must differ because gear is offset from base_link
            TEST_EXPECT_NEAR(ctx, flywheel.mountOffsetM.x, 0.01 - 0.25, 1e-6);
            TEST_EXPECT_NEAR(ctx, flywheel.mountOffsetM.y, -0.02 + 0.10, 1e-6);
            TEST_EXPECT_NEAR(ctx, flywheel.mountOffsetM.z, 0.03 - 0.40, 1e-6);

            // Moving back restores original mountOffsetM
            TEST_EXPECT_TRUE(ctx, state.SetMechanismParentLinkPreserveWorld(flywheel, "base_link"));
            TEST_EXPECT_NEAR(ctx, flywheel.mountOffsetM.x, 0.01, 1e-6);
            TEST_EXPECT_NEAR(ctx, flywheel.mountOffsetM.y, -0.02, 1e-6);
            TEST_EXPECT_NEAR(ctx, flywheel.mountOffsetM.z, 0.03, 1e-6);

            // 2. Explicit roller moved from base_link -> gear
            RollerConfig roller;
            roller.name = "ShooterShaft";
            roller.mechanism = "Flywheel";
            roller.link = "base_link";
            roller.targetJoint = "flywheel_spin";
            roller.mountOffsetM = glm::dvec3(0.0, 0.04, -0.01);
            const glm::dvec3 origRollerWorld = basePos + (baseRot * (wheelJoint.originM + roller.mountOffsetM));

            TEST_EXPECT_TRUE(ctx, state.SetRollerParentLinkPreserveWorld(roller, "gear"));
            TEST_EXPECT_EQ(ctx, roller.link, "gear");
            const glm::dvec3 reparentedRollerWorld = gearPos + (gearRot * (wheelJoint.originM + roller.mountOffsetM));
            TEST_EXPECT_NEAR(ctx, reparentedRollerWorld.x, origRollerWorld.x, 1e-6);
            TEST_EXPECT_NEAR(ctx, reparentedRollerWorld.y, origRollerWorld.y, 1e-6);
            TEST_EXPECT_NEAR(ctx, reparentedRollerWorld.z, origRollerWorld.z, 1e-6);

            // 3. BeamBreak & LaserCAN sensors moved from base_link -> gear
            SensorConfig beam;
            beam.name = "FeederBeam";
            beam.type = "beam_break";
            beam.parentLink = "base_link";
            beam.emitterM = glm::dvec3(0.20, -0.05, 0.35);
            beam.receiverM = glm::dvec3(0.20, 0.05, 0.35);
            const glm::dvec3 origEmWorld = basePos + (baseRot * beam.emitterM);
            const glm::dvec3 origRecWorld = basePos + (baseRot * beam.receiverM);

            TEST_EXPECT_TRUE(ctx, state.SetSensorParentLinkPreserveWorld(beam, "gear"));
            TEST_EXPECT_EQ(ctx, beam.parentLink, "gear");
            const glm::dvec3 newEmWorld = gearPos + (gearRot * beam.emitterM);
            const glm::dvec3 newRecWorld = gearPos + (gearRot * beam.receiverM);
            TEST_EXPECT_NEAR(ctx, newEmWorld.x, origEmWorld.x, 1e-6);
            TEST_EXPECT_NEAR(ctx, newEmWorld.y, origEmWorld.y, 1e-6);
            TEST_EXPECT_NEAR(ctx, newEmWorld.z, origEmWorld.z, 1e-6);
            TEST_EXPECT_NEAR(ctx, newRecWorld.x, origRecWorld.x, 1e-6);
            TEST_EXPECT_NEAR(ctx, newRecWorld.y, origRecWorld.y, 1e-6);
            TEST_EXPECT_NEAR(ctx, newRecWorld.z, origRecWorld.z, 1e-6);
        }

        // =============================================================
        // 30. CF30: Sidecar Joint Parent & Origin Overrides (Preserving CAD World Pivot)
        // =============================================================
        {
            std::cout << "  -> CF30: Sidecar Joint Parent & Origin Overrides\n";

            ConfiguratorState state;
            LinkDefinition baseL, gearL, hoodL;
            baseL.name = "base_link";
            baseL.isRoot = true;
            baseL.massKg = 5.0;
            gearL.name = "gear";
            gearL.massKg = 1.0;
            hoodL.name = "moving_hood";
            hoodL.massKg = 0.4;
            state.manifest.links = { baseL, gearL, hoodL };

            JointDefinition turretJ, hoodJ;
            turretJ.name = "turret_joint";
            turretJ.type = "revolute";
            turretJ.parentLink = "base_link";
            turretJ.childLink = "gear";
            turretJ.originM = glm::dvec3(-0.22701, 0.0, 0.361848);
            turretJ.axis = glm::dvec3(0.0, 0.0, 1.0);

            hoodJ.name = "hood_joint";
            hoodJ.type = "revolute";
            hoodJ.parentLink = "base_link";
            hoodJ.childLink = "moving_hood";
            hoodJ.originM = glm::dvec3(-0.156811, -0.076276, 0.406618);
            hoodJ.axis = glm::dvec3(0.0, 1.0, 0.0);
            state.manifest.joints = { turretJ, hoodJ };
            state.isCadLoaded = true;

            // Compute preserved origin when re-parenting hood_joint from base_link -> gear
            auto linkWorld = ComputeManifestLinkWorldPositionsNWU(state.manifest);
            glm::dvec3 cadWorldPivot = linkWorld.at("base_link") + hoodJ.originM;
            glm::dvec3 gearRelativeOrigin = cadWorldPivot - linkWorld.at("gear");

            JointLimitOverride ov;
            ov.hasLimitOverride = false;
            ov.parentLink = "gear";
            ov.hasOriginOverride = true;
            ov.originM = gearRelativeOrigin;
            state.sidecar.jointOverrides["hood_joint"] = ov;

            // Linter accepts valid override
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // Linter catches missing parentLink & parentLink == childLink
            state.sidecar.jointOverrides["hood_joint"].parentLink = "non_existent_link";
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());
            state.sidecar.jointOverrides["hood_joint"].parentLink = "moving_hood";
            state.RunLinter();
            TEST_EXPECT_FALSE(ctx, state.linterErrors.empty());
            state.sidecar.jointOverrides["hood_joint"].parentLink = "gear";
            state.RunLinter();
            TEST_EXPECT_TRUE(ctx, state.linterErrors.empty());

            // Save & Reload round-trip preserves parentLink, origin_m, and CAD defaults when hasLimitOverride == false
            std::string tempPath = (std::filesystem::temp_directory_path() / "test_sidecar_joint_parent_ov.json").string();
            TEST_EXPECT_TRUE(ctx, state.SaveSidecar(tempPath));

            ConfiguratorState reloaded;
            reloaded.manifest = state.manifest;
            reloaded.isCadLoaded = true;
            TEST_EXPECT_TRUE(ctx, reloaded.LoadSidecar(tempPath));

            const auto* reloadedOv = reloaded.sidecar.FindJointOverride("hood_joint");
            TEST_EXPECT_TRUE(ctx, reloadedOv != nullptr);
            TEST_EXPECT_FALSE(ctx, reloadedOv->hasLimitOverride);
            TEST_EXPECT_EQ(ctx, reloaded.sidecar.GetEffectiveJointParent("hood_joint", state.manifest), "gear");
            glm::dvec3 effOrig = reloaded.sidecar.GetEffectiveJointOrigin("hood_joint", state.manifest);
            TEST_EXPECT_NEAR(ctx, effOrig.x, 0.070199, 1e-6);
            TEST_EXPECT_NEAR(ctx, effOrig.y, -0.076276, 1e-6);
            TEST_EXPECT_NEAR(ctx, effOrig.z, 0.044770, 1e-6);

            // Verify RobotAssembler honors sidecar joint parent + origin override cleanly without altering manifest
            Physics::JoltContext jolt;
            jolt.Initialize();
            Core::ECS::Core::Scene scene;
            Robot::RobotAssembler assembler(scene, &jolt);
            MaterialLibrary mats;
            auto assembled = assembler.Assemble(state.manifest, reloaded.sidecar, mats, glm::vec3(0.0f));
            TEST_EXPECT_TRUE(ctx, assembled.jointEntities.find("hood_joint") != assembled.jointEntities.end());
            auto jIt = assembled.jointEntities.find("hood_joint");
            auto* jComp = scene.GetComponent<Physics::Components::JointComponent>(jIt->second);
            TEST_EXPECT_TRUE(ctx, jComp != nullptr);
            TEST_EXPECT_TRUE(ctx, jComp->parentEntity == assembled.linkEntities.at("gear"));
            jolt.Shutdown();

            std::filesystem::remove(tempPath);
        }

        // =============================================================
        // CF-last: Sidecar data-loss guards (failed load, unknown
        // fields, dirty tracking, backup + atomic save)
        // =============================================================
        {
            std::cout << "  -> CF: Sidecar data-loss guards\n";
            namespace fs = std::filesystem;
            fs::path dir = fs::temp_directory_path() / "banana_sidecar_guard_test";
            fs::remove_all(dir);
            fs::create_directories(dir);
            fs::copy_file(refPath + "/manifest.json", dir / "manifest.json");

            auto readAll = [](const fs::path& path) {
                std::ifstream in(path);
                return std::string(std::istreambuf_iterator<char>(in),
                                   std::istreambuf_iterator<char>());
            };

            // Broken sidecar: load flags it, save over it is refused,
            // and the original bytes survive untouched.
            const std::string broken = "{ this is not json";
            { std::ofstream out(dir / "sidecar.json"); out << broken; }
            {
                ConfiguratorState state;
                TEST_EXPECT_TRUE(ctx, state.LoadCADFolder(dir.string()));
                TEST_EXPECT_TRUE(ctx, state.sidecarLoadFailed);
                TEST_EXPECT_FALSE(ctx, state.SaveSidecar());
                TEST_EXPECT_EQ(ctx, readAll(dir / "sidecar.json"), broken);
                // Saving somewhere else is still allowed.
                TEST_EXPECT_TRUE(ctx, state.SaveSidecar((dir / "elsewhere.json").string()));
            }

            // Unknown/future fields survive a load -> edit -> save round-trip,
            // dirty tracking flips on edit and clears on save, and the
            // previous file is backed up.
            {
                ConfiguratorState seed;
                TEST_EXPECT_TRUE(ctx, seed.LoadCADFolder(refPath));
                std::string validPath = (dir / "sidecar.json").string();
                TEST_EXPECT_TRUE(ctx, seed.SaveSidecar(validPath));
                std::string text = readAll(validPath);
                text.insert(text.find('{') + 1,
                            "\n  \"futureField\": { \"nested\": 42 },");
                { std::ofstream out(validPath); out << text; }

                ConfiguratorState state;
                TEST_EXPECT_TRUE(ctx, state.LoadCADFolder(dir.string()));
                TEST_EXPECT_FALSE(ctx, state.sidecarLoadFailed);
                TEST_EXPECT_FALSE(ctx, state.IsSidecarDirty());
                state.sidecar.electrical.openCircuitVoltageV += 0.1;
                TEST_EXPECT_TRUE(ctx, state.IsSidecarDirty());
                TEST_EXPECT_TRUE(ctx, state.SaveSidecar());
                TEST_EXPECT_FALSE(ctx, state.IsSidecarDirty());
                TEST_EXPECT_TRUE(ctx, readAll(validPath).find("futureField") != std::string::npos);
                TEST_EXPECT_TRUE(ctx, fs::exists(validPath + ".bak"));
                TEST_EXPECT_FALSE(ctx, fs::exists(validPath + ".tmp"));

                // Battery preset switching (FTC Standard vs FRC Standard) round-trips through sidecar.json
                state.ApplyBatteryPreset(true);
                TEST_EXPECT_TRUE(ctx, state.IsSidecarDirty());
                TEST_EXPECT_NEAR(ctx, state.sidecar.electrical.openCircuitVoltageV, 12.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, state.sidecar.electrical.internalResistanceOhm, 0.120, 1e-6);
                TEST_EXPECT_NEAR(ctx, state.sidecar.electrical.quiescentCurrentA, 0.35, 1e-6);
                TEST_EXPECT_TRUE(ctx, state.SaveSidecar());

                ConfiguratorState reloadedFtc;
                TEST_EXPECT_TRUE(ctx, reloadedFtc.LoadCADFolder(dir.string()));
                TEST_EXPECT_NEAR(ctx, reloadedFtc.sidecar.electrical.internalResistanceOhm, 0.120, 1e-6);
                TEST_EXPECT_NEAR(ctx, reloadedFtc.sidecar.electrical.brownoutShutoffV, 7.0, 1e-6);

                reloadedFtc.ApplyBatteryPreset(false);
                TEST_EXPECT_NEAR(ctx, reloadedFtc.sidecar.electrical.openCircuitVoltageV, 12.6, 1e-6);
                TEST_EXPECT_NEAR(ctx, reloadedFtc.sidecar.electrical.internalResistanceOhm, 0.023, 1e-6);
            }
            fs::remove_all(dir);
        }
    }
}
