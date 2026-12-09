/**
 * @file CalibrationOverlayTest.cpp
 * @brief Verifies SHA-256 vectors, canonical JSON invariance, CalibrationParameterRegistry unit/bounds checks,
 *        calibrated.json precedence, per-subsystem stale invalidation, and non-destructive revert.
 */

#include "Robot/CalibrationOverlayTest.h"

#include "Calibration/Sha256.h"
#include "Calibration/CalibrationParameterRegistry.h"
#include "Calibration/CalibrationOverlay.h"
#include "Core/ECS/Core/Scene.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"
#include "Robot/Mechanisms/Components/DifferentialComponent.h"
#include "Robot/Mechanisms/Components/CouplingComponent.h"
#include "Robot/Mechanisms/Systems/DifferentialMechanismSystem.h"
#include "Robot/Mechanisms/Systems/MechanismSystem.h"
#include "Physics/JoltContext.h"
#include "Physics/Systems/PhysicsSystem.h"
#include "Physics/Systems/JointKinematicsSystem.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/JointComponent.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Actuation/Components/BatteryComponent.h"
#include "Robot/Drivetrain/Components/SwerveChassisComponent.h"

#include <filesystem>
#include <fstream>
#include <iostream>

namespace FRCBananaSim::Tests
{
    namespace
    {
        std::filesystem::path MakeTempDir(const std::string& suffix)
        {
            std::filesystem::path dir = std::filesystem::temp_directory_path() / ("frc_banana_cal_test_" + suffix);
            std::filesystem::remove_all(dir);
            std::filesystem::create_directories(dir);
            return dir;
        }

        void WriteTextFile(const std::filesystem::path& path, const std::string& content)
        {
            std::ofstream out(path, std::ios::binary | std::ios::trunc);
            out << content;
        }
    }

    void RunCalibrationOverlayTest(TestContext& ctx)
    {
        std::cout << "[RUN ] CalibrationOverlayTest\n";

        // 1. Standard FIPS 180-4 SHA-256 test vectors + canonical JSON invariance
        {
            TEST_EXPECT_TRUE(ctx, Calibration::ComputeSha256Hex("") ==
                "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
            TEST_EXPECT_TRUE(ctx, Calibration::ComputeSha256Hex("abc") ==
                "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");

            const nlohmann::json j1 = nlohmann::json::parse(R"({ "b": 2, "a": { "y": 10, "x": 5 } })");
            const nlohmann::json j2 = nlohmann::json::parse("{\n  \"a\": {\r\n    \"x\": 5,\n    \"y\": 10\n  },\n  \"b\": 2\n}");
            TEST_EXPECT_TRUE(ctx, Calibration::ComputeCanonicalJsonSha256(j1) ==
                Calibration::ComputeCanonicalJsonSha256(j2));
        }

        // 2. Canonical Parameter Registry metadata, wildcard lookup, units, and bounds
        {
            const auto* specScrub = Calibration::CalibrationParameterRegistry::FindSpec("swerve.steer.scrubEffectiveRadiusM");
            TEST_EXPECT_TRUE(ctx, specScrub != nullptr);
            if (specScrub)
            {
                TEST_EXPECT_TRUE(ctx, specScrub->subsystem == "swerve");
                TEST_EXPECT_TRUE(ctx, specScrub->unit == "m");
            }

            const auto* specMech = Calibration::CalibrationParameterRegistry::FindSpec("mechanisms.shooter_top.momentOfInertiaKgM2");
            TEST_EXPECT_TRUE(ctx, specMech != nullptr);
            if (specMech)
            {
                TEST_EXPECT_TRUE(ctx, specMech->subsystem == "mechanisms.flywheel");
                TEST_EXPECT_TRUE(ctx, specMech->unit == "kg*m^2");
            }

            const auto expandedSpecs = Calibration::CalibrationParameterRegistry::GetSpecsForSubsystem("mechanisms.hood", "arm");
            TEST_EXPECT_TRUE(ctx, expandedSpecs.size() >= 6);
            bool foundExpandedKey = false;
            for (const auto& s : expandedSpecs)
            {
                if (s.canonicalKey == "mechanisms.hood.gravityTorquePeakNm") foundExpandedKey = true;
            }
            TEST_EXPECT_TRUE(ctx, foundExpandedKey);

            // Unit conversion + physical bound validation
            std::string err;
            auto siOpt = Calibration::CalibrationParameterRegistry::ConvertToSI(24.0, "mohm", "electrical.internalResistanceOhm", &err);
            TEST_EXPECT_TRUE(ctx, siOpt.has_value());
            if (siOpt) TEST_EXPECT_NEAR(ctx, *siOpt, 0.024, 1e-9);

            auto outOfBounds = Calibration::CalibrationParameterRegistry::ConvertToSI(500.0, "ohm", "electrical.internalResistanceOhm", &err);
            TEST_EXPECT_FALSE(ctx, outOfBounds.has_value());
        }

        // 3. End-to-end overlay precedence, selective SHA-256 invalidation, and clean revert
        {
            const std::filesystem::path dir = MakeTempDir("end_to_end");

            const std::string manifestJson = R"({
                "schemaVersion": "1.0.0",
                "robotName": "CalTestBot",
                "units": "SI",
                "coordinateSystem": "NWU",
                "massSummary": { "totalMass_kg": 48.0, "centerOfMass_m": [0.0, 0.0, 0.25] },
                "links": [
                    {
                        "name": "base_link",
                        "isRoot": true,
                        "mass_kg": 48.0,
                        "centerOfMass_m": [0.0, 0.0, 0.25],
                        "inertiaTensor_kgm2": { "ixx": 2.0, "iyy": 2.5, "izz": 3.0, "ixy": 0.0, "ixz": 0.0, "iyz": 0.0 },
                        "material": "aluminum_6061",
                        "colliders": [{ "name": "chassis_box", "type": "box", "origin_m": [0.0, 0.0, 0.20], "dimensions_m": [0.65, 0.65, 0.15], "material": "aluminum_6061" }]
                    }
                ],
                "joints": []
            })";

            auto makeSidecar = [](double flywheelCoulomb, double flywheelViscous) -> std::string {
                nlohmann::json s = nlohmann::json::parse(R"({
                    "schemaVersion": "1.0.0",
                    "electrical": {
                        "openCircuitVoltageV": 12.6,
                        "internalResistanceOhm": 0.021,
                        "quiescentCurrentA": 1.5,
                        "brownoutWarningV": 6.8,
                        "brownoutShutoffV": 6.3,
                        "brownoutRecoveryV": 7.5
                    },
                    "swerve": {
                        "chassisLink": "base_link",
                        "driveMotorPreset": "KrakenX60",
                        "steerMotorPreset": "KrakenX44",
                        "driveGearRatio": 5.36,
                        "steerGearRatio": 21.43,
                        "driveEfficiency": 0.96,
                        "steerEfficiency": 0.92,
                        "wheelRadius_m": 0.0508,
                        "modules": [
                            { "name": "FL", "pos_m": [ 0.27,  0.27, 0.0], "driveCanId": 1, "steerCanId": 2, "cancoderId": 3 },
                            { "name": "FR", "pos_m": [ 0.27, -0.27, 0.0], "driveCanId": 4, "steerCanId": 5, "cancoderId": 6 },
                            { "name": "RL", "pos_m": [-0.27,  0.27, 0.0], "driveCanId": 7, "steerCanId": 8, "cancoderId": 9 },
                            { "name": "RR", "pos_m": [-0.27, -0.27, 0.0], "driveCanId": 10, "steerCanId": 11, "cancoderId": 12 }
                        ]
                    },
                    "mechanisms": [
                        {
                            "name": "shooter",
                            "role": "flywheel",
                            "parentLink": "base_link",
                            "motorPreset": "KrakenX60",
                            "gearRatio": 1.5,
                            "efficiency": 0.95,
                            "flywheelInertia_kgm2": 0.004,
                            "rollerRadius_m": 0.0508,
                            "rollerLength_m": 0.20,
                            "coulombFriction": 0.04,
                            "viscousDamping": 0.002,
                            "controllers": [{ "canId": 20, "vendor": "CTRE_TalonFX" }]
                        }
                    ]
                })");
                s["mechanisms"][0]["coulombFriction"] = flywheelCoulomb;
                s["mechanisms"][0]["viscousDamping"] = flywheelViscous;
                return s.dump(2);
            };

            const std::string materialsJson = R"({
                "materials": [
                    { "name": "aluminum_6061", "density_kg_m3": 2700.0, "friction": 0.45, "restitution": 0.05 },
                    { "name": "tire", "density_kg_m3": 1100.0, "friction": 1.0, "restitution": 0.05 },
                    { "name": "carpet", "density_kg_m3": 400.0, "friction": 0.95, "restitution": 0.01 }
                ],
                "materialPairs": [
                    { "materialA": "tire", "materialB": "carpet", "staticFriction": 1.15, "dynamicFriction": 0.98, "rollingResistance": 0.015 }
                ]
            })";

            const auto manifestPath = dir / "manifest.json";
            const auto sidecarPath = dir / "sidecar.json";
            const auto materialsPath = dir / "materials.json";
            const auto calibratedPath = dir / "calibrated.json";

            WriteTextFile(manifestPath, manifestJson);
            WriteTextFile(sidecarPath, makeSidecar(0.04, 0.002));
            WriteTextFile(materialsPath, materialsJson);

            const std::string manifestDiskHashBefore = Calibration::ComputeFileRawSha256(manifestPath.string());
            const std::string sidecarDiskHashBefore = Calibration::ComputeFileRawSha256(sidecarPath.string());

            // Baseline load without calibrated.json
            Robot::Schema::RobotSchemaLoader baseLoader;
            TEST_EXPECT_TRUE(ctx, baseLoader.LoadRobot(manifestPath.string(), sidecarPath.string(), materialsPath.string()));
            const auto& baseHashes = baseLoader.GetBaseSourceHashes();

            // Build & write calibrated.json
            Calibration::CalibrationOverlay overlay;
            overlay.robotName = "CalTestBot";
            {
                Calibration::SubsystemCalibration elecSub;
                elecSub.parameters["electrical.internalResistanceOhm"] = { 38.0, "mohm", 0.038, 0.002 };
                elecSub.parameters["electrical.openCircuitVoltageV"] = { 12.82, "V", 12.82, 0.05 };
                overlay.SetSubsystemCalibration("electrical", elecSub, baseHashes);

                Calibration::SubsystemCalibration swerveSub;
                swerveSub.parameters["swerve.steer.scrubEffectiveRadiusM"] = { 0.024, "m", 0.024, 0.002 };
                swerveSub.parameters["swerve.tire.rollingResistanceCoeff"] = { 0.028, "dimensionless", 0.028, 0.003 };
                overlay.SetSubsystemCalibration("swerve", swerveSub, baseHashes);

                Calibration::SubsystemCalibration fwSub;
                fwSub.parameters["mechanisms.shooter.coulombFrictionTorqueNm"] = { 0.19, "Nm", 0.19, 0.01 };
                fwSub.parameters["mechanisms.shooter.momentOfInertiaKgM2"] = { 0.0075, "kg*m^2", 0.0075, 0.0005 };
                overlay.SetSubsystemCalibration("mechanisms.shooter", fwSub, baseHashes);

                Calibration::SubsystemCalibration matSub;
                matSub.materialPairs.push_back({ "tire", "carpet", 1.05, 0.82, 0.025 });
                overlay.SetSubsystemCalibration("materials", matSub, baseHashes);
            }
            std::string ioErr;
            TEST_EXPECT_TRUE(ctx, !overlay.SaveToFile(sidecarPath.string(), &ioErr));
            TEST_EXPECT_TRUE(ctx, Calibration::ComputeFileRawSha256(sidecarPath.string()) == sidecarDiskHashBefore);
            TEST_EXPECT_TRUE(ctx, overlay.SaveToFile(calibratedPath.string(), &ioErr));

            // Reload and assemble with calibrated.json present -> calibrated overrides active
            {
                Core::ECS::Core::Scene scene;
                Robot::RobotAssembler assembler(scene, nullptr);
                Robot::AssembledRobot robot = assembler.AssembleFromFiles(
                    manifestPath.string(), sidecarPath.string(), materialsPath.string());
                TEST_EXPECT_TRUE(ctx, robot.isSuccess);

                const auto* bComp = scene.GetComponent<Actuation::Components::BatteryComponent>(robot.batteryEntity);
                TEST_EXPECT_TRUE(ctx, bComp != nullptr);
                if (bComp)
                {
                    TEST_EXPECT_NEAR(ctx, bComp->batteryModel.GetInternalResistance(), 0.038, 1e-6);
                    TEST_EXPECT_NEAR(ctx, bComp->batteryModel.GetNominalVoltage(), 12.82, 1e-6);
                }

                const auto* chassisComp = scene.GetComponent<Robot::Drivetrain::Components::SwerveChassisComponent>(robot.chassisEntity);
                TEST_EXPECT_TRUE(ctx, chassisComp != nullptr && chassisComp->drivetrainModel != nullptr);
                if (chassisComp && chassisComp->drivetrainModel)
                {
                    const auto& cfg = chassisComp->drivetrainModel->GetConfig();
                    TEST_EXPECT_NEAR(ctx, cfg.steer.scrubEffectiveRadius, 0.024, 1e-6);
                    TEST_EXPECT_NEAR(ctx, cfg.tire.muKinetic, 0.82, 1e-6);
                    TEST_EXPECT_NEAR(ctx, cfg.tire.muStatic, 1.05, 1e-6);
                    TEST_EXPECT_NEAR(ctx, cfg.tire.rollingResistance, 0.025, 1e-6);
                }

                auto fwIt = robot.mechanismEntities.find("shooter");
                TEST_EXPECT_TRUE(ctx, fwIt != robot.mechanismEntities.end());
                if (fwIt != robot.mechanismEntities.end())
                {
                    const auto* fw = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(fwIt->second);
                    TEST_EXPECT_TRUE(ctx, fw != nullptr);
                    if (fw)
                    {
                        TEST_EXPECT_NEAR(ctx, fw->coulombFrictionNm, 0.19, 1e-6);
                        TEST_EXPECT_NEAR(ctx, fw->flywheelInertiaKgm2, 0.0075, 1e-6);
                    }
                }
                Robot::RobotAssembler::TeardownRobot(robot);
            }

            // Confirm manifest.json & sidecar.json untouched
            TEST_EXPECT_TRUE(ctx, Calibration::ComputeFileRawSha256(manifestPath.string()) == manifestDiskHashBefore);
            TEST_EXPECT_TRUE(ctx, Calibration::ComputeFileRawSha256(sidecarPath.string()) == sidecarDiskHashBefore);

            // Selective invalidation test: modify ONLY shooter mechanism in sidecar.json
            WriteTextFile(sidecarPath, makeSidecar(0.065, 0.002));
            {
                Robot::Schema::RobotSchemaLoader postEditLoader;
                TEST_EXPECT_TRUE(ctx, postEditLoader.LoadRobot(manifestPath.string(), sidecarPath.string(), materialsPath.string()));
                const auto statuses = postEditLoader.GetCalibrationOverlay().EvaluateStatuses(postEditLoader.GetBaseSourceHashes());
                bool sawElecValid = false, sawSwerveValid = false, sawShooterStale = false;
                for (const auto& st : statuses)
                {
                    if (st.subsystem == "electrical") sawElecValid = st.present && !st.stale && st.enabled;
                    if (st.subsystem == "swerve") sawSwerveValid = st.present && !st.stale && st.enabled;
                    if (st.subsystem == "mechanisms.shooter") sawShooterStale = st.present && st.stale;
                }
                TEST_EXPECT_TRUE(ctx, sawElecValid);
                TEST_EXPECT_TRUE(ctx, sawSwerveValid);
                TEST_EXPECT_TRUE(ctx, sawShooterStale);

                Core::ECS::Core::Scene scene;
                Robot::RobotAssembler assembler(scene, nullptr);
                Robot::AssembledRobot robot = assembler.AssembleFromFiles(
                    manifestPath.string(), sidecarPath.string(), materialsPath.string());
                TEST_EXPECT_TRUE(ctx, robot.isSuccess);

                // Electrical & Swerve remain calibrated, Shooter falls back to new sidecar baseline!
                if (robot.isSuccess)
                {
                    const auto* bComp = scene.GetComponent<Actuation::Components::BatteryComponent>(robot.batteryEntity);
                    TEST_EXPECT_TRUE(ctx, bComp != nullptr);
                    if (bComp) TEST_EXPECT_NEAR(ctx, bComp->batteryModel.GetInternalResistance(), 0.038, 1e-6);

                    const auto* chassisComp = scene.GetComponent<Robot::Drivetrain::Components::SwerveChassisComponent>(robot.chassisEntity);
                    TEST_EXPECT_TRUE(ctx, chassisComp != nullptr && chassisComp->drivetrainModel != nullptr);
                    if (chassisComp && chassisComp->drivetrainModel)
                        TEST_EXPECT_NEAR(ctx, chassisComp->drivetrainModel->GetConfig().steer.scrubEffectiveRadius, 0.024, 1e-6);

                    auto fwIt = robot.mechanismEntities.find("shooter");
                    TEST_EXPECT_TRUE(ctx, fwIt != robot.mechanismEntities.end());
                    if (fwIt != robot.mechanismEntities.end())
                    {
                        const auto* fw = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(fwIt->second);
                        TEST_EXPECT_TRUE(ctx, fw != nullptr);
                        if (fw)
                        {
                            TEST_EXPECT_NEAR(ctx, fw->coulombFrictionNm, 0.065, 1e-6);
                            TEST_EXPECT_NEAR(ctx, fw->flywheelInertiaKgm2, 0.004, 1e-6);
                        }
                    }
                    Robot::RobotAssembler::TeardownRobot(robot);
                }
            }

            // Revert swerve + materials and verify restoration to baseline
            {
                Calibration::CalibrationOverlay reloaded;
                TEST_EXPECT_TRUE(ctx, reloaded.LoadFromFile(calibratedPath.string()));
                TEST_EXPECT_TRUE(ctx, reloaded.RevertSubsystem("swerve"));
                TEST_EXPECT_TRUE(ctx, reloaded.RevertSubsystem("materials"));
                TEST_EXPECT_TRUE(ctx, reloaded.SaveToFile(calibratedPath.string()));

                Core::ECS::Core::Scene scene;
                Robot::RobotAssembler assembler(scene, nullptr);
                Robot::AssembledRobot robot = assembler.AssembleFromFiles(
                    manifestPath.string(), sidecarPath.string(), materialsPath.string());
                TEST_EXPECT_TRUE(ctx, robot.isSuccess);
                if (robot.isSuccess)
                {
                    const auto* chassisComp = scene.GetComponent<Robot::Drivetrain::Components::SwerveChassisComponent>(robot.chassisEntity);
                    TEST_EXPECT_TRUE(ctx, chassisComp != nullptr && chassisComp->drivetrainModel != nullptr);
                    if (chassisComp && chassisComp->drivetrainModel)
                    {
                        TEST_EXPECT_NEAR(ctx, chassisComp->drivetrainModel->GetConfig().steer.scrubEffectiveRadius, 0.012, 1e-6);
                        TEST_EXPECT_NEAR(ctx, chassisComp->drivetrainModel->GetConfig().tire.muKinetic, 0.98, 1e-6);
                    }
                    Robot::RobotAssembler::TeardownRobot(robot);
                }
            }

            std::filesystem::remove_all(dir);
        }

        // 4. Registry completeness: every spec has displayName, unit, description, and quickMeasureHint
        {
            const auto& allSpecs = Calibration::CalibrationParameterRegistry::GetAllSpecs();
            TEST_EXPECT_TRUE(ctx, allSpecs.size() >= 48);
            bool hasIntake = false, hasDiff = false, hasCoupling = false, hasRoller = false, hasMaterial = false;
            for (const auto& s : allSpecs)
            {
                TEST_EXPECT_TRUE(ctx, !s.canonicalKey.empty());
                TEST_EXPECT_TRUE(ctx, !s.displayName.empty());
                TEST_EXPECT_TRUE(ctx, !s.unit.empty());
                TEST_EXPECT_TRUE(ctx, !s.description.empty());
                TEST_EXPECT_TRUE(ctx, !s.quickMeasureHint.empty());
                if (s.subsystem == "mechanisms.intake") hasIntake = true;
                if (s.subsystem == "mechanisms.differential") hasDiff = true;
                if (s.subsystem == "couplings") hasCoupling = true;
                if (s.subsystem == "rollers") hasRoller = true;
                if (s.subsystem == "materials") hasMaterial = true;
            }
            TEST_EXPECT_TRUE(ctx, hasIntake && hasDiff && hasCoupling && hasRoller && hasMaterial);
        }

        // 5. Material pair override changes Jolt ContactListener sliding friction in real time
        {
            auto runSlidingBlockTest = [&](double pairFriction) -> double {
                Physics::JoltContext jolt;
                TEST_EXPECT_TRUE(ctx, jolt.Initialize());
                Robot::Schema::MaterialLibrary mats;
                mats.RegisterMaterialPair({ "game_piece_foam", "polycarbonate", pairFriction, pairFriction, 0.0, 0.0 });
                jolt.SetMaterialLibrary(mats);

                Core::ECS::Core::Scene scene;
                Physics::Systems::PhysicsSystem physSys(scene, jolt);

                // Tilted polycarbonate ramp (25 deg)
                auto ramp = scene.CreateEntity();
                Core::ECS::Components::TransformComponent rampTf;
                rampTf.position = { 0.0f, 0.0f, 0.0f };
                rampTf.rotation = glm::angleAxis(glm::radians(-25.0f), glm::vec3(0.0f, 0.0f, 1.0f));
                scene.AddComponent(ramp, rampTf);
                scene.AddComponent(ramp, Core::ECS::Components::WorldTransformComponent{});
                Physics::Components::RigidBodyComponent rampRb;
                rampRb.motionType = Physics::Components::BodyMotionType::Static;
                rampRb.materialName = "polycarbonate";
                scene.AddComponent(ramp, rampRb);
                Physics::Components::ColliderComponent rampCol;
                rampCol.shape = Physics::Components::ColliderShape::Box;
                rampCol.boxHalfExtents = { 3.0f, 0.05f, 1.0f };
                scene.AddComponent(ramp, rampCol);

                // Foam block resting on ramp
                auto block = scene.CreateEntity();
                Core::ECS::Components::TransformComponent blockTf;
                blockTf.position = { 0.0f, 0.25f, 0.0f };
                blockTf.rotation = rampTf.rotation;
                scene.AddComponent(block, blockTf);
                scene.AddComponent(block, Core::ECS::Components::WorldTransformComponent{});
                Physics::Components::RigidBodyComponent blockRb;
                blockRb.motionType = Physics::Components::BodyMotionType::Dynamic;
                blockRb.mass = 0.5f;
                blockRb.materialName = "game_piece_foam";
                blockRb.friction = 0.99f; // Deliberately high scalar friction to prove ContactListener overrides it
                scene.AddComponent(block, blockRb);
                Physics::Components::ColliderComponent blockCol;
                blockCol.shape = Physics::Components::ColliderShape::Box;
                blockCol.boxHalfExtents = { 0.1f, 0.1f, 0.1f };
                scene.AddComponent(block, blockCol);

                physSys.RegisterOwnedEntities(scene.GetEntities());
                for (int i = 0; i < 160; ++i)
                {
                    physSys.FixedUpdate(0.005);
                }
                const float finalX = scene.GetComponent<Core::ECS::Components::TransformComponent>(block)->position.x;
                return static_cast<double>(finalX);
            };

            const double lowMuDist = runSlidingBlockTest(0.10);
            const double highMuDist = runSlidingBlockTest(0.85);
            TEST_EXPECT_TRUE(ctx, lowMuDist > highMuDist + 0.15);
        }

        // 6. Coaxial coupling cross-axis drag: spinning master shaft induces motion on free coaxial slave shaft
        {
            Physics::JoltContext jolt;
            TEST_EXPECT_TRUE(ctx, jolt.Initialize());
            Core::ECS::Core::Scene scene;
            Physics::Systems::PhysicsSystem physSys(scene, jolt);
            Physics::Systems::JointKinematicsSystem jointSys(scene);
            Robot::Mechanisms::Systems::MechanismSystem mechSys(scene);

            auto makeLink = [&](const glm::vec3& pos, bool isStatic) {
                auto e = scene.CreateEntity();
                Core::ECS::Components::TransformComponent tf;
                tf.position = pos;
                scene.AddComponent(e, tf);
                scene.AddComponent(e, Core::ECS::Components::WorldTransformComponent{});
                Physics::Components::RigidBodyComponent rb;
                rb.motionType = isStatic ? Physics::Components::BodyMotionType::Static : Physics::Components::BodyMotionType::Dynamic;
                rb.mass = 1.0f;
                rb.gravityFactor = 0.0f;
                rb.isSensor = true;
                scene.AddComponent(e, rb);
                Physics::Components::ColliderComponent col;
                col.shape = Physics::Components::ColliderShape::Box;
                col.boxHalfExtents = { 0.05f, 0.05f, 0.05f };
                scene.AddComponent(e, col);
                return e;
            };

            auto base = makeLink({ 0, 0, 0 }, true);
            auto masterBody = makeLink({ 0, 0.3f, 0 }, false);
            auto slaveBody = makeLink({ 0, 0.6f, 0 }, false);

            auto jMaster = scene.CreateEntity();
            Physics::Components::JointComponent jcM;
            jcM.type = Physics::Components::JointType::Hinge;
            jcM.parentEntity = base;
            jcM.childEntity = masterBody;
            jcM.SetWorldSpace({ 0, 0.3f, 0 }, { 0, 0, 1 });
            jcM.SetState(0.0, 10.0); // master shaft spinning at 10 rad/s
            scene.AddComponent(jMaster, jcM);

            auto jSlave = scene.CreateEntity();
            Physics::Components::JointComponent jcS;
            jcS.type = Physics::Components::JointType::Hinge;
            jcS.parentEntity = base;
            jcS.childEntity = slaveBody;
            jcS.SetWorldSpace({ 0, 0.6f, 0 }, { 0, 0, 1 });
            scene.AddComponent(jSlave, jcS);

            // Give slave an ArmComponent with 0V so MechanismSystem treats it as an independently actuated coaxial axis
            auto armE = scene.CreateEntity();
            Robot::Mechanisms::Components::ArmComponent slaveArm;
            slaveArm.name = "CoaxSlave";
            slaveArm.jointEntity = jSlave;
            slaveArm.linkEntity = slaveBody;
            slaveArm.lumpedEffectiveInertiaKgm2 = 0.01;
            slaveArm.brakeMode = false;
            scene.AddComponent(armE, slaveArm);

            auto coupE = scene.CreateEntity();
            Robot::Mechanisms::Components::CouplingComponent coup;
            coup.name = "CoaxShaft";
            coup.masterJoint = jMaster;
            coup.slaveJoint = jSlave;
            coup.coaxialBearingDragNm = 0.15;
            coup.coaxialViscousCouplingNmsPerRad = 0.08;
            scene.AddComponent(coupE, coup);

            physSys.RegisterOwnedEntities(scene.GetEntities());
            physSys.FixedUpdate(0.005);
            jointSys.RegisterOwnedEntities(scene.GetEntities());
            jointSys.FixedUpdate(0.005);

            double masterAngle = 0.0;
            for (int i = 0; i < 60; ++i)
            {
                masterAngle += 10.0 * 0.005;
                scene.GetComponent<Physics::Components::JointComponent>(jMaster)->SetState(masterAngle, 10.0);
                mechSys.FixedUpdate(0.005);
                jointSys.FixedUpdate(0.005);
                physSys.FixedUpdate(0.005);
            }
            const double slaveVel = scene.GetComponent<Physics::Components::JointComponent>(jSlave)->currentVelocity;
            TEST_EXPECT_TRUE(ctx, slaveVel > 0.25);
        }

        std::cout << "[DONE] CalibrationOverlayTest\n";
    }
}
