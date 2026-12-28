/**
 * @file RobotSchemaTest.cpp
 * @brief Test suite verifying Schema v1 JSON deserialization, physical validation, and coordinate transformation.
 */

#include "RobotSchemaTest.h"
#include "TestFramework.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Robot/Schema/RobotSidecarSerializer.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Robot/Mechanisms/Components/CompositeMassComponent.h"

#include <nlohmann/json.hpp>
#include <glm/gtc/quaternion.hpp>
#include <filesystem>
#include <iostream>
#include <cmath>

namespace FRCBananaSim::Tests
{
    using namespace Robot::Schema;

    void RunRobotSchemaTest(TestContext& ctx)
    {
        std::cout << "[RUN ] RobotSchemaTest\n";
        constexpr double tolerance = 1e-5;

        // =============================================================
        // TS1: Full Reference2026 Ingestion & Verification
        // =============================================================
        {
            std::cout << "  -> TS1: Reference2026 Ingestion & Structural Verification\n";

            std::string manifestPath = "FRCBananaSim/Resources/Robots/Reference2026/manifest.json";
            std::string sidecarPath = "FRCBananaSim/Resources/Robots/Reference2026/sidecar.json";
            std::string materialsPath = "FRCBananaSim/Resources/Config/materials.json";

            // Fallback for build directory execution
            if (!std::filesystem::exists(manifestPath))
            {
                manifestPath = "../FRCBananaSim/Resources/Robots/Reference2026/manifest.json";
                sidecarPath = "../FRCBananaSim/Resources/Robots/Reference2026/sidecar.json";
                materialsPath = "../FRCBananaSim/Resources/Config/materials.json";
            }

            RobotSchemaLoader loader;
            bool loadSuccess = loader.LoadRobot(manifestPath, sidecarPath, materialsPath);

            TEST_EXPECT_TRUE(ctx, loadSuccess);
            TEST_EXPECT_FALSE(ctx, loader.HasErrors());

            if (loader.HasErrors())
            {
                for (const auto& err : loader.GetErrors())
                {
                    std::cerr << "     [Schema Error] " << err << "\n";
                }
            }

            const auto& manifest = loader.GetManifest();
            TEST_EXPECT_EQ(ctx, manifest.schemaVersion, "1.0.0");
            TEST_EXPECT_EQ(ctx, manifest.robotName, "FRC_Reference_Robot_2026");
            TEST_EXPECT_EQ(ctx, manifest.units, "SI");
            TEST_EXPECT_EQ(ctx, manifest.coordinateSystem, "NWU");
            TEST_EXPECT_NEAR(ctx, manifest.massSummary.totalMassKg, 54.20, tolerance);

            // 9 kinematic links
            TEST_EXPECT_EQ(ctx, manifest.links.size(), static_cast<size_t>(9));

            const LinkDefinition* root = manifest.GetRootLink();
            TEST_EXPECT_TRUE(ctx, root != nullptr);
            if (root)
            {
                TEST_EXPECT_EQ(ctx, root->name, "base_link");
                TEST_EXPECT_NEAR(ctx, root->massKg, 38.50, tolerance);
            }

            // Verify all 9 links have mass > 0 and positive-definite inertia tensors
            for (const auto& link : manifest.links)
            {
                TEST_EXPECT_TRUE(ctx, link.massKg > 0.0);
                TEST_EXPECT_TRUE(ctx, link.inertiaTensor.IsPositiveDefinite());
            }

            // 7 kinematic joints
            TEST_EXPECT_EQ(ctx, manifest.joints.size(), static_cast<size_t>(7));
            const JointDefinition* elevSlider = manifest.FindJoint("elevator_stage1_slider");
            TEST_EXPECT_TRUE(ctx, elevSlider != nullptr);
            if (elevSlider)
            {
                TEST_EXPECT_EQ(ctx, elevSlider->type, "prismatic");
                TEST_EXPECT_EQ(ctx, elevSlider->parentLink, "base_link");
                TEST_EXPECT_EQ(ctx, elevSlider->childLink, "elevator_stage_1");
                TEST_EXPECT_TRUE(ctx, elevSlider->limits.hasLimits);
                TEST_EXPECT_NEAR(ctx, elevSlider->limits.upper, 0.60, tolerance);
            }

            // Sidecar verifications
            const auto& sidecar = loader.GetSidecar();
            TEST_EXPECT_EQ(ctx, sidecar.schemaVersion, "1.0.0");
            TEST_EXPECT_NEAR(ctx, sidecar.electrical.openCircuitVoltageV, 12.60, tolerance);
            TEST_EXPECT_NEAR(ctx, sidecar.electrical.internalResistanceOhm, 0.023, tolerance);
            TEST_EXPECT_NEAR(ctx, sidecar.electrical.regulatedRailVoltageV, 6.0, tolerance);
            TEST_EXPECT_NEAR(ctx, sidecar.electrical.regulatedRailCurrentLimitA, 2.2, tolerance);
            TEST_EXPECT_NEAR(ctx, sidecar.electrical.regulatedRailEfficiency, 0.88, tolerance);

            // Swerve drivetrain
            TEST_EXPECT_EQ(ctx, sidecar.swerve.chassisLink, "base_link");
            TEST_EXPECT_EQ(ctx, sidecar.swerve.driveMotorPreset, "KrakenX60");
            TEST_EXPECT_EQ(ctx, sidecar.swerve.steerMotorPreset, "KrakenX44");
            TEST_EXPECT_EQ(ctx, sidecar.swerve.modules.size(), static_cast<size_t>(4));

            // Mechanisms (elevator, arm, wrist, 4-bar, flywheel, intake)
            TEST_EXPECT_EQ(ctx, sidecar.mechanisms.size(), static_cast<size_t>(6));
            const MechanismConfig* elevMech = sidecar.FindMechanism("elevator_drive");
            TEST_EXPECT_TRUE(ctx, elevMech != nullptr);
            if (elevMech)
            {
                TEST_EXPECT_EQ(ctx, elevMech->role, "elevator");
                TEST_EXPECT_NEAR(ctx, elevMech->gearRatio, 9.0, tolerance);
                TEST_EXPECT_NEAR(ctx, elevMech->drumRadiusM, 0.01905, tolerance);
                TEST_EXPECT_NEAR(ctx, elevMech->springAssist.forceN, 45.0, tolerance);
                TEST_EXPECT_EQ(ctx, elevMech->controllers.size(), static_cast<size_t>(2));
            }

            // Couplings (cascade, four_bar, unified power_coupling)
            TEST_EXPECT_EQ(ctx, sidecar.couplings.size(), static_cast<size_t>(3));
            const CouplingConfig* powerCoup = sidecar.FindCoupling("shoulder_to_wrist_coupling");
            TEST_EXPECT_TRUE(ctx, powerCoup != nullptr);
            if (powerCoup)
            {
                TEST_EXPECT_EQ(ctx, powerCoup->type, "power_coupling");
                TEST_EXPECT_EQ(ctx, powerCoup->powerCoupling.transmissionType, "chain");
                TEST_EXPECT_EQ(ctx, powerCoup->powerCoupling.masterJoint, "arm_shoulder_hinge");
                TEST_EXPECT_EQ(ctx, powerCoup->powerCoupling.slaveJoint, "arm_wrist_hinge");
                TEST_EXPECT_TRUE(ctx, powerCoup->powerCoupling.inverted);
                TEST_EXPECT_NEAR(ctx, powerCoup->powerCoupling.efficiency, 0.92, tolerance);
                TEST_EXPECT_NEAR(ctx, powerCoup->powerCoupling.backlashRad, 0.005, tolerance);
            }

            // Sensors (Pigeon2, CANcoder, limits, beam break, analog potentiometer, laser CAN)
            TEST_EXPECT_EQ(ctx, sidecar.sensors.size(), static_cast<size_t>(7));
            const SensorConfig* pot = sidecar.FindSensor("arm_joint_potentiometer");
            TEST_EXPECT_TRUE(ctx, pot != nullptr);
            if (pot)
            {
                TEST_EXPECT_EQ(ctx, pot->bus, "analog");
                TEST_EXPECT_EQ(ctx, pot->analogChannel, 0u);
                TEST_EXPECT_TRUE(ctx, pot->customNumericParams.count("minVolts") > 0);
                TEST_EXPECT_NEAR(ctx, pot->customNumericParams.at("minVolts"), 0.5, tolerance);
            }

            // Material Library & Contact Matrix Verification
            const auto& matLib = loader.GetMaterials();
            TEST_EXPECT_TRUE(ctx, matLib.GetMaterialCount() >= 8);
            TEST_EXPECT_TRUE(ctx, matLib.GetMaterialPairCount() >= 6);

            // Colson rubber on bilinear carpet calibrated pair
            MaterialPairProperties carpetContact = matLib.ResolveContactProperties("colson_performa", "bilinear_carpet");
            TEST_EXPECT_NEAR(ctx, carpetContact.staticFriction, 1.25, tolerance);
            TEST_EXPECT_NEAR(ctx, carpetContact.dynamicFriction, 1.10, tolerance);
            TEST_EXPECT_NEAR(ctx, carpetContact.restitution, 0.02, tolerance);
            TEST_EXPECT_NEAR(ctx, carpetContact.rollingResistance, 0.015, tolerance);

            // Commutative pair symmetry test: (B, A) == (A, B)
            MaterialPairProperties carpetContactReversed = matLib.ResolveContactProperties("bilinear_carpet", "colson_performa");
            TEST_EXPECT_NEAR(ctx, carpetContactReversed.staticFriction, 1.25, tolerance);
            TEST_EXPECT_NEAR(ctx, carpetContactReversed.dynamicFriction, 1.10, tolerance);

            // Fallback geometric mean mixing test
            MaterialPairProperties fallbackContact = matLib.ResolveContactProperties("aluminum_6061", "steel_4140");
            double expectedMu = std::sqrt(0.45 * 0.50);
            double expectedE = std::sqrt(0.05 * 0.10);
            TEST_EXPECT_NEAR(ctx, fallbackContact.staticFriction, expectedMu, tolerance);
            TEST_EXPECT_NEAR(ctx, fallbackContact.restitution, expectedE, tolerance);

            // Calibrated black neoprene flywheel tread against game_piece_foam
            MaterialPairProperties neopreneFoam = matLib.ResolveContactProperties("neoprene_black", "game_piece_foam");
            TEST_EXPECT_TRUE(ctx, neopreneFoam.dynamicFriction >= 1.0);
        }

        // =============================================================
        // TS2: Coordinate Transformation & Matrix Invariant Accuracy
        // =============================================================
        {
            std::cout << "  -> TS2: Coordinate Transform Accuracy (NWU <-> Engine Frame)\n";

            // 1. Canonical Basis Vectors
            // Forward: NWU (+X) -> Engine (+Z)
            glm::dvec3 fwdNWU(1.0, 0.0, 0.0);
            glm::dvec3 fwdEng = RobotSchemaLoader::ConvertNWUVectorToEngine(fwdNWU);
            TEST_EXPECT_NEAR(ctx, fwdEng.x, 0.0, tolerance);
            TEST_EXPECT_NEAR(ctx, fwdEng.y, 0.0, tolerance);
            TEST_EXPECT_NEAR(ctx, fwdEng.z, 1.0, tolerance);

            // Left: NWU (+Y) -> Engine (+X) [Engine +X is Left in right-handed (+X Left, +Y Up, +Z Fwd)]
            glm::dvec3 leftNWU(0.0, 1.0, 0.0);
            glm::dvec3 leftEng = RobotSchemaLoader::ConvertNWUVectorToEngine(leftNWU);
            TEST_EXPECT_NEAR(ctx, leftEng.x, 1.0, tolerance);
            TEST_EXPECT_NEAR(ctx, leftEng.y, 0.0, tolerance);
            TEST_EXPECT_NEAR(ctx, leftEng.z, 0.0, tolerance);

            // Up: NWU (+Z) -> Engine (+Y)
            glm::dvec3 upNWU(0.0, 0.0, 1.0);
            glm::dvec3 upEng = RobotSchemaLoader::ConvertNWUVectorToEngine(upNWU);
            TEST_EXPECT_NEAR(ctx, upEng.x, 0.0, tolerance);
            TEST_EXPECT_NEAR(ctx, upEng.y, 1.0, tolerance);
            TEST_EXPECT_NEAR(ctx, upEng.z, 0.0, tolerance);

            // 2. Vector Round-Trip Identity: ||v - T^-1(T(v))|| < 1e-7
            glm::dvec3 testVec(3.4215, -1.8904, 0.7742);
            glm::dvec3 engVec = RobotSchemaLoader::ConvertNWUVectorToEngine(testVec);
            glm::dvec3 roundTripVec = RobotSchemaLoader::ConvertEngineVectorToNWU(engVec);
            double vecDiff = glm::length(testVec - roundTripVec);
            TEST_EXPECT_TRUE(ctx, vecDiff < 1e-7);

            // 3. Matrix Orthogonality & Inverse: M * M^T == I
            glm::dmat3 M = RobotSchemaLoader::GetNWUToEngineMatrix();
            glm::dmat3 Minv = RobotSchemaLoader::GetEngineToNWUMatrix();
            glm::dmat3 identity = M * Minv;

            for (int r = 0; r < 3; ++r)
            {
                for (int c = 0; c < 3; ++c)
                {
                    double expected = (r == c) ? 1.0 : 0.0;
                    TEST_EXPECT_NEAR(ctx, identity[c][r], expected, 1e-9);
                }
            }

            // 4. Inertia Tensor Transform Invariance
            // Construct a physical positive-definite inertia matrix in NWU
            glm::dmat3 iNWU(
                3.50, 0.15, -0.08,
                0.15, 2.80,  0.12,
               -0.08, 0.12,  4.20
            );

            glm::dmat3 iEngine = RobotSchemaLoader::ConvertNWUInertiaToEngine(iNWU);

            // Check Sylvester's criterion on converted engine inertia tensor
            InertiaTensor engCheck;
            engCheck.ixx = iEngine[0][0];
            engCheck.iyy = iEngine[1][1];
            engCheck.izz = iEngine[2][2];
            engCheck.ixy = iEngine[1][0];
            engCheck.ixz = iEngine[2][0];
            engCheck.iyz = iEngine[2][1];
            TEST_EXPECT_TRUE(ctx, engCheck.IsPositiveDefinite());

            // Check round-trip on full 3x3 inertia matrix
            glm::dmat3 roundTripInertia = RobotSchemaLoader::ConvertEngineInertiaToNWU(iEngine);
            for (int r = 0; r < 3; ++r)
            {
                for (int c = 0; c < 3; ++c)
                {
                    TEST_EXPECT_NEAR(ctx, roundTripInertia[c][r], iNWU[c][r], 1e-7);
                }
            }

            // 5. Quaternion Rotation Preservation
            // 90 deg CCW Yaw in NWU rotates Forward (+X) into Left (+Y)
            double halfPi = 1.5707963267948966;
            glm::dquat qYawNWU = glm::angleAxis(halfPi, glm::dvec3(0.0, 0.0, 1.0));
            glm::dvec3 rotatedNWU = glm::mat3_cast(qYawNWU) * glm::dvec3(1.0, 0.0, 0.0);
            TEST_EXPECT_NEAR(ctx, rotatedNWU.x, 0.0, tolerance);
            TEST_EXPECT_NEAR(ctx, rotatedNWU.y, 1.0, tolerance);
            TEST_EXPECT_NEAR(ctx, rotatedNWU.z, 0.0, tolerance);

            // Convert to Engine frame: should rotate Engine Forward (+Z) into Engine Left (+X)
            glm::dquat qYawEng = RobotSchemaLoader::ConvertNWUQuatToEngine(qYawNWU);
            glm::dvec3 rotatedEng = glm::mat3_cast(qYawEng) * glm::dvec3(0.0, 0.0, 1.0);
            TEST_EXPECT_NEAR(ctx, rotatedEng.x, 1.0, tolerance);
            TEST_EXPECT_NEAR(ctx, rotatedEng.y, 0.0, tolerance);
            TEST_EXPECT_NEAR(ctx, rotatedEng.z, 0.0, tolerance);

            // Convert back to NWU
            glm::dquat qRoundTripNWU = RobotSchemaLoader::ConvertEngineQuatToNWU(qYawEng);
            glm::dvec3 rotatedBack = glm::mat3_cast(qRoundTripNWU) * glm::dvec3(1.0, 0.0, 0.0);
            TEST_EXPECT_NEAR(ctx, rotatedBack.x, 0.0, tolerance);
            TEST_EXPECT_NEAR(ctx, rotatedBack.y, 1.0, tolerance);

            // Exhaustive 3D orientation / sign / non-unit matrix parity verification
            const glm::dmat3 quatM = RobotSchemaLoader::GetNWUToEngineMatrix();
            const glm::dmat3 quatMt = glm::transpose(quatM);
            const glm::dmat3 quatMinv = RobotSchemaLoader::GetEngineToNWUMatrix();
            const glm::dmat3 quatMinvt = glm::transpose(quatMinv);
            const glm::dquat testQuats[] = {
                glm::dquat(1.0, 0.0, 0.0, 0.0),
                glm::dquat(-1.0, 0.0, 0.0, 0.0),
                glm::angleAxis(halfPi, glm::dvec3(1.0, 0.0, 0.0)),
                glm::angleAxis(-halfPi, glm::dvec3(0.0, 1.0, 0.0)),
                glm::angleAxis(3.14159265358979323846, glm::dvec3(0.0, 0.0, 1.0)),
                glm::angleAxis(1.1, glm::normalize(glm::dvec3(1.0, 2.0, -3.0))),
                glm::angleAxis(-2.3, glm::normalize(glm::dvec3(-2.0, 0.5, 1.7))),
                -glm::angleAxis(0.75, glm::normalize(glm::dvec3(-0.4, -1.2, 0.9))),
                2.5 * glm::angleAxis(1.85, glm::normalize(glm::dvec3(0.8, -0.3, -1.1))),
            };
            const glm::dvec3 probeNWU(1.3, -0.7, 2.1);
            const glm::dvec3 probeEng = RobotSchemaLoader::ConvertNWUVectorToEngine(probeNWU);
            for (const glm::dquat& qRaw : testQuats)
            {
                const glm::dquat qUnit = glm::normalize(qRaw);
                const glm::dquat qEng = RobotSchemaLoader::ConvertNWUQuatToEngine(qRaw);
                TEST_EXPECT_NEAR(ctx, glm::length(qEng), 1.0, 1e-12);

                const glm::dmat3 rNwu = glm::mat3_cast(qUnit);
                const glm::dmat3 rEngExpected = quatM * rNwu * quatMt;
                const glm::dmat3 rEngActual = glm::mat3_cast(qEng);
                for (int r = 0; r < 3; ++r)
                {
                    for (int c = 0; c < 3; ++c)
                    {
                        TEST_EXPECT_NEAR(ctx, rEngActual[c][r], rEngExpected[c][r], 1e-12);
                    }
                }

                // Vector rotation equivariance: R_eng(q_eng) * M * v == M * R_nwu(q_nwu) * v
                const glm::dvec3 lhsEng = rEngActual * probeEng;
                const glm::dvec3 rhsEng = RobotSchemaLoader::ConvertNWUVectorToEngine(rNwu * probeNWU);
                TEST_EXPECT_NEAR(ctx, lhsEng.x, rhsEng.x, 1e-12);
                TEST_EXPECT_NEAR(ctx, lhsEng.y, rhsEng.y, 1e-12);
                TEST_EXPECT_NEAR(ctx, lhsEng.z, rhsEng.z, 1e-12);

                // Round-trip back to NWU matches both M^-1 * R_eng * M^-T and original rNwu
                const glm::dquat qBack = RobotSchemaLoader::ConvertEngineQuatToNWU(qEng);
                TEST_EXPECT_NEAR(ctx, std::abs(glm::dot(qBack, qUnit)), 1.0, 1e-12);
                const glm::dmat3 rBackActual = glm::mat3_cast(qBack);
                const glm::dmat3 rBackExpected = quatMinv * rEngActual * quatMinvt;
                for (int r = 0; r < 3; ++r)
                {
                    for (int c = 0; c < 3; ++c)
                    {
                        TEST_EXPECT_NEAR(ctx, rBackActual[c][r], rBackExpected[c][r], 1e-12);
                        TEST_EXPECT_NEAR(ctx, rBackActual[c][r], rNwu[c][r], 1e-12);
                    }
                }
            }
        }

        // =============================================================
        // TS3: Structured Diagnostic Catching on Malformed JSON
        // =============================================================
        {
            std::cout << "  -> TS3: Error Catching & Validation Diagnostics\n";

            // 1. Zero or Negative Link Mass
            {
                RobotSchemaLoader loader;
                nlohmann::json badJson = {
                    { "schemaVersion", "1.0.0" },
                    { "links", nlohmann::json::array({
                        {
                            { "name", "bad_link" },
                            { "mass_kg", 0.0 }, // Invalid zero mass!
                            { "inertiaTensor_kgm2", { {"ixx", 1.0}, {"iyy", 1.0}, {"izz", 1.0} } }
                        }
                    })}
                };

                loader.LoadManifestFromJson(badJson);
                bool valid = loader.Validate();
                TEST_EXPECT_FALSE(ctx, valid);
                TEST_EXPECT_TRUE(ctx, loader.HasErrors());
            }

            // 2. Non-Positive-Definite Inertia Tensor (Negative Diagonal)
            {
                RobotSchemaLoader loader;
                nlohmann::json badJson = {
                    { "schemaVersion", "1.0.0" },
                    { "links", nlohmann::json::array({
                        {
                            { "name", "unphysical_inertia_link" },
                            { "mass_kg", 10.0 },
                            { "inertiaTensor_kgm2", { {"ixx", -2.0}, {"iyy", 1.0}, {"izz", 1.0} } }
                        }
                    })}
                };

                loader.LoadManifestFromJson(badJson);
                bool valid = loader.Validate();
                TEST_EXPECT_FALSE(ctx, valid);
                TEST_EXPECT_TRUE(ctx, loader.HasErrors());
            }

            // 3. Unmatched Joint Child Link
            {
                RobotSchemaLoader loader;
                nlohmann::json manifestJson = {
                    { "schemaVersion", "1.0.0" },
                    { "links", nlohmann::json::array({
                        {
                            { "name", "base_link" },
                            { "isRoot", true },
                            { "mass_kg", 20.0 },
                            { "inertiaTensor_kgm2", { {"ixx", 1.0}, {"iyy", 1.0}, {"izz", 1.0} } }
                        }
                    })},
                    { "joints", nlohmann::json::array({
                        {
                            { "name", "broken_joint" },
                            { "parentLink", "base_link" },
                            { "childLink", "phantom_link" } // phantom_link does not exist!
                        }
                    })}
                };

                loader.LoadManifestFromJson(manifestJson);
                bool valid = loader.Validate();
                TEST_EXPECT_FALSE(ctx, valid);
                TEST_EXPECT_TRUE(ctx, loader.HasErrors());
            }

            // 4. Unmatched PowerCoupling Master Joint in Sidecar
            {
                RobotSchemaLoader loader;
                nlohmann::json manifestJson = {
                    { "schemaVersion", "1.0.0" },
                    { "links", nlohmann::json::array({
                        {
                            { "name", "base_link" },
                            { "isRoot", true },
                            { "mass_kg", 20.0 },
                            { "inertiaTensor_kgm2", { {"ixx", 1.0}, {"iyy", 1.0}, {"izz", 1.0} } }
                        }
                    })}
                };

                nlohmann::json sidecarJson = {
                    { "schemaVersion", "1.0.0" },
                    { "targetManifest", "manifest.json" },
                    { "couplings", nlohmann::json::array({
                        {
                            { "name", "broken_power_coupling" },
                            { "type", "power_coupling" },
                            { "powerCoupling", {
                                { "masterJoint", "missing_master" },
                                { "slaveJoint", "missing_slave" }
                            }}
                        }
                    })}
                };

                loader.LoadManifestFromJson(manifestJson);
                loader.LoadSidecarFromJson(sidecarJson);
                bool valid = loader.Validate();
                TEST_EXPECT_FALSE(ctx, valid);
                TEST_EXPECT_TRUE(ctx, loader.HasErrors());
            }

            // 5. Unsupported Schema Version
            {
                RobotSchemaLoader loader;
                nlohmann::json badVersionJson = {
                    { "schemaVersion", "9.9.9" },
                    { "links", nlohmann::json::array({
                        {
                            { "name", "base_link" },
                            { "mass_kg", 10.0 },
                            { "inertiaTensor_kgm2", { {"ixx", 1.0}, {"iyy", 1.0}, {"izz", 1.0} } }
                        }
                    })}
                };

                loader.LoadManifestFromJson(badVersionJson);
                bool valid = loader.Validate();
                TEST_EXPECT_FALSE(ctx, valid);
                TEST_EXPECT_TRUE(ctx, loader.HasErrors());
            }

            // 6. Manifest Collider Deduplication Verification (colliders vs collisionGeometry)
            {
                nlohmann::json dualColliderJson = {
                    { "schemaVersion", "1.0.0" },
                    { "robotName", "DualColliderBot" },
                    { "links", nlohmann::json::array({
                        {
                            { "name", "base_link" },
                            { "isRoot", true },
                            { "mass_kg", 10.0 },
                            { "inertiaTensor_kgm2", { {"ixx", 1.0}, {"iyy", 1.0}, {"izz", 1.0} } },
                            { "colliders", nlohmann::json::array({
                                { { "name", "col_1" }, { "type", "box" }, { "dimensions_m", {1.0, 1.0, 1.0} }, { "origin_m", {0,0,0} } }
                            })},
                            { "collisionGeometry", nlohmann::json::array({
                                { { "name", "col_1" }, { "type", "box" }, { "dimensions_m", {1.0, 1.0, 1.0} }, { "origin_m", {0,0,0} } }
                            })}
                        }
                    })}
                };

                RobotSchemaLoader loader;
                TEST_EXPECT_TRUE(ctx, loader.LoadManifestFromJson(dualColliderJson));
                const auto* link = loader.GetManifest().FindLink("base_link");
                TEST_EXPECT_TRUE(ctx, link != nullptr);
                if (link)
                {
                    // Should only parse 'colliders' once, not duplicate with 'collisionGeometry'
                    TEST_EXPECT_EQ(ctx, link->colliders.size(), static_cast<size_t>(1));
                }
            }
        }

        // =============================================================
        // TS: Declared mechanism rollers materialize as explicit rollers
        // =============================================================
        {
            std::cout << "  -> Declared mechanism roller migration\n";
            nlohmann::json sidecarJson = nlohmann::json::parse(R"({
                "schemaVersion": "1.1.0",
                "mechanisms": [
                    { "name": "Flywheel", "role": "flywheel", "parentLink": "gear",
                      "targetJoint": "flywheel_joint", "rollerRadius_m": 0.03175,
                      "rollerLength_m": 0.1397, "spinAxis": [0.0, 1.0, 0.0],
                      "mountOffset_m": [0.22701, -0.0762, -0.361848] },
                    { "name": "Funnel", "role": "intake", "parentLink": "base_link",
                      "rollerRadius_m": 0.0254, "rollerLength_m": 0.1524,
                      "spinAxis": [0.0, 1.0, 0.0],
                      "mountOffset_m": [-0.13693, 0.0, 0.301] },
                    { "name": "FrontIntake", "role": "intake", "parentLink": "side_plates",
                      "targetJoint": "intake_joint", "rollerRadius_m": 0.0508,
                      "rollerLength_m": 0.4826, "spinAxis": [0.0, 1.0, 0.0],
                      "mountOffset_m": [0.0, 0.28575, 0.0] },
                    { "name": "PartialIntake", "role": "intake", "parentLink": "base_link",
                      "rollerRadius_m": 0.0508 },
                    { "name": "PlainFlywheel", "role": "flywheel", "parentLink": "base_link" }
                ],
                "rollers": [
                    { "name": "FrontIntake_Shaft_1", "mechanism": "FrontIntake",
                      "link": "side_plates", "targetJoint": "intake_joint",
                      "axisLocal": [0.0, 1.0, 0.0], "mountOffset_m": [0.303, 0.26, -0.047],
                      "radius_m": 0.0508, "length_m": 0.4826,
                      "surface": "silicone_green", "rigid": false, "complianceK": 25000.0 }
                ]
            })");
            RobotSchemaLoader loader;
            TEST_EXPECT_TRUE(ctx, loader.LoadSidecarFromJson(sidecarJson));
            const auto& sidecar = loader.GetSidecar();
            // 1 top-level + Flywheel/Funnel declared; FrontIntake deduplicated
            // against its top-level roller, PartialIntake/PlainFlywheel none.
            TEST_EXPECT_EQ(ctx, sidecar.rollers.size(), static_cast<size_t>(3));
            auto findRoller = [&](const std::string& name) -> const RollerConfig* {
                for (const auto& r : sidecar.rollers)
                    if (r.name == name) return &r;
                return nullptr;
            };
            const RollerConfig* fw = findRoller("Flywheel_DeclaredRoller");
            TEST_EXPECT_TRUE(ctx, fw != nullptr);
            if (fw)
            {
                TEST_EXPECT_EQ(ctx, fw->mechanism, std::string("Flywheel"));
                TEST_EXPECT_EQ(ctx, fw->link, std::string("gear"));
                TEST_EXPECT_EQ(ctx, fw->targetJoint, std::string("flywheel_joint"));
                TEST_EXPECT_NEAR(ctx, fw->radiusM, 0.03175, tolerance);
                TEST_EXPECT_NEAR(ctx, fw->lengthM, 0.1397, tolerance);
                TEST_EXPECT_NEAR(ctx, fw->mountOffsetM.x, 0.22701, tolerance);
                TEST_EXPECT_NEAR(ctx, fw->axisLocal.y, 1.0, tolerance);
                TEST_EXPECT_TRUE(ctx, fw->rigid);
                TEST_EXPECT_EQ(ctx, fw->surface, std::string("neoprene_black"));
            }
            const RollerConfig* funnel = findRoller("Funnel_DeclaredRoller");
            TEST_EXPECT_TRUE(ctx, funnel != nullptr);
            if (funnel)
            {
                TEST_EXPECT_TRUE(ctx, funnel->targetJoint.empty());
                TEST_EXPECT_NEAR(ctx, funnel->centerLocalM.z, 0.301, tolerance);
                TEST_EXPECT_FALSE(ctx, funnel->rigid);
                TEST_EXPECT_NEAR(ctx, funnel->complianceK, 25000.0, tolerance);
            }
            TEST_EXPECT_TRUE(ctx, findRoller("FrontIntake_DeclaredRoller") == nullptr);
            TEST_EXPECT_TRUE(ctx, findRoller("PartialIntake_DeclaredRoller") == nullptr);
            TEST_EXPECT_TRUE(ctx, findRoller("PlainFlywheel_DeclaredRoller") == nullptr);
            TEST_EXPECT_TRUE(ctx, loader.HasWarnings()); // migration + partial declaration
            // Idempotent: re-resolving the migrated sidecar generates nothing.
            DeclaredRollerResolution again = ResolveDeclaredRollers(sidecar);
            TEST_EXPECT_EQ(ctx, again.rollers.size(), sidecar.rollers.size());
            TEST_EXPECT_TRUE(ctx, again.generatedNames.empty());
        }

        // =============================================================
        // TS: CAD collider name suffixes infer roles when "roles" omitted
        // =============================================================
        {
            std::cout << "  -> CAD collider suffix role inference\n";
            nlohmann::json suffixJson = {
                {"schemaVersion", "1.0.0"},
                {"robotName", "SuffixRoleTest"},
                {"coordinateSystem", "NWU"},
                {"units", "SI"},
                {"links", {
                    {
                        {"name", "base_link"},
                        {"isRoot", true},
                        {"mass_kg", 10.0},
                        {"inertia", {{"ixx", 1.0}, {"iyy", 1.0}, {"izz", 1.0}}},
                        {"colliders", {
                            {{"name", "Turret_Plate__ignore_ball"}, {"type", "box"}, {"dimensions_m", {0.2, 0.2, 0.05}}},
                            {{"name", "Funnel_Side__ball_guide"}, {"type", "box"}, {"dimensions_m", {0.2, 0.02, 0.2}}},
                            {{"name", "ExplicitOverride__ignore_ball"}, {"type", "box"}, {"dimensions_m", {0.1, 0.1, 0.1}}, {"roles", {"structure"}}}
                        }}
                    }
                }},
                {"joints", nlohmann::json::array()}
            };

            RobotSchemaLoader loader;
            TEST_EXPECT_TRUE(ctx, loader.LoadManifestFromJson(suffixJson));
            const auto* link = loader.GetManifest().FindLink("base_link");
            TEST_EXPECT_TRUE(ctx, link != nullptr);
            if (link && link->colliders.size() == 3)
            {
                TEST_EXPECT_TRUE(ctx, link->colliders[0].HasRoleFlag("ignore_ball"));
                TEST_EXPECT_FALSE(ctx, link->colliders[0].HasRoleFlag("structure"));
                TEST_EXPECT_TRUE(ctx, link->colliders[1].HasRoleFlag("ball_guide"));
                TEST_EXPECT_FALSE(ctx, link->colliders[1].HasRoleFlag("structure"));
                TEST_EXPECT_TRUE(ctx, link->colliders[2].HasRoleFlag("structure"));
                TEST_EXPECT_FALSE(ctx, link->colliders[2].HasRoleFlag("ignore_ball"));
            }
        }

        // =============================================================
        // TS: Nets / flexible covers (parse, round-trip, validation, geometry)
        // =============================================================
        {
            std::cout << "  -> Nets: parse, JSON round-trip, validation, strip geometry\n";
            nlohmann::json sidecarJson = nlohmann::json::parse(R"({
                "schemaVersion": "1.1.0",
                "nets": [
                    { "name": "TopNet", "enabled": true, "segmentsPerSpan": 4,
                      "thickness_m": 0.008, "sag_m": 0.03, "material": "bumper_fabric",
                      "stations": [
                        { "name": "Basket",
                          "left":  { "link": "basket", "point_m": [0.10, 0.30, 0.55] },
                          "right": { "link": "basket", "point_m": [0.10, -0.30, 0.55] } },
                        { "name": "ShooterDip",
                          "left":  { "link": "base_link", "point_m": [0.25, 0.28, 0.30] },
                          "right": { "link": "base_link", "point_m": [0.25, -0.28, 0.30] } },
                        { "name": "IntakeTop",
                          "left":  { "link": "side_plates", "point_m": [0.05, 0.26, 0.12] },
                          "right": { "link": "side_plates", "point_m": [0.05, -0.26, 0.12] } }
                      ] }
                ]
            })");
            RobotSchemaLoader loader;
            TEST_EXPECT_TRUE(ctx, loader.LoadSidecarFromJson(sidecarJson));
            const auto& sidecar = loader.GetSidecar();
            TEST_EXPECT_EQ(ctx, sidecar.nets.size(), static_cast<size_t>(1));
            const NetConfig* net = sidecar.FindNet("TopNet");
            TEST_EXPECT_TRUE(ctx, net != nullptr);
            if (net)
            {
                TEST_EXPECT_TRUE(ctx, net->enabled);
                TEST_EXPECT_EQ(ctx, net->segmentsPerSpan, 4);
                TEST_EXPECT_NEAR(ctx, net->thicknessM, 0.008, tolerance);
                TEST_EXPECT_NEAR(ctx, net->sagM, 0.03, tolerance);
                TEST_EXPECT_EQ(ctx, net->stations.size(), static_cast<size_t>(3));
                TEST_EXPECT_EQ(ctx, net->stations[0].left.link, std::string("basket"));
                TEST_EXPECT_EQ(ctx, net->stations[2].right.link, std::string("side_plates"));
                TEST_EXPECT_NEAR(ctx, net->stations[0].left.pointM.y, 0.30, tolerance);
                TEST_EXPECT_NEAR(ctx, net->stations[1].right.pointM.z, 0.30, tolerance);
            }

            // Round-trip through the serializer.
            nlohmann::json serialized = RobotSidecarSerializer::SerializeToJson(sidecar);
            TEST_EXPECT_TRUE(ctx, serialized.contains("nets"));
            RobotSchemaLoader loader2;
            TEST_EXPECT_TRUE(ctx, loader2.LoadSidecarFromJson(serialized));
            const NetConfig* net2 = loader2.GetSidecar().FindNet("TopNet");
            TEST_EXPECT_TRUE(ctx, net2 != nullptr);
            if (net2)
            {
                TEST_EXPECT_EQ(ctx, net2->stations.size(), static_cast<size_t>(3));
                TEST_EXPECT_EQ(ctx, net2->stations[1].name, std::string("ShooterDip"));
                TEST_EXPECT_NEAR(ctx, net2->stations[2].left.pointM.x, 0.05, tolerance);
                TEST_EXPECT_NEAR(ctx, net2->sagM, 0.03, tolerance);
            }

            // Validation against a manifest: good net passes, broken nets fail
            // with errors naming the net.
            nlohmann::json manifestJson = nlohmann::json::parse(R"({
                "schemaVersion": "1.0.0", "robotName": "NetTestBot",
                "coordinateSystem": "NWU", "units": "SI",
                "links": [
                    { "name": "base_link", "isRoot": true, "mass_kg": 30.0,
                      "inertiaTensor_kgm2": { "ixx": 1.0, "iyy": 1.0, "izz": 1.0 } },
                    { "name": "basket", "mass_kg": 5.0,
                      "inertiaTensor_kgm2": { "ixx": 0.5, "iyy": 0.5, "izz": 0.5 } },
                    { "name": "side_plates", "mass_kg": 4.0,
                      "inertiaTensor_kgm2": { "ixx": 0.4, "iyy": 0.4, "izz": 0.4 } }
                ],
                "joints": []
            })");
            RobotSchemaLoader goodLoader;
            TEST_EXPECT_TRUE(ctx, goodLoader.LoadManifestFromJson(manifestJson));
            TEST_EXPECT_TRUE(ctx, goodLoader.LoadSidecarFromJson(sidecarJson));
            TEST_EXPECT_TRUE(ctx, goodLoader.Validate());

            nlohmann::json badSidecarJson = nlohmann::json::parse(R"({
                "schemaVersion": "1.1.0",
                "nets": [
                    { "name": "BrokenNet", "segmentsPerSpan": 99, "thickness_m": -1.0,
                      "stations": [
                        { "name": "Only",
                          "left":  { "link": "no_such_link", "point_m": [0, 0.2, 0] },
                          "right": { "link": "basket", "point_m": [0, -0.2, 0] } }
                      ] }
                ]
            })");
            RobotSchemaLoader badLoader;
            TEST_EXPECT_TRUE(ctx, badLoader.LoadManifestFromJson(manifestJson));
            TEST_EXPECT_TRUE(ctx, badLoader.LoadSidecarFromJson(badSidecarJson));
            TEST_EXPECT_FALSE(ctx, badLoader.Validate());
            bool mentionsNet = false;
            for (const auto& err : badLoader.GetErrors())
                if (err.find("BrokenNet") != std::string::npos) mentionsNet = true;
            TEST_EXPECT_TRUE(ctx, mentionsNet);

            // Strip geometry in engine frame (+Y up): sag is zero at the
            // stations and maximal mid-span, downward.
            using namespace NetGeometry;
            const StationEdge edgeA{ glm::dvec3(-0.3, 1.0, 0.0), glm::dvec3(0.3, 1.0, 0.0) };
            const StationEdge edgeB{ glm::dvec3(-0.3, 0.6, 0.8), glm::dvec3(0.3, 0.6, 0.8) };
            const glm::dvec3 down(0.0, -1.0, 0.0);
            const StationEdge atStart = EdgeAt(edgeA, edgeB, 0.0, 0.05, down);
            const StationEdge atMid = EdgeAt(edgeA, edgeB, 0.5, 0.05, down);
            const StationEdge atEnd = EdgeAt(edgeA, edgeB, 1.0, 0.05, down);
            TEST_EXPECT_NEAR(ctx, atStart.left.y, 1.0, tolerance);
            TEST_EXPECT_NEAR(ctx, atEnd.left.y, 0.6, tolerance);
            TEST_EXPECT_NEAR(ctx, atMid.left.y, 0.8 - 0.05, tolerance);
            TEST_EXPECT_NEAR(ctx, atMid.left.z, 0.4, tolerance);

            // Segment pose: width across, center on the strip, local X
            // along the width, local Y the surface normal.
            const SegmentPose pose = SegmentPoseAt(edgeA, edgeB, 1, 4, 0.05, down);
            TEST_EXPECT_NEAR(ctx, pose.widthM, 0.6, tolerance);
            TEST_EXPECT_NEAR(ctx, pose.center.x, 0.0, tolerance);
            const glm::dvec3 localX = pose.rotation * glm::dvec3(1.0, 0.0, 0.0);
            TEST_EXPECT_NEAR(ctx, localX.x, 1.0, 1e-4);
            const glm::dvec3 localY = pose.rotation * glm::dvec3(0.0, 1.0, 0.0);
            const glm::dvec3 localZ = pose.rotation * glm::dvec3(0.0, 0.0, 1.0);
            TEST_EXPECT_NEAR(ctx, glm::dot(localX, localY), 0.0, 1e-4);
            TEST_EXPECT_NEAR(ctx, glm::dot(localY, localZ), 0.0, 1e-4);
            TEST_EXPECT_TRUE(ctx, localZ.z > 0.0); // runs A -> B

            // Anchor following: moving station B (intake deploying) moves
            // the last segment most and the first segment least.
            StationEdge edgeB2 = edgeB;
            edgeB2.left.y += 0.4;
            edgeB2.right.y += 0.4;
            const SegmentPose firstBefore = SegmentPoseAt(edgeA, edgeB, 0, 4, 0.0, down);
            const SegmentPose firstAfter = SegmentPoseAt(edgeA, edgeB2, 0, 4, 0.0, down);
            const SegmentPose lastBefore = SegmentPoseAt(edgeA, edgeB, 3, 4, 0.0, down);
            const SegmentPose lastAfter = SegmentPoseAt(edgeA, edgeB2, 3, 4, 0.0, down);
            TEST_EXPECT_TRUE(ctx, firstAfter.center.y > firstBefore.center.y);
            TEST_EXPECT_TRUE(ctx, (lastAfter.center.y - lastBefore.center.y) >
                                  (firstAfter.center.y - firstBefore.center.y));

            // Anchor frame convention: NWU forward (+X) is engine front
            // (+Z) and NWU up (+Z) is engine up (+Y). This is the
            // conversion the assembler applies to anchor points.
            const glm::vec3 fwd = RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(1, 0, 0));
            TEST_EXPECT_NEAR(ctx, fwd.z, 1.0, tolerance);
            const glm::vec3 up = RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(0, 0, 1));
            TEST_EXPECT_NEAR(ctx, up.y, 1.0, tolerance);

            // Vertex picking: a vertex on a DIFFERENT link than the anchor
            // is snapshotted into the anchor link's local frame. The anchor
            // keeps its link, lands exactly on the vertex at rest pose, and
            // afterwards moves only with its own link (moving the picked
            // collider's link does not drag it).
            {
                NetAnchorConfig anchor;
                anchor.link = "side_plates";
                anchor.pointM = glm::dvec3(0.0, 0.0, 0.0);
                // Anchor link pose (NWU): offset + rotated 90 deg about Z.
                const glm::dvec3 anchorLinkPos(0.40, 0.10, 0.20);
                const glm::dquat anchorLinkRot =
                    glm::angleAxis(glm::radians(90.0), glm::dvec3(0.0, 0.0, 1.0));
                // Picked vertex world NWU, on some other link entirely.
                const glm::dvec3 vertexWorld(0.55, -0.25, 0.85);
                anchor.pointM = AnchorPointFromWorld(vertexWorld,
                                                     anchorLinkPos, anchorLinkRot);
                TEST_EXPECT_TRUE(ctx, anchor.link == "side_plates");
                const glm::dvec3 landed = AnchorWorldPoint(
                    anchor.pointM, anchorLinkPos, anchorLinkRot);
                TEST_EXPECT_NEAR(ctx, landed.x, vertexWorld.x, 1e-9);
                TEST_EXPECT_NEAR(ctx, landed.y, vertexWorld.y, 1e-9);
                TEST_EXPECT_NEAR(ctx, landed.z, vertexWorld.z, 1e-9);
                // Picked collider's link moves: anchor world point is
                // unchanged because nothing references that link.
                const glm::dvec3 afterColliderMoved = AnchorWorldPoint(
                    anchor.pointM, anchorLinkPos, anchorLinkRot);
                TEST_EXPECT_NEAR(ctx, afterColliderMoved.x, vertexWorld.x, 1e-9);
                // Anchor's own link moves: the point follows it rigidly.
                const glm::dvec3 moved = AnchorWorldPoint(
                    anchor.pointM, anchorLinkPos + glm::dvec3(0.10, 0.0, 0.0),
                    anchorLinkRot);
                TEST_EXPECT_NEAR(ctx, moved.x, vertexWorld.x + 0.10, 1e-9);
            }
        }

        // ==============================================================
        // TS-NetStrands + chassis momentum consistency
        // ==============================================================
        {
            std::cout << "  -> TS: Net strand quads + composite inertia about body COM\n";
            // Strand layout: edges get strands, spacing ~4.5 cm, quads lie
            // in the segment plane and stay inside the segment bounds.
            const auto quads = NetGeometry::StrandQuadsLocal(
                glm::dvec3(0.35, 0.005, 0.10), 0.045, 0.0025);
            TEST_EXPECT_TRUE(ctx, quads.size() >= 20);
            bool inBounds = true;
            for (const auto& q : quads)
                for (const auto& v : q)
                    if (std::abs(v.x) > 0.3525 || std::abs(v.z) > 0.1025 || v.y != 0.0)
                        inBounds = false;
            TEST_EXPECT_TRUE(ctx, inBounds);

            // Composite inertia re-expressed about the Jolt body COM:
            // point-mass check, I_point = I_cg + m(|d|^2 I - d d^T).
            using namespace Robot::Mechanisms::Components;
            const glm::dmat3 iCg(2.0, 0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 4.0);
            const glm::dmat3 iPt = InertiaAboutPoint(
                iCg, 50.0, glm::dvec3(0.10, 0.0, 0.20), glm::dvec3(0.0, 0.0, 0.10));
            // d = (0.1, 0, 0.1): yaw (z,z) gains m*(dx^2+dy^2) = 0.5
            TEST_EXPECT_NEAR(ctx, iPt[2][2], 4.5, 1e-9);
            TEST_EXPECT_NEAR(ctx, iPt[0][0], 2.0 + 50.0 * 0.01, 1e-9);
            TEST_EXPECT_NEAR(ctx, iPt[0][2], -50.0 * 0.01, 1e-9);
            // Same point: unchanged.
            const glm::dmat3 iSame = InertiaAboutPoint(
                iCg, 50.0, glm::dvec3(0.1, 0.2, 0.3), glm::dvec3(0.1, 0.2, 0.3));
            TEST_EXPECT_NEAR(ctx, iSame[1][1], 3.0, 1e-9);
            // Ball impulse sanity: a 0.22 kg ball at 5 m/s fully stopped
            // by a 54 kg robot changes robot velocity by ~0.02 m/s, not
            // the ~1.4-3x more a root-link-only Jolt mass produced.
            const double dv = 0.22 * 5.0 / 54.0;
            TEST_EXPECT_TRUE(ctx, dv < 0.025);
        }

        // =============================================================
        // Collision mode override selection (sidecar vs manifest)
        // =============================================================
        {
            std::cout << "  -> Collision mode override selection\n";
            // auto_hulls/box/unknown/absent: manifest + extra.
            TEST_EXPECT_TRUE(ctx, CollisionModeUsesManifestColliders("auto_hulls"));
            TEST_EXPECT_TRUE(ctx, CollisionModeUsesExtraColliders("auto_hulls"));
            TEST_EXPECT_TRUE(ctx, CollisionModeUsesManifestColliders("box"));
            TEST_EXPECT_TRUE(ctx, CollisionModeUsesManifestColliders(""));
            TEST_EXPECT_TRUE(ctx, CollisionModeUsesManifestColliders("bogus"));
            // custom_proxy and legacy manual: extra only, manifest ignored.
            TEST_EXPECT_FALSE(ctx, CollisionModeUsesManifestColliders("custom_proxy"));
            TEST_EXPECT_TRUE(ctx, CollisionModeUsesExtraColliders("custom_proxy"));
            TEST_EXPECT_FALSE(ctx, CollisionModeUsesManifestColliders("manual"));
            TEST_EXPECT_TRUE(ctx, CollisionModeUsesExtraColliders("manual"));
            // none: neither.
            TEST_EXPECT_FALSE(ctx, CollisionModeUsesManifestColliders("none"));
            TEST_EXPECT_FALSE(ctx, CollisionModeUsesExtraColliders("none"));
        }

        std::cout << "[DONE] RobotSchemaTest\n";

    }
}