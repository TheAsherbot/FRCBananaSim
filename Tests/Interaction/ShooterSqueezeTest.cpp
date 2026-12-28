/**
 * @file ShooterSqueezeTest.cpp
 * @brief Implementation of unit tests for Block 6 Day 2 Shooter Squeeze and Flywheel RPM Sag.
 */

#include "ShooterSqueezeTest.h"
#include "Interaction/Model/RollerBallContactModel.h"
#include "Interaction/Systems/RollerContactSystem.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Systems/FlywheelSystem.h"
#include "Robot/RobotAssembler.h"
#include "Robot/MechanismIsolation.h"
#include "Playground/RobotSession.h"
#include "Field/FieldSchema.h"
#include "Physics/FieldColliderBodies.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Physics/JoltContext.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"

#include <filesystem>
#include <iostream>
#include <cmath>
#include <algorithm>

namespace FRCBananaSim::Tests
{
    using namespace Interaction;
    using namespace Interaction::Model;
    using namespace Interaction::Systems;
    using namespace Interaction::Components;
    using namespace Robot;
    using namespace Robot::Schema;
    using namespace Robot::Sensors::Components;
    using namespace Robot::Mechanisms::Components;
    using namespace Physics::Components;
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;

    void RunShooterSqueezeTest(TestContext& ctx)
    {
        std::cout << "[RUN ] ShooterSqueezeTest (Block 6 Day 2)\n";
        constexpr double tolerance = 1e-4;

        // =========================================================================
        // 1. Hunt-Crossley Normal Compression Properties (SS1)
        // =========================================================================
        {
            std::cout << "  -> SS1: Hunt-Crossley Normal Compression & Hysteresis Damping\n";

            constexpr double k = 25000.0;
            constexpr double e = 0.25;
            constexpr double vApp = 15.0; // 15 m/s typical shooter speed

            // 1. Zero force at zero penetration depth
            double f0 = RollerBallContactModel::CalculateHuntCrossleyNormalForce(0.0, 0.0, k, e, vApp);
            TEST_EXPECT_EQ(ctx, f0, 0.0);

            double fNeg = RollerBallContactModel::CalculateHuntCrossleyNormalForce(-0.01, 1.0, k, e, vApp);
            TEST_EXPECT_EQ(ctx, fNeg, 0.0);

            // 2. Loading vs Unloading Hysteresis at delta = 0.02 m
            constexpr double depth = 0.02;
            double fLoading = RollerBallContactModel::CalculateHuntCrossleyNormalForce(depth, +2.0, k, e, vApp);
            double fUnloading = RollerBallContactModel::CalculateHuntCrossleyNormalForce(depth, -2.0, k, e, vApp);

            // During compression, damping adds force; during expansion, damping subtracts force
            TEST_EXPECT_TRUE(ctx, fLoading > fUnloading);
            TEST_EXPECT_TRUE(ctx, fLoading > 0.0);
            TEST_EXPECT_TRUE(ctx, fUnloading > 0.0);

            // 3. No tensile adhesion: large negative compression velocity never pulls
            double fPulling = RollerBallContactModel::CalculateHuntCrossleyNormalForce(depth, -200.0, k, e, vApp);
            TEST_EXPECT_EQ(ctx, fPulling, 0.0);

            // 4. Elastic limit (e = 1.0): alpha = 0, so fLoading == fUnloading
            double fLoadingElastic = RollerBallContactModel::CalculateHuntCrossleyNormalForce(depth, +5.0, k, 1.0, vApp);
            double fUnloadingElastic = RollerBallContactModel::CalculateHuntCrossleyNormalForce(depth, -5.0, k, 1.0, vApp);
            TEST_EXPECT_NEAR(ctx, fLoadingElastic, fUnloadingElastic, 1e-6);
        }

        // =========================================================================
        // 2. Tangential Slip Traction & Regularization (SS2)
        // =========================================================================
        {
            std::cout << "  -> SS2: Tangential Slip Traction & Regularized Coulomb Friction\n";

            RollerSpec roller;
            roller.radiusM = 0.0508;
            roller.isRigidWheel = true;
            roller.frictionMu = 0.68;

            BallSpec ball;
            ball.radiusM = 0.0800;
            ball.complianceK = 25000.0;
            ball.surfaceFriction = 0.68;

            RollerKinematics rKin;
            rKin.center = glm::vec3(0.0f, 0.5f, 0.0f);
            rKin.axis = glm::vec3(1.0f, 0.0f, 0.0f);
            rKin.linearVelocity = glm::vec3(0.0f);

            BallKinematics bKin;
            bKin.position = glm::vec3(0.0f, 0.5f + roller.radiusM + ball.radiusM - 0.010f, 0.0f); // 10 mm squeeze
            bKin.linearVelocity = glm::vec3(0.0f);
            bKin.angularVelocity = glm::vec3(0.0f);

            // 1. Zero slip velocity (roller stationary) produces zero traction
            rKin.angularVelocityRadS = 0.0;
            auto respZero = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_TRUE(ctx, respZero.hasContact);
            TEST_EXPECT_NEAR(ctx, respZero.tractionForceN, 0.0, 1e-5);

            // 2. Positive slip velocity produces forward traction
            rKin.angularVelocityRadS = 100.0; // v_roller ~ 5.08 m/s along +Z
            auto respFwd = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_TRUE(ctx, respFwd.hasContact);
            TEST_EXPECT_TRUE(ctx, respFwd.tractionForceN > 0.0);
            TEST_EXPECT_TRUE(ctx, respFwd.forceOnBallN.z > 0.0f);

            // 3. Negative slip velocity produces retarding traction (reverse spin)
            rKin.angularVelocityRadS = -100.0;
            auto respRev = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_TRUE(ctx, respRev.hasContact);
            TEST_EXPECT_NEAR(ctx, respRev.forceOnBallN.z, -respFwd.forceOnBallN.z, 1e-4);

            // 4. Zero normal force produces zero traction (no contact)
            bKin.position.y = 2.0f; // Far away
            auto respFar = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_FALSE(ctx, respFar.hasContact);
            TEST_EXPECT_EQ(ctx, respFar.normalForceN, 0.0);
            TEST_EXPECT_EQ(ctx, respFar.tractionForceN, 0.0);
        }

        // =========================================================================
        // 3. Continuous Compression Nip Profile (SS3)
        // =========================================================================
        {
            std::cout << "  -> SS3: Continuous Compression Nip Profile\n";

            constexpr double contactLength = 0.18; // 18 cm
            constexpr double maxDelta = 0.03;      // 30 mm max squeeze
            constexpr double velocity = 10.0;     // 10 m/s
            constexpr double pi = 3.14159265358979323846;

            auto calcProfile = [](double s, double L, double dMax, double v, double& outD, double& outV)
            {
                if (s < 0.0 || s > L || L <= 1e-6) { outD = 0.0; outV = 0.0; return; }
                double th = 3.14159265358979323846 * (s / L);
                outD = dMax * std::sin(th);
                outV = dMax * (3.14159265358979323846 / L) * std::cos(th) * v;
            };

            double depthEntry = 0.0, velEntry = 0.0;
            calcProfile(0.0, contactLength, maxDelta, velocity, depthEntry, velEntry);
            TEST_EXPECT_NEAR(ctx, depthEntry, 0.0, 1e-6);
            TEST_EXPECT_TRUE(ctx, velEntry > 0.0); // Positive compression rate entering nip

            double depthMid = 0.0, velMid = 0.0;
            calcProfile(0.09, contactLength, maxDelta, velocity, depthMid, velMid);
            TEST_EXPECT_NEAR(ctx, depthMid, maxDelta, 1e-6);
            TEST_EXPECT_NEAR(ctx, velMid, 0.0, 1e-4); // Peak compression has zero rate of change

            double depthExit = 0.0, velExit = 0.0;
            calcProfile(0.18, contactLength, maxDelta, velocity, depthExit, velExit);
            TEST_EXPECT_NEAR(ctx, depthExit, 0.0, 1e-6);
            TEST_EXPECT_TRUE(ctx, velExit < 0.0); // Negative compression rate exiting nip
        }

        // =========================================================================
        // 4. Single-Shot Flywheel RPM Sag & Projectile Acceleration (SS4)
        // =========================================================================
        {
            std::cout << "  -> SS4: Flywheel RPM Sag & Projectile Acceleration Dynamics\n";

            constexpr double stiffnessK = 25000.0;
            constexpr double restitutionE = 0.25;
            constexpr double frictionMu = 0.68;
            constexpr double hoodFrictionMu = 0.05;
            constexpr double rollerRadiusM = 0.0508;
            constexpr double nominalGapM = 0.08;
            constexpr double uncompressedSizeM = 0.12; // 40 mm max squeeze depth
            constexpr double contactLengthM = 0.18;
            constexpr double pieceMassKg = 0.235;

            constexpr double fwInertia = 0.0032; // kg*m^2
            constexpr double initialRpm = 4500.0;
            constexpr double rpmToRadS = (2.0 * 3.14159265358979323846) / 60.0;
            constexpr double radSToRpm = 60.0 / (2.0 * 3.14159265358979323846);

            double currentOmega = initialRpm * rpmToRadS;
            double progressM = 0.0;
            double velocityMPerS = 2.0; // Enters nip at 2 m/s from indexer
            double dissipatedEnergyJ = 0.0;

            constexpr double dt = 0.005; // 200 Hz
            int steps = 0;

            // Step until projectile clears the muzzle (contactLength)
            while (progressM < contactLengthM && steps < 50)
            {
                double vRoller = currentOmega * rollerRadiusM;
                uint32_t nSub = 4;
                double subDt = dt / static_cast<double>(nSub);
                double maxCompression = std::max(0.0, uncompressedSizeM - nominalGapM);

                for (uint32_t sub = 0; sub < nSub; ++sub)
                {
                    double theta = 3.14159265358979323846 * (progressM / contactLengthM);
                    double depth = maxCompression * std::sin(theta);
                    double depthVel = maxCompression * (3.14159265358979323846 / contactLengthM) * std::cos(theta) * velocityMPerS;

                    double vApp = std::max(vRoller, 0.5);
                    double fn = RollerBallContactModel::CalculateHuntCrossleyNormalForce(
                        depth, depthVel, stiffnessK, restitutionE, vApp);

                    double slipVel = vRoller - velocityMPerS;
                    double ft = frictionMu * fn * std::tanh(slipVel / 0.05);
                    double fHood = -hoodFrictionMu * fn * std::tanh(velocityMPerS / 0.05);

                    double fNet = ft + fHood;
                    double accel = fNet / pieceMassKg;
                    double vNext = std::max(0.0, velocityMPerS + accel * subDt);
                    double avgV = 0.5 * (velocityMPerS + vNext);
                    progressM += avgV * subDt;
                    velocityMPerS = vNext;

                    double loadTorque = ft * rollerRadiusM;
                    double deltaOmega = (loadTorque * subDt) / fwInertia;
                    currentOmega -= deltaOmega;

                    dissipatedEnergyJ += std::abs(ft * slipVel) * subDt;
                }
                steps++;
            }

            double finalRpm = currentOmega * radSToRpm;
            double rpmSag = initialRpm - finalRpm;

            // Realistic FRC shooter metrics:
            // 1. Projectile accelerated significantly from feeder entry speed
            TEST_EXPECT_TRUE(ctx, velocityMPerS > 10.0);
            TEST_EXPECT_TRUE(ctx, velocityMPerS < 25.0);

            // 2. Flywheel experienced noticeable RPM sag (between 100 and 700 RPM)
            TEST_EXPECT_TRUE(ctx, rpmSag > 100.0);
            TEST_EXPECT_TRUE(ctx, rpmSag < 700.0);

            // 3. Transit took realistic duration (between 2 and 8 physics ticks at 200 Hz = 10 to 40 ms)
            TEST_EXPECT_TRUE(ctx, steps >= 2);
            TEST_EXPECT_TRUE(ctx, steps <= 8);

            // 4. Energy Conservation Accounting
            auto report = RollerBallContactModel::ComputeEnergyBalance(
                fwInertia,
                initialRpm * rpmToRadS,
                currentOmega,
                pieceMassKg,
                velocityMPerS,
                dissipatedEnergyJ);

            TEST_EXPECT_TRUE(ctx, report.flywheelDeltaEnergyJ >= report.projectileKineticEnergyJ);
            TEST_EXPECT_TRUE(ctx, report.isEnergyConserved);
            TEST_EXPECT_TRUE(ctx, report.balanceErrorPercent < 10.0);
        }

        // =========================================================================
        // 5. Parent Body Reaction Torque Verification (SS5)
        // =========================================================================
        {
            std::cout << "  -> SS5: Flywheel Deceleration Reaction Torque on Parent Body\n";

            Physics::JoltContext jolt;
            TEST_EXPECT_TRUE(ctx, jolt.Initialize());

            Scene scene;
            Mechanisms::Systems::FlywheelSystem fwSystem(scene, &jolt);

            // Create parent rigid body
            auto parentEntity = scene.CreateEntity();
            Physics::Components::RigidBodyComponent parentRb;
            parentRb.motionType = Physics::Components::BodyMotionType::Dynamic;
            parentRb.mass = 20.0f;
            scene.AddComponent(parentEntity, parentRb);

            // Create flywheel component
            auto fwEntity = scene.CreateEntity();
            FlywheelComponent fw;
            fw.name = "TestShooter";
            fw.parentEntity = parentEntity;
            fw.spinAxis = { 0.0f, 0.0f, 1.0f };
            fw.flywheelInertiaKgm2 = 0.0035;
            fw.gearRatio = 1.0;
            fw.efficiency = 1.0;
            fw.rollerRadiusM = 0.0508;
            fw.commandedVoltage = 0.0;
            fw.angularVelocityRadPerSec = 400.0; // Spinning at ~3820 RPM
            scene.AddComponent(fwEntity, fw);

            constexpr double dt = 0.005;

            // Apply a braking disturbance torque (simulating projectile squeeze)
            auto* fwComp = scene.GetComponent<FlywheelComponent>(fwEntity);
            fwComp->externalLoadTorqueNm = 6.0; // 6 N*m braking

            fwSystem.FixedUpdate(dt);

            // 1. Flywheel decelerated
            TEST_EXPECT_TRUE(ctx, fwComp->angularVelocityRadPerSec < 400.0);

            // 2. Equal and opposite reaction torque computed for parent body
            TEST_EXPECT_TRUE(ctx, fwComp->recoilTorqueNm > 0.0);

            // 3. External load torque was reset to 0.0 at tick end
            TEST_EXPECT_NEAR(ctx, fwComp->externalLoadTorqueNm, 0.0, 1e-6);
        }

        // =========================================================================
        // 6. Full Pipeline Integration E2E (SS6)
        // =========================================================================
        {
            std::cout << "  -> SS6: Full Pipeline Integration & Roller Contact E2E\n";

            std::string manifestPath = "FRCBananaSim/Resources/Robots/Reference2026/manifest.json";
            std::string sidecarPath = "FRCBananaSim/Resources/Robots/Reference2026/sidecar.json";
            std::string materialsPath = "FRCBananaSim/Resources/Config/materials.json";

            if (!std::filesystem::exists(manifestPath))
            {
                manifestPath = "../FRCBananaSim/Resources/Robots/Reference2026/manifest.json";
                sidecarPath = "../FRCBananaSim/Resources/Robots/Reference2026/sidecar.json";
                materialsPath = "../FRCBananaSim/Resources/Config/materials.json";
            }

            RobotSchemaLoader loader;
            loader.LoadRobot(manifestPath, sidecarPath, materialsPath);

            Physics::JoltContext jolt;
            jolt.Initialize();

            Scene scene;
            RobotAssembler assembler(scene, &jolt);
            auto robot = assembler.Assemble(loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials());
            TEST_EXPECT_TRUE(ctx, robot.isSuccess);

            // Locate shooter flywheel and rev it up
            auto fwIt = robot.mechanismEntities.find("shooter_flywheel");
            TEST_EXPECT_TRUE(ctx, fwIt != robot.mechanismEntities.end());
            auto* fw = scene.GetComponent<FlywheelComponent>(fwIt->second);
            TEST_EXPECT_TRUE(ctx, fw != nullptr);

            fw->angularVelocityRadPerSec = 471.24; // 4,500 RPM
            constexpr double initialFwSpeed = 471.24;

            // Spawn dynamic game piece in contact with shooter roller
            auto pieceEntity = scene.CreateEntity();
            GamePieceComponent piece;
            piece.state = GamePieceState::Engaged;
            piece.spec.massKg = 0.235;
            piece.spec.outerRadiusM = 0.080;
            piece.spec.thicknessM = 0.080;
            piece.spec.complianceK = 35000.0;
            piece.spec.surfaceFriction = 0.70;
            scene.AddComponent(pieceEntity, piece);

            TransformComponent tcPiece;
            tcPiece.position = glm::vec3(0.0f, 0.5f, 0.0f);
            scene.AddComponent(pieceEntity, tcPiece);

            RigidBodyComponent rbPiece;
            rbPiece.mass = 0.235f;
            rbPiece.motionType = BodyMotionType::Dynamic;
            scene.AddComponent(pieceEntity, rbPiece);

            // Execute 10 physics ticks (50 ms) through the official 8-stage pipeline
            for (int i = 0; i < 10; ++i)
            {
                RobotAssembler::StepPipeline(robot, 0.005);
            }

            auto* postPiece = scene.GetComponent<GamePieceComponent>(pieceEntity);
            TEST_EXPECT_TRUE(ctx, postPiece != nullptr);
            if (postPiece)
            {
                // 1. Pipeline stepped smoothly without errors
                TEST_EXPECT_TRUE(ctx, robot.isSuccess);

                // 2. Flywheel load torque was processed and reset
                TEST_EXPECT_NEAR(ctx, fw->externalLoadTorqueNm, 0.0, 1e-6);
            }
        }

        // =========================================================================
        // 7. Regression: Rigid-Core Anti-Clipping, Secant Handoff, & Auto CCD (SS7)
        // =========================================================================
        {
            std::cout << "  -> SS7: High-Speed Rigid-Core Anti-Clipping & Automatic GamePiece CCD\n";

            std::string mPath = "FRCBananaSim/Resources/Robots/Shooter SIm Test/manifest.json";
            std::string sPath = "FRCBananaSim/Resources/Robots/Shooter SIm Test/sidecar.json";
            std::string matPath = "FRCBananaSim/Resources/Config/materials.json";
            if (!std::filesystem::exists(mPath)) { mPath = "../" + mPath; sPath = "../" + sPath; matPath = "../" + matPath; }

            RobotSchemaLoader loader;
            TEST_EXPECT_TRUE(ctx, loader.LoadRobot(mPath, sPath, matPath));
            if (loader.LoadRobot(mPath, sPath, matPath))
            {
                MechanismIsolationOptions isoOpts;
                isoOpts.selectedMechanisms = { "Top Roller", "Bottom Roller " };
                isoOpts.includeCoupledAndChildMechanisms = true;
                isoOpts.includeRootLinkColliders = false;
                RobotManifest isoMan; RobotSidecar isoSide; MechanismIsolationReport isoRep;
                TEST_EXPECT_TRUE(ctx, BuildIsolatedManifestAndSidecar(
                    loader.GetManifest(), loader.GetSidecar(), isoOpts, isoMan, isoSide, isoRep));

                // SS7a: Direct 15 m/s head-on impact into a thin 25 mm rigid roller must never clip into core or tunnel
                {
                    Physics::JoltContext jolt;
                    TEST_EXPECT_TRUE(ctx, jolt.Initialize());
                    Scene scene;
                    glm::vec3 mountPos(0.0f, 0.500f, 0.0f);
                    glm::quat mountRot = glm::angleAxis(glm::radians(90.0f), glm::vec3(0, 1, 0));
                    AssembleOptions opts; opts.pinRootKinematic = true; opts.disableSwerve = true;
                    RobotAssembler assembler(scene, &jolt);
                    auto robot = assembler.Assemble(isoMan, isoSide, loader.GetMaterials(), mountPos, mountRot, nullptr, nullptr, nullptr, 0, nullptr, opts);
                    TEST_EXPECT_TRUE(ctx, robot.isSuccess);

                    // Find bottom roller center
                    glm::vec3 botCenter(0.0f);
                    double botRadius = 0.025;
                    for (auto e : scene.Query<Robot::Mechanisms::Components::RollerComponent>())
                    {
                        auto* r = scene.GetComponent<Robot::Mechanisms::Components::RollerComponent>(e);
                        auto* wt = scene.GetComponent<WorldTransformComponent>(r->linkEntity);
                        glm::vec3 c = wt->worldPosition + wt->worldRotation * r->centerLocalM;
                        if (r->name.find("Bottom") != std::string::npos) { botCenter = c; botRadius = r->radiusM; }
                    }

                    Session::BallParams bp;
                    bp.diameterM = 0.0910f; bp.sizeM = glm::vec3(0.0910f);
                    bp.massKg = 0.220f; bp.friction = 0.65f; bp.restitution = 0.30f; bp.complianceK = 45000.0;
                    bp.gravityFactor = 0.0f;
                    const double rBall = 0.5 * bp.diameterM;

                    // Launch straight at the bottom roller center at 15 m/s along +X
                    auto ball = Session::SpawnGamePieceBall(scene, robot, botCenter + glm::vec3(-0.18f, 0.0f, 0.0f), glm::vec3(15.0f, 0.0f, 0.0f), bp, false);
                    double minDist = 1e9;
                    bool tunneledPastCenter = false;
                    bool ccdEnabledInJolt = false;

                    for (int t = 0; t < 40; ++t)
                    {
                        for (int sub = 0; sub < 5; ++sub)
                        {
                            bool runJolt = (sub == 4);
                            RobotAssembler::StepPrePhysicsPipeline(robot, 0.001, runJolt ? 0.005 : 0.0);
                            if (runJolt && robot.physicsSystem) robot.physicsSystem->FixedUpdate(0.005);
                            RobotAssembler::StepPostPhysicsPipeline(robot, 0.001, runJolt);
                        }
                        auto* tc = scene.GetComponent<TransformComponent>(ball);
                        auto* rb = scene.GetComponent<RigidBodyComponent>(ball);
                        const double d = glm::length(glm::vec2(tc->position.x - botCenter.x, tc->position.y - botCenter.y));
                        minDist = std::min(minDist, d);
                        if (tc->position.x > botCenter.x) tunneledPastCenter = true;
                        if (rb && jolt.GetBodyInterface().GetMotionQuality(rb->bodyID) == JPH::EMotionQuality::LinearCast)
                            ccdEnabledInJolt = true;
                    }

                    TEST_EXPECT_FALSE(ctx, tunneledPastCenter);
                    TEST_EXPECT_TRUE(ctx, minDist >= botRadius + 0.12 * rBall);
                    TEST_EXPECT_TRUE(ctx, ccdEnabledInJolt);
                }

                // SS7b: High-speed (15 m/s) ball-to-ball collision with automatic LinearCast CCD
                {
                    Physics::JoltContext jolt;
                    TEST_EXPECT_TRUE(ctx, jolt.Initialize());
                    Scene scene;
                    glm::vec3 mountPos(0.0f, 5.0f, 0.0f); // Keep rollers out of the way
                    AssembleOptions opts; opts.pinRootKinematic = true; opts.disableSwerve = true;
                    RobotAssembler assembler(scene, &jolt);
                    auto robot = assembler.Assemble(isoMan, isoSide, loader.GetMaterials(), mountPos, glm::quat(1, 0, 0, 0), nullptr, nullptr, nullptr, 0, nullptr, opts);
                    TEST_EXPECT_TRUE(ctx, robot.isSuccess);

                    Session::BallParams bp;
                    bp.diameterM = 0.0910f; bp.sizeM = glm::vec3(0.0910f);
                    bp.massKg = 0.220f; bp.friction = 0.65f; bp.restitution = 0.40f; bp.complianceK = 45000.0;
                    bp.gravityFactor = 0.0f;

                    auto fastBall = Session::SpawnGamePieceBall(scene, robot, glm::vec3(-0.30f, 0.50f, 0.0f), glm::vec3(15.0f, 0.0f, 0.0f), bp, false);
                    auto targetBall = Session::SpawnGamePieceBall(scene, robot, glm::vec3(0.0f, 0.50f, 0.0f), glm::vec3(0.0f), bp, false);

                    double minSep = 1e9;
                    for (int t = 0; t < 20; ++t)
                    {
                        if (robot.physicsSystem) robot.physicsSystem->FixedUpdate(0.005);
                        auto* tA = scene.GetComponent<TransformComponent>(fastBall);
                        auto* tB = scene.GetComponent<TransformComponent>(targetBall);
                        minSep = std::min(minSep, static_cast<double>(glm::distance(tA->position, tB->position)));
                    }

                    auto* rbB = scene.GetComponent<RigidBodyComponent>(targetBall);
                    const JPH::Vec3 vB = jolt.GetBodyInterface().GetLinearVelocity(rbB->bodyID);
                    TEST_EXPECT_TRUE(ctx, vB.GetX() > 8.0f); // Target ball cleanly received impact momentum
                    TEST_EXPECT_TRUE(ctx, minSep > 0.065);   // Did not tunnel/clip through target ball center
                }

                // SS7c: End-to-end Shooter SIm Test + Field/field.json goal scoring (live mount pose + 12V spin-up)
                {
                    Field::FieldManifest fm;
                    std::string ferr;
                    std::string fPath = "FRCBananaSim/Resources/Fields/Field/field.json";
                    if (!std::filesystem::exists(fPath)) fPath = "../" + fPath;
                    if (Field::LoadFieldManifest(fPath, fm, ferr))
                    {
                        Physics::JoltContext jolt;
                        TEST_EXPECT_TRUE(ctx, jolt.Initialize());
                        Scene scene;
                        Physics::CreateFieldColliderBodies(jolt, fm);

                        auto floorEnt = scene.CreateEntity();
                        TransformComponent ft; ft.position = { 0.0f, -0.05f, 0.0f };
                        scene.AddComponent(floorEnt, ft);
                        RigidBodyComponent frb; frb.motionType = BodyMotionType::Static; frb.friction = 0.85f; frb.restitution = 0.05f;
                        scene.AddComponent(floorEnt, frb);
                        ColliderComponent fcol; fcol.shape = ColliderShape::Box; fcol.boxHalfExtents = { 10.0f, 0.05f, 10.0f }; fcol.isGround = true;
                        scene.AddComponent(floorEnt, fcol);

                        AssembleOptions opts; opts.pinRootKinematic = true; opts.disableSwerve = true;
                        RobotAssembler assembler(scene, &jolt);
                        auto robot = assembler.Assemble(isoMan, isoSide, loader.GetMaterials(), { 0.0f, 0.5f, 0.0f }, glm::quat(1, 0, 0, 0), nullptr, nullptr, nullptr, 0, nullptr, opts);
                        TEST_EXPECT_TRUE(ctx, robot.isSuccess);
                        robot.physicsSystem->RegisterExternalEntities({ floorEnt });

                        const glm::vec3 mountPos(-1.829f, 0.500f, -0.200f);
                        const glm::quat mountRot = glm::angleAxis(glm::radians(90.0f), glm::vec3(0, 1, 0)) *
                                                   glm::angleAxis(glm::radians(-45.0f), glm::vec3(1, 0, 0));

                        Control::SimInputs inputs;
                        inputs.robotEnabled = true;
                        if (robot.deviceSlotMap)
                        {
                            for (const auto& c : robot.deviceSlotMap->Controllers())
                            {
                                inputs.motorCommands[c.slot].mode = Control::MotorControlMode::Voltage;
                                inputs.motorCommands[c.slot].demand = 12.0;
                            }
                        }

                        // Spin up at +12V with live mount pose updates to full steady-state (~5600 RPM)
                        for (int t = 0; t < 3500; ++t)
                        {
                            if (auto* tc = scene.GetComponent<TransformComponent>(robot.chassisEntity)) { tc->position = mountPos; tc->rotation = mountRot; }
                            if (auto* wt = scene.GetComponent<WorldTransformComponent>(robot.chassisEntity)) { wt->worldPosition = mountPos; wt->worldRotation = mountRot; }
                            for (int sub = 0; sub < 5; ++sub)
                            {
                                bool runJolt = (sub == 4);
                                RobotAssembler::ApplyInputs(robot, inputs, scene);
                                RobotAssembler::StepPrePhysicsPipeline(robot, 0.001, runJolt ? 0.005 : 0.0);
                                if (runJolt && robot.flightAerodynamicsSystem) robot.flightAerodynamicsSystem->FixedUpdate(0.005);
                                if (runJolt && robot.physicsSystem) robot.physicsSystem->FixedUpdate(0.005);
                                RobotAssembler::StepPostPhysicsPipeline(robot, 0.001, runJolt);
                            }
                        }

                        // Regression: Sphere named "Game Piece" (no "Ball"/"Sphere" in name, even if caller passes stale innerRadiusM)
                        // must use sphere contact, never misclassify as a flat disk (which caused 22 m/s blowups against bottom roller).
                        {
                            for (auto& [mName, mEnt] : robot.mechanismEntities)
                            {
                                if (auto* fw = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(mEnt))
                                    fw->angularVelocityRadPerSec = 645.0;
                            }
                            const glm::quat revRot = glm::angleAxis(glm::radians(-90.0f), glm::vec3(0, 1, 0)) *
                                                     glm::angleAxis(glm::radians(45.0f), glm::vec3(1, 0, 0));
                            Session::BallParams bp;
                            bp.name = "Game Piece";
                            bp.shape = "Sphere";
                            bp.innerRadiusM = 0.127; // Stale torus default must be ignored for Sphere
                            bp.diameterM = 0.0910f; bp.sizeM = glm::vec3(0.0910f);
                            bp.massKg = 0.220f; bp.friction = 0.65f; bp.restitution = 0.35f; bp.complianceK = 45000.0;
                            const float elR = glm::radians(60.0f), azR = glm::radians(90.0f);
                            const glm::vec3 vInit(2.50f * std::cos(elR) * std::sin(azR), 2.50f * std::sin(elR), 2.50f * std::cos(elR) * std::cos(azR));
                            auto ball = Session::SpawnGamePieceBall(scene, robot, { -1.900f, 0.425f, -0.200f }, vInit, bp, false);
                            float maxSpd = 0.0f;
                            for (int t = 0; t < 30; ++t)
                            {
                                if (auto* tc = scene.GetComponent<TransformComponent>(robot.chassisEntity)) { tc->position = mountPos; tc->rotation = revRot; }
                                if (auto* wt = scene.GetComponent<WorldTransformComponent>(robot.chassisEntity)) { wt->worldPosition = mountPos; wt->worldRotation = revRot; }
                                for (int sub = 0; sub < 5; ++sub)
                                {
                                    bool runJolt = (sub == 4);
                                    RobotAssembler::ApplyInputs(robot, inputs, scene);
                                    RobotAssembler::StepPrePhysicsPipeline(robot, 0.001, runJolt ? 0.005 : 0.0);
                                    if (runJolt && robot.flightAerodynamicsSystem) robot.flightAerodynamicsSystem->FixedUpdate(0.005);
                                    if (runJolt && robot.physicsSystem) robot.physicsSystem->FixedUpdate(0.005);
                                    RobotAssembler::StepPostPhysicsPipeline(robot, 0.001, runJolt);
                                }
                                auto* rb = scene.GetComponent<RigidBodyComponent>(ball);
                                maxSpd = std::max(maxSpd, jolt.GetBodyInterface().GetLinearVelocity(rb->bodyID).Length());
                            }
                            TEST_EXPECT_TRUE(ctx, maxSpd < 6.0f); // Clean low-speed rejection, never 22 m/s disk blowup
                            robot.physicsSystem->DestroyBody(ball);
                            scene.DestroyEntity(ball);
                        }

                        // SS7d: Deep-overlap stability against spinning 6167 RPM rigid roller (no Euler densification/friction explosion)
                        {
                            for (auto& [mName, mEnt] : robot.mechanismEntities)
                            {
                                if (auto* fw = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(mEnt))
                                    fw->angularVelocityRadPerSec = 645.0;
                            }
                            Session::BallParams bp;
                            bp.name = "Game Piece";
                            bp.shape = "Sphere";
                            bp.diameterM = 0.0910f; bp.sizeM = glm::vec3(0.0910f);
                            bp.massKg = 0.220f; bp.friction = 0.65f; bp.restitution = 0.35f; bp.complianceK = 45000.0;
                            auto ball = Session::SpawnGamePieceBall(scene, robot, { -1.900f, 0.520f, -0.200f }, { 1.25f, 2.16f, 0.0f }, bp, false);
                            float maxSpd = 0.0f;
                            for (int t = 0; t < 20; ++t)
                            {
                                if (auto* tc = scene.GetComponent<TransformComponent>(robot.chassisEntity)) { tc->position = mountPos; tc->rotation = mountRot; }
                                if (auto* wt = scene.GetComponent<WorldTransformComponent>(robot.chassisEntity)) { wt->worldPosition = mountPos; wt->worldRotation = mountRot; }
                                for (int sub = 0; sub < 5; ++sub)
                                {
                                    bool runJolt = (sub == 4);
                                    RobotAssembler::ApplyInputs(robot, inputs, scene);
                                    RobotAssembler::StepPrePhysicsPipeline(robot, 0.001, runJolt ? 0.005 : 0.0);
                                    if (runJolt && robot.flightAerodynamicsSystem) robot.flightAerodynamicsSystem->FixedUpdate(0.005);
                                    if (runJolt && robot.physicsSystem) robot.physicsSystem->FixedUpdate(0.005);
                                    RobotAssembler::StepPostPhysicsPipeline(robot, 0.001, runJolt);
                                }
                                auto* rb = scene.GetComponent<RigidBodyComponent>(ball);
                                maxSpd = std::max(maxSpd, jolt.GetBodyInterface().GetLinearVelocity(rb->bodyID).Length());
                            }
                            TEST_EXPECT_TRUE(ctx, maxSpd < 20.0f); // Bounded by roller rim speed (17.7 m/s), never 479 m/s
                            robot.physicsSystem->DestroyBody(ball);
                            scene.DestroyEntity(ball);
                        }

                        // Verify 49.7 deg (forward launch) and goal-scoring elevation (~36-44 deg sweep) + full flywheel RPM sag
                        bool anyScored = false;
                        for (float testEl : { 49.7f, 44.0f, 42.0f, 36.0f })
                        {
                            // Wait briefly between shots so flywheels settle
                            for (int w = 0; w < 200; ++w)
                            {
                                if (auto* tc = scene.GetComponent<TransformComponent>(robot.chassisEntity)) { tc->position = mountPos; tc->rotation = mountRot; }
                                if (auto* wt = scene.GetComponent<WorldTransformComponent>(robot.chassisEntity)) { wt->worldPosition = mountPos; wt->worldRotation = mountRot; }
                                for (int sub = 0; sub < 5; ++sub)
                                {
                                    bool runJolt = (sub == 4);
                                    RobotAssembler::ApplyInputs(robot, inputs, scene);
                                    RobotAssembler::StepPrePhysicsPipeline(robot, 0.001, runJolt ? 0.005 : 0.0);
                                    if (runJolt && robot.flightAerodynamicsSystem) robot.flightAerodynamicsSystem->FixedUpdate(0.005);
                                    if (runJolt && robot.physicsSystem) robot.physicsSystem->FixedUpdate(0.005);
                                    RobotAssembler::StepPostPhysicsPipeline(robot, 0.001, runJolt);
                                }
                            }
                            double preShotTopRpm = 0.0, preShotBotRpm = 0.0;
                            for (const auto& [mName, mEnt] : robot.mechanismEntities)
                            {
                                if (auto* fw = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(mEnt))
                                {
                                    if (mName.find("Top") != std::string::npos) preShotTopRpm = fw->angularVelocityRpm;
                                    else preShotBotRpm = fw->angularVelocityRpm;
                                }
                            }
                            double minTopRpm = preShotTopRpm, minBotRpm = preShotBotRpm;

                            Session::BallParams bp;
                            bp.name = "Game Piece";
                            bp.shape = "Sphere";
                            bp.diameterM = 0.0910f; bp.sizeM = glm::vec3(0.0910f);
                            bp.massKg = 0.220f; bp.friction = 0.65f; bp.restitution = 0.35f; bp.complianceK = 45000.0;
                            const float elR = glm::radians(testEl), azR = glm::radians(90.0f);
                            const glm::vec3 vInit(2.50f * std::cos(elR) * std::sin(azR), 2.50f * std::sin(elR), 2.50f * std::cos(elR) * std::cos(azR));
                            auto ball = Session::SpawnGamePieceBall(scene, robot, { -1.900f, 0.425f, -0.200f }, vInit, bp, false);

                            bool scoredInGoal = false;
                            glm::vec3 peakPos(-100.0f), exitVel(0.0f);
                            bool gotExit = false;
                            for (int t = 0; t < 250; ++t)
                            {
                                if (auto* tc = scene.GetComponent<TransformComponent>(robot.chassisEntity)) { tc->position = mountPos; tc->rotation = mountRot; }
                                if (auto* wt = scene.GetComponent<WorldTransformComponent>(robot.chassisEntity)) { wt->worldPosition = mountPos; wt->worldRotation = mountRot; }
                                for (int sub = 0; sub < 5; ++sub)
                                {
                                    bool runJolt = (sub == 4);
                                    RobotAssembler::ApplyInputs(robot, inputs, scene);
                                    RobotAssembler::StepPrePhysicsPipeline(robot, 0.001, runJolt ? 0.005 : 0.0);
                                    if (runJolt && robot.flightAerodynamicsSystem) robot.flightAerodynamicsSystem->FixedUpdate(0.005);
                                    if (runJolt && robot.physicsSystem) robot.physicsSystem->FixedUpdate(0.005);
                                    RobotAssembler::StepPostPhysicsPipeline(robot, 0.001, runJolt);
                                    for (const auto& [mName, mEnt] : robot.mechanismEntities)
                                    {
                                        if (auto* fw = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(mEnt))
                                        {
                                            if (mName.find("Top") != std::string::npos) minTopRpm = std::min(minTopRpm, fw->angularVelocityRpm);
                                            else minBotRpm = std::min(minBotRpm, fw->angularVelocityRpm);
                                        }
                                    }
                                }
                                auto* tc = scene.GetComponent<TransformComponent>(ball);
                                auto* rb = scene.GetComponent<RigidBodyComponent>(ball);
                                if (tc && rb && !rb->bodyID.IsInvalid())
                                {
                                    const JPH::Vec3 jv = jolt.GetBodyInterface().GetLinearVelocity(rb->bodyID);
                                    if (!gotExit && tc->position.x > -1.70f) { gotExit = true; exitVel = { jv.GetX(), jv.GetY(), jv.GetZ() }; }
                                    if (tc->position.y > peakPos.y) peakPos = tc->position;
                                    if (tc->position.x > -0.36f && tc->position.x < -0.10f &&
                                        tc->position.y > 1.25f && tc->position.y < 1.60f &&
                                        tc->position.z > -0.45f && tc->position.z < 0.05f &&
                                        jv.GetX() < 1.0f)
                                    {
                                        scoredInGoal = true;
                                    }
                                }
                            }
                            TEST_EXPECT_TRUE(ctx, gotExit);
                            TEST_EXPECT_TRUE(ctx, exitVel.x > 1.5f && exitVel.y > 1.0f); // Always launches forward, never flung backward
                            if (testEl < 45.0f)
                            {
                                // Full 5 ms roller braking impulse produces genuine ~120+ RPM sag (not 1/5th = ~27 RPM)
                                TEST_EXPECT_TRUE(ctx, (preShotTopRpm - minTopRpm) > 100.0 && (preShotBotRpm - minBotRpm) > 100.0);
                                if (scoredInGoal) anyScored = true;
                            }
                            robot.physicsSystem->DestroyBody(ball);
                            scene.DestroyEntity(ball);
                        }
                        TEST_EXPECT_TRUE(ctx, anyScored);
                    }
                }
            }
        }

        // -------------------------------------------------------------------------
        // SS8: EvaluateDiskContact handles rollers both above and below a flat disk
        // -------------------------------------------------------------------------
        {
            std::cout << "  -> SS8: EvaluateDiskContact top and bottom roller symmetry\n";

            RollerSpec roller;
            roller.radiusM = 0.0254;
            roller.lengthM = 0.30;
            roller.isRigidWheel = true;
            roller.frictionMu = 0.70;
            roller.restitutionE = 0.30;

            DiskSpec disk; // Default 2024 Note (thickness 0.0508 m -> halfThick = 0.0254 m)
            DiskKinematics dk;
            dk.position = { 0.0f, 0.50f, 0.0f };
            dk.planeNormal = { 0.0f, 1.0f, 0.0f };

            // Roller 4 mm compressed into the TOP face (+Y side): y = 0.50 + 0.0254 + 0.0254 - 0.004 = 0.5468
            RollerKinematics rkTop;
            rkTop.center = { 0.15f, 0.5468f, 0.0f };
            rkTop.axis = { 0.0f, 0.0f, 1.0f };
            rkTop.angularVelocityRadS = -100.0;

            // Symmetric roller 4 mm compressed into the BOTTOM face (-Y side): y = 0.50 - 0.0254 - 0.0254 + 0.004 = 0.4532
            RollerKinematics rkBot;
            rkBot.center = { 0.15f, 0.4532f, 0.0f };
            rkBot.axis = { 0.0f, 0.0f, 1.0f };
            rkBot.angularVelocityRadS = 100.0;

            const ContactResponse resTop = RollerBallContactModel::EvaluateDiskContact(roller, disk, rkTop, dk);
            const ContactResponse resBot = RollerBallContactModel::EvaluateDiskContact(roller, disk, rkBot, dk);

            TEST_EXPECT_TRUE(ctx, resTop.hasContact && resBot.hasContact);
            TEST_EXPECT_NEAR(ctx, resTop.penetrationM, 0.004, 1e-4);
            TEST_EXPECT_NEAR(ctx, resBot.penetrationM, 0.004, 1e-4);
            TEST_EXPECT_NEAR(ctx, resTop.normalForceN, resBot.normalForceN, 1e-3);
            TEST_EXPECT_TRUE(ctx, resTop.contactNormalWorld.y < -0.99f); // Top roller pushes disk down (-Y)
            TEST_EXPECT_TRUE(ctx, resBot.contactNormalWorld.y > 0.99f);  // Bottom roller pushes disk up (+Y)

            // Roller far below the bottom face must NOT report phantom contact (previously hAboveTop < 0 caused ~100 mm penetration!)
            RollerKinematics rkFarBelow = rkBot;
            rkFarBelow.center.y = 0.35f;
            const ContactResponse resFar = RollerBallContactModel::EvaluateDiskContact(roller, disk, rkFarBelow, dk);
            TEST_EXPECT_TRUE(ctx, !resFar.hasContact);
        }

        // -------------------------------------------------------------------------
        // SS9: 1 kHz FlywheelSystem preserves full 200 Hz roller load impulse (no 80% drop)
        // -------------------------------------------------------------------------
        {
            std::cout << "  -> SS9: 1 kHz / 200 Hz Flywheel External Load Impulse Conservation\n";

            Scene scene;
            Mechanisms::Systems::FlywheelSystem fw200(scene, nullptr);

            auto makeFw = [&](double omega) {
                auto ent = scene.CreateEntity();
                FlywheelComponent fw;
                fw.flywheelInertiaKgm2 = 0.001;
                fw.gearRatio = 1.0;
                fw.efficiency = 1.0;
                fw.coulombFrictionNm = 0.0;
                fw.viscousDampingNms = 0.0;
                fw.commandedVoltage = 0.0;
                fw.angularVelocityRadPerSec = omega;
                scene.AddComponent(ent, fw);
                return ent;
            };

            auto e200 = makeFw(500.0);
            auto e1k = makeFw(500.0);
            fw200.RegisterOwnedEntities({ e200 });

            Scene scene1k;
            Mechanisms::Systems::FlywheelSystem fw1k(scene1k, nullptr);
            auto e1kEnt = scene1k.CreateEntity();
            {
                FlywheelComponent fw;
                fw.flywheelInertiaKgm2 = 0.001;
                fw.gearRatio = 1.0;
                fw.efficiency = 1.0;
                fw.coulombFrictionNm = 0.0;
                fw.viscousDampingNms = 0.0;
                fw.commandedVoltage = 0.0;
                fw.angularVelocityRadPerSec = 500.0;
                scene1k.AddComponent(e1kEnt, fw);
            }
            fw1k.RegisterOwnedEntities({ e1kEnt });

            // 1) 200 Hz baseline: 4.0 Nm for 0.005 s
            auto* fwA = scene.GetComponent<FlywheelComponent>(e200);
            fwA->externalLoadTorqueNm = 4.0;
            fwA->externalLoadRemainingS = 0.005;
            fw200.FixedUpdate(0.005);

            // 2) 1 kHz / 200 Hz split: roller writes 4.0 Nm with 0.005 s duration on sub 4, consumed over 5 x 0.001 s steps
            auto* fwB = scene1k.GetComponent<FlywheelComponent>(e1kEnt);
            fwB->externalLoadTorqueNm = 4.0;
            fwB->externalLoadRemainingS = 0.005;
            for (int sub = 0; sub < 5; ++sub)
            {
                fw1k.FixedUpdate(0.001);
            }

            const double drop200 = 500.0 - fwA->angularVelocityRadPerSec;
            const double drop1k = 500.0 - fwB->angularVelocityRadPerSec;
            // J_total = 0.001 + motor rotor inertia (1.8e-5) = 0.001018 -> (4.0 * 0.005) / 0.001018 = 19.6464 rad/s
            TEST_EXPECT_NEAR(ctx, drop200, 19.6464, 0.05);
            TEST_EXPECT_NEAR(ctx, drop1k, drop200, 0.05);
            TEST_EXPECT_NEAR(ctx, fwB->externalLoadTorqueNm, 0.0, 1e-6);
            TEST_EXPECT_NEAR(ctx, fwB->externalLoadRemainingS, 0.0, 1e-9);
            (void)e1k;
        }
    }
}
