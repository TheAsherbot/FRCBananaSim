/**
 * @file BallChassisContactTest.cpp
 * @brief Regression tests for ball-vs-chassis contact, basket containment, intake reaction, and bumper impacts on Robot Comp 2.
 */

#include "Interaction/BallChassisContactTest.h"
#include "Core/SimulationWorld.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/ContactDiagnostics.h"
#include "Robot/DeviceSlotMap.h"
#include "Robot/Mechanisms/Components/CompositeMassComponent.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyInterface.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace FRCBananaSim::Tests
{
    namespace
    {
        bool LocateComp2Paths(std::string& manifestPath, std::string& sidecarPath, std::string& materialsPath)
        {
            const std::string prefixes[] = { "", "../", "../../" };
            for (const auto& prefix : prefixes)
            {
                std::filesystem::path dir = std::filesystem::path(prefix) / "FRCBananaSim/Resources/Robots/Robot Comp 2";
                std::filesystem::path mat = std::filesystem::path(prefix) / "FRCBananaSim/Resources/Config/materials.json";
                if (std::filesystem::exists(dir / "manifest.json") &&
                    std::filesystem::exists(dir / "sidecar.json") &&
                    std::filesystem::exists(mat))
                {
                    manifestPath = (dir / "manifest.json").string();
                    sidecarPath = (dir / "sidecar.json").string();
                    materialsPath = mat.string();
                    return true;
                }
            }
            return false;
        }

        uint32_t FindMechSlot(const Robot::AssembledRobot& robot, const std::string& name)
        {
            if (!robot.deviceSlotMap) return UINT32_MAX;
            for (size_t i = 0;; ++i)
            {
                const auto* m = robot.deviceSlotMap->Mechanism(i);
                if (!m) break;
                if (m->name == name && !m->motorSlots.empty())
                {
                    return m->motorSlots[0];
                }
            }
            return UINT32_MAX;
        }

        Session::BallParams MakeDefaultBallParams()
        {
            Session::BallParams bp;
            bp.diameterM = 0.1524f;
            bp.massKg = 0.220f;
            bp.complianceK = 45000.0;
            bp.friction = 0.65f;
            bp.restitution = 0.20f;
            return bp;
        }

        void SetSwerveNeutral(Control::SimInputs& inputs, double driveVolts, bool coast)
        {
            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
            {
                inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode = Control::MotorControlMode::Voltage;
                inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = 0.0;
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode =
                    (std::abs(driveVolts) > 1e-6 || !coast)
                        ? Control::MotorControlMode::Voltage
                        : Control::MotorControlMode::Disabled;
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = driveVolts;
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].neutralMode =
                    coast ? Control::NeutralMode::Coast : Control::NeutralMode::Brake;
            }
        }

        void SetMechVoltage(Control::SimInputs& inputs, const Robot::AssembledRobot& robot, const char* name, double volts)
        {
            const uint32_t mSlot = FindMechSlot(robot, name);
            if (mSlot < Control::MAX_MOTOR_SLOTS)
            {
                inputs.motorCommands[mSlot].mode = Control::MotorControlMode::Voltage;
                inputs.motorCommands[mSlot].demand = volts;
            }
        }

        void MeasureBalls(Core::SimulationWorld& world, const glm::vec3& chassisPos,
                          int& totalCount, int& insideBasketCount, double& minY, double& minZ, double& maxVz)
        {
            totalCount = 0;
            insideBasketCount = 0;
            minY = 999.0;
            minZ = 999.0;
            maxVz = 0.0;
            const auto& bi = world.GetJoltContext().GetBodyInterface();
            for (auto e : world.GetScene().GetEntities())
            {
                auto* gp = world.GetScene().GetComponent<Interaction::Components::GamePieceComponent>(e);
                if (!gp) continue;
                glm::vec3 pos(0.0f);
                glm::vec3 vel(0.0f);
                if (gp->customSolverManaged)
                {
                    auto* tc = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(e);
                    if (!tc) continue;
                    pos = tc->position;
                    vel = gp->linearVelocity;
                }
                else
                {
                    auto* rbc = world.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(e);
                    if (!rbc || rbc->bodyID.IsInvalid()) continue;
                    const JPH::RVec3 p = bi.GetPosition(rbc->bodyID);
                    const JPH::Vec3 v = bi.GetLinearVelocity(rbc->bodyID);
                    pos = glm::vec3(static_cast<float>(p.GetX()), static_cast<float>(p.GetY()), static_cast<float>(p.GetZ()));
                    vel = glm::vec3(v.GetX(), v.GetY(), v.GetZ());
                }
                ++totalCount;
                minY = std::min(minY, static_cast<double>(pos.y));
                minZ = std::min(minZ, static_cast<double>(pos.z));
                maxVz = std::max(maxVz, std::abs(static_cast<double>(vel.z)));
                const double dx = pos.x - chassisPos.x;
                const double dz = pos.z - chassisPos.z;
                if (pos.y > 0.16 && std::abs(dx) < 0.45 && dz > -0.45 && dz < 0.55)
                {
                    ++insideBasketCount;
                }
            }
        }
    }

    void RunBallChassisContactTest(TestContext& ctx)
    {
        std::cout << "[RUN ] BallChassisContactTest\n";

        std::string manifestPath, sidecarPath, materialsPath;
        TEST_EXPECT_TRUE(ctx, LocateComp2Paths(manifestPath, sidecarPath, materialsPath));
        if (manifestPath.empty()) return;

        Robot::Schema::RobotSchemaLoader loader;
        TEST_EXPECT_TRUE(ctx, loader.LoadRobot(manifestPath, sidecarPath, materialsPath));
        if (loader.HasErrors()) return;

        // -----------------------------------------------------------------
        // 0. No-ball sit: chassis pose must be rock stable at rest.
        // Regression for the pose-sync break (5e7a560): body teleported
        // one CG offset (~0.16 m) into the ground, ground penetration
        // 0.32 m, yaw spinning thousands of degrees with zero balls.
        // -----------------------------------------------------------------
        {
            std::cout << "  -> NoBallSit\n";
            Core::SimulationWorld world;
            TEST_EXPECT_TRUE(ctx, world.Initialize(true));
            Core::RobotSlotConfig cfg;
            cfg.enabled = true;
            cfg.hasExplicitStartPose = true;
            cfg.startXM = 0.0;
            cfg.startYM = -4.0;
            cfg.startHeadingDeg = 0.0;
            cfg.enableTransports = false;
            std::string err;
            TEST_EXPECT_TRUE(ctx, world.AssembleRobotSlotFromData(
                0, loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), cfg, err));
            auto* slot = world.GetSlot(0);
            if (slot)
            {
                world.GetJoltContext().SetContactDiagnosticsEnabled(true, 0);
                Control::SimInputs inputs;
                inputs.robotEnabled = true;
                SetSwerveNeutral(inputs, 0.0, false);
                world.SetSlotDirectInputs(0, inputs);
                double minY = 1e9, maxY = -1e9, maxGroundPen = 0.0;
                double minYAfterSettle = 1e9, maxYAfterSettle = -1e9;
                double maxAbsJoltVy = 0.0, maxAbsJoltTiltRate = 0.0;
                const auto& bi = world.GetJoltContext().GetBodyInterface();
                auto* chassisRb = world.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(
                    slot->robot.chassisEntity);
                for (int step = 0; step < 600; ++step)
                {
                    world.Step(0.005);
                    // Track Y from step 0: the 310621c launch happened
                    // in the first 0.35 s (Y to 1.52 m), inside the
                    // old step>=100 blind window.
                    {
                        auto* ct = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                            slot->robot.chassisEntity);
                        minY = std::min(minY, static_cast<double>(ct->position.y));
                        maxY = std::max(maxY, static_cast<double>(ct->position.y));
                        if (step >= 100)
                        {
                            minYAfterSettle = std::min(minYAfterSettle, static_cast<double>(ct->position.y));
                            maxYAfterSettle = std::max(maxYAfterSettle, static_cast<double>(ct->position.y));
                            if (chassisRb && !chassisRb->bodyID.IsInvalid())
                            {
                                const JPH::Vec3 jv = bi.GetLinearVelocity(chassisRb->bodyID);
                                const JPH::Vec3 ja = bi.GetAngularVelocity(chassisRb->bodyID);
                                maxAbsJoltVy = std::max(maxAbsJoltVy, std::abs(static_cast<double>(jv.GetY())));
                                maxAbsJoltTiltRate = std::max(maxAbsJoltTiltRate,
                                    std::hypot(static_cast<double>(ja.GetX()), static_cast<double>(ja.GetZ())));
                            }
                            const auto diag = world.GetJoltContext().GetLatestContactDiagnostics();
                            maxGroundPen = std::max(maxGroundPen,
                                diag.categories[static_cast<size_t>(
                                    Physics::ContactDiag::Category::ChassisGround)].penetrationMaxM);
                        }
                    }
                }
                const double yawDeg = std::abs(glm::degrees(slot->outputs.gyroYaw));
                std::cout << "     [NoBallSit] yRange=[" << minY << "," << maxY
                          << "] settledYRange=" << (maxYAfterSettle - minYAfterSettle)
                          << " maxJoltVy=" << maxAbsJoltVy
                          << " maxJoltTiltRate=" << maxAbsJoltTiltRate
                          << " yawDeg=" << yawDeg << " groundPenMax=" << maxGroundPen << "\n";
                TEST_EXPECT_TRUE(ctx, minY > -0.03);
                TEST_EXPECT_TRUE(ctx, maxY < 0.06);
                TEST_EXPECT_TRUE(ctx, maxY - minY < 0.01);
                TEST_EXPECT_TRUE(ctx, (maxYAfterSettle - minYAfterSettle) < 0.0005);
                TEST_EXPECT_TRUE(ctx, maxAbsJoltVy < 0.01);
                TEST_EXPECT_TRUE(ctx, maxAbsJoltTiltRate < 0.05);
                TEST_EXPECT_TRUE(ctx, yawDeg < 0.5);
                TEST_EXPECT_TRUE(ctx, maxGroundPen < 0.02);
            }
        }

        // -----------------------------------------------------------------
        // 1. Resting balls in basket (Coast & Brake, all rollers/nets/links ON)
        // -----------------------------------------------------------------
        auto runRestingBasket = [&](bool coast, bool fullBasket)
        {
            const char* label = fullBasket
                ? (coast ? "Full16_Coast" : "Full16_Brake")
                : (coast ? "Rest12_Coast" : "Rest12_Brake");
            std::cout << "  -> Resting Basket [" << label << "]\n";

            Core::SimulationWorld world;
            TEST_EXPECT_TRUE(ctx, world.Initialize(true));

            Core::RobotSlotConfig cfg;
            cfg.enabled = true;
            cfg.hasExplicitStartPose = true;
            cfg.startXM = 0.0;
            cfg.startYM = -4.0;
            cfg.startHeadingDeg = 0.0;
            cfg.enableTransports = false;

            std::string err;
            TEST_EXPECT_TRUE(ctx, world.AssembleRobotSlotFromData(
                0, loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), cfg, err));
            auto* slot = world.GetSlot(0);
            if (!slot) return;

            world.GetJoltContext().SetContactDiagnosticsEnabled(true, 0);

            Control::SimInputs inputs;
            inputs.robotEnabled = true;
            SetSwerveNeutral(inputs, 0.0, coast);
            world.SetSlotDirectInputs(0, inputs);
            for (int i = 0; i < 20; ++i) world.Step(0.005);

            const glm::vec3 startPos = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                slot->robot.chassisEntity)->position;
            const Session::BallParams bp = MakeDefaultBallParams();

            int expectedBalls = 0;
            if (!fullBasket)
            {
                for (int l = 0; l < 2; ++l)
                {
                    for (int ix = -1; ix <= 1; ++ix)
                    {
                        for (int iz = 0; iz < 2; ++iz)
                        {
                            glm::vec3 p(startPos.x + ix * 0.16f, 0.25f + l * 0.156f, startPos.z + 0.02f + iz * 0.16f);
                            world.SpawnFreeGamePiece(p, glm::vec3(0.0f), bp);
                            ++expectedBalls;
                        }
                    }
                }
            }
            else
            {
                // 16 balls hex-packed in 2 layers (3 + 2 + 3 per layer) cleared above basket floor & under net
                const float zRows[3] = { -0.01f, 0.125f, 0.260f };
                for (int layer = 0; layer < 2; ++layer)
                {
                    const float y = 0.248f + layer * 0.156f;
                    for (int row = 0; row < 3; ++row)
                    {
                        const int cols = (row % 2 == 0) ? 3 : 2;
                        for (int col = 0; col < cols; ++col)
                        {
                            const float xOff = (col - (cols - 1) * 0.5f) * 0.156f;
                            world.SpawnFreeGamePiece(
                                glm::vec3(startPos.x + xOff, y, startPos.z + zRows[row]),
                                glm::vec3(0.0f), bp);
                            ++expectedBalls;
                        }
                    }
                }
            }

            uint64_t pieceGroundContacts = 0;
            for (int step = 0; step < 600; ++step)
            {
                world.Step(0.005);
                if (step >= 100)
                {
                    const auto diag = world.GetJoltContext().GetLatestContactDiagnostics();
                    pieceGroundContacts += diag.categories[static_cast<size_t>(Physics::ContactDiag::Category::PieceGround)].contactCount;
                    TEST_EXPECT_EQ(ctx, diag.pieceChassisRejectedInteriorCount, static_cast<uint64_t>(0));
                }
            }

            auto* ct = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(slot->robot.chassisEntity);
            const auto& m = slot->robot.swerveSystem->GetModel()->GetChassisState();
            const double disp = std::hypot(ct->position.x - startPos.x, ct->position.z - startPos.z);
            const double spd = std::hypot(m.linearVelocity.x, m.linearVelocity.y);
            const double yawDeg = std::abs(glm::degrees(slot->outputs.gyroYaw));

            int totalBalls = 0, insideBalls = 0;
            double minY = 0.0, minZ = 0.0, maxVz = 0.0;
            MeasureBalls(world, ct->position, totalBalls, insideBalls, minY, minZ, maxVz);

            std::cout << "     [" << label << "] balls=" << insideBalls << "/" << expectedBalls
                      << " disp=" << disp << " spd=" << spd << " yawDeg=" << yawDeg
                      << " bMinY=" << minY << " pg=" << pieceGroundContacts << "\n";

            TEST_EXPECT_TRUE(ctx, disp < 0.01);
            TEST_EXPECT_TRUE(ctx, spd < 0.01);
            TEST_EXPECT_TRUE(ctx, yawDeg < 0.1);
            TEST_EXPECT_EQ(ctx, pieceGroundContacts, static_cast<uint64_t>(0));
            TEST_EXPECT_EQ(ctx, insideBalls, expectedBalls);
            TEST_EXPECT_TRUE(ctx, minY > (fullBasket ? 0.14 : 0.18));
        };

        runRestingBasket(true, false);
        runRestingBasket(false, false);
        runRestingBasket(true, true);

        // -----------------------------------------------------------------
        // 2. Drive into balls with Intake ON, then release to Brake & Coast
        // -----------------------------------------------------------------
        auto runIntakeDriveAndRelease = [&](bool coastRelease)
        {
            const char* label = coastRelease ? "IntakeDriveRelease_Coast" : "IntakeDriveRelease_Brake";
            std::cout << "  -> " << label << "\n";

            Core::SimulationWorld world;
            TEST_EXPECT_TRUE(ctx, world.Initialize(true));

            Core::RobotSlotConfig cfg;
            cfg.enabled = true;
            cfg.hasExplicitStartPose = true;
            cfg.startXM = -4.0;
            cfg.startYM = 0.0;
            cfg.startHeadingDeg = 0.0;
            cfg.enableTransports = false;

            std::string err;
            TEST_EXPECT_TRUE(ctx, world.AssembleRobotSlotFromData(
                0, loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), cfg, err));
            auto* slot = world.GetSlot(0);
            if (!slot) return;

            world.GetJoltContext().SetContactDiagnosticsEnabled(true, 0);

            Control::SimInputs inputs;
            inputs.robotEnabled = true;
            SetSwerveNeutral(inputs, 5.0, false);
            SetMechVoltage(inputs, slot->robot, "FrontIntake", +12.0);
            SetMechVoltage(inputs, slot->robot, "BackIntake", -12.0);
            SetMechVoltage(inputs, slot->robot, "BottomBasket", +12.0);
            SetMechVoltage(inputs, slot->robot, "IntakePivot", -2.0);
            world.SetSlotDirectInputs(0, inputs);

            for (int i = 0; i < 40; ++i) world.Step(0.005);
            const glm::vec3 p0 = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                slot->robot.chassisEntity)->position;

            const Session::BallParams bp = MakeDefaultBallParams();
            for (int row = 0; row < 8; ++row)
            {
                for (int col = 0; col < 2; ++col)
                {
                    const float xOff = (col == 0 ? -0.10f : +0.10f);
                    const float zOff = 0.85f + row * 0.20f;
                    world.SpawnFreeGamePiece(glm::vec3(p0.x + xOff, 0.0762f + 0.001f, p0.z + zOff), glm::vec3(0.0f), bp);
                }
            }

            // Drive forward for 1.8s intaking balls. Track pitch and
            // ride height: driving into a pile must not beach the
            // robot (ball-wedge position correction pitching/lifting
            // the chassis until wheels unload) or sink it below plant
            // ride height.
            double maxPitchDeg = 0.0;
            double minChassisY = 1e9, maxChassisY = -1e9;
            auto trackPose = [&]() {
                auto* ct = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                    slot->robot.chassisEntity);
                if (!ct) return;
                const glm::vec3 fwd = ct->rotation * glm::vec3(0.0f, 0.0f, 1.0f);
                maxPitchDeg = std::max(maxPitchDeg,
                    static_cast<double>(std::abs(glm::degrees(std::asin(std::clamp(fwd.y, -1.0f, 1.0f))))));
                minChassisY = std::min(minChassisY, static_cast<double>(ct->position.y));
                maxChassisY = std::max(maxChassisY, static_cast<double>(ct->position.y));
            };
            for (int step = 0; step < 360; ++step) { world.Step(0.005); trackPose(); }

            // Release drive (Coast or Brake) while keeping intake running for 2.5s
            SetSwerveNeutral(inputs, 0.0, coastRelease);
            world.SetSlotDirectInputs(0, inputs);

            const double releaseSpeed = std::hypot(
                slot->robot.swerveSystem->GetModel()->GetChassisState().linearVelocity.x,
                slot->robot.swerveSystem->GetModel()->GetChassisState().linearVelocity.y);

            glm::vec3 posAt1s(0.0f);
            double speedAt1s = 0.0;
            for (int step = 0; step < 500; ++step)
            {
                world.Step(0.005);
                trackPose();
                if (step == 200)
                {
                    auto* ct = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                        slot->robot.chassisEntity);
                    posAt1s = ct->position;
                    const auto& m = slot->robot.swerveSystem->GetModel()->GetChassisState();
                    speedAt1s = std::hypot(m.linearVelocity.x, m.linearVelocity.y);
                }
            }

            auto* ctEnd = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                slot->robot.chassisEntity);
            const auto& mEnd = slot->robot.swerveSystem->GetModel()->GetChassisState();
            const double endSpeed = std::hypot(mEnd.linearVelocity.x, mEnd.linearVelocity.y);
            const double driftAfter1s = std::hypot(ctEnd->position.x - posAt1s.x, ctEnd->position.z - posAt1s.z);
            const double yawDeg = std::abs(glm::degrees(slot->outputs.gyroYaw));

            int totalBalls = 0, insideBalls = 0;
            double minY = 0.0, minZ = 0.0, maxVz = 0.0;
            MeasureBalls(world, ctEnd->position, totalBalls, insideBalls, minY, minZ, maxVz);

            std::cout << "     [" << label << "] releaseSpd=" << releaseSpeed << " spd1s=" << speedAt1s
                      << " endSpd=" << endSpeed << " driftAfter1s=" << driftAfter1s
                      << " yawDeg=" << yawDeg << " insideBalls=" << insideBalls << "/" << totalBalls << "\n";

            TEST_EXPECT_TRUE(ctx, releaseSpeed > 1.0);
            // No beaching: pitch stays small and ride height stays at
            // plant height (origin ~ground level, sag ~1-2 mm) instead
            // of climbing/sinking on the pile.
            TEST_EXPECT_TRUE(ctx, maxPitchDeg < 8.0);
            TEST_EXPECT_TRUE(ctx, minChassisY > -0.03);
            TEST_EXPECT_TRUE(ctx, maxChassisY < 0.06);
            TEST_EXPECT_TRUE(ctx, insideBalls >= 6); // intakes captured balls while driving
            TEST_EXPECT_TRUE(ctx, yawDeg < 1.5);
            if (coastRelease)
            {
                TEST_EXPECT_TRUE(ctx, endSpeed < speedAt1s);
                TEST_EXPECT_TRUE(ctx, endSpeed < releaseSpeed * 0.55);
            }
            else
            {
                TEST_EXPECT_TRUE(ctx, speedAt1s < 0.03);
                TEST_EXPECT_TRUE(ctx, endSpeed < 0.02);
                TEST_EXPECT_TRUE(ctx, driftAfter1s < 0.02);
            }
        };

        runIntakeDriveAndRelease(false);
        runIntakeDriveAndRelease(true);

        // -----------------------------------------------------------------
        // 3. Exterior bumper impact & fast-ball anti-tunneling + Newton's 3rd Law
        // -----------------------------------------------------------------
        {
            std::cout << "  -> Exterior Bumper Impact & Two-Way Momentum\n";
            Core::SimulationWorld world;
            TEST_EXPECT_TRUE(ctx, world.Initialize(true));

            Core::RobotSlotConfig cfg;
            cfg.enabled = true;
            cfg.hasExplicitStartPose = true;
            cfg.startXM = 0.0;
            cfg.startYM = 0.0;
            cfg.startHeadingDeg = 0.0;
            cfg.enableTransports = false;

            std::string err;
            TEST_EXPECT_TRUE(ctx, world.AssembleRobotSlotFromData(
                0, loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), cfg, err));
            auto* slot = world.GetSlot(0);
            if (!slot) return;

            Control::SimInputs inputs;
            inputs.robotEnabled = true;
            SetSwerveNeutral(inputs, 0.0, true); // Coast so chassis can recoil freely
            world.SetSlotDirectInputs(0, inputs);
            for (int i = 0; i < 20; ++i) world.Step(0.005);

            const glm::vec3 p0 = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                slot->robot.chassisEntity)->position;

            // Shoot a 6.0 m/s ball directly into the rear bumper (~0.095 m) and front bumper
            const Session::BallParams bp = MakeDefaultBallParams();
            const double fastBallVz = +6.0;
            world.SpawnFreeGamePiece(glm::vec3(p0.x, 0.095f, p0.z - 0.85f),
                                     glm::vec3(0.0f, 0.0f, static_cast<float>(fastBallVz)), bp);

            // Step until shortly after impact & rebound
            double peakRecoilSpeed = 0.0;
            double maxBallZRel = -999.0;
            for (int step = 0; step < 60; ++step)
            {
                world.Step(0.005);
                const auto& m = slot->robot.swerveSystem->GetModel()->GetChassisState();
                // NWU linearVelocity.x > 0 means robot was knocked forward (+Z engine) by rear impact
                peakRecoilSpeed = std::max(peakRecoilSpeed, static_cast<double>(m.linearVelocity.x));
                auto* ct = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                    slot->robot.chassisEntity);
                const auto& bi = world.GetJoltContext().GetBodyInterface();
                for (auto e : world.GetScene().GetEntities())
                {
                    if (!world.GetScene().HasComponent<Interaction::Components::GamePieceComponent>(e)) continue;
                    auto* rbc = world.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(e);
                    if (!rbc || rbc->bodyID.IsInvalid()) continue;
                    const JPH::RVec3 bpPos = bi.GetPosition(rbc->bodyID);
                    const double relZ = bpPos.GetZ() - ct->position.z;
                    maxBallZRel = std::max(maxBallZRel, relZ);
                }
            }

            std::cout << "     [BumperImpact] peakChassisRecoilMps=" << peakRecoilSpeed
                      << " maxBallRelZ=" << maxBallZRel << "\n";

            // Ball must not tunnel inside chassis/bumper (-0.45 m half-length - 0.076 m radius)
            TEST_EXPECT_TRUE(ctx, maxBallZRel < -0.42);
            // Fast exterior bumper impact must impart realistic momentum (~0.02 m/s on ~66 kg robot)
            TEST_EXPECT_TRUE(ctx, peakRecoilSpeed > 0.012);
            TEST_EXPECT_TRUE(ctx, peakRecoilSpeed < 0.10);
        }

        // -----------------------------------------------------------------
        // 4. Drive into a dense ball pile (Intake ON & OFF) — check beaching, flying balls, jitter
        // -----------------------------------------------------------------
        auto runDriveIntoPile = [&](bool intakeOn, double outerDt)
        {
            std::cout << "  -> DriveIntoPile [" << (intakeOn ? "IntakeON" : "IntakeOFF")
                      << ", dt=" << outerDt << "]\n";
            Core::SimulationWorld world;
            TEST_EXPECT_TRUE(ctx, world.Initialize(true));

            Core::RobotSlotConfig cfg;
            cfg.enabled = true;
            cfg.hasExplicitStartPose = true;
            cfg.startXM = -4.0;
            cfg.startYM = 0.0;
            cfg.startHeadingDeg = 0.0;
            cfg.enableTransports = false;

            std::string err;
            TEST_EXPECT_TRUE(ctx, world.AssembleRobotSlotFromData(
                0, loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), cfg, err));
            auto* slot = world.GetSlot(0);
            if (!slot) return;

            Control::SimInputs inputs;
            inputs.robotEnabled = true;
            SetSwerveNeutral(inputs, 6.0, false);
            if (intakeOn)
            {
                SetMechVoltage(inputs, slot->robot, "FrontIntake", +12.0);
                SetMechVoltage(inputs, slot->robot, "BackIntake", -12.0);
                SetMechVoltage(inputs, slot->robot, "BottomBasket", +12.0);
                SetMechVoltage(inputs, slot->robot, "IntakePivot", -2.0);
            }
            else
            {
                SetMechVoltage(inputs, slot->robot, "IntakePivot", -2.0);
            }
            world.SetSlotDirectInputs(0, inputs);
            const int warmupSteps = static_cast<int>(std::lround(0.20 / outerDt));
            for (int i = 0; i < warmupSteps; ++i) world.Step(outerDt);

            const glm::vec3 p0 = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                slot->robot.chassisEntity)->position;
            const Session::BallParams bp = MakeDefaultBallParams();
            // Dense 4x6 grid of balls directly ahead, touching each other
            for (int r = 0; r < 6; ++r)
            {
                for (int c = 0; c < 4; ++c)
                {
                    const float xOff = (c - 1.5f) * 0.16f;
                    const float zOff = 0.85f + r * 0.16f;
                    world.SpawnFreeGamePiece(glm::vec3(p0.x + xOff, 0.0762f + 0.001f, p0.z + zOff), glm::vec3(0.0f), bp);
                }
            }

            double maxPitchDeg = 0.0, maxRollDeg = 0.0;
            double minY = 1e9, maxY = -1e9;
            double maxBallSpeed = 0.0, maxBallY = 0.0;
            double maxJoltVy = 0.0;
            const auto& bi = world.GetJoltContext().GetBodyInterface();
            auto* chassisRb = world.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(
                slot->robot.chassisEntity);

            const int driveSteps = static_cast<int>(std::lround(2.50 / outerDt));
            for (int step = 0; step < driveSteps; ++step)
            {
                world.Step(outerDt);
                auto* ct = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                    slot->robot.chassisEntity);
                const glm::vec3 fwd = ct->rotation * glm::vec3(0.0f, 0.0f, 1.0f);
                const glm::vec3 right = ct->rotation * glm::vec3(1.0f, 0.0f, 0.0f);
                const double pitchDeg = static_cast<double>(std::abs(glm::degrees(std::asin(std::clamp(fwd.y, -1.0f, 1.0f)))));
                maxPitchDeg = std::max(maxPitchDeg, pitchDeg);
                maxRollDeg = std::max(maxRollDeg,
                    static_cast<double>(std::abs(glm::degrees(std::asin(std::clamp(right.y, -1.0f, 1.0f))))));
                minY = std::min(minY, static_cast<double>(ct->position.y));
                maxY = std::max(maxY, static_cast<double>(ct->position.y));
                if (chassisRb && !chassisRb->bodyID.IsInvalid())
                {
                    maxJoltVy = std::max(maxJoltVy, std::abs(static_cast<double>(bi.GetLinearVelocity(chassisRb->bodyID).GetY())));
                }
                for (auto e : world.GetScene().GetEntities())
                {
                    if (!world.GetScene().HasComponent<Interaction::Components::GamePieceComponent>(e)) continue;
                    auto* rbc = world.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(e);
                    if (!rbc || rbc->bodyID.IsInvalid()) continue;
                    const JPH::RVec3 bpPos = bi.GetPosition(rbc->bodyID);
                    const JPH::Vec3 bv = bi.GetLinearVelocity(rbc->bodyID);
                    maxBallY = std::max(maxBallY, static_cast<double>(bpPos.GetY()));
                    maxBallSpeed = std::max(maxBallSpeed, static_cast<double>(bv.Length()));
                }
            }
            auto* ctEnd = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                slot->robot.chassisEntity);
            const double travelZ = ctEnd->position.z - p0.z;
            const auto& mEnd = slot->robot.swerveSystem->GetModel()->GetChassisState();
            const double endSpd = std::hypot(mEnd.linearVelocity.x, mEnd.linearVelocity.y);
            int totalBalls = 0, insideBalls = 0;
            double bMinY = 0.0, bMinZ = 0.0, bMaxVz = 0.0;
            MeasureBalls(world, ctEnd->position, totalBalls, insideBalls, bMinY, bMinZ, bMaxVz);
            std::cout << "     [DriveIntoPile] travelZ=" << travelZ << " endSpd=" << endSpd
                      << " maxPitch=" << maxPitchDeg << " maxRoll=" << maxRollDeg
                      << " yRange=[" << minY << "," << maxY << "] maxJoltVy=" << maxJoltVy
                      << " maxBallSpd=" << maxBallSpeed << " maxBallY=" << maxBallY
                      << " inside=" << insideBalls << "/" << totalBalls << "\n";

            TEST_EXPECT_TRUE(ctx, travelZ > 5.0);
            TEST_EXPECT_TRUE(ctx, endSpd > 2.0);
            TEST_EXPECT_TRUE(ctx, maxPitchDeg < 3.0);
            TEST_EXPECT_TRUE(ctx, maxRollDeg < 3.0);
            TEST_EXPECT_TRUE(ctx, minY > -0.02);
            TEST_EXPECT_TRUE(ctx, maxY < 0.04);
            TEST_EXPECT_TRUE(ctx, maxJoltVy < 0.15);
            TEST_EXPECT_TRUE(ctx, maxBallSpeed < 7.0);
            if (intakeOn)
            {
                TEST_EXPECT_TRUE(ctx, insideBalls >= 8);
            }
        };

        runDriveIntoPile(true, 0.005);
        runDriveIntoPile(false, 0.005);
        runDriveIntoPile(true, 0.001);
        runDriveIntoPile(false, 0.001);

        // -----------------------------------------------------------------
        // 5. Funnel Retention (Unpowered Coast & Reverse-Powered Coast)
        // Verify balls pushed by BottomBasket toward the funnel cannot push
        // through when Funnel is reverse-powered (-6V Coast) or unpowered (0V Coast).
        // -----------------------------------------------------------------
        auto runFunnelRetention = [&](double funnelVolts)
        {
            std::cout << "  -> FunnelRetention [funnelVolts=" << funnelVolts << ", Coast]\n";
            Core::SimulationWorld world;
            TEST_EXPECT_TRUE(ctx, world.Initialize(true));

            Core::RobotSlotConfig cfg;
            cfg.enabled = true;
            cfg.hasExplicitStartPose = true;
            cfg.startXM = 0.0;
            cfg.startYM = -4.0;
            cfg.startHeadingDeg = 0.0;
            cfg.enableTransports = false;

            std::string err;
            TEST_EXPECT_TRUE(ctx, world.AssembleRobotSlotFromData(
                0, loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), cfg, err));
            auto* slot = world.GetSlot(0);
            if (!slot) return;

            Control::SimInputs inputs;
            inputs.robotEnabled = true;
            SetSwerveNeutral(inputs, 0.0, false);
            // Explicitly Coast mode on Funnel and BottomBasket (matches real robot)
            const uint32_t funnelSlot = FindMechSlot(slot->robot, "Funnel");
            if (funnelSlot < Control::MAX_MOTOR_SLOTS)
            {
                inputs.motorCommands[funnelSlot].mode = (std::abs(funnelVolts) > 1e-6)
                    ? Control::MotorControlMode::Voltage
                    : Control::MotorControlMode::Disabled;
                inputs.motorCommands[funnelSlot].demand = funnelVolts;
                inputs.motorCommands[funnelSlot].neutralMode = Control::NeutralMode::Coast;
            }
            const uint32_t basketSlot = FindMechSlot(slot->robot, "BottomBasket");
            if (basketSlot < Control::MAX_MOTOR_SLOTS)
            {
                inputs.motorCommands[basketSlot].mode = Control::MotorControlMode::Voltage;
                inputs.motorCommands[basketSlot].demand = +6.0;
                inputs.motorCommands[basketSlot].neutralMode = Control::NeutralMode::Coast;
            }
            world.SetSlotDirectInputs(0, inputs);
            for (int i = 0; i < 40; ++i) world.Step(0.005);

            const glm::vec3 p0 = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                slot->robot.chassisEntity)->position;
            const Session::BallParams bp = MakeDefaultBallParams();
            // Spawn 6 balls in the basket feeding toward the funnel (-Z engine = -X NWU)
            for (int row = 0; row < 2; ++row)
            {
                for (int col = 0; col < 3; ++col)
                {
                    const float xOff = (col - 1) * 0.16f;
                    const float zOff = 0.04f + row * 0.16f;
                    world.SpawnFreeGamePiece(glm::vec3(p0.x + xOff, 0.27f, p0.z + zOff), glm::vec3(0.0f), bp);
                }
            }

            for (int step = 0; step < 300; ++step)
            {
                world.Step(0.005);
            }

            int escapedTop = 0;
            const auto& bi = world.GetJoltContext().GetBodyInterface();
            for (auto e : world.GetScene().GetEntities())
            {
                if (!world.GetScene().HasComponent<Interaction::Components::GamePieceComponent>(e)) continue;
                auto* rbc = world.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(e);
                if (!rbc || rbc->bodyID.IsInvalid()) continue;
                const JPH::RVec3 bpPos = bi.GetPosition(rbc->bodyID);
                if (bpPos.GetY() > 0.45) ++escapedTop;
            }
            std::cout << "     [FunnelRetention] escapedThroughFunnel=" << escapedTop << "/6\n";
            TEST_EXPECT_EQ(ctx, escapedTop, 0);
        };

        runFunnelRetention(-6.0);
        runFunnelRetention(0.0);

        // -----------------------------------------------------------------
        // 6. Drive / Hard-Brake / Spin Retention with Unpowered Intake (Coast)
        //    Verified on BOTH JoltLevel1 AND CustomSolverLevel3!
        // -----------------------------------------------------------------
        auto runDrivingIntakeRetention = [&](Physics::BallPhysicsMode mode)
        {
            const char* label = (mode == Physics::BallPhysicsMode::CustomSolverLevel3)
                ? "DriveBrakeSpinRetention_Level3" : "DriveBrakeSpinRetention_Level1";
            std::cout << "  -> " << label << "\n";

            Core::SimulationWorld world;
            TEST_EXPECT_TRUE(ctx, world.Initialize(true));
            world.SetBallPhysicsMode(mode);

            Core::RobotSlotConfig cfg;
            cfg.enabled = true;
            cfg.hasExplicitStartPose = true;
            cfg.startXM = -3.0;
            cfg.startYM = 0.0;
            cfg.startHeadingDeg = 0.0;
            cfg.enableTransports = false;

            std::string err;
            TEST_EXPECT_TRUE(ctx, world.AssembleRobotSlotFromData(
                0, loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), cfg, err));
            auto* slot = world.GetSlot(0);
            if (!slot) return;

            Control::SimInputs inputs;
            inputs.robotEnabled = true;
            SetSwerveNeutral(inputs, 0.0, false);
            // Unpowered intake in Coast mode (real-robot configuration)
            for (const char* mName : { "FrontIntake", "BackIntake", "BottomBasket", "Funnel" })
            {
                const uint32_t mSlot = FindMechSlot(slot->robot, mName);
                if (mSlot < Control::MAX_MOTOR_SLOTS)
                {
                    inputs.motorCommands[mSlot].mode = Control::MotorControlMode::Disabled;
                    inputs.motorCommands[mSlot].demand = 0.0;
                    inputs.motorCommands[mSlot].neutralMode = Control::NeutralMode::Coast;
                }
            }
            world.SetSlotDirectInputs(0, inputs);
            for (int i = 0; i < 20; ++i) world.Step(0.005);

            const glm::vec3 p0 = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                slot->robot.chassisEntity)->position;
            const Session::BallParams bp = MakeDefaultBallParams();
            constexpr int kExpectedBalls = 8;
            for (int row = 0; row < 2; ++row)
            {
                for (int col = 0; col < 4; ++col)
                {
                    const float xOff = (col - 1.5f) * 0.145f;
                    const float zOff = 0.05f + row * 0.155f;
                    world.SpawnFreeGamePiece(glm::vec3(p0.x + xOff, 0.27f, p0.z + zOff), glm::vec3(0.0f), bp);
                }
            }
            for (int i = 0; i < 40; ++i) world.Step(0.005);

            // Phase A: Accelerate hard forward (+8V) for 0.8s
            SetSwerveNeutral(inputs, 8.0, false);
            world.SetSlotDirectInputs(0, inputs);
            for (int i = 0; i < 160; ++i) world.Step(0.005);

            // Phase B: Hard reverse/brake (-8V) for 0.6s (throws balls forward toward intake!)
            SetSwerveNeutral(inputs, -8.0, false);
            world.SetSlotDirectInputs(0, inputs);
            for (int i = 0; i < 120; ++i) world.Step(0.005);

            // Phase C: Sharp turn / spin in place for 0.6s
            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
            {
                inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = (m < 2) ? 6.0 : -6.0;
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = 6.0;
            }
            world.SetSlotDirectInputs(0, inputs);
            for (int i = 0; i < 120; ++i) world.Step(0.005);

            auto* ctEnd = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                slot->robot.chassisEntity);
            int totalBalls = 0, insideBalls = 0;
            double minY = 0.0, minZ = 0.0, maxVz = 0.0;
            MeasureBalls(world, ctEnd->position, totalBalls, insideBalls, minY, minZ, maxVz);
            std::cout << "     [" << label << "] insideBalls=" << insideBalls << "/" << totalBalls
                      << " minY=" << minY << "\n";
            TEST_EXPECT_EQ(ctx, insideBalls, kExpectedBalls);
        };

        runDrivingIntakeRetention(Physics::BallPhysicsMode::JoltLevel1);
        runDrivingIntakeRetention(Physics::BallPhysicsMode::CustomSolverLevel3);

        // -----------------------------------------------------------------
        // 7. Ball Beaching (Level 1 & Level 3)
        // Verify that when balls are trapped underneath the robot belly pan,
        // floor-backed Hunt-Crossley compliance supports the chassis weight,
        // lifts the swerve wheels off the carpet (unloaded normalForce), and
        // beaches the robot so it cannot drive away freely.
        // -----------------------------------------------------------------
        auto runBallBeaching = [&](Physics::BallPhysicsMode mode)
        {
            const char* label = (mode == Physics::BallPhysicsMode::CustomSolverLevel3)
                ? "BallBeaching_Level3"
                : "BallBeaching_Level1";
            std::cout << "  -> " << label << "\n";

            Core::SimulationWorld world;
            TEST_EXPECT_TRUE(ctx, world.Initialize(true));
            world.SetBallPhysicsMode(mode);

            Core::RobotSlotConfig cfg;
            cfg.enabled = true;
            cfg.hasExplicitStartPose = true;
            cfg.startXM = -2.0;
            cfg.startYM = 0.0;
            cfg.startHeadingDeg = 0.0;
            cfg.enableTransports = false;

            std::string err;
            TEST_EXPECT_TRUE(ctx, world.AssembleRobotSlotFromData(
                0, loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(), cfg, err));
            auto* slot = world.GetSlot(0);
            if (!slot) return;

            Control::SimInputs inputs;
            inputs.robotEnabled = true;
            SetSwerveNeutral(inputs, 0.0, false);
            world.SetSlotDirectInputs(0, inputs);
            for (int i = 0; i < 10; ++i) world.Step(0.005);

            // Lift chassis onto 4 balls underneath the belly pan (simulating driving off the bump onto balls)
            auto* ct0 = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                slot->robot.chassisEntity);
            auto* chassisRb = world.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(
                slot->robot.chassisEntity);
            TEST_EXPECT_TRUE(ctx, ct0 != nullptr && chassisRb != nullptr && !chassisRb->bodyID.IsInvalid());
            const glm::vec3 p0 = ct0->position;

            auto& bi = world.GetJoltContext().GetBodyInterface();
            bi.SetPositionAndRotation(
                chassisRb->bodyID,
                JPH::RVec3(p0.x, p0.y + 0.115f, p0.z),
                JPH::Quat::sIdentity(),
                JPH::EActivation::Activate);
            bi.SetLinearAndAngularVelocity(chassisRb->bodyID, JPH::Vec3::sZero(), JPH::Vec3::sZero());

            const Session::BallParams bp = MakeDefaultBallParams();
            for (int ix = 0; ix < 2; ++ix)
            {
                for (int iz = 0; iz < 2; ++iz)
                {
                    const float xOff = (ix == 0) ? -0.22f : 0.22f;
                    const float zOff = (iz == 0) ? -0.22f : 0.22f;
                    world.SpawnFreeGamePiece(
                        glm::vec3(p0.x + xOff, 0.0762f + 0.001f, p0.z + zOff),
                        glm::vec3(0.0f), bp);
                }
            }

            // Let the robot settle onto the 4 balls for 0.8s
            for (int i = 0; i < 160; ++i) world.Step(0.005);

            auto* ctSettled = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                slot->robot.chassisEntity);
            const double settledY = ctSettled->position.y;
            const double settledZ = ctSettled->position.z;
            double totalNormalN = 0.0;
            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
            {
                totalNormalN += slot->robot.swerveSystem->GetModel()->GetModule(m).GetState().contactState.normalForce;
            }

            // Attempt to drive forward at +8V for 0.6s while beached
            SetSwerveNeutral(inputs, 8.0, false);
            world.SetSlotDirectInputs(0, inputs);
            for (int i = 0; i < 120; ++i) world.Step(0.005);

            auto* ctEnd = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(
                slot->robot.chassisEntity);
            const double endY = ctEnd->position.y;
            const double travelZ = std::abs(ctEnd->position.z - settledZ);
            std::cout << "     [" << label << "] settledY=" << settledY
                      << " endY=" << endY
                      << " totalWheelNormalN=" << totalNormalN
                      << " travelZ=" << travelZ << "\n";

            TEST_EXPECT_TRUE(ctx, settledY > 0.045);
            TEST_EXPECT_TRUE(ctx, totalNormalN < 1.0);
            TEST_EXPECT_TRUE(ctx, endY > 0.045);
            TEST_EXPECT_TRUE(ctx, travelZ < 0.25);
        };

        runBallBeaching(Physics::BallPhysicsMode::JoltLevel1);
        runBallBeaching(Physics::BallPhysicsMode::CustomSolverLevel3);

        std::cout << "[PASS] BallChassisContactTest\n";
    }
}
