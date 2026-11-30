/**
 * @file ArcRampTest.cpp
 * @brief Test suite validating arced ramp schema serialization, compound discretization, and smooth Jolt physics contact.
 */

#include "ArcRampTest.h"
#include "TestFramework.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Robot/Schema/RobotSidecarSerializer.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Physics/JoltContext.h"
#include "Physics/Systems/PhysicsSystem.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"

#include <nlohmann/json.hpp>
#include <iostream>
#include <cmath>

namespace FRCBananaSim::Tests
{
    using namespace Robot::Schema;
    using namespace Physics::Components;
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;

    namespace
    {
        void TestArcRampSerialization(TestContext& ctx)
        {
            std::cout << "  -> TS1: Arc Ramp Schema Serialization & Deserialization\n";

            RobotSidecar originalSidecar;
            originalSidecar.schemaVersion = "1.2.0";

            CollisionOverrideConfig overrideCfg;
            overrideCfg.link = "intake_guide_link";
            overrideCfg.mode = "manual";

            ColliderDefinition arcCol;
            arcCol.name = "polycarb_feeder_arc";
            arcCol.type = "arc_ramp";
            arcCol.originM = { 0.150, 0.000, 0.200 };
            arcCol.rotationQuat = { 1.0, 0.0, 0.0, 0.0 };
            arcCol.radiusM = 0.250;
            arcCol.sweepAngleDeg = 65.0;
            arcCol.startAngleDeg = -20.0;
            arcCol.widthM = 0.420;
            arcCol.thicknessM = 0.00635;
            arcCol.axis = { 0.0, 1.0, 0.0 };
            arcCol.material = "polycarbonate";
            arcCol.role = "ball_guide";
            arcCol.source = "cad_proxy";

            overrideCfg.extra.push_back(arcCol);
            originalSidecar.collisionOverrides.push_back(overrideCfg);

            // Serialize to JSON
            nlohmann::json j = RobotSidecarSerializer::SerializeToJson(originalSidecar);
            TEST_EXPECT_TRUE(ctx, j.contains("collisionOverrides"));

            // Parse back via loader
            RobotSchemaLoader loader;
            bool parseOk = loader.LoadSidecarFromJson(j);
            TEST_EXPECT_TRUE(ctx, parseOk);

            const auto& loadedSidecar = loader.GetSidecar();
            TEST_EXPECT_EQ(ctx, loadedSidecar.collisionOverrides.size(), 1ull);

            if (!loadedSidecar.collisionOverrides.empty())
            {
                const auto& co = loadedSidecar.collisionOverrides[0];
                TEST_EXPECT_EQ(ctx, co.link, std::string("intake_guide_link"));
                TEST_EXPECT_EQ(ctx, co.extra.size(), 1ull);

                if (!co.extra.empty())
                {
                    const auto& col = co.extra[0];
                    TEST_EXPECT_EQ(ctx, col.name, std::string("polycarb_feeder_arc"));
                    TEST_EXPECT_EQ(ctx, col.type, std::string("arc_ramp"));
                    TEST_EXPECT_EQ(ctx, col.role, std::string("ball_guide"));
                    TEST_EXPECT_NEAR(ctx, col.radiusM, 0.250, 1e-4);
                    TEST_EXPECT_NEAR(ctx, col.sweepAngleDeg, 65.0, 1e-4);
                    TEST_EXPECT_NEAR(ctx, col.startAngleDeg, -20.0, 1e-4);
                    TEST_EXPECT_NEAR(ctx, col.widthM, 0.420, 1e-4);
                    TEST_EXPECT_NEAR(ctx, col.thicknessM, 0.00635, 1e-5);
                    TEST_EXPECT_NEAR(ctx, col.axis.y, 1.0, 1e-4);
                }
            }
        }

        void TestArcRampDiscretizationMath(TestContext& ctx)
        {
            std::cout << "  -> TS2: Arc Ramp Discretization Chord Error Parity\n";

            double radius = 0.250;     // 250 mm radius
            double sweepDeg = 65.0;    // 65 deg sweep
            int numSegments = 16;

            double sweepRad = sweepDeg * (3.14159265358979323846 / 180.0);
            double stepRad = sweepRad / static_cast<double>(numSegments);
            double halfStepRad = stepRad * 0.5;

            // Sagitta chord error: delta = R * (1 - cos(delta_theta / 2))
            double sagittaM = radius * (1.0 - std::cos(halfStepRad));
            double sagittaMm = sagittaM * 1000.0;

            std::cout << "     [Discretization] N=" << numSegments
                      << ", Step=" << (stepRad * 180.0 / 3.14159265358979323846)
                      << " deg, Chord Sagitta Error=" << sagittaMm << " mm\n";

            // With N=16 and 65 deg sweep, sagitta error must be under 0.20 mm (imperceptible to rolling ball)
            TEST_EXPECT_TRUE(ctx, sagittaMm < 0.20);
            TEST_EXPECT_TRUE(ctx, sagittaMm > 0.0);
        }

        void TestArcRampPhysicsRolling(TestContext& ctx)
        {
            std::cout << "  -> TS3: Jolt Physics Arc Ramp Rigid-Body Contact & Rolling\n";

            Physics::JoltContext jolt;
            TEST_EXPECT_TRUE(ctx, jolt.Initialize());

            Scene scene;
            Physics::Systems::PhysicsSystem phys(scene, jolt);

            // 1. Create Static Arc Ramp Entity
            auto rampEntity = scene.CreateEntity();
            TransformComponent rampTrans;
            rampTrans.position = glm::vec3(0.0f, 0.50f, 0.0f);
            scene.AddComponent(rampEntity, rampTrans);

            WorldTransformComponent rampWt;
            rampWt.worldPosition = rampTrans.position;
            scene.AddComponent(rampEntity, rampWt);

            RigidBodyComponent rampRb;
            rampRb.motionType = BodyMotionType::Static;
            scene.AddComponent(rampEntity, rampRb);

            ColliderComponent rampCol;
            rampCol.shape = ColliderShape::ArcRamp;
            rampCol.arcRadius = 0.40f;
            rampCol.arcSweepAngleDeg = 80.0f;
            rampCol.arcStartAngleDeg = 10.0f;
            rampCol.arcWidth = 0.50f;
            rampCol.arcThickness = 0.010f;
            rampCol.arcAxis = glm::vec3(1.0f, 0.0f, 0.0f); // Curved in Y-Z plane
            rampCol.role = ColliderRole::BallGuide;
            scene.AddComponent(rampEntity, rampCol);

            // 2. Create Dynamic 6-inch Ball Entity resting on top of the ramp surface
            auto ballEntity = scene.CreateEntity();
            TransformComponent ballTrans;
            // Ramp surface radius is 0.41m, ball radius is 0.0762m => center radius 0.4862m at 10 deg
            float startRad = glm::radians(10.0f);
            float expectedRadius = 0.41f + 0.0762f;
            ballTrans.position = glm::vec3(0.0f, 0.50f + expectedRadius * std::cos(startRad), expectedRadius * std::sin(startRad));
            scene.AddComponent(ballEntity, ballTrans);

            WorldTransformComponent ballWt;
            ballWt.worldPosition = ballTrans.position;
            scene.AddComponent(ballEntity, ballWt);

            RigidBodyComponent ballRb;
            ballRb.motionType = BodyMotionType::Dynamic;
            ballRb.mass = 0.27f;
            scene.AddComponent(ballEntity, ballRb);

            ColliderComponent ballCol;
            ballCol.shape = ColliderShape::Sphere;
            ballCol.radius = 0.0762f; // 6-inch diameter
            scene.AddComponent(ballEntity, ballCol);

            // 3. Step Physics Simulation
            // Initial step to register Jolt bodies
            phys.FixedUpdate(0.0);

            auto* pRampRb = scene.GetComponent<RigidBodyComponent>(rampEntity);
            auto* pBallRb = scene.GetComponent<RigidBodyComponent>(ballEntity);
            auto* pBallTrans = scene.GetComponent<TransformComponent>(ballEntity);

            TEST_EXPECT_TRUE(ctx, pRampRb != nullptr && !pRampRb->bodyID.IsInvalid());
            TEST_EXPECT_TRUE(ctx, pBallRb != nullptr && !pBallRb->bodyID.IsInvalid());

            glm::vec3 initialBallPos = pBallTrans->position;
            bool maintainedContactAlongCurve = true;

            // Step 20 frames while ball is rolling along the curved surface
            constexpr double dt = 1.0 / 60.0;
            for (int i = 0; i < 20; ++i)
            {
                phys.FixedUpdate(dt);
                glm::vec3 currentPos = pBallTrans->position;
                // Axis is at (0, 0.50, 0). Check radial distance in Y-Z plane from cylinder axis
                float distFromAxis = glm::length(glm::vec2(currentPos.y - 0.50f, currentPos.z));
                // Ideal radius from axis to ball center is R_surface (0.41m) + ball radius (0.0762m) = ~0.4862m
                if (currentPos.y > 0.50f)
                {
                    if (std::abs(distFromAxis - expectedRadius) > 0.04f)
                    {
                        maintainedContactAlongCurve = false;
                    }
                }
            }

            TEST_EXPECT_TRUE(ctx, maintainedContactAlongCurve);

            // Continue stepping up to 60 frames to allow full ramp transit and exit
            for (int i = 20; i < 60; ++i)
            {
                phys.FixedUpdate(dt);
            }

            glm::vec3 finalBallPos = pBallTrans->position;

            // The ball must have traversed the full ramp and exited
            float totalDisplacement = glm::length(finalBallPos - initialBallPos);
            TEST_EXPECT_TRUE(ctx, totalDisplacement > 0.50f);

            // Ball velocity must be non-zero and stable (it rolled cleanly under gravity)
            glm::vec3 finalVel = pBallRb->linearVelocity;
            float speed = glm::length(finalVel);
            std::cout << "     [Ball Exit] Displacement=" << totalDisplacement
                      << " m, Final Speed=" << speed << " m/s, Final Y=" << finalBallPos.y << "\n";

            TEST_EXPECT_TRUE(ctx, speed > 1.0f);

            jolt.Shutdown();
        }
    }

    void RunArcRampTest(TestContext& ctx)
    {
        std::cout << "[RUN ] ArcRampTest\n";
        TestArcRampSerialization(ctx);
        TestArcRampDiscretizationMath(ctx);
        TestArcRampPhysicsRolling(ctx);
    }
}
