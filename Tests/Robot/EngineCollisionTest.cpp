/**
 * @file EngineCollisionTest.cpp
 * @brief Implementation of Block 6.5 Phase P2 engine collision capability tests.
 */

#include "Robot/EngineCollisionTest.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Physics/JoltContext.h"
#include "Physics/PhysicsConfig.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Systems/PhysicsSystem.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Schema/RobotSidecarSerializer.h"

#include <iostream>
#include <cmath>

namespace FRCBananaSim::Tests
{
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;
    using namespace Physics;
    using namespace Physics::Components;
    using namespace Physics::Systems;
    using namespace Robot::Schema;

    void RunEngineCollisionTest(TestContext& ctx)
    {
        std::cout << "[RUN ] EngineCollisionTest (Block 6.5 Phase P2 Capabilities)\n";

        // =============================================================
        // EC1: ConvexHull shape creation, compound hull settings & dynamics
        // =============================================================
        {
            std::cout << "  -> EC1: ConvexHull shape creation & Jolt dynamics\n";

            JoltContext jolt;
            jolt.Initialize();

            Scene scene;
            PhysicsSystem physics(scene, jolt);

            Entity entity = scene.CreateEntity();

            TransformComponent transform;
            transform.position = glm::vec3(0.0f, 2.0f, 0.0f);
            scene.AddComponent(entity, transform);

            RigidBodyComponent rb;
            rb.motionType = BodyMotionType::Dynamic;
            rb.mass = 5.0f;
            rb.gravityFactor = 1.0f;
            scene.AddComponent(entity, rb);

            ColliderComponent collider;
            collider.shape = ColliderShape::ConvexHull;
            collider.roleFlags = ColliderRoleFlags::Structure;
            // 8 points defining a 0.2m x 0.2m x 0.2m cube centered at local origin
            float h = 0.1f;
            collider.hullPoints = {
                { -h, -h, -h }, {  h, -h, -h }, {  h,  h, -h }, { -h,  h, -h },
                { -h, -h,  h }, {  h, -h,  h }, {  h,  h,  h }, { -h,  h,  h }
            };
            scene.AddComponent(entity, collider);

            // Step 1 tick to create Jolt body
            constexpr double dt = PhysicsConfig::fixedDeltaTime; // 5 ms
            physics.RegisterOwnedEntities(scene.GetEntities());
            physics.FixedUpdate(dt);

            auto* rbCreated = scene.GetComponent<RigidBodyComponent>(entity);
            TEST_EXPECT_TRUE(ctx, rbCreated != nullptr);
            TEST_EXPECT_TRUE(ctx, rbCreated->isCreated);
            TEST_EXPECT_FALSE(ctx, rbCreated->bodyID.IsInvalid());

            // Verify body is dynamic in Jolt
            JPH::BodyInterface& bi = jolt.GetBodyInterface();
            TEST_EXPECT_EQ(ctx, static_cast<int>(bi.GetMotionType(rbCreated->bodyID)), static_cast<int>(JPH::EMotionType::Dynamic));

            // Step 20 ticks (100 ms total) under gravity
            for (int i = 0; i < 20; ++i)
            {
                physics.RegisterOwnedEntities(scene.GetEntities());
                physics.FixedUpdate(dt);
            }

            auto* tfFinal = scene.GetComponent<TransformComponent>(entity);
            TEST_EXPECT_TRUE(ctx, tfFinal != nullptr);
            // Height should have fallen: y = 2.0 - 0.5 * 9.80665 * (0.105)^2 approx 1.946m
            TEST_EXPECT_TRUE(ctx, tfFinal->position.y < 1.97f);
            TEST_EXPECT_TRUE(ctx, tfFinal->position.y > 1.90f);
            TEST_EXPECT_NEAR(ctx, tfFinal->position.x, 0.0f, 1e-4f);
            TEST_EXPECT_NEAR(ctx, tfFinal->position.z, 0.0f, 1e-4f);
        }

        // =============================================================
        // EC2: ObjectLayers::GamePiece collision filtering vs floor
        // =============================================================
        {
            std::cout << "  -> EC2: ObjectLayers::GamePiece collision filtering\n";

            JoltContext jolt;
            jolt.Initialize();

            Scene scene;
            PhysicsSystem physics(scene, jolt);

            // 1. Static Floor (NonMoving layer)
            Entity floor = scene.CreateEntity();
            TransformComponent floorTf;
            floorTf.position = glm::vec3(0.0f, -0.05f, 0.0f);
            scene.AddComponent(floor, floorTf);

            RigidBodyComponent floorRb;
            floorRb.motionType = BodyMotionType::Static;
            scene.AddComponent(floor, floorRb);

            ColliderComponent floorCol;
            floorCol.shape = ColliderShape::Box;
            floorCol.boxHalfExtents = glm::vec3(10.0f, 0.05f, 10.0f);
            scene.AddComponent(floor, floorCol);

            // 2. Dynamic GamePiece (GamePiece layer)
            Entity ball = scene.CreateEntity();
            TransformComponent ballTf;
            ballTf.position = glm::vec3(0.0f, 1.0f, 0.0f);
            scene.AddComponent(ball, ballTf);

            RigidBodyComponent ballRb;
            ballRb.motionType = BodyMotionType::Dynamic;
            ballRb.mass = 0.235f;
            ballRb.gravityFactor = 1.0f;
            ballRb.restitution = 0.2f;
            ballRb.friction = 0.6f;
            scene.AddComponent(ball, ballRb);

            ColliderComponent ballCol;
            ballCol.shape = ColliderShape::Sphere;
            ballCol.radius = 0.0762f; // 6-inch diameter
            scene.AddComponent(ball, ballCol);

            Interaction::Components::GamePieceComponent gp;
            scene.AddComponent(ball, gp);

            constexpr double dt = PhysicsConfig::fixedDeltaTime;
            physics.RegisterOwnedEntities(scene.GetEntities());
            physics.FixedUpdate(dt);

            auto* ballRbCreated = scene.GetComponent<RigidBodyComponent>(ball);
            TEST_EXPECT_TRUE(ctx, ballRbCreated->isCreated);

            // Verify Jolt assigned ObjectLayers::GamePiece
            JPH::BodyInterface& bi = jolt.GetBodyInterface();
            TEST_EXPECT_EQ(ctx, static_cast<int>(bi.GetObjectLayer(ballRbCreated->bodyID)), static_cast<int>(ObjectLayers::GamePiece));

            // Step 120 ticks (600 ms) - ball falls and lands on the floor (surface at y = 0.0)
            for (int i = 0; i < 120; ++i)
            {
                physics.RegisterOwnedEntities(scene.GetEntities());
                physics.FixedUpdate(dt);
            }

            auto* finalBallTf = scene.GetComponent<TransformComponent>(ball);
            // Center of sphere should rest at radius above ground: y = 0.0762m
            TEST_EXPECT_NEAR(ctx, finalBallTf->position.y, 0.0762f, 0.02f);
            TEST_EXPECT_TRUE(ctx, finalBallTf->position.y > 0.05f); // Did not penetrate through floor
        }

        // =============================================================
        // EC3: Sub-shape role contact validation (Structure vs IgnoreBall)
        // =============================================================
        {
            std::cout << "  -> EC3: Sub-shape role contact validation (Structure vs IgnoreBall)\n";

            JoltContext jolt;
            jolt.Initialize();

            Scene scene;
            PhysicsSystem physics(scene, jolt);

            // Static compound obstacle with two sub-colliders:
            // Sub-collider 0: At z = 0.0, role = Structure (should bounce the ball)
            // Sub-collider 1: At z = 3.0, role = IgnoreBall (should let the ball pass through)
            Entity obstacle = scene.CreateEntity();
            TransformComponent obstTf;
            obstTf.position = glm::vec3(0.0f, 0.5f, 0.0f);
            scene.AddComponent(obstacle, obstTf);

            RigidBodyComponent obstRb;
            obstRb.motionType = BodyMotionType::Static;
            scene.AddComponent(obstacle, obstRb);

            ColliderComponent obstCol;
            obstCol.shape = ColliderShape::Box;
            obstCol.boxHalfExtents = glm::vec3(0.1f, 0.5f, 0.5f);
            obstCol.localOffset = glm::vec3(0.0f, 0.0f, 0.0f);
            obstCol.roleFlags = ColliderRoleFlags::Structure;

            ColliderPrimitive ignoreSub;
            ignoreSub.shape = ColliderShape::Box;
            ignoreSub.boxHalfExtents = glm::vec3(0.1f, 0.5f, 0.5f);
            ignoreSub.localOffset = glm::vec3(0.0f, 0.0f, 3.0f);
            ignoreSub.roleFlags = ColliderRoleFlags::IgnoreBall;
            obstCol.subColliders.push_back(ignoreSub);

            scene.AddComponent(obstacle, obstCol);

            // Ball A aimed at Structure obstacle (z = 0)
            Entity ballA = scene.CreateEntity();
            TransformComponent tfA;
            tfA.position = glm::vec3(-1.0f, 0.5f, 0.0f);
            scene.AddComponent(ballA, tfA);

            RigidBodyComponent rbA;
            rbA.motionType = BodyMotionType::Dynamic;
            rbA.mass = 0.235f;
            rbA.gravityFactor = 0.0f; // Zero gravity to isolate horizontal trajectory
            rbA.linearVelocity = glm::vec3(5.0f, 0.0f, 0.0f);
            scene.AddComponent(ballA, rbA);

            ColliderComponent colA;
            colA.shape = ColliderShape::Sphere;
            colA.radius = 0.0762f;
            scene.AddComponent(ballA, colA);

            Interaction::Components::GamePieceComponent gpA;
            scene.AddComponent(ballA, gpA);

            // Ball B aimed at IgnoreBall obstacle (z = 3.0)
            Entity ballB = scene.CreateEntity();
            TransformComponent tfB;
            tfB.position = glm::vec3(-1.0f, 0.5f, 3.0f);
            scene.AddComponent(ballB, tfB);

            RigidBodyComponent rbB;
            rbB.motionType = BodyMotionType::Dynamic;
            rbB.mass = 0.235f;
            rbB.gravityFactor = 0.0f;
            rbB.linearVelocity = glm::vec3(5.0f, 0.0f, 0.0f);
            scene.AddComponent(ballB, rbB);

            ColliderComponent colB;
            colB.shape = ColliderShape::Sphere;
            colB.radius = 0.0762f;
            scene.AddComponent(ballB, colB);

            Interaction::Components::GamePieceComponent gpB;
            scene.AddComponent(ballB, gpB);

            // Step 1 tick to initialize bodies
            constexpr double dt = PhysicsConfig::fixedDeltaTime;
            physics.RegisterOwnedEntities(scene.GetEntities());
            physics.FixedUpdate(dt);

            // Step 80 ticks (400 ms)
            for (int i = 0; i < 80; ++i)
            {
                physics.RegisterOwnedEntities(scene.GetEntities());
                physics.FixedUpdate(dt);
            }

            auto* resA = scene.GetComponent<TransformComponent>(ballA);
            auto* resRbA = scene.GetComponent<RigidBodyComponent>(ballA);
            auto* resB = scene.GetComponent<TransformComponent>(ballB);
            auto* resRbB = scene.GetComponent<RigidBodyComponent>(ballB);

            // Ball A collided with Structure obstacle at x = -0.1 and bounced back
            TEST_EXPECT_TRUE(ctx, resA->position.x < 0.0f);
            TEST_EXPECT_TRUE(ctx, resRbA->linearVelocity.x < 0.0f);

            // Ball B ignored the IgnoreBall obstacle and sailed cleanly through to +x
            TEST_EXPECT_TRUE(ctx, resB->position.x > 0.5f);
            TEST_EXPECT_TRUE(ctx, resRbB->linearVelocity.x > 4.0f);
        }

        // =============================================================
        // EC4: Schema v1.1 Manifest & Sidecar Round-Trip
        // =============================================================
        {
            std::cout << "  -> EC4: Schema v1.1 Manifest & Sidecar Round-Trip\n";

            const std::string manifestJson = R"({
  "schemaVersion": "1.1.0",
  "robotName": "TestSchema11Robot",
  "units": "SI",
  "coordinateSystem": "NWU",
  "massSummary": { "totalMass_kg": 25.0, "centerOfMass_m": [0.0, 0.0, 0.2] },
  "links": [
    {
      "name": "base_link",
      "isRoot": true,
      "mass_kg": 20.0,
      "centerOfMass_m": [0.0, 0.0, 0.15],
      "inertiaTensor_kgm2": { "ixx": 1.0, "iyy": 1.0, "izz": 1.5, "ixy": 0.0, "ixz": 0.0, "iyz": 0.0 },
      "material": "aluminum_6061",
      "bodies": [
        {
          "name": "ChassisBody:1",
          "occurrence": "chassis:1",
          "material": "aluminum_6061",
          "mass_kg": 15.0,
          "aabb_m": [[-0.4, -0.4, 0.0], [0.4, 0.4, 0.2]],
          "meshNode": "base_link/ChassisBody_1",
          "isProxy": false
        }
      ],
      "collisionGeometry": [
        {
          "name": "COL_RampHull",
          "type": "convex_hull",
          "roles": ["ball_guide"],
          "source": "cad_proxy",
          "material": "polycarbonate",
          "points_m": [
            [-0.1, -0.1, 0.0], [0.1, -0.1, 0.0], [0.1, 0.1, 0.0], [-0.1, 0.1, 0.0],
            [-0.1, -0.1, 0.2], [0.1, -0.1, 0.2], [0.1, 0.1, 0.2], [-0.1, 0.1, 0.2]
          ]
        }
      ]
    }
  ],
  "joints": []
})";

            const std::string sidecarJson = R"({
  "schemaVersion": "1.1.0",
  "targetManifest": "manifest.json",
  "electrical": { "openCircuitVoltage_V": 12.6, "internalResistance_Ohm": 0.02 },
  "swerve": { "chassisLink": "base_link", "modules": [] },
  "mechanisms": [],
  "couplings": [],
  "sensors": [],
  "bumpers": { "enabled": false },
  "rollers": [
    {
      "name": "IntakeRoller",
      "link": "base_link",
      "mechanism": "Intake",
      "axisLocal": [0.0, 1.0, 0.0],
      "centerLocal_m": [0.3, 0.0, 0.1],
      "radius_m": 0.0508,
      "length_m": 0.45,
      "surface": "silicone_green",
      "rigid": false,
      "complianceK": 25000.0
    }
  ],
  "collisionOverrides": [
    {
      "link": "base_link",
      "mode": "auto_hulls",
      "excludeBodies": ["ExcludeMe"],
      "extra": [
        {
          "name": "ExtraBox",
          "type": "box",
          "roles": ["ignore_ball"],
          "dimensions_m": [0.1, 0.1, 0.1],
          "origin_m": [0.0, 0.0, 0.5]
        }
      ]
    }
  ],
  "ballPath": {
    "pieceSpec": "Ball6Inch",
    "waypoints_m": [
      [0.0, 0.0, 0.0],
      [0.0, 0.0, 0.3],
      [0.0, 0.0, 0.6]
    ],
    "expectedBeamBreaks": ["intake_beam_break", "shooter_beam_break"],
    "exitMechanism": "Flywheel"
  }
})";

            const std::string materialsJson = R"({
  "materials": {
    "aluminum_6061": { "density_kg_m3": 2700.0, "staticFriction": 0.6, "dynamicFriction": 0.5, "restitution": 0.1 },
    "polycarbonate": { "density_kg_m3": 1200.0, "staticFriction": 0.3, "dynamicFriction": 0.25, "restitution": 0.15 }
  }
})";

            RobotSchemaLoader loader;
            bool loadOk = loader.LoadRobotFromStrings(manifestJson, sidecarJson, materialsJson);
            TEST_EXPECT_TRUE(ctx, loadOk);

            const auto& manifest = loader.GetManifest();
            TEST_EXPECT_EQ(ctx, manifest.schemaVersion, "1.1.0");
            TEST_EXPECT_EQ(ctx, manifest.links.size(), 1ull);

            const auto& link = manifest.links[0];
            TEST_EXPECT_EQ(ctx, link.bodies.size(), 1ull);
            TEST_EXPECT_EQ(ctx, link.bodies[0].name, "ChassisBody:1");
            TEST_EXPECT_EQ(ctx, link.bodies[0].meshNode, "base_link/ChassisBody_1");

            TEST_EXPECT_EQ(ctx, link.colliders.size(), 1ull);
            TEST_EXPECT_EQ(ctx, link.colliders[0].name, "COL_RampHull");
            TEST_EXPECT_EQ(ctx, link.colliders[0].type, "convex_hull");
            TEST_EXPECT_TRUE(ctx, link.colliders[0].HasRoleFlag("ball_guide"));
            TEST_EXPECT_EQ(ctx, link.colliders[0].source, "cad_proxy");
            TEST_EXPECT_EQ(ctx, link.colliders[0].pointsM.size(), 8ull);

            const auto& sidecar = loader.GetSidecar();
            TEST_EXPECT_EQ(ctx, sidecar.schemaVersion, "1.1.0");
            TEST_EXPECT_EQ(ctx, sidecar.rollers.size(), 1ull);
            TEST_EXPECT_EQ(ctx, sidecar.rollers[0].name, "IntakeRoller");
            TEST_EXPECT_NEAR(ctx, sidecar.rollers[0].radiusM, 0.0508, 1e-4);

            TEST_EXPECT_EQ(ctx, sidecar.collisionOverrides.size(), 1ull);
            TEST_EXPECT_EQ(ctx, sidecar.collisionOverrides[0].link, "base_link");
            TEST_EXPECT_EQ(ctx, sidecar.collisionOverrides[0].extra.size(), 1ull);
            TEST_EXPECT_TRUE(ctx, sidecar.collisionOverrides[0].extra[0].HasRoleFlag("ignore_ball"));

            TEST_EXPECT_EQ(ctx, sidecar.ballPath.pieceSpec, "Ball6Inch");
            TEST_EXPECT_EQ(ctx, sidecar.ballPath.waypointsM.size(), 3ull);
            TEST_EXPECT_EQ(ctx, sidecar.ballPath.expectedBeamBreaks.size(), 2ull);

            // Verify serialization roundtrip
            nlohmann::json serializedSidecar = RobotSidecarSerializer::SerializeToJson(sidecar);
            TEST_EXPECT_TRUE(ctx, serializedSidecar.contains("rollers"));
            TEST_EXPECT_TRUE(ctx, serializedSidecar.contains("collisionOverrides"));
            TEST_EXPECT_TRUE(ctx, serializedSidecar.contains("ballPath"));
            TEST_EXPECT_EQ(ctx, serializedSidecar["rollers"].size(), 1ull);
            TEST_EXPECT_EQ(ctx, serializedSidecar["rollers"][0]["name"], "IntakeRoller");
            TEST_EXPECT_EQ(ctx, serializedSidecar["ballPath"]["pieceSpec"], "Ball6Inch");
            TEST_EXPECT_EQ(ctx, serializedSidecar["ballPath"]["waypoints_m"].size(), 3ull);
        }

        // =============================================================
        // EC5: Sub-shape ignore_ground clips static ground while hitting GamePiece
        // =============================================================
        {
            std::cout << "  -> EC5: Sub-shape ignore_ground filtering\n";

            JoltContext jolt;
            jolt.Initialize();

            Scene scene;
            PhysicsSystem physics(scene, jolt);

            // Thin static floor slab occupying y in [-0.05, 0.0]
            Entity floor = scene.CreateEntity();
            TransformComponent floorTf;
            floorTf.position = glm::vec3(0.0f, -0.025f, 0.0f);
            scene.AddComponent(floor, floorTf);

            RigidBodyComponent floorRb;
            floorRb.motionType = BodyMotionType::Static;
            scene.AddComponent(floor, floorRb);

            ColliderComponent floorCol;
            floorCol.shape = ColliderShape::Box;
            floorCol.boxHalfExtents = glm::vec3(10.0f, 0.025f, 10.0f);
            floorCol.isGround = true;
            scene.AddComponent(floor, floorCol);

            // Compound Moving body:
            // - Primary chassis box: halfHeight = 0.1 at localOffset y = 0, no IgnoreGround flag (rests at robot.y = 0.1)
            // - Hanging plate: halfHeight = 0.15 at localOffset y = -0.25, roleFlags = BallGuide|IgnoreGround
            //   (when robot.y = 0.1, plate spans y in [-0.30, 0.0], clipping cleanly through floor y in [-0.05, 0.0])
            Entity robot = scene.CreateEntity();
            TransformComponent robotTf;
            robotTf.position = glm::vec3(0.0f, 0.6f, 0.0f);
            scene.AddComponent(robot, robotTf);

            RigidBodyComponent robotRb;
            robotRb.motionType = BodyMotionType::Dynamic;
            robotRb.mass = 20.0f;
            scene.AddComponent(robot, robotRb);

            ColliderComponent robotCol;
            robotCol.shape = ColliderShape::Box;
            robotCol.boxHalfExtents = glm::vec3(0.3f, 0.1f, 0.3f);
            robotCol.roleFlags = ColliderRoleFlags::Structure;

            ColliderPrimitive hangingPlate;
            hangingPlate.shape = ColliderShape::Box;
            hangingPlate.boxHalfExtents = glm::vec3(0.1f, 0.15f, 0.3f);
            hangingPlate.localOffset = glm::vec3(0.0f, -0.25f, 0.0f);
            hangingPlate.roleFlags = ColliderRoleFlags::BallGuide | ColliderRoleFlags::IgnoreGround;
            robotCol.subColliders.push_back(hangingPlate);
            scene.AddComponent(robot, robotCol);

            // Ball flying horizontally at y = -0.20 (clear below floor slab, hits hangingPlate after robot settles)
            Entity ball = scene.CreateEntity();
            TransformComponent ballTf;
            ballTf.position = glm::vec3(-1.8f, -0.20f, 0.0f);
            scene.AddComponent(ball, ballTf);

            RigidBodyComponent ballRb;
            ballRb.motionType = BodyMotionType::Dynamic;
            ballRb.mass = 0.235f;
            ballRb.gravityFactor = 0.0f;
            ballRb.linearVelocity = glm::vec3(4.0f, 0.0f, 0.0f);
            scene.AddComponent(ball, ballRb);

            ColliderComponent ballCol;
            ballCol.shape = ColliderShape::Sphere;
            ballCol.radius = 0.0762f;
            scene.AddComponent(ball, ballCol);

            Interaction::Components::GamePieceComponent gp;
            scene.AddComponent(ball, gp);

            constexpr double dt = PhysicsConfig::fixedDeltaTime;
            for (int i = 0; i < 120; ++i)
            {
                physics.RegisterOwnedEntities(scene.GetEntities());
                physics.FixedUpdate(dt);
            }

            auto* finalRobotTf = scene.GetComponent<TransformComponent>(robot);
            auto* finalBallRb = scene.GetComponent<RigidBodyComponent>(ball);

            // Chassis landed on floor at y ~ 0.1 instead of being propped up at y ~ 0.5 by the hanging plate
            TEST_EXPECT_TRUE(ctx, finalRobotTf->position.y < 0.15f);
            TEST_EXPECT_TRUE(ctx, finalRobotTf->position.y > 0.05f);

            // Hanging plate still collided with the GamePiece even with IgnoreGround flag
            TEST_EXPECT_TRUE(ctx, finalBallRb->linearVelocity.x < 0.0f);
        }

        // =============================================================
        // EC6: Combinable roleFlags (BallGuide|Structure|IgnoreGround vs Structure|IgnoreBall)
        // =============================================================
        {
            std::cout << "  -> EC6: Combinable roleFlags filtering\n";

            JoltContext jolt;
            jolt.Initialize();

            Scene scene;
            PhysicsSystem physics(scene, jolt);

            // Thin static floor slab occupying y in [-0.05, 0.0]
            Entity floor = scene.CreateEntity();
            TransformComponent floorTf;
            floorTf.position = glm::vec3(0.0f, -0.025f, 0.0f);
            scene.AddComponent(floor, floorTf);
            RigidBodyComponent floorRb;
            floorRb.motionType = BodyMotionType::Static;
            scene.AddComponent(floor, floorRb);
            ColliderComponent floorCol;
            floorCol.shape = ColliderShape::Box;
            floorCol.boxHalfExtents = glm::vec3(10.0f, 0.025f, 10.0f);
            floorCol.isGround = true;
            scene.AddComponent(floor, floorCol);

            // Body with balanced compound sub-shapes using roleFlags:
            // - Base rests on floor (Structure)
            // - Plate A (z=-0.20): BallGuide | Structure | IgnoreGround (clips floor, collides with ball)
            // - Plate B (z=+0.20): Structure | IgnoreBall | IgnoreGround (clips floor, lets ball pass through)
            Entity body = scene.CreateEntity();
            TransformComponent bodyTf;
            bodyTf.position = glm::vec3(0.0f, 0.6f, 0.0f);
            scene.AddComponent(body, bodyTf);

            RigidBodyComponent bodyRb;
            bodyRb.motionType = BodyMotionType::Dynamic;
            bodyRb.mass = 20.0f;
            scene.AddComponent(body, bodyRb);

            ColliderComponent bodyCol;
            bodyCol.shape = ColliderShape::Box;
            bodyCol.boxHalfExtents = glm::vec3(0.3f, 0.1f, 0.35f);
            bodyCol.roleFlags = ColliderRoleFlags::Structure;

            ColliderPrimitive guidePlate;
            guidePlate.shape = ColliderShape::Box;
            guidePlate.boxHalfExtents = glm::vec3(0.1f, 0.15f, 0.12f);
            guidePlate.localOffset = glm::vec3(0.0f, -0.25f, -0.20f);
            guidePlate.roleFlags = ColliderRoleFlags::BallGuide | ColliderRoleFlags::Structure | ColliderRoleFlags::IgnoreGround;
            bodyCol.subColliders.push_back(guidePlate);

            ColliderPrimitive ignoreBallPlate;
            ignoreBallPlate.shape = ColliderShape::Box;
            ignoreBallPlate.boxHalfExtents = glm::vec3(0.1f, 0.15f, 0.12f);
            ignoreBallPlate.localOffset = glm::vec3(0.0f, -0.25f, 0.20f);
            ignoreBallPlate.roleFlags = ColliderRoleFlags::Structure | ColliderRoleFlags::IgnoreBall | ColliderRoleFlags::IgnoreGround;
            bodyCol.subColliders.push_back(ignoreBallPlate);

            scene.AddComponent(body, bodyCol);

            auto makeBall = [&](float zPos) -> Entity
            {
                Entity b = scene.CreateEntity();
                TransformComponent bTf;
                bTf.position = glm::vec3(-1.8f, -0.20f, zPos);
                scene.AddComponent(b, bTf);
                RigidBodyComponent bRb;
                bRb.motionType = BodyMotionType::Dynamic;
                bRb.mass = 0.235f;
                bRb.gravityFactor = 0.0f;
                bRb.linearVelocity = glm::vec3(4.0f, 0.0f, 0.0f);
                scene.AddComponent(b, bRb);
                ColliderComponent bCol;
                bCol.shape = ColliderShape::Sphere;
                bCol.radius = 0.0762f;
                scene.AddComponent(b, bCol);
                Interaction::Components::GamePieceComponent gp;
                scene.AddComponent(b, gp);
                return b;
            };

            Entity ballHit = makeBall(-0.20f);
            Entity ballPass = makeBall(0.20f);

            constexpr double dt = PhysicsConfig::fixedDeltaTime;
            for (int i = 0; i < 120; ++i)
            {
                physics.RegisterOwnedEntities(scene.GetEntities());
                physics.FixedUpdate(dt);
            }

            auto* resBodyTf = scene.GetComponent<TransformComponent>(body);
            auto* resHitRb = scene.GetComponent<RigidBodyComponent>(ballHit);
            auto* resPassTf = scene.GetComponent<TransformComponent>(ballPass);
            auto* resPassRb = scene.GetComponent<RigidBodyComponent>(ballPass);

            TEST_EXPECT_TRUE(ctx, resBodyTf->position.y < 0.15f && resBodyTf->position.y > 0.05f);
            TEST_EXPECT_TRUE(ctx, resHitRb->linearVelocity.x < 0.0f);
            TEST_EXPECT_TRUE(ctx, resPassTf->position.x > 0.2f);
            TEST_EXPECT_TRUE(ctx, resPassRb->linearVelocity.x > 3.5f);
        }

        // =============================================================
        // EC7: Separate ignore_ground vs ignore_field filtering
        // =============================================================
        {
            std::cout << "  -> EC7: Separate ignore_ground vs ignore_field filtering\n";

            JoltContext jolt;
            jolt.Initialize();

            Scene scene;
            PhysicsSystem physics(scene, jolt);

            // Static Ground plane (isGround = true -> ObjectLayers::Ground)
            Entity floor = scene.CreateEntity();
            TransformComponent floorTf;
            floorTf.position = glm::vec3(0.0f, -0.05f, 0.0f);
            scene.AddComponent(floor, floorTf);
            RigidBodyComponent floorRb;
            floorRb.motionType = BodyMotionType::Static;
            scene.AddComponent(floor, floorRb);
            ColliderComponent floorCol;
            floorCol.shape = ColliderShape::Box;
            floorCol.boxHalfExtents = glm::vec3(10.0f, 0.05f, 10.0f);
            floorCol.isGround = true;
            scene.AddComponent(floor, floorCol);

            // Static Field wall at x = 0 (isGround = false -> ObjectLayers::NonMoving)
            Entity wall = scene.CreateEntity();
            TransformComponent wallTf;
            wallTf.position = glm::vec3(0.0f, 0.0f, 0.0f);
            scene.AddComponent(wall, wallTf);
            RigidBodyComponent wallRb;
            wallRb.motionType = BodyMotionType::Static;
            scene.AddComponent(wall, wallRb);
            ColliderComponent wallCol;
            wallCol.shape = ColliderShape::Box;
            wallCol.boxHalfExtents = glm::vec3(0.05f, 1.0f, 5.0f);
            wallCol.isGround = false;
            scene.AddComponent(wall, wallCol);

            // Body A: IgnoreGround ONLY -> falls through Ground (y < -0.1) but stops at Field wall (x < 0)
            Entity bodyIgnoreGround = scene.CreateEntity();
            TransformComponent tfA;
            tfA.position = glm::vec3(-0.8f, 0.5f, -1.0f);
            scene.AddComponent(bodyIgnoreGround, tfA);
            RigidBodyComponent rbA;
            rbA.motionType = BodyMotionType::Dynamic;
            rbA.mass = 5.0f;
            rbA.linearVelocity = glm::vec3(3.0f, 0.0f, 0.0f);
            scene.AddComponent(bodyIgnoreGround, rbA);
            ColliderComponent colA;
            colA.shape = ColliderShape::Box;
            colA.boxHalfExtents = glm::vec3(0.1f, 0.1f, 0.1f);
            colA.roleFlags = ColliderRoleFlags::Structure | ColliderRoleFlags::IgnoreGround;
            scene.AddComponent(bodyIgnoreGround, colA);

            // Body B: IgnoreField ONLY -> stops on Ground (y > 0.05) and passes through Field wall (x > 0.3)
            Entity bodyIgnoreField = scene.CreateEntity();
            TransformComponent tfB;
            tfB.position = glm::vec3(-0.8f, 0.25f, 1.0f);
            scene.AddComponent(bodyIgnoreField, tfB);
            RigidBodyComponent rbB;
            rbB.motionType = BodyMotionType::Dynamic;
            rbB.mass = 5.0f;
            rbB.friction = 0.0f;
            rbB.linearVelocity = glm::vec3(3.0f, 0.0f, 0.0f);
            scene.AddComponent(bodyIgnoreField, rbB);
            ColliderComponent colB;
            colB.shape = ColliderShape::Box;
            colB.boxHalfExtents = glm::vec3(0.1f, 0.1f, 0.1f);
            colB.roleFlags = ColliderRoleFlags::Structure | ColliderRoleFlags::IgnoreField;
            scene.AddComponent(bodyIgnoreField, colB);

            constexpr double dt = PhysicsConfig::fixedDeltaTime;
            for (int i = 0; i < 120; ++i)
            {
                physics.RegisterOwnedEntities(scene.GetEntities());
                physics.FixedUpdate(dt);
            }

            auto* resA = scene.GetComponent<TransformComponent>(bodyIgnoreGround);
            auto* resB = scene.GetComponent<TransformComponent>(bodyIgnoreField);

            TEST_EXPECT_TRUE(ctx, resA->position.y < -0.1f);
            TEST_EXPECT_TRUE(ctx, resA->position.x < 0.0f);

            TEST_EXPECT_TRUE(ctx, resB->position.y > 0.05f && resB->position.y < 0.15f);
            TEST_EXPECT_TRUE(ctx, resB->position.x > 0.3f);
        }

        std::cout << "[PASS] EngineCollisionTest Complete\n";
    }
}
