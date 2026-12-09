/**
 * @file JointStabilityTest.cpp
 * @brief Forward-kinematics tests: link poses follow ODE mechanism state
 * exactly, with no Jolt constraint in the loop.
 */

#include "JointStabilityTest.h"
#include "TestFramework.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/JointComponent.h"
#include "Physics/Systems/JointKinematicsSystem.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"

#include <iostream>
#include <cmath>

namespace FRCBananaSim::Tests
{
    using namespace Physics::Components;
    using namespace Physics::Systems;
    using namespace Core::ECS::Core;
    using namespace Core::ECS::Components;

    namespace
    {
        Entity MakeLink(Scene& scene, const glm::vec3& pos, float mass)
        {
            Entity e = scene.CreateEntity();
            TransformComponent tf;
            tf.position = pos;
            scene.AddComponent(e, tf);
            scene.AddComponent(e, WorldTransformComponent{});
            RigidBodyComponent rb;
            rb.motionType = BodyMotionType::Dynamic;
            rb.mass = mass;
            rb.gravityFactor = 0.0f;
            rb.isSensor = true;
            scene.AddComponent(e, rb);
            return e;
        }
    }

    void RunJointStabilityTest(TestContext& ctx)
    {
        std::cout << "[RUN ] JointStabilityTest\n";

        // 1. Hinge FK: child rotates about the joint anchor by exactly q.
        {
            Scene scene;
            JointKinematicsSystem jointSystem(scene);
            Entity child = MakeLink(scene, glm::vec3(0.0f, 4.0f, 0.0f), 10.0f);
            Entity jointEntity = scene.CreateEntity();
            JointComponent joint;
            joint.parentEntity = invalidEntity;
            joint.childEntity = child;
            joint.SetWorldSpace(glm::vec3(0.0f, 5.0f, 0.0f), glm::vec3(0.0f, 0.0f, 1.0f));
            scene.AddComponent(jointEntity, joint);

            jointSystem.RegisterOwnedEntities(scene.GetEntities());
            jointSystem.FixedUpdate(0.005); // capture rest pose at q = 0

            auto* jc = scene.GetComponent<JointComponent>(jointEntity);
            jc->SetState(1.5707963, 2.0); // +90 deg about Z, 2 rad/s
            jointSystem.FixedUpdate(0.005);

            auto* tf = scene.GetComponent<TransformComponent>(child);
            // Rest offset (0,-1,0) rotated +90 deg about Z through (0,5,0) -> (1,5,0)
            TEST_EXPECT_NEAR(ctx, tf->position.x, 1.0f, 1e-4f);
            TEST_EXPECT_NEAR(ctx, tf->position.y, 5.0f, 1e-4f);
            auto* rb = scene.GetComponent<RigidBodyComponent>(child);
            TEST_EXPECT_TRUE(ctx, rb->motionType == BodyMotionType::Kinematic);
            TEST_EXPECT_NEAR(ctx, rb->angularVelocity.z, 2.0f, 1e-4f);
        }

        // 2. Slider FK: child translates along the joint axis by exactly q.
        {
            Scene scene;
            JointKinematicsSystem jointSystem(scene);
            Entity parent = MakeLink(scene, glm::vec3(0.0f, 1.0f, 0.0f), 50.0f);
            Entity child = MakeLink(scene, glm::vec3(0.0f, 1.2f, 0.0f), 5.0f);
            Entity jointEntity = scene.CreateEntity();
            JointComponent joint;
            joint.parentEntity = parent;
            joint.childEntity = child;
            joint.SetWorldSpaceSlider(glm::vec3(0.0f, 1.2f, 0.0f), glm::vec3(0.0f, 1.0f, 0.0f), 0.0f, 1.0f);
            scene.AddComponent(jointEntity, joint);

            jointSystem.RegisterOwnedEntities(scene.GetEntities());
            jointSystem.FixedUpdate(0.005);
            scene.GetComponent<JointComponent>(jointEntity)->SetState(0.4, 0.5);
            jointSystem.FixedUpdate(0.005);

            auto* tf = scene.GetComponent<TransformComponent>(child);
            TEST_EXPECT_NEAR(ctx, tf->position.y, 1.6f, 1e-4f);
            auto* rb = scene.GetComponent<RigidBodyComponent>(child);
            TEST_EXPECT_NEAR(ctx, rb->linearVelocity.y, 0.5f, 1e-4f);
        }

        // 3. Child follows parent motion with joint state held.
        {
            Scene scene;
            JointKinematicsSystem jointSystem(scene);
            Entity parent = MakeLink(scene, glm::vec3(0.0f, 1.0f, 0.0f), 50.0f);
            Entity child = MakeLink(scene, glm::vec3(0.3f, 1.0f, 0.0f), 1.0f);
            Entity jointEntity = scene.CreateEntity();
            JointComponent joint;
            joint.parentEntity = parent;
            joint.childEntity = child;
            joint.SetWorldSpace(glm::vec3(0.3f, 1.0f, 0.0f), glm::vec3(0.0f, 1.0f, 0.0f));
            scene.AddComponent(jointEntity, joint);

            jointSystem.RegisterOwnedEntities(scene.GetEntities());
            jointSystem.FixedUpdate(0.005);

            // Chassis moves +1 m in X and yaws 90 deg; child must follow.
            auto* parentTf = scene.GetComponent<TransformComponent>(parent);
            parentTf->position = glm::vec3(1.0f, 1.0f, 0.0f);
            parentTf->rotation = glm::angleAxis(1.5707963f, glm::vec3(0.0f, 1.0f, 0.0f));
            jointSystem.FixedUpdate(0.005);

            auto* tf = scene.GetComponent<TransformComponent>(child);
            // Rest offset (0.3,0,0) yawed +90 deg about Y -> (0,0,-0.3)
            TEST_EXPECT_NEAR(ctx, tf->position.x, 1.0f, 1e-4f);
            TEST_EXPECT_NEAR(ctx, tf->position.z, -0.3f, 1e-4f);
        }

        std::cout << "[DONE] JointStabilityTest\n";
    }
}
