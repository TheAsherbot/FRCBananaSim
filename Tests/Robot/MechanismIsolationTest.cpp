/**
 * @file MechanismIsolationTest.cpp
 * @brief Tests single/multi-mechanism isolation, root collider toggles, and pinned kinematic assembly.
 */

#include "Robot/MechanismIsolationTest.h"

#include <Jolt/Jolt.h>
#include "Control/SimControlBoundary.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Systems/TransformPropagationSystem.h"
#include "Physics/JoltContext.h"
#include "Playground/RobotSession.h"
#include "Robot/MechanismIsolation.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#include <algorithm>
#include <iostream>

namespace FRCBananaSim::Tests
{
    using namespace FRCBananaSim::Robot;
    using namespace FRCBananaSim::Robot::Schema;

    namespace
    {
        void BuildSyntheticRobot(RobotManifest& m, RobotSidecar& s, MaterialLibrary& mats)
        {
            mats = MaterialLibrary{};

            m = RobotManifest{};
            m.robotName = "SyntheticBenchBot";

            auto makeLink = [](const std::string& name, bool isRoot, double massKg) {
                LinkDefinition l;
                l.name = name;
                l.isRoot = isRoot;
                l.massKg = massKg;
                l.inertiaTensor = { 0.1, 0.1, 0.1, 0, 0, 0 };
                ColliderDefinition col;
                col.name = name + "_box";
                col.type = "box";
                col.dimensionsM = { 0.2, 0.2, 0.2 };
                l.colliders.push_back(col);
                return l;
            };

            m.links.push_back(makeLink("base_link", true, 30.0));
            m.links.push_back(makeLink("intake_pivot_link", false, 3.0));
            m.links.push_back(makeLink("intake_roller_link", false, 1.0));
            m.links.push_back(makeLink("arm_link", false, 4.0));
            m.links.push_back(makeLink("shooter_flywheel_link", false, 1.5));

            JointDefinition jIntake;
            jIntake.name = "intake_pivot_joint";
            jIntake.type = "revolute";
            jIntake.parentLink = "base_link";
            jIntake.childLink = "intake_pivot_link";
            jIntake.originM = { 0.3, 0.0, 0.15 };
            jIntake.axis = { 0.0, 1.0, 0.0 };
            jIntake.limits = { true, -0.5, 1.5, "rad" };
            m.joints.push_back(jIntake);

            JointDefinition jArm;
            jArm.name = "arm_joint";
            jArm.type = "revolute";
            jArm.parentLink = "base_link";
            jArm.childLink = "arm_link";
            jArm.originM = { -0.2, 0.0, 0.4 };
            jArm.axis = { 0.0, 1.0, 0.0 };
            jArm.limits = { true, 0.0, 2.0, "rad" };
            m.joints.push_back(jArm);

            s = RobotSidecar{};
            s.swerve.chassisLink = "base_link";
            s.swerve.modules = {
                { "FrontLeft",  { -0.28, 0.0,  0.28 }, 1, 2, 21, "rio" },
                { "FrontRight", {  0.28, 0.0,  0.28 }, 3, 4, 22, "rio" },
                { "BackLeft",   { -0.28, 0.0, -0.28 }, 5, 6, 23, "rio" },
                { "BackRight",  {  0.28, 0.0, -0.28 }, 7, 8, 24, "rio" }
            };

            MechanismConfig mIntakePivot;
            mIntakePivot.name = "IntakePivot";
            mIntakePivot.role = "arm";
            mIntakePivot.targetJoint = "intake_pivot_joint";
            mIntakePivot.parentLink = "base_link";
            mIntakePivot.gearRatio = 25.0;
            mIntakePivot.controllers.push_back({ "CTRE_TalonFX", 10, "rio", false, "leader" });
            s.mechanisms.push_back(mIntakePivot);

            MechanismConfig mIntakeRoller;
            mIntakeRoller.name = "IntakeRoller";
            mIntakeRoller.role = "intake";
            mIntakeRoller.parentLink = "intake_pivot_link";
            mIntakeRoller.visualLink = "intake_roller_link";
            mIntakeRoller.gearRatio = 2.0;
            mIntakeRoller.rollerRadiusM = 0.0254;
            mIntakeRoller.rollerLengthM = 0.35;
            mIntakeRoller.controllers.push_back({ "CTRE_TalonFX", 11, "rio", false, "leader" });
            s.mechanisms.push_back(mIntakeRoller);

            MechanismConfig mArm;
            mArm.name = "MainArm";
            mArm.role = "arm";
            mArm.targetJoint = "arm_joint";
            mArm.parentLink = "base_link";
            mArm.gearRatio = 50.0;
            mArm.controllers.push_back({ "CTRE_TalonFX", 12, "rio", false, "leader" });
            s.mechanisms.push_back(mArm);

            MechanismConfig mFlywheel;
            mFlywheel.name = "ShooterFlywheel";
            mFlywheel.role = "flywheel";
            mFlywheel.parentLink = "arm_link";
            mFlywheel.visualLink = "shooter_flywheel_link";
            mFlywheel.gearRatio = 1.0;
            mFlywheel.flywheelInertiaKgm2 = 0.004;
            mFlywheel.rollerRadiusM = 0.0508;
            mFlywheel.rollerLengthM = 0.25;
            mFlywheel.controllers.push_back({ "CTRE_TalonFX", 13, "rio", false, "leader" });
            s.mechanisms.push_back(mFlywheel);

            SensorConfig imu;
            imu.name = "imu_pigeon2";
            imu.type = "imu_pigeon2";
            imu.canId = 25;
            imu.parentLink = "base_link";
            s.sensors.push_back(imu);

            SensorConfig armLimit;
            armLimit.name = "arm_limit";
            armLimit.type = "limit_switch";
            armLimit.attachToControllerCanId = 12;
            armLimit.parentLink = "arm_link";
            armLimit.targetJoint = "arm_joint";
            s.sensors.push_back(armLimit);
        }
    }

    void RunMechanismIsolationTest(TestContext& ctx)
    {
        std::cout << "[Test] Running MechanismIsolationTest...\n";

        RobotManifest fullManifest;
        RobotSidecar fullSidecar;
        MaterialLibrary mats;
        BuildSyntheticRobot(fullManifest, fullSidecar, mats);

        // 1. Single mechanism isolation with child-link expansion (IntakePivot -> includes IntakeRoller, excludes MainArm & ShooterFlywheel)
        {
            MechanismIsolationOptions opts;
            opts.selectedMechanisms = { "IntakePivot" };
            opts.includeCoupledAndChildMechanisms = true;
            opts.includeRootLinkColliders = false;

            RobotManifest isoM;
            RobotSidecar isoS;
            MechanismIsolationReport rep;
            TEST_EXPECT_TRUE(ctx, BuildIsolatedManifestAndSidecar(fullManifest, fullSidecar, opts, isoM, isoS, rep));
            TEST_EXPECT_TRUE(ctx, rep.ok);
            TEST_EXPECT_TRUE(ctx, isoS.swerve.modules.empty());
            TEST_EXPECT_EQ(ctx, isoS.mechanisms.size(), size_t(2)); // IntakePivot + child IntakeRoller
            TEST_EXPECT_TRUE(ctx, isoS.FindMechanism("IntakePivot") != nullptr);
            TEST_EXPECT_TRUE(ctx, isoS.FindMechanism("IntakeRoller") != nullptr);
            TEST_EXPECT_TRUE(ctx, isoS.FindMechanism("MainArm") == nullptr);
            TEST_EXPECT_TRUE(ctx, isoS.FindMechanism("ShooterFlywheel") == nullptr);

            // Original CAN IDs preserved
            TEST_EXPECT_EQ(ctx, isoS.FindMechanism("IntakePivot")->controllers.front().canId, uint32_t(10));
            TEST_EXPECT_EQ(ctx, isoS.FindMechanism("IntakeRoller")->controllers.front().canId, uint32_t(11));

            // Root link colliders stripped when includeRootLinkColliders == false
            const auto* rootLink = isoM.GetRootLink();
            TEST_EXPECT_TRUE(ctx, rootLink != nullptr);
            TEST_EXPECT_TRUE(ctx, rootLink && rootLink->colliders.empty());

            // arm_limit attached to excluded CAN 12 must be omitted so DeviceSlotMap succeeds
            TEST_EXPECT_TRUE(ctx, isoS.FindSensor("arm_limit") == nullptr);
            TEST_EXPECT_TRUE(ctx, isoS.FindSensor("imu_pigeon2") != nullptr);
        }

        // 2. Multi-mechanism isolation (2 explicit mechanisms without child expansion + root colliders enabled)
        {
            MechanismIsolationOptions opts;
            opts.selectedMechanisms = { "IntakePivot", "MainArm" };
            opts.includeCoupledAndChildMechanisms = false;
            opts.includeRootLinkColliders = true;

            RobotManifest isoM;
            RobotSidecar isoS;
            MechanismIsolationReport rep;
            TEST_EXPECT_TRUE(ctx, BuildIsolatedManifestAndSidecar(fullManifest, fullSidecar, opts, isoM, isoS, rep));
            TEST_EXPECT_EQ(ctx, isoS.mechanisms.size(), size_t(2));
            TEST_EXPECT_TRUE(ctx, isoS.FindMechanism("IntakePivot") != nullptr);
            TEST_EXPECT_TRUE(ctx, isoS.FindMechanism("MainArm") != nullptr);
            TEST_EXPECT_TRUE(ctx, isoS.FindMechanism("IntakeRoller") == nullptr);
            TEST_EXPECT_TRUE(ctx, isoM.GetRootLink() && !isoM.GetRootLink()->colliders.empty());
            TEST_EXPECT_TRUE(ctx, isoS.FindSensor("arm_limit") != nullptr);
        }

        // 3. Real assembly with pinRootKinematic=true & disableSwerve=true + stepping at 1 kHz
        {
            MechanismIsolationOptions opts;
            opts.selectedMechanisms = { "MainArm", "ShooterFlywheel" };
            opts.includeCoupledAndChildMechanisms = true;
            opts.includeRootLinkColliders = false;

            RobotManifest isoM;
            RobotSidecar isoS;
            MechanismIsolationReport rep;
            TEST_EXPECT_TRUE(ctx, BuildIsolatedManifestAndSidecar(fullManifest, fullSidecar, opts, isoM, isoS, rep));

            Physics::JoltContext jolt;
            TEST_EXPECT_TRUE(ctx, jolt.Initialize());
            Core::ECS::Core::Scene scene;
            scene.SetFixedDeltaTime(0.005);
            scene.AddSystem(std::make_unique<Core::ECS::Systems::TransformPropagationSystem>(scene));

            AssembleOptions asmOpts;
            asmOpts.pinRootKinematic = true;
            asmOpts.disableSwerve = true;

            RobotAssembler assembler(scene, &jolt);
            const glm::vec3 mountPos(0.0f, 0.75f, 0.0f);
            AssembledRobot bot = assembler.Assemble(
                isoM, isoS, mats, mountPos, glm::quat(1, 0, 0, 0),
                nullptr, nullptr, nullptr, 0, nullptr, asmOpts);

            TEST_EXPECT_TRUE(ctx, bot.isSuccess);
            TEST_EXPECT_TRUE(ctx, bot.swerveSystem == nullptr);

            auto* rootRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(bot.chassisEntity);
            TEST_EXPECT_TRUE(ctx, rootRb != nullptr && rootRb->motionType == Physics::Components::BodyMotionType::Kinematic);

            Control::SimInputs inputs{};
            if (bot.dispatcher) bot.dispatcher->SeedInputLimits(inputs);
            inputs.robotEnabled = true;

            const auto slotArm = bot.deviceSlotMap->Mechanism(0)->motorSlots.at(0);
            const auto slotFw = bot.deviceSlotMap->Mechanism(1)->motorSlots.at(0);
            inputs.motorCommands[slotArm].mode = Control::MotorControlMode::Voltage;
            inputs.motorCommands[slotArm].demand = 8.0;
            inputs.motorCommands[slotFw].mode = Control::MotorControlMode::Voltage;
            inputs.motorCommands[slotFw].demand = 10.0;

            Control::SimOutputs outputs{};
            for (int step = 0; step < 200; ++step)
            {
                Session::StepRobotSession(bot, scene, inputs, outputs, 0.001);
            }

            const auto* armComp = scene.GetComponent<Mechanisms::Components::ArmComponent>(bot.mechanismEntities.at("MainArm"));
            const auto* fwComp = scene.GetComponent<Mechanisms::Components::FlywheelComponent>(bot.mechanismEntities.at("ShooterFlywheel"));
            TEST_EXPECT_TRUE(ctx, armComp && armComp->currentAngleRad > 0.05);
            TEST_EXPECT_TRUE(ctx, fwComp && fwComp->angularVelocityRpm > 500.0);

            // Pinned kinematic base must stay strictly at mountPos
            const auto* rootTc = scene.GetComponent<Core::ECS::Components::TransformComponent>(bot.chassisEntity);
            TEST_EXPECT_NEAR(ctx, rootTc->position.y, 0.75, 1e-5);

            RobotAssembler::TeardownRobot(bot);
        }
    }
}
