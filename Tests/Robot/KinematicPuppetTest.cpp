#include "Robot/KinematicPuppetTest.h"

#include "Calibration/CalibrationPoseReconstructor.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Recording/RecordingTypes.h"
#include "Renderer/Scene/KinematicRobotPuppet.h"
#include "Robot/Drivetrain/Components/SwerveChassisComponent.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Schema/RobotSidecar.h"

#include <cmath>
#include <iostream>

namespace FRCBananaSim::Tests
{
    using namespace FRCBananaSim::Core::ECS::Components;
    using namespace FRCBananaSim::Core::ECS::Core;
    using namespace FRCBananaSim::Robot::Schema;

    namespace
    {
        void BuildTestRobot(
            RobotManifest& manifest,
            RobotSidecar& sidecar,
            MaterialLibrary& materials)
        {
            materials = MaterialLibrary{};
            manifest = RobotManifest{};
            manifest.robotName = "PuppetTestBot";
            manifest.massSummary.totalMassKg = 45.0;

            LinkDefinition base;
            base.name = "base_link";
            base.isRoot = true;
            base.massKg = 35.0;
            ColliderDefinition baseCol;
            baseCol.name = "base_col";
            baseCol.type = "box";
            baseCol.dimensionsM = { 0.60, 0.60, 0.16 };
            baseCol.originM = { 0.0, 0.0, 0.12 };
            base.colliders.push_back(baseCol);
            manifest.links.push_back(base);

            LinkDefinition stage;
            stage.name = "elevator_carriage";
            stage.massKg = 5.0;
            ColliderDefinition stageCol;
            stageCol.name = "stage_col";
            stageCol.type = "box";
            stageCol.dimensionsM = { 0.24, 0.24, 0.24 };
            stage.colliders.push_back(stageCol);
            manifest.links.push_back(stage);

            JointDefinition elevJoint;
            elevJoint.name = "elev_joint";
            elevJoint.type = "prismatic";
            elevJoint.parentLink = "base_link";
            elevJoint.childLink = "elevator_carriage";
            elevJoint.originM = { 0.0, 0.0, 0.20 };
            elevJoint.axis = { 0.0, 0.0, 1.0 }; // NWU +Z up -> Engine +Y
            elevJoint.limits.hasLimits = true;
            elevJoint.limits.lower = 0.0;
            elevJoint.limits.upper = 1.5;
            manifest.joints.push_back(elevJoint);

            LinkDefinition arm;
            arm.name = "arm_link";
            arm.massKg = 5.0;
            ColliderDefinition armCol;
            armCol.name = "arm_col";
            armCol.type = "box";
            armCol.dimensionsM = { 0.40, 0.08, 0.08 };
            armCol.originM = { 0.20, 0.0, 0.0 };
            arm.colliders.push_back(armCol);
            manifest.links.push_back(arm);

            JointDefinition armJoint;
            armJoint.name = "arm_joint";
            armJoint.type = "revolute";
            armJoint.parentLink = "elevator_carriage";
            armJoint.childLink = "arm_link";
            armJoint.originM = { 0.15, 0.0, 0.05 };
            armJoint.axis = { 0.0, 1.0, 0.0 };
            armJoint.limits.hasLimits = true;
            armJoint.limits.lower = -1.5;
            armJoint.limits.upper = 1.5;
            manifest.joints.push_back(armJoint);

            sidecar = RobotSidecar{};
            sidecar.swerve.wheelRadiusM = 0.0508;
            sidecar.swerve.driveGearRatio = 6.75;
            sidecar.swerve.steerGearRatio = 12.8;
            sidecar.swerve.driveEfficiency = 0.95;
            sidecar.swerve.steerEfficiency = 0.95;
            const char* modNames[4] = { "FL", "FR", "BL", "BR" };
            const glm::dvec3 modPos[4] = {
                {  0.28,  0.28, 0.0 },
                {  0.28, -0.28, 0.0 },
                { -0.28,  0.28, 0.0 },
                { -0.28, -0.28, 0.0 }
            };
            for (int i = 0; i < 4; ++i)
            {
                SwerveModuleConfig mc;
                mc.name = modNames[i];
                mc.posM = modPos[i];
                mc.driveCanId = 1 + i * 2;
                mc.steerCanId = 2 + i * 2;
                mc.cancoderId = 20 + i;
                sidecar.swerve.modules.push_back(mc);
            }

            MechanismConfig elevMech;
            elevMech.name = "Elevator";
            elevMech.role = "elevator";
            elevMech.targetJoint = "elev_joint";
            elevMech.gearRatio = 9.0;
            elevMech.efficiency = 0.95;
            elevMech.drumRadiusM = 0.0254;
            sidecar.mechanisms.push_back(elevMech);

            MechanismConfig armMech;
            armMech.name = "Arm";
            armMech.role = "arm";
            armMech.targetJoint = "arm_joint";
            armMech.gearRatio = 40.0;
            armMech.efficiency = 0.95;
            sidecar.mechanisms.push_back(armMech);
        }
    }

    void RunKinematicPuppetTest(TestContext& ctx)
    {
        std::cout << "[Test] Running KinematicPuppetTest...\n";

        RobotManifest manifest;
        RobotSidecar sidecar;
        MaterialLibrary materials;
        BuildTestRobot(manifest, sidecar, materials);

        Scene scene;
        Renderer::KinematicRobotPuppet puppet;
        std::string err;
        TEST_EXPECT_TRUE(ctx, puppet.Build(scene, manifest, sidecar, materials, {}, true, true, &err));
        TEST_EXPECT_TRUE(ctx, puppet.IsBuilt());

        // Configure a RecordingSchema with Pose, Swerve, Elevator, Arm
        Recording::RecordingSchema schema;
        schema.robotName = "PuppetTestBot";
        schema.hasPose = true;

        Recording::MechanismChannels sw;
        sw.name = "Swerve";
        sw.kind = "swerve";
        const char* mods[4] = { "FL", "FR", "BL", "BR" };
        for (int i = 0; i < 4; ++i)
        {
            sw.channels.push_back({ std::string(mods[i]) + ".steer.pos", "rad", Recording::kUnitKindMechanismSI });
            sw.channels.push_back({ std::string(mods[i]) + ".drive.pos", "rad", Recording::kUnitKindMechanismSI });
        }
        schema.mechanisms.push_back(sw);

        Recording::MechanismChannels el;
        el.name = "Elevator";
        el.kind = "elevator";
        el.channels.push_back({ "pos", "m", Recording::kUnitKindMechanismSI });
        el.channels.push_back({ "vel", "m/s", Recording::kUnitKindMechanismSI });
        schema.mechanisms.push_back(el);

        Recording::MechanismChannels ar;
        ar.name = "Arm";
        ar.kind = "arm";
        ar.channels.push_back({ "pos", "rad", Recording::kUnitKindMechanismSI });
        ar.channels.push_back({ "vel", "rad/s", Recording::kUnitKindMechanismSI });
        schema.mechanisms.push_back(ar);

        Recording::Frame f;
        f.seq = 1;
        f.fpgaTimeS = 0.5;
        f.flags = Recording::kFrameEnabled;
        f.values.assign(schema.ChannelCount(), 0.0f);

        auto setCh = [&](const std::string& m, const std::string& k, float val)
        {
            const int idx = schema.ChannelIndex(m, k);
            if (idx >= 0) f.values[static_cast<size_t>(idx)] = val;
        };

        const float poseX = 2.5f;
        const float poseY = -1.2f;
        const float poseYaw = 0.6f;
        const float elevPos = 0.75f;
        const float armPos = 0.45f;
        const float steerAngle = 0.55f;
        const float drivePos = 3.2f;

        setCh("Pose", "x", poseX);
        setCh("Pose", "y", poseY);
        setCh("Pose", "yaw", poseYaw);
        setCh("Elevator", "pos", elevPos);
        setCh("Arm", "pos", armPos);
        for (int i = 0; i < 4; ++i)
        {
            setCh("Swerve", std::string(mods[i]) + ".steer.pos", steerAngle);
            setCh("Swerve", std::string(mods[i]) + ".drive.pos", drivePos);
        }

        puppet.Apply(f, schema, sidecar);

        // Verify chassis Engine pose matches ConvertNWUVectorToEngine(2.5, -1.2, 0.0) = (-1.2, 0.0, 2.5)
        const glm::vec3 chassisEng = puppet.GetChassisWorldPosEngine();
        TEST_EXPECT_NEAR(ctx, chassisEng.x, -1.2, 1e-4);
        TEST_EXPECT_NEAR(ctx, chassisEng.y, 0.0, 1e-4);
        TEST_EXPECT_NEAR(ctx, chassisEng.z, 2.5, 1e-4);

        // Verify elevator carriage height raised by elevPos (0.20 + 0.75 = 0.95m in Engine +Y)
        const Entity elevEnt = puppet.GetRobot().linkEntities.at("elevator_carriage");
        const auto* elevWt = scene.GetComponent<WorldTransformComponent>(elevEnt);
        TEST_EXPECT_TRUE(ctx, elevWt != nullptr);
        if (elevWt)
        {
            TEST_EXPECT_NEAR(ctx, elevWt->worldPosition.y, 0.20 + elevPos, 1e-3);
        }

        // Verify arm_link moved relative to elevator_carriage (world Y > elevWt->worldPosition.y)
        const Entity armEnt = puppet.GetRobot().linkEntities.at("arm_link");
        const auto* armWt = scene.GetComponent<WorldTransformComponent>(armEnt);
        TEST_EXPECT_TRUE(ctx, armWt != nullptr);
        if (armWt && elevWt)
        {
            TEST_EXPECT_NEAR(ctx, armWt->worldPosition.y, elevWt->worldPosition.y + 0.05, 1e-3);
        }

        // Verify swerve module state was updated
        const auto* swModel = puppet.GetRobot().swerveSystem->GetModel();
        TEST_EXPECT_TRUE(ctx, swModel != nullptr);
        if (swModel)
        {
            TEST_EXPECT_NEAR(ctx, swModel->GetModule(0).GetState().steerAngle, steerAngle, 1e-5);
            TEST_EXPECT_NEAR(ctx, swModel->GetModule(0).GetState().wheelPosition, drivePos, 1e-5);
        }
    }
}
