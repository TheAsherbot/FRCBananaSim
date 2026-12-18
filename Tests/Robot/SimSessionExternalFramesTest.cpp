#include "Robot/SimSessionExternalFramesTest.h"

#include "Calibration/CalibrationOverlay.h"
#include "Recording/RecordingTypes.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"
#include "Tools/CalibrationConfigurator/SimulatedRobotSession.h"

#include <iostream>

namespace FRCBananaSim::Tests
{
    using namespace FRCBananaSim::Robot::Schema;
    using namespace FRCBananaSim::Tools::CalibrationConfigurator;

    namespace
    {
        void BuildExternalFramesTestRobot(
            RobotManifest& manifest,
            RobotSidecar& sidecar,
            MaterialLibrary& materials)
        {
            materials = MaterialLibrary{};
            manifest = RobotManifest{};
            manifest.robotName = "ExtFramesBot";
            manifest.massSummary.totalMassKg = 45.0;

            LinkDefinition base;
            base.name = "base_link";
            base.isRoot = true;
            base.massKg = 38.0;
            ColliderDefinition baseCol;
            baseCol.name = "base_col";
            baseCol.type = "box";
            baseCol.dimensionsM = { 0.60, 0.60, 0.16 };
            baseCol.originM = { 0.0, 0.0, 0.12 };
            base.colliders.push_back(baseCol);
            manifest.links.push_back(base);

            LinkDefinition carriage;
            carriage.name = "carriage";
            carriage.massKg = 4.0;
            ColliderDefinition cCol;
            cCol.name = "carriage_col";
            cCol.type = "box";
            cCol.dimensionsM = { 0.20, 0.20, 0.20 };
            carriage.colliders.push_back(cCol);
            manifest.links.push_back(carriage);

            JointDefinition ej;
            ej.name = "elev_joint";
            ej.type = "prismatic";
            ej.parentLink = "base_link";
            ej.childLink = "carriage";
            ej.originM = { 0.0, 0.0, 0.20 };
            ej.axis = { 0.0, 0.0, 1.0 };
            ej.limits.hasLimits = true;
            ej.limits.lower = 0.0;
            ej.limits.upper = 1.8;
            manifest.joints.push_back(ej);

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

            MechanismConfig elev;
            elev.name = "Elevator";
            elev.role = "elevator";
            elev.targetJoint = "elev_joint";
            elev.motorPreset = "KrakenX60";
            elev.gearRatio = 9.0;
            elev.efficiency = 0.95;
            elev.drumRadiusM = 0.0254;
            elev.statorCurrentLimitA = 80.0;
            elev.supplyCurrentLimitA = 40.0;
            ControllerConfig ctrl;
            ctrl.canId = 10;
            ctrl.vendor = "CTRE_TalonFX";
            elev.controllers.push_back(ctrl);
            sidecar.mechanisms.push_back(elev);
        }
    }

    void RunSimSessionExternalFramesTest(TestContext& ctx)
    {
        std::cout << "[Test] Running SimSessionExternalFramesTest...\n";

        RobotManifest manifest;
        RobotSidecar sidecar;
        MaterialLibrary materials;
        BuildExternalFramesTestRobot(manifest, sidecar, materials);

        Calibration::CalibrationOverlay overlay;
        Calibration::CalibrationSourceHashes hashes;

        SimulatedRobotSession session;
        session.SetInputSource(SimulatedRobotSession::InputSource::ExternalFrames);
        session.SetReplayInputPolicy(Recording::ReplayInputPolicy::AppliedVoltage);

        std::string err;
        TEST_EXPECT_TRUE(ctx, session.Start(manifest, sidecar, materials, overlay, hashes, err));
        TEST_EXPECT_TRUE(ctx, session.GetScene() != nullptr);

        session.ResetToPose(1.5, 2.0, 0.0);

        Recording::RecordingSchema schema;
        schema.robotName = "ExtFramesBot";
        Recording::MechanismChannels el;
        el.name = "Elevator";
        el.kind = "elevator";
        el.channels.push_back({ "appliedV", "V", Recording::kUnitKindMechanismSI });
        el.channels.push_back({ "cmdMode", "enum", Recording::kUnitKindMechanismSI });
        el.channels.push_back({ "cmdDemand", "raw", Recording::kUnitKindMechanismSI });
        el.channels.push_back({ "pos", "m", Recording::kUnitKindMechanismSI });
        el.channels.push_back({ "vel", "m/s", Recording::kUnitKindMechanismSI });
        schema.mechanisms.push_back(el);

        // StepFrame should be a no-op in ExternalFrames mode
        session.StepFrame(0.02);
        TEST_EXPECT_NEAR(ctx, session.GetSimTimeS(), 0.0, 1e-9);

        // Inject 30 frames at 50 Hz (0.60 s total) commanding +8.0 V on Elevator
        for (int i = 0; i <= 30; ++i)
        {
            Recording::Frame f;
            f.seq = static_cast<uint32_t>(i);
            f.fpgaTimeS = i * 0.02;
            f.flags = Recording::kFrameEnabled;
            f.values = { 8.0f, 2.0f, 8.0f, 0.0f, 0.0f };
            session.InjectFrame(f, schema);
        }

        TEST_EXPECT_NEAR(ctx, session.GetSimTimeS(), 0.60, 1e-4);

        const auto& robot = session.GetRobot();
        auto elevIt = robot.mechanismEntities.find("Elevator");
        TEST_EXPECT_TRUE(ctx, elevIt != robot.mechanismEntities.end());
        if (elevIt != robot.mechanismEntities.end())
        {
            const auto* elevComp = session.GetScene()->GetComponent<Robot::Mechanisms::Components::ElevatorComponent>(elevIt->second);
            TEST_EXPECT_TRUE(ctx, elevComp != nullptr);
            if (elevComp)
            {
                // Expect carriage to have lifted significantly under 8 V
                TEST_EXPECT_TRUE(ctx, elevComp->totalCarriageHeightM > 0.25);
                TEST_EXPECT_TRUE(ctx, elevComp->totalCarriageVelocityMps > 0.1);
            }
        }

        session.Stop();
    }
}
