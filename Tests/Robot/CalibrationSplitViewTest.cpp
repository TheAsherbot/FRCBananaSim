/**
 * @file CalibrationSplitViewTest.cpp
 * @brief Verifies CalibrationPoseReconstructor 3D kinematics (swerve azimuth/roll, elevator lift, arm pivot,
 *        chassis world NWU->GL transforms), angle-unwrapped timeline sampling, and live draft replay comparison.
 */

#include "Robot/CalibrationSplitViewTest.h"

#include "Calibration/CalibrationOverlay.h"
#include "Calibration/CalibrationPoseReconstructor.h"
#include "Calibration/ReplayRunner.h"
#include "Robot/Drivetrain/Model/SwerveParams.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#include <cmath>
#include <filesystem>

namespace FRCBananaSim::Tests
{
    using namespace FRCBananaSim::Calibration;

    namespace
    {
        constexpr double PI = 3.14159265358979323846;

        const ReconstructedPrimitive* FindFirstByTag(
            const ReconstructedRobotScene& scene,
            const std::string& tag)
        {
            for (const auto& p : scene.primitives)
            {
                if (p.roleTag == tag) return &p;
            }
            return nullptr;
        }
    } // namespace

    void RunCalibrationSplitViewTest(TestContext& ctx)
    {
        std::cout << "[RUN ] CalibrationSplitViewTest\n";

        // 1. Angle-wrapping sample interpolation across -pi / +pi boundary
        {
            CalibrationLogBundle bundle;
            bundle.robotName = "InterpBot";
            bundle.subsystem = "swerve";
            bundle.testType = LogTestType::SteerScrub;

            CalibrationLogSample s0;
            s0.timestampS = 0.0;
            s0.steerPosRad[0] = PI - 0.1;
            s0.chassisX_m = 0.0;
            s0.mechPosSI = 0.1;

            CalibrationLogSample s1;
            s1.timestampS = 1.0;
            s1.steerPosRad[0] = -PI + 0.1; // +0.2 rad shortest path across +/-pi wrap!
            s1.chassisX_m = 2.0;
            s1.mechPosSI = 0.9;

            bundle.samples = {s0, s1};
            const auto mid = CalibrationPoseReconstructor::SampleBundleAtTime(bundle, 0.5);
            TEST_EXPECT_NEAR(ctx, mid.chassisX_m, 1.0, 1e-6);
            TEST_EXPECT_NEAR(ctx, mid.mechPosSI, 0.5, 1e-6);
            // Midpoint of (PI - 0.1) to (-PI + 0.1) is PI (or -PI), NOT 0!
            TEST_EXPECT_TRUE(ctx, std::abs(std::abs(mid.steerPosRad[0]) - PI) < 0.02);
        }

        // 2. Articulated 3D reconstruction for Standalone Elevator, Arm, and Swerve Translation
        {
            CalibrationLogSample e0, e1;
            e0.mechPosSI = 0.05;
            e1.mechPosSI = 0.85;
            const auto sceneLow = CalibrationPoseReconstructor::ReconstructScene(nullptr, nullptr, e0, LogTestType::Elevator, true);
            const auto sceneHigh = CalibrationPoseReconstructor::ReconstructScene(nullptr, nullptr, e1, LogTestType::Elevator, true);
            const auto* pLow = FindFirstByTag(sceneLow, "elevator");
            const auto* pHigh = FindFirstByTag(sceneHigh, "elevator");
            TEST_EXPECT_TRUE(ctx, pLow != nullptr && pHigh != nullptr);
            if (pLow && pHigh)
            {
                TEST_EXPECT_NEAR(ctx, pHigh->centerWorld.y - pLow->centerWorld.y, 0.80, 1e-4);
            }

            // Arm rotation angle change alters centerWorld of swung arm link
            CalibrationLogSample a0, a1;
            a0.mechPosSI = 0.0;
            a1.mechPosSI = 1.2;
            const auto arm0 = CalibrationPoseReconstructor::ReconstructScene(nullptr, nullptr, a0, LogTestType::Arm, true);
            const auto arm1 = CalibrationPoseReconstructor::ReconstructScene(nullptr, nullptr, a1, LogTestType::Arm, true);
            const auto* pa0 = FindFirstByTag(arm0, "arm");
            const auto* pa1 = FindFirstByTag(arm1, "arm");
            TEST_EXPECT_TRUE(ctx, pa0 != nullptr && pa1 != nullptr);
            if (pa0 && pa1)
            {
                TEST_EXPECT_TRUE(ctx, glm::length(pa1->centerWorld - pa0->centerWorld) > 0.10f);
            }

            // Swerve chassis pose & Real vs Sim split comparison using ReplayResultToBundle
            CalibrationLogBundle realSwerve;
            realSwerve.robotName = "SplitSwerve";
            realSwerve.subsystem = "swerve";
            realSwerve.testType = LogTestType::SteerScrub;
            realSwerve.holdoutFraction = 0.25;

            auto baseCfg = Robot::Drivetrain::Model::SwerveDrivetrainConfig::CreateMK5nR3Reference();
            const Actuation::BatteryModel bat(12.6, 0.018, 1.5);
            for (int i = 0; i <= 150; ++i)
            {
                CalibrationLogSample s;
                s.timestampS = i * 0.01;
                s.batteryVoltageV = 12.4;
                s.chassisX_m = 0.5 * s.timestampS;
                s.chassisYawRad = 0.3 * s.timestampS;
                for (size_t m = 0; m < 4; ++m)
                {
                    s.steerCmds[m].mode = Control::MotorControlMode::Voltage;
                    s.steerCmds[m].demand = 5.0;
                    s.steerPosRad[m] = 1.2 * s.timestampS;
                    s.drivePosRad[m] = 4.0 * s.timestampS;
                }
                realSwerve.samples.push_back(s);
            }

            const auto replay = ReplayRunner::ReplaySwerve(baseCfg, bat, realSwerve, true);
            const auto simBundle = CalibrationPoseReconstructor::ReplayResultToBundle(realSwerve, replay);
            TEST_EXPECT_TRUE(ctx, simBundle.samples.size() == realSwerve.samples.size());

            const auto rSample = CalibrationPoseReconstructor::SampleBundleAtTime(realSwerve, 1.0);
            const auto sSample = CalibrationPoseReconstructor::SampleBundleAtTime(simBundle, 1.0);
            const auto rScene = CalibrationPoseReconstructor::ReconstructScene(nullptr, nullptr, rSample, LogTestType::SteerScrub, true);
            const auto sScene = CalibrationPoseReconstructor::ReconstructScene(nullptr, nullptr, sSample, LogTestType::SteerScrub, true);

            TEST_EXPECT_TRUE(ctx, glm::length(rScene.chassisPosWorld) > 0.3f);
            TEST_EXPECT_TRUE(ctx, !rScene.primitives.empty() && !sScene.primitives.empty());
            TEST_EXPECT_NEAR(ctx, rScene.modules[0].steerAngleRad, 1.2, 1e-4);
            TEST_EXPECT_NEAR(ctx, rScene.modules[0].wheelRollRad, 4.0, 1e-4);
        }

        // 3. Verify Reference2026 CAD robot directory loads read-only & articulates cleanly if present
        {
            const std::filesystem::path refDir = "FRCBananaSim/Resources/Robots/Reference2026";
            if (std::filesystem::exists(refDir / "manifest.json"))
            {
                Robot::Schema::RobotSchemaLoader loader;
                TEST_EXPECT_TRUE(ctx, loader.LoadManifestFromFile((refDir / "manifest.json").string()));
                TEST_EXPECT_TRUE(ctx, loader.LoadSidecarFromFile((refDir / "sidecar.json").string()));
                const auto& man = loader.GetManifest();
                const auto& side = loader.GetSidecar();
                CalibrationLogSample s;
                s.chassisX_m = 1.2;
                s.chassisY_m = -0.4;
                s.steerPosRad[0] = 0.75;
                const auto refScene = CalibrationPoseReconstructor::ReconstructScene(&man, &side, s, LogTestType::SteerScrub, true);
                TEST_EXPECT_TRUE(ctx, refScene.primitives.size() >= 12);
                const float dx = refScene.chassisPosWorld.x - 0.4f;
                const float dz = refScene.chassisPosWorld.z - 1.2f;
                TEST_EXPECT_TRUE(ctx, std::hypot(dx, dz) < 0.05f);
                // Floor-origin CAD base_link sits at carpet y = 0, with wheel hubs at +wheelRadius
                TEST_EXPECT_NEAR(ctx, refScene.chassisPosWorld.y, 0.0, 1e-4);
                TEST_EXPECT_NEAR(ctx, refScene.modules[0].hubWorld.y, side.swerve.wheelRadiusM, 1e-4);
            }
        }

        // 4. Verify Robot Comp 2 keeps base_link at y = 0 and wheel hubs aligned with CAD MK5n wheels
        {
            const std::filesystem::path rc2Dir = "FRCBananaSim/Resources/Robots/Robot Comp 2";
            if (std::filesystem::exists(rc2Dir / "manifest.json"))
            {
                Robot::Schema::RobotSchemaLoader loader;
                TEST_EXPECT_TRUE(ctx, loader.LoadManifestFromFile((rc2Dir / "manifest.json").string()));
                TEST_EXPECT_TRUE(ctx, loader.LoadSidecarFromFile((rc2Dir / "sidecar.json").string()));
                const auto& man = loader.GetManifest();
                const auto& side = loader.GetSidecar();
                CalibrationLogSample s;
                const auto rc2Scene = CalibrationPoseReconstructor::ReconstructScene(&man, &side, s, LogTestType::FullSwerve, true);
                TEST_EXPECT_NEAR(ctx, rc2Scene.chassisPosWorld.y, 0.0, 1e-4);
                TEST_EXPECT_NEAR(ctx, rc2Scene.modules[0].hubWorld.y, 0.0508, 1e-4);
                // FrontLeft module NWU (+0.3143, +0.2508) -> GL (-0.2508, +0.0508, +0.3143)
                TEST_EXPECT_NEAR(ctx, rc2Scene.modules[0].hubWorld.x, -0.250825, 1e-3);
                TEST_EXPECT_NEAR(ctx, rc2Scene.modules[0].hubWorld.z,  0.314325, 1e-3);
                const auto* wheelPrim = FindFirstByTag(rc2Scene, "wheel");
                TEST_EXPECT_TRUE(ctx, wheelPrim != nullptr && wheelPrim->ownerLinkName == "base_link");
            }
        }
    }
}
