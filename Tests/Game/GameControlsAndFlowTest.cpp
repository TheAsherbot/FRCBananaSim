#include "Game/GameControlsAndFlowTest.h"

#include "Core/SimulationWorld.h"
#include "Field/FieldLoader.h"
#include "Field/FieldSchema.h"
#include "Game/AnalyticalLimelight.h"
#include "Game/AssetDiscovery.h"
#include "Game/GameCameras.h"
#include "Game/GameInput.h"
#include "Game/GameSettings.h"
#include "Game/MatchFlow.h"
#include "Game/ShotLaunchAssist.h"
#include "Game/RobotLogic/AutoAim.h"
#include "Game/RobotLogic/DriveModule.h"
#include "Game/RobotLogic/IntakeModule.h"
#include "Game/RobotLogic/ShooterModule.h"
#include "Game/RobotLogic/TurretModule.h"
#include "Physics/Components/JointComponent.h"
#include "Playground/RobotSession.h"
#include "Renderer/Camera.h"
#include "Renderer/Input.h"
#include "Robot/LinkFrame.h"
#include "Robot/DeviceSlotMap.h"
#include "Robot/Schema/MaterialLibrary.h"
#include "Robot/Schema/RobotSidecarSerializer.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "VR/VrTypes.h"

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>

namespace FRCBananaSim::Tests
{
    using namespace FRCBananaSim::Game;

    void RunGameControlsAndFlowTest(TestContext& ctx)
    {
        std::cout << "[TEST] GameControlsAndFlowTest: settings/Oculus input/match flow\n";

        // 1. GameSettings defaults, serialization round-trip, fallback & resets.
        {
            GameSettings d;
            TEST_EXPECT_EQ(ctx, d.qualityIndex, 1);
            TEST_EXPECT_TRUE(ctx, d.fieldCentric);
            TEST_EXPECT_EQ(ctx, d.cameraIndex, 4);
            TEST_EXPECT_FALSE(ctx, d.vrEnabled);
            TEST_EXPECT_EQ(ctx, d.keyForward, GLFW_KEY_W);
            TEST_EXPECT_EQ(ctx, d.keyShoot, GLFW_KEY_SPACE);
            TEST_EXPECT_TRUE(ctx, d.ctrlIntake == ControllerControl::LeftTrigger);
            TEST_EXPECT_TRUE(ctx, d.ctrlShoot == ControllerControl::RightTrigger);

            GameSettings custom;
            custom.qualityIndex = 3;
            custom.fieldCentric = false;
            custom.cameraIndex = 2;
            custom.vrEnabled = true;
            custom.vrSeated = true;
            custom.keyForward = GLFW_KEY_UP;
            custom.keyBackward = GLFW_KEY_DOWN;
            custom.keyIntake = GLFW_KEY_Q;
            custom.keyShoot = GLFW_KEY_E;
            custom.keyCycleCameraPrev = GLFW_KEY_B;
            custom.ctrlIntake = ControllerControl::LeftBumperOrGrip;
            custom.ctrlShoot = ControllerControl::ButtonX;
            custom.ctrlLiftIntake = ControllerControl::RightBumperOrGrip;
            custom.ctrlSwapSticks = true;
            custom.ctrlInvertForward = true;
            custom.ctrlInvertRotate = true;
            custom.ctrlDeadband = 0.20;
            custom.ctrlTriggerThreshold = 0.45;

            const GameSettings round = ParseGameSettings(SerializeGameSettings(custom));
            TEST_EXPECT_EQ(ctx, round.qualityIndex, 3);
            TEST_EXPECT_FALSE(ctx, round.fieldCentric);
            TEST_EXPECT_EQ(ctx, round.cameraIndex, 2);
            TEST_EXPECT_TRUE(ctx, round.vrEnabled);
            TEST_EXPECT_TRUE(ctx, round.vrSeated);
            TEST_EXPECT_EQ(ctx, round.keyForward, GLFW_KEY_UP);
            TEST_EXPECT_EQ(ctx, round.keyBackward, GLFW_KEY_DOWN);
            TEST_EXPECT_EQ(ctx, round.keyIntake, GLFW_KEY_Q);
            TEST_EXPECT_EQ(ctx, round.keyShoot, GLFW_KEY_E);
            TEST_EXPECT_EQ(ctx, round.keyCycleCameraPrev, GLFW_KEY_B);
            TEST_EXPECT_TRUE(ctx, round.ctrlIntake == ControllerControl::LeftBumperOrGrip);
            TEST_EXPECT_TRUE(ctx, round.ctrlShoot == ControllerControl::ButtonX);
            TEST_EXPECT_TRUE(ctx, round.ctrlLiftIntake == ControllerControl::RightBumperOrGrip);
            TEST_EXPECT_TRUE(ctx, round.ctrlSwapSticks);
            TEST_EXPECT_TRUE(ctx, round.ctrlInvertForward);
            TEST_EXPECT_TRUE(ctx, round.ctrlInvertRotate);
            TEST_EXPECT_NEAR(ctx, round.ctrlDeadband, 0.20, 1e-6);
            TEST_EXPECT_NEAR(ctx, round.ctrlTriggerThreshold, 0.45, 1e-6);

            // Clamping and corrupt-value fallback
            const GameSettings clamped = ParseGameSettings(
                "quality=99\ncamera=-2\nctrl_deadband=0.9\nctrl_trigger_threshold=0.01\n");
            TEST_EXPECT_EQ(ctx, clamped.qualityIndex, 3);
            TEST_EXPECT_EQ(ctx, clamped.cameraIndex, 0);
            TEST_EXPECT_NEAR(ctx, clamped.ctrlDeadband, 0.45, 1e-6);
            TEST_EXPECT_NEAR(ctx, clamped.ctrlTriggerThreshold, 0.10, 1e-6);

            const GameSettings corrupt = ParseGameSettings(
                "quality=banana\nkey_forward=W\nctrl_shoot=invalid_btn\n");
            TEST_EXPECT_EQ(ctx, corrupt.qualityIndex, 1);
            TEST_EXPECT_EQ(ctx, corrupt.keyForward, GLFW_KEY_W);
            TEST_EXPECT_TRUE(ctx, corrupt.ctrlShoot == ControllerControl::RightTrigger);

            GameSettings resetTest = custom;
            resetTest.ResetKeyboardDefaults();
            TEST_EXPECT_EQ(ctx, resetTest.keyForward, GLFW_KEY_W);
            TEST_EXPECT_EQ(ctx, resetTest.keyCycleCameraPrev, -1);
            resetTest.ResetControllerDefaults();
            TEST_EXPECT_TRUE(ctx, resetTest.ctrlIntake == ControllerControl::LeftTrigger);
            TEST_EXPECT_FALSE(ctx, resetTest.ctrlSwapSticks);
        }

        // 2. Oculus Touch VR controller input & configurable rebindings
        {
            Renderer::Input nullInput;
            GameInput gi;
            GameSettings gs;
            gs.ctrlIntake = ControllerControl::LeftBumperOrGrip;
            gs.ctrlShoot = ControllerControl::ButtonX;
            gs.ctrlLiftIntake = ControllerControl::RightTrigger;
            gs.ctrlFeedBall = ControllerControl::LeftTrigger;
            gs.ctrlCycleCameraNext = ControllerControl::RightBumperOrGrip;
            gs.ctrlCycleCameraPrev = ControllerControl::None;
            gs.ctrlRecenterVr = ControllerControl::LeftStickClick;

            VR::VrControllerState left{};
            VR::VrControllerState right{};
            left.active = true;
            right.active = true;

            // OpenXR thumbstick: +Y is forward, -X is left -> driveForward > 0, driveLeft > 0.
            left.thumbstick = { -0.5f, 0.8f };
            right.thumbstick = { 0.6f, 0.0f }; // +X right -> negative CCW rotate
            left.gripValue = 0.85f;
            left.gripPressed = true;
            left.primaryButton = true;   // X on left Touch
            right.triggerValue = 0.90f;  // rebound liftIntake
            left.triggerValue = 0.80f;   // rebound feedBall (edge!)
            right.gripValue = 0.80f;     // rebound cycleCameraNext (edge!)
            left.thumbstickClick = true; // rebound recenterVr (edge!)
            left.menuButton = true;      // pause (edge!)

            const GameActions act1 = gi.Poll(nullInput, nullptr, gs, &left, &right, false);
            TEST_EXPECT_TRUE(ctx, act1.vrControllerConnected);
            TEST_EXPECT_FALSE(ctx, act1.controllerConnected);
            TEST_EXPECT_TRUE(ctx, act1.driveForward > 0.5);
            TEST_EXPECT_TRUE(ctx, act1.driveLeft > 0.2);
            TEST_EXPECT_TRUE(ctx, act1.rotate < -0.3);
            TEST_EXPECT_TRUE(ctx, act1.intake);
            TEST_EXPECT_TRUE(ctx, act1.shoot);
            TEST_EXPECT_TRUE(ctx, act1.liftIntake);
            TEST_EXPECT_TRUE(ctx, act1.feedBall);
            TEST_EXPECT_EQ(ctx, act1.cycleCamera, 1);
            TEST_EXPECT_TRUE(ctx, act1.recenterVr);
            TEST_EXPECT_TRUE(ctx, act1.pause);

            // Next frame with same held buttons: edge flags must clear while held states persist
            const GameActions act2 = gi.Poll(nullInput, nullptr, gs, &left, &right, false);
            TEST_EXPECT_TRUE(ctx, act2.intake);
            TEST_EXPECT_TRUE(ctx, act2.shoot);
            TEST_EXPECT_FALSE(ctx, act2.feedBall);
            TEST_EXPECT_EQ(ctx, act2.cycleCamera, 0);
            TEST_EXPECT_FALSE(ctx, act2.recenterVr);
            TEST_EXPECT_FALSE(ctx, act2.pause);

            // While interacting with VR HUD laser pointer (blockVrTriggersForUi=true),
            // VR triggers must not actuate robot mechanisms (while held grips/face buttons still behave normally).
            const GameActions actUiBlocked = gi.Poll(nullInput, nullptr, gs, &left, &right, true);
            TEST_EXPECT_FALSE(ctx, actUiBlocked.liftIntake);
            TEST_EXPECT_TRUE(ctx, actUiBlocked.shoot);

            // Swapped sticks & axis inversion
            GameSettings swapCfg = gs;
            swapCfg.ctrlSwapSticks = true;
            swapCfg.ctrlInvertForward = true;
            swapCfg.ctrlInvertRotate = true;
            VR::VrControllerState leftSwap{};
            VR::VrControllerState rightSwap{};
            leftSwap.active = true;
            rightSwap.active = true;
            rightSwap.thumbstick = { 0.0f, 0.7f };  // now drives forward (inverted -> negative)
            leftSwap.thumbstick = { 0.6f, 0.0f };   // now rotates (inverted -> positive!)
            const GameActions actSwap = gi.Poll(nullInput, nullptr, swapCfg, &leftSwap, &rightSwap, false);
            TEST_EXPECT_TRUE(ctx, actSwap.driveForward < -0.4);
            TEST_EXPECT_TRUE(ctx, actSwap.rotate > 0.3);

            // Controller active with thumbstick/buttons even if 6DOF aimPoseValid dropped (hand resting out of FOV)
            // and pressing right B (secondaryButton) does not trigger recenterVr (default R3).
            VR::VrControllerState leftNoPose{};
            VR::VrControllerState rightB{};
            leftNoPose.active = true;
            leftNoPose.aimPoseValid = false;
            leftNoPose.thumbstick = { 0.0f, 0.9f };
            rightB.active = true;
            rightB.aimPoseValid = true;
            rightB.secondaryButton = true;
            rightB.recenterJustPressed = true;
            const GameActions actBOnly = gi.Poll(nullInput, nullptr, GameSettings{}, &leftNoPose, &rightB, false);
            TEST_EXPECT_TRUE(ctx, actBOnly.driveForward > 0.7);
            TEST_EXPECT_TRUE(ctx, actBOnly.liftIntake);
            TEST_EXPECT_FALSE(ctx, actBOnly.recenterVr);

            TEST_EXPECT_TRUE(ctx, std::string(GameInput::KeyDisplayName(GLFW_KEY_SPACE)) == "Space");
            TEST_EXPECT_TRUE(ctx, std::string(GameInput::KeyDisplayName(-1)) == "Unbound");
        }

        // 3. MatchFlow with REBUILT Block_Field: 5s AutoGrace and driver lockout during Auto + AutoGrace
        {
            Field::FieldManifest rebuilt;
            std::string err;
            std::string rPath = "FRCBananaSim/Resources/Fields/REBUILT Block_Field/field.json";
            if (!std::filesystem::exists(rPath)) rPath = "../" + rPath;
            TEST_EXPECT_TRUE(ctx, Field::LoadFieldManifest(rPath, rebuilt, err));
            if (Field::LoadFieldManifest(rPath, rebuilt, err))
            {
                const auto& t = rebuilt.matchTiming;
                TEST_EXPECT_NEAR(ctx, t.postAutoGraceS, 5.0, 1e-6);
                TEST_EXPECT_NEAR(ctx, MatchFlow::TotalDurationS(t), 165.0, 1e-6);

                // Auto (0..20s): driver CAN drive in Auto
                TEST_EXPECT_TRUE(ctx, MatchFlow::IsAutonomous(t, 10.0));
                TEST_EXPECT_FALSE(ctx, MatchFlow::IsAutoGrace(t, 10.0));
                TEST_EXPECT_TRUE(ctx, MatchFlow::DriverControlAllowed(t, 10.0));

                // 5s AutoGrace (20..25s): driver MUST NOT drive
                TEST_EXPECT_FALSE(ctx, MatchFlow::IsAutonomous(t, 22.5));
                TEST_EXPECT_TRUE(ctx, MatchFlow::IsAutoGrace(t, 22.5));
                TEST_EXPECT_FALSE(ctx, MatchFlow::DriverControlAllowed(t, 20.1));
                TEST_EXPECT_FALSE(ctx, MatchFlow::DriverControlAllowed(t, 24.9));

                // Transition Shift starts at 25.0s: driver allowed
                TEST_EXPECT_FALSE(ctx, MatchFlow::IsAutoGrace(t, 25.1));
                TEST_EXPECT_TRUE(ctx, MatchFlow::DriverControlAllowed(t, 25.1));

                // End Game (135..165s, 30s): still active at 155.0s, finished at 165.0s
                TEST_EXPECT_EQ(ctx, MatchFlow::PhaseLabel(t, 155.0), std::string("End Game"));
                TEST_EXPECT_FALSE(ctx, MatchFlow::IsFinished(t, 155.0));
                TEST_EXPECT_TRUE(ctx, MatchFlow::DriverControlAllowed(t, 155.0));

                // End of match (165.0s): driver locked out
                TEST_EXPECT_TRUE(ctx, MatchFlow::IsFinished(t, 165.0));
                TEST_EXPECT_FALSE(ctx, MatchFlow::DriverControlAllowed(t, 165.0));
            }
        }

        // 4. IntakeModule toggle: B-R / E folds up on first press and back down on second press
        {
            RobotLogic::IntakeModule intake;
            intake.pivot.present = true;
            intake.pivot.motorSlot = 10;
            intake.pivot.gearRatio = 81.0;
            intake.pivot.hasLimits = true;
            intake.pivot.minJointRad = 0.0;
            intake.pivot.maxJointRad = 2.7;

            Control::SimInputs inputs{};
            Control::SimOutputs outputs{};

            // Starts deployed (minJointRad = 0.0)
            intake.Apply(false, false, outputs, inputs);
            TEST_EXPECT_TRUE(ctx, intake.GetStatus().deployedTarget);

            // Hold press -> folds up once even across multiple ticks
            for (int step = 0; step < 5; ++step)
            {
                inputs = Control::SimInputs{};
                intake.Apply(false, true, outputs, inputs);
                TEST_EXPECT_FALSE(ctx, intake.GetStatus().deployedTarget);
            }
            const double upDemand = inputs.motorCommands[10].demand;
            TEST_EXPECT_TRUE(ctx, upDemand > 1.0);

            // Release -> stays up
            inputs = Control::SimInputs{};
            intake.Apply(false, false, outputs, inputs);
            TEST_EXPECT_FALSE(ctx, intake.GetStatus().deployedTarget);

            // Second press -> folds back down cleanly
            for (int step = 0; step < 3; ++step)
            {
                inputs = Control::SimInputs{};
                intake.Apply(false, true, outputs, inputs);
                TEST_EXPECT_TRUE(ctx, intake.GetStatus().deployedTarget);
            }
            TEST_EXPECT_TRUE(ctx, inputs.motorCommands[10].demand < 1.0);

            // Fold up again, then intakeHeld auto-deploys
            intake.Apply(false, false, outputs, inputs);
            intake.Apply(false, true, outputs, inputs);
            TEST_EXPECT_FALSE(ctx, intake.GetStatus().deployedTarget);
            intake.Apply(true, false, outputs, inputs);
            TEST_EXPECT_TRUE(ctx, intake.GetStatus().deployedTarget);
        }

        // 5. AutoAim accuracy (< 2cm 3D miss across stationary and 4m/s SOTM shots)
        {
            RobotLogic::AutoAim aim;
            const RobotLogic::Vec3 hub{ 4.62, 4.10, 1.83 };
            struct ShotCase { RobotLogic::Vec3 pos; double yawDeg; RobotLogic::Vec3 vel; };
            const ShotCase shotCases[] = {
                { { 2.62, 4.10, 0.0 }, 0.0, { 0.0, 0.0, 0.0 } },
                { { 1.12, 4.10, 0.0 }, 0.0, { 0.0, 0.0, 0.0 } },
                { { -1.88, 4.10, 0.0 }, 0.0, { 0.0, 0.0, 0.0 } },
                { { 1.12, 4.10, 0.0 }, 0.0, { 2.0, 0.0, 0.0 } },
                { { 1.12, 4.10, 0.0 }, 0.0, { 0.0, 2.0, 0.0 } },
                { { 1.12, 2.10, 0.0 }, 20.0, { 2.12, 2.12, 0.0 } },
                { { 0.12, 4.10, 0.0 }, 0.0, { 4.0, 0.0, 0.0 } },
            };
            for (const auto& sc : shotCases)
            {
                RobotLogic::AutoAim::Input in;
                in.robotPosNwu = sc.pos;
                in.robotYawRad = sc.yawDeg * RobotLogic::kPi / 180.0;
                in.chassisVelNwu = sc.vel;
                in.targetNwu = hub;
                in.hasBotpose = true;
                const auto sol = aim.Solve(in);
                TEST_EXPECT_TRUE(ctx, sol.valid);
                const double az = in.robotYawRad + sol.turretAzimuthRad;
                const double elev = aim.config.baseElevationRadEstimate +
                    aim.config.hoodSignEstimate * sol.hoodJointRad;
                const RobotLogic::Vec3 rv{
                    sol.exitSpeedMps * std::cos(elev) * std::cos(az),
                    sol.exitSpeedMps * std::cos(elev) * std::sin(az),
                    sol.exitSpeedMps * std::sin(elev) };
                const RobotLogic::Vec3 gv{
                    rv.x + sc.vel.x, rv.y + sc.vel.y, rv.z + sc.vel.z };
                const RobotLogic::Vec3 shooter{
                    sc.pos.x + aim.config.shooterOffsetRobotM_Estimate.x,
                    sc.pos.y + aim.config.shooterOffsetRobotM_Estimate.y,
                    sc.pos.z + aim.config.shooterOffsetRobotM_Estimate.z };
                RobotLogic::Vec3 crossPos{}, crossVel{};
                double flightS = 0.0;
                TEST_EXPECT_TRUE(ctx, aim.IntegrateToPlane(shooter, gv, rv, hub.z, crossPos, crossVel, flightS));
                const double miss = std::hypot(crossPos.x - hub.x, crossPos.y - hub.y);
                TEST_EXPECT_TRUE(ctx, miss < 0.02);
            }

            // Distance sweep: flywheel velocity AND hood angle must both scale automatically with distance
            {
                RobotLogic::AutoAim::Input nearIn{ { 2.62, 4.10, 0.0 }, 0.0, { 0.0, 0.0, 0.0 }, hub, true };
                RobotLogic::AutoAim::Input farIn{ { -0.88, 4.10, 0.0 }, 0.0, { 0.0, 0.0, 0.0 }, hub, true };
                const auto solNear = aim.Solve(nearIn);
                const auto solFar = aim.Solve(farIn);
                TEST_EXPECT_TRUE(ctx, solNear.valid && solFar.valid);
                TEST_EXPECT_TRUE(ctx, solFar.exitSpeedMps > solNear.exitSpeedMps + 1.5);
                TEST_EXPECT_TRUE(ctx, solFar.hoodJointRad > solNear.hoodJointRad + 0.05);
            }
        }

        // 6. End-to-end SimulationWorld: field-centric driving while rotated + Limelight/AutoAim + Shooter feeding
        {
            std::string rootDir = "FRCBananaSim/Resources";
            if (!std::filesystem::exists(rootDir)) rootDir = "../FRCBananaSim/Resources";
            const std::filesystem::path robotDir = std::filesystem::path(rootDir) / "Robots" / "Robot Comp 2";
            const std::filesystem::path fieldDir = std::filesystem::path(rootDir) / "Fields" / "REBUILT Block_Field";
            if (std::filesystem::exists(robotDir / "manifest.json") &&
                std::filesystem::exists(fieldDir / "field.json"))
            {
                Core::SimulationWorld world;
                TEST_EXPECT_TRUE(ctx, world.Initialize(true));

                Core::RobotSlotConfig slotCfg;
                slotCfg.enabled = true;
                slotCfg.allianceStation = Control::AllianceStation::Blue2;
                slotCfg.paths.manifestPath = (robotDir / "manifest.json").string();
                slotCfg.paths.sidecarPath = (robotDir / "sidecar.json").string();
                slotCfg.hasExplicitStartPose = false;
                slotCfg.enableTransports = false;
                std::string slotErr, fieldErr;
                TEST_EXPECT_TRUE(ctx, world.ConfigureRobotSlot(0, slotCfg, slotErr));
                TEST_EXPECT_TRUE(ctx, world.LoadFieldFromFile((fieldDir / "field.json").string(), fieldErr));

                auto* slot = world.GetSlot(0);
                TEST_EXPECT_TRUE(ctx, slot != nullptr);
                if (slot)
                {
                    auto& scene = world.GetScene();
                    const auto& fm = world.GetFieldManifest();
                    const double fl = fm.fieldLengthM > 0.0 ? fm.fieldLengthM : 16.54;
                    const double fw = fm.fieldWidthM > 0.0 ? fm.fieldWidthM : 8.21;

                    auto lowerStr = [](std::string s) {
                        std::transform(s.begin(), s.end(), s.begin(),
                            [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                        return s;
                    };

                    RobotLogic::DriveModule drive;
                    drive.fieldCentric = true;
                    drive.fieldReferenceYawRad = 0.0;
                    RobotLogic::IntakeModule intake;
                    RobotLogic::ShooterModule shooter;
                    RobotLogic::TurretModule turret;
                    RobotLogic::AutoAim autoAim;

                    for (const auto& cfg : slot->loadedSidecar.mechanisms)
                    {
                        RobotLogic::MechanismBinding b;
                        b.name = cfg.name;
                        b.gearRatio = cfg.gearRatio > 0.0 ? cfg.gearRatio : 1.0;
                        b.rollerRadiusM = cfg.rollerRadiusM;
                        for (const auto& r : slot->loadedSidecar.rollers)
                            if (r.mechanism == cfg.name) b.rollerRadiusM = std::max(b.rollerRadiusM, r.radiusM);
                        auto meIt = slot->robot.mechanismEntities.find(cfg.name);
                        if (meIt == slot->robot.mechanismEntities.end()) continue;
                        using namespace Robot::Mechanisms::Components;
                        if (auto* arm = scene.GetComponent<ArmComponent>(meIt->second))
                        {
                            b.present = true;
                            b.gearRatio = arm->gearRatio > 0.0 ? arm->gearRatio : b.gearRatio;
                            b.isServo = arm->actuatorType == ActuatorType::Servo || cfg.actuatorType == "servo";
                            b.pwmChannel = arm->pwmChannel;
                            b.motorSlot = arm->GetPrimaryMotorSlot();
                            if (arm->jointEntity != Core::ECS::Core::invalidEntity)
                            {
                                if (auto* jc = scene.GetComponent<Physics::Components::JointComponent>(arm->jointEntity))
                                {
                                    b.hasLimits = jc->hasLimits;
                                    b.minJointRad = jc->minLimit;
                                    b.maxJointRad = jc->maxLimit;
                                }
                            }
                        }
                        else if (auto* fwc = scene.GetComponent<FlywheelComponent>(meIt->second))
                        {
                            b.present = true;
                            b.gearRatio = fwc->gearRatio > 0.0 ? fwc->gearRatio : b.gearRatio;
                            b.motorSlot = fwc->GetPrimaryMotorSlot();
                            if (b.rollerRadiusM <= 0.0) b.rollerRadiusM = fwc->rollerRadiusM;
                        }
                        if (!b.present) continue;
                        const std::string role = lowerStr(cfg.role);
                        const std::string lName = lowerStr(cfg.name);
                        if (role == "turret" && !turret.turret.present) turret.turret = b;
                        else if (lName.find("hood") != std::string::npos && !shooter.hood.present) shooter.hood = b;
                        else if (role == "flywheel" && !shooter.flywheel.present) shooter.flywheel = b;
                        else if (role == "intake")
                        {
                            if (lName.find("funnel") != std::string::npos)
                            {
                                b.directionSign = 1.0;
                                shooter.feedRollers.push_back(b);
                            }
                            else if (lName.find("basket") != std::string::npos)
                            {
                                b.directionSign = -1.0;
                                intake.rollers.push_back(b);
                                shooter.feedRollers.push_back(b);
                            }
                            else
                            {
                                b.directionSign = (lName.find("back") != std::string::npos) ? -1.0 : 1.0;
                                intake.rollers.push_back(b);
                            }
                        }
                    }
                    if (shooter.hood.present && shooter.hood.hasLimits)
                    {
                        autoAim.config.hoodMinJointRad = shooter.hood.minJointRad;
                        autoAim.config.hoodMaxJointRad = shooter.hood.maxJointRad;
                    }
                    autoAim.config.hasTurret = turret.turret.present;
                    autoAim.config.turretMinAzimuthRad = turret.MinAzimuthRad();
                    autoAim.config.turretMaxAzimuthRad = turret.MaxAzimuthRad();

                    RobotLogic::Vec3 hub{ 5.0, 3.84, 1.0 };
                    for (const auto& z : fm.scoringZones)
                    {
                        if (z.alliance == "Blue" && z.type == "PieceEntersZone")
                        {
                            hub = { z.centerM.x, z.centerM.y, z.centerM.z };
                            break;
                        }
                    }

                    AnalyticalLimelight limelight;
                    Field::AprilTagLayout tags;
                    std::string tagErr;
                    if (Field::LoadAprilTagLayout(fieldDir / "apriltags.json", tags, tagErr))
                    {
                        for (const auto& tg : tags.tags)
                            limelight.tags.push_back(AnalyticalTag{ tg.id, { tg.pos.x, tg.pos.y, tg.pos.z }, tg.yawDeg });
                    }
                    for (const auto& cam : slot->loadedSidecar.cameras)
                    {
                        if (cam.name == "limelight-main")
                        {
                            limelight.config.mountOffsetRobotM = { cam.mountOffsetM.x, cam.mountOffsetM.y, cam.mountOffsetM.z };
                            const glm::dvec3 fwd = glm::normalize(cam.mountRotationQuat) * glm::dvec3(1.0, 0.0, 0.0);
                            limelight.config.mountYawRad = std::atan2(fwd.y, fwd.x);
                            limelight.config.mountPitchRad = std::asin(std::clamp(fwd.z, -1.0, 1.0));
                            limelight.config.horizontalFovDeg = cam.intrinsics.horizontalFovDeg;
                            limelight.config.verticalFovDeg = cam.intrinsics.verticalFovDeg;
                            break;
                        }
                    }

                    world.TeleportRobot(0, glm::dvec3(2.8, 3.84, 0.002), 0.0, true);
                    double simT = 0.0;
                    double nextSolve = 0.0;
                    RobotLogic::AutoAim::Solution sol;
                    AnalyticalLimelight::Estimate est;
                    double holdAz = 0.0;

                    ShotLaunchAssistState launchAssist;
                    auto stepBot = [&](const GameActions& act, double dt) {
                        simT += dt;
                        Control::SimInputs inp{};
                        inp.robotEnabled = true;
                        inp.dsAttached = true;
                        inp.allianceStation = Control::AllianceStation::Blue2;
                        if (slot->robot.dispatcher) slot->robot.dispatcher->SeedInputLimits(inp);
                        const auto cw = Robot::LinkFrame::GetWorld(scene, slot->robot.chassisEntity, &world.GetJoltContext());
                        const RobotLogic::DriveModule::ActualMotion actualMotion{
                            cw.linearVelocity.z, cw.linearVelocity.x, slot->outputs.gyroYawRate };
                        drive.Apply(act, slot->outputs.gyroYaw, slot->loadedSidecar, slot->outputs, inp, dt, &actualMotion);
                        const glm::dvec3 posNwu = Field::FieldCoords::EngineToWpiNwu(glm::dvec3(cw.position), fl, fw);
                        est = limelight.Update(simT, { posNwu.x, posNwu.y, 0.0 }, slot->outputs.gyroYaw);
                        if (simT >= nextSolve)
                        {
                            nextSolve = simT + 0.04;
                            RobotLogic::AutoAim::Input ai;
                            ai.robotPosNwu = est.valid ? est.botposeNwu : RobotLogic::Vec3{ posNwu.x, posNwu.y, 0.0 };
                            ai.robotYawRad = est.valid ? est.botposeYawRad : slot->outputs.gyroYaw;
                            ai.chassisVelNwu = { cw.linearVelocity.z, cw.linearVelocity.x, cw.linearVelocity.y };
                            ai.targetNwu = hub;
                            ai.hasBotpose = true;
                            sol = autoAim.Solve(ai);
                            if (sol.valid) holdAz = sol.turretAzimuthRad;
                        }
                        intake.Apply(act.intake, act.liftIntake && !act.shoot, slot->outputs, inp);
                        turret.Apply(holdAz, slot->outputs, inp);
                        RobotLogic::ShooterModule::Command sc;
                        sc.spinUp = true; // matches GameApp: flywheel stays spun up while active
                        sc.feedRequested = act.shoot;
                        sc.turretOnTarget = act.shoot;
                        sc.targetExitSpeedMps = sol.valid ? sol.exitSpeedMps : 8.0;
                        sc.targetHoodJointRad = sol.valid ? sol.hoodJointRad : 0.1;
                        shooter.Apply(sc, dt, slot->outputs, inp);
                        world.SetSlotDirectInputs(0, inp);
                        world.Step(dt);
                        const double wheelSurf =
                            std::abs(shooter.GetStatus().actualFlywheelJointRadPerSec) *
                            shooter.flywheel.rollerRadiusM;
                        StepShotLaunchAssist(
                            world, slot->robot.chassisEntity, autoAim, sol,
                            hub, true, act.shoot, wheelSurf,
                            simT, dt, fl, fw,
                            launchAssist, shooter.config.exitSpeedRatioEstimate);
                    };

                    // Spin CCW + drive forward briefly -> gyroYaw must change, then field-centric forward still moves +X
                    GameActions spinAct;
                    spinAct.rotate = 0.8;
                    for (int k = 0; k < 120; ++k) stepBot(spinAct, 0.005); // 0.6s
                    TEST_EXPECT_TRUE(ctx, slot->outputs.gyroYaw > 0.25);

                    const auto cwBeforeDrive = Robot::LinkFrame::GetWorld(scene, slot->robot.chassisEntity, &world.GetJoltContext());
                    const glm::dvec3 nwuBeforeDrive = Field::FieldCoords::EngineToWpiNwu(glm::dvec3(cwBeforeDrive.position), fl, fw);
                    GameActions fwdAct;
                    fwdAct.driveForward = 0.8;
                    for (int k = 0; k < 120; ++k) stepBot(fwdAct, 0.005); // 0.6s field-centric +X
                    const auto cwAfterDrive = Robot::LinkFrame::GetWorld(scene, slot->robot.chassisEntity, &world.GetJoltContext());
                    const glm::dvec3 nwuAfterDrive = Field::FieldCoords::EngineToWpiNwu(glm::dvec3(cwAfterDrive.position), fl, fw);
                    TEST_EXPECT_TRUE(ctx, (nwuAfterDrive.x - nwuBeforeDrive.x) > 0.3);

                    // Verify turret sweep is [90, 270 deg] CCW:
                    // Forward target (+38 deg) must be out of stops; facing -90 deg (Right) puts hub at +128 deg CCW (in range).
                    RobotLogic::Vec3 rimTarget = hub;
                    {
                        double sx = 0.0, sy = 0.0, topZ = 0.0;
                        int cnt = 0;
                        for (const auto& col : fm.colliders)
                        {
                            std::string ln = lowerStr(col.name);
                            if (ln.find("hub") != std::string::npos && ln.find("rim") != std::string::npos &&
                                std::hypot(col.centerM.x - hub.x, col.centerM.y - hub.y) <= 1.5)
                            {
                                sx += col.centerM.x; sy += col.centerM.y;
                                topZ = std::max(topZ, col.centerM.z + col.halfExtentsM.z);
                                ++cnt;
                            }
                        }
                        if (cnt > 0) rimTarget = { sx / cnt, sy / cnt, topZ };
                    }
                    hub = rimTarget;
                    autoAim.config.shooterOffsetRobotM_Estimate = { -0.227, 0.0, 0.55 };

                    world.ClearAllGamePieces();
                    world.TeleportRobot(0, glm::dvec3(3.10, 2.70, 0.002), 0.0, true);
                    limelight.Reset();
                    shooter.Reset();
                    drive.Reset();
                    GameActions shootAct;
                    shootAct.shoot = true;
                    bool fedInBlindSpot = false;
                    for (int k = 0; k < 400; ++k) // 2.0s in blind spot
                    {
                        stepBot(shootAct, 0.005);
                        if (shooter.GetStatus().feeding) fedInBlindSpot = true;
                    }
                    TEST_EXPECT_TRUE(ctx, sol.valid);
                    TEST_EXPECT_FALSE(ctx, sol.turretInRange);
                    TEST_EXPECT_TRUE(ctx, fedInBlindSpot);

                    // Now rotate robot -90 deg (heading = -pi/2) -> hub at (4.53, 3.84) is ~+128 deg CCW (inside [90, 270 deg]):
                    world.TeleportRobot(0, glm::dvec3(3.10, 2.70, 0.002), -0.5 * 3.14159265358979323846, false);
                    limelight.Reset();
                    shooter.Reset();
                    drive.Reset();
                    bool fedAtLeastOnce = false;
                    for (int k = 0; k < 500; ++k) // 2.5s
                    {
                        stepBot(shootAct, 0.005);
                        if (shooter.GetStatus().feeding) fedAtLeastOnce = true;
                    }
                    TEST_EXPECT_TRUE(ctx, est.valid);
                    TEST_EXPECT_TRUE(ctx, sol.valid);
                    TEST_EXPECT_TRUE(ctx, sol.turretInRange);
                    TEST_EXPECT_TRUE(ctx, turret.GetStatus().onTarget);
                    TEST_EXPECT_TRUE(ctx, shooter.GetStatus().flywheelAtSpeed);
                    TEST_EXPECT_TRUE(ctx, shooter.GetStatus().hoodSettled);
                    TEST_EXPECT_TRUE(ctx, fedAtLeastOnce);

                    // Spawn one ball at front of BottomBasket (not under funnel) and verify intake -> basket -> funnel -> shot:
                    const glm::dvec3 bBasketFrontNwu(3.10, 2.70 - 0.05, 0.25);
                    auto ballBasket = world.SpawnFreeGamePiece(
                        glm::vec3(Field::FieldCoords::WpiNwuToEngine(bBasketFrontNwu, fl, fw)), glm::vec3(0.0f));
                    const glm::dvec3 bFloorNwu(3.10, 2.70 - 0.62, 0.0762);
                    auto ballFloor = world.SpawnFreeGamePiece(
                        glm::vec3(Field::FieldCoords::WpiNwuToEngine(bFloorNwu, fl, fw)), glm::vec3(0.0f));

                    GameActions intakeAct;
                    intakeAct.intake = true;
                    for (int k = 0; k < 200; ++k) stepBot(intakeAct, 0.005);
                    const auto pBasketAfterIntake = Field::FieldCoords::EngineToWpiNwu(
                        glm::dvec3(Robot::LinkFrame::GetWorld(scene, ballBasket, &world.GetJoltContext()).position), fl, fw);
                    const auto pFloorAfterIntake = Field::FieldCoords::EngineToWpiNwu(
                        glm::dvec3(Robot::LinkFrame::GetWorld(scene, ballFloor, &world.GetJoltContext()).position), fl, fw);
                    // Both balls must be pulled into the back (-Xrobot = +Yfield) of the basket during intake:
                    TEST_EXPECT_TRUE(ctx, pFloorAfterIntake.y > 2.55 && pFloorAfterIntake.z > 0.18);
                    TEST_EXPECT_TRUE(ctx, pBasketAfterIntake.y > 2.75);

                    glm::dvec3 exitVelNwu(0.0);
                    double maxZ = 0.0;
                    for (int k = 0; k < 400; ++k)
                    {
                        stepBot(shootAct, 0.005);
                        const auto lw = Robot::LinkFrame::GetWorld(scene, ballBasket, &world.GetJoltContext());
                        const auto pNwu = Field::FieldCoords::EngineToWpiNwu(glm::dvec3(lw.position), fl, fw);
                        if (pNwu.z > maxZ) maxZ = pNwu.z;
                        if (pNwu.z > 0.72 && std::hypot(exitVelNwu.x, exitVelNwu.y) < 0.1)
                            exitVelNwu = { lw.linearVelocity.z, lw.linearVelocity.x, lw.linearVelocity.y };
                    }
                    const double shotAzRad = std::atan2(exitVelNwu.y, exitVelNwu.x);
                    const double wantAzRad = std::atan2(hub.y - (2.70 + 0.227), hub.x - 3.10);
                    const double azErrDeg = std::abs(glm::degrees(RobotLogic::WrapPi(shotAzRad - wantAzRad)));
                    TEST_EXPECT_TRUE(ctx, maxZ > 1.3);
                    TEST_EXPECT_TRUE(ctx, azErrDeg < 10.0);

                    // Probe 8 hex-packed managed preloads in the basket feeding from 0 RPM standstill + MatchController scoring:
                    world.ResetFieldPieces();
                    auto* mc = world.GetMatchController();
                    TEST_EXPECT_TRUE(ctx, mc != nullptr);
                    if (mc)
                    {
                        mc->ClearScore();
                        mc->StartMatch();
                    }
                    const int scoreBefore = mc ? mc->Scoring().BlueScore() : 0;
                    world.TeleportRobot(0, glm::dvec3(3.10, 2.70, 0.002), -0.5 * 3.14159265358979323846, false);
                    limelight.Reset();
                    shooter.Reset();
                    drive.Reset();
                    const double xRows[3] = { -0.01, 0.125, 0.260 };
                    const double hYaw = -0.5 * 3.14159265358979323846;
                    const double cH = std::cos(hYaw), sH = std::sin(hYaw);
                    std::vector<Core::ECS::Core::Entity> preloads;
                    for (int r = 0; r < 3; ++r)
                    {
                        const int cols = (r % 2 == 0) ? 3 : 2;
                        for (int c = 0; c < cols; ++c)
                        {
                            const double lx = xRows[r];
                            const double ly = (c - (cols - 1) * 0.5) * 0.156;
                            const glm::dvec3 pNwu(3.10 + cH * lx - sH * ly, 2.70 + sH * lx + cH * ly, 0.248);
                            const size_t beforeCnt = world.GetManagedPieceEntities().size();
                            TEST_EXPECT_TRUE(ctx, world.SpawnManagedGamePiece("fuel", pNwu));
                            if (world.GetManagedPieceEntities().size() > beforeCnt)
                                preloads.push_back(world.GetManagedPieceEntities().back());
                        }
                    }
                    TEST_EXPECT_TRUE(ctx, preloads.size() == 8);
                    std::vector<double> maxZs(preloads.size(), 0.0);
                    std::vector<glm::dvec3> exitVels(preloads.size(), glm::dvec3(0.0));
                    int feedingSteps = 0;
                    for (int k = 0; k < 1400; ++k) // 7.0s
                    {
                        stepBot(shootAct, 0.005);
                        if (shooter.GetStatus().feeding) ++feedingSteps;
                        for (size_t idx = 0; idx < preloads.size(); ++idx)
                        {
                            const auto lw = Robot::LinkFrame::GetWorld(scene, preloads[idx], &world.GetJoltContext());
                            const auto pNwu = Field::FieldCoords::EngineToWpiNwu(glm::dvec3(lw.position), fl, fw);
                            if (pNwu.z > maxZs[idx]) maxZs[idx] = pNwu.z;
                            if (pNwu.z > 0.72 && glm::length(exitVels[idx]) < 0.1)
                                exitVels[idx] = { lw.linearVelocity.z, lw.linearVelocity.x, lw.linearVelocity.y };
                        }
                    }
                    int launched = 0;
                    for (double z : maxZs) if (z > 1.2) ++launched;
                    const int scoreAfter = mc ? mc->Scoring().BlueScore() : 0;
                    TEST_EXPECT_TRUE(ctx, feedingSteps > 1000);
                    TEST_EXPECT_TRUE(ctx, launched >= 6);
                    TEST_EXPECT_TRUE(ctx, launchAssist.assistedCount >= 6);
                    TEST_EXPECT_TRUE(ctx, scoreAfter >= 6);

                    // Verify from Blue2 spawn (heading = 0, hub in turret blind spot -> turret clamped at +90 deg left):
                    // launch assist must adjust power/arch WITHOUT redirecting velocity toward the hub.
                    launchAssist.Reset();
                    world.ResetFieldPieces();
                    if (mc) { mc->ClearScore(); mc->StartMatch(); }
                    const double startX = 3.30, startY = 4.01;
                    world.TeleportRobot(0, glm::dvec3(startX, startY, 0.002), 0.0, true);
                    limelight.Reset();
                    shooter.Reset();
                    drive.Reset();
                    for (int r = 0; r < 3; ++r)
                    {
                        const int cols = (r % 2 == 0) ? 3 : 2;
                        for (int c = 0; c < cols; ++c)
                        {
                            const double lx = xRows[r];
                            const double ly = (c - (cols - 1) * 0.5) * 0.156;
                            TEST_EXPECT_TRUE(ctx, world.SpawnManagedGamePiece("fuel",
                                glm::dvec3(startX + lx, startY + ly, 0.248)));
                        }
                    }
                    for (int k = 0; k < 1400; ++k) stepBot(shootAct, 0.005);
                    const int spawnScore = mc ? mc->Scoring().BlueScore() : 0;
                    TEST_EXPECT_TRUE(ctx, launchAssist.assistedCount >= 6);
                    TEST_EXPECT_EQ(ctx, spawnScore, 0);
                }
                world.Shutdown();
            }

        // 7. Camera::SetMouseLookEnabled(false) keeps orbit angles fixed when ProcessInput runs
        {
            Renderer::Camera cam;
            cam.SetMode(Renderer::Camera::Mode::Orbit);
            cam.orbitTarget = { 1.0f, 0.5f, 2.0f };
            cam.yawDegrees = 37.5f;
            cam.pitchDegrees = -22.0f;
            cam.orbitDistance = 4.2f;
            cam.SetMouseLookEnabled(false);
            Renderer::Input nullInput;
            cam.ProcessInput(nullInput, 0.016f);
            TEST_EXPECT_NEAR(ctx, cam.yawDegrees, 37.5, 1e-4);
            TEST_EXPECT_NEAR(ctx, cam.pitchDegrees, -22.0, 1e-4);
            TEST_EXPECT_NEAR(ctx, cam.orbitDistance, 4.2, 1e-4);

            // AssetDiscovery finds the repo Resources folder and rejects unrelated dirs
            const auto foundRes = FindGameResourcesDir({ std::filesystem::current_path() });
            TEST_EXPECT_TRUE(ctx, !foundRes.empty() && IsGameResourcesDir(foundRes));
            TEST_EXPECT_TRUE(ctx, FindGameResourcesDir({ std::filesystem::path("C:/nonexistent_banana_dir") }).empty());
        }

        // 8. Driver Station POV cameras: uniform 6' eye height, close to glass, always tracking robot
        {
            Field::FieldManifest fm;
            fm.fieldLengthM = 16.5125835;
            fm.fieldWidthM = 8.027269;
            // Deliberately seed uneven heights and far-back X to verify enforcement
            Field::AllianceStationPose s1; s1.camXM = -1.1; s1.camYM = 6.921; s1.camZM = 1.40;
            Field::AllianceStationPose s2; s2.camXM = -0.95; s2.camYM = 5.093; s2.camZM = 1.70;
            Field::AllianceStationPose s3; s3.camXM = -1.2; s3.camYM = 2.013; s3.camZM = 1.55;
            fm.allianceStations["Blue1"] = s1;
            fm.allianceStations["Blue2"] = s2;
            fm.allianceStations["Blue3"] = s3;

            GameCameras cams;
            cams.Configure(fm);

            const glm::vec3 robotA = glm::vec3(Field::FieldCoords::WpiNwuToEngine(
                glm::dvec3(4.0, 2.5, 0.0), fm.fieldLengthM, fm.fieldWidthM));
            const glm::vec3 robotB = glm::vec3(Field::FieldCoords::WpiNwuToEngine(
                glm::dvec3(10.0, 6.5, 0.0), fm.fieldLengthM, fm.fieldWidthM));

            float stationHeights[3]{};
            for (int i = 0; i < 3; ++i)
            {
                cams.Select(static_cast<GameCameraMode>(i));
                const GameCameraPose poseA = cams.Snap(robotA);
                const glm::vec3 eyeA = CameraEye(poseA);
                const glm::dvec3 eyeNwuA = Field::FieldCoords::EngineToWpiNwu(
                    glm::dvec3(eyeA), fm.fieldLengthM, fm.fieldWidthM);
                stationHeights[i] = static_cast<float>(eyeNwuA.z);

                // Closer to the glass (~9.5" behind -0.097m acrylic) and at 6' driver eye height (1.73m)
                TEST_EXPECT_NEAR(ctx, eyeNwuA.x, -0.34, 1e-4);
                TEST_EXPECT_NEAR(ctx, eyeNwuA.z, 1.73, 1e-4);
                TEST_EXPECT_NEAR(ctx, cams.FacingHeadingRad(), 0.0, 1e-6);

                // Front vector must point straight at robotA (+0.30m height)
                const glm::vec3 lookDirA = glm::normalize((robotA + glm::vec3(0.0f, 0.30f, 0.0f)) - eyeA);
                const glm::vec3 camDirA = CameraFront(poseA.yawDeg, poseA.pitchDeg);
                TEST_EXPECT_TRUE(ctx, glm::dot(lookDirA, camDirA) > 0.9999f);

                // Moving robot to robotB: Update() keeps eye anchored behind glass and tracks robotB
                GameCameraPose poseB = poseA;
                for (int step = 0; step < 180; ++step)
                    poseB = cams.Update(1.0 / 60.0, robotB);
                const glm::vec3 eyeB = CameraEye(poseB);
                TEST_EXPECT_NEAR(ctx, glm::length(eyeB - eyeA), 0.0, 1e-4);
                const glm::vec3 lookDirB = glm::normalize((robotB + glm::vec3(0.0f, 0.30f, 0.0f)) - eyeB);
                const glm::vec3 camDirB = CameraFront(poseB.yawDeg, poseB.pitchDeg);
                TEST_EXPECT_TRUE(ctx, glm::dot(lookDirB, camDirB) > 0.9995f);
            }
            TEST_EXPECT_NEAR(ctx, stationHeights[0], stationHeights[1], 1e-5);
            TEST_EXPECT_NEAR(ctx, stationHeights[1], stationHeights[2], 1e-5);
        }

        // 9. DriveModule wall-stop slew unstick + low wall/bumper friction pairs
        {
            Robot::Schema::RobotSidecar sc;
            sc.swerve.wheelRadiusM = 0.0508;
            sc.swerve.driveGearRatio = 5.27;
            sc.swerve.steerGearRatio = 26.091;
            sc.swerve.modules.resize(4);
            sc.swerve.modules[0].posM = { -0.25, 0.0,  0.31 };
            sc.swerve.modules[1].posM = {  0.25, 0.0,  0.31 };
            sc.swerve.modules[2].posM = { -0.25, 0.0, -0.31 };
            sc.swerve.modules[3].posM = {  0.25, 0.0, -0.31 };

            RobotLogic::DriveModule dm;
            Control::SimOutputs out{};
            Control::SimInputs inp{};
            GameActions fwd{};
            fwd.driveForward = 1.0;
            // Ramp up in open space to 4.5 m/s
            for (int i = 0; i < 200; ++i)
            {
                const RobotLogic::DriveModule::ActualMotion act{ 4.3, 0.0, 0.0 };
                dm.Apply(fwd, 0.0, sc, out, inp, 0.005, &act);
            }
            const double fwdDemand = inp.motorCommands[Robot::DeviceSlotMap::DriveSlot(0)].demand;
            TEST_EXPECT_TRUE(ctx, fwdDemand > 50.0);

            // Hit wall (actual velocity drops to 0) and immediately reverse -> demand must NOT stay positive
            GameActions rev{};
            rev.driveForward = -1.0;
            const RobotLogic::DriveModule::ActualMotion stopped{ 0.0, 0.0, 0.0 };
            dm.Apply(rev, 0.0, sc, out, inp, 0.005, &stopped);
            const double revDemandFirstTick = inp.motorCommands[Robot::DeviceSlotMap::DriveSlot(0)].demand;
            TEST_EXPECT_TRUE(ctx, revDemandFirstTick < 0.0);

            // Low glancing friction for bumper/steel vs polycarbonate walls & carpet
            Robot::Schema::MaterialLibrary mats;
            const auto wallPair = mats.ResolveContactProperties("bumper_fabric", "polycarbonate");
            TEST_EXPECT_TRUE(ctx, wallPair.staticFriction <= 0.20);
            TEST_EXPECT_TRUE(ctx, wallPair.dynamicFriction <= 0.16);
            const auto carpetPair = mats.ResolveContactProperties("bumper_fabric", "bilinear_carpet");
            TEST_EXPECT_TRUE(ctx, carpetPair.staticFriction <= 0.20);
        }
        }
    }
}
