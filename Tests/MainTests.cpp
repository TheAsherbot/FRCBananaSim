/**
 * @file MainTests.cpp
 * @brief Entry point for headless CTest suites including analytic swerve model, Jolt adapter, elevator mechanisms, arms/four-bars/flywheels, and full-robot endurance.
 */

#include "TestFramework.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include "Core/UnitsTest.h"
#include "Core/ParameterStoreTest.h"
#include "Physics/PhysicsDeterminismTest.h"
#include "Actuation/MotorBatteryTest.h"
#include "Physics/JointStabilityTest.h"
#include "Robot/SwerveModelTest.h"
#include "Robot/SwerveAdapterTest.h"
#include "Bridge/HALSimBridgeTest.h"
#include "Telemetry/DrivetrainLoggerTest.h"
#include "Robot/RobotSchemaTest.h"
#include "Robot/ElevatorMechanismTest.h"
#include "Robot/ArmFourBarFlywheelTest.h"
#include "Robot/SensorSuiteTest.h"
#include "Sensors/SensorNoiseTest.h"
#include "Calibration/SensorNoiseFitTest.h"
#include "Robot/DeviceSlotMapTest.h"
#include "Bridge/SimDeviceLockstepTest.h"
#include "Bridge/SharedMemoryBridgeTest.h"
#include "Bridge/LockstepEndToEndTest.h"
#include "Fleet/FleetCoordinatorTest.h"
#include "Fleet/FleetBenchmarkTest.h"
#include "Field/FieldTest.h"
#include "Robot/RobotAssemblerTest.h"
#include "Integration/FullRobotEnduranceTest.h"
#include "Robot/DifferentialMechanismTest.h"
#include "Robot/ServoMechanismTest.h"
#include "Robot/SchemaSerializationTest.h"
#include "Robot/ConfiguratorTest.h"
#include "RoundTripPipelineTest.h"
#include "Interaction/ShooterSqueezeTest.h"
#include "Interaction/FlightAerodynamicsTest.h"
#include "Interaction/IntakeCaptureTest.h"
#include "Interaction/PipelineIntegrationTest.h"
#include "Interaction/GamePieceInteractionTest.h"
#include "Interaction/NipSandboxTest.h"
#include "Interaction/RollerContactModelTest.h"
#include "Robot/PassageClearanceTest.h"
#include "Interaction/RobotAcceptanceTest.h"
#include "Robot/LinkFrameParityTest.h"
#include "Robot/EngineCollisionTest.h"
#include "Interaction/RollerContactSpikeTest.h"
#include "Interaction/BallChassisContactTest.h"
#include "Robot/ArcRampTest.h"
#include "Robot/CalibrationOverlayTest.h"
#include "Robot/LimelightFetchTest.h"
#include "Robot/CalibrationSwerveTest.h"
#include "Robot/CalibrationMechanismTest.h"
#include "Calibration/ReplayStreamEquivalenceTest.h"
#include "Renderer/OffscreenViewportTest.h"
#include "Robot/KinematicPuppetTest.h"
#include "Robot/SimSessionExternalFramesTest.h"
#include "Recording/FrameCodecTest.h"
#include "Recording/RecordingStoreTest.h"
#include "Recording/MatchRecordGatingTest.h"
#include "Recording/RecordingAdaptersTest.h"
#include "Recording/UnitConversionTest.h"
#include "Recording/FitGateTest.h"
#include "Recording/ClockAlignmentTest.h"
#include "Recording/RecorderLoopbackTest.h"
#include "Recording/FmsGatingTest.h"
#include "Robot/CalibrationSplitViewTest.h"
#include "Robot/MultiRobotWorldTest.h"
#include "Renderer/Block9RenderTests.h"
#include "Renderer/Block10CameraTests.h"
#include "Robot/CameraSchemaAndLinterTests.h"
#include "Vision/LimelightBackendAndNT4Tests.h"
#include "Vision/Block11PixelVisionTests.h"
#include "Robot/MechanismIsolationTest.h"
#include "Interaction/ConfigurablePieceSpawnerTest.h"
#include "VR/VrCoreTests.h"
#include "Game/GameControlsAndFlowTest.h"

#include <iostream>
#include <string>

#ifdef _WIN32
extern "C" {
    __declspec(dllexport) unsigned long NvOptimusEnablement = 0x00000001;
    __declspec(dllexport) int AmdPowerXpressRequestHighPerformance = 1;
}
#endif

using FRCBananaSim::Tests::TestContext;
using FRCBananaSim::Tests::RunUnitsTest;
using FRCBananaSim::Tests::RunParameterStoreTest;
using FRCBananaSim::Tests::RunPhysicsDeterminismTest;
using FRCBananaSim::Tests::RunMotorBatteryTest;
using FRCBananaSim::Tests::RunJointStabilityTest;
using FRCBananaSim::Tests::RunSwerveModelTest;
using FRCBananaSim::Tests::RunSwerveAdapterTest;
using FRCBananaSim::Tests::RunHALSimBridgeTest;
using FRCBananaSim::Tests::RunDrivetrainLoggerTest;
using FRCBananaSim::Tests::RunRobotSchemaTest;
using FRCBananaSim::Tests::RunElevatorMechanismTest;
using FRCBananaSim::Tests::RunArmFourBarFlywheelTest;
using FRCBananaSim::Tests::RunSensorSuiteTest;
using FRCBananaSim::Tests::RunSensorNoiseTest;
using FRCBananaSim::Tests::RunSensorNoiseFitTest;
using FRCBananaSim::Tests::RunDeviceSlotMapTest;
using FRCBananaSim::Tests::RunSimDeviceLockstepTest;
using FRCBananaSim::Tests::RunSharedMemoryBridgeTest;
using FRCBananaSim::Tests::RunLockstepEndToEndTest;
using FRCBananaSim::Tests::RunRobotAssemblerTest;
using FRCBananaSim::Tests::RunFullRobotEnduranceTest;
using FRCBananaSim::Tests::RunDifferentialMechanismTest;
using FRCBananaSim::Tests::RunServoMechanismTest;
using FRCBananaSim::Tests::RunSchemaSerializationTest;
using FRCBananaSim::Tests::RunConfiguratorTest;
using FRCBananaSim::Tests::RunRoundTripPipelineTest;
using FRCBananaSim::Tests::RunShooterSqueezeTest;
using FRCBananaSim::Tests::RunFlightAerodynamicsTest;
using FRCBananaSim::Tests::RunIntakeCaptureTest;
using FRCBananaSim::Tests::RunPipelineIntegrationTest;
using FRCBananaSim::Tests::RunGamePieceInteractionTest;
using FRCBananaSim::Tests::RunNipSandboxTest;
using FRCBananaSim::Tests::RunRollerContactModelTest;
using FRCBananaSim::Tests::RunPassageClearanceTest;
using FRCBananaSim::Tests::RunRobotAcceptanceTest;
using FRCBananaSim::Tests::RunLinkFrameParityTest;
using FRCBananaSim::Tests::RunEngineCollisionTest;
using FRCBananaSim::Tests::RunRollerContactSpikeTest;
using FRCBananaSim::Tests::RunBallChassisContactTest;
using FRCBananaSim::Tests::RunCalibrationOverlayTest;
using FRCBananaSim::Tests::RunLimelightFetchTest;
using FRCBananaSim::Tests::RunCalibrationSwerveTest;
using FRCBananaSim::Tests::RunCalibrationMechanismTest;
using FRCBananaSim::Tests::RunReplayStreamEquivalenceTest;
using FRCBananaSim::Tests::RunOffscreenViewportTest;
using FRCBananaSim::Tests::RunKinematicPuppetTest;
using FRCBananaSim::Tests::RunSimSessionExternalFramesTest;
using FRCBananaSim::Tests::RunFrameCodecTest;
using FRCBananaSim::Tests::RunRecordingStoreTest;
using FRCBananaSim::Tests::RunMatchRecordGatingTest;
using FRCBananaSim::Tests::RunRecordingAdaptersTest;
using FRCBananaSim::Tests::RunUnitConversionTest;
using FRCBananaSim::Tests::RunFitGateTest;
using FRCBananaSim::Tests::RunClockAlignmentTest;
using FRCBananaSim::Tests::RunRecorderLoopbackTest;
using FRCBananaSim::Tests::RunFmsGatingTest;
using FRCBananaSim::Tests::RunCalibrationSplitViewTest;
using FRCBananaSim::Tests::RunMultiRobotWorldTest;
using FRCBananaSim::Tests::RunBlock9RenderTests;
using FRCBananaSim::Tests::RunBlock10CameraTests;
using FRCBananaSim::Tests::RunCameraSchemaAndLinterTests;
using FRCBananaSim::Tests::RunLimelightBackendAndNT4Tests;
using FRCBananaSim::Tests::RunBlock11PixelVisionTests;
using FRCBananaSim::Tests::RunFleetCoordinatorTest;
using FRCBananaSim::Tests::RunFleetBenchmarkTest;
using FRCBananaSim::Tests::RunMechanismIsolationTest;
using FRCBananaSim::Tests::RunConfigurablePieceSpawnerTest;
using FRCBananaSim::Tests::RunVrCoreTests;
using FRCBananaSim::Tests::RunGameControlsAndFlowTest;

int main(int argc, char* argv[])
{

    // Fleet test fake worker: coordinator spawns this exe as a
    // synthetic headless worker (telemetry -> sleep -> result).
    for (int i = 1; i < argc; ++i)
    {
        if (std::string(argv[i]) == "--fleet-fake-worker")
        {
            const double seconds = (i + 1 < argc) ? std::atof(argv[i + 1]) : 0.2;
            std::printf("[HeadlessTelemetry] simTimeS=1.000 achievedSpeedX=6.200 "
                        "requestedSpeedX=20.000 cpuMsPerStep=2.140 "
                        "ackWaitMsPerStep=1.050 enabled=1 pos=(3.246,4.014)\n");
            std::fflush(stdout);
            std::this_thread::sleep_for(
                std::chrono::duration<double>(seconds));
            std::printf("[HeadlessResult] simTimeS=15.000 achievedSpeedX=6.225 "
                        "requestedSpeedX=20.000 cpuMsPerStep=2.143 "
                        "ackWaitMsPerStep=1.049 slices=750 "
                        "finalPose=(3.246,4.014,-0.003deg) blueScore=3 "
                        "redScore=1 seed=2352\n");
            std::fflush(stdout);
            return 0;
        }
    }
    std::cout << "======================================\n";
    std::cout << " FRC Banana Simulator - Headless Tests\n";
    std::cout << "======================================\n";

    TestContext ctx;
    bool runAll = true;

    for (int i = 1; i < argc; ++i)
    {
        std::string arg = argv[i];
        if (arg == "--units")
        {
            runAll = false;
            RunUnitsTest(ctx);
        }
        else if (arg == "--params")
        {
            runAll = false;
            RunParameterStoreTest(ctx);
        }
        else if (arg == "--determinism")
        {
            runAll = false;
            RunPhysicsDeterminismTest(ctx);
        }
        else if (arg == "--motor-battery")
        {
            runAll = false;
            RunMotorBatteryTest(ctx);
        }
        else if (arg == "--joint-stability")
        {
            runAll = false;
            RunJointStabilityTest(ctx);
        }
        else if (arg == "--swerve-model")
        {
            runAll = false;
            RunSwerveModelTest(ctx);
        }
        else if (arg == "--swerve-adapter")
        {
            runAll = false;
            RunSwerveAdapterTest(ctx);
        }
        else if (arg == "--halsim-bridge")
        {
            runAll = false;
            RunHALSimBridgeTest(ctx);
        }
        else if (arg == "--drivetrain-logger")
        {
            runAll = false;
            RunDrivetrainLoggerTest(ctx);
        }
        else if (arg == "--schema")
        {
            runAll = false;
            RunRobotSchemaTest(ctx);
        }
        else if (arg == "--elevator-mechanism")
        {
            runAll = false;
            RunElevatorMechanismTest(ctx);
        }
        else if (arg == "--arm-fourbar-flywheel")
        {
            runAll = false;
            RunArmFourBarFlywheelTest(ctx);
        }
        else if (arg == "--sensors")
        {
            runAll = false;
            RunSensorSuiteTest(ctx);
        }
        else if (arg == "--sensor-noise")
        {
            runAll = false;
            RunSensorNoiseTest(ctx);
        }
        else if (arg == "--sensor-noise-fit")
        {
            runAll = false;
            RunSensorNoiseFitTest(ctx);
        }
        else if (arg == "--device-slot-map")
        {
            runAll = false;
            RunDeviceSlotMapTest(ctx);
        }
        else if (arg == "--field-loader" || arg == "--scoring" || arg == "--piece-manager" ||
                 arg == "--match-controller" || arg == "--field-builder")
        { runAll = false; RunFieldTest(ctx); }
        else if (arg == "--shared-memory" || arg == "--shared-memory-v4")
        {
            runAll = false;
            RunSharedMemoryBridgeTest(ctx);
        }
        else if (arg == "--lockstep-e2e")
        {
            runAll = false;
            RunLockstepEndToEndTest(ctx);
        }
        else if (arg == "--fleet")
        {
            runAll = false;
            RunFleetCoordinatorTest(ctx);
        }
        else if (arg == "--fleet-benchmark")
        {
            runAll = false;
            RunFleetBenchmarkTest(ctx);
        }
        else if (arg == "--simdevice-lockstep")
        {
            runAll = false;
            RunSimDeviceLockstepTest(ctx);
        }
        else if (arg == "--robot-assembler")
        {
            runAll = false;
            RunRobotAssemblerTest(ctx);
        }
        else if (arg == "--multi-robot")
        {
            runAll = false;
            RunMultiRobotWorldTest(ctx);
        }
        else if (arg == "--full-robot-endurance")
        {
            runAll = false;
            RunFullRobotEnduranceTest(ctx);
        }
        else if (arg == "--differential-mechanism")
        {
            runAll = false;
            RunDifferentialMechanismTest(ctx);
        }
        else if (arg == "--servo-mechanism")
        {
            runAll = false;
            RunServoMechanismTest(ctx);
        }
        else if (arg == "--schema-serialization")
        {
            runAll = false;
            RunSchemaSerializationTest(ctx);
        }
        else if (arg == "--configurator")
        {
            runAll = false;
            RunConfiguratorTest(ctx);
        }
        else if (arg == "--round-trip")
        {
            runAll = false;
            RunRoundTripPipelineTest(ctx);
        }
        else if (arg == "--shooter-squeeze")
        {
            runAll = false;
            RunShooterSqueezeTest(ctx);
        }
        else if (arg == "--flight-aero")
        {
            runAll = false;
            RunFlightAerodynamicsTest(ctx);
        }
        else if (arg == "--intake-capture")
        {
            runAll = false;
            RunIntakeCaptureTest(ctx);
        }
        else if (arg == "--pipeline-integration")
        {
            runAll = false;
            RunPipelineIntegrationTest(ctx);
        }
        else if (arg == "--game-pieces" || arg == "--soak")
        {
            runAll = false;
            RunGamePieceInteractionTest(ctx);
        }
        else if (arg == "--nip-sandbox")
        {
            runAll = false;
            RunNipSandboxTest(ctx);
        }
        else if (arg == "--roller-contact")
        {
            runAll = false;
            RunRollerContactModelTest(ctx);
        }
        else if (arg == "--passage-clearance")
        {
            runAll = false;
            RunPassageClearanceTest(ctx);
        }
        else if (arg == "--acceptance")
        {
            runAll = false;
            RunRobotAcceptanceTest(ctx);
        }
        else if (arg == "--link-frame")
        {
            runAll = false;
            RunLinkFrameParityTest(ctx);
        }
        else if (arg == "--engine-collision")
        {
            runAll = false;
            RunEngineCollisionTest(ctx);
        }
        else if (arg == "--roller-spike")
        {
            runAll = false;
            RunRollerContactSpikeTest(ctx);
        }
        else if (arg == "--ball-chassis")
        {
            runAll = false;
            RunBallChassisContactTest(ctx);
        }
        else if (arg == "--arc-ramp")
        {
            runAll = false;
            RunArcRampTest(ctx);
        }
        else if (arg == "--calibration-overlay")
        {
            runAll = false;
            RunCalibrationOverlayTest(ctx);
        }
        else if (arg == "--limelight-fetch")
        {
            runAll = false;
            RunLimelightFetchTest(ctx);
        }
        else if (arg == "--calibration-swerve")
        {
            runAll = false;
            RunCalibrationSwerveTest(ctx);
        }
        else if (arg == "--real-swerve-bench")
        {
            runAll = false;
            FRCBananaSim::Tests::RunRealSwerveBench(ctx);
        }
        else if (arg == "--calibration-mechanism")
        {
            runAll = false;
            RunCalibrationMechanismTest(ctx);
        }
        else if (arg == "--recording-frame-codec")
        {
            runAll = false;
            RunFrameCodecTest(ctx);
        }
        else if (arg == "--recording-store")
        {
            runAll = false;
            RunRecordingStoreTest(ctx);
        }
        else if (arg == "--match-record-gating")
        {
            runAll = false;
            RunMatchRecordGatingTest(ctx);
        }
        else if (arg == "--recording-adapters")
        {
            runAll = false;
            RunRecordingAdaptersTest(ctx);
        }
        else if (arg == "--unit-conversion")
        {
            runAll = false;
            RunUnitConversionTest(ctx);
        }
        else if (arg == "--recording-fit-gates")
        {
            runAll = false;
            RunFitGateTest(ctx);
        }
        else if (arg == "--recording-clock")
        {
            runAll = false;
            RunClockAlignmentTest(ctx);
        }
        else if (arg == "--recorder-loopback")
        {
            runAll = false;
            RunRecorderLoopbackTest(ctx);
        }
        else if (arg == "--recording-fms-gating")
        {
            runAll = false;
            RunFmsGatingTest(ctx);
        }
        else if (arg == "--calibration-split-view")
        {
            runAll = false;
            RunCalibrationSplitViewTest(ctx);
        }
        else if (arg == "--replay-stream-equivalence")
        {
            runAll = false;
            RunReplayStreamEquivalenceTest(ctx);
        }
        else if (arg == "--offscreen-viewport")
        {
            runAll = false;
            RunOffscreenViewportTest(ctx);
        }
        else if (arg == "--kinematic-puppet")
        {
            runAll = false;
            RunKinematicPuppetTest(ctx);
        }
        else if (arg == "--sim-external-frames")
        {
            runAll = false;
            RunSimSessionExternalFramesTest(ctx);
        }
        else if (arg == "--block9-render")
        {
            runAll = false;
            RunBlock9RenderTests(ctx);
        }
        else if (arg == "--block10-camera")
        {
            runAll = false;
            RunBlock10CameraTests(ctx);
        }
        else if (arg == "--camera-schema-linter")
        {
            runAll = false;
            RunCameraSchemaAndLinterTests(ctx);
        }
        else if (arg == "--limelight-backend-nt4")
        {
            runAll = false;
            RunLimelightBackendAndNT4Tests(ctx);
        }
        else if (arg == "--block11-pixel-vision")
        {
            runAll = false;
            RunBlock11PixelVisionTests(ctx);
        }
        else if (arg == "--mechanism-isolation")
        {
            runAll = false;
            RunMechanismIsolationTest(ctx);
        }
        else if (arg == "--piece-spawner")
        {
            runAll = false;
            RunConfigurablePieceSpawnerTest(ctx);
        }
        else if (arg == "--vr")
        {
            runAll = false;
            RunVrCoreTests(ctx);
        }
        else if (arg == "--game-controls")
        {
            runAll = false;
            RunGameControlsAndFlowTest(ctx);
        }
        else
        {
            std::cerr << "Unknown test flag: " << arg << "\n";
            return 2;
        }
    }

    if (runAll)
    {
        RunUnitsTest(ctx);
        RunParameterStoreTest(ctx);
        RunPhysicsDeterminismTest(ctx);
        RunMotorBatteryTest(ctx);
        RunJointStabilityTest(ctx);
        RunSwerveModelTest(ctx);
        RunSwerveAdapterTest(ctx);
        RunHALSimBridgeTest(ctx);
        RunDrivetrainLoggerTest(ctx);
        RunRobotSchemaTest(ctx);
        RunElevatorMechanismTest(ctx);
        RunArmFourBarFlywheelTest(ctx);
        RunSensorSuiteTest(ctx);
        RunDeviceSlotMapTest(ctx);
        RunSimDeviceLockstepTest(ctx);
        RunSharedMemoryBridgeTest(ctx);
        RunLockstepEndToEndTest(ctx);
        RunRobotAssemblerTest(ctx);
        RunFullRobotEnduranceTest(ctx);
        RunDifferentialMechanismTest(ctx);
        RunServoMechanismTest(ctx);
        RunSchemaSerializationTest(ctx);
        RunConfiguratorTest(ctx);
        RunRoundTripPipelineTest(ctx);
        RunShooterSqueezeTest(ctx);
        RunFlightAerodynamicsTest(ctx);
        RunIntakeCaptureTest(ctx);
        RunPipelineIntegrationTest(ctx);
        RunGamePieceInteractionTest(ctx);
        RunNipSandboxTest(ctx);
        RunRollerContactModelTest(ctx);
        RunEngineCollisionTest(ctx);
        RunRollerContactSpikeTest(ctx);
        RunArcRampTest(ctx);
        RunPassageClearanceTest(ctx);
        RunRobotAcceptanceTest(ctx);
        RunLinkFrameParityTest(ctx);
        RunCalibrationOverlayTest(ctx);
        RunLimelightFetchTest(ctx);
        RunCalibrationSwerveTest(ctx);
        RunCalibrationMechanismTest(ctx);
        RunReplayStreamEquivalenceTest(ctx);
        RunOffscreenViewportTest(ctx);
        RunKinematicPuppetTest(ctx);
        RunSimSessionExternalFramesTest(ctx);
        RunFrameCodecTest(ctx);
        RunRecordingStoreTest(ctx);
        RunRecordingAdaptersTest(ctx);
        RunUnitConversionTest(ctx);
        RunFitGateTest(ctx);
        RunClockAlignmentTest(ctx);
        RunRecorderLoopbackTest(ctx);
        RunFmsGatingTest(ctx);
        RunMatchRecordGatingTest(ctx);
        RunCalibrationSplitViewTest(ctx);
        RunBlock9RenderTests(ctx);
        RunBlock10CameraTests(ctx);
        RunCameraSchemaAndLinterTests(ctx);
        RunLimelightBackendAndNT4Tests(ctx);
        RunBlock11PixelVisionTests(ctx);
        RunMechanismIsolationTest(ctx);
        RunConfigurablePieceSpawnerTest(ctx);
        RunVrCoreTests(ctx);
        RunGameControlsAndFlowTest(ctx);
    }

    std::cout << "======================================\n";
    std::cout << " SUMMARY: " << ctx.passed << " Passed, "
              << ctx.failed << " Failed\n";
    std::cout << "======================================\n";

    return ctx.IsSuccessful() ? 0 : 1;
}