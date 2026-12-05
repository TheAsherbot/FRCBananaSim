cmake_minimum_required(VERSION 3.24)
project(FRCBananaSim VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Link against static CRT (/MT in Release, /MTd in Debug) to match Jolt.lib
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

# Jolt Physics ABI configuration flags
add_compile_definitions(
    JPH_PROFILE_ENABLED
    JPH_DEBUG_RENDERER
    JPH_FLOATING_POINT_EXCEPTIONS_ENABLED
    JPH_OBJECT_STREAM
)

if (MSVC)
    add_compile_options(/W3 /permissive- /utf-8 "$<$<CONFIG:Release>:/Zi>")
    add_link_options("$<$<CONFIG:Release>:/DEBUG>" "$<$<CONFIG:Release>:/OPT:REF>" "$<$<CONFIG:Release>:/OPT:ICF>")
endif()

# Global include directories
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/FRCBananaSim/Source
    ${CMAKE_CURRENT_SOURCE_DIR}/External
    ${CMAKE_CURRENT_SOURCE_DIR}/External/nlohmann
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glm
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/include
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glad/include
    ${CMAKE_CURRENT_SOURCE_DIR}/External/imgui/include
    ${CMAKE_CURRENT_SOURCE_DIR}/External/imgui/include/imgui
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/include
)

# Common core simulation sources
set(ENGINE_SOURCES
    FRCBananaSim/Source/Actuation/DCMotorModel.cpp
    FRCBananaSim/Source/Actuation/BatteryModel.cpp
    FRCBananaSim/Source/Actuation/ServoModel.cpp
    FRCBananaSim/Source/Actuation/Systems/ElectricalSystem.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveParams.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/TireContactModel.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveModuleModel.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveChassisSolver.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveDrivetrainModel.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveTerrainProbe.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.cpp
    FRCBananaSim/Source/Robot/RobotSpawner.cpp
    FRCBananaSim/Source/Robot/RobotAssembler.cpp
    FRCBananaSim/Source/Robot/DeviceSlotMap.cpp
    FRCBananaSim/Source/Robot/LinkFrame.cpp
    FRCBananaSim/Source/Robot/Schema/MaterialLibrary.cpp
    FRCBananaSim/Source/Robot/Schema/RobotManifest.cpp
    FRCBananaSim/Source/Robot/Schema/RobotSidecar.cpp
    FRCBananaSim/Source/Robot/Schema/RobotSchemaLoader.cpp
    FRCBananaSim/Source/Robot/Schema/RobotSidecarSerializer.cpp
    FRCBananaSim/Source/Robot/Mechanisms/Systems/ElevatorSystem.cpp
    FRCBananaSim/Source/Robot/Mechanisms/Systems/CompositeMassSystem.cpp
    FRCBananaSim/Source/Robot/Mechanisms/Systems/MechanismSystem.cpp
    FRCBananaSim/Source/Robot/Mechanisms/Systems/FlywheelSystem.cpp
    FRCBananaSim/Source/Robot/Mechanisms/Systems/DifferentialMechanismSystem.cpp
    FRCBananaSim/Source/Interaction/Systems/FlightAerodynamicsSystem.cpp
    FRCBananaSim/Source/Interaction/Model/RollerBallContactModel.cpp
    FRCBananaSim/Source/Interaction/Model/CompliantSurfaceModel.cpp
    FRCBananaSim/Source/Interaction/Systems/RollerContactSystem.cpp
    FRCBananaSim/Source/Robot/Sensors/Models/EncoderSensorModel.cpp
    FRCBananaSim/Source/Robot/Sensors/Models/IMUSensorModel.cpp
    FRCBananaSim/Source/Robot/Sensors/Systems/SensorSystem.cpp
    FRCBananaSim/Source/Control/OnControllerPIDModel.cpp
    FRCBananaSim/Source/Bridge/SimDeviceDispatcher.cpp
    FRCBananaSim/Source/Bridge/Sha1.cpp
    FRCBananaSim/Source/Bridge/HALSimWebSocketServer.cpp
    FRCBananaSim/Source/Bridge/SharedMemoryBridge.cpp
    FRCBananaSim/Source/Telemetry/DrivetrainLogger.cpp
    FRCBananaSim/Source/Core/Engine.cpp
    FRCBananaSim/Source/Core/ECS/Core/IComponentStorage.cpp
    FRCBananaSim/Source/Core/ECS/Core/Scene.cpp
    FRCBananaSim/Source/Core/ECS/Core/System.cpp
    FRCBananaSim/Source/Core/ECS/Systems/TransformPropagationSystem.cpp
    FRCBananaSim/Source/Core/Units/Units.cpp
    FRCBananaSim/Source/Core/Parameters/ParameterStore.cpp
    FRCBananaSim/Source/Physics/JoltContext.cpp
    FRCBananaSim/Source/Physics/Systems/PhysicsSystem.cpp
    FRCBananaSim/Source/Physics/Systems/PhysicsDebugDrawSystem.cpp
    FRCBananaSim/Source/Physics/Systems/JointSystem.cpp
    FRCBananaSim/Source/Renderer/Camera.cpp
    FRCBananaSim/Source/Renderer/Input.cpp
    FRCBananaSim/Source/Renderer/Renderer.cpp
    FRCBananaSim/Source/Renderer/Systems/RenderSystem.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/MemoryTracker.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/ProfilerUI.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/ProfilerWindow.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/SessionLoader.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/SessionManager.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/TelemetryManager.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/TelemetryOverlay.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/TelemetryTimer.cpp
    FRCBananaSim/Source/Utils/DebugDraw.cpp
    FRCBananaSim/Source/Utils/FixedTimestep.cpp
    FRCBananaSim/Source/Utils/Log.cpp
    External/glad/src/glad.c
    External/imgui/include/imgui/imgui.cpp
    External/imgui/include/imgui/imgui_draw.cpp
    External/imgui/include/imgui/imgui_tables.cpp
    External/imgui/include/imgui/imgui_widgets.cpp
    External/imgui/include/imgui/backend/imgui_impl_glfw.cpp
    External/imgui/include/imgui/backend/imgui_impl_opengl3.cpp
)

# Target: Engine Shared Library (.dll & .lib)
add_library(FRCBananaEngine SHARED
    ${ENGINE_SOURCES}
)

set_target_properties(FRCBananaEngine PROPERTIES
    WINDOWS_EXPORT_ALL_SYMBOLS ON
)

target_include_directories(FRCBananaEngine PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/FRCBananaSim/Source
    ${CMAKE_CURRENT_SOURCE_DIR}/External
    ${CMAKE_CURRENT_SOURCE_DIR}/External/nlohmann
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glm
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/include
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glad/include
    ${CMAKE_CURRENT_SOURCE_DIR}/External/imgui/include
    ${CMAKE_CURRENT_SOURCE_DIR}/External/imgui/include/imgui
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/include
)

target_link_directories(FRCBananaEngine PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/bin/$<CONFIG>
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/bin/$<CONFIG>
)

target_link_libraries(FRCBananaEngine PRIVATE
    glfw3
    Jolt
    opengl32
    gdi32
    ws2_32
)

# Target 1: Interactive Simulation Executable
add_executable(FRCBananaSim
    ${ENGINE_SOURCES}
    FRCBananaSim/Source/Main.cpp
)

target_link_directories(FRCBananaSim PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/bin/$<CONFIG>
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/bin/$<CONFIG>
)

target_link_libraries(FRCBananaSim PRIVATE
    glfw3
    Jolt
    opengl32
    gdi32
    ws2_32
)

# Target: Visual Prototyping Playground Executable
add_executable(Playground
    ${ENGINE_SOURCES}
    FRCBananaSim/Source/Playground/PlaygroundScene.cpp
    FRCBananaSim/Source/Playground/PlaygroundMain.cpp
)

target_link_directories(Playground PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/bin/$<CONFIG>
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/bin/$<CONFIG>
)

target_link_libraries(Playground PRIVATE
    glfw3
    Jolt
    opengl32
    gdi32
    ws2_32
)

# Target: HALSim extension shim loaded into robot-code process.
# Resolves WPILib HAL symbols at runtime; no WPILib link dependency.
add_library(halsim_bananasim SHARED
    FRCBananaSim/Source/Extension/BananaSimHALSimExtension.cpp
)
set_target_properties(halsim_bananasim PROPERTIES OUTPUT_NAME "halsim_bananasim")

# Target 2: Sidecar Configurator GUI Executable
set(CONFIGURATOR_SOURCES
    FRCBananaSim/Source/Core/Units/Units.cpp
    FRCBananaSim/Source/Utils/Log.cpp
    FRCBananaSim/Source/Tools/Configurator/ConfiguratorState.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/CADHierarchyPanel.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/CADViewportPanel.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/InspectorPanel.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/SwervePanel.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/MechanismPanel.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/CouplingsPanel.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/SensorPanel.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/MassReconciliationPanel.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/BumperPanel.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/LinterPanel.cpp
    FRCBananaSim/Source/Tools/Configurator/SidecarConfiguratorApplication.cpp
    FRCBananaSim/Source/Robot/Schema/MaterialLibrary.cpp
    FRCBananaSim/Source/Robot/Schema/RobotManifest.cpp
    FRCBananaSim/Source/Robot/Schema/RobotSidecar.cpp
    FRCBananaSim/Source/Robot/Schema/RobotSchemaLoader.cpp
    FRCBananaSim/Source/Robot/Schema/RobotSidecarSerializer.cpp
    External/glad/src/glad.c
    External/imgui/include/imgui/imgui.cpp
    External/imgui/include/imgui/imgui_draw.cpp
    External/imgui/include/imgui/imgui_tables.cpp
    External/imgui/include/imgui/imgui_widgets.cpp
    External/imgui/include/imgui/backend/imgui_impl_glfw.cpp
    External/imgui/include/imgui/backend/imgui_impl_opengl3.cpp
)

add_executable(SidecarConfigurator ${CONFIGURATOR_SOURCES})

target_link_directories(SidecarConfigurator PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/bin/$<CONFIG>
)

target_link_libraries(SidecarConfigurator PRIVATE
    glfw3
    opengl32
    gdi32
    shell32
    ole32
)

# Target 3: Headless CTest Executable
enable_testing()

set(TEST_SOURCES
    FRCBananaSim/Source/Actuation/DCMotorModel.cpp
    FRCBananaSim/Source/Actuation/BatteryModel.cpp
    FRCBananaSim/Source/Actuation/ServoModel.cpp
    FRCBananaSim/Source/Actuation/Systems/ElectricalSystem.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveParams.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/TireContactModel.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveModuleModel.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveChassisSolver.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveDrivetrainModel.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveTerrainProbe.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.cpp
    FRCBananaSim/Source/Robot/RobotSpawner.cpp
    FRCBananaSim/Source/Robot/RobotAssembler.cpp
    FRCBananaSim/Source/Robot/DeviceSlotMap.cpp
    FRCBananaSim/Source/Robot/LinkFrame.cpp
    FRCBananaSim/Source/Robot/Schema/MaterialLibrary.cpp
    FRCBananaSim/Source/Robot/Schema/RobotManifest.cpp
    FRCBananaSim/Source/Robot/Schema/RobotSidecar.cpp
    FRCBananaSim/Source/Robot/Schema/RobotSchemaLoader.cpp
    FRCBananaSim/Source/Robot/Schema/RobotSidecarSerializer.cpp
    FRCBananaSim/Source/Robot/Mechanisms/Systems/ElevatorSystem.cpp
    FRCBananaSim/Source/Robot/Mechanisms/Systems/CompositeMassSystem.cpp
    FRCBananaSim/Source/Robot/Mechanisms/Systems/MechanismSystem.cpp
    FRCBananaSim/Source/Robot/Mechanisms/Systems/FlywheelSystem.cpp
    FRCBananaSim/Source/Robot/Mechanisms/Systems/DifferentialMechanismSystem.cpp
    FRCBananaSim/Source/Interaction/Systems/FlightAerodynamicsSystem.cpp
    FRCBananaSim/Source/Interaction/Model/RollerBallContactModel.cpp
    FRCBananaSim/Source/Interaction/Model/CompliantSurfaceModel.cpp
    FRCBananaSim/Source/Interaction/Systems/RollerContactSystem.cpp
    FRCBananaSim/Source/Robot/Sensors/Models/EncoderSensorModel.cpp
    FRCBananaSim/Source/Robot/Sensors/Models/IMUSensorModel.cpp
    FRCBananaSim/Source/Robot/Sensors/Systems/SensorSystem.cpp
    FRCBananaSim/Source/Control/OnControllerPIDModel.cpp
    FRCBananaSim/Source/Bridge/SimDeviceDispatcher.cpp
    FRCBananaSim/Source/Bridge/Sha1.cpp
    FRCBananaSim/Source/Bridge/HALSimWebSocketServer.cpp
    FRCBananaSim/Source/Bridge/SharedMemoryBridge.cpp
    FRCBananaSim/Source/Telemetry/DrivetrainLogger.cpp
    FRCBananaSim/Source/Core/ECS/Core/IComponentStorage.cpp
    FRCBananaSim/Source/Core/ECS/Core/Scene.cpp
    FRCBananaSim/Source/Core/ECS/Core/System.cpp
    FRCBananaSim/Source/Core/ECS/Systems/TransformPropagationSystem.cpp
    FRCBananaSim/Source/Core/Units/Units.cpp
    FRCBananaSim/Source/Core/Parameters/ParameterStore.cpp
    FRCBananaSim/Source/Physics/JoltContext.cpp
    FRCBananaSim/Source/Physics/Systems/PhysicsSystem.cpp
    FRCBananaSim/Source/Physics/Systems/JointSystem.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/MemoryTracker.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/TelemetryManager.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/TelemetryTimer.cpp
    FRCBananaSim/Source/Utils/DebugDraw.cpp
    FRCBananaSim/Source/Utils/FixedTimestep.cpp
    FRCBananaSim/Source/Utils/Log.cpp
    Tests/Support/TestTerrain.cpp
    Tests/MainTests.cpp
    Tests/Core/UnitsTest.cpp
    Tests/Core/ParameterStoreTest.cpp
    Tests/Physics/PhysicsDeterminismTest.cpp
    Tests/Physics/JointStabilityTest.cpp
    Tests/Actuation/MotorBatteryTest.cpp
    Tests/Robot/RobotSpawnerTest.cpp
    Tests/Robot/SwerveModelTest.cpp
    Tests/Robot/SwerveAdapterTest.cpp
    Tests/Bridge/HALSimBridgeTest.cpp
    Tests/Telemetry/DrivetrainLoggerTest.cpp
    Tests/Robot/RobotSchemaTest.cpp
    Tests/Robot/ElevatorMechanismTest.cpp
    Tests/Robot/ArmFourBarFlywheelTest.cpp
    Tests/Robot/DifferentialMechanismTest.cpp
    Tests/Robot/SensorSuiteTest.cpp
    Tests/Robot/DeviceSlotMapTest.cpp
    Tests/Bridge/SimDeviceLockstepTest.cpp
    Tests/Bridge/SharedMemoryBridgeTest.cpp
    Tests/Robot/RobotAssemblerTest.cpp
    Tests/Integration/FullRobotEnduranceTest.cpp
    Tests/Robot/ServoMechanismTest.cpp
    FRCBananaSim/Source/Tools/Configurator/ConfiguratorState.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/CADViewportPanel.cpp
    External/imgui/include/imgui/imgui.cpp
    External/imgui/include/imgui/imgui_draw.cpp
    External/imgui/include/imgui/imgui_tables.cpp
    External/imgui/include/imgui/imgui_widgets.cpp
    Tests/Robot/SchemaSerializationTest.cpp
    Tests/Robot/ConfiguratorTest.cpp
    Tests/RoundTripPipelineTest.cpp
    Tests/Interaction/ShooterSqueezeTest.cpp
    Tests/Interaction/FlightAerodynamicsTest.cpp
    Tests/Interaction/IntakeCaptureTest.cpp
    Tests/Interaction/PipelineIntegrationTest.cpp
    Tests/Interaction/GamePieceInteractionTest.cpp
    Tests/Interaction/NipSandboxTest.cpp
    Tests/Interaction/RollerContactModelTest.cpp
    Tests/Robot/PassageClearanceTest.cpp
    Tests/Interaction/RobotAcceptanceTest.cpp
    Tests/Robot/LinkFrameParityTest.cpp
    Tests/Robot/EngineCollisionTest.cpp
    Tests/Interaction/RollerContactSpikeTest.cpp
    Tests/Robot/ArcRampTest.cpp
)

add_executable(FRCBananaSim_Tests ${TEST_SOURCES})

target_include_directories(FRCBananaSim_Tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Tests
    ${CMAKE_CURRENT_SOURCE_DIR}/Tests/Support
)

target_link_directories(FRCBananaSim_Tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/bin/$<CONFIG>
)

target_link_libraries(FRCBananaSim_Tests PRIVATE
    Jolt
    ws2_32
)

add_test(NAME UnitsTest COMMAND FRCBananaSim_Tests --units)
add_test(NAME ParameterStoreTest COMMAND FRCBananaSim_Tests --params)
add_test(NAME PhysicsDeterminismTest COMMAND FRCBananaSim_Tests --determinism)
add_test(NAME MotorBatteryTest COMMAND FRCBananaSim_Tests --motor-battery)
add_test(NAME JointStabilityTest COMMAND FRCBananaSim_Tests --joint-stability)
add_test(NAME RobotSpawnerTest COMMAND FRCBananaSim_Tests --robot-spawner)
add_test(NAME SwerveModelTest COMMAND FRCBananaSim_Tests --swerve-model)
add_test(NAME SwerveAdapterTest COMMAND FRCBananaSim_Tests --swerve-adapter)
add_test(NAME HALSimBridgeTest COMMAND FRCBananaSim_Tests --halsim-bridge)
add_test(NAME DrivetrainLoggerTest COMMAND FRCBananaSim_Tests --drivetrain-logger)
add_test(NAME RobotSchemaTest COMMAND FRCBananaSim_Tests --schema)
add_test(NAME ElevatorMechanismTest COMMAND FRCBananaSim_Tests --elevator-mechanism)
add_test(NAME ArmFourBarFlywheelTest COMMAND FRCBananaSim_Tests --arm-fourbar-flywheel)
add_test(NAME DifferentialMechanismTest COMMAND FRCBananaSim_Tests --differential-mechanism)
add_test(NAME SensorSuiteTest COMMAND FRCBananaSim_Tests --sensors)
add_test(NAME SimDeviceLockstepTest COMMAND FRCBananaSim_Tests --simdevice-lockstep)
add_test(NAME SharedMemoryBridgeTest COMMAND FRCBananaSim_Tests --shared-memory)
add_test(NAME RobotAssemblerTest COMMAND FRCBananaSim_Tests --robot-assembler)
add_test(NAME FullRobotEnduranceTest COMMAND FRCBananaSim_Tests --full-robot-endurance)
add_test(NAME ServoMechanismTest COMMAND FRCBananaSim_Tests --servo-mechanism)
add_test(NAME SchemaSerializationTest COMMAND FRCBananaSim_Tests --schema-serialization)
add_test(NAME ConfiguratorTest COMMAND FRCBananaSim_Tests --configurator)
add_test(NAME RoundTripPipelineTest COMMAND FRCBananaSim_Tests --round-trip)
add_test(NAME EngineCollisionTest COMMAND FRCBananaSim_Tests --engine-collision)
add_test(NAME RollerContactSpikeTest COMMAND FRCBananaSim_Tests --roller-spike)
add_test(NAME NipSandboxTest COMMAND FRCBananaSim_Tests --nip-sandbox)
add_test(NAME RollerContactModelTest COMMAND FRCBananaSim_Tests --roller-contact)
add_test(NAME PassageClearanceTest COMMAND FRCBananaSim_Tests --passage-clearance)
add_test(NAME LinkFrameParityTest COMMAND FRCBananaSim_Tests --link-frame)
add_test(NAME RobotAcceptanceTest COMMAND FRCBananaSim_Tests --acceptance)
add_test(NAME ArcRampTest COMMAND FRCBananaSim_Tests --arc-ramp)
add_test(NAME DeviceSlotMapTest COMMAND FRCBananaSim_Tests --device-slot-map)
add_test(NAME ShooterSqueezeTest COMMAND FRCBananaSim_Tests --shooter-squeeze)
add_test(NAME FlightAeroTest COMMAND FRCBananaSim_Tests --flight-aero)
add_test(NAME IntakeCaptureTest COMMAND FRCBananaSim_Tests --intake-capture)
add_test(NAME PipelineIntegrationTest COMMAND FRCBananaSim_Tests --pipeline-integration)
add_test(NAME GamePiecesTest COMMAND FRCBananaSim_Tests --game-pieces)
add_test(NAME AllTests COMMAND FRCBananaSim_Tests)