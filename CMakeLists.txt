cmake_minimum_required(VERSION 3.24)
project(FRCBananaSim VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Link against static CRT (/MT in Release, /MTd in Debug) to match Jolt.lib
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

# Work around MSVC 14.52 /LTCG ssa-patterns-vect codegen bug in prebuilt Release Jolt.lib
# (folds _mm_set_ps(-0.0f,0,0,0) in Quat::operator* into Vec4::SinCos's all-lanes -0.0f mask).
if (MSVC)
    add_link_options($<$<AND:$<CXX_COMPILER_ID:MSVC>,$<NOT:$<CONFIG:Debug>>>:/d2:-ssa-patterns-vect->)
endif()

# Jolt Physics ABI configuration flags
add_compile_definitions(
    JPH_PROFILE_ENABLED
    JPH_DEBUG_RENDERER
    JPH_FLOATING_POINT_EXCEPTIONS_ENABLED
    JPH_OBJECT_STREAM
)

if (MSVC)
    add_compile_options(/MP /W3 /permissive- /utf-8 "$<$<CONFIG:Release>:/Zi>")
    add_link_options("$<$<CONFIG:Release>:/DEBUG>" "$<$<CONFIG:Release>:/OPT:REF>" "$<$<CONFIG:Release>:/OPT:ICF>")
endif()

# Core plant/calibration include directories (strictly free of Jolt, GLFW, glad, ImGui)
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/FRCBananaSim/Source
    ${CMAKE_CURRENT_SOURCE_DIR}/External
    ${CMAKE_CURRENT_SOURCE_DIR}/External/stb
    ${CMAKE_CURRENT_SOURCE_DIR}/External/nlohmann
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glm
)

set(ENGINE_EXTERNAL_INCLUDES
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/include
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glad/include
    ${CMAKE_CURRENT_SOURCE_DIR}/External/imgui/include
    ${CMAKE_CURRENT_SOURCE_DIR}/External/imgui/include/imgui
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/include
)

set(IMPLOT_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/External/implot)
set(IMPLOT_SOURCES
    External/implot/implot.cpp
    External/implot/implot_items.cpp
)

set(NTCORE_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/External/ntcore)
set(NTCORE_INCLUDES
    ${NTCORE_ROOT}/include/ntcore
    ${NTCORE_ROOT}/include/wpinet
    ${NTCORE_ROOT}/include/wpiutil
)
set(NTCORE_LIBS
    ${NTCORE_ROOT}/bin/$<CONFIG>/ntcore$<$<CONFIG:Debug>:d>.lib
    ${NTCORE_ROOT}/bin/$<CONFIG>/wpinet$<$<CONFIG:Debug>:d>.lib
    ${NTCORE_ROOT}/bin/$<CONFIG>/wpiutil$<$<CONFIG:Debug>:d>.lib
    ws2_32
    iphlpapi
    psapi
    userenv
    dbghelp
    advapi32
    crypt32
    shell32
    ole32
)

# Headless Jolt-free, UI-free plant & calibration static library
set(PLANT_SOURCES
    FRCBananaSim/Source/Actuation/DCMotorModel.cpp
    FRCBananaSim/Source/Actuation/BatteryModel.cpp
    FRCBananaSim/Source/Actuation/ServoModel.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveParams.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/TireContactModel.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveModuleModel.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveChassisSolver.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveDrivetrainModel.cpp
    FRCBananaSim/Source/Robot/Mechanisms/Model/MechanismPlantModels.cpp
    FRCBananaSim/Source/Robot/DeviceSlotMap.cpp
    FRCBananaSim/Source/Robot/Schema/MaterialLibrary.cpp
    FRCBananaSim/Source/Robot/Schema/RobotManifest.cpp
    FRCBananaSim/Source/Robot/Schema/RobotSidecar.cpp
    FRCBananaSim/Source/Robot/Schema/RobotSchemaLoader.cpp
    FRCBananaSim/Source/Robot/Schema/RobotSidecarSerializer.cpp
    FRCBananaSim/Source/Control/OnControllerPIDModel.cpp
    FRCBananaSim/Source/Telemetry/DrivetrainLogger.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/MemoryTracker.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/TelemetryManager.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/TelemetryTimer.cpp
    FRCBananaSim/Source/Core/Units/Units.cpp
    FRCBananaSim/Source/Core/Parameters/ParameterStore.cpp
    FRCBananaSim/Source/Utils/FixedTimestep.cpp
    FRCBananaSim/Source/Utils/Log.cpp
    FRCBananaSim/Source/Calibration/Sha256.cpp
    FRCBananaSim/Source/Calibration/CalibrationParameterRegistry.cpp
    FRCBananaSim/Source/Calibration/CalibrationOverlay.cpp
    FRCBananaSim/Source/Calibration/LimelightFetch.cpp
    FRCBananaSim/Source/Calibration/LogBundleImporter.cpp
    FRCBananaSim/Source/Calibration/ReplayRunner.cpp
    FRCBananaSim/Source/Calibration/StagedCalibrator.cpp
    FRCBananaSim/Source/Calibration/ChunkTransfer.cpp
    FRCBananaSim/Source/Recording/FrameCodec.cpp
    FRCBananaSim/Source/Recording/RecordingStore.cpp
    FRCBananaSim/Source/Recording/RecordingAdapters.cpp
    FRCBananaSim/Source/Recording/LegacyRunConverter.cpp
    FRCBananaSim/Source/Recording/FitGates.cpp
    FRCBananaSim/Source/Recording/UnitConversion.cpp
    FRCBananaSim/Source/Calibration/CalibrationPoseReconstructor.cpp
    FRCBananaSim/Source/Calibration/CalibrationMenuBuilder.cpp
    FRCBananaSim/Source/Calibration/CalibrationRunArchive.cpp
    FRCBananaSim/Source/Field/FieldSchema.cpp
    FRCBananaSim/Source/Field/FieldImport.cpp
    FRCBananaSim/Source/Field/FieldLoader.cpp
    FRCBananaSim/Source/Field/WpilibAprilTagImport.cpp
    FRCBananaSim/Source/Field/ScoringEngine.cpp
    FRCBananaSim/Source/Field/MatchController.cpp
    FRCBananaSim/Source/Field/PieceManager.cpp
    FRCBananaSim/Source/Renderer/GlbMeshLoader.cpp
    FRCBananaSim/Source/Renderer/RenderSettings.cpp
    FRCBananaSim/Source/Renderer/SmartMaterialMapper.cpp
    FRCBananaSim/Source/Renderer/ArenaLightingRig.cpp
    FRCBananaSim/Source/Renderer/CameraOptics.cpp
    FRCBananaSim/Source/Vision/LimelightProfileStore.cpp
)

# Vendored AprilRobotics/apriltag C99 library (BSD-2-Clause)
file(GLOB APRILTAG_COMMON_SRCS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/External/apriltag/common/*.c")
set(APRILTAG_SOURCES
    External/apriltag/apriltag.c
    External/apriltag/apriltag_pose.c
    External/apriltag/apriltag_quad_thresh.c
    External/apriltag/tag16h5.c
    External/apriltag/tag25h9.c
    External/apriltag/tag36h10.c
    External/apriltag/tag36h11.c
    External/apriltag/tagCircle21h7.c
    External/apriltag/tagCircle49h12.c
    External/apriltag/tagCustom48h12.c
    External/apriltag/tagStandard41h12.c
    External/apriltag/tagStandard52h13.c
    ${APRILTAG_COMMON_SRCS}
)
add_library(apriltag STATIC ${APRILTAG_SOURCES})
set_target_properties(apriltag PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)
target_include_directories(apriltag PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/External/apriltag
    ${CMAKE_CURRENT_SOURCE_DIR}/External/apriltag/common
)
if (MSVC)
    target_compile_options(apriltag PRIVATE /W0)
    target_compile_definitions(apriltag PRIVATE _CRT_SECURE_NO_WARNINGS _CRT_NONSTDC_NO_DEPRECATE WIN32_LEAN_AND_MEAN NOMINMAX)
endif()

# Optional Microsoft ONNX Runtime C++ CPU SDK
set(ONNXRUNTIME_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/External/onnxruntime")
set(ONNXRUNTIME_LIB "${ONNXRUNTIME_ROOT}/lib/onnxruntime.lib")
set(ONNXRUNTIME_DLL "${ONNXRUNTIME_ROOT}/lib/onnxruntime.dll")
option(FRCBANANASIM_ENABLE_ONNX "Enable ONNX Runtime C++ CPU inference when SDK is present" ON)
set(FRCBANANASIM_HAS_ONNX_VAL 0)
if (FRCBANANASIM_ENABLE_ONNX AND EXISTS "${ONNXRUNTIME_LIB}" AND EXISTS "${ONNXRUNTIME_ROOT}/include/onnxruntime_cxx_api.h")
    set(FRCBANANASIM_HAS_ONNX_VAL 1)
endif()

add_library(FRCBananaPlant STATIC ${PLANT_SOURCES})

# Pixel-only vision solvers, AprilTag PnP, HSV color contour, ONNX detector, and latency ring buffer
add_library(FRCBananaVision STATIC
    FRCBananaSim/Source/Vision/AprilTagPnPSolver.cpp
    FRCBananaSim/Source/Vision/ColorContourSolver.cpp
    FRCBananaSim/Source/Vision/OnnxObjectDetector.cpp
    FRCBananaSim/Source/Vision/LatencyRingBuffer.cpp
    FRCBananaSim/Source/Vision/VisionSystem.cpp
)
target_link_libraries(FRCBananaVision PUBLIC
    FRCBananaPlant
    apriltag
)
target_compile_definitions(FRCBananaVision PUBLIC FRCBANANASIM_HAS_ONNX=${FRCBANANASIM_HAS_ONNX_VAL})
if (FRCBANANASIM_HAS_ONNX_VAL)
    target_include_directories(FRCBananaVision PUBLIC ${ONNXRUNTIME_ROOT}/include)
    target_link_libraries(FRCBananaVision PUBLIC ${ONNXRUNTIME_LIB})
    if (MSVC)
        target_link_libraries(FRCBananaVision PUBLIC delayimp)
        target_link_options(FRCBananaVision INTERFACE /DELAYLOAD:onnxruntime.dll)
    endif()
endif()

function(bananasim_copy_onnx_dll target_name)
    if (FRCBANANASIM_HAS_ONNX_VAL AND EXISTS "${ONNXRUNTIME_DLL}")
        add_custom_command(TARGET ${target_name} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${ONNXRUNTIME_DLL}"
                "$<TARGET_FILE_DIR:${target_name}>/onnxruntime.dll"
            COMMENT "Copying onnxruntime.dll for ${target_name}"
        )
    endif()
endfunction()

# Headless WPILib NT4 calibration & Limelight transport library (robot host + desktop client)
add_library(FRCBananaNT4 STATIC
    FRCBananaSim/Source/Calibration/BananaSimStreamClient.cpp
    FRCBananaSim/Source/Vision/LimelightNT4Bridge.cpp
    FRCBananaSim/Source/Vision/LimelightHttpServer.cpp
)
target_compile_definitions(FRCBananaNT4 PUBLIC NO_PROTOBUF)
target_include_directories(FRCBananaNT4 PUBLIC ${NTCORE_INCLUDES})
target_link_libraries(FRCBananaNT4 PUBLIC
    FRCBananaPlant
    FRCBananaVision
    ${NTCORE_LIBS}
)

# Common core simulation sources (ECS, Jolt, Rendering, Sensors, Systems)
set(ENGINE_SOURCES
    FRCBananaSim/Source/Actuation/Systems/ElectricalSystem.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveTerrainProbe.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.cpp
    FRCBananaSim/Source/Robot/RobotAssembler.cpp
    FRCBananaSim/Source/Robot/LinkFrame.cpp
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
    FRCBananaSim/Source/Bridge/SimDeviceDispatcher.cpp
    FRCBananaSim/Source/Bridge/Sha1.cpp
    FRCBananaSim/Source/Bridge/HALSimWebSocketServer.cpp
    FRCBananaSim/Source/Bridge/SharedMemoryBridge.cpp
    FRCBananaSim/Source/Core/Engine.cpp
    FRCBananaSim/Source/Core/SimulationWorld.cpp
    FRCBananaSim/Source/Core/ECS/Core/IComponentStorage.cpp
    FRCBananaSim/Source/Core/ECS/Core/Scene.cpp
    FRCBananaSim/Source/Core/ECS/Core/System.cpp
    FRCBananaSim/Source/Core/ECS/Systems/TransformPropagationSystem.cpp
    FRCBananaSim/Source/Physics/JoltContext.cpp
    FRCBananaSim/Source/Physics/FieldColliderBodies.cpp
    FRCBananaSim/Source/Physics/Systems/PhysicsSystem.cpp
    FRCBananaSim/Source/Physics/Systems/PhysicsDebugDrawSystem.cpp
    FRCBananaSim/Source/Physics/Systems/JointKinematicsSystem.cpp
    FRCBananaSim/Source/Renderer/Camera.cpp
    FRCBananaSim/Source/Renderer/Input.cpp
    FRCBananaSim/Source/Renderer/AprilTagTextureAtlas.cpp
    FRCBananaSim/Source/Renderer/Renderer.cpp
    FRCBananaSim/Source/Renderer/ShaderLibrary.cpp
    FRCBananaSim/Source/Renderer/ShadowSystem.cpp
    FRCBananaSim/Source/Renderer/IblEnvironment.cpp
    FRCBananaSim/Source/Renderer/GlbMeshLoader.cpp
    FRCBananaSim/Source/Renderer/Systems/RenderSystem.cpp
    FRCBananaSim/Source/Vision/VisionValidationRunner.cpp
    FRCBananaSim/Source/Renderer/UI/VisualStudioPanel.cpp
    FRCBananaSim/Source/Renderer/UI/LimelightStudioPanel.cpp
    FRCBananaSim/Source/Vision/VisionValidationRunner.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/ProfilerUI.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/ProfilerWindow.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/SessionLoader.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/SessionManager.cpp
    FRCBananaSim/Source/Telemetry/TelemeteryViewer/TelemetryOverlay.cpp
    FRCBananaSim/Source/Utils/DebugDraw.cpp
    External/glad/src/glad.c
    External/imgui/include/imgui/imgui.cpp
    External/imgui/include/imgui/imgui_draw.cpp
    External/imgui/include/imgui/imgui_tables.cpp
    External/imgui/include/imgui/imgui_widgets.cpp
    External/imgui/include/imgui/backend/imgui_impl_glfw.cpp
    External/imgui/include/imgui/backend/imgui_impl_opengl3.cpp
    ${IMPLOT_SOURCES}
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
    ${ENGINE_EXTERNAL_INCLUDES}
    ${IMPLOT_INCLUDE_DIR}
)

target_link_directories(FRCBananaEngine PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/bin/$<CONFIG>
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/bin/$<CONFIG>
)

target_link_libraries(FRCBananaEngine PUBLIC FRCBananaPlant FRCBananaNT4)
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

target_include_directories(FRCBananaSim PRIVATE ${ENGINE_EXTERNAL_INCLUDES} ${IMPLOT_INCLUDE_DIR})

target_link_directories(FRCBananaSim PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/bin/$<CONFIG>
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/bin/$<CONFIG>
)

target_link_libraries(FRCBananaSim PRIVATE
    FRCBananaNT4
    FRCBananaPlant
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

target_include_directories(Playground PRIVATE ${ENGINE_EXTERNAL_INCLUDES} ${IMPLOT_INCLUDE_DIR} ${NTCORE_INCLUDES})

target_link_directories(Playground PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/bin/$<CONFIG>
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/bin/$<CONFIG>
)

target_link_libraries(Playground PRIVATE
    FRCBananaNT4
    FRCBananaPlant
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
    FRCBananaSim/Source/Tools/Configurator/Panels/NetPanel.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/CameraPanel.cpp
    FRCBananaSim/Source/Tools/Configurator/Panels/LinterPanel.cpp
    FRCBananaSim/Source/Tools/Configurator/SidecarConfiguratorApplication.cpp
    External/glad/src/glad.c
    External/imgui/include/imgui/imgui.cpp
    External/imgui/include/imgui/imgui_draw.cpp
    External/imgui/include/imgui/imgui_tables.cpp
    External/imgui/include/imgui/imgui_widgets.cpp
    External/imgui/include/imgui/backend/imgui_impl_glfw.cpp
    External/imgui/include/imgui/backend/imgui_impl_opengl3.cpp
    ${IMPLOT_SOURCES}
)

add_executable(SidecarConfigurator ${CONFIGURATOR_SOURCES})

target_include_directories(SidecarConfigurator PRIVATE ${ENGINE_EXTERNAL_INCLUDES})

target_link_directories(SidecarConfigurator PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/bin/$<CONFIG>
)

target_link_libraries(SidecarConfigurator PRIVATE
    FRCBananaPlant
    glfw3
    opengl32
    gdi32
    shell32
    ole32
)

# Target: FieldBuilder GUI
add_executable(FieldBuilder
    FRCBananaSim/Source/Tools/FieldBuilder/FieldBuilderApplication.cpp
    FRCBananaSim/Source/Tools/FieldBuilder/FieldBuilderState.cpp
    FRCBananaSim/Source/Tools/FieldBuilder/FieldPreviewGeometry.cpp
    FRCBananaSim/Source/Tools/FieldBuilder/ExpressionEval.cpp
    External/glad/src/glad.c
    External/imgui/include/imgui/imgui.cpp
    External/imgui/include/imgui/imgui_draw.cpp
    External/imgui/include/imgui/imgui_tables.cpp
    External/imgui/include/imgui/imgui_widgets.cpp
    External/imgui/include/imgui/backend/imgui_impl_glfw.cpp
    External/imgui/include/imgui/backend/imgui_impl_opengl3.cpp
    ${IMPLOT_SOURCES}
)
target_include_directories(FieldBuilder PRIVATE ${ENGINE_EXTERNAL_INCLUDES})
target_link_directories(FieldBuilder PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/bin/$<CONFIG>)
target_link_libraries(FieldBuilder PRIVATE FRCBananaPlant glfw3 opengl32 gdi32 shell32 ole32)

set(SIM_RUNTIME_SOURCES
    FRCBananaSim/Source/Actuation/Systems/ElectricalSystem.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveTerrainProbe.cpp
    FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.cpp
    FRCBananaSim/Source/Robot/RobotAssembler.cpp
    FRCBananaSim/Source/Robot/LinkFrame.cpp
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
    FRCBananaSim/Source/Bridge/SimDeviceDispatcher.cpp
    FRCBananaSim/Source/Bridge/Sha1.cpp
    FRCBananaSim/Source/Bridge/HALSimWebSocketServer.cpp
    FRCBananaSim/Source/Bridge/SharedMemoryBridge.cpp
    FRCBananaSim/Source/Core/SimulationWorld.cpp
    FRCBananaSim/Source/Core/ECS/Core/IComponentStorage.cpp
    FRCBananaSim/Source/Core/ECS/Core/Scene.cpp
    FRCBananaSim/Source/Core/ECS/Core/System.cpp
    FRCBananaSim/Source/Core/ECS/Systems/TransformPropagationSystem.cpp
    FRCBananaSim/Source/Physics/JoltContext.cpp
    FRCBananaSim/Source/Physics/FieldColliderBodies.cpp
    FRCBananaSim/Source/Physics/Systems/PhysicsSystem.cpp
    FRCBananaSim/Source/Physics/Systems/JointKinematicsSystem.cpp
    FRCBananaSim/Source/Utils/DebugDraw.cpp
)

# Target: Standalone Headless Simulation CLI Runner (No OpenGL/GLFW dependency)
add_executable(FRCBananaSimHeadless
    ${SIM_RUNTIME_SOURCES}
    FRCBananaSim/Source/Headless/HeadlessRunnerMain.cpp
)

target_include_directories(FRCBananaSimHeadless PRIVATE
    ${ENGINE_EXTERNAL_INCLUDES}
)

target_link_directories(FRCBananaSimHeadless PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/bin/$<CONFIG>
)

target_link_libraries(FRCBananaSimHeadless PRIVATE
    FRCBananaNT4
    FRCBananaPlant
    Jolt
)

# Target 2B: Calibration Configurator (Standalone ImGui + ImPlot + Dual 3D + Embedded Sim Engine + NT4 Client)
set(CALIBRATION_CONFIGURATOR_SOURCES
    FRCBananaSim/Source/Tools/CalibrationConfigurator/CalibrationConfiguratorMain.cpp
    FRCBananaSim/Source/Tools/CalibrationConfigurator/CalibrationConfiguratorApp.cpp
    FRCBananaSim/Source/Tools/CalibrationConfigurator/DualViewport3D.cpp
    FRCBananaSim/Source/Tools/CalibrationConfigurator/CalibrationPlotPanels.cpp
    FRCBananaSim/Source/Tools/CalibrationConfigurator/SimulatedRobotSession.cpp
    ${SIM_RUNTIME_SOURCES}
    External/glad/src/glad.c
    External/imgui/include/imgui/imgui.cpp
    External/imgui/include/imgui/imgui_draw.cpp
    External/imgui/include/imgui/imgui_tables.cpp
    External/imgui/include/imgui/imgui_widgets.cpp
    External/imgui/include/imgui/backend/imgui_impl_glfw.cpp
    External/imgui/include/imgui/backend/imgui_impl_opengl3.cpp
    ${IMPLOT_SOURCES}
)

add_executable(CalibrationConfigurator ${CALIBRATION_CONFIGURATOR_SOURCES})

target_compile_definitions(CalibrationConfigurator PRIVATE NO_PROTOBUF)

target_include_directories(CalibrationConfigurator PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/include
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glad/include
    ${CMAKE_CURRENT_SOURCE_DIR}/External/imgui/include
    ${CMAKE_CURRENT_SOURCE_DIR}/External/imgui/include/imgui
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/include
    ${IMPLOT_INCLUDE_DIR}
    ${NTCORE_INCLUDES}
)

target_link_directories(CalibrationConfigurator PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/bin/$<CONFIG>
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/bin/$<CONFIG>
)

target_link_libraries(CalibrationConfigurator PRIVATE
    FRCBananaNT4
    FRCBananaPlant
    Jolt
    glfw3
    opengl32
    gdi32
)

# Target 3: Headless CTest Executable
enable_testing()

set(TEST_SOURCES
    ${SIM_RUNTIME_SOURCES}
    Tests/Support/TestTerrain.cpp
    Tests/MainTests.cpp
    Tests/Core/UnitsTest.cpp
    Tests/Core/ParameterStoreTest.cpp
    Tests/Physics/PhysicsDeterminismTest.cpp
    Tests/Physics/JointStabilityTest.cpp
    Tests/Actuation/MotorBatteryTest.cpp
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
    Tests/Field/FieldTest.cpp
    FRCBananaSim/Source/Tools/FieldBuilder/FieldBuilderState.cpp
    FRCBananaSim/Source/Tools/FieldBuilder/FieldPreviewGeometry.cpp
    FRCBananaSim/Source/Tools/FieldBuilder/ExpressionEval.cpp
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
    Tests/Interaction/BallChassisContactTest.cpp
    Tests/Robot/ArcRampTest.cpp
    Tests/Robot/CalibrationOverlayTest.cpp
    Tests/Robot/LimelightFetchTest.cpp
    Tests/Robot/CalibrationSwerveTest.cpp
    Tests/Robot/CalibrationMechanismTest.cpp
    Tests/Recording/FrameCodecTest.cpp
    Tests/Recording/RecordingStoreTest.cpp
    Tests/Recording/RecordingAdaptersTest.cpp
    Tests/Recording/UnitConversionTest.cpp
    Tests/Recording/LegacyRunConverterTest.cpp
    Tests/Recording/FitGateTest.cpp
    Tests/Recording/ClockAlignmentTest.cpp
    Tests/Recording/RecorderLoopbackTest.cpp
    Tests/Recording/FmsGatingTest.cpp
    Tests/Robot/CalibrationSplitViewTest.cpp
    Tests/Robot/MultiRobotWorldTest.cpp
    FRCBananaSim/Source/Renderer/Camera.cpp
    FRCBananaSim/Source/Renderer/Input.cpp
    FRCBananaSim/Source/Renderer/AprilTagTextureAtlas.cpp
    FRCBananaSim/Source/Renderer/Renderer.cpp
    FRCBananaSim/Source/Renderer/ShaderLibrary.cpp
    FRCBananaSim/Source/Renderer/ShadowSystem.cpp
    FRCBananaSim/Source/Renderer/IblEnvironment.cpp
    FRCBananaSim/Source/Renderer/Systems/RenderSystem.cpp
    FRCBananaSim/Source/Vision/VisionValidationRunner.cpp
    External/glad/src/glad.c
    External/imgui/include/imgui/backend/imgui_impl_glfw.cpp
    External/imgui/include/imgui/backend/imgui_impl_opengl3.cpp
    ${IMPLOT_SOURCES}
    Tests/Renderer/Block9RenderTests.cpp
    Tests/Renderer/Block10CameraTests.cpp
    Tests/Robot/CameraSchemaAndLinterTests.cpp
    Tests/Vision/LimelightBackendAndNT4Tests.cpp
    Tests/Vision/Block11PixelVisionTests.cpp
)

add_executable(FRCBananaSim_Tests ${TEST_SOURCES})

target_include_directories(FRCBananaSim_Tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Tests
    ${CMAKE_CURRENT_SOURCE_DIR}/Tests/Support
    ${ENGINE_EXTERNAL_INCLUDES}
    ${IMPLOT_INCLUDE_DIR}
)

target_link_directories(FRCBananaSim_Tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/External/glfw/bin/$<CONFIG>
    ${CMAKE_CURRENT_SOURCE_DIR}/External/jolt/bin/$<CONFIG>
)

target_link_libraries(FRCBananaSim_Tests PRIVATE
    FRCBananaNT4
    FRCBananaPlant
    Jolt
    glfw3
    opengl32
    gdi32
)

bananasim_copy_onnx_dll(FRCBananaEngine)
bananasim_copy_onnx_dll(FRCBananaSim)
bananasim_copy_onnx_dll(Playground)
bananasim_copy_onnx_dll(FRCBananaSimHeadless)
bananasim_copy_onnx_dll(CalibrationConfigurator)
bananasim_copy_onnx_dll(FRCBananaSim_Tests)

add_test(NAME UnitsTest COMMAND FRCBananaSim_Tests --units)
add_test(NAME ParameterStoreTest COMMAND FRCBananaSim_Tests --params)
add_test(NAME PhysicsDeterminismTest COMMAND FRCBananaSim_Tests --determinism)
add_test(NAME MotorBatteryTest COMMAND FRCBananaSim_Tests --motor-battery)
add_test(NAME JointStabilityTest COMMAND FRCBananaSim_Tests --joint-stability)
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
add_test(NAME MultiRobotWorldTest COMMAND FRCBananaSim_Tests --multi-robot)
add_test(NAME FullRobotEnduranceTest COMMAND FRCBananaSim_Tests --full-robot-endurance)
add_test(NAME ServoMechanismTest COMMAND FRCBananaSim_Tests --servo-mechanism)
add_test(NAME SchemaSerializationTest COMMAND FRCBananaSim_Tests --schema-serialization)
add_test(NAME ConfiguratorTest COMMAND FRCBananaSim_Tests --configurator)
add_test(NAME RoundTripPipelineTest COMMAND FRCBananaSim_Tests --round-trip)
add_test(NAME EngineCollisionTest COMMAND FRCBananaSim_Tests --engine-collision)
add_test(NAME RollerContactSpikeTest COMMAND FRCBananaSim_Tests --roller-spike)
add_test(NAME BallChassisContactTest COMMAND FRCBananaSim_Tests --ball-chassis)
add_test(NAME NipSandboxTest COMMAND FRCBananaSim_Tests --nip-sandbox)
add_test(NAME RollerContactModelTest COMMAND FRCBananaSim_Tests --roller-contact)
add_test(NAME PassageClearanceTest COMMAND FRCBananaSim_Tests --passage-clearance)
add_test(NAME LinkFrameParityTest COMMAND FRCBananaSim_Tests --link-frame)
add_test(NAME RobotAcceptanceTest COMMAND FRCBananaSim_Tests --acceptance)
add_test(NAME ArcRampTest COMMAND FRCBananaSim_Tests --arc-ramp)
add_test(NAME CalibrationOverlayTest COMMAND FRCBananaSim_Tests --calibration-overlay)
add_test(NAME LimelightFetchTest COMMAND FRCBananaSim_Tests --limelight-fetch)
add_test(NAME CalibrationSwerveTest COMMAND FRCBananaSim_Tests --calibration-swerve)
add_test(NAME CalibrationMechanismTest COMMAND FRCBananaSim_Tests --calibration-mechanism)
add_test(NAME FrameCodecTest COMMAND FRCBananaSim_Tests --recording-frame-codec)
add_test(NAME RecordingStoreTest COMMAND FRCBananaSim_Tests --recording-store)
add_test(NAME RecordingAdaptersTest COMMAND FRCBananaSim_Tests --recording-adapters)
add_test(NAME UnitConversionTest COMMAND FRCBananaSim_Tests --unit-conversion)
add_test(NAME LegacyRunConverterTest COMMAND FRCBananaSim_Tests --legacy-run-converter)
add_test(NAME FitGateTest COMMAND FRCBananaSim_Tests --recording-fit-gates)
add_test(NAME ClockAlignmentTest COMMAND FRCBananaSim_Tests --recording-clock)
add_test(NAME RecorderLoopbackTest COMMAND FRCBananaSim_Tests --recorder-loopback)
add_test(NAME FmsGatingTest COMMAND FRCBananaSim_Tests --recording-fms-gating)
find_program(BANANASIM_PYTHON3 python3)
if (BANANASIM_PYTHON3)
    add_test(NAME AlphaMarkersTest COMMAND ${BANANASIM_PYTHON3} Tools/check_alpha_markers.py)
endif()
add_test(NAME CalibrationSplitViewTest COMMAND FRCBananaSim_Tests --calibration-split-view)
add_test(NAME CalibrationConfiguratorSmokeTest COMMAND CalibrationConfigurator --smoke-test)
add_test(NAME DeviceSlotMapTest COMMAND FRCBananaSim_Tests --device-slot-map)
add_test(NAME ShooterSqueezeTest COMMAND FRCBananaSim_Tests --shooter-squeeze)
add_test(NAME FlightAeroTest COMMAND FRCBananaSim_Tests --flight-aero)
add_test(NAME IntakeCaptureTest COMMAND FRCBananaSim_Tests --intake-capture)
add_test(NAME PipelineIntegrationTest COMMAND FRCBananaSim_Tests --pipeline-integration)
add_test(NAME GamePiecesTest COMMAND FRCBananaSim_Tests --game-pieces)
add_test(NAME FieldTest COMMAND FRCBananaSim_Tests --field-loader)
add_test(NAME Block9RenderTest COMMAND FRCBananaSim_Tests --block9-render)
add_test(NAME Block10CameraTest COMMAND FRCBananaSim_Tests --block10-camera)
add_test(NAME CameraSchemaAndLinterTest COMMAND FRCBananaSim_Tests --camera-schema-linter)
add_test(NAME LimelightBackendAndNT4Test COMMAND FRCBananaSim_Tests --limelight-backend-nt4)
add_test(NAME Block11PixelVisionTest COMMAND FRCBananaSim_Tests --block11-pixel-vision)
add_test(NAME AllTests COMMAND FRCBananaSim_Tests)
# Tests use fixed ports/shared-memory names and repo-relative fixtures.
# Run them from the source tree and never in parallel with each other.
get_property(BANANA_SIM_TESTS DIRECTORY PROPERTY TESTS)
set_tests_properties(${BANANA_SIM_TESTS} PROPERTIES
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    RESOURCE_LOCK banana_sim_tests
)
