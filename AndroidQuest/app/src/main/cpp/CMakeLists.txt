cmake_minimum_required(VERSION 3.22.1)
project(FRCBananaSimQuest LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(FRCBANANASIM_QUEST_LOCAL_PHYSICS
    "Phase 5: Build Jolt Physics v5.6.0 (ARM64 NEON) + SimulationWorld + Wireless HALSim directly into the Quest APK"
    ON)

get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../../.." ABSOLUTE)
set(SRC_ROOT "${REPO_ROOT}/FRCBananaSim/Source")
set(EXT_ROOT "${REPO_ROOT}/External")

find_package(OpenXR REQUIRED CONFIG)

add_library(android_native_app_glue STATIC
    "${ANDROID_NDK}/sources/android/native_app_glue/android_native_app_glue.c"
)
target_include_directories(android_native_app_glue PUBLIC
    "${ANDROID_NDK}/sources/android/native_app_glue"
)

# Portable Plant + Field + GLB + PBR Lighting core (zero GLFW, zero Windows APIs)
set(QUEST_PLANT_SOURCES
    "${SRC_ROOT}/Actuation/DCMotorModel.cpp"
    "${SRC_ROOT}/Actuation/BatteryModel.cpp"
    "${SRC_ROOT}/Actuation/ServoModel.cpp"
    "${SRC_ROOT}/Robot/Drivetrain/Model/SwerveParams.cpp"
    "${SRC_ROOT}/Robot/Drivetrain/Model/TireContactModel.cpp"
    "${SRC_ROOT}/Robot/Drivetrain/Model/SwerveModuleModel.cpp"
    "${SRC_ROOT}/Robot/Drivetrain/Model/SwerveChassisSolver.cpp"
    "${SRC_ROOT}/Robot/Drivetrain/Model/SwerveDrivetrainModel.cpp"
    "${SRC_ROOT}/Robot/Mechanisms/Model/MechanismPlantModels.cpp"
    "${SRC_ROOT}/Robot/MechanismIsolation.cpp"
    "${SRC_ROOT}/Robot/DeviceSlotMap.cpp"
    "${SRC_ROOT}/Robot/Schema/MaterialLibrary.cpp"
    "${SRC_ROOT}/Robot/Schema/RobotManifest.cpp"
    "${SRC_ROOT}/Robot/Schema/RobotSidecar.cpp"
    "${SRC_ROOT}/Robot/Schema/RobotSchemaLoader.cpp"
    "${SRC_ROOT}/Robot/Schema/RobotSidecarSerializer.cpp"
    "${SRC_ROOT}/Control/OnControllerPIDModel.cpp"
    "${SRC_ROOT}/Telemetry/DrivetrainLogger.cpp"
    "${SRC_ROOT}/Telemetry/SliceProfileStats.cpp"
    "${SRC_ROOT}/Telemetry/TelemeteryViewer/MemoryTracker.cpp"
    "${SRC_ROOT}/Telemetry/TelemeteryViewer/TelemetryManager.cpp"
    "${SRC_ROOT}/Telemetry/TelemeteryViewer/TelemetryTimer.cpp"
    "${SRC_ROOT}/Core/Units/Units.cpp"
    "${SRC_ROOT}/Core/Parameters/ParameterStore.cpp"
    "${SRC_ROOT}/Utils/FixedTimestep.cpp"
    "${SRC_ROOT}/Utils/Log.cpp"
    "${SRC_ROOT}/Utils/DebugDraw.cpp"
    "${SRC_ROOT}/Calibration/Sha256.cpp"
    "${SRC_ROOT}/Calibration/CalibrationOverlay.cpp"
    "${SRC_ROOT}/Field/FieldSchema.cpp"
    "${SRC_ROOT}/Field/FieldImport.cpp"
    "${SRC_ROOT}/Field/FieldLoader.cpp"
    "${SRC_ROOT}/Field/WpilibAprilTagImport.cpp"
    "${SRC_ROOT}/Field/ScoringEngine.cpp"
    "${SRC_ROOT}/Field/MatchController.cpp"
    "${SRC_ROOT}/Field/PieceManager.cpp"
    "${SRC_ROOT}/Renderer/GlbMeshLoader.cpp"
    "${SRC_ROOT}/Renderer/RenderSettings.cpp"
    "${SRC_ROOT}/Renderer/SmartMaterialMapper.cpp"
    "${SRC_ROOT}/Renderer/ArenaLightingRig.cpp"
    "${SRC_ROOT}/Renderer/CameraOptics.cpp"
)

# Full Block 9 GLES 3.2 Renderer (PBR, IBL, Shadows, GLB Meshes, AprilTags, ImGui Quad)
set(QUEST_RENDER_SOURCES
    "${SRC_ROOT}/Renderer/Camera.cpp"
    "${SRC_ROOT}/Renderer/Input.cpp"
    "${SRC_ROOT}/Renderer/AprilTagTextureAtlas.cpp"
    "${SRC_ROOT}/Renderer/Renderer.cpp"
    "${SRC_ROOT}/Renderer/ShaderLibrary.cpp"
    "${SRC_ROOT}/Renderer/ShadowSystem.cpp"
    "${SRC_ROOT}/Renderer/IblEnvironment.cpp"
    "${SRC_ROOT}/VR/VrStationRig.cpp"
    "${SRC_ROOT}/VR/VrSession.cpp"
    "${SRC_ROOT}/VR/VrHudSurface.cpp"
    "${SRC_ROOT}/VR/VrNetProtocol.cpp"
    "${SRC_ROOT}/VR/VrAssetCache.cpp"
    "${SRC_ROOT}/VR/VrRemoteSceneBuilder.cpp"
    "${SRC_ROOT}/VR/VrClientSession.cpp"
    "${SRC_ROOT}/VR/VrGamepadDriver.cpp"
    "${SRC_ROOT}/Renderer/UI/CoachStationPanel.cpp"
    "${EXT_ROOT}/imgui/include/imgui/imgui.cpp"
    "${EXT_ROOT}/imgui/include/imgui/imgui_draw.cpp"
    "${EXT_ROOT}/imgui/include/imgui/imgui_tables.cpp"
    "${EXT_ROOT}/imgui/include/imgui/imgui_widgets.cpp"
    "${EXT_ROOT}/imgui/include/imgui/backend/imgui_impl_opengl3.cpp"
)

# Optional Phase 5: On-Quest Jolt Physics ARM64 + Wireless HALSim (UDP :3310 + WS :3300)
set(QUEST_LOCAL_PHYSICS_SOURCES "")
set(QUEST_LOCAL_PHYSICS_LIBS "")
set(QUEST_HAS_LOCAL_PHYSICS 0)

if (FRCBANANASIM_QUEST_LOCAL_PHYSICS)
    include(FetchContent)
    set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
    set(TARGET_UNIT_TESTS OFF CACHE BOOL "" FORCE)
    set(TARGET_HELLO_WORLD OFF CACHE BOOL "" FORCE)
    set(TARGET_PERFORMANCE_TEST OFF CACHE BOOL "" FORCE)
    set(TARGET_SAMPLES OFF CACHE BOOL "" FORCE)
    set(TARGET_VIEWER OFF CACHE BOOL "" FORCE)
    set(ENABLE_ALL_WARNINGS OFF CACHE BOOL "" FORCE)
    set(JPH_PROFILE_ENABLED OFF CACHE BOOL "" FORCE)
    set(JPH_DEBUG_RENDERER OFF CACHE BOOL "" FORCE)
    set(JPH_OBJECT_STREAM OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
        JoltPhysics
        GIT_REPOSITORY https://github.com/jrouwe/JoltPhysics.git
        GIT_TAG v5.6.0
        GIT_SHALLOW TRUE
        SOURCE_SUBDIR Build
    )
    FetchContent_MakeAvailable(JoltPhysics)

    set(QUEST_LOCAL_PHYSICS_SOURCES
        "${SRC_ROOT}/Actuation/Systems/ElectricalSystem.cpp"
        "${SRC_ROOT}/Robot/Drivetrain/Systems/SwerveTerrainProbe.cpp"
        "${SRC_ROOT}/Robot/Drivetrain/Systems/SwerveDriveSystem.cpp"
        "${SRC_ROOT}/Robot/RobotAssembler.cpp"
        "${SRC_ROOT}/Robot/LinkFrame.cpp"
        "${SRC_ROOT}/Robot/Mechanisms/Systems/ElevatorSystem.cpp"
        "${SRC_ROOT}/Robot/Mechanisms/Systems/CompositeMassSystem.cpp"
        "${SRC_ROOT}/Robot/Mechanisms/Systems/MechanismSystem.cpp"
        "${SRC_ROOT}/Robot/Mechanisms/Systems/FlywheelSystem.cpp"
        "${SRC_ROOT}/Robot/Mechanisms/Systems/DifferentialMechanismSystem.cpp"
        "${SRC_ROOT}/Interaction/Systems/FlightAerodynamicsSystem.cpp"
        "${SRC_ROOT}/Interaction/Model/RollerBallContactModel.cpp"
        "${SRC_ROOT}/Interaction/Model/CompliantSurfaceModel.cpp"
        "${SRC_ROOT}/Interaction/Systems/RollerContactSystem.cpp"
        "${SRC_ROOT}/Robot/Sensors/Models/EncoderSensorModel.cpp"
        "${SRC_ROOT}/Robot/Sensors/Models/IMUSensorModel.cpp"
        "${SRC_ROOT}/Robot/Sensors/Systems/SensorSystem.cpp"
        "${SRC_ROOT}/Bridge/SimDeviceDispatcher.cpp"
        "${SRC_ROOT}/Bridge/Sha1.cpp"
        "${SRC_ROOT}/Bridge/HALSimWebSocketServer.cpp"
        "${SRC_ROOT}/Bridge/SharedMemoryBridge.cpp"
        "${SRC_ROOT}/Bridge/NetworkHalBridge.cpp"
        "${SRC_ROOT}/Core/SimulationWorld.cpp"
        "${SRC_ROOT}/Core/ECS/Core/IComponentStorage.cpp"
        "${SRC_ROOT}/Core/ECS/Core/Scene.cpp"
        "${SRC_ROOT}/Core/ECS/Core/System.cpp"
        "${SRC_ROOT}/Core/ECS/Systems/TransformPropagationSystem.cpp"
        "${SRC_ROOT}/Physics/JoltContext.cpp"
        "${SRC_ROOT}/Physics/FieldColliderBodies.cpp"
        "${SRC_ROOT}/Physics/CustomBallSolver.cpp"
        "${SRC_ROOT}/Physics/Systems/PhysicsSystem.cpp"
        "${SRC_ROOT}/Physics/Systems/JointKinematicsSystem.cpp"
        "${SRC_ROOT}/Renderer/Systems/RenderSystem.cpp"
        "${SRC_ROOT}/Renderer/Scene/FieldVisualBuilder.cpp"
        "${SRC_ROOT}/Renderer/Scene/RobotVisualBuilder.cpp"
    )
    set(QUEST_LOCAL_PHYSICS_LIBS Jolt)
    set(QUEST_HAS_LOCAL_PHYSICS 1)
endif()

add_library(frcbananasim_quest SHARED
    QuestMain.cpp
    ${QUEST_PLANT_SOURCES}
    ${QUEST_RENDER_SOURCES}
    ${QUEST_LOCAL_PHYSICS_SOURCES}
)

target_compile_definitions(frcbananasim_quest PRIVATE
    FRCBANANASIM_GLES=1
    FRCBANANASIM_HAS_OPENXR=1
    FRCBANANASIM_QUEST_HAS_LOCAL_PHYSICS=${QUEST_HAS_LOCAL_PHYSICS}
    IMGUI_IMPL_OPENGL_ES3
)

target_include_directories(frcbananasim_quest PRIVATE
    "${SRC_ROOT}"
    "${EXT_ROOT}"
    "${EXT_ROOT}/glm"
    "${EXT_ROOT}/nlohmann"
    "${EXT_ROOT}/stb"
    "${EXT_ROOT}/imgui/include"
    "${EXT_ROOT}/imgui/include/imgui"
)

target_link_libraries(frcbananasim_quest PRIVATE
    android_native_app_glue
    OpenXR::openxr_loader
    ${QUEST_LOCAL_PHYSICS_LIBS}
    android
    EGL
    GLESv3
    log
)
