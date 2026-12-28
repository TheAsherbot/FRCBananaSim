/**
 * @file Main.cpp
 * @brief Interactive 3D HALSim-driven full-robot test station.
 *
 * The robot is selected with --robot/--manifest, $BANANASIM_ROBOT,
 * banana_sim.cfg, or single-robot discovery under Resources/Robots/
 * (see Playground/RobotSession.h); no robot identity is hardcoded.
 *
 * All robot controls (drivetrain, mechanisms, servos) are driven exclusively by
 * robot code through the shared-memory bridge (halsim_bananasim HALSim
 * extension) when it is connected, falling back to WPILib HALSim WebSocket
 * commands (ws://127.0.0.1:3300/wpilibws). The ImGui HUD
 * provides read-only live telemetry and basic simulation tools (floor ball spawning,
 * diagnostic CSV export, simulation speed/reset, camera, and debug draw toggles).
 * The test station starts and resets with no floor balls; spawn them explicitly.
 */

 /**
  * DEVLOG WIRTTEN BY ASHER.
  *
  *  12/15/26
  *      Got a fully working Block 8B with being able to play a match with raven in the simulation. Only score 40 points, which shows how hard raven dirve.
  *
  *  12/16/26
  *      Added the better renderer, and added all the parts of limelight
  *
  *  12/17/26
  *      Trying to optimize how limelight works rn. It is running 600 fps before limelight, then with 2 limelights it is down to 15 fps... Need something better.
  *
  */


  /**
   * Stuff to do:
   *  - Add mechanism tests so I can easily test each part of the robot in the sim.
   *  - Add the ability for squishy wheels
   *  - Make reven work amazingly
   *  - Test working on 2025 game, with the 131 bot.
   *
   *
   *
   *
   * 
   *
   *  - Add Multi robot control so that we can actually edo a 6 robot match.
   *
   */


#include "Core/Engine.h"
#include "Core/SimulationWorld.h"
#include "Telemetry/SliceProfileStats.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Components/HierarchyComponent.h"
#include "Core/ECS/Systems/TransformPropagationSystem.h"
#include "Physics/PhysicsConfig.h"
#include "Physics/JoltContext.h"
#include "Physics/FieldColliderBodies.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/JointComponent.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Drivetrain/Components/SwerveChassisComponent.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/Sensors/Components/IMUComponent.h"
#include "Robot/Sensors/Components/EncoderComponent.h"
#include "Robot/Sensors/Components/LimitSwitchComponent.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Robot/Sensors/Components/AnalogInputComponent.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Renderer/Renderer.h"
#include "Renderer/CameraOptics.h"
#include "Renderer/Components/MeshComponent.h"
#include "Renderer/Scene/FieldVisualBuilder.h"
#include "Renderer/Scene/RobotVisualBuilder.h"
#include "Renderer/Systems/RenderSystem.h"
#include "Renderer/UI/VisualStudioPanel.h"
#include "Renderer/UI/LimelightStudioPanel.h"
#include "Renderer/UI/CoachStationPanel.h"
#include "VR/VrSession.h"
#include "VR/VrStationRig.h"
#include "VR/VrHudSurface.h"
#include "VR/VrHostServer.h"
#include "Calibration/Sha256.h"
#include "Telemetry/DrivetrainLogger.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Telemetry/TelemeteryViewer/TelemetryManager.h"
#include "Telemetry/TelemeteryViewer/TelemetryOverlay.h"
#include "Telemetry/TelemeteryViewer/ProfilerWindow.h"
#include "Bridge/HALSimWebSocketServer.h"
#include "Bridge/SharedMemoryBridge.h"
#include "Vision/LimelightHttpServer.h"
#include "Vision/LimelightNT4Bridge.h"
#include "Vision/LimelightProfileStore.h"
#include "Vision/VisionSystem.h"
#include "Robot/LinkFrame.h"
#include "Playground/RobotSession.h"
#include "Robot/DeviceSlotMap.h"
#include "Control/SimControlBoundary.h"
#include "Field/FieldLoader.h"
#include "Field/MatchController.h"
#include "Field/PieceManager.h"
#include "Utils/DebugDraw.h"
#include "Utils/Log.h"

#include "Renderer/GlApi.h"
#include <GLFW/glfw3.h>
#include <imgui/imgui.h>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>


#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#include <shlobj.h>

// Force NVIDIA Optimus / AMD PowerXpress laptops to bind the OpenGL context to
// the discrete high-performance GPU so OpenXR (Meta Quest Link) matches the HMD GPU
// instead of failing xrCreateSession with XR_ERROR_GRAPHICS_DEVICE_INVALID on an iGPU.
extern "C" {
    __declspec(dllexport) unsigned long NvOptimusEnablement = 0x00000001;
    __declspec(dllexport) int AmdPowerXpressRequestHighPerformance = 1;
}
#endif

using namespace FRCBananaSim::Core::ECS::Core;
using namespace FRCBananaSim::Core::ECS::Components;
using namespace FRCBananaSim::Physics::Components;
using namespace FRCBananaSim::Renderer::Components;
using namespace FRCBananaSim::Control;
using namespace FRCBananaSim::Robot::Mechanisms::Components;
using namespace FRCBananaSim::Robot::Sensors::Components;
using namespace FRCBananaSim::Interaction::Components;

namespace
{
    using FRCBananaSim::Renderer::ApplyRobotVisualVisibility;
    using FRCBananaSim::Renderer::BuildAutoVisualsForRobot;
    using FRCBananaSim::Renderer::BuildFieldVisuals;
    using FRCBananaSim::Renderer::FieldColliderEngineRotation;
    using FRCBananaSim::Renderer::SetGroundVisualAlpha;
    using FRCBananaSim::Renderer::RobotVisualSets;
    using FRCBananaSim::Renderer::RollerVisualBinding;

    struct ShotRecord
    {
        double exitSpeedMPerS{ 0.0 };
        double exitElevDeg{ 0.0 };
        double exitAzimDeg{ 0.0 };
        glm::vec3 landPos{ 0.0f };
    };

    struct BallTracker
    {
        Entity entity{ invalidEntity };
        bool launched{ false };
        bool landed{ false };
        double exitSpeedMPerS{ 0.0 };
        glm::vec3 launchVel{ 0.0f };
        double lifeTimeS{ 0.0 };
    };


    // Block 8C-2 match roster (Main slots 0..5). Slot 0 is the
    // launch-configured robot (folder fixed at launch, but its
    // station/start pose are adjustable here); slots 1..5 are
    // added/removed from the Match Roster tab.
    struct RosterEntry
    {
        char folder[512]{};
        int stationIdx = 0; // index into kRosterStations
        // 0 = station pose, 1 = start-line slider, 2 = custom X/Y/heading
        int poseMode = 0;
        double xM = 0.0;
        double yM = 0.0;
        double headingDeg = 0.0;
        // Meters along the derived start line from its center
        // (poseMode 1); xM/yM/headingDeg stay synced with it.
        double startLineOffsetM = 0.0;
        // Meters perpendicular to the start line (poseMode 1):
        // positive = forward, toward field center past the
        // line; negative = back behind it. 0 = bumper on line.
        double startLineForwardM = 0.0;
        std::string status;
    };
    // A match start line derived from the loaded field pack
    // (alliance start zone, else alliance station poses) in
    // WPILib NWU meters. Generic across seasons: no field
    // size, line position, or heading is hardcoded.
    struct RosterStartLine
    {
        bool valid = false;
        glm::dvec2 center{ 0.0, 0.0 }; // point on the line
        glm::dvec2 axis{ 0.0, 1.0 };   // unit, along the line
        double halfLengthM = 0.0;       // usable half-extent
        double headingDeg = 0.0;        // facing field center
        bool thinLine = false;          // zone is a line, not an area
        std::string source;             // where it came from
    };
    inline constexpr const char* kRosterStationLabels[7] = {
        "Unknown", "Blue1", "Blue2", "Blue3", "Red1", "Red2", "Red3" };
    inline constexpr FRCBananaSim::Control::AllianceStation kRosterStations[7] = {
        FRCBananaSim::Control::AllianceStation::Unknown,
        FRCBananaSim::Control::AllianceStation::Blue1,
        FRCBananaSim::Control::AllianceStation::Blue2,
        FRCBananaSim::Control::AllianceStation::Blue3,
        FRCBananaSim::Control::AllianceStation::Red1,
        FRCBananaSim::Control::AllianceStation::Red2,
        FRCBananaSim::Control::AllianceStation::Red3 };

#ifdef _WIN32
    inline int CALLBACK RosterBrowseCallback(HWND hwnd, UINT uMsg,
        LPARAM, LPARAM lpData)
    {
        if (uMsg == BFFM_INITIALIZED && lpData)
            SendMessageA(hwnd, BFFM_SETSELECTIONA, TRUE, lpData);
        return 0;
    }
    inline std::string ShowRosterFolderDialog(const std::string& defaultDir)
    {
        char displayName[MAX_PATH]{};
        BROWSEINFOA bi{};
        bi.hwndOwner = GetActiveWindow();
        bi.pszDisplayName = displayName;
        bi.lpszTitle = "Select Robot Folder (manifest.json + sidecar.json)";
        bi.ulFlags = BIF_RETURNONLYFSDIRS | BIF_NEWDIALOGSTYLE;

        bi.lpfn = RosterBrowseCallback;
        bi.lParam = reinterpret_cast<LPARAM>(defaultDir.c_str());
        LPITEMIDLIST pidl = SHBrowseForFolderA(&bi);
        if (!pidl) return {};
        char path[MAX_PATH]{};
        const bool ok = SHGetPathFromIDListA(pidl, path) != FALSE;
        CoTaskMemFree(pidl);

        return ok ? std::string(path) : std::string{};
    }
#endif

    void DrawOrientedBox(const glm::vec3& center, const glm::quat& orientation,
        const glm::vec3& halfExtents, const glm::vec3& color, bool depthTest)
    {
        glm::vec3 c[8] = {

            center + orientation * glm::vec3(-halfExtents.x, -halfExtents.y, -halfExtents.z),
            center + orientation * glm::vec3( halfExtents.x, -halfExtents.y, -halfExtents.z),
            center + orientation * glm::vec3( halfExtents.x,  halfExtents.y, -halfExtents.z),
            center + orientation * glm::vec3(-halfExtents.x,  halfExtents.y, -halfExtents.z),

            center + orientation * glm::vec3(-halfExtents.x, -halfExtents.y,  halfExtents.z),
            center + orientation * glm::vec3( halfExtents.x, -halfExtents.y,  halfExtents.z),
            center + orientation * glm::vec3( halfExtents.x,  halfExtents.y,  halfExtents.z),

            center + orientation * glm::vec3(-halfExtents.x,  halfExtents.y,  halfExtents.z)
        };


        FRCBananaSim::Utils::DebugDraw::Line(c[0], c[1], color, depthTest);

        FRCBananaSim::Utils::DebugDraw::Line(c[1], c[2], color, depthTest);

        FRCBananaSim::Utils::DebugDraw::Line(c[2], c[3], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[3], c[0], color, depthTest);

        FRCBananaSim::Utils::DebugDraw::Line(c[4], c[5], color, depthTest);
        
        FRCBananaSim::Utils::DebugDraw::Line(c[5], c[6], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[6], c[7], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[7], c[4], color, depthTest);

        FRCBananaSim::Utils::DebugDraw::Line(c[0], c[4], color, depthTest);
        
        FRCBananaSim::Utils::DebugDraw::Line(c[1], c[5], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[2], c[6], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[3], c[7], color, depthTest);

    }

    void RenderSceneDebugDraw(
        Scene& scene,
        bool showColliders,
        bool showWheelContacts,
        bool showBeamBreakLasers,
        bool showTrajectoryTrails,
        bool alwaysOnTop,
        const FRCBananaSim::Robot::AssembledRobot& robot,
        const std::unordered_map<Entity, std::vector<glm::vec3>>& trajectoryHistory,
        const FRCBananaSim::Field::FieldManifest* fieldManifest = nullptr)
    {
        bool depthTest = !alwaysOnTop;

        if (showColliders)
        {
            auto entities = scene.Query<ColliderComponent, TransformComponent>();
            for (Entity e : entities)
            {
                auto* col = scene.GetComponent<ColliderComponent>(e);
                auto* t = scene.GetComponent<TransformComponent>(e);

                if (!col || !t) continue;

                glm::vec3 center = t->position + (t->rotation * col->localOffset);
                glm::quat rot = t->rotation * col->localRotation;

                glm::vec3 color(0.2f, 0.9f, 0.3f);

                if (e == robot.chassisEntity)
                {
                    color = glm::vec3(0.2f, 0.5f, 1.0f);

                }

                switch (col->shape)
                {
                case ColliderShape::Box:
                    DrawOrientedBox(center, rot, col->boxHalfExtents, color, depthTest);
                    break;
                case ColliderShape::Sphere:
                    FRCBananaSim::Utils::DebugDraw::Sphere(center, col->radius, color, 16, depthTest);

                    break;
                case ColliderShape::Cylinder:

                case ColliderShape::Capsule:
                    FRCBananaSim::Utils::DebugDraw::Cylinder(center, rot, col->radius, col->halfHeight, color, 16, depthTest);

                    break;
                default:
                    break;
                }
            }

            if (fieldManifest)
            {
                for (const auto& c : fieldManifest->colliders)
                {

                    if (c.hidden) continue;
                    const glm::dvec3 engD = FRCBananaSim::Field::FieldCoords::WpiNwuToEngine(
                        c.centerM, fieldManifest->fieldLengthM, fieldManifest->fieldWidthM);
                    const glm::vec3 center(static_cast<float>(engD.x), static_cast<float>(engD.y), static_cast<float>(engD.z));

                    const glm::quat rot = FieldColliderEngineRotation(c);

                    const glm::vec3 color = c.oneWay
                        ? glm::vec3(0.25f, 0.85f, 0.95f)
                        : glm::vec3(0.90f, 0.65f, 0.25f);
                    glm::dvec3 h = c.halfExtentsM;

                    h.x = std::max(0.005, h.x);
                    h.y = std::max(0.005, h.y);
                    h.z = std::max(0.005, h.z);

                    if (c.shape == "Sphere")
                    {

                        const float r = static_cast<float>(c.radiusM > 0 ? c.radiusM : std::max({h.x, h.y, h.z}));
                        FRCBananaSim::Utils::DebugDraw::Sphere(center, r, color, 12, depthTest);
                    }
                    else if (c.shape == "Bar")
                    {
                        const float r = static_cast<float>(c.radiusM > 0 ? c.radiusM : h.x);
                        const float hh = static_cast<float>(c.halfHeightM > 0 ? c.halfHeightM : h.y);
                        FRCBananaSim::Utils::DebugDraw::Cylinder(center, rot, r, hh, color, 12, depthTest);
                    }
                    else if (c.shape == "Cylinder")
                    {
                        const float r = static_cast<float>(c.radiusM > 0 ? c.radiusM : std::max(h.x, h.y));

                        const float hh = static_cast<float>(c.halfHeightM > 0 ? c.halfHeightM : h.z);
                        FRCBananaSim::Utils::DebugDraw::Cylinder(center, rot, r, hh, color, 12, depthTest);
                    }
                    else if (c.shape == "Capsule")
                    {
                        const float r = static_cast<float>(c.radiusM > 0 ? c.radiusM : std::max(h.x, h.y));
                        const float hh = static_cast<float>(c.halfHeightM > 0 ? c.halfHeightM : std::max(0.01, h.z - r));
                        FRCBananaSim::Utils::DebugDraw::Cylinder(center, rot, r, hh + r, color, 12, depthTest);
                    }
                    else if ((c.shape == "Compound" && !c.subHullsM.empty()) ||
                             (c.shape == "Hull" && c.hullVerticesM.size() >= 4) ||
                             c.shape == "Wedge" || c.shape == "Ramp")
                    {
                        // Draw the actual hull geometry, not the bounding
                        // box: a TwoWayRamp bump is two triangular-prism
                        // sub-hulls, and its AABB reads as a ginormous box.
                        std::vector<std::vector<glm::dvec3>> hulls;
                        if (c.shape == "Compound") hulls = c.subHullsM;
                        else if (c.shape == "Hull") hulls = {c.hullVerticesM};
                        else hulls = {{{-h.x,-h.y,-h.z},{h.x,-h.y,-h.z},
                                       {h.x,h.y,-h.z},{-h.x,h.y,-h.z},
                                       {h.x,-h.y,h.z},{h.x,h.y,h.z}}};
                        for (const auto& hull : hulls)
                        {
                            std::vector<glm::vec3> pts;
                            for (const auto& p : hull)
                                pts.push_back(center + rot * glm::vec3(
                                    static_cast<float>(p.y),
                                    static_cast<float>(p.z),
                                    static_cast<float>(p.x)));
                            if (pts.size() <= 24)
                            {
                                for (size_t a = 0; a < pts.size(); ++a)
                                    for (size_t b = a + 1; b < pts.size(); ++b)
                                        FRCBananaSim::Utils::DebugDraw::Line(
                                            pts[a], pts[b], color, depthTest);
                            }
                            else
                            {
                                glm::vec3 centroid(0.0f);
                                for (const auto& p : pts) centroid += p;
                                centroid /= static_cast<float>(pts.size());
                                for (const auto& p : pts)
                                    FRCBananaSim::Utils::DebugDraw::Line(
                                        centroid, p, color, depthTest);
                            }
                        }
                    }
                    else
                    {
                        DrawOrientedBox(center, rot,
                            glm::vec3(static_cast<float>(h.y), static_cast<float>(h.z), static_cast<float>(h.x)),
                            color, depthTest);
                    }
                }
            }
        }

        if (showBeamBreakLasers)
        {
            auto bbEntities = scene.Query<BeamBreakComponent>();
            for (Entity e : bbEntities)
            {
                auto* bb = scene.GetComponent<BeamBreakComponent>(e);
                if (!bb) continue;

                glm::vec3 linkPos(0.0f);
                glm::quat linkRot(1.0f, 0.0f, 0.0f, 0.0f);
                if (bb->parentLink != invalidEntity)
                {

                    auto* wt = scene.GetComponent<WorldTransformComponent>(bb->parentLink);
                    auto* t = scene.GetComponent<TransformComponent>(bb->parentLink);
                    if (wt)
                    {
                        linkPos = wt->worldPosition;

                        linkRot = wt->worldRotation;
                    }
                    else if (t)
                    {
                        linkPos = t->position;
                        linkRot = t->rotation;
                    }
                }

                glm::vec3 p0 = linkPos + (linkRot * bb->emitterLocalPosM);
                glm::vec3 p1 = linkPos + (linkRot * bb->receiverLocalPosM);
                if (glm::distance(p0, p1) < 1e-4f) continue;

                bool isTripped = bb->isBroken || bb->dioState;
                glm::vec3 laserColor = isTripped
                    ? glm::vec3(1.0f, 0.15f, 0.15f)

                    : glm::vec3(0.1f, 0.95f, 0.3f);

                FRCBananaSim::Utils::DebugDraw::Line(p0, p1, laserColor, false);
                FRCBananaSim::Utils::DebugDraw::Sphere(p0, 0.015f, laserColor, 8, false);
                FRCBananaSim::Utils::DebugDraw::Sphere(p1, 0.015f, laserColor, 8, false);

            }
        }

        if (showTrajectoryTrails)
        {
            for (const auto& [pe, trail] : trajectoryHistory)
            {
                if (trail.size() < 2) continue;

                glm::vec3 trailColor(1.0f, 0.55f, 0.1f);

                for (size_t i = 0; i + 1 < trail.size(); ++i)
                {
                    FRCBananaSim::Utils::DebugDraw::Line(trail[i], trail[i + 1], trailColor, depthTest);
                }
            }
        }

        if (showWheelContacts && robot.swerveSystem)
        {
            auto* model = robot.swerveSystem->GetModel();

            auto* chassisT = scene.GetComponent<TransformComponent>(robot.chassisEntity);
            if (model && chassisT)
            {
                const auto& cfg = model->GetConfig();

                const float wheelR = static_cast<float>(cfg.tire.wheelRadius);
                const float wheelW = static_cast<float>(cfg.tire.wheelWidth);

                // chassisT is the base_link origin (at ground level; module
                // pos_m Y = 0), not the plant CG. The plant hub offset
                // (-centerOfMassHeight + wheelRadius) is relative to the
                // CG, which sits centerOfMassOffset.z above the origin, so
                // 
                // relative to the origin the hub is at wheelRadius. Using
                // the CG-relative offset here drew the wheels one CG
                // height below the carpet once CompositeMassSystem set
                // centerOfMassHeight to the composite CG height.
                const float hubLocalY = static_cast<float>(
                    cfg.chassis.centerOfMassOffset.z -
                    cfg.chassis.centerOfMassHeight + cfg.tire.wheelRadius);

                for (uint32_t i = 0; i < SWERVE_MODULE_COUNT; ++i)
                {
                    const auto& modState = model->GetModule(i).GetState();
                    const auto& modPlacement = model->GetModule(i).GetPlacement();

                    // NWU (+X Forward, +Y Left) -> Engine (+X Left, +Y Up, +Z Forward)
                    glm::vec3 modHubEng(modPlacement.locationOnChassis.y, hubLocalY, modPlacement.locationOnChassis.x);
                    glm::vec3 worldHubPos = chassisT->position + (chassisT->rotation * modHubEng);
                    glm::vec3 worldContactPos = worldHubPos + (chassisT->rotation * glm::vec3(0.0f, -wheelR, 0.0f));

                    // Draw oriented swerve wheel wireframe cylinder
                    // NWU steer CCW+ is rotation about engine -Y.
                    glm::quat steerLocal = glm::angleAxis(static_cast<float>(-modState.steerAngle), glm::vec3(0.0f, 1.0f, 0.0f));
                    glm::quat wheelAlign = glm::angleAxis(glm::radians(90.0f), glm::vec3(0.0f, 0.0f, 1.0f));
                    glm::quat worldWheelRot = chassisT->rotation * steerLocal * wheelAlign;
                    FRCBananaSim::Utils::DebugDraw::Cylinder(
                        worldHubPos, worldWheelRot, wheelR, wheelW * 0.5f,
                        glm::vec3(0.95f, 0.85f, 0.25f), 14, depthTest);

                    double normalF = modState.contactState.normalForce;
                    if (normalF > 0.0)
                    {
                        float spikeH = static_cast<float>(std::min(0.25, normalF / 600.0));
                        glm::vec3 spikeColor = (modState.contactState.saturationRatio > 1.0)
                            ? glm::vec3(1.0f, 0.2f, 0.2f)
                            : glm::vec3(0.2f, 1.0f, 0.3f);
                        FRCBananaSim::Utils::DebugDraw::Line(
                            worldContactPos, worldContactPos + glm::vec3(0.0f, spikeH, 0.0f), spikeColor, depthTest);
                    }
                    else
                    {
                        FRCBananaSim::Utils::DebugDraw::Line(
                            worldContactPos, worldContactPos + glm::vec3(0.0f, 0.03f, 0.0f),
                            glm::vec3(0.8f, 0.2f, 0.2f), depthTest);
                    }
                }
            }
        }
    }
}

int main(int argc, char* argv[])
{
    // Parse Block 10 Vision / NT4 CLI options while preserving robot-selection arguments.
    std::string nt4Host = "127.0.0.1";
    uint16_t nt4Port = 5810;
    bool nt4ServerMode = false;
    bool enableVisionWeb = true;
    bool profileFrames = false;
    bool activateLimelights = false;
    bool cliStartVr = false;
    bool cliStartVrHost = false;
    bool cliVrSeated = false;
    bool cliEnableNetHal = false;
    FRCBananaSim::VR::VrPresentationMode cliVrMode = FRCBananaSim::VR::VrPresentationMode::CompetitionCoach;
    std::string cliVrStation;
    FRCBananaSim::Vision::VisionPipelineMode visionPipelineMode = FRCBananaSim::Vision::VisionPipelineMode::VisionOnly;
    FRCBananaSim::Vision::VisionThreadingMode visionThreadingMode = FRCBananaSim::Vision::VisionThreadingMode::Multithreaded;
    double exitAfterSimS = 0.0;
    uint64_t exitAfterFrames = 0;
    std::string fieldOverride;
    std::vector<char*> filteredArgv;
    filteredArgv.reserve(static_cast<size_t>(argc));
    if (argc > 0) filteredArgv.push_back(argv[0]);
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i] ? argv[i] : "";
        if (arg == "--nt4-server")
        {
            nt4ServerMode = true;
        }
        else if (arg == "--no-vision-web")
        {
            enableVisionWeb = false;
        }
        else if (arg == "--profile-frames")
        {
            profileFrames = true;
        }
        else if (arg == "--activate-limelights")
        {
            activateLimelights = true;
        }
        else if (arg == "--vr")
        {
            cliStartVr = true;
        }
        else if (arg == "--vr-host")
        {
            cliStartVrHost = true;
        }
        else if (arg == "--vr-seated")
        {
            cliVrSeated = true;
        }
        else if (arg == "--net-hal")
        {
            cliEnableNetHal = true;
        }
        else if (arg == "--vr-mode" && i + 1 < argc)
        {
            const std::string m = argv[++i] ? argv[i] : "";
            cliVrMode = (m == "solo" || m == "hud")
                ? FRCBananaSim::VR::VrPresentationMode::SoloFullHud
                : FRCBananaSim::VR::VrPresentationMode::CompetitionCoach;
        }
        else if (arg.rfind("--vr-mode=", 0) == 0)
        {
            const std::string m = arg.substr(10);
            cliVrMode = (m == "solo" || m == "hud")
                ? FRCBananaSim::VR::VrPresentationMode::SoloFullHud
                : FRCBananaSim::VR::VrPresentationMode::CompetitionCoach;
        }
        else if (arg == "--vr-station" && i + 1 < argc)
        {
            cliVrStation = argv[++i] ? argv[i] : "";
        }
        else if (arg.rfind("--vr-station=", 0) == 0)
        {
            cliVrStation = arg.substr(13);
        }
        else if (arg == "--limelight" && i + 1 < argc)
        {
            const std::string modeStr = argv[++i] ? argv[i] : "";
            if (modeStr == "fast" || modeStr == "analytical")
                visionPipelineMode = FRCBananaSim::Vision::VisionPipelineMode::FastAnalytical;
            else if (modeStr == "hybrid")
                visionPipelineMode = FRCBananaSim::Vision::VisionPipelineMode::HybridRaycast;
            else if (modeStr == "vision" || modeStr == "vision-only" || modeStr == "full")
                visionPipelineMode = FRCBananaSim::Vision::VisionPipelineMode::VisionOnly;
            else
            {
                std::cerr << "Unknown --limelight mode '" << modeStr << "' (expected fast|analytical|hybrid|vision|full)\n";
                return 2;
            }
        }
        else if (arg.rfind("--limelight=", 0) == 0)
        {
            const std::string modeStr = arg.substr(12);
            if (modeStr == "fast" || modeStr == "analytical")
                visionPipelineMode = FRCBananaSim::Vision::VisionPipelineMode::FastAnalytical;
            else if (modeStr == "hybrid")
                visionPipelineMode = FRCBananaSim::Vision::VisionPipelineMode::HybridRaycast;
            else if (modeStr == "vision" || modeStr == "vision-only" || modeStr == "full")
                visionPipelineMode = FRCBananaSim::Vision::VisionPipelineMode::VisionOnly;
            else
            {
                std::cerr << "Unknown --limelight mode '" << modeStr << "' (expected fast|analytical|hybrid|vision|full)\n";
                return 2;
            }
        }
        else if (arg == "--limelight-threads" && i + 1 < argc)
        {
            const std::string thrStr = argv[++i] ? argv[i] : "";
            if (thrStr == "multithreaded" || thrStr == "mt" || thrStr == "multi")
                visionThreadingMode = FRCBananaSim::Vision::VisionThreadingMode::Multithreaded;
            else if (thrStr == "main" || thrStr == "main-thread" || thrStr == "single" || thrStr == "st")
                visionThreadingMode = FRCBananaSim::Vision::VisionThreadingMode::MainThreadOnly;
            else
            {
                std::cerr << "Unknown --limelight-threads mode '" << thrStr << "' (expected multithreaded|main-thread)\n";
                return 2;
            }
        }
        else if (arg.rfind("--limelight-threads=", 0) == 0)
        {
            const std::string thrStr = arg.substr(20);
            if (thrStr == "multithreaded" || thrStr == "mt" || thrStr == "multi")
                visionThreadingMode = FRCBananaSim::Vision::VisionThreadingMode::Multithreaded;
            else if (thrStr == "main" || thrStr == "main-thread" || thrStr == "single" || thrStr == "st")
                visionThreadingMode = FRCBananaSim::Vision::VisionThreadingMode::MainThreadOnly;
            else
            {
                std::cerr << "Unknown --limelight-threads mode '" << thrStr << "' (expected multithreaded|main-thread)\n";
                return 2;
            }
        }
        else if (arg == "--exit-after-sim-s" && i + 1 < argc)
        {
            exitAfterSimS = std::max(0.0, std::atof(argv[++i]));
        }
        else if (arg.rfind("--exit-after-sim-s=", 0) == 0)
        {
            exitAfterSimS = std::max(0.0, std::atof(arg.substr(18).c_str()));
        }
        else if (arg == "--exit-after-frames" && i + 1 < argc)
        {
            exitAfterFrames = static_cast<uint64_t>(std::max(0LL, std::atoll(argv[++i])));
        }
        else if (arg.rfind("--exit-after-frames=", 0) == 0)
        {
            exitAfterFrames = static_cast<uint64_t>(std::max(0LL, std::atoll(arg.substr(20).c_str())));
        }
        else if (arg == "--field" && i + 1 < argc)
        {
            fieldOverride = argv[++i];
        }
        else if (arg.rfind("--field=", 0) == 0)
        {
            fieldOverride = arg.substr(8);
        }
        else if (arg == "--nt4-host" && i + 1 < argc)
        {
            nt4Host = argv[++i];
        }
        else if (arg.rfind("--nt4-host=", 0) == 0)
        {
            nt4Host = arg.substr(11);

        }
        else if (arg == "--nt4-port" && i + 1 < argc)
        {

            nt4Port = static_cast<uint16_t>(std::clamp(std::atoi(argv[++i]), 1024, 65535));

        }
        else if (arg.rfind("--nt4-port=", 0) == 0)
        {
            nt4Port = static_cast<uint16_t>(std::clamp(std::atoi(arg.substr(11).c_str()), 1024, 65535));

        }
        else
        {
            filteredArgv.push_back(argv[i]);
        }
    }

    // 0. Select the robot (CLI/config/discovery; no hardcoded identity).
    const auto robotSelection =

        FRCBananaSim::Session::ResolveRobotSelection(static_cast<int>(filteredArgv.size()), filteredArgv.data());
    
    if (robotSelection.helpRequested)
    {
        std::cout << FRCBananaSim::Session::RobotSelectionUsage()
                  << "\nVision / NT4 options (Block 10):\n"
                  << "  --nt4-host <ip>      Robot NT4 server IP in client mode (default: 127.0.0.1)\n"
                  << "  --nt4-port <port>    NT4 port (default: 5810)\n"

                  << "  --nt4-server         Run embedded standalone NT4 server instead of client\n"
                  << "  --limelight <mode>   Limelight mode: fast|analytical|hybrid|vision|full (default: vision)\n"
                  << "  --limelight-threads <mode>  Vision threading: multithreaded|main-thread (default: multithreaded)\n"
                  << "  --no-vision-web      Disable embedded Limelight Web UI (:5801) / MJPEG (:5800) / REST (:5807)\n";

        return 0;
    }

    if (!robotSelection.ok)
    {
        std::cerr << robotSelection.error;

        return 2;
    }
    const std::string robotDisplayName = robotSelection.paths.displayName;


    // 1. Initialize Telemetry & Profiler Subsystems
    FRCBananaSim::Telemetry::TelemetryManager::Get().Initialize();

    FRCBananaSim::Telemetry::TelemetryManager::Get().SetMode(FRCBananaSim::Telemetry::TelemetryMode::Minimal);

    FRCBananaSim::Telemetry::TelemetryOverlay telemetryOverlay;

    FRCBananaSim::Telemetry::ProfilerWindow profilerWindow;



    // 2. Initialize Hardware Renderer (1600x900 OpenGL 3.3 Core)
    const std::string windowTitle =
        "FRC Banana Simulator — " + robotDisplayName + " HALSim Test Station";
    FRCBananaSim::Renderer::Renderer renderer(1600, 900, windowTitle.c_str());
    if (!renderer.IsValid())

    {
        SIM_LOG_FATAL("Failed to initialize OpenGL renderer window");
        return -1;
    }


    // 3. Multi-Robot SimulationWorld (owns Scene, JoltContext, shared PhysicsSystem, Field, & Slots 0..5)

    FRCBananaSim::Core::SimulationWorld world;
    if (!world.Initialize(true))
    {
        SIM_LOG_FATAL("Failed to initialize SimulationWorld");

        return -1;
    }


    Scene& scene = world.GetScene();

    FRCBananaSim::Physics::JoltContext& joltContext = world.GetJoltContext();
    std::vector<FRCBananaSim::Renderer::SceneTriangleBatch> sceneExtraTriangles;
    std::vector<FRCBananaSim::Renderer::AprilTagQuadSubmission> sceneAprilTagQuads;
    auto renderSysPtrStorage = std::make_unique<FRCBananaSim::Renderer::Systems::RenderSystem>(scene, renderer);
    auto* renderSystemPtr = renderSysPtrStorage.get();
    renderSystemPtr->SetExtraTriangles(&sceneExtraTriangles);

    renderSystemPtr->SetAprilTagQuads(&sceneAprilTagQuads);
    scene.AddSystem(std::move(renderSysPtrStorage));

    // Block 10 Vision System, Profile Store, Studio Preview, NT4 Bridge & Embedded Web/MJPEG Server
    const std::filesystem::path limelightProfilePath = FRCBananaSim::Vision::LimelightProfileStore::ResolveDefaultPath();
    FRCBananaSim::Vision::LimelightProfileStore limelightProfileStore;
    limelightProfileStore.LoadFromFile(limelightProfilePath);

    FRCBananaSim::Vision::VisionSystem visionSystem;
    FRCBananaSim::Renderer::UI::LimelightStudioPanel limelightStudioPanel;

    FRCBananaSim::Vision::LimelightNT4Bridge limelightNt4;
    FRCBananaSim::Vision::LimelightHttpServer limelightHttp;

    visionSystem.SetAllowAnalyticalHeadless(
        visionPipelineMode != FRCBananaSim::Vision::VisionPipelineMode::VisionOnly);

    auto syncLimelightNt4 = [&]()
    {
        if (nt4ServerMode)
        {
            limelightNt4.StartServer("", nt4Port);
        }
        else
        {
            limelightNt4.StartClient(nt4Host, nt4Port);
        }

    };
    syncLimelightNt4();


    // 4. Robot Slot 0 References & Visual Bindings
    const glm::vec3 robotSpawnPos(0.0f, 0.002f, 0.0f);
    FRCBananaSim::Core::RobotSlot* slot0 = world.GetSlot(0);
    FRCBananaSim::Robot::AssembledRobot& robot = slot0->robot;
    std::vector<JPH::BodyID> visionSelfIgnoreBodies;
    auto rebuildVisionSelfIgnoreBodies = [&]()
    {
        visionSelfIgnoreBodies.clear();
        auto addEnt = [&](Entity ent)
        {
            if (ent == FRCBananaSim::Core::ECS::invalidEntity || !scene.IsAlive(ent)) return;
            if (auto* rb = scene.GetComponent<FRCBananaSim::Physics::Components::RigidBodyComponent>(ent))
            {
                if (!rb->bodyID.IsInvalid()) visionSelfIgnoreBodies.push_back(rb->bodyID);
            }
        };
        addEnt(robot.chassisEntity);
        for (const auto& [name, ent] : robot.linkEntities) addEnt(ent);
    };
    rebuildVisionSelfIgnoreBodies();
    FRCBananaSim::Robot::Schema::RobotSidecar& loadedSidecar = slot0->loadedSidecar;
    SimInputs& robotInputs = slot0->inputs;
    SimOutputs& robotOutputs = slot0->outputs;

    FRCBananaSim::Renderer::UI::VisualStudioPanel visualStudioPanel;
    const std::filesystem::path robotDir = std::filesystem::path(robotSelection.paths.manifestPath).parent_path();

    std::array<RobotVisualSets, 6> slotVisualSets;
    std::array<std::vector<RollerVisualBinding>, 6> slotRollerVisuals;

    RobotVisualSets& robotVisualSets = slotVisualSets[0];

    std::vector<RollerVisualBinding>& rollerVisuals = slotRollerVisuals[0];

    // Visual debug options

    bool showColliders = false;
    bool showWheelContacts = true;
    bool showBeamBreakLasers = true;

    bool showTrajectoryTrails = true;
    bool debugDrawAlwaysOnTop = false;

    bool hideSolidMeshes = false;
    bool showAprilTags = false;


    world.onRobotAssembled = [&](uint32_t slotIdx, FRCBananaSim::Robot::AssembledRobot& assembled)
    {
        if (slotIdx >= slotVisualSets.size()) return;
        // Visuals come from that slot's own robot folder (GLB meshes
        // beside its manifest), so roster robots render like slot 0.
        std::filesystem::path dir = robotDir;

        if (auto* slot = world.GetSlot(slotIdx);

            slot && !slot->config.paths.manifestPath.empty())

            dir = std::filesystem::path(slot->config.paths.manifestPath).parent_path();
        BuildAutoVisualsForRobot(
            scene,
            assembled,
            dir,
            hideSolidMeshes,
            renderer.GetRenderSettings().smartPbr.renderRobotGlbMeshes,
            renderer.GetRenderSettings().smartPbr.renderBumpersOnGlb,
            slotVisualSets[slotIdx],
            slotRollerVisuals[slotIdx]);
    };
    world.onRobotTeardown = [&](uint32_t slotIdx, FRCBananaSim::Robot::AssembledRobot&)
    {
        if (slotIdx >= slotVisualSets.size()) return;
        for (Entity vis : slotVisualSets[slotIdx].allEntities)
        {
            if (vis != invalidEntity && scene.IsEntityValid(vis))
            {
                scene.DestroyEntity(vis);
            }
        }
        slotVisualSets[slotIdx] = RobotVisualSets{};
        slotRollerVisuals[slotIdx].clear();

    };

    FRCBananaSim::Core::RobotSlotConfig slot0Config;
    slot0Config.enabled = true;
    slot0Config.paths = robotSelection.paths;

    slot0Config.startXM = 0.0;
    slot0Config.startYM = 0.0;
    slot0Config.startHeadingDeg = 0.0;
    slot0Config.hasExplicitStartPose = false; // field/station pose, else quarter-field

    slot0Config.enableTransports = true;
    slot0Config.enableNetworkHal = cliEnableNetHal;



    std::string slot0Error;
    if (!world.ConfigureRobotSlot(0, slot0Config, slot0Error))
    {
        SIM_LOG_FATAL("Failed to assemble " << robotDisplayName << ": " << slot0Error);
        return -1;
    }


    std::cout << "[Simulator] " << robotDisplayName
              << " assembled successfully.\n";

    // Block 8C-2 roster state. Defaults: same robot folder as slot 0
    // (Add works immediately; pick another folder per slot as needed)
    // and the next stations in Blue1..3/Red1..3 order.
    std::array<RosterEntry, 6> roster;
    for (uint32_t i = 0; i < roster.size(); ++i)
    {
        std::snprintf(roster[i].folder, sizeof(roster[i].folder), "%s",
                      robotDir.string().c_str());
        roster[i].stationIdx = static_cast<int>(i) + 1; // slot0 Blue1 .. slot5 Red3
    }

    // Roster setup mode: collision off while configuring match
    // start poses (robots may overlap), restored on START MATCH /
    // Restart / Reset. Auto-enters on Add/Apply/start-line drag.
    bool rosterSetupMode = false;
    auto setRosterSetupMode = [&](bool on)
    {
        rosterSetupMode = on;
        world.SetSetupCollisionMode(on);
    };

    // Robot footprint (length = NWU X extent, width = NWU Y
    // extent) from the slot's loaded sidecar, else slot 0's,
    // else a typical frame. Same module-extent + bumper margin
    // model as SimulationWorld::StartPositionWarnings.
    auto rosterFootprintM = [&](uint32_t slotIdx) -> glm::dvec2
    {
        for (uint32_t cand : { slotIdx, 0u })
        {
            auto* slot = world.GetSlot(cand);
            if (!slot || !slot->active) continue;
            double minX = 1e9, maxX = -1e9, minY = 1e9, maxY = -1e9;
            for (const auto& mod : slot->loadedSidecar.swerve.modules)
            {
                const glm::dvec2 loc =
                    FRCBananaSim::Robot::Schema::ModuleLocationNWU(mod.posM);
                minX = std::min(minX, loc.x); maxX = std::max(maxX, loc.x);
                minY = std::min(minY, loc.y); maxY = std::max(maxY, loc.y);
            }
            if (maxX > minX && maxY > minY)
                return { (maxX - minX) + 0.18, (maxY - minY) + 0.18 };
        }
        return { 0.9, 0.9 };
    };

    // Derive the alliance start line from the loaded pack:
    // preferred source is an enabled start zone for the
    // alliance (long axis = line direction, center = line
    // point); fallback is the line through the alliance's
    // station poses. Heading faces field center.
    auto deriveStartLine = [&](int stationIdx) -> RosterStartLine
    {
        RosterStartLine line;
        if (!world.HasFieldManifest() || stationIdx < 1 || stationIdx > 6)
            return line;
        const auto& m = world.GetFieldManifest();
        const std::string alliance = stationIdx <= 3 ? "Blue" : "Red";
        const double kDeg = 3.141592653589793 / 180.0;

        const FRCBananaSim::Field::StartZone* bestZone = nullptr;
        double bestExtent = -1.0;
        for (const auto& z : m.startZones)
        {
            if (!z.enabled || z.alliance != alliance) continue;
            const double extent = std::max(z.sizeM.x, z.sizeM.y);
            if (extent > bestExtent) { bestExtent = extent; bestZone = &z; }
        }
        if (bestZone)
        {
            const double c = std::cos(bestZone->yawDeg * kDeg);
            const double sn = std::sin(bestZone->yawDeg * kDeg);
            const glm::dvec2 localX{ c, sn };   // zone-local +X in NWU
            const glm::dvec2 localY{ -sn, c };  // zone-local +Y in NWU
            line.center = { bestZone->centerM.x, bestZone->centerM.y };
            if (bestZone->sizeM.y >= bestZone->sizeM.x)
            {
                line.axis = localY;
                line.halfLengthM = bestZone->sizeM.y * 0.5;
                line.thinLine = bestZone->sizeM.x < 0.5;
            }
            else
            {
                line.axis = localX;
                line.halfLengthM = bestZone->sizeM.x * 0.5;
                line.thinLine = bestZone->sizeM.y < 0.5;
            }
            line.source = "start zone '" + bestZone->name + "'";
            line.valid = line.halfLengthM > 0.05;
        }
        else
        {
            // Fallback: line through this alliance's station poses.
            std::vector<glm::dvec2> pts;
            for (int k = 1; k <= 6; ++k)
            {
                if ((k <= 3) != (stationIdx <= 3)) continue;
                auto it = m.allianceStations.find(kRosterStationLabels[k]);
                if (it != m.allianceStations.end())
                    pts.push_back({ it->second.xM, it->second.yM });
            }
            if (pts.size() >= 2)
            {
                glm::dvec2 mean{ 0.0, 0.0 };
                for (auto& pt : pts) mean += pt;
                mean /= static_cast<double>(pts.size());
                // Principal axis through the poses.
                double sxx = 0.0, syy = 0.0, sxy = 0.0;
                for (auto& pt : pts)
                {
                    const glm::dvec2 d = pt - mean;
                    sxx += d.x * d.x; syy += d.y * d.y; sxy += d.x * d.y;
                }
                const double theta = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
                line.axis = { std::cos(theta), std::sin(theta) };
                line.center = mean;
                double half = 0.0;
                for (auto& pt : pts)
                    half = std::max(half,
                        std::abs(glm::dot(pt - mean, line.axis)));
                // Extend past the outer stations to the field
                // edges: intersect the line with the field
                // rectangle; symmetric half-extent is the nearer
                // edge distance along the axis.
                double tPos = 1e9, tNeg = 1e9;
                const double meanArr[2] = { mean.x, mean.y };
                const double axisArr[2] = { line.axis.x, line.axis.y };
                const double sizeArr[2] = { m.fieldLengthM,
                                            m.fieldWidthM };
                for (int d = 0; d < 2; ++d)
                {
                    if (std::abs(axisArr[d]) < 1e-9) continue;
                    const double t0 = (0.0 - meanArr[d]) / axisArr[d];
                    const double t1 = (sizeArr[d] - meanArr[d]) / axisArr[d];
                    tPos = std::min(tPos, std::max(t0, t1));
                    tNeg = std::min(tNeg, -std::min(t0, t1));
                }
                line.halfLengthM = std::max(half,
                    std::min(tPos, tNeg));
                // Station poses are robot centers, so the slider
                // keeps the center on this line (no bumper offset).
                line.thinLine = false;
                line.source = "alliance station poses";
                line.valid = line.halfLengthM > 0.05;
            }
        }
        if (line.valid)
        {
            // Face field center: heading = line normal toward it.
            glm::dvec2 normal{ -line.axis.y, line.axis.x };
            const glm::dvec2 fieldCenter{ m.fieldLengthM * 0.5,
                                          m.fieldWidthM * 0.5 };
            if (glm::dot(normal, fieldCenter - line.center) < 0.0)
                normal = -normal;
            line.headingDeg = std::atan2(normal.y, normal.x) / kDeg;
        }
        return line;
    };

    // Forward/back slider range (m) around the start line.
    constexpr double kStartLineForwardRangeM = 2.0;

    // Pose on the start line at along-line offset t and
    // forward/back offset fwdM: at fwdM = 0 the center sits
    // behind the line by half the robot length (front bumper
    // on the line) for a thin line zone; centered in an area
    // zone. Positive fwdM moves toward field center.
    auto startLinePose = [&](const RosterStartLine& line, double t,
                             double fwdM, uint32_t slotIdx,
                             double& outX, double& outY, double& outHeading)
    {
        const glm::dvec2 footprint = rosterFootprintM(slotIdx);
        const double usableHalf = std::max(0.0,
            line.halfLengthM - footprint.y * 0.5);
        const double clampedT = std::clamp(t, -usableHalf, usableHalf);
        const double clampedFwd = std::clamp(fwdM,
            -kStartLineForwardRangeM, kStartLineForwardRangeM);
        const double kDeg = 3.141592653589793 / 180.0;
        const glm::dvec2 forward{ std::cos(line.headingDeg * kDeg),
                                  std::sin(line.headingDeg * kDeg) };
        const double backOff = line.thinLine ? footprint.x * 0.5 : 0.0;
        const glm::dvec2 center = line.center + line.axis * clampedT +
                                  forward * (clampedFwd - backOff);
        outX = center.x;
        outY = center.y;
        outHeading = line.headingDeg;
        return clampedT;
    };

    // Inverse of startLinePose: project an NWU pose onto the
    // start line, giving the along-line and forward/back
    // slider values that reproduce it (both clamped).
    auto projectOntoStartLine = [&](const RosterStartLine& line,
                                    uint32_t slotIdx, glm::dvec2 pose,
                                    double& outOffsetM, double& outForwardM)
    {
        const glm::dvec2 footprint = rosterFootprintM(slotIdx);
        const double usableHalf = std::max(0.0,
            line.halfLengthM - footprint.y * 0.5);
        const double kDeg = 3.141592653589793 / 180.0;
        const glm::dvec2 forward{ std::cos(line.headingDeg * kDeg),
                                  std::sin(line.headingDeg * kDeg) };
        const double backOff = line.thinLine ? footprint.x * 0.5 : 0.0;
        const glm::dvec2 base = line.center - forward * backOff;
        outOffsetM = std::clamp(glm::dot(pose - base, line.axis),
                                -usableHalf, usableHalf);
        outForwardM = std::clamp(glm::dot(pose - base, forward),
                                 -kStartLineForwardRangeM,
                                 kStartLineForwardRangeM);
    };

    auto applyRosterSlot = [&](uint32_t slotIdx) -> bool
    {
        RosterEntry& entry = roster[slotIdx];
        if (slotIdx == 0)
        {
            // Slot 0 keeps the launch robot/folder; only its
            // station + start pose change. Updating slot0Config
            // makes Reset respawn it at the roster pose too.
            slot0Config.allianceStation =
                kRosterStations[entry.stationIdx];
            slot0Config.hasExplicitStartPose = entry.poseMode != 0;
            slot0Config.startXM = entry.xM;
            slot0Config.startYM = entry.yM;
            slot0Config.startHeadingDeg = entry.headingDeg;
            std::string err;
            if (!world.ConfigureRobotSlot(0, slot0Config, err))
            {
                entry.status = err;
                return false;
            }
            entry.status = "Slot 0 start pose applied (" +
                std::string(kRosterStationLabels[entry.stationIdx]) + ").";
            for (const auto& w : world.StartPositionWarnings())
                entry.status += "\nStart warning: " + w;
            return true;
        }
        // Reuse the launch-time robot resolution: folder may be a
        // robot directory, a name under Resources/Robots/, or a
        // manifest.json path; materials resolve the same way.
        std::string folder = entry.folder;
        char* fakeArgv[] = { const_cast<char*>("FRCBananaSim"),
                             const_cast<char*>("--robot"),
                             const_cast<char*>(folder.c_str()) };
        const auto selection =
            FRCBananaSim::Session::ResolveRobotSelection(3, fakeArgv);
        if (!selection.ok)
        {
            entry.status = selection.error;
            return false;
        }
        FRCBananaSim::Core::RobotSlotConfig cfg;
        cfg.enabled = true;
        cfg.paths = selection.paths;
        cfg.allianceStation = kRosterStations[entry.stationIdx];
        cfg.hasExplicitStartPose = entry.poseMode != 0;
        cfg.startXM = entry.xM;
        cfg.startYM = entry.yM;
        cfg.startHeadingDeg = entry.headingDeg;
        cfg.enableTransports = true;
        std::string err;
        if (!world.ConfigureRobotSlot(slotIdx, cfg, err))
        {
            entry.status = err;
            return false;
        }
        entry.status = "Added " + selection.paths.displayName + " as " +
            kRosterStationLabels[entry.stationIdx] + ".";
        for (const auto& w : world.StartPositionWarnings())
            entry.status += "\nStart warning: " + w;
        return true;
    };


    // Effective roster start pose in NWU meters/degrees.
    // Station mode is only known when the pack defines that
    // station's pose; otherwise the generic spawn spot is
    // unknown here and pose warnings are skipped rather than
    // guessed. Slider/Custom modes use the entry fields.
    auto rosterEffectivePose = [&](uint32_t slotIdx, double& outX,
                                   double& outY,
                                   double& outHeading) -> bool
    {
        const RosterEntry& entry = roster[slotIdx];
        if (entry.poseMode == 0)
        {
            if (!world.HasFieldManifest()) return false;
            auto it = world.GetFieldManifest().allianceStations.find(
                kRosterStationLabels[entry.stationIdx]);
            if (it == world.GetFieldManifest().allianceStations.end() ||
                !it->second.hasStartPose)
                return false;
            outX = it->second.xM;
            outY = it->second.yM;
            outHeading = it->second.headingDeg;
            return true;

        }
        outX = entry.xM;
        outY = entry.yM;
        outHeading = entry.headingDeg;
        return true;
    };

    // Live-move an already-assembled robot to its roster pose
    // while configuring match start. EVERY start-position edit
    // goes through here (sliders, typed X/Y/heading, station
    // and pose-mode changes, station-pose button, slot 0 too),
    // so setup mode (collision off) is always on before the
    // 
    // robot moves and overlapping poses cannot push/explode.
    // Collision returns on START MATCH / Restart / Reset.
    auto liveMoveRosterSlot = [&](uint32_t slotIdx)
    {
        setRosterSetupMode(true);
        double xM = 0.0, yM = 0.0, headingDeg = 0.0;
        if (!rosterEffectivePose(slotIdx, xM, yM, headingDeg))
            return;

        if (auto* slot = world.GetSlot(slotIdx);
            slot && slot->active)

            world.TeleportRobot(slotIdx,
                glm::dvec3(xM, yM, 0.002),
                headingDeg * 3.141592653589793 / 180.0, true);

        if (slotIdx == 0)
        {
            // Sync slot 0's config so Reset respawns it at the
            // pose being configured, not the launch pose.

            slot0Config.allianceStation =
                kRosterStations[roster[0].stationIdx];
            slot0Config.hasExplicitStartPose =
                roster[0].poseMode != 0;
            slot0Config.startXM = xM;
            slot0Config.startYM = yM;
            slot0Config.startHeadingDeg = headingDeg;
        }
    };

    // Start-pose warnings for one roster slot: clipping inside
    // field/robot geometry, outside the field, not on the
    // start line, and start-zone rule violations. Geometry is
    // the robot footprint OBB (module extent + bumper margin,
    // same model as the start-line slider) tested with 2D SAT
    // against field collider footprints (hull/compound vertex
    // projections, not just bounding boxes) and other active
    // robots' roster footprints. Touching (<=1 cm overlap) is
    // not clipping; floor tape/markings under 10 cm tall and
    // geometry above robot height are ignored.
    auto rosterPoseWarnings = [&](uint32_t slotIdx)
        -> std::vector<std::string>
    {
        std::vector<std::string> warnings;
        double xM = 0.0, yM = 0.0, headingDeg = 0.0;
        if (!rosterEffectivePose(slotIdx, xM, yM, headingDeg))
            return warnings;
        const RosterEntry& entry = roster[slotIdx];
        const double kDeg = 3.141592653589793 / 180.0;
        auto obbCorners = [&](glm::dvec2 center, double heading,

                              glm::dvec2 footprint)
        {
            const double c = std::cos(heading * kDeg);

            const double sn = std::sin(heading * kDeg);
            std::vector<glm::dvec2> pts;
            for (double sx : { -1.0, 1.0 })
                for (double sy : { -1.0, 1.0 })
                {
                    const glm::dvec2 local{

                        sx * footprint.x * 0.5,

                        sy * footprint.y * 0.5 };
                    pts.push_back(center + glm::dvec2{

                        c * local.x - sn * local.y,
                        sn * local.x + c * local.y });
                }
            return pts;
        };
        // SAT overlap depth of two point sets (m); <=0 when
        // separated. Hull vertex order is not guaranteed, so
        // each set is first reduced to its 2D convex hull
        // (monotone chain) and SAT runs on hull edges.
        auto overlapDepth = [](const std::vector<glm::dvec2>& aIn,
                               const std::vector<glm::dvec2>& bIn)
        {
            auto hull2d = [](std::vector<glm::dvec2> pts)
            {
                std::sort(pts.begin(), pts.end(),
                    [](const glm::dvec2& p, const glm::dvec2& q)
                    {
                        return p.x != q.x ? p.x < q.x : p.y < q.y;
                    });
                pts.erase(std::unique(pts.begin(), pts.end(),
                    [](const glm::dvec2& p, const glm::dvec2& q)
                    {
                        return std::abs(p.x - q.x) < 1e-9 &&
                               std::abs(p.y - q.y) < 1e-9;
                    }), pts.end());
                if (pts.size() < 3) return pts;
                auto cross = [](glm::dvec2 o, glm::dvec2 p,
                                glm::dvec2 q)
                {
                    return (p.x - o.x) * (q.y - o.y) -
                           (p.y - o.y) * (q.x - o.x);
                };
                std::vector<glm::dvec2> hull;
                for (int pass = 0; pass < 2; ++pass)
                {
                    const size_t base = hull.size();
                    for (auto& pt : pts)
                    {
                        while (hull.size() >= base + 2 &&
                               cross(hull[hull.size() - 2],
                                     hull.back(), pt) <= 1e-12)
                            hull.pop_back();
                        hull.push_back(pt);
                    }
                    hull.pop_back();
                    std::reverse(pts.begin(), pts.end());
                }
                return hull;
            };
            const auto a = hull2d(aIn);
            const auto b = hull2d(bIn);
            if (a.size() < 3 || b.size() < 3) return -1.0;
            double depth = 1e9;
            for (const auto* poly : { &a, &b })
                for (size_t e = 0; e < poly->size(); ++e)
                {
                    const glm::dvec2 edge =
                        (*poly)[(e + 1) % poly->size()] - (*poly)[e];
                    glm::dvec2 axis{ -edge.y, edge.x };
                    const double len = glm::length(axis);
                    if (len < 1e-9) continue;
                    axis /= len;
                    double aMin = 1e9, aMax = -1e9;
                    double bMin = 1e9, bMax = -1e9;
                    for (auto& pt : a)
                    {
                        const double d = glm::dot(pt, axis);
                        aMin = std::min(aMin, d);
                        aMax = std::max(aMax, d);
                    }
                    for (auto& pt : b)
                    {
                        const double d = glm::dot(pt, axis);
                        bMin = std::min(bMin, d);
                        bMax = std::max(bMax, d);
                    }
                    depth = std::min(depth,
                        std::min(aMax, bMax) - std::max(aMin, bMin));
                    if (depth <= 0.0) return depth;
                }
            return depth;
        };
        const glm::dvec2 footprint = rosterFootprintM(slotIdx);
        const auto robotPoly =
            obbCorners({ xM, yM }, headingDeg, footprint);
        char buf[256];

        if (world.HasFieldManifest())
        {
            const auto& m = world.GetFieldManifest();
            for (auto& pt : robotPoly)
                if (pt.x < -0.01 || pt.y < -0.01 ||
                    pt.x > m.fieldLengthM + 0.01 ||
                    pt.y > m.fieldWidthM + 0.01)
                {
                    warnings.push_back(
                        "Clipping outside the field boundary.");
                    break;
                }
            // Field colliders.
            std::vector<std::string> clipped;
            for (const auto& col : m.colliders)
            {
                if (col.hidden) continue;
                // World points of one local point set under
                // R = Rz(yaw) * Ry(-pitch) * Rx(roll).
                auto worldPoints =
                    [&](const std::vector<glm::dvec3>& local)
                {
                    const double cy = std::cos(col.yawDeg * kDeg);
                    const double sy = std::sin(col.yawDeg * kDeg);
                    const double cp = std::cos(-col.pitchDeg * kDeg);
                    const double sp = std::sin(-col.pitchDeg * kDeg);
                    const double cr = std::cos(col.rollDeg * kDeg);
                    const double sr = std::sin(col.rollDeg * kDeg);
                    std::vector<glm::dvec3> out;
                    for (auto& v : local)
                    {
                        glm::dvec3 p{ v.x,
                                      cr * v.y - sr * v.z,
                                      sr * v.y + cr * v.z };
                        p = { cp * p.x + sp * p.z, p.y,
                              -sp * p.x + cp * p.z };
                        p = { cy * p.x - sy * p.y,
                              sy * p.x + cy * p.y, p.z };
                        out.push_back(col.centerM + p);
                    }
                    return out;
                };
                std::vector<std::vector<glm::dvec3>> parts;
                if (!col.subHullsM.empty())
                    parts = col.subHullsM;
                else if (!col.hullVerticesM.empty())
                    parts = { col.hullVerticesM };
                else
                {
                    std::vector<glm::dvec3> box;
                    for (double sx : { -1.0, 1.0 })
                        for (double sy2 : { -1.0, 1.0 })
                            for (double sz : { -1.0, 1.0 })
                                box.push_back({
                                    sx * col.halfExtentsM.x,
                                    sy2 * col.halfExtentsM.y,
                                    sz * col.halfExtentsM.z });
                    parts = { box };
                }
                for (auto& part : parts)
                {
                    const auto wp = worldPoints(part);
                    double minZ = 1e9, maxZ = -1e9;
                    std::vector<glm::dvec2> poly;
                    for (auto& pt : wp)
                    {
                        minZ = std::min(minZ, pt.z);
                        maxZ = std::max(maxZ, pt.z);
                        poly.push_back({ pt.x, pt.y });
                    }
                    // Floor tape/markings and overhead geometry
                    // are not robot clipping.
                    if (maxZ < 0.10 || minZ > 1.22) continue;
                    if (overlapDepth(robotPoly, poly) > 0.01)
                    {
                        clipped.push_back(col.name);
                        break;
                    }
                }
            }
            if (!clipped.empty())
            {
                std::string msg = "Clipping inside field geometry: ";
                for (size_t k = 0; k < clipped.size() && k < 3; ++k)
                    msg += (k ? ", " : "") + clipped[k];
                if (clipped.size() > 3)
                    msg += " (+" +
                        std::to_string(clipped.size() - 3) + " more)";
                warnings.push_back(msg + ".");
            }
            // Start-zone rules (fully-inside / must-touch edge)
            // from the pack, for this robot alone.
            if (entry.stationIdx >= 1 && entry.stationIdx <= 6)
            {
                FRCBananaSim::Field::RobotStartPose rp;
                rp.alliance = entry.stationIdx <= 3 ? "Blue" : "Red";
                rp.label = kRosterStationLabels[entry.stationIdx];
                rp.centerM = { xM, yM };
                rp.headingDeg = headingDeg;
                rp.lengthM = footprint.x;
                rp.widthM = footprint.y;
                for (const auto& w :
                     FRCBananaSim::Field::CheckStartZones(m, { rp }))
                    warnings.push_back("Start zone: " + w);
            }
        }
        // Other active robots' start footprints.
        for (uint32_t j = 0; j < roster.size(); ++j)
        {
            if (j == slotIdx) continue;
            auto* other = world.GetSlot(j);
            if (!other || !other->active) continue;
            double ox = 0.0, oy = 0.0, oh = 0.0;
            if (!rosterEffectivePose(j, ox, oy, oh)) continue;
            const auto otherPoly = obbCorners({ ox, oy }, oh,
                                              rosterFootprintM(j));
            if (overlapDepth(robotPoly, otherPoly) > 0.01)
                warnings.push_back(
                    "Clipping inside slot " + std::to_string(j) +
                    " (" + kRosterStationLabels[roster[j].stationIdx] +
                    ") at its start pose.");
        }
        // On the start line? Bumper on the line (thin zone) or
        // center on it (area zone / station-pose line), within
        // the line extent, facing field center.
        const auto line = deriveStartLine(entry.stationIdx);
        if (line.valid)
        {
            const glm::dvec2 forward{
                std::cos(line.headingDeg * kDeg),
                std::sin(line.headingDeg * kDeg) };
            const double backOff =
                line.thinLine ? footprint.x * 0.5 : 0.0;
            const glm::dvec2 base = line.center - forward * backOff;
            const glm::dvec2 rel{ xM - base.x, yM - base.y };
            const double fwdM = glm::dot(rel, forward);
            const double alongM = glm::dot(rel, line.axis);
            if (std::abs(fwdM) > 0.02)
            {
                std::snprintf(buf, sizeof(buf),
                    "Not on the start line: %s is %.2f m %s the line.",
                    line.thinLine ? "front bumper" : "robot center",
                    std::abs(fwdM),
                    fwdM > 0.0 ? "past" : "behind");
                warnings.push_back(buf);
            }
            const double usableHalf = std::max(0.0,
                line.halfLengthM - footprint.y * 0.5);
            if (std::abs(alongM) > usableHalf + 0.02)
            {
                std::snprintf(buf, sizeof(buf),
                    "Not on the start line: %.2f m past the end of "
                    "the line.", std::abs(alongM) - usableHalf);
                warnings.push_back(buf);
            }
            double headingDiff = std::fmod(
                headingDeg - line.headingDeg + 540.0, 360.0) - 180.0;
            if (std::abs(headingDiff) > 2.0)
            {
                std::snprintf(buf, sizeof(buf),
                    "Not facing field center from the start line "
                    "(heading off by %.0f deg).", headingDiff);
                warnings.push_back(buf);
            }
        }
        return warnings;
    };

    // Initialize Block 11 VisionSystem & Embedded Limelight Web UI (:5801/5800/5807) from loaded sidecar.cameras[] + calibrated.json overlay
    visionSystem.ConfigureFromSidecar(
        loadedSidecar.cameras,
        limelightProfileStore,
        robotDisplayName,
        &slot0->loadedCalibrationOverlay,
        &slot0->loadedSourceHashes);
    if (activateLimelights)
    {
        for (size_t ci = 0; ci < visionSystem.GetCameraCount(); ++ci)
        {
            visionSystem.SetCameraActive(ci, true);
        }
    }
    if (enableVisionWeb && visionSystem.GetCameraCount() > 0)
    {
        if (limelightHttp.Start(visionSystem, limelightProfileStore, limelightProfilePath, robotDisplayName, 5800))
        {
            std::cout << "[Vision] Embedded Limelight Web UI running at http://127.0.0.1:5801\n";
        }
    }
    for (const auto& w : world.StartPositionWarnings())
        std::cout << "[StartZone] WARNING: " << w << "\n";
    if (slot0->sharedBridge && slot0->sharedBridge->IsRunning())
    {
        std::cout << "[Simulator] Shared-memory bridge ready (halsim_bananasim extension).\n";
    }

    // 9. Camera Configuration
    auto& camera = renderer.GetCamera();
    camera.position = glm::vec3(0.0f, 2.2f, -3.4f);
    camera.pitchDegrees = -18.0f;
    camera.yawDegrees = 90.0f;
    camera.moveSpeed = 6.0f;
    camera.SetMode(FRCBananaSim::Renderer::Camera::Mode::Orbit);
    camera.orbitTarget = robotSpawnPos + glm::vec3(0.0f, 0.30f, 0.0f);
    camera.orbitDistance = 3.2f;
    glm::vec3 lastChassisPos = robotSpawnPos;
    int cameraModeIndex = 1;

    // 10. Floor 6" Ball Spawner, Ballistic Telemetry & Diagnostic Log
    std::vector<BallTracker> ballTrackers;
    std::vector<ShotRecord> shotRecords;
    std::unordered_map<Entity, std::vector<glm::vec3>> projectileTrajectoryHistory;
    int totalBallsSpawned = 0;

    // Diagnostic logging is opt-in: nothing records until the user
    // clicks Start Log in the HUD. Always-on recording cost frames as
    // samples built up.
    FRCBananaSim::Telemetry::DrivetrainLogger diagnosticLogger;
    double diagnosticLogTimeS = 0.0;
    double nextDiagnosticSampleTimeS = 0.0;
    double simTimeS = 0.0;
    std::string diagnosticLogStatus;


    auto spawnFloorBall = [&](const glm::vec3& pos) -> Entity
    {
        Entity ball = world.SpawnFreeGamePiece(pos, glm::vec3(0.0f));

        BallTracker tracker;
        tracker.entity = ball;
        ballTrackers.push_back(tracker);
        ++totalBallsSpawned;
        return ball;
    };


    auto trackManagedPieces = [&]()
    {
        for (Entity e : world.GetManagedPieceEntities())
        {
            BallTracker tracker;
            tracker.entity = e;
            ballTrackers.push_back(tracker);
            ++totalBallsSpawned;
        }
    };


    std::string fieldStatus = "no field pack loaded";
    std::string loadedFieldPack;

    std::vector<Entity> fieldVisualEntities;
    std::vector<std::pair<Entity,int>> fieldIndicatorEntities;
    std::vector<FRCBananaSim::Field::AprilTag> fieldAprilTags;
    bool hasFieldVisualGlb = false;

    auto loadFieldPack = [&](const std::string& want) -> bool
    {
        for (auto root : {"FRCBananaSim/Resources", "Resources",
                          "../FRCBananaSim/Resources",
                          "../../FRCBananaSim/Resources"}) {
            auto pack = FRCBananaSim::Field::DiscoverFieldPack(want, root);
            if (!pack && want.empty()) {
                // Multiple packs and none configured: prefer REBUILT Block_Field
                // (or any *Block* pack) over bare "Field", else first pack.
                auto packs = FRCBananaSim::Field::ListFieldPacks(root);
                if (!packs.empty()) {
                    std::string chosen = packs[0];
                    for (const auto& p : packs) {
                        if (p == "REBUILT Block_Field" || p.find("Block") != std::string::npos) {
                            chosen = p;
                            break;
                        }
                    }
                    pack = std::filesystem::path(root) / "Fields" / chosen;
                }
            }
            if (!pack) continue;

            std::string err;
            if (world.LoadFieldFromFile((pack.value() / "field.json").string(), err)) 
            {
                fieldStatus = world.GetFieldManifest().seasonName;
                loadedFieldPack = pack.value().filename().string();
                SIM_LOG_INFO("Loaded field pack: " << loadedFieldPack << " (" << fieldStatus << ")");
                BuildFieldVisuals(scene, renderer, world.GetFieldManifest(),
                    pack.value(), hideSolidMeshes, fieldVisualEntities, hasFieldVisualGlb,
                    fieldIndicatorEntities);
                trackManagedPieces();
                fieldAprilTags.clear();
                { 
                    std::string tagErr;
                    FRCBananaSim::Field::LoadAprilTags(pack.value() / "apriltags.json", fieldAprilTags, tagErr); 
                }

                renderer.SetActiveAssetKeys(loadedFieldPack, robotDisplayName);

                // Field load teleports the robot to its start
                // pose; re-anchor the orbit camera there or the
                // chassis-delta tracker flings the target away.
                if (auto* ct = scene.GetComponent<TransformComponent>(robot.chassisEntity)) 
                {
                    lastChassisPos = ct->position;
                
                    if (camera.GetMode() == FRCBananaSim::Renderer::Camera::Mode::Orbit)
                        camera.orbitTarget = ct->position + glm::vec3(0.0f, 0.30f, 0.0f);
                }

                return true;
            }
            fieldStatus = err;

            return false;
        }

        fieldStatus = "no field pack found";
        return false;
    };


    loadFieldPack(fieldOverride);

    // Seed roster X/Y/heading fields from the pack's station poses
    // (when defined) so Custom mode starts from a sane pose.
    if (world.HasFieldManifest())
    {
        for (uint32_t i = 0; i < roster.size(); ++i)
        {
            const std::string key = kRosterStationLabels[roster[i].stationIdx];
            auto it = world.GetFieldManifest().allianceStations.find(key);
            if (it != world.GetFieldManifest().allianceStations.end() &&
                it->second.hasStartPose)
            {
                roster[i].xM = it->second.xM;
                roster[i].yM = it->second.yM;
                roster[i].headingDeg = it->second.headingDeg;
            }
        }
    }



    auto clearFloorBalls = [&]()
    {
        world.ClearAllGamePieces();
        ballTrackers.clear();
        projectileTrajectoryHistory.clear();
        shotRecords.clear();
        if (world.HasFieldManifest())
        {
            trackManagedPieces();
        }
    };

    auto resetSimulation = [&]()
    {
        clearFloorBalls();
        // Preserve recording state across reset, but start a fresh capture
        // so pre-reset timestamps cannot decimate away post-reset samples.
        if (diagnosticLogger.IsRecording())
            diagnosticLogger.StartRecording();
        else
            diagnosticLogger.Clear();
        diagnosticLogTimeS = 0.0;
        nextDiagnosticSampleTimeS = 0.0;
        simTimeS = 0.0;
        diagnosticLogStatus.clear();

        std::string err;
        if (world.ConfigureRobotSlot(0, slot0Config, err))
        {
            for (const auto& w :
                 world.StartPositionWarnings())
                std::cout << "[StartZone] WARNING: " << w
                          << "\n";
            lastChassisPos = robotSpawnPos;
            if (camera.GetMode() == FRCBananaSim::Renderer::Camera::Mode::Orbit)
            {
                camera.orbitTarget = robotSpawnPos + glm::vec3(0.0f, 0.30f, 0.0f);
            }
        }
        // Roster robots respawn at their roster start poses too.
        for (uint32_t i = 1; i < roster.size(); ++i)
        {
            if (auto* slot = world.GetSlot(i); slot && slot->active)
                applyRosterSlot(i);
        }
        if (world.HasFieldManifest())
        {
            world.ResetFieldPieces();
        }
        // Reset ends roster setup: full collision back on.
        setRosterSetupMode(false);
    };

    // 11. Simulation Timing & HALSim Connection State
    double simSpeed = 1.0;
    double simAccumulator = 0.0;

    bool doSingleStep = false;
    uint64_t totalSimSteps = 0;
    FRCBananaSim::Session::TransportState& lastTransportState = slot0->lastTransportState;
    auto updateBallAndRollerTracking = [&](double stepDt)
    {
        // Sync visual roller spins and centrifugal radial expansion from FlywheelComponent
        for (const auto& slotRollers : slotRollerVisuals)
        for (const auto& rv : slotRollers)
        {
            if (rv.visualEntity == invalidEntity || rv.driverEntity == invalidEntity) continue;
            auto* fw = scene.GetComponent<FlywheelComponent>(rv.driverEntity);
            auto* t = scene.GetComponent<TransformComponent>(rv.visualEntity);
            if (!fw || !t) continue;

            const double dirScale = rv.speedRatio * (rv.inverted ? -1.0 : 1.0);
            float spinRad = static_cast<float>(fw->angularPositionRad * dirScale);
            t->rotation = glm::angleAxis(spinRad, rv.spinAxisLocal) * rv.baseLocalRot;

            if (rv.maxDiameterExpansionM > 1e-6 && rv.baseRadiusM > 1e-6)
            {
                const double effR = FRCBananaSim::Robot::Mechanisms::Components::RollerComponent::ComputeEffectiveRadiusM(
                    rv.baseRadiusM, rv.maxDiameterExpansionM, rv.expansionRefRpm,
                    fw->angularVelocityRadPerSec * dirScale);
                const float radialScale = static_cast<float>(effR / rv.baseRadiusM);
                t->scale = glm::vec3(
                    rv.baseLocalScale.x * radialScale,
                    rv.baseLocalScale.y,
                    rv.baseLocalScale.z * radialScale);
            }
        }

        // Track ball flight & trajectory trails using transforms/velocities
        // already pulled from Jolt (avoids per-substep Jolt mutex locks across 400+ balls).
        for (auto& bt : ballTrackers)
        {
            if (bt.entity == invalidEntity || !scene.IsEntityValid(bt.entity)) continue;
            bt.lifeTimeS += stepDt;

            auto* tc = scene.GetComponent<TransformComponent>(bt.entity);
            auto* rb = scene.GetComponent<RigidBodyComponent>(bt.entity);
            if (!tc || !rb) continue;

            const glm::vec3& pos = tc->position;
            const glm::vec3& vel = rb->linearVelocity;
            const float speedSq = glm::dot(vel, vel);

            if (!bt.launched && pos.y > 0.65f && speedSq > 9.0f)
            {
                bt.launched = true;
                bt.exitSpeedMPerS = std::sqrt(speedSq);

                bt.launchVel = vel;
            }

            else if (bt.launched && !bt.landed && pos.y <= 0.14f && bt.lifeTimeS > 0.35)
            {
                bt.landed = true;
                ShotRecord rec;
                rec.exitSpeedMPerS = bt.exitSpeedMPerS;
                rec.exitElevDeg = glm::degrees(std::atan2(bt.launchVel.y, std::hypot(bt.launchVel.x, bt.launchVel.z)));
                rec.exitAzimDeg = glm::degrees(std::atan2(bt.launchVel.x, bt.launchVel.z));
                rec.landPos = pos;
                shotRecords.push_back(rec);
                if (shotRecords.size() > 12)
                {
                    shotRecords.erase(shotRecords.begin());
                }
            }
            if (bt.launched || speedSq > 0.0625f)
            {
                auto& trail = projectileTrajectoryHistory[bt.entity];
                if (trail.empty() || glm::distance(trail.back(), pos) > 0.02f)
                {
                    trail.push_back(pos);
                    if (trail.size() > 250) trail.erase(trail.begin());
                }
            }
        }
    };

    world.onSubstepComplete = [&](double dt)
    {
        SIM_PROFILE_SCOPE("SimulationSubstepHook");

        // Opt-in diagnostic log, decimated to at most 200 Hz during the
        // constant 1 kHz plant substeps (logger enforces the same interval).
        if (diagnosticLogger.IsRecording() &&
            diagnosticLogTimeS + 1e-9 >= nextDiagnosticSampleTimeS)
        {
            const auto effectiveInputs = FRCBananaSim::Session::ApplyEnableGate(robotInputs);
            nextDiagnosticSampleTimeS = diagnosticLogTimeS +
                FRCBananaSim::Telemetry::DrivetrainLogger::kMinSampleIntervalS;
            FRCBananaSim::Telemetry::DrivetrainLogSample sample;
            sample.timestamp = diagnosticLogTimeS;
            sample.batteryVoltage = robotOutputs.batteryTerminalVoltage;
            sample.totalBusCurrent = robotOutputs.totalBusCurrent;
            sample.dsEnabled = effectiveInputs.robotEnabled;
            sample.dsAutonomous = lastTransportState.autonomous;
            sample.dsTest = lastTransportState.testMode;
            sample.ballCount = static_cast<int>(ballTrackers.size());
            sample.gyroYawDeg = glm::degrees(robotOutputs.gyroYaw);
            sample.gyroPitchDeg = glm::degrees(robotOutputs.gyroPitch);
            sample.gyroRollDeg = glm::degrees(robotOutputs.gyroRoll);
            sample.gyroYawRateDegS = glm::degrees(robotOutputs.gyroYawRate);

            if (auto* chassisTransform = scene.GetComponent<TransformComponent>(robot.chassisEntity))
            {
                sample.chassisEngineXM = chassisTransform->position.x;
                sample.chassisEngineYM = chassisTransform->position.y;
                sample.chassisEngineZM = chassisTransform->position.z;
                sample.chassisElevation = chassisTransform->position.y;
            }


            auto* model = robot.swerveSystem ? robot.swerveSystem->GetModel() : nullptr;
            if (model)
            {
                const auto& motion = model->GetChassisState();
                sample.chassisSpeed = std::hypot(motion.linearVelocity.x, motion.linearVelocity.y);
                sample.chassisVelocityNwuXMps = motion.linearVelocity.x;
                sample.chassisVelocityNwuYMps = motion.linearVelocity.y;
                sample.chassisVelocityNwuZMps = motion.linearVelocity.z;
            }


            double driveDemandSum = 0.0;
            for (size_t i = 0; i < SWERVE_MODULE_COUNT; ++i)
            {
                const auto& steerCommand = effectiveInputs.motorCommands[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)];
                const auto& driveCommand = effectiveInputs.motorCommands[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)];
                driveDemandSum += driveCommand.demand;


                sample.steerAnglesDeg[i] = glm::degrees(robotOutputs.encoderPositions[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)]);
                sample.steerVelocitiesDegS[i] = glm::degrees(robotOutputs.encoderVelocities[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)]);
                sample.steerCommandDemands[i] = steerCommand.demand;
                sample.steerCommandModes[i] = static_cast<int>(steerCommand.mode);
                sample.driveCommandDemands[i] = driveCommand.demand;

                sample.driveCommandModes[i] = static_cast<int>(driveCommand.mode);
                sample.steerRotorPositionsRot[i] = robotOutputs.rotorPositionsRot[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)];
                sample.steerRotorVelocitiesRps[i] = robotOutputs.rotorVelocitiesRps[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)];
                sample.cancoderPositionsRot[i] = robotOutputs.cancoderPositionsRot[FRCBananaSim::Robot::DeviceSlotMap::CancoderSlot(i)];
                sample.cancoderVelocitiesRps[i] = robotOutputs.cancoderVelocitiesRps[FRCBananaSim::Robot::DeviceSlotMap::CancoderSlot(i)];

                sample.driveRotorPositionsRot[i] = robotOutputs.rotorPositionsRot[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)];
                sample.driveRotorVelocitiesRps[i] = robotOutputs.rotorVelocitiesRps[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)];
                sample.steerCurrentsA[i] = robotOutputs.motorCurrents[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)];
                sample.wheelVelocitiesRadS[i] = robotOutputs.encoderVelocities[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)];
                sample.driveCurrentsA[i] = robotOutputs.motorCurrents[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)];

                if (model)
                {
                    const auto& moduleState = model->GetModule(static_cast<uint32_t>(i)).GetState();
                    sample.normalForcesN[i] = moduleState.contactState.normalForce;
                    sample.slipRatios[i] = moduleState.contactState.saturationRatio;
                }

            }
            sample.commandedVoltage = driveDemandSum / static_cast<double>(SWERVE_MODULE_COUNT);


            // Contact-force diagnostics for the latest Jolt step
            // (step index repeats if this sample fell between physics
            // steps; see Docs/ContactDiagnostics.md).
            sample.contact = joltContext.GetLatestContactDiagnostics();
            if (robot.swerveSystem)
            {
            
                const glm::vec3 plantDeltaLin =
                    robot.swerveSystem->GetVelocityDeltaLinNWU();
                const glm::vec3 plantDeltaAng =
                    robot.swerveSystem->GetVelocityDeltaAngNWU();
                sample.plantDeltaLinNwuXMps = plantDeltaLin.x;
                sample.plantDeltaLinNwuYMps = plantDeltaLin.y;
                sample.plantDeltaLinNwuZMps = plantDeltaLin.z;
                sample.plantDeltaAngNwuXRadS = plantDeltaAng.x;
                sample.plantDeltaAngNwuYRadS = plantDeltaAng.y;
                sample.plantDeltaAngNwuZRadS = plantDeltaAng.z;

            }


            diagnosticLogger.RecordSample(sample);
        }
        diagnosticLogTimeS += dt;
        simTimeS += dt;
        ++totalSimSteps;
    };
    
    // 11B. OpenXR PCVR Session, Dual-Mode HUD Quad, & Standalone Quest LAN Host
    FRCBananaSim::VR::VrSession vrSession;
    FRCBananaSim::VR::VrHudSurface vrHudSurface;
    FRCBananaSim::VR::Net::VrHostServer vrHostServer;
    FRCBananaSim::VR::VrHudQuadTransform vrHudQuad = FRCBananaSim::VR::MakeDefaultDriverStationHudQuad();
    FRCBananaSim::VR::VrStageAnchor vrAnchor{};
    FRCBananaSim::Renderer::UI::VrCoachHudData vrHudData{};
    vrHudData.robotName = robotDisplayName;
    vrHudData.fieldName = loadedFieldPack;
    vrHudData.vrMode = cliVrMode;
    vrHudData.pcViewMode = FRCBananaSim::VR::PcMonitorViewMode::AutoOrbitRobot;
    vrHudData.seatedMode = cliVrSeated;
    vrHudData.selectedStationIdx = 1; // Blue1
    if (!cliVrStation.empty())
    {
        for (int k = 1; k <= 6; ++k)
        {
            if (cliVrStation == kRosterStationLabels[k])
            {
                vrHudData.selectedStationIdx = k;
                vrHudData.autoFollowDsStation = false;
                break;
            }
        }
    }

    auto refreshVrAnchor = [&]()
    {
        const auto st = kRosterStations[std::clamp(vrHudData.selectedStationIdx, 1, 6)];
        if (world.HasFieldManifest())
        {
            vrAnchor = FRCBananaSim::VR::ComputeStationStageAnchor(
                world.GetFieldManifest(), st, vrHudData.seatedMode);
        }
        else
        {
            vrAnchor = FRCBananaSim::VR::CreateCustomStageAnchor(
                glm::vec3(0.0f, 0.0f, -9.2f), 3.14159265f, 1.65f, vrHudData.seatedMode, "Default");
        }
    };
    refreshVrAnchor();

    std::unordered_map<Entity, uint16_t> vrStreamEntityIds;
    std::vector<Entity> vrStreamEntityOrder;

    auto publishStandaloneManifest = [&]()
    {
        FRCBananaSim::VR::Net::SessionManifestPacket man{};
        man.fieldSeasonName = world.HasFieldManifest() ? world.GetFieldManifest().seasonName : loadedFieldPack;
        man.robotDisplayName = robotDisplayName;
        if (world.HasFieldManifest())
        {
            const auto& fm = world.GetFieldManifest();
            man.fieldLengthM = fm.fieldLengthM;
            man.fieldWidthM = fm.fieldWidthM;
            for (const auto& [k, v] : fm.allianceStations)
            {
                man.stations.emplace_back(k, v);
            }
            for (size_t li = 0; li < fm.indicatorLights.size() && li < 64; ++li)
            {
                const auto& o = fm.indicatorLights[li];
                const auto cEng = FRCBananaSim::Field::FieldCoords::WpiNwuToEngine(
                    o.centerM, fm.fieldLengthM, fm.fieldWidthM);
                FRCBananaSim::VR::Net::IndicatorLightDescriptor ind{};
                ind.allianceIsRed = (o.alliance == "Red") ? 1 : 0;
                ind.centerEngine[0] = static_cast<float>(cEng.x);
                ind.centerEngine[1] = static_cast<float>(cEng.y);
                ind.centerEngine[2] = static_cast<float>(cEng.z);
                ind.halfExtentsEngine[0] = static_cast<float>(o.halfExtentsM.y);
                ind.halfExtentsEngine[1] = static_cast<float>(o.halfExtentsM.z);
                ind.halfExtentsEngine[2] = static_cast<float>(o.halfExtentsM.x);
                const glm::quat q = glm::angleAxis(glm::radians(static_cast<float>(o.yawDeg)), glm::vec3(0, 1, 0));
                ind.quatEngine[0] = q.w; ind.quatEngine[1] = q.x; ind.quatEngine[2] = q.y; ind.quatEngine[3] = q.z;
                man.indicatorLights.push_back(ind);
            }
        }
        man.presentationMode = vrHudData.vrMode;
        man.activeStation = static_cast<uint8_t>(kRosterStations[std::clamp(vrHudData.selectedStationIdx, 1, 6)]);

        // Catalog all visible meshes (field GLB, every robot link, and game pieces) + register unique GLB files
        vrStreamEntityIds.clear();
        vrStreamEntityOrder.clear();
        std::unordered_map<std::string, std::string> pathToLogicalId;
        uint16_t nextId = 0;

        scene.Each<MeshComponent, WorldTransformComponent>(
            [&](Entity e, MeshComponent& mesh, WorldTransformComponent& wt)
        {
            if (mesh.alpha <= 0.001f || nextId >= FRCBananaSim::VR::Net::kMaxDeltaEntities) return;
            const uint16_t eid = nextId++;
            vrStreamEntityIds[e] = eid;
            vrStreamEntityOrder.push_back(e);

            FRCBananaSim::VR::Net::EntityVisualDescriptor vd{};
            vd.entityId = eid;
            vd.scale[0] = wt.worldScale.x; vd.scale[1] = wt.worldScale.y; vd.scale[2] = wt.worldScale.z;
            vd.colorRgba[0] = mesh.color.r; vd.colorRgba[1] = mesh.color.g;
            vd.colorRgba[2] = mesh.color.b; vd.colorRgba[3] = mesh.alpha;

            if (mesh.shape == PrimitiveShape::GlbMesh && !mesh.glbAssetPath.empty())
            {
                vd.visualKind = 1;
                vd.assetScopeKey = mesh.assetScopeKey;
                auto it = pathToLogicalId.find(mesh.glbAssetPath);
                if (it == pathToLogicalId.end())
                {
                    const std::string lid = "glb_" + std::to_string(pathToLogicalId.size());
                    pathToLogicalId[mesh.glbAssetPath] = lid;
                    vrHostServer.RegisterAssetFile(lid, mesh.glbAssetPath);

                    FRCBananaSim::VR::Net::AssetDescriptor ad{};
                    ad.logicalId = lid;
                    ad.relativePath = std::filesystem::path(mesh.glbAssetPath).filename().string();
                    ad.sha256 = FRCBananaSim::Calibration::ComputeFileRawSha256(mesh.glbAssetPath);
                    std::error_code ec;
                    ad.byteSize = std::filesystem::file_size(mesh.glbAssetPath, ec);
                    man.assets.push_back(std::move(ad));
                    vd.assetLogicalId = lid;
                }
                else
                {
                    vd.assetLogicalId = it->second;
                }
            }
            else
            {
                vd.visualKind = 0;
                vd.primitiveShape = static_cast<uint8_t>(mesh.shape);
            }
            man.entityVisuals.push_back(std::move(vd));
        });

        vrHostServer.SetSessionManifest(man);
    };

    auto startVrSessionFn = [&]()
    {
        if (vrSession.IsActive()) return;
        FRCBananaSim::VR::VrSessionInitDesc desc{};
        desc.appName = "FRCBananaSim";
        desc.resolutionScale = vrHudData.resolutionScale;
        if (vrSession.Initialize(desc))
        {
            vrHudSurface.Initialize(desc.hudQuadWidth, desc.hudQuadHeight);
            refreshVrAnchor();
        }
        vrHudData.vrTelemetry = vrSession.GetTelemetry();
    };
    auto stopVrSessionFn = [&]()
    {
        vrHudSurface.Shutdown();
        vrSession.Shutdown();
        vrHudData.vrTelemetry = vrSession.GetTelemetry();
    };
    auto startStandaloneHostFn = [&]()
    {
        publishStandaloneManifest();
        vrHostServer.Start();
        vrHudData.hostStats = vrHostServer.GetStats();
    };
    auto stopStandaloneHostFn = [&]()
    {
        vrHostServer.Stop();
        vrHudData.hostStats = vrHostServer.GetStats();
    };

    if (cliStartVr) startVrSessionFn();
    if (cliStartVrHost) startStandaloneHostFn();

    FRCBananaSim::Renderer::UI::VrCoachHudActions vrHudActions{};
    vrHudActions.onToggleVrSession = [&](bool en) { if (en) startVrSessionFn(); else stopVrSessionFn(); };
    vrHudActions.onToggleStandaloneHost = [&](bool en) { if (en) startStandaloneHostFn(); else stopStandaloneHostFn(); };
    vrHudActions.onSetVrMode = [&](FRCBananaSim::VR::VrPresentationMode m) {
        vrHudData.vrMode = m;
        publishStandaloneManifest();
    };
    vrHudActions.onSetPcViewMode = [&](FRCBananaSim::VR::PcMonitorViewMode m) { vrHudData.pcViewMode = m; };
    vrHudActions.onRecenterVr = [&]() {
        FRCBananaSim::VR::RecenterStageAnchor(vrAnchor, vrSession.GetLastHeadPoseStage());
    };
    vrHudActions.onSelectStation = [&](int idx) {
        vrHudData.selectedStationIdx = std::clamp(idx, 1, 6);
        vrHudData.autoFollowDsStation = false;
        refreshVrAnchor();
        publishStandaloneManifest();
    };
    vrHudActions.onSetSeatedMode = [&](bool seated) {
        vrHudData.seatedMode = seated;
        vrAnchor.seatedMode = seated;
        FRCBananaSim::VR::RecenterStageAnchor(vrAnchor, vrSession.GetLastHeadPoseStage());
    };
    vrHudActions.onSetAutoFollowStation = [&](bool autoF) { vrHudData.autoFollowDsStation = autoF; };
    vrHudActions.onStartMatch = [&]() { if (auto* mc = world.GetMatchController()) mc->StartMatch(); };
    vrHudActions.onStopMatch = [&]() { if (auto* mc = world.GetMatchController()) mc->StopMatch(); };
    vrHudActions.onResetField = [&]() {
        projectileTrajectoryHistory.clear();
        shotRecords.clear();
        if (auto* mc = world.GetMatchController()) mc->ResetField();
    };
    vrHudActions.onClearScore = [&]() { if (auto* mc = world.GetMatchController()) mc->ClearScore(); };
    vrHudActions.onSpawnBall = [&]() {
        auto* chassisT = scene.GetComponent<TransformComponent>(robot.chassisEntity);
        const glm::vec3 basePos = chassisT ? chassisT->position : glm::vec3(0.0f);
        const glm::vec3 fwd = chassisT ? (chassisT->rotation * glm::vec3(0.0f, 0.0f, 1.0f)) : glm::vec3(0.0f, 0.0f, 1.0f);
        world.SpawnFreeGamePiece(basePos + fwd * 1.15f + glm::vec3(0.0f, 0.35f, 0.0f), glm::vec3(0.0f));
    };
    vrHudActions.onResetSimulation = [&]() { resetSimulation(); };

    // 12. Engine Loop Configuration (200 Hz outer loop; SimulationWorld substeps at 1 kHz).
    FRCBananaSim::Core::Engine engine(
        FRCBananaSim::Session::kOuterStepHz, 0.0);

    engine.SetFramePacingCallback([&]() -> bool
    {
        if (!vrSession.IsActive()) return false;
        if (!vrSession.PollEvents())
        {
            stopVrSessionFn();
            return false;
        }
        if (vrSession.IsSessionRunning())
        {
            return vrSession.WaitAndBeginFrame();
        }
        return false;
    });

    engine.SetFixedUpdateCallback([&](double dt)
    {
        if (simSpeed == 0.0)
        {
            if (doSingleStep)
            {
                doSingleStep = false;
                world.Step(dt);
                updateBallAndRollerTracking(dt);
            }
        }
        else
        {

            simAccumulator += dt * simSpeed;
            int steps = 0;
            while (simAccumulator >= dt && steps < 4)
            {
                simAccumulator -= dt;
                world.Step(dt);
                updateBallAndRollerTracking(dt);

                ++steps;
            }
        }
    });

    uint64_t interactiveFrames = 0;
    engine.SetUpdateCallback([&](double dt)
    {

        if (renderer.ShouldClose() ||
            (exitAfterFrames > 0 && interactiveFrames >= exitAfterFrames) ||
            (exitAfterSimS > 0.0 && simTimeS >= exitAfterSimS))
        {
            engine.RequestExit();
            return;
        }
        ++interactiveFrames;

        renderer.BeginFrame();
        // Indicator lights: bright while bound zone active,
        // flashing in last seconds, dim otherwise.
        if (!fieldIndicatorEntities.empty())

        {
            const auto& manifest=world.GetFieldManifest();
            auto* matchCtl=world.GetMatchController();
            double t=matchCtl?matchCtl->MatchElapsedS():0.0;
            for (auto& [ent,idx]: fieldIndicatorEntities)
            {
                if (idx<0||idx>=(int)manifest.indicatorLights.size()) continue;
                auto* mesh=scene.GetComponent<MeshComponent>(ent);
                if (!mesh) continue;
                const auto& o=manifest.indicatorLights[idx];

                bool lit=!matchCtl||matchCtl->Scoring().IndicatorLit(o,t);
                glm::vec3 base=o.alliance=="Red"?glm::vec3(1.0f,0.15f,0.15f)
                                                :glm::vec3(0.15f,0.35f,1.0f);
                mesh->color=lit?base:base*0.12f;
                mesh->alpha=lit?1.0f:0.55f;
            }
        }
        cameraModeIndex = (camera.GetMode() == FRCBananaSim::Renderer::Camera::Mode::FreeFly) ? 0 : 1;

        auto& input = renderer.GetInput();

        // Non-robot simulation hotkeys (speed, single-step, reset, profiler)
        if (input.WasKeyPressed(GLFW_KEY_0)) simSpeed = 0.0;
        else if (input.WasKeyPressed(GLFW_KEY_1)) simSpeed = 0.25;
        else if (input.WasKeyPressed(GLFW_KEY_7)) simSpeed = 1.0;
        else if (input.WasKeyPressed(GLFW_KEY_8)) simSpeed = 2.0;

        if (input.WasKeyPressed(GLFW_KEY_PERIOD) && simSpeed == 0.0)
        {
            doSingleStep = true;
        }

        if (input.WasKeyPressed(GLFW_KEY_R))
        {
            resetSimulation();
        }

        if (input.WasKeyPressed(GLFW_KEY_F3))
        {
            auto mode = FRCBananaSim::Telemetry::TelemetryManager::Get().GetMode();
            auto next = (mode == FRCBananaSim::Telemetry::TelemetryMode::Off)
                ? FRCBananaSim::Telemetry::TelemetryMode::Minimal
                : ((mode == FRCBananaSim::Telemetry::TelemetryMode::Minimal)
                    ? FRCBananaSim::Telemetry::TelemetryMode::Full
                    : FRCBananaSim::Telemetry::TelemetryMode::Off);
            if (next == FRCBananaSim::Telemetry::TelemetryMode::Full) profilerWindow.Open(renderer.GetWindow());
            else if (profilerWindow.IsOpen()) profilerWindow.Close(renderer.GetWindow());
            FRCBananaSim::Telemetry::TelemetryManager::Get().SetMode(next);
        }


        // Orbit camera tracks chassis displacement while preserving user pan/orbit
        auto* chassisT = scene.GetComponent<TransformComponent>(robot.chassisEntity);
        if (chassisT)
        {

            glm::vec3 chassisDelta = chassisT->position - lastChassisPos;
            if (camera.GetMode() == FRCBananaSim::Renderer::Camera::Mode::Orbit)
            {
                camera.orbitTarget += chassisDelta;
            }
            lastChassisPos = chassisT->position;
        }
    });
    // Diagnostics snapshot is comparatively expensive to build; refresh the
    // cached copy at 4 Hz instead of every render frame.
    auto cachedWsDiag = slot0->wsServer
        ? slot0->wsServer->GetDiagnosticsSnapshot()
        : FRCBananaSim::Bridge::BridgeDiagnosticsSnapshot{};

    auto nextWsDiagRefresh = std::chrono::steady_clock::now();

    engine.SetRenderCallback([&](double alpha)
    {

        if (renderer.ShouldClose()) return;

        const bool frameProf = FRCBananaSim::Telemetry::SliceProfiler::IsFrameEnabled();
        auto& profStats = FRCBananaSim::Telemetry::SliceProfiler::Mutable();

        {
            FRCBananaSim::Telemetry::SliceProfiler::ScopedNs preSyncScope(frameProf, profStats.renderPreSyncNs);
            // A. Sync mechanism/swerve visual transforms before propagation
            // and mesh rendering; running these after RenderUpdateSystems
            // rendered every flywheel/wheel visual one frame stale.
            if (robot.flywheelSystem) robot.flywheelSystem->RenderUpdate();
            if (robot.swerveSystem) robot.swerveSystem->RenderUpdate();

            // Sync active alliance & match clock into Block 9 Renderer (for emissive panels)
            static const std::string kBlueAlliance = "Blue";
            static const std::string kRedAlliance = "Red";
            if (auto* matchCtl = world.GetMatchController())
            {
                const auto& pose = matchCtl->PracticePose();
                const std::string& activeAlliance =
                    (pose.xM < world.GetFieldManifest().fieldLengthM * 0.5) ? kBlueAlliance : kRedAlliance;
                renderer.SyncAllianceState(activeAlliance, matchCtl->MatchElapsedS());
            }
            else
            {
                renderer.SyncAllianceState(kBlueAlliance, simTimeS);
            }

            // Build extra scene triangles (indicator faces, nets, AprilTags) BEFORE scene.RenderUpdateSystems()
            // so both the main viewport and offscreen Limelight cameras see them inside the HDR/velocity pass.
            struct CachedIndicatorTriBatch
            {
                size_t lightIndex = 0;
                FRCBananaSim::Renderer::SceneTriangleBatch batch;
            };
            static std::vector<CachedIndicatorTriBatch> s_cachedIndicatorBatches;
            static size_t s_cachedIndicatorCount = SIZE_MAX;
            static double s_cachedIndLen = -1.0, s_cachedIndWid = -1.0;

            struct CachedNetSegQuads
            {
                Entity entity = invalidEntity;
                std::vector<std::array<glm::dvec3, 4>> quads;
            };
            static std::vector<CachedNetSegQuads> s_cachedNetQuads;
            static size_t s_cachedNetSegmentCount = SIZE_MAX;
            static FRCBananaSim::Renderer::SceneTriangleBatch s_netBatchScratch;

            sceneExtraTriangles.clear();
            if (world.HasFieldManifest())
            {
                const auto& manifest = world.GetFieldManifest();
                if (s_cachedIndicatorCount != manifest.indicatorLights.size()
                    || s_cachedIndLen != manifest.fieldLengthM
                    || s_cachedIndWid != manifest.fieldWidthM)
                {
                    s_cachedIndicatorBatches.clear();
                    for (size_t li = 0; li < manifest.indicatorLights.size(); ++li)
                    {
                        const auto& o = manifest.indicatorLights[li];
                        if (!o.enabled || o.faceTrianglesM.empty()) continue;
                        CachedIndicatorTriBatch cb;
                        cb.lightIndex = li;
                        cb.batch.positions.reserve(o.faceTrianglesM.size());
                        for (const auto& v : o.faceTrianglesM)
                        {
                            const auto e = FRCBananaSim::Field::FieldCoords::WpiNwuToEngine(
                                v, manifest.fieldLengthM, manifest.fieldWidthM);
                            cb.batch.positions.push_back({ (float)e.x, (float)e.y + 0.002f, (float)e.z });
                        }
                        s_cachedIndicatorBatches.push_back(std::move(cb));
                    }
                    s_cachedIndicatorCount = manifest.indicatorLights.size();
                    s_cachedIndLen = manifest.fieldLengthM;
                    s_cachedIndWid = manifest.fieldWidthM;
                }

                auto* matchCtl = world.GetMatchController();
                const double t = matchCtl ? matchCtl->MatchElapsedS() : 0.0;
                for (auto& cb : s_cachedIndicatorBatches)
                {
                    const auto& o = manifest.indicatorLights[cb.lightIndex];
                    const bool lit = !matchCtl || matchCtl->Scoring().IndicatorLit(o, t);
                    const glm::vec3 base = (o.alliance == "Red")
                        ? glm::vec3(1.0f, 0.15f, 0.15f)
                        : glm::vec3(0.15f, 0.35f, 1.0f);
                    cb.batch.color = lit ? base : base * 0.12f;
                    sceneExtraTriangles.push_back(cb.batch);
                }
            }

            if (!robot.nets.empty())
            {
                size_t totalSegs = 0;
                for (const auto& net : robot.nets) totalSegs += net.segments.size();
                if (s_cachedNetSegmentCount != totalSegs ||
                    (totalSegs > 0 && s_cachedNetQuads.empty()) ||
                    (!s_cachedNetQuads.empty() && !robot.nets[0].segments.empty() &&
                     s_cachedNetQuads[0].entity != robot.nets[0].segments[0].entity))
                {
                    s_cachedNetQuads.clear();
                    s_cachedNetQuads.reserve(totalSegs);
                    for (const auto& net : robot.nets)
                    {
                        for (const auto& segment : net.segments)
                        {
                            CachedNetSegQuads c;
                            c.entity = segment.entity;
                            c.quads = FRCBananaSim::Robot::Schema::NetGeometry::StrandQuadsLocal(
                                glm::dvec3(segment.halfExtents), 0.045, 0.0025);
                            s_cachedNetQuads.push_back(std::move(c));
                        }
                    }
                    s_cachedNetSegmentCount = totalSegs;
                }

                s_netBatchScratch.color = glm::vec3(0.02f, 0.02f, 0.02f);
                s_netBatchScratch.positions.clear();
                for (const auto& segCache : s_cachedNetQuads)
                {
                    auto* tc = scene.GetComponent<TransformComponent>(segCache.entity);
                    if (!tc) continue;
                    for (const auto& quad : segCache.quads)
                    {
                        const glm::vec3 w0 = tc->position + tc->rotation * glm::vec3(quad[0]);
                        const glm::vec3 w1 = tc->position + tc->rotation * glm::vec3(quad[1]);
                        const glm::vec3 w2 = tc->position + tc->rotation * glm::vec3(quad[2]);
                        const glm::vec3 w3 = tc->position + tc->rotation * glm::vec3(quad[3]);
                        s_netBatchScratch.positions.push_back(w0);
                        s_netBatchScratch.positions.push_back(w1);
                        s_netBatchScratch.positions.push_back(w2);
                        s_netBatchScratch.positions.push_back(w0);
                        s_netBatchScratch.positions.push_back(w2);
                        s_netBatchScratch.positions.push_back(w3);
                    }
                }
                if (!s_netBatchScratch.positions.empty())
                {
                    sceneExtraTriangles.push_back(s_netBatchScratch);
                }
            }

            static size_t s_cachedTagCount = SIZE_MAX;
            static std::string s_cachedTagFamily;
            static double s_cachedTagFieldLen = -1.0, s_cachedTagFieldWid = -1.0;
            if (!world.HasFieldManifest() || fieldAprilTags.empty())
            {
                if (!sceneAprilTagQuads.empty())
                {
                    sceneAprilTagQuads.clear();
                    s_cachedTagCount = SIZE_MAX;
                }
            }
            else
            {
                const auto& manifest = world.GetFieldManifest();
                const std::string activeFamily = visionSystem.GetPreferredAprilTagFamily();
                if (s_cachedTagCount != fieldAprilTags.size()
                    || s_cachedTagFamily != activeFamily
                    || s_cachedTagFieldLen != manifest.fieldLengthM
                    || s_cachedTagFieldWid != manifest.fieldWidthM)
                {
                    sceneAprilTagQuads.clear();
                    sceneAprilTagQuads.reserve(fieldAprilTags.size());
                    for (const auto& tag : fieldAprilTags)
                    {
                        const double yaw = tag.yawDeg * 3.14159265358979323846 / 180.0;
                        const glm::dvec3 centerEng = FRCBananaSim::Field::FieldCoords::WpiNwuToEngine(
                            tag.pos, manifest.fieldLengthM, manifest.fieldWidthM);
                        FRCBananaSim::Renderer::AprilTagQuadSubmission quad;
                        quad.centerEngine = glm::vec3(centerEng);
                        quad.normalEngine = glm::vec3(static_cast<float>(std::sin(yaw)), 0.0f, static_cast<float>(std::cos(yaw)));
                        quad.rightEngine = glm::vec3(static_cast<float>(std::cos(yaw)), 0.0f, static_cast<float>(-std::sin(yaw)));
                        quad.upEngine = glm::vec3(0.0f, 1.0f, 0.0f);
                        quad.tagSizeM = 0.1651f;
                        quad.tagId = tag.id;
                        quad.family = activeFamily;
                        quad.roughness = 0.42f;
                        quad.metallic = 0.0f;
                        sceneAprilTagQuads.push_back(std::move(quad));
                    }
                    s_cachedTagCount = fieldAprilTags.size();
                    s_cachedTagFamily = activeFamily;
                    s_cachedTagFieldLen = manifest.fieldLengthM;
                    s_cachedTagFieldWid = manifest.fieldWidthM;
                }
            }
        }

        // Auto-follow Driver Station alliance station when VR or Standalone Host is active
        if (vrHudData.autoFollowDsStation && robotInputs.allianceStation != FRCBananaSim::Control::AllianceStation::Unknown)
        {
            for (int k = 1; k <= 6; ++k)
            {
                if (kRosterStations[k] == robotInputs.allianceStation && vrHudData.selectedStationIdx != k)
                {
                    vrHudData.selectedStationIdx = k;
                    refreshVrAnchor();
                    if (vrHostServer.IsRunning()) publishStandaloneManifest();
                    break;
                }
            }
        }

        // Update PC Monitor camera when VR / Standalone Quest Host is active (Match Spectator / Coach View)
        const bool vrOrHostActive = vrSession.IsActive() || vrHostServer.IsRunning();
        static std::array<FRCBananaSim::VR::VrEyeView, 2> s_lastVrEyeViews{};
        static bool s_hasLastVrEyeViews = false;
        if (vrOrHostActive)
        {
            auto* chassisT = scene.GetComponent<TransformComponent>(robot.chassisEntity);
            const glm::vec3 robotPos = chassisT ? chassisT->position : glm::vec3(0.0f, 0.3f, 0.0f);
            if (vrHudData.pcViewMode == FRCBananaSim::VR::PcMonitorViewMode::AutoOrbitRobot)
            {
                camera.SetMode(FRCBananaSim::Renderer::Camera::Mode::Orbit);
                camera.orbitTarget = robotPos + glm::vec3(0.0f, 0.45f, 0.0f);
            }
            else if (vrHudData.pcViewMode == FRCBananaSim::VR::PcMonitorViewMode::SidelineBroadcast)
            {
                camera.SetMode(FRCBananaSim::Renderer::Camera::Mode::FreeFly);
                const float halfW = world.HasFieldManifest()
                    ? static_cast<float>(world.GetFieldManifest().fieldWidthM * 0.5)
                    : 4.1f;
                const glm::vec3 camPos(halfW + 4.8f, 4.4f, robotPos.z * 0.45f);
                const glm::vec3 lookDir = glm::normalize((robotPos + glm::vec3(0.0f, 0.4f, 0.0f)) - camPos);
                camera.position = camPos;
                camera.yawDegrees = glm::degrees(std::atan2(lookDir.z, lookDir.x));
                camera.pitchDegrees = std::clamp(glm::degrees(std::asin(std::clamp(lookDir.y, -0.99f, 0.99f))), -85.0f, 85.0f);
            }
            else if (vrHudData.pcViewMode == FRCBananaSim::VR::PcMonitorViewMode::OverheadTactical)
            {
                camera.SetMode(FRCBananaSim::Renderer::Camera::Mode::FreeFly);
                camera.position = glm::vec3(0.0f, 16.5f, 0.01f);
                camera.yawDegrees = -90.0f;
                camera.pitchDegrees = -88.5f;
            }
            else if (vrHudData.pcViewMode == FRCBananaSim::VR::PcMonitorViewMode::VrLeftEyeMirror && s_hasLastVrEyeViews)
            {
                camera.SetMode(FRCBananaSim::Renderer::Camera::Mode::FreeFly);
                camera.position = s_lastVrEyeViews[0].eyePosWorld;
                const glm::vec3 fwd = glm::normalize(s_lastVrEyeViews[0].eyeRotWorld * glm::vec3(0.0f, 0.0f, -1.0f));
                camera.yawDegrees = glm::degrees(std::atan2(fwd.z, fwd.x));
                camera.pitchDegrees = std::clamp(glm::degrees(std::asin(std::clamp(fwd.y, -0.99f, 0.99f))), -85.0f, 85.0f);
            }
        }

        // B. Propagate world transforms and render solid 3D meshes (including PBR AprilTags).
        {
            FRCBananaSim::Telemetry::SliceProfiler::ScopedNs sceneSysScope(frameProf, profStats.renderSceneSystemsNs);
            scene.RenderUpdateSystems();
        }

        // Refresh VR / Coach HUD snapshot (used by VR Solo Quad, PC Match Spectator, Coach Station, and Standalone Host)
        {
            const bool sharedActive =
                lastTransportState.active == FRCBananaSim::Session::ActiveTransport::SharedMemory;
            const bool wsConnected = !sharedActive && cachedWsDiag.connected;
            vrHudData.transportConnected = sharedActive || wsConnected;
            vrHudData.transportLabel = sharedActive ? "SharedMemory v4 (1 kHz)"
                : (wsConnected ? "HALSim WebSocket" : "Disconnected");
            vrHudData.dsAttached = sharedActive ? robotInputs.dsAttached : cachedWsDiag.dsAttached;
            vrHudData.dsEnabled = sharedActive ? lastTransportState.robotEnabled : cachedWsDiag.dsEnabled;
            vrHudData.dsAutonomous = sharedActive ? lastTransportState.autonomous : cachedWsDiag.dsAutonomous;
            vrHudData.dsTest = sharedActive ? lastTransportState.testMode : cachedWsDiag.dsTest;
            vrHudData.dsEStopped = sharedActive ? lastTransportState.eStopped : cachedWsDiag.dsEstop;
            vrHudData.dsFmsAttached = robotInputs.fmsAttached;
            vrHudData.dsMatchTimeS = robotInputs.matchTimeValid ? robotInputs.matchTime : -1.0;
            vrHudData.gameSpecificMessage = robotInputs.gameSpecificMessage;
            vrHudData.allianceStation = robotInputs.allianceStation;
            if (auto* mc = world.GetMatchController())
            {
                vrHudData.hasMatchController = true;
                vrHudData.matchRunning = mc->MatchRunning();
                vrHudData.matchElapsedS = mc->MatchElapsedS();
                vrHudData.matchPhase = mc->Phase();
                vrHudData.blueScore = mc->Scoring().BlueScore();
                vrHudData.redScore = mc->Scoring().RedScore();
            }
            else
            {
                vrHudData.hasMatchController = false;
            }
            vrHudData.batteryVoltage = robotOutputs.batteryTerminalVoltage;
            vrHudData.busCurrentA = robotOutputs.totalBusCurrent;
            vrHudData.brownedOut = robotOutputs.isBrownedOut;
            if (auto* rb = scene.GetComponent<RigidBodyComponent>(robot.chassisEntity))
            {
                vrHudData.robotSpeedMps = glm::length(glm::vec2(rb->linearVelocity.x, rb->linearVelocity.z));
            }
            vrHudData.simSpeed = simSpeed;
            vrHudData.simTimeS = simTimeS;
            vrHudData.fps = ImGui::GetIO().Framerate;
            vrHudData.vrTelemetry = vrSession.GetTelemetry();
            vrHudData.hostStats = vrHostServer.GetStats();
        }

        // B1. PCVR OpenXR Stereo Render Pass (Shared Cyclopean Shadows + Dual Eye Swapchains + Optional Solo HUD Quad)
        if (vrSession.IsActive())
        {
            const auto vrStartT = std::chrono::steady_clock::now();
            bool submitHudQuad = false;
            if (vrSession.ShouldRenderFrame())
            {
                glm::mat4 cyclopeanView{ 1.0f };
                float unionFovDeg = 100.0f;
                float unionAspect = 1.15f;
                if (vrSession.LocateViewsAndControllers(
                        vrAnchor, 0.05f, 300.0f,
                        s_lastVrEyeViews, cyclopeanView, unionFovDeg, unionAspect))
                {
                    s_hasLastVrEyeViews = true;
                    const auto& rightCtrl = vrSession.GetRightController();
                    const auto& leftCtrl = vrSession.GetLeftController();
                    if (rightCtrl.recenterJustPressed)
                    {
                        FRCBananaSim::VR::RecenterStageAnchor(vrAnchor, vrSession.GetLastHeadPoseStage());
                    }
                    if (rightCtrl.modeToggleJustPressed)
                    {
                        vrHudData.vrMode = (vrHudData.vrMode == FRCBananaSim::VR::VrPresentationMode::SoloFullHud)
                            ? FRCBananaSim::VR::VrPresentationMode::CompetitionCoach
                            : FRCBananaSim::VR::VrPresentationMode::SoloFullHud;
                        if (vrHostServer.IsRunning()) publishStandaloneManifest();
                    }

                    const auto& sub = renderSystemPtr->GetLastSubmission();
                    renderer.PrepareSharedShadowPass(sub, cyclopeanView, unionFovDeg, unionAspect, 0.05f);

                    const bool isSoloHud = (vrHudData.vrMode == FRCBananaSim::VR::VrPresentationMode::SoloFullHud);
                    const auto& aimCtrl = rightCtrl.active ? rightCtrl : leftCtrl;
                    FRCBananaSim::VR::VrHudRayHit hudHit{};
                    if (isSoloHud && aimCtrl.active)
                    {
                        hudHit = FRCBananaSim::VR::VrHudSurface::IntersectAimRayWithQuad(aimCtrl.aimPoseStage, vrHudQuad);
                    }

                    for (int eye = 0; eye < 2; ++eye)
                    {
                        uint32_t eyeFbo = 0;
                        int eyeW = 0, eyeH = 0;
                        bool eyeIsSrgb = true;
                        if (!vrSession.AcquireEyeSwapchainFbo(eye, eyeFbo, eyeW, eyeH, eyeIsSrgb)) continue;

                        FRCBananaSim::Renderer::ExternalViewRenderDesc desc{};
                        desc.targetFbo = eyeFbo;
                        desc.width = eyeW;
                        desc.height = eyeH;
                        desc.viewMat = s_lastVrEyeViews[eye].viewMat;
                        desc.projMat = s_lastVrEyeViews[eye].projMat;
                        desc.cameraPos = s_lastVrEyeViews[eye].eyePosWorld;
                        desc.fovDeg = unionFovDeg;
                        desc.nearPlane = 0.05f;
                        desc.updateShadows = false; // Already rendered once via PrepareSharedShadowPass
                        desc.sampleShadows = true;
                        desc.targetIsSrgb = eyeIsSrgb;
                        desc.blitDepthToTarget = true;
                        renderer.RenderExternalView(eye == 0 ? "vr_eye_0" : "vr_eye_1", desc, sub);

                        // In Solo-HUD mode ONLY, render Touch controller laser pointer onto eye buffer
                        // (Competition Realism / Coach mode renders ZERO overlays into the headset).
                        if (isSoloHud && aimCtrl.active && hudHit.hit)
                        {
                            const glm::vec3 rayStart = aimCtrl.aimPoseWorld.position;
                            const auto hitWorld = FRCBananaSim::VR::TransformStagePoseToWorld(
                                vrAnchor, FRCBananaSim::VR::VrPose{ hudHit.hitPosStage, glm::quat(1, 0, 0, 0) });
                            FRCBananaSim::Utils::DebugDraw::Line(rayStart, hitWorld.position,
                                glm::vec3(0.25f, 0.85f, 1.0f), false);
                            glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(eyeFbo));
                            glViewport(0, 0, eyeW, eyeH);
                            renderer.FlushDebugDrawForView(
                                s_lastVrEyeViews[eye].viewMat, s_lastVrEyeViews[eye].projMat, true);
                        }

                        vrSession.ReleaseEyeSwapchain(eye);
                    }

                    // Render Solo-HUD virtual Driver Station quad into OpenXR compositor layer
                    if (isSoloHud && vrHudSurface.IsInitialized())
                    {
                        uint32_t hudFbo = 0;
                        int hudW = 0, hudH = 0;
                        if (vrSession.AcquireHudQuadFbo(hudFbo, hudW, hudH))
                        {
                            const float frameDt = std::clamp(ImGui::GetIO().DeltaTime, 1.0f / 240.0f, 0.05f);
                            vrHudSurface.RenderHudQuad(hudFbo, hudW, hudH, frameDt, aimCtrl, vrHudQuad, [&]()
                            {
                                FRCBananaSim::Renderer::UI::DrawVrSoloQuadHud(vrHudData, vrHudActions);
                            });
                            vrSession.ReleaseHudQuad();
                            submitHudQuad = true;
                        }
                    }
                }
            }
            vrSession.EndFrame(submitHudQuad, vrHudQuad);
            vrHudData.vrTelemetry.vrRenderMs = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - vrStartT).count();
        }

        // B1b. Standalone Quest LAN Host (90 Hz World + DS Delta Stream & Control Dispatch)
        if (vrHostServer.IsRunning())
        {
            if (vrStreamEntityOrder.empty())
            {
                publishStandaloneManifest();
            }
            FRCBananaSim::VR::Net::ClientControlPacket cmd{};
            while (vrHostServer.PopClientControl(cmd))
            {
                using CK = FRCBananaSim::VR::Net::ClientCommandKind;
                if (cmd.kind == CK::SetPresentationMode)
                {
                    vrHudData.vrMode = (cmd.argU8 == 0)
                        ? FRCBananaSim::VR::VrPresentationMode::SoloFullHud
                        : FRCBananaSim::VR::VrPresentationMode::CompetitionCoach;
                }
                else if (cmd.kind == CK::SetAllianceStation)
                {
                    vrHudActions.onSelectStation(static_cast<int>(cmd.argU8));
                }
                else if (cmd.kind == CK::StartMatch) vrHudActions.onStartMatch();
                else if (cmd.kind == CK::StopMatch) vrHudActions.onStopMatch();
                else if (cmd.kind == CK::ResetField) vrHudActions.onResetField();
                else if (cmd.kind == CK::ClearScore) vrHudActions.onClearScore();
                else if (cmd.kind == CK::SpawnBall) vrHudActions.onSpawnBall();
            }

            static uint64_t s_vrDeltaSeq = 0;
            FRCBananaSim::VR::Net::WorldDeltaPacket pkt{};
            pkt.seq = ++s_vrDeltaSeq;
            pkt.simTimeS = simTimeS;
            pkt.presentationMode = static_cast<uint8_t>(vrHudData.vrMode);
            pkt.activeStation = static_cast<uint8_t>(
                kRosterStations[std::clamp(vrHudData.selectedStationIdx, 1, 6)]);

            uint32_t dsFlags = 0;
            if (vrHudData.dsEnabled) dsFlags |= FRCBananaSim::Bridge::Shared::kDsEnabled;
            if (vrHudData.dsAutonomous) dsFlags |= FRCBananaSim::Bridge::Shared::kDsAutonomous;
            if (vrHudData.dsTest) dsFlags |= FRCBananaSim::Bridge::Shared::kDsTest;
            if (vrHudData.dsEStopped) dsFlags |= FRCBananaSim::Bridge::Shared::kDsEStop;
            if (vrHudData.dsAttached) dsFlags |= FRCBananaSim::Bridge::Shared::kDsAttached;
            if (vrHudData.dsMatchTimeS >= 0.0) dsFlags |= FRCBananaSim::Bridge::Shared::kDsMatchTimeValid;
            if (vrHudData.dsFmsAttached) dsFlags |= FRCBananaSim::Bridge::Shared::kDsFmsAttached;
            if (!vrHudData.gameSpecificMessage.empty()) dsFlags |= FRCBananaSim::Bridge::Shared::kDsGameDataValid;
            pkt.dsFlags = dsFlags;
            pkt.matchTimeS = vrHudData.dsMatchTimeS;
            pkt.matchElapsedS = vrHudData.matchElapsedS;
            pkt.blueScore = vrHudData.blueScore;
            pkt.redScore = vrHudData.redScore;
            pkt.batteryVoltage = static_cast<float>(vrHudData.batteryVoltage);
            pkt.busCurrentA = static_cast<float>(vrHudData.busCurrentA);
            pkt.matchRunning = vrHudData.matchRunning ? 1 : 0;
            pkt.brownedOut = vrHudData.brownedOut ? 1 : 0;
            {
                const size_t nPhase = std::min(vrHudData.matchPhase.size(), sizeof(pkt.matchPhase) - 1);
                std::memcpy(pkt.matchPhase, vrHudData.matchPhase.data(), nPhase);
                pkt.matchPhase[nPhase] = '\0';
                const size_t nMsg = std::min(vrHudData.gameSpecificMessage.size(), sizeof(pkt.gameSpecificMessage) - 1);
                std::memcpy(pkt.gameSpecificMessage, vrHudData.gameSpecificMessage.data(), nMsg);
                pkt.gameSpecificMessage[nMsg] = '\0';
            }

            if (world.HasFieldManifest())
            {
                const auto& fm = world.GetFieldManifest();
                auto* mc = world.GetMatchController();
                const double t = mc ? mc->MatchElapsedS() : 0.0;
                for (size_t li = 0; li < fm.indicatorLights.size() && li < 64; ++li)
                {
                    if (!mc || mc->Scoring().IndicatorLit(fm.indicatorLights[li], t))
                        pkt.indicatorLitMask |= (1ULL << li);
                }
            }

            // Stream every cataloged scene entity (field GLB, all robot mechanism links, and game pieces)
            for (size_t idx = 0; idx < vrStreamEntityOrder.size()
                 && pkt.entities.size() < FRCBananaSim::VR::Net::kMaxDeltaEntities; ++idx)
            {
                const Entity e = vrStreamEntityOrder[idx];
                auto* wt = scene.GetComponent<WorldTransformComponent>(e);
                auto* mc = scene.GetComponent<MeshComponent>(e);
                if (!wt || !mc || mc->alpha <= 0.001f) continue;
                FRCBananaSim::VR::Net::PackedEntityPose p{};
                p.entityId = static_cast<uint16_t>(idx);
                p.kind = (mc->shape == PrimitiveShape::GlbMesh && mc->assetScopeKey == "field") ? 2 : 0;
                p.flags = 1;
                p.pos[0] = wt->worldPosition.x; p.pos[1] = wt->worldPosition.y; p.pos[2] = wt->worldPosition.z;
                p.quat[0] = wt->worldRotation.w; p.quat[1] = wt->worldRotation.x;
                p.quat[2] = wt->worldRotation.y; p.quat[3] = wt->worldRotation.z;
                pkt.entities.push_back(p);
            }
            // Append any dynamically spawned free pieces added after manifest creation
            uint16_t dynId = static_cast<uint16_t>(vrStreamEntityOrder.size());
            for (Entity pe : world.GetFreePieceEntities())
            {
                if (pkt.entities.size() >= FRCBananaSim::VR::Net::kMaxDeltaEntities) break;
                if (vrStreamEntityIds.count(pe)) continue;
                if (auto* wt = scene.GetComponent<WorldTransformComponent>(pe))
                {
                    FRCBananaSim::VR::Net::PackedEntityPose p{};
                    p.entityId = dynId++;
                    p.kind = 1;
                    p.flags = 1;
                    p.pos[0] = wt->worldPosition.x; p.pos[1] = wt->worldPosition.y; p.pos[2] = wt->worldPosition.z;
                    p.quat[0] = wt->worldRotation.w; p.quat[1] = wt->worldRotation.x;
                    p.quat[2] = wt->worldRotation.y; p.quat[3] = wt->worldRotation.z;
                    pkt.entities.push_back(p);
                }
            }
            vrHostServer.BroadcastWorldDelta(pkt);
        }

        // B2. Limelight Vision (3 modes: FastAnalytical | HybridRaycast | VisionOnly)
        {
            FRCBananaSim::Telemetry::SliceProfiler::ScopedNs llScope(frameProf, profStats.renderLimelightNs);
            static double s_prevVisionSimTimeS = 0.0;
            static double s_monotonicVisionSimS = 0.0;
            static FRCBananaSim::Vision::VisionPipelineMode s_lastVisionMode = visionPipelineMode;
            static FRCBananaSim::Vision::VisionThreadingMode s_lastThreadingMode = visionThreadingMode;
            if (visionPipelineMode != s_lastVisionMode)
            {
                if (s_lastVisionMode == FRCBananaSim::Vision::VisionPipelineMode::VisionOnly)
                {
                    visionSystem.WaitForAsyncIdle();
                }
                visionSystem.SetAllowAnalyticalHeadless(
                    visionPipelineMode != FRCBananaSim::Vision::VisionPipelineMode::VisionOnly);
                s_lastVisionMode = visionPipelineMode;
            }
            if (visionThreadingMode != s_lastThreadingMode)
            {
                if (visionThreadingMode == FRCBananaSim::Vision::VisionThreadingMode::MainThreadOnly)
                {
                    visionSystem.WaitForAsyncIdle();
                    visionSystem.StopAsyncWorker();
                }
                s_lastThreadingMode = visionThreadingMode;
            }
            if (simTimeS < s_prevVisionSimTimeS)
            {
                s_prevVisionSimTimeS = simTimeS;
            }
            const double visionSimDtS = std::max(0.0, simTimeS - s_prevVisionSimTimeS);
            s_prevVisionSimTimeS = simTimeS;
            s_monotonicVisionSimS += visionSimDtS;
            visionSystem.UpdateCpuBudget(visionSimDtS);
            limelightNt4.PollSubscribers(visionSystem);

            const double fieldLenM = world.HasFieldManifest() ? world.GetFieldManifest().fieldLengthM : 16.54;

            const double fieldWidM = world.HasFieldManifest() ? world.GetFieldManifest().fieldWidthM : 8.21;

            if (visionPipelineMode == FRCBananaSim::Vision::VisionPipelineMode::VisionOnly)
            {
            // 1. Consume completed async PBO frames from previous renders (zero GPU stall)
            static std::shared_ptr<const std::vector<FRCBananaSim::Field::AprilTag>> s_sharedAprilTags;
            static size_t s_sharedTagsCount = static_cast<size_t>(-1);
            if (!s_sharedAprilTags || s_sharedTagsCount != fieldAprilTags.size())
            {
                s_sharedAprilTags = std::make_shared<const std::vector<FRCBananaSim::Field::AprilTag>>(fieldAprilTags);
                s_sharedTagsCount = fieldAprilTags.size();
            }

            {
                FRCBananaSim::Telemetry::SliceProfiler::ScopedNs rbScope(frameProf, profStats.limelightReadbackNs);
                FRCBananaSim::Renderer::CompletedCameraFrame completedFrame;
                const auto camsSnap = visionSystem.SnapshotCameras();
                for (size_t ci = 0; ci < camsSnap.size(); ++ci)
                {
                    const auto& camSt = camsSnap[ci];
                    // Always consume so a frame rendered just before turn-off is drained
                    // and discarded instead of being detected after the next turn-on.
                    bool gotFrame = false;
                    {
                        FRCBananaSim::Telemetry::SliceProfiler::ScopedNs pboScope(frameProf, profStats.limelightPboConsumeNs);
                        gotFrame = renderer.ConsumeCompletedCameraReadback(camSt.renderConfig.name, completedFrame, false);
                    }
                    if (gotFrame)
                    {
                        if (frameProf) ++profStats.limelightPboFrames;
                        const bool hasMjpeg = visionSystem.HasMjpegSubscribers(ci);
                        const bool runVision = camSt.config.enabled && camSt.runtimeActive && camSt.config.cameraKind != "driver_usb";
                        const bool encodeJpeg = camSt.config.enabled && camSt.runtimeActive && hasMjpeg
                            && !completedFrame.rgba8TopToBottom.empty();
                        if (runVision || encodeJpeg)
                        {
                            if (visionThreadingMode == FRCBananaSim::Vision::VisionThreadingMode::Multithreaded)
                            {
                                FRCBananaSim::Vision::VisionSystem::AsyncFrameSubmission job;
                                job.camIndex = ci;
                                job.width = completedFrame.width;
                                job.height = completedFrame.height;
                                job.captureSimTimeS = completedFrame.captureSimTimeS;
                                job.pboReadbackMs = completedFrame.readbackMs;
                                job.rgbaTopToBottom = std::move(completedFrame.rgba8TopToBottom);
                                job.grayTopToBottom = std::move(completedFrame.gray8TopToBottom);
                                job.aprilTags = s_sharedAprilTags;
                                job.fieldLengthM = fieldLenM;
                                job.fieldWidthM = fieldWidM;
                                job.detectorThreads = 2;
                                job.encodeJpeg = encodeJpeg;
                                job.jpegQuality = 80;
                                job.jpegEncoder = encodeJpeg
                                    ? static_cast<FRCBananaSim::Vision::VisionSystem::JpegEncodeFn>(
                                        &FRCBananaSim::Vision::LimelightHttpServer::EncodeRgbaToJpeg)
                                    : nullptr;
                                visionSystem.SubmitAsyncCameraFrame(std::move(job));
                            }
                            else
                            {
                                // Main Thread Only: GPU render & PBO readback remain async and non-blocking
                                // while physics continues; pixel solve + optional JPEG run on main thread with 0 worker threads.
                                if (runVision)
                                {
                                    FRCBananaSim::Telemetry::SliceProfiler::ScopedNs pxScope(frameProf, profStats.limelightProcessPixelsNs);
                                    FRCBananaSim::Vision::CapturedCameraFrame cap;
                                    cap.width = completedFrame.width;
                                    cap.height = completedFrame.height;
                                    cap.captureSimTimeS = completedFrame.captureSimTimeS;
                                    cap.pboReadbackMs = completedFrame.readbackMs;
                                    cap.rgbaTopToBottom = completedFrame.rgba8TopToBottom.empty() ? nullptr : completedFrame.rgba8TopToBottom.data();
                                    cap.grayTopToBottom = completedFrame.gray8TopToBottom.empty() ? nullptr : completedFrame.gray8TopToBottom.data();
                                    cap.rgbaSizeBytes = completedFrame.rgba8TopToBottom.size();
                                    cap.graySizeBytes = completedFrame.gray8TopToBottom.size();
                                    visionSystem.ProcessCameraPixels(ci, cap, fieldAprilTags, fieldLenM, fieldWidM, 1);
                                }
                                if (encodeJpeg)
                                {
                                    static thread_local std::vector<uint8_t> s_mainJpegTmp;
                                    FRCBananaSim::Telemetry::SliceProfiler::ScopedNs jpegScope(frameProf, profStats.limelightJpegNs);
                                    if (FRCBananaSim::Vision::LimelightHttpServer::EncodeRgbaToJpeg(
                                            completedFrame.width, completedFrame.height,
                                            completedFrame.rgba8TopToBottom.data(), 80, s_mainJpegTmp))
                                    {
                                        visionSystem.SetJpegFrame(ci, std::move(s_mainJpegTmp));
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // 2. Flush ready LatencyRingBuffer packets up to current simTimeS -> NT4 (also handles reconnect/disable)
            {
                FRCBananaSim::Telemetry::SliceProfiler::ScopedNs nt4Scope(frameProf, profStats.limelightNt4Ns);
                const bool anyVisionPublished = visionSystem.FlushReadyResults(simTimeS);
                if (limelightNt4.IsRunning())
                {
                    limelightNt4.Publish(visionSystem, s_monotonicVisionSimS);
                    if (anyVisionPublished) limelightNt4.Flush();
                }
            }

            // 3. Always-on offscreen camera render + async PBO DMA kick for due vision cameras
            const auto camsDueSnap = visionSystem.SnapshotCameras();
            bool anyGpuRenderNeeded = false;
            for (size_t ci = 0; ci < camsDueSnap.size(); ++ci)
            {
                const auto& camSt = camsDueSnap[ci];
                if (!camSt.config.enabled || !camSt.runtimeActive || !camSt.dueThisStep) continue;
                if (camSt.config.cameraKind != "driver_usb"
                    || limelightStudioPanel.IsOpen()
                    || visionSystem.HasMjpegSubscribers(ci))
                {
                    anyGpuRenderNeeded = true;
                    break;
                }
            }

            if (anyGpuRenderNeeded)
            {
                const FRCBananaSim::Renderer::RenderFrameSubmission& camSubmission =
                    renderSystemPtr->GetLastSubmission();
                const auto chassisWorld = FRCBananaSim::Robot::LinkFrame::GetWorld(scene, robot.chassisEntity, &joltContext);
                const glm::dvec3 robotPosNwu = FRCBananaSim::Field::FieldCoords::EngineToWpiNwu(

                    glm::dvec3(chassisWorld.position), fieldLenM, fieldWidM);
                const glm::dquat robotQuatNwu = FRCBananaSim::Robot::Schema::RobotSchemaLoader::ConvertEngineQuatToNWU(chassisWorld.rotation);
                const glm::dvec3 robotEulerNwu = glm::eulerAngles(robotQuatNwu);
                const double robotRollDeg = glm::degrees(robotEulerNwu.x);
                const double robotPitchDeg = glm::degrees(robotEulerNwu.y);
                const double robotYawDeg = glm::degrees(robotEulerNwu.z);

                for (size_t ci = 0; ci < camsDueSnap.size(); ++ci)
                {
                    const auto& camStCopy = camsDueSnap[ci];
                    if (!camStCopy.config.enabled || !camStCopy.runtimeActive || !camStCopy.dueThisStep) continue;
                    const bool hasMjpeg = visionSystem.HasMjpegSubscribers(ci);
                    const bool wantGpu = (camStCopy.config.cameraKind != "driver_usb")
                        || limelightStudioPanel.IsOpen()
                        || hasMjpeg;
                    if (!wantGpu) continue;

                    Entity mountEntity = robot.chassisEntity;
                    if (!camStCopy.config.parentLink.empty())
                    {
                        auto lit = robot.linkEntities.find(camStCopy.config.parentLink);
                        if (lit != robot.linkEntities.end()) mountEntity = lit->second;
                    }
                    const auto linkWorld = FRCBananaSim::Robot::LinkFrame::GetWorld(scene, mountEntity, &joltContext);
                    visionSystem.UpdateCameraPoseAndMotion(
                        ci,
                        linkWorld.position,
                        linkWorld.rotation,
                        linkWorld.linearVelocity,
                        linkWorld.angularVelocity,
                        robotPosNwu,
                        robotRollDeg,
                        robotPitchDeg,
                        robotYawDeg,
                        fieldLenM,
                        fieldWidM);

                    const auto updatedCams = visionSystem.SnapshotCameras();
                    if (ci < updatedCams.size())
                    {
                        const auto& updatedCam = updatedCams[ci];
                        bool needRgba = false;
                        bool needGray = false;
                        visionSystem.NeedCameraReadbackPlanes(ci, hasMjpeg, needRgba, needGray);
                        FRCBananaSim::Telemetry::SliceProfiler::ScopedNs camRenderScope(frameProf, profStats.limelightRenderSimCamNs);
                        if (frameProf) ++profStats.limelightCameraRenderCalls;
                        if (renderer.RenderSimCamera(updatedCam.renderConfig, updatedCam.worldPose, camSubmission)
                            && (needRgba || needGray))
                        {
                            renderer.BeginAsyncCameraReadback(updatedCam.renderConfig.name, simTimeS, needRgba, needGray);
                        }
                    }
                }
            }
            } // end VisionOnly
            else
            {
                // Fast (Analytical) or Hybrid (Jolt Raycast + Analytical): zero GL render, zero pixel detector.
                const bool useHybridRay = (visionPipelineMode == FRCBananaSim::Vision::VisionPipelineMode::HybridRaycast);
                if (useHybridRay && visionSelfIgnoreBodies.empty())
                {
                    rebuildVisionSelfIgnoreBodies();
                }
                const FRCBananaSim::Vision::OcclusionRayFn rayFn = useHybridRay
                    ? FRCBananaSim::Vision::OcclusionRayFn([&](const glm::vec3& originEng, const glm::vec3& targetEng) -> bool
                    {
                        return joltContext.IsRayOccludedForVision(originEng, targetEng, visionSelfIgnoreBodies, 0.06f);
                    })
                    : FRCBananaSim::Vision::OcclusionRayFn{};

                const auto camsDueSnap = visionSystem.SnapshotCameras();
                bool anyEval = false;
                for (const auto& c : camsDueSnap)
                {
                    if (c.config.enabled && c.runtimeActive && c.dueThisStep && c.config.cameraKind != "driver_usb")
                    {
                        anyEval = true;
                        break;
                    }
                }
                if (anyEval)
                {
                    const auto chassisWorld = FRCBananaSim::Robot::LinkFrame::GetWorld(scene, robot.chassisEntity, &joltContext);
                    const glm::dvec3 robotPosNwu = FRCBananaSim::Field::FieldCoords::EngineToWpiNwu(
                        glm::dvec3(chassisWorld.position), fieldLenM, fieldWidM);
                    const glm::dquat robotQuatNwu = FRCBananaSim::Robot::Schema::RobotSchemaLoader::ConvertEngineQuatToNWU(chassisWorld.rotation);
                    const glm::dvec3 robotEulerNwu = glm::eulerAngles(robotQuatNwu);
                    const double robotRollDeg = glm::degrees(robotEulerNwu.x);
                    const double robotPitchDeg = glm::degrees(robotEulerNwu.y);
                    const double robotYawDeg = glm::degrees(robotEulerNwu.z);

                    for (size_t ci = 0; ci < camsDueSnap.size(); ++ci)
                    {
                        const auto& camStCopy = camsDueSnap[ci];
                        if (!camStCopy.config.enabled || !camStCopy.runtimeActive || !camStCopy.dueThisStep
                            || camStCopy.config.cameraKind == "driver_usb")
                        {
                            continue;
                        }
                        Entity mountEntity = robot.chassisEntity;
                        if (!camStCopy.config.parentLink.empty())
                        {
                            auto lit = robot.linkEntities.find(camStCopy.config.parentLink);
                            if (lit != robot.linkEntities.end()) mountEntity = lit->second;
                        }
                        const auto linkWorld = FRCBananaSim::Robot::LinkFrame::GetWorld(scene, mountEntity, &joltContext);
                        visionSystem.UpdateCameraPoseAndMotion(
                            ci,
                            linkWorld.position,
                            linkWorld.rotation,
                            linkWorld.linearVelocity,
                            linkWorld.angularVelocity,
                            robotPosNwu,
                            robotRollDeg,
                            robotPitchDeg,
                            robotYawDeg,
                            fieldLenM,
                            fieldWidM);
                        visionSystem.EvaluateCamera(
                            ci,
                            fieldAprilTags,
                            fieldLenM,
                            fieldWidM,
                            world.GetPieceManager(),
                            rayFn);
                    }
                }
                if (limelightNt4.IsRunning())
                {
                    FRCBananaSim::Telemetry::SliceProfiler::ScopedNs nt4Scope(frameProf, profStats.limelightNt4Ns);
                    limelightNt4.Publish(visionSystem, s_monotonicVisionSimS);
                    if (anyEval) limelightNt4.Flush();
                }
            }
        }

        // C. Immediate-mode debug wireframes (queued lines, flushed
        // below; after propagation so beam-break world transforms and
        // link poses are this frame's, not last frame's).
        {
            FRCBananaSim::Telemetry::SliceProfiler::ScopedNs dbgScope(frameProf, profStats.renderDebugDrawNs);
            if (showAprilTags)
            {
                for (const auto& q : sceneAprilTagQuads)
                {
                    const float h = q.tagSizeM * 0.5f;
                    const glm::vec3 c = q.centerEngine + q.normalEngine * 0.005f;
                    const glm::vec3 p0 = c - q.rightEngine * h - q.upEngine * h;
                    const glm::vec3 p1 = c + q.rightEngine * h - q.upEngine * h;
                    const glm::vec3 p2 = c + q.rightEngine * h + q.upEngine * h;
                    const glm::vec3 p3 = c - q.rightEngine * h + q.upEngine * h;
                    const glm::vec3 cyan(0.15f, 0.90f, 1.0f);
                    FRCBananaSim::Utils::DebugDraw::Line(p0, p1, cyan, debugDrawAlwaysOnTop);
                    FRCBananaSim::Utils::DebugDraw::Line(p1, p2, cyan, debugDrawAlwaysOnTop);
                    FRCBananaSim::Utils::DebugDraw::Line(p2, p3, cyan, debugDrawAlwaysOnTop);
                    FRCBananaSim::Utils::DebugDraw::Line(p3, p0, cyan, debugDrawAlwaysOnTop);
                    FRCBananaSim::Utils::DebugDraw::Line(c, c + q.normalEngine * 0.12f, glm::vec3(1.0f, 0.85f, 0.1f), debugDrawAlwaysOnTop);
                }
            }
            RenderSceneDebugDraw(scene, showColliders, showWheelContacts,
                showBeamBreakLasers, showTrajectoryTrails, debugDrawAlwaysOnTop, robot,
                projectileTrajectoryHistory,
                world.HasFieldManifest() ? &world.GetFieldManifest() : nullptr);

            // Block 11 3D Ghost Robot Pose overlay (MT1 cyan, MT2 bright green)
            if (limelightStudioPanel.IsOpen() && limelightStudioPanel.ShowGhostRobotPose()
                && visionSystem.GetCameraCount() > 0)
            {
                const auto ghostCams = visionSystem.SnapshotCameras();
                if (!ghostCams.empty())
                {
                const size_t selIdx = static_cast<size_t>(std::clamp(
                    limelightStudioPanel.SelectedCameraIndex(), 0,
                    static_cast<int>(ghostCams.size()) - 1));
                const auto& r = ghostCams[selIdx].result;
                const double fieldLenM = world.HasFieldManifest() ? world.GetFieldManifest().fieldLengthM : 16.54;
                const double fieldWidM = world.HasFieldManifest() ? world.GetFieldManifest().fieldWidthM : 8.21;
                auto drawGhost = [&](const std::vector<double>& bp, const glm::vec3& col, float yOff)
                {
                    if (bp.size() < 8 || !r.valid || bp[7] < 0.5) return;
                    const glm::dvec3 pEng = FRCBananaSim::Field::FieldCoords::WpiNwuToEngine(
                        glm::dvec3(bp[0], bp[1], bp[2]), fieldLenM, fieldWidM);
                    const glm::quat qEng = glm::angleAxis(glm::radians(static_cast<float>(bp[5])), glm::vec3(0.0f, 1.0f, 0.0f));
                    const glm::vec3 c = glm::vec3(pEng) + glm::vec3(0.0f, yOff, 0.0f);
                    FRCBananaSim::Utils::DebugDraw::OrientedBox(c, qEng, glm::vec3(0.36f, 0.22f, 0.36f), col, false);
                    const glm::vec3 fwd = qEng * glm::vec3(0.0f, 0.0f, 0.55f);
                    FRCBananaSim::Utils::DebugDraw::Line(c, c + fwd, col, false);
                };
                drawGhost(r.botpose_wpiblue, glm::vec3(0.15f, 0.85f, 1.0f), 0.24f);
                drawGhost(r.botpose_orb_wpiblue, glm::vec3(0.25f, 1.0f, 0.45f), 0.26f);
                }
            }

            // D. Flush Line Buffer to GPU
            renderer.FlushDebugDraw();
        }

        // E. Telemetry Overlay, Visual Studio & Block 10 Camera & Vision Preview
        auto imguiBuildStart = frameProf ? std::chrono::steady_clock::now()
                                         : std::chrono::steady_clock::time_point{};
        telemetryOverlay.Render(renderer.GetGpuFrameStats().trianglesSubmitted, renderer.GetGpuFrameStats().drawCalls);
        visualStudioPanel.DrawMainMenuBar(renderer, limelightStudioPanel.OpenPtr());
        bool robotGlbToggleChanged = false;
        visualStudioPanel.Draw(renderer, loadedFieldPack, robotDisplayName, &robotGlbToggleChanged);
        {
            bool nt4Changed = false;
            limelightStudioPanel.Draw(
                renderer,
                visionSystem,
                limelightProfileStore,
                limelightProfilePath,
                robotDisplayName,
                limelightNt4,
                limelightHttp,
                nt4ServerMode,
                nt4Host,
                nt4Port,
                visionPipelineMode,
                visionThreadingMode,
                &nt4Changed);
            if (nt4Changed) syncLimelightNt4();
        }
        if (robotGlbToggleChanged)
        {
            for (auto& sets : slotVisualSets)
                ApplyRobotVisualVisibility(
                scene,
                sets,
                hideSolidMeshes,
                renderer.GetRenderSettings().smartPbr.renderRobotGlbMeshes,
                renderer.GetRenderSettings().smartPbr.renderBumpersOnGlb);
        }

        // F. Dual-Mode VR PC Monitor UI + Read-Only Telemetry & Sim Tools HUD
        const bool vrSoloCleanSpectator = vrOrHostActive
            && (vrHudData.vrMode == FRCBananaSim::VR::VrPresentationMode::SoloFullHud);
        if (vrSoloCleanSpectator)
        {
            FRCBananaSim::Renderer::UI::DrawPcMatchSpectatorBar(vrHudData, vrHudActions);
        }
        else if (vrOrHostActive)
        {
            FRCBananaSim::Renderer::UI::DrawPcCoachStationPanel(vrHudData, vrHudActions);
        }

        const bool drawFullTestStationWindow = !vrSoloCleanSpectator || vrHudData.showFullPcPanelsInSolo;
        ImGui::SetNextWindowPos(ImVec2(12.0f, 32.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(560.0f, 800.0f), ImGuiCond_FirstUseEver);

        if (drawFullTestStationWindow && ImGui::Begin(("FRCBananaSim — " + robotDisplayName +
                " HALSim Test Station").c_str()))
        {
            // HALSim Bridge & DriverStation Status (Read-Only)
            if (std::chrono::steady_clock::now() >= nextWsDiagRefresh)
            {
                cachedWsDiag = slot0->wsServer
                    ? slot0->wsServer->GetDiagnosticsSnapshot()
                    : FRCBananaSim::Bridge::BridgeDiagnosticsSnapshot{};
                nextWsDiagRefresh = std::chrono::steady_clock::now() +
                    std::chrono::milliseconds(250);
            }
            const auto& wsDiag = cachedWsDiag;
            const bool sharedActive =
                lastTransportState.active == FRCBananaSim::Session::ActiveTransport::SharedMemory;
            if (sharedActive)
            {
                ImGui::TextColored(ImVec4(0.15f, 0.95f, 0.35f, 1.0f),
                    "Shared memory: CONNECTED (active transport; WebSocket suppressed)");
                if (lastTransportState.eStopped)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.25f, 0.25f, 1.0f), "[DS: E-STOPPED]");
                }
                else if (lastTransportState.robotEnabled)
                {
                    const char* modeLabel = lastTransportState.autonomous ? "AUTO" :
                        (lastTransportState.testMode ? "TEST" : "TELEOP");
                    ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[DS: ENABLED %s]", modeLabel);
                }
                else
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "[DS: DISABLED]");
                }
            }
            const bool wsRunning = wsDiag.running;
            const bool wsConnected = !sharedActive && wsDiag.connected;
            const auto& wsStats = wsDiag.stats;

            auto motorCmdUnit = [](MotorControlMode m) -> const char*
            {
                switch (m)
                {
                case MotorControlMode::TorqueCurrent: return "A";
                case MotorControlMode::DutyCycle: return "%";
                case MotorControlMode::Disabled: return "OFF";
                default: return "V";
                }
            };

            if (wsConnected)
            {
                ImGui::TextColored(ImVec4(0.15f, 0.95f, 0.35f, 1.0f),
                    "HALSim: CONNECTED (RX: %llu | TX: %llu)",
                    static_cast<unsigned long long>(wsStats.packetsReceived),
                    static_cast<unsigned long long>(wsStats.packetsSent));
                ImGui::SameLine();
                bool anyMotorDriven = false;
                for (size_t s = 0; s < MAX_MOTOR_SLOTS; ++s)
                {
                    if (robotInputs.motorCommands[s].mode != MotorControlMode::Disabled &&
                        std::abs(robotInputs.motorCommands[s].demand) > 1e-4)
                    {
                        anyMotorDriven = true;
                        break;
                    }
                }

                if (wsDiag.dsEstop)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.25f, 0.25f, 1.0f), "[DS: E-STOPPED]");
                }
                else if (wsDiag.dsEnabled)
                {
                    const char* modeLabel = wsDiag.dsAutonomous ? "AUTO" : (wsDiag.dsTest ? "TEST" : "TELEOP");
                    ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[DS: ENABLED %s]", modeLabel);
                }
                else if (anyMotorDriven || wsDiag.motorActivityDetected)
                {
                    ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[HALSIM: ACTIVE]");
                }
                else if (wsDiag.dsStateReceived)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "[DS: DISABLED]");
                }
                else if (wsDiag.dsAttached || wsDiag.joystickActive)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "[DS ATTACHED: IDLE]");
                }
                else if (wsStats.packetsReceived == 0)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.2f, 1.0f), "[WAITING FOR DATA]");
                }
                else
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "[IDLE / DISABLED]");
                }
            }
            else if (!sharedActive && wsRunning)
            {
                ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.20f, 1.0f),
                    "HALSim WebSocket: Waiting on ws://127.0.0.1:3300/wpilibws (Robot Idle)");
            }
            else if (!sharedActive)
            {
                ImGui::TextColored(ImVec4(0.95f, 0.30f, 0.25f, 1.0f),
                    "HALSim WebSocket: Port 3300 Unavailable");
            }

            // Sim Time & Speed Bar
            ImGui::Text("Sim Time: %.2f s | Speed: %.2fx", simTimeS, simSpeed);

            if (ImGui::Button("Pause (0)")) simSpeed = 0.0; ImGui::SameLine();
            if (ImGui::Button("0.25x")) simSpeed = 0.25; ImGui::SameLine();
            if (ImGui::Button("1.0x")) simSpeed = 1.0; ImGui::SameLine();
            if (ImGui::Button("2.0x")) simSpeed = 2.0; ImGui::SameLine();
            if (ImGui::Button("Step (.)")) { if (simSpeed == 0.0) doSingleStep = true; } ImGui::SameLine();
            if (ImGui::Button("Reset (R)")) resetSimulation();

            // Floor Ball Spawner Tools
            if (ImGui::Button("Spawn Ball on Floor"))
            {
                auto* ct = scene.GetComponent<TransformComponent>(robot.chassisEntity);
                glm::vec3 cPos = ct ? ct->position : glm::vec3(0.0f);
                glm::quat cRot = ct ? ct->rotation : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                glm::vec3 spawnPos = cPos + (cRot * glm::vec3(0.0f, 0.0f, 1.25f));
                spawnPos.y = 0.0762f + 0.002f;
                spawnFloorBall(spawnPos);
            }
            ImGui::SameLine();
            if (ImGui::Button("Spawn 5 Balls"))
            {
                auto* ct = scene.GetComponent<TransformComponent>(robot.chassisEntity);
                glm::vec3 cPos = ct ? ct->position : glm::vec3(0.0f);
                glm::quat cRot = ct ? ct->rotation : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                for (int b = 0; b < 5; ++b)
                {
                    float xOff = (static_cast<float>(b) - 2.0f) * 0.25f;
                    glm::vec3 p = cPos + (cRot * glm::vec3(xOff, 0.0f, 1.40f + 0.15f * static_cast<float>(b % 2)));
                    p.y = 0.0762f + 0.002f;
                    spawnFloorBall(p);
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("Clear Balls"))
            {
                clearFloorBalls();
            }
            ImGui::SameLine();
            if (ImGui::Button(diagnosticLogger.IsRecording() ? "Stop Recording" : "Start Recording"))
            {
                if (diagnosticLogger.IsRecording())
                {
                    diagnosticLogger.StopRecording();
                    joltContext.SetContactDiagnosticsEnabled(false);
                    diagnosticLogStatus = "Stopped with " +
                        std::to_string(diagnosticLogger.GetSampleCount()) +
                        " samples; Export Log CSV writes them";
                }
                else
                {
                    nextDiagnosticSampleTimeS = diagnosticLogTimeS;
                    diagnosticLogger.StartRecording();
                    joltContext.SetContactDiagnosticsEnabled(true, 0);
                    diagnosticLogStatus = "Recording fresh capture (incl. contact diagnostics)";
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("Export Log CSV"))
            {
                constexpr const char* kDiagnosticLogPath = "banana_sim_log.csv";
                if (diagnosticLogger.GetSampleCount() == 0)
                {
                    diagnosticLogStatus = diagnosticLogger.IsRecording()
                        ? "No samples yet; let the sim run, then export"
                        : "No samples; press Start Recording, run the sim, then export";
                }
                else if (diagnosticLogger.ExportToCsv(kDiagnosticLogPath))
                {
                    diagnosticLogStatus = "Wrote " +
                        std::to_string(diagnosticLogger.GetSampleCount()) +
                        " samples to " +
                        std::filesystem::absolute(kDiagnosticLogPath).string();
                }
                else
                {
                    diagnosticLogStatus = "Failed to write banana_sim_log.csv";
                }
            }
            ImGui::Text("Diagnostic recording: %s, %zu samples%s%s",
                diagnosticLogger.IsRecording() ? "recording" : "stopped",
                diagnosticLogger.GetSampleCount(),
                diagnosticLogStatus.empty() ? "" : " | ",
                diagnosticLogStatus.c_str());

            // Battery & Servo Rail Telemetry
            double vBat = robotOutputs.batteryTerminalVoltage;
            double iBus = robotOutputs.totalBusCurrent;
            float vFraction = static_cast<float>(vBat / 13.0);
            ImVec4 vColor = (vBat > 11.0) ? ImVec4(0.2f, 0.85f, 0.25f, 1.0f) :
                ((vBat > 6.8) ? ImVec4(0.95f, 0.80f, 0.15f, 1.0f) : ImVec4(0.95f, 0.20f, 0.20f, 1.0f));

            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, vColor);
            char vBuf[96];
            std::snprintf(vBuf, sizeof(vBuf), "Battery: %.2f V | Bus: %.1f A | 6V Rail: %.2f V (%.2f A) %s",
                vBat, iBus, robotOutputs.regulatedRailVoltageV, robotOutputs.regulatedRailCurrentA,
                robotOutputs.isBrownedOut ? "[BROWNOUT]" : "");
            ImGui::ProgressBar(vFraction, ImVec2(-1.0f, 20.0f), vBuf);
            ImGui::PopStyleColor();

            ImGui::Separator();

            if (ImGui::BeginTabBar("TelemetryTabs"))
            {
                // TAB 1: SWERVE DRIVETRAIN (READ-ONLY)
                if (ImGui::BeginTabItem("Swerve Drivetrain"))
                {
                    auto* model = robot.swerveSystem ? robot.swerveSystem->GetModel() : nullptr;
                    auto* ct = scene.GetComponent<TransformComponent>(robot.chassisEntity);
                    if (ct)
                    {
                        double speedMps = 0.0;
                        if (model)
                        {
                            const auto& motion = model->GetChassisState();
                            speedMps = std::hypot(motion.linearVelocity.x, motion.linearVelocity.y);
                        }
                        ImGui::Text("Chassis World Pos: (%.2f, %.2f, %.2f) m | Speed: %.2f m/s | Yaw: %.1f deg",
                            ct->position.x, ct->position.y, ct->position.z,
                            speedMps, glm::degrees(robotOutputs.gyroYaw));
                    }

                    ImGui::Spacing();
                    if (ImGui::BeginTable("SwerveTable", 8, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg))
                    {
                        ImGui::TableSetupColumn("Module");
                        ImGui::TableSetupColumn("Steer");
                        ImGui::TableSetupColumn("Cmd (S / D)");
                        ImGui::TableSetupColumn("m/s");
                        ImGui::TableSetupColumn("Drive RPM");
                        ImGui::TableSetupColumn("Current");
                        ImGui::TableSetupColumn("Normal (N)");
                        ImGui::TableSetupColumn("Traction");
                        ImGui::TableHeadersRow();

                        const char* modLabels[] = { "FL", "FR", "BL", "BR" };
                        for (size_t i = 0; i < SWERVE_MODULE_COUNT; ++i)
                        {
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0);
                            ImGui::Text("%s", modLabels[i]);

                            ImGui::TableSetColumnIndex(1);
                            ImGui::Text("%.1f deg", glm::degrees(robotOutputs.encoderPositions[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)]));

                            ImGui::TableSetColumnIndex(2);
                            ImGui::Text("%.1f%s / %.1f%s",
                                robotInputs.motorCommands[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)].demand, motorCmdUnit(robotInputs.motorCommands[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)].mode),
                                robotInputs.motorCommands[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)].demand, motorCmdUnit(robotInputs.motorCommands[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)].mode));

                            double vLinear = 0.0;
                            double driveRpm = (robotOutputs.encoderVelocities[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)] * 60.0) / 6.283185307179586;
                            double normalF = 0.0;
                            double slipRatio = 0.0;
                            if (model)
                            {
                                const auto& st = model->GetModule(static_cast<uint32_t>(i)).GetState();
                                vLinear = st.linearVelocity;
                                normalF = st.contactState.normalForce;
                                slipRatio = st.contactState.saturationRatio;
                            }

                            ImGui::TableSetColumnIndex(3);
                            ImGui::Text("%.2f", vLinear);

                            ImGui::TableSetColumnIndex(4);
                            ImGui::Text("%.0f", driveRpm);

                            ImGui::TableSetColumnIndex(5);
                            ImGui::Text("%.1f A", robotOutputs.motorCurrents[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)]);

                            ImGui::TableSetColumnIndex(6);
                            ImGui::Text("%.1f N", normalF);

                            ImGui::TableSetColumnIndex(7);
                            if (slipRatio > 1.0)
                                ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "%.2f (SLIP)", slipRatio);
                            else
                                ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.3f, 1.0f), "%.2f (OK)", slipRatio);
                        }
                        ImGui::EndTable();
                    }

                    ImGui::EndTabItem();
                }

                // TAB 2: MECHANISMS (READ-ONLY)
                if (ImGui::BeginTabItem("Mechanisms"))
                {
                    for (const auto& mechCfg : loadedSidecar.mechanisms)
                    {
                        auto mIt = robot.mechanismEntities.find(mechCfg.name);
                        if (mIt == robot.mechanismEntities.end()) continue;
                        Entity mechEntity = mIt->second;

                        if (auto* arm = scene.GetComponent<ArmComponent>(mechEntity))
                        {
                            if (arm->actuatorType == ActuatorType::Servo)
                            {
                                ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f),
                                    "%s [%s | PWM %u]", mechCfg.name.c_str(), mechCfg.role.c_str(), arm->pwmChannel);
                                ImGui::Text("  Angle: %.1f deg | Vel: %.1f deg/s | Current: %.2f A",
                                    glm::degrees(arm->currentAngleRad),
                                    glm::degrees(arm->currentVelocityRadPerSec),
                                    arm->statorCurrentA);

                            }
                            else
                            {
                                ImGui::TextColored(ImVec4(0.95f, 0.78f, 0.25f, 1.0f),
                                    "%s [%s | Slot %u]", mechCfg.name.c_str(), mechCfg.role.c_str(), arm->GetPrimaryMotorSlot());
                                ImGui::Text("  Angle: %.1f deg | Vel: %.1f deg/s | V: %.2f V | I: %.1f A",
                                    glm::degrees(arm->currentAngleRad),
                                    glm::degrees(arm->currentVelocityRadPerSec),
                                    arm->appliedVoltage,
                                    arm->statorCurrentA);
                            }
                        }
                        else if (auto* fw = scene.GetComponent<FlywheelComponent>(mechEntity))
                        {
                            ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.55f, 1.0f),
                                "%s [%s | Slot %u]", mechCfg.name.c_str(), mechCfg.role.c_str(), fw->GetPrimaryMotorSlot());
                            ImGui::Text("  RPM: %.0f | V: %.2f V | I: %.1f A | Load: %.2f N*m",
                                fw->angularVelocityRpm,
                                fw->appliedVoltage,
                                fw->statorCurrentA,
                                fw->lastExternalLoadTorqueNm);
                        }
                        else if (auto* elev = scene.GetComponent<ElevatorComponent>(mechEntity))
                        {
                            double posM = elev->stages.empty() ? 0.0 : elev->stages[0].currentPositionM;
                            ImGui::TextColored(ImVec4(0.3f, 0.85f, 1.0f, 1.0f),
                                "%s [%s | Slot %u]", mechCfg.name.c_str(), mechCfg.role.c_str(), elev->GetPrimaryMotorSlot());
                            ImGui::Text("  Height: %.3f m | Force: %.1f N", posM, elev->appliedLinearForceN);
                        }
                        ImGui::Separator();
                    }

                    ImGui::EndTabItem();
                }

                // TAB 3: SENSORS & BALLISTICS (READ-ONLY)
                if (ImGui::BeginTabItem("Sensors & Ballistics"))
                {
                    ImGui::TextColored(ImVec4(0.2f, 1.0f, 0.4f, 1.0f), "IMU & SIDECAR SENSORS");
                    {
                        static bool noiseOn = false;
                        static float noiseScale = 1.0f;
                        bool changed = ImGui::Checkbox("Sensor Noise", &noiseOn);
                        ImGui::SameLine();
                        changed |= ImGui::SliderFloat("Noise Scale", &noiseScale, 0.0f, 2.0f, "%.2fx");
                        if (changed)
                        {
                            for (const auto& [n, e] : robot.sensorEntities)
                            {
                                if (auto* imu = scene.GetComponent<IMUComponent>(e))
                                    imu->model.SetNoiseEnabled(noiseOn, 2352, noiseScale);
                                if (auto* enc = scene.GetComponent<EncoderComponent>(e))
                                    enc->model.SetNoiseEnabled(noiseOn, 2352, noiseScale, 0);
                            }
                            // Analytical Limelight only; pixel path untouched.
                            visionSystem.SetSensorNoise(noiseOn, 2352, noiseScale, 0);
                        }
                        for (const auto& [n, e] : robot.sensorEntities)
                            if (auto* imu = scene.GetComponent<IMUComponent>(e))
                                ImGui::Text("Gyro bias z %.4f deg/s | heading error %.2f deg",
                                    glm::degrees(imu->model.GetGyroBiasRadPerSec().z),
                                    glm::degrees(imu->model.GetHeadingErrorRad()));
                    }
                    for (const auto& [sensorName, sensorEntity] : robot.sensorEntities)
                    {
                        if (scene.GetComponent<IMUComponent>(sensorEntity))
                        {
                            ImGui::BulletText("IMU [%s]: Yaw=%.1f deg | Pitch=%.1f deg | Roll=%.1f deg | YawRate=%.1f deg/s",
                                sensorName.c_str(),
                                glm::degrees(robotOutputs.gyroYaw),
                                glm::degrees(robotOutputs.gyroPitch),
                                glm::degrees(robotOutputs.gyroRoll),
                                glm::degrees(robotOutputs.gyroYawRate));
                        }
                        else if (auto* enc = scene.GetComponent<EncoderComponent>(sensorEntity))
                        {
                            double posRot = enc->model.GetPositionRotations();
                            double velRps = enc->model.GetVelocityRps();
                            ImGui::BulletText("Encoder [%s]: %.4f rot (%.1f deg) | Vel=%.3f rps",
                                sensorName.c_str(), posRot, posRot * 360.0, velRps);
                        }
                        else if (auto* bb = scene.GetComponent<BeamBreakComponent>(sensorEntity))
                        {
                            ImGui::BulletText("BeamBreak [%s | DIO %u]: %s",
                                sensorName.c_str(), bb->dioChannel, bb->dioState ? "BROKEN" : "CLEAR");
                        }
                        else if (auto* lim = scene.GetComponent<LimitSwitchComponent>(sensorEntity))
                        {
                            ImGui::BulletText("LimitSwitch [%s | DIO %u]: %s",
                                sensorName.c_str(), lim->dioChannel, lim->isTriggered ? "TRIGGERED" : "OPEN");
                        }
                        else if (auto* ai = scene.GetComponent<AnalogInputComponent>(sensorEntity))
                        {
                            ImGui::BulletText("AnalogIn [%s | AI %u]: %.3f V",
                                sensorName.c_str(), ai->analogChannel, ai->voltage);
                        }
                    }

                    ImGui::Spacing();
                    ImGui::Separator();
                    ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.2f, 1.0f), "FLOOR BALLS & SHOT TELEMETRY");
                    ImGui::Text("Active Balls: %zu (Total Spawned: %d)",
                        scene.GetComponentCount<GamePieceComponent>(), totalBallsSpawned);

                    if (!shotRecords.empty())
                    {
                        const auto& last = shotRecords.back();
                        ImGui::Text("Last Shot: |v| = %.2f m/s | Elev = %.1f deg | Azim = %.1f deg | Land = (%.2f, %.2f) m",
                            last.exitSpeedMPerS, last.exitElevDeg, last.exitAzimDeg, last.landPos.x, last.landPos.z);
                    }
                    else
                    {
                        ImGui::TextDisabled("No launched shots recorded yet.");
                    }

                    ImGui::EndTabItem();
                }

                // TAB 4: VISUALS & CAMERA
                if (ImGui::BeginTabItem("Visuals & Camera"))
                {
                    ImGui::Checkbox("Draw Colliders (Wireframe)", &showColliders);
                    ImGui::Checkbox("Draw Swerve Wheels & Contact Spikes", &showWheelContacts);
                    ImGui::Checkbox("Draw Beam-Break Lasers", &showBeamBreakLasers);
                    ImGui::Checkbox("Draw Ball Trajectory Trails", &showTrajectoryTrails);
                    ImGui::Checkbox("Draw AprilTag Debug Overlays", &showAprilTags);
                    ImGui::Checkbox("Always On Top (No Depth Occlusion)", &debugDrawAlwaysOnTop);

                    if (ImGui::Checkbox("Colliders Only (Hide Solid Meshes)", &hideSolidMeshes))
                    {
                        for (auto& sets : slotVisualSets)
                            ApplyRobotVisualVisibility(
                            scene,
                            sets,
                            hideSolidMeshes,
                            renderer.GetRenderSettings().smartPbr.renderRobotGlbMeshes,
                            renderer.GetRenderSettings().smartPbr.renderBumpersOnGlb);
                        float meshAlpha = hideSolidMeshes ? 0.0f : 1.0f;
                        for (Entity vis : fieldVisualEntities)
                        {
                            if (auto* m = scene.GetComponent<MeshComponent>(vis))
                            {
                                m->alpha = meshAlpha;
                            }
                        }
                        if (!hasFieldVisualGlb)
                        {
                            SetGroundVisualAlpha(scene, meshAlpha);
                        }
                    }

                    {
                        auto& smartPbr = renderer.GetRenderSettings().smartPbr;
                        bool visChanged = false;
                        visChanged |= ImGui::Checkbox("Render Robot CAD GLBs", &smartPbr.renderRobotGlbMeshes);
                        if (smartPbr.renderRobotGlbMeshes)
                        {
                            visChanged |= ImGui::Checkbox("Render Bumpers on Robot GLB", &smartPbr.renderBumpersOnGlb);
                        }
                        if (visChanged)
                        {
                            for (auto& sets : slotVisualSets)
                                ApplyRobotVisualVisibility(
                                scene,
                                sets,
                                hideSolidMeshes,
                                smartPbr.renderRobotGlbMeshes,
                                smartPbr.renderBumpersOnGlb);
                        }
                    }

                    if (ImGui::Button("Open Visual & Lighting Studio..."))
                    {
                        visualStudioPanel.SetStudioOpen(true);
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Open Camera & Vision Preview..."))
                    {
                        limelightStudioPanel.SetOpen(true);
                    }

                    ImGui::Separator();
                    const char* camModes[] = { "Free-Fly (WASD + RMB)", "Orbit Robot (RMB Drag + Zoom)" };
                    if (ImGui::Combo("Camera Mode (Tab)", &cameraModeIndex, camModes, IM_ARRAYSIZE(camModes)))
                    {
                        camera.SetMode((cameraModeIndex == 0)
                            ? FRCBananaSim::Renderer::Camera::Mode::FreeFly
                            : FRCBananaSim::Renderer::Camera::Mode::Orbit);
                    }
                    ImGui::BulletText("F3: Toggle Flame Graph Profiler");
                    ImGui::BulletText("0 / 1 / 7 / 8: Sim Speed (Pause / 0.25x / 1x / 2x)");
                    ImGui::BulletText("R: Reset Robot (floor balls stay cleared)");

                    ImGui::EndTabItem();
                }

                // TAB 5: HALSIM BRIDGE DIAGNOSTICS (READ-ONLY)
                if (ImGui::BeginTabItem("HALSim Bridge"))
                {
                    if (sharedActive)
                    {
                        ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f),
                            "Active transport: Shared memory. Values below are WebSocket fallback diagnostics only.");
                    }
                    const char* protoLabel = "CTRE Phoenix 6 (v6); Spark/navX SimDevice";

                    ImGui::Text("Protocol: %s | Discovered Devices: %zu",
                        protoLabel, wsDiag.discoveredDeviceCount);
                    ImGui::Text("Traffic: RX %llu pkts (%.1f KB) | TX %llu pkts (%.1f KB)",
                        static_cast<unsigned long long>(wsStats.packetsReceived),
                        static_cast<double>(wsStats.bytesReceived) / 1024.0,
                        static_cast<unsigned long long>(wsStats.packetsSent),
                        static_cast<double>(wsStats.bytesSent) / 1024.0);
                    ImGui::Text("Counts: DS=%llu | Motors=%llu (Unmatched=%llu) | PWM=%llu | Joy=%llu",
                        static_cast<unsigned long long>(wsStats.driverStationPackets),
                        static_cast<unsigned long long>(wsStats.motorPackets),
                        static_cast<unsigned long long>(wsStats.unmatchedMotorPackets),
                        static_cast<unsigned long long>(wsStats.pwmPackets),
                        static_cast<unsigned long long>(wsStats.joystickPackets));
                    ImGui::Text("Ages: LastPkt=%.2fs | LastDS=%.2fs | LastMotor=%.2fs",
                        wsDiag.secondsSinceLastPacket,
                        wsDiag.secondsSinceLastDsPacket,
                        wsDiag.secondsSinceLastMotorPacket);

                    ImGui::Separator();
                    ImGui::Text("DriverStation: Seen=%s | Attached=%s | Enabled=%s | Auto=%s | Test=%s | EStop=%s | Joy=%s",
                        wsDiag.dsStateReceived ? "YES" : "NO",
                        wsDiag.dsAttached ? "YES" : "NO",
                        wsDiag.dsEnabled ? "YES" : "NO",
                        wsDiag.dsAutonomous ? "YES" : "NO",
                        wsDiag.dsTest ? "YES" : "NO",
                        wsDiag.dsEstop ? "YES" : "NO",
                        wsDiag.joystickActive ? "YES" : "NO");
                    if (!wsDiag.lastDriverStationJson.empty())
                    {
                        ImGui::TextWrapped("Last DS Payload: %s", wsDiag.lastDriverStationJson.c_str());
                    }
                    else
                    {
                        ImGui::TextDisabled("No DriverStation JSON payload received yet.");
                    }

                    ImGui::Separator();
                    ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f),
                        "Discovered Motor Controllers (%zu)", wsDiag.motorDevices.size());

                    if (ImGui::BeginTable("HALSimMotorDiagTable", 4,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY,
                        ImVec2(0.0f, 240.0f)))
                    {
                        ImGui::TableSetupColumn("Device", ImGuiTableColumnFlags_WidthFixed, 145.0f);
                        ImGui::TableSetupColumn("CAN", ImGuiTableColumnFlags_WidthFixed, 34.0f);
                        ImGui::TableSetupColumn("Slot", ImGuiTableColumnFlags_WidthFixed, 38.0f);
                        ImGui::TableSetupColumn("Observed Keys & Values", ImGuiTableColumnFlags_WidthStretch);
                        ImGui::TableHeadersRow();

                        for (const auto& m : wsDiag.motorDevices)
                        {
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0);
                            if (m.hasActiveCommand)
                                ImGui::TextColored(ImVec4(0.25f, 0.95f, 0.45f, 1.0f), "%s", m.deviceName.c_str());
                            else
                                ImGui::Text("%s", m.deviceName.c_str());

                            ImGui::TableSetColumnIndex(1);
                            if (m.canId >= 0) ImGui::Text("%d", m.canId);
                            else ImGui::TextDisabled("-");

                            ImGui::TableSetColumnIndex(2);
                            if (m.mappedSlot >= 0) ImGui::Text("%d", m.mappedSlot);
                            else ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.3f, 1.0f), "NONE");

                            ImGui::TableSetColumnIndex(3);
                            ImGui::TextUnformatted(m.rawKeysSummary.c_str());
                        }
                        ImGui::EndTable();

                    }

                    ImGui::EndTabItem();
                }

                if (ImGui::BeginTabItem("Match Roster"))
                {
                    ImGui::TextWrapped("6-robot match roster. Slot 0 is the "
                        "launch robot (station/start pose adjustable here); "
                        "add slots 1-5, then start each "
                        "robot code with that slot's BANANASIM_SHM_NAME "
                        "(WebSocket port is the fallback).");
                    if (rosterSetupMode)
                    {
                        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f),
                            "SETUP MODE: robot collision OFF while you "
                            "configure start poses. START MATCH / Restart / "
                            "Reset turns collision back on.");
                        if (ImGui::Button("Exit setup mode (collision on)"))
                            setRosterSetupMode(false);
                    }
                    else if (ImGui::Button(
                                 "Enter setup mode (collision off)"))
                    {
                        setRosterSetupMode(true);
                    }
                    auto dsBadge = [](const FRCBananaSim::Core::RobotSlot* slot,
                                      ImVec4& color) -> std::string
                    {
                        if (!slot || !slot->active)
                        {
                            color = ImVec4(0.6f, 0.6f, 0.6f, 1.0f);
                            return "[EMPTY]";
                        }
                        const auto& ts = slot->lastTransportState;
                        const char* transport =
                            ts.active == FRCBananaSim::Session::ActiveTransport::SharedMemory
                                ? "SHM" :
                            ts.active == FRCBananaSim::Session::ActiveTransport::WebSocket
                                ? "WS" : "none";
                        if (ts.active == FRCBananaSim::Session::ActiveTransport::None)
                        {
                            color = ImVec4(1.0f, 0.55f, 0.2f, 1.0f);
                            return "[DS: NO CODE]";
                        }
                        if (ts.eStopped)
                        {
                            color = ImVec4(1.0f, 0.25f, 0.25f, 1.0f);
                            return std::string("[DS: E-STOPPED ") + transport + "]";
                        }
                        if (ts.robotEnabled)
                        {
                            color = ImVec4(0.2f, 0.95f, 0.4f, 1.0f);
                            return std::string("[DS: ENABLED ") +
                                (ts.autonomous ? "AUTO" :
                                 ts.testMode ? "TEST" : "TELEOP") +
                                " " + transport + "]";
                        }
                        color = ImVec4(1.0f, 0.8f, 0.2f, 1.0f);
                        return std::string("[DS: DISABLED ") + transport + "]";
                    };

                    for (uint32_t i = 0; i < roster.size(); ++i)
                    {
                        RosterEntry& entry = roster[i];
                        auto* slot = world.GetSlot(i);
                        const bool active = slot && slot->active;
                        ImGui::PushID(static_cast<int>(i));
                        ImVec4 badgeColor;
                        const std::string badge = dsBadge(slot, badgeColor);
                        const std::vector<std::string> warnings = rosterPoseWarnings(i);
                        std::string header = "Slot " + std::to_string(i) + " - " +
                            (active ? slot->config.paths.displayName
                                    : std::string("(empty)")) +
                            " - " + kRosterStationLabels[entry.stationIdx] +
                            " " + badge +
                            (warnings.empty() ? ""
                                              : " [!]");
                        if (ImGui::CollapsingHeader(header.c_str(),
                                i == 0 ? ImGuiTreeNodeFlags_DefaultOpen : 0))
                        {
                            ImGui::Text("SHM: %s",
                                FRCBananaSim::Core::SimulationWorld::DefaultShmNameForSlot(i).c_str());
                            ImGui::Text("BANANASIM_SHM_NAME=%s  |  WS port %u",
                                FRCBananaSim::Core::SimulationWorld::DefaultShmNameForSlot(i).c_str(),
                                static_cast<unsigned>(
                                    FRCBananaSim::Core::SimulationWorld::DefaultWsPortForSlot(i)));
                            ImGui::TextColored(badgeColor, "%s", badge.c_str());
                            if (i == 0)
                            {
                                ImGui::TextWrapped("Robot configured at "
                                    "launch (--robot / banana_sim.cfg); "
                                    "station and start pose adjustable "
                                    "below.");
                            }
                            else
                            {
                                ImGui::SetNextItemWidth(-90.0f);
                                ImGui::InputText("##folder", entry.folder,
                                                 sizeof(entry.folder));
#ifdef _WIN32
                                ImGui::SameLine();
                                if (ImGui::Button("Browse..."))
                                {
                                    const std::string picked =
                                        ShowRosterFolderDialog(entry.folder);
                                    if (!picked.empty())
                                        std::snprintf(entry.folder,
                                            sizeof(entry.folder), "%s",
                                            picked.c_str());
                                }
#endif
                                ImGui::TextDisabled("Robot folder (manifest.json + sidecar.json)");
                            }
                            {
                                if (ImGui::Combo("Station", &entry.stationIdx,
                                                 kRosterStationLabels, 7))
                                {
                                    // Setting start position:
                                    // collision off (setup mode).
                                    setRosterSetupMode(true);
                                    if (entry.poseMode == 1)
                                    {
                                        // New alliance = new start
                                        // line; keep both slider
                                        // offsets, re-pose.
                                        const auto line =
                                            deriveStartLine(entry.stationIdx);
                                        if (line.valid)
                                            entry.startLineOffsetM =
                                                startLinePose(line,
                                                    entry.startLineOffsetM,
                                                    entry.startLineForwardM,
                                                    i, entry.xM, entry.yM,
                                                    entry.headingDeg);
                                    }
                                    else if (entry.poseMode == 0 &&
                                             world.HasFieldManifest())
                                    {
                                        auto it = world.GetFieldManifest()
                                            .allianceStations.find(
                                                kRosterStationLabels[
                                                    entry.stationIdx]);
                                        if (it != world.GetFieldManifest()
                                                      .allianceStations.end() &&
                                            it->second.hasStartPose)
                                        {
                                            entry.xM = it->second.xM;
                                            entry.yM = it->second.yM;
                                            entry.headingDeg =
                                                it->second.headingDeg;
                                        }
                                    }
                                    liveMoveRosterSlot(i);
                                }
                                // Duplicate-station warning (both directions).
                                if (entry.stationIdx != 0)
                                {
                                    for (uint32_t j = 0; j < roster.size(); ++j)
                                    {
                                        if (j == i) continue;
                                        auto* other = world.GetSlot(j);
                                        if (other && other->active &&
                                            roster[j].stationIdx == entry.stationIdx)
                                            ImGui::TextColored(
                                                ImVec4(1.0f, 0.8f, 0.2f, 1.0f),
                                                "Warning: slot %u also uses %s",
                                                j, kRosterStationLabels[entry.stationIdx]);
                                    }
                                }
                                static const char* kPoseModes[3] = {
                                    "Station pose", "Start line (slider)",
                                    "Custom pose" };
                                const auto startLine =
                                    deriveStartLine(entry.stationIdx);
                                if (ImGui::Combo("Start pose",
                                                 &entry.poseMode,
                                                 kPoseModes, 3))
                                {
                                    // Setting start position:
                                    // collision off (setup mode),
                                    // seed the new mode from the
                                    // current/station pose, and
                                    // live-move the robot there.
                                    setRosterSetupMode(true);
                                    if (entry.poseMode == 1 &&
                                        startLine.valid)
                                    {
                                        projectOntoStartLine(startLine, i,
                                            glm::dvec2(entry.xM, entry.yM),
                                            entry.startLineOffsetM,
                                            entry.startLineForwardM);
                                        entry.startLineOffsetM =
                                            startLinePose(startLine,
                                                entry.startLineOffsetM,
                                                entry.startLineForwardM,
                                                i, entry.xM, entry.yM,
                                                entry.headingDeg);
                                    }
                                    else if (entry.poseMode == 0 &&
                                             world.HasFieldManifest())
                                    {
                                        auto it = world.GetFieldManifest()
                                            .allianceStations.find(
                                                kRosterStationLabels[
                                                    entry.stationIdx]);
                                        if (it != world.GetFieldManifest()
                                                      .allianceStations.end() &&
                                            it->second.hasStartPose)
                                        {
                                            entry.xM = it->second.xM;
                                            entry.yM = it->second.yM;
                                            entry.headingDeg =
                                                it->second.headingDeg;
                                        }
                                    }
                                    liveMoveRosterSlot(i);
                                }
                                if (ImGui::Button("Use start-line slider"))
                                {
                                    if (startLine.valid)
                                    {
                                        // Seed the slider from the
                                        // station location so the robot
                                        // starts near its station, not
                                        // at a line end.
                                        glm::dvec2 seed{ entry.xM, entry.yM };
                                        if (world.HasFieldManifest())
                                        {
                                            auto it = world.GetFieldManifest()
                                                .allianceStations.find(
                                                    kRosterStationLabels[
                                                        entry.stationIdx]);
                                            if (it != world.GetFieldManifest()
                                                          .allianceStations.end())
                                                seed = { it->second.xM,
                                                         it->second.yM };
                                        }
                                        entry.poseMode = 1;
                                        projectOntoStartLine(startLine, i,
                                            seed, entry.startLineOffsetM,
                                            entry.startLineForwardM);
                                        entry.startLineOffsetM =
                                            startLinePose(startLine,
                                                entry.startLineOffsetM,
                                                entry.startLineForwardM,
                                                i, entry.xM, entry.yM,
                                                entry.headingDeg);
                                        liveMoveRosterSlot(i);
                                        entry.status =
                                            "Start line from " +
                                            startLine.source +
                                            ". Drag the sliders; Add/Apply "
                                            "places the robot there.";
                                    }
                                    else
                                    {
                                        entry.status =
                                            "No start line in the field pack "
                                            "for this station (no alliance "
                                            "start zone or station poses).";
                                    }
                                }
                                if (entry.poseMode == 1)
                                {
                                    if (startLine.valid)
                                    {
                                        const glm::dvec2 footprint =
                                            rosterFootprintM(i);
                                        const double usableHalf = std::max(
                                            0.0, startLine.halfLengthM -
                                                     footprint.y * 0.5);
                                        float offsetF = static_cast<float>(
                                            entry.startLineOffsetM);
                                        float forwardF = static_cast<float>(
                                            entry.startLineForwardM);
                                        ImGui::SetNextItemWidth(-1.0f);
                                        const bool alongDragged =
                                            ImGui::SliderFloat(
                                                "##startline", &offsetF,
                                                static_cast<float>(-usableHalf),
                                                static_cast<float>(usableHalf),
                                                "along line %+.2f m");
                                        ImGui::SetNextItemWidth(-1.0f);
                                        const bool forwardDragged =
                                            ImGui::SliderFloat(
                                                "##startforward", &forwardF,
                                                static_cast<float>(
                                                    -kStartLineForwardRangeM),
                                                static_cast<float>(
                                                    kStartLineForwardRangeM),
                                                "forward/back %+.2f m");
                                        if (alongDragged || forwardDragged)
                                        {
                                            entry.startLineForwardM =
                                                forwardF;
                                            entry.startLineOffsetM =
                                                startLinePose(startLine,
                                                    offsetF, forwardF, i,
                                                    entry.xM, entry.yM,
                                                    entry.headingDeg);
                                            // Collision off + live-move
                                            // while dragging (slot 0
                                            // included, config synced).
                                            liveMoveRosterSlot(i);
                                        }
                                        ImGui::TextDisabled(
                                            "Drag along the %s start line "
                                            "(%s), facing field center. "
                                            "Forward/back: + toward field "
                                            "center, - behind the line, "
                                            "0 = bumper on the line.",
                                            entry.stationIdx <= 3 ? "Blue"
                                                                  : "Red",
                                            startLine.source.c_str());
                                    }
                                    else
                                    {
                                        ImGui::TextColored(
                                            ImVec4(1.0f, 0.8f, 0.2f, 1.0f),
                                            "Field pack defines no start "
                                            "line for this station; pick "
                                            "Station or Custom pose.");
                                    }
                                }
                                if (entry.poseMode == 0 &&
                                    world.HasFieldManifest())
                                {
                                    const std::string key =
                                        kRosterStationLabels[entry.stationIdx];
                                    auto it = world.GetFieldManifest()
                                        .allianceStations.find(key);
                                    if (it == world.GetFieldManifest().allianceStations.end() ||
                                        !it->second.hasStartPose)
                                        ImGui::TextColored(
                                            ImVec4(1.0f, 0.8f, 0.2f, 1.0f),
                                            "Field pack defines no %s start "
                                            "pose; a clear generic spot is used. "
                                            "Use the start-line slider or "
                                            "Custom pose to place it.",
                                            key.c_str());
                                }
                                ImGui::BeginDisabled(entry.poseMode == 0);
                                const bool numericEdited =
                                    ImGui::InputDouble("X (m)", &entry.xM) |
                                    ImGui::InputDouble("Y (m)", &entry.yM) |
                                    ImGui::InputDouble("Heading (deg)",
                                                       &entry.headingDeg);
                                ImGui::EndDisabled();
                                if (numericEdited)
                                {
                                    // Typed start position:
                                    // collision off (setup mode)
                                    // and live-move, slot 0 too.
                                    if (entry.poseMode == 1 &&
                                        startLine.valid)
                                        // Keep both sliders synced
                                        // to the typed pose's
                                        // projection (next drag
                                        // snaps back onto the
                                        // slider pose).
                                        projectOntoStartLine(startLine, i,
                                            glm::dvec2(entry.xM, entry.yM),
                                            entry.startLineOffsetM,
                                            entry.startLineForwardM);
                                    liveMoveRosterSlot(i);
                                }
                                if (ImGui::Button("Use station pose values") &&
                                    world.HasFieldManifest())
                                {
                                    const std::string key =
                                        kRosterStationLabels[entry.stationIdx];
                                    auto it = world.GetFieldManifest()
                                        .allianceStations.find(key);
                                    if (it != world.GetFieldManifest().allianceStations.end() &&
                                        it->second.hasStartPose)
                                    {
                                        entry.xM = it->second.xM;
                                        entry.yM = it->second.yM;
                                        entry.headingDeg = it->second.headingDeg;
                                        if (entry.poseMode == 1 &&
                                            startLine.valid)
                                            projectOntoStartLine(startLine,
                                                i, glm::dvec2(entry.xM,
                                                              entry.yM),
                                                entry.startLineOffsetM,
                                                entry.startLineForwardM);
                                        liveMoveRosterSlot(i);
                                        entry.status = "Pose fields set from " +
                                            key + " station pose.";
                                    }
                                    else
                                    {
                                        entry.status = "No " + key +
                                            " start pose in the field pack.";
                                    }
                                }
                                if (ImGui::Button(i == 0 ? "Apply Pose" :
                                                  active ? "Apply / Rebuild"
                                                         : "Add Robot"))
                                {
                                    // Configuring match start:
                                    // collision off until Start/Reset.
                                    setRosterSetupMode(true);
                                    applyRosterSlot(i);
                                }
                                if (i != 0)
                                {
                                    ImGui::SameLine();
                                    ImGui::BeginDisabled(!active);
                                    if (ImGui::Button("Remove"))
                                    {
                                        world.RemoveRobotSlot(i);
                                        entry.status = "Removed.";
                                    }
                                    ImGui::EndDisabled();
                                }
                                for (const auto& w : warnings)
                                    ImGui::TextColored(
                                        ImVec4(1.0f, 0.45f, 0.25f, 1.0f),
                                        "Warning: %s", w.c_str());
                                if (!entry.status.empty())
                                    ImGui::TextWrapped("%s",
                                                       entry.status.c_str());
                            }
                        }
                        ImGui::PopID();
                    }
                    ImGui::EndTabItem();
                }

                if (ImGui::BeginTabItem("Practice / Match"))
                {
                    ImGui::Text("Field: %s (%s)", fieldStatus.c_str(),
                                loadedFieldPack.c_str());
                    {
                        static std::vector<std::string> s_cachedPacks;
                        static bool s_packsScanned = false;
                        if (!s_packsScanned)
                        {
                            for (auto root : {"FRCBananaSim/Resources",
                                              "Resources",
                                              "../FRCBananaSim/Resources",
                                              "../../FRCBananaSim/Resources"}) {
                                s_cachedPacks = FRCBananaSim::Field::ListFieldPacks(root);
                                if (!s_cachedPacks.empty()) break;
                            }
                            s_packsScanned = true;
                        }
                        const auto& packs = s_cachedPacks;
                        static int packIdx = 0;
                        for (size_t pi = 0; pi < packs.size(); ++pi)
                            if (packs[pi] == loadedFieldPack)
                                packIdx = (int)pi;
                        if (!packs.empty()) {
                            std::vector<const char*> names;
                            for (auto& n : packs) names.push_back(n.c_str());
                            ImGui::SetNextItemWidth(-1);
                            if (ImGui::Combo("##fieldpack", &packIdx,
                                             names.data(),
                                             (int)names.size()))
                                loadFieldPack(packs[packIdx]);
                        }
                    }

                    if (auto* matchCtl = world.GetMatchController()) {
                        const auto& fieldManifest = world.GetFieldManifest();
                        static int modeIdx = 0;
                        if (ImGui::RadioButton("Practice", &modeIdx, 0))
                            matchCtl->SetMode(FRCBananaSim::Field::Mode::Practice);
                        ImGui::SameLine();
                        if (ImGui::RadioButton("Match", &modeIdx, 1))
                            matchCtl->SetMode(FRCBananaSim::Field::Mode::Match);
                        if (modeIdx==1) {
                            if (!matchCtl->MatchRunning()) {
                                if (ImGui::Button("START MATCH",
                                        ImVec2(-1,36)))
                                {
                                    setRosterSetupMode(false);
                                    matchCtl->StartMatch();
                                }
                                ImGui::TextColored(ImVec4(1,0.8f,0.2f,1),
                                    "Match NOT started - clock, shifts "
                                    "and hub lights wait for Start.");
                            } else {
                                if (ImGui::Button("Stop Match"))
                                    matchCtl->StopMatch();
                                ImGui::SameLine();
                                if (ImGui::Button("Restart Match"))
                                {
                                    setRosterSetupMode(false);
                                    matchCtl->StartMatch();
                                }
                            }
                            const auto* seg=matchCtl->Scoring()
                                .SegmentAt(matchCtl->MatchElapsedS());
                            ImGui::TextColored(
                                matchCtl->MatchRunning()
                                    ?ImVec4(0.3f,1,0.3f,1)
                                    :ImVec4(1,0.8f,0.2f,1),
                                "%s  t=%.1fs  Phase: %s  Timeframe: %s",
                                matchCtl->MatchRunning()
                                    ?"MATCH RUNNING":"Match stopped",
                                matchCtl->MatchElapsedS(),
                                matchCtl->Phase().c_str(),
                                seg?seg->name.c_str():"(none)");
                        }
                        auto& pose = matchCtl->PracticePose();
                        ImGui::TextWrapped("Robot start: pick it here "
                            "for match/practice (field pack only "
                            "defines start zones/rules).");
                        for (const auto& [key, st] :
                             fieldManifest.allianceStations) {
                            if (!st.hasStartPose) continue;
                            std::string label = "Use " + key + " pose";
                            if (ImGui::Button(label.c_str())) {
                                pose.xM = st.xM; pose.yM = st.yM;
                                pose.headingDeg = st.headingDeg;
                            }
                            ImGui::SameLine();
                        }
                        ImGui::NewLine();
                        ImGui::InputDouble("X (m)", &pose.xM);
                        ImGui::InputDouble("Y (m)", &pose.yM);
                        ImGui::InputDouble("Heading (deg)", &pose.headingDeg);
                        {
                            FRCBananaSim::Field::RobotStartPose rp;
                            rp.alliance = pose.xM <
                                fieldManifest.fieldLengthM / 2
                                ? "Blue" : "Red";
                            rp.label = "Robot";
                            rp.centerM = {pose.xM, pose.yM};
                            rp.headingDeg = pose.headingDeg;
                            auto startWarnings =
                                FRCBananaSim::Field::CheckStartZones(
                                    fieldManifest, {rp});
                            bool enforce = modeIdx == 1;
                            for (const auto& w : startWarnings)
                                ImGui::TextColored(
                                    enforce ? ImVec4(1, 0.3f, 0.3f, 1)
                                            : ImVec4(1, 0.8f, 0.2f, 1),
                                    enforce
                                        ? "Start zone (enforced in "
                                          "Match): %s"
                                        : "Start warning: %s",
                                    w.c_str());
                            // Start zones are enforced in Match
                            // mode only; Practice just warns.
                            ImGui::BeginDisabled(
                                enforce && !startWarnings.empty());
                            if (ImGui::Button("Teleport"))
                                matchCtl->TeleportRobot();
                            ImGui::EndDisabled();
                        }
                        ImGui::SameLine();
                        if (ImGui::Button("Reset Field")) {
                            projectileTrajectoryHistory.clear();
                            shotRecords.clear();
                            matchCtl->ResetField();
                        }
                        ImGui::SameLine();
                        if (ImGui::Button("Clear Score")) matchCtl->ClearScore();
                        for (const auto& t : fieldManifest.pieceTypes) {
                            auto cfg = FRCBananaSim::Field::ResolvePieceConfig(t);
                            int placed = 0;
                            for (const auto& sp : fieldManifest.pieceSpawns)
                                if (sp.typeId == t.id) ++placed;
                            ImGui::Text("Piece %s: %s %.3f x %.3f x %.3f m, %.3f kg, "
                                        "friction %.2f, restitution %.2f, intended %d, placed %d",
                                cfg.name.c_str(), cfg.shape.c_str(),
                                cfg.sizeM.x, cfg.sizeM.y, cfg.sizeM.z, cfg.massKg,
                                cfg.friction, cfg.restitution,
                                cfg.intendedCount, placed);
                        }
                        for (const auto& w :
                             FRCBananaSim::Field::PieceCountMismatchWarnings(fieldManifest))
                            ImGui::TextColored(ImVec4(1, 0.8f, 0.2f, 1),
                                               "Count warning: %s", w.c_str());
                        ImGui::Text("Phase: %s  Blue %d  Red %d", matchCtl->Phase().c_str(),
                            matchCtl->Scoring().BlueScore(), matchCtl->Scoring().RedScore());
                        if (!matchCtl->TimingWarning().empty())
                            ImGui::TextColored(ImVec4(1,0.8f,0.2f,1), "%s",
                                matchCtl->TimingWarning().c_str());
                    }
                    ImGui::EndTabItem();
                }

                if (ImGui::BeginTabItem("VR & Quest"))
                {
                    FRCBananaSim::Renderer::UI::DrawVrControlTab(vrHudData, vrHudActions);
                    ImGui::EndTabItem();
                }

                ImGui::EndTabBar();
            }
            ImGui::End();
        }
        else if (drawFullTestStationWindow)
        {
            ImGui::End();
        }
        if (frameProf)
        {
            profStats.renderImGuiBuildNs += static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now() - imguiBuildStart).count());
        }

    });

    // Presentation (ImGui draw + buffer swap) runs in the untimed
    // post-render callback so swap/DWM queue wait is not counted as
    // CPU render time in the frame summary.
    engine.SetPostRenderCallback([&]()
    {
        const bool frameProf = FRCBananaSim::Telemetry::SliceProfiler::IsFrameEnabled();
        {
            FRCBananaSim::Telemetry::SliceProfiler::ScopedNs endScope(
                frameProf, FRCBananaSim::Telemetry::SliceProfiler::Mutable().presentEndFrameNs);
            renderer.EndFrame();
        }
        if (FRCBananaSim::Telemetry::TelemetryManager::Get().GetMode() == FRCBananaSim::Telemetry::TelemetryMode::Full
            && profilerWindow.IsOpen())
        {
            profilerWindow.Render(renderer.GetWindow());
        }
    });

    // 13. Run Main Engine Loop
    if (profileFrames)
    {
        FRCBananaSim::Telemetry::SliceProfiler::Reset();
        FRCBananaSim::Telemetry::SliceProfiler::SetFrameEnabled(true);
        FRCBananaSim::Telemetry::SliceProfiler::SetEnabled(true);
    }
    const auto interactiveWallStart = std::chrono::steady_clock::now();
    engine.Run();
    const double interactiveWallS = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - interactiveWallStart).count();
    if (profileFrames)
    {
        FRCBananaSim::Telemetry::SliceProfiler::PrintFrameReport(std::cout);
        FRCBananaSim::Telemetry::SliceProfiler::PrintSliceReport(std::cout, simTimeS, interactiveWallS);
        FRCBananaSim::Telemetry::SliceProfiler::SetFrameEnabled(false);
        FRCBananaSim::Telemetry::SliceProfiler::SetEnabled(false);
    }

    // 14. Clean Teardown
    vrHostServer.Stop();
    vrHudSurface.Shutdown();
    vrSession.Shutdown();
    if (profilerWindow.IsOpen())
    {
        profilerWindow.Close(renderer.GetWindow());
    }

    ballTrackers.clear();
    limelightHttp.Stop();
    limelightNt4.Stop();
    world.Shutdown();
    FRCBananaSim::Telemetry::TelemetryManager::Get().Shutdown();

    SIM_LOG_INFO("FRC Banana Simulator " << robotDisplayName << " Test Station shut down cleanly.");
    return 0;
}
