/**
 * @file RobotSession.h
 * @brief Shared robot-session orchestration for Main and the Playground.
 *
 * One implementation of: robot path selection (CLI/config/discovery, no
 * hardcoded robot identity), active-transport selection (shared memory wins
 * over the WebSocket fallback; the inactive transport is never polled or
 * sent outputs), the DriverStation enable/e-stop gate, the fixed plant
 * substep rate, field-ground creation, game-piece ball creation/registration,
 * and the per-step pipeline sequence. Main and Playground differ only in
 * presentation and in what they do when no transport is connected
 * (Main: disabled; Playground: manual controls). Demand freshness is
 * enforced here too: ownership/session changes, disconnects, and
 * WebSocket silence clear retained demands (see TransportSession).
 *
 * Header-only so both executables share it without build-file changes.
 */

#pragma once

#include <Jolt/Jolt.h>

#include "Bridge/HALSimWebSocketServer.h"
#include "Bridge/SharedMemoryBridge.h"
#include "Control/SimControlBoundary.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/HierarchyComponent.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Field/FieldSchema.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Renderer/Components/MeshComponent.h"
#include "Robot/RobotAssembler.h"

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace FRCBananaSim::Session
{
    // ------------------------------------------------------------------
    // Fixed plant rate (transport-independent).
    //
    // The outer engine/render loop runs at 200 Hz; the robot plant always
    // substeps at 1 kHz (5 substeps per outer step), whether robot code is
    // connected over shared memory, over the WebSocket fallback, driven by
    // Playground manual controls, or not connected at all. 1 kHz is the
    // rate the shared-memory path was validated at (steer spread fell from
    // ~1.23 deg at 200 Hz plant to ~0.60 deg at 1 kHz before the CANcoder
    // quantization fix); running the plant slower for other transports made
    // the same robot code behave differently per transport, which is the
    // bug this constant removes. Do not make this depend on transport.
    // ------------------------------------------------------------------
    inline constexpr double kOuterStepHz = 200.0;
    inline constexpr double kPlantStepHz = 1000.0;
    inline constexpr int kPlantSubstepsPerOuterStep =
        static_cast<int>(kPlantStepHz / kOuterStepHz); // 5
    inline constexpr double kPlantStepDt = 1.0 / kPlantStepHz;

    // Field carpet shared by Main and Playground robot scenes.
    inline constexpr float kFieldFriction = 0.85f;
    inline constexpr float kFieldRestitution = 0.05f;

    // ------------------------------------------------------------------
    // Robot selection
    // ------------------------------------------------------------------
    struct RobotPaths
    {
        std::string manifestPath;
        std::string sidecarPath;
        std::string materialsPath;
        std::string displayName; ///< Robot directory name, for UI/log labels.
    };

    struct RobotSelection
    {
        bool ok = false;
        bool helpRequested = false;
        RobotPaths paths;
        std::string error;
    };

    inline const char* RobotSelectionUsage()
    {
        return
            "Robot selection:\n"
            "  --robot <name|dir>   Robot under Resources/Robots/<name>, a robot\n"
            "                       directory, or a manifest.json path.\n"
            "  --manifest <path>    Explicit manifest.json (sidecar defaults to\n"
            "                       sidecar.json beside it).\n"
            "  --sidecar <path>     Explicit sidecar.json.\n"
            "  --materials <path>   Explicit materials.json.\n"
            "  --help               Show this text.\n"
            "Without flags: $BANANASIM_ROBOT, then robot= in banana_sim.cfg\n"
            "(working directory or Resources/), then the single complete robot\n"
            "under Resources/Robots/. If several complete robots exist, one of\n"
            "the selections above is required; no robot identity is hardcoded.\n";
    }

    namespace Detail
    {
        inline std::string Trim(const std::string& text)
        {
            const size_t first = text.find_first_not_of(" \t\r\n\"'");
            if (first == std::string::npos) return "";
            const size_t last = text.find_last_not_of(" \t\r\n\"'");
            return text.substr(first, last - first + 1);
        }

        // Locate the Resources directory relative to the working directory,
        // covering repo-root, build-dir, and installed layouts.
        inline std::filesystem::path FindResourcesDir()
        {
            namespace fs = std::filesystem;
            const std::vector<std::string> prefixes = {
                "", "../", "../../", "../../../", "../../../../"
            };
            for (const auto& prefix : prefixes)
            {
                for (const char* rel : { "FRCBananaSim/Resources", "Resources" })
                {
                    fs::path candidate = fs::path(prefix) / rel;
                    std::error_code ec;
                    if (fs::is_directory(candidate / "Robots", ec))
                        return candidate;
                }
            }
            return {};
        }

        inline bool IsCompleteRobotDir(const std::filesystem::path& dir)
        {
            std::error_code ec;
            return std::filesystem::is_regular_file(dir / "manifest.json", ec) &&
                   std::filesystem::is_regular_file(dir / "sidecar.json", ec);
        }

        inline std::string GetEnvVar(const char* name)
        {
#ifdef _WIN32
            char* buf = nullptr;
            size_t len = 0;
            if (_dupenv_s(&buf, &len, name) == 0 && buf != nullptr)
            {
                std::string value(buf);
                std::free(buf);
                return value;
            }
            return {};
#else
            if (const char* env = std::getenv(name))
                return env;
            return {};
#endif
        }

        inline std::string ConfigRobotValue(const std::filesystem::path& resourcesDir)
        {
            namespace fs = std::filesystem;
            std::vector<fs::path> candidates = { fs::path("banana_sim.cfg") };
            if (!resourcesDir.empty())
            {
                candidates.push_back(resourcesDir / "banana_sim.cfg");
                candidates.push_back(resourcesDir.parent_path() / "banana_sim.cfg");
            }
            for (const auto& candidate : candidates)
            {
                std::ifstream in(candidate);
                if (!in) continue;
                std::string line;
                while (std::getline(in, line))
                {
                    const std::string trimmed = Trim(line);
                    if (trimmed.rfind("robot", 0) != 0) continue;
                    const size_t eq = trimmed.find('=');
                    if (eq == std::string::npos) continue;
                    if (Trim(trimmed.substr(0, eq)) == "robot")
                        return Trim(trimmed.substr(eq + 1));
                }
            }
            return "";
        }

        inline RobotPaths PathsForRobotDir(const std::filesystem::path& dir,
            const std::filesystem::path& resourcesDir,
            const std::string& materialsOverride)
        {
            namespace fs = std::filesystem;
            RobotPaths paths;
            paths.manifestPath = (dir / "manifest.json").string();
            paths.sidecarPath = (dir / "sidecar.json").string();
            paths.displayName = dir.filename().string();
            if (!materialsOverride.empty())
            {
                paths.materialsPath = materialsOverride;
            }
            else if (fs::is_regular_file(dir / "materials.json"))
            {
                paths.materialsPath = (dir / "materials.json").string();
            }
            else if (!resourcesDir.empty() &&
                     fs::is_regular_file(resourcesDir / "Config" / "materials.json"))
            {
                paths.materialsPath =
                    (resourcesDir / "Config" / "materials.json").string();
            }
            return paths;
        }
    } // namespace Detail

    /**
     * @brief Resolve which robot to load from CLI args / env / config /
     * discovery. Never guesses a robot identity: with several complete
     * robots and no selection, returns an error listing the choices.
     */
    inline RobotSelection ResolveRobotSelection(int argc, char* argv[])
    {
        namespace fs = std::filesystem;
        RobotSelection result;
        std::string robotArg, manifestArg, sidecarArg, materialsArg;

        for (int i = 1; i < argc; ++i)
        {
            const std::string arg = argv[i] ? argv[i] : "";
            auto takeValue = [&](std::string& out) -> bool
            {
                if (i + 1 >= argc)
                {
                    result.error = "Missing value for " + arg + "\n" +
                        RobotSelectionUsage();
                    return false;
                }
                out = argv[++i];
                return true;
            };
            if (arg == "--help" || arg == "-h") result.helpRequested = true;
            else if (arg == "--robot") { if (!takeValue(robotArg)) return result; }
            else if (arg == "--manifest") { if (!takeValue(manifestArg)) return result; }
            else if (arg == "--sidecar") { if (!takeValue(sidecarArg)) return result; }
            else if (arg == "--materials") { if (!takeValue(materialsArg)) return result; }
            else if (arg.rfind("--robot=", 0) == 0) robotArg = arg.substr(8);
            else if (arg.rfind("--manifest=", 0) == 0) manifestArg = arg.substr(11);
            else if (arg.rfind("--sidecar=", 0) == 0) sidecarArg = arg.substr(10);
            else if (arg.rfind("--materials=", 0) == 0) materialsArg = arg.substr(12);
            else
            {
                result.error = "Unknown argument: " + arg + "\n" +
                    RobotSelectionUsage();
                return result;
            }
        }
        if (result.helpRequested) { result.ok = true; return result; }

        const fs::path resourcesDir = Detail::FindResourcesDir();

        // Explicit manifest wins; sidecar/materials default beside it.
        if (!manifestArg.empty())
        {
            const fs::path manifest(manifestArg);
            result.paths = Detail::PathsForRobotDir(
                manifest.parent_path(), resourcesDir, materialsArg);
            result.paths.manifestPath = manifestArg;
            if (!sidecarArg.empty()) result.paths.sidecarPath = sidecarArg;
            result.ok = true;
            return result;
        }

        std::string selection = robotArg;
        if (selection.empty())
            selection = Detail::Trim(Detail::GetEnvVar("BANANASIM_ROBOT"));
        if (selection.empty())
            selection = Detail::ConfigRobotValue(resourcesDir);

        if (!selection.empty())
        {
            const fs::path asPath(selection);
            fs::path dir;
            std::error_code ec;
            if (fs::is_regular_file(asPath, ec))
                dir = asPath.parent_path();
            else if (fs::is_directory(asPath, ec))
                dir = asPath;
            else if (!resourcesDir.empty() &&
                     fs::is_directory(resourcesDir / "Robots" / selection, ec))
                dir = resourcesDir / "Robots" / selection;
            else
            {
                result.error = "Robot not found: " + selection +
                    " (expected a name under Resources/Robots/, a robot "
                    "directory, or a manifest.json path)\n" +
                    RobotSelectionUsage();
                return result;
            }
            result.paths = Detail::PathsForRobotDir(dir, resourcesDir, materialsArg);
            if (!sidecarArg.empty()) result.paths.sidecarPath = sidecarArg;
            result.ok = true;
            return result;
        }

        // Discovery: exactly one complete robot, else require a selection.
        std::vector<fs::path> complete;
        if (!resourcesDir.empty())
        {
            std::error_code ec;
            for (const auto& entry :
                 fs::directory_iterator(resourcesDir / "Robots", ec))
            {
                if (entry.is_directory(ec) &&
                    Detail::IsCompleteRobotDir(entry.path()))
                    complete.push_back(entry.path());
            }
        }
        std::sort(complete.begin(), complete.end());
        if (complete.size() == 1)
        {
            result.paths = Detail::PathsForRobotDir(
                complete[0], resourcesDir, materialsArg);
            if (!sidecarArg.empty()) result.paths.sidecarPath = sidecarArg;
            result.ok = true;
            return result;
        }
        if (complete.empty())
        {
            result.error =
                "No complete robot (manifest.json + sidecar.json) found under "
                "Resources/Robots/.\n" + std::string(RobotSelectionUsage());
            return result;
        }
        result.error = "Several robots found; select one with --robot <name> "
                       "or robot= in banana_sim.cfg:";
        for (const auto& dir : complete)
            result.error += "\n  " + dir.filename().string();
        result.error += "\n";
        result.error += RobotSelectionUsage();
        return result;
    }

    // ------------------------------------------------------------------
    // Active transport: shared memory owns the session when connected.
    // The WebSocket fallback is neither polled nor sent outputs while
    // shared memory is active, so two robot-code processes (or a stale
    // WebSocket client) can never fight over inputs/outputs.
    // ------------------------------------------------------------------
    enum class ActiveTransport { None, SharedMemory, WebSocket };

    struct TransportState
    {
        ActiveTransport active = ActiveTransport::None;
        bool robotEnabled = false;  ///< DS enabled and not e-stopped.
        bool autonomous = false;
        bool testMode = false;
        bool eStopped = false;
        bool stale = false;         ///< Connected but silent past the watchdog.
        uint64_t epoch = 0;         ///< Session epoch demands belong to.
        bool Connected() const { return active != ActiveTransport::None; }
    };

    /**
     * @brief Caller-owned freshness/ownership tracking for one
     * SimInputs stream. PollTransports compares the active transport
     * and each bridge's session epoch against this on every poll;
     * any change (transport switch, disconnect, reconnect, watchdog
     * expiry) clears retained demands before fresh commands apply,
     * so stale motor demands can never survive into a new session.
     * One TransportSession per SimInputs owner (Main, Playground,
     * calibration simulated robot).
     */
    struct TransportSession
    {
        ActiveTransport lastActive = ActiveTransport::None;
        uint64_t lastWebSocketEpoch = 0;
        uint64_t lastSharedEpoch = 0;
        uint64_t epoch = 0;
        bool initialized = false;
    };

    /**
     * @brief Poll the active transport into inputs, enforcing demand
     * freshness. When neither transport is connected, demands are
     * cleared on every poll and the caller applies its fallback
     * afterwards (Main: disabled; Playground: manual controls, which
     * then own exactly the slots they write). A connected-but-silent
     * WebSocket client past its packet-age watchdog is reported
     * stale with demands cleared and the robot disabled, rather than
     * holding its last commands forever.
     */
    inline TransportState PollTransports(
        TransportSession& session,
        Bridge::SharedMemoryBridge& sharedBridge,
        Bridge::HALSimWebSocketServer* wsServer,
        Control::SimInputs& inputs)
    {
        TransportState state;
        const bool sharedConnected = sharedBridge.IsClientConnected();
        const bool wsConnected = wsServer ? wsServer->IsClientConnected() : false;
        state.active = sharedConnected ? ActiveTransport::SharedMemory
            : wsConnected ? ActiveTransport::WebSocket
            : ActiveTransport::None;

        const uint64_t wsEpoch = wsServer ? wsServer->SessionEpoch() : 0;
        const uint64_t sharedEpoch = sharedBridge.SessionEpoch();
        const bool sessionChanged = !session.initialized ||
            state.active != session.lastActive ||
            (state.active == ActiveTransport::WebSocket &&
                wsEpoch != session.lastWebSocketEpoch) ||
            (state.active == ActiveTransport::SharedMemory &&
                sharedEpoch != session.lastSharedEpoch);
        if (sessionChanged)
        {
            Control::ClearMotorDemands(inputs);
            ++session.epoch;
        }
        session.initialized = true;
        session.lastActive = state.active;
        session.lastWebSocketEpoch = wsEpoch;
        session.lastSharedEpoch = sharedEpoch;
        state.epoch = session.epoch;

        if (state.active == ActiveTransport::SharedMemory)
        {
            sharedBridge.UpdateInputs(inputs);
            state.eStopped = sharedBridge.EStopped();
            state.robotEnabled = sharedBridge.DriverStationEnabled() &&
                !state.eStopped;
            state.autonomous = sharedBridge.Autonomous();
            state.testMode = sharedBridge.TestMode();
        }
        else if (state.active == ActiveTransport::WebSocket && wsServer)
        {
            wsServer->UpdateInputs(inputs);
            state.stale = wsServer->IsInputStale();
            state.eStopped = wsServer->IsEStopped();
            // No DriverStation packet yet means disabled; never force enabled.
            state.robotEnabled = !state.stale &&
                wsServer->HasReceivedDriverStationState() &&
                wsServer->IsDriverStationEnabled() && !state.eStopped;
            state.autonomous = wsServer->IsAutonomous();
            state.testMode = wsServer->IsTestMode();
            if (state.stale)
                Control::ClearMotorDemands(inputs);
        }
        else
        {
            // No owner: nothing may keep driving. Caller fallback
            // (Playground manual) reapplies after this poll.
            Control::ClearMotorDemands(inputs);
        }
        if (state.Connected())
        {
            inputs.robotEnabled = state.robotEnabled;
            inputs.isAutonomous = state.autonomous;
        }
        return state;
    }

    inline TransportState PollTransports(
        TransportSession& session,
        Bridge::SharedMemoryBridge& sharedBridge,
        Bridge::HALSimWebSocketServer& wsServer,
        Control::SimInputs& inputs)
    {
        return PollTransports(session, sharedBridge, &wsServer, inputs);
    }

    inline void SendTransportOutputs(const TransportState& state,
        Bridge::SharedMemoryBridge& sharedBridge,
        Bridge::HALSimWebSocketServer* wsServer,
        const Control::SimOutputs& outputs)
    {
        if (state.active == ActiveTransport::SharedMemory)
            sharedBridge.SendOutputs(outputs);
        else if (state.active == ActiveTransport::WebSocket && wsServer)
            wsServer->SendOutputs(outputs);
    }

    inline void SendTransportOutputs(const TransportState& state,
        Bridge::SharedMemoryBridge& sharedBridge,
        Bridge::HALSimWebSocketServer& wsServer,
        const Control::SimOutputs& outputs)
    {
        SendTransportOutputs(state, sharedBridge, &wsServer, outputs);
    }

    /**
     * @brief DriverStation enable gate on a working copy: disabled (or
     * e-stopped, already folded into robotEnabled) zeroes every motor
     * demand and deactivates PWM servos.
     */
    inline Control::SimInputs ApplyEnableGate(const Control::SimInputs& inputs)
    {
        Control::SimInputs effective = inputs;
        for (size_t s = 0; s < Control::MAX_MOTOR_SLOTS; ++s)
        {
            if (!effective.robotEnabled ||
                effective.motorCommands[s].mode ==
                    Control::MotorControlMode::Disabled)
            {
                effective.motorCommands[s].mode =
                    Control::MotorControlMode::Disabled;
                effective.motorCommands[s].demand = 0.0;
            }
        }
        if (!effective.robotEnabled)
        {
            for (size_t c = 0; c < Control::MAX_PWM_CHANNELS; ++c)
                effective.pwmCommands[c].isServo = false;
        }
        return effective;
    }

    /**
     * @brief One plant step: sim-side closed-loop controllers, input
     * application, the assembled pipeline, an optional caller hook
     * (visual sync / ball tracking), then output assembly.
     */
    template <typename MidStepHook>
    inline void StepRobotSession(Robot::AssembledRobot& robot,
        Core::ECS::Core::Scene& scene,
        Control::SimInputs& effectiveInputs,
        Control::SimOutputs& outputs,
        double dt,
        MidStepHook&& midStepHook)
    {
        if (robot.dispatcher)
            robot.dispatcher->StepClosedLoopControllers(
                effectiveInputs, outputs, dt);
        Robot::RobotAssembler::ApplyInputs(robot, effectiveInputs, scene);
        Robot::RobotAssembler::StepPipeline(robot, dt);
        midStepHook();
        Robot::RobotAssembler::AssembleOutputs(robot, outputs);
    }

    inline void StepRobotSession(Robot::AssembledRobot& robot,
        Core::ECS::Core::Scene& scene,
        Control::SimInputs& effectiveInputs,
        Control::SimOutputs& outputs,
        double dt)
    {
        StepRobotSession(robot, scene, effectiveInputs, outputs, dt, [] {});
    }

    // ------------------------------------------------------------------
    // Shared field ground and game-piece ball creation.
    // ------------------------------------------------------------------
    inline void AttachTransforms(Core::ECS::Core::Scene& scene,
        Core::ECS::Core::Entity entity, const glm::vec3& pos,
        const glm::vec3& scale,
        const glm::quat& rot = glm::quat(1.0f, 0.0f, 0.0f, 0.0f))
    {
        using namespace Core::ECS::Components;
        TransformComponent transform;
        transform.position = pos;
        transform.scale = scale;
        transform.rotation = rot;
        scene.AddComponent(entity, transform);

        WorldTransformComponent worldTransform;
        worldTransform.worldPosition = pos;
        worldTransform.worldScale = scale;
        worldTransform.worldRotation = rot;
        scene.AddComponent(entity, worldTransform);
    }

    /**
     * @brief Static field carpet with its top surface at y = 0. Extent and
     * color are presentation choices per executable; friction/restitution
     * are the shared carpet values above.
     */
    inline Core::ECS::Core::Entity CreateFieldGround(
        Core::ECS::Core::Scene& scene, const glm::vec3& centerXZ,
        const glm::vec2& sizeXZ, const glm::vec3& color,
        bool attachVisuals = true)
    {
        using namespace Physics::Components;
        auto ground = scene.CreateEntity();
        AttachTransforms(scene, ground,
            glm::vec3(centerXZ.x, -0.05f, centerXZ.z),
            glm::vec3(sizeXZ.x, 0.10f, sizeXZ.y));

        if (attachVisuals)
        {
            Renderer::Components::MeshComponent mesh;
            mesh.shape = Renderer::Components::PrimitiveShape::Plane;
            mesh.color = color;
            scene.AddComponent(ground, mesh);
        }

        RigidBodyComponent rb;
        rb.motionType = BodyMotionType::Static;
        rb.friction = kFieldFriction;
        rb.restitution = kFieldRestitution;
        scene.AddComponent(ground, rb);

        ColliderComponent col;
        col.shape = ColliderShape::Box;
        col.boxHalfExtents = glm::vec3(sizeXZ.x * 0.5f, 0.05f, sizeXZ.y * 0.5f);
        col.isGround = true;
        scene.AddComponent(ground, col);
        return ground;
    }

    // Game-piece spawn parameters. Defaults are the legacy 6-inch
    // ball; field-pack pieces fill every field from the pack's
    // PieceType (shape/size XYZ/color included, not diameter only).
    // sizeM is NWU full size (x=length, y=width, z=up); a zero
    // component falls back to diameterM (old packs).
    struct BallParams
    {
        float diameterM = 6.0f * 0.0254f;
        float massKg = 0.250f;
        float friction = 0.85f;
        float restitution = 0.35f;
        double complianceK = 45000.0;
        std::string shape = "Sphere"; // Sphere|Box|Cylinder|Capsule|Cone|Torus
        glm::vec3 sizeM{0.0f, 0.0f, 0.0f};
        glm::vec3 colorRgb{1.00f, 0.50f, 0.05f};
        std::string name = "Ball6Inch";
        bool spawnAsleep = false;
        float gravityFactor = 1.0f;
        bool aerodynamicsEnabled = true;
        glm::quat initialRotation{ 1.0f, 0.0f, 0.0f, 0.0f };
        glm::vec3 initialAngularVelocity{ 0.0f, 0.0f, 0.0f };
        double dragCoefficientCd = 0.47;
        double liftSlopeClAlpha = 0.12;
        double innerRadiusM = 0.0; ///< Optional inner radius for Torus/Ring pieces (m)
        // Compound piece primitives (cone/indented prism); empty
        // = single primitive from shape/size above.
        std::vector<Field::PieceSubShape> subShapes;
    };

    inline BallParams BallParamsFromPieceType(const Field::PieceType& pt)
    {
        BallParams p;
        p.name = pt.name.empty() ? pt.id : pt.name;
        p.shape = pt.shape.empty() ? "Sphere" : pt.shape;
        p.diameterM = static_cast<float>(pt.diameterM > 0.0 ? pt.diameterM : 0.15);
        p.sizeM = glm::vec3(pt.EffectiveSizeM());
        p.massKg = static_cast<float>(pt.massKg > 0.0 ? pt.massKg : 0.22);
        p.friction = static_cast<float>(pt.friction);
        p.restitution = static_cast<float>(pt.restitution);
        p.complianceK = pt.complianceK > 0.0 ? pt.complianceK : 45000.0;
        p.colorRgb = glm::vec3(pt.colorRgb);
        p.subShapes = pt.subShapes;
        return p;
    }

    /**
     * @brief Create a game-piece entity (ball, box, cylinder, capsule, cone, torus, or compound sub-shapes)
     * and register it with the robot's physics system (external entity), so roller contact, flight, and
     * Jolt stepping see it in both executables. Callers keep their own tracking around the returned entity.
     */
    inline Core::ECS::Core::Entity SpawnGamePieceBall(
        Core::ECS::Core::Scene& scene, Robot::AssembledRobot& robot,
        const glm::vec3& pos, const glm::vec3& velocity,
        const BallParams& params = BallParams{},
        bool attachVisuals = true)
    {
        using namespace Physics::Components;
        // Resolved NWU size; engine scale is (width, up, length).
        glm::vec3 sizeNwu{
            params.sizeM.x > 0 ? params.sizeM.x : params.diameterM,
            params.sizeM.y > 0 ? params.sizeM.y : params.diameterM,
            params.sizeM.z > 0 ? params.sizeM.z : params.diameterM};
        const float radiusM = 0.5f * std::max(sizeNwu.x, sizeNwu.y);
        const bool hasSubShapes = !params.subShapes.empty();
        auto ball = scene.CreateEntity();
        AttachTransforms(scene, ball, pos,
                         hasSubShapes ? glm::vec3(1.0f) : glm::vec3(sizeNwu.y, sizeNwu.z, sizeNwu.x),
                         params.initialRotation);

        auto toPrimitiveShape = [](const std::string& shapeName)
        {
            if (shapeName == "Box" || shapeName == "Wedge") return Renderer::Components::PrimitiveShape::Cube;
            if (shapeName == "Cylinder" || shapeName == "Capsule") return Renderer::Components::PrimitiveShape::Cylinder;
            if (shapeName == "Cone" || shapeName == "Frustum") return Renderer::Components::PrimitiveShape::Cone;
            if (shapeName == "Torus") return Renderer::Components::PrimitiveShape::Torus;
            return Renderer::Components::PrimitiveShape::Sphere;
        };

        if (attachVisuals && !hasSubShapes)
        {
            Renderer::Components::MeshComponent mesh;
            mesh.shape = toPrimitiveShape(params.shape);
            mesh.color = params.colorRgb;
            scene.AddComponent(ball, mesh);
        }

        RigidBodyComponent rb;
        rb.motionType = BodyMotionType::Dynamic;
        rb.mass = params.massKg;
        rb.gravityFactor = params.gravityFactor;
        rb.linearDamping = 0.01f;
        rb.angularDamping = 0.30f;
        rb.friction = std::min(params.friction, kFieldFriction);
        rb.restitution = params.restitution;
        // Pieces must sleep: a full field is 456 balls, and
        // 456 permanently-awake bodies at 1 kHz both explode
        // from contact jitter and eat the whole frame.
        rb.allowSleeping = true;
        rb.spawnAsleep = params.spawnAsleep;
        rb.useCCD = (glm::dot(velocity, velocity) > 2.25f);
        rb.linearVelocity = velocity;
        rb.angularVelocity = params.initialAngularVelocity;
        scene.AddComponent(ball, rb);

        ColliderComponent col;
        if (params.shape == "Box") {
            col.shape = ColliderShape::Box;
            col.boxHalfExtents = glm::vec3(sizeNwu.y, sizeNwu.z, sizeNwu.x) * 0.5f;
        } else if (params.shape == "Cylinder" || params.shape == "Capsule") {
            col.shape = params.shape == "Capsule" ? ColliderShape::Capsule
                                                  : ColliderShape::Cylinder;
            col.radius = radiusM;
            col.halfHeight = std::max(0.001f, sizeNwu.z * 0.5f -
                (params.shape == "Capsule" ? radiusM : 0.0f));
        } else if (params.shape == "Cone") {
            col.shape = ColliderShape::ConvexHull;
            const float hh = std::max(0.001f, sizeNwu.z * 0.5f);
            for (int k = 0; k < 10; ++k) {
                const float a = k * 0.62831853f;
                col.hullPoints.push_back({ radiusM * std::cos(a), -hh, radiusM * std::sin(a) });
                col.hullPoints.push_back({ 0.002f * std::cos(a),  hh, 0.002f * std::sin(a) });
            }
        } else if (params.shape == "Torus" && !hasSubShapes) {
            // Annular 12-segment compound ring preserving inner hole & outer diameter
            const float outerR = std::max(0.02f, radiusM);
            const float innerR = (params.innerRadiusM > 0.0 && params.innerRadiusM < outerR * 0.92)
                ? static_cast<float>(params.innerRadiusM)
                : outerR * 0.68f;
            const float midR = 0.5f * (outerR + innerR);
            const float radialHalf = std::max(0.004f, 0.5f * (outerR - innerR));
            const float halfThick = std::max(0.004f, sizeNwu.z * 0.5f);
            constexpr int kRingSegs = 12;
            const float chordHalf = midR * std::tan(3.14159265f / static_cast<float>(kRingSegs)) * 1.05f;
            for (int s = 0; s < kRingSegs; ++s) {
                const float theta = (2.0f * 3.14159265f * static_cast<float>(s)) / static_cast<float>(kRingSegs);
                ColliderPrimitive prim;
                prim.shape = ColliderShape::Box;
                prim.boxHalfExtents = glm::vec3(radialHalf, halfThick, chordHalf);
                prim.localOffset = glm::vec3(midR * std::cos(theta), 0.0f, midR * std::sin(theta));
                prim.localRotation = glm::angleAxis(-theta, glm::vec3(0.0f, 1.0f, 0.0f));
                if (s == 0) {
                    col.shape = prim.shape;
                    col.boxHalfExtents = prim.boxHalfExtents;
                    col.localOffset = prim.localOffset;
                    col.localRotation = prim.localRotation;
                } else {
                    col.subColliders.push_back(prim);
                }
            }
        } else {
            col.shape = ColliderShape::Sphere;
            col.radius = 0.5f * sizeNwu.z;
        }
        if (hasSubShapes) {
            // Compound body: first sub-shape is primary, rest are
            // sub-colliders; gripper contact sees the real indents.
            if (attachVisuals) {
                scene.AddComponent(ball, Core::ECS::Components::HierarchyComponent{});
            }
            bool first = true;
            for (const auto& sub : params.subShapes) {
                ColliderPrimitive prim;
                glm::vec3 off((float)sub.offsetM.y, (float)sub.offsetM.z,
                              (float)sub.offsetM.x); // NWU -> engine
                prim.localOffset = off;
                prim.localRotation = glm::angleAxis(
                    glm::radians((float)sub.yawDeg), glm::vec3(0,1,0));
                glm::vec3 sz((float)sub.sizeM.y, (float)sub.sizeM.z,
                             (float)sub.sizeM.x);
                if (sub.shape == "Sphere") {
                    prim.shape = ColliderShape::Sphere;
                    prim.radius = (float)sub.radiusM;
                } else if (sub.shape == "Cylinder") {
                    prim.shape = ColliderShape::Cylinder;
                    prim.radius = (float)sub.radiusM;
                    prim.halfHeight = std::max(0.001f, sz.y * 0.5f);
                } else if (sub.shape == "Cone" || sub.shape == "Frustum" ||
                           sub.shape == "Wedge") {
                    prim.shape = ColliderShape::ConvexHull;
                    if (sub.shape == "Wedge") {
                        float hx=sz.z/2, hy=sz.x/2, hz=sz.y/2;
                        prim.hullPoints = {
                            {-hy,-hz,-hx},{-hy,-hz,hx},{hy,-hz,hx},
                            {hy,-hz,-hx},{-hy,hz,hx},{hy,hz,hx}};
                    } else {
                        float rB=(float)sub.radiusM;
                        float rT=sub.shape=="Cone" ? 0.001f
                                                   : (float)sub.topRadiusM;
                        float hh=sz.y/2;
                        for (int k=0;k<8;++k) {
                            float a=k*0.785398f;
                            prim.hullPoints.push_back(
                                {rB*std::cos(a),-hh,rB*std::sin(a)});
                            prim.hullPoints.push_back(
                                {rT*std::cos(a),hh,rT*std::sin(a)});
                        }
                    }
                } else {
                    prim.shape = ColliderShape::Box;
                    prim.boxHalfExtents = sz * 0.5f;
                }
                if (first) {
                    col.shape = prim.shape;
                    col.boxHalfExtents = prim.boxHalfExtents;
                    col.radius = prim.radius;
                    col.halfHeight = prim.halfHeight;
                    col.hullPoints = prim.hullPoints;
                    col.localOffset = prim.localOffset;
                    col.localRotation = prim.localRotation;
                    first = false;
                } else {
                    col.subColliders.push_back(prim);
                }
                if (attachVisuals) {
                    auto child = scene.CreateEntity();
                    glm::vec3 visScale = sz;
                    if (sub.shape == "Sphere") {
                        visScale = glm::vec3(static_cast<float>(sub.radiusM) * 2.0f);
                    } else if (sub.shape == "Cylinder" || sub.shape == "Cone" || sub.shape == "Frustum") {
                        const float rVis = static_cast<float>(std::max(sub.radiusM, sub.topRadiusM));
                        visScale = glm::vec3(rVis * 2.0f, std::max(0.002f, sz.y), rVis * 2.0f);
                    }
                    AttachTransforms(scene, child, off, visScale, prim.localRotation);
                    Core::ECS::Components::HierarchyComponent childHc;
                    childHc.parent = ball;
                    scene.AddComponent(child, childHc);
                    if (auto* parentHc = scene.GetComponent<Core::ECS::Components::HierarchyComponent>(ball)) {
                        parentHc->children.push_back(child);
                    }
                    Renderer::Components::MeshComponent subMesh;
                    subMesh.shape = toPrimitiveShape(sub.shape);
                    subMesh.color = params.colorRgb;
                    scene.AddComponent(child, subMesh);
                }
            }
        }
        scene.AddComponent(ball, col);

        Interaction::Components::GamePieceComponent gp;
        gp.state = Interaction::Components::GamePieceState::Free;
        gp.aerodynamicsEnabled = params.aerodynamicsEnabled;
        gp.spec.name = params.name;
        gp.spec.outerRadiusM = static_cast<double>(radiusM);
        gp.spec.innerRadiusM = (params.shape == "Torus") ? params.innerRadiusM : 0.0;
        gp.spec.thicknessM = static_cast<double>(sizeNwu.z);
        gp.spec.massKg = static_cast<double>(params.massKg);
        gp.spec.crossSectionalAreaM2 = 3.141592653589793 *
            static_cast<double>(radiusM) * static_cast<double>(radiusM);
        gp.spec.dragCoefficientCd = params.dragCoefficientCd;
        gp.spec.liftSlopeClAlpha = params.liftSlopeClAlpha;
        gp.spec.complianceK = params.complianceK;
        gp.spec.restitutionE = static_cast<double>(params.restitution);
        gp.spec.surfaceFriction = static_cast<double>(params.friction);
        scene.AddComponent(ball, gp);

        if (robot.physicsSystem)
            robot.physicsSystem->RegisterExternalEntities({ ball });
        return ball;
    }
}
