/**
 * @file HeadlessRunnerMain.cpp
 * @brief Standalone headless CLI runner for reproducing physics/control scenarios
 *        against any robot and field pack without requiring an OpenGL window.
 */

#include "Core/SimulationWorld.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Control/SimControlBoundary.h"
#include "Field/FieldLoader.h"
#include "Field/FieldSchema.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Robot/DeviceSlotMap.h"
#include "Robot/LinkFrame.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Drivetrain/Components/SwerveChassisComponent.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Playground/RobotSession.h"
#include "Vision/LimelightNT4Bridge.h"
#include "Vision/LimelightProfileStore.h"
#include "Vision/VisionSystem.h"
#include "Headless/HeadlessEnvironment.h"
#include "Bridge/SharedMemoryProtocol.h"
#include "Telemetry/SliceProfileStats.h"
#include "Robot/Sensors/Components/IMUComponent.h"
#include "Robot/Sensors/Components/EncoderComponent.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyLockInterface.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/Shape/CompoundShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <thread>
#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#endif
#include <iostream>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace
{
    using namespace FRCBananaSim;

    constexpr double kPi = 3.14159265358979323846;

    double WrapAngleRad(double a)
    {
        while (a > kPi)  a -= 2.0 * kPi;
        while (a < -kPi) a += 2.0 * kPi;
        return a;
    }

    double ShortestAngleDiffRad(double target, double current)
    {
        return WrapAngleRad(target - current);
    }

    struct RunnerOptions
    {
        std::string fieldArg = "Block_Field";
        std::string scenario = "all";
        double durationS = 3.0;
        double driveVoltage = 8.0;
        double ballSpeedLimitMps = 8.0;
        bool allowAnalyticalVisionHeadless = false;
        bool limelightExplicit = false;
        bool scenarioExplicit = false;
        Headless::EnvironmentOptions env;
        bool verbose = false;
        bool profileSlices = false;
        bool syntheticLockstep = false;
        bool enableWebSocket = false;
        int extraBalls = 0;
        int joltThreads = -1;
        int inprocessWorkers = 4;
        bool inprocessUncapped = false;
        Physics::BallPhysicsMode ballMode = Physics::BallPhysicsMode::JoltLevel1;
        bool ballModeExplicit = false;
        bool helpRequested = false;
        std::vector<char*> robotArgv;
    };

    void PrintUsage(const char* exeName)
    {
        std::cout
            << "Usage: " << (exeName ? exeName : "FRCBananaSimHeadless") << " [options]\n\n"
            << Session::RobotSelectionUsage() << "\n"
            << "Headless runner options:\n"
            << "  --field <name|path>      Field pack name or field.json (default: Block_Field, 'none' to skip)\n"
            << "  --scenario <name>        Scenario: all | drive-into-balls | field-centric | intake-drive | funnel-trace | balls-idle | halsim\n"
            << "  --seconds <T>            Scenario/HALSim duration in seconds (default: 3.0)\n"
            << "  --drive-voltage <V>      Drive test voltage (default: 8.0)\n"
            << "  --ball-speed-limit <mps> Failure threshold for ball launch speed on bumper impact (default: 8.0)\n"
            << "  --allow-analytical-vision-headless  Legacy alias for --limelight analytical (fail-closed opt-in)\n"
            << "Block 8C-1 lockstep & environment (halsim scenario; --lockstep implies it):\n"
            << "  --lockstep               Pulse 20 ms robot-loop slices, wait for client ack (robot code: BANANASIM_LOCKSTEP=1)\n"
            << "  --speed <1..20>          Sim speed multiplier (pacing only; deterministic at any speed)\n"
            << "  --shm-name <name>        Shared-memory name for slot 0 (robot code: BANANASIM_SHM_NAME)\n"
            << "  --ws-port <port>         HALSim WebSocket port for slot 0 (default 3300; requires --enable-ws)\n"
            << "  --enable-ws              Start HALSim WebSocket server in headless mode (off by default when SHM is active)\n"
            << "  --nt4-port <port>        NT4 port for analytical Limelight publish (default 5810)\n"
            << "  --exit-after-sim-s <s>   Stop after this many sim seconds (overrides --seconds/phase)\n"
            << "  --pose <x,y,headingDeg>  Start pose, WPILib NWU meters/degrees\n"
            << "  --field-extent none|quarter|half|full   Kept fraction of the pack field (Blue side)\n"
            << "  --balls none|few|half|full              Kept fraction of pack pieces (few=1/8)\n"
            << "  --limelight none|fast|analytical|hybrid|vision|full  fast/analytical/hybrid run here; vision/full need GL\n"
            << "  --robots-per-worker 1|6  Robots in this worker (6 = full match slots)\n"
            << "  --mechanisms on|off      off = drive-only (mechanism stages skipped)\n"
            << "  --phase auto|teleop|full Match phase (duration from pack timing; DS via WS)\n"
            << "  --pose-jitter <posM,headingDeg>  Seeded start-pose randomization\n"
            << "  --seed <n>               Jitter/noise seed (printed; default 2352)\n"
            << "  --battery fresh|sagging  Sagging = preset lower OCV + 2x resistance\n"
            << "  --sensor-noise off|on    IMU gyro/accel noise (seeded; encoder = quantization only)\n"
            << "  --lockstep-ack-timeout-ms <ms>     Per-slice ack timeout (default 5000)\n"
            << "  --lockstep-connect-timeout-s <s>   Client connect wait (default 30)\n"
            << "  --profile-slices         Print per-stage slice breakdown (Jolt/contact/1kHz/SHM/lockstep)\n"
            << "  --synthetic-lockstep     Spawn in-process SHM lockstep client for slot 0 (with --lockstep)\n"
            << "  --extra-balls <N>        Spawn N extra floor balls (e.g. 92 on Block_Field = 500 total)\n"
            << "  --jolt-threads <N>       Override Jolt thread count (1=single-threaded, >=2=thread pool)\n"
            << "  --ball-mode <mode>       Ball solver tier: jolt (Level 1 default), custom (Level 3 sphere solver)\n"
            << "  --verbose                Print per-50ms physics & ball telemetry\n"
            << "  --help, -h               Show this help\n";
    }

    bool ParseArgs(int argc, char* argv[], RunnerOptions& opts, std::string& outError)
    {
        opts.robotArgv.push_back(argv[0]);
        auto parseDouble = [&](const std::string& flag, const std::string& v, double& dst) -> bool
        {
            try
            {
                size_t used = 0;
                dst = std::stod(v, &used);
                if (used != v.size()) throw std::invalid_argument("trailing");
                return true;
            }
            catch (...)
            {
                outError = "Invalid number for " + flag + ": '" + v + "'";
                return false;
            }
        };
        auto parseLong = [&](const std::string& flag, const std::string& v, long long& dst) -> bool
        {
            try
            {
                size_t used = 0;
                dst = std::stoll(v, &used);
                if (used != v.size()) throw std::invalid_argument("trailing");
                return true;
            }
            catch (...)
            {
                outError = "Invalid integer for " + flag + ": '" + v + "'";
                return false;
            }
        };

        for (int i = 1; i < argc; ++i)
        {
            std::string arg = argv[i];
            // Value for "--flag value" or "--flag=value"; sets
            // matched=false when arg is not this flag.
            auto valueFor = [&](const char* flag, std::string& dst, bool& matched) -> bool
            {
                matched = false;
                const std::string f = flag;
                if (arg == f)
                {
                    matched = true;
                    if (i + 1 >= argc)
                    {
                        outError = "Missing value for " + f;
                        return false;
                    }
                    dst = argv[++i];
                    return true;
                }
                if (arg.rfind(f + "=", 0) == 0)
                {
                    matched = true;
                    dst = arg.substr(f.size() + 1);
                    return true;
                }
                return true;
            };
            std::string v;
            bool m = false;
            auto badEnum = [&](const char* flag, const char* choices) -> bool
            {
                outError = std::string("Invalid value for ") + flag + ": '" + v +
                           "' (expected " + choices + ")";
                return false;
            };

            if (arg == "--help" || arg == "-h")
            {
                opts.helpRequested = true;
                return true;
            }
            else if (arg == "--lockstep") opts.env.lockstep = true;
            else if (arg == "--profile-slices") opts.profileSlices = true;
            else if (arg == "--synthetic-lockstep") opts.syntheticLockstep = true;
            else if (arg == "--enable-ws") opts.enableWebSocket = true;
            else if (arg == "--inprocess-uncapped") opts.inprocessUncapped = true;
            else if (arg == "--verbose") opts.verbose = true;
            else if (arg == "--allow-analytical-vision-headless")
            {
                opts.allowAnalyticalVisionHeadless = true;
                if (!opts.limelightExplicit)
                    opts.env.limelight = Headless::LimelightMode::Analytical;
            }
            else if (!valueFor("--field", v, m)) return false;
            else if (m) opts.fieldArg = v;
            else if (!valueFor("--scenario", v, m)) return false;
            else if (m) { opts.scenario = v; opts.scenarioExplicit = true; }
            else if (!valueFor("--seconds", v, m)) return false;
            else if (m) { if (!parseDouble("--seconds", v, opts.durationS)) return false; }
            else if (!valueFor("--drive-voltage", v, m)) return false;
            else if (m) { if (!parseDouble("--drive-voltage", v, opts.driveVoltage)) return false; }
            else if (!valueFor("--ball-speed-limit", v, m)) return false;
            else if (m) { if (!parseDouble("--ball-speed-limit", v, opts.ballSpeedLimitMps)) return false; }
            else if (!valueFor("--speed", v, m)) return false;
            else if (m) { if (!parseDouble("--speed", v, opts.env.speedX)) return false; }
            else if (!valueFor("--shm-name", v, m)) return false;
            else if (m) opts.env.shmName = v;
            else if (!valueFor("--ws-port", v, m)) return false;
            else if (m)
            {
                long long port = 0;
                if (!parseLong("--ws-port", v, port)) return false;
                if (port < 1 || port > 65535) { outError = "--ws-port must be 1..65535"; return false; }
                opts.env.wsPort = static_cast<uint16_t>(port);
            }
            else if (!valueFor("--nt4-port", v, m)) return false;
            else if (m)
            {
                long long port = 0;
                if (!parseLong("--nt4-port", v, port)) return false;
                if (port < 1 || port > 65535) { outError = "--nt4-port must be 1..65535"; return false; }
                opts.env.nt4Port = static_cast<uint16_t>(port);
            }
            else if (!valueFor("--exit-after-sim-s", v, m)) return false;
            else if (m) { if (!parseDouble("--exit-after-sim-s", v, opts.env.exitAfterSimS)) return false; }
            else if (!valueFor("--pose", v, m)) return false;
            else if (m)
            {
                // x,y,headingDeg (WPILib NWU)
                std::vector<std::string> parts;
                size_t begin = 0;
                while (true)
                {
                    const size_t comma = v.find(',', begin);
                    parts.push_back(v.substr(begin, comma - begin));
                    if (comma == std::string::npos) break;
                    begin = comma + 1;
                }
                if (parts.size() != 3 ||
                    !parseDouble("--pose", parts[0], opts.env.poseXM) ||
                    !parseDouble("--pose", parts[1], opts.env.poseYM) ||
                    !parseDouble("--pose", parts[2], opts.env.poseHeadingDeg))
                {
                    if (outError.empty())
                        outError = "--pose expects x,y,headingDeg (got '" + v + "')";
                    return false;
                }
                opts.env.hasPose = true;
            }
            else if (!valueFor("--field-extent", v, m)) return false;
            else if (m) { if (!Headless::ParseFieldExtent(v, opts.env.fieldExtent)) return badEnum("--field-extent", "none|quarter|half|full"); }
            else if (!valueFor("--balls", v, m)) return false;
            else if (m) { if (!Headless::ParseBallCount(v, opts.env.balls)) return badEnum("--balls", "none|few|half|full"); }
            else if (!valueFor("--limelight", v, m)) return false;
            else if (m)
            {
                if (!Headless::ParseLimelightMode(v, opts.env.limelight))
                    return badEnum("--limelight", "none|fast|analytical|hybrid|vision|full");
                opts.limelightExplicit = true;
            }
            else if (!valueFor("--robots-per-worker", v, m)) return false;
            else if (m)
            {
                long long n = 0;
                if (!parseLong("--robots-per-worker", v, n)) return false;
                opts.env.robotsPerWorker = static_cast<int>(n);
            }
            else if (!valueFor("--mechanisms", v, m)) return false;
            else if (m) { if (!Headless::ParseOnOff(v, opts.env.mechanisms)) return badEnum("--mechanisms", "on|off"); }
            else if (!valueFor("--phase", v, m)) return false;
            else if (m)
            {
                if (!Headless::ParseMatchPhase(v, opts.env.phase))
                    return badEnum("--phase", "auto|teleop|full");
                opts.env.phaseExplicit = true;
            }
            else if (!valueFor("--pose-jitter", v, m)) return false;
            else if (m)
            {
                const size_t comma = v.find(',');
                if (comma == std::string::npos ||
                    !parseDouble("--pose-jitter", v.substr(0, comma), opts.env.poseJitterPosM) ||
                    !parseDouble("--pose-jitter", v.substr(comma + 1), opts.env.poseJitterHeadingDeg))
                {
                    if (outError.empty())
                        outError = "--pose-jitter expects posM,headingDeg (got '" + v + "')";
                    return false;
                }
            }
            else if (!valueFor("--seed", v, m)) return false;
            else if (m)
            {
                long long seed = 0;
                if (!parseLong("--seed", v, seed) || seed < 0)
                {
                    if (outError.empty()) outError = "--seed must be a non-negative integer";
                    return false;
                }
                opts.env.seed = static_cast<uint64_t>(seed);
            }
            else if (!valueFor("--battery", v, m)) return false;
            else if (m) { if (!Headless::ParseBatteryMode(v, opts.env.battery)) return badEnum("--battery", "fresh|sagging"); }
            else if (!valueFor("--sensor-noise", v, m)) return false;
            else if (m) { if (!Headless::ParseOnOff(v, opts.env.sensorNoise)) return badEnum("--sensor-noise", "off|on"); }
            else if (!valueFor("--sensor-noise-scale", v, m)) return false;
            else if (m) { if (!parseDouble("--sensor-noise-scale", v, opts.env.sensorNoiseScale) ||
                              opts.env.sensorNoiseScale < 0.0 || opts.env.sensorNoiseScale > 2.0)
                          { if (outError.empty()) outError = "--sensor-noise-scale must be 0..2"; return false; } }
            else if (!valueFor("--lockstep-ack-timeout-ms", v, m)) return false;
            else if (m)
            {
                long long ms = 0;
                if (!parseLong("--lockstep-ack-timeout-ms", v, ms)) return false;
                opts.env.lockstepAckTimeoutMs = static_cast<int>(ms);
            }
            else if (!valueFor("--lockstep-connect-timeout-s", v, m)) return false;
            else if (m) { if (!parseDouble("--lockstep-connect-timeout-s", v, opts.env.lockstepConnectTimeoutS)) return false; }
            else if (!valueFor("--extra-balls", v, m)) return false;
            else if (m)
            {
                long long nb = 0;
                if (!parseLong("--extra-balls", v, nb) || nb < 0)
                {
                    if (outError.empty()) outError = "--extra-balls must be >= 0";
                    return false;
                }
                opts.extraBalls = static_cast<int>(nb);
            }
            else if (!valueFor("--ball-mode", v, m)) return false;
            else if (m)
            {
                opts.ballModeExplicit = true;
                if (v == "jolt" || v == "level1") opts.ballMode = Physics::BallPhysicsMode::JoltLevel1;
                else if (v == "custom" || v == "level3") opts.ballMode = Physics::BallPhysicsMode::CustomSolverLevel3;
                else return badEnum("--ball-mode", "jolt|custom");
            }
            else if (!valueFor("--jolt-threads", v, m)) return false;
            else if (m)
            {
                long long jt = 0;
                if (!parseLong("--jolt-threads", v, jt)) return false;
                if (jt < 1 || jt > 64) { outError = "--jolt-threads must be 1..64"; return false; }
                opts.joltThreads = static_cast<int>(jt);
            }
            else if (!valueFor("--inprocess-workers", v, m)) return false;
            else if (m)
            {
                long long iw = 0;
                if (!parseLong("--inprocess-workers", v, iw)) return false;
                if (iw < 1 || iw > 64) { outError = "--inprocess-workers must be 1..64"; return false; }
                opts.inprocessWorkers = static_cast<int>(iw);
            }
            else
            {
                // Forward robot selection flags (--robot, --manifest, --sidecar, --materials)
                opts.robotArgv.push_back(argv[i]);
                if ((arg == "--robot" || arg == "--manifest" || arg == "--sidecar" || arg == "--materials") && i + 1 < argc)
                {
                    opts.robotArgv.push_back(argv[++i]);
                }
            }
        }
        if (opts.allowAnalyticalVisionHeadless && opts.limelightExplicit &&
            opts.env.limelight != Headless::LimelightMode::Analytical)
        {
            outError = "--allow-analytical-vision-headless conflicts with --limelight " +
                       std::string(Headless::ToString(opts.env.limelight));
            return false;
        }
        if (!Headless::ValidateEnvironmentOptions(opts.env, outError))
            return false;
        if (opts.env.lockstep && !opts.scenarioExplicit)
            opts.scenario = "halsim";
        if (opts.env.lockstep && opts.scenario != "halsim")
        {
            outError = "--lockstep requires --scenario halsim";
            return false;
        }
        if (opts.env.robotsPerWorker != 1 && opts.scenario != "halsim")
        {
            outError = "--robots-per-worker 6 requires --scenario halsim";
            return false;
        }
        return true;
    }

    struct BallTelemetrySummary
    {
        int totalPieces = 0;
        int activePieces = 0;
        double maxSpeedMps = 0.0;
        double maxHeightM = 0.0;
        double maxOmegaRadS = 0.0;
        int fastestPieceIndex = -1;
        glm::vec3 fastestPieceVelEng{ 0.0f };
        glm::vec3 fastestPiecePosEng{ 0.0f };
    };

    BallTelemetrySummary SampleBalls(Core::SimulationWorld& world)
    {
        BallTelemetrySummary summary;
        auto& scene = world.GetScene();
        const auto& lockIf = world.GetJoltContext().GetPhysicsSystem().GetBodyLockInterfaceNoLock();

        int idx = 0;
        for (auto entity : scene.Query<Interaction::Components::GamePieceComponent>())
        {
            ++summary.totalPieces;
            auto* gp = scene.GetComponent<Interaction::Components::GamePieceComponent>(entity);
            auto* rb = scene.GetComponent<Physics::Components::RigidBodyComponent>(entity);
            auto* tc = scene.GetComponent<Core::ECS::Components::TransformComponent>(entity);
            if (!gp || !rb || !tc)
            {
                ++idx;
                continue;
            }

            if (tc->position.y > summary.maxHeightM)
            {
                summary.maxHeightM = tc->position.y;
            }

            if (!gp->customSolverManaged && !rb->bodyID.IsInvalid())
            {
                if (const JPH::Body* b = lockIf.TryGetBody(rb->bodyID))
                {
                    if (b->IsActive())
                    {
                        ++summary.activePieces;
                        const JPH::Vec3 v = b->GetLinearVelocity();
                        const JPH::Vec3 w = b->GetAngularVelocity();
                        const double speed = std::sqrt(double(v.GetX()) * v.GetX() + double(v.GetY()) * v.GetY() + double(v.GetZ()) * v.GetZ());
                        const double omega = std::sqrt(double(w.GetX()) * w.GetX() + double(w.GetY()) * w.GetY() + double(w.GetZ()) * w.GetZ());
                        if (speed > summary.maxSpeedMps)
                        {
                            summary.maxSpeedMps = speed;
                            summary.fastestPieceIndex = idx;
                            summary.fastestPieceVelEng = glm::vec3(v.GetX(), v.GetY(), v.GetZ());
                            const JPH::RVec3 p = b->GetPosition();
                            summary.fastestPiecePosEng = glm::vec3(float(p.GetX()), float(p.GetY()), float(p.GetZ()));
                        }
                        if (omega > summary.maxOmegaRadS)
                        {
                            summary.maxOmegaRadS = omega;
                        }
                    }
                }
            }
            else if (gp->customSolverManaged || !rb->syncedSleepingPose)
            {
                const glm::vec3& v = gp->linearVelocity;
                const glm::vec3& w = gp->angularVelocity;
                const double speed = std::sqrt(double(v.x) * v.x + double(v.y) * v.y + double(v.z) * v.z);
                const double omega = std::sqrt(double(w.x) * w.x + double(w.y) * w.y + double(w.z) * w.z);
                if (speed > 0.01 || omega > 0.05 || gp->state != Interaction::Components::GamePieceState::Free)
                {
                    ++summary.activePieces;
                }
                if (speed > summary.maxSpeedMps)
                {
                    summary.maxSpeedMps = speed;
                    summary.fastestPieceIndex = idx;
                    summary.fastestPieceVelEng = v;
                    summary.fastestPiecePosEng = tc->position;
                }
                if (omega > summary.maxOmegaRadS)
                {
                    summary.maxOmegaRadS = omega;
                }
            }
            ++idx;
        }
        return summary;
    }

    // Closed-loop field-centric swerve controller talking strictly through SimInputs & SimOutputs
    // (same interface external HALSim robot code uses).
    void ComputeFieldCentricSwerveCommands(
        const Core::RobotSlot& slot,
        double fieldVxMps,
        double fieldVyMps,
        double omegaRadS,
        double gyroYawRad,
        Control::SimInputs& ioInputs)
    {
        ioInputs.robotEnabled = true;

        const double c = std::cos(gyroYawRad);
        const double s = std::sin(gyroYawRad);
        const double robotVx = fieldVxMps * c + fieldVyMps * s;
        const double robotVy = -fieldVxMps * s + fieldVyMps * c;

        const auto& cfg = slot.loadedSidecar.swerve;
        const double wheelR = std::max(0.01, cfg.wheelRadiusM);
        const double kV = 12.0 / 5.5; // nominal ~12 V at 5.5 m/s free speed

        for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT && i < cfg.modules.size(); ++i)
        {
            const auto& mod = cfg.modules[i];
            // Sidecar module position is Engine (+X Left? No: RobotSchemaLoader converts Engine->NWU)
            const glm::dvec3 modNwu = Robot::Schema::RobotSchemaLoader::ConvertRobotFrameToNWU(mod.posM);
            const double rx = modNwu.x;
            const double ry = modNwu.y;

            const double mvx = robotVx - omegaRadS * ry;
            const double mvy = robotVy + omegaRadS * rx;
            const double speedMps = std::hypot(mvx, mvy);
            const double targetAngleRad = (speedMps > 0.05) ? std::atan2(mvy, mvx) : 0.0;

            const double currentAngleRad =
                slot.outputs.cancoderPositionsRot[Robot::DeviceSlotMap::CancoderSlot(i)] * 2.0 * kPi;
            double angleErrRad = ShortestAngleDiffRad(targetAngleRad, currentAngleRad);
            double driveSign = 1.0;
            if (std::abs(angleErrRad) > kPi * 0.5)
            {
                angleErrRad = WrapAngleRad(angleErrRad + kPi);
                driveSign = -1.0;
            }

            const double steerVoltage = std::clamp(angleErrRad * 10.0, -12.0, 12.0);
            const double wheelAlign = std::max(0.0, std::cos(angleErrRad));
            const double driveVoltage = std::clamp(driveSign * speedMps * kV * wheelAlign, -12.0, 12.0);

            auto& steerCmd = ioInputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(i)];
            steerCmd.mode = Control::MotorControlMode::Voltage;
            steerCmd.demand = steerVoltage;
            steerCmd.neutralMode = Control::NeutralMode::Brake;

            auto& driveCmd = ioInputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(i)];
            driveCmd.mode = Control::MotorControlMode::Voltage;
            driveCmd.demand = driveVoltage;
            driveCmd.neutralMode = Control::NeutralMode::Brake;
        }
        (void)wheelR;
    }

    double GetRobotHeadingNwuRad(Core::SimulationWorld& world, uint32_t slotIdx)
    {
        auto* slot = world.GetSlot(slotIdx);
        if (!slot || slot->robot.chassisEntity == Core::ECS::Core::invalidEntity) return 0.0;
        auto* tc = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(slot->robot.chassisEntity);
        if (!tc) return 0.0;
        const glm::dquat qNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineQuatToNWU(glm::dquat(tc->rotation));
        // Yaw around NWU +Z
        const double siny = 2.0 * (qNwu.w * qNwu.z + qNwu.x * qNwu.y);
        const double cosy = 1.0 - 2.0 * (qNwu.y * qNwu.y + qNwu.z * qNwu.z);
        return std::atan2(siny, cosy);
    }

    glm::vec3 WorldNwuToEngine(const Core::SimulationWorld& world, const glm::dvec3& pNwu)
    {
        if (world.HasFieldManifest())
        {
            return glm::vec3(Field::FieldCoords::WpiNwuToEngine(
                pNwu, world.GetFieldManifest().fieldLengthM, world.GetFieldManifest().fieldWidthM));
        }
        return glm::vec3(Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(pNwu));
    }

    glm::dvec3 GetRobotPosNwu(Core::SimulationWorld& world, uint32_t slotIdx)
    {
        auto* slot = world.GetSlot(slotIdx);
        if (!slot || slot->robot.chassisEntity == Core::ECS::Core::invalidEntity) return {};
        auto* tc = world.GetScene().GetComponent<Core::ECS::Components::TransformComponent>(slot->robot.chassisEntity);
        if (!tc) return {};
        if (world.HasFieldManifest())
        {
            return Field::FieldCoords::EngineToWpiNwu(
                glm::dvec3(tc->position), world.GetFieldManifest().fieldLengthM, world.GetFieldManifest().fieldWidthM);
        }
        return Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(tc->position));
    }

    // Resolve a field pack argument to its field.json (empty = none).
    std::filesystem::path ResolveFieldJson(const std::string& fieldArg)
    {
        const auto resDir = Session::Detail::FindResourcesDir();
        if (auto pack = Field::DiscoverFieldPack(fieldArg, resDir))
            return *pack / "field.json";
        if (std::filesystem::is_regular_file(fieldArg))
            return fieldArg;
        if (std::filesystem::is_directory(fieldArg) &&
            std::filesystem::is_regular_file(std::filesystem::path(fieldArg) / "field.json"))
            return std::filesystem::path(fieldArg) / "field.json";
        return {};
    }

    bool SetupWorld(
        const Session::RobotPaths& robotPaths,
        const RunnerOptions& opts,
        bool enableTransports,
        Core::SimulationWorld& outWorld,
        std::string& outError)
    {
        const auto& env = opts.env;
        // Single-robot lockstep uses SingleThreaded Jolt (fastest for sleeping balls and
        // 16-worker Fleet processes); multi-robot matches unlock deterministic MT Jolt.
        const bool singleThreadJolt = (opts.joltThreads == 1) ||
            (opts.joltThreads <= 0 && env.lockstep && env.robotsPerWorker <= 1);
        if (!outWorld.Initialize(true, singleThreadJolt, /*attachVisuals=*/false, opts.joltThreads))
        {
            outError = "Failed to initialize SimulationWorld";
            return false;
        }
        if (opts.ballModeExplicit)
        {
            outWorld.SetBallPhysicsMode(opts.ballMode);
        }

        // Field + environment selection. The pack manifest is
        // transformed in memory only; field.json is never edited.
        std::optional<Field::FieldManifest> manifest;
        const bool loadField = opts.fieldArg != "none" &&
                               env.fieldExtent != Headless::FieldExtent::None;
        if (loadField)
        {
            const auto fieldJson = ResolveFieldJson(opts.fieldArg);
            if (fieldJson.empty())
            {
                outError = "Field pack not found: " + opts.fieldArg;
                return false;
            }
            Field::FieldManifest loaded;
            if (!Field::LoadFieldManifest(fieldJson.string(), loaded, outError))
                return false;
            const auto rep = Headless::ApplyEnvironmentToManifest(loaded, env);
            std::cout << "[HeadlessEnv] fieldExtent=" << Headless::ToString(env.fieldExtent)
                      << " colliders=" << rep.collidersAfter << "/" << rep.collidersBefore
                      << " balls=" << Headless::ToString(env.balls)
                      << " pieces=" << rep.piecesAfter << "/" << rep.piecesBefore
                      << " spawners=" << rep.spawnersAfter << "/" << rep.spawnersBefore
                      << " seed=" << env.seed << "\n";
            manifest = loaded;
            if (!outWorld.LoadField(*manifest))
            {
                outError = "Failed to load field into SimulationWorld";
                return false;
            }
        }
        else
        {
            std::cout << "[HeadlessEnv] fieldExtent=none (no field pack loaded)"
                      << " balls=" << Headless::ToString(env.balls)
                      << " seed=" << env.seed << "\n";
            if (env.balls != Headless::BallCount::Full &&
                env.balls != Headless::BallCount::None)
                std::cout << "[HeadlessEnv] note: --balls has no pack pieces to scale "
                             "without a field; scenario-spawned pieces are unaffected\n";
        }

        const int robotCount = enableTransports ? env.robotsPerWorker : 1;
        static constexpr Control::AllianceStation kStations[6] = {
            Control::AllianceStation::Blue1, Control::AllianceStation::Blue2,
            Control::AllianceStation::Blue3, Control::AllianceStation::Red1,
            Control::AllianceStation::Red2, Control::AllianceStation::Red3 };

        // Load Schema v1 files and calibration SHA-256 once when spawning multiple robots.
        std::optional<Robot::Schema::RobotSchemaLoader> cachedRobotSchema;
        if (robotCount > 1)
        {
            cachedRobotSchema.emplace();
            if (!cachedRobotSchema->LoadRobot(
                    robotPaths.manifestPath,
                    robotPaths.sidecarPath,
                    robotPaths.materialsPath))
            {
                outError = "Failed to load Schema v1 files";
                for (const auto& e : cachedRobotSchema->GetErrors())
                    outError += "\n - " + e;
                return false;
            }
        }

        for (int slotIdx = 0; slotIdx < robotCount; ++slotIdx)
        {
            Core::RobotSlotConfig slotCfg;
            slotCfg.enabled = true;
            slotCfg.paths = robotPaths;
            slotCfg.enableTransports = enableTransports;
            slotCfg.enableWebSocket = opts.enableWebSocket;
            if (robotCount == 6)
                slotCfg.allianceStation = kStations[slotIdx];
            // Per-slot transports: slot 0 takes the CLI names/ports,
            // further slots derive deterministically (+slot).
            if (!env.shmName.empty())
                slotCfg.shmMappingName = slotIdx == 0
                    ? env.shmName
                    : env.shmName + "_slot" + std::to_string(slotIdx);
            if (env.wsPort != 0)
                slotCfg.wsPort = static_cast<uint16_t>(env.wsPort + slotIdx);

            // Start pose: explicit --pose (slot 0) wins, then the
            // pack's station pose, then a generic spread derived
            // from pack dimensions. Jitter is seeded and printed.
            const bool jittered = env.poseJitterPosM > 0.0 ||
                                  env.poseJitterHeadingDeg > 0.0;
            if ((slotIdx == 0 && env.hasPose) || jittered || robotCount == 6)
            {
                double baseX = 0.0, baseY = 0.0, baseHeading = 0.0;
                if (slotIdx == 0 && env.hasPose)
                {
                    baseX = env.poseXM; baseY = env.poseYM;
                    baseHeading = env.poseHeadingDeg;
                }
                else if (manifest)
                {
                    const std::string key =
                        Core::SimulationWorld::AllianceStationKey(kStations[slotIdx]);
                    auto it = manifest->allianceStations.find(key);
                    if (it != manifest->allianceStations.end() &&
                        it->second.hasStartPose)
                    {
                        baseX = it->second.xM; baseY = it->second.yM;
                        baseHeading = it->second.headingDeg;
                    }
                    else
                    {
                        const double L = manifest->fieldLengthM;
                        const double W = manifest->fieldWidthM;
                        baseX = (slotIdx < 3) ? L * 0.25 : L * 0.75;
                        baseY = W * static_cast<double>((slotIdx % 3) + 1) / 4.0;
                        baseHeading = (slotIdx < 3) ? 0.0 : 180.0;
                        if (robotCount == 1) { baseX = L * 0.25; baseY = W * 0.5; baseHeading = 0.0; }
                    }
                }
                else if (robotCount == 6)
                {
                    baseX = (slotIdx < 3) ? -2.0 : 2.0;
                    baseY = static_cast<double>(slotIdx % 3) * 2.0 - 2.0;
                    baseHeading = (slotIdx < 3) ? 0.0 : 180.0;
                }
                const auto j = Headless::ComputePoseJitter(env, slotIdx);
                slotCfg.hasExplicitStartPose = true;
                slotCfg.startXM = baseX + j.dxM;
                slotCfg.startYM = baseY + j.dyM;
                slotCfg.startHeadingDeg = baseHeading + j.dHeadingDeg;
                std::cout << std::fixed << std::setprecision(3)
                          << "[HeadlessEnv] slot=" << slotIdx
                          << " startPose=(" << slotCfg.startXM << ","
                          << slotCfg.startYM << "," << slotCfg.startHeadingDeg
                          << "deg) jitter=(" << j.dxM << "," << j.dyM << ","
                          << j.dHeadingDeg << "deg) seed=" << env.seed << "\n";
            }

            if (cachedRobotSchema)
            {
                const auto* calPtr = cachedRobotSchema->GetCalibrationOverlay().IsEmpty()
                    ? nullptr
                    : &cachedRobotSchema->GetCalibrationOverlay();
                if (!outWorld.AssembleRobotSlotFromData(
                        static_cast<uint32_t>(slotIdx),
                        cachedRobotSchema->GetManifest(),
                        cachedRobotSchema->GetSidecar(),
                        cachedRobotSchema->GetMaterials(),
                        slotCfg,
                        outError,
                        calPtr,
                        &cachedRobotSchema->GetBaseSourceHashes()))
                    return false;
            }
            else if (!outWorld.ConfigureRobotSlot(
                    static_cast<uint32_t>(slotIdx), slotCfg, outError))
            {
                return false;
            }

            auto* slot = outWorld.GetSlot(static_cast<uint32_t>(slotIdx));
            slot->robot.mechanismsEnabled = env.mechanisms;

            // Battery: fresh = as configured in sidecar/calibration;
            // sagging = labeled preset derived from that model.
            if (env.battery == Headless::BatteryMode::Sagging &&
                slot->robot.electricalSystem &&
                slot->robot.electricalSystem->GetBatteryBus())
            {
                auto bus = slot->robot.electricalSystem->GetBatteryBus();
                const auto& cur = bus->Model();
                Actuation::BatteryModel sagging(
                    std::max(10.5, cur.GetNominalVoltage() - 1.2),
                    cur.GetInternalResistance() * 2.0,
                    cur.GetQuiescentCurrent(),
                    cur.GetStatorCurrentLimit(), cur.GetSupplyCurrentLimit(),
                    cur.GetBrownoutWarningVoltage(), cur.GetBrownoutCutoffVoltage(),
                    cur.GetBrownoutRecoveryVoltage());
                bus->SetModel(sagging);
                std::cout << std::fixed << std::setprecision(3)
                          << "[HeadlessEnv] slot=" << slotIdx
                          << " battery=sagging (preset: nominalV="
                          << sagging.GetNominalVoltage()
                          << " internalResistanceOhm="
                          << sagging.GetInternalResistance() << ")\n";
            }

            // Sensor noise: IMU gyro/accel stochastic terms, seeded.
            // Encoder noise is not modeled beyond CPR quantization;
            // say so instead of silently pretending.
            int imuCount = 0;
            for (auto entity : slot->robot.ownedEntities)
            {
                if (auto* imu = outWorld.GetScene().GetComponent<
                        Robot::Sensors::Components::IMUComponent>(entity))
                {
                    imu->model.SetNoiseEnabled(
                        env.sensorNoise,
                        env.seed + static_cast<uint64_t>(slotIdx),
                        env.sensorNoiseScale);
                    ++imuCount;
                }
            }
            for (auto entity : slot->robot.ownedEntities)
                if (auto* enc = outWorld.GetScene().GetComponent<
                        Robot::Sensors::Components::EncoderComponent>(entity))
                    enc->model.SetNoiseEnabled(env.sensorNoise,
                        env.seed + static_cast<uint64_t>(slotIdx),
                        env.sensorNoiseScale, static_cast<uint32_t>(slotIdx));
            if (slotIdx == 0)
            {
                std::cout << "[HeadlessEnv] mechanisms="
                          << (env.mechanisms ? "on" : "off (drive-only)")
                          << " battery=" << Headless::ToString(env.battery)
                          << " sensorNoise=" << (env.sensorNoise ? "on" : "off")
                          << " imuCount=" << imuCount
                          << " sensorNoiseScale=" << env.sensorNoiseScale << " seed=" << env.seed << "\n";
                if (env.sensorNoise && imuCount == 0)
                    std::cout << "[HeadlessEnv] WARNING: --sensor-noise on but robot "
                                 "has no IMU; noise has no effect\n";
            }
        }
        if (opts.extraBalls > 0)
        {
            const int cols = 10;
            for (int bi = 0; bi < opts.extraBalls; ++bi)
            {
                const int row = bi / cols;
                const int col = bi % cols;
                const float x = -1.5f + static_cast<float>(col) * 0.22f;
                const float z = 1.6f + static_cast<float>(row) * 0.22f;
                outWorld.SpawnFreeGamePiece(glm::vec3(x, 0.085f, z), glm::vec3(0.0f));
            }
            std::cout << "[HeadlessEnv] extraBalls=" << opts.extraBalls << "\n";
        }
        return true;
    }


    bool SetupWorldNoField(const Session::RobotPaths& robotPaths,
                           const RunnerOptions& opts,
                           Core::SimulationWorld& outWorld, std::string& outError)
    {
        RunnerOptions noField = opts;
        noField.fieldArg = "none";
        return SetupWorld(robotPaths, noField, false, outWorld, outError);
    }

    struct StepTimingTracker
    {
        double minMs = 1e9;
        double peak3Ms = 0.0;
        double sumMs = 0.0;
        double prev1 = 0.0;
        double prev2 = 0.0;
        int count = 0;

        void Record(double ms)
        {
            if (count >= 2)
            {
                minMs = std::min(minMs, ms);
                const double avg3 = (prev2 + prev1 + ms) / 3.0;
                peak3Ms = std::max(peak3Ms, avg3);
            }
            prev2 = prev1;
            prev1 = ms;
            sumMs += ms;
            ++count;
        }

        void Print(const char* label) const
        {
            const double avg = (count > 0) ? (sumMs / count) : 0.0;
            const double lo = (minMs < 1e8) ? minMs : avg;
            std::cout << std::fixed << std::setprecision(4)
                      << "  [StepTiming:" << label << "] avgMs=" << avg
                      << " peak3Ms=" << peak3Ms
                      << " lowMs=" << lo << "\n";
        }
    };

    bool RunDriveIntoBallsScenario(const Session::RobotPaths& robotPaths, const RunnerOptions& opts)
    {
        std::cout << "\n=== Scenario: drive-into-balls ===\n";
        Core::SimulationWorld world;
        std::string err;
        if (!SetupWorld(robotPaths, opts, false, world, err))
        {
            std::cerr << "[FAIL] Setup error: " << err << "\n";
            return false;
        }

        // If field has no balls, spawn a dense line of balls 1.3 m ahead of robot.
        const glm::dvec3 startNwu(4.0, 4.0, 0.002);
        world.TeleportRobot(0, startNwu, 0.0, true);

        const auto initialBalls = SampleBalls(world);
        if (initialBalls.totalPieces == 0)
        {
            for (int row = 0; row < 2; ++row)
            {
                for (int col = -2; col <= 2; ++col)
                {
                    const glm::vec3 eng = WorldNwuToEngine(world, glm::dvec3(
                        startNwu.x + 1.35 + row * 0.16,
                        startNwu.y + col * 0.16,
                        0.075));
                    world.SpawnFreeGamePiece(eng, glm::vec3(0.0f));
                }
            }
        }
        else if (opts.fieldArg == "Block_Field")
        {
            // Place robot right in front of the Block_Field center ball grid facing +X
            world.TeleportRobot(0, glm::dvec3(6.30, 2.75, 0.002), 0.0, true);
        }

        Control::SimInputs inputs;
        inputs.robotEnabled = true;
        for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
        {
            inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode = Control::MotorControlMode::Voltage;
            inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = 0.0;
            inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].neutralMode = Control::NeutralMode::Brake;
            inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Voltage;
            inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = opts.driveVoltage;
            inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].neutralMode = Control::NeutralMode::Brake;
        }
        world.SetSlotDirectInputs(0, inputs);

        const int totalSteps = std::max(1, static_cast<int>(std::lround(opts.durationS * 200.0)));
        double overallMaxBallSpeed = 0.0;
        double overallMaxBallHeight = 0.0;
        double overallMaxBallOmega = 0.0;
        double overallMaxRobotSpeed = 0.0;
        double worstStepT = 0.0;

        auto& scene = world.GetScene();
        const auto& lockIf = world.GetJoltContext().GetPhysicsSystem().GetBodyLockInterfaceNoLock();
        struct PrevBall { glm::vec3 vel{ 0.0f }; };
        std::vector<PrevBall> prevBalls;

        const auto tStart = std::chrono::steady_clock::now();
        StepTimingTracker timing;
        for (int s = 0; s < totalSteps; ++s)
        {
            const auto st0 = std::chrono::steady_clock::now();
            world.Step(0.005);
            const auto st1 = std::chrono::steady_clock::now();
            timing.Record(std::chrono::duration<double, std::milli>(st1 - st0).count());
            const auto* chassisRb = world.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(
                world.GetSlot(0)->robot.chassisEntity);
            const double robotSpeed = chassisRb ? glm::length(chassisRb->linearVelocity) : 0.0;
            overallMaxRobotSpeed = std::max(overallMaxRobotSpeed, robotSpeed);

            if (opts.verbose)
            {
                auto entities = scene.Query<Interaction::Components::GamePieceComponent>();
                if (prevBalls.size() != entities.size()) prevBalls.resize(entities.size());
                const glm::dvec3 rPosNwu = GetRobotPosNwu(world, 0);
                for (size_t i = 0; i < entities.size(); ++i)
                {
                    auto* gp = scene.GetComponent<Interaction::Components::GamePieceComponent>(entities[i]);
                    auto* rb = scene.GetComponent<Physics::Components::RigidBodyComponent>(entities[i]);
                    if (!gp || !rb || rb->bodyID.IsInvalid()) continue;
                    if (const JPH::Body* jb = lockIf.TryGetBody(rb->bodyID))
                    {
                        const JPH::Vec3 jv = jb->GetLinearVelocity();
                        const glm::vec3 v(jv.GetX(), jv.GetY(), jv.GetZ());
                        const float dv = glm::length(v - prevBalls[i].vel);
                        if (dv > 4.0f)
                        {
                            const JPH::RVec3 jp = jb->GetPosition();
                            const double L = world.HasFieldManifest() ? world.GetFieldManifest().fieldLengthM : 16.54;
                            const double W = world.HasFieldManifest() ? world.GetFieldManifest().fieldWidthM : 8.21;
                            const glm::dvec3 bNwu = Field::FieldCoords::EngineToWpiNwu(glm::dvec3(jp.GetX(), jp.GetY(), jp.GetZ()), L, W);
                            std::cout << std::fixed << std::setprecision(3)
                                      << "  [SPIKE] t=" << (s + 1) * 0.005 << "s ball#" << i
                                      << " dv=" << dv << " newV=(" << v.x << "," << v.y << "," << v.z << ") |" << glm::length(v) << "|"
                                      << " state=" << gp->state
                                      << " fn=" << gp->currentNormalForceN
                                      << " analytic=" << (gp->hasAnalyticChannelState ? 1 : 0)
                                      << " relRobotNwu=(" << (bNwu.x - rPosNwu.x) << "," << (bNwu.y - rPosNwu.y) << "," << bNwu.z << ")"
                                      << " worldNwu=(" << bNwu.x << "," << bNwu.y << "," << bNwu.z << ")\n";
                        }
                        prevBalls[i].vel = v;
                    }
                }
            }

            const auto b = SampleBalls(world);
            if (b.maxSpeedMps > overallMaxBallSpeed)
            {
                overallMaxBallSpeed = b.maxSpeedMps;
                worstStepT = (s + 1) * 0.005;
            }
            overallMaxBallHeight = std::max(overallMaxBallHeight, b.maxHeightM);
            overallMaxBallOmega = std::max(overallMaxBallOmega, b.maxOmegaRadS);

            if (opts.verbose && ((s + 1) % 20 == 0 || b.maxSpeedMps > opts.ballSpeedLimitMps))
            {
                const glm::dvec3 pNwu = GetRobotPosNwu(world, 0);
                std::cout << std::fixed << std::setprecision(3)
                          << "  t=" << (s + 1) * 0.005 << "s"
                          << " robotPos=(" << pNwu.x << "," << pNwu.y << ")"
                          << " robotSpd=" << robotSpeed << "m/s"
                          << " maxBallSpd=" << b.maxSpeedMps << "m/s"
                          << " maxBallY=" << b.maxHeightM << "m"
                          << " activeBalls=" << b.activePieces << "/" << b.totalPieces << "\n";
            }
        }

        const double wallS = std::chrono::duration<double>(std::chrono::steady_clock::now() - tStart).count();
        const bool pass = (overallMaxBallSpeed <= opts.ballSpeedLimitMps) && (overallMaxBallHeight <= 1.5);
        std::cout << std::fixed << std::setprecision(3)
                  << "  Summary: maxRobotSpeed=" << overallMaxRobotSpeed << " m/s, "
                  << "maxBallSpeed=" << overallMaxBallSpeed << " m/s (at t=" << worstStepT << "s), "
                  << "maxBallHeight=" << overallMaxBallHeight << " m, "
                  << "maxBallOmega=" << overallMaxBallOmega << " rad/s, "
                  << "wallS=" << wallS << "\n";
        timing.Print("drive-into-balls");
        if (Telemetry::SliceProfiler::IsEnabled())
        {
            const auto bs = world.GetBallSolverStats();
            std::cout << "[BallMode] mode=" << Physics::ToString(world.GetBallPhysicsMode())
                      << " total=" << bs.totalBalls
                      << " joltActive=" << bs.joltActiveBalls
                      << " joltSleeping=" << bs.joltSleepingBalls
                      << " custom=" << bs.customSolverBalls << "\n";
            Telemetry::SliceProfiler::PrintSliceReport(std::cout, totalSteps * 0.005, wallS);
            Telemetry::SliceProfiler::Reset();
        }
        std::cout << (pass ? "[PASS]" : "[FAIL]") << " drive-into-balls (limit=" << opts.ballSpeedLimitMps << " m/s)\n";
        return pass;
    }

    bool RunFieldCentricScenario(const Session::RobotPaths& robotPaths, const RunnerOptions& opts)
    {
        std::cout << "\n=== Scenario: field-centric ===\n";
        Core::SimulationWorld world;
        std::string err;
        if (!SetupWorldNoField(robotPaths, opts, world, err))
        {
            std::cerr << "[FAIL] Setup error: " << err << "\n";
            return false;
        }

        // Start facing 180 deg (PI rad) in NWU and command pure +X field velocity (3.0 m/s).
        const glm::dvec3 startPos(4.0, 4.0, 0.002);
        world.TeleportRobot(0, startPos, kPi, false); // keep gyro synchronized with 180 deg

        const auto* slot = world.GetSlot(0);
        const double initialYawDeg = slot->outputs.gyroYaw * 180.0 / kPi;
        const double initialGeomDeg = GetRobotHeadingNwuRad(world, 0) * 180.0 / kPi;

        Control::SimInputs inputs;
        for (int s = 0; s < 300; ++s) // 1.5 s
        {
            ComputeFieldCentricSwerveCommands(*slot, 3.0, 0.0, 0.0, slot->outputs.gyroYaw, inputs);
            world.SetSlotDirectInputs(0, inputs);
            world.Step(0.005);
            if (opts.verbose && (s == 0 || s == 49 || s == 149 || s == 299))
            {
                const glm::dvec3 p = GetRobotPosNwu(world, 0);
                std::cout << std::fixed << std::setprecision(3)
                          << "  [fc] t=" << (s + 1) * 0.005 << "s pos=(" << p.x << "," << p.y << ")"
                          << " gyroDeg=" << (slot->outputs.gyroYaw * 180.0 / kPi)
                          << " cancoder0Rot=" << slot->outputs.cancoderPositionsRot[0]
                          << " steerCmd0=" << inputs.motorCommands[0].demand
                          << " drvCmd0=" << inputs.motorCommands[4].demand << "\n";
            }
        }

        const glm::dvec3 endPos = GetRobotPosNwu(world, 0);
        const double dx = endPos.x - startPos.x;
        const double dy = endPos.y - startPos.y;
        const double endYawDeg = slot->outputs.gyroYaw * 180.0 / kPi;
        const double endGeomDeg = GetRobotHeadingNwuRad(world, 0) * 180.0 / kPi;

        // If field-centric works while facing 180 deg, commanding +X field velocity MUST move dx > +1.0 m
        // (whereas broken robot-centric would move backward to dx < -1.0 m!).
        const bool pass = (dx > 1.0) && (std::abs(dy) < 0.6);
        std::cout << std::fixed << std::setprecision(3)
                  << "  initGyroDeg=" << initialYawDeg << " initGeomDeg=" << initialGeomDeg
                  << " endGyroDeg=" << endYawDeg << " endGeomDeg=" << endGeomDeg << "\n"
                  << "  displacement: dx=" << dx << " m, dy=" << dy << " m\n";
        std::cout << (pass ? "[PASS]" : "[FAIL]") << " field-centric\n";
        return pass;
    }

    bool RunIntakeDriveScenario(const Session::RobotPaths& robotPaths, const RunnerOptions& opts)
    {
        std::cout << "\n=== Scenario: intake-drive ===\n";
        Core::SimulationWorld world;
        std::string err;
        if (!SetupWorld(robotPaths, opts, false, world, err))
        {
            std::cerr << "[FAIL] Setup error: " << err << "\n";
            return false;
        }

        if (opts.fieldArg == "Block_Field")
        {
            world.TeleportRobot(0, glm::dvec3(6.30, 2.75, 0.002), 0.0, true);
        }
        else
        {
            world.TeleportRobot(0, glm::dvec3(4.0, 4.0, 0.002), 0.0, true);
            const glm::vec3 eng = WorldNwuToEngine(world, glm::dvec3(5.3, 4.0, 0.075));
            world.SpawnFreeGamePiece(eng, glm::vec3(0.0f));
        }

        const auto* slot = world.GetSlot(0);
        Control::SimInputs inputs;
        inputs.robotEnabled = true;

        // Enable mechanism rollers on slots 8..23 at moderate forward intake voltage (6V)
        for (uint32_t m = 0; m < Control::MAX_MOTOR_SLOTS; ++m)
        {
            if (Robot::DeviceSlotMap::IsSwerveMotorSlot(m)) continue;
            inputs.motorCommands[m].mode = Control::MotorControlMode::Voltage;
            inputs.motorCommands[m].demand = 6.0;
        }
        for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
        {
            inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode = Control::MotorControlMode::Voltage;
            inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = 0.0;
            inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Voltage;
            inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = 6.0;
        }

        const int totalSteps = std::max(1, static_cast<int>(std::lround(opts.durationS * 200.0)));
        double maxBallSpeed = 0.0;
        const auto tStart = std::chrono::steady_clock::now();
        StepTimingTracker intakeTiming;
        for (int s = 0; s < totalSteps; ++s)
        {
            world.SetSlotDirectInputs(0, inputs);
            const auto st0 = std::chrono::steady_clock::now();
            world.Step(0.005);
            const auto st1 = std::chrono::steady_clock::now();
            intakeTiming.Record(std::chrono::duration<double, std::milli>(st1 - st0).count());
            maxBallSpeed = std::max(maxBallSpeed, SampleBalls(world).maxSpeedMps);
        }
        const double wallS = std::chrono::duration<double>(std::chrono::steady_clock::now() - tStart).count();

        int capturedCount = 0;
        for (auto entity : world.GetScene().Query<Interaction::Components::GamePieceComponent>())
        {
            auto* gp = world.GetScene().GetComponent<Interaction::Components::GamePieceComponent>(entity);
            if (gp && gp->state != Interaction::Components::GamePieceState::Free)
            {
                ++capturedCount;
            }
        }

        const bool pass = (maxBallSpeed <= opts.ballSpeedLimitMps);
        std::cout << std::fixed << std::setprecision(3)
                  << "  endRobotPos=" << GetRobotPosNwu(world, 0).x << "," << GetRobotPosNwu(world, 0).y
                  << " busCurrent=" << slot->outputs.totalBusCurrent << " A"
                  << " maxBallSpeed=" << maxBallSpeed << " m/s"
                  << " captured/non-free=" << capturedCount
                  << " wallS=" << wallS << "\n";
        if (Telemetry::SliceProfiler::IsEnabled())
        {
            const auto bs = world.GetBallSolverStats();
            std::cout << "[BallMode] mode=" << Physics::ToString(world.GetBallPhysicsMode())
                      << " total=" << bs.totalBalls
                      << " joltActive=" << bs.joltActiveBalls
                      << " joltSleeping=" << bs.joltSleepingBalls
                      << " custom=" << bs.customSolverBalls << "\n";
            Telemetry::SliceProfiler::PrintSliceReport(std::cout, totalSteps * 0.005, wallS);
            Telemetry::SliceProfiler::Reset();
        }
        std::cout << (pass ? "[PASS]" : "[FAIL]") << " intake-drive\n";
        intakeTiming.Print("intake-drive");
        return pass;
    }

    bool RunBallsIdleScenario(const Session::RobotPaths& robotPaths, const RunnerOptions& opts)
    {
        std::cout << "\n=== Scenario: balls-idle ===\n";
        Core::SimulationWorld world;
        std::string err;
        if (!SetupWorld(robotPaths, opts, false, world, err))
        {
            std::cerr << "[FAIL] Setup error: " << err << "\n";
            return false;
        }
        if (opts.fieldArg == "Block_Field")
        {
            world.TeleportRobot(0, glm::dvec3(3.246, 4.014, 0.002), 0.0, true);
        }

        Control::SimInputs inputs{};
        inputs.robotEnabled = false;
        world.SetSlotDirectInputs(0, inputs);

        // Settle 20 steps before timing so all balls are truly idle/asleep
        for (int w = 0; w < 20; ++w)
        {
            world.Step(0.005);
        }

        const int totalSteps = std::max(1, static_cast<int>(std::lround(opts.durationS * 200.0)));
        double minMs = 1e9, peak3Ms = 0.0, sumMs = 0.0, prev1 = 0.0, prev2 = 0.0;
        const auto tStart = std::chrono::steady_clock::now();
        for (int s = 0; s < totalSteps; ++s)
        {
            const auto st0 = std::chrono::steady_clock::now();
            world.Step(0.005);
            const auto st1 = std::chrono::steady_clock::now();
            const double ms = std::chrono::duration<double, std::milli>(st1 - st0).count();
            if (s >= 2)
            {
                minMs = std::min(minMs, ms);
                peak3Ms = std::max(peak3Ms, (prev2 + prev1 + ms) / 3.0);
            }
            prev2 = prev1;
            prev1 = ms;
            sumMs += ms;
        }
        const double wallS = std::chrono::duration<double>(std::chrono::steady_clock::now() - tStart).count();
        const double avgMs = sumMs / totalSteps;
        std::cout << std::fixed << std::setprecision(4)
                  << "  [StepTiming:balls-idle] wallS=" << wallS
                  << " avgMs=" << avgMs
                  << " peak3Ms=" << peak3Ms
                  << " lowMs=" << (minMs < 1e8 ? minMs : avgMs) << "\n";
        if (Telemetry::SliceProfiler::IsEnabled())
        {
            const auto bs = world.GetBallSolverStats();
            std::cout << "[BallMode] mode=" << Physics::ToString(world.GetBallPhysicsMode())
                      << " total=" << bs.totalBalls
                      << " joltActive=" << bs.joltActiveBalls
                      << " joltSleeping=" << bs.joltSleepingBalls
                      << " custom=" << bs.customSolverBalls << "\n";
            Telemetry::SliceProfiler::PrintSliceReport(std::cout, totalSteps * 0.005, wallS);
            Telemetry::SliceProfiler::Reset();
        }
        std::cout << "[PASS] balls-idle\n";
        return true;
    }

    bool RunFunnelTraceScenario(const Session::RobotPaths& robotPaths, const RunnerOptions& opts)
    {
        std::cout << "\n=== Scenario: funnel-trace ===\n";
        static const std::vector<std::string> baseSubNames = {
            "Base", "Left_Plate_Funnel", "Right_Plate_Funnel", "arc_Funnel_Ramp1",
            "arc_Funnel_Ramp2", "Bottom_Basket", "Buttom_Basket2", "Turret_Plate__ignore_ball",
            "Hopper_Wall", "Hopper_Wall2", "Right_Funnel_Plate", "Left_Funnel_Plate",
            "bumper_front", "bumper_back", "bumper_left", "bumper_right"
        };

        auto resolveBodyName = [&](Core::SimulationWorld& world, Core::RobotSlot* slot,
                                   const JPH::BodyID& bid, const JPH::SubShapeID& subId,
                                   const JPH::CompoundShape* chassisComp,
                                   const std::vector<Core::ECS::Core::Entity>& balls) -> std::string
        {
            auto& scene = world.GetScene();
            for (size_t bi = 0; bi < balls.size(); ++bi)
            {
                auto* rb = scene.GetComponent<Physics::Components::RigidBodyComponent>(balls[bi]);
                if (rb && rb->bodyID == bid) return "ball#" + std::to_string(bi);
            }
            for (const auto& [nm, le] : slot->robot.linkEntities)
            {
                auto* lrb = scene.GetComponent<Physics::Components::RigidBodyComponent>(le);
                if (lrb && lrb->bodyID == bid)
                {
                    if (nm == "base_link" && chassisComp)
                    {
                        JPH::SubShapeID rem;
                        uint32_t subIdx = chassisComp->GetSubShapeIndexFromID(subId, rem);
                        std::string lname = "base_link#" + std::to_string(subIdx);
                        if (subIdx < baseSubNames.size()) lname += "(" + baseSubNames[subIdx] + ")";
                        return lname;
                    }
                    return nm;
                }
            }
            return "ground/field";
        };

        bool allPass = true;
        // Verify Turret_Plate__ignore_ball is non-blocking (IgnoreBall, not Structure)
        {
            Core::SimulationWorld world;
            std::string err;
            if (!SetupWorldNoField(robotPaths, opts, world, err))
            {
                std::cerr << "[FAIL] Setup error: " << err << "\n";
                return false;
            }
            auto* slot = world.GetSlot(0);
            auto* baseCol = slot ? world.GetScene().GetComponent<Physics::Components::ColliderComponent>(slot->robot.chassisEntity) : nullptr;
            bool foundIgnoreBall = false;
            if (baseCol)
            {
                for (const auto& sc : baseCol->subColliders)
                {
                    if ((sc.GetEffectiveRoleFlags() & static_cast<uint32_t>(Physics::Components::ColliderRoleFlags::IgnoreBall)) != 0)
                    {
                        foundIgnoreBall = true;
                        break;
                    }
                }
            }
            if (!foundIgnoreBall)
            {
                std::cerr << "[FAIL] Expected at least one IgnoreBall collider on base_link (e.g. Turret_Plate__ignore_ball)\n";
                allPass = false;
            }
        }

        // Test clean realistic end-to-end intake -> basket -> funnel -> shooter scenarios
        struct ModeCfg {
            const char* name;
            double vFront;
            double vBack;
            double vBasket;
            double vFunnel;
            double vFlywheel;
            double vTurret;
            double vPivot;
            bool multiBall;
            int multiPreset; // 0=6wide_basket, 1=drive_floor_4balls
        };
        const ModeCfg modes[] = {
            { "6wide_basket(F=+12,Bk=-12,Bsk=-9.6,Fun=+9,Fly=+12)",     +12.0, -12.0, -9.6, +9.0, +12.0, 0.0, 0.0, true, 0 },
            { "drive_floor_4balls(F=+6,Bk=-12,Bsk=-9.6,Fun=+9,Fly=+12)", +6.0, -12.0, -9.6, +9.0, +12.0, 0.0, 0.0, true, 1 },
        };

        for (const auto& m : modes)
        {
            std::cout << "\n--- Mode: " << m.name << " ---\n";
            {
                Core::SimulationWorld world;
                std::string err;
                if (!SetupWorldNoField(robotPaths, opts, world, err)) return false;
                world.TeleportRobot(0, glm::dvec3(0.0, 0.0, 0.002), 0.0, true);
                auto* slot = world.GetSlot(0);
                auto& scene = world.GetScene();

                Control::SimInputs inputs;
                inputs.robotEnabled = true;
                inputs.motorCommands[8].mode = Control::MotorControlMode::Voltage;  inputs.motorCommands[8].demand = m.vTurret;
                inputs.motorCommands[10].mode = Control::MotorControlMode::Voltage; inputs.motorCommands[10].demand = m.vPivot;
                inputs.motorCommands[11].mode = Control::MotorControlMode::Voltage; inputs.motorCommands[11].demand = m.vFlywheel;
                inputs.motorCommands[12].mode = Control::MotorControlMode::Voltage; inputs.motorCommands[12].demand = m.vFunnel;
                inputs.motorCommands[13].mode = Control::MotorControlMode::Voltage; inputs.motorCommands[13].demand = m.vBasket;
                inputs.motorCommands[14].mode = Control::MotorControlMode::Voltage; inputs.motorCommands[14].demand = m.vFront;
                inputs.motorCommands[15].mode = Control::MotorControlMode::Voltage; inputs.motorCommands[15].demand = m.vBack;

                for (int w = 0; w < 100; ++w) { world.SetSlotDirectInputs(0, inputs); world.Step(0.005); }

                std::vector<glm::dvec3> spawns;
                if (m.multiPreset == 0)
                {
                    spawns = {
                        { 0.05,  0.00, 0.28 },
                        { 0.22, -0.18, 0.28 },
                        { 0.22,  0.18, 0.28 },
                        { 0.14, -0.09, 0.28 },
                        { 0.14,  0.09, 0.28 },
                        { 0.32,  0.00, 0.30 },
                    };
                }
                else
                {
                    spawns = {
                        { 1.00,  0.00, 0.076 },
                        { 1.30, -0.12, 0.076 },
                        { 1.30,  0.12, 0.076 },
                        { 1.65, -0.04, 0.076 },
                    };
                    for (uint32_t sw = 0; sw < Control::SWERVE_MODULE_COUNT; ++sw)
                    {
                        inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(sw)].mode = Control::MotorControlMode::Voltage;
                        inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(sw)].demand = 0.0;
                        inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(sw)].mode = Control::MotorControlMode::Voltage;
                        inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(sw)].demand = 4.0;
                    }
                }
                std::vector<Core::ECS::Core::Entity> balls;
                std::vector<double> maxZs(spawns.size(), 0.0);
                std::vector<double> maxSpds(spawns.size(), 0.0);
                for (const auto& sp : spawns)
                    balls.push_back(world.SpawnFreeGamePiece(WorldNwuToEngine(world, sp), glm::vec3(0.0f)));

                const auto& lockIf = world.GetJoltContext().GetPhysicsSystem().GetBodyLockInterfaceNoLock();
                const auto& narrow = world.GetJoltContext().GetPhysicsSystem().GetNarrowPhaseQuery();
                auto* chassisRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(slot->robot.chassisEntity);
                const JPH::Body* chassisJb = (chassisRb && !chassisRb->bodyID.IsInvalid()) ? lockIf.TryGetBody(chassisRb->bodyID) : nullptr;
                const JPH::Shape* rootShape = chassisJb ? chassisJb->GetShape() : nullptr;
                if (rootShape && rootShape->GetSubType() == JPH::EShapeSubType::OffsetCenterOfMass)
                    rootShape = static_cast<const JPH::OffsetCenterOfMassShape*>(rootShape)->GetInnerShape();
                const JPH::CompoundShape* chassisComp = (rootShape && rootShape->GetType() == JPH::EShapeType::Compound)
                    ? static_cast<const JPH::CompoundShape*>(rootShape) : nullptr;

                for (int s = 0; s < 800; ++s) // 4.0 s
                {
                    if (m.multiPreset != 0 && s == 360)
                    {
                        for (uint32_t sw = 0; sw < Control::SWERVE_MODULE_COUNT; ++sw)
                            inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(sw)].demand = 0.0;
                    }
                    world.SetSlotDirectInputs(0, inputs);
                    world.Step(0.005);
                    for (size_t bi = 0; bi < balls.size(); ++bi)
                    {
                        auto* bGp = scene.GetComponent<Interaction::Components::GamePieceComponent>(balls[bi]);
                        auto* bRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(balls[bi]);
                        auto* bTc = scene.GetComponent<Core::ECS::Components::TransformComponent>(balls[bi]);
                        glm::dvec3 pNwu(0.0);
                        glm::dvec3 vNwu(0.0);
                        if (bGp && bGp->customSolverManaged && bTc)
                        {
                            pNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(bTc->position));
                            vNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(bGp->linearVelocity));
                        }
                        else
                        {
                            const JPH::Body* jb = (bRb && !bRb->bodyID.IsInvalid()) ? lockIf.TryGetBody(bRb->bodyID) : nullptr;
                            if (!jb) continue;
                            const JPH::RVec3 bp = jb->GetPosition();
                            const JPH::Vec3 bv = jb->GetLinearVelocity();
                            pNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(bp.GetX(), bp.GetY(), bp.GetZ()));
                            vNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(bv.GetX(), bv.GetY(), bv.GetZ()));
                        }
                        maxZs[bi] = std::max(maxZs[bi], pNwu.z);
                        maxSpds[bi] = std::max(maxSpds[bi], glm::length(vNwu));
                        if (opts.verbose && (s % 40 == 0 || s == 799))
                        {
                            std::cout << std::fixed << std::setprecision(3)
                                      << "    [t=" << (s + 1) * 0.005 << "s ball#" << bi << "] p=("
                                      << pNwu.x << "," << pNwu.y << "," << pNwu.z << ") v=("
                                      << vNwu.x << "," << vNwu.y << "," << vNwu.z << ")\n";
                        }
                    }
                }
                for (size_t bi = 0; bi < balls.size(); ++bi)
                {
                    auto* bGp = scene.GetComponent<Interaction::Components::GamePieceComponent>(balls[bi]);
                    auto* bRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(balls[bi]);
                    auto* bTc = scene.GetComponent<Core::ECS::Components::TransformComponent>(balls[bi]);
                    const JPH::Body* jb = (bRb && !bRb->bodyID.IsInvalid() && (!bGp || !bGp->customSolverManaged))
                        ? lockIf.TryGetBody(bRb->bodyID) : nullptr;
                    glm::dvec3 pNwu(0.0);
                    if (jb) {
                        const JPH::RVec3 bp = jb->GetPosition();
                        pNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(bp.GetX(), bp.GetY(), bp.GetZ()));
                    } else if (bTc) {
                        pNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(bTc->position));
                    }
                    std::string hitsStr;
                    if (jb && pNwu.z < 0.6)
                    {
                        JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> coll;
                        JPH::CollideShapeSettings cset;
                        cset.mMaxSeparationDistance = 0.005f;
                        narrow.CollideShape(jb->GetShape(), JPH::Vec3::sReplicate(1.0f),
                            jb->GetCenterOfMassTransform(), cset, JPH::RVec3::sZero(), coll);
                        for (const auto& h : coll.mHits)
                        {
                            if (h.mBodyID2 == bRb->bodyID || h.mPenetrationDepth < -0.002f) continue;
                            if (!hitsStr.empty()) hitsStr += ",";
                            hitsStr += resolveBodyName(world, slot, h.mBodyID2, h.mSubShapeID2, chassisComp, balls)
                                + "[pen=" + std::to_string(h.mPenetrationDepth).substr(0, 5) + "]";
                        }
                    }
                    const bool launched = (maxZs[bi] >= 1.0);
                    allPass &= launched;
                    std::cout << std::fixed << std::setprecision(3)
                              << "  ball#" << bi << " -> maxZ=" << maxZs[bi] << " m, maxSpd=" << maxSpds[bi]
                              << " m/s, endPos=(" << pNwu.x << "," << pNwu.y << "," << pNwu.z << ") hits=[" << hitsStr << "]\n";
                }
            }
        }
        std::cout << (allPass ? "[PASS]" : "[FAIL]") << " funnel-trace\n";
        return allPass;
    }

    bool RunReproIntakeHubScenario(const Session::RobotPaths& robotPaths, const RunnerOptions& opts)
    {
        std::cout << "\n=== Scenario: repro-intake-hub ===\n";

        auto readBallNwu = [](Core::SimulationWorld& world, Core::ECS::Core::Entity e,
                              glm::dvec3& outPos, glm::dvec3& outVel) -> bool
        {
            auto& scene = world.GetScene();
            auto* bGp = scene.GetComponent<Interaction::Components::GamePieceComponent>(e);
            auto* bRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(e);
            auto* bTc = scene.GetComponent<Core::ECS::Components::TransformComponent>(e);
            if (!bGp) return false;
            glm::dvec3 pEng(0.0), vEng(0.0);
            if (bGp->customSolverManaged && bTc)
            {
                pEng = glm::dvec3(bTc->position);
                vEng = glm::dvec3(bGp->linearVelocity);
            }
            else if (bRb && !bRb->bodyID.IsInvalid())
            {
                const auto& lockIf = world.GetJoltContext().GetPhysicsSystem().GetBodyLockInterfaceNoLock();
                const JPH::Body* jb = lockIf.TryGetBody(bRb->bodyID);
                if (!jb) return false;
                const JPH::RVec3 bp = jb->GetPosition();
                const JPH::Vec3 bv = jb->GetLinearVelocity();
                pEng = glm::dvec3(bp.GetX(), bp.GetY(), bp.GetZ());
                vEng = glm::dvec3(bv.GetX(), bv.GetY(), bv.GetZ());
            }
            else return false;

            if (world.HasFieldManifest())
            {
                const auto& fm = world.GetFieldManifest();
                outPos = Field::FieldCoords::EngineToWpiNwu(pEng, fm.fieldLengthM, fm.fieldWidthM);
                outVel = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(vEng);
            }
            else
            {
                outPos = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(pEng);
                outVel = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(vEng);
            }
            return true;
        };

        auto toRobotLocalNwu = [](const glm::dvec3& pWorld, const glm::dvec3& rWorld, double yawRad) -> glm::dvec3
        {
            const glm::dvec3 d = pWorld - rWorld;
            const double c = std::cos(yawRad);
            const double s = std::sin(yawRad);
            return glm::dvec3(d.x * c + d.y * s, -d.x * s + d.y * c, pWorld.z);
        };

        auto describeBallContacts = [](Core::SimulationWorld& world, Core::RobotSlot* slot,
                                       Core::ECS::Core::Entity ballE,
                                       const std::vector<Core::ECS::Core::Entity>& allBalls) -> std::string
        {
            auto& scene = world.GetScene();
            auto* bRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(ballE);
            if (!bRb || bRb->bodyID.IsInvalid()) return "";
            const auto& ps = world.GetJoltContext().GetPhysicsSystem();
            const auto& lockIf = ps.GetBodyLockInterfaceNoLock();
            const auto& narrow = ps.GetNarrowPhaseQuery();
            const JPH::Body* jb = lockIf.TryGetBody(bRb->bodyID);
            if (!jb) return "";

            const JPH::CompoundShape* chassisComp = nullptr;
            if (slot)
            {
                if (auto* cRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(slot->robot.chassisEntity))
                {
                    if (const JPH::Body* cjb = lockIf.TryGetBody(cRb->bodyID))
                    {
                        const JPH::Shape* sh = cjb->GetShape();
                        if (sh->GetSubType() == JPH::EShapeSubType::OffsetCenterOfMass)
                            sh = static_cast<const JPH::OffsetCenterOfMassShape*>(sh)->GetInnerShape();
                        if (sh->GetType() == JPH::EShapeType::Compound)
                            chassisComp = static_cast<const JPH::CompoundShape*>(sh);
                    }
                }
            }
            static const char* baseSubNames[] = {
                "Base", "Left_Plate_Funnel", "Right_Plate_Funnel", "arc_Funnel_Ramp1", "arc_Funnel_Ramp2",
                "Bottom_Basket", "Buttom_Basket2", "Turret_Plate__ignore_ball", "Hopper_Wall", "Hopper_Wall2",
                "Right_Funnel_Plate", "Left_Funnel_Plate", "bumper_front", "bumper_back", "bumper_left", "bumper_right"
            };

            JPH::CollideShapeSettings cset;
            cset.mMaxSeparationDistance = 0.008f;
            JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> coll;
            narrow.CollideShape(jb->GetShape(), JPH::Vec3::sReplicate(1.0f),
                jb->GetCenterOfMassTransform(), cset, JPH::RVec3::sZero(), coll);

            std::string out;
            for (const auto& h : coll.mHits)
            {
                if (h.mBodyID2 == bRb->bodyID || h.mPenetrationDepth < -0.006f) continue;
                std::string name;
                for (size_t bi = 0; bi < allBalls.size(); ++bi)
                {
                    auto* orb = scene.GetComponent<Physics::Components::RigidBodyComponent>(allBalls[bi]);
                    if (orb && orb->bodyID == h.mBodyID2) { name = "ball#" + std::to_string(bi); break; }
                }
                if (name.empty() && slot)
                {
                    for (const auto& [lname, le] : slot->robot.linkEntities)
                    {
                        auto* lrb = scene.GetComponent<Physics::Components::RigidBodyComponent>(le);
                        if (lrb && lrb->bodyID == h.mBodyID2)
                        {
                            if (lname == "base_link" && chassisComp)
                            {
                                JPH::SubShapeID rem;
                                uint32_t si = chassisComp->GetSubShapeIndexFromID(h.mSubShapeID2, rem);
                                name = "base_link#" + std::to_string(si);
                                if (si < std::size(baseSubNames)) name += std::string("(") + baseSubNames[si] + ")";
                            }
                            else name = lname;
                            break;
                        }
                    }
                }
                if (name.empty() && world.HasFieldManifest())
                {
                    if (const JPH::Body* fb = lockIf.TryGetBody(h.mBodyID2))
                    {
                        const JPH::RVec3 fp = fb->GetPosition();
                        const auto& fm = world.GetFieldManifest();
                        const glm::dvec3 fNwu = Field::FieldCoords::EngineToWpiNwu(
                            glm::dvec3(fp.GetX(), fp.GetY(), fp.GetZ()), fm.fieldLengthM, fm.fieldWidthM);
                        double bestD = 0.25;
                        for (const auto& c : fm.colliders)
                        {
                            const double d = glm::length(fNwu - c.centerM);
                            if (d < bestD) { bestD = d; name = "field:" + c.name; }
                        }
                        if (name.empty())
                        {
                            std::ostringstream oss;
                            oss << "field@(" << std::fixed << std::setprecision(2) << fNwu.x << "," << fNwu.y << "," << fNwu.z << ")";
                            name = oss.str();
                        }
                    }
                }
                if (name.empty()) name = "ground";
                if (!out.empty()) out += ",";
                std::ostringstream ps;
                ps << name << "[pen=" << std::fixed << std::setprecision(4) << h.mPenetrationDepth << "]";
                out += ps.str();
            }
            return out;
        };

        auto applyGameFrontIntakeOverride = [](Core::SimulationWorld& world)
        {
            auto& scene = world.GetScene();
            for (auto e : scene.Query<Robot::Mechanisms::Components::RollerComponent>())
            {
                auto* rc = scene.GetComponent<Robot::Mechanisms::Components::RollerComponent>(e);
                if (!rc) continue;
                if (rc->radiusM >= 0.045)
                {
                    rc->radiusM = 0.5 * 4.25 * 0.0254;
                    rc->maxDiameterExpansionM = 0.5 * 0.0254;
                    rc->expansionRefRpm = 1500.0;
                    rc->coreRadiusM = 0.5 * 3.5 * 0.0254;
                    rc->effectiveRadiusM = rc->radiusM;
                }
            }
        };

        auto dumpRollers = [](Core::SimulationWorld& world)
        {
            auto& scene = world.GetScene();
            std::cout << "  [Rollers]\n";
            for (auto e : scene.Query<Robot::Mechanisms::Components::RollerComponent>())
            {
                auto* rc = scene.GetComponent<Robot::Mechanisms::Components::RollerComponent>(e);
                if (!rc) continue;
                double fwOmega = 0.0;
                double fwVolt = 0.0;
                if (auto* fw = scene.GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(rc->driverEntity))
                {
                    fwOmega = fw->angularVelocityRadPerSec;
                    fwVolt = fw->appliedVoltage;
                }
                const double rOmega = fwOmega * rc->speedRatio * (rc->inverted ? -1.0 : 1.0);
                const double effR = Robot::Mechanisms::Components::RollerComponent::ComputeEffectiveRadiusM(
                    rc->radiusM, rc->maxDiameterExpansionM, rc->expansionRefRpm, rOmega);
                const double coreR = Robot::Mechanisms::Components::RollerComponent::ComputeEffectiveCoreRadiusM(
                    rc->radiusM, rc->coreRadiusM, rc->rigid);
                const glm::dvec3 locNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(rc->centerLocalM);
                glm::dvec3 chassisNwu = locNwu;
                if (auto* slot0 = world.GetSlot(0))
                {
                    if (auto* ltc = scene.GetComponent<Core::ECS::Components::TransformComponent>(rc->linkEntity))
                    {
                        if (auto* ctc = scene.GetComponent<Core::ECS::Components::TransformComponent>(slot0->robot.chassisEntity))
                        {
                            const glm::vec3 worldEng = ltc->position + ltc->rotation * rc->centerLocalM;
                            const glm::vec3 relEng = glm::inverse(ctc->rotation) * (worldEng - ctc->position);
                            chassisNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(relEng));
                        }
                    }
                }
                std::cout << std::fixed << std::setprecision(4)
                          << "    [" << rc->name << "] r=" << rc->radiusM << " effR=" << effR << " coreR=" << coreR
                          << " len=" << rc->lengthM << " rigid=" << rc->rigid
                          << " k=" << rc->complianceK << " mu=" << rc->frictionMu
                          << " omega=" << std::setprecision(1) << rOmega
                          << " vSurf=" << std::setprecision(2) << (rOmega * effR)
                          << " V=" << fwVolt
                          << " chassisNwu=(" << std::setprecision(3) << chassisNwu.x << "," << chassisNwu.y << "," << chassisNwu.z << ")\n";
            }
        };

        // =========================================================================
        // PART 1: FLOOR INTAKE SWEEP (Std Sidecar vs Game Override, BackIntake sign, Funnel reverse)
        // =========================================================================
        std::cout << "\n--- PART 1: FLOOR INTAKE DRIVE SWEEP ---\n";
        struct IntakeCase {
            const char* name;
            double driveMps;
            double frontV;
            double backV;
            double basketV;
            double funnelV;
            bool gameOverride;
        };
        const IntakeCase intakeCases[] = {
            {"A1_Std_1.5mps_BackNeg_Fun0",       1.5, +12.0, -12.0, -9.6,  0.0, false},
            {"A2_Std_3.0mps_BackNeg_Fun0",       3.0, +12.0, -12.0, -9.6,  0.0, false},
            {"A3_GameOv_1.5mps_4mpsRollers_FunRev", 1.5,  +5.5,  -8.0, -8.0, -8.0, true},
            {"A4_GameOv_3.0mps_4mpsRollers_FunRev", 3.0,  +5.5,  -8.0, -8.0, -8.0, true},
            {"A5_GameOv_1.5mps_FullV_BackNeg",   1.5, +12.0, -12.0, -9.6, -8.0, true},
            {"A6_Std_1.5mps_BackPOS_Fun0",       1.5, +12.0, +12.0, -9.6,  0.0, false},
            {"A7_GameOv_1.5mps_BackPOS_Fun0",    1.5, +12.0, +12.0, -9.6,  0.0, true},
        };
        for (const auto& tc : intakeCases)
        {
            Core::SimulationWorld world;
            std::string err;
            RunnerOptions ro = opts;
            ro.fieldArg = "REBUILT Block_Field";
            if (!SetupWorld(robotPaths, ro, false, world, err))
            {
                std::cerr << "  Setup failed: " << err << "\n";
                return false;
            }
            world.ClearAllGamePieces();
            if (tc.gameOverride) applyGameFrontIntakeOverride(world);

            auto* slot = world.GetSlot(0);
            const glm::dvec3 startPose(1.80, 2.20, 0.002);
            world.TeleportRobot(0, startPose, 0.0, true);

            // Place 6 floor balls directly ahead in 3 rows (center + +/-12cm)
            const std::vector<glm::dvec3> ballSpawns = {
                {2.75, 2.20, 0.0762},
                {3.10, 2.08, 0.0762},
                {3.10, 2.32, 0.0762},
                {3.50, 2.14, 0.0762},
                {3.50, 2.26, 0.0762},
                {3.90, 2.20, 0.0762},
            };
            std::vector<Core::ECS::Core::Entity> balls;
            for (const auto& sp : ballSpawns)
                balls.push_back(world.SpawnFreeGamePiece(WorldNwuToEngine(world, sp), glm::vec3(0.0f)));

            auto makeInputs = [&](double driveMps) {
                Control::SimInputs inp{};
                inp.robotEnabled = true;
                ComputeFieldCentricSwerveCommands(*slot, driveMps, 0.0, 0.0, slot->outputs.gyroYaw, inp);
                auto setV = [&](uint32_t s, double v) {
                    inp.motorCommands[s].mode = Control::MotorControlMode::Voltage;
                    inp.motorCommands[s].demand = v;
                    inp.motorCommands[s].neutralMode = Control::NeutralMode::Coast;
                };
                setV(10, 0.0); // pivot deployed
                setV(11, 0.0); // flywheel off
                setV(12, tc.funnelV);
                setV(13, tc.basketV);
                setV(14, tc.frontV);
                setV(15, tc.backV);
                return inp;
            };

            // Warmup rollers 0.35s stationary
            for (int s = 0; s < 70; ++s) { world.SetSlotDirectInputs(0, makeInputs(0.0)); world.Step(0.005); }
            if (std::string(tc.name) == "A1_Std_1.5mps_BackNeg_Fun0" || std::string(tc.name) == "A3_GameOv_1.5mps_4mpsRollers_FunRev")
                dumpRollers(world);

            // Drive forward for 2.2s, then stop and settle 0.8s while still intaking
            double maxRobotZ = 0.0;
            double maxFwdPushX = 0.0;
            for (int s = 0; s < 600; ++s)
            {
                const double drv = (s < 440) ? tc.driveMps : 0.0;
                world.SetSlotDirectInputs(0, makeInputs(drv));
                world.Step(0.005);
                const glm::dvec3 rPos = GetRobotPosNwu(world, 0);
                maxRobotZ = std::max(maxRobotZ, rPos.z);
                if (opts.verbose && std::string(tc.name) == "A3_GameOv_1.5mps_4mpsRollers_FunRev" && s % 25 == 0)
                {
                    const double rYaw = GetRobotHeadingNwuRad(world, 0);
                    glm::dvec3 bp, bv;
                    if (readBallNwu(world, balls[0], bp, bv))
                    {
                        const glm::dvec3 loc = toRobotLocalNwu(bp, rPos, rYaw);
                        std::cout << std::fixed << std::setprecision(3)
                                  << "    [t=" << s * 0.005 << "s] rob=(" << rPos.x << "," << rPos.y << "," << rPos.z
                                  << ") b0_loc=(" << loc.x << "," << loc.y << "," << loc.z
                                  << ") v=(" << bv.x << "," << bv.y << "," << bv.z << ")\n";
                    }
                }
            }

            const glm::dvec3 rPos = GetRobotPosNwu(world, 0);
            const double rYaw = GetRobotHeadingNwuRad(world, 0);
            int captured = 0, pushedAway = 0, stuckIntake = 0, underChassis = 0, other = 0;
            std::string failDetails;
            for (size_t i = 0; i < balls.size(); ++i)
            {
                glm::dvec3 bp, bv;
                if (!readBallNwu(world, balls[i], bp, bv)) continue;
                const glm::dvec3 loc = toRobotLocalNwu(bp, rPos, rYaw);
                maxFwdPushX = std::max(maxFwdPushX, loc.x);
                const bool inBasket = (loc.x >= -0.32 && loc.x <= 0.42 && std::abs(loc.y) <= 0.34 && loc.z >= 0.17);
                const bool inIntake = (loc.x > 0.42 && loc.x <= 0.75 && std::abs(loc.y) <= 0.34);
                const bool under = (loc.x >= -0.45 && loc.x <= 0.55 && std::abs(loc.y) <= 0.40 && loc.z < 0.13);
                if (inBasket) ++captured;
                else if (inIntake) ++stuckIntake;
                else if (under) ++underChassis;
                else if (loc.x > 0.75) ++pushedAway;
                else ++other;

                if (!inBasket)
                {
                    std::ostringstream oss;
                    oss << " b" << i << "@loc(" << std::fixed << std::setprecision(2)
                        << loc.x << "," << loc.y << "," << loc.z << ") hits=["
                        << describeBallContacts(world, slot, balls[i], balls) << "]";
                    failDetails += oss.str();
                }
            }
            std::cout << "  [" << tc.name << "] captured=" << captured << "/" << balls.size()
                      << " stuckIntake=" << stuckIntake << " pushedAway=" << pushedAway
                      << " underChassis=" << underChassis << " other=" << other
                      << " robEndX=" << std::fixed << std::setprecision(2) << rPos.x
                      << " maxRobZ=" << std::setprecision(3) << maxRobotZ << "\n";
            if (!failDetails.empty()) std::cout << "    missed:" << failDetails << "\n";
        }

        // =========================================================================
        // PART 2: BASKET -> FUNNEL -> SHOOTER (Single offsets, 6-wide, 8-preloads, FunnelRev -> Shoot)
        // =========================================================================
        std::cout << "\n--- PART 2: BASKET -> FUNNEL -> SHOOTER ---\n";
        {
            // B1: Single ball at 7 lateral offsets across basket
            std::cout << "  [B1_SingleBallLateralOffsets]\n";
            const double yOffsets[] = {-0.22, -0.15, -0.08, 0.0, +0.08, +0.15, +0.22};
            for (double yOff : yOffsets)
            {
                Core::SimulationWorld world;
                std::string err;
                if (!SetupWorldNoField(robotPaths, opts, world, err)) return false;
                world.TeleportRobot(0, glm::dvec3(0.0, 0.0, 0.002), 0.0, true);
                auto* slot = world.GetSlot(0);
                Control::SimInputs inp{};
                inp.robotEnabled = true;
                auto setV = [&](uint32_t s, double v) {
                    inp.motorCommands[s].mode = Control::MotorControlMode::Voltage;
                    inp.motorCommands[s].demand = v;
                    inp.motorCommands[s].neutralMode = Control::NeutralMode::Coast;
                };
                setV(11, +12.0); setV(12, +9.0); setV(13, -9.6); setV(14, +12.0); setV(15, -12.0);
                for (int s = 0; s < 80; ++s) { world.SetSlotDirectInputs(0, inp); world.Step(0.005); }
                auto b = world.SpawnFreeGamePiece(WorldNwuToEngine(world, {0.18, yOff, 0.27}), glm::vec3(0.0f));
                double maxZ = 0.0, launchT = -1.0;
                for (int s = 0; s < 600; ++s)
                {
                    world.SetSlotDirectInputs(0, inp);
                    world.Step(0.005);
                    glm::dvec3 bp, bv;
                    if (readBallNwu(world, b, bp, bv))
                    {
                        maxZ = std::max(maxZ, bp.z);
                        if (launchT < 0.0 && bp.z >= 1.0) launchT = (s + 1) * 0.005;
                    }
                }
                glm::dvec3 bp, bv;
                readBallNwu(world, b, bp, bv);
                std::vector<Core::ECS::Core::Entity> bs{b};
                std::cout << std::fixed << std::setprecision(3)
                          << "    yOff=" << yOff << " -> launched=" << (maxZ >= 1.0 ? "YES" : "NO ")
                          << " t=" << launchT << "s maxZ=" << maxZ
                          << " end=(" << bp.x << "," << bp.y << "," << bp.z << ")";
                if (maxZ < 1.0) std::cout << " hits=[" << describeBallContacts(world, slot, b, bs) << "]";
                std::cout << "\n";
            }

            // B2: 8 hex-packed preloads: Intake+FunnelRev (1.5s) then Shoot (5.0s) vs Direct Shoot (5.0s)
            struct FunnelCase { const char* name; double preIntakeFunnelV; int count; bool driveWhileShooting; };
            const FunnelCase funnelCases[] = {
                {"B2a_8Preloads_DirectShoot",          0.0,  8, false},
                {"B2b_8Preloads_PreIntakeFunnelRev",  -8.0,  8, false},
                {"B2c_8Preloads_PreIntakeFunnel0",     0.0,  8, false},
                {"B2d_12Balls_DirectShoot",            0.0, 12, false},
                {"B2e_8Preloads_DriveWhileShooting",   0.0,  8, true},
            };
            for (const auto& fc : funnelCases)
            {
                Core::SimulationWorld world;
                std::string err;
                if (!SetupWorldNoField(robotPaths, opts, world, err)) return false;
                world.TeleportRobot(0, glm::dvec3(0.0, 0.0, 0.002), 0.0, true);
                auto* slot = world.GetSlot(0);
                std::vector<Core::ECS::Core::Entity> balls;
                const double xRows[] = {-0.01, 0.13, 0.27, 0.06};
                const double yCols[] = {-0.15, 0.0, +0.15};
                for (int i = 0; i < fc.count; ++i)
                {
                    int r = i / 3;
                    int c = i % 3;
                    double z = (r < 3) ? 0.265 : 0.415;
                    double x = xRows[r % 4];
                    double y = yCols[c] + ((r % 2) ? 0.02 : -0.02);
                    balls.push_back(world.SpawnFreeGamePiece(WorldNwuToEngine(world, {x, y, z}), glm::vec3(0.0f)));
                }
                auto setAll = [&](double drvVx, double omega, double flyV, double funV, double bskV, double frV, double bkV) {
                    Control::SimInputs inp{};
                    inp.robotEnabled = true;
                    if (drvVx != 0.0 || omega != 0.0)
                        ComputeFieldCentricSwerveCommands(*slot, drvVx, 0.0, omega, slot->outputs.gyroYaw, inp);
                    auto setV = [&](uint32_t s, double v) {
                        inp.motorCommands[s].mode = Control::MotorControlMode::Voltage;
                        inp.motorCommands[s].demand = v;
                        inp.motorCommands[s].neutralMode = Control::NeutralMode::Coast;
                    };
                    setV(11, flyV); setV(12, funV); setV(13, bskV); setV(14, frV); setV(15, bkV);
                    return inp;
                };
                if (std::string(fc.name).find("PreIntake") != std::string::npos)
                {
                    for (int s = 0; s < 300; ++s)
                    {
                        world.SetSlotDirectInputs(0, setAll(0.0, 0.0, +12.0, fc.preIntakeFunnelV, -8.0, +8.0, -8.0));
                        world.Step(0.005);
                    }
                }
                std::vector<double> maxZ(balls.size(), 0.0);
                for (int s = 0; s < 1000; ++s)
                {
                    double drv = fc.driveWhileShooting ? 1.5 : 0.0;
                    double om = fc.driveWhileShooting ? 1.2 : 0.0;
                    world.SetSlotDirectInputs(0, setAll(drv, om, +12.0, +9.0, -9.6, +8.0, -8.0));
                    world.Step(0.005);
                    for (size_t i = 0; i < balls.size(); ++i)
                    {
                        glm::dvec3 bp, bv;
                        if (readBallNwu(world, balls[i], bp, bv)) maxZ[i] = std::max(maxZ[i], bp.z);
                    }
                }
                const glm::dvec3 rPos = GetRobotPosNwu(world, 0);
                const double rYaw = GetRobotHeadingNwuRad(world, 0);
                int launched = 0;
                std::string stuckDetails;
                for (size_t i = 0; i < balls.size(); ++i)
                {
                    if (maxZ[i] >= 1.0) { ++launched; continue; }
                    glm::dvec3 bp, bv;
                    readBallNwu(world, balls[i], bp, bv);
                    glm::dvec3 bw(0.0);
                    if (auto* bRb = world.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(balls[i]))
                    {
                        const auto& lockIf = world.GetJoltContext().GetPhysicsSystem().GetBodyLockInterfaceNoLock();
                        if (const JPH::Body* jb = lockIf.TryGetBody(bRb->bodyID))
                        {
                            const JPH::Vec3 jw = jb->GetAngularVelocity();
                            bw = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(jw.GetX(), jw.GetY(), jw.GetZ()));
                        }
                    }
                    const glm::dvec3 loc = toRobotLocalNwu(bp, rPos, rYaw);
                    std::ostringstream oss;
                    oss << "\n      b#" << i << " maxZ=" << std::fixed << std::setprecision(3) << maxZ[i]
                        << " loc=(" << loc.x << "," << loc.y << "," << loc.z << ")"
                        << " v=(" << bv.x << "," << bv.y << "," << bv.z << ")"
                        << " w=(" << std::setprecision(1) << bw.x << "," << bw.y << "," << bw.z << ")"
                        << " hits=[" << describeBallContacts(world, slot, balls[i], balls) << "]";
                    stuckDetails += oss.str();
                }
                std::cout << "  [" << fc.name << "] launched=" << launched << "/" << balls.size() << stuckDetails << "\n";
            }
        }

        // =========================================================================
        // PART 3: HUB JAMMING REPRODUCTION (Blue Hub & Red Hub on REBUILT Block_Field)
        // =========================================================================
        std::cout << "\n--- PART 3: HUB JAMMING REPRODUCTION (REBUILT Block_Field) ---\n";
        auto runHubBurst = [&](const char* label, bool isBlue, int numBalls, double cadenceS,
                               bool gridSingleTest)
        {
            Core::SimulationWorld world;
            std::string err;
            RunnerOptions ro = opts;
            ro.fieldArg = "REBUILT Block_Field";
            if (!SetupWorld(robotPaths, ro, false, world, err))
            {
                std::cerr << "  Setup failed: " << err << "\n";
                return;
            }
            world.ClearAllGamePieces();
            if (auto* mc = world.GetMatchController()) mc->StartMatch();
            // Move robot far away from hub
            world.TeleportRobot(0, glm::dvec3(1.5, 1.5, 0.002), 0.0, true);

            // Find hub center from field manifest
            const auto& fm = world.GetFieldManifest();
            glm::dvec3 hubCenter(4.5308, 3.8416, 1.65);
            if (!isBlue)
            {
                for (const auto& z : fm.scoringZones)
                {
                    if (z.alliance == "Red" && z.type == "PieceEntersZone")
                    {
                        hubCenter = glm::dvec3(z.centerM.x + 0.47, z.centerM.y, 1.65);
                        break;
                    }
                }
                // Refine using Red Hub Top Mesh if present
                for (const auto& c : fm.colliders)
                {
                    if (c.name.find("Hub Top Mesh") != std::string::npos && c.centerM.x > fm.fieldLengthM * 0.5)
                    {
                        hubCenter = glm::dvec3(c.centerM.x, c.centerM.y, 1.65);
                        break;
                    }
                }
            }
            else
            {
                for (const auto& c : fm.colliders)
                {
                    if (c.name == "Hub Top Mesh" && c.centerM.x < fm.fieldLengthM * 0.5)
                    {
                        hubCenter = glm::dvec3(c.centerM.x, c.centerM.y, 1.65);
                        break;
                    }
                }
            }

            const double dirSign = isBlue ? +1.0 : -1.0; // Blue exits +X, Red exits -X
            int spawned = 0;
            const int cadenceSteps = std::max(1, static_cast<int>(std::round(cadenceS / 0.005)));
            const int totalSteps = numBalls * cadenceSteps + 1000; // +5s settle after last ball
            Control::SimInputs idle{};
            idle.robotEnabled = true;

            std::vector<Core::ECS::Core::Entity> hubBalls;
            for (int s = 0; s < totalSteps; ++s)
            {
                if (spawned < numBalls && (s % cadenceSteps == 0))
                {
                    double dx = 0.0, dy = 0.0;
                    if (gridSingleTest)
                    {
                        int gx = (spawned % 3) - 1;
                        int gy = (spawned / 3) - 1;
                        dx = gx * 0.16;
                        dy = gy * 0.16;
                    }
                    else
                    {
                        // Realistic shot scatter inside the ~0.7m hub throat
                        dx = ((spawned % 5) - 2) * 0.07;
                        dy = (((spawned * 3) % 5) - 2) * 0.08;
                    }
                    const glm::dvec3 pos(hubCenter.x + dx, hubCenter.y + dy, 1.95);
                    const glm::dvec3 vel(dirSign * 2.2, 0.0, -4.0);
                    const glm::vec3 vEng = glm::vec3(Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(vel));
                    hubBalls.push_back(world.SpawnFreeGamePiece(WorldNwuToEngine(world, pos), vEng));
                    ++spawned;
                }
                world.SetSlotDirectInputs(0, idle);
                world.Step(0.005);
            }

            const auto& ents = hubBalls;
            int exited = 0, stuckInHub = 0, bouncedOut = 0;
            std::string stuckReport;
            for (size_t i = 0; i < ents.size(); ++i)
            {
                glm::dvec3 bp, bv;
                if (!readBallNwu(world, ents[i], bp, bv)) continue;
                const bool inHubXY = (std::abs(bp.x - hubCenter.x) < 0.72 && std::abs(bp.y - hubCenter.y) < 0.72);
                const bool inHubZ = (bp.z > 0.65 && bp.z < 1.95);
                const bool passedExit = isBlue ? (bp.x > hubCenter.x + 0.65) : (bp.x < hubCenter.x - 0.65);
                if (inHubXY && inHubZ)
                {
                    ++stuckInHub;
                    std::ostringstream oss;
                    oss << "\n      STUCK ball#" << i
                        << " pos=(" << std::fixed << std::setprecision(3) << bp.x << "," << bp.y << "," << bp.z << ")"
                        << " vel=(" << bv.x << "," << bv.y << "," << bv.z << ")"
                        << " hits=[" << describeBallContacts(world, nullptr, ents[i], ents) << "]";
                    stuckReport += oss.str();
                }
                else if (passedExit)
                {
                    ++exited;
                }
                else
                {
                    ++bouncedOut;
                }
            }
            const int score = world.GetMatchController()
                ? (isBlue ? world.GetMatchController()->Scoring().BlueScore()
                          : world.GetMatchController()->Scoring().RedScore())
                : -1;
            std::cout << "  [" << label << "] hub=(" << std::fixed << std::setprecision(2)
                      << hubCenter.x << "," << hubCenter.y << ") spawned=" << spawned
                      << " scored=" << score << " exited=" << exited
                      << " bouncedOut=" << bouncedOut << " STUCK_IN_HUB=" << stuckInHub
                      << stuckReport << "\n";
        };

        runHubBurst("C1_BlueHub_9Grid_Slow1.2s", true,  9, 1.20, true);
        runHubBurst("C2_BlueHub_16Burst_4bps",   true, 16, 0.25, false);
        runHubBurst("C3_BlueHub_24Burst_6bps",   true, 24, 0.16, false);
        runHubBurst("C4_RedHub_16Burst_4bps",    false, 16, 0.25, false);

        // =========================================================================
        // PART 4: REALISTIC FIELD BALL PILE INTAKE & FULL-BASKET STRESS
        // =========================================================================
        std::cout << "\n--- PART 4: DENSE FIELD BALL PILE & REALISTIC INTAKE STRESS ---\n";
        struct PileCase {
            const char* name;
            double driveMps;
            double frontV;
            double backV;
            double basketV;
            double funnelV;
            bool gameOverride;
            bool preFillBasket;
        };
        const PileCase pileCases[] = {
            {"D1_CenterPatch_Std_1.5mps",          1.5, +12.0, -12.0, -9.6,  0.0, false, false},
            {"D2_CenterPatch_GameOv_1.5mps_FunRev",1.5,  +5.5, -12.0, -11.1, -9.5, true, false},
            {"D3_CenterPatch_GameOv_3.0mps_FunRev",3.0,  +5.5, -12.0, -11.1, -9.5, true, false},
            {"D4_CenterPatch_Std_0.6mps_SlowCrawl",0.6, +12.0, -12.0, -9.6,  0.0, false, false},
            {"D5_CenterPatch_GameOv_0.6mps_Slow",  0.6,  +5.5, -12.0, -11.1, -9.5, true, false},
            {"D6_CenterPatch_GameOv_1.5mps_Pre8",  1.5,  +5.5, -12.0, -11.1, -9.5, true, true},
        };
        for (const auto& pc : pileCases)
        {
            Core::SimulationWorld world;
            std::string err;
            RunnerOptions ro = opts;
            ro.fieldArg = "REBUILT Block_Field";
            if (!SetupWorld(robotPaths, ro, false, world, err)) return false;
            if (pc.gameOverride) applyGameFrontIntakeOverride(world);

            auto* slot = world.GetSlot(0);
            // Center ball grid on REBUILT Block_Field starts around x=7.34, y=1.5..6.2
            world.TeleportRobot(0, glm::dvec3(6.35, 3.84, 0.002), 0.0, true);
            if (pc.preFillBasket)
            {
                const double xRows[] = {-0.01, 0.125, 0.260};
                const double yCols[] = {-0.156, 0.0, +0.156};
                int n = 0;
                for (int r = 0; r < 3 && n < 8; ++r)
                    for (int c = 0; c < 3 && n < 8; ++c)
                        world.SpawnFreeGamePiece(WorldNwuToEngine(world, {6.35 + xRows[r], 3.84 + yCols[c], 0.255}), glm::vec3(0.0f)), ++n;
            }

            auto makeInputs = [&](double drv) {
                Control::SimInputs inp{};
                inp.robotEnabled = true;
                ComputeFieldCentricSwerveCommands(*slot, drv, 0.0, 0.0, slot->outputs.gyroYaw, inp);
                auto setV = [&](uint32_t s, double v) {
                    inp.motorCommands[s].mode = Control::MotorControlMode::Voltage;
                    inp.motorCommands[s].demand = v;
                    inp.motorCommands[s].neutralMode = Control::NeutralMode::Coast;
                };
                setV(10, 0.0); setV(11, 0.0);
                setV(12, pc.funnelV); setV(13, pc.basketV); setV(14, pc.frontV); setV(15, pc.backV);
                return inp;
            };
            for (int s = 0; s < 60; ++s) { world.SetSlotDirectInputs(0, makeInputs(0.0)); world.Step(0.005); }
            double maxRobZ = 0.0;
            double maxBallSpd = 0.0;
            for (int s = 0; s < 600; ++s)
            {
                const double drv = (s < 460) ? pc.driveMps : 0.0;
                world.SetSlotDirectInputs(0, makeInputs(drv));
                world.Step(0.005);
                maxRobZ = std::max(maxRobZ, GetRobotPosNwu(world, 0).z);
                if (s % 20 == 0)
                {
                    auto st = SampleBalls(world);
                    maxBallSpd = std::max(maxBallSpd, st.maxSpeedMps);
                }
            }
            const glm::dvec3 rPos = GetRobotPosNwu(world, 0);
            const double rYaw = GetRobotHeadingNwuRad(world, 0);
            int inBasket = 0, stuckInIntake = 0, underChassis = 0, pushedForward = 0, poppedHigh = 0;
            std::vector<Core::ECS::Core::Entity> allPieces = world.GetManagedPieceEntities();
            for (auto e : world.GetFreePieceEntities()) allPieces.push_back(e);
            for (auto e : allPieces)
            {
                glm::dvec3 bp, bv;
                if (!readBallNwu(world, e, bp, bv)) continue;
                const glm::dvec3 loc = toRobotLocalNwu(bp, rPos, rYaw);
                if (loc.x >= -0.35 && loc.x <= 0.42 && std::abs(loc.y) <= 0.34 && loc.z >= 0.16 && loc.z <= 0.70) ++inBasket;
                else if (loc.x > 0.42 && loc.x <= 0.75 && std::abs(loc.y) <= 0.34 && loc.z >= 0.12 && loc.z <= 0.55) ++stuckInIntake;
                else if (loc.x >= -0.45 && loc.x <= 0.55 && std::abs(loc.y) <= 0.38 && loc.z < 0.13) ++underChassis;
                else if (loc.x > 0.75 && loc.x < 2.20 && std::abs(loc.y) <= 0.55 && glm::length(bv) > 0.15) ++pushedForward;
                if (bp.z > 0.75) ++poppedHigh;
            }
            std::cout << "  [" << pc.name << "] robX=" << std::fixed << std::setprecision(2) << rPos.x
                      << " maxRobZ=" << std::setprecision(3) << maxRobZ
                      << " inBasket=" << inBasket << " stuckIntake=" << stuckInIntake
                      << " underChassis=" << underChassis << " pushedFwd=" << pushedForward
                      << " maxBallSpd=" << std::setprecision(2) << maxBallSpd << "\n";
        }

        // =========================================================================
        // PART 5: DEEP HUB JAMMING STRESS (Realistic AutoAim Shots, Backboard Rebounds, Cross-Angles, Exit Pileup)
        // =========================================================================
        std::cout << "\n--- PART 5: DEEP HUB JAMMING STRESS ---\n";
        struct HubShotCase {
            const char* name;
            bool isBlue;
            int numBalls;
            double cadenceS;
            glm::dvec3 spawnOffset; // offset from hubCenter (z is absolute spawn Z)
            glm::dvec3 launchVel;   // base NWU velocity (x gets flipped for Red)
            double spreadXY;
            bool preloadExitPile;   // spawn 15 balls outside hub exit first
            bool shootFromRobotPos; // launch from alliance zone with realistic arc into hub
            glm::dvec3 shooterPos;  // robot/shooter launch position NWU if shootFromRobotPos
            double launchSpeed;
            double elevDeg;
        };
        const HubShotCase hubCases[] = {
            // 1. Steep high-arc shots dropping straight down (vx=0)
            {"E1_Blue_SteepVertical_24balls",  true, 24, 0.18, {0.0, 0.0, 2.15}, {0.0, 0.0, -4.5}, 0.20, false, false, {}, 0, 0},
            // 2. Backboard bank shots (hitting Back Backboard at x=5.37 so balls bounce -X back up the ramp!)
            {"E2_Blue_BackboardBank_20balls",  true, 20, 0.20, {0.35, 0.0, 2.25}, {3.5, 0.0, -1.5}, 0.22, false, false, {}, 0, 0},
            // 3. Reversing entry velocity (vx = -1.8, hitting high side of ramp under Hub Top Mesh!)
            {"E3_Blue_FrontPinch_20balls",     true, 20, 0.20, {-0.18, 0.0, 1.95}, {-1.5, 0.0, -4.2}, 0.18, false, false, {}, 0, 0},
            // 4. Cross-angle shots from Left Corner (strong -Y velocity hitting Right Wall / Backboard)
            {"E4_Blue_LeftCornerArc_20balls",  true, 20, 0.20, {0.0, 0.0, 0.0}, {}, 0.0, false, true, {2.0, 6.2, 0.65}, 8.35, 60.0},
            // 5. Cross-angle shots from Right Corner (strong +Y velocity hitting Left Wall / Backboard)
            {"E5_Blue_RightCornerArc_20balls", true, 20, 0.20, {0.0, 0.0, 0.0}, {}, 0.0, false, true, {2.0, 1.5, 0.65}, 8.35, 60.0},
            // 6. Center alliance AutoAim-like arc (from Blue2 x=1.5, dist=3.03, v=7.25, elev=61.4 deg)
            {"E6_Blue_CenterAutoAim_30balls",  true, 30, 0.16, {0.0, 0.0, 0.0}, {}, 0.0, false, true, {1.50, 3.84, 0.65}, 7.35, 61.5},
            // 7. Close steep AutoAim-like arc (from x=3.20, v=5.90, elev=70 deg)
            {"E7_Blue_Close70degArc_30balls",  true, 30, 0.16, {0.0, 0.0, 0.0}, {}, 0.0, false, true, {3.20, 3.84, 0.65}, 6.10, 70.0},
            // 8. Heavy 45-ball dump with balls already piled outside the hub exit (tests 1-way exit latch!)
            {"E8_Blue_45Dump_WithExitPile",    true, 45, 0.12, {0.0, 0.0, 2.05}, {1.2, 0.0, -4.0}, 0.22, true,  false, {}, 0, 0},
            // 9. Slow roll / low-speed drop just above rim onto ramp (gentle entry into throat)
            {"E9_Blue_LowSpeedDrop_16balls",   true, 16, 0.25, {-0.15, 0.0, 1.92}, {0.0, 0.0, -0.5}, 0.22, false, false, {}, 0, 0},
            // 10. Red Hub mirror of E8 with exit pile
            {"E10_Red_35Dump_WithExitPile",    false, 35, 0.14, {0.0, 0.0, 2.05}, {1.2, 0.0, -4.0}, 0.22, true,  false, {}, 0, 0},
        };
        for (const auto& hc : hubCases)
        {
            Core::SimulationWorld world;
            std::string err;
            RunnerOptions ro = opts;
            ro.fieldArg = "REBUILT Block_Field";
            if (!SetupWorld(robotPaths, ro, false, world, err)) return false;
            world.ClearAllGamePieces();
            if (auto* mc = world.GetMatchController()) mc->StartMatch();
            world.TeleportRobot(0, glm::dvec3(0.8, 0.8, 0.002), 0.0, true);

            const auto& fm = world.GetFieldManifest();
            glm::dvec3 hubCenter(4.5308, 3.8416, 1.835);
            for (const auto& c : fm.colliders)
            {
                if (c.name.find("Hub Top Mesh") != std::string::npos)
                {
                    if ((hc.isBlue && c.centerM.x < fm.fieldLengthM * 0.5) ||
                        (!hc.isBlue && c.centerM.x > fm.fieldLengthM * 0.5))
                    {
                        hubCenter = glm::dvec3(c.centerM.x, c.centerM.y, 1.835);
                        break;
                    }
                }
            }
            const double dirSign = hc.isBlue ? +1.0 : -1.0;

            std::vector<Core::ECS::Core::Entity> hubBalls;
            if (hc.preloadExitPile)
            {
                // Place a pile of balls right outside the 1-way exit chute
                for (int r = 0; r < 3; ++r)
                {
                    for (int c = -2; c <= 2; ++c)
                    {
                        const double ex = hubCenter.x + dirSign * (0.72 + r * 0.16);
                        const double ey = hubCenter.y + c * 0.16;
                        hubBalls.push_back(world.SpawnFreeGamePiece(WorldNwuToEngine(world, {ex, ey, 0.076}), glm::vec3(0.0f)));
                    }
                }
            }

            const int cadenceSteps = std::max(1, static_cast<int>(std::round(hc.cadenceS / 0.005)));
            const int totalSteps = hc.numBalls * cadenceSteps + 1200; // +6s settle
            int spawned = 0;
            Control::SimInputs idle{};
            idle.robotEnabled = true;

            for (int s = 0; s < totalSteps; ++s)
            {
                if (spawned < hc.numBalls && (s % cadenceSteps == 0))
                {
                    if (hc.shootFromRobotPos)
                    {
                        const double azJitter = (((spawned % 5) - 2) * 0.03);
                        const double spdJitter = (((spawned * 3) % 5) - 2) * 0.12;
                        const glm::dvec2 toHub(hubCenter.x - hc.shooterPos.x, hubCenter.y - hc.shooterPos.y);
                        const double az = std::atan2(toHub.y, toHub.x) + azJitter;
                        const double el = hc.elevDeg * kPi / 180.0;
                        const double spd = hc.launchSpeed + spdJitter;
                        const glm::dvec3 vel(spd * std::cos(el) * std::cos(az),
                                             spd * std::cos(el) * std::sin(az),
                                             spd * std::sin(el));
                        const glm::vec3 vEng = glm::vec3(Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(vel));
                        hubBalls.push_back(world.SpawnFreeGamePiece(WorldNwuToEngine(world, hc.shooterPos), vEng));
                    }
                    else
                    {
                        const double dx = (((spawned % 5) - 2) / 2.0) * hc.spreadXY;
                        const double dy = ((((spawned * 3) % 5) - 2) / 2.0) * hc.spreadXY;
                        const glm::dvec3 pos(hubCenter.x + dirSign * hc.spawnOffset.x + dx,
                                             hubCenter.y + hc.spawnOffset.y + dy,
                                             hc.spawnOffset.z);
                        const glm::dvec3 vel(dirSign * hc.launchVel.x, hc.launchVel.y, hc.launchVel.z);
                        const glm::vec3 vEng = glm::vec3(Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(vel));
                        hubBalls.push_back(world.SpawnFreeGamePiece(WorldNwuToEngine(world, pos), vEng));
                    }
                    ++spawned;
                }
                world.SetSlotDirectInputs(0, idle);
                world.Step(0.005);
            }

            const auto& ents = hubBalls;
            const size_t startIdx = hc.preloadExitPile ? 15 : 0;
            int exited = 0, stuckInHub = 0, missedRim = 0;
            std::string stuckReport;
            for (size_t i = startIdx; i < ents.size(); ++i)
            {
                glm::dvec3 bp, bv;
                if (!readBallNwu(world, ents[i], bp, bv)) continue;
                const bool inHubXY = (std::abs(bp.x - hubCenter.x) < 0.68 && std::abs(bp.y - hubCenter.y) < 0.68);
                const bool inHubZ = (bp.z > 0.65 && bp.z < 2.10);
                const bool passedExit = hc.isBlue ? (bp.x > hubCenter.x + 0.60) : (bp.x < hubCenter.x - 0.60);
                if (inHubXY && inHubZ)
                {
                    ++stuckInHub;
                    if (stuckInHub <= 8)
                    {
                        std::ostringstream oss;
                        oss << "\n      STUCK ball#" << i
                            << " pos=(" << std::fixed << std::setprecision(3) << bp.x << "," << bp.y << "," << bp.z << ")"
                            << " vel=(" << bv.x << "," << bv.y << "," << bv.z << ")"
                            << " hits=[" << describeBallContacts(world, nullptr, ents[i], ents) << "]";
                        stuckReport += oss.str();
                    }
                }
                else if (passedExit) ++exited;
                else ++missedRim;
            }
            const int score = world.GetMatchController()
                ? (hc.isBlue ? world.GetMatchController()->Scoring().BlueScore()
                             : world.GetMatchController()->Scoring().RedScore())
                : -1;
            std::cout << "  [" << hc.name << "] spawned=" << spawned
                      << " scored=" << score << " exited=" << exited
                      << " missedRim=" << missedRim << " STUCK_IN_HUB=" << stuckInHub
                      << stuckReport << "\n";
        }

        std::cout << "=== End repro-intake-hub ===\n";
        return true;
    }

    bool RunReproDeepScenario(const Session::RobotPaths& robotPaths, const RunnerOptions& opts)
    {
        std::cout << "\n=== Scenario: repro-deep ===\n";
        auto readBallNwu = [](Core::SimulationWorld& world, Core::ECS::Core::Entity e,
                              glm::dvec3& outPos, glm::dvec3& outVel) -> bool
        {
            auto& scene = world.GetScene();
            auto* bGp = scene.GetComponent<Interaction::Components::GamePieceComponent>(e);
            auto* bRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(e);
            auto* bTc = scene.GetComponent<Core::ECS::Components::TransformComponent>(e);
            if (!bGp) return false;
            glm::dvec3 pEng(0.0), vEng(0.0);
            if (bGp->customSolverManaged && bTc)
            {
                pEng = glm::dvec3(bTc->position);
                vEng = glm::dvec3(bGp->linearVelocity);
            }
            else if (bRb && !bRb->bodyID.IsInvalid())
            {
                const auto& lockIf = world.GetJoltContext().GetPhysicsSystem().GetBodyLockInterfaceNoLock();
                const JPH::Body* jb = lockIf.TryGetBody(bRb->bodyID);
                if (!jb) return false;
                const JPH::RVec3 bp = jb->GetPosition();
                const JPH::Vec3 bv = jb->GetLinearVelocity();
                pEng = glm::dvec3(bp.GetX(), bp.GetY(), bp.GetZ());
                vEng = glm::dvec3(bv.GetX(), bv.GetY(), bv.GetZ());
            }
            else return false;
            if (world.HasFieldManifest())
            {
                const auto& fm = world.GetFieldManifest();
                outPos = Field::FieldCoords::EngineToWpiNwu(pEng, fm.fieldLengthM, fm.fieldWidthM);
                outVel = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(vEng);
            }
            else
            {
                outPos = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(pEng);
                outVel = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(vEng);
            }
            return true;
        };

        // 1. TRACE FLOOR BALL INTAKE IN CENTER PATCH (1st row of patch balls)
        std::cout << "\n--- DEEP 1: TRACE CENTER PATCH BALLS BEING PUSHED FORWARD ---\n";
        {
            Core::SimulationWorld world;
            std::string err;
            RunnerOptions ro = opts;
            ro.fieldArg = "REBUILT Block_Field";
            if (!SetupWorld(robotPaths, ro, false, world, err)) return false;
            auto* slot = world.GetSlot(0);
            world.TeleportRobot(0, glm::dvec3(6.35, 3.84, 0.002), 0.0, true);
            auto makeInputs = [&](double drv) {
                Control::SimInputs inp{};
                inp.robotEnabled = true;
                ComputeFieldCentricSwerveCommands(*slot, drv, 0.0, 0.0, slot->outputs.gyroYaw, inp);
                auto setV = [&](uint32_t s, double v) {
                    inp.motorCommands[s].mode = Control::MotorControlMode::Voltage;
                    inp.motorCommands[s].demand = v;
                    inp.motorCommands[s].neutralMode = Control::NeutralMode::Coast;
                };
                setV(10, 0.0); setV(11, 0.0); setV(12, 0.0); setV(13, -9.6); setV(14, +12.0); setV(15, -12.0);
                return inp;
            };
            for (int s = 0; s < 60; ++s) { world.SetSlotDirectInputs(0, makeInputs(0.0)); world.Step(0.005); }
            // Find 4 nearest balls directly in front of the robot (y near 3.84, x > 7.0)
            std::vector<std::pair<double, Core::ECS::Core::Entity>> frontBalls;
            std::vector<Core::ECS::Core::Entity> allPieces = world.GetManagedPieceEntities();
            for (auto e : world.GetFreePieceEntities()) allPieces.push_back(e);
            for (auto e : allPieces)
            {
                glm::dvec3 bp, bv;
                if (!readBallNwu(world, e, bp, bv)) continue;
                if (bp.x > 7.0 && bp.x < 7.8 && std::abs(bp.y - 3.84) < 0.25)
                    frontBalls.push_back({bp.x, e});
            }
            std::sort(frontBalls.begin(), frontBalls.end(), [](auto& a, auto& b){ return a.first < b.first; });
            if (frontBalls.size() > 6) frontBalls.resize(6);
            std::cout << "  Tracking " << frontBalls.size() << " leading center-patch balls:\n";
            for (size_t i = 0; i < frontBalls.size(); ++i)
            {
                glm::dvec3 bp, bv;
                readBallNwu(world, frontBalls[i].second, bp, bv);
                std::cout << std::fixed << std::setprecision(3) << "    track#" << i << " init=(" << bp.x << "," << bp.y << "," << bp.z << ")\n";
            }

            // Track analytic contact handoff stats
            for (int s = 0; s < 350; ++s)
            {
                world.SetSlotDirectInputs(0, makeInputs(1.5));
                world.Step(0.005);
                if (s >= 66 && s <= 110) // 5ms tick-by-tick t=0.330..0.550s for b0!
                {
                    const glm::dvec3 rp = GetRobotPosNwu(world, 0);
                    glm::dvec3 bp, bv;
                    if (!frontBalls.empty() && readBallNwu(world, frontBalls[0].second, bp, bv))
                    {
                        auto* gp0 = world.GetScene().GetComponent<Interaction::Components::GamePieceComponent>(frontBalls[0].second);
                        const glm::dvec3 expNwu = gp0 && world.HasFieldManifest()
                            ? Field::FieldCoords::EngineToWpiNwu(glm::dvec3(gp0->analyticExpectedPos),
                                world.GetFieldManifest().fieldLengthM, world.GetFieldManifest().fieldWidthM)
                            : glm::dvec3(0.0);
                        const glm::dvec3 endVNwu = gp0
                            ? Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(gp0->analyticEndVel))
                            : glm::dvec3(0.0);
                        const double driftMm = gp0 ? glm::length(bp - expNwu) * 1000.0 : 0.0;
                        std::cout << std::fixed << std::setprecision(3)
                                  << "  [5ms t=" << s * 0.005 << "] b0 dx=" << (bp.x - rp.x) << " z=" << bp.z
                                  << " v=(" << bv.x << "," << bv.z << ")"
                                  << " ana=" << (gp0 ? (int)gp0->hasAnalyticChannelState : -1)
                                  << " expZ=" << expNwu.z << " endV=(" << endVNwu.x << "," << endVNwu.z << ")"
                                  << " driftMm=" << std::setprecision(2) << driftMm << "\n";
                    }
                }
            }
        }

        // 1B. REPRODUCE 1-WAY BALL EXIT LATCH JAM IN BLUE HUB
        std::cout << "\n--- DEEP 1B: 1-WAY BALL EXIT LATCH JAM REPRO ---\n";
        {
            Core::SimulationWorld world;
            std::string err;
            RunnerOptions ro = opts;
            ro.fieldArg = "REBUILT Block_Field";
            if (!SetupWorld(robotPaths, ro, false, world, err)) return false;
            world.ClearAllGamePieces();
            if (auto* mc = world.GetMatchController()) mc->StartMatch();
            world.TeleportRobot(0, glm::dvec3(0.8, 0.8, 0.002), 0.0, true);
            const glm::dvec3 hubCenter(4.5308, 3.8416, 1.835);
            // Spawn a ball exiting the ramp right behind a slow/stopped ball just outside the 1-way exit (x=5.125),
            // so the exiting ball rebounds slightly (-vx) while touching 1-way Ball Exit, plus 10 more balls behind it!
            std::vector<Core::ECS::Core::Entity> gateBalls;
            auto spawnF = [&](const glm::dvec3& p, const glm::dvec3& v) {
                const glm::vec3 vEng = glm::vec3(Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(v));
                gateBalls.push_back(world.SpawnFreeGamePiece(WorldNwuToEngine(world, p), vEng));
            };
            spawnF({5.205, 3.8416, 0.85}, {-0.4, 0.0, 0.0});
            spawnF({5.045, 3.8416, 0.86}, {+1.2, 0.0, 0.0});
            Control::SimInputs idle{};
            idle.robotEnabled = true;
            for (int s = 0; s < 1400; ++s)
            {
                if (s > 40 && s <= 440 && s % 40 == 0)
                {
                    double dy = (((s / 40) % 3) - 1) * 0.10;
                    spawnF({hubCenter.x, hubCenter.y + dy, 2.05}, {1.5, 0.0, -3.5});
                }
                world.SetSlotDirectInputs(0, idle);
                world.Step(0.005);
            }
            const auto& ents = gateBalls;
            int stuckGate = 0;
            for (size_t i = 0; i < ents.size(); ++i)
            {
                glm::dvec3 bp, bv;
                if (!readBallNwu(world, ents[i], bp, bv)) continue;
                if (bp.x > 3.9 && bp.x < 5.18 && std::abs(bp.y - hubCenter.y) < 0.65 && bp.z > 0.65 && bp.z < 1.9)
                {
                    ++stuckGate;
                    std::cout << std::fixed << std::setprecision(3)
                              << "    STUCK_GATE ball#" << i << " pos=(" << bp.x << "," << bp.y << "," << bp.z
                              << ") vel=(" << bv.x << "," << bv.y << "," << bv.z << ")\n";
                }
            }
            std::cout << "  [1WayExitLatchRepro] totalBalls=" << ents.size() << " STUCK_AT_GATE=" << stuckGate << "\n";
        }

        // 2. HUB TOP MESH & RIM FULL SWEEP FROM ABOVE (z = 2.20 m, ZERO INITIAL OVERLAP!)
        std::cout << "\n--- DEEP 2: HUB FULL-OPENING DROP & RIM-CLIP SWEEP (z=2.20m) ---\n";
        {
            Core::SimulationWorld world;
            std::string err;
            RunnerOptions ro = opts;
            ro.fieldArg = "REBUILT Block_Field";
            if (!SetupWorld(robotPaths, ro, false, world, err)) return false;
            world.ClearAllGamePieces();
            if (auto* mc = world.GetMatchController()) mc->StartMatch();
            world.TeleportRobot(0, glm::dvec3(0.8, 0.8, 0.002), 0.0, true);

            const glm::dvec3 hubCenter(4.5308, 3.8416, 1.835);
            // Spawn 36 balls one by one (every 0.35s) in rings r = 0.25, 0.35, 0.45 m around hub from z=2.25m
            std::vector<glm::dvec3> drops;
            for (double r : {0.28, 0.38, 0.46})
            {
                for (int k = 0; k < 12; ++k)
                {
                    double a = k * (2.0 * kPi / 12.0);
                    drops.push_back({hubCenter.x + r * std::cos(a), hubCenter.y + r * std::sin(a), 2.25});
                }
            }
            Control::SimInputs idle{};
            idle.robotEnabled = true;
            const int cadence = 70; // 0.35s
            size_t spawned = 0;
            std::vector<Core::ECS::Core::Entity> dropBalls;
            for (int s = 0; s < static_cast<int>(drops.size()) * cadence + 1200; ++s)
            {
                if (spawned < drops.size() && s % cadence == 0)
                {
                    const glm::vec3 vEng = glm::vec3(Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::dvec3(0.2, 0.0, -1.5)));
                    dropBalls.push_back(world.SpawnFreeGamePiece(WorldNwuToEngine(world, drops[spawned]), vEng));
                    ++spawned;
                }
                world.SetSlotDirectInputs(0, idle);
                world.Step(0.005);
            }
            const auto& ents = dropBalls;
            int exited = 0, stuckUpper = 0, stuckLower = 0, outside = 0;
            for (size_t i = 0; i < ents.size(); ++i)
            {
                glm::dvec3 bp, bv;
                if (!readBallNwu(world, ents[i], bp, bv)) continue;
                const bool inHubXY = (std::abs(bp.x - hubCenter.x) < 0.68 && std::abs(bp.y - hubCenter.y) < 0.68);
                if (inHubXY && bp.z >= 1.25 && bp.z <= 2.05)
                {
                    ++stuckUpper;
                    std::cout << std::fixed << std::setprecision(3)
                              << "    STUCK_UPPER #" << i << " drop=(" << drops[i].x << "," << drops[i].y
                              << ") end=(" << bp.x << "," << bp.y << "," << bp.z << ") v=(" << bv.x << "," << bv.y << "," << bv.z << ")\n";
                }
                else if (inHubXY && bp.z >= 0.65 && bp.z < 1.25)
                {
                    ++stuckLower;
                    std::cout << std::fixed << std::setprecision(3)
                              << "    STUCK_LOWER #" << i << " drop=(" << drops[i].x << "," << drops[i].y
                              << ") end=(" << bp.x << "," << bp.y << "," << bp.z << ") v=(" << bv.x << "," << bv.y << "," << bv.z << ")\n";
                }
                else if (bp.x > hubCenter.x + 0.60) ++exited;
                else ++outside;
            }
            const int score = world.GetMatchController() ? world.GetMatchController()->Scoring().BlueScore() : -1;
            std::cout << "  [HubRingSweep 36 balls] scored=" << score << " exited=" << exited
                      << " outside=" << outside << " STUCK_UPPER=" << stuckUpper << " STUCK_LOWER=" << stuckLower << "\n";
        }

        // 3. HUB SIMULTANEOUS FLOOD (12 balls entering within 0.25s + 30 balls rapid fire at 12/s!)
        std::cout << "\n--- DEEP 3: HUB RAPID FLOOD (2-ROBOT / HIGH-RATE BURST) ---\n";
        for (int burstMode = 0; burstMode < 2; ++burstMode)
        {
            Core::SimulationWorld world;
            std::string err;
            RunnerOptions ro = opts;
            ro.fieldArg = "REBUILT Block_Field";
            if (!SetupWorld(robotPaths, ro, false, world, err)) return false;
            world.ClearAllGamePieces();
            if (auto* mc = world.GetMatchController()) mc->StartMatch();
            world.TeleportRobot(0, glm::dvec3(0.8, 0.8, 0.002), 0.0, true);
            const glm::dvec3 hubCenter(4.5308, 3.8416, 1.835);
            Control::SimInputs idle{};
            idle.robotEnabled = true;

            const int totalBalls = (burstMode == 0) ? 30 : 50;
            const int cadence = (burstMode == 0) ? 14 : 6; // 14*5ms=70ms (14/s), 6*5ms=30ms (33/s)
            int spawned = 0;
            std::vector<Core::ECS::Core::Entity> floodBalls;
            for (int s = 0; s < totalBalls * cadence + 1400; ++s)
            {
                if (spawned < totalBalls && s % cadence == 0)
                {
                    double a = spawned * 2.39996; // golden angle
                    double r = 0.08 + 0.34 * ((spawned % 7) / 6.0);
                    glm::dvec3 pos(hubCenter.x + r * std::cos(a), hubCenter.y + r * std::sin(a), 2.15);
                    glm::dvec3 vel(1.2 * std::cos(a * 0.5), 0.8 * std::sin(a), -3.5);
                    const glm::vec3 vEng = glm::vec3(Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(vel));
                    floodBalls.push_back(world.SpawnFreeGamePiece(WorldNwuToEngine(world, pos), vEng));
                    ++spawned;
                }
                world.SetSlotDirectInputs(0, idle);
                world.Step(0.005);
            }
            const auto& ents = floodBalls;
            int exited = 0, stuckUpper = 0, stuckLower = 0, outside = 0;
            for (size_t i = 0; i < ents.size(); ++i)
            {
                glm::dvec3 bp, bv;
                if (!readBallNwu(world, ents[i], bp, bv)) continue;
                const bool inHubXY = (std::abs(bp.x - hubCenter.x) < 0.68 && std::abs(bp.y - hubCenter.y) < 0.68);
                if (inHubXY && bp.z >= 1.25 && bp.z <= 2.10)
                {
                    ++stuckUpper;
                    if (stuckUpper <= 6)
                        std::cout << std::fixed << std::setprecision(3)
                                  << "    STUCK_UPPER #" << i << " pos=(" << bp.x << "," << bp.y << "," << bp.z
                                  << ") v=(" << bv.x << "," << bv.y << "," << bv.z << ")\n";
                }
                else if (inHubXY && bp.z >= 0.65 && bp.z < 1.25)
                {
                    ++stuckLower;
                    if (stuckLower <= 6)
                        std::cout << std::fixed << std::setprecision(3)
                                  << "    STUCK_LOWER #" << i << " pos=(" << bp.x << "," << bp.y << "," << bp.z
                                  << ") v=(" << bv.x << "," << bv.y << "," << bv.z << ")\n";
                }
                else if (bp.x > hubCenter.x + 0.60) ++exited;
                else ++outside;
            }
            const int score = world.GetMatchController() ? world.GetMatchController()->Scoring().BlueScore() : -1;
            std::cout << "  [HubFlood mode=" << burstMode << " N=" << totalBalls << "] scored=" << score
                      << " exited=" << exited << " outside=" << outside
                      << " STUCK_UPPER=" << stuckUpper << " STUCK_LOWER=" << stuckLower << "\n";
        }
        std::cout << "=== End repro-deep ===\n";
        return true;
    }

    bool RunHalSimServerScenario(const Session::RobotPaths& robotPaths, const RunnerOptions& opts)
    {
        const auto& env = opts.env;
        const bool hybridOcclusion = (env.limelight == Headless::LimelightMode::Hybrid);
        const bool analytical = (env.limelight == Headless::LimelightMode::Analytical || hybridOcclusion);

        // Duration: --exit-after-sim-s wins, then explicit phase
        // duration from the pack's match timing, then --seconds.
        double durationS = opts.durationS;
        std::string durationSource = "--seconds";
        if (env.exitAfterSimS > 0.0)
        {
            durationS = env.exitAfterSimS;
            durationSource = "--exit-after-sim-s";
        }
        const bool singleThreadJolt = (opts.joltThreads == 1) ||
            (opts.joltThreads <= 0 && env.lockstep && env.robotsPerWorker <= 1);
        std::cout << "\n=== Scenario: halsim (live SHM + WS server) ===\n"
                  << "[HeadlessEnv] lockstep=" << (env.lockstep ? "on" : "off")
                  << " physics=" << (singleThreadJolt
                        ? "deterministic-single-thread"
                        : ("deterministic-multithreaded(" + (opts.joltThreads > 0 ? std::to_string(opts.joltThreads) : std::string("auto")) + ")"))
                  << " speedX=" << env.speedX
                  << " robotsPerWorker=" << env.robotsPerWorker
                  << " phase=" << Headless::ToString(env.phase)
                  << " limelight=" << Headless::ToString(env.limelight)
                  << " nt4Port=" << env.nt4Port
                  << " durationSimS=" << durationS
                  << " (" << durationSource << ")\n";

        Core::SimulationWorld world;
        std::string err;
        if (!SetupWorld(robotPaths, opts, true, world, err))
        {
            std::cerr << "[FAIL] Setup error: " << err << "\n";
            return false;
        }
        if (env.exitAfterSimS <= 0.0 && env.phaseExplicit && world.HasFieldManifest())
        {
            durationS = Headless::PhaseDurationS(
                world.GetFieldManifest().matchTiming, env.phase);
            std::cout << "[HeadlessEnv] phase duration from pack match timing: "
                      << durationS << " sim s\n";
        }
        else if (env.phaseExplicit && !world.HasFieldManifest() &&
                 env.exitAfterSimS <= 0.0)
        {
            std::cout << "[HeadlessEnv] WARNING: --phase set but no field pack loaded; "
                         "duration stays --seconds=" << durationS << "\n";
        }

        auto* slot = world.GetSlot(0);
        for (int i = 0; i < env.robotsPerWorker; ++i)
        {
            const std::string shm = !env.shmName.empty()
                ? (i == 0 ? env.shmName : env.shmName + "_slot" + std::to_string(i))
                : Core::SimulationWorld::DefaultShmNameForSlot(static_cast<uint32_t>(i));
            const uint16_t ws = env.wsPort != 0
                ? static_cast<uint16_t>(env.wsPort + i)
                : Core::SimulationWorld::DefaultWsPortForSlot(static_cast<uint32_t>(i));
            std::cout << "  slot=" << i << " SHM='" << shm << "' "
                      << (opts.enableWebSocket ? ("WS port " + std::to_string(ws)) : "WS=off (SHM-only)")
                      << "\n";
        }

        Vision::LimelightProfileStore profileStore;
        Vision::VisionSystem visionSystem;
        visionSystem.SetAllowAnalyticalHeadless(analytical);
        Vision::LimelightNT4Bridge limelightNt4;
        std::vector<Field::AprilTag> fieldTags;
        if (analytical)
        {
            profileStore.LoadFromFile(Vision::LimelightProfileStore::ResolveDefaultPath());
            if (world.HasFieldManifest() && opts.fieldArg != "none")
            {
                const auto fieldJson = ResolveFieldJson(opts.fieldArg);
                if (!fieldJson.empty())
                {
                    const auto tagJson = fieldJson.parent_path() / "apriltags.json";
                    if (std::filesystem::is_regular_file(tagJson))
                    {
                        std::string tagErr;
                        Field::LoadAprilTags(tagJson, fieldTags, tagErr);
                    }
                }
            }
        }
        const double fieldLenM = world.HasFieldManifest() ? world.GetFieldManifest().fieldLengthM : 16.54;
        const double fieldWidM = world.HasFieldManifest() ? world.GetFieldManifest().fieldWidthM : 8.21;

        if (analytical && slot && !slot->loadedSidecar.cameras.empty())
        {
            visionSystem.ConfigureFromSidecar(
                slot->loadedSidecar.cameras,
                profileStore,
                robotPaths.displayName,
                &slot->loadedCalibrationOverlay,
                &slot->loadedSourceHashes);
            visionSystem.SetAllowAnalyticalHeadless(analytical);
            visionSystem.SetSensorNoise(env.sensorNoise, env.seed,
                                        env.sensorNoiseScale, 0);
            if (analytical)
            {
                // No Studio button in headless: the explicit opt-in turns cameras on.
                for (size_t ci = 0; ci < visionSystem.GetCameraCount(); ++ci)
                    visionSystem.SetCameraActive(ci, true);
                limelightNt4.StartClient("127.0.0.1", env.nt4Port);
                std::cout << "  Headless " << (hybridOcclusion ? "hybrid (raycast + analytical)" : "fast analytical")
                          << " vision ENABLED (--limelight " << Headless::ToString(env.limelight) << ") for "
                          << visionSystem.GetCameraCount() << " camera(s), NT4 port "
                          << env.nt4Port << ".\n";
            }
            else
            {
                std::cout << "  Limelight none: vision disabled (fail-closed default), "
                             "no NT4 vision publish.\n";
            }
        }
        else if (analytical)
        {
            std::cout << "  WARNING: --limelight " << Headless::ToString(env.limelight)
                      << " but robot sidecar declares no cameras; vision has no effect.\n";
        }
        else
        {
            std::cout << "  Limelight none: vision disabled (fail-closed default), "
                         "no NT4 vision publish.\n";
        }

        std::vector<JPH::BodyID> visionSelfIgnoreBodies;
        if (hybridOcclusion && slot)
        {
            auto addEnt = [&](Core::ECS::Core::Entity ent)
            {
                if (ent == Core::ECS::Core::invalidEntity || !world.GetScene().IsAlive(ent)) return;
                if (auto* rb = world.GetScene().GetComponent<Physics::Components::RigidBodyComponent>(ent))
                {
                    if (!rb->bodyID.IsInvalid()) visionSelfIgnoreBodies.push_back(rb->bodyID);
                }
            };
            addEnt(slot->robot.chassisEntity);
            for (const auto& [name, ent] : slot->robot.linkEntities) addEnt(ent);
        }

        auto updateVision = [&]()
        {
            if (!analytical || !slot || visionSystem.GetCameraCount() == 0) return;
            const Vision::OcclusionRayFn rayFn = hybridOcclusion
                ? Vision::OcclusionRayFn([&](const glm::vec3& originEng, const glm::vec3& targetEng) -> bool
                {
                    return world.GetJoltContext().IsRayOccludedForVision(
                        originEng, targetEng, visionSelfIgnoreBodies, 0.06f);
                })
                : Vision::OcclusionRayFn{};
            visionSystem.UpdateCpuBudget(0.005);
            if (limelightNt4.IsRunning()) limelightNt4.PollSubscribers(visionSystem);
            const auto chassisW = Robot::LinkFrame::GetWorld(world.GetScene(), slot->robot.chassisEntity, &world.GetJoltContext());
            const glm::dvec3 rNwu = Field::FieldCoords::EngineToWpiNwu(glm::dvec3(chassisW.position), fieldLenM, fieldWidM);
            const glm::dquat rQ = Robot::Schema::RobotSchemaLoader::ConvertEngineQuatToNWU(chassisW.rotation);
            const glm::dvec3 rEul = glm::eulerAngles(rQ);
            const auto camsSnap = visionSystem.SnapshotCameras();
            for (size_t ci = 0; ci < camsSnap.size(); ++ci)
            {
                const auto& camSt = camsSnap[ci];
                if (!camSt.config.enabled || !camSt.runtimeActive || !camSt.dueThisStep) continue;
                Core::ECS::Core::Entity mountEnt = slot->robot.chassisEntity;
                if (!camSt.config.parentLink.empty())
                {
                    auto lit = slot->robot.linkEntities.find(camSt.config.parentLink);
                    if (lit != slot->robot.linkEntities.end()) mountEnt = lit->second;
                }
                const auto linkW = Robot::LinkFrame::GetWorld(world.GetScene(), mountEnt, &world.GetJoltContext());
                visionSystem.UpdateCameraPoseAndMotion(
                    ci, linkW.position, linkW.rotation, linkW.linearVelocity, linkW.angularVelocity,
                    rNwu, glm::degrees(rEul.x), glm::degrees(rEul.y), glm::degrees(rEul.z), fieldLenM, fieldWidM);
                visionSystem.EvaluateCamera(ci, fieldTags, fieldLenM, fieldWidM, world.GetPieceManager(), rayFn);
            }
            if (limelightNt4.IsRunning())
            {
                limelightNt4.Publish(visionSystem);
                limelightNt4.Flush();
            }
        };

        std::atomic<bool> stopSyntheticClient{false};
        std::thread syntheticClientThread;
        struct SyntheticClientJoiner
        {
            std::atomic<bool>& stop;
            std::thread& t;
            ~SyntheticClientJoiner()
            {
                stop.store(true, std::memory_order_release);
                if (t.joinable()) t.join();
            }
        } syntheticJoiner{stopSyntheticClient, syntheticClientThread};

        if (opts.syntheticLockstep && env.lockstep)
        {
#if defined(_WIN32)
            const std::string slot0Shm = !env.shmName.empty()
                ? env.shmName
                : Core::SimulationWorld::DefaultShmNameForSlot(0);
            syntheticClientThread = std::thread([slot0Shm, &stopSyntheticClient]()
            {
                HANDLE hMap = nullptr;
                for (int attempt = 0; attempt < 200 && !stopSyntheticClient.load(std::memory_order_acquire); ++attempt)
                {
                    hMap = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, slot0Shm.c_str());
                    if (hMap) break;
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                }
                if (!hMap) return;
                auto* state = static_cast<Bridge::Shared::State*>(
                    MapViewOfFile(hMap, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(Bridge::Shared::State)));
                if (!state)
                {
                    CloseHandle(hMap);
                    return;
                }
                auto nowNs = []() -> uint64_t
                {
                    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now().time_since_epoch()).count());
                };
                Bridge::Shared::CommandFrame cmd{};
                cmd.dsFlags = Bridge::Shared::kDsEnabled | Bridge::Shared::kDsAttached;
                Bridge::Shared::FeedbackFrame fb{};
                uint64_t seenFb = 0;
                uint64_t handled = 0;
                state->clientHeartbeatNs.store(nowNs(), std::memory_order_release);
                Bridge::Shared::Publish(state->commandSequence, state->commands, cmd);
                state->lockstepEnabled.store(1, std::memory_order_release);
                while (!stopSyntheticClient.load(std::memory_order_acquire))
                {
                    state->clientHeartbeatNs.store(nowNs(), std::memory_order_release);
                    const uint64_t req = state->simStepRequestSeq.load(std::memory_order_acquire);
                    if (req <= handled)
                    {
                        std::this_thread::yield();
                        continue;
                    }
                    Bridge::Shared::Read(state->feedbackSequence, state->feedback, fb, seenFb);
                    Bridge::Shared::Publish(state->commandSequence, state->commands, cmd);
                    handled = req;
                    state->clientStepAckSeq.store(req, std::memory_order_release);
                }
                state->lockstepEnabled.store(0, std::memory_order_release);
                UnmapViewOfFile(state);
                CloseHandle(hMap);
            });
#endif
        }

        // Lockstep: hold sim at t=0 until every robot's extension
        // client is connected with its clock paused. Bounded wait
        // with a clear failure (stale DLL / missing env vars).
        if (env.lockstep)
        {
            std::cout << "[Lockstep] waiting up to " << env.lockstepConnectTimeoutS
                      << " s for " << env.robotsPerWorker
                      << " lockstep client(s) (BANANASIM_LOCKSTEP=1, "
                         "BANANASIM_SHM_NAME must match)...\n";
            const auto deadline = std::chrono::steady_clock::now() +
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(env.lockstepConnectTimeoutS));
            while (true)
            {
                int ready = 0;
                for (int i = 0; i < env.robotsPerWorker; ++i)
                {
                    auto* s = world.GetSlot(static_cast<uint32_t>(i));
                    if (s && s->sharedBridge && s->sharedBridge->IsClientConnected() &&
                        s->sharedBridge->IsClientLockstepEnabled())
                        ++ready;
                }
                if (ready == env.robotsPerWorker)
                {
                    std::cout << "[Lockstep] client(s) connected, clock paused; "
                                 "driving 20 ms slices at " << env.speedX << "x\n";
                    break;
                }
                if (std::chrono::steady_clock::now() >= deadline)
                {
                    std::cerr << "[FAIL] Lockstep client connect timeout: " << ready
                              << "/" << env.robotsPerWorker
                              << " client(s) lockstep-enabled after "
                              << env.lockstepConnectTimeoutS
                              << " s. Check robot code is running with "
                                 "BANANASIM_LOCKSTEP=1 and BANANASIM_SHM_NAME matching "
                                 "the SHM name above, and that halsim_bananasim.dll "
                                 "was recopied (build_dll.bat) after updating.\n";
                    return false;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }

        bool phaseMismatchWarned = false;
        auto pulseLockstep = [&](std::string& pulseError) -> bool
        {
            const bool prof = Telemetry::SliceProfiler::IsEnabled();
            Telemetry::SliceProfiler::ScopedNs scope(prof, Telemetry::SliceProfiler::Mutable().lockstepWaitNs);
            for (int i = 0; i < env.robotsPerWorker; ++i)
            {
                auto* s = world.GetSlot(static_cast<uint32_t>(i));
                if (!s || !s->sharedBridge || !s->sharedBridge->IsClientLockstepEnabled())
                {
                    pulseError = "lockstep client for slot " + std::to_string(i) +
                        " is not lockstep-enabled (disconnected or stale DLL?) at simTimeS=" +
                        std::to_string(world.SimTimeS());
                    return false;
                }
                const uint64_t sliceNs = static_cast<uint64_t>(
                    Headless::kRobotLoopSliceS * 1'000'000'000.0);
                if (!s->sharedBridge->StepLockstepSync(
                        sliceNs, std::chrono::milliseconds(env.lockstepAckTimeoutMs)))
                {
                    pulseError = "lockstep ack timeout on slot " + std::to_string(i) +
                        " at simTimeS=" + std::to_string(world.SimTimeS()) +
                        " after " + std::to_string(env.lockstepAckTimeoutMs) +
                        " ms (robot code hung, crashed, or clock not stepping)";
                    return false;
                }
            }
            return true;
        };

        auto stepSlice = [&]()
        {
            const bool prof = Telemetry::SliceProfiler::IsEnabled();
            auto& profStats = Telemetry::SliceProfiler::Mutable();
            if (prof) ++profStats.sliceCount;
            Telemetry::SliceProfiler::ScopedNs sliceScope(prof, profStats.stepSliceNs);
            // Phase DS command over WS (SHM robot code owns its DS
            // state; mismatch is warned, never forced).
            if (env.phaseExplicit && env.phase != Headless::MatchPhase::Full)
            {
                for (int i = 0; i < env.robotsPerWorker; ++i)
                {
                    auto* s = world.GetSlot(static_cast<uint32_t>(i));
                    if (s && s->wsServer)
                        s->wsServer->SetDriverStation(
                            true, env.phase == Headless::MatchPhase::Auto);
                }
                if (!phaseMismatchWarned && slot && slot->sharedBridge &&
                    slot->sharedBridge->IsClientConnected() &&
                    slot->sharedBridge->DriverStationEnabled() &&
                    slot->sharedBridge->Autonomous() !=
                        (env.phase == Headless::MatchPhase::Auto))
                {
                    phaseMismatchWarned = true;
                    std::cout << "[HeadlessEnv] WARNING: --phase "
                              << Headless::ToString(env.phase)
                              << " but SHM robot code DS reports "
                              << (slot->sharedBridge->Autonomous() ? "autonomous" : "teleop")
                              << "; SHM mode is owned by the robot-code DS and "
                                 "is not forced\n";
                }
            }
            // One 20 ms robot-loop slice = four 200 Hz outer steps
            // (1 kHz plant substeps inside), at every speed.
            for (int k = 0; k < 4; ++k)
            {
                world.Step(0.005);
                {
                    Telemetry::SliceProfiler::ScopedNs visScope(prof, profStats.visionAnalyticalNs);
                    updateVision();
                }
            }
        };

        Headless::LockstepTelemetry telemetry;
        std::string sliceError;
        const bool ok = Headless::RunSlices(
            durationS, env.speedX,
            env.lockstep ? std::function<bool(std::string&)>(pulseLockstep)
                         : std::function<bool(std::string&)>{},
            stepSlice,
            [&](const Headless::LockstepTelemetry& tm)
            {
                if (tm.slices % 50 == 0 || opts.verbose)
                {
                    const glm::dvec3 pos = GetRobotPosNwu(world, 0);
                    std::cout << std::fixed << std::setprecision(3)
                              << "[HeadlessTelemetry] simTimeS=" << tm.simTimeS
                              << " achievedSpeedX=" << tm.AchievedSpeedX()
                              << " requestedSpeedX=" << env.speedX
                              << " cpuMsPerStep=" << tm.cpuMsPerStep
                              << " ackWaitMsPerStep=" << tm.ackWaitMsPerStep
                              << " enabled=" << (slot->inputs.robotEnabled ? 1 : 0)
                              << " pos=(" << pos.x << "," << pos.y << ")\n";
                }
            },
            telemetry, sliceError);

        const glm::dvec3 endPos = GetRobotPosNwu(world, 0);
        const double endHeadingDeg = GetRobotHeadingNwuRad(world, 0) * 180.0 / kPi;
        int blueScore = 0, redScore = 0;
        if (world.GetMatchController())
        {
            blueScore = world.GetMatchController()->Scoring().BlueScore();
            redScore = world.GetMatchController()->Scoring().RedScore();
        }
        std::cout << std::fixed << std::setprecision(3)
                  << "[HeadlessResult] simTimeS=" << telemetry.simTimeS
                  << " achievedSpeedX=" << telemetry.AchievedSpeedX()
                  << " requestedSpeedX=" << env.speedX
                  << " cpuMsPerStep=" << telemetry.cpuMsPerStep
                  << " ackWaitMsPerStep=" << telemetry.ackWaitMsPerStep
                  << " slices=" << telemetry.slices
                  << " finalPose=(" << endPos.x << "," << endPos.y << ","
                  << endHeadingDeg << "deg)"
                  << " blueScore=" << blueScore << " redScore=" << redScore
                  << " seed=" << env.seed << "\n";
        if (Telemetry::SliceProfiler::IsEnabled())
        {
            const auto bs = world.GetBallSolverStats();
            std::cout << "[BallMode] mode=" << Physics::ToString(world.GetBallPhysicsMode())
                      << " total=" << bs.totalBalls
                      << " joltActive=" << bs.joltActiveBalls
                      << " joltSleeping=" << bs.joltSleepingBalls
                      << " custom=" << bs.customSolverBalls << "\n";
            Telemetry::SliceProfiler::PrintSliceReport(std::cout, telemetry.simTimeS, telemetry.wallTimeS);
            Telemetry::SliceProfiler::Reset();
        }
        if (!ok)
        {
            std::cerr << "[FAIL] " << sliceError << "\n";
            return false;
        }
        std::cout << "[PASS] halsim\n";
        return true;
    }

    bool RunInProcessBenchScenario(const Session::RobotPaths& robotPaths, const RunnerOptions& opts)
    {
        if (Telemetry::SliceProfiler::IsEnabled())
            Telemetry::SliceProfiler::SetEnabled(false); // Thread-safety: global s_stats is disabled across concurrent worlds.

        const int workers = std::clamp(opts.inprocessWorkers, 1, 64);
        const double durationS = (opts.env.exitAfterSimS > 0.0) ? opts.env.exitAfterSimS : opts.durationS;
        const int slices = std::max(1, static_cast<int>(std::llround(durationS / Headless::kRobotLoopSliceS)));
        const double totalSimS = static_cast<double>(slices) * Headless::kRobotLoopSliceS;

        std::vector<std::unique_ptr<Core::SimulationWorld>> worlds(static_cast<size_t>(workers));
        std::vector<RunnerOptions> workerOpts(static_cast<size_t>(workers), opts);
        const auto initStart = std::chrono::steady_clock::now();
        for (int i = 0; i < workers; ++i)
        {
            workerOpts[i].env.seed = opts.env.seed + static_cast<uint64_t>(i);
            worlds[i] = std::make_unique<Core::SimulationWorld>();
            std::string err;
            if (!SetupWorld(robotPaths, workerOpts[i], /*enableTransports=*/false, *worlds[i], err))
            {
                std::cerr << "[FAIL] inprocess-bench worker " << i << " setup failed: " << err << "\n";
                return false;
            }
        }
        const double initWallS = std::chrono::duration<double>(std::chrono::steady_clock::now() - initStart).count();

        std::atomic<int> readyCount{0};
        std::atomic<bool> go{false};
        std::vector<double> workerWallS(static_cast<size_t>(workers), 0.0);
        std::vector<std::thread> threads;
        threads.reserve(static_cast<size_t>(workers));

        const auto runStart = std::chrono::steady_clock::now();
        for (int i = 0; i < workers; ++i)
        {
            threads.emplace_back([&, i]()
            {
                Core::SimulationWorld& world = *worlds[i];
                const double speedX = opts.inprocessUncapped ? 0.0 : std::max(1.0, opts.env.speedX);
                Headless::PacingWaiter pacer;
                readyCount.fetch_add(1, std::memory_order_release);
                while (!go.load(std::memory_order_acquire))
                    std::this_thread::yield();

                const auto wStart = std::chrono::steady_clock::now();
                const auto paceOrigin = wStart;
                for (int s = 0; s < slices; ++s)
                {
                    world.Step(Headless::kRobotLoopSliceS);
                    if (speedX > 0.0)
                    {
                        const double targetWallS = ((s + 1) * Headless::kRobotLoopSliceS) / speedX;
                        const auto deadline = paceOrigin + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                            std::chrono::duration<double>(targetWallS));
                        pacer.WaitUntil(deadline);
                    }
                }
                workerWallS[static_cast<size_t>(i)] =
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - wStart).count();
            });
        }
        while (readyCount.load(std::memory_order_acquire) < workers)
            std::this_thread::yield();
        const auto stepStart = std::chrono::steady_clock::now();
        go.store(true, std::memory_order_release);
        for (auto& t : threads) t.join();
        const double stepWallS = std::chrono::duration<double>(std::chrono::steady_clock::now() - stepStart).count();
        const double totalWallS = initWallS + stepWallS;

        double minSpeed = 0.0, sumAgg = 0.0;
        for (int i = 0; i < workers; ++i)
        {
            const double w = std::max(1e-6, workerWallS[static_cast<size_t>(i)]);
            const double sp = totalSimS / w;
            if (i == 0 || sp < minSpeed) minSpeed = sp;
            sumAgg += sp;
        }
        const double aggStep = (static_cast<double>(workers) * totalSimS) / std::max(1e-6, stepWallS);
        const double aggTotal = (static_cast<double>(workers) * totalSimS) / std::max(1e-6, totalWallS);
        std::cout << std::fixed << std::setprecision(3)
                  << "[InProcessBench] workers=" << workers
                  << " joltThreads=" << opts.joltThreads
                  << " uncapped=" << (opts.inprocessUncapped ? 1 : 0)
                  << " simS=" << totalSimS
                  << " initS=" << initWallS
                  << " stepWallS=" << stepWallS
                  << " totalWallS=" << totalWallS
                  << " minSpeedX=" << minSpeed
                  << " stepAggSimS/wallS=" << aggStep
                  << " totalAggSimS/wallS=" << aggTotal
                  << "\n";
        return true;
    }

}

int main(int argc, char* argv[])
{
    // Fleet reads this process through a pipe, where stdout is
    // fully buffered by default: [Lockstep] waiting/connected
    // and [HeadlessTelemetry] lines would sit in the buffer
    // while the GUI shows RUNNING at sim 0 with no reason.
    // unitbuf flushes after every insertion, pipe or terminal.
    std::cout << std::unitbuf;
    RunnerOptions opts;
    std::string parseError;
    if (!ParseArgs(argc, argv, opts, parseError))
    {
        std::cerr << parseError << "\n";
        PrintUsage(argv[0]);
        return 2;
    }
    if (opts.helpRequested)
    {
        PrintUsage(argv[0]);
        return 0;
    }

    const auto robotSelection = Session::ResolveRobotSelection(
        static_cast<int>(opts.robotArgv.size()), opts.robotArgv.data());
    if (!robotSelection.ok)
    {
        std::cerr << robotSelection.error << "\n";
        return 2;
    }

    if (opts.profileSlices)
    {
        FRCBananaSim::Telemetry::SliceProfiler::Reset();
        FRCBananaSim::Telemetry::SliceProfiler::SetEnabled(true);
    }

    std::cout << "[Headless] Robot: " << robotSelection.paths.displayName
              << " | Field: " << opts.fieldArg
              << " | Scenario: " << opts.scenario << "\n";

    bool allPass = true;
    if (opts.scenario == "all" || opts.scenario == "drive-into-balls")
    {
        allPass &= RunDriveIntoBallsScenario(robotSelection.paths, opts);
    }
    if (opts.scenario == "all" || opts.scenario == "field-centric")
    {
        allPass &= RunFieldCentricScenario(robotSelection.paths, opts);
    }
    if (opts.scenario == "all" || opts.scenario == "intake-drive")
    {
        allPass &= RunIntakeDriveScenario(robotSelection.paths, opts);
    }
    if (opts.scenario == "funnel-trace")
    {
        allPass &= RunFunnelTraceScenario(robotSelection.paths, opts);
    }
    if (opts.scenario == "repro-intake-hub")
    {
        allPass &= RunReproIntakeHubScenario(robotSelection.paths, opts);
    }
    if (opts.scenario == "repro-deep")
    {
        allPass &= RunReproDeepScenario(robotSelection.paths, opts);
    }
    if (opts.scenario == "halsim")
    {
        allPass &= RunHalSimServerScenario(robotSelection.paths, opts);
    }
    if (opts.scenario == "balls-idle")
    {
        allPass &= RunBallsIdleScenario(robotSelection.paths, opts);
    }
    if (opts.scenario == "inprocess-bench")
    {
        allPass &= RunInProcessBenchScenario(robotSelection.paths, opts);
    }

    return allPass ? 0 : 1;
}
