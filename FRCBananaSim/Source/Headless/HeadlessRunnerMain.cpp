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
#include "Robot/Drivetrain/Components/SwerveChassisComponent.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Playground/RobotSession.h"
#include "Vision/LimelightNT4Bridge.h"
#include "Vision/LimelightProfileStore.h"
#include "Vision/VisionSystem.h"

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
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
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
        bool verbose = false;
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
            << "  --scenario <name>        Scenario: all | drive-into-balls | field-centric | intake-drive | funnel-trace | halsim\n"
            << "  --seconds <T>            Scenario/HALSim duration in seconds (default: 3.0)\n"
            << "  --drive-voltage <V>      Drive test voltage (default: 8.0)\n"
            << "  --ball-speed-limit <mps> Failure threshold for ball launch speed on bumper impact (default: 8.0)\n"
            << "  --allow-analytical-vision-headless  Enable Block 10 analytical vision in non-GL headless mode (default: disabled/fail-closed)\n"
            << "  --verbose                Print per-50ms physics & ball telemetry\n"
            << "  --help, -h               Show this help\n";
    }

    bool ParseArgs(int argc, char* argv[], RunnerOptions& opts, std::string& outError)
    {
        opts.robotArgv.push_back(argv[0]);
        for (int i = 1; i < argc; ++i)
        {
            std::string arg = argv[i];
            auto nextVal = [&](std::string& dst) -> bool
            {
                if (i + 1 >= argc)
                {
                    outError = "Missing value for " + arg;
                    return false;
                }
                dst = argv[++i];
                return true;
            };

            if (arg == "--help" || arg == "-h")
            {
                opts.helpRequested = true;
                return true;
            }
            else if (arg == "--field") { if (!nextVal(opts.fieldArg)) return false; }
            else if (arg.rfind("--field=", 0) == 0) opts.fieldArg = arg.substr(8);
            else if (arg == "--scenario") { if (!nextVal(opts.scenario)) return false; }
            else if (arg.rfind("--scenario=", 0) == 0) opts.scenario = arg.substr(11);
            else if (arg == "--seconds") { std::string v; if (!nextVal(v)) return false; opts.durationS = std::stod(v); }
            else if (arg == "--drive-voltage") { std::string v; if (!nextVal(v)) return false; opts.driveVoltage = std::stod(v); }
            else if (arg == "--ball-speed-limit") { std::string v; if (!nextVal(v)) return false; opts.ballSpeedLimitMps = std::stod(v); }
            else if (arg == "--allow-analytical-vision-headless") opts.allowAnalyticalVisionHeadless = true;
            else if (arg == "--verbose") opts.verbose = true;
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

            if (!rb->bodyID.IsInvalid())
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

    bool SetupWorld(
        const Session::RobotPaths& robotPaths,
        const std::string& fieldArg,
        bool enableTransports,
        Core::SimulationWorld& outWorld,
        std::string& outError)
    {
        if (!outWorld.Initialize(true))
        {
            outError = "Failed to initialize SimulationWorld";
            return false;
        }

        if (fieldArg != "none")
        {
            const auto resDir = Session::Detail::FindResourcesDir();
            std::filesystem::path fieldJson;
            if (auto pack = Field::DiscoverFieldPack(fieldArg, resDir))
            {
                fieldJson = *pack / "field.json";
            }
            else if (std::filesystem::is_regular_file(fieldArg))
            {
                fieldJson = fieldArg;
            }
            else if (std::filesystem::is_directory(fieldArg) &&
                     std::filesystem::is_regular_file(std::filesystem::path(fieldArg) / "field.json"))
            {
                fieldJson = std::filesystem::path(fieldArg) / "field.json";
            }

            if (fieldJson.empty())
            {
                outError = "Field pack not found: " + fieldArg;
                return false;
            }
            if (!outWorld.LoadFieldFromFile(fieldJson.string(), outError))
            {
                return false;
            }
        }

        Core::RobotSlotConfig slotCfg;
        slotCfg.enabled = true;
        slotCfg.paths = robotPaths;
        slotCfg.enableTransports = enableTransports;
        slotCfg.hasExplicitStartPose = false;
        if (!outWorld.ConfigureRobotSlot(0, slotCfg, outError))
        {
            return false;
        }
        return true;
    }

    bool RunDriveIntoBallsScenario(const Session::RobotPaths& robotPaths, const RunnerOptions& opts)
    {
        std::cout << "\n=== Scenario: drive-into-balls ===\n";
        Core::SimulationWorld world;
        std::string err;
        if (!SetupWorld(robotPaths, opts.fieldArg, false, world, err))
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

        for (int s = 0; s < totalSteps; ++s)
        {
            world.Step(0.005);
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

        const bool pass = (overallMaxBallSpeed <= opts.ballSpeedLimitMps) && (overallMaxBallHeight <= 1.5);
        std::cout << std::fixed << std::setprecision(3)
                  << "  Summary: maxRobotSpeed=" << overallMaxRobotSpeed << " m/s, "
                  << "maxBallSpeed=" << overallMaxBallSpeed << " m/s (at t=" << worstStepT << "s), "
                  << "maxBallHeight=" << overallMaxBallHeight << " m, "
                  << "maxBallOmega=" << overallMaxBallOmega << " rad/s\n";
        std::cout << (pass ? "[PASS]" : "[FAIL]") << " drive-into-balls (limit=" << opts.ballSpeedLimitMps << " m/s)\n";
        return pass;
    }

    bool RunFieldCentricScenario(const Session::RobotPaths& robotPaths, const RunnerOptions& opts)
    {
        std::cout << "\n=== Scenario: field-centric ===\n";
        Core::SimulationWorld world;
        std::string err;
        if (!SetupWorld(robotPaths, "none", false, world, err))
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
        if (!SetupWorld(robotPaths, opts.fieldArg, false, world, err))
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
        for (int s = 0; s < totalSteps; ++s)
        {
            world.SetSlotDirectInputs(0, inputs);
            world.Step(0.005);
            maxBallSpeed = std::max(maxBallSpeed, SampleBalls(world).maxSpeedMps);
        }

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
                  << " captured/non-free=" << capturedCount << "\n";
        std::cout << (pass ? "[PASS]" : "[FAIL]") << " intake-drive\n";
        return pass;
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
            if (!SetupWorld(robotPaths, "none", false, world, err))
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
                if (!SetupWorld(robotPaths, "none", false, world, err)) return false;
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
                        auto* bRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(balls[bi]);
                        const JPH::Body* jb = (bRb && !bRb->bodyID.IsInvalid()) ? lockIf.TryGetBody(bRb->bodyID) : nullptr;
                        if (!jb) continue;
                        const JPH::RVec3 bp = jb->GetPosition();
                        const JPH::Vec3 bv = jb->GetLinearVelocity();
                        const glm::dvec3 pNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(bp.GetX(), bp.GetY(), bp.GetZ()));
                        const glm::dvec3 vNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(bv.GetX(), bv.GetY(), bv.GetZ()));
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
                    auto* bRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(balls[bi]);
                    const JPH::Body* jb = (bRb && !bRb->bodyID.IsInvalid()) ? lockIf.TryGetBody(bRb->bodyID) : nullptr;
                    glm::dvec3 pNwu(0.0);
                    if (jb) {
                        const JPH::RVec3 bp = jb->GetPosition();
                        pNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(glm::dvec3(bp.GetX(), bp.GetY(), bp.GetZ()));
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

    bool RunHalSimServerScenario(const Session::RobotPaths& robotPaths, const RunnerOptions& opts)
    {
        std::cout << "\n=== Scenario: halsim (live SHM + WS server for " << opts.durationS << " s) ===\n";
        Core::SimulationWorld world;
        std::string err;
        if (!SetupWorld(robotPaths, opts.fieldArg, true, world, err))
        {
            std::cerr << "[FAIL] Setup error: " << err << "\n";
            return false;
        }

        auto* slot = world.GetSlot(0);
        std::cout << "  Listening on SHM='" << Core::SimulationWorld::DefaultShmNameForSlot(0)
                  << "' and WS port " << Core::SimulationWorld::DefaultWsPortForSlot(0) << ".\n";

        Vision::LimelightProfileStore profileStore;
        profileStore.LoadFromFile(Vision::LimelightProfileStore::ResolveDefaultPath());
        Vision::VisionSystem visionSystem;
        visionSystem.SetAllowAnalyticalHeadless(opts.allowAnalyticalVisionHeadless);
        Vision::LimelightNT4Bridge limelightNt4;
        std::vector<Field::AprilTag> fieldTags;
        if (world.HasFieldManifest() && opts.fieldArg != "none")
        {
            std::filesystem::path tagJson;
            if (auto pack = Field::DiscoverFieldPack(opts.fieldArg, Session::Detail::FindResourcesDir()))
            {
                tagJson = *pack / "apriltags.json";
            }
            else if (std::filesystem::is_regular_file(opts.fieldArg))
            {
                tagJson = std::filesystem::path(opts.fieldArg).parent_path() / "apriltags.json";
            }
            else if (std::filesystem::is_directory(opts.fieldArg))
            {
                tagJson = std::filesystem::path(opts.fieldArg) / "apriltags.json";
            }
            if (!tagJson.empty() && std::filesystem::is_regular_file(tagJson))
            {
                std::string tagErr;
                Field::LoadAprilTags(tagJson, fieldTags, tagErr);
            }
        }
        const double fieldLenM = world.HasFieldManifest() ? world.GetFieldManifest().fieldLengthM : 16.54;
        const double fieldWidM = world.HasFieldManifest() ? world.GetFieldManifest().fieldWidthM : 8.21;

        if (slot && !slot->loadedSidecar.cameras.empty())
        {
            visionSystem.ConfigureFromSidecar(
                slot->loadedSidecar.cameras,
                profileStore,
                robotPaths.displayName,
                &slot->loadedCalibrationOverlay,
                &slot->loadedSourceHashes);
            visionSystem.SetAllowAnalyticalHeadless(opts.allowAnalyticalVisionHeadless);
            if (opts.allowAnalyticalVisionHeadless)
            {
                // No Studio button in headless: the explicit opt-in flag turns cameras on.
                for (size_t ci = 0; ci < visionSystem.GetCameraCount(); ++ci)
                    visionSystem.SetCameraActive(ci, true);
                limelightNt4.StartClient("127.0.0.1", 5810);
                std::cout << "  Headless analytical vision ENABLED (--allow-analytical-vision-headless) for "
                          << visionSystem.GetCameraCount() << " camera(s).\n";
            }
            else
            {
                std::cout << "  Headless analytical vision DISABLED (fail-closed default; pass --allow-analytical-vision-headless to enable).\n";
            }
        }

        const int totalSteps = std::max(1, static_cast<int>(std::lround(opts.durationS * 200.0)));
        for (int s = 0; s < totalSteps; ++s)
        {
            const auto t0 = std::chrono::steady_clock::now();
            world.Step(0.005);

            if (opts.allowAnalyticalVisionHeadless && slot && visionSystem.GetCameraCount() > 0)
            {
                visionSystem.UpdateCpuBudget(0.005);
                if (limelightNt4.IsRunning()) limelightNt4.PollSubscribers(visionSystem);
                const auto chassisW = Robot::LinkFrame::GetWorld(world.GetScene(), slot->robot.chassisEntity, &world.GetJoltContext());
                const glm::dvec3 rNwu = Field::FieldCoords::EngineToWpiNwu(glm::dvec3(chassisW.position), fieldLenM, fieldWidM);
                const glm::dquat rQ = Robot::Schema::RobotSchemaLoader::ConvertEngineQuatToNWU(chassisW.rotation);
                const glm::dvec3 rEul = glm::eulerAngles(rQ);
                for (size_t ci = 0; ci < visionSystem.GetCameraCount(); ++ci)
                {
                    const auto& camSt = visionSystem.GetCameras()[ci];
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
                    visionSystem.EvaluateCamera(ci, fieldTags, fieldLenM, fieldWidM, world.GetPieceManager());
                }
                if (limelightNt4.IsRunning())
                {
                    limelightNt4.Publish(visionSystem);
                    limelightNt4.Flush();
                }
            }
            if (opts.verbose && (s % 100 == 0))
            {
                const glm::dvec3 pos = GetRobotPosNwu(world, 0);
                const uint64_t ambig = slot->sharedBridge ? slot->sharedBridge->ClientAmbiguousDevices() : 0;
                const auto b = SampleBalls(world);
                const bool shmConn = (slot->lastTransportState.active == Session::ActiveTransport::SharedMemory);
                std::cout << std::fixed << std::setprecision(3)
                          << "  t=" << (s + 1) * 0.005 << "s"
                          << " enabled=" << (slot->inputs.robotEnabled ? 1 : 0)
                          << " shm=" << (shmConn ? 1 : 0)
                          << " ambigDev=" << ambig
                          << " gyroDeg=" << (slot->outputs.gyroYaw * 180.0 / kPi)
                          << " pos=(" << pos.x << "," << pos.y << ")"
                          << " maxBallSpd=" << b.maxSpeedMps << "m/s\n";
            }
            std::this_thread::sleep_until(t0 + std::chrono::milliseconds(5));
        }
        return true;
    }
}

int main(int argc, char* argv[])
{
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
    if (opts.scenario == "halsim")
    {
        allPass &= RunHalSimServerScenario(robotSelection.paths, opts);
    }

    return allPass ? 0 : 1;
}
