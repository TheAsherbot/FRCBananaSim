#pragma once
#include "Core/SimulationWorld.h"
#include "Field/FieldSchema.h"
#include "Game/RobotLogic/AutoAim.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Robot/LinkFrame.h"
#include <Jolt/Physics/Body/BodyInterface.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace FRCBananaSim::Game
{
    struct ShotSample
    {
        double measuredExitMps = 0.0;
        double measuredElevDeg = 0.0;
        double solvedExitMps = 0.0;
        double solvedElevDeg = 0.0;
        double wheelSurfaceMps = 0.0;
        double ratio = 0.0;
    };

    struct ShotLaunchAssistState
    {
        std::unordered_map<std::uint32_t, bool> ballInsideRing;
        std::unordered_map<std::uint32_t, double> ballLastShotS;
        std::vector<ShotSample> shotSamples;
        double lastShootHeldS = -1e9;
        double wheelSurfacePeakMps = 0.0;
        int assistedCount = 0;

        void Reset()
        {
            ballInsideRing.clear();
            ballLastShotS.clear();
            lastShootHeldS = -1e9;
            wheelSurfacePeakMps = 0.0;
            assistedCount = 0;
        }
    };

    // Adjusts exit power and launch elevation (arch) when a ball exits the 0.65 m
    // chassis ring upward while Shoot was recently held, while preserving the exact
    // horizontal direction (azimuth) the ball was originally shot in (never redirecting
    // an un-aimed turret shot toward the hub). Also records pre-assist exit samples.
    inline void StepShotLaunchAssist(
        Core::SimulationWorld& world,
        Core::ECS::Core::Entity chassisEntity,
        const RobotLogic::AutoAim& autoAim,
        const RobotLogic::AutoAim::Solution& currentSolution,
        const RobotLogic::Vec3& hubTarget,
        bool hasHub,
        bool shootHeld,
        double wheelSurfaceMps,
        double simTimeS,
        double dt,
        double fieldLengthM,
        double fieldWidthM,
        ShotLaunchAssistState& state,
        double& ioExitSpeedRatioEstimate)
    {
        if (shootHeld) state.lastShootHeldS = simTimeS;
        state.wheelSurfacePeakMps = std::max(
            state.wheelSurfacePeakMps * std::exp(-dt / 0.5),
            wheelSurfaceMps);

        if (chassisEntity == Core::ECS::Core::invalidEntity ||
            !world.GetJoltContext().IsInitialized())
            return;

        auto& scene = world.GetScene();
        const auto chassisWorld = Robot::LinkFrame::GetWorld(
            scene, chassisEntity, &world.GetJoltContext());
        auto& bi = world.GetJoltContext().GetBodyInterface();

        constexpr double kRingM = 0.65;
        auto scanPieces = [&](const std::vector<Core::ECS::Core::Entity>& pieces)
        {
            for (auto e : pieces)
            {
                const auto* rb = scene.GetComponent<Physics::Components::RigidBodyComponent>(e);
                if (!rb || rb->bodyID.IsInvalid() || !bi.IsAdded(rb->bodyID))
                    continue;
                const JPH::RVec3 jPos = bi.GetCenterOfMassPosition(rb->bodyID);
                const JPH::Vec3 jVel = bi.GetLinearVelocity(rb->bodyID);
                const glm::vec3 posE(static_cast<float>(jPos.GetX()),
                                     static_cast<float>(jPos.GetY()),
                                     static_cast<float>(jPos.GetZ()));
                const glm::vec3 velRaw(jVel.GetX(), jVel.GetY(), jVel.GetZ());

                const glm::vec3 rel = posE - chassisWorld.position;
                const double horiz = std::hypot(rel.x, rel.z);
                const bool inside = horiz < kRingM;
                const bool wasInside =
                    state.ballInsideRing.count(e) && state.ballInsideRing[e];
                state.ballInsideRing[e] = inside;
                if (inside || !wasInside) continue;

                if (simTimeS - state.lastShootHeldS > 1.5) continue;
                if (state.ballLastShotS.count(e) &&
                    simTimeS - state.ballLastShotS[e] < 1.0)
                    continue;

                const glm::vec3 relVel = velRaw - chassisWorld.linearVelocity;
                const double speed = glm::length(relVel);
                const double horizSpeed = std::hypot(relVel.x, relVel.z);
                const double radial = horiz > 1e-6
                    ? (relVel.x * rel.x + relVel.z * rel.z) / horiz
                    : 0.0;
                if (!hasHub || speed < 1.5 || velRaw.y < 0.5 ||
                    horizSpeed < 0.25 || radial < 0.5 || posE.y < 0.35f)
                    continue;

                if (speed >= 3.5 && velRaw.y >= 1.0 && radial >= 1.5 &&
                    currentSolution.valid && state.wheelSurfacePeakMps >= 3.0)
                {
                    ShotSample s;
                    s.measuredExitMps = speed;
                    s.measuredElevDeg = glm::degrees(
                        std::atan2(static_cast<double>(relVel.y), horizSpeed));
                    s.solvedExitMps = currentSolution.exitSpeedMps;
                    s.solvedElevDeg = glm::degrees(
                        autoAim.config.baseElevationRadEstimate +
                        autoAim.config.hoodSignEstimate *
                            currentSolution.hoodJointRad);
                    s.wheelSurfaceMps = state.wheelSurfacePeakMps;
                    s.ratio = speed / state.wheelSurfacePeakMps;
                    if (s.ratio >= 0.10 && s.ratio <= 1.0)
                    {
                        state.shotSamples.push_back(s);
                        if (state.shotSamples.size() > 7)
                            state.shotSamples.erase(state.shotSamples.begin());
                        std::vector<double> ratios;
                        ratios.reserve(state.shotSamples.size());
                        for (const auto& x : state.shotSamples) ratios.push_back(x.ratio);
                        std::sort(ratios.begin(), ratios.end());
                        ioExitSpeedRatioEstimate =
                            std::clamp(ratios[ratios.size() / 2], 0.15, 0.90);
                    }
                }

                RobotLogic::AutoAim ballAim;
                ballAim.config = autoAim.config;
                ballAim.config.hasTurret = false;
                ballAim.config.shooterOffsetRobotM_Estimate = { 0.0, 0.0, 0.0 };
                ballAim.config.minShotDistanceM = 0.25;
                const glm::dvec3 ballPosNwu = Field::FieldCoords::EngineToWpiNwu(
                    glm::dvec3(posE), fieldLengthM, fieldWidthM);
                RobotLogic::AutoAim::Input ballIn;
                ballIn.hasBotpose = true;
                ballIn.robotPosNwu = { ballPosNwu.x, ballPosNwu.y, ballPosNwu.z };
                ballIn.robotYawRad = 0.0;
                ballIn.chassisVelNwu = { 0.0, 0.0, 0.0 };
                ballIn.targetNwu = hubTarget;
                const auto ballSol = ballAim.Solve(ballIn);
                if (!ballSol.valid) continue;

                const double elev =
                    ballAim.config.baseElevationRadEstimate +
                    ballAim.config.hoodSignEstimate * ballSol.hoodJointRad;
                // Keep original horizontal velocity azimuth in world NWU (X=engine Z, Y=engine X);
                // adjust only speed (power) and elevation (arch).
                const double phi = std::atan2(
                    static_cast<double>(velRaw.x),
                    static_cast<double>(velRaw.z));
                const double spd = ballSol.exitSpeedMps;
                const double cosE = std::cos(elev);
                const double vxNwu = spd * cosE * std::cos(phi);
                const double vyNwu = spd * cosE * std::sin(phi);
                const double vzNwu = spd * std::sin(elev);
                const double spinMag =
                    ballAim.config.spinFactorEstimate * spd /
                    std::max(1e-4, ballAim.config.ballRadiusM);
                const double wxNwu = std::sin(phi) * spinMag;
                const double wyNwu = -std::cos(phi) * spinMag;

                const JPH::Vec3 newVelE(
                    static_cast<float>(vyNwu),
                    static_cast<float>(vzNwu),
                    static_cast<float>(vxNwu));
                bi.SetLinearVelocity(rb->bodyID, newVelE);
                bi.SetAngularVelocity(rb->bodyID, JPH::Vec3(
                    static_cast<float>(wyNwu),
                    0.0f,
                    static_cast<float>(wxNwu)));
                if (auto* gp = scene.GetComponent<Interaction::Components::GamePieceComponent>(e))
                {
                    gp->linearVelocity = glm::vec3(newVelE.GetX(), newVelE.GetY(), newVelE.GetZ());
                }
                state.ballLastShotS[e] = simTimeS;
                ++state.assistedCount;
            }
        };
        scanPieces(world.GetManagedPieceEntities());
        scanPieces(world.GetFreePieceEntities());
    }
}
