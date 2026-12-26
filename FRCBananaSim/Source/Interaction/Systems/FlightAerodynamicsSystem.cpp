/**
 * @file FlightAerodynamicsSystem.cpp
 * @brief Implementation of global aerodynamic simulation for airborne game pieces.
 */

#include "Interaction/Systems/FlightAerodynamicsSystem.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"

#include <glm/glm.hpp>
#include <cmath>
#include <algorithm>

namespace FRCBananaSim::Interaction::Systems
{
    using Components::GamePieceComponent;
    using Components::GamePieceState;
    using Physics::Components::RigidBodyComponent;
    using Core::ECS::Components::TransformComponent;
    using Core::ECS::Components::WorldTransformComponent;

    FlightAerodynamicsSystem::FlightAerodynamicsSystem(Core::ECS::Core::Scene& scene, Physics::JoltContext* jolt)
        : ISystem(scene),
          joltContext(jolt)
    {
    }

    glm::vec3 FlightAerodynamicsSystem::CalculateDragForce(double rhoAir, double Cd, double area, const glm::vec3& velocity)
    {
        if (std::isnan(velocity.x) || std::isnan(velocity.y) || std::isnan(velocity.z))
        {
            return glm::vec3(0.0f);
        }

        const float speedSq = velocity.x * velocity.x + velocity.y * velocity.y + velocity.z * velocity.z;
        if (speedSq < 1e-12f)
        {
            return glm::vec3(0.0f);
        }

        const float speed = std::sqrt(speedSq);
        // F_d = -0.5 * rho * Cd * A * ||v|| * v
        const double dragCoeff = 0.5 * rhoAir * Cd * area * static_cast<double>(speed);
        return -static_cast<float>(dragCoeff) * velocity;
    }

    glm::vec3 FlightAerodynamicsSystem::CalculateMagnusForce(double rhoAir, double ClAlpha, double area, double radius,
                                                            const glm::vec3& angularVel, const glm::vec3& linearVel)
    {
        if (std::isnan(angularVel.x) || std::isnan(angularVel.y) || std::isnan(angularVel.z) ||
            std::isnan(linearVel.x) || std::isnan(linearVel.y) || std::isnan(linearVel.z))
        {
            return glm::vec3(0.0f);
        }

        // S_m = 0.5 * rho * ClAlpha * A * radius (units: kg)
        // F_m = S_m * (omega x v)
        double Sm = 0.5 * rhoAir * ClAlpha * area * radius;
        glm::vec3 crossW = glm::cross(angularVel, linearVel);
        return static_cast<float>(Sm) * crossW;
    }

    void FlightAerodynamicsSystem::FixedUpdate(double dt)
    {
        SIM_PROFILE_SCOPE("FlightAerodynamicsSystem::FixedUpdate");

        if (dt <= 1e-9)
        {
            return;
        }

        constexpr double kStandardAirDensity = 1.225; // kg/m^3

        JPH::BodyInterface* bi = nullptr;
        const JPH::BodyLockInterface* lockIface = nullptr;
        if (joltContext && joltContext->IsInitialized())
        {
            bi = &joltContext->GetPhysicsSystem().GetBodyInterfaceNoLock();
            lockIface = &joltContext->GetPhysicsSystem().GetBodyLockInterfaceNoLock();
        }

        auto processPiece = [&](Core::ECS::Core::Entity entity, GamePieceComponent* piece) -> bool
        {
            if (piece->customSolverManaged)
            {
                return false;
            }

            JPH::BodyID actualBodyID = piece->bodyID;
            if (actualBodyID.IsInvalid())
            {
                if (auto* pieceRb = scene.GetComponent<RigidBodyComponent>(entity))
                {
                    actualBodyID = pieceRb->bodyID;
                    if (!actualBodyID.IsInvalid())
                    {
                        piece->bodyID = actualBodyID;
                    }
                }
            }

            // 1. Muzzle collision masking countdown (3 ticks = 15 ms at 200 Hz)
            if (piece->muzzleCollisionMaskTicks > 0)
            {
                piece->muzzleCollisionMaskTicks--;
                if (piece->muzzleCollisionMaskTicks == 0)
                {
                    // Restore full mutual collision with robot links
                    if (bi && !actualBodyID.IsInvalid() && bi->IsAdded(actualBodyID))
                    {
                        bi->SetCollisionGroup(actualBodyID, JPH::CollisionGroup());
                    }

                    if (auto* pieceRb = scene.GetComponent<RigidBodyComponent>(entity))
                    {
                        pieceRb->collisionGroupID = 0;
                        pieceRb->collisionSubGroupID = 0;
                    }
                }
            }

            // 2. Fast-path sleeping Jolt bodies: resting free pieces need no drag/Magnus locks
            const JPH::Body* joltBody = (lockIface && !actualBodyID.IsInvalid())
                ? lockIface->TryGetBody(actualBodyID)
                : nullptr;
            const bool hasJoltBody = (joltBody && joltBody->IsInBroadPhase());
            const bool joltActive = hasJoltBody && joltBody->IsActive();
            if (hasJoltBody && !joltActive)
            {
                piece->linearVelocity = glm::vec3(0.0f);
                piece->angularVelocity = glm::vec3(0.0f);
                if (piece->state == GamePieceState::Free)
                {
                    return (piece->muzzleCollisionMaskTicks > 0);
                }
                // Sleeping non-Free pieces cannot receive forces (Jolt Don'tActivate), only advance rest timer.
                const JPH::RVec3 jp = joltBody->GetPosition();
                const float worldY = static_cast<float>(jp.GetY());
                piece->stateTimer += dt;
                const float groundRestThreshold = static_cast<float>(piece->spec.thicknessM * 1.5);
                if ((worldY <= groundRestThreshold && piece->stateTimer > 0.15) ||
                    (piece->stateTimer > 0.5))
                {
                    piece->state = GamePieceState::Free;
                    piece->stateTimer = 0.0;
                    return (piece->muzzleCollisionMaskTicks > 0);
                }
                return true;
            }

            // 3. Synchronize kinematics from Jolt if body exists
            glm::vec3 linVel = piece->linearVelocity;
            glm::vec3 angVel = piece->angularVelocity;
            glm::vec3 worldPos(0.0f);
            const bool needWorldPos = (!hasJoltBody || piece->state != GamePieceState::Free);

            if (hasJoltBody)
            {
                const JPH::Vec3 jv = joltBody->GetLinearVelocity();
                const JPH::Vec3 ja = joltBody->GetAngularVelocity();
                linVel = glm::vec3(jv.GetX(), jv.GetY(), jv.GetZ());
                angVel = glm::vec3(ja.GetX(), ja.GetY(), ja.GetZ());
                if (needWorldPos)
                {
                    const JPH::RVec3 jp = joltBody->GetPosition();
                    worldPos = glm::vec3(static_cast<float>(jp.GetX()), static_cast<float>(jp.GetY()), static_cast<float>(jp.GetZ()));
                }

                piece->linearVelocity = linVel;
                piece->angularVelocity = angVel;
            }
            else if (auto* tc = scene.GetComponent<TransformComponent>(entity))
            {
                worldPos = tc->position;
            }

            // 3. Evaluate Aerodynamics (Quadratic Drag & Magnus Lift)
            if (!piece->aerodynamicsEnabled)
            {
                if (piece->state != GamePieceState::Free)
                {
                    piece->stateTimer += dt;
                    const float speedSq = glm::dot(piece->linearVelocity, piece->linearVelocity);
                    const float groundRestThreshold = static_cast<float>(piece->spec.thicknessM * 1.5);
                    if ((worldPos.y <= groundRestThreshold && speedSq < 0.01f && piece->stateTimer > 0.15) ||
                        (speedSq < 0.0025f && piece->stateTimer > 0.5))
                    {
                        piece->state = GamePieceState::Free;
                        piece->stateTimer = 0.0;
                    }
                }
                return !hasJoltBody || piece->muzzleCollisionMaskTicks > 0 || piece->state != GamePieceState::Free;
            }

            const double Cd = piece->spec.dragCoefficientCd;
            const double area = piece->spec.crossSectionalAreaM2;
            const double ClAlpha = piece->spec.liftSlopeClAlpha;
            const double rPiece = piece->spec.outerRadiusM;
            const double pieceMass = piece->spec.massKg;

            const glm::vec3 F_drag = CalculateDragForce(kStandardAirDensity, Cd, area, linVel);
            glm::vec3 F_magnus = CalculateMagnusForce(kStandardAirDensity, ClAlpha, area, rPiece, angVel, linVel);

            // Physical safety clamp: aerodynamic lift cannot exceed 0.45 G of piece weight
            // This prevents unphysical looping corkscrews while preserving realistic backspin float & drift
            const float magForceSq = glm::dot(F_magnus, F_magnus);
            const float maxAeroLift = static_cast<float>(pieceMass * 9.80665 * 0.45);
            if (magForceSq > maxAeroLift * maxAeroLift && magForceSq > 1e-8f)
            {
                const float magForceLen = std::sqrt(magForceSq);
                F_magnus *= (maxAeroLift / magForceLen);
            }

            const glm::vec3 F_aero = F_drag + F_magnus;

            // 4. Apply Forces (body is guaranteed active here when Jolt-backed; lock-free outside Step())
            if (hasJoltBody && bi)
            {
                if (glm::dot(F_aero, F_aero) > 1e-12f)
                {
                    bi->AddForce(actualBodyID, JPH::Vec3(F_aero.x, F_aero.y, F_aero.z), JPH::EActivation::DontActivate);
                }

                // Aerodynamic skin-friction spin decay (realistic spin damping in air)
                if (glm::dot(angVel, angVel) > 1e-12f)
                {
                    bi->AddTorque(actualBodyID, JPH::Vec3(-0.005f * angVel.x, -0.005f * angVel.y, -0.005f * angVel.z), JPH::EActivation::DontActivate);
                }
            }
            else
            {
                // Analytical integration ONLY when operating without Jolt
                double mass = piece->spec.massKg;
                glm::vec3 gravity(0.0f, -9.80665f, 0.0f);
                glm::vec3 accel = gravity + (F_aero / static_cast<float>(mass));

                auto* tc = scene.GetComponent<TransformComponent>(entity);
                float floorY = static_cast<float>(piece->spec.thicknessM * 0.5);
                if (tc && tc->position.y <= floorY && accel.y < 0.0f)
                {
                    accel.y = 0.0f;
                    piece->linearVelocity.y = 0.0f;
                    float horizSpeed = glm::length(glm::vec2(piece->linearVelocity.x, piece->linearVelocity.z));
                    if (horizSpeed > 1e-4f)
                    {
                        float frictionDecel = 9.8f * static_cast<float>(piece->spec.surfaceFriction);
                        float deltaV = frictionDecel * static_cast<float>(dt);
                        float newHorizSpeed = std::max(0.0f, horizSpeed - deltaV);
                        float scale = newHorizSpeed / horizSpeed;
                        piece->linearVelocity.x *= scale;
                        piece->linearVelocity.z *= scale;
                    }
                }

                piece->linearVelocity += accel * static_cast<float>(dt);
                if (tc)
                {
                    tc->position += piece->linearVelocity * static_cast<float>(dt);
                    if (tc->position.y < floorY)
                    {
                        tc->position.y = floorY;
                    }
                    worldPos = tc->position;
                }
            }

            // 5. Rest / Landing Detection -> Transition to Free
            if (piece->state != GamePieceState::Free)
            {
                piece->stateTimer += dt;
                const float speedSq = glm::dot(piece->linearVelocity, piece->linearVelocity);
                const float groundRestThreshold = static_cast<float>(piece->spec.thicknessM * 1.5);

                const bool atRestOnGround = (worldPos.y <= groundRestThreshold && speedSq < 0.01f && piece->stateTimer > 0.15);
                const bool atRestGeneral = (speedSq < 0.0025f && piece->stateTimer > 0.5);

                if (atRestOnGround || atRestGeneral)
                {
                    piece->state = GamePieceState::Free;
                    piece->stateTimer = 0.0;
                }
            }

            return !hasJoltBody || piece->muzzleCollisionMaskTicks > 0 || piece->state != GamePieceState::Free;
        };

        const size_t pieceCount = scene.GetComponentCount<GamePieceComponent>();
        if (pieceCount == 0)
        {
            lastPieceCount_ = 0;
            trackedSpecialEntities_.clear();
            return;
        }

        if (joltContext && joltContext->IsInitialized() && pieceCount > 32 && lastPieceCount_ == pieceCount)
        {
            JPH::PhysicsSystem& joltPs = joltContext->GetPhysicsSystem();
            const uint32_t numActive = joltPs.GetNumActiveBodies(JPH::EBodyType::RigidBody);
            if (numActive <= 64)
            {
                auto ensureProcessedSize = [&](Core::ECS::Core::Entity e)
                {
                    if (e >= processedMask_.size())
                    {
                        processedMask_.resize(static_cast<size_t>(e) + 1, 0);
                    }
                };
                auto addSpecialIfNeeded = [&](Core::ECS::Core::Entity e)
                {
                    if (std::find(trackedSpecialEntities_.begin(), trackedSpecialEntities_.end(), e) ==
                        trackedSpecialEntities_.end())
                    {
                        trackedSpecialEntities_.push_back(e);
                    }
                };

                clearedProcessed_.clear();
                // Process tracked non-Free / masked / non-Jolt pieces first (compact out finished ones).
                for (size_t i = 0; i < trackedSpecialEntities_.size();)
                {
                    const Core::ECS::Core::Entity e = trackedSpecialEntities_[i];
                    auto* piece = scene.IsEntityValid(e) ? scene.GetComponent<GamePieceComponent>(e) : nullptr;
                    if (!piece)
                    {
                        trackedSpecialEntities_[i] = trackedSpecialEntities_.back();
                        trackedSpecialEntities_.pop_back();
                        continue;
                    }
                    ensureProcessedSize(e);
                    if (!processedMask_[e])
                    {
                        processedMask_[e] = 1;
                        clearedProcessed_.push_back(e);
                    }
                    if (!processPiece(e, piece))
                    {
                        trackedSpecialEntities_[i] = trackedSpecialEntities_.back();
                        trackedSpecialEntities_.pop_back();
                    }
                    else
                    {
                        ++i;
                    }
                }

                // Process currently active Jolt rigid bodies that belong to GamePiece entities.
                const JPH::BodyID* activeIds = joltPs.GetActiveBodiesUnsafe(JPH::EBodyType::RigidBody);
                for (uint32_t i = 0; i < numActive; ++i)
                {
                    const JPH::Body* body = lockIface->TryGetBody(activeIds[i]);
                    if (!body) continue;
                    const uint64_t ud = body->GetUserData();
                    if (ud == 0) continue;
                    const Core::ECS::Core::Entity e = static_cast<Core::ECS::Core::Entity>(ud - 1ULL);
                    if (!scene.IsEntityValid(e)) continue;
                    ensureProcessedSize(e);
                    if (processedMask_[e]) continue;
                    auto* piece = scene.GetComponent<GamePieceComponent>(e);
                    if (!piece) continue;
                    processedMask_[e] = 1;
                    clearedProcessed_.push_back(e);
                    if (processPiece(e, piece))
                    {
                        addSpecialIfNeeded(e);
                    }
                }

                // Flush velocity zeroing for any piece that went to sleep on the previous Jolt step.
                for (const JPH::BodyID& deactId : joltContext->LastDeactivatedBodies())
                {
                    const JPH::Body* body = lockIface->TryGetBody(deactId);
                    if (!body || body->IsActive()) continue;
                    const uint64_t ud = body->GetUserData();
                    if (ud == 0) continue;
                    const Core::ECS::Core::Entity e = static_cast<Core::ECS::Core::Entity>(ud - 1ULL);
                    if (!scene.IsEntityValid(e)) continue;
                    ensureProcessedSize(e);
                    if (processedMask_[e]) continue;
                    auto* piece = scene.GetComponent<GamePieceComponent>(e);
                    if (!piece) continue;
                    processedMask_[e] = 1;
                    clearedProcessed_.push_back(e);
                    if (processPiece(e, piece))
                    {
                        addSpecialIfNeeded(e);
                    }
                }

                for (Core::ECS::Core::Entity e : clearedProcessed_)
                {
                    processedMask_[e] = 0;
                }
                return;
            }
        }

        lastPieceCount_ = pieceCount;
        trackedSpecialEntities_.clear();
        scene.Each<GamePieceComponent>([&](Core::ECS::Core::Entity entity, GamePieceComponent& gpRef)
        {
            if (processPiece(entity, &gpRef))
            {
                trackedSpecialEntities_.push_back(entity);
            }
        });
    }
}
