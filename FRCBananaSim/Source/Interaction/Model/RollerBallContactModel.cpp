/**
 * @file RollerBallContactModel.cpp
 * @brief Implementation of 3D compliant contact between a cylindrical driven roller and a spherical game piece.
 */

#include "Interaction/Model/RollerBallContactModel.h"
#include <iostream>
#include <glm/glm.hpp>
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Interaction::Model
{
    double RollerBallContactModel::CalculateEffectiveStiffness(double kBall, double kWheel, bool isWheelRigid)
    {
        double kb = std::max(10.0, kBall);
        if (isWheelRigid || kWheel <= 1e-6)
        {
            return kb;
        }

        double kw = std::max(10.0, kWheel);
        // Series springs: 1 / k_eff = 1 / kb + 1 / kw => k_eff = (kb * kw) / (kb + kw)
        return (kb * kw) / (kb + kw);
    }

    double RollerBallContactModel::CalculateHuntCrossleyNormalForce(
        double penetrationM,
        double penetrationRateMPerS,
        double effectiveK,
        double effectiveE,
        double approachSpeedMPerS)
    {
        if (penetrationM <= 1e-9 || effectiveK <= 1e-9)
        {
            return 0.0;
        }

        double e = std::clamp(effectiveE, 0.0, 1.0);
        double vApp = std::max(std::abs(approachSpeedMPerS), 0.10);
        double alpha = (1.5 * (1.0 - e)) / vApp;

        double dampingTerm = 1.0 + alpha * penetrationRateMPerS;
        if (dampingTerm <= 0.0)
        {
            return 0.0;
        }

        double force = effectiveK * (penetrationM * std::sqrt(penetrationM)) * dampingTerm;
        return std::max(0.0, force);
    }

    double RollerBallContactModel::CalculateCoreDensificationForce(
        double penetrationM,
        double deltaDensifyM,
        double densifySpanM,
        double effectiveK,
        double dampingTerm)
    {
        if (penetrationM <= deltaDensifyM || effectiveK <= 1e-9 || densifySpanM <= 1e-6)
        {
            return 0.0;
        }
        // Smooth C1 Gibson-Ashby-style foam densification ramp beyond the elastic regime.
        // Stiffness grows smoothly from 1x to ~7x local Hertz tangent stiffness without a
        // singular pole, keeping explicit sub-stepped integration energy-stable while the
        // impulse-based rigid-core constraint handles extreme core impacts.
        const double excess = std::min(penetrationM - deltaDensifyM, densifySpanM);
        const double kTangent = 1.5 * effectiveK * std::sqrt(std::max(deltaDensifyM, 1e-4));
        const double fElasticCore = 3.0 * kTangent * (excess * excess / densifySpanM);
        return std::max(0.0, fElasticCore * std::max(dampingTerm, 0.0));
    }

    RollerBallContactModel::PreparedRollerBall RollerBallContactModel::PrepareRollerBall(
        const RollerSpec& roller,
        const BallSpec& ball,
        const glm::dvec3& unitAxis)
    {
        PreparedRollerBall prep;
        const double lenSq = glm::dot(unitAxis, unitAxis);
        prep.uAxis = (lenSq > 1e-8) ? (unitAxis / std::sqrt(lenSq)) : glm::dvec3(1.0, 0.0, 0.0);
        prep.halfL = 0.5 * std::max(0.01, roller.lengthM);
        prep.rollerRadiusM = roller.radiusM;
        prep.ballRadiusM = ball.radiusM;
        prep.rSum = roller.radiusM + ball.radiusM;
        prep.kEff = CalculateEffectiveStiffness(ball.complianceK, roller.complianceK, roller.isRigidWheel);
        const double rawE = roller.isRigidWheel ? ball.restitutionE : std::min(ball.restitutionE, roller.restitutionE);
        const double eEff = std::clamp(rawE, 0.0, 1.0);
        prep.eEff = eEff;
        prep.alphaPrefactor = 1.5 * (1.0 - eEff);
        const double rMu = roller.frictionMu > 0.01 ? roller.frictionMu : 0.70;
        const double bMu = ball.surfaceFriction > 0.01 ? ball.surfaceFriction : 0.65;
        prep.muEff = (roller.isPairResolvedFriction && bMu >= 0.50) ? rMu : std::min(rMu, bMu);
        prep.isRigidWheel = roller.isRigidWheel;
        prep.deltaDensifyM = (roller.isRigidWheel ? 0.55 : 0.68) * ball.radiusM;
        prep.densifySpanM = std::max(0.004, 0.30 * ball.radiusM);
        return prep;
    }

    bool RollerBallContactModel::EvaluateContactPrepared(
        const PreparedRollerBall& prep,
        const glm::dvec3& rollerCenter,
        const glm::dvec3& rollerLinVel,
        double rollerOmegaRadS,
        const glm::dvec3& ballPos,
        const glm::dvec3& ballLinVel,
        const glm::dvec3& ballAngVel,
        double& outPenetrationM,
        double& outNormalForceN,
        double& outTractionForceN,
        double& outSlipPowerW,
        double& outLoadTorqueNm,
        glm::dvec3& outContactPoint,
        glm::dvec3& outForceOnBall,
        glm::dvec3& outTorqueOnBall)
    {
        const glm::dvec3 d0 = ballPos - rollerCenter;
        const double s = glm::dot(d0, prep.uAxis);
        if (std::abs(s) > prep.halfL)
        {
            return false;
        }

        const glm::dvec3 axisOff = prep.uAxis * s;
        const glm::dvec3 axlePoint = rollerCenter + axisOff;
        const glm::dvec3 dPerp = d0 - axisOff;
        const double distSq = glm::dot(dPerp, dPerp);
        double dist = 0.0;
        glm::dvec3 normal;
        if (distSq > 1e-12)
        {
            dist = std::sqrt(distSq);
            normal = dPerp / dist;
        }
        else
        {
            const glm::dvec3 arbitrary = std::abs(prep.uAxis.y) < 0.9 ? glm::dvec3(0.0, 1.0, 0.0) : glm::dvec3(0.0, 0.0, 1.0);
            normal = glm::normalize(glm::cross(prep.uAxis, arbitrary));
        }

        const double delta = prep.rSum - dist;
        if (delta <= 1e-7)
        {
            return false;
        }

        outPenetrationM = delta;
        outContactPoint = axlePoint + normal * (prep.rollerRadiusM - 0.5 * delta);

        const glm::dvec3 omegaRollerVec = prep.uAxis * rollerOmegaRadS;
        const glm::dvec3 rRollerContact = normal * prep.rollerRadiusM;
        const glm::dvec3 vRollerSurf = rollerLinVel + glm::cross(omegaRollerVec, rRollerContact);

        const glm::dvec3 rBallContact = -normal * prep.ballRadiusM;
        const glm::dvec3 vBallSurf = ballLinVel + glm::cross(ballAngVel, rBallContact);

        const glm::dvec3 vSlip = vRollerSurf - vBallSurf;
        const double compressionRate = -glm::dot(ballLinVel - rollerLinVel, normal);

        double fn = 0.0;
        if (delta > 1e-9 && prep.kEff > 1e-9)
        {
            const double vApp = std::max(std::abs(rollerOmegaRadS * prep.rollerRadiusM), 0.50);
            const double alpha = prep.alphaPrefactor / vApp;
            const double dampingTerm = 1.0 + alpha * compressionRate;
            if (dampingTerm > 0.0)
            {
                fn = std::max(0.0, prep.kEff * (delta * std::sqrt(delta)) * dampingTerm);
            }
            if (delta > prep.deltaDensifyM)
            {
                fn += CalculateCoreDensificationForce(
                    delta, prep.deltaDensifyM, prep.densifySpanM, prep.kEff, dampingTerm);
            }
        }
        outNormalForceN = fn;

        const glm::dvec3 vSlipTan = vSlip - normal * glm::dot(vSlip, normal);
        const double slipSpeedSq = glm::dot(vSlipTan, vSlipTan);

        glm::dvec3 ft(0.0);
        double traction = 0.0;
        double slipPower = 0.0;
        if (slipSpeedSq > 1e-10 && fn > 1e-6)
        {
            const double slipSpeed = std::sqrt(slipSpeedSq);
            const double tanhVal = (slipSpeed > 0.95) ? 1.0 : std::tanh(slipSpeed / 0.05);
            const double ftMag = prep.muEff * fn * tanhVal;
            ft = (vSlipTan / slipSpeed) * ftMag;
            traction = ftMag;
            slipPower = ftMag * slipSpeed;
        }
        outTractionForceN = traction;
        outSlipPowerW = slipPower;

        outForceOnBall = normal * fn + ft;
        outTorqueOnBall = glm::cross(rBallContact, ft);
        outLoadTorqueNm = glm::dot(glm::cross(rRollerContact, ft), prep.uAxis);
        return true;
    }

    ContactResponse RollerBallContactModel::EvaluateContact(
        const RollerSpec& roller,
        const BallSpec& ball,
        const RollerKinematics& rollerKin,
        const BallKinematics& ballKin)
    {
        ContactResponse resp;
        resp.hasContact = false;

        glm::vec3 uAxis = glm::length(rollerKin.axis) > 1e-4f ? glm::normalize(rollerKin.axis) : glm::vec3(1.0f, 0.0f, 0.0f);
        double halfL = 0.5 * std::max(0.01, roller.lengthM);

        // 1. Closest point on the roller axis segment to the ball center
        glm::vec3 d0 = ballKin.position - rollerKin.center;
        double s = glm::dot(d0, uAxis);

        // A cylindrical roller only contacts game pieces along its active cylindrical span.
        // The flat end caps are housed inside bearings and cheek plates.
        if (std::abs(s) > halfL)
        {
            return resp; // Outside axial span of roller
        }

        glm::vec3 axlePoint = rollerKin.center + uAxis * static_cast<float>(s);

        // Perpendicular offset vector from axle line to ball center
        glm::vec3 dPerp = d0 - uAxis * static_cast<float>(s);
        double dist = glm::length(dPerp);

        glm::vec3 normal(0.0f, 1.0f, 0.0f);
        if (dist > 1e-6)
        {
            normal = dPerp / static_cast<float>(dist);
        }
        else
        {
            // Ball center is directly on the axle line; pick an arbitrary orthogonal vector
            glm::vec3 arbitrary = std::abs(uAxis.y) < 0.9f ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
            normal = glm::normalize(glm::cross(uAxis, arbitrary));
            dist = 0.0;
        }

        double rSum = roller.radiusM + ball.radiusM;
        double delta = rSum - dist;
        if (delta <= 1e-7)
        {
            return resp; // No contact
        }

        // Contact is active
        resp.hasContact = true;
        resp.penetrationM = delta;
        resp.contactNormalWorld = normal;
        resp.axleBearingPointWorld = axlePoint;
        resp.contactPointWorld = axlePoint + normal * static_cast<float>(roller.radiusM - 0.5 * delta);

        // 2. Relative velocity at the contact interface
        // Roller angular velocity vector
        glm::vec3 omegaRollerVec = uAxis * static_cast<float>(rollerKin.angularVelocityRadS);
        glm::vec3 rRollerContact = normal * static_cast<float>(roller.radiusM);
        glm::vec3 vRollerSurf = rollerKin.linearVelocity + glm::cross(omegaRollerVec, rRollerContact);

        // Ball surface velocity at contact point
        glm::vec3 rBallContact = -normal * static_cast<float>(ball.radiusM);
        glm::vec3 vBallSurf = ballKin.linearVelocity + glm::cross(ballKin.angularVelocity, rBallContact);

        // Relative velocity of roller surface relative to ball surface
        glm::vec3 vSlip = vRollerSurf - vBallSurf;

        // Compression rate: delta_dot = -(v_ball - v_axle) . normal
        double compressionRate = -glm::dot(ballKin.linearVelocity - rollerKin.linearVelocity, normal);
        resp.compressionRateMPerS = compressionRate;

        // 3. Normal Force (Hunt-Crossley with series compliance + foam densification core)
        double kEff = CalculateEffectiveStiffness(ball.complianceK, roller.complianceK, roller.isRigidWheel);
        double eEff = roller.isRigidWheel ? ball.restitutionE : std::min(ball.restitutionE, roller.restitutionE);
        double vApp = std::max(std::abs(rollerKin.angularVelocityRadS * roller.radiusM), 0.50);

        double fn = CalculateHuntCrossleyNormalForce(delta, compressionRate, kEff, eEff, vApp);
        const double deltaDensify = (roller.isRigidWheel ? 0.55 : 0.68) * ball.radiusM;
        if (delta > deltaDensify)
        {
            const double eClamped = std::clamp(eEff, 0.0, 1.0);
            const double dampingTerm = 1.0 + (1.5 * (1.0 - eClamped) / vApp) * compressionRate;
            fn += CalculateCoreDensificationForce(
                delta, deltaDensify, std::max(0.004, 0.30 * ball.radiusM), kEff, dampingTerm);
        }
        resp.normalForceN = fn;

        // 4. Tangential Friction Force
        // Decompose slip velocity into tangential component
        glm::vec3 vSlipTan = vSlip - normal * glm::dot(vSlip, normal);
        float slipSpeed = glm::length(vSlipTan);

        double rMu = roller.frictionMu > 0.01 ? roller.frictionMu : 0.70;
        double bMu = ball.surfaceFriction > 0.01 ? ball.surfaceFriction : 0.65;
        double muEff = (roller.isPairResolvedFriction && bMu >= 0.50) ? rMu : std::min(rMu, bMu);

        glm::vec3 ft(0.0f);
        if (slipSpeed > 1e-5f && fn > 1e-6)
        {
            const double tanhVal = (slipSpeed > 0.95f) ? 1.0 : std::tanh(static_cast<double>(slipSpeed) / 0.05);
            double ftMag = muEff * fn * tanhVal;
            ft = (vSlipTan / slipSpeed) * static_cast<float>(ftMag);
            resp.tractionForceN = ftMag;
            resp.slipPowerW = ftMag * static_cast<double>(slipSpeed);
        }

        // 5. Apply Forces & Torques (Newton's Third Law by Construction)
        // Force on ball: F_normal + F_tangential
        resp.forceOnBallN = normal * static_cast<float>(fn) + ft;

        // Torque on ball: r_ball x F_t
        resp.torqueOnBallNm = glm::cross(rBallContact, ft);

        // Equal and opposite reaction force on roller axle bearing
        resp.forceOnRollerAxleN = -resp.forceOnBallN;

        // Signed load torque on roller motor:
        // Load torque opposes the spin direction: tau_load = -[(r_roller x (-F_t)) . uAxis]
        // = (r_roller x F_t) . uAxis
        glm::vec3 rollerTorqueVec = glm::cross(rRollerContact, ft);
        resp.loadTorqueOnMotorNm = static_cast<double>(glm::dot(rollerTorqueVec, uAxis));

        return resp;
    }

    ContactResponse RollerBallContactModel::EvaluateDiskContact(
        const RollerSpec& roller,
        const DiskSpec& disk,
        const RollerKinematics& rollerKin,
        const DiskKinematics& diskKin)
    {
        ContactResponse resp;

        glm::vec3 uAxis = glm::length(rollerKin.axis) > 1e-4f ? glm::normalize(rollerKin.axis) : glm::vec3(1.0f, 0.0f, 0.0f);
        double halfL = 0.5 * std::max(0.01, roller.lengthM);

        // 1. Closest point on the roller axle to the disk center
        glm::vec3 d0 = diskKin.position - rollerKin.center;
        double s = glm::dot(d0, uAxis);
        double sClamp = std::clamp(s, -halfL, halfL);
        glm::vec3 axlePoint = rollerKin.center + uAxis * static_cast<float>(sClamp);

        // Lateral distance along roller axis
        double lateralDist = std::abs(s - sClamp);
        if (lateralDist > disk.outerRadiusM)
        {
            return resp; // Outside axial reach
        }

        // 2. Disk normal & vertical clearance (symmetric for rollers above OR below the disk)
        glm::vec3 uDiskNormal = glm::length(diskKin.planeNormal) > 1e-4f
            ? glm::normalize(diskKin.planeNormal)
            : glm::vec3(0.0f, 1.0f, 0.0f);
        double halfThick = 0.5 * std::max(0.005, disk.thicknessM);

        // Signed height of roller axle relative to disk center along disk normal
        double hRoller = glm::dot(axlePoint - diskKin.position, uDiskNormal);
        double signY = (hRoller >= 0.0) ? 1.0 : -1.0;
        glm::vec3 faceNormal = uDiskNormal * static_cast<float>(signY); // Points from disk toward roller face
        double hAboveFace = std::abs(hRoller) - halfThick;

        if (hAboveFace > roller.radiusM)
        {
            return resp; // Roller is clear of both top and bottom faces
        }

        double deltaY = roller.radiusM - hAboveFace;
        if (deltaY <= 1e-7)
        {
            return resp; // No vertical penetration
        }

        // 3. Planar direction perpendicular to both uAxis and uDiskNormal
        glm::vec3 fwdDir = glm::cross(uAxis, uDiskNormal);
        float fwdLen = glm::length(fwdDir);
        if (fwdLen < 1e-4f)
        {
            glm::vec3 arb = std::abs(uDiskNormal.y) < 0.9f ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
            fwdDir = glm::normalize(arb - uDiskNormal * glm::dot(arb, uDiskNormal));
        }
        else
        {
            fwdDir = fwdDir / fwdLen;
        }

        // Project offset from disk center to axle point onto disk plane
        glm::vec3 planarOffset = (axlePoint - diskKin.position) - uDiskNormal * static_cast<float>(hRoller);
        double lateralChord = std::abs(glm::dot(planarOffset, uAxis));
        if (lateralChord >= disk.outerRadiusM)
        {
            return resp; // Outside disk circular footprint
        }

        double chordHalf = std::sqrt(std::max(0.0, disk.outerRadiusM * disk.outerRadiusM - lateralChord * lateralChord));
        double fwdOffset = glm::dot(planarOffset, fwdDir);

        double edge1 = -fwdOffset - chordHalf;
        double edge2 = -fwdOffset + chordHalf;
        double fwdMin = std::min(edge1, edge2);
        double fwdMax = std::max(edge1, edge2);

        // Check forward overlap with roller cylinder
        if (fwdMin > roller.radiusM || fwdMax < -roller.radiusM)
        {
            return resp; // Not in forward contact
        }

        // 4. Resolve normal, penetration depth, and contact point
        double delta = 0.0;
        glm::vec3 normal(0.0f);
        glm::vec3 contactPoint(0.0f);

        if (fwdMin <= 0.0 && fwdMax >= 0.0)
        {
            // Direct roller squeeze on flat face of disk (pushes inward from roller toward disk)
            delta = deltaY;
            normal = -faceNormal;
            contactPoint = axlePoint + normal * static_cast<float>(roller.radiusM - 0.5 * delta);
        }
        else
        {
            // Nip contact on entering or exiting edge
            float closestEdgeFwd = (fwdMax < 0.0) ? static_cast<float>(fwdMax) : static_cast<float>(fwdMin);
            glm::vec3 deltaR = -faceNormal * static_cast<float>(hAboveFace) + fwdDir * closestEdgeFwd;
            double d = glm::length(deltaR);
            delta = roller.radiusM - d;
            if (delta <= 1e-7 || d <= 1e-7)
            {
                return resp; // No contact
            }
            normal = deltaR / static_cast<float>(d);
            contactPoint = axlePoint + normal * static_cast<float>(roller.radiusM - 0.5 * delta);
        }

        // 5. Hunt-Crossley Normal Force
        resp.hasContact = true;
        resp.penetrationM = delta;
        resp.contactNormalWorld = normal;
        resp.axleBearingPointWorld = axlePoint;
        resp.contactPointWorld = contactPoint;

        double compressionRate = -glm::dot(diskKin.linearVelocity - rollerKin.linearVelocity, normal);
        resp.compressionRateMPerS = compressionRate;

        double kEff = CalculateEffectiveStiffness(disk.complianceK, roller.complianceK, roller.isRigidWheel);
        double eEff = roller.isRigidWheel ? disk.restitutionE : std::min(disk.restitutionE, roller.restitutionE);
        double vApp = std::max(std::abs(rollerKin.angularVelocityRadS * roller.radiusM), 0.50);

        double fn = CalculateHuntCrossleyNormalForce(delta, compressionRate, kEff, eEff, vApp);
        resp.normalForceN = fn;

        // 6. Tangential Friction Force
        glm::vec3 omegaRollerVec = uAxis * static_cast<float>(rollerKin.angularVelocityRadS);
        glm::vec3 rRollerContact = normal * static_cast<float>(roller.radiusM);
        glm::vec3 vRollerSurf = rollerKin.linearVelocity + glm::cross(omegaRollerVec, rRollerContact);

        glm::vec3 rDiskContact = contactPoint - diskKin.position;
        glm::vec3 vDiskSurf = diskKin.linearVelocity + glm::cross(diskKin.angularVelocity, rDiskContact);

        glm::vec3 vSlip = vRollerSurf - vDiskSurf;
        glm::vec3 vSlipTan = vSlip - normal * glm::dot(vSlip, normal);
        float slipSpeed = glm::length(vSlipTan);

        double rMu = roller.frictionMu > 0.01 ? roller.frictionMu : 0.70;
        double dMu = disk.surfaceFriction > 0.01 ? disk.surfaceFriction : 0.65;
        double muEff = (roller.isPairResolvedFriction && dMu >= 0.50) ? rMu : std::min(rMu, dMu);

        glm::vec3 ft(0.0f);
        if (slipSpeed > 1e-5f && fn > 1e-6)
        {
            const double tanhVal = (slipSpeed > 0.95f) ? 1.0 : std::tanh(static_cast<double>(slipSpeed) / 0.05);
            double ftMag = muEff * fn * tanhVal;
            ft = (vSlipTan / slipSpeed) * static_cast<float>(ftMag);
            resp.tractionForceN = ftMag;
            resp.slipPowerW = ftMag * static_cast<double>(slipSpeed);
        }

        // 7. Apply Forces & Torques (Newton's Third Law by Construction)
        resp.forceOnBallN = normal * static_cast<float>(fn) + ft;
        resp.torqueOnBallNm = glm::cross(rDiskContact, ft);

        resp.forceOnRollerAxleN = -resp.forceOnBallN;

        glm::vec3 rollerTorqueVec = glm::cross(rRollerContact, ft);
        resp.loadTorqueOnMotorNm = static_cast<double>(glm::dot(rollerTorqueVec, uAxis));

        return resp;
    }

    EnergyBalanceReport RollerBallContactModel::ComputeEnergyBalance(
        double flywheelInertiaKgm2,
        double initialOmegaRadPerSec,
        double finalOmegaRadPerSec,
        double pieceMassKg,
        double pieceExitSpeedMPerS,
        double totalDissipatedEnergyJ)
    {
        EnergyBalanceReport report;
        constexpr double radPerSecToRpm = 60.0 / (2.0 * 3.14159265358979323846);
        report.initialFlywheelRPM = initialOmegaRadPerSec * radPerSecToRpm;
        report.finalFlywheelRPM = finalOmegaRadPerSec * radPerSecToRpm;

        double eFwInit = 0.5 * flywheelInertiaKgm2 * (initialOmegaRadPerSec * initialOmegaRadPerSec);
        double eFwFinal = 0.5 * flywheelInertiaKgm2 * (finalOmegaRadPerSec * finalOmegaRadPerSec);
        report.flywheelDeltaEnergyJ = std::max(0.0, eFwInit - eFwFinal);

        report.projectileKineticEnergyJ = 0.5 * pieceMassKg * (pieceExitSpeedMPerS * pieceExitSpeedMPerS);
        report.totalDissipatedEnergyJ = totalDissipatedEnergyJ;

        report.balanceResidualJ = report.flywheelDeltaEnergyJ - (report.projectileKineticEnergyJ + report.totalDissipatedEnergyJ);

        if (report.flywheelDeltaEnergyJ > 1e-4)
        {
            report.balanceErrorPercent = 100.0 * std::abs(report.balanceResidualJ) / report.flywheelDeltaEnergyJ;
        }
        else
        {
            report.balanceErrorPercent = 0.0;
        }

        report.isEnergyConserved = (report.flywheelDeltaEnergyJ >= report.projectileKineticEnergyJ - 1e-3)
            && (report.balanceErrorPercent <= 10.0);

        return report;
    }
}
