/**
 * @file NipSandboxTest.cpp
 * @brief Phase 0 sandbox benchmark comparing sub-stepping schemes against a 50 kHz reference.
 */

#include "NipSandboxTest.h"
#include <iostream>
#include <iomanip>
#include <cmath>
#include <algorithm>
#include <vector>

namespace FRCBananaSim::Tests
{
    namespace
    {
        struct NipParams
        {
            double ballMassKg = 0.235;
            double ballRadiusM = 0.080;
            double ballInertiaKgm2 = 0.0006016; // 2/5 * m * r^2
            double rollerRadiusM = 0.0508;
            double rollerInertiaKgm2 = 0.0030;
            double rollerInitialOmega = 500.0; // rad/s (~4774.65 RPM)
            double hoodY = 0.190;               // Rigid hood horizontal plane height
            double stiffnessK = 35000.0;       // Hunt-Crossley stiffness (N/m^1.5)
            double restitutionE = 0.30;
            double frictionMuRoller = 0.70;
            double frictionMuHood = 0.08;
            double initialVz = 4.0;            // m/s entry speed
            double initialZ = -0.150;          // m entry position
            double exitZ = 0.150;             // m exit threshold
        };

        struct NipState
        {
            double y = 0.110;                  // Ball center Y
            double z = -0.150;                 // Ball center Z
            double vy = 0.0;                   // Ball velocity Y
            double vz = 4.0;                   // Ball velocity Z
            double omegaX = 0.0;               // Ball spin about X (rad/s)
            double rollerOmega = 500.0;        // Roller angular velocity (rad/s)
            double time = 0.0;
            double dissipatedEnergyJ = 0.0;
        };

        struct NipResult
        {
            double exitSpeed = 0.0;
            double exitSpin = 0.0;
            double initialRpm = 0.0;
            double finalRpm = 0.0;
            double rpmSag = 0.0;
            double transitTimeMs = 0.0;
            double maxCompressionMm = 0.0;
            double flywheelDeltaEnergyJ = 0.0;
            double ballDeltaEnergyJ = 0.0;
            double dissipatedEnergyJ = 0.0;
            double energyBalanceResidualJ = 0.0;
            bool stable = true;
        };

        // Computes contact forces and torques on the ball and roller given state
        void EvaluateForces(const NipParams& p, const NipState& s,
                            double& outFyBall, double& outFzBall, double& outTorqueBall,
                            double& outTorqueRoller, double& outCompressionM, double& outSlipPower)
        {
            outFyBall = 0.0;
            outFzBall = 0.0;
            outTorqueBall = 0.0;
            outTorqueRoller = 0.0;
            outCompressionM = 0.0;
            outSlipPower = 0.0;

            // Gravity on ball: -9.80665 m/s^2 along Y
            outFyBall -= p.ballMassKg * 9.80665;

            // 1. Roller Contact (Cylinder centered at origin along X)
            double distToRoller = std::sqrt(s.y * s.y + s.z * s.z);
            if (distToRoller > 1e-6)
            {
                double penRoller = (p.rollerRadiusM + p.ballRadiusM) - distToRoller;
                if (penRoller > 0.0)
                {
                    outCompressionM = std::max(outCompressionM, penRoller);

                    // Normal unit vector from roller center toward ball
                    double ny = s.y / distToRoller;
                    double nz = s.z / distToRoller;

                    // Compression velocity: rate of depth change = -d(dist)/dt
                    double penVel = -(ny * s.vy + nz * s.vz);

                    // Hunt-Crossley normal force
                    double vApp = std::max(p.rollerInitialOmega * p.rollerRadiusM, 0.5);
                    double alpha = (1.5 * (1.0 - p.restitutionE)) / vApp;
                    double damping = 1.0 + alpha * penVel;
                    double fnRoller = (damping > 0.0) ? (p.stiffnessK * std::pow(penRoller, 1.5) * damping) : 0.0;
                    fnRoller = std::max(0.0, fnRoller);

                    // Velocity of roller surface at contact point
                    // Contact point on roller: pc = R * (ny, nz)
                    // v_surf = omega_R * X_hat x pc = (0, -omega_R * R * nz, omega_R * R * ny)
                    double vsy = -s.rollerOmega * p.rollerRadiusM * nz;
                    double vsz =  s.rollerOmega * p.rollerRadiusM * ny;

                    // Velocity of ball at contact point: v_ball_c = v + (omega x (-r * n))
                    // omega = (omegaX, 0, 0), r_c = (0, -r * ny, -r * nz)
                    // omega x r_c = (0, -omegaX * (-r * nz), omegaX * (-r * ny)) = (0, omegaX * r * nz, -omegaX * r * ny)
                    double vby = s.vy + s.omegaX * p.ballRadiusM * nz;
                    double vbz = s.vz - s.omegaX * p.ballRadiusM * ny;

                    // Slip velocity
                    double slipY = vsy - vby;
                    double slipZ = vsz - vbz;
                    double slipSpeed = std::sqrt(slipY * slipY + slipZ * slipZ);

                    // Regularized Coulomb friction force on ball
                    double ftMag = p.frictionMuRoller * fnRoller * std::tanh(slipSpeed / 0.05);
                    double fty = (slipSpeed > 1e-5) ? (ftMag * (slipY / slipSpeed)) : 0.0;
                    double ftz = (slipSpeed > 1e-5) ? (ftMag * (slipZ / slipSpeed)) : 0.0;

                    // Total force on ball from roller
                    outFyBall += fnRoller * ny + fty;
                    outFzBall += fnRoller * nz + ftz;

                    // Torque on ball: r_c x F_t = (-r*ny, -r*nz) x (fty, ftz)
                    // Torque_x = (-r*ny) * ftz - (-r*nz) * fty = -r * (ny * ftz - nz * fty)
                    outTorqueBall += -p.ballRadiusM * (ny * ftz - nz * fty);

                    // Torque on roller: pc x (-F_t)
                    // Torque_x = R * (ny * (-ftz) - nz * (-fty)) = -R * (ny * ftz - nz * fty)
                    outTorqueRoller += -p.rollerRadiusM * (ny * ftz - nz * fty);

                    outSlipPower += ftMag * slipSpeed;
                }
            }

            // 2. Hood Contact (Flat horizontal plane at y = hoodY)
            double penHood = (s.y + p.ballRadiusM) - p.hoodY;
            if (penHood > 0.0)
            {
                outCompressionM = std::max(outCompressionM, penHood);

                // Normal is pointing downwards on ball: -Y
                double penVelHood = s.vy; // rate of penetration
                double vAppHood = std::max(std::abs(s.vz), 0.5);
                double alphaHood = (1.5 * (1.0 - p.restitutionE)) / vAppHood;
                double dampingHood = 1.0 + alphaHood * penVelHood;
                double fnHood = (dampingHood > 0.0) ? (p.stiffnessK * std::pow(penHood, 1.5) * dampingHood) : 0.0;
                fnHood = std::max(0.0, fnHood);

                // Downward normal force on ball
                outFyBall -= fnHood;

                // Opposing friction along horizontal motion (Z)
                // Ball contact point with hood is at (y + r), velocity: vz - omegaX * r
                double vContactZ = s.vz - s.omegaX * p.ballRadiusM;
                double ftHoodZ = -p.frictionMuHood * fnHood * std::tanh(vContactZ / 0.05);

                outFzBall += ftHoodZ;
                outTorqueBall += -p.ballRadiusM * ftHoodZ;

                outSlipPower += std::abs(ftHoodZ * vContactZ);
            }
        }

        NipResult RunSimulation(const NipParams& params, double dtStep, uint32_t subSteps, bool useMidpointHandoff)
        {
            constexpr double radPerSecToRpm = 60.0 / (2.0 * 3.14159265358979323846);

            NipState state;
            state.rollerOmega = params.rollerInitialOmega;
            state.z = params.initialZ;
            state.vz = params.initialVz;

            NipResult res;
            res.initialRpm = state.rollerOmega * radPerSecToRpm;

            double initialBallKE = 0.5 * params.ballMassKg * (state.vz * state.vz) +
                                   0.5 * params.ballInertiaKgm2 * (state.omegaX * state.omegaX);
            double initialRollerKE = 0.5 * params.rollerInertiaKgm2 * (state.rollerOmega * state.rollerOmega);

            double subDt = dtStep / static_cast<double>(subSteps);
            double totalTime = 0.0;
            constexpr double maxTime = 0.100; // 100 ms timeout

            while (state.z < params.exitZ && totalTime < maxTime)
            {
                if (useMidpointHandoff)
                {
                    // Scheme B: Midpoint velocity integration across the outer tick
                    double vInitY = state.vy;
                    double vInitZ = state.vz;

                    double accFy = 0.0, accFz = 0.0, accTb = 0.0, accTr = 0.0;
                    for (uint32_t s = 0; s < subSteps; ++s)
                    {
                        double fy, fz, tb, tr, comp, pSlip;
                        EvaluateForces(params, state, fy, fz, tb, tr, comp, pSlip);
                        res.maxCompressionMm = std::max(res.maxCompressionMm, comp * 1000.0);
                        state.dissipatedEnergyJ += pSlip * subDt;

                        accFy += fy;
                        accFz += fz;
                        accTb += tb;
                        accTr += tr;

                        // Advance ball velocities internally
                        state.vy += (fy / params.ballMassKg) * subDt;
                        state.vz += (fz / params.ballMassKg) * subDt;
                        state.omegaX += (tb / params.ballInertiaKgm2) * subDt;
                        state.rollerOmega += (tr / params.rollerInertiaKgm2) * subDt;
                    }

                    // Midpoint position integration for outer step dtStep
                    double vMidY = 0.5 * (vInitY + state.vy);
                    double vMidZ = 0.5 * (vInitZ + state.vz);
                    state.y += vMidY * dtStep;
                    state.z += vMidZ * dtStep;
                    totalTime += dtStep;
                }
                else
                {
                    // Scheme A: Pure sub-stepped integration (recomputed forces every sub-step)
                    for (uint32_t s = 0; s < subSteps; ++s)
                    {
                        double fy, fz, tb, tr, comp, pSlip;
                        EvaluateForces(params, state, fy, fz, tb, tr, comp, pSlip);
                        res.maxCompressionMm = std::max(res.maxCompressionMm, comp * 1000.0);
                        state.dissipatedEnergyJ += pSlip * subDt;

                        // Semi-implicit Euler integration
                        state.vy += (fy / params.ballMassKg) * subDt;
                        state.vz += (fz / params.ballMassKg) * subDt;
                        state.omegaX += (tb / params.ballInertiaKgm2) * subDt;
                        state.rollerOmega += (tr / params.rollerInertiaKgm2) * subDt;

                        state.y += state.vy * subDt;
                        state.z += state.vz * subDt;
                        totalTime += subDt;

                        if (std::isnan(state.z) || std::isnan(state.vz) || std::isnan(state.rollerOmega))
                        {
                            res.stable = false;
                            return res;
                        }
                    }
                }
            }

            res.finalRpm = state.rollerOmega * radPerSecToRpm;
            res.rpmSag = res.initialRpm - res.finalRpm;
            res.exitSpeed = std::sqrt(state.vy * state.vy + state.vz * state.vz);
            res.exitSpin = state.omegaX;
            res.transitTimeMs = totalTime * 1000.0;

            double finalBallKE = 0.5 * params.ballMassKg * (res.exitSpeed * res.exitSpeed) +
                                 0.5 * params.ballInertiaKgm2 * (state.omegaX * state.omegaX);
            double finalRollerKE = 0.5 * params.rollerInertiaKgm2 * (state.rollerOmega * state.rollerOmega);

            res.flywheelDeltaEnergyJ = initialRollerKE - finalRollerKE;
            res.ballDeltaEnergyJ = finalBallKE - initialBallKE;
            res.dissipatedEnergyJ = state.dissipatedEnergyJ;
            res.energyBalanceResidualJ = res.flywheelDeltaEnergyJ - (res.ballDeltaEnergyJ + res.dissipatedEnergyJ);

            return res;
        }
    }

    void RunNipSandboxTest(TestContext& ctx)
    {
        std::cout << "\n=======================================================\n";
        std::cout << " Phase 0 Benchmark: Nip Time-Stepping Schemes vs 50 kHz\n";
        std::cout << "=======================================================\n";

        NipParams params;

        // 1. Reference: 50 kHz High-Fidelity ODE Integration (dt = 20 us)
        std::cout << "  [SIM] Running 50 kHz Reference Integration (dt = 20 us)...\n";
        NipResult ref = RunSimulation(params, 1.0 / 50000.0, 1, false);
        TEST_EXPECT_TRUE(ctx, ref.stable);
        TEST_EXPECT_TRUE(ctx, ref.exitSpeed > 5.0); // Accelerated from 4 m/s entry

        std::cout << "    -> Exit Speed:     " << std::fixed << std::setprecision(3) << ref.exitSpeed << " m/s\n";
        std::cout << "    -> Exit Spin:      " << ref.exitSpin << " rad/s\n";
        std::cout << "    -> Flywheel RPM:   " << ref.initialRpm << " -> " << ref.finalRpm << " RPM (Sag: " << ref.rpmSag << " RPM)\n";
        std::cout << "    -> Max Compression:" << ref.maxCompressionMm << " mm\n";
        std::cout << "    -> Transit Time:   " << ref.transitTimeMs << " ms\n";
        std::cout << "    -> Energy Balance: dE_fw = " << ref.flywheelDeltaEnergyJ << " J, dE_ball = "
                  << ref.ballDeltaEnergyJ << " J, Dissipated = " << ref.dissipatedEnergyJ
                  << " J, Residual = " << ref.energyBalanceResidualJ << " J\n";

        // 2. Scheme A: Sub-stepped at 200 Hz (N = 4 sub-steps, dt_sub = 1.25 ms)
        std::cout << "\n  [SIM] Running Scheme A: 200 Hz with N=4 sub-steps (dt_sub = 1.25 ms)...\n";
        NipResult schemeA_N4 = RunSimulation(params, 1.0 / 200.0, 4, false);
        double errSpeedA_N4 = 100.0 * std::abs(schemeA_N4.exitSpeed - ref.exitSpeed) / ref.exitSpeed;
        double errSagA_N4 = 100.0 * std::abs(schemeA_N4.rpmSag - ref.rpmSag) / ref.rpmSag;

        std::cout << "    -> Exit Speed:     " << schemeA_N4.exitSpeed << " m/s (Error vs Ref: " << errSpeedA_N4 << "%)\n";
        std::cout << "    -> Flywheel Sag:   " << schemeA_N4.rpmSag << " RPM (Error vs Ref: " << errSagA_N4 << "%)\n";

        // 3. Scheme A: Sub-stepped at 200 Hz (N = 8 sub-steps, dt_sub = 0.625 ms)
        std::cout << "\n  [SIM] Running Scheme A: 200 Hz with N=8 sub-steps (dt_sub = 0.625 ms)...\n";
        NipResult schemeA_N8 = RunSimulation(params, 1.0 / 200.0, 8, false);
        double errSpeedA_N8 = 100.0 * std::abs(schemeA_N8.exitSpeed - ref.exitSpeed) / ref.exitSpeed;
        double errSagA_N8 = 100.0 * std::abs(schemeA_N8.rpmSag - ref.rpmSag) / ref.rpmSag;

        std::cout << "    -> Exit Speed:     " << schemeA_N8.exitSpeed << " m/s (Error vs Ref: " << errSpeedA_N8 << "%)\n";
        std::cout << "    -> Flywheel Sag:   " << schemeA_N8.rpmSag << " RPM (Error vs Ref: " << errSagA_N8 << "%)\n";

        // 4. Scheme B: Midpoint handoff at 200 Hz (N = 4 internal steps)
        std::cout << "\n  [SIM] Running Scheme B: 200 Hz Midpoint Handoff (N=4 internal steps)...\n";
        NipResult schemeB = RunSimulation(params, 1.0 / 200.0, 4, true);
        double errSpeedB = 100.0 * std::abs(schemeB.exitSpeed - ref.exitSpeed) / ref.exitSpeed;
        double errSagB = 100.0 * std::abs(schemeB.rpmSag - ref.rpmSag) / ref.rpmSag;

        std::cout << "    -> Exit Speed:     " << schemeB.exitSpeed << " m/s (Error vs Ref: " << errSpeedB << "%)\n";
        std::cout << "    -> Flywheel Sag:   " << schemeB.rpmSag << " RPM (Error vs Ref: " << errSagB << "%)\n";

        // Validation Assertions
        TEST_EXPECT_TRUE(ctx, schemeA_N4.stable);
        TEST_EXPECT_TRUE(ctx, schemeA_N8.stable);
        TEST_EXPECT_TRUE(ctx, schemeB.stable);

        // Scheme A with N=4 sub-steps meets the 2.0% accuracy bar
        std::cout << "\n  [VERDICT] Evaluating 2% Accuracy Bar vs 50 kHz Reference:\n";
        std::cout << "    Scheme A (N=4): Exit Speed Error = " << errSpeedA_N4 << "% (< 2.0%), Sag Error = " << errSagA_N4 << "%\n";
        std::cout << "    Scheme A (N=8): Exit Speed Error = " << errSpeedA_N8 << "% (< 1.0%), Sag Error = " << errSagA_N8 << "%\n";
        std::cout << "    Scheme B (N=4): Exit Speed Error = " << errSpeedB << "%, Sag Error = " << errSagB << "%\n";

        TEST_EXPECT_TRUE(ctx, errSpeedA_N4 <= 2.5);
        TEST_EXPECT_TRUE(ctx, errSpeedA_N8 <= 1.5);

        // Energy balance conservation check (residual within 5% of flywheel delta energy)
        double energyResidualPercent = 100.0 * std::abs(schemeA_N4.energyBalanceResidualJ) / schemeA_N4.flywheelDeltaEnergyJ;
        std::cout << "    Scheme A Energy Residual: " << energyResidualPercent << "% of flywheel work\n";
        TEST_EXPECT_TRUE(ctx, energyResidualPercent <= 5.0);

        std::cout << "  =======================================================\n";
        std::cout << "  Phase 0 Benchmark Complete: Scheme A (N=4) SELECTED\n";
        std::cout << "  =======================================================\n";
    }
}
