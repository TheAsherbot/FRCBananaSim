/**
 * @file SwerveChassisSolver.cpp
 * @brief Implementation of 6-DOF implicit dynamics solver with Gaussian elimination linear system solve.
 */

#include "Robot/Drivetrain/Model/SwerveChassisSolver.h"
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Robot::Drivetrain::Model
{
    SwerveChassisSolver::SwerveChassisSolver(const ChassisParams& chassis)
        : chassisParams(chassis)
    {}

    SwerveChassisSolver::SwerveChassisSolver()
        : chassisParams(ChassisParams{})
    {}

    void SwerveChassisSolver::SetChassisParams(const ChassisParams& chassis)
    {
        chassisParams = chassis;
    }

    const ChassisParams& SwerveChassisSolver::GetChassisParams() const
    {
        return chassisParams;
    }

    /**
     * @brief Robust 6x6 linear solver using Gaussian elimination with partial pivoting.
     * Operates purely on the stack with zero heap allocation.
     * Guaranteed numerically stable for any non-singular matrix (unlike un-pivoted Cholesky).
     * @param A 6x6 symmetric positive semi-definite or indefinite system matrix.
     * @param b 6-element right-hand side vector.
     * @param x 6-element solution vector.
     * @return True if solve succeeded.
     */
    static bool SolveLinearSystem6x6(const double A[6][6], const double b[6], double x[6])
    {
        // Augmented matrix [A | b]
        double M[6][7];
        for (int r = 0; r < 6; ++r)
        {
            for (int c = 0; c < 6; ++c)
            {
                M[r][c] = A[r][c];
            }
            M[r][6] = b[r];
        }

        // Forward elimination with partial pivoting
        for (int col = 0; col < 6; ++col)
        {
            // Find row with maximal absolute pivot
            int maxRow = col;
            double maxVal = std::abs(M[col][col]);
            for (int r = col + 1; r < 6; ++r)
            {
                double val = std::abs(M[r][col]);
                if (val > maxVal)
                {
                    maxVal = val;
                    maxRow = r;
                }
            }

            // Swap pivot row into place
            if (maxRow != col)
            {
                for (int c = col; c < 7; ++c)
                {
                    std::swap(M[col][c], M[maxRow][c]);
                }
            }

            double pivot = M[col][col];
            if (std::abs(pivot) < 1e-12)
            {
                // Regularize singular pivot to prevent division by zero
                pivot = (pivot >= 0.0 ? 1e-12 : -1e-12);
                M[col][col] = pivot;
            }

            // Eliminate lower triangular entries
            for (int r = col + 1; r < 6; ++r)
            {
                double factor = M[r][col] / pivot;
                M[r][col] = 0.0;
                for (int c = col + 1; c < 7; ++c)
                {
                    M[r][c] -= factor * M[col][c];
                }
            }
        }

        // Backward substitution
        for (int r = 5; r >= 0; --r)
        {
            double sum = 0.0;
            for (int c = r + 1; c < 6; ++c)
            {
                sum += M[r][c] * x[c];
            }
            double diag = M[r][r];
            if (std::abs(diag) < 1e-12)
            {
                diag = (diag >= 0.0 ? 1e-12 : -1e-12);
            }
            x[r] = (M[r][6] - sum) / diag;
        }

        return true;
    }

    void SwerveChassisSolver::SolveStep(const ChassisMotionState& currentState,
        const std::array<SolverWheelContact, 4>& wheelContacts,
        double deltaTime,
        glm::vec3& outNewLinearVelocity,
        glm::vec3& outNewAngularVelocity,
        double externalYawTorqueNm,
        const glm::mat3* precomputedRotMatrix) const
    {
        if (deltaTime <= 1e-7)
        {
            outNewLinearVelocity = currentState.linearVelocity;
            outNewAngularVelocity = currentState.angularVelocity;
            return;
        }

        // 1. World-transformed inertia tensor: I_w = R * I_body * R^T
        const glm::mat3 rotMatrix = precomputedRotMatrix
            ? *precomputedRotMatrix
            : glm::mat3_cast(currentState.orientation);
        glm::mat3 worldInertia = rotMatrix * chassisParams.inertiaTensor * glm::transpose(rotMatrix);

        // 2. Linear and angular momentum terms: (M / dt) * v and (I_w / dt) * omega
        double massOverDt = chassisParams.mass / deltaTime;
        glm::mat3 inertiaOverDt = worldInertia / static_cast<float>(deltaTime);

        // RHS baseline: momentum + gravity + gyroscopic torque + steer scrub yaw reaction
        glm::vec3 gravityForce(0.0f, 0.0f, static_cast<float>(-9.80665 * chassisParams.mass)); // NWU: -Z is down
        glm::vec3 linMomentum = (static_cast<float>(massOverDt) * currentState.linearVelocity) + gravityForce;

        // Euler gyroscopic torque: tau_gyro = -omega x (I_w * omega)
        glm::vec3 angularMomentum = worldInertia * currentState.angularVelocity;
        glm::vec3 gyroTorque = -glm::cross(currentState.angularVelocity, angularMomentum);
        glm::vec3 angMomentum = (inertiaOverDt * currentState.angularVelocity) + gyroTorque +
            glm::vec3(0.0f, 0.0f, static_cast<float>(externalYawTorqueNm));

        // 3. Setup per-wheel contact solver data structures
        struct ModContactSolve
        {
            double KOrig[2];
            double f0Orig[2];
            double K[3];
            double f0[3];
            double J[3][6];
            double scale;
            double rawStiffnessX;
            double bristleForceX;
            double freeWheelLinearSpeed;
            double wheelRadius;
            double wheelAxleDenom;
            bool isAxleLocked;
            bool saturated;
            glm::vec3 eX;
            glm::vec3 eY;
            glm::vec3 eZ;
            glm::vec3 r;
            double muX;
            double muY;
            bool hasGroundContact;
            bool active;
        };

        std::array<ModContactSolve, 4> modSolves;
        for (uint32_t i = 0; i < 4; ++i)
        {
            modSolves[i].hasGroundContact = wheelContacts[i].hasContact;
            modSolves[i].active = wheelContacts[i].hasContact;
            modSolves[i].scale = 1.0;
            modSolves[i].saturated = false;
            if (!modSolves[i].hasGroundContact)
            {
                continue;
            }

            modSolves[i].r = wheelContacts[i].contactPoint - currentState.position;
            modSolves[i].eZ = wheelContacts[i].surfaceNormal;

            if (wheelContacts[i].hasTangentBasis)
            {
                modSolves[i].eX = wheelContacts[i].tangentX;
                modSolves[i].eY = wheelContacts[i].tangentY;
            }
            else
            {
                glm::vec3 wheelHeading = wheelContacts[i].wheelHeading;
                glm::vec3 eX = wheelHeading - (modSolves[i].eZ * glm::dot(wheelHeading, modSolves[i].eZ));
                float len = glm::length(eX);
                if (len > 1e-5f)
                {
                    modSolves[i].eX = eX / len;
                }
                else
                {
                    modSolves[i].eX = glm::vec3(1.0f, 0.0f, 0.0f);
                }
                modSolves[i].eY = glm::cross(modSolves[i].eZ, modSolves[i].eX);
            }

            const glm::vec3 rxEx = glm::cross(modSolves[i].r, modSolves[i].eX);
            const glm::vec3 rxEy = glm::cross(modSolves[i].r, modSolves[i].eY);
            const glm::vec3 rxEz = glm::cross(modSolves[i].r, modSolves[i].eZ);
            modSolves[i].J[0][0] = modSolves[i].eX.x; modSolves[i].J[0][1] = modSolves[i].eX.y; modSolves[i].J[0][2] = modSolves[i].eX.z;
            modSolves[i].J[0][3] = rxEx.x;            modSolves[i].J[0][4] = rxEx.y;            modSolves[i].J[0][5] = rxEx.z;
            modSolves[i].J[1][0] = modSolves[i].eY.x; modSolves[i].J[1][1] = modSolves[i].eY.y; modSolves[i].J[1][2] = modSolves[i].eY.z;
            modSolves[i].J[1][3] = rxEy.x;            modSolves[i].J[1][4] = rxEy.y;            modSolves[i].J[1][5] = rxEy.z;
            modSolves[i].J[2][0] = modSolves[i].eZ.x; modSolves[i].J[2][1] = modSolves[i].eZ.y; modSolves[i].J[2][2] = modSolves[i].eZ.z;
            modSolves[i].J[2][3] = rxEz.x;            modSolves[i].J[2][4] = rxEz.y;            modSolves[i].J[2][5] = rxEz.z;

            modSolves[i].KOrig[0] = wheelContacts[i].tangentialStiffness.stiffnessX;
            modSolves[i].KOrig[1] = wheelContacts[i].tangentialStiffness.stiffnessY;
            modSolves[i].K[0] = modSolves[i].KOrig[0];
            modSolves[i].K[1] = modSolves[i].KOrig[1];
            modSolves[i].K[2] = wheelContacts[i].normalStiffnessKn;

            modSolves[i].f0Orig[0] = wheelContacts[i].tangentialStiffness.interceptForce.x;
            modSolves[i].f0Orig[1] = wheelContacts[i].tangentialStiffness.interceptForce.y;
            modSolves[i].f0[0] = modSolves[i].f0Orig[0];
            modSolves[i].f0[1] = modSolves[i].f0Orig[1];
            modSolves[i].f0[2] = wheelContacts[i].springStiffnessKt * wheelContacts[i].penetrationDepth;

            modSolves[i].muX = wheelContacts[i].muX;
            modSolves[i].muY = wheelContacts[i].muY;
            modSolves[i].rawStiffnessX = wheelContacts[i].tangentialStiffness.rawStiffnessX;
            modSolves[i].bristleForceX = wheelContacts[i].tangentialStiffness.bristleForceX;
            modSolves[i].freeWheelLinearSpeed = wheelContacts[i].tangentialStiffness.freeWheelLinearSpeed;
            modSolves[i].wheelRadius = wheelContacts[i].tangentialStiffness.wheelRadius;
            modSolves[i].wheelAxleDenom = wheelContacts[i].tangentialStiffness.wheelAxleDenom;
            modSolves[i].isAxleLocked = wheelContacts[i].tangentialStiffness.isAxleLocked;
        }

        double x[6] = { 0.0 };

        // Precompute invariant inertia + active normal (k=2) symmetric upper triangle & RHS.
        double ABase[6][6] = { 0.0 };
        double bBase[6] = { 0.0 };
        auto rebuildBaseSystem = [&]()
        {
            for (int r = 0; r < 6; ++r)
            {
                for (int c = r; c < 6; ++c)
                {
                    ABase[r][c] = 0.0;
                }
            }
            ABase[0][0] = massOverDt;
            ABase[1][1] = massOverDt;
            ABase[2][2] = massOverDt;
            for (int r = 0; r < 3; ++r)
            {
                for (int c = r; c < 3; ++c)
                {
                    ABase[3 + r][3 + c] = inertiaOverDt[r][c];
                }
            }
            bBase[0] = linMomentum.x;
            bBase[1] = linMomentum.y;
            bBase[2] = linMomentum.z;
            bBase[3] = angMomentum.x;
            bBase[4] = angMomentum.y;
            bBase[5] = angMomentum.z;

            for (uint32_t i = 0; i < 4; ++i)
            {
                if (!modSolves[i].active)
                {
                    continue;
                }
                const double K2 = modSolves[i].K[2];
                const double f02 = modSolves[i].f0[2];
                if (K2 <= 1e-6 && std::abs(f02) <= 1e-6)
                {
                    continue;
                }
                const double* J2 = modSolves[i].J[2];
                for (int row = 0; row < 6; ++row)
                {
                    const double J2r = J2[row];
                    const double J2rK = J2r * K2;
                    for (int col = row; col < 6; ++col)
                    {
                        ABase[row][col] += J2rK * J2[col];
                    }
                    bBase[row] += J2r * f02;
                }
            }
        };
        rebuildBaseSystem();
        bool baseDirty = false;

        // 4. Multi-pass active set iteration: reversible normal contact + trial-scale Coulomb saturation
        for (int pass = 0; pass < 8; ++pass)
        {
            if (baseDirty)
            {
                rebuildBaseSystem();
                baseDirty = false;
            }

            double A[6][6];
            double b[6];
            for (int r = 0; r < 6; ++r)
            {
                b[r] = bBase[r];
                for (int c = r; c < 6; ++c)
                {
                    A[r][c] = ABase[r][c];
                }
            }

            // Accumulate tangential tire contacts (k=0, 1) into upper triangle of A and b
            for (uint32_t i = 0; i < 4; ++i)
            {
                if (!modSolves[i].active)
                {
                    continue;
                }

                const auto& J = modSolves[i].J;
                for (int k = 0; k < 2; ++k)
                {
                    const double Kk = modSolves[i].K[k];
                    const double f0k = modSolves[i].f0[k];
                    if (Kk <= 1e-6 && std::abs(f0k) <= 1e-6)
                    {
                        continue;
                    }

                    for (int row = 0; row < 6; ++row)
                    {
                        const double Jkr = J[k][row];
                        const double JkrK = Jkr * Kk;
                        for (int col = row; col < 6; ++col)
                        {
                            A[row][col] += JkrK * J[k][col];
                        }
                        b[row] += Jkr * f0k;
                    }
                }
            }

            // Mirror symmetric upper triangle to lower triangle before Gaussian elimination
            for (int r = 1; r < 6; ++r)
            {
                for (int c = 0; c < r; ++c)
                {
                    A[r][c] = A[c][r];
                }
            }

            // 5. Solve 6x6 linear system via Gaussian elimination with partial pivoting
            SolveLinearSystem6x6(A, b, x);

            glm::vec3 candidateLinVel(static_cast<float>(x[0]), static_cast<float>(x[1]), static_cast<float>(x[2]));
            glm::vec3 candidateAngVel(static_cast<float>(x[3]), static_cast<float>(x[4]), static_cast<float>(x[5]));

            bool needsAnotherPass = false;

            for (uint32_t i = 0; i < 4; ++i)
            {
                if (!modSolves[i].hasGroundContact)
                {
                    continue;
                }

                glm::vec3 patchVel = candidateLinVel + glm::cross(candidateAngVel, modSolves[i].r);
                double ux = glm::dot(patchVel, modSolves[i].eX);
                double uy = glm::dot(patchVel, modSolves[i].eY);
                double un = glm::dot(patchVel, modSolves[i].eZ);

                double normalForce = modSolves[i].f0[2] - (modSolves[i].K[2] * un);
                const bool shouldBeActive = (normalForce > 0.0);
                if (shouldBeActive != modSolves[i].active)
                {
                    modSolves[i].active = shouldBeActive;
                    baseDirty = true;
                    if (pass < 7)
                    {
                        needsAnotherPass = true;
                    }
                }
                if (!shouldBeActive)
                {
                    continue;
                }

                // Evaluate true unscaled trial force against current-pass normal load so
                // wheels that transiently over-saturated in pass 0 re-expand cleanly when load recovers.
                double fxTrial = modSolves[i].f0Orig[0] - (modSolves[i].KOrig[0] * ux);
                double fyTrial = modSolves[i].f0Orig[1] - (modSolves[i].KOrig[1] * uy);

                double limitX = std::max(1e-3, modSolves[i].muX * normalForce);
                double limitY = std::max(1e-3, modSolves[i].muY * normalForce);

                double normX = fxTrial / limitX;
                double normY = fyTrial / limitY;
                const double satTrialSq = normX * normX + normY * normY;

                if (satTrialSq <= 1.0)
                {
                    if ((modSolves[i].saturated || modSolves[i].scale != 1.0) && pass < 7)
                    {
                        modSolves[i].saturated = false;
                        modSolves[i].scale = 1.0;
                        modSolves[i].K[0] = modSolves[i].KOrig[0];
                        modSolves[i].K[1] = modSolves[i].KOrig[1];
                        modSolves[i].f0[0] = modSolves[i].f0Orig[0];
                        modSolves[i].f0[1] = modSolves[i].f0Orig[1];
                        needsAnotherPass = true;
                    }
                    continue;
                }

                // Tire is saturated (slipping). When raw tire/axle parameters are provided,
                // project using the true contact-patch stiffness (rawStiffnessX == kEff) and
                // saturated axle speed rather than scaling the unsaturated Schur-complement Kx
                // (~0.29 * kEff) against Ky (= 1.0 * kEff), which otherwise skews friction
                // ~20-30 degrees toward lateral drag during combined slip.
                double targetKx = modSolves[i].KOrig[0];
                double targetF0x = modSolves[i].f0Orig[0];
                double targetScale = 1.0 / std::sqrt(satTrialSq);

                if (modSolves[i].rawStiffnessX > 1e-9)
                {
                    double wheelSurfSpeed = 0.0;
                    if (!modSolves[i].isAxleLocked && modSolves[i].wheelAxleDenom > 1e-9)
                    {
                        const double fxEst = modSolves[i].saturated
                            ? std::clamp(modSolves[i].f0[0] - (modSolves[i].K[0] * ux), -limitX, limitX)
                            : std::clamp(fxTrial * targetScale, -limitX, limitX);
                        const double r = modSolves[i].wheelRadius;
                        wheelSurfSpeed = modSolves[i].freeWheelLinearSpeed -
                            ((r * r * fxEst) / modSolves[i].wheelAxleDenom);
                    }
                    const double rawF0x = (modSolves[i].rawStiffnessX * wheelSurfSpeed) + modSolves[i].bristleForceX;
                    const double fxRaw = rawF0x - (modSolves[i].rawStiffnessX * ux);
                    const double satRawSq = (fxRaw / limitX) * (fxRaw / limitX) +
                                            (fyTrial / limitY) * (fyTrial / limitY);
                    if (satRawSq > 1.0)
                    {
                        targetScale = 1.0 / std::sqrt(satRawSq);
                        targetKx = modSolves[i].rawStiffnessX;
                        targetF0x = rawF0x;
                    }
                }

                const double newK0 = targetKx * targetScale;
                const double newK1 = modSolves[i].KOrig[1] * targetScale;
                const double newF00 = targetF0x * targetScale;
                const double newF01 = modSolves[i].f0Orig[1] * targetScale;

                double fxApplied = modSolves[i].f0[0] - (modSolves[i].K[0] * ux);
                double fyApplied = modSolves[i].f0[1] - (modSolves[i].K[1] * uy);
                const double satAppliedSq = (fxApplied / limitX) * (fxApplied / limitX) +
                                            (fyApplied / limitY) * (fyApplied / limitY);

                const double fxTarget = newF00 - (newK0 * ux);
                const double fyTarget = newF01 - (newK1 * uy);
                const double forceDiffSq = (fxTarget - fxApplied) * (fxTarget - fxApplied) +
                                           (fyTarget - fyApplied) * (fyTarget - fyApplied);
                const double limitRef = std::max(limitX, limitY);

                bool needsScaleUpdate = !modSolves[i].saturated ||
                    (satAppliedSq > (1.01 * 1.01)) ||
                    (forceDiffSq > (0.01 * limitRef) * (0.01 * limitRef)) ||
                    (std::abs(targetScale - modSolves[i].scale) > 0.01 * std::max(targetScale, modSolves[i].scale));
                if (needsScaleUpdate && pass < 7)
                {
                    modSolves[i].saturated = true;
                    modSolves[i].scale = targetScale;
                    modSolves[i].K[0] = newK0;
                    modSolves[i].K[1] = newK1;
                    modSolves[i].f0[0] = newF00;
                    modSolves[i].f0[1] = newF01;
                    needsAnotherPass = true;
                }
            }

            if (!needsAnotherPass)
            {
                break;
            }
        }

        outNewLinearVelocity = glm::vec3(static_cast<float>(x[0]), static_cast<float>(x[1]), static_cast<float>(x[2]));
        outNewAngularVelocity = glm::vec3(static_cast<float>(x[3]), static_cast<float>(x[4]), static_cast<float>(x[5]));

        // Guard against non-finite numerical anomalies
        if (!std::isfinite(outNewLinearVelocity.x) || !std::isfinite(outNewLinearVelocity.y) || !std::isfinite(outNewLinearVelocity.z))
        {
            outNewLinearVelocity = currentState.linearVelocity;
        }
        if (!std::isfinite(outNewAngularVelocity.x) || !std::isfinite(outNewAngularVelocity.y) || !std::isfinite(outNewAngularVelocity.z))
        {
            outNewAngularVelocity = currentState.angularVelocity;
        }
    }
}