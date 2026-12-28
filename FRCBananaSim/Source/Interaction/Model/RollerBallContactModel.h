/**
 * @file RollerBallContactModel.h
 * @brief Pure mathematical model for 3D compliant contact between a cylindrical driven roller and a spherical game piece.
 *
 * Implements series spring compliance (rigid flywheel vs compliant intake wheels),
 * Hunt-Crossley non-linear normal contact dynamics, and 2D Coulomb traction with signed reaction torque.
 */

#pragma once

#include <glm/vec3.hpp>
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Interaction::Model
{
    /**
     * @struct RollerSpec
     * @brief Geometry and compliance parameters for a driven mechanism roller.
     */
    struct RollerSpec
    {
        double radiusM = 0.0508;              ///< Outer roller radius (m).
        double lengthM = 0.3000;              ///< Roller axial length (m).
        double coreRadiusM = 0.0;             ///< Solid inner hub radius (m) for compliant rollers (0 = auto).
        double complianceK = 0.0;             ///< Roller surface stiffness (N/m^1.5). 0 or <= 0 indicates rigid wheel (inf stiffness).
        double restitutionE = 0.30;           ///< Roller material restitution coefficient (0.0 to 1.0).
        double frictionMu = 0.70;             ///< Roller surface friction coefficient.
        bool isRigidWheel = true;             ///< If true, wheel does not compress (e.g. solid aluminum/polycarbonate flywheel).
        bool isPairResolvedFriction = false;  ///< If true, frictionMu is already pairwise-calibrated against game_piece_foam.
    };

    /**
     * @struct BallSpec
     * @brief Geometry and compliance parameters for a spherical game piece.
     */
    struct BallSpec
    {
        double radiusM = 0.0800;              ///< Outer radius of the spherical game piece (m).
        double massKg = 0.2350;               ///< Mass (kg).
        double momentOfInertiaKgm2 = 0.00060; ///< Rotational inertia (kg*m^2).
        double complianceK = 35000.0;         ///< Game piece bulk stiffness (N/m^1.5).
        double restitutionE = 0.30;           ///< Restitution coefficient (0.0 to 1.0).
        double surfaceFriction = 0.65;        ///< Surface friction coefficient.
    };

    /**
     * @struct DiskSpec
     * @brief Geometry and compliance parameters for a planar disk/torus game piece (e.g. 2024 Crescendo Note).
     */
    struct DiskSpec
    {
        double outerRadiusM = 0.1778;         ///< Outer radius in planar dimensions (m) - 14 inches diameter.
        double innerRadiusM = 0.1270;         ///< Inner hole radius (m) - 10 inches hole.
        double thicknessM = 0.0508;           ///< Thickness / height along normal axis (m) - 2 inches.
        double massKg = 0.2350;               ///< Mass (kg).
        double momentOfInertiaKgm2 = 0.0035;  ///< Spin axis rotational inertia (kg*m^2).
        double complianceK = 35000.0;         ///< Material bulk stiffness (N/m^1.5).
        double restitutionE = 0.30;           ///< Restitution coefficient (0.0 to 1.0).
        double surfaceFriction = 0.65;        ///< Surface friction coefficient.
    };

    /**
     * @struct RollerKinematics
     * @brief Instantaneous kinematic state of the roller in world coordinates.
     */
    struct RollerKinematics
    {
        glm::vec3 center = { 0.0f, 0.0f, 0.0f };       ///< World center position of the roller cylinder.
        glm::vec3 axis = { 1.0f, 0.0f, 0.0f };         ///< Normalized unit vector along roller axial direction.
        glm::vec3 linearVelocity = { 0.0f, 0.0f, 0.0f }; ///< Velocity of roller center in world coordinates (m/s).
        double angularVelocityRadS = 0.0;              ///< Rotational velocity omega_R about its axis (rad/s).
    };

    /**
     * @struct BallKinematics
     * @brief Instantaneous kinematic state of the ball in world coordinates.
     */
    struct BallKinematics
    {
        glm::vec3 position = { 0.0f, 0.0f, 0.0f };       ///< World position of the ball center.
        glm::vec3 linearVelocity = { 0.0f, 0.0f, 0.0f }; ///< Velocity of the ball center in world coordinates (m/s).
        glm::vec3 angularVelocity = { 0.0f, 0.0f, 0.0f };///< Angular velocity vector omega_B (rad/s).
    };

    /**
     * @struct DiskKinematics
     * @brief Instantaneous kinematic state of the planar disk/torus in world coordinates.
     */
    struct DiskKinematics
    {
        glm::vec3 position = { 0.0f, 0.0f, 0.0f };        ///< World position of disk center.
        glm::vec3 planeNormal = { 0.0f, 1.0f, 0.0f };     ///< Unit normal perpendicular to disk flat face (default Up).
        glm::vec3 linearVelocity = { 0.0f, 0.0f, 0.0f };  ///< Velocity of disk center in world coordinates (m/s).
        glm::vec3 angularVelocity = { 0.0f, 0.0f, 0.0f }; ///< Angular velocity vector (rad/s).
    };

    /**
     * @struct ContactResponse
     * @brief Resolved forces, torques, and energy dissipation from roller-ball contact.
     */
    struct ContactResponse
    {
        bool hasContact = false;              ///< True if penetration depth delta > 0.
        double penetrationM = 0.0;            ///< Instantaneous compression depth (m).
        double compressionRateMPerS = 0.0;    ///< Rate of compression delta_dot (m/s).
        double normalForceN = 0.0;            ///< Hunt-Crossley normal force magnitude (N).
        double tractionForceN = 0.0;          ///< Tangential traction force magnitude (N).

        glm::vec3 contactPointWorld = { 0.0f, 0.0f, 0.0f }; ///< Contact point in world space.
        glm::vec3 contactNormalWorld = { 0.0f, 1.0f, 0.0f };///< Normal vector pointing from roller toward ball.

        glm::vec3 forceOnBallN = { 0.0f, 0.0f, 0.0f };     ///< Total force vector applied to ball in world space (N).
        glm::vec3 torqueOnBallNm = { 0.0f, 0.0f, 0.0f };   ///< Torque applied to ball center in world space (N*m).

        glm::vec3 forceOnRollerAxleN = { 0.0f, 0.0f, 0.0f }; ///< Equal-and-opposite reaction force on roller axle (N).
        glm::vec3 axleBearingPointWorld = { 0.0f, 0.0f, 0.0f }; ///< World position on roller axis where reaction force acts.

        double loadTorqueOnMotorNm = 0.0;     ///< Signed load torque opposing roller spin (N*m).
        double slipPowerW = 0.0;              ///< Instantaneous rate of energy dissipation |F_t * v_slip| (W).
    };

    /**
     * @struct EnergyBalanceReport
     * @brief Energy accounting across flywheel deceleration, projectile exit kinetic energy, and dissipation.
     */
    struct EnergyBalanceReport
    {
        double initialFlywheelRPM = 0.0;
        double finalFlywheelRPM = 0.0;
        double flywheelDeltaEnergyJ = 0.0;
        double projectileKineticEnergyJ = 0.0;
        double totalDissipatedEnergyJ = 0.0;
        double balanceResidualJ = 0.0;
        double balanceErrorPercent = 0.0;
        bool isEnergyConserved = false;     ///< True if Delta E_fw >= E_proj and balance within tolerance
    };

    /**
     * @class RollerBallContactModel
     * @brief Evaluates physical contact dynamics between a driven cylinder roller and a spherical ball.
     */
    class RollerBallContactModel
    {
    public:
        /**
         * @brief Evaluates the equivalent series contact stiffness for two contacting compliant bodies:
         *        1 / k_eff = 1 / k1 + 1 / k2 => k_eff = (k1 * k2) / (k1 + k2).
         *        If one body is rigid (k <= 0 or isRigid = true), k_eff = k_compliant.
         * @param kBall Game piece stiffness.
         * @param kWheel Wheel stiffness.
         * @param isWheelRigid True if wheel is non-compliant (flywheel default).
         * @return Effective series stiffness (N/m^1.5).
         */
        static double CalculateEffectiveStiffness(double kBall, double kWheel, bool isWheelRigid = true);

        /**
         * @brief Evaluates the Hunt-Crossley normal contact force:
         *        F_n = max(0, k_eff * delta^1.5 * (1 + alpha * delta_dot))
         *        where alpha = 1.5 * (1 - e) / v_approach.
         * @param penetrationM Compression depth delta (m).
         * @param penetrationRateMPerS Compression rate delta_dot (m/s).
         * @param effectiveK Effective series stiffness (N/m^1.5).
         * @param effectiveE Effective coefficient of restitution.
         * @param approachSpeedMPerS Reference approach speed (m/s).
         * @return Normal force in Newtons (>= 0).
         */
        static double CalculateHuntCrossleyNormalForce(
            double penetrationM,
            double penetrationRateMPerS,
            double effectiveK,
            double effectiveE,
            double approachSpeedMPerS = 1.0);

        /**
         * @brief Evaluates full 3D contact between a roller and a ball.
         * @param roller Roller geometric and physical properties.
         * @param ball Ball geometric and physical properties.
         * @param rollerKin Roller kinematic state.
         * @param ballKin Ball kinematic state.
         * @return Complete ContactResponse struct.
         */
        static ContactResponse EvaluateContact(
            const RollerSpec& roller,
            const BallSpec& ball,
            const RollerKinematics& rollerKin,
            const BallKinematics& ballKin);

        /**
         * @struct PreparedRollerBall
         * @brief Roller+ball invariant terms hoisted outside high-frequency substeps.
         */
        struct PreparedRollerBall
        {
            glm::dvec3 uAxis{ 1.0, 0.0, 0.0 };
            double halfL = 0.15;
            double rollerRadiusM = 0.0508;
            double ballRadiusM = 0.0800;
            double rSum = 0.1308;
            double kEff = 35000.0;
            double eEff = 0.30;
            double alphaPrefactor = 1.05; // 1.5 * (1 - eEff)
            double muEff = 0.65;
            bool isRigidWheel = true;
            double deltaDensifyM = 0.028; // Elastic foam limit before cell collapse densification
            double densifySpanM = 0.020;  // Remaining compressible thickness before rigid core lockup

            void SetRollerRadius(double newRadiusM)
            {
                rollerRadiusM = newRadiusM;
                rSum = newRadiusM + ballRadiusM;
            }
        };

        /**
         * @brief Smooth C1 foam-densification / solid-core barrier force beyond the elastic foam regime.
         * Returns 0 for delta <= deltaDensifyM (preserving pure Hunt-Crossley in normal nip squeeze),
         * and rises smoothly as foam cells collapse toward the impenetrable roller core.
         */
        static double CalculateCoreDensificationForce(
            double penetrationM,
            double deltaDensifyM,
            double densifySpanM,
            double effectiveK,
            double dampingTerm);

        /** Precompute invariant stiffness, friction, restitution, and geometry terms once per pair. */
        static PreparedRollerBall PrepareRollerBall(
            const RollerSpec& roller,
            const BallSpec& ball,
            const glm::dvec3& unitAxis);

        /** Evaluate one substep directly in double precision using precomputed pair invariants. */
        static bool EvaluateContactPrepared(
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
            glm::dvec3& outTorqueOnBall);

        /**
         * @brief Evaluates 3D compliant contact between a cylindrical roller and a planar disk/torus (e.g. 2024 Note).
         * @param roller Roller geometric and physical properties.
         * @param disk Disk geometric and physical properties.
         * @param rollerKin Roller kinematic state.
         * @param diskKin Disk kinematic state.
         * @return Complete ContactResponse struct.
         */
        static ContactResponse EvaluateDiskContact(
            const RollerSpec& roller,
            const DiskSpec& disk,
            const RollerKinematics& rollerKin,
            const DiskKinematics& diskKin);

        /**
         * @brief Energy accounting across flywheel deceleration, projectile exit kinetic energy, and dissipation.
         */
        static EnergyBalanceReport ComputeEnergyBalance(
            double flywheelInertiaKgm2,
            double initialOmegaRadPerSec,
            double finalOmegaRadPerSec,
            double pieceMassKg,
            double pieceExitSpeedMPerS,
            double totalDissipatedEnergyJ);
    };
}

namespace FRCBananaSim::Interaction
{
    using Model::EnergyBalanceReport;
}
