#pragma once
#include "Game/RobotLogic/RobotLogicTypes.h"
#include <string>

namespace FRCBananaSim::Game::RobotLogic
{
    // Hub auto-aim + shoot-on-the-move (plan Q9, no duct tape).
    //
    // Shot model: the sim's own ball aerodynamics, integrated numerically
    // (RK4) -- quadratic drag + Magnus lift with the 0.45 g clamp + spin
    // decay, parameters copied from FlightAerodynamicsSystem /
    // SpawnGamePieceBall in the engine, not guessed:
    //   rho = 1.225 kg/m3, Cd = 0.47, ClAlpha = 0.12,
    //   F_drag = -0.5*rho*Cd*A*|v|*v
    //   F_magnus = 0.5*rho*ClAlpha*A*r * (omega x v), clamped to 0.45*m*g
    //   spin torque -0.005*omega (plus Jolt angular damping 0.30)
    // Ball radius/mass default to the 6-inch ball and are overridden from
    // the field pack piece type when the pack declares one.
    // Verified by Tools/game_phase2_harness.py, which compiles this code
    // and re-integrates the solved shots independently.
    //
    // Shoot-on-the-move: solve the ground-frame exit velocity that puts
    // the ball through the hub center, subtract chassis velocity to get
    // the robot-frame exit velocity (turret azimuth / hood elevation /
    // flywheel speed all come from that vector), then iterate a virtual
    // aim point so lateral Magnus/drag coupling is accounted for, not
    // ignored.
    class AutoAim
    {
    public:
        struct Config
        {
            // Ball aero (engine values, see above).
            double ballRadiusM = 0.0762;
            double ballMassKg = 0.250;
            double dragCoefficientCd = 0.47;
            double liftSlopeClAlpha = 0.12;
            double airDensityKgM3 = 1.225;
            double gravityMps2 = 9.80665;
            // Exit backspin = spinFactor * exitSpeed / ballRadius.
            // Estimate (Playground uses 1.0 for its rig shots).
            double spinFactorEstimate = 1.0;
            // Hood joint -> launch elevation mapping:
            // elevation = baseElevation + hoodSign * hoodJoint.
            // Derived from the sidecar hood arcs (2026-12-19 redo;
            // the old 48 deg + hood guess was ~15 deg too shallow
            // and the wrong sign, so far shots fell short and close
            // shots overshot): Static_Hood and Moveing_Hood are both
            // arc_ramps with start_angle 70.01 deg, radius 0.1651 m.
            // In the engine arc basis (axis = robot left, u = up,
            // v = robot front) the ball exits at the arc start,
            // tangent pointing up/back at 70 deg above horizontal.
            // The hood servo (0..15 deg) rotates the moving arc to
            // open the exit, flattening the shot: elevation =
            // 70 deg - hoodJoint, i.e. 55..70 deg. Still an estimate
            // (servo rotation direction is not in the sidecar), but
            // anchored to the arc geometry instead of guessed.
            double baseElevationRadEstimate = 70.0 * kPi / 180.0;
            double hoodSignEstimate = -1.0;
            double hoodMinJointRad = 0.0;
            double hoodMaxJointRad = 0.262;
            // Turret azimuth hard stops (robot-relative, from
            // TurretModule) as center +/- half range: the reachable
            // interval wraps through +/-pi on Comp 2 (left -> back ->
            // right), so a plain [min, max] check would wrongly allow
            // straight front. Outside = honest no-shot.
            double turretCenterAzimuthRad = 3.141592653589793; // wheel side back at center (left-back-right sweep)
            double turretHalfRangeRad = kPi / 2.0;
            bool hasTurret = true;
            double maxExitSpeedMps = 18.0;  // flywheel capability estimate
            double minShotDistanceM = 1.0;  // closer = under the hub
            double maxShotDistanceM = 9.0;
            // Prefer solutions entering the hub at least this steep,
            // and among those the entry angle closest to the target
            // (steep enough to drop in, flat enough to not need a
            // mortar lob at long range).
            double minEntryAngleDegEstimate = 35.0;
            double targetEntryAngleDegEstimate = 50.0;
            // Shooter exit point in robot frame (NWU, x fwd, y left).
            // Estimate: turret center, ~0.55 m up. Not in the sidecar.
            Vec3 shooterOffsetRobotM_Estimate{ 0.0, 0.0, 0.55 };
        };
        struct Input
        {
            Vec3 robotPosNwu;          // botpose estimate (AnalyticalLimelight)
            double robotYawRad = 0.0;  // botpose estimate yaw
            Vec3 chassisVelNwu;        // odometry velocity (plant stand-in)
            Vec3 targetNwu;            // hub center from the field pack
            bool hasBotpose = false;   // tv from AnalyticalLimelight
        };
        struct Solution
        {
            bool valid = false;          // geometry + range all solvable
            bool turretInRange = false;  // azimuth inside hard stops
            double turretAzimuthRad = 0.0;   // robot-relative target
            double hoodJointRad = 0.0;
            double exitSpeedMps = 0.0;       // robot-frame ball exit speed
            double flightTimeS = 0.0;
            double entryAngleDeg = 0.0;      // descent angle at hub
            double distanceM = 0.0;          // shooter -> hub horizontal
            std::string reason;              // why invalid, when invalid
        };

        Config config;
        Solution Solve(const Input& in) const;

        // Trajectory integration shared with the harness: integrate a
        // shot from pos with ground-frame velocity vel and backspin axis
        // from robot-frame exit velocity relVel; returns the position
        // where it descends through planeZ (and flight time), or false.
        bool IntegrateToPlane(const Vec3& pos, const Vec3& vel,
                              const Vec3& relVel, double planeZ,
                              Vec3& outPos, Vec3& outVel,
                              double& outTimeS,
                              double dtS = 0.002) const;
    };
}
