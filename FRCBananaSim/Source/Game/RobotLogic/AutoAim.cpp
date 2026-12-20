#include "Game/RobotLogic/AutoAim.h"
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Game::RobotLogic
{
    namespace
    {
        Vec3 Add(const Vec3& a, const Vec3& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
        Vec3 Sub(const Vec3& a, const Vec3& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
        Vec3 Scale(const Vec3& a, double s) { return { a.x * s, a.y * s, a.z * s }; }
        Vec3 Cross(const Vec3& a, const Vec3& b)
        {
            return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
                     a.x * b.y - a.y * b.x };
        }
        double Length(const Vec3& a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }

        // Closed-form parabola model taking shooter height, hub height,
        // horizontal distance, hood launch elevation, and gravity.
        bool SolveParabola(double shooterHeightM, double hubHeightM,
                           double distanceM, double hoodElevRad,
                           double gravityMps2,
                           double& outExitSpeedMps, double& outEntryAngleDeg,
                           double& outFlightTimeS)
        {
            const double dz = hubHeightM - shooterHeightM;
            const double cosE = std::cos(hoodElevRad);
            const double tanE = std::tan(hoodElevRad);
            const double denom = 2.0 * cosE * cosE * (distanceM * tanE - dz);
            if (distanceM <= 1e-4 || cosE <= 1e-4 || denom <= 1e-6)
                return false;

            outExitSpeedMps = std::sqrt(gravityMps2 * distanceM * distanceM / denom);
            outFlightTimeS = distanceM / (outExitSpeedMps * cosE);
            // Slope at hub: dz/dx = tan(elev) - g*d / (v0^2 * cos^2(elev)) = 2*dz/d - tan(elev)
            const double slopeAtHub = 2.0 * dz / distanceM - tanE;
            if (slopeAtHub >= 0.0)
                return false; // still rising at the hub
            outEntryAngleDeg = std::atan(-slopeAtHub) * 180.0 / kPi;
            return true;
        }
    }

    bool AutoAim::IntegrateToPlane(const Vec3& pos, const Vec3& vel,
                                   const Vec3& relVel, double planeZ,
                                   Vec3& outPos, Vec3& outVel,
                                   double& outTimeS, double dtS) const
    {
        const Config& c = config;
        const double area = kPi * c.ballRadiusM * c.ballRadiusM;
        const double dragK = 0.5 * c.airDensityKgM3 * c.dragCoefficientCd *
                             area / c.ballMassKg; // accel = -dragK*|v|*v
        const double magnusK = 0.5 * c.airDensityKgM3 * c.liftSlopeClAlpha *
                               area * c.ballRadiusM / c.ballMassKg;
        const double magnusMaxAccel = 0.45 * c.gravityMps2; // engine clamp
        // Spin decay: engine torque -0.005*omega on a solid sphere
        // I = 2/5 m r^2, plus Jolt angularDamping 0.30 (SpawnGamePieceBall).
        const double inertia = 0.4 * c.ballMassKg * c.ballRadiusM * c.ballRadiusM;
        const double spinDecayPerSec = 0.005 / inertia + 0.30;

        // Backspin axis: horizontal, perpendicular to the robot-frame
        // exit direction (the hood/flywheel plane), top of ball spinning
        // back toward the shooter.
        Vec3 relHoriz{ relVel.x, relVel.y, 0.0 };
        const double relHorizLen = Length(relHoriz);
        Vec3 omega{ 0.0, 0.0, 0.0 };
        if (relHorizLen > 1e-6 && c.ballRadiusM > 1e-6)
        {
            const Vec3 dir = Scale(relHoriz, 1.0 / relHorizLen);
            const Vec3 axis = Cross(dir, Vec3{ 0.0, 0.0, 1.0 }); // dir x up
            const double spinMag = c.spinFactorEstimate * Length(relVel) /
                                   c.ballRadiusM;
            omega = Scale(axis, spinMag);
        }

        auto accel = [&](const Vec3& v, const Vec3& w) {
            Vec3 a{ 0.0, 0.0, -c.gravityMps2 };
            const double speed = Length(v);
            a = Add(a, Scale(v, -dragK * speed));
            Vec3 magnus = Scale(Cross(w, v), magnusK);
            const double mLen = Length(magnus);
            if (mLen > magnusMaxAccel && mLen > 1e-9)
                magnus = Scale(magnus, magnusMaxAccel / mLen);
            return Add(a, magnus);
        };

        Vec3 p = pos, v = vel, w = omega;
        double t = 0.0;
        const double dt = std::clamp(dtS, 0.0005, 0.02);
        const double spinDecayFactor = std::exp(-spinDecayPerSec * dt);
        bool wasAbove = p.z > planeZ;
        for (int step = 0; step < 10000 && t < 5.0; ++step) // 5 s max
        {
            // RK4 on (p, v); spin decays exponentially (exact per step).
            const Vec3 a1 = accel(v, w);
            const Vec3 v2 = Add(v, Scale(a1, dt * 0.5));
            const Vec3 a2 = accel(v2, w);
            const Vec3 v3 = Add(v, Scale(a2, dt * 0.5));
            const Vec3 a3 = accel(v3, w);
            const Vec3 v4 = Add(v, Scale(a3, dt));
            const Vec3 a4 = accel(v4, w);
            const Vec3 pPrev = p, vPrev = v;
            p = Add(p, Scale(Add(Add(v, Scale(v2, 2.0)),
                                 Add(Scale(v3, 2.0), v4)), dt / 6.0));
            v = Add(v, Scale(Add(Add(a1, Scale(a2, 2.0)),
                                 Add(Scale(a3, 2.0), a4)), dt / 6.0));
            w = Scale(w, spinDecayFactor);
            t += dt;

            if (p.z > planeZ) wasAbove = true;
            if (wasAbove && pPrev.z >= planeZ && p.z < planeZ && v.z < 0.0)
            {
                const double f = (pPrev.z - planeZ) /
                                 std::max(1e-9, pPrev.z - p.z);
                outPos = Add(pPrev, Scale(Sub(p, pPrev), f));
                outVel = Add(vPrev, Scale(Sub(v, vPrev), f));
                outTimeS = t - dt + f * dt;
                return true;
            }
            if (p.z < 0.0 && v.z < 0.0) return false; // hit the floor
        }
        return false;
    }

    AutoAim::Solution AutoAim::Solve(const Input& in) const
    {
        Solution sol;
        const Config& c = config;
        if (!in.hasBotpose)
        {
            sol.reason = "no botpose (limelight tv=0)";
            return sol;
        }
        const double cy = std::cos(in.robotYawRad), sy = std::sin(in.robotYawRad);
        const Vec3 off = c.shooterOffsetRobotM_Estimate;
        const Vec3 shooter{
            in.robotPosNwu.x + cy * off.x - sy * off.y,
            in.robotPosNwu.y + sy * off.x + cy * off.y,
            in.robotPosNwu.z + off.z };
        const Vec3 toTarget = Sub(in.targetNwu, shooter);
        const double dist = std::hypot(toTarget.x, toTarget.y);
        sol.distanceM = dist;
        if (dist < c.minShotDistanceM)
        {
            sol.reason = "too close to hub";
            return sol;
        }
        if (dist > c.maxShotDistanceM)
        {
            sol.reason = "hub out of shot range";
            return sol;
        }

        const double elevMin = c.baseElevationRadEstimate +
            c.hoodSignEstimate * (c.hoodSignEstimate >= 0 ? c.hoodMinJointRad
                                                          : c.hoodMaxJointRad);
        const double elevMax = c.baseElevationRadEstimate +
            c.hoodSignEstimate * (c.hoodSignEstimate >= 0 ? c.hoodMaxJointRad
                                                          : c.hoodMinJointRad);

        // Virtual-target iteration: aim point starts at the hub; each
        // pass corrects it by the simulated miss so SOTM lateral
        // coupling (Magnus axis vs ground velocity) is solved, not
        // assumed away.
        Vec3 aim = in.targetNwu;
        bool solved = false;
        for (int iter = 0; iter < 3; ++iter)
        {
            const Vec3 toAim = Sub(aim, shooter);
            const double aimDist = std::hypot(toAim.x, toAim.y);
            if (aimDist < 1e-6) break;
            const Vec3 dir{ toAim.x / aimDist, toAim.y / aimDist, 0.0 };

            // Scan robot-frame (hood) elevations; for each, solve exit
            // speed (bisection) and azimuth (lateral-miss iteration) so
            // the ground-frame trajectory descends through the aim
            // point. Scanning robot-frame elevation is essential for
            // shoot-on-the-move: driving toward the hub, the hood must
            // make a steeper elevation than the ground trajectory.
            struct Candidate
            {
                bool ok = false;
                double speed = 0.0, elev = 0.0, entryDeg = 0.0, flightS = 0.0;
                Vec3 groundVel, relVel;
                double hoodJoint = 0.0, azimuthRel = 0.0;
            };
            Candidate best, fallback;
            // Algebraic parabola launch angle for desired entry angle:
            // tan(theta) = 2*dz/d + tan(entryAngle).
            const double dzHub = aim.z - shooter.z;
            const double targetEntryRad = c.targetEntryAngleDegEstimate * kPi / 180.0;
            const double parabolaElev = Clamp(
                std::atan2(2.0 * dzHub + aimDist * std::tan(targetEntryRad), aimDist),
                elevMin, elevMax);
            constexpr int kElevSteps = 14; // 15 evenly spaced angles + parabolaElev
            for (int i = 0; i <= kElevSteps + 1; ++i)
            {
                const double elev = (i <= kElevSteps)
                    ? (elevMin + (elevMax - elevMin) * static_cast<double>(i) / kElevSteps)
                    : parabolaElev;
                double phi = std::atan2(dir.y, dir.x); // exit azimuth guess
                Candidate cand;
                bool candOk = false;
                for (int latIter = 0; latIter < 3; ++latIter)
                {
                    auto relVelAt = [&](double speed) {
                        return Vec3{
                            speed * std::cos(elev) * std::cos(phi),
                            speed * std::cos(elev) * std::sin(phi),
                            speed * std::sin(elev) };
                    };
                    auto shotAt = [&](double speed, Vec3& crossPos,
                                      Vec3& crossVel, double& flightS) {
                        const Vec3 rv = relVelAt(speed);
                        const Vec3 gv = Add(rv, in.chassisVelNwu);
                        return IntegrateToPlane(shooter, gv, rv, aim.z,
                                                crossPos, crossVel, flightS,
                                                0.02);
                    };
                    // Miss along the ground-velocity horizontal direction.
                    auto missAlong = [&](double speed, double& miss) {
                        Vec3 crossPos, crossVel; double flightS = 0.0;
                        if (!shotAt(speed, crossPos, crossVel, flightS))
                            return false;
                        const Vec3 gv = Add(relVelAt(speed),
                                            in.chassisVelNwu);
                        const double gh = std::hypot(gv.x, gv.y);
                        if (gh < 1e-6) return false;
                        miss = ((crossPos.x - aim.x) * gv.x +
                                (crossPos.y - aim.y) * gv.y) / gh;
                        return true;
                    };
                    // Exit-speed root find: miss(speed) is smooth and
                    // monotonic, so a bracketed false-position (Illinois)
                    // solve converges in ~5 integrations instead of 28
                    // bisection steps. Bracket starts around the vacuum
                    // ballistic estimate and expands until it straddles.
                    double vEst = 10.0;
                    double pEntryDeg = 0.0, pFlightS = 0.0;
                    if (SolveParabola(shooter.z, aim.z, aimDist, elev,
                                      c.gravityMps2, vEst, pEntryDeg, pFlightS))
                    {
                        vEst = Clamp(vEst, 3.0, 20.0);
                    }
                    double lo = std::max(1.0, vEst * 0.65);
                    double hi = std::min(24.0, vEst * 1.45 + 1.0);
                    double missLo = -1.0, missHi = 0.0;
                    if (!missAlong(lo, missLo)) missLo = -1.0;
                    if (!missAlong(hi, missHi)) missHi = -1.0;
                    while (missHi < 0.0 && hi < 24.0)
                    {
                        lo = hi; missLo = missHi;
                        hi = std::min(24.0, hi * 1.35 + 1.0);
                        if (!missAlong(hi, missHi)) missHi = -1.0;
                    }
                    if (missHi < 0.0)
                    { candOk = false; break; } // cannot reach
                    while (missLo > 0.0 && lo > 1.0)
                    {
                        hi = lo; missHi = missLo;
                        lo = std::max(1.0, lo * 0.7);
                        if (!missAlong(lo, missLo)) missLo = -1.0;
                    }
                    double speed = hi;
                    int side = 0;
                    for (int b = 0; b < 10; ++b)
                    {
                        const double denomM = missHi - missLo;
                        speed = denomM > 1e-9
                            ? hi - missHi * (hi - lo) / denomM
                            : 0.5 * (lo + hi);
                        speed = Clamp(speed, lo, hi);
                        double miss = 0.0;
                        if (!missAlong(speed, miss)) miss = -1.0;
                        if (std::abs(miss) < 0.01) break; // 1 cm
                        if (miss < 0.0)
                        {
                            lo = speed; missLo = miss;
                            if (side < 0) missHi *= 0.5; // Illinois
                            side = -1;
                        }
                        else
                        {
                            hi = speed; missHi = miss;
                            if (side > 0) missLo *= 0.5;
                            side = 1;
                        }
                        if (hi - lo < 0.005) { speed = 0.5 * (lo + hi); break; }
                    }
                    Vec3 crossPos, crossVel; double flightS = 0.0;
                    if (!shotAt(speed, crossPos, crossVel, flightS))
                    { candOk = false; break; }
                    cand.ok = true;
                    cand.speed = speed;
                    cand.elev = elev;
                    cand.flightS = flightS;
                    cand.entryDeg = std::atan2(-crossVel.z,
                        std::hypot(crossVel.x, crossVel.y)) * 180.0 / kPi;
                    cand.relVel = relVelAt(speed);
                    cand.groundVel = Add(cand.relVel, in.chassisVelNwu);
                    cand.hoodJoint = (elev - c.baseElevationRadEstimate) /
                                     c.hoodSignEstimate;
                    cand.azimuthRel = WrapPi(phi - in.robotYawRad);
                    candOk = true;
                    // Lateral miss: rotate exit azimuth to cancel it.
                    const double latMiss = -(crossPos.x - aim.x) * dir.y +
                                            (crossPos.y - aim.y) * dir.x;
                    if (std::abs(latMiss) < 0.01) break;
                    phi -= std::atan2(latMiss, aimDist);
                }
                if (!candOk || cand.speed > c.maxExitSpeedMps) continue;
                if (!fallback.ok || cand.entryDeg > fallback.entryDeg)
                    fallback = cand;
                // Score: entry angle near the target wins; speed
                // breaks ties. (Old rule -- lowest speed above a
                // minimum entry -- always pinned the hood to one
                // end of travel, so hood angle never actually
                // adjusted with distance.)
                if (cand.entryDeg >= c.minEntryAngleDegEstimate)
                {
                    const double score =
                        std::abs(cand.entryDeg -
                                 c.targetEntryAngleDegEstimate) +
                        0.5 * cand.speed;
                    const double bestScore = best.ok
                        ? std::abs(best.entryDeg -
                                   c.targetEntryAngleDegEstimate) +
                              0.5 * best.speed
                        : 1e18;
                    if (!best.ok || score < bestScore)
                        best = cand;
                }
            }
            const Candidate& chosen = best.ok ? best : fallback;
            if (!chosen.ok)
            {
                sol.reason = "no hood/flywheel solution at this range/speed";
                return sol;
            }

            sol.turretAzimuthRad = chosen.azimuthRel;
            sol.hoodJointRad = Clamp(chosen.hoodJoint,
                                     c.hoodMinJointRad, c.hoodMaxJointRad);
            sol.exitSpeedMps = Length(chosen.relVel);
            sol.flightTimeS = chosen.flightS;
            sol.entryAngleDeg = chosen.entryDeg;
            solved = true;

            // Verify the full 3D shot against the real hub and correct
            // the virtual aim point by the lateral miss.
            Vec3 crossPos, crossVel; double flightS = 0.0;
            if (!IntegrateToPlane(shooter, chosen.groundVel, chosen.relVel,
                                  in.targetNwu.z, crossPos, crossVel, flightS,
                                  0.005))
                break;
            const double missX = crossPos.x - in.targetNwu.x;
            const double missY = crossPos.y - in.targetNwu.y;
            if (std::hypot(missX, missY) < 0.01) break; // <1 cm: done (hub r=53 cm)
            aim.x -= missX;
            aim.y -= missY;
        }
        if (!solved)
        {
            sol.reason = "aim solve did not converge";
            return sol;
        }
        sol.turretInRange = !c.hasTurret ||
            std::abs(WrapPi(sol.turretAzimuthRad -
                            c.turretCenterAzimuthRad)) <=
                c.turretHalfRangeRad;
        sol.valid = true;
        if (!sol.turretInRange)
            sol.reason = "hub outside turret hard stops";
        return sol;
    }
}
