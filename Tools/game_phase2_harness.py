#!/usr/bin/env python3
"""Game Phase 2 math harness.

Compiles the actual RobotLogic/AnalyticalLimelight C++ sources with a
small driver, asks AutoAim for shot solutions (stationary + shoot-on-
the-move at several speeds/directions), then independently integrates
each solved shot in Python using the sim's ball aerodynamics as coded
in the engine:

  FlightAerodynamicsSystem: rho=1.225, F_drag=-0.5*rho*Cd*A*|v|*v,
  F_magnus=0.5*rho*ClAlpha*A*r*(omega x v) clamped to 0.45*m*g,
  spin torque -0.005*omega.
  SpawnGamePieceBall: 6-inch ball r=0.0762 m, m=0.250 kg, Cd=0.47,
  ClAlpha=0.12, Jolt angularDamping=0.30, gravity 9.80665.

A shot passes if the Python trajectory descends through the hub-center
height within the hub radius (0.53 m, REBUILT_2026 blue_hub) of the hub
center; we report the actual miss distance. Also checks turret hard
stops (honest out-of-range), shooter feed interlocks, intake limits,
and AnalyticalLimelight latency/noise/tv behavior.

Usage: python3 Tools/game_phase2_harness.py [--keep-build]
Exit code 0 = all checks pass.
"""
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "FRCBananaSim", "Source")

DRIVER = r"""
#include "Game/RobotLogic/AutoAim.h"
#include "Game/RobotLogic/IntakeModule.h"
#include "Game/RobotLogic/ShooterModule.h"
#include "Game/RobotLogic/TurretModule.h"
#include "Game/AnalyticalLimelight.h"
#include <cstdio>
#include <cmath>
using namespace FRCBananaSim::Game;
namespace Control = FRCBananaSim::Control;
using namespace FRCBananaSim::Game::RobotLogic;

int main()
{
    // --- Shot solutions: hub = REBUILT_2026 blue_hub (4.62, 4.10, 1.83)
    AutoAim aim;
    const Vec3 hub{4.62, 4.10, 1.83};
    struct Case { const char* name; Vec3 robot; double yawDeg; Vec3 vel; };
    const double D = kPi / 180.0;
    Case cases[] = {
        {"stationary 2.0m", {2.62, 4.10, 0}, 0, {0,0,0}},
        {"stationary 3.5m", {1.12, 4.10, 0}, 0, {0,0,0}},
        {"stationary 5.0m diag", {1.10, 0.60, 0}, 45, {0,0,0}},
        {"stationary 6.5m", {-1.88, 4.10, 0}, 0, {0,0,0}},
        {"SOTM toward hub 2m/s", {1.12, 4.10, 0}, 0, {2,0,0}},
        {"SOTM away 2m/s", {1.12, 4.10, 0}, 0, {-2,0,0}},
        {"SOTM lateral +y 2m/s", {1.12, 4.10, 0}, 0, {0,2,0}},
        {"SOTM lateral -y 3m/s", {0.62, 4.10, 0}, 0, {0,-3,0}},
        {"SOTM diag 3m/s", {1.12, 2.10, 0}, 20, {2.12,2.12,0}},
        {"SOTM fast toward 4m/s", {0.12, 4.10, 0}, 0, {4,0,0}},
        {"turret out of range (hub behind)", {6.62, 4.10, 0}, 0, {0,0,0}},
        {"too close", {4.02, 4.10, 0}, 0, {0,0,0}},
    };
    for (auto& cs : cases)
    {
        AutoAim::Input in;
        in.robotPosNwu = cs.robot;
        in.robotYawRad = cs.yawDeg * D;
        in.chassisVelNwu = cs.vel;
        in.targetNwu = hub;
        in.hasBotpose = true;
        auto s = aim.Solve(in);
        // Robot-frame exit velocity vector reconstructed from solution.
        double az = in.robotYawRad + s.turretAzimuthRad;
        double elev = aim.config.baseElevationRadEstimate +
                      aim.config.hoodSignEstimate * s.hoodJointRad;
        Vec3 rel{s.exitSpeedMps * std::cos(elev) * std::cos(az),
                 s.exitSpeedMps * std::cos(elev) * std::sin(az),
                 s.exitSpeedMps * std::sin(elev)};
        Vec3 shooter{cs.robot.x, cs.robot.y,
                     cs.robot.z + aim.config.shooterOffsetRobotM_Estimate.z};
        std::printf("SHOT|%s|valid=%d|inrange=%d|dist=%.3f|az_deg=%.2f|"
                    "hood_deg=%.2f|exit=%.3f|flight=%.3f|entry=%.1f|"
                    "shooter=%.4f,%.4f,%.4f|rel=%.4f,%.4f,%.4f|"
                    "vel=%.4f,%.4f,%.4f|reason=%s\n",
                    cs.name, (int)s.valid, (int)s.turretInRange, s.distanceM,
                    s.turretAzimuthRad / D, s.hoodJointRad / D,
                    s.exitSpeedMps, s.flightTimeS, s.entryAngleDeg,
                    shooter.x, shooter.y, shooter.z, rel.x, rel.y, rel.z,
                    cs.vel.x, cs.vel.y, cs.vel.z, s.reason.c_str());
    }
    // No botpose -> invalid, honest.
    {
        AutoAim::Input in; in.targetNwu = hub; in.hasBotpose = false;
        auto s = aim.Solve(in);
        std::printf("CHECK|no_botpose_invalid|%d|%s\n", (int)!s.valid,
                    s.reason.c_str());
    }

    // --- Turret hard stops: Comp 2 limits [90deg, 270deg]
    {
        TurretModule turret;
        turret.turret.present = true;
        turret.turret.motorSlot = 8;
        turret.turret.gearRatio = 4.0;
        turret.turret.hasLimits = true;
        turret.turret.minJointRad = kPi / 2;
        turret.turret.maxJointRad = 3 * kPi / 2;
        Control::SimInputs inputs{}; Control::SimOutputs outputs{};
        outputs.encoderPositions[8] = kPi; // centered = forward
        bool fwd = turret.Apply(0.0, outputs, inputs);
        bool left = turret.Apply(kPi / 2, outputs, inputs);
        bool behind = turret.Apply(kPi, outputs, inputs);
        double demandBehind = inputs.motorCommands[8].demand;
        // Clamped demand must stay inside stops (rotor rotations).
        double jointBehind = demandBehind * kTwoPi / 4.0;
        std::printf("CHECK|turret_forward_in_range|%d|\n", (int)fwd);
        std::printf("CHECK|turret_90deg_in_range|%d|\n", (int)left);
        std::printf("CHECK|turret_behind_out_of_range|%d|joint=%.3f\n",
                    (int)!behind, jointBehind);
        std::printf("CHECK|turret_clamp_inside_stops|%d|joint=%.3f\n",
                    (int)(jointBehind >= kPi/2 && jointBehind <= 3*kPi/2),
                    jointBehind);
    }

    // --- Shooter interlocks: feed only at speed + hood settled + turret
    {
        ShooterModule shooter;
        shooter.flywheel.present = true;
        shooter.flywheel.motorSlot = 11;
        shooter.flywheel.gearRatio = 1.0;
        shooter.flywheel.rollerRadiusM = 0.03175;
        shooter.hood.present = true;
        shooter.hood.isServo = true;
        shooter.hood.pwmChannel = 9;
        shooter.hood.hasLimits = true;
        shooter.hood.minJointRad = 0.0;
        shooter.hood.maxJointRad = 0.262;
        MechanismBinding feed;
        feed.present = true; feed.motorSlot = 12; feed.gearRatio = 4.0;
        feed.rollerRadiusM = 0.0254;
        shooter.feedRollers.push_back(feed);
        Control::SimInputs inputs{}; Control::SimOutputs outputs{};
        ShooterModule::Command cmd;
        cmd.spinUp = true; cmd.feedRequested = true;
        cmd.turretOnTarget = true; cmd.targetExitSpeedMps = 10.0;
        cmd.targetHoodJointRad = 0.15;
        // Flywheel stopped -> no feed.
        shooter.Apply(cmd, 0.005, outputs, inputs);
        std::printf("CHECK|no_feed_flywheel_stopped|%d|\n",
                    (int)!shooter.GetStatus().feeding);
        // At speed but hood just moved -> no feed yet.
        double targetJoint = shooter.GetStatus().targetFlywheelJointRadPerSec;
        outputs.encoderVelocities[11] = targetJoint;
        shooter.Apply(cmd, 0.005, outputs, inputs);
        std::printf("CHECK|no_feed_hood_unsettled|%d|\n",
                    (int)!shooter.GetStatus().feeding);
        // Settle hood -> feed.
        for (int i = 0; i < 80; ++i)
            shooter.Apply(cmd, 0.005, outputs, inputs);
        std::printf("CHECK|feed_when_all_green|%d|\n",
                    (int)shooter.GetStatus().feeding);
        // Turret off target -> no feed.
        cmd.turretOnTarget = false;
        shooter.Apply(cmd, 0.005, outputs, inputs);
        std::printf("CHECK|no_feed_turret_off_target|%d|\n",
                    (int)!shooter.GetStatus().feeding);
    }

    // --- Intake: pivot clamped to limits, rollers only when deployed
    {
        IntakeModule intake;
        intake.pivot.present = true;
        intake.pivot.motorSlot = 10;
        intake.pivot.gearRatio = 81.0;
        intake.pivot.hasLimits = true;
        intake.pivot.minJointRad = 0.0;
        intake.pivot.maxJointRad = 2.705;
        MechanismBinding roller;
        roller.present = true; roller.motorSlot = 14; roller.gearRatio = 4.0;
        roller.rollerRadiusM = 0.0508;
        intake.rollers.push_back(roller);
        Control::SimInputs inputs{}; Control::SimOutputs outputs{};
        intake.Apply(true, false, outputs, inputs); // Shift
        double pivotJoint = inputs.motorCommands[10].demand * kTwoPi / 81.0;
        bool rollersOn = inputs.motorCommands[14].mode ==
            Control::MotorControlMode::VelocityVoltage &&
            inputs.motorCommands[14].demand != 0.0;
        std::printf("CHECK|intake_deployed_at_limit|%d|joint=%.3f\n",
                    (int)(pivotJoint >= 0.0 && pivotJoint <= 0.05), pivotJoint);
        std::printf("CHECK|intake_rollers_run|%d|\n", (int)rollersOn);
        intake.Apply(false, true, outputs, inputs); // E lift
        pivotJoint = inputs.motorCommands[10].demand * kTwoPi / 81.0;
        rollersOn = inputs.motorCommands[14].demand != 0.0 &&
            inputs.motorCommands[14].mode ==
            Control::MotorControlMode::VelocityVoltage;
        std::printf("CHECK|intake_lifted_to_limit|%d|joint=%.3f\n",
                    (int)(pivotJoint >= 2.65 && pivotJoint <= 2.705), pivotJoint);
        std::printf("CHECK|intake_rollers_off_when_lifted|%d|\n",
                    (int)!rollersOn);
    }

    // --- AnalyticalLimelight: latency, noise bound, tv=0 honest
    {
        AnalyticalLimelight ll;
        ll.config.mountOffsetRobotM = {-0.29, 0.219, 0.391};
        ll.config.mountYawRad = 0.0;
        ll.config.mountPitchRad = 0.35;
        ll.config.latencyS = 0.022;
        ll.config.latencyJitterS = 0.0;
        // Tag ahead of robot at hub-ish height, facing back (-x).
        ll.tags.push_back(AnalyticalTag{1, {4.62, 4.10, 1.12}, 180.0});
        // Robot driving +x at 2 m/s; estimate must lag true pose by
        // roughly latency*speed = 4.4 cm (plus noise < ~3 cm).
        AnalyticalLimelight::Estimate est;
        double t = 0.0;
        for (int i = 0; i <= 200; ++i)
        {
            t = i * 0.005;
            est = ll.Update(t, Vec3{1.0 + 2.0 * t, 4.10, 0.0}, 0.0);
        }
        double trueX = 1.0 + 2.0 * t;
        double lag = trueX - est.botposeNwu.x;
        std::printf("CHECK|limelight_valid|%d|tags=%d tx=%.2f\n",
                    (int)est.valid, est.visibleTagCount, est.txDeg);
        std::printf("CHECK|limelight_latency_lag|%d|lag_m=%.4f\n",
                    (int)(lag > 0.01 && lag < 0.10), lag);
        // Face away from all tags -> tv=0.
        for (int i = 201; i <= 400; ++i)
        {
            t = i * 0.005;
            est = ll.Update(t, Vec3{1.0, 4.10, 0.0}, kPi);
        }
        std::printf("CHECK|limelight_tv0_when_no_tags|%d|\n",
                    (int)!est.valid);
    }
    return 0;
}
"""

# Engine ball aero (see module docstring).
RHO, CD, CL, R_BALL, M_BALL, G = 1.225, 0.47, 0.12, 0.0762, 0.250, 9.80665
AREA = math.pi * R_BALL ** 2
HUB = (4.62, 4.10, 1.83)
HUB_RADIUS = 0.53


def integrate_shot(shooter, rel_vel, chassis_vel):
    """Independent RK4 integration; returns (miss_m, entry_deg, flight_s)
    at descending crossing of hub-center height, or None."""
    v = [rel_vel[i] + chassis_vel[i] for i in range(3)]
    p = list(shooter)
    # Backspin axis: dir(rel horiz) x up, magnitude |rel|/r.
    horiz = math.hypot(rel_vel[0], rel_vel[1])
    spin = math.sqrt(sum(c * c for c in rel_vel)) / R_BALL
    if horiz > 1e-9:
        d = (rel_vel[0] / horiz, rel_vel[1] / horiz, 0.0)
        axis = (d[1] * 1.0 - 0.0, 0.0 - d[0] * 1.0, 0.0)  # d x up
        # cross((dx,dy,0),(0,0,1)) = (dy, -dx, 0)
        axis = (d[1], -d[0], 0.0)
        w = [axis[i] * spin for i in range(3)]
    else:
        w = [0.0, 0.0, 0.0]
    drag_k = 0.5 * RHO * CD * AREA / M_BALL
    magnus_k = 0.5 * RHO * CL * AREA * R_BALL / M_BALL
    inertia = 0.4 * M_BALL * R_BALL ** 2
    spin_decay = 0.005 / inertia + 0.30

    def accel(vv, ww):
        speed = math.sqrt(sum(c * c for c in vv))
        a = [-drag_k * speed * vv[i] for i in range(3)]
        a[2] -= G
        cross = [ww[1] * vv[2] - ww[2] * vv[1],
                 ww[2] * vv[0] - ww[0] * vv[2],
                 ww[0] * vv[1] - ww[1] * vv[0]]
        magnus = [magnus_k * c for c in cross]
        mlen = math.sqrt(sum(c * c for c in magnus))
        if mlen > 0.45 * G:
            magnus = [c * 0.45 * G / mlen for c in magnus]
        return [a[i] + magnus[i] for i in range(3)]

    dt, t, was_above = 0.0005, 0.0, p[2] > HUB[2]
    for _ in range(10000):
        p_prev, v_prev = list(p), list(v)
        a1 = accel(v, w)
        v2 = [v[i] + a1[i] * dt / 2 for i in range(3)]
        a2 = accel(v2, w)
        v3 = [v[i] + a2[i] * dt / 2 for i in range(3)]
        a3 = accel(v3, w)
        v4 = [v[i] + a3[i] * dt for i in range(3)]
        a4 = accel(v4, w)
        p = [p[i] + dt / 6 * (v[i] + 2 * v2[i] + 2 * v3[i] + v4[i])
             for i in range(3)]
        v = [v[i] + dt / 6 * (a1[i] + 2 * a2[i] + 2 * a3[i] + a4[i])
             for i in range(3)]
        w = [c * math.exp(-spin_decay * dt) for c in w]
        t += dt
        if p[2] > HUB[2]:
            was_above = True
        if was_above and p_prev[2] >= HUB[2] > p[2] and v[2] < 0:
            f = (p_prev[2] - HUB[2]) / max(1e-9, p_prev[2] - p[2])
            cross = [p_prev[i] + f * (p[i] - p_prev[i]) for i in range(3)]
            cv = [v_prev[i] + f * (v[i] - v_prev[i]) for i in range(3)]
            miss = math.hypot(cross[0] - HUB[0], cross[1] - HUB[1])
            entry = math.degrees(math.atan2(-cv[2],
                                            math.hypot(cv[0], cv[1])))
            return miss, entry, t - dt + f * dt
        if p[2] < 0 and v[2] < 0:
            return None
    return None


def parse_vec(text):
    return [float(x) for x in text.split(",")]


def main():
    keep = "--keep-build" in sys.argv
    build_dir = tempfile.mkdtemp(prefix="game_phase2_harness_")
    driver = os.path.join(build_dir, "driver.cpp")
    exe = os.path.join(build_dir, "driver")
    with open(driver, "w") as f:
        f.write(DRIVER)
    sources = [
        driver,
        os.path.join(SRC, "Game/RobotLogic/AutoAim.cpp"),
        os.path.join(SRC, "Game/RobotLogic/IntakeModule.cpp"),
        os.path.join(SRC, "Game/RobotLogic/ShooterModule.cpp"),
        os.path.join(SRC, "Game/RobotLogic/TurretModule.cpp"),
        os.path.join(SRC, "Game/AnalyticalLimelight.cpp"),
    ]
    cmd = ["g++", "-std=c++17", "-O2", "-Wall", "-Wextra",
           "-I", SRC, "-I", os.path.join(ROOT, "External/glm"),
           "-o", exe] + sources
    print("compiling:", " ".join(cmd))
    subprocess.run(cmd, check=True)
    out = subprocess.run([exe], check=True, capture_output=True,
                         text=True).stdout
    if keep:
        print("build dir:", build_dir)

    failures = 0
    print(f"\n{'case':38s} {'dist':>5s} {'az':>7s} {'hood':>6s} "
          f"{'exit':>6s} {'miss':>8s} {'entry':>6s}  result")
    for line in out.splitlines():
        parts = line.split("|")
        if parts[0] == "SHOT":
            kv = {}
            for field in parts[2:]:
                if "=" in field:
                    k, val = field.split("=", 1)
                    kv[k] = val
            name = parts[1]
            valid = kv["valid"] == "1"
            inrange = kv["inrange"] == "1"
            if name.startswith("turret out of range"):
                ok = valid and not inrange
                print(f"{name:38s} {'':>5s} {float(kv['az_deg']):7.1f} "
                      f"{'':>6s} {'':>6s} {'':>8s} {'':>6s}  "
                      f"{'PASS honest out-of-range' if ok else 'FAIL'} "
                      f"({kv['reason']})")
                failures += 0 if ok else 1
                continue
            if name.startswith("too close"):
                ok = not valid
                print(f"{name:38s} {'':>5s} {'':>7s} {'':>6s} {'':>6s} "
                      f"{'':>8s} {'':>6s}  "
                      f"{'PASS rejected' if ok else 'FAIL'} ({kv['reason']})")
                failures += 0 if ok else 1
                continue
            if not valid or not inrange:
                print(f"{name:38s} FAIL invalid/out-of-range: {kv['reason']}")
                failures += 1
                continue
            result = integrate_shot(parse_vec(kv["shooter"]),
                                    parse_vec(kv["rel"]),
                                    parse_vec(kv["vel"]))
            if result is None:
                print(f"{name:38s} FAIL shot never reached hub height")
                failures += 1
                continue
            miss, entry, flight = result
            ok = miss < HUB_RADIUS - R_BALL  # ball center inside opening
            print(f"{name:38s} {float(kv['dist']):5.2f} "
                  f"{float(kv['az_deg']):7.1f} {float(kv['hood_deg']):6.1f} "
                  f"{float(kv['exit']):6.2f} {miss*100:6.1f}cm "
                  f"{entry:5.1f}d  {'PASS' if ok else 'FAIL'}")
            failures += 0 if ok else 1
        elif parts[0] == "CHECK":
            ok = parts[2] == "1"
            detail = parts[3] if len(parts) > 3 else ""
            print(f"check {parts[1]:36s} {'PASS' if ok else 'FAIL'} {detail}")
            failures += 0 if ok else 1
    print(f"\n{'ALL PASS' if failures == 0 else str(failures) + ' FAILURES'}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
