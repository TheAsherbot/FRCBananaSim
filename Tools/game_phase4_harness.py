#!/usr/bin/env python3
"""Game Phase 4 harness: bump + depot reproduction and fixes.

Reproduction (analytic, from the real packs/plant parameters; the full
SimulationWorld/Jolt stack is Windows-only here, so this models the
geometry and traction numbers, not the contact solver):

  * Bump: slope/traction from the Block_Field TwoWayRamp colliders,
    quasi-static beaching interference of the Comp 2 bumper perimeter
    (sidecar, read-only) straddling the ridge at several crossing
    angles, and coast-over energy vs game speeds.
  * Depot: channel strip height vs bumper bottom clearance, ball-grid
    reach behind the strip, and the outpost spawner (stock, position,
    and whether anything in the game ever fires it).
  * Field pack choice: GameApp used packs[0] of an unsorted directory
    listing; the repo also contains the REBUILT_2026 stub pack (4
    colliders, no bump pair/depot/spawners, missing visual.glb), so
    directory order alone decided whether bump/depot existed at all.

Fix checks (compiled): FieldPackSelect completeness choice is order
independent, DriveModule command slew bounds acceleration at the
200 Hz plant step, SpawnerFeed rate/manual/paused behavior. Plus
source checks that GameApp wires the spawner feed and pack choice,
and that ListFieldPacks is deterministic (sorted).

Usage: python3 Tools/game_phase4_harness.py [--keep-build]
Exit code 0 = all checks pass.
"""
import json
import math
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "FRCBananaSim", "Source")
FIELDS = os.path.join(ROOT, "FRCBananaSim", "Resources", "Fields")
COMP2 = os.path.join(ROOT, "FRCBananaSim", "Resources", "Robots",
                     "Robot Comp 2", "sidecar.json")
REFERENCE = os.path.join(ROOT, "FRCBananaSim", "Resources", "Robots",
                         "Reference2026", "manifest.json")
G = 9.81

failures = []


def check(name, ok, detail=""):
    print("CHECK|%s|%d|%s" % (name, 1 if ok else 0, detail))
    if not ok:
        failures.append(name)


def load_pack(name):
    with open(os.path.join(FIELDS, name, "field.json")) as f:
        return json.load(f)


def pack_counts(name):
    j = load_pack(name)
    return {
        "name": name,
        "colliders": len(j.get("colliders", [])),
        "spawners": len(j.get("pieceSpawners", [])),
        "grids": len(j.get("spawnGrids", [])),
        "zones": len(j.get("scoringZones", [])),
        "segments": len(j.get("matchTiming", {}).get("segments", [])),
        "visual": os.path.isfile(os.path.join(
            FIELDS, name, j.get("visualGlb", "visual.glb"))),
        "tags": os.path.isfile(os.path.join(FIELDS, name, "apriltags.json")),
    }


def reproduce():
    block = load_pack("Block_Field")
    stub = load_pack("REBUILT_2026")
    with open(COMP2) as f:
        comp2 = json.load(f)
    with open(REFERENCE) as f:
        ref = json.load(f)
    mass = ref["massSummary"]["totalMass_kg"]  # Comp 2 manifest is local-only

    print("== Field packs (game used packs[0], unsorted) ==")
    counts = [pack_counts("Block_Field"), pack_counts("REBUILT_2026")]
    for c in counts:
        print("PACK|%s|colliders=%d spawners=%d grids=%d zones=%d "
              "segments=%d visual=%s tags=%s" % (
                  c["name"], c["colliders"], c["spawners"], c["grids"],
                  c["zones"], c["segments"], c["visual"], c["tags"]))
    stub_names = [c["name"] for c in stub["colliders"]]
    print("STUB|colliders=%s" % ",".join(stub_names))

    print("== Bump ==")
    bumps = [c for c in block["colliders"]
             if c.get("compositeType") == "TwoWayRamp"]
    b = bumps[0]
    ridge = b["compositeParams"]["ridgeHeightM"]
    half_w = b["halfExtentsM"][0]
    slope = math.degrees(math.atan2(ridge, half_w))
    print("BUMP|count=%d ridge=%.3f m halfWidth=%.3f m slope=%.1f deg "
          "muRequired=%.3f" % (len(bumps), ridge, half_w, slope,
                               math.tan(math.radians(slope))))
    # Plant traction: RobotAssembler always seeds tire mu from the
    # colson/carpet pair (MaterialLibrary), whatever surface is under
    # the wheel; the polycarbonate pair exists but is never sampled.
    with open(os.path.join(SRC, "Robot", "Schema",
                           "MaterialLibrary.cpp")) as f:
        mat = f.read()
    def pair(a, bb):
        m = re.search(r'\{\s*"%s",\s*"%s",\s*([\d.]+),\s*([\d.]+)' % (a, bb), mat)
        return float(m.group(1)), float(m.group(2))
    carpet = pair("colson_performa", "bilinear_carpet")
    poly = pair("colson_performa", "polycarbonate")
    print("TRACTION|plantMu(static/kinetic)=%.2f/%.2f (carpet pair, "
          "surface-blind) polycarbPair=%.2f/%.2f slopeGravity=%.2f m/s^2" % (
              carpet[0], carpet[1], poly[0], poly[1],
              G * math.sin(math.radians(slope))))

    # Comp 2 geometry from the sidecar (read-only).
    bumpers = comp2["bumpers"]
    bumper_bottom = bumpers["offset_m"][1] - bumpers["height_m"] / 2.0
    half_len = bumpers["length_m"] / 2.0   # NWU x (forward)
    half_wid = bumpers["width_m"] / 2.0    # NWU y
    thick = bumpers["thickness_m"]
    modules = []
    for m in comp2["swerve"]["modules"]:
        x, y, z = m["pos_m"]  # engine frame in sidecar
        modules.append((z, -x))  # ModuleLocationNWU
    print("ROBOT|bumperBottom=%.3f m halfLen=%.3f halfWid=%.3f "
          "modulesNWU=%s massRef=%.1f kg" % (
              bumper_bottom, half_len, half_wid,
              ["(%.3f,%.3f)" % m for m in modules], mass))

    def terrain(s):
        return max(0.0, ridge * (1.0 - abs(s) / half_w))

    def interference(theta_deg):
        """Robot centered on the ridge, heading theta from bump x-axis.
        Chassis plane fit through the 4 wheel contact heights; worst
        bumper-rail-bottom penetration into the terrain."""
        th = math.radians(theta_deg)
        # Robot point (x,y) -> bump-frame s coordinate (along field x).
        def s_of(x, y):
            return x * math.cos(th) - y * math.sin(th)
        # Least-squares plane z = a*x + b*y + c through wheel contacts.
        # Modules are symmetric, so a/b/c have closed forms.
        pts = [(x, y, terrain(s_of(x, y))) for x, y in modules]
        c = sum(p[2] for p in pts) / 4.0
        a = sum(p[0] * p[2] for p in pts) / sum(p[0] ** 2 for p in pts)
        bb = sum(p[1] * p[2] for p in pts) / sum(p[1] ** 2 for p in pts)
        worst = -1e9
        # Sample the bumper perimeter rails (front/back/side).
        samples = []
        for t in [i / 40.0 for i in range(41)]:
            u = -1.0 + 2.0 * t
            samples.append((half_len - thick / 2, u * half_wid))
            samples.append((-half_len + thick / 2, u * half_wid))
            samples.append((u * half_len, half_wid - thick / 2))
            samples.append((u * half_len, -half_wid + thick / 2))
        for x, y in samples:
            rail_z = a * x + bb * y + c + bumper_bottom
            worst = max(worst, terrain(s_of(x, y)) - rail_z)
        return worst, c

    for theta in (0, 15, 30, 45, 60, 90):
        inter, cg_rise = interference(theta)
        print("BEACH|theta=%2d deg interference=%.1f mm cgRise=%.1f mm "
              "minCoast=%.2f m/s" % (theta, inter * 1000, cg_rise * 1000,
                                     math.sqrt(2 * G * cg_rise)))
    inter0, cg0 = interference(0)
    for v in (0.5, 1.0, 2.0, 4.5):
        print("ENERGY|v=%.1f m/s KE=%.0f J crestPE=%.0f J ratio=%.2f" % (
            v, 0.5 * mass * v * v, mass * G * cg0,
            (0.5 * mass * v * v) / (mass * G * cg0)))

    print("== Depot ==")
    strips = [c for c in block["colliders"]
              if c["name"].startswith("Depot Channel")
              and "2 2" not in c["name"]]
    strip_top = max(c["centerM"][2] + c["halfExtentsM"][2] for c in strips)
    back = max(strips, key=lambda c: c["centerM"][0])
    back_inner_x = back["centerM"][0] - back["halfExtentsM"][0]
    back_outer_x = back["centerM"][0] + back["halfExtentsM"][0]
    grid = [g for g in block["spawnGrids"]
            if g["name"].startswith("Blue Strting")][0]
    ball_r = block["gamePieceTypes"][0]["diameterM"] / 2.0
    nearest_center_x = grid["positionM"][0] + (grid["countX"] - 1) * grid["spacingXM"]
    print("DEPOT|stripTop=%.1f mm bumperBottom=%.1f mm overlap=%.1f mm "
          "(bumper cannot drive over the strip)" % (
              strip_top * 1000, bumper_bottom * 1000,
              (strip_top - bumper_bottom) * 1000))
    print("DEPOT|balls=%d nearestCenterX=%.3f nearestEdgeX=%.3f "
          "stripInnerX=%.3f stripOuterX=%.3f reachPastBumperFace>=%.0f mm "
          "to touch nearest ball edge" % (
              grid["countX"] * grid["countY"], nearest_center_x,
              nearest_center_x + ball_r, back_inner_x, back_outer_x,
              (back_outer_x - (nearest_center_x + ball_r)) * 1000))
    spawners = block["pieceSpawners"]
    for s in spawners:
        print("SPAWNER|%s stock=%d pos=%s pitch=%.0f yaw=%.0f "
              "spawnEvent=%s" % (s["name"], s["startingStock"],
                                 ["%.2f" % v for v in s["positionM"]],
                                 s["pitchDeg"], s["yawDeg"], s["spawnEvent"]))
    # Who fires spawner events anywhere in the apps?
    callers = []
    for dirpath, _, files in os.walk(SRC):
        for fn in files:
            if fn.endswith((".cpp", ".h")):
                p = os.path.join(dirpath, fn)
                with open(p, errors="ignore") as f:
                    if "FireFieldEvent(" in f.read() and \
                            "SimulationWorld" not in fn:
                        callers.append(os.path.relpath(p, ROOT))
    print("SPAWNER|FireFieldEvent callers outside SimulationWorld: %s"
          % (callers if callers else "NONE (stock can never feed)"))
    return counts


DRIVER = r"""
#include "Game/FieldPackSelect.h"
#include "Game/SpawnerFeed.h"
#include "Game/RobotLogic/DriveModule.h"
#include "Robot/DeviceSlotMap.h"
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
using namespace FRCBananaSim;
namespace Game = FRCBananaSim::Game;
static int g_failures = 0;
static void Check(const char* name, bool ok, const std::string& detail = "")
{
    std::printf("CHECK|%s|%d|%s\n", name, ok ? 1 : 0, detail.c_str());
    if (!ok) ++g_failures;
}
int main()
{
    // ---- Field pack completeness choice (real pack counts) ----
    __PACK_COUNTS__
    const std::vector<Game::PackCompleteness> orderA = {block, stub};
    const std::vector<Game::PackCompleteness> orderB = {stub, block};
    Check("pack_choice_block_first",
          Game::ChooseBestPackIndex(orderA) == 0);
    Check("pack_choice_stub_first",
          Game::ChooseBestPackIndex(orderB) == 1);
    Check("pack_choice_empty",
          Game::ChooseBestPackIndex({}) == -1);
    std::printf("PACKSCORE|block=%d stub=%d\n",
                Game::PackCompletenessScore(block),
                Game::PackCompletenessScore(stub));

    // ---- Drive command slew at the 200 Hz plant step ----
    Robot::Schema::RobotSidecar sidecar;
    sidecar.swerve.wheelRadiusM = 0.0508;
    sidecar.swerve.driveGearRatio = 5.27;
    sidecar.swerve.steerGearRatio = 26.0909;
    for (auto [x, y] : {std::pair{0.314, 0.251}, std::pair{0.314, -0.251},
                        std::pair{-0.314, 0.251}, std::pair{-0.314, -0.251}})
    {
        Robot::Schema::SwerveModuleConfig mod;
        mod.posM = {x, y, 0.0};
        sidecar.swerve.modules.push_back(mod);
    }
    auto wheelSpeed = [&](const Control::SimInputs& inputs) {
        return inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(0)].demand *
               2.0 * 3.141592653589793 * sidecar.swerve.wheelRadiusM /
               sidecar.swerve.driveGearRatio;
    };
    {
        Game::RobotLogic::DriveModule drive;
        drive.fieldCentric = false;
        Control::SimOutputs outputs{};
        const double dt = 1.0 / 200.0;
        Game::GameActions full; full.driveForward = 1.0;
        double prev = 0.0, peakAccel = 0.0, first = 0.0, atHalf = 0.0;
        for (int i = 0; i < 200; ++i)
        {
            Control::SimInputs inputs{};
            drive.Apply(full, 0.0, sidecar, outputs, inputs, dt);
            const double v = wheelSpeed(inputs);
            if (i == 0) first = v;
            if (i == 99) atHalf = v;
            peakAccel = std::max(peakAccel, std::abs(v - prev) / dt);
            prev = v;
        }
        std::printf("SLEW|firstStep=%.3f m/s at0.5s=%.3f at1s=%.3f "
                    "peakCmdAccel=%.2f m/s^2\n", first, atHalf, prev, peakAccel);
        Check("slew_first_step_bounded", first <= 0.05);
        Check("slew_peak_accel_bounded",
              peakAccel <= drive.maxAccelMps2 + 1e-6);
        Check("slew_reaches_full_speed", prev > 4.49 && prev <= 4.5 + 1e-9);
        // Release at the crest: decel is bounded too (no brake slam).
        Game::GameActions stop;
        peakAccel = 0.0;
        for (int i = 0; i < 200; ++i)
        {
            Control::SimInputs inputs{};
            drive.Apply(stop, 0.0, sidecar, outputs, inputs, dt);
            const double v = wheelSpeed(inputs);
            peakAccel = std::max(peakAccel, std::abs(v - prev) / dt);
            prev = v;
        }
        Check("slew_release_bounded",
              peakAccel <= drive.maxAccelMps2 + 1e-6 && std::abs(prev) < 1e-9);
        // Reset (match restart) zeroes the commanded velocity.
        drive.Apply(full, 0.0, sidecar, outputs,
                    *new Control::SimInputs{}, dt);
        drive.Reset();
        Control::SimInputs inputs{};
        drive.Apply(stop, 0.0, sidecar, outputs, inputs, dt);
        Check("slew_reset_zeroes", std::abs(wheelSpeed(inputs)) < 1e-9);
    }

    // ---- Human-player spawner feed ----
    {
        Game::SpawnerFeed feed;
        int fired = 0;
        for (int i = 0; i < 200 * 10; ++i)  // 10 s of match play
            if (feed.Update(1.0 / 200.0, true, false)) ++fired;
        std::printf("FEED|autoFiredIn10s=%d interval=%.1f s\n",
                    fired, feed.intervalS);
        Check("feed_auto_rate", fired >= 4 && fired <= 6);
        Game::SpawnerFeed paused;
        int pausedFired = 0;
        for (int i = 0; i < 200 * 10; ++i)
            if (paused.Update(1.0 / 200.0, false, false)) ++pausedFired;
        Check("feed_paused_never_fires", pausedFired == 0);
        Game::SpawnerFeed manual;
        Check("feed_manual_fires_now", manual.Update(0.005, true, true));
        Check("feed_manual_cooldown",
              !manual.Update(0.005, true, true));
        // Chute velocity from spawner yaw/pitch (blue spawner:
        // yaw 0, pitch -15 -> into the field and down the chute).
        const auto v = Game::SpawnerFeedVelocity(0.0, -15.0, 1.5);
        std::printf("FEED|blueChuteVel=(%.2f,%.2f,%.2f)\n", v.x, v.y, v.z);
        Check("feed_chute_velocity", v.x > 1.4 && std::abs(v.y) < 1e-9 &&
              v.z < -0.3);
    }
    std::printf("RESULT|failures=%d\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
"""


def main():
    keep = "--keep-build" in sys.argv
    counts = reproduce()

    # Source wiring checks.
    def read(rel):
        with open(os.path.join(ROOT, rel), errors="ignore") as f:
            return f.read()
    loader = read("FRCBananaSim/Source/Field/FieldLoader.cpp")
    check("list_field_packs_sorted", "std::sort" in loader)
    app = read("FRCBananaSim/Source/Game/GameApp.cpp")
    check("gameapp_pack_choice", "ChooseBestPackIndex" in app and
          "DiscoverFieldPack" in app)
    check("gameapp_spawner_feed", "FireFieldEvent" in app and
          "SpawnerFeed" in app)
    check("gameapp_drive_dt", "drive.Apply(effective" in app and
          "drive.Reset()" in app)
    inp = read("FRCBananaSim/Source/Game/GameInput.cpp")
    check("input_feed_key", "GLFW_KEY_F)" in inp or "GLFW_KEY_F " in inp)
    menus = read("FRCBananaSim/Source/Game/GameMenus.cpp")
    check("controls_mention_feed", "human player" in menus.lower())
    cmake = read("CMakeLists.txt")
    check("no_game_sources_in_vcxproj",
          "Source/Game" not in read("FRCBananaSim/FRCBananaSim.vcxproj")
          if os.path.isfile(os.path.join(
              ROOT, "FRCBananaSim", "FRCBananaSim.vcxproj")) else True)

    def counts_code(c, var):
        return ("Game::PackCompleteness %s{%d, %d, %d, %d, %d, %s, %s};"
                % (var, c["colliders"], c["spawners"], c["grids"],
                   c["zones"], c["segments"],
                   "true" if c["visual"] else "false",
                   "true" if c["tags"] else "false"))
    driver = DRIVER.replace("__PACK_COUNTS__",
                            counts_code(counts[0], "block") + "\n    " +
                            counts_code(counts[1], "stub"))
    build_dir = tempfile.mkdtemp(prefix="game_phase4_")
    driver_path = os.path.join(build_dir, "driver.cpp")
    exe_path = os.path.join(build_dir, "harness")
    with open(driver_path, "w") as f:
        f.write(driver)
    sources = [driver_path,
               os.path.join(SRC, "Game", "RobotLogic", "DriveModule.cpp")]
    cmd = ["g++", "-std=c++20", "-O0", "-Wall", "-Wextra",
           "-I", SRC, "-I", os.path.join(ROOT, "External"),
           "-I", os.path.join(ROOT, "External", "glm"),
           "-I", os.path.join(ROOT, "External", "nlohmann"),
           "-o", exe_path] + sources
    print("Compiling harness (build dir %s)..." % build_dir)
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0:
        print(result.stdout)
        print(result.stderr)
        print("HARNESS COMPILE FAILED")
        return 1
    if result.stderr.strip():
        print(result.stderr)
    run = subprocess.run([exe_path], capture_output=True, text=True)
    print(run.stdout)
    if run.stderr.strip():
        print(run.stderr)
    if not keep:
        import shutil
        shutil.rmtree(build_dir, ignore_errors=True)
    total = len(failures) + (0 if run.returncode == 0 else 1)
    print("PHASE4|pythonFailures=%s compiledRc=%d" % (failures, run.returncode))
    return 0 if total == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
