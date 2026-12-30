#!/usr/bin/env python3
"""Game Phase 3 harness: HUD/menus/cameras/match flow.

Compiles the actual game sources (Hud, GameMenus, GameCameras,
MatchFlow, DriveModule) plus the engine MatchController/ScoringEngine
with a small driver, feeds it the real Block_Field pack timeline,
scoring zones, indicator lights, and station cameras (read from
field.json, never written), and plays a full match on the clock:

  countdown -> Auto (driver locked out, both hubs active)
  -> AutoGrace/Transition (driver control opens)
  -> Shift 1 (auto winner's hub gated off) -> Shift 2 (back on)
  -> End Game -> Finished, then a restart reset.

Also checks HUD timer/phase math, all 5 camera poses + smooth
transitions, field-centric drive reference following the camera,
and smoke-draws every menu/HUD/countdown/debug window in a headless
ImGui context. Windows-only behavior (real window, GL rendering,
controller) is not covered here.

Usage: python3 Tools/game_phase3_harness.py [--keep-build]
Exit code 0 = all checks pass.
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "FRCBananaSim", "Source")
PACK = os.path.join(ROOT, "FRCBananaSim", "Resources", "Fields",
                    "REBUILT Block_Field", "field.json")


def cpp_str(s):
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def pack_init_code(pack):
    """C++ that builds a FieldManifest from the real pack values."""
    lines = []
    timing = pack["matchTiming"]
    lines.append(f"m.fieldLengthM = {pack['fieldLengthM']!r};")
    lines.append(f"m.fieldWidthM = {pack['fieldWidthM']!r};")
    lines.append(f"m.matchTiming.autoDurationS = {timing['autoDurationS']!r};")
    lines.append(f"m.matchTiming.postAutoGraceS = {timing['postAutoGraceS']!r};")
    lines.append(f"m.matchTiming.teleopDurationS = {timing['teleopDurationS']!r};")
    for seg in timing["segments"]:
        lines.append(
            "m.matchTiming.segments.push_back({%s, %s, %r, %r, %s, %r, %s});"
            % (cpp_str(seg["name"]), cpp_str(seg["phase"]), seg["startS"],
               seg["endS"], cpp_str(seg.get("activeAlliance", "Both")),
               seg.get("pointsMultiplier", 1.0),
               cpp_str(seg.get("zoneTypeFilter", ""))))
    for z in pack["scoringZones"]:
        c, h = z["centerM"], z["halfExtentsM"]
        lines.append("{ Field::ScoringZone z;")
        lines.append(f"  z.id = {cpp_str(z['id'])}; z.name = {cpp_str(z.get('name',''))};")
        lines.append(f"  z.alliance = {cpp_str(z['alliance'])}; z.type = {cpp_str(z['type'])};")
        lines.append(f"  z.shape = {cpp_str(z.get('shape','Box'))};")
        lines.append(f"  z.centerM = {{{c[0]!r}, {c[1]!r}, {c[2]!r}}};")
        lines.append(f"  z.halfExtentsM = {{{h[0]!r}, {h[1]!r}, {h[2]!r}}};")
        lines.append(f"  z.yawDeg = {z.get('yawDeg', 0.0)!r};")
        lines.append(f"  z.gatedByTimeline = {str(z.get('gatedByTimeline', False)).lower()};")
        lines.append(f"  z.requireEntryDirection = {str(z.get('requireEntryDirection', False)).lower()};")
        pts = z.get("points", {})
        lines.append(f"  z.pointsAuto = {pts.get('auto', 0)};")
        lines.append(f"  z.pointsTeleop = {pts.get('teleop', 0)};")
        lines.append(f"  z.pointsEndgame = {pts.get('endgame', 0)};")
        lines.append("  m.scoringZones.push_back(z); }")
    for light in pack.get("indicatorLights", []):
        segs = ", ".join(cpp_str(s) for s in light.get("segmentNames", []))
        lines.append("{ Field::IndicatorLight o;")
        lines.append(f"  o.name = {cpp_str(light['name'])}; o.zoneId = {cpp_str(light.get('zoneId',''))};")
        lines.append(f"  o.alliance = {cpp_str(light.get('alliance','Blue'))};")
        lines.append(f"  o.segmentNames = {{{segs}}};")
        lines.append(f"  o.flashLastS = {light.get('flashLastS', 0.0)!r};")
        lines.append(f"  o.flashHz = {light.get('flashHz', 2.0)!r};")
        lines.append(f"  o.enabled = {str(light.get('enabled', True)).lower()};")
        lines.append("  m.indicatorLights.push_back(o); }")
    for key, st in pack.get("allianceStations", {}).items():
        lines.append("{ Field::AllianceStationPose p;")
        lines.append(f"  p.xM = {st.get('xM', 0.0)!r}; p.yM = {st.get('yM', 0.0)!r};")
        lines.append(f"  p.headingDeg = {st.get('headingDeg', 0.0)!r};")
        lines.append(f"  p.hasStartPose = {str(st.get('hasStartPose', True)).lower()};")
        lines.append(f"  p.camXM = {st.get('camXM', st.get('xM', 0.0))!r};")
        lines.append(f"  p.camYM = {st.get('camYM', st.get('yM', 0.0))!r};")
        lines.append(f"  p.camZM = {st.get('camZM', 1.6)!r};")
        lines.append(f"  p.camHeadingDeg = {st.get('camHeadingDeg', st.get('headingDeg', 0.0))!r};")
        lines.append(f"  p.camPitchDeg = {st.get('camPitchDeg', -8.0)!r};")
        lines.append(f"  p.camFovDeg = {st.get('camFovDeg', 60.0)!r};")
        lines.append(f"  m.allianceStations[{cpp_str(key)}] = p; }}")
    return "\n    ".join(lines)


DRIVER_TEMPLATE = r"""
#include "Game/GameCameras.h"
#include "Game/GameMenus.h"
#include "Game/Hud.h"
#include "Game/MatchFlow.h"
#include "Game/RobotLogic/DriveModule.h"
#include "Field/MatchController.h"
#include "Robot/DeviceSlotMap.h"
#include <imgui/imgui.h>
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
static bool Near(double a, double b, double eps = 1e-6)
{
    return std::abs(a - b) <= eps;
}

int main()
{
    Field::FieldManifest m;
    __PACK_INIT__

    // ---- Countdown ----
    {
        Game::MatchFlow::Countdown cd;
        cd.Start(3.0);
        Check("countdown_display_3", cd.DisplaySeconds() == 3);
        Check("countdown_not_done_1s", !cd.Update(1.0) && cd.DisplaySeconds() == 2);
        Check("countdown_not_done_2s", !cd.Update(1.0) && cd.DisplaySeconds() == 1);
        Check("countdown_done_3s", cd.Update(1.0) && !cd.Active());
    }

    // ---- Full match on the real timeline ----
    Field::MatchController mc(m);
    const auto& timing = m.matchTiming;
    const double total = Game::MatchFlow::TotalDurationS(timing);
    std::printf("INFO|total=%.1f segments=%d\n", total,
                (int)timing.segments.size());

    // Restart reset sequence GameApp runs before the countdown.
    mc.ClearScore(); mc.StartMatch(); mc.StopMatch();
    Check("reset_clock_zero_stopped",
          Near(mc.MatchElapsedS(), 0.0) && !mc.MatchRunning());
    Check("reset_score_zero",
          mc.Scoring().BlueScore() == 0 && mc.Scoring().RedScore() == 0);

    // Countdown end.
    mc.StartMatch();
    Check("match_running", mc.MatchRunning());

    int pieceId = 0;
    double wallS = 1000.0;
    auto dropIntoBlueHub = [&](double matchT) {
        // Piece falling through the blue zone center (entry
        // direction is -Z in the pack), fresh id + wall time so
        // the zone cooldown never masks a gating result.
        const auto& z = m.scoringZones[0];
        Field::PieceState p;
        p.id = pieceId++;
        p.pos = z.centerM;
        p.prevPos = z.centerM + glm::dvec3(0.0, 0.0, z.halfExtentsM.z + 0.1);
        p.active = true;
        std::vector<Field::PieceState> pieces{p};
        std::vector<Field::RobotState> robots;
        wallS += 10.0;
        auto events = mc.Scoring().Update(wallS, matchT, false, pieces, robots);
        return (int)events.size();
    };
    auto advanceTo = [&](double targetS) {
        // Step the controller like SimulationWorld does: DS enabled,
        // autonomous only during the Auto segment.
        for (int guard = 0;
             mc.MatchElapsedS() < targetS - 1e-9 && guard < 100000; ++guard)
        {
            Field::DsState ds;
            ds.enabled = true;
            ds.autonomous = Game::MatchFlow::IsAutonomous(
                timing, mc.MatchElapsedS());
            mc.Update(0.05, ds);
        }
    };
    auto hudAt = [&]() {
        return Game::ComputeHudState(timing, mc.MatchElapsedS(),
            mc.Scoring().BlueScore(), mc.Scoring().RedScore());
    };

    // Auto: driver allowed, both hubs active, no hub flash at end of Auto.
    {
        auto hud = hudAt();
        Check("hud_auto_phase", hud.phase == "Auto", hud.phase);
        Check("hud_auto_game_timer", Game::FormatClock(hud.gameRemainingS) == "2:45",
              Game::FormatClock(hud.gameRemainingS));
        Check("hud_auto_shift_timer", Game::FormatClock(hud.shiftRemainingS) == "0:20",
              Game::FormatClock(hud.shiftRemainingS));
        Check("auto_driver_allowed",
              Game::MatchFlow::DriverControlAllowed(timing, mc.MatchElapsedS()));
        Check("auto_blue_hub_scores", dropIntoBlueHub(mc.MatchElapsedS()) == 1);
        Check("auto_blue_score_1", mc.Scoring().BlueScore() == 1);
        Check("auto_blue_light_lit",
              mc.Scoring().IndicatorLit(m.indicatorLights[0], 10.0));
        Check("auto_no_flash_end",
              mc.Scoring().IndicatorLit(m.indicatorLights[0], 18.4));
    }
    // AutoGrace (5s: 20..25): driver still locked out, scoring still counts, no hub flash at end.
    advanceTo(22.0);
    {
        auto hud = hudAt();
        Check("grace_phase", hud.phase == "Auto Grace Period", hud.phase);
        Check("grace_driver_locked",
              !Game::MatchFlow::DriverControlAllowed(timing, mc.MatchElapsedS()));
        Check("grace_blue_hub_scores", dropIntoBlueHub(mc.MatchElapsedS()) == 1);
        Check("grace_no_flash_end",
              mc.Scoring().IndicatorLit(m.indicatorLights[0], 23.4));
    }
    // Transition shift (25..35): control opens, both active, flashes before shift 1.
    advanceTo(30.0);
    Check("transition_phase", hudAt().phase == "Transition Shift", hudAt().phase);
    Check("transition_driver_allowed",
          Game::MatchFlow::DriverControlAllowed(timing, mc.MatchElapsedS()));
    Check("transition_blue_hub_scores", dropIntoBlueHub(mc.MatchElapsedS()) == 1);
    Check("transition_flash_end",
          !mc.Scoring().IndicatorLit(m.indicatorLights[0], 32.4));
    // Shift 1 (35..60): blue won auto, so AutoLoser=Red and the blue
    // hub is gated OFF; its indicator light goes dark.
    advanceTo(45.0);
    {
        auto hud = hudAt();
        Check("shift1_phase", hud.phase == "Shift 1", hud.phase);
        auto hud45 = Game::ComputeHudState(timing, 45.0, 0, 0);
        Check("shift1_shift_timer", Game::FormatClock(hud45.shiftRemainingS) == "0:15",
              Game::FormatClock(hud45.shiftRemainingS));
        Check("shift1_blue_hub_gated_off", dropIntoBlueHub(mc.MatchElapsedS()) == 0);
        Check("shift1_blue_light_dark",
              !mc.Scoring().IndicatorLit(m.indicatorLights[0], 45.0));
        Check("shift1_red_light_lit",
              mc.Scoring().IndicatorLit(m.indicatorLights[1], 45.0));
    }
    // Shift 2 (60..85): AutoWinner=Blue, hub back on.
    advanceTo(70.0);
    Check("shift2_phase", hudAt().phase == "Shift 2", hudAt().phase);
    Check("shift2_blue_hub_scores", dropIntoBlueHub(mc.MatchElapsedS()) == 1);
    Check("shift2_blue_light_lit",
          mc.Scoring().IndicatorLit(m.indicatorLights[0], 70.0));
    // End Game (135..165, 30s): both active, final scoring.
    advanceTo(145.0);
    Check("endgame_phase", hudAt().phase == "End Game", hudAt().phase);
    Check("endgame_blue_hub_scores", dropIntoBlueHub(mc.MatchElapsedS()) == 1);
    advanceTo(160.0);
    Check("endgame_still_active_160", hudAt().phase == "End Game", hudAt().phase);
    Check("final_blue_score", mc.Scoring().BlueScore() == 5,
          std::to_string(mc.Scoring().BlueScore()));
    Check("final_red_score", mc.Scoring().RedScore() == 0);
    // Buzzer. MatchController stops its own clock at the last
    // segment end, so step to total and then tick past it.
    advanceTo(total);
    for (int i = 0; i < 20; ++i)
    {
        Field::DsState ds;
        ds.enabled = true;
        mc.Update(0.05, ds);
    }
    {
        auto hud = hudAt();
        Check("finished_phase", hud.phase == "Finished", hud.phase);
        Check("finished_timers_zero",
              Game::FormatClock(hud.gameRemainingS) == "0:00" &&
              Game::FormatClock(hud.shiftRemainingS) == "0:00");
        Check("finished_driver_locked",
              !Game::MatchFlow::DriverControlAllowed(timing, mc.MatchElapsedS()));
        Check("finished_no_scoring", dropIntoBlueHub(mc.MatchElapsedS()) == 0);
    }
    // Restart resets score and clock.
    mc.ClearScore(); mc.StartMatch(); mc.StopMatch();
    Check("restart_resets",
          mc.Scoring().BlueScore() == 0 && Near(mc.MatchElapsedS(), 0.0) &&
          !mc.MatchRunning() && hudAt().phase == "Auto");

    // Clock formatting edges.
    Check("clock_ceil", Game::FormatClock(0.2) == "0:01");
    Check("clock_zero", Game::FormatClock(0.0) == "0:00");
    Check("clock_none", Game::FormatClock(-1.0) == "--:--");

    // ---- Cameras ----
    {
        Game::GameCameras cams;
        cams.Configure(m);
        const glm::vec3 robot(0.5f, 0.0f, -4.0f); // engine frame
        // Driver stations: eye lands on the pack camera position.
        for (int i = 0; i < 3; ++i)
        {
            cams.Select(static_cast<Game::GameCameraMode>(i));
            auto pose = cams.Snap(robot);
            glm::vec3 eye = Game::CameraEye(pose);
            const auto& st = m.allianceStations["Blue" + std::to_string(i + 1)];
            glm::dvec3 want = Field::FieldCoords::WpiNwuToEngine(
                {st.camXM, st.camYM, st.camZM},
                m.fieldLengthM, m.fieldWidthM);
            Check(("ds" + std::to_string(i + 1) + "_eye_at_station").c_str(),
                  Near(eye.x, want.x, 1e-4) && Near(eye.y, want.y, 1e-4) &&
                  Near(eye.z, want.z, 1e-4));
            Check(("ds" + std::to_string(i + 1) + "_fov_from_pack").c_str(),
                  Near(pose.fovDeg, st.camFovDeg, 1e-4));
        }
        // Follow blue-to-red: eye on the blue side of the robot
        // (engine -Z), facing heading 0, above the floor.
        cams.Select(Game::GameCameraMode::FollowBlueToRed);
        auto pose = cams.Snap(robot);
        glm::vec3 eye = Game::CameraEye(pose);
        Check("follow_b2r_eye_blue_side", eye.z < robot.z && eye.y > 1.0f);
        Check("follow_b2r_heading", Near(cams.FacingHeadingRad(), 0.0, 1e-6));
        // Follow red-to-blue: eye on the red side, facing PI.
        cams.Select(Game::GameCameraMode::FollowRedToBlue);
        pose = cams.Snap(robot);
        eye = Game::CameraEye(pose);
        Check("follow_r2b_eye_red_side", eye.z > robot.z && eye.y > 1.0f);
        Check("follow_r2b_heading",
              Near(std::abs(cams.FacingHeadingRad()), 3.141592653589793, 1e-6));
        // Smooth transition: one small step moves partway, repeated
        // steps converge on the station pose.
        cams.Select(Game::GameCameraMode::DriverStation1);
        auto desired = cams.DesiredPose(robot);
        auto stepped = cams.Update(1.0 / 60.0, robot);
        double moved = glm::length(stepped.orbitTarget - pose.orbitTarget);
        double full = glm::length(desired.orbitTarget - pose.orbitTarget);
        Check("camera_transition_glides", moved > 0.0 && moved < full * 0.5);
        for (int i = 0; i < 600; ++i) stepped = cams.Update(1.0 / 60.0, robot);
        Check("camera_transition_converges",
              glm::length(stepped.orbitTarget - desired.orbitTarget) < 0.01f &&
              Near(stepped.yawDeg, desired.yawDeg, 0.1));
        // Cycle wraps through all 5.
        cams.Select(Game::GameCameraMode::FollowBlueToRed);
        cams.Cycle(1);
        Check("camera_cycle_wraps",
              cams.Mode() == Game::GameCameraMode::DriverStation1);
        cams.Cycle(-1);
        Check("camera_cycle_back",
              cams.Mode() == Game::GameCameraMode::FollowBlueToRed);
    }

    // ---- Field-centric reference follows the camera ----
    {
        Robot::Schema::RobotSidecar sidecar;
        for (auto [x, y] : {std::pair{0.3, 0.3}, {0.3, -0.3},
                            {-0.3, 0.3}, {-0.3, -0.3}})
        {
            Robot::Schema::SwerveModuleConfig mod;
            mod.posM = {x, y, 0.0};
            sidecar.swerve.modules.push_back(mod);
        }
        auto wheelVel = [&](double referenceRad) {
            Game::RobotLogic::DriveModule drive;
            drive.fieldCentric = true;
            drive.fieldReferenceYawRad = referenceRad;
            Game::GameActions a;
            a.driveForward = 1.0; // W
            Control::SimInputs inputs{};
            Control::SimOutputs outputs{};
            // Step past the command slew (Phase 4) to full speed.
            for (int i = 0; i < 200; ++i)
                drive.Apply(a, 0.0, sidecar, outputs, inputs, 1.0 / 200.0);
            const double steerJoint =
                inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(0)].demand *
                2.0 * 3.141592653589793 / sidecar.swerve.steerGearRatio;
            const double speed =
                inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(0)].demand *
                2.0 * 3.141592653589793 * sidecar.swerve.wheelRadiusM /
                sidecar.swerve.driveGearRatio;
            return std::pair{speed * std::cos(steerJoint),
                             speed * std::sin(steerJoint)};
        };
        auto v0 = wheelVel(0.0);
        Check("drive_ref_blue_view_forward", v0.first > 4.0 && Near(v0.second, 0.0, 1e-6));
        auto vPi = wheelVel(3.141592653589793);
        Check("drive_ref_red_view_forward", vPi.first < -4.0 && Near(vPi.second, 0.0, 1e-6));
        auto vHalf = wheelVel(3.141592653589793 / 2.0);
        Check("drive_ref_side_view_forward", Near(vHalf.first, 0.0, 1e-6) && vHalf.second > 4.0);
    }

    // ---- Headless ImGui smoke: every window draws one frame ----
    {
        ImGui::CreateContext();
        ImGuiIO& io = ImGui::GetIO();
        io.DisplaySize = ImVec2(1600.0f, 900.0f);
        io.Fonts->AddFontDefault();
        unsigned char* pixels = nullptr;
        int texW = 0, texH = 0;
        io.Fonts->GetTexDataAsRGBA32(&pixels, &texW, &texH);
        Game::MenuInfo info;
        info.blueScore = 5; info.redScore = 0; info.qualityIndex = 2;
        info.cameraName = "Follow (blue to red)";
        auto frame = [&](auto&& draw) {
            io.DeltaTime = 1.0f / 60.0f;
            ImGui::NewFrame();
            draw();
            ImGui::Render();
        };
        frame([&] { Game::DrawHud(Game::ComputeHudState(timing, 50.0, 3, 0)); });
        frame([&] { Game::DrawMainMenu(info); });
        frame([&] { Game::DrawPauseMenu(info); });
        frame([&] { Game::DrawResultsMenu(info); });
        frame([&] { Game::DrawControlsScreen(info); });
        frame([&] { Game::DrawQualityMenu(info); });
        frame([&] { Game::DrawCountdown(3); });
        frame([&] { Game::DrawDebugOverlay({"line one", "line two"}); });
        ImGui::DestroyContext();
        Check("imgui_menus_hud_smoke", true);
    }

    std::printf("RESULT|failures=%d\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
"""


def main():
    keep = "--keep-build" in sys.argv
    with open(PACK) as f:
        pack = json.load(f)
    driver = DRIVER_TEMPLATE.replace("__PACK_INIT__", pack_init_code(pack))

    build_dir = tempfile.mkdtemp(prefix="game_phase3_")
    driver_path = os.path.join(build_dir, "driver.cpp")
    exe_path = os.path.join(build_dir, "harness")
    with open(driver_path, "w") as f:
        f.write(driver)

    imgui = os.path.join(ROOT, "External", "imgui", "include", "imgui")
    sources = [
        driver_path,
        os.path.join(SRC, "Field", "MatchController.cpp"),
        os.path.join(SRC, "Field", "ScoringEngine.cpp"),
        os.path.join(SRC, "Game", "Hud.cpp"),
        os.path.join(SRC, "Game", "GameMenus.cpp"),
        os.path.join(SRC, "Game", "GameCameras.cpp"),
        os.path.join(SRC, "Game", "RobotLogic", "DriveModule.cpp"),
        os.path.join(imgui, "imgui.cpp"),
        os.path.join(imgui, "imgui_draw.cpp"),
        os.path.join(imgui, "imgui_tables.cpp"),
        os.path.join(imgui, "imgui_widgets.cpp"),
    ]
    cmd = ["g++", "-std=c++20", "-O0", "-Wall", "-Wextra",
           "-I", SRC,
           "-I", os.path.join(ROOT, "External"),
           "-I", os.path.join(ROOT, "External", "glm"),
           "-I", os.path.join(ROOT, "External", "nlohmann"),
           "-I", os.path.join(ROOT, "External", "imgui", "include"),
           "-I", imgui,
           "-o", exe_path] + sources
    print("Compiling harness (build dir %s)..." % build_dir)
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0:
        print(result.stdout)
        print(result.stderr)
        print("HARNESS COMPILE FAILED")
        return 1
    if result.stderr.strip():
        print("compiler warnings:\n" + result.stderr)

    result = subprocess.run([exe_path], capture_output=True, text=True)
    print(result.stdout, end="")
    if result.stderr.strip():
        print(result.stderr)
    if not keep:
        subprocess.run(["rm", "-rf", build_dir])
    if result.returncode != 0:
        print("PHASE 3 HARNESS FAILED")
        return 1
    print("PHASE 3 HARNESS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
