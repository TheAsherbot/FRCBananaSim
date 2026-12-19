#!/usr/bin/env python3
"""Game Phase 5 harness: packaging + polish verification.

What can be proven on Linux (the game exe itself is Windows-only):

  * GameSettings format: first-run defaults (Medium quality,
    field-centric, follow blue-to-red camera), round-trip,
    per-key fallback on corrupt/partial files, clamping -- compiled
    from the real GameSettings.h.
  * package_release.py --game --dry-run: bundle listing selects the
    baked robot from banana_sim.cfg and the most complete field
    pack, includes only the field.json-referenced visual GLB (no
    stray exports/backups/stub packs), and reports missing required
    files instead of crashing. On a checkout without the local-only
    Comp 2 manifest or a Windows build, those two are reported
    missing; that is the expected, honest result here.
  * Full bundle build in a temp dir with a stand-in exe/DLL and the
    complete Reference2026 robot: folder + zip contents, generated
    banana_sim.cfg pinning robot/field, default settings file,
    README controls/cameras/restart, BUNDLE_INFO stamp, DLLs.
  * Source wiring: exe-relative asset root, loading screen stages,
    settings save on quality/drive-frame/camera change, clear
    missing-asset message, no GAME-DUCT-TAPE, no game sources in
    the VS project, sound/rumble intentionally absent (optional,
    skipped).

Usage: python3 Tools/game_phase5_harness.py
Exit code 0 = all checks pass.
"""
import os
import re
import subprocess
import sys
import tempfile
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "FRCBananaSim", "Source")

failures = []


def check(name, ok, detail=""):
    print("CHECK|%s|%d|%s" % (name, 1 if ok else 0, detail))
    if not ok:
        failures.append(name)


def read(path):
    with open(path, encoding="utf-8", errors="replace") as f:
        return f.read()


# --- 1. GameSettings compiled behavior -------------------------------
settings_cpp = r"""
#include "Game/GameSettings.h"
#include <cassert>
#include <iostream>
using namespace FRCBananaSim::Game;
int main()
{
    GameSettings d;
    assert(d.qualityIndex == 1);   // Medium default (60 FPS preset)
    assert(d.fieldCentric);        // Q5 default
    assert(d.cameraIndex == 4);    // follow blue-to-red

    GameSettings s;
    s.qualityIndex = 3; s.fieldCentric = false; s.cameraIndex = 0;
    GameSettings r = ParseGameSettings(SerializeGameSettings(s));
    assert(r.qualityIndex == 3 && !r.fieldCentric && r.cameraIndex == 0);

    // Corrupt/partial file: per-key fallback, never a failure.
    GameSettings p = ParseGameSettings(
        "quality=banana\ncamera=2\nnonsense\nfield_centric=0\n# hi\n");
    assert(p.qualityIndex == 1 && p.cameraIndex == 2 && !p.fieldCentric);

    // Out-of-range clamps; empty file is all defaults.
    GameSettings c = ParseGameSettings("quality=99\ncamera=-3\n");
    assert(c.qualityIndex == 3 && c.cameraIndex == 0);
    GameSettings e = ParseGameSettings("");
    assert(e.qualityIndex == 1 && e.fieldCentric && e.cameraIndex == 4);
    std::cout << "settings ok\n";
    return 0;
}
"""
with tempfile.TemporaryDirectory() as tmp:
    cpp = os.path.join(tmp, "settings_test.cpp")
    exe = os.path.join(tmp, "settings_test")
    with open(cpp, "w") as f:
        f.write(settings_cpp)
    build = subprocess.run(
        ["g++", "-std=c++20", "-O0", "-Wall", "-Wextra",
         "-I", SRC, cpp, "-o", exe],
        capture_output=True, text=True)
    check("settings compile", build.returncode == 0, build.stderr[:400])
    if build.returncode == 0:
        run = subprocess.run([exe], capture_output=True, text=True)
        check("settings behavior", run.returncode == 0
              and "settings ok" in run.stdout, run.stdout + run.stderr)

# --- 2. Dry-run bundle listing (real packs, this checkout) -----------
dry = subprocess.run(
    [sys.executable, os.path.join(ROOT, "package_release.py"),
     "--game", "--dry-run"],
    capture_output=True, text=True, cwd=ROOT)
out = dry.stdout
check("dry-run lists exe", "BananaGame.exe" in out)
check("dry-run robot from cfg", "robot=Robot Comp 2" in out, out[:200])
check("dry-run field most complete", "field=Block_Field" in out)
check("dry-run referenced visual only",
      "Fields/Block_Field/visual.glb" in out
      and "visual with balls" not in out)
check("dry-run no backups/stub packs",
      ".bak" not in out and "REBUILT" not in out)
check("dry-run dlls", "onnxruntime.dll" in out)
check("dry-run generated files",
      "README.txt" in out and "banana_game_settings.txt" in out
      and "Resources/banana_sim.cfg" in out and "BUNDLE_INFO.txt" in out)
check("dry-run writes nothing", "Dry run: nothing written." in out)
# Missing required files are reported, not crashed on. Which ones are
# missing depends on the machine (Windows build / local-only Comp 2
# manifest), so assert the reporting shape, not the specific set.
check("dry-run reports problems cleanly",
      dry.returncode in (0, 1)
      and ("PROBLEM:" in out or dry.returncode == 0),
      "exit=%d" % dry.returncode)

# --- 3. Full bundle build with stand-in exe --------------------------
with tempfile.TemporaryDirectory() as tmp:
    build_dir = os.path.join(tmp, "Release")
    out_dir = os.path.join(tmp, "out")
    os.makedirs(build_dir)
    with open(os.path.join(build_dir, "BananaGame.exe"), "wb") as f:
        f.write(b"MZ stand-in exe for packaging logic test")
    with open(os.path.join(build_dir, "extra_runtime.dll"), "wb") as f:
        f.write(b"stand-in dll")
    pkg = subprocess.run(
        [sys.executable, os.path.join(ROOT, "package_release.py"),
         "--game", "--build-dir", build_dir,
         "--robot", "Reference2026", "--field", "Block_Field",
         "--out", out_dir],
        capture_output=True, text=True, cwd=ROOT)
    check("bundle build succeeds", pkg.returncode == 0,
          pkg.stdout[-600:] + pkg.stderr[:400])
    staging = os.path.join(out_dir, "BananaGame-Windows-x64")
    zip_path = staging + ".zip"
    check("bundle folder + zip exist",
          os.path.isdir(staging) and os.path.isfile(zip_path))
    if os.path.isfile(zip_path):
        with zipfile.ZipFile(zip_path) as z:
            names = set(z.namelist())
        prefix = "BananaGame-Windows-x64/"
        expected = [
            "BananaGame.exe", "extra_runtime.dll", "onnxruntime.dll",
            "README.txt", "BUNDLE_INFO.txt", "banana_game_settings.txt",
            "Resources/banana_sim.cfg",
            "Resources/Config/materials.json",
            "Resources/Config/render_profiles.json",
            "Resources/Robots/Reference2026/manifest.json",
            "Resources/Robots/Reference2026/sidecar.json",
            "Resources/Fields/Block_Field/field.json",
            "Resources/Fields/Block_Field/apriltags.json",
            "Resources/Fields/Block_Field/visual.glb",
        ]
        for rel in expected:
            check("zip has " + rel, prefix + rel in names)
        check("zip has no other packs/backups",
              not any("REBUILT" in n or ".bak" in n
                      or "visual with balls" in n
                      or "Robot Comp 2" in n for n in names))
        cfg = read(os.path.join(staging, "Resources", "banana_sim.cfg"))
        check("bundle cfg pins packs",
              "robot=Reference2026" in cfg and "field=Block_Field" in cfg,
              cfg)
        settings = read(os.path.join(staging, "banana_game_settings.txt"))
        check("bundle default settings",
              "quality=1" in settings and "field_centric=1" in settings
              and "camera=4" in settings, settings)
        readme = read(os.path.join(staging, "README.txt"))
        for needle in ("Shift (hold)", "Space (hold)", "CAMERAS:",
                       "RESTART:", "banana_game_settings.txt",
                       "driver stations"):
            check("readme mentions " + needle, needle in readme)
        info = read(os.path.join(staging, "BUNDLE_INFO.txt"))
        check("bundle info stamp",
              "Baked robot: Reference2026" in info
              and "Baked field: Block_Field" in info
              and "Source commit:" in info, info)

# --- 4. Source wiring -------------------------------------------------
app = read(os.path.join(SRC, "Game", "GameApp.cpp"))
menus = read(os.path.join(SRC, "Game", "GameMenus.cpp"))
check("exe-relative root",
      "GetModuleFileNameW" in app
      and "current_path(exeDir" in app
      and "banana_game_settings.txt" in app)
check("loading screen stages",
      "DrawLoadingScreen" in menus
      and app.count("presentLoading(") >= 4
      and "Loading field..." in app)
check("missing-asset message",
      "ShowFatalMessage" in app and "MessageBoxA" in app
      and "ExpectedBundleLayout" in app
      and "could not load its baked field pack" in app)
check("settings persist on change",
      app.count("saveSettings()") >= 3
      and "settings.qualityIndex = qualityIndex" in app
      and "settings.fieldCentric = drive.fieldCentric" in app
      and "settings.cameraIndex" in app)
check("default quality from settings",
      "int qualityIndex = settings.qualityIndex" in app)

game_dir = os.path.join(SRC, "Game")
duct = []
for root, _, files in os.walk(game_dir):
    for name in files:
        if "GAME-DUCT-TAPE" in read(os.path.join(root, name)):
            duct.append(name)
check("no duct tape in game code", not duct, ",".join(duct))

for vcxproj in ("FRCBananaSim.vcxproj", "Playground.vcxproj",
                "ProfilerViewer.vcxproj"):
    text = read(os.path.join(ROOT, "FRCBananaSim", vcxproj))
    check("no game sources in " + vcxproj,
          "Source\\Game" not in text and "Source/Game" not in text
          and "BananaGame" not in text)

# Sound/rumble are optional in the plan and skipped this phase; make
# sure nothing half-wired claims otherwise.
check("sound/rumble skipped (optional)",
      not re.search(r"PlaySound|XInputSetState|glfw.*[Rr]umble", app))

print("FAILURES: %d" % len(failures))
sys.exit(1 if failures else 0)
