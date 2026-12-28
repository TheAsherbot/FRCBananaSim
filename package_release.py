import os
import shutil
import zipfile

def package():
    repo_root = os.path.dirname(os.path.abspath(__file__))
    build_dir = os.path.join(repo_root, "build", "Release")
    exe_path = os.path.join(build_dir, "FRCBananaSim.exe")
    pdb_path = os.path.join(build_dir, "FRCBananaSim.pdb")
    resources_dir = os.path.join(repo_root, "FRCBananaSim", "Resources")
    
    if not os.path.exists(exe_path):
        print(f"Error: Executable not found at {exe_path}")
        return False

    staging_dir = os.path.join(repo_root, "build", "FRCBananaSim-Release-Windows-x64")
    if os.path.exists(staging_dir):
        shutil.rmtree(staging_dir)
    os.makedirs(staging_dir, exist_ok=True)

    # 1. Copy Executable & PDB
    shutil.copy2(exe_path, os.path.join(staging_dir, "FRCBananaSim.exe"))
    if os.path.exists(pdb_path):
        shutil.copy2(pdb_path, os.path.join(staging_dir, "FRCBananaSim.pdb"))

    match_recorder_exe = os.path.join(build_dir, "MatchRecorder.exe")
    match_recorder_pdb = os.path.join(build_dir, "MatchRecorder.pdb")
    if os.path.exists(match_recorder_exe):
        shutil.copy2(match_recorder_exe, os.path.join(staging_dir, "MatchRecorder.exe"))
        if os.path.exists(match_recorder_pdb):
            shutil.copy2(match_recorder_pdb, os.path.join(staging_dir, "MatchRecorder.pdb"))

    for extra_exe in ("Fleet.exe", "FRCBananaSimHeadless.exe"):
        extra_path = os.path.join(build_dir, extra_exe)
        if os.path.exists(extra_path):
            shutil.copy2(extra_path, os.path.join(staging_dir, extra_exe))

    # 2. Copy Resources directory (exclude heavy 500MB unused CAD .glb files by default)
    dest_resources = os.path.join(staging_dir, "Resources")
    shutil.copytree(resources_dir, dest_resources, ignore=shutil.ignore_patterns("*.glb", "*.obj"))

    # 3. Create helpful README.txt
    readme_content = """========================================================================
FRC BANANA SIMULATOR — ROBOT COMP 2 ARCADE SHOOTOUT
========================================================================

HOW TO RUN:
1. Double-click "FRCBananaSim.exe" to play!
   - Note: FRCBananaSim.exe is also 100% self-contained. You can copy or move
     FRCBananaSim.exe anywhere (even standalone) and it will run using its
     embedded robot definitions.
   - If the "Resources" folder is next to the executable, it will load the
     customizable files from disk.

GAME CONTROLS:
- W / A / S / D or Arrow Keys : Drive & Strafe swerve chassis
- Q / E                      : Rotate / Yaw robot left and right
- Space / Left Shift         : Deploy Intake & Run intake rollers (Collect Cargo Balls)
- F / RMB / V                : Run Feeder Funnel (Index balls upward toward shooter)
- LMB / C                    : Spin Flywheel & Fire Cargo Balls into the Alliance Goal
- Z                          : Stride / Sprint Boost
- Tab                        : Toggle Free-Fly vs Orbit Camera
- Esc                        : Pause Game
- R                          : Reset Field (available in Free Practice or Menus)

========================================================================
"""
    with open(os.path.join(staging_dir, "README.txt"), "w", encoding="utf-8") as f:
        f.write(readme_content)

    # 4. Create ZIP archive
    zip_path = os.path.join(repo_root, "build", "FRCBananaSim-Release-Windows-x64.zip")
    if os.path.exists(zip_path):
        os.remove(zip_path)

    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as zipf:
        for root, dirs, files in os.walk(staging_dir):
            for file in files:
                abs_file = os.path.join(root, file)
                rel_file = os.path.relpath(abs_file, staging_dir)
                zipf.write(abs_file, os.path.join("FRCBananaSim", rel_file))

    zip_size_mb = os.path.getsize(zip_path) / (1024 * 1024)
    print(f"Successfully packaged release bundle: {zip_path} ({zip_size_mb:.2f} MB)")
    return True

def package_engine():
    repo_root = os.path.dirname(os.path.abspath(__file__))
    build_dir = os.path.join(repo_root, "build", "Release")
    dll_path = os.path.join(build_dir, "FRCBananaEngine.dll")
    lib_path = os.path.join(build_dir, "FRCBananaEngine.lib")
    pdb_path = os.path.join(build_dir, "FRCBananaEngine.pdb")
    headers_dir = os.path.join(repo_root, "FRCBananaSim", "Source")

    if not os.path.exists(dll_path) or not os.path.exists(lib_path):
        print(f"Error: FRCBananaEngine.dll or FRCBananaEngine.lib not found at {build_dir}")
        return False

    staging_dir = os.path.join(repo_root, "build", "FRCBananaEngine-SDK-Release-Windows-x64")
    if os.path.exists(staging_dir):
        shutil.rmtree(staging_dir)
    os.makedirs(staging_dir, exist_ok=True)

    # 1. bin/ directory (DLL + PDB)
    bin_dir = os.path.join(staging_dir, "bin")
    os.makedirs(bin_dir, exist_ok=True)
    shutil.copy2(dll_path, os.path.join(bin_dir, "FRCBananaEngine.dll"))
    if os.path.exists(pdb_path):
        shutil.copy2(pdb_path, os.path.join(bin_dir, "FRCBananaEngine.pdb"))

    # 2. lib/ directory (import library .lib)
    lib_dir = os.path.join(staging_dir, "lib")
    os.makedirs(lib_dir, exist_ok=True)
    shutil.copy2(lib_path, os.path.join(lib_dir, "FRCBananaEngine.lib"))

    # 3. include/ directory (C++ header files)
    include_dir = os.path.join(staging_dir, "include")
    shutil.copytree(headers_dir, include_dir, ignore=shutil.ignore_patterns("*.cpp", "*.c"))

    # 4. Engine README
    readme_content = """========================================================================
FRC BANANA SIMULATOR — ENGINE SDK (DLL & LIB)
========================================================================

CONTENTS:
- bin/
    - FRCBananaEngine.dll : Shared runtime library for Windows x64.
    - FRCBananaEngine.pdb : Debug symbols.
- lib/
    - FRCBananaEngine.lib : Import library for linking with MSVC / C++ compilers.
- include/
    - Engine header files (Core, Physics, Robot, Actuation, Interaction, Renderer, etc.)

USAGE:
1. Add "include/" to your project's include directories.
2. Add "lib/" to your linker search directories and link against "FRCBananaEngine.lib".
3. Place "FRCBananaEngine.dll" alongside your application executable.

========================================================================
"""
    with open(os.path.join(staging_dir, "README.txt"), "w", encoding="utf-8") as f:
        f.write(readme_content)

    # 5. Create ZIP archive
    zip_path = os.path.join(repo_root, "build", "FRCBananaEngine-SDK-Release-Windows-x64.zip")
    if os.path.exists(zip_path):
        os.remove(zip_path)

    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as zipf:
        for root, dirs, files in os.walk(staging_dir):
            for file in files:
                abs_file = os.path.join(root, file)
                rel_file = os.path.relpath(abs_file, staging_dir)
                zipf.write(abs_file, os.path.join("FRCBananaEngine-SDK", rel_file))

    zip_size_mb = os.path.getsize(zip_path) / (1024 * 1024)
    print(f"Successfully packaged engine SDK bundle: {zip_path} ({zip_size_mb:.2f} MB)")
    return True

# ----------------------------------------------------------------------
# Game bundle (Game branch Phase 5): BananaGame.exe + baked field/robot
# packs + DLLs in one folder/zip. No installer, no first-run setup;
# the game resolves Resources/ and its settings file relative to the
# exe, so the unzipped folder plays from anywhere.
#
#   python package_release.py --game [--dry-run]
#       [--build-dir DIR] [--robot NAME] [--field NAME] [--out DIR]
#
# Robot/field default to banana_sim.cfg (robot=/field=), then to the
# single complete robot / most complete field pack -- the same choice
# the game itself makes (FieldPackSelect.h scoring mirrored below).
# The baked packs are copied as-is from the working tree (the Comp 2
# manifest/visuals are local-only, so packaging runs on the machine
# that has them); sidecar.json/field.json are never edited here.
# ----------------------------------------------------------------------

GAME_BUNDLE_NAME = "BananaGame-Windows-x64"
_GAME_EXCLUDE_SUFFIXES = (".bak", ".tmp", ".pdb", ".ilk")


def _game_read_cfg(path):
    values = {}
    try:
        with open(path, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if "=" in line and not line.startswith("#"):
                    key, _, value = line.partition("=")
                    values[key.strip()] = value.strip().strip("\"'")
    except OSError:
        pass
    return values


def _game_field_score(pack_dir):
    """Mirror of FieldPackSelect.h completeness scoring."""
    import json
    try:
        with open(os.path.join(pack_dir, "field.json"),
                  encoding="utf-8") as f:
            manifest = json.load(f)
    except (OSError, ValueError):
        return -1, {}
    score = len(manifest.get("colliders", []))
    score += 10 * len(manifest.get("pieceSpawners", []))
    score += 10 * len(manifest.get("spawnGrids", []))
    score += 5 * len(manifest.get("scoringZones", []))
    score += 2 * len(manifest.get("matchTiming", {}).get("segments", []))
    visual = manifest.get("visualGlb", "")
    if visual and os.path.isfile(os.path.join(pack_dir, visual)):
        score += 25
    if os.path.isfile(os.path.join(pack_dir, "apriltags.json")):
        score += 10
    return score, manifest


def _game_select_pack(resources_dir, kind, override, cfg_value):
    """kind is 'Robots' or 'Fields'. Returns (name, dir, problems)."""
    root = os.path.join(resources_dir, kind)
    problems = []
    names = []
    if os.path.isdir(root):
        names = sorted(d for d in os.listdir(root)
                       if os.path.isdir(os.path.join(root, d)))
    wanted = override or cfg_value
    if wanted:
        if wanted in names:
            return wanted, os.path.join(root, wanted), problems
        problems.append(f"{kind[:-1]} pack not found: {wanted} "
                        f"(under {root}; have: {', '.join(names) or 'none'})")
        return wanted, os.path.join(root, wanted), problems
    if kind == "Robots":
        complete = [n for n in names
                    if os.path.isfile(os.path.join(root, n, "manifest.json"))
                    and os.path.isfile(os.path.join(root, n, "sidecar.json"))]
        if len(complete) == 1:
            return complete[0], os.path.join(root, complete[0]), problems
        problems.append(
            "No robot selected and not exactly one complete robot under "
            f"{root} (complete: {', '.join(complete) or 'none'}); "
            "pass --robot NAME or set robot= in banana_sim.cfg")
        return "", root, problems
    scored = [(name, _game_field_score(os.path.join(root, name))[0])
              for name in names]
    scored = [(n, s) for n, s in scored if s >= 0]
    if not scored:
        problems.append(f"No field pack with a readable field.json under {root}")
        return "", root, problems
    best = max(scored, key=lambda item: item[1])[0]
    return best, os.path.join(root, best), problems


def _game_bundle_plan(repo_root, build_dir, robot_override, field_override):
    """Returns (entries, problems, info). Each entry is a dict with
    dest (bundle-relative path), src (source path or None), text
    (generated content or None), and required (bool)."""
    import json
    resources_dir = os.path.join(repo_root, "FRCBananaSim", "Resources")
    cfg = _game_read_cfg(os.path.join(resources_dir, "banana_sim.cfg"))
    entries = []
    problems = []

    def add(dest, src=None, text=None, required=True):
        entries.append({"dest": dest, "src": src, "text": text,
                        "required": required})
        if src is not None and not os.path.isfile(src):
            problems.append(f"Missing {'required' if required else 'optional'}"
                            f" file: {src} (bundle path: {dest})")

    # Executable + the DLLs that sit next to it after the build
    # (onnxruntime.dll is delay-loaded by the vision library; the
    # game links it through FRCBananaNT4). Static CRT (/MT), so no
    # VC++ redistributable is needed.
    exe_path = os.path.join(build_dir, "BananaGame.exe")
    add("BananaGame.exe", src=exe_path)
    dll_names = set()
    if os.path.isdir(build_dir):
        for name in sorted(os.listdir(build_dir)):
            if name.lower().endswith(".dll"):
                dll_names.add(name)
                add(name, src=os.path.join(build_dir, name))
    onnx_dir = os.path.join(repo_root, "External", "onnxruntime", "lib")
    if os.path.isdir(onnx_dir):
        for name in sorted(os.listdir(onnx_dir)):
            if name.lower().startswith("onnxruntime") \
                    and name.lower().endswith(".dll") \
                    and name not in dll_names:
                add(name, src=os.path.join(onnx_dir, name))

    robot_name, robot_dir, robot_problems = _game_select_pack(
        resources_dir, "Robots", robot_override, cfg.get("robot", ""))
    field_name, field_dir, field_problems = _game_select_pack(
        resources_dir, "Fields", field_override, cfg.get("field", ""))
    problems.extend(robot_problems)
    problems.extend(field_problems)

    # Baked robot pack: the whole robot directory as-is (manifest,
    # sidecar, Meshes/*.glb, materials/calibrated files), minus
    # editor backups and debug symbols.
    if robot_name:
        for required_file in ("manifest.json", "sidecar.json"):
            add(os.path.join("Resources", "Robots", robot_name,
                             required_file),
                src=os.path.join(robot_dir, required_file))
        if os.path.isdir(robot_dir):
            for root, dirs, files in os.walk(robot_dir):
                dirs[:] = [d for d in dirs if d != "__pycache__"]
                for name in sorted(files):
                    if name in ("manifest.json", "sidecar.json"):
                        continue
                    if ".bak" in name or name.lower().endswith(
                            _GAME_EXCLUDE_SUFFIXES):
                        continue
                    src = os.path.join(root, name)
                    rel = os.path.relpath(src, robot_dir)
                    add(os.path.join("Resources", "Robots", robot_name, rel),
                        src=src)

    # Baked field pack: field.json plus only the files it references
    # (AprilTag layout + visual GLB), not every stray export/backup
    # sitting in the pack directory.
    field_manifest = {}
    if field_name:
        add(os.path.join("Resources", "Fields", field_name, "field.json"),
            src=os.path.join(field_dir, "field.json"))
        _, field_manifest = _game_field_score(field_dir)
        layout = field_manifest.get("aprilTagLayout") or "apriltags.json"
        add(os.path.join("Resources", "Fields", field_name, layout),
            src=os.path.join(field_dir, layout), required=False)
        visual = field_manifest.get("visualGlb", "")
        if visual:
            add(os.path.join("Resources", "Fields", field_name, visual),
                src=os.path.join(field_dir, visual))
        fallback = field_manifest.get("fallbackStaticManifest", "")
        if fallback:
            add(os.path.join("Resources", "Fields", field_name, fallback),
                src=os.path.join(field_dir, fallback), required=False)

    # Shared config the game reads at startup: materials fallback and
    # the render profile (keeps e.g. renderRobotGlbMeshes as tuned).
    for name in ("materials.json", "render_profiles.json"):
        add(os.path.join("Resources", "Config", name),
            src=os.path.join(resources_dir, "Config", name),
            required=False)

    # Generated bundle files. banana_sim.cfg pins the baked packs so
    # discovery is deterministic; settings ship at the first-run
    # defaults and are rewritten by the game next to the exe.
    add(os.path.join("Resources", "banana_sim.cfg"),
        text=f"robot={robot_name}\nfield={field_name}\n")
    add("banana_game_settings.txt",
        text="# BananaGame settings (saved next to BananaGame.exe)\n"
             "# quality: 0=Low 1=Medium 2=High 3=Ultra\n"
             "quality=1\nfield_centric=1\ncamera=4\n")
    add("README.txt", text=_game_readme(robot_name, field_name))

    info = {"robot": robot_name, "field": field_name,
            "build_dir": build_dir, "exe_path": exe_path}
    return entries, problems, info


def _game_readme(robot_name, field_name):
    return f"""========================================================================
BANANAGAME — FRC BANANA SIM SHOWCASE
========================================================================

HOW TO PLAY:
1. Unzip the whole folder anywhere (Desktop, Downloads, USB stick).
2. Double-click BananaGame.exe. No install, no setup.
3. Pick Play. You are Blue alliance, solo match against the clock:
   auto, teleop shifts (watch the hub lights), endgame, final score.

Baked into this bundle: robot "{robot_name}", field "{field_name}".
Keep BananaGame.exe and the Resources folder together — the game
loads its field/robot from Resources next to the exe. If something
is missing it tells you exactly which file, instead of crashing.

CONTROLS (keyboard):
- W / A / S / D     Drive (field-centric by default)
- Arrow keys        Rotate
- Shift (hold)      Intake
- Space (hold)      Auto-aim + shoot (turret/hood/flywheel solve
                    themselves, including shoot-on-the-move)
- E (hold)          Lift intake
- F                 Human player feeds a ball from the outpost
                    (also feeds on its own during teleop)
- C                 Toggle field-centric / robot-centric drive
- 1-5               Camera (see below)
- V                 Next camera
- R                 Restart match
- Esc               Pause (resume / restart / controls / quality)
- Enter             Confirm menu choice
- F3                Debug overlay

CONTROLS (controller):
- Left stick drive, right stick rotate
- LT intake, RT or A shoot, B lift intake, X feed ball
- Y drive frame, LB/RB camera, Start pause, Back restart

CAMERAS:
- 1 / 2 / 3   Blue driver stations 1, 2, 3
- 4           Follow robot, facing red-to-blue
- 5           Follow robot, facing blue-to-red (default)

RESTART:
- R any time during a match, or Esc -> Restart Match.
- After the buzzer, Play Again starts a fresh match.

SETTINGS:
- Quality (Low/Medium/High/Ultra), drive frame, and camera are
  saved in banana_game_settings.txt next to BananaGame.exe and
  restored next launch. Default quality is Medium, chosen to hold
  60 FPS on a typical gaming PC; raise it in Esc -> Quality if
  your PC has headroom.
- Nothing is written outside this folder.

========================================================================
"""


def _game_bundle_info(repo_root, info, entries):
    import datetime
    import subprocess
    commit = "unknown"
    try:
        commit = subprocess.run(
            ["git", "-C", repo_root, "rev-parse", "--short", "HEAD"],
            capture_output=True, text=True, timeout=10).stdout.strip() \
            or "unknown"
        dirty = subprocess.run(
            ["git", "-C", repo_root, "status", "--porcelain"],
            capture_output=True, text=True, timeout=10).stdout.strip()
        if dirty:
            commit += " (dirty working tree)"
    except (OSError, subprocess.SubprocessError):
        pass
    total = 0
    for entry in entries:
        if entry["text"] is not None:
            total += len(entry["text"].encode("utf-8"))
        elif entry["src"] and os.path.isfile(entry["src"]):
            total += os.path.getsize(entry["src"])
    packaged = datetime.datetime.now(
        datetime.timezone.utc).strftime("%Y-%m-%d %H:%M UTC")
    return ("BananaGame bundle\n"
            f"Packaged: {packaged}\n"
            f"Source commit: {commit}\n"
            f"Baked robot: {info['robot']}\n"
            f"Baked field: {info['field']}\n"
            f"Files: {len(entries) + 1}\n"
            f"Total size: {total / (1024 * 1024):.1f} MB\n")


def package_game(dry_run=False, build_dir=None, robot=None, field=None,
                 out_dir=None):
    repo_root = os.path.dirname(os.path.abspath(__file__))
    if build_dir is None:
        # First build output that actually contains BananaGame.exe.
        for candidate in ("build/Release", "build_rel/Release",
                          "x64/Release", "build_test/Release"):
            path = os.path.join(repo_root, candidate)
            if os.path.isfile(os.path.join(path, "BananaGame.exe")):
                build_dir = path
                break
        else:
            build_dir = os.path.join(repo_root, "build", "Release")
    elif not os.path.isabs(build_dir):
        build_dir = os.path.join(repo_root, build_dir)
    if out_dir is None:
        out_dir = os.path.join(repo_root, "build")
    elif not os.path.isabs(out_dir):
        out_dir = os.path.join(repo_root, out_dir)

    entries, problems, info = _game_bundle_plan(
        repo_root, build_dir, robot, field)
    entries.append({"dest": "BUNDLE_INFO.txt", "src": None,
                    "text": _game_bundle_info(repo_root, info, entries),
                    "required": True})
    required_problems = [p for p in problems
                         if not p.startswith("Missing optional")]

    print(f"BananaGame bundle plan (robot={info['robot'] or '?'} "
          f"field={info['field'] or '?'} exe={info['exe_path']})")
    total = 0
    for entry in sorted(entries, key=lambda e: e["dest"]):
        if entry["text"] is not None:
            size = len(entry["text"].encode("utf-8"))
            note = "generated"
        elif entry["src"] and os.path.isfile(entry["src"]):
            size = os.path.getsize(entry["src"])
            note = entry["src"]
        else:
            size = 0
            note = "MISSING" + ("" if entry["required"] else " (optional)")
        total += size
        print(f"  {entry['dest']}  ({size / (1024 * 1024):.2f} MB)  {note}")
    print(f"  TOTAL {len(entries)} files, {total / (1024 * 1024):.1f} MB")
    for problem in problems:
        print(f"  PROBLEM: {problem}")

    if dry_run:
        print("Dry run: nothing written.")
        return not required_problems
    if required_problems:
        print("Error: bundle is incomplete; fix the problems above "
              "(build BananaGame in Release first, and package on the "
              "machine that has the baked robot/field packs).")
        return False

    staging_dir = os.path.join(out_dir, GAME_BUNDLE_NAME)
    # Guard the recursive delete: only ever remove our own staging
    # folder, never an arbitrary --out target.
    if os.path.basename(os.path.normpath(staging_dir)) != GAME_BUNDLE_NAME \
            or os.path.normpath(staging_dir) == os.path.normpath(repo_root):
        print(f"Error: refusing to stage into {staging_dir}")
        return False
    if os.path.exists(staging_dir):
        shutil.rmtree(staging_dir)
    for entry in entries:
        dest = os.path.join(staging_dir, entry["dest"])
        os.makedirs(os.path.dirname(dest), exist_ok=True)
        if entry["text"] is not None:
            with open(dest, "w", encoding="utf-8", newline="\n") as f:
                f.write(entry["text"])
        elif entry["src"] and os.path.isfile(entry["src"]):
            shutil.copy2(entry["src"], dest)
        # Missing optional files are simply left out.

    zip_path = os.path.join(out_dir, GAME_BUNDLE_NAME + ".zip")
    if os.path.exists(zip_path):
        os.remove(zip_path)
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as zipf:
        for root, dirs, files in os.walk(staging_dir):
            for name in files:
                abs_file = os.path.join(root, name)
                rel_file = os.path.relpath(abs_file, staging_dir)
                zipf.write(abs_file,
                           os.path.join(GAME_BUNDLE_NAME, rel_file))
    zip_size_mb = os.path.getsize(zip_path) / (1024 * 1024)
    print(f"Successfully packaged game bundle: {zip_path} "
          f"({zip_size_mb:.2f} MB)")
    print(f"Unzipped folder: {staging_dir}")
    return True


if __name__ == "__main__":
    import sys
    if "--game" in sys.argv:
        args = sys.argv[1:]
        options = {"dry_run": "--dry-run" in args}
        for flag, key in (("--build-dir", "build_dir"),
                          ("--robot", "robot"),
                          ("--field", "field"),
                          ("--out", "out_dir")):
            for i, arg in enumerate(args):
                if arg == flag and i + 1 < len(args):
                    options[key] = args[i + 1]
                elif arg.startswith(flag + "="):
                    options[key] = arg[len(flag) + 1:]
        sys.exit(0 if package_game(**options) else 1)
    elif "--engine" in sys.argv:
        package_engine()
    elif "--all" in sys.argv:
        package()
        package_engine()
    else:
        package()
        package_engine()
