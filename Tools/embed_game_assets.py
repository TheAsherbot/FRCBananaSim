#!/usr/bin/env python3
"""Generate banana_game_assets.rc embedding the baked game packs into BananaGame.exe."""
import argparse
import json
import os
import sys

_EXCLUDE_SUFFIXES = (".bak", ".tmp", ".pdb", ".ilk")
_EXCLUDE_DIRS = ("__pycache__", "calibration_runs", "Meshes", "backups")


def _read_cfg(path):
    values = {}
    try:
        with open(path, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if "=" in line and not line.startswith("#"):
                    k, _, v = line.partition("=")
                    values[k.strip()] = v.strip().strip("\"'")
    except OSError:
        pass
    return values


def _field_score(pack_dir):
    try:
        with open(os.path.join(pack_dir, "field.json"), encoding="utf-8") as f:
            m = json.load(f)
    except (OSError, ValueError):
        return -1, {}
    score = (len(m.get("colliders", []))
             + 10 * len(m.get("pieceSpawners", []))
             + 10 * len(m.get("spawnGrids", []))
             + 5 * len(m.get("scoringZones", [])))
    return score, m


def _select_pack(resources_dir, kind, cfg_value):
    root = os.path.join(resources_dir, kind)
    problems = []
    names = []
    if os.path.isdir(root):
        names = sorted(d for d in os.listdir(root)
                       if os.path.isdir(os.path.join(root, d)))
    if cfg_value:
        if cfg_value in names:
            return cfg_value, os.path.join(root, cfg_value), problems
        problems.append(f"{kind[:-1]} pack not found: {cfg_value}")
        return "", root, problems
    if kind == "Fields":
        scored = [(n, _field_score(os.path.join(root, n))[0]) for n in names]
        scored = [(n, s) for n, s in scored if s >= 0]
        if scored:
            best = max(scored, key=lambda x: x[1])[0]
            return best, os.path.join(root, best), problems
    elif names:
        for n in names:
            d = os.path.join(root, n)
            if os.path.isfile(os.path.join(d, "manifest.json")) and os.path.isfile(os.path.join(d, "sidecar.json")):
                return n, d, problems
    problems.append(f"No valid {kind[:-1]} pack found under {root}")
    return "", root, problems


def collect(repo_root):
    resources = os.path.join(repo_root, "FRCBananaSim", "Resources")
    cfg = _read_cfg(os.path.join(resources, "banana_sim.cfg"))
    robot, robot_dir, robot_problems = _select_pack(resources, "Robots", cfg.get("robot", ""))
    field, field_dir, field_problems = _select_pack(resources, "Fields", cfg.get("field", ""))
    problems = robot_problems + field_problems
    files = []

    def add(rel, src=None, text=None, required=True):
        files.append((rel.replace(os.sep, "/"), src, text))
        if required and src is not None and not os.path.isfile(src):
            problems.append(f"Missing required game asset: {src}")

    if robot:
        for req in ("manifest.json", "sidecar.json"):
            add(f"Resources/Robots/{robot}/{req}", os.path.join(robot_dir, req))
        if os.path.isdir(robot_dir):
            for root, dirs, names in os.walk(robot_dir):
                dirs[:] = [d for d in sorted(dirs) if d not in _EXCLUDE_DIRS]
                for name in sorted(names):
                    if name in ("manifest.json", "sidecar.json"):
                        continue
                    if ".bak" in name or name.lower().endswith(_EXCLUDE_SUFFIXES):
                        continue
                    src = os.path.join(root, name)
                    rel = os.path.relpath(src, robot_dir)
                    add(f"Resources/Robots/{robot}/{rel}", src)

    if field:
        add(f"Resources/Fields/{field}/field.json", os.path.join(field_dir, "field.json"))
        _, manifest = _field_score(field_dir)
        layout = manifest.get("aprilTagLayout") or "apriltags.json"
        add(f"Resources/Fields/{field}/{layout}", os.path.join(field_dir, layout), required=False)
        if manifest.get("visualGlb"):
            add(f"Resources/Fields/{field}/{manifest['visualGlb']}", os.path.join(field_dir, manifest["visualGlb"]))
        if manifest.get("fallbackStaticManifest"):
            add(f"Resources/Fields/{field}/{manifest['fallbackStaticManifest']}",
                os.path.join(field_dir, manifest["fallbackStaticManifest"]), required=False)

    for name in ("materials.json", "render_profiles.json"):
        add(f"Resources/Config/{name}", os.path.join(resources, "Config", name), required=False)
    add("Resources/banana_sim.cfg", text=f"robot={robot}\nfield={field}\n")

    files = [f for f in files if f[2] is not None or os.path.isfile(f[1])]
    return files, problems, robot, field


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo-root", required=True)
    ap.add_argument("--out-dir", required=True)
    args = ap.parse_args()
    files, problems, robot, field = collect(args.repo_root)
    if problems:
        for p in problems:
            print(f"embed_game_assets: ERROR: {p}", file=sys.stderr)
        return 1
    os.makedirs(args.out_dir, exist_ok=True)
    index_lines = []
    rc_lines = [
        "// Generated by Tools/embed_game_assets.py - do not edit.",
        f"// robot={robot} field={field}",
    ]
    for i, (rel, src, text) in enumerate(files):
        rid = 1000 + i
        if text is not None:
            src = os.path.join(args.out_dir, f"embedded_{rid}.txt")
            with open(src, "w", encoding="utf-8") as f:
                f.write(text)
        size = os.path.getsize(src)
        index_lines.append(f"{rid}\t{rel}\t{size}")
        rc_path = os.path.abspath(src).replace("\\", "\\\\")
        rc_lines.append(f'{rid} RCDATA "{rc_path}"')
    index_path = os.path.join(args.out_dir, "banana_game_assets.index")
    with open(index_path, "w", encoding="utf-8") as f:
        f.write("\n".join(index_lines) + "\n")
    rc_lines.insert(2, '999 RCDATA "{}"'.format(os.path.abspath(index_path).replace("\\", "\\\\")))
    rc_path = os.path.join(args.out_dir, "banana_game_assets.rc")
    with open(rc_path, "w", encoding="utf-8") as f:
        f.write("\n".join(rc_lines) + "\n")
    total = sum(os.path.getsize(s) for _, s, _ in files if s)
    print(f"embed_game_assets: {len(files)} files, {total / 1e6:.1f} MB embedded (robot={robot}, field={field})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
