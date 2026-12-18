#!/usr/bin/env python3
"""Every BANANASIM-2027-ALPHA marker in source must be listed in the tracker,
and the tracker must have no stale entries. Run from repo root."""
import pathlib, re, sys
root = pathlib.Path(__file__).resolve().parent.parent
marker_re = re.compile(r"Bananas?im-2027-ALPHA|BANANASIM-2027-ALPHA")
src = []
for base in ["FRCBananaSim/Resources/RobotIntegration", "FRCBananaSim/Source"]:
    for p in (root / base).rglob("*"):
        if p.suffix in (".h", ".cpp", ".java") and p.is_file():
            for i, line in enumerate(p.read_text(errors="ignore").splitlines(), 1):
                if "BANANASIM-2027-ALPHA:" in line:
                    src.append((str(p.relative_to(root)), i, line.split("BANANASIM-2027-ALPHA:", 1)[1].strip()))
tracker = (root / "Docs/2027AlphaCompatibility.md").read_text(errors="ignore")
missing = [f"{f}:{i} {t}" for f, i, t in src if pathlib.Path(f).name not in tracker or t[:40] not in tracker]
# stale: tracker rows naming a file:line that no longer has a marker
live = {(pathlib.Path(f).name, i) for f, i, _ in src}
stale = []
for m in re.finditer(r"([A-Za-z0-9_]+\.(?:h|cpp|java)):(\d+)", tracker):
    if (m.group(1), int(m.group(2))) not in live:
        stale.append(m.group(0))
print(f"alpha markers: {len(src)} in source, missing={len(missing)}, stale={len(stale)}")
for x in missing: print("MISSING", x)
for x in stale: print("STALE", x)
sys.exit(1 if missing or stale else 0)
