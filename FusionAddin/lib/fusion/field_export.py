
"""Field Visuals export: visual.glb + detected AprilTags, no joints/mass.
Pure helpers are unit-testable outside Fusion; traversal duck-types
occurrences (name, isLightBulbOn/isVisible, transform translation)."""
import json, os, re
_TAG = re.compile(r"^(?:AprilTag|Tag)_(\d+)$")
def extract_apriltag_id(name):
    m = _TAG.match((name or "").strip())
    return int(m.group(1)) if m else None
def is_visible(occ):
    for attr in ("isLightBulbOn", "isVisible"):
        v = getattr(occ, attr, None)
        if v is not None:
            return bool(v() if callable(v) else v)
    return True
def collect_field_export(occurrences):
    """Returns (visible_names, apriltags) skipping hidden occurrences.
    No single-root/joint/mass checks: field CAD never raises E230."""
    visible, tags = [], []
    for occ in occurrences:
        if not is_visible(occ):
            continue
        name = getattr(occ, "name", "")
        visible.append(name)
        tag_id = extract_apriltag_id(name)
        if tag_id is not None:
            t = getattr(occ, "translation", (0.0, 0.0, 0.0))
            tags.append({"ID": tag_id, "pose": {"translation":
                {"x": t[0], "y": t[1], "z": t[2]},
                "rotation": {"quaternion": {"W": 1, "X": 0, "Y": 0, "Z": 0}}}})
    return visible, tags
def write_detected_apriltags(tags, output_dir):
    path = os.path.join(output_dir, "detected_apriltags.json")
    with open(path, "w") as f:
        json.dump({"tags": tags}, f, indent=2)
    return path
