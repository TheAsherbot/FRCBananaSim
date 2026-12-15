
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

def _bbox_m(occ, frame_conv=None):
    """Occurrence bounding box in WPILib NWU meters, or None.
    Fusion BoundingBox3D is in cm; frame_conv converts Fusion->NWU.
    Duck-typed synthetic occurrences may provide boundingBoxM directly."""
    direct = getattr(occ, "boundingBoxM", None)
    if direct:
        return {"min": list(direct["min"]), "max": list(direct["max"])}
    bb = getattr(occ, "boundingBox", None)
    if bb is None:
        return None
    mn, mx = bb.minPoint, bb.maxPoint
    corners = []
    for x in (mn.x, mx.x):
        for y in (mn.y, mx.y):
            for z in (mn.z, mx.z):
                p = (x, y, z)
                corners.append(frame_conv.fusion_to_nwu_point(p) if frame_conv
                               else tuple(v * 0.01 for v in p))
    return {"min": [min(c[i] for c in corners) for i in range(3)],
            "max": [max(c[i] for c in corners) for i in range(3)]}

def build_field_import(occurrences, season_name="Imported Field", frame_conv=None):
    """The automatic-setup file FieldBuilder imports in one click."""
    occs, tags = [], []
    for occ in occurrences:
        if not is_visible(occ):
            continue
        name = getattr(occ, "name", "")
        tag_id = extract_apriltag_id(name)
        if tag_id is not None:
            t = getattr(occ, "translation", (0.0, 0.0, 0.0))
            tags.append({"ID": tag_id, "pose": {"translation":
                {"x": t[0], "y": t[1], "z": t[2]},
                "rotation": {"quaternion": {"W": 1, "X": 0, "Y": 0, "Z": 0}}}})
            continue
        entry = {"name": name, "visible": True}
        bb = _bbox_m(occ, frame_conv)
        if bb:
            entry["boundingBoxM"] = bb
        occs.append(entry)
    return {"schemaVersion": "1.0.0", "seasonName": season_name,
            "units": "m", "coordinateFrame": "WPILibBlueOriginNWU",
            "occurrences": occs, "apriltags": tags}

def write_field_import(occurrences, output_dir, season_name="Imported Field", frame_conv=None):
    data = build_field_import(occurrences, season_name, frame_conv)
    os.makedirs(output_dir, exist_ok=True)
    path = os.path.join(output_dir, "field_import.json")
    with open(path, "w") as f:
        json.dump(data, f, indent=2)
    if data["apriltags"]:
        write_detected_apriltags(data["apriltags"], output_dir)
    return path

def export_field(design, output_dir, season_name, frame_conv=None):
    """Field mode entry: occurrences -> field_import.json (+ tags).
    visual.glb tessellation reuses the robot mesh writer when bodies are
    available; the import file is what makes setup automatic."""
    occs = list(design.rootComponent.allOccurrences)
    return write_field_import(occs, output_dir, season_name, frame_conv)
