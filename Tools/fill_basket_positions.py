#!/usr/bin/env python3
"""Compute Fill Basket ball positions from a robot sidecar's net geometry.

The fill volume is the space under the BASKET span only: the
station-to-station span with the largest horizontal footprint.
Other spans (e.g. the slope down to the intake) are throat, not
storage, and contribute no candidates -- live, slope candidates
landed beyond/outside the intake with no support (Asher screenshot
2026-12-15). The basket span contributes hex-packed candidate rows
(rows along the span at pitch spacing*sqrt(3)/2 with alternate rows
offset half a spacing across). A candidate fits at a layer if its
top is below the net surface height at that row position
(interpolated between station heights, minus sag, thickness/2 and
clearance) and its bottom is above the floor. Layers are heights
stacked down from just under the basket span top; filling is bottom
layer first.

Frames: sidecar anchor points are link-local NWU (x front, y left,
z up). Engine frame is (x = NWU y, y = NWU z, z = NWU x). Anchors on
base_link are exact at rest pose. Anchors on other links (e.g. the
intake station on side_plates) are used AS-IS here because the link
rest pose lives in the robot manifest, which this script does not
read; they only affect which span is largest, since candidates come
from the basket span alone. The runtime Fill Basket uses true world
anchor positions, so live capacity can differ if live basket-span
geometry differs.

Usage: fill_basket_positions.py [sidecar.json] [ball_diameter_m] [count]
"""
import json
import math
import sys
from collections import Counter

SIDECAR = sys.argv[1] if len(sys.argv) > 1 else (
    "FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json")
DIAMETER = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0 * 0.0254
COUNT = int(sys.argv[3]) if len(sys.argv) > 3 else 24
CLEARANCE = 0.003  # m between ball surface and net / span edges


def nwu_to_engine(p):
    return (p[1], p[2], p[0])  # x=left, y=up, z=front


def main():
    sidecar = json.load(open(SIDECAR))
    nets = [n for n in sidecar.get("nets", []) if n.get("enabled", True)]
    if not nets:
        raise SystemExit("no enabled net in sidecar")
    net = nets[0]
    stations = net["stations"]
    thickness = net.get("thickness_m", 0.01)
    sag = net.get("sag_m", 0.0)
    radius = DIAMETER / 2.0
    spacing = DIAMETER + 0.002
    inset = radius + CLEARANCE
    row_pitch = spacing * math.sqrt(3.0) / 2.0

    # Station edges in engine frame (rest pose; non-base_link anchors
    # as-is, see module docstring).
    edges = []
    for st in stations:
        for side in ("left", "right"):
            link = st[side]["link"]
            if link != "base_link":
                print(f"note: station {st['name']} {side} anchor on {link} "
                      "(local point used as-is; rest pose unknown here, "
                      "runtime uses true world position)")
        edges.append((nwu_to_engine(st["left"]["point_m"]),
                      nwu_to_engine(st["right"]["point_m"])))
    centers = [tuple((a + b) / 2 for a, b in zip(l, r)) for l, r in edges]
    widths = [math.hypot(l[0] - r[0], l[2] - r[2]) for l, r in edges]

    # Largest-footprint span is the basket proper; it is the ONLY
    # span that contributes candidates.
    spans = []
    for i in range(len(edges) - 1):
        c0, c1 = centers[i], centers[i + 1]
        length = math.hypot(c1[0] - c0[0], c1[2] - c0[2])
        width = min(widths[i], widths[i + 1])
        spans.append((i, length, width))
        print(f"span {stations[i]['name']}->{stations[i+1]['name']}: "
              f"length={length:.4f} m width={width:.4f} m "
              f"heights {c0[1]:.4f}->{c1[1]:.4f} m")
    basket_span = max(spans, key=lambda s: s[1] * s[2])[0]

    # Global layer center heights anchored to the BASKET span top
    # (not the highest station: live, the intake station sits higher
    # and anchoring there shifted layers up, capacity 26 -> 19).
    basket_top_y = max(centers[basket_span][1],
                       centers[basket_span + 1][1])
    top_center_y = basket_top_y - thickness / 2.0 - CLEARANCE - radius
    layer_ys = []
    y = top_center_y
    while y - radius >= -1e-9:
        layer_ys.append(y)
        y -= spacing
    layer_ys.reverse()  # bottom layer first
    print(f"ball d={DIAMETER:.4f} spacing={spacing:.4f} "
          f"row_pitch={row_pitch:.4f} layers(bottom-first)="
          f"{[round(v, 4) for v in layer_ys]}")

    candidates = []  # (layer_idx, span, x, y, z, surf_y)
    for i, length, width in spans:
        if i != basket_span:
            continue  # slope/throat spans are not storage
        if length < DIAMETER + 2 * CLEARANCE or \
                width < DIAMETER + 2 * CLEARANCE:
            print(f"  span {stations[i]['name']}->{stations[i+1]['name']} "
                  "too small for a ball row, skipped")
            continue
        c0, c1 = centers[i], centers[i + 1]
        ux, uz = (c1[0] - c0[0]) / length, (c1[2] - c0[2]) / length
        vx, vz = -uz, ux
        center_x, center_z = (c0[0] + c1[0]) / 2, (c0[2] + c1[2]) / 2
        max_cols = max(1, int((width - 2 * inset) // spacing) + 1)
        row_offsets = []
        along = -length / 2.0 + inset
        while along <= length / 2.0 - inset + 1e-9:
            row_offsets.append(along)
            along += row_pitch
        for layer_idx, y in enumerate(layer_ys):
            for row, along in enumerate(row_offsets):
                t = 0.5 + along / length
                surface_y = (c0[1] + (c1[1] - c0[1]) * t
                             - sag * 4.0 * t * (1.0 - t))
                if y + radius > surface_y - thickness / 2.0 - CLEARANCE + 1e-9:
                    continue  # ball would poke through the net here
                cols = max_cols if row % 2 == 0 else max(1, max_cols - 1)
                for col in range(cols):
                    across = (col - (cols - 1) / 2) * spacing
                    x = center_x + ux * along + vx * across
                    z = center_z + uz * along + vz * across
                    candidates.append((layer_idx, i, x, y, z,
                                       surface_y))

    # Accept bottom layer first; dedupe candidates closer than one
    # spacing to an accepted ball.
    candidates.sort(key=lambda c: (c[0], c[1]))
    accepted = []
    for cand in candidates:
        if all(math.dist(cand[2:5], a[2:5]) >= spacing - 1e-9
               for a in accepted):
            accepted.append(cand)
    capacity = len(accepted)
    count = min(COUNT, capacity)
    by_span = Counter(a[1] for a in accepted)
    by_layer = Counter(a[0] for a in accepted)
    bl, bw = spans[basket_span][1], spans[basket_span][2]
    print(f"basket span {stations[basket_span]['name']}->"
          f"{stations[basket_span+1]['name']} {bl:.4f}x{bw:.4f} m, "
          f"{len(layer_ys)} layers")
    print(f"capacity={capacity} placing={count}"
          + (f" (requested {COUNT} exceeds capacity)"
             if COUNT > capacity else ""))
    for i, _, _ in spans:
        print(f"  {stations[i]['name']}->{stations[i+1]['name']}: "
              f"{by_span.get(i, 0)} balls")
    print(f"  by layer (bottom-first): "
          f"{[by_layer.get(i, 0) for i in range(len(layer_ys))]}")

    positions = [a[2:5] for a in accepted[:count]]
    # Verify: below net surface, above floor, no pairwise overlap.
    for a in accepted[:count]:
        assert a[3] + radius <= a[5] - thickness / 2.0 - CLEARANCE + 1e-9, \
            "ball pokes through net"
        assert a[3] - radius >= -1e-9, "ball below floor"
    if len(positions) > 1:
        min_dist = min(math.dist(positions[a], positions[b])
                       for a in range(len(positions))
                       for b in range(a + 1, len(positions)))
        assert min_dist >= DIAMETER - 1e-9, f"overlap min_dist={min_dist}"
        print(f"min pairwise distance={min_dist:.4f} m")
    print(f"{len(positions)} positions (engine frame, robot at origin):")
    for n, (x, y, z) in enumerate(positions):
        print(f"  {n:2d}: x={x:+.4f} y={y:.4f} z={z:+.4f}")
    print("checks passed: under net, no overlaps")


if __name__ == "__main__":
    main()
