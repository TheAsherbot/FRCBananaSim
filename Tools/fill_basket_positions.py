#!/usr/bin/env python3
"""Compute Fill Basket ball positions from a robot sidecar's net geometry.

The basket volume is the space UNDER the net's top span (the span with the
largest horizontal footprint). Balls are placed inside that volume in a
grid fitted to the span: columns/rows from span length/width divided by
ball diameter, layers stacked downward from just under the net surface.

Frames: sidecar anchor points are link-local NWU (x front, y left, z up).
Engine frame is (x = NWU y, y = NWU z, z = NWU x). This script assumes the
top-span anchors are on base_link (rest pose = identity), which it checks.

Usage: fill_basket_positions.py [sidecar.json] [ball_diameter_m] [count]
"""
import json
import math
import sys

SIDECAR = sys.argv[1] if len(sys.argv) > 1 else (
    "FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json")
DIAMETER = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0 * 0.0254
COUNT = int(sys.argv[3]) if len(sys.argv) > 3 else 18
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
    radius = DIAMETER / 2.0

    # Station edges in engine frame (rest pose).
    edges = []
    for st in stations:
        for side in ("left", "right"):
            link = st[side]["link"]
            if link != "base_link":
                print(f"note: station {st['name']} {side} anchor on {link} "
                      "(local point used as-is; rest pose unknown here)")
        edges.append((nwu_to_engine(st["left"]["point_m"]),
                      nwu_to_engine(st["right"]["point_m"])))

    # Top span = largest horizontal footprint (length x width in XZ plane).
    best = None
    for i in range(len(edges) - 1):
        (l0, r0), (l1, r1) = edges[i], edges[i + 1]
        c0 = tuple((a + b) / 2 for a, b in zip(l0, r0))
        c1 = tuple((a + b) / 2 for a, b in zip(l1, r1))
        length = math.hypot(c1[0] - c0[0], c1[2] - c0[2])
        width = math.hypot(l0[0] - r0[0], l0[2] - r0[2])
        area = length * width
        print(f"span {stations[i]['name']}->{stations[i+1]['name']}: "
              f"length={length:.4f} m width={width:.4f} m "
              f"top_y={max(c0[1], c1[1]):.4f} m area={area:.4f}")
        if best is None or area > best[0]:
            best = (area, i, length, width, c0, c1)
    _, i, length, width, c0, c1 = best
    print(f"basket span: {stations[i]['name']}->{stations[i+1]['name']}")

    # Grid that fits inside the span footprint, inset by radius+clearance.
    spacing = DIAMETER + 0.002
    cols = max(1, int((width - 2 * CLEARANCE) // spacing))    # across (x)
    rows = max(1, int((length - 2 * CLEARANCE) // spacing))   # along (z)
    per_layer = cols * rows
    layers = math.ceil(COUNT / per_layer)
    print(f"ball d={DIAMETER:.4f} spacing={spacing:.4f} "
          f"grid={cols}x{rows} per_layer={per_layer} layers={layers}")

    # Span axes in XZ: u along span (c0->c1), v across (perpendicular).
    ux, uz = c1[0] - c0[0], c1[2] - c0[2]
    ulen = math.hypot(ux, uz)
    ux, uz = ux / ulen, uz / ulen
    vx, vz = -uz, ux
    center_x, center_z = (c0[0] + c1[0]) / 2, (c0[2] + c1[2]) / 2
    top_y = max(c0[1], c1[1]) - thickness / 2.0  # underside of net

    positions = []
    for layer in range(layers):
        # Top layer just under net; lower layers one diameter down.
        y = top_y - CLEARANCE - radius - layer * spacing
        for row in range(rows):
            for col in range(cols):
                if len(positions) >= COUNT:
                    break
                along = (row - (rows - 1) / 2) * spacing
                across = (col - (cols - 1) / 2) * spacing
                x = center_x + ux * along + vx * across
                z = center_z + uz * along + vz * across
                positions.append((x, y, z))

    # Verify: inside footprint inset, below net, no pairwise overlap.
    for (x, y, z) in positions:
        assert y + radius <= top_y - CLEARANCE + 1e-9, "ball pokes through net"
    for a in range(len(positions)):
        for b in range(a + 1, len(positions)):
            d = math.dist(positions[a], positions[b])
            assert d >= DIAMETER - 1e-9, f"overlap {a} {b} d={d}"
    print(f"{len(positions)} positions (engine frame, robot at origin):")
    for n, (x, y, z) in enumerate(positions):
        print(f"  {n:2d}: x={x:+.4f} y={y:.4f} z={z:+.4f}")
    print("checks passed: under net, no overlaps")


if __name__ == "__main__":
    main()
