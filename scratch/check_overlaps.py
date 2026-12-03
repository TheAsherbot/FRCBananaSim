import json
import math

with open("FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json", "r") as f:
    data = json.load(f)

# Ball position in Engine: (0, 0.08, -0.50)
# Convert to NWU: X = Z_eng = -0.50, Y = X_eng = 0.0, Z = Y_eng = 0.08
p_nwu = [-0.50, 0.0, 0.08]
r_ball = 0.0762

print("Checking base_link colliders:")
base = [l for l in data['links'] if l['name'] == 'base_link'][0]
for c in base.get('colliders', []):
    orig = c['origin_m']
    dims = c['dimensions_m']
    # AABB check in NWU
    min_c = [orig[i] - dims[i]/2 for i in range(3)]
    max_c = [orig[i] + dims[i]/2 for i in range(3)]
    overlap = all(p_nwu[i] + r_ball >= min_c[i] and p_nwu[i] - r_ball <= max_c[i] for i in range(3))
    if overlap:
        print(f"  OVERLAP with base_link collider: {c['name']} role={c['role']} min={min_c} max={max_c}")

print("\nChecking side_plates_2 (intake link) colliders:")
sp2 = [l for l in data['links'] if l['name'] == 'side_plates_2'][0]
# sp2 joint origin in base_link NWU: [-0.3302, 0.258763, 0.2413]
joint_orig = [-0.3302, 0.258763, 0.2413]

for theta_deg in [0, 20, 35, 40]:
    theta = -math.radians(theta_deg)
    c_th = math.cos(theta)
    s_th = math.sin(theta)
    # Joint axis is [0, -1, 0] in NWU:
    # Rotation about [0, -1, 0] by theta:
    # Right-hand rule about -Y:
    # X' = X*cos(theta) - Z*sin(theta)
    # Z' = X*sin(theta) + Z*cos(theta)
    for c in sp2.get('colliders', []):
        orig_loc = c['origin_m']
        dims = c['dimensions_m']
        # Rotate origin:
        x_rot = orig_loc[0] * c_th - orig_loc[2] * s_th
        z_rot = orig_loc[0] * s_th + orig_loc[2] * c_th
        orig_world = [joint_orig[0] + x_rot, joint_orig[1] + orig_loc[1], joint_orig[2] + z_rot]
        min_c = [orig_world[0] - dims[0]/2, orig_world[1] - dims[1]/2, orig_world[2] - dims[2]/2]
        max_c = [orig_world[0] + dims[0]/2, orig_world[1] + dims[1]/2, orig_world[2] + dims[2]/2]
        overlap = all(p_nwu[i] + r_ball >= min_c[i] and p_nwu[i] - r_ball <= max_c[i] for i in range(3))
        if overlap:
            print(f"  [theta={theta_deg}] OVERLAP with sp2: {c['name']} role={c['role']} orig_w={orig_world}")
