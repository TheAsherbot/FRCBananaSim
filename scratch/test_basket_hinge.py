import math

# Hinge origin: [0.0635, 0.254, 0.123374] in NWU
# Axis: [0.0, -1.0, 0.0]
# Roller center on sidepannel: [-0.180, -0.254, 0.065538]
# In sidepannel frame, roller is at X_rel = -0.180, Z_rel = 0.065538
# Hinge axis is [0, -1, 0].
# Positive angle theta about axis [0, -1, 0]:
# Right hand rule with thumb along -Y:
# X unit vector is [1, 0, 0].
# X x (-Y) = -Z.
# So rotation of vector [X, Z] by theta about -Y:
# X' = X * cos(theta) + Z * sin(theta)
# Z' = -X * sin(theta) + Z * cos(theta)

x_rel = -0.180
z_rel = 0.065538

print("Angle (deg) | Roller X_world | Roller Z_world (Height NWU)")
for deg in [-20, -10, 0, 10, 20]:
    th = math.radians(deg)
    # Rotation about [0, -1, 0]:
    # Let v = [x, 0, z]
    # v_rot = v*cos(th) + (axis x v)*sin(th)
    # axis = [0, -1, 0]
    # axis x v = [-z, 0, x]
    x_rot = x_rel * math.cos(th) - z_rel * math.sin(th)
    z_rot = x_rel * math.sin(th) + z_rel * math.cos(th)
    xw = 0.0635 + x_rot
    zw = 0.123374 + z_rot
    print(f"{deg:11d} | {xw:14.4f} | {zw:14.4f}")
