import math

joint_y = 0.2413
joint_z = -0.3302

r_green = 0.0508
y_green_loc = 0.042144
z_green_loc = -0.253706

r_back = 0.035
y_back_loc = -0.04685
z_back_loc = -0.302722

print(f"{'Deg':>4} {'Rad':>6} | {'Green Z':>8} {'Green Y':>8} {'Grn Btm':>8} | {'Back Z':>8} {'Back Y':>8} {'Bck Btm':>8}")
print("-" * 72)

for deg in range(0, 75, 5):
    rad = -math.radians(deg)
    c = math.cos(rad)
    s = math.sin(rad)
    
    yg_rot = y_green_loc * c - z_green_loc * s
    zg_rot = y_green_loc * s + z_green_loc * c
    yg_world = joint_y + yg_rot
    zg_world = joint_z + zg_rot
    green_btm = yg_world - r_green
    
    yb_rot = y_back_loc * c - z_back_loc * s
    zb_rot = y_back_loc * s + z_back_loc * c
    yb_world = joint_y + yb_rot
    zb_world = joint_z + zb_rot
    back_btm = yb_world - r_back
    
    print(f"{deg:4d} {rad:6.2f} | {zg_world:8.3f} {yg_world:8.3f} {green_btm:8.3f} | {zb_world:8.3f} {yb_world:8.3f} {back_btm:8.3f}")
