import math

# Ball: radius = 0.0762 m, complianceK = 35000 N/m, mass = 0.235 kg, mu = 0.70
# Roller 1: x = -0.045 m, y = 0.1889 m, radius = 0.028 m, omega = -209 rad/s
# Roller 2: x = +0.045 m, y = 0.1889 m, radius = 0.028 m, omega = -209 rad/s
# Floor: y = 0.020 m, mu_floor = 0.85

r_ball = 0.0762
r_roller = 0.028
y_roller = 0.1889
k_ball = 35000.0
k_roller = 35000.0
k_eff = (k_ball * k_roller) / (k_ball + k_roller) # 17500 N/m

print("Ball X | Pen 1 (mm) | Pen 2 (mm) | F1_x (N) | F2_x (N) | Net F_x (N) | Total F_y (N)")
print("-" * 75)

for bx_mm in range(-60, 65, 10):
    bx = bx_mm / 1000.0
    by = 0.020 + r_ball # 0.0962 m
    
    # Roller 1 at x = -0.045
    d1_x = bx - (-0.045)
    d1_y = by - y_roller
    dist1 = math.sqrt(d1_x**2 + d1_y**2)
    pen1 = max(0.0, (r_ball + r_roller) - dist1)
    
    # Roller 2 at x = +0.045
    d2_x = bx - (+0.045)
    d2_y = by - y_roller
    dist2 = math.sqrt(d2_x**2 + d2_y**2)
    pen2 = max(0.0, (r_ball + r_roller) - dist2)
    
    # Normal forces
    fn1 = k_eff * (pen1**1.5) if pen1 > 0 else 0.0
    fn2 = k_eff * (pen2**1.5) if pen2 > 0 else 0.0
    
    n1_x = d1_x / dist1 if dist1 > 0 else 0.0
    n1_y = d1_y / dist1 if dist1 > 0 else 0.0
    n2_x = d2_x / dist2 if dist2 > 0 else 0.0
    n2_y = d2_y / dist2 if dist2 > 0 else 0.0
    
    # Traction forces (assume sliding forward, v_roller in +x)
    # ft = mu * fn in tangential direction
    t1_x = -n1_y
    t1_y = n1_x
    t2_x = -n2_y
    t2_y = n2_x
    
    f1_x = fn1 * n1_x + 0.70 * fn1 * t1_x
    f2_x = fn2 * n2_x + 0.70 * fn2 * t2_x
    net_fx = f1_x + f2_x
    
    # Total downward force into floor:
    total_fy = -(fn1 * n1_y + fn2 * n2_y)
    # Floor friction resistance:
    f_friction = 0.85 * (0.235 * 9.81 + total_fy)
    
    print(f"{bx_mm:6d} | {pen1*1000:10.1f} | {pen2*1000:10.1f} | {f1_x:8.1f} | {f2_x:8.1f} | {net_fx:11.1f} | {total_fy:11.1f}")
