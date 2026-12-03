import json

with open('FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json') as f:
    data = json.load(f)

# Engine: pos = (x=0.0, y=0.160, z=-0.366)
# NWU: x = z_eng = -0.366, y = x_eng = 0.0, z = y_eng = 0.160
ball_pos = [-0.366, 0.0, 0.160]
r_ball = 0.0762

for link in data.get('links', []):
    for col in link.get('colliders', []):
        c_orig = col.get('origin_m', [0,0,0])
        c_dims = col.get('dimensions_m', [0,0,0])
        dx = abs(ball_pos[0] - c_orig[0]) - c_dims[0]/2
        dy = abs(ball_pos[1] - c_orig[1]) - c_dims[1]/2
        dz = abs(ball_pos[2] - c_orig[2]) - c_dims[2]/2
        if dx < r_ball and dy < r_ball and dz < r_ball:
            print(f"Link {link['name']} col {col['name']} orig={c_orig} dims={c_dims} role={col.get('role')} type={col.get('type')}")
