import json

with open('FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json') as f:
    data = json.load(f)

ball_pos = [-0.023, -0.070, 0.154]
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
