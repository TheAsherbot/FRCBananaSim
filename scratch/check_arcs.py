import json

with open('FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json') as f:
    s = json.load(f)

print("=== ARC RAMPS IN COLLISION OVERRIDES ===")
for co in s.get('collisionOverrides', []):
    for ex in co.get('extra', []):
        if ex.get('type') == 'arc_ramp':
            print(f"Link '{co['link']}' - Arc '{ex.get('name')}':")
            print(f"  radius={ex.get('radius_m')}, sweep={ex.get('sweep_angle_deg')}, start={ex.get('start_angle_deg')}, width={ex.get('width_m')}, thick={ex.get('thickness_m')}")
            print(f"  origin={ex.get('origin_m')}, axis={ex.get('axis')}")

print("\n=== ARC RAMPS IN MANIFEST OVERRIDES ===")
for mo in s.get('manifestOverrides', {}).get('links', []):
    for c in mo.get('modifiedColliders', []) + mo.get('addedColliders', []):
        if c.get('type') == 'arc_ramp':
            print(f"Link '{mo['name']}' - Arc '{c.get('name')}':")
            print(f"  radius={c.get('radius_m')}, sweep={c.get('sweep_angle_deg')}, start={c.get('start_angle_deg')}, width={c.get('width_m')}, thick={c.get('thickness_m')}")
            print(f"  origin={c.get('origin_m')}, axis={c.get('axis')}")
