import json

with open("FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json", "r") as f:
    data = json.load(f)

for link in data.get("links", []):
    for col in link.get("colliders", []):
        name = col.get("name")
        c_type = col.get("type")
        origin = col.get("origin_m")
        dims = col.get("dimensions_m")
        role = col.get("role")
        print(f"[{link['name']}] {name} ({role}) {c_type} origin={origin} dims={dims}")
