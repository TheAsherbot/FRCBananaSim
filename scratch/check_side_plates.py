import json

with open('FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json') as f:
    data = json.load(f)

for j in data.get('joints', []):
    if j.get('parentLink') == 'side_plates' or j.get('childLink') == 'side_plates':
        print(f"Joint: {j['name']} parent={j['parentLink']} child={j['childLink']} origin={j['origin_m']} axis={j['axis']}")

for link in data.get('links', []):
    if link['name'] == 'side_plates':
        print(f"Link side_plates mass={link.get('mass_kg')} CoM={link.get('centerOfMass_m')}")
        for col in link.get('colliders', []):
            print(f"  Col: {col['name']} type={col['type']} origin={col['origin_m']} dims={col['dimensions_m']}")
