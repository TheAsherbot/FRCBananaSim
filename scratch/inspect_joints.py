import json

with open('FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json') as f:
    manifest = json.load(f)

for j in manifest.get('joints', []):
    print(f"{j.get('name')}: parent={j.get('parentLink')} -> child={j.get('childLink')}, orig={j.get('origin_m')}, axis={j.get('axis')}")
