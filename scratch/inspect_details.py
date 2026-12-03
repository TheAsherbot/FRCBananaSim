import json

with open('FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json') as f:
    sidecar = json.load(f)

with open('FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json') as f:
    manifest = json.load(f)

print("=== 1. SENSORS DETAIL ===")
for s in sidecar.get('sensors', []):
    print(json.dumps(s, indent=2))

print("\n=== 2. BUMPERS DETAIL ===")
print(json.dumps(sidecar.get('bumpers', {}), indent=2))

print("\n=== 3. ROLLERS DETAIL ===")
for r in sidecar.get('rollers', []):
    print(json.dumps(r, indent=2))

print("\n=== 4. COUPLINGS DETAIL ===")
for c in sidecar.get('couplings', []):
    print(json.dumps(c, indent=2))

print("\n=== 5. MECHANISMS DETAIL ===")
for m in sidecar.get('mechanisms', []):
    print(f"Mech: {m.get('name')}, type: {m.get('role')}, joint: {m.get('targetJoint')}, link: {m.get('parentLink')}, visualLink: {m.get('visualLink')}")

print("\n=== 6. COLLISION OVERRIDES DETAIL ===")
for co in sidecar.get('collisionOverrides', []):
    if co.get('extra'):
        print(f"Link: {co.get('link')}")
        for ex in co.get('extra'):
            print(f"  Extra: {ex.get('name')}, type: {ex.get('type')}, role: {ex.get('role')}, origin: {ex.get('origin_m')}, axis: {ex.get('axis')}")

print("\n=== 7. MANIFEST OVERRIDES DETAIL ===")
for mo in sidecar.get('manifestOverrides', {}).get('links', []):
    print(f"Link: {mo.get('name')}")
    if mo.get('addedColliders'):
        for ac in mo['addedColliders']:
            print(f"  Added: {ac.get('name')}, type: {ac.get('type')}, origin: {ac.get('origin_m')}")
    if mo.get('modifiedColliders'):
        for mc in mo['modifiedColliders']:
            print(f"  Modified: {mc.get('name')}, type: {mc.get('type')}, origin: {mc.get('origin_m')}")
    if mo.get('removedColliders'):
        print(f"  Removed: {mo.get('removedColliders')}")

print("\n=== 8. MANIFEST JOINTS DETAIL ===")
for j in manifest.get('joints', []):
    print(f"{j.get('name')}: parent={j.get('parentLink')} -> child={j.get('childLink')}, orig={j.get('originM')}, axis={j.get('axis')}")
