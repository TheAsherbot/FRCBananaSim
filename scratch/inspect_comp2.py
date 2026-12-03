import json

with open('FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json') as f:
    manifest = json.load(f)

with open('FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json') as f:
    sidecar = json.load(f)

print('=== MANIFEST ===')
print('Robot Name:', manifest.get('name'))
print('Root Link:', manifest.get('rootLink'))
links = manifest.get('links', [])
print(f'Total Links: {len(links)}')
for l in links:
    cols = l.get('colliders', [])
    print(f"  Link '{l['name']}': mass={l.get('massKg', 0):.2f}kg, colliders={len(cols)}")

joints = manifest.get('joints', [])
print(f'Total Joints: {len(joints)}')
for j in joints:
    limits = j.get('limits', {})
    lim_str = f"[{limits.get('lower')}, {limits.get('upper')}]" if limits else "none"
    print(f"  Joint '{j['name']}': type={j.get('type')}, parent={j.get('parentLink')}, child={j.get('childLink')}, limits={lim_str}")

print('\n=== SIDECAR ===')
print('Schema Version:', sidecar.get('schemaVersion'))
print('\n--- SWERVE ---')
sw = sidecar.get('swerve', {})
print(f"Chassis Link: {sw.get('chassisLink')}, Wheel R: {sw.get('wheelRadius_m')}m")
print(f"Drive: {sw.get('driveMotorPreset')}, ratio={sw.get('driveGearRatio')}, eff={sw.get('driveEfficiency')}")
print(f"Steer: {sw.get('steerMotorPreset')}, ratio={sw.get('steerGearRatio')}, eff={sw.get('steerEfficiency')}")
mods = sw.get('modules', [])
mod_names = [m.get('name') for m in mods]
print(f"Modules ({len(mods)}): {mod_names}")
for m in mods:
    print(f"  {m.get('name')}: loc={m.get('location_m')}, driveCAN={m.get('driveMotorChannel')}, steerCAN={m.get('steerMotorChannel')}, enc={m.get('encoderChannel')}")

print('\n--- MECHANISMS ---')
mechs = sidecar.get('mechanisms', [])
print(f"Total Mechanisms: {len(mechs)}")
for m in mechs:
    print(f"  Mech '{m.get('name')}': type={m.get('type')}, joint={m.get('joint')}, link={m.get('link')}, motor={m.get('motorPreset')}, slot/CAN={m.get('canID') or m.get('motorSlot')}, ratio={m.get('gearRatio')}")

print('\n--- COUPLINGS ---')
couplings = sidecar.get('couplings', [])
print(f"Total Couplings: {len(couplings)}")
for c in couplings:
    print(f"  Coupling '{c.get('name')}': parent={c.get('parentJoint')}, child={c.get('childJoint')}, ratio={c.get('ratio')}")

print('\n--- ROLLERS ---')
rollers = sidecar.get('rollers', [])
print(f"Total Rollers: {len(rollers)}")
for r in rollers:
    print(f"  Roller '{r.get('name')}': link={r.get('link')}, radius={r.get('radius_m')}, len={r.get('length_m')}, center={r.get('centerLocal_m')}, axis={r.get('axisLocal')}, mech={r.get('mechanism')}, role={r.get('role')}")

print('\n--- SENSORS ---')
sensors = sidecar.get('sensors', [])
print(f"Total Sensors: {len(sensors)}")
for s in sensors:
    print(f"  Sensor '{s.get('name')}': type={s.get('type')}, link={s.get('parentLink')}, DIO={s.get('dioChannel')}, p0={s.get('emitterLocal_m')}, p1={s.get('receiverLocal_m')}")

print('\n--- BUMPERS ---')
b = sidecar.get('bumpers', {})
print(f"Enabled: {b.get('enabled')}, shape={b.get('shape')}, target={b.get('targetLink')}, WxLxH={b.get('width_m')}x{b.get('length_m')}x{b.get('height_m')}m, cutout={b.get('cutoutWidth_m')}m, offset={b.get('offset_m')}")

print('\n--- JOINT OVERRIDES ---')
jos = sidecar.get('jointOverrides', {})
print(f"Joint Overrides ({len(jos)}):")
for jname, jo in jos.items():
    print(f"  {jname}: {jo}")

print('\n--- COLLISION OVERRIDES ---')
cos = sidecar.get('collisionOverrides', [])
print(f"Total Collision Overrides: {len(cos)}")
for co in cos:
    extras = co.get('extra', [])
    print(f"  Link '{co.get('link')}': mode={co.get('mode')}, extra colliders={len(extras)}")
    for ex in extras:
        print(f"    - '{ex.get('name')}': type={ex.get('type')}, role={ex.get('role')}, mat={ex.get('material')}, dims={ex.get('dimensions_m') or ex.get('dimensionsM')}, r={ex.get('radius_m') or ex.get('radiusM')}")
