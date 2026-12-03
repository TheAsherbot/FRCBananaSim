import json
with open('FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json') as f:
    s = json.load(f)

print('=== DIO ASSIGNMENTS ===')
for sen in s.get('sensors', []):
    sname = sen.get('name')
    if 'dioChannel' in sen:
        print(f"  DIO {sen['dioChannel']}: {sname} ({sen.get('type')})")
    if 'secondaryDioChannel' in sen:
        print(f"  DIO {sen['secondaryDioChannel']}: {sname} (secondary/index)")

print('\n=== PWM ASSIGNMENTS ===')
for mech in s.get('mechanisms', []):
    servo = mech.get('servo')
    if servo and 'pwmChannel' in servo:
        print(f"  PWM {servo['pwmChannel']}: {mech.get('name')} (Servo: {servo.get('preset')})")
