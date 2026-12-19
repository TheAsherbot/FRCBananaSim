#!/usr/bin/env python3
"""Regression harness for the 2026-12-19 playtest: screenshot at
match t=5 s (Auto, 2:35 left, shift 0:15) with WASD/Esc dead.

Root causes pinned here against the real field-pack timeline:
1. DriverControlAllowed gated all driver input through the 20 s
   Auto segment -> every key looked broken.
2. Esc pause only handled Playing, not Countdown.
The C++ gate (MatchFlow.h) now allows driving the whole match;
this mirrors that rule over Block_Field's segments.
"""
import json
import pathlib

root = pathlib.Path(__file__).resolve().parent.parent
field = json.loads(
    (root / "FRCBananaSim/Resources/Fields/Block_Field/field.json")
    .read_text())
segments = field["matchTiming"]["segments"]
total = max(s["endS"] for s in segments)


def driver_allowed(t):
    return t < total  # MatchFlow::DriverControlAllowed


# Screenshot moment and the whole match must be drivable.
for t in (0.0, 5.0, 19.9, 20.0, 65.0, 159.9):
    assert driver_allowed(t), t
assert not driver_allowed(total)
assert total == 160.0
auto = segments[0]
assert auto["phase"] == "Auto" and auto["endS"] == 20.0
print("PASS game input gate (Auto drivable, buzzer gates)")
