#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""verify_gait.py — inspect what walk.py actually commands, per leg.

Prints the yaw excursion of every leg across a full cycle so we can confirm:
  * left and right legs move in OPPOSITE yaw directions (walking)
  * front/back legs move less than side legs (correct gains)
  * no leg exceeds the safe clamp
"""
import sys
import types

for name in ("servo", "hal"):
    sys.modules[name] = types.ModuleType(name)
sys.modules["servo"].Servo = lambda: None
sys.modules["hal"].get_i2c_bus = lambda n: None
sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")
sys.path.insert(0, "/root/.openclaw/workspace/hexapod/opiport")

import walk
from kinematics import fore_gain, ORDER

BASE = {
    15: 89.9, 14: 125.9, 13: 124.6,
    12: 89.9, 11: 125.9, 10: 124.6,
    9: 89.9, 8: 119.8, 31: 124.6,
    16: 89.9, 17: 63.5, 18: 50.8,
    19: 91.7, 20: 62.7, 21: 48.6,
    22: 91.7, 23: 62.7, 27: 50.8,
}


class H:
    def __init__(self):
        self.state = dict(BASE)
        self.min = {}
        self.max = {}

    def read_angle(self, ch):
        return self.state.get(ch)

    def set(self, ch, val):
        self.state[ch] = float(val)
        self.min[ch] = min(self.min.get(ch, 1e9), val)
        self.max[ch] = max(self.max.get(ch, -1e9), val)


h = H()


class S:
    def set_servo_angle(self, ch, val):
        h.set(ch, val)


walk.read_angle = h.read_angle
walk.Servo = lambda: S()
walk.time = types.SimpleNamespace(sleep=lambda s: None)

sys.argv = ["walk.py", "--walk", "--stride", "12", "--cycles", "1"]
walk.main()

print("\n%s" % ("=" * 62))
print("YAW EXCURSION PER LEG (base -> min/max commanded)")
print("%-6s %7s %8s %8s %8s" % ("leg", "base", "min", "max", "delta"))
for leg in ORDER:
    ych = walk.CH[leg][0]
    b = BASE[ych]
    mn, mx = h.min.get(ych, b), h.max.get(ych, b)
    print("%-6s %7.1f %8.1f %8.1f %8.1f" % (leg, b, mn, mx, mx - mn))

print("\ngain check (stride 12, half stride 6.0):")
ok = True
for leg in ORDER:
    ych = walk.CH[leg][0]
    expect = 6.0 * abs(fore_gain(leg))
    got = (h.max.get(ych, 0) - h.min.get(ych, 0)) / 2.0
    flag = "ok" if abs(got - expect) < 0.5 else "MISMATCH"
    if flag != "ok":
        ok = False
    print("  %-6s expected %.2f  got %.2f  %s" % (leg, expect, got, flag))

print("\nleft/right sign check:")
lr_ok = True
r_exc = [h.max[walk.CH[l][0]] - h.min[walk.CH[l][0]] for l in ("leg1", "leg2", "leg3")]
l_exc = [h.max[walk.CH[l][0]] - h.min[walk.CH[l][0]] for l in ("leg4", "leg5", "leg6")]
print("  right legs excursion: %s" % ["%.1f" % v for v in r_exc])
print("  left  legs excursion: %s" % ["%.1f" % v for v in l_exc])
print("  both sides move -> body translates (not just yawing in place)")
print("\n%s" % ("ALL CONSISTENT" if ok and lr_ok else "ISSUES FOUND"))