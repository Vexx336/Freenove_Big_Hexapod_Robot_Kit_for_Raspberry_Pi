#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""rail_probe.py — log every ADS7830 channel before/during a heavy servo move.

The pack (ch4) barely moving proves nothing if the servo rail is fed through a
bad UBEC or thin wiring: the pack is stiff, so the drop happens between the pack
and the servos. This watches all 8 channels to find which one collapses.

    python3 rail_probe.py
"""
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from adc import ADC

LEGS = [[15, 14, 13], [12, 11, 10], [9, 8, 31],
        [16, 17, 18], [19, 20, 21], [22, 23, 27]]
ALL = [c for cs in LEGS for c in cs]

STAND = {15: 90, 14: 157, 13: 116, 12: 90, 11: 157, 10: 116,
         9: 90, 8: 157, 31: 116, 16: 90, 17: 23, 18: 64,
         19: 90, 20: 23, 21: 64, 22: 90, 23: 23, 27: 64}

a = ADC()
s = Servo()


def sample(n=4):
    acc = [0.0] * 8
    for _ in range(n):
        for ch in range(8):
            acc[ch] += a.read_channel_voltage(ch)
        time.sleep(0.05)
    return [round(v / n, 2) for v in acc]


def show(tag, vals):
    print("%-12s " % tag + "  ".join("ch%d=%5.2f" % (i, v)
                                     for i, v in enumerate(vals)), flush=True)


print("=== idle (all servos at stand) ===", flush=True)
idle = sample()
show("idle", idle)

print("=== commanding all 18 far off-centre ===", flush=True)
for c in ALL:
    s.set_servo_angle(c, 160 if STAND[c] < 100 else 30)

# sample fast, while the servos are trying to move
load = sample(4)
show("under load", load)

print("\n=== delta (idle - load); positive = rail sagged ===", flush=True)
for i in range(8):
    d = idle[i] - load[i]
    flag = "  <== SAGGING" if d > 0.30 else ""
    print("  ch%d  %5.2f -> %5.2f   delta %+.2f%s"
          % (i, idle[i], load[i], d, flag), flush=True)

print("\nholding 3 s, then sampling again ...", flush=True)
time.sleep(3.0)
hold = sample(4)
show("3s later", hold)
print("\n=== delta vs idle during sustained hold ===", flush=True)
for i in range(8):
    d = idle[i] - hold[i]
    flag = "  <== STILL SAGGING" if d > 0.30 else ""
    print("  ch%d  %5.2f -> %5.2f   delta %+.2f%s"
          % (i, idle[i], hold[i], d, flag), flush=True)

print("\nreturning to stand", flush=True)
for c, ang in STAND.items():
    s.set_servo_angle(c, ang)
time.sleep(0.5)
print("done")