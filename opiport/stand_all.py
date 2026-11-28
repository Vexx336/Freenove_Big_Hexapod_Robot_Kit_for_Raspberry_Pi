#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""stand_all.py — bring all six legs to the standing pose, slowly, one joint at a time.

Why this exists: the battery pack has a latching over-current protector. Commanding
18 servos to jump 67 degrees at once tripped it and killed the whole bus until a
hard power cycle. So this script:

  Phase A  home every channel to 90 (the angle the horns were zeroed at), one
           channel at a time. A channel that was never driven reads 'off' and
           gets a single set to 90 -- physically near a no-op, because the links
           were assembled with the horns at 90.
  Phase B  pause, so the rail recovers before any work.
  Phase C  ramp each leg to the standing pose, one joint at a time, small steps,
           with dwell between joints and a long gap between legs.

Never more than one joint moving at any instant.

    python3 stand_all.py --dry     # show the plan
    python3 stand_all.py           # do it
"""
import argparse
import math
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from hal import get_i2c_bus

L1, L2, L3 = 33, 90, 110

# leg -> (yaw_ch, lift_ch, knee_ch)
LEGS = {
    "leg1": (15, 14, 13),
    "leg2": (12, 11, 10),
    "leg3": (9, 8, 31),
    "leg6": (16, 17, 18),
    "leg5": (19, 20, 21),
    "leg4": (22, 23, 27),
}
ORDER = ["leg1", "leg2", "leg3", "leg6", "leg5", "leg4"]
NEAR = {"leg1", "leg2", "leg3"}          # non-mirrored side

STEP = 3            # degrees per step
DWELL = 0.18        # seconds per step
JOINT_GAP = 0.7     # settle between joints of one leg
LEG_GAP = 3.0       # settle between legs
PHASE_GAP = 5.0     # settle before Phase C

REF = 90            # assembly / zeroing reference


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def coord_to_angle(x, y, z):
    a = math.pi / 2 - math.atan2(z, y)
    x3, x4, x5 = 0, L1 * math.sin(a), L1 * math.cos(a)
    l23 = math.sqrt((z - x5) ** 2 + (y - x4) ** 2 + (x - x3) ** 2)
    w = clamp((x - x3) / l23, -1, 1)
    v = clamp((L2 * L2 + l23 * l23 - L3 * L3) / (2 * L2 * l23), -1, 1)
    u = clamp((L2 ** 2 + L3 ** 2 - l23 ** 2) / (2 * L3 * L2), -1, 1)
    b = math.asin(round(w, 2)) - math.acos(round(v, 2))
    c = math.pi - math.acos(round(u, 2))
    return round(math.degrees(a)), round(math.degrees(b)), round(math.degrees(c))


def targets_for(leg):
    """Standing joint angles for one leg, from leg_positions [140, 0, 0]."""
    a, b, c = coord_to_angle(0, 140, 0)
    yaw = clamp(a, 0, 180)
    if leg in NEAR:
        return int(yaw), int(clamp(90 - b, 0, 180)), int(clamp(c, 0, 180))
    return int(yaw), int(clamp(90 + b, 0, 180)), int(clamp(180 - c, 0, 180))


bus = get_i2c_bus(1)


def read_angle(ch):
    a, c = (0x41, ch) if ch < 16 else (0x40, ch - 16)
    r = 0x06 + 4 * c
    off = (bus.read_byte_data(a, r + 3) << 8) | bus.read_byte_data(a, r + 2)
    if off >= 4096:
        return None
    return (off * 20000.0 / 4096.0 - 500.0) / 2000.0 * 180.0


def ramp(servo, ch, frm, to, label):
    """Move one channel from frm to to in small steps. frm=None means unknown."""
    if frm is None:
        # Never driven since boot: single set to the reference. Safe because the
        # horns were clamped at 90 during assembly, so the mechanical rest is 90.
        servo.set_servo_angle(ch, to)
        print("    %-5s ch%-2d off -> %d (single set, reference)" % (label, ch, to),
              flush=True)
        time.sleep(JOINT_GAP)
        return

    delta = to - frm
    if abs(delta) < 1:
        print("    %-5s ch%-2d already at %d" % (label, ch, to), flush=True)
        return

    steps = max(1, int(abs(delta) / STEP))
    print("    %-5s ch%-2d %.0f -> %d  (%d steps)" % (label, ch, frm, to, steps),
          flush=True)
    for i in range(1, steps + 1):
        servo.set_servo_angle(ch, int(round(frm + delta * i / steps)))
        time.sleep(DWELL)
    servo.set_servo_angle(ch, to)
    time.sleep(JOINT_GAP)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args()

    servo = None if args.dry else Servo()

    print("=" * 62, flush=True)
    print("Phase A — home all 18 channels to %d (assembly reference)" % REF, flush=True)
    print("=" * 62, flush=True)
    for name in ORDER:
        ych, lch, kch = LEGS[name]
        for label, ch in (("yaw", ych), ("lift", lch), ("knee", kch)):
            cur = read_angle(ch)
            if args.dry:
                cur_s = "off" if cur is None else "%.0f" % cur
                print("    %-5s ch%-2d now %-4s -> %d" % (label, ch, cur_s, REF),
                      flush=True)
            else:
                ramp(servo, ch, cur, REF, label)

    print("", flush=True)
    print("Phase B — pause %.0fs so the rail recovers" % PHASE_GAP, flush=True)
    if not args.dry:
        time.sleep(PHASE_GAP)

    print("", flush=True)
    print("=" * 62, flush=True)
    print("Phase C — ramp each leg to standing, one joint at a time", flush=True)
    print("=" * 62, flush=True)
    for idx, name in enumerate(ORDER):
        ych, lch, kch = LEGS[name]
        ty, tl, tk = targets_for(name)
        print("  %s -> yaw %d  lift %d  knee %d" % (name, ty, tl, tk), flush=True)
        for label, ch, tgt in (("yaw", ych, ty), ("lift", lch, tl), ("knee", kch, tk)):
            cur = read_angle(ch)
            if args.dry:
                cur_s = "off" if cur is None else "%.0f" % cur
                print("    %-5s ch%-2d now %-4s -> %d" % (label, ch, cur_s, tgt),
                      flush=True)
            else:
                ramp(servo, ch, cur, tgt, label)
        if idx != len(ORDER) - 1 and not args.dry:
            print("    (settling %.0fs before next leg)" % LEG_GAP, flush=True)
            time.sleep(LEG_GAP)

    print("", flush=True)
    if args.dry:
        print("DRY RUN — nothing moved.", flush=True)
    else:
        print("standing. all six legs at the standing pose.", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())