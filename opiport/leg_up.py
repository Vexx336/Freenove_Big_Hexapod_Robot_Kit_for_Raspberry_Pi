#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""leg_up.py — bring ONE leg from wherever it is to the standing pose, gently.

Designed around the latching over-current protector on the battery pack: never
moves more than one joint at a time, never jumps more than STEP degrees, and
dwells between steps so inrush settles.

    python3 leg_up.py leg1              # ramp leg1 to stand
    python3 leg_up.py leg1 --dry        # show plan only
    python3 leg_up.py all --slow        # all six, one leg at a time

Standing pose comes from control.py's leg_positions [140, 0, 0].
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

STEP = 3          # degrees per step
DWELL = 0.18      # seconds between steps
JOINT_GAP = 0.6   # settle time between joints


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
    a, b, c = coord_to_angle(0, 140, 0)      # leg_positions [140,0,0]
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


def ramp(servo, ch, frm, to, label, ref=90):
    """Ramp ch from frm -> to. If frm is unknown (channel was never driven, so
    its register reads 'off'), first bring it to the assembly reference (90,
    where every horn was zeroed) and only then go to the target. This avoids a
    blind jump to a far angle, which is what trips the pack's over-current
    protector."""
    if frm is None:
        print("    %-5s ch%-2d unknown -> %d, via reference %d" % (label, ch, to, ref),
              flush=True)
        _ramp_segments(servo, ch, ref, to, label)
        return
    if abs(to - frm) < 1:
        print("    %-5s ch%-2d already at %d" % (label, ch, to), flush=True)
        return
    _ramp_segments(servo, ch, frm, to, label)


def _ramp_segments(servo, ch, frm, to, label):
    delta = to - frm
    steps = int(abs(delta) / STEP) or 1
    print("    %-5s ch%-2d %d -> %d  (%d steps)" % (label, ch, frm, to, steps),
          flush=True)
    for i in range(1, steps + 1):
        ang = int(round(frm + delta * i / steps))
        servo.set_servo_angle(ch, ang)
        time.sleep(DWELL)
    servo.set_servo_angle(ch, to)
    time.sleep(JOINT_GAP)


def do_leg(servo, name, dry=False):
    ych, lch, kch = LEGS[name]
    ty, tl, tk = targets_for(name)
    plan = [("yaw", ych, ty), ("lift", lch, tl), ("knee", kch, tk)]
    print("  %s -> yaw %d  lift %d  knee %d" % (name, ty, tl, tk), flush=True)
    for label, ch, tgt in plan:
        cur = read_angle(ch)
        cur_s = "off" if cur is None else "%.0f" % cur
        if dry:
            print("    %-5s ch%-2d now %-4s -> %d" % (label, ch, cur_s, tgt),
                  flush=True)
        else:
            ramp(servo, ch, cur, tgt, label)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("leg", help="leg1..leg6 or 'all'")
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--slow", action="store_true", help="extra dwell")
    args = ap.parse_args()

    global DWELL, JOINT_GAP
    if args.slow:
        DWELL *= 2
        JOINT_GAP *= 2

    names = ORDER if args.leg == "all" else [args.leg]
    for n in names:
        if n not in LEGS:
            print("unknown leg:", n)
            return 2

    s = None if args.dry else Servo()
    for n in names:
        do_leg(s, n, dry=args.dry)
        if n != names[-1]:
            time.sleep(2.0)          # let the rail recover between legs
    print("\ndone." + ("  (dry run, nothing moved)" if args.dry else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())