#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""body_height.py — raise/lower the whole body by moving all 18 leg joints together.

Uses control.py's exact geometry (L1=33, L2=90, L3=110, y=140 radial). The `z`
parameter of leg_positions is negated before coordinate_to_angle, so a NEGATIVE
stored z means the body sits lower over the feet (legs extended = "standing up").

  z =    0  -> lift 157/23, knee 116/64   (neutral, legs folded under)
  z =  -30  -> lift 139/40, knee 114/66   (body lowered, legs extended)

All 18 joints ramp together in small steps so the pack never sees a surge.

    python3 body_height.py --to -30
    python3 body_height.py --to -30 --dry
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
RADIAL = 140

LEGS = {
    "leg1": (15, 14, 13), "leg2": (12, 11, 10), "leg3": (9, 8, 31),
    "leg6": (16, 17, 18), "leg5": (19, 20, 21), "leg4": (22, 23, 27),
}
ORDER = ["leg1", "leg2", "leg3", "leg6", "leg5", "leg4"]
NEAR = {"leg1", "leg2", "leg3"}

STEP = 1.5
DWELL = 0.20
GROUP_GAP = 0.9


def cl(v, lo, hi):
    return max(lo, min(hi, v))


def coord_to_angle(x, y, z):
    a = math.pi / 2 - math.atan2(z, y)
    x3, x4, x5 = 0, L1 * math.sin(a), L1 * math.cos(a)
    l23 = math.sqrt((z - x5) ** 2 + (y - x4) ** 2 + (x - x3) ** 2)
    w = cl((x - x3) / l23, -1, 1)
    v = cl((L2 * L2 + l23 * l23 - L3 * L3) / (2 * L2 * l23), -1, 1)
    u = cl((L2 ** 2 + L3 ** 2 - l23 ** 2) / (2 * L3 * L2), -1, 1)
    b = math.asin(round(w, 2)) - math.acos(round(v, 2))
    c = math.pi - math.acos(round(u, 2))
    return math.degrees(a), math.degrees(b), math.degrees(c)


def pose(z):
    """Return {leg: (yaw, lift, knee)} for a given stored z."""
    a, b, c = coord_to_angle(-z, RADIAL, 0)
    out = {}
    for leg in ORDER:
        yaw = cl(a, 0, 180)
        if leg in NEAR:
            out[leg] = (yaw, cl(90 - b, 0, 180), cl(c, 0, 180))
        else:
            out[leg] = (yaw, cl(90 + b, 0, 180), cl(180 - c, 0, 180))
    return out


bus = get_i2c_bus(1)


def read_angle(ch):
    a, c = (0x41, ch) if ch < 16 else (0x40, ch - 16)
    r = 0x06 + 4 * c
    off = (bus.read_byte_data(a, r + 3) << 8) | bus.read_byte_data(a, r + 2)
    if off >= 4096:
        return None
    return (off * 20000.0 / 4096.0 - 500.0) / 2000.0 * 180.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--to", type=float, required=True)
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args()

    target = pose(args.to)
    print("target pose for z = %+.0f" % args.to)
    for leg in ORDER:
        y, l, k = target[leg]
        print("  %-5s yaw %5.1f  lift %5.1f  knee %5.1f" % (leg, y, l, k))

    if args.dry:
        print("\nDRY RUN — nothing moved.")
        return 0

    # Collect current angles, then move each joint in small synchronised steps.
    plan = []      # (leg, role, ch, current, target)
    for leg in ORDER:
        ych, lch, kch = LEGS[leg]
        for role, ch, tgt in (("yaw", ych, target[leg][0]),
                              ("lift", lch, target[leg][1]),
                              ("knee", kch, target[leg][2])):
            cur = read_angle(ch)
            plan.append((leg, role, ch, cur, tgt))

    unknown = [p for p in plan if p[3] is None]
    if unknown:
        print("\nWARNING: %d channel(s) read 'off' — their position is unknown."
              % len(unknown))
        for leg, role, ch, _, tgt in unknown:
            print("  %s %s ch%d -> %.1f" % (leg, role, ch, tgt))

    print("\nmoving all 18 joints to z = %+.0f in %.1f deg steps" % (args.to, STEP))
    s = Servo()

    max_delta = 0.0
    for leg, role, ch, cur, tgt in plan:
        if cur is not None:
            max_delta = max(max_delta, abs(tgt - cur))
    steps = max(1, int(max_delta / STEP))
    print("  %d steps, ~%.1fs" % (steps, steps * DWELL))

    for i in range(1, steps + 1):
        frac = i / steps
        for leg, role, ch, cur, tgt in plan:
            if cur is None:
                continue
            ang = cur + (tgt - cur) * frac
            s.set_servo_angle(ch, int(round(ang)))
        time.sleep(DWELL)

    # land exactly
    for leg, role, ch, cur, tgt in plan:
        s.set_servo_angle(ch, int(round(tgt)))
    time.sleep(0.5)

    print("\ndone. body at z = %+.0f" % args.to)
    for leg in ORDER:
        ych, lch, kch = LEGS[leg]
        print("  %-5s lift %.1f  knee %.1f"
              % (leg, read_angle(lch) or -1, read_angle(kch) or -1))
    return 0


if __name__ == "__main__":
    sys.exit(main())