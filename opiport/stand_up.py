#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""stand_up.py — bring the hexapod to its standing pose, gradually.

Computes the same joint angles control.py would for leg_positions [140, 0, 0],
then ramps every channel from its CURRENT position to the target one degree at
a time. No servo ever jumps to position.

    python3 stand_up.py             # dry run: targets vs current
    python3 stand_up.py --arm       # move
    python3 stand_up.py --arm --leg leg1    # one leg only
"""
import argparse
import math
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from hal import get_i2c_bus, make_gpio_out, gpio_map

L1, L2, L3 = 33, 90, 110

# leg -> (yaw_ch, lift_ch, knee_ch)
LEGS = [
    ("leg1", 15, 14, 13),
    ("leg2", 12, 11, 10),
    ("leg3", 9, 8, 31),
    ("leg6", 16, 17, 18),
    ("leg5", 19, 20, 21),
    ("leg4", 22, 23, 27),
]

STEP_DELAY = 0.010


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def coord_to_angle(x, y, z):
    """Mirrors control.coordinate_to_angle exactly."""
    a = math.pi / 2 - math.atan2(z, y)
    x3 = 0
    x4 = L1 * math.sin(a)
    x5 = L1 * math.cos(a)
    l23 = math.sqrt((z - x5) ** 2 + (y - x4) ** 2 + (x - x3) ** 2)
    w = _clamp((x - x3) / l23, -1, 1)
    v = _clamp((L2 * L2 + l23 * l23 - L3 * L3) / (2 * L2 * l23), -1, 1)
    u = _clamp((L2 ** 2 + L3 ** 2 - l23 ** 2) / (2 * L3 * L2), -1, 1)
    b = math.asin(round(w, 2)) - math.acos(round(v, 2))
    c = math.pi - math.acos(round(u, 2))
    return round(math.degrees(a)), round(math.degrees(b)), round(math.degrees(c))


def standing_targets(leg_pos=(140, 0, 0)):
    """[(legname, yaw_ch, yaw, lift_ch, lift, knee_ch, knee), ...]"""
    out = []
    a, b, c = coord_to_angle(-leg_pos[2], leg_pos[0], leg_pos[1])
    for idx, (name, ych, lch, kch) in enumerate(LEGS):
        yaw = _clamp(a, 0, 180)
        if idx < 3:                       # legs 1-3
            lift = _clamp(90 - b, 0, 180)
            knee = _clamp(c, 0, 180)
        else:                             # legs 4-6 mirrored
            lift = _clamp(90 + b, 0, 180)
            knee = _clamp(180 - c, 0, 180)
        out.append((name, ych, yaw, lch, lift, kch, knee))
    return out


bus = get_i2c_bus(1)


def _addr(ch):
    return (0x41, ch) if ch < 16 else (0x40, ch - 16)


def read_angle(ch):
    addr, c = _addr(ch)
    r = 0x06 + 4 * c
    off = (bus.read_byte_data(addr, r + 3) << 8) | bus.read_byte_data(addr, r + 2)
    if off >= 4096:
        return None
    return (off * 20000.0 / 4096.0 - 500.0) / 2000.0 * 180.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", action="store_true")
    ap.add_argument("--leg", default=None)
    ap.add_argument("--fast", action="store_true")
    args = ap.parse_args()

    delay = 0.005 if args.fast else STEP_DELAY
    targets = standing_targets()
    if args.leg:
        targets = [t for t in targets if t[0] == args.leg]
        if not targets:
            print("no such leg:", args.leg)
            return 2

    print("standing pose targets (leg_positions [140,0,0]):")
    for name, ych, y, lch, l, kch, k in targets:
        cy, cl, ck = read_angle(ych), read_angle(lch), read_angle(kch)
        fmt = lambda v: "off" if v is None else "%.0f" % v
        print("  %-5s ch%-2d %3d->%-3d (now %-4s)  ch%-2d %3d->%-3d (now %-4s)  ch%-2d %3d->%-3d (now %-4s)"
              % (name, ych, y, y, fmt(cy), lch, l, l, fmt(cl), kch, k, k, fmt(ck)))

    if not args.arm:
        print("\nDRY RUN. Nothing moved. Add --arm to stand up.")
        return 0

    pins = gpio_map()
    gate = make_gpio_out(pins["servo_power_gate"])
    gate.off()                          # off = power ENABLED
    time.sleep(0.4)
    print("\nservo power ON")

    s = Servo()
    for name, ych, y, lch, l, kch, k in targets:
        print("  %s ..." % name, flush=True)
        plan = [(ych, y), (lch, l), (kch, k)]
        cur = {ch: read_angle(ch) for ch, _ in plan}
        # A channel that is OFF has no known position. Assume the assembly
        # reference (90) rather than the target, so the move is a real ramp
        # instead of an instant jump.
        start = {ch: (cur[ch] if cur[ch] is not None else 90.0) for ch, _ in plan}
        diffs = [abs(t - start[ch]) for ch, t in plan]
        steps = int(max(1, round(max(diffs))))
        for i in range(1, steps + 1):
            for ch, t in plan:
                c0 = start[ch]
                s.set_servo_angle(ch, int(round(c0 + (t - c0) * i / steps)))
            time.sleep(delay)
        for ch, t in plan:                 # land exactly on target
            s.set_servo_angle(ch, t)
        time.sleep(0.05)
    print("\nstanding. all six legs at [140,0,0].")
    print("power stays on; legs hold the stance.")
    return 0


if __name__ == "__main__":
    sys.exit(main())