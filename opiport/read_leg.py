#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""read_leg.py — report one leg's current joint angles, for hand-calibration.

Workflow: servos relaxed, Doc pushes a leg down until the foot touches the desk,
then reads the horn positions. Repeat per leg. The collected numbers become the
standing pose.

    python3 read_leg.py leg1
    python3 read_leg.py all
"""
import sys

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from hal import get_i2c_bus

CH = {
    "leg1": (15, 14, 13), "leg2": (12, 11, 10), "leg3": (9, 8, 31),
    "leg6": (16, 17, 18), "leg5": (19, 20, 21), "leg4": (22, 23, 27),
}
ORDER = ["leg1", "leg2", "leg3", "leg6", "leg5", "leg4"]

bus = get_i2c_bus(1)


def read_angle(ch):
    a, c = (0x41, ch) if ch < 16 else (0x40, ch - 16)
    r = 0x06 + 4 * c
    off = (bus.read_byte_data(a, r + 3) << 8) | bus.read_byte_data(a, r + 2)
    if off >= 4096:
        return None
    return round((off * 20000.0 / 4096.0 - 500.0) / 2000.0 * 180.0, 1)


def main():
    if len(sys.argv) < 2:
        print("usage: read_leg.py leg1 | all")
        return 2
    legs = ORDER if sys.argv[1] == "all" else [sys.argv[1]]
    for leg in legs:
        if leg not in CH:
            print("unknown leg: %s" % leg)
            continue
        y, l, k = CH[leg]
        ang = [read_angle(c) for c in (y, l, k)]
        if all(a is None for a in ang):
            print("%-5s  all channels OFF (relaxed). Angle is stale - energize "
                  "the leg first, then read." % leg)
            continue
        fmt = lambda a: "off" if a is None else "%6.1f" % a
        print("%-5s  yaw ch%-2d %s   lift ch%-2d %s   knee ch%-2d %s"
              % (leg, y, fmt(ang[0]), l, fmt(ang[1]), k, fmt(ang[2])))
    return 0


if __name__ == "__main__":
    sys.exit(main())