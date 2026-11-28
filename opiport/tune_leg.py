#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tune_leg.py — empirically lift ONE leg's foot and hold it, for eyeball tuning.

No forward kinematics, no assumptions about which axis does what. It just moves
the named joint on one leg by a signed delta from the current position and holds,
so Doc can look at the foot and say "clear" or "still scraping".

    python3 tune_leg.py leg5 lift +10        # raise/lower leg5's lift joint by 10
    python3 tune_leg.py leg5 yaw +8
    python3 tune_leg.py leg5 knee -6
    python3 tune_leg.py leg5 show            # print its three angles
    python3 tune_leg.py all show

The result of each successful test should be recorded in lift_offsets.json so the
gait can use per-leg values instead of pretending the legs are identical.
"""
import argparse
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from hal import get_i2c_bus

CH = {
    "leg1": {"yaw": 15, "lift": 14, "knee": 13},
    "leg2": {"yaw": 12, "lift": 11, "knee": 10},
    "leg3": {"yaw": 9,  "lift": 8,  "knee": 31},
    "leg6": {"yaw": 16, "lift": 17, "knee": 18},
    "leg5": {"yaw": 19, "lift": 20, "knee": 21},
    "leg4": {"yaw": 22, "lift": 23, "knee": 27},
}
ORDER = ["leg1", "leg2", "leg3", "leg6", "leg5", "leg4"]

bus = get_i2c_bus(1)


def read_angle(ch):
    a, c = (0x41, ch) if ch < 16 else (0x40, ch - 16)
    r = 0x06 + 4 * c
    off = (bus.read_byte_data(a, r + 3) << 8) | bus.read_byte_data(a, r + 2)
    if off >= 4096:
        return None
    return (off * 20000.0 / 4096.0 - 500.0) / 2000.0 * 180.0


def show(leg):
    d = CH[leg]
    print("%-5s  yaw(ch%-2d) %6.1f   lift(ch%-2d) %6.1f   knee(ch%-2d) %6.1f"
          % (leg, d["yaw"], read_angle(d["yaw"]) or -1,
             d["lift"], read_angle(d["lift"]) or -1,
             d["knee"], read_angle(d["knee"]) or -1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("leg")
    ap.add_argument("joint", choices=["yaw", "lift", "knee", "show"])
    ap.add_argument("delta", nargs="?", type=float, default=0.0)
    ap.add_argument("--hold", type=float, default=6.0,
                    help="seconds to hold the moved position")
    args = ap.parse_args()

    legs = ORDER if args.leg == "all" else [args.leg]
    for leg in legs:
        if leg not in CH:
            print("unknown leg:", leg)
            return 2

    if args.joint == "show":
        for leg in legs:
            show(leg)
        return 0

    ch = CH[args.leg][args.joint]
    cur = read_angle(ch)
    if cur is None:
        print("%s %s (ch%d) reads OFF — cannot tune an unpowered channel"
              % (args.leg, args.joint, ch))
        return 2

    target = max(0.0, min(180.0, cur + args.delta))
    print("%s %s ch%d: %.1f -> %.1f" % (args.leg, args.joint, ch, cur, target))

    s = Servo()
    steps = max(1, int(abs(target - cur)))
    for i in range(1, steps + 1):
        s.set_servo_angle(ch, int(round(cur + (target - cur) * i / steps)))
        time.sleep(0.08)
    s.set_servo_angle(ch, int(round(target)))

    print("holding %.0fs — look at the foot" % args.hold)
    time.sleep(args.hold)
    print("still at %.1f. Say 'clear' or give another delta." % read_angle(ch))
    return 0


if __name__ == "__main__":
    sys.exit(main())