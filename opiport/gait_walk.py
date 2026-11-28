#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gait_walk.py — tripod stepping from the LIVE pose, no FK model.

Deliberately does NOT read pose_standing (bad baseline) and does NOT use the
forward-kinematics clearance solver (untrusted). It reads the servo registers as
they are right now and steps relative to that.

Lift convention (empirically confirmed 2026-11-27):
    NEAR legs (1,2,3): foot goes UP when lift angle INCREASES
    FAR  legs (4,5,6): foot goes UP when lift angle DECREASES

Gait: tripod A lifts and swings, plants; tripod B lifts and swings, plants.

    python3 gait_walk.py --dry
    python3 gait_walk.py --swing 8 --cycles 1
"""
import argparse
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from hal import get_i2c_bus

bus = get_i2c_bus(1)

CH = {
    "leg1": (15, 14, 13), "leg2": (12, 11, 10), "leg3": (9, 8, 31),
    "leg6": (16, 17, 18), "leg5": (19, 20, 21), "leg4": (22, 23, 27),
}
NEAR = ["leg1", "leg2", "leg3"]
FAR = ["leg4", "leg5", "leg6"]
TRIPOD_A = ["leg1", "leg3", "leg5"]
TRIPOD_B = ["leg2", "leg4", "leg6"]

STEP = 1.0
DWELL = 0.10


from pca_state import read_channel as _read_channel


def read_angle(ch):
    """Decode one channel via the canonical reader (flag bits tested BEFORE masking).

    The local copy this replaces masked with 0xFFF first, destroying the
    FULL-ON/FULL-OFF bit: a channel in reset decoded to off=0 -> -45.0 deg, and
    the on_h guard could never catch a full-off. Returns None for any non-pulse
    state and never invents an angle.
    """
    return _read_channel(bus, ch)["angle"]


def ramp(servo, chs, targets, cur, dwell=DWELL):
    """Ramp a set of channels from cur to targets in STEP-degree increments."""
    deltas = [abs(targets[c] - cur[c]) for c in chs if cur[c] is not None]
    if not deltas:
        return
    steps = max(1, int(round(max(deltas) / STEP)))
    for i in range(1, steps + 1):
        f = i / steps
        for c in chs:
            if cur[c] is None:
                continue
            v = cur[c] + (targets[c] - cur[c]) * f
            servo.set_servo_angle(c, int(round(max(1.0, min(179.0, v)))))
        time.sleep(dwell)


def lift_tripod(servo, legs, direction, amount, base_lift):
    """direction=+1 raises the feet, -1 plants them."""
    tgt, cur = {}, {}
    for leg in legs:
        c = CH[leg][1]
        cur[c] = read_angle(c)
        if cur[c] is None:
            continue
        s = +1 if leg in NEAR else -1     # near: up = +, far: up = -
        tgt[c] = base_lift[leg] + s * direction * amount
    ramp(servo, list(tgt), tgt, cur)


def swing_yaw(servo, legs, base_yaw, delta):
    tgt, cur = {}, {}
    for leg in legs:
        c = CH[leg][0]
        cur[c] = read_angle(c)
        if cur[c] is None:
            continue
        tgt[c] = base_yaw[leg] + delta
    ramp(servo, list(tgt), tgt, cur)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--swing", type=float, default=8.0, help="yaw swing degrees")
    ap.add_argument("--lift", type=float, default=12.0, help="foot lift degrees")
    ap.add_argument("--cycles", type=int, default=1)
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args()

    base_lift, base_yaw = {}, {}
    for leg in CH:
        base_lift[leg] = read_angle(CH[leg][1])
        base_yaw[leg] = read_angle(CH[leg][0])

    print("live base pose (read from registers):")
    bad = 0
    for leg in CH:
        if base_lift[leg] is None or base_yaw[leg] is None:
            print("  %-5s NOT DRIVING - abort" % leg)
            bad += 1
            continue
        print("  %-5s yaw %6.1f  lift %6.1f" % (leg, base_yaw[leg], base_lift[leg]))
    if bad:
        print("\n%d legs not driving. Energise the pose first." % bad)
        return 1

    print("\nplan: %d cycle(s), lift %.1f deg, yaw swing %.1f deg"
          % (args.cycles, args.lift, args.swing))
    print("  tripod A: %s" % ", ".join(TRIPOD_A))
    print("  tripod B: %s" % ", ".join(TRIPOD_B))
    if args.dry:
        print("\nDRY RUN.")
        return 0

    s = Servo()
    for cyc in range(args.cycles):
        print("\n-- cycle %d --" % (cyc + 1))

        print("  A: lift feet")
        lift_tripod(s, TRIPOD_A, +1, args.lift, base_lift)
        print("  A: swing yaw +%.1f" % args.swing)
        swing_yaw(s, TRIPOD_A, base_yaw, +args.swing)
        print("  A: plant feet")
        lift_tripod(s, TRIPOD_A, -1, args.lift, base_lift)
        time.sleep(0.25)

        print("  B: lift feet")
        lift_tripod(s, TRIPOD_B, +1, args.lift, base_lift)
        print("  B: swing yaw -%.1f" % args.swing)
        swing_yaw(s, TRIPOD_B, base_yaw, -args.swing)
        print("  B: plant feet")
        lift_tripod(s, TRIPOD_B, -1, args.lift, base_lift)
        time.sleep(0.25)

        # bodies rotate: return yaws to base while planted
        print("  planted: unwind yaw to base")
        swing_yaw(s, TRIPOD_A, base_yaw, 0.0)
        swing_yaw(s, TRIPOD_B, base_yaw, 0.0)

    print("\nfinal state:")
    for leg in CH:
        print("  %-5s yaw %6.1f  lift %6.1f"
              % (leg, read_angle(CH[leg][0]) or -1, read_angle(CH[leg][1]) or -1))
    return 0


if __name__ == "__main__":
    sys.exit(main())