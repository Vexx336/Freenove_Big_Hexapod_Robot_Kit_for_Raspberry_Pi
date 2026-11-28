#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""step_rotate.py — tripod-gait rotation with PER-LEG lift offsets.

MEASURED PLATFORM GEOMETRY (2026-11-27):
The legs splay sideways, so at the standing pose every leg plane is nearly
horizontal. Verified by forward kinematics against the real calibration:

  * KNEE raises the foot by 0.0 mm at this stance. It only pulls the foot in/out.
  * LIFT sweeps in a horizontal plane; it does not raise the foot either.
  * YAW is the ONLY axis that raises a foot, and the sign/strength differ per leg
    because each horn is clamped at a different place and the legs are folded
    differently:

      leg1  +12 deg yaw -> +14.9 mm        leg6  +12 -> -8.7 mm (needs NEGATIVE)
      leg2  +12 deg yaw -> +13.3 mm        leg5  +12 -> -3.0 mm (needs NEGATIVE,
      leg3  +12 deg yaw -> +15.3 mm                  and only 0.25mm/deg - weakest)

So this script solves, per leg, for the yaw offset that produces the requested
clearance, and lifts each tripod with its own offsets.

Joint roles in the gait:
    yaw   -> foot HEIGHT
    lift  -> foot FORE/AFT swing (the "step" motion, done while airborne)

    python3 step_rotate.py --dry
    python3 step_rotate.py --cycles 2 --clear 12 --swing 8
"""
import argparse
import json
import math
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from hal import get_i2c_bus

CAL_PATH = "/opt/hexapod/calibration.json"

L1, L2, L3 = 33, 90, 110

CH = {
    "leg1": {"yaw": 15, "lift": 14, "knee": 13},
    "leg2": {"yaw": 12, "lift": 11, "knee": 10},
    "leg3": {"yaw": 9,  "lift": 8,  "knee": 31},
    "leg6": {"yaw": 16, "lift": 17, "knee": 18},
    "leg5": {"yaw": 19, "lift": 20, "knee": 21},
    "leg4": {"yaw": 22, "lift": 23, "knee": 27},
}
ORDER = ["leg1", "leg2", "leg3", "leg6", "leg5", "leg4"]
TRIPOD_A = ["leg1", "leg3", "leg5"]
TRIPOD_B = ["leg2", "leg4", "leg6"]

STEP = 1.0
DWELL = 0.09
SETTLE = 0.40
MAX_OFFSET = 26.0          # never twist a yaw joint further than this

bus = get_i2c_bus(1)


def tip_z(yaw, lift, knee):
    a = math.radians(yaw)
    bb = math.radians(lift)
    cc = math.radians(knee)
    return (L3 * math.cos(a) * math.cos(bb + cc)
            + L2 * math.cos(a) * math.cos(bb)
            + L1 * math.cos(a))


def solve_offset(lift, knee, clearance):
    """Yaw offset (deg, signed) giving `clearance` mm of foot height.

    If the leg physically cannot reach `clearance`, return the offset that gets
    the closest (i.e. its true maximum) so we never silently give up on a leg.
    """
    base = 90.0
    for sign in (+1, -1):
        for mag in [x * 0.5 for x in range(1, int(MAX_OFFSET * 2) + 1)]:
            y = base + sign * mag
            if tip_z(y, lift, knee) >= clearance:
                return sign * mag
    # unreachable: find the best achievable anywhere in range
    best_off, best_z = 0.0, tip_z(base, lift, knee)
    for mag in [x * 0.5 for x in range(0, int(MAX_OFFSET * 2) + 1)]:
        for sign in (+1, -1):
            y = base + sign * mag
            if not (0 <= y <= 180):
                continue
            v = tip_z(y, lift, knee)
            if v > best_z:
                best_z, best_off = v, sign * mag
    return best_off


def read_angle(ch):
    a, c = (0x41, ch) if ch < 16 else (0x40, ch - 16)
    r = 0x06 + 4 * c
    off = (bus.read_byte_data(a, r + 3) << 8) | bus.read_byte_data(a, r + 2)
    if off >= 4096:
        return None
    return (off * 20000.0 / 4096.0 - 500.0) / 2000.0 * 180.0


def move_group(servo, legs, role, to_map, dwell=DWELL, ramp_from=None):
    cur = ramp_from or {leg: read_angle(CH[leg][role]) for leg in legs}
    deltas = [abs(to_map[leg] - cur[leg]) for leg in legs if cur[leg] is not None]
    if not deltas:
        return
    steps = max(1, int(max(deltas) / STEP))
    for i in range(1, steps + 1):
        frac = i / steps
        for leg in legs:
            f = cur[leg]
            t = to_map[leg]
            if f is None:
                servo.set_servo_angle(CH[leg][role], int(round(t)))
            else:
                servo.set_servo_angle(CH[leg][role], int(round(f + (t - f) * frac)))
        time.sleep(dwell)
    for leg in legs:
        servo.set_servo_angle(CH[leg][role], int(round(to_map[leg])))
    time.sleep(SETTLE)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cycles", type=int, default=1)
    ap.add_argument("--clear", type=float, default=12.0,
                    help="target foot clearance in mm")
    ap.add_argument("--swing", type=float, default=8.0,
                    help="lift degrees of fore/aft swing while airborne")
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args()

    cal = json.load(open(CAL_PATH))
    stand = cal["pose_standing"]

    base_lift = {leg: stand[leg]["lift_deg"] for leg in CH}
    base_knee = {leg: stand[leg]["knee_deg"] for leg in CH}

    offsets = {}
    print("per-leg yaw offsets for %.0f mm clearance:" % args.clear)
    for leg in ORDER:
        off = solve_offset(base_lift[leg], base_knee[leg], args.clear)
        offsets[leg] = off
        achieved = tip_z(90 + off, base_lift[leg], base_knee[leg])
        print("  %-5s offset %+6.1f deg  ->  %+5.1f mm  (yaw %.1f)"
              % (leg, off, achieved, 90 + off))

    print("\ntripod A = %s   tripod B = %s" % (TRIPOD_A, TRIPOD_B))

    if args.dry:
        print("\nDRY RUN — nothing moved.")
        return 0

    servo = Servo()

    print("\n  parking at pose_standing")
    move_group(servo, list(CH), "lift", base_lift, dwell=DWELL * 1.5)

    def tripod_step(legs, sign):
        up = {leg: 90.0 + offsets[leg] for leg in legs}
        print("    raise   %s" % ",".join(legs), flush=True)
        move_group(servo, legs, "yaw", up)

        sw = {leg: base_lift[leg] + sign * args.swing for leg in legs}
        print("    swing   %s  (lift %+.0f)" % (",".join(legs), sign * args.swing),
              flush=True)
        move_group(servo, legs, "lift", sw)

        down = {leg: 90.0 for leg in legs}
        print("    lower   %s" % ",".join(legs), flush=True)
        move_group(servo, legs, "yaw", down)

    for cyc in range(args.cycles):
        print("\n  === cycle %d/%d ===" % (cyc + 1, args.cycles))
        tripod_step(TRIPOD_A, +1)
        tripod_step(TRIPOD_B, -1)

        print("    reset", flush=True)
        move_group(servo, list(CH), "lift", base_lift, dwell=DWELL * 1.5)
        move_group(servo, list(CH), "yaw", {leg: 90.0 for leg in CH}, dwell=DWELL)

    print("\ndone. %d cycle(s)." % args.cycles)
    return 0


if __name__ == "__main__":
    sys.exit(main())