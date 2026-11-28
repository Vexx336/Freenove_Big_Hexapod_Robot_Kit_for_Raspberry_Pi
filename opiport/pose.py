#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pose.py — restore a saved hexapod pose, one joint at a time, safely.

Reads calibration.json and drives the robot to whichever pose you name. Always
ramps in small steps; never jumps. Only touches the channels for the pose given.

    python3 pose.py list                  # show saved poses
    python3 pose.py show planted          # print target vs current
    python3 pose.py go planted            # move to it
    python3 pose.py go planted --relax    # move, then de-energize
    python3 pose.py go body_raised

Why this exists: the servo horns are not at identical spline teeth, so the stock
`point.txt` (all legs 140/0/0) does NOT produce a level stand. The values in
calibration.json were found by hand with all six feet confirmed planted.
"""
import argparse
import json
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from hal import get_i2c_bus

CAL_PATH = "/opt/hexapod/calibration.json"
STEP = 1.5
DWELL = 0.20
JOINT_GAP = 0.6

# leg -> {yaw, lift, knee} channel numbers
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


def load():
    with open(CAL_PATH) as f:
        return json.load(f)


def resolve(cal, pose_name):
    """Return {leg: {yaw,lift,knee}} in degrees for the named pose."""
    if pose_name not in cal or not isinstance(cal[pose_name], dict):
        raise KeyError(pose_name)
    pose = cal[pose_name]
    out = {}
    for leg in ORDER:
        if leg not in pose:
            raise KeyError("%s missing %s" % (pose_name, leg))
        entry = pose[leg]
        out[leg] = {
            "yaw": entry.get("yaw_deg", 90.0),
            "lift": entry["lift_deg"],
            "knee": entry["knee_deg"],
        }
    return out


def ramp(servo, ch, frm, to, label):
    if frm is None:
        servo.set_servo_angle(ch, int(round(to)))
        print("    %-5s ch%-2d off -> %.1f" % (label, ch, to), flush=True)
        time.sleep(JOINT_GAP)
        return
    delta = to - frm
    if abs(delta) < 1:
        print("    %-5s ch%-2d already at %.1f" % (label, ch, to), flush=True)
        return
    steps = max(1, int(abs(delta) / STEP))
    print("    %-5s ch%-2d %.1f -> %.1f (%d steps)" % (label, ch, frm, to, steps),
          flush=True)
    for i in range(1, steps + 1):
        servo.set_servo_angle(ch, int(round(frm + delta * i / steps)))
        time.sleep(DWELL)
    servo.set_servo_angle(ch, int(round(to)))
    time.sleep(JOINT_GAP)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=["list", "show", "go"])
    ap.add_argument("pose", nargs="?")
    ap.add_argument("--relax", action="store_true")
    args = ap.parse_args()

    cal = load()

    if args.action == "list":
        print("saved poses:")
        for k, v in cal.items():
            if k.startswith("_") or not isinstance(v, dict):
                continue
            if "leg1" in v:
                print("  %-20s %s" % (k, ", ".join(sorted(v))))
        return 0

    if not args.pose:
        print("need a pose name; try: python3 pose.py list")
        return 2

    try:
        target = resolve(cal, args.pose)
    except KeyError as e:
        print("unknown or incomplete pose: %s" % e)
        return 2

    print("pose: %s" % args.pose)
    print("  leg    yaw      lift     knee     (target / current)")
    for leg in ORDER:
        t = target[leg]
        cy = read_angle(CH[leg]["yaw"])
        cl = read_angle(CH[leg]["lift"])
        ck = read_angle(CH[leg]["knee"])
        f = lambda v: "off" if v is None else "%.1f" % v
        print("  %-5s %5.1f/%-6s %6.1f/%-6s %6.1f/%-6s"
              % (leg, t["yaw"], f(cy), t["lift"], f(cl), t["knee"], f(ck)))

    if args.action == "show":
        return 0

    servo = Servo()
    for leg in ORDER:
        print("  -> %s" % leg, flush=True)
        for role in ("yaw", "lift", "knee"):
            ch = CH[leg][role]
            ramp(servo, ch, read_angle(ch), target[leg][role], role)
        time.sleep(0.4)

    if args.relax:
        servo.relax()
        print("\nrelaxed.")
    else:
        print("\nat %s and holding." % args.pose)
    return 0


if __name__ == "__main__":
    sys.exit(main())