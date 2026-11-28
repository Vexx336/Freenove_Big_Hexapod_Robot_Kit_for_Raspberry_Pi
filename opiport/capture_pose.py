#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""capture_pose.py — save the robot's CURRENT live joint angles as a named pose.

Reads the PCA9685 registers directly, so whatever is physically on the bench is
exactly what gets saved. No transcription, no hand-typed numbers, no formulas.

    python3 capture_pose.py --name pose_resting --note "belly flat, all six down"
    python3 capture_pose.py --name pose_resting --dry     # show what it would save

Existing poses are preserved. Re-using a name overwrites only that pose.
"""
import argparse
import json
import shutil
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from hal import get_i2c_bus

CAL_PATH = "/opt/hexapod/calibration.json"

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
    return round((off * 20000.0 / 4096.0 - 500.0) / 2000.0 * 180.0, 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True)
    ap.add_argument("--note", default="")
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args()

    pose = {}
    off_channels = []
    print("reading live registers:")
    for leg in ORDER:
        entry = {}
        for role in ("yaw", "lift", "knee"):
            ch = CH[leg][role]
            ang = read_angle(ch)
            if ang is None:
                off_channels.append("%s %s (ch%d)" % (leg, role, ch))
                entry[role] = None
            entry[role + "_deg"] = ang
        pose[leg] = entry
        print("  %-5s yaw %6.1f   lift %6.1f   knee %6.1f"
              % (leg,
                 pose[leg]["yaw_deg"] if pose[leg]["yaw_deg"] is not None else -1,
                 pose[leg]["lift_deg"] if pose[leg]["lift_deg"] is not None else -1,
                 pose[leg]["knee_deg"] if pose[leg]["knee_deg"] is not None else -1))

    if off_channels:
        print("\nREFUSING to save: %d channel(s) read OFF, so their position is"
              % len(off_channels))
        print("unknown. Energize them first (they hold a real angle only while")
        print("driven), then capture again:")
        for c in off_channels:
            print("  %s" % c)
        return 2

    for leg in ORDER:
        pose[leg]["yaw"] = CH[leg]["yaw"]
        pose[leg]["lift"] = CH[leg]["lift"]
        pose[leg]["knee"] = CH[leg]["knee"]

    if args.note:
        pose["_comment"] = args.note
    pose["_captured"] = time.strftime("%Y-%m-%d %H:%M:%S")

    if args.dry:
        print("\nDRY RUN — would save pose '%s'" % args.name)
        print(json.dumps(pose, indent=2))
        return 0

    with open(CAL_PATH) as f:
        cal = json.load(f)

    backup = CAL_PATH + ".bak"
    shutil.copy2(CAL_PATH, backup)

    existed = args.name in cal
    cal[args.name] = pose

    with open(CAL_PATH, "w") as f:
        json.dump(cal, f, indent=2)
        f.write("\n")

    print("\n%s pose '%s' in %s (backup: %s)"
          % ("overwrote" if existed else "saved new", args.name, CAL_PATH, backup))
    print("restore with: python3 /opt/hexapod/pose.py go %s" % args.name)
    return 0


if __name__ == "__main__":
    sys.exit(main())