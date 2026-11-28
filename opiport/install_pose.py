#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""install_pose.py — the Freenove servo.py __main__ install pose, exactly.

This is the pose the manual requires BEFORE fitting the horns. From
freenove-src/Code/Server/servo.py:

    for i in range(32):
        if i in [10, 13, 31]:      set_servo_angle(i, 10)    # near knees
        elif i in [18, 21, 27]:    set_servo_angle(i, 170)   # far knees
        else:                      set_servo_angle(i, 90)    # everything else

If the legs do NOT come out straight and symmetric at this pose, the horns are on
the wrong spline teeth and must be re-seated. If they DO come out straight, the
hardware is correct and only software calibration is needed.

Channels 0 and 1 (head pan/tilt) are held at 90 and never moved.

    python3 install_pose.py --dry
    python3 install_pose.py
"""
import argparse
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from hal import get_i2c_bus

NEAR_KNEE = [10, 13, 31]
FAR_KNEE = [18, 21, 27]
ALL_LEG = [15, 14, 13, 12, 11, 10, 9, 8, 31, 16, 17, 18, 19, 20, 21, 22, 23, 27]

bus = get_i2c_bus(1)


def read_angle(ch):
    a, c = (0x41, ch) if ch < 16 else (0x40, ch - 16)
    r = 0x06 + 4 * c
    off = (bus.read_byte_data(a, r + 3) << 8) | bus.read_byte_data(a, r + 2)
    if off >= 4096:
        return None
    return round((off * 20000.0 / 4096.0 - 500.0) / 2000.0 * 180.0, 1)


def target_for(ch):
    if ch in NEAR_KNEE:
        return 10.0
    if ch in FAR_KNEE:
        return 170.0
    return 90.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args()

    print("Freenove install pose (servo.py __main__):")
    print("  near knees (10,13,31) -> 10 deg")
    print("  far  knees (18,21,27) -> 170 deg")
    print("  everything else       -> 90 deg")
    print()
    for ch in ALL_LEG:
        cur = read_angle(ch)
        print("  ch%-2d  now %-6s -> %5.1f"
              % (ch, ("%.1f" % cur) if cur is not None else "off", target_for(ch)))

    if args.dry:
        print("\nDRY RUN — nothing moved.")
        return 0

    s = Servo()
    cur = {ch: read_angle(ch) for ch in ALL_LEG}

    print("\nmoving all 18 leg channels at once, 1.5 deg steps")
    maxd = 0.0
    for ch in ALL_LEG:
        t = target_for(ch)
        c0 = cur[ch] if cur[ch] is not None else t
        maxd = max(maxd, abs(t - c0))
    steps = max(1, int(maxd / 1.5))
    print("  %d steps (~%.1fs)" % (steps, steps * 0.02))

    for i in range(steps + 1):
        frac = i / steps
        for ch in ALL_LEG:
            t = target_for(ch)
            c0 = cur[ch] if cur[ch] is not None else t
            s.set_servo_angle(ch, int(round(c0 + (t - c0) * frac)))
        time.sleep(0.02)

    for ch in ALL_LEG:
        s.set_servo_angle(ch, int(round(target_for(ch))))
    time.sleep(0.8)

    print("\nfinal:")
    for name, chs in (("near knee", NEAR_KNEE), ("far knee", FAR_KNEE),
                      ("yaw", [15, 12, 9, 16, 19, 22]),
                      ("lift near", [14, 11, 8]), ("lift far", [17, 20, 23])):
        print("  %-10s %s" % (name, " ".join("%5.1f" % (read_angle(c) or -1)
                                             for c in chs)))
    print("\nNow look at the robot: are all six legs straight and symmetric?")
    return 0


if __name__ == "__main__":
    sys.exit(main())
