#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""vendor_test.py — the Freenove tutorial's "test.py Servo" sequence, verbatim.

From Tutorial.pdf Chapter 3. The manual states the expected result:
  "the robot slowly rotates its six legs clockwise from the original straight
   state, and then lifts the legs up, and finally stands with the lower leg
   extended back. If the sequence of the movement of your robot is different,
   please check whether the wiring is correct."

This drives every leg joint through its full range, so it verifies wiring AND shows
the true neutral geometry. Requires S2 (LOAD) ON with D2 lit.

    python3 vendor_test.py --dry
    python3 vendor_test.py
"""
import argparse
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from hal import get_i2c_bus

YAW  = [15, 12, 9, 16, 19, 22]
LIFT_NEAR = [14, 11, 8]
LIFT_FAR  = [17, 20, 23]
KNEE_NEAR = [13, 10, 31]
KNEE_FAR  = [18, 21, 27]

bus = get_i2c_bus(1)


def read_angle(ch):
    a, c = (0x41, ch) if ch < 16 else (0x40, ch - 16)
    r = 0x06 + 4 * c
    off = (bus.read_byte_data(a, r + 3) << 8) | bus.read_byte_data(a, r + 2)
    if off >= 4096:
        return None
    return round((off * 20000.0 / 4096.0 - 500.0) / 2000.0 * 180.0, 1)


def snapshot(tag):
    print("  %s:" % tag)
    for name, chs in (("yaw ", YAW), ("liftN", LIFT_NEAR),
                      ("liftF", LIFT_FAR), ("kneeN", KNEE_NEAR),
                      ("kneeF", KNEE_FAR)):
        vals = " ".join("%5.1f" % (read_angle(c) if read_angle(c) is not None else -1)
                        for c in chs)
        print("    %s  %s" % (name, vals))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args()

    print("Freenove vendor servo test (Tutorial.pdf Ch.3)")
    print("  phase 1: yaw  90 -> 140   (legs rotate clockwise)")
    print("  phase 2: lift 90 -> 150 near / 90 -> 30 far   (legs lift up)")
    print("  phase 3: knee 0 -> 119 near / 180 -> 61 far    (stand, lower leg back)")

    if args.dry:
        print("\nDRY RUN.")
        return 0

    s = Servo()

    def glide(channels, target_fn, steps, dwell=0.02, label=""):
        """Ramp each channel from its CURRENT angle to target_fn(i), never jumping."""
        cur = {ch: read_angle(ch) for ch in channels}
        for i in range(steps + 1):
            frac = i / steps
            for ch in channels:
                tgt = target_fn(i)
                tgt = max(0.0, min(180.0, tgt))
                c0 = cur[ch]
                if c0 is None:
                    s.set_servo_angle(ch, int(round(tgt)))
                else:
                    s.set_servo_angle(ch, int(round(c0 + (tgt - c0) * frac)))
            time.sleep(dwell)
        if label:
            print("    %s done" % label, flush=True)

    print("\n-- phase 1: yaw 90 -> 140 (ramped from current) --")
    glide(YAW, lambda i: 90 + 50 * i / 50, 50, 0.03, "yaw")
    snapshot("after phase 1")

    print("\n-- phase 2: lift near 90->150, far 90->30 (ramped) --")
    glide(LIFT_NEAR, lambda i: 90 + 60 * i / 60, 60, 0.03, "lift near")
    glide(LIFT_FAR, lambda i: 90 - 60 * i / 60, 60, 0.03, "lift far")
    snapshot("after phase 2")

    print("\n-- phase 3: knee near 0->119, far 180->61 (ramped) --")
    glide(KNEE_NEAR, lambda i: 119 * i / 120, 120, 0.02, "knee near")
    glide(KNEE_FAR, lambda i: 180 - 119 * i / 120, 120, 0.02, "knee far")
    snapshot("after phase 3")

    print("\nSequence complete.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
