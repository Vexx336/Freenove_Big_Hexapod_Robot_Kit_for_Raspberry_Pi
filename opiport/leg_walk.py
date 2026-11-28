#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""leg_walk.py — energize ONE leg at a time. Nothing else draws current.

Why: Phase A of stand_all.py left all 18 servos energized and holding, which is a
sustained 2-4 A draw. The salvaged cell pack's protector opens under sustained
load, killing the whole bus. Only the three channels of the leg being worked on
are ever given PWM here; every other channel stays off (no holding current).

    python3 leg_walk.py leg1            # move leg1 to stand, leave it holding
    python3 leg_walk.py leg1 --relax    # move leg1, then de-energize it again
    python3 leg_walk.py status          # which channels are currently energized

IMPORTANT: run this right after a power cycle, when every PCA9685 output is off.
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

LEGS = {
    "leg1": (15, 14, 13),
    "leg2": (12, 11, 10),
    "leg3": (9, 8, 31),
    "leg6": (16, 17, 18),
    "leg5": (19, 20, 21),
    "leg4": (22, 23, 27),
}
NEAR = {"leg1", "leg2", "leg3"}

STEP = 2
DWELL = 0.25
JOINT_GAP = 0.8
REF = 90


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def coord_to_angle(x, y, z):
    a = math.pi / 2 - math.atan2(z, y)
    x3, x4, x5 = 0, L1 * math.sin(a), L1 * math.cos(a)
    l23 = math.sqrt((z - x5) ** 2 + (y - x4) ** 2 + (x - x3) ** 2)
    w = clamp((x - x3) / l23, -1, 1)
    v = clamp((L2 * L2 + l23 * l23 - L3 * L3) / (2 * L2 * l23), -1, 1)
    u = clamp((L2 ** 2 + L3 ** 2 - l23 ** 2) / (2 * L3 * L2), -1, 1)
    b = math.asin(round(w, 2)) - math.acos(round(v, 2))
    c = math.pi - math.acos(round(u, 2))
    return round(math.degrees(a)), round(math.degrees(b)), round(math.degrees(c))


def targets_for(leg):
    a, b, c = coord_to_angle(0, 140, 0)
    yaw = clamp(a, 0, 180)
    if leg in NEAR:
        return int(yaw), int(clamp(90 - b, 0, 180)), int(clamp(c, 0, 180))
    return int(yaw), int(clamp(90 + b, 0, 180)), int(clamp(180 - c, 0, 180))


bus = get_i2c_bus(1)


def _addr(ch):
    return (0x41, ch) if ch < 16 else (0x40, ch - 16)


def off_reg(ch):
    a, c = _addr(ch)
    r = 0x06 + 4 * c
    return (bus.read_byte_data(a, r + 3) << 8) | bus.read_byte_data(a, r + 2)


def is_on(ch):
    return off_reg(ch) < 4096


def read_angle(ch):
    off = off_reg(ch)
    if off >= 4096:
        return None
    return (off * 20000.0 / 4096.0 - 500.0) / 2000.0 * 180.0


def ramp(servo, ch, frm, to, label):
    """Ramp one channel to `to`. A channel whose register reads 'off' has no known
    position; its mechanical rest is the assembly reference (90). Drive it there
    first, then ramp to the target, so we never issue a blind long jump."""
    if frm is None:
        print("    %-5s ch%-2d off -> %d (via reference %d)" % (label, ch, to, REF),
              flush=True)
        servo.set_servo_angle(ch, REF)
        time.sleep(JOINT_GAP)
        frm = REF
    delta = to - frm
    if abs(delta) < 1:
        print("    %-5s ch%-2d already at %d" % (label, ch, to), flush=True)
        return
    steps = max(1, int(abs(delta) / STEP))
    print("    %-5s ch%-2d %.0f -> %d  (%d steps)" % (label, ch, frm, to, steps),
          flush=True)
    for i in range(1, steps + 1):
        servo.set_servo_angle(ch, int(round(frm + delta * i / steps)))
        time.sleep(DWELL)
    servo.set_servo_angle(ch, to)
    time.sleep(JOINT_GAP)


def cmd_status():
    print("channel  leg     role   state")
    rows = [("yaw", 0), ("lift", 1), ("knee", 2)]
    for leg in ["leg1", "leg2", "leg3", "leg6", "leg5", "leg4"]:
        for role, i in rows:
            ch = LEGS[leg][i]
            ang = read_angle(ch)
            state = "OFF" if ang is None else "%.0f deg" % ang
            print("  %-6d %-6s  %-5s  %s" % (ch, leg, role, state))
    on = [c for leg in LEGS for c in LEGS[leg] if is_on(c)]
    print("\n%d of 18 channels energized" % len(on))
    if len(on) > 6:
        print("WARNING: many channels holding -> sustained draw, protector may trip")
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("leg")
    ap.add_argument("--relax", action="store_true",
                    help="de-energize this leg's channels after moving")
    args = ap.parse_args()

    if args.leg == "status":
        return cmd_status()
    if args.leg not in LEGS:
        print("unknown leg: %s  (one of %s, or 'status')"
              % (args.leg, ", ".join(LEGS)))
        return 2

    ych, lch, kch = LEGS[args.leg]
    ty, tl, tk = targets_for(args.leg)

    on_now = [c for leg in LEGS for c in LEGS[leg] if is_on(c)]
    print("currently energized: %d channel(s) %s" % (len(on_now), on_now), flush=True)
    if len(on_now) > 6:
        print("WARNING: too many channels already holding. Power cycle first so the",
              flush=True)
        print("bus starts clean, otherwise the protector may open mid-move.", flush=True)

    print("\n%s -> yaw(ch%d)=%d  lift(ch%d)=%d  knee(ch%d)=%d"
          % (args.leg, ych, ty, lch, tl, kch, tk), flush=True)

    s = Servo()
    for label, ch, tgt in (("yaw", ych, ty), ("lift", lch, tl), ("knee", kch, tk)):
        ramp(s, ch, read_angle(ch), tgt, label)

    if args.relax:
        s.relax()
        print("\nrelaxed — all channels off, no holding current.", flush=True)
    else:
        print("\n%s is at stand and holding (3 channels energized)." % args.leg,
              flush=True)
        print("Check it looks right before moving the next leg.", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())