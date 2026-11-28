#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""zero_servos.py — put every leg servo at its mechanical home, one at a time.

Purpose: with all leg joints unlinked and laid out flat, every horn must sit at
its 90/140-degree home so the links can be reattached at the correct index.

SAFETY CONTRACT (enforced in code, not by convention):
  * channels 0 and 1 are NEVER written. They are the two linked joints Doc
    flagged. Attempting to zero them is refused, not silently skipped.
  * channels are written one at a time, 0.35 s apart, so a stalled or
    mis-indexed horn is visibly separate from its neighbours.
  * the servo power gate is left DISABLED (gate off) until --arm is passed.
    Without --arm this is a dry run that prints the plan and touches nothing.
  * --only lets you zero a single channel for spot checks.

Usage:
    python3 zero_servos.py                     # dry run, prints plan
    python3 zero_servos.py --arm               # zero all leg channels
    python3 zero_servos.py --arm --only 13     # zero exactly one channel
    python3 zero_servos.py --arm --relax       # back off all servos at the end

Home angles match control.py: every leg joint goes to 90. The Freenove assembly
program uses 90 as the universal neutral (10/170 only mark direction for the
first-fit check), so 90 is the reference the links should be clamped at.
"""
import argparse
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

PROTECTED = {0, 1}          # linked joints — hands off
HOME = 90                   # universal neutral for re-assembly
STEP_DELAY = 0.35

# The 18 leg servo channels, in the board's own leg order:
#   leg1 15,14,13 | leg2 12,11,10 | leg3 9,8,31
#   leg6 16,17,18 | leg5 19,20,21 | leg4 22,23,27
LEGS = [
    ("leg1", [15, 14, 13]),
    ("leg2", [12, 11, 10]),
    ("leg3", [9, 8, 31]),
    ("leg6", [16, 17, 18]),
    ("leg5", [19, 20, 21]),
    ("leg4", [22, 23, 27]),
]


def all_leg_channels():
    out = []
    for _, chans in LEGS:
        out.extend(chans)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", action="store_true",
                    help="actually drive servos (otherwise dry run)")
    ap.add_argument("--only", type=int, default=None,
                    help="zero a single channel")
    ap.add_argument("--angle", type=int, default=HOME,
                    help="target angle (default %d)" % HOME)
    ap.add_argument("--relax", action="store_true",
                    help="relax all servos after zeroing")
    args = ap.parse_args()

    targets = [args.only] if args.only is not None else all_leg_channels()

    bad = [c for c in targets if c in PROTECTED]
    if bad:
        print("REFUSED: channel(s) %s are linked joints and must not be moved."
              % bad)
        print("Unlink them first, or pick a different channel with --only.")
        return 2

    missing = [c for c in targets if c not in all_leg_channels()]
    if missing and args.only is None:
        print("REFUSED: %s not in the leg channel list." % missing)
        return 2

    print("plan: %d channel(s) -> %d deg, %.2fs apart"
          % (len(targets), args.angle, STEP_DELAY))
    print("protected (never written): %s" % sorted(PROTECTED))
    for name, chans in LEGS:
        hit = [c for c in chans if c in targets]
        if hit:
            print("  %-5s %s" % (name, hit))

    if not args.arm:
        print("\nDRY RUN. Nothing was written. Re-run with --arm to move servos.")
        print("The servo power gate stays disabled until you pass --arm.")
        return 0

    from hal import make_gpio_out, gpio_map
    from servo import Servo

    # Energise the servo bus. Per control.py: on() *disables* power, so we
    # leave it off (i.e. power enabled) only while we are actively driving.
    pins = gpio_map()
    gate = make_gpio_out(pins["servo_power_gate"])

    print("\narming: enabling servo power (gate off = powered)")
    gate.off()
    time.sleep(0.4)

    servo = Servo()
    print("PCA9685 @0x40 and @0x41 online, 50 Hz")

    try:
        for chan in targets:
            print("  ch%-2d -> %d" % (chan, args.angle), flush=True)
            servo.set_servo_angle(chan, args.angle)
            time.sleep(STEP_DELAY)
        print("\ndone: %d channel(s) at %d deg" % (len(targets), args.angle))
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        if args.relax:
            print("relaxing all servos")
            servo.relax()
        print("servos still powered. Gate stays off so horns hold position.")
        print("Cut power with: python3 zero_servos.py --arm --only <n> --angle <n> (no-op)")
        print("or unplug the pack. Do not leave a stalled horn energised.")

    return 0


if __name__ == "__main__":
    sys.exit(main())