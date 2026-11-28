#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""walk.py — tripod gait with KNEE-driven foot lift.

WHY KNEE, NOT LIFT
  The lift (femur) joint sets how far out the foot sits. Raising it moves the
  foot INWARD and UP together, which drags. The knee (tibia) is the pure
  up/down actuator: bend it and the tip goes straight down, straighten and it
  comes straight up. So stepping uses knee for lift, femur for stance height.

FOOT HEIGHT SIGNS (empirically confirmed 2026-11-27)
  near legs (1,2,3):  knee INCREASE  -> foot DOWN
  far  legs (4,5,6):  knee DECREASE  -> foot DOWN

LAYOUT (confirmed by Doc)
          BACK
    leg3(R)   leg4(L)
    leg2(R)   leg5(L)      right: 1,2,3   left: 6,5,4
    leg1(R)   leg6(L)
          FRONT
  TRIPOD_A = leg1, leg3, leg5
  TRIPOD_B = leg2, leg4, leg6

MODES
  --mark-time    lift and plant each tripod, no yaw. Verifies feet clear the
                 desk without dragging. SAFE FIRST TEST.
  --walk         full gait: lift, swing, plant, then sweep yaw back to translate.
  --spin         all six yaw together while planted -> body rotates in place.

    python3 walk.py --mark-time
    python3 walk.py --walk --stride 12 --cycles 2
    python3 walk.py --spin --amount 25
"""
import argparse
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from hal import get_i2c_bus

try:
    from kinematics import fore_gain
except ImportError:
    def fore_gain(leg):
        return -1.0 if leg in ("leg1", "leg2", "leg3") else 1.0

bus = get_i2c_bus(1)

CH = {
    "leg1": (15, 14, 13), "leg2": (12, 11, 10), "leg3": (9, 8, 31),
    "leg6": (16, 17, 18), "leg5": (19, 20, 21), "leg4": (22, 23, 27),
}
NEAR = {"leg1", "leg2", "leg3"}
TRIPOD_A = ["leg1", "leg3", "leg5"]
TRIPOD_B = ["leg2", "leg4", "leg6"]

SAFE_LO, SAFE_HI = 5.0, 175.0
STEP = 1.2
DWELL = 0.06


from pca_state import read_channel as _read_channel


def read_angle(ch):
    """Decode one channel via the canonical reader (flag bits tested BEFORE masking).

    The local copy this replaces masked with 0xFFF first, destroying the
    FULL-ON/FULL-OFF bit: a channel in reset decoded to off=0 -> -45.0 deg, and
    the on_h guard could never catch a full-off. Returns None for any non-pulse
    state and never invents an angle.
    """
    return _read_channel(bus, ch)["angle"]


def ramp(servo, targets, labels=None):
    """Ramp {ch: target} from current register values. Never jumps."""
    cur = {c: read_angle(c) for c in targets}
    live = [c for c in targets if cur[c] is not None]
    if not live:
        print("    (no live channels, skipped)")
        return False
    if len(live) != len(targets):
        missing = [c for c in targets if cur[c] is None]
        print("    (channels not driving, skipped: %s)" % missing)
    deltas = [abs(targets[c] - cur[c]) for c in live]
    steps = max(1, int(round(max(deltas) / STEP)))
    for i in range(1, steps + 1):
        f = i / steps
        for c in live:
            v = cur[c] + (targets[c] - cur[c]) * f
            v = max(SAFE_LO, min(SAFE_HI, v))
            servo.set_servo_angle(c, int(round(v)))
        time.sleep(DWELL)
    time.sleep(0.12)
    return True


def knee_offset(leg, lift_deg):
    """+lift_deg moves the foot DOWN. Sign depends on side."""
    return lift_deg if leg in NEAR else -lift_deg


def set_feet(servo, legs, base_knee, lift_deg):
    tgt = {CH[leg][2]: base_knee[leg] + knee_offset(leg, lift_deg) for leg in legs}
    ramp(servo, tgt)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mark-time", action="store_true")
    ap.add_argument("--walk", action="store_true")
    ap.add_argument("--spin", action="store_true")
    ap.add_argument("--stride", type=float, default=12.0, help="yaw degrees")
    ap.add_argument("--spin-amount", type=float, default=25.0)
    ap.add_argument("--foot-lift", type=float, default=18.0, help="knee degrees")
    ap.add_argument("--cycles", type=int, default=1)
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args()

    if not (args.mark_time or args.walk or args.spin):
        ap.print_help()
        return 2

    base = {}
    for leg, (y, l, k) in CH.items():
        base[leg] = (read_angle(y), read_angle(l), read_angle(k))

    print("live base pose:")
    bad = [leg for leg, (y, l, k) in base.items() if None in (y, l, k)]
    for leg in ["leg1", "leg2", "leg3", "leg6", "leg5", "leg4"]:
        y, l, k = base[leg]
        side = "R" if leg in NEAR else "L"
        print("  %-5s(%s)  yaw %6.1f  lift %6.1f  knee %6.1f"
              % (leg, side, y if y is not None else -1,
                 l if l is not None else -1, k if k is not None else -1))
    if bad:
        print("\nNOT DRIVING: %s" % bad)
        print("Energise a pose first: python3 pose.py go pose_standing_v2")
        return 1

    base_knee = {leg: base[leg][2] for leg in CH}
    base_yaw = {leg: base[leg][0] for leg in CH}

    if args.mark_time:
        print("\nMARK TIME: lift/plant each tripod, no yaw. %d cycle(s)"
              % args.cycles)
        if args.dry:
            print("DRY RUN.")
            return 0
        s = Servo()
        for cyc in range(args.cycles):
            for name, tripod in (("A", TRIPOD_A), ("B", TRIPOD_B)):
                print("  tripod %s: foot UP (-%.0f knee)" % (name, args.foot_lift))
                set_feet(s, tripod, base_knee, -args.foot_lift)
                time.sleep(0.20)
                print("  tripod %s: foot DOWN" % name)
                set_feet(s, tripod, base_knee, 0.0)
                time.sleep(0.20)
        print("\ndone. If any foot dragged, increase --foot-lift.")
        return 0

    if args.spin:
        print("\nSPIN: rotate in place %+.1f deg" % args.spin_amount)
        print("  Physics: the body turns only while yaw joints turn with feet")
        print("  PLANTED. So: lift one tripod, rotate the PLANTED tripod (body")
        print("  turns), plant, swap. Only three feet scrub per step.")
        if args.dry:
            print("\nDRY RUN.")
            return 0
        s = Servo()
        total = args.spin_amount * max(1, args.cycles)
        inc = 5.0 if total >= 0 else -5.0
        steps = max(1, int(abs(total) / abs(inc)))
        for i in range(steps):
            for air_name, air, stance in (("A", TRIPOD_A, TRIPOD_B),
                                          ("B", TRIPOD_B, TRIPOD_A)):
                # lift the airborne tripod clear
                set_feet(s, air, base_knee, -args.foot_lift)
                # rotate ONLY the planted tripod -> body turns, 3 feet scrub
                tgt = {}
                for leg in stance:
                    tgt[CH[leg][0]] = base_yaw[leg] + inc * (i + 1)
                ramp(s, tgt)
                # replant
                set_feet(s, air, base_knee, 0.0)
            print("  step %d/%d: yaw %+.1f" % (i + 1, steps, inc * (i + 1)))
        # cancel the accumulated yaw offset without turning the body:
        # lift each tripod and reset its yaw in the air (no ground contact)
        print("  resetting yaw offsets in the air (no body movement)")
        for name, tripod in (("A", TRIPOD_A), ("B", TRIPOD_B)):
            set_feet(s, tripod, base_knee, -args.foot_lift)
            ramp(s, {CH[leg][0]: base_yaw[leg] for leg in tripod})
            set_feet(s, tripod, base_knee, 0.0)
        print("\n  net body rotation: %+.1f deg" % (inc * steps))
        return 0

    print("\nWALK: stride %.1f deg, foot lift %.1f deg, %d cycle(s)"
          % (args.stride, args.foot_lift, args.cycles))
    print("  tripod A: %s" % ", ".join(TRIPOD_A))
    print("  tripod B: %s" % ", ".join(TRIPOD_B))
    if args.dry:
        print("\nDRY RUN.")
        return 0

    s = Servo()
    half = args.stride / 2.0
    # Alternating tripod with BODY TRANSLATION:
    # while one tripod is airborne and swinging forward (+half),
    # the other is planted and sweeps backward (-half). That backward
    # sweep against planted feet is what actually moves the body.
    # Never sweat both tripods at once -- that drags every foot.
    for cyc in range(args.cycles):
        print("\n-- cycle %d --" % (cyc + 1))
        for air_name, air, stance in (("A", TRIPOD_A, TRIPOD_B),
                                      ("B", TRIPOD_B, TRIPOD_A)):
            print("  %s: lift" % air_name)
            set_feet(s, air, base_knee, -args.foot_lift)

            print("  %s: swing fwd  |  %s: stance sweep" % (air_name, air_name))
            tgt = {}
            for legs, sign in ((air, +1.0), (stance, -1.0)):
                for leg in legs:
                    # per-leg gain: legs splay radially, so a flat yaw delta
                    # scrubs front/back legs sideways instead of walking
                    tgt[CH[leg][0]] = base_yaw[leg] + sign * half * fore_gain(leg)
            ramp(s, tgt)
            time.sleep(0.18)

            print("  %s: plant" % air_name)
            set_feet(s, air, base_knee, 0.0)
            time.sleep(0.18)

    print("\nfinal:")
    for leg in ["leg1", "leg2", "leg3", "leg6", "leg5", "leg4"]:
        print("  %-5s yaw %6.1f knee %6.1f"
              % (leg, read_angle(CH[leg][0]) or -1, read_angle(CH[leg][2]) or -1))
    return 0


if __name__ == "__main__":
    sys.exit(main())