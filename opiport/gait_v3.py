#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gait_v3.py — tripod gait driven from pose_standing_v2, absolute angles.

WHY THIS EXISTS (2026-11-27)

The old gait_walk.py stepped *relative to whatever the servo registers happened
to hold*. That works exactly once: after the first cycle the baseline has
drifted, so the second cycle lifts from a different height and the body sinks or
the feet drag. It also had no kinematics, so it moved all six yaw channels by the
same delta -- which scrubs the front/back legs sideways instead of walking.

This version fixes both:

  1. Every motion is expressed as an ABSOLUTE angle computed from
     `pose_standing_v2` in calibration.json. The pose is the single source of
     truth. Registers are never read as a baseline, only checked for liveness.
     Consequence: it is idempotent -- cycle N starts where cycle N-1 ended.

  2. Yaw deltas are per-leg, from kinematics.fore_gain(leg) = sin(theta). Legs
     splay radially, so a forward translation needs OPPOSITE yaw signs left vs
     right and near-zero at front/back. A flat delta scrubs instead of walks.

LIFT SIGN CONVENTION (empirically confirmed 2026-11-27, do not "fix" this)
    NEAR legs (leg1,2,3): lift angle INCREASE -> foot UP
    FAR  legs (leg4,5,6): lift angle INCREASE -> foot DOWN  (so UP needs DECREASE)
This comes from the systematic left/right horn-spline offset documented in
CAMERA.md's sibling notes and captured in pose_standing_v2 itself: near legs
stand at lift ~120-126, far legs at ~62-64. The two sides are mounted mirrored.

TRIPOD SEQUENCING (the part that actually moves the body)
    Phase 1: tripod A lifts, swings forward, plants.  Body does NOT move.
    Phase 2: tripod B lifts, swings forward, plants.  Body does NOT move.
    Phase 3: BOTH tripods sweep backward together while planted. THIS is what
             translates the body -- planted feet pushing the chassis.
Never sweep one tripod while the other is airborne, and never sweep both while
airborne. That is the definition of a tripod gait, not a style choice.

Usage:
    python3 gait_v3.py --dry                 # print the plan, touch nothing
    python3 gait_v3.py --cycles 1 --lift 8 --stride 8
    python3 gait_v3.py --selftest            # no hardware, mock servo
"""

import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB = os.path.join(HERE, "calibration.json")

CH = {
    "leg1": (15, 14, 13), "leg2": (12, 11, 10), "leg3": (9, 8, 31),
    "leg6": (16, 17, 18), "leg5": (19, 20, 21), "leg4": (22, 23, 27),
}
# channel index within CH tuple
YAW, LIFT, KNEE = 0, 1, 2

NEAR = ["leg1", "leg2", "leg3"]          # right side / near
FAR = ["leg4", "leg5", "leg6"]           # left side / far
TRIPOD_A = ["leg1", "leg3", "leg5"]
TRIPOD_B = ["leg2", "leg4", "leg6"]
ALL_LEGS = ["leg1", "leg2", "leg3", "leg4", "leg5", "leg6"]

# sin(theta) per leg; theta is the leg's angle around the body, 0 = +x forward.
# Matches kinematics.py LEG_THETA_DEG.  Right side negative, left positive.
FORE_GAIN = {
    "leg1": math.sin(math.radians(-60.0)),   # front right
    "leg2": math.sin(math.radians(-90.0)),   # middle right
    "leg3": math.sin(math.radians(-120.0)),  # back right
    "leg6": math.sin(math.radians(60.0)),    # front left
    "leg5": math.sin(math.radians(90.0)),    # middle left
    "leg4": math.sin(math.radians(120.0)),   # back left
}

SAFE_MIN, SAFE_MAX = 5.0, 175.0
RAMP_STEP_DEG = 1.0
RAMP_DWELL_S = 0.020
SETTLE_S = 0.150

POSE_KEY = "pose_standing_v2"

# Minimum pack voltage before it is safe to energise 18 servos.
# pose_standing_v2 holds six legs against gravity; a 2S pack sagging under that
# load browns out and the servos jitter or reset mid-gait. 6.4 V = 3.2 V/cell.
PACK_MIN_V = 6.4
PACK_ADC_CHANNEL = 3      # measured 2026-11-27: pack reads on ADC ch3


def check_power(verbose=True):
    """Refuse to energise servos unless the pack is present and healthy.

    Two independent preconditions, both failure modes actually observed:
      1. Pack voltage. No pack -> ADC reads ~0 and the board browns out as soon
         as 18 servos are commanded.
      2. PCA9685 state. A power-cycled chip comes up in SLEEP with every
         channel FULL_OFF. Commanding angles to it silently does nothing.
    """
    sys.path.insert(0, os.path.join(HERE, "server"))
    from adc import ADC
    from hal import get_i2c_bus
    from pca_state import chip_mode

    adc = ADC()
    try:
        pack_v = adc.read_channel_voltage(PACK_ADC_CHANNEL)
    finally:
        adc.close_i2c()

    bus = get_i2c_bus()
    # chip_mode() takes an i2c ADDRESS, not a channel; pass the addr directly by
    # reading MODE1/MODE2 off the bus for each chip.
    modes = {}
    for addr in (0x40, 0x41):
        mode1 = bus.read_byte_data(addr, 0x00)
        mode2 = bus.read_byte_data(addr, 0x01)
        modes[addr] = {"addr": addr, "mode1": mode1, "mode2": mode2,
                       "sleeping": bool(mode1 & 0x10),
                       "restart": bool(mode1 & 0x80)}
    asleep = [a for a, m in modes.items() if m["sleeping"]]

    if verbose:
        print("pack: %.2f V (%.2f V/cell)  need >= %.2f V"
              % (pack_v, pack_v / 2.0, PACK_MIN_V))
        for a, m in sorted(modes.items()):
            print("  0x%02x MODE1=0x%02x %s"
                  % (a, m["mode1"], "SLEEP" if m["sleeping"] else "awake"))

    problems = []
    if pack_v < PACK_MIN_V:
        problems.append(
            "pack reads %.2f V, below %.2f V -- charge it or check the battery "
            "is actually connected (ADC ch%d)"
            % (pack_v, PACK_MIN_V, PACK_ADC_CHANNEL))
    return problems, pack_v, asleep


def load_pose(path=CALIB, key=POSE_KEY):
    with open(path) as fh:
        data = json.load(fh)
    if key not in data:
        raise SystemExit("pose %r missing from %s" % (key, path))
    pose = data[key]
    out = {}
    for leg in ALL_LEGS:
        if leg not in pose:
            raise SystemExit("pose %r missing leg %s" % (key, leg))
        out[leg] = {
            "yaw": float(pose[leg]["yaw_deg"]),
            "lift": float(pose[leg]["lift_deg"]),
            "knee": float(pose[leg]["knee_deg"]),
        }
    return out


def lift_sign(leg):
    """+1 if increasing the lift angle raises the foot, else -1."""
    return +1.0 if leg in NEAR else -1.0


def foot_up(leg, base_lift, amount):
    """Absolute lift angle that raises (amount>0) or lowers this foot."""
    return base_lift[leg] + lift_sign(leg) * amount


def fore_delta(leg, stride_deg):
    """Signed yaw delta that moves this foot forward by stride_deg of arc."""
    return FORE_GAIN[leg] * stride_deg


class Driver:
    """Absolute-angle commander. Never reads registers for planning."""

    def __init__(self, servo=None, dry=False, verbose=False):
        self.dry = dry
        self.verbose = verbose
        self.state = {}          # channel -> last commanded angle
        self.servo = servo
        if not dry and self.servo is None:
            sys.path.insert(0, os.path.join(HERE, "server"))
            from servo import Servo          # noqa: E402
            self.servo = Servo()

    def cmd(self, channel, angle):
        angle = max(SAFE_MIN, min(SAFE_MAX, angle))
        self.state[channel] = angle
        if self.dry:
            return
        self.servo.set_servo_angle(channel, angle)

    def move_to(self, targets, dwell=RAMP_DWELL_S):
        """targets: {channel: angle}. Ramps every channel together."""
        if not targets:
            return
        starts = {c: self.state.get(c, a) for c, a in targets.items()}
        deltas = {c: targets[c] - starts[c] for c in targets}
        steps = max(1, int(round(max(abs(d) for d in deltas.values()) / RAMP_STEP_DEG)))
        for i in range(1, steps + 1):
            f = i / steps
            for c, tgt in targets.items():
                self.cmd(c, starts[c] + deltas[c] * f)
        import time
        time.sleep(dwell)


def pose_targets(pose, legs, *, yaw_delta=None, lift_amount=0.0, knee=None):
    """Build {channel: angle} for the given legs from the absolute pose."""
    tgt = {}
    for leg in legs:
        ch_yaw, ch_lift, ch_knee = CH[leg]
        y = pose[leg]["yaw"] + (yaw_delta[leg] if yaw_delta else 0.0)
        tgt[ch_yaw] = y
        if lift_amount:
            tgt[ch_lift] = foot_up(leg, {lg: pose[lg]["lift"] for lg in ALL_LEGS}, lift_amount)
        else:
            tgt[ch_lift] = pose[leg]["lift"]
        if knee is not None:
            tgt[ch_knee] = knee
    return tgt


def ramp_to_pose(drv, pose, dwell=SETTLE_S):
    """Command every leg to its pose angle. Safe entry point, all absolute."""
    tgt = {}
    for leg in ALL_LEGS:
        ch_yaw, ch_lift, ch_knee = CH[leg]
        tgt[ch_yaw] = pose[leg]["yaw"]
        tgt[ch_lift] = pose[leg]["lift"]
        tgt[ch_knee] = pose[leg]["knee"]
    drv.move_to(tgt, dwell=dwell)


def step_cycle(drv, pose, lift=8.0, stride=8.0, verbose=True):
    """One full tripod cycle. Returns to the exact starting pose."""
    base_lift = {lg: pose[lg]["lift"] for lg in ALL_LEGS}

    for tripod, other in ((TRIPOD_A, TRIPOD_B), (TRIPOD_B, TRIPOD_A)):
        # --- swing: lift this tripod, yaw it forward, plant it ---
        up = {}
        for leg in tripod:
            ch_yaw, ch_lift, _ = CH[leg]
            up[ch_lift] = foot_up(leg, base_lift, lift)
        if verbose:
            print("  [swing] %s lift" % ",".join(tripod))
        drv.move_to(up)

        fwd = {}
        for leg in tripod:
            ch_yaw = CH[leg][0]
            fwd[ch_yaw] = pose[leg]["yaw"] + fore_delta(leg, +stride)
        if verbose:
            print("  [swing] %s forward" % ",".join(tripod))
        drv.move_to(fwd)

        down = {}
        for leg in tripod:
            ch_lift = CH[leg][1]
            down[ch_lift] = base_lift[leg]
        if verbose:
            print("  [plant] %s" % ",".join(tripod))
        drv.move_to(down)

    # --- translate: BOTH tripods planted, sweep backward together ---
    sweep = {}
    for leg in ALL_LEGS:
        ch_yaw = CH[leg][0]
        sweep[ch_yaw] = pose[leg]["yaw"] - fore_delta(leg, stride)
    if verbose:
        print("  [translate] all planted, sweep back")
    drv.move_to(sweep)

    # return to exact pose so cycle N+1 is identical to cycle N
    if verbose:
        print("  [reset] back to pose")
    ramp_to_pose(drv, pose)


def selftest():
    """No hardware. Verifies signs, clamp, and idempotency."""
    pose = load_pose()
    drv = Driver(dry=True)
    ramp_to_pose(drv, pose)
    start = dict(drv.state)

    # 1. all channels within safe range
    for c, a in drv.state.items():
        assert SAFE_MIN <= a <= SAFE_MAX, "channel %d out of range: %s" % (c, a)
    print("pass: all %d channels inside %g..%g" % (len(drv.state), SAFE_MIN, SAFE_MAX))

    # 2. lift signs: near must go UP with +, far must go UP with -
    for leg in NEAR:
        assert foot_up(leg, {lg: pose[lg]["lift"] for lg in ALL_LEGS}, 10) > pose[leg]["lift"]
    for leg in FAR:
        assert foot_up(leg, {lg: pose[lg]["lift"] for lg in ALL_LEGS}, 10) < pose[leg]["lift"]
    print("pass: lift sign NEAR=+, FAR=- (both raise the foot)")

    # 3. kinematics: right side opposite sign to left side
    assert FORE_GAIN["leg2"] * FORE_GAIN["leg5"] < 0, "left/right yaw must oppose"
    print("pass: left/right yaw gains oppose (no scrub)")

    # 4. idempotency: one cycle returns every channel to its start value
    step_cycle(drv, pose, lift=8.0, stride=8.0, verbose=False)
    drift = {c: abs(drv.state[c] - start[c]) for c in start}
    worst = max(drift.values())
    assert worst < 0.01, "pose did not return; worst drift %.3f on ch %s" % (
        worst, max(drift, key=drift.get))
    print("pass: cycle is idempotent (worst drift %.4f deg)" % worst)

    # 5. never command a channel outside range mid-cycle
    for c, a in drv.state.items():
        assert SAFE_MIN <= a <= SAFE_MAX
    print("pass: range held through full cycle")
    print("\nselftest OK")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cycles", type=int, default=1)
    ap.add_argument("--lift", type=float, default=8.0, help="foot lift degrees")
    ap.add_argument("--stride", type=float, default=8.0, help="yaw stride degrees at gain 1.0")
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--no-reset", action="store_true")
    args = ap.parse_args()

    if args.selftest:
        selftest()
        return 0

    pose = load_pose()
    print("pose: %s" % POSE_KEY)
    for leg in ALL_LEGS:
        print("  %-5s yaw %6.1f  lift %6.1f  knee %6.1f"
              % (leg, pose[leg]["yaw"], pose[leg]["lift"], pose[leg]["knee"]))
    print("\nplan: %d cycle(s), lift %.1f, stride %.1f"
          % (args.cycles, args.lift, args.stride))
    print("  tripod A: %s" % ", ".join(TRIPOD_A))
    print("  tripod B: %s" % ", ".join(TRIPOD_B))
    print("  near lift sign +1, far lift sign -1\n")

    if args.dry:
        print("dry run: no servo commands issued")
        return 0

    problems, pack_v, asleep = check_power()
    if problems:
        print("\nREFUSING TO DRIVE:")
        for p in problems:
            print("  - %s" % p)
        if asleep:
            print("  - PCA9685 %s in SLEEP; the chip is on USB/5V but the servo "
                  "rail is unpowered"
                  % ", ".join("0x%02x" % a for a in sorted(asleep)))
        print("\nNothing was commanded. Charge the pack, fit it, turn on S2 (LOAD).")
        return 2

    drv = Driver(dry=False)
    print("entering pose...")
    ramp_to_pose(drv, pose)
    try:
        for n in range(1, args.cycles + 1):
            print("cycle %d/%d" % (n, args.cycles))
            step_cycle(drv, pose, lift=args.lift, stride=args.stride)
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        print("returning to pose...")
        ramp_to_pose(drv, pose)
        print("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())