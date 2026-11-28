#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""nudge.py — move one or more channels by a small delta, ramped.

Purpose: hand calibration against a holding pose. Every move is ramped from the
channel's CURRENT register value so nothing snaps.

    python3 nudge.py 14 -5            # ch14 down 5 deg
    python3 nudge.py 14 -5 23 +5      # ch14 down 5, ch23 up 5
    python3 nudge.py --abs 14 85      # ch14 to absolute 85

Lift convention (empirical, 2026-11-27):
  NEAR legs (1,2,3) foot moves DOWN when lift angle DECREASES
  FAR  legs (4,5,6) foot moves DOWN when lift angle INCREASES
"""
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from hal import get_i2c_bus

bus = get_i2c_bus(1)


from pca_state import read_channel as _read_channel


def read_angle(ch):
    """Decode one channel via the canonical reader (flag bits tested BEFORE masking).

    The local copy this replaces masked with 0xFFF first, destroying the
    FULL-ON/FULL-OFF bit: a channel in reset decoded to off=0 -> -45.0 deg, and
    the on_h guard could never catch a full-off. Returns None for any non-pulse
    state and never invents an angle.
    """
    return _read_channel(bus, ch)["angle"]


def main(argv):
    absolute = False
    if argv and argv[0] == "--abs":
        absolute = True
        argv = argv[1:]
    if len(argv) < 2 or len(argv) % 2:
        print(__doc__)
        return 2

    pairs = []
    for i in range(0, len(argv), 2):
        try:
            ch = int(argv[i])
            val = float(argv[i + 1])
        except ValueError:
            print("bad arg pair: %s %s" % (argv[i], argv[i + 1]))
            return 2
        cur = read_angle(ch)
        if cur is None:
            print("ch%d is not driving (no readable pulse) - refusing to jump"
                  % ch)
            return 1
        target = val if absolute else cur + val
        target = max(1.0, min(179.0, target))
        pairs.append((ch, cur, target))

    s = Servo()
    maxd = max(abs(t - c) for _, c, t in pairs)
    steps = max(1, int(round(maxd / 1.5)))

    for i in range(steps + 1):
        f = i / steps
        for ch, cur, target in pairs:
            s.set_servo_angle(ch, int(round(cur + (target - cur) * f)))
        time.sleep(0.03)

    time.sleep(0.4)
    for ch, cur, target in pairs:
        now = read_angle(ch)
        print("  ch%-2d  %.1f -> %.1f   (now %.1f)"
              % (ch, cur, target, now if now is not None else -1))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))