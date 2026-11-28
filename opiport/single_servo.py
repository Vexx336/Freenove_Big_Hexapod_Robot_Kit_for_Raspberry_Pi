#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""single_servo.py — drive ONE servo channel slowly and report what it does.

Purpose: determine whether a servo is (a) not powered, (b) powered but mechanically
blocked, or (c) powered and working. Reads the ADS7830 pack channel (ch4, averaged
with a mux settle delay) before/during/after so we stop trusting the noisy 2-read
"stable byte" method.

    python3 single_servo.py 13 116 150      # ch13 from 116 toward 150
    python3 single_servo.py 13 150 116      # and back
"""
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from adc import ADC

COEF = 3.0
ADDR = 0x48
CMD = 0x84


def read_ch(adc, ch, n=8):
    """Averaged reading with an explicit mux settle. Bypasses _read_stable_byte."""
    vals = []
    for _ in range(n):
        command = CMD | ((((ch << 2) | (ch >> 1)) & 0x07) << 4)
        adc.i2c_bus.write_byte(ADDR, command)
        time.sleep(0.01)                      # let the mux settle
        vals.append(adc.i2c_bus.read_byte(ADDR))
        time.sleep(0.01)
    raw = sum(vals) / len(vals)
    return round(raw / 255.0 * 5 * COEF, 2)


def main():
    if len(sys.argv) < 4:
        print(__doc__)
        return 2
    ch = int(sys.argv[1])
    start = int(sys.argv[2])
    end = int(sys.argv[3])

    s = Servo()
    a = ADC()

    print("ch%d : %d -> %d" % (ch, start, end), flush=True)
    s.set_servo_angle(ch, start)
    time.sleep(0.8)
    v0 = read_ch(a, 4)
    print("  resting pack V = %.2f" % v0, flush=True)

    print("  stepping 1 deg / 120 ms, watching pack V ...", flush=True)
    step = 1 if end > start else -1
    worst = 0.0
    for ang in range(start, end + step, step):
        s.set_servo_angle(ch, ang)
        time.sleep(0.12)
        if (ang - start) % 4 == 0:
            v = read_ch(a, 4, n=4)
            sag = v0 - v
            worst = max(worst, sag)
            print("    %3d deg   V=%.2f   sag=%+.2f" % (ang, v, -sag), flush=True)

    print("  holding at %d for 2 s ..." % end, flush=True)
    time.sleep(2.0)
    v1 = read_ch(a, 4)
    print("  held V = %.2f   (worst sag during move %+.2f)" % (v1, -worst), flush=True)

    print("\ninterpretation:", flush=True)
    if worst > 0.25:
        print("  pack sagged -> servo IS powered and IS drawing current.", flush=True)
        print("  If the joint did not visibly move, it is mechanically blocked", flush=True)
        print("  (wrong horn index or a binding link), not electrically dead.", flush=True)
    else:
        print("  no meaningful sag -> this channel is not drawing current.", flush=True)
        print("  Servo bus power or that servo's connector is the suspect.", flush=True)

    return 0


if __name__ == "__main__":
    sys.exit(main())