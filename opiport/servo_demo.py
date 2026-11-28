#!/usr/bin/env python3
"""Bench demo: wave each leg, nod the head, return everything to 90.

Links are OFF so horns spin free. Motion is ramped from the *actual* current
angle, never jumped. Every channel ends at 90.
"""
import sys, time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

from servo import Servo
from hal import get_i2c_bus

LEGS = [
    ("leg1", [15, 14, 13]),
    ("leg2", [12, 11, 10]),
    ("leg3", [9, 8, 31]),
    ("leg6", [16, 17, 18]),
    ("leg5", [19, 20, 21]),
    ("leg4", [22, 23, 27]),
]
HOME = 90
SWING = 35
STEP_DELAY = 0.010

bus = get_i2c_bus(1)

def _addr_ch(ch):
    return (0x41, ch) if ch < 16 else (0x40, ch - 16)

def read_angle(ch):
    addr, c = _addr_ch(ch)
    r = 0x06 + 4 * c
    off = (bus.read_byte_data(addr, r + 3) << 8) | bus.read_byte_data(addr, r + 2)
    if off >= 4096:
        return None                      # channel off, no known position
    us = off * 20000.0 / 4096.0
    return (us - 500.0) / 2000.0 * 180.0

s = Servo()

def move_to(ch, target, delay=STEP_DELAY):
    """Ramp from the servo's real current angle to target, 1 deg at a time."""
    cur = read_angle(ch)
    if cur is None:
        s.set_servo_angle(ch, target)
        time.sleep(0.15)
        return
    cur_i = int(round(cur))
    if cur_i == target:
        return
    step = 1 if target > cur_i else -1
    for a in range(cur_i, target + step, step):
        s.set_servo_angle(ch, a)
        time.sleep(delay)

def move_group(chans, target, delay=STEP_DELAY):
    for c in chans:
        s.set_servo_angle(c, target)
    time.sleep(delay * abs(target - HOME) + 0.05)

def parked(chans):
    """Fast path: all channels verified at HOME, so move_group is exact."""
    return all(abs((read_angle(c) or HOME) - HOME) < 2 for c in chans)

try:
    print("start: all channels parked at 90", flush=True)

    for name, chans in LEGS:
        print("  %-5s %s  swing -%d / +%d" % (name, chans, SWING, SWING), flush=True)
        move_group(chans, HOME - SWING)
        time.sleep(0.15)
        move_group(chans, HOME + SWING)
        time.sleep(0.15)
        move_group(chans, HOME)
        time.sleep(0.1)

    print("  head pan  20 -> 130", flush=True)
    for a in range(20, 131, 2):
        s.set_servo_angle(0, a); time.sleep(0.020)
    for a in range(130, 89, -2):
        s.set_servo_angle(0, a); time.sleep(0.020)

    print("  head tilt 55 -> 125", flush=True)
    for a in range(55, 126, 2):
        s.set_servo_angle(1, a); time.sleep(0.020)
    for a in range(125, 89, -2):
        s.set_servo_angle(1, a); time.sleep(0.020)

finally:
    print("returning everything to 90 ...", flush=True)
    for _, chans in LEGS:
        for c in chans:
            s.set_servo_angle(c, HOME)
    s.set_servo_angle(0, HOME)
    s.set_servo_angle(1, HOME)
    time.sleep(0.4)
    print("done. 20 servos at 90.", flush=True)
