#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pca_state.py — the ONE correct way to read a PCA9685 channel state.

WHY THIS FILE EXISTS (2026-11-27)

Three separate bugs in this project were all the same bug: masking away the
FULL-ON/FULL-OFF bits and then misreading the result.

    off = ((hi << 8) | lo) & 0xFFF        # <-- WRONG

On a PCA9685 the OFF register is 12-bit *plus* a 13th meaning: when bit 4 of
OFF_H (value 0x10 in the byte, on a 16-bit read that is 0x1000) is set, the
channel is FULLY OFF regardless of the 12-bit value. Same story for ON_H bit 4 =
FULL-ON. Masking to 0xFFF throws that bit away, so:

  * A channel sitting in reset state (OFF_H = 0x10, i.e. full-off, no pulse) read
    as `off = 0`, which decodes to
        (0 * 20000/4096 - 500)/2000 * 180 = -45.0
    so every asleep channel reported a confident "-45.0 deg" pose. That is how
    "channels driving: 32" got printed for a board with no battery attached and
    both chips in SLEEP.

  * The original relax() wrote set_pwm(ch, 4096, 4096), which sets FULL-ON --
    i.e. "relax" actually energised the servo at 100% duty.

Also check MODE1 (0x00): bit 4 (0x10) is SLEEP. A powered-off-then-on PCA9685
comes up asleep with all channels full-off. Commanding angles to a sleeping chip
silently does nothing until set_pwm_freq() wakes it.

Rule: read the raw 16-bit values, test the flag bits FIRST, and only then decode
a pulse. Never mask before testing.

Usage:
    from pca_state import read_channel, describe

    st = read_channel(bus, 14)
    st["state"]   # 'pulse' | 'full_on' | 'full_off'
    st["angle"]   # float only when state == 'pulse', else None
"""

ADDR_LOW = 0x40     # channels 16..31 (offset 16)
ADDR_HIGH = 0x41    # channels 0..15

MODE1 = 0x00
MODE2 = 0x01
LED0_ON_L = 0x06

FULL_ON_BIT = 0x1000     # ON_H bit 4 -> channel forced fully ON
FULL_OFF_BIT = 0x1000    # OFF_H bit 4 -> channel forced fully OFF
PULSE_WIDTH_BITS = 0xFFF

# 50 Hz servo mapping used everywhere in this project:
#   pulse_us = 500 + angle/180 * 2000
#   off_counts = pulse_us / 20000 * 4096
PULSE_MIN_US = 500.0
PULSE_SPAN_US = 2000.0
CYCLE_US = 20000.0
COUNTS = 4096.0


def _addr_offset(channel):
    if 0 <= channel < 16:
        return ADDR_HIGH, channel
    if 16 <= channel < 32:
        return ADDR_LOW, channel - 16
    raise ValueError("channel out of range 0..31: %r" % (channel,))


def counts_to_angle(off_counts):
    """Decode a 12-bit off count to servo degrees."""
    return (off_counts * CYCLE_US / COUNTS - PULSE_MIN_US) / PULSE_SPAN_US * 180.0


def angle_to_counts(angle):
    """Encode servo degrees to a 12-bit off count."""
    pulse_us = PULSE_MIN_US + angle / 180.0 * PULSE_SPAN_US
    return int(round(pulse_us / CYCLE_US * COUNTS))


def chip_mode(bus, addr):
    """Return {'addr','mode1','mode2','sleeping','restart'} for a chip ADDRESS.

    Takes 0x40/0x41 directly. (An earlier version took a *channel* and mapped it
    to an address, which made callers pass 0x40 and blow up with
    "channel out of range 0..31: 64". Address in, address out.)
    """
    if addr not in (ADDR_LOW, ADDR_HIGH):
        raise ValueError("not a PCA9685 address: 0x%02x" % addr)
    mode1 = bus.read_byte_data(addr, MODE1)
    mode2 = bus.read_byte_data(addr, MODE2)
    return {
        "addr": addr,
        "mode1": mode1,
        "mode2": mode2,
        "sleeping": bool(mode1 & 0x10),
        "restart": bool(mode1 & 0x80),
    }


def read_channel(bus, channel):
    """Read one channel without destroying flag information.

    Returns a dict:
        channel, addr, state ('pulse'|'full_on'|'full_off'),
        on_counts, off_counts (raw 12-bit, flag bits already stripped),
        angle (float when state=='pulse' else None),
        raw_on (16-bit incl. flag), raw_off (16-bit incl. flag)
    """
    addr, off_ch = _addr_offset(channel)
    base = LED0_ON_L + 4 * off_ch
    on_l = bus.read_byte_data(addr, base)
    on_h = bus.read_byte_data(addr, base + 1)
    off_l = bus.read_byte_data(addr, base + 2)
    off_h = bus.read_byte_data(addr, base + 3)

    raw_on = (on_h << 8) | on_l
    raw_off = (off_h << 8) | off_l

    # Test flag bits BEFORE masking.
    if raw_on & FULL_ON_BIT:
        return {
            "channel": channel, "addr": addr, "state": "full_on",
            "on_counts": PULSE_WIDTH_BITS, "off_counts": 0,
            "angle": None, "raw_on": raw_on, "raw_off": raw_off,
        }
    if raw_off & FULL_OFF_BIT:
        return {
            "channel": channel, "addr": addr, "state": "full_off",
            "on_counts": raw_on & PULSE_WIDTH_BITS, "off_counts": 0,
            "angle": None, "raw_on": raw_on, "raw_off": raw_off,
        }

    off_counts = raw_off & PULSE_WIDTH_BITS
    return {
        "channel": channel, "addr": addr, "state": "pulse",
        "on_counts": raw_on & PULSE_WIDTH_BITS,
        "off_counts": off_counts,
        "angle": counts_to_angle(off_counts),
        "raw_on": raw_on, "raw_off": raw_off,
    }


def describe(bus, channels=range(32)):
    """Human-readable dump used for bring-up."""
    modes = {}
    for ch in channels:
        st = read_channel(bus, ch)
        if st["addr"] not in modes:
            modes[st["addr"]] = chip_mode(bus, st["addr"])
        m = modes[st["addr"]]
        flag = "SLEEP" if m["sleeping"] else "awake"
        ang = "%7.1f" % st["angle"] if st["angle"] is not None else "   n/a "
        print("  ch%-2d 0x%02x %-8s %-5s on=%4d off=%4d angle=%s"
              % (ch, st["addr"], st["state"], flag,
                 st["on_counts"], st["off_counts"], ang))
    return modes


if __name__ == "__main__":
    import sys
    sys.path.insert(0, "/opt/hexapod/server")
    from hal import get_i2c_bus
    bus = get_i2c_bus()
    describe(bus, range(32))