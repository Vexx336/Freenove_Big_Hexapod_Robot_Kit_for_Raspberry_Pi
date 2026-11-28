#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""hexa_led.py — WS2812 control for the hexapod, over SPI (bus 3 on this board).

GPIO is mostly unreachable on this box (only 38 of 352 lines are requestable, and
`led_data` line 10 returns -EPROBE_DEFER). SPI works, so the LED ring is driven via
spidev using the vendor's bitbang encoder -- the same approach stock code uses on a
non-Pi board.

    python3 hexa_led.py off
    python3 hexa_led.py solid 0 64 0
    python3 hexa_led.py breathe 0 0 64 --count 16 --seconds 4
    python3 hexa_led.py status            # 3 green blinks = OK
"""
import argparse
import math
import sys
import time

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")

BUS = 3
DEV = 0
COUNT = 8          # default; adjust if the ring reports differently
BRIGHT = 64


def make(count=COUNT, bright=BRIGHT):
    from spi_ledpixel import Freenove_SPI_LedPixel
    led = Freenove_SPI_LedPixel(count, bright, sequence="GRB", bus=BUS, device=DEV)
    if not led.check_spi_state():
        raise SystemExit("SPI bus %d did not initialise" % BUS)
    return led


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["off", "solid", "breathe", "status", "blink"])
    ap.add_argument("r", nargs="?", type=int, default=0)
    ap.add_argument("g", nargs="?", type=int, default=0)
    ap.add_argument("b", nargs="?", type=int, default=0)
    ap.add_argument("--count", type=int, default=COUNT)
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--bright", type=int, default=BRIGHT)
    args = ap.parse_args()

    led = make(args.count, args.bright)
    try:
        if args.cmd == "off":
            led.set_all_led_color(0, 0, 0)
            print("leds off")

        elif args.cmd == "solid":
            led.set_all_led_color(args.r, args.g, args.b)
            print("solid %d,%d,%d" % (args.r, args.g, args.b))

        elif args.cmd == "blink":
            for _ in range(3):
                led.set_all_led_color(args.r, args.g, args.b)
                time.sleep(0.15)
                led.set_all_led_color(0, 0, 0)
                time.sleep(0.15)
            print("blinked")

        elif args.cmd == "status":
            for _ in range(3):
                led.set_all_led_color(0, 64, 0)
                time.sleep(0.12)
                led.set_all_led_color(0, 0, 0)
                time.sleep(0.12)
            print("status blinks done (3 green = alive)")

        elif args.cmd == "breathe":
            steps = 60
            dur = max(0.1, args.seconds)
            for i in range(steps):
                k = (math.sin(math.pi * i / steps)) ** 2
                led.set_all_led_color(int(args.r * k), int(args.g * k),
                                      int(args.b * k))
                time.sleep(dur / steps)
            led.set_all_led_color(0, 0, 0)
            print("breathed %d,%d,%d over %.1fs" % (args.r, args.g, args.b, dur))
    finally:
        led.led_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())