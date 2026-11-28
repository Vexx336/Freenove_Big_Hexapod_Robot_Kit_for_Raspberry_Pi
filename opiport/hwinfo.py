#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""hwinfo.py — probe camera, buzzer/LED, and audio; emit JSON.

Run on the robot to establish what is actually present. Deliberately read-only
apart from an optional buzzer beep (--beep) so it is safe to run any time.
"""
import argparse
import glob
import json
import os
import subprocess
import sys


def sh(cmd):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                              timeout=10).stdout.strip()
    except Exception as e:
        return "<error: %s>" % e


def probe_video():
    devs = sorted(glob.glob("/dev/video*")) + sorted(glob.glob("/dev/media*"))
    return {
        "video_devices": devs,
        "present": bool([d for d in devs if "video" in d]),
        "lsmod": sh("lsmod | grep -iE 'uvcvideo|imx219|ov5640|ov13850|vin_v4l2|gc2145' "
                    "| awk '{print $1}' | tr '\\n' ' '"),
        "dmesg_sensor": sh("dmesg | grep -iE 'not an target chip|No such device|"
                           "cannot get sensor|csi mipi' | tail -5"),
        "v4l2_list": sh("v4l2-ctl --list-devices 2>&1 | head -20"),
    }


def probe_audio():
    return {
        "cards": sh("aplay -l 2>/dev/null | grep '^card'"),
        "capture": sh("arecord -l 2>/dev/null | grep '^card'"),
        "pcm_devices": sorted(os.listdir("/dev/snd")) if os.path.isdir("/dev/snd") else [],
        "has_i2s_codec": "es8389" in sh("aplay -l 2>/dev/null | grep '^card'").lower(),
    }


def probe_gpio():
    chips = sh("gpiodetect 2>/dev/null")
    named = []
    for line in sh("gpioinfo 2>/dev/null | grep -E '\"[a-z_]+\"'").splitlines():
        named.append(line.strip())
    leds = sorted(os.listdir("/sys/class/leds")) if os.path.isdir("/sys/class/leds") else []
    return {
        "chips": chips,
        "named_lines": named[:25],
        "leds": leds,
        "buzzer_gpio_pin_from_vendor_code": 17,
    }


def beep(gpio_pin=17, chip=None, secs=0.3):
    """Beep the vendor buzzer (GPIO 17) via gpioset, without gpiozero."""
    out = {}
    if chip is None:
        # find which chip owns the line
        for c in ("gpiochip0", "gpiochip1"):
            info = sh("gpioinfo %s 2>/dev/null" % c)
            n = int(sh("gpiodetect 2>/dev/null | grep %s | grep -oE '%s \\(([0-9]+) lines'"
                       % (c, c)).split("(")[-1].split()[0] or 0) if False else 0
            out[c] = "line %d: %s" % (gpio_pin, "present" if ("line %d:" % gpio_pin) in info else "absent")
    for c in ("gpiochip0", "gpiochip1"):
        r = sh("gpioset --mode=time --sec=%s %s %d=1 2>&1; echo rc=$?"
               % (secs, c, gpio_pin))
        out[c + "_try"] = r[-160:]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--beep", action="store_true")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()

    report = {
        "host": sh("hostname"),
        "board": sh("grep BOARD= /etc/orangepi-release 2>/dev/null"),
        "video": probe_video(),
        "audio": probe_audio(),
        "gpio": probe_gpio(),
    }
    if args.beep:
        report["beep"] = beep()

    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print("VIDEO")
        for k, v in report["video"].items():
            print("  %-14s %s" % (k, v))
        print("AUDIO")
        for k, v in report["audio"].items():
            print("  %-14s %s" % (k, v))
        print("GPIO")
        for k, v in report["gpio"].items():
            print("  %-14s %s" % (k, v))
        if "beep" in report:
            print("BEEP")
            for k, v in report["beep"].items():
                print("  %-14s %s" % (k, v))
    return 0


if __name__ == "__main__":
    sys.exit(main())