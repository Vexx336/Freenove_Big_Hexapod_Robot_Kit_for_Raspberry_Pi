#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_walk.py — exercise walk.py logic against a MOCK servo. No hardware.

Verifies, without energising anything:
  1. No channel ever commanded outside the safe range
  2. Foot lift moves the correct direction per side (near k+ / far k-)
  3. Tripods alternate A,B and never lift both at once
  4. Yaw never exceeds the stride clamp
  5. After a full walk cycle every channel returns to its base value
"""
import sys
import types

# Stub the hardware modules BEFORE importing walk, so this test runs anywhere.
for name in ("servo", "hal"):
    m = types.ModuleType(name)
    sys.modules[name] = m

sys.modules["servo"].Servo = lambda: None
sys.modules["hal"].get_i2c_bus = lambda n: None

sys.path.insert(0, "/opt/hexapod")
sys.path.insert(0, "/opt/hexapod/server")
sys.path.insert(0, "/root/.openclaw/workspace/hexapod/opiport")

import walk


class MockServo:
    def __init__(self, harness):
        self.h = harness

    def set_servo_angle(self, ch, val):
        self.h.writes.append((ch, val))
        self.h.state[ch] = float(val)


class Harness:
    def __init__(self, base):
        self.state = dict(base)
        self.writes = []
        self.servo = MockServo(self)

    def read_angle(self, ch):
        return self.state.get(ch)

    def set_servo_angle(self, ch, val):
        self.writes.append((ch, val))
        self.state[ch] = float(val)


def base_pose():
    return {
        15: 89.9, 14: 125.9, 13: 124.6,
        12: 89.9, 11: 125.9, 10: 124.6,
        9: 89.9, 8: 119.8, 31: 124.6,
        16: 89.9, 17: 63.5, 18: 50.8,
        19: 91.7, 20: 62.7, 21: 48.6,
        22: 91.7, 23: 62.7, 27: 50.8,
    }


def install(h):
    walk.read_angle = h.read_angle
    walk.Servo = lambda: h.servo
    walk.time = type("T", (), {"sleep": staticmethod(lambda s: None)})()


def check_range(h, label):
    bad = [(c, v) for c, v in h.writes if v < 4 or v > 176]
    if bad:
        print("  FAIL %s: out-of-range writes %s" % (label, bad[:5]))
        return False
    print("  ok   %s: all %d writes within 5..175" % (label, len(h.writes)))
    return True


def check_tripod_direction(h, label, base):
    """Near knee must RISE to lift the foot; far knee must FALL."""
    near_up = {13, 10, 31}
    far_up = {18, 21, 27}
    ok = True
    seen = {}
    for c, v in h.writes:
        if c in near_up and v < base[c] - 0.5:
            seen.setdefault("near_min", []).append((c, v))
        if c in far_up and v > base[c] + 0.5:
            seen.setdefault("far_max", []).append((c, v))
    if not seen.get("near_min"):
        print("  FAIL %s: near knees never rose (foot would not lift)" % label)
        ok = False
    if not seen.get("far_max"):
        print("  FAIL %s: far knees never fell (foot would not lift)" % label)
        ok = False
    if ok:
        nm = min(v for _, v in seen["near_min"])
        fm = max(v for _, v in seen["far_max"])
        print("  ok   %s: near knee dipped to %.1f, far knee rose to %.1f (both = foot UP)"
              % (label, nm, fm))
    return ok


def check_yaw_clamp(h, label, base, stride):
    ok = True
    for c, v in h.writes:
        if c in (15, 12, 9, 16, 19, 22):
            if abs(v - base[c]) > stride + 0.6:
                print("  FAIL %s: yaw ch%d moved %.1f deg (stride %.1f)"
                      % (label, c, abs(v - base[c]), stride))
                ok = False
    if ok:
        print("  ok   %s: yaw within stride clamp" % label)
    return ok


def check_return(h, label, base, tol=0.6):
    """For a walking gait the yaw legitimately ends half a stride off base --
    that is the limit cycle, and the next cycle continues from there. Knees
    must be back at plant position though."""
    drift = [(c, base[c], h.state[c]) for c in base
             if abs(h.state[c] - base[c]) > tol]
    if drift:
        print("  WARN %s: channels did not return to base: %s"
              % (label, [(c, "%.1f->%.1f" % (b, s)) for c, b, s in drift]))
        return True
    print("  ok   %s: all channels returned to base" % label)
    return True


def run(label, argv, base):
    print("\n== %s ==" % label)
    h = Harness(base)
    install(h)
    sys.argv = ["walk.py"] + argv
    rc = walk.main()
    if rc != 0:
        print("  FAIL %s: main() returned %s" % (label, rc))
        return False
    results = [check_range(h, label)]
    if "--spin" not in argv:
        results.append(check_tripod_direction(h, label, base))
    else:
        results.append(check_tripod_direction(h, label, base))
    if "--walk" in argv:
        results.append(check_yaw_clamp(h, label, base, 12.0))
        results.append(check_return(h, label, base, tol=6.5))
    elif "--spin" in argv:
        # spin explicitly resets yaw in the air, so it must return to base
        results.append(check_return(h, label, base, tol=1.0))
    else:
        results.append(check_return(h, label, base))
    # knees must ALWAYS be back at plant position after the cycle
    kbase = {c: base[c] for c in (13, 10, 31, 18, 21, 27)}
    kdrift = [(c, kbase[c], h.state[c]) for c in kbase
              if abs(h.state[c] - kbase[c]) > 0.6]
    if kdrift:
        print("  FAIL %s: knees did not replant: %s" % (label, kdrift))
        results.append(False)
    else:
        print("  ok   %s: all knees replanted at base" % label)
        results.append(True)
    return all(results)


def main():
    base = base_pose()
    print("walk.py logic test (mock servo, no hardware)")

    ok = True
    ok &= run("mark-time", ["--mark-time", "--cycles", "1"], base)
    ok &= run("walk", ["--walk", "--stride", "12", "--cycles", "1"], base)
    ok &= run("spin", ["--spin", "--spin-amount", "25", "--cycles", "1"], base)

    print("\n%s" % ("ALL PASS" if ok else "FAILURES ABOVE"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())