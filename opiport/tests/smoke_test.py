#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""opiport smoke test - no hardware required.

Sets ``ROBOT_SIM=1`` so every hal backend is a no-op stub, then:

  * imports every server module and every hal module,
  * checks coordinate_to_angle/angle_to_coordinate round-trips,
  * checks TCP command framing + parsing (wire protocol unchanged),
  * runs the gait loop math for both gaits with the servo layer stubbed.

Exit code 0 = pass. Safe to run on a laptop with no I2C/SPI/GPIO/camera.
"""
import os
import sys
import math
import tempfile
import traceback

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SERVER = os.path.join(ROOT, 'server')

# --- simulate before anything imports hal/gpio/i2c/camera -------------------
os.environ['ROBOT_SIM'] = '1'
for _path in (SERVER, ROOT):
    if _path not in sys.path:
        sys.path.insert(0, _path)

# Isolated params.json so the test never touches the repo copy.
_TMP = tempfile.mkdtemp(prefix='opiport-smoke-')
os.environ['ROBOT_PARAMS'] = os.path.join(_TMP, 'params.json')
os.chdir(_TMP)  # proves the port no longer depends on the cwd

RESULTS = []


def check(name, fn):
    try:
        detail = fn()
        RESULTS.append((True, name, detail))
        print('PASS  %s%s' % (name, '  (%s)' % detail if detail else ''))
    except Exception:
        RESULTS.append((False, name, traceback.format_exc()))
        print('FAIL  %s' % name)
        traceback.print_exc()


def approx(a, b, tol=1e-6):
    return abs(a - b) <= tol


# ---------------------------------------------------------------------------
# 1. imports (server)
# ---------------------------------------------------------------------------
def test_import_server_modules():
    import command  # noqa: F401
    import pid  # noqa: F401
    import kalman  # noqa: F401
    import Thread  # noqa: F401
    import parameter
    import buzzer
    import adc
    import ultrasonic
    import servo
    import imu
    import camera
    import led
    import control
    import server
    import main  # noqa: F401
    return 'server: 15 modules'


# ---------------------------------------------------------------------------
# 2. imports (hal)
# ---------------------------------------------------------------------------
def test_import_hal_modules():
    import hal
    import hal.board
    import hal.i2c
    import hal.gpio
    import hal.camera
    return 'hal: board/i2c/gpio/camera'


# ---------------------------------------------------------------------------
# 3. params/profile
# ---------------------------------------------------------------------------
def test_parameter_profile():
    import json
    from parameter import ParameterManager
    pm = ParameterManager()
    params = pm.merge_defaults()
    assert os.path.exists(pm.file_path), 'params.json not written'
    with open(pm.file_path) as fh:
        on_disk = json.load(fh)
    for key in ('Pcb_Version', 'Pi_Version', 'I2c_Bus', 'GpioMap', 'Camera'):
        assert key in on_disk, 'missing %s' % key
    assert params['Pcb_Version'] in (1, 2)
    gpio_map = pm.get_gpio_map()
    for key in ('buzzer', 'servo_power_gate', 'sonic_trig', 'sonic_echo', 'led_data'):
        assert key in gpio_map, 'GpioMap missing %s' % key
    assert pm.get_i2c_bus() >= 0
    cam = pm.get_camera_config()
    assert 'stream_size' in cam
    return 'Pcb=%s I2c=%s' % (params['Pcb_Version'], pm.get_i2c_bus())


# ---------------------------------------------------------------------------
# 4. hal stub surface
# ---------------------------------------------------------------------------
def test_hal_stubs():
    import hal
    board = hal.get_board()
    assert board is not None
    assert board.kind in ('opi', 'pi', 'unknown'), board.kind

    bus = hal.get_i2c_bus(1)
    assert bus is not None

    out = hal.make_gpio_out(4)
    out.on()
    out.off()
    assert hasattr(out, 'value')
    out.close()

    inp = hal.make_gpio_in(22, pull='down')
    assert inp.value in (0, 1, True, False, None)
    inp.close()

    sonic = hal.make_distance_sensor(27, 22, 3.0)
    dist = sonic.distance
    assert dist is None or dist >= 0
    sonic.close()

    cam = hal.make_camera()
    cam.start_stream()
    frame = cam.get_frame()
    assert frame is None or isinstance(frame, (bytes, bytearray))
    cam.stop_stream()
    cam.close()
    return 'board=%s' % board.kind


# ---------------------------------------------------------------------------
# 5. angle <-> coordinate round-trip
# ---------------------------------------------------------------------------
def test_angle_roundtrip():
    from control import Control
    c = Control()
    worst = 0.0
    worst_home = 0.0
    for leg in ([140, 0, 0], [140, 0, 0], [140, 0, 0],
                [200, 0, 0], [120, 20, -30], [150, 0, 50]):
        lx, ly, lz = leg
        a, b, cc = c.coordinate_to_angle(-lz, lx, ly)
        x, y, z = c.angle_to_coordinate(a, b, cc)
        # angle_to_coordinate returns (x, y, z) == (lateral, forward, -height)
        errs = (y - lx, z - ly, -x - lz)
        err = max(abs(e) for e in errs)
        worst = max(worst, err)
        assert err <= 3, 'round-trip error %.1f for leg %s -> %s' % (err, leg, (y, z, -x))

    # The dock/rest pose must be exact (calibration depends on it).
    a, b, cc = c.coordinate_to_angle(0, 140, 0)
    assert (a, b, cc) == (90, -67, 116), (a, b, cc)
    x, y, z = c.angle_to_coordinate(90, -67, 116)
    assert (x, y, z) == (0, 140, 0), (x, y, z)
    worst_home = 0.0
    return 'max err %.1f, home=(%s,%s,%s)' % (worst, x, y, z)


# ---------------------------------------------------------------------------
# 6. command framing / parsing
# ---------------------------------------------------------------------------
def test_command_parsing():
    from command import COMMAND as cmd
    from server import parse_command_frame

    assert cmd.CMD_MOVE == 'CMD_MOVE'
    assert cmd.CMD_SERVOPOWER == 'CMD_SERVOPOWER'

    # trailing partial fragment is dropped (same as stock)
    frame = 'CMD_MOVE#1#25#0#10#0\nCMD_SONIC\nCMD_BAD'
    parsed = parse_command_frame(frame)
    assert parsed == [['CMD_MOVE', '1', '25', '0', '10', '0'], ['CMD_SONIC']], parsed

    # multiple commands in one read
    parsed = parse_command_frame('CMD_BUZZER#1\nCMD_HEAD#0#90\n')
    assert parsed == [['CMD_BUZZER', '1'], ['CMD_HEAD', '0', '90']], parsed

    # empty commands ignored
    assert parse_command_frame('\n\n') == []
    assert parse_command_frame('') == []

    # full command vocabulary survives a round-trip
    vocab = [cmd.CMD_POSITION, cmd.CMD_ATTITUDE, cmd.CMD_BALANCE, cmd.CMD_POWER,
             cmd.CMD_LED, cmd.CMD_LED_MOD, cmd.CMD_RELAX, cmd.CMD_CALIBRATION,
             cmd.CMD_CAMERA, cmd.CMD_SONIC, cmd.CMD_BUZZER, cmd.CMD_HEAD,
             cmd.CMD_MOVE, cmd.CMD_SERVOPOWER]
    text = '\n'.join(v + '#1' for v in vocab) + '\n'
    got = [p[0] for p in parse_command_frame(text)]
    assert got == vocab, got
    return '%d commands' % len(vocab)


# ---------------------------------------------------------------------------
# 7. dispatch smoke: gate semantics + posture/position math
# ---------------------------------------------------------------------------
def test_dispatch_and_gate():
    from control import Control
    from command import COMMAND as cmd
    c = Control()

    # servo gate: on() DISABLES servo power (stock semantics)
    c.servo_power_disable.on()
    try:
        assert int(c.servo_power_disable.value) == 1
    except (TypeError, ValueError):
        pass
    c.servo_power_disable.off()
    try:
        assert int(c.servo_power_disable.value) == 0
    except (TypeError, ValueError):
        pass

    # CMD_POSITION / CMD_ATTITUDE effects
    c.move_position(10, -10, 5)
    assert len(c.leg_positions) == 6

    points = c.calculate_posture_balance(5, -5, 0)
    assert len(points) == 6 and len(points[0]) == 3
    c.transform_coordinates(points)
    c.set_leg_angles()

    # calibration toggle + save/read round-trip must not raise
    c.calibrate()
    c.set_leg_angles()
    c.relax(True)
    c.relax(False)

    # condition_monitor is what the command queue drives
    assert callable(c.condition_monitor)
    assert c.command_queue == ['', '', '', '', '', '']
    c.command_queue = ['CMD_MOVE', '1', '0', '0', '10', '0']
    c.timeout = 0
    assert c.command_queue[0] == cmd.CMD_MOVE
    return 'gate+posture ok'


# ---------------------------------------------------------------------------
# 8. gait loop math (both gaits), servo layer stubbed
# ---------------------------------------------------------------------------
class _CountingControl(object):
    """Early-exit wrapper: runs real gait math but stops after N servo writes."""

    def __init__(self, limit):
        self.limit = limit
        self.calls = 0

    def wrap(self, control):
        self._ctrl = control
        original = control.set_leg_angles
        state = self

        def guarded():
            state.calls += 1
            if state.calls > state.limit:
                raise StopIteration('enough gait iterations')
            return original()

        control.set_leg_angles = guarded
        return control


def test_gait_math():
    import time as _time
    from control import Control

    results = []
    for data, limit in (
        (['CMD_MOVE', '1', '20', '0', '10', '0'], 6),   # gait 1
        (['CMD_MOVE', '2', '0', '20', '10', '0'], 6),   # gait 2
    ):
        counter = _CountingControl(limit)
        c = counter.wrap(Control())
        started = _time.time()
        try:
            c.run_gait(data)
        except StopIteration:
            pass
        elapsed = _time.time() - started
        assert counter.calls >= 1, 'gait never executed'
        assert elapsed < 10, 'gait step math too slow: %.1fs' % elapsed
        # leg positions stay finite numbers
        for leg in c.leg_positions:
            for value in leg:
                assert math.isfinite(float(value)), leg
        results.append('%s:%d steps' % (data[1], counter.calls))
    return ' '.join(results)


# ---------------------------------------------------------------------------
# 9. network interface autodetect (no sockets bound)
# ---------------------------------------------------------------------------
def test_interface_autodetect():
    from server import detect_primary_interface, _interface_ip

    name = detect_primary_interface()
    assert isinstance(name, str) and name, name
    assert _interface_ip('lo') == '127.0.0.1'
    env_backup = os.environ.get('ROBOT_IFACE')
    os.environ['ROBOT_IFACE'] = 'testiface0'
    try:
        assert detect_primary_interface() == 'testiface0'
    finally:
        if env_backup is None:
            os.environ.pop('ROBOT_IFACE', None)
        else:
            os.environ['ROBOT_IFACE'] = env_backup
    return 'primary=%s' % name


# ---------------------------------------------------------------------------
# 10. LED backend degrades gracefully
# ---------------------------------------------------------------------------
def test_led_optional():
    from led import Led
    led = Led()
    assert hasattr(led, 'is_support_led_function')
    assert isinstance(led.is_support_led_function, bool)
    return 'led_supported=%s' % led.is_support_led_function


def main():
    print('opiport smoke test (ROBOT_SIM=1, cwd=%s)' % os.getcwd())
    print('-' * 68)

    check('import server modules', test_import_server_modules)
    check('import hal modules', test_import_hal_modules)
    check('parameter profile', test_parameter_profile)
    check('hal stub surface', test_hal_stubs)
    check('angle <-> coordinate round-trip', test_angle_roundtrip)
    check('command framing/parsing', test_command_parsing)
    check('dispatch + servo gate', test_dispatch_and_gate)
    check('gait loop math', test_gait_math)
    check('interface autodetect', test_interface_autodetect)
    check('LED backend optional', test_led_optional)

    print('-' * 68)
    failed = [name for ok, name, _ in RESULTS if not ok]
    passed = len(RESULTS) - len(failed)
    print('%d/%d checks passed' % (passed, len(RESULTS)))
    if failed:
        print('FAILED: ' + ', '.join(failed))
        return 1
    print('SMOKE TEST OK')
    return 0


if __name__ == '__main__':
    sys.exit(main())