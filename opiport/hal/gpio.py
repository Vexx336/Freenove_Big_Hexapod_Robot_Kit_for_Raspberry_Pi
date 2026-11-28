# -*- coding: utf-8 -*-
"""GPIO access for the opiport HAL (libgpiod, not the Pi-only GPIO libraries).

Everything the stock server did through the Pi GPIO library (buzzer, servo
power gate, HC-SR04 ultrasonic) is rebuilt on ``libgpiod`` line handles:

  * :class:`OutPin`   - digital output (``.on()`` / ``.off()`` / ``.value``)
  * :class:`InPin`    - digital input with optional pull
  * :class:`HC_SR04DistanceSensor` - native trig/echo timing, ``.distance`` in
    **metres**, EMA-smoothed

Chip/line selection comes from ``GpioMap`` (params.json), with the same OPi
defaults used by ``parameter.py``/``control.py``. ``gpiod`` exposes a line by
name or offset; we pass the integer through as an offset on the first available
``gpiochip`` unless the map supplies an explicit ``chip``.

``ROBOT_SIM=1`` yields stub pins that record state and log what they would do.
"""
import os
import time

__all__ = ["OutPin", "InPin", "HC_SR04DistanceSensor", "DEFAULT_CHIP",
           "GPIO_MAP_DEFAULTS", "resolve_gpio_map"]

DEFAULT_CHIP = "gpiochip0"

# Shared with parameter.py / control.py - keep the numbers in one visible place.
GPIO_MAP_DEFAULTS = {
    "buzzer": 7,
    "servo_power_gate": 4,
    "sonic_trig": 27,
    "sonic_echo": 22,
    "led_data": 10,
}

_SIM_VALUES = ("1", "true", "yes", "on")


def _sim_enabled():
    return os.environ.get("ROBOT_SIM", "").strip().lower() in _SIM_VALUES


def _load_gpiod():
    """Return the modern ``gpiod`` module, or None if unavailable."""
    try:
        import gpiod
        # libgpiod v2 moved constants under gpiod.line; v1 has them top level.
        if not (hasattr(gpiod, "Line") or hasattr(gpiod, "request_lines")
                or hasattr(gpiod, "Chip")):
            return None
        return gpiod
    except Exception:
        return None


def resolve_gpio_map(params_file=None):
    """GpioMap defaults overlaid with params.json ``GpioMap`` (if present)."""
    import json

    mapping = dict(GPIO_MAP_DEFAULTS)
    candidates = []
    if params_file:
        candidates.append(params_file)
    if os.environ.get("ROBOT_PARAMS"):
        candidates.append(os.environ["ROBOT_PARAMS"])
    candidates.append("params.json")
    for path in candidates:
        if not path or not os.path.exists(path):
            continue
        try:
            with open(path, "r") as handle:
                user = (json.load(handle) or {}).get("GpioMap") or {}
            for key, value in user.items():
                if key in mapping and value is not None:
                    mapping[key] = value
        except (OSError, ValueError):
            continue
    return mapping


class _StubPin(object):
    """Shared sim/fallback pin. Keeps the surface identical to real pins."""

    def __init__(self, pin, chip=DEFAULT_CHIP, active_high=True, direction="out",
                 reason="ROBOT_SIM=1"):
        self.pin = pin
        self.chip = chip
        self.active_high = active_high
        self.direction = direction
        self.reason = reason
        self._value = 0
        self._closed = False
        self._warned = False
        print("[hal.gpio] %s pin %s on %s is stubbed (%s)"
              % (direction, pin, chip, reason))

    @property
    def value(self):
        return self._value

    @value.setter
    def value(self, new_value):
        self._value = 1 if new_value else 0

    def on(self):
        self._assign(1)

    def off(self):
        self._assign(0)

    def _assign(self, logical):
        physical = logical if self.active_high else (not logical)
        self._value = 1 if physical else 0

    def close(self):
        self._closed = True

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()


class OutPin(_StubPin):
    """Digital output backed by a libgpiod line request."""

    def __init__(self, pin, chip=DEFAULT_CHIP, active_high=True):
        gpiod = None if _sim_enabled() else _load_gpiod()
        if gpiod is None:
            reason = "ROBOT_SIM=1" if _sim_enabled() else "libgpiod unavailable"
            _StubPin.__init__(self, pin, chip=chip, active_high=active_high,
                              direction="out", reason=reason)
            return
        _StubPin.__init__(self, pin, chip=chip, active_high=active_high,
                          direction="out", reason="libgpiod")
        self._gpiod = gpiod
        self._line = self._request_line(gpiod, pin, chip, output=True)
        self.off()

    def _request_line(self, gpiod, pin, chip, output):
        """Request one line as input/output across libgpiod v1 and v2 APIs."""
        try:
            chip_obj = gpiod.Chip(chip)
        except Exception as error:
            print("[hal.gpio] cannot open %s (%s); pin %s stays stubbed"
                  % (chip, error, pin))
            return None
        try:
            if hasattr(gpiod, "LineSettings"):  # libgpiod v2
                settings = gpiod.LineSettings(
                    direction=(gpiod.line.Direction.OUTPUT if output
                               else gpiod.line.Direction.INPUT))
                request = chip_obj.request_lines(
                    consumer="hexapod",
                    config={pin: settings})
                return request
            # libgpiod v1
            flags = gpiod.LINE_REQ_DIR_OUT if output else gpiod.LINE_REQ_DIR_IN
            return chip_obj.get_line(pin).request(consumer="hexapod", type=flags)
        except Exception as error:
            print("[hal.gpio] line request for pin %s failed (%s); stubbing"
                  % (pin, error))
            return None

    def on(self):
        if getattr(self, "_line", None) is not None:
            self._set_line(1)
        _StubPin.on(self)

    def off(self):
        if getattr(self, "_line", None) is not None:
            self._set_line(0)
        _StubPin.off(self)

    def _set_line(self, logical):
        physical = logical if self.active_high else (1 - logical)
        line = self._line
        try:
            if hasattr(line, "set_value"):          # v2 request
                line.set_value(self.pin, physical)
            elif hasattr(line, "set_value"):        # v1 single-line handle
                line.set_value(physical)
            else:
                line.set_value(physical)
        except Exception:
            pass

    def close(self):
        line = getattr(self, "_line", None)
        if line is not None:
            try:
                line.release()
            except Exception:
                pass
            self._line = None
        _StubPin.close(self)


class InPin(_StubPin):
    """Digital input with optional pull-up/down (`pull` in {up, down, None})."""

    def __init__(self, pin, pull=None, chip=DEFAULT_CHIP, active_high=True):
        _StubPin.__init__(self, pin, chip=chip, active_high=active_high,
                          direction="in",
                          reason="ROBOT_SIM=1" if _sim_enabled() else "libgpiod")
        self.pull = pull
        self._gpiod = None
        if not _sim_enabled():
            gpiod = _load_gpiod()
            if gpiod is not None:
                self._gpiod = gpiod
                self._line = self._request_line(gpiod, pin, chip, pull)
            else:
                self._line = None
                self.reason = "libgpiod unavailable"
        else:
            self._line = None

    def _request_line(self, gpiod, pin, chip, pull):
        try:
            chip_obj = gpiod.Chip(chip)
        except Exception as error:
            print("[hal.gpio] cannot open %s (%s); input pin %s stubbed"
                  % (chip, error, pin))
            return None
        try:
            if hasattr(gpiod, "LineSettings"):  # v2
                bias = gpiod.line.Bias.AS_IS
                if pull == "up":
                    bias = gpiod.line.Bias.PULL_UP
                elif pull == "down":
                    bias = gpiod.line.Bias.PULL_DOWN
                settings = gpiod.LineSettings(
                    direction=gpiod.line.Direction.INPUT, bias=bias)
                return chip_obj.request_lines(consumer="hexapod",
                                              config={pin: settings})
            flags = gpiod.LINE_REQ_DIR_IN  # v1
            if pull == "up":
                flags |= getattr(gpiod, "LINE_REQ_FLAG_BIAS_PULL_UP", 0)
            elif pull == "down":
                flags |= getattr(gpiod, "LINE_REQ_FLAG_BIAS_PULL_DOWN", 0)
            return chip_obj.get_line(pin).request(consumer="hexapod", type=flags)
        except Exception as error:
            print("[hal.gpio] input line request for pin %s failed (%s)"
                  % (pin, error))
            return None

    @property
    def value(self):
        line = getattr(self, "_line", None)
        if line is None:
            return 0
        try:
            if hasattr(line, "get_value"):
                read = line.get_value()
                if isinstance(read, dict):
                    read = read.get(self.pin, 0)
            else:
                read = 0
        except Exception:
            return 0
        return read if self.active_high else (1 - int(bool(read)))

    def close(self):
        line = getattr(self, "_line", None)
        if line is not None:
            try:
                line.release()
            except Exception:
                pass
            self._line = None
        _StubPin.close(self)


class HC_SR04DistanceSensor(object):
    """HC-SR04 ultrasonic sensor on libgpiod, stock-compatible surface.

    ``distance`` is in **metres**, EMA-smoothed, matching the stock
    ``DistanceSensor.distance`` contract that ``ultrasonic.py`` uses.
    ``max_distance`` clips readings like the stock sensor did.
    """

    SPEED_OF_SOUND = 343.0  # m/s at ~20 C
    EMA_ALPHA = 0.3
    DEFAULT_TIMEOUT = 0.03  # ~5 m round-trip

    def __init__(self, trigger, echo, max_distance=3.0, chip=DEFAULT_CHIP):
        self.trigger = trigger
        self.echo = echo
        self.max_distance = float(max_distance)
        self.chip = chip
        self._ema = None
        self._stub = _sim_enabled()
        self._reason = "ROBOT_SIM=1" if self._stub else "libgpiod"

        if self._stub:
            print("[hal.gpio] HC-SR04 (trig %s / echo %s) stubbed (ROBOT_SIM=1)"
                  % (trigger, echo))
            self._trig_pin = None
            self._echo_pin = None
            return

        gpiod = _load_gpiod()
        if gpiod is None:
            print("[hal.gpio] libgpiod unavailable; HC-SR04 stubbed")
            self._stub = True
            self._reason = "libgpiod unavailable"
            self._trig_pin = None
            self._echo_pin = None
            return

        self._trig_pin = OutPin(trigger, chip=chip)
        self._echo_pin = InPin(echo, chip=chip, pull=None)

    @property
    def distance(self):
        """Metres, EMA-smoothed; None if the echo never returned."""
        raw = self._measure()
        if raw is None:
            return None
        if raw > self.max_distance:
            raw = self.max_distance
        if self._ema is None:
            self._ema = raw
        else:
            self._ema = (self.EMA_ALPHA * raw) + ((1.0 - self.EMA_ALPHA) * self._ema)
        return self._ema

    def _measure(self):
        """One trig/echo round-trip in metres, or None on timeout."""
        if self._stub:
            return None
        import time as _time

        # 10 us trigger pulse.
        self._trig_pin.off()
        _time.sleep(0.000002)
        self._trig_pin.on()
        _time.sleep(0.00001)
        self._trig_pin.off()

        deadline = _time.time() + self.DEFAULT_TIMEOUT
        # Wait for echo to go high.
        while self._echo_pin.value == 0:
            if _time.time() > deadline:
                return None
        start = _time.perf_counter()
        while self._echo_pin.value == 1:
            if _time.time() > deadline:
                return None
        end = _time.perf_counter()

        seconds = end - start
        distance = (seconds * self.SPEED_OF_SOUND) / 2.0
        if distance <= 0 or distance > (self.max_distance * 2):
            return None
        return distance

    def close(self):
        for pin in (getattr(self, "_trig_pin", None), getattr(self, "_echo_pin", None)):
            if pin is not None:
                try:
                    pin.close()
                except Exception:
                    pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()


if __name__ == "__main__":
    print("GpioMap defaults:", GPIO_MAP_DEFAULTS)
    pin = OutPin(GPIO_MAP_DEFAULTS["servo_power_gate"])
    pin.on()
    print("gate on ->", pin.value)
    pin.off()
    print("gate off ->", pin.value)
    pin.close()
    sonic = HC_SR04DistanceSensor(GPIO_MAP_DEFAULTS["sonic_trig"],
                                  GPIO_MAP_DEFAULTS["sonic_echo"])
    print("distance:", sonic.distance)
    sonic.close()