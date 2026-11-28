# -*- coding: utf-8 -*-
"""I2C bus access for the opiport HAL.

Replaces the stock ``smbus.SMBus(1)`` hardcode. The bus number is resolved in
this order:

  1. ``ROBOT_I2C_BUS`` environment variable
  2. ``params.json:I2c_Bus`` (``ROBOT_PARAMS`` path, else ``./params.json``)
  3. the ``preferred`` argument (default ``1``)

Backend preference: ``smbus2`` (has a clean ``close()``) then legacy ``smbus``.
If neither is installed, or no ``/dev/i2c-N`` node is present, a logging stub is
returned so the stack still imports (loudly - real hardware needs the real bus).

``ROBOT_SIM=1`` short-circuits everything to the stub.
"""
import os
import glob
import json

__all__ = ["open_bus", "resolve_bus_number", "SimI2C", "available_buses"]


def _sim_enabled():
    return os.environ.get("ROBOT_SIM", "").strip().lower() in ("1", "true", "yes", "on")


class SimI2C(object):
    """No-op I2C bus with the smbus surface. Every read returns 0."""

    def __init__(self, bus_number=1, reason="ROBOT_SIM=1"):
        self.bus_number = bus_number
        self.reason = reason
        self._warned = False

    def _note(self, what):
        if not self._warned:
            print("[hal.i2c] simulated bus %s (%s): ignoring %s"
                  % (self.bus_number, self.reason, what))
            self._warned = True

    # smbus-compatible surface -------------------------------------------------
    def write_byte_data(self, addr, reg, value):
        self._note("write_byte_data")
        return 0

    def read_byte_data(self, addr, reg):
        self._note("read_byte_data")
        return 0

    def write_byte(self, addr, value):
        self._note("write_byte")
        return 0

    def read_byte(self, addr):
        self._note("read_byte")
        return 0

    def write_i2c_block_data(self, addr, reg, values):
        self._note("write_i2c_block_data")
        return 0

    def read_i2c_block_data(self, addr, reg, length):
        self._note("read_i2c_block_data")
        return [0] * length

    def close(self):
        pass

    def __repr__(self):
        return "SimI2C(bus=%s)" % self.bus_number


def available_buses():
    """Bus numbers that exist as ``/dev/i2c-N`` nodes, ascending."""
    numbers = []
    for path in glob.glob("/dev/i2c-*"):
        suffix = os.path.basename(path).rsplit("-", 1)[-1]
        try:
            numbers.append(int(suffix))
        except ValueError:
            continue
    return sorted(set(numbers))


def resolve_bus_number(preferred=1):
    """Resolve the bus number without importing ``parameter`` (avoids cycles)."""
    env = os.environ.get("ROBOT_I2C_BUS")
    if env is not None and env.strip() != "":
        try:
            return int(env)
        except ValueError:
            print("[hal.i2c] ignoring non-integer ROBOT_I2C_BUS=%r" % env)

    candidates = []
    if os.environ.get("ROBOT_PARAMS"):
        candidates.append(os.environ["ROBOT_PARAMS"])
    candidates.append("params.json")
    for path in candidates:
        if not path or not os.path.exists(path):
            continue
        try:
            with open(path, "r") as handle:
                value = json.load(handle).get("I2c_Bus")
            if value is not None:
                return int(value)
        except (OSError, ValueError, json.JSONDecodeError):
            continue
    return int(preferred)


def _load_backend():
    """Return (name, module) for the best available I2C backend, or (None, None)."""
    try:
        import smbus2  # noqa: F401
        return "smbus2", smbus2
    except Exception:
        pass
    try:
        import smbus  # noqa: F401
        return "smbus", smbus
    except Exception:
        return None, None


def _candidate_order(preferred):
    """Try the requested bus first, then the usual suspects, then any node."""
    order = [preferred, 0, 2, 1]
    for number in available_buses():
        order.append(number)
    seen = []
    for number in order:
        if number not in seen:
            seen.append(number)
    return seen


def open_bus(n=1):
    """Open an I2C bus. Falls back to :class:`SimI2C` with a loud warning."""
    preferred = resolve_bus_number(n)

    if _sim_enabled():
        return SimI2C(preferred)

    backend_name, backend = _load_backend()
    if backend is None:
        print("[hal.i2c] WARNING: neither smbus2 nor smbus is installed; "
              "I2C access is stubbed. Install python3-smbus/smbus2 on the board.")
        return SimI2C(preferred, reason="no smbus backend")

    nodes = available_buses()
    errors = []
    for number in _candidate_order(preferred):
        # If the kernel exposes i2c nodes at all, skip numbers without one.
        if nodes and number not in nodes:
            continue
        try:
            bus = backend.SMBus(number)
        except Exception as error:  # OSError/PermissionError/...
            errors.append("i2c-%s: %s" % (number, error))
            continue
        print("[hal.i2c] opened /dev/i2c-%s via %s" % (number, backend_name))
        return bus

    detail = "; ".join(errors) if errors else "no /dev/i2c-* nodes found"
    print("[hal.i2c] WARNING: could not open an I2C bus (%s); using stub." % detail)
    return SimI2C(preferred, reason=detail)


if __name__ == "__main__":
    print("available buses:", available_buses())
    print("resolved:", resolve_bus_number())