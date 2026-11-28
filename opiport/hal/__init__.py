# -*- coding: utf-8 -*-
"""opiport hardware abstraction layer.

One import surface for every board-specific concern, so the ported
``server/`` modules never touch the Pi-only GPIO/camera libraries or raw
``smbus`` again.

    from hal import make_gpio_out, get_i2c_bus, get_board, ...

Set ``ROBOT_SIM=1`` to make every backend a logging no-op stub with the same
interface - the whole stack then imports and runs on a laptop with no hardware.
"""
from .board import BoardInfo, get_board, detect
from .i2c import (open_bus, resolve_bus_number, SimI2C, available_buses)
from .gpio import (OutPin, InPin, HC_SR04DistanceSensor, resolve_gpio_map,
                   GPIO_MAP_DEFAULTS, DEFAULT_CHIP)
from .camera import Camera, CameraBackend, StreamingOutput

__all__ = [
    # board
    "BoardInfo", "get_board", "detect",
    # i2c
    "get_i2c_bus", "get_bus_number", "available_buses", "SimI2C",
    # gpio
    "make_gpio_out", "make_gpio_in", "make_distance_sensor",
    "gpio_map", "GPIO_MAP_DEFAULTS", "DEFAULT_CHIP",
    # camera
    "make_camera", "Camera", "CameraBackend", "StreamingOutput",
]


# --- factory functions (the frozen contract from BRIEF.md) ------------------

def get_i2c_bus(n=1):
    """Open the resolved I2C bus (smbus2/smbus, else a logging stub)."""
    return open_bus(n)


def get_bus_number(n=1):
    """Just the resolved *bus number* (for libs that take a number, e.g. mpu6050)."""
    return resolve_bus_number(n)


def make_gpio_out(pin, active_high=True):
    """Digital output on ``pin`` (libgpiod line offset)."""
    return OutPin(pin, active_high=active_high)


def make_gpio_in(pin, pull=None):
    """Digital input on ``pin``; ``pull`` in ``{None, 'up', 'down'}``."""
    return InPin(pin, pull=pull)


def make_distance_sensor(trig, echo, max_distance=3.0):
    """HC-SR04 sensor; ``.distance`` is metres, EMA-smoothed."""
    return HC_SR04DistanceSensor(trig, echo, max_distance=max_distance)


def make_camera(preview_size=(640, 480), hflip=False, vflip=False,
                stream_size=(400, 300)):
    """V4L2/JPEG camera with the stock ``Camera`` surface."""
    return Camera(preview_size=preview_size, hflip=hflip, vflip=vflip,
                  stream_size=stream_size)


def gpio_map(params_file=None):
    """Resolved ``GpioMap`` (OPi defaults overlaid with params.json)."""
    return resolve_gpio_map(params_file)