# -*- coding: utf-8 -*-
"""Board detection for the opiport hardware abstraction layer.

Answers one question: *what board is this?* so the rest of the stack can pick
backends and profiles without hardcoding Raspberry Pi assumptions.

Detected from:
  * ``/proc/device-tree/model`` (or ``/sys/firmware/devicetree/base/model``)
  * ``/proc/cpuinfo``

``kind`` is one of ``{"opi", "pi", "unknown"}``. Never raises: an unreadable
tree is simply an unknown board.
"""
import os

__all__ = ["BoardInfo", "detect", "get_board"]

_MODEL_PATHS = (
    "/proc/device-tree/model",
    "/sys/firmware/devicetree/base/model",
    "/sys/firmware/devicetree/base/compatible",
)


class BoardInfo(object):
    """Immutable-ish description of the host board."""

    def __init__(self, kind="unknown", model="", soc="", is_opi=False, is_pi=False):
        self.kind = kind
        self.model = model
        self.soc = soc
        self.is_opi = bool(is_opi)
        self.is_pi = bool(is_pi)

    def as_dict(self):
        return {
            "kind": self.kind,
            "model": self.model,
            "soc": self.soc,
            "is_opi": self.is_opi,
            "is_pi": self.is_pi,
        }

    def __repr__(self):
        return "BoardInfo(kind=%r, model=%r, soc=%r)" % (self.kind, self.model, self.soc)

    # Convenience aliases so callers can be sloppy about naming.
    @property
    def name(self):
        return self.model or self.soc or self.kind


def _read_text(path):
    """Read a device-tree string, tolerant of trailing NUL bytes."""
    try:
        with open(path, "r", errors="replace") as handle:
            text = handle.read()
    except OSError:
        return ""
    return text.replace("\x00", " ").strip()


def _detect_platform():
    """Return (model, soc) from the device tree / cpuinfo, best effort."""
    model = ""
    for path in _MODEL_PATHS:
        model = _read_text(path)
        if model:
            break

    soc = ""
    cpuinfo_model = ""
    try:
        with open("/proc/cpuinfo", "r", errors="replace") as handle:
            for line in handle:
                if line.startswith("Hardware"):
                    soc = line.split(":", 1)[1].strip()
                elif line.startswith("Model") and not cpuinfo_model:
                    cpuinfo_model = line.split(":", 1)[1].strip()
    except OSError:
        pass

    if not model:
        model = cpuinfo_model
    return model, soc


def detect():
    """Detect the current board. Returns a :class:`BoardInfo`."""
    model, soc = _detect_platform()
    haystack = ("%s %s" % (model, soc)).strip()
    lower = haystack.lower()

    is_opi = ("orange pi" in lower or "orangepi" in lower
              or "allwinner" in lower or "sun60iw2" in lower)
    is_pi = ("raspberry pi" in lower or "bcm2" in lower
             or "bcm27" in lower or "bcm28" in lower)

    # A board that reports both (e.g. an overlay) resolves to Orange Pi here,
    # which is the port's target.
    if is_opi:
        kind = "opi"
    elif is_pi:
        kind = "pi"
    else:
        kind = "unknown"

    return BoardInfo(kind=kind, model=model, soc=soc, is_opi=is_opi, is_pi=is_pi)


_CACHED = None


def get_board(force=False):
    """Cached :func:`detect`; used by ``parameter.py`` and the LED profile."""
    global _CACHED
    if _CACHED is None or force:
        _CACHED = detect()
    return _CACHED


if __name__ == "__main__":
    print(get_board())