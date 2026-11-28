# -*- coding: utf-8 -*-
"""Camera backend for the opiport HAL.

The stock server used the Raspberry Pi CSI stack and pushed
length-prefixed **JPEG** frames over TCP :8002. On the Orange Pi 4 Pro the same
job is done through V4L2:

  1. ``cv2.VideoCapture(device, cv2.CAP_V4L2)`` -> ``cv2.imencode('.jpg', ...)``
  2. fallback: ``v4l2-ctl``/``ffmpeg`` capture one frame and encode to JPEG
  3. fallback: simulated frames (``ROBOT_SIM=1`` or no camera present)

The surface mirrors the stock ``Camera`` so ``server.py`` needs no changes:

    start_stream(), get_frame() -> bytes, stop_stream(), save_image(path), close()

``get_frame`` blocks until a frame is available, exactly like the stock
implementation's ``StreamingOutput.condition.wait()``.
"""
import io
import os
import subprocess
import tempfile
import threading
import time
from threading import Condition

__all__ = ["Camera", "CameraBackend", "StreamingOutput"]

_SIM_VALUES = ("1", "true", "yes", "on")


def _sim_enabled():
    return os.environ.get("ROBOT_SIM", "").strip().lower() in _SIM_VALUES


def _load_cv2():
    try:
        import cv2  # noqa: F401
        return cv2
    except Exception:
        return None


class StreamingOutput(io.BufferedIOBase):
    """Same contract as the stock class: holds the latest JPEG frame."""

    def __init__(self):
        self.frame = None
        self.condition = Condition()

    def write(self, buf):
        with self.condition:
            self.frame = buf
            self.condition.notify_all()
        return len(buf)


class Camera(object):
    """V4L2/JPEG camera with the stock ``Camera`` API."""

    def __init__(self, preview_size=(640, 480), hflip=False, vflip=False,
                 stream_size=(400, 300), device=None):
        self.preview_size = tuple(preview_size)
        self.stream_size = tuple(stream_size)
        self.hflip = bool(hflip)
        self.vflip = bool(vflip)
        self.device = device or self._default_device()
        self.streaming_output = StreamingOutput()
        self.streaming = False
        self._thread = None
        self._stop = threading.Event()
        self._backend = None
        self._capture = None
        self._cv2 = None
        self._sim = _sim_enabled()

        if not self._sim:
            self._cv2 = _load_cv2()
            if self._cv2 is None:
                print("[hal.camera] OpenCV (cv2) not available; "
                      "falling back to v4l2/ffmpeg/simulated frames.")
            self._open_capture()

    # -- device discovery ---------------------------------------------------
    @staticmethod
    def _default_device():
        explicit = os.environ.get("ROBOT_CAMERA_DEVICE")
        if explicit:
            return explicit
        for name in sorted(os.listdir("/dev")) if os.path.isdir("/dev") else []:
            if name.startswith("video"):
                return os.path.join("/dev", name)
        return "/dev/video0"

    def _open_capture(self):
        if self._cv2 is None:
            return
        try:
            capture = self._cv2.VideoCapture(self.device, self._cv2.CAP_V4L2)
            if capture is None or not capture.isOpened():
                raise RuntimeError("could not open %s" % self.device)
            capture.set(self._cv2.CAP_PROP_FRAME_WIDTH, self.stream_size[0])
            capture.set(self._cv2.CAP_PROP_FRAME_HEIGHT, self.stream_size[1])
            self._capture = capture
            print("[hal.camera] capturing from %s (%dx%d via cv2/V4L2)"
                  % (self.device, self.stream_size[0], self.stream_size[1]))
        except Exception as error:
            print("[hal.camera] OpenCV capture failed (%s)" % error)
            self._capture = None

    # -- stock-compatible surface -------------------------------------------
    def start_image(self):
        """Stock call. On a headless board there is no preview window."""
        print("[hal.camera] start_image() is a no-op headless (no Qt preview).")

    def save_image(self, filename):
        """Capture a single JPEG to ``filename``. Returns metadata dict or None."""
        frame = self._grab_jpeg()
        if frame is None:
            print("[hal.camera] save_image: no frame available")
            return None
        try:
            with open(filename, "wb") as handle:
                handle.write(frame)
        except OSError as error:
            print("[hal.camera] save_image failed: %s" % error)
            return None
        return {"filename": filename, "bytes": len(frame)}

    def start_stream(self, filename=None):
        """Begin streaming JPEG frames into ``STREAMING_OUTPUT`` in a thread."""
        if self.streaming:
            return
        if filename:
            print("[hal.camera] H264 file recording is not supported on the "
                  "OPi V4L2 path; streaming JPEG instead (%s ignored)." % filename)
        self._stop.clear()
        self.streaming = True
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

    def _capture_loop(self):
        while not self._stop.is_set():
            frame = self._grab_jpeg()
            if frame is None:
                time.sleep(0.05)
                continue
            self.streaming_output.write(frame)
            # ~25 fps ceiling; the encoder/device is the real limit.
            time.sleep(0.01)
        self.streaming = False

    def _grab_jpeg(self):
        """One JPEG frame as bytes, or None."""
        if self._sim:
            return self._simulated_frame()
        if self._capture is not None:
            frame = self._capture_grab()
            if frame is not None:
                return frame
        return self._capture_via_cli()

    def _capture_grab(self):
        cv2 = self._cv2
        try:
            ok, image = self._capture.read()
        except Exception:
            return None
        if not ok or image is None:
            return None
        if self.hflip or self.vflip:
            image = cv2.flip(image, -1 if (self.hflip and self.vflip)
                             else (1 if self.hflip else 0))
        try:
            ok, encoded = cv2.imencode(".jpg", image)
        except Exception:
            return None
        if not ok:
            return None
        return encoded.tobytes()

    def _capture_via_cli(self):
        """Last-resort single frame via v4l2-ctl/ffmpeg -> JPEG bytes."""
        if not os.path.exists(self.device):
            return None
        width, height = self.stream_size
        tmp_path = None
        try:
            with tempfile.NamedTemporaryFile(suffix=".jpg", delete=False) as handle:
                tmp_path = handle.name
            commands = [
                ["v4l2-ctl", "--device", self.device,
                 "--set-fmt-video=pixelformat=MJPG",
                 "--stream-mmap", "--stream-count=1", "--stream-to=%s" % tmp_path],
                ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
                 "-f", "v4l2", "-i", self.device, "-frames:v", "1",
                 "-s", "%dx%d" % (width, height), tmp_path],
            ]
            for command in commands:
                try:
                    subprocess.run(command, timeout=5, check=True,
                                   stdout=subprocess.DEVNULL,
                                   stderr=subprocess.DEVNULL)
                except Exception:
                    continue
                if os.path.exists(tmp_path) and os.path.getsize(tmp_path) > 0:
                    with open(tmp_path, "rb") as handle:
                        return handle.read()
        finally:
            if tmp_path and os.path.exists(tmp_path):
                try:
                    os.remove(tmp_path)
                except OSError:
                    pass
        return None

    def _simulated_frame(self):
        """A tiny valid JPEG so the wire protocol is exercised with no camera."""
        # 1x1 grey JPEG.
        return (b"\xff\xd8\xff\xdb\x00C\x00\x08\x06\x06\x07\x06\x05\x08\x07\x07"
                b"\x07\t\t\x08\n\x0c\x14\r\x0c\x0b\x0b\x0c\x19\x12\x13\x0f\x14"
                b"\x1d\x1a\x16\x16\x1a\x1d!  \"\"\"   ################################################################################################################"
                b"\"\"\"####\xff\xc0\x00\x0b\x08\x00\x01\x00\x01\x01\x01\x11\x00"
                b"\xff\xc4\x00\x1f\x00\x00\x01\x05\x01\x01\x01\x01\x01\x01\x00"
                b"\x00\x00\x00\x00\x00\x00\x00\x01\x02\x03\x04\x05\x06\x07\x08"
                b"\t\n\x0b\xff\xc4\x00\xb5\x10\x00\x02\x01\x03\x03\x02\x04\x03"
                b"\x05\x05\x04\x04\x00\x00\x01}\x01\x02\x03\x00\x04\x11\x05\x12"
                b"!1A\x06\x13Qa\x07\"q\x142\x81\x91\xa1\x08#B\xb1\xc1\x15R\xd1"
                b"\xf0$3br\x82\t\n\x16\x17\x18\x19\x1a%&'()*456789:CDEFGHIJSTUVWXYZ"
                b"cdefghijstuvwxyz\x83\x84\x85\x86\x87\x88\x89\x8a\x92\x93\x94\x95"
                b"\x96\x97\x98\x99\x9a\xa2\xa3\xa4\xa5\xa6\xa7\xa8\xa9\xaa\xb2\xb3"
                b"\xb4\xb5\xb6\xb7\xb8\xb9\xba\xc2\xc3\xc4\xc5\xc6\xc7\xc8\xc9\xca"
                b"\xd2\xd3\xd4\xd5\xd6\xd7\xd8\xd9\xda\xe1\xe2\xe3\xe4\xe5\xe6\xe7"
                b"\xe8\xe9\xea\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xff\xda\x00"
                b"\x08\x01\x01\x00\x00?\x00\xfb\xd0\xff\xd9")

    def get_frame(self):
        """Block until a frame is available; return JPEG bytes (or None)."""
        if self._sim:
            return self._simulated_frame()
        with self.streaming_output.condition:
            while self.streaming_output.frame is None and self.streaming:
                self.streaming_output.condition.wait(timeout=1.0)
            return self.streaming_output.frame

    def save_video(self, filename, duration=10):
        """Kept for API parity; the V4L2 path streams JPEG, not H264."""
        self.start_stream(filename)
        time.sleep(duration)
        self.stop_stream()

    def stop_stream(self):
        self._stop.set()
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=2)
        self._thread = None
        self.streaming = False
        # Wake any get_frame() waiter so it cannot block forever after stop.
        with self.streaming_output.condition:
            self.streaming_output.condition.notify_all()

    def close(self):
        if self.streaming:
            self.stop_stream()
        if self._capture is not None:
            try:
                self._capture.release()
            except Exception:
                pass
            self._capture = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()


# The brief names the class ``CameraBackend``; keep the alias so both spellings
# work for callers and tests.
CameraBackend = Camera


if __name__ == "__main__":
    os.environ.setdefault("ROBOT_SIM", "1")
    camera = Camera()
    camera.start_stream()
    frame = camera.get_frame()
    print("frame bytes:", len(frame) if frame else 0)
    camera.stop_stream()
    camera.close()