# -*- coding: utf-8 -*-
"""Camera shim: the stock ``Camera`` class, now backed by the HAL V4L2 backend.

``server.py`` does ``from camera import Camera`` and expects the stock surface
(``start_stream`` / ``get_frame`` / ``stop_stream`` / ``save_image`` /
``close``). The Raspberry Pi CSI stack is gone; ``hal.camera`` implements the
same surface on V4L2 (OpenCV), with v4l2-ctl/ffmpeg and simulated fallbacks.
"""
import os
import sys

# --- opiport path bootstrap (hal/ sits next to server/) ---------------------
_SERVER_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT_DIR = os.path.dirname(_SERVER_DIR)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from hal.camera import Camera, StreamingOutput  # noqa: F401  (re-exported)

__all__ = ["Camera", "StreamingOutput"]

if __name__ == '__main__':
    print('Program is starting ... ')
    camera = Camera()
    print("Capture image...")
    camera.save_image(filename="image.jpg")
    time.sleep(1)
    camera.close()