"""
Camera capture and MJPEG encoding.

Opens the V4L2 device at /dev/video0 via OpenCV, captures frames
at the configured resolution, and encodes each as JPEG for the
MJPEG stream served by the dashboard. Also manages an MP4 writer
for post-survey video archival.

The annotated frame (with bounding boxes and HUD overlays) is
written to both the MJPEG buffer and the MP4 file, so the video
record exactly mirrors what the operator saw in real time.
"""

import os
import time
import threading
from datetime import datetime

_HAS_CV2 = False
_HAS_NUMPY = False

try:
    import cv2
    _HAS_CV2 = True
except ImportError:
    pass

try:
    import numpy as np
    _HAS_NUMPY = True
except ImportError:
    pass


class CameraStream:
    """
    Threaded camera capture with double-buffered JPEG output.

    Parameters
    ----------
    device_index : int
        V4L2 device index (typically 0 for /dev/video0).
    width, height : int
        Capture resolution.
    record_dir : str
        Directory for MP4 archival files.
    jpeg_quality : int
        JPEG compression quality (0–100).
    """

    def __init__(self, device_index=0, width=640, height=480,
                 record_dir="/shortcuts/userdata/usv/recordings",
                 jpeg_quality=70):
        self.device_index = device_index
        self.width = width
        self.height = height
        self.record_dir = record_dir
        self.jpeg_quality = jpeg_quality

        self._latest_jpeg = None
        self._jpeg_lock = threading.Lock()
        self._running = False
        self._fps = 0.0
        self._writer = None
        self._cap = None

    @property
    def available(self) -> bool:
        return _HAS_CV2 and _HAS_NUMPY

    @property
    def fps(self) -> float:
        return self._fps

    @property
    def latest_jpeg(self) -> bytes:
        with self._jpeg_lock:
            return self._latest_jpeg

    def open(self) -> bool:
        """Open the camera device. Returns True on success."""
        if not self.available:
            return False
        self._cap = cv2.VideoCapture(self.device_index)
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self._cap.isOpened():
            return False

        os.makedirs(self.record_dir, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = os.path.join(self.record_dir, f"survey_{ts}.mp4")
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        self._writer = cv2.VideoWriter(
            path, fourcc, 10.0, (self.width, self.height)
        )
        return True

    def read(self):
        """
        Read a single frame. Returns (success, frame) where frame
        is a BGR numpy array or None.
        """
        if self._cap is None:
            return False, None
        return self._cap.read()

    def update_jpeg(self, annotated_frame) -> None:
        """
        Encode an annotated frame as JPEG and store it for the
        MJPEG stream. Also write to the MP4 archive.
        """
        if self._writer is not None:
            self._writer.write(annotated_frame)

        ok, buf = cv2.imencode(
            ".jpg", annotated_frame,
            [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality],
        )
        if ok:
            with self._jpeg_lock:
                self._latest_jpeg = buf.tobytes()

    def update_fps(self, measured_fps: float) -> None:
        self._fps = measured_fps

    def release(self) -> None:
        if self._cap is not None:
            self._cap.release()
        if self._writer is not None:
            self._writer.release()
