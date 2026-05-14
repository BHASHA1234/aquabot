"""
BlueRobotics Ping1D sonar depth reader.

Provides threaded depth acquisition at a configurable sample rate.
Maintains a sliding-window history for anomaly detection (sudden
depth drops may indicate submerged obstacles or bottom features).

The confidence metric from the Ping1D is preserved in every reading,
allowing downstream consumers to weight depth samples appropriately.
"""

import time
import threading
from collections import deque
from typing import Optional, List

_HAS_PING = False
try:
    from brping import Ping1D
    _HAS_PING = True
except ImportError:
    pass

SAMPLE_HZ = 5
MIN_CONFIDENCE = 30
DEPTH_ALERT_THRESHOLD_M = 0.5
DEPTH_DROP_ALERT_M = 1.0
HISTORY_LEN = 20


class SonarReader:
    """
    Threaded sonar depth reader with anomaly detection.

    Attributes
    ----------
    port : str or None
        Detected serial port.
    depth_m : float or None
        Latest depth reading in metres.
    confidence : int
        Ping1D confidence (0–100).
    depth_alert : bool
        True if depth < DEPTH_ALERT_THRESHOLD_M.
    submerged_alert : bool
        True if depth dropped suddenly (possible submerged obstacle).
    """

    def __init__(self):
        self.port: Optional[str] = None
        self.depth_m: Optional[float] = None
        self.confidence: int = 0
        self.depth_alert: bool = False
        self.submerged_alert: bool = False
        self._history: deque = deque(maxlen=HISTORY_LEN)
        self._lock = threading.Lock()

    @property
    def available(self) -> bool:
        return _HAS_PING and self.port is not None

    def detect(self, candidates: List[str]) -> bool:
        """Probe serial ports to find the Ping1D."""
        if not _HAS_PING:
            return False
        for port in candidates:
            try:
                dev = Ping1D()
                dev.connect_serial(port, 115200)
                if dev.initialize():
                    self.port = port
                    return True
            except Exception:
                continue
        return False

    def get_state(self) -> dict:
        with self._lock:
            return {
                "depth_m": self.depth_m,
                "confidence": self.confidence,
                "depth_alert": self.depth_alert,
                "submerged_alert": self.submerged_alert,
            }

    def run(self, stop_event: threading.Event) -> None:
        """Continuous acquisition loop for a daemon thread."""
        if not self.available:
            return

        interval = 1.0 / SAMPLE_HZ

        while not stop_event.is_set():
            try:
                dev = Ping1D()
                dev.connect_serial(self.port, 115200)
                if not dev.initialize():
                    time.sleep(2)
                    continue

                while not stop_event.is_set():
                    t0 = time.time()
                    data = dev.get_distance()
                    if data is None:
                        time.sleep(interval)
                        continue

                    depth = data["distance"] / 1000.0
                    conf = data["confidence"]

                    with self._lock:
                        self.confidence = conf
                        if conf >= MIN_CONFIDENCE:
                            # Detect sudden drops
                            if len(self._history) >= 5:
                                window_avg = (
                                    sum(list(self._history)[-5:]) / 5
                                )
                                self.submerged_alert = (
                                    (window_avg - depth) > DEPTH_DROP_ALERT_M
                                )
                            self._history.append(depth)
                            self.depth_m = depth
                            self.depth_alert = (
                                depth < DEPTH_ALERT_THRESHOLD_M
                            )

                    elapsed = time.time() - t0
                    if elapsed < interval:
                        time.sleep(interval - elapsed)

            except Exception:
                time.sleep(2)
