"""
RPLidar A1 driver with angular clustering.

Provides continuous scan acquisition in a background thread
and an angular clustering algorithm that groups nearby LiDAR
returns into obstacle candidates.

The clustering uses a simple gap-based approach: consecutive
scan points (sorted by angle) with inter-point angular gaps
below CLUSTER_GAP_DEG are grouped, and groups with fewer than
CLUSTER_MIN_PTS points are discarded. This is lightweight
enough to run on every scan without GPU support.
"""

import time
import threading
from typing import List, Optional

_HAS_RPLIDAR = False
try:
    from rplidar import RPLidar
    _HAS_RPLIDAR = True
except ImportError:
    pass

# Clustering parameters
CLUSTER_GAP_DEG = 4.0
CLUSTER_MIN_PTS = 3
MAX_RANGE_MM = 8000


def _normalise_angle(a: float) -> float:
    """Map angle to [-180, +180]."""
    a = a % 360
    return a - 360 if a > 180 else a


class LidarScanner:
    """
    Threaded LiDAR scanner with auto-reconnect.

    Attributes
    ----------
    port : str or None
        Detected serial port (e.g. '/dev/ttyUSB0').
    latest_scan : list
        Most recent raw scan as [(quality, angle, distance_mm), ...].
    point_count : int
        Number of points in the most recent scan.
    """

    def __init__(self):
        self.port: Optional[str] = None
        self.latest_scan: list = []
        self.point_count: int = 0
        self._lock = threading.Lock()
        self._running = False

    @property
    def available(self) -> bool:
        return _HAS_RPLIDAR and self.port is not None

    def detect(self, candidates: List[str]) -> bool:
        """
        Probe serial ports to find the RPLidar.
        Returns True if found, setting self.port.
        """
        if not _HAS_RPLIDAR:
            return False
        for port in candidates:
            try:
                dev = RPLidar(port, baudrate=115200, timeout=2)
                dev.get_info()
                dev.disconnect()
                self.port = port
                return True
            except Exception:
                continue
        return False

    def get_scan(self) -> list:
        with self._lock:
            return list(self.latest_scan)

    def run(self, stop_event: threading.Event) -> None:
        """
        Continuous scan loop. Call from a daemon thread.
        Reconnects on error with a 2-second back-off.
        """
        if not self.available:
            return

        while not stop_event.is_set():
            lidar = None
            try:
                lidar = RPLidar(self.port, baudrate=115200, timeout=3)
                lidar.start_motor()
                time.sleep(2)

                for scan in lidar.iter_scans(
                    max_buf_meas=2000, min_len=100
                ):
                    if stop_event.is_set():
                        break
                    with self._lock:
                        self.latest_scan = scan
                        self.point_count = len(scan)
            except Exception:
                pass
            finally:
                if lidar is not None:
                    try:
                        lidar.stop()
                        lidar.stop_motor()
                        lidar.disconnect()
                    except Exception:
                        pass
                if not stop_event.is_set():
                    time.sleep(2)

    @staticmethod
    def cluster(scan: list) -> List[dict]:
        """
        Group scan points into angular clusters.

        Parameters
        ----------
        scan : list of (quality, angle_deg, distance_mm)

        Returns
        -------
        list of dict
            Each dict has keys: angle (mean°), dist (mean m),
            min_dist (m), n (point count).
        """
        valid = [
            (_normalise_angle(a), d / 1000.0)
            for q, a, d in scan
            if d > 0 and q > 0 and d < MAX_RANGE_MM
        ]
        valid.sort(key=lambda p: p[0])
        if not valid:
            return []

        clusters = []
        current = [valid[0]]

        for i in range(1, len(valid)):
            if abs(valid[i][0] - current[-1][0]) < CLUSTER_GAP_DEG:
                current.append(valid[i])
            else:
                if len(current) >= CLUSTER_MIN_PTS:
                    clusters.append(current)
                current = [valid[i]]

        if len(current) >= CLUSTER_MIN_PTS:
            clusters.append(current)

        return [
            {
                "angle": sum(p[0] for p in c) / len(c),
                "dist": sum(p[1] for p in c) / len(c),
                "min_dist": min(p[1] for p in c),
                "n": len(c),
            }
            for c in clusters
        ]
