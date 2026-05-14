"""
GPS position poller via the Pixhawk MAVLink interface.

Reads GPS_RAW_INT messages from mavlink2rest and translates the
fix-type enumeration into a human-readable string. When a 3D fix
is achieved, the navigation controller can switch from simulated
dead-reckoning to real GPS-based position tracking.
"""

import time
import threading
from typing import Optional
from ..utils.mavlink_bridge import get_gps_raw

POLL_HZ = 2

_FIX_MAP = {
    "GPS_FIX_TYPE_NO_FIX": "NO_FIX",
    "GPS_FIX_TYPE_2D_FIX": "2D",
    "GPS_FIX_TYPE_3D_FIX": "3D",
    "GPS_FIX_TYPE_DGPS": "DGPS",
}


class GpsPoller:
    """
    Threaded GPS state tracker.

    Attributes
    ----------
    lat, lon : float or None
        WGS-84 coordinates in decimal degrees.
    alt_m : float or None
        Altitude in metres above MSL.
    fix : str
        Fix type string ('NO_FIX', '2D', '3D', 'DGPS').
    satellites : int
        Number of visible satellites.
    """

    def __init__(self):
        self.lat: Optional[float] = None
        self.lon: Optional[float] = None
        self.alt_m: Optional[float] = None
        self.fix: str = "NO_FIX"
        self.satellites: int = 0
        self._lock = threading.Lock()

    @property
    def has_3d_fix(self) -> bool:
        return self.fix in ("3D", "DGPS")

    def get_state(self) -> dict:
        with self._lock:
            return {
                "lat": self.lat,
                "lon": self.lon,
                "alt_m": self.alt_m,
                "fix": self.fix,
                "satellites": self.satellites,
            }

    def run(self, stop_event: threading.Event) -> None:
        """Continuous polling loop for a daemon thread."""
        interval = 1.0 / POLL_HZ

        while not stop_event.is_set():
            t0 = time.time()
            msg = get_gps_raw()
            if msg is not None:
                ft = msg.get("fix_type", {})
                if isinstance(ft, dict):
                    fix_str = ft.get("type", "NO_FIX")
                else:
                    fix_str = str(ft)

                with self._lock:
                    self.fix = _FIX_MAP.get(
                        fix_str,
                        fix_str.replace("GPS_FIX_TYPE_", ""),
                    )
                    self.satellites = msg.get("satellites_visible", 0)

                    lat_raw = msg.get("lat", 0)
                    lon_raw = msg.get("lon", 0)
                    if lat_raw != 0 or lon_raw != 0:
                        self.lat = lat_raw / 1e7
                        self.lon = lon_raw / 1e7
                        self.alt_m = msg.get("alt", 0) / 1000.0

            elapsed = time.time() - t0
            if elapsed < interval:
                time.sleep(interval - elapsed)
