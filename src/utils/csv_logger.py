"""
Synchronised multi-channel CSV logger.

Writes a 24-column CSV at 2 Hz, capturing the state of all four
sensor modalities plus navigation state in every row. The columns
are designed for direct ingestion into bathymetric post-processing
pipelines and volumetric estimation (see volume_estimator.py).
"""

import os
import csv
import time
import threading
from datetime import datetime

LOG_DIR = "/shortcuts/userdata/usv/logs"
LOG_INTERVAL_S = 0.5

COLUMNS = [
    "utc", "lat", "lon", "alt_m", "hdg",
    "gps_fix", "gps_sats",
    "depth_m", "sonar_conf", "depth_alert", "submerged_alert",
    "lidar_pts", "lidar_clusters",
    "obstacle_dist", "obstacle_count", "obstacle_halt",
    "servo1", "servo3", "throttle_cmd", "steering_cmd",
    "mode", "wp_idx", "volume_m3", "fps",
]


class SurveyLogger:
    """
    Threaded CSV logger.

    Call start() to begin logging in a background thread.
    Call get_path() to retrieve the output file path.
    """

    def __init__(self, log_dir: str = LOG_DIR):
        self.log_dir = log_dir
        self._path = None

    @property
    def path(self) -> str:
        return self._path

    def run(self, state_fn, stop_event: threading.Event) -> None:
        """
        Logging loop. state_fn() should return a dict with keys
        matching COLUMNS.
        """
        os.makedirs(self.log_dir, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        self._path = os.path.join(self.log_dir, f"survey_{ts}.csv")

        with open(self._path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(COLUMNS)

            while not stop_event.is_set():
                time.sleep(LOG_INTERVAL_S)
                state = state_fn()
                row = [
                    datetime.utcnow().isoformat(),
                    state.get("lat"),
                    state.get("lon"),
                    state.get("alt_m"),
                    state.get("hdg"),
                    state.get("gps_fix"),
                    state.get("gps_sats"),
                    state.get("depth_m"),
                    state.get("sonar_conf"),
                    int(state.get("depth_alert", False)),
                    int(state.get("submerged_alert", False)),
                    state.get("lidar_pts", 0),
                    state.get("lidar_clusters", 0),
                    state.get("obstacle_dist"),
                    state.get("obstacle_count", 0),
                    int(state.get("obstacle_halt", False)),
                    state.get("servo1", 0),
                    state.get("servo3", 0),
                    state.get("throttle_cmd", 1500),
                    state.get("steering_cmd", 1500),
                    state.get("mode", "IDLE"),
                    state.get("wp_idx", 0),
                    state.get("volume_m3"),
                    state.get("fps", 0),
                ]
                writer.writerow(row)
                f.flush()
