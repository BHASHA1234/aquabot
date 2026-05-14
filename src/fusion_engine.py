#!/usr/bin/env python3
"""
AQUABOT Fusion Engine — Main Entry Point.

Composes the sensor drivers, fusion strategies, tracker, and logger
into a single HTTP-serving process on port 8765. Serves a live
dashboard with camera feed (MJPEG), LiDAR top-down view, sonar
depth, GPS status, and obstacle detections with confidence scores.

Usage:
    python3 fusion_engine.py

The dashboard HTML is served at GET /. Sensor state is polled via
GET /state (JSON). The camera stream is at GET /stream.mjpg.
"""

import os
import sys
import json
import time
import math
import socket
import threading
from datetime import datetime
from collections import deque
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

# Ensure project root is on sys.path
_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(_DIR))

from sensors.camera import CameraStream
from sensors.lidar import LidarScanner
from sensors.sonar import SonarReader
from sensors.gps import GpsPoller
from fusion.strategies import (
    detect_contour_candidates, detect_horizon,
    gate_candidates, CAMERA_HFOV_DEG,
)
from fusion.tracker import ObstacleTracker
from fusion.water_learner import WaterLearner
from utils.csv_logger import SurveyLogger
from utils.volume_estimator import compute_volume

try:
    import numpy as np
    import cv2
    _HAS_VISION = True
except ImportError:
    _HAS_VISION = False

# ── Configuration ──────────────────────────────────────────────
HTTP_PORT = 8765
FRAME_W, FRAME_H = 640, 480
OBSTACLE_HALT_M = 1.5

# Pool boundary (IIT Delhi)
BOUNDARY = [
    (77.186009,28.545676),(77.186024,28.545676),(77.186034,28.545676),
    (77.186049,28.545675),(77.186066,28.545674),(77.186082,28.545674),
    (77.186094,28.545674),(77.186106,28.545673),(77.186131,28.545674),
    (77.186144,28.545673),(77.186158,28.545674),(77.186174,28.545675),
    (77.186195,28.545677),(77.186212,28.545677),(77.186232,28.545675),
    (77.186246,28.545675),(77.186247,28.545688),(77.186246,28.545702),
    (77.186250,28.546121),(77.186243,28.546123),(77.186229,28.546122),
    (77.186216,28.546123),(77.186203,28.546123),(77.186187,28.546123),
    (77.186174,28.546122),(77.186161,28.546121),(77.186145,28.546123),
    (77.186131,28.546123),(77.186110,28.546123),(77.186098,28.546123),
    (77.186087,28.546123),(77.186074,28.546123),(77.186060,28.546123),
    (77.186045,28.546123),(77.186033,28.546124),(77.186018,28.546124),
]

# ── Shared State ───────────────────────────────────────────────
stop_event = threading.Event()
state_lock = threading.Lock()
state = {
    "fps": 0.0,
    "lidar_pts": 0,
    "lidar_clusters": [],
    "obstacle_dist": None,
    "obstacle_count": 0,
    "obstacle_halt": False,
    "obstacles_list": [],
    "survey_points": deque(maxlen=5000),
    "volume_m3": None,
    "volume_pts": 0,
}

# ── Sensor Instances ───────────────────────────────────────────
camera = CameraStream(width=FRAME_W, height=FRAME_H)
lidar = LidarScanner()
sonar = SonarReader()
gps = GpsPoller()
logger = SurveyLogger()


def _autodetect_sensors():
    """Probe USB ports to find LiDAR and sonar."""
    candidates = [
        f"/dev/ttyUSB{i}" for i in range(8)
        if os.path.exists(f"/dev/ttyUSB{i}")
    ]
    print(f"[INIT] USB ports: {candidates}")

    remaining = list(candidates)
    if lidar.detect(remaining):
        print(f"[INIT] LiDAR on {lidar.port}")
        remaining.remove(lidar.port)

    if sonar.detect(remaining):
        print(f"[INIT] Sonar on {sonar.port}")

    print(f"[INIT] LiDAR={lidar.port}  Sonar={sonar.port}")


# ── Camera Processing Thread ──────────────────────────────────
def _camera_thread():
    """
    Main vision loop: capture → detect → fuse → annotate → encode.
    """
    if not camera.available or not camera.open():
        print("[CAM] Not available")
        return

    tracker = ObstacleTracker()
    water = WaterLearner()
    fps_t, fps_n = time.time(), 0

    while not stop_event.is_set():
        ok, frame = camera.read()
        if not ok:
            time.sleep(0.05)
            continue

        fps_n += 1
        now = time.time()
        if now - fps_t >= 1.0:
            camera.update_fps(fps_n / (now - fps_t))
            fps_n, fps_t = 0, now

        # Get current LiDAR scan
        scan = lidar.get_scan()

        # Detect horizon and update water model
        hy = detect_horizon(frame)
        water.update(frame, hy)
        wmask = water.mask(frame, hy)

        # Camera-level contour detection
        raw_boxes = detect_contour_candidates(frame)

        # Strategy A + B: LiDAR-gate and water-mask filtering
        survivors, lidar_ns, dists, wrs = gate_candidates(
            raw_boxes, scan, wmask, frame.shape[1]
        )

        # Strategy C + G: temporal persistence + confidence
        confirmed = tracker.update(
            survivors, lidar_ns, dists, wrs, hy, frame.shape[0]
        )

        # Strategy E: standalone LiDAR clustering
        clusters = lidar.cluster(scan)

        # Annotate frame
        ann = frame.copy()
        if wmask is not None and _HAS_VISION:
            tint = ann.copy()
            tint[wmask] = (200, 100, 0)
            ann = cv2.addWeighted(ann, 0.85, tint, 0.15, 0)

        # Draw horizon and crosshair
        if 0 < hy < frame.shape[0]:
            cv2.line(ann, (0, hy), (frame.shape[1], hy), (255, 200, 0), 1)
        cx = frame.shape[1] // 2
        cv2.line(ann, (cx, 0), (cx, frame.shape[0]), (0, 255, 255), 1)

        # Draw detections
        nearest = None
        obs_list = []
        sonar_state = sonar.get_state()

        # HUD overlay
        cv2.rectangle(ann, (0, 0), (FRAME_W, 30), (0, 0, 0), -1)
        ds = f"{sonar_state['depth_m']:.2f}m" if sonar_state['depth_m'] else "--"
        col = (0, 0, 255) if sonar_state['depth_alert'] else (0, 255, 0)
        cv2.putText(ann, f"DEPTH {ds}", (8, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1)

        for tr in confirmed:
            x, y, w, h = tr["box"]
            d = tr["dist"]
            if d is not None:
                if nearest is None or d < nearest:
                    nearest = d
                c = (0, 0, 255) if d < OBSTACLE_HALT_M else (0, 255, 0)
                lbl = f"#{tr['id']} {d:.2f}m c={tr['conf']:.2f}"
            else:
                c = (0, 165, 255)
                lbl = f"#{tr['id']} c={tr['conf']:.2f}"
            cv2.rectangle(ann, (x, y), (x + w, y + h), c, 2)
            cv2.putText(ann, lbl, (x, max(40, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, c, 1)
            obs_list.append({
                "id": tr["id"], "dist": d,
                "conf": tr["conf"],
                "box": [int(x), int(y), int(w), int(h)],
            })

        # Alarm bar
        if nearest and nearest < OBSTACLE_HALT_M:
            cv2.rectangle(ann, (0, FRAME_H - 30), (FRAME_W, FRAME_H),
                          (0, 0, 255), -1)
            cv2.putText(ann, f"OBSTACLE {nearest:.2f}m",
                        (FRAME_W // 2 - 110, FRAME_H - 9),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

        camera.update_jpeg(ann)

        with state_lock:
            state["fps"] = camera.fps
            state["lidar_pts"] = lidar.point_count
            state["lidar_clusters"] = clusters
            state["obstacle_dist"] = nearest
            state["obstacle_count"] = len(confirmed)
            state["obstacles_list"] = obs_list
            state["obstacle_halt"] = (
                nearest is not None and nearest < OBSTACLE_HALT_M
            )


# ── Volume Estimation Thread ──────────────────────────────────
def _volume_thread():
    while not stop_event.is_set():
        time.sleep(5)
        with state_lock:
            pts = list(state["survey_points"])
        vol = compute_volume(pts)
        with state_lock:
            state["volume_m3"] = vol
            state["volume_pts"] = len(pts)


# ── State Snapshot ────────────────────────────────────────────
def _get_state() -> dict:
    sonar_s = sonar.get_state()
    gps_s = gps.get_state()
    with state_lock:
        return {
            "fps": state["fps"],
            "lidar_pts": state["lidar_pts"],
            "lidar_clusters": state["lidar_clusters"],
            "obstacle_dist": state["obstacle_dist"],
            "obstacle_count": state["obstacle_count"],
            "obstacle_halt": state["obstacle_halt"],
            "obstacles_list": state["obstacles_list"],
            "volume_m3": state["volume_m3"],
            "volume_pts": state["volume_pts"],
            "boundary": BOUNDARY,
            **sonar_s,
            **gps_s,
        }


def _get_log_state() -> dict:
    """Flat dict for CSV logging."""
    s = _get_state()
    s["lidar_clusters"] = len(s.get("lidar_clusters", []))
    s["sonar_conf"] = s.pop("confidence", 0)
    s["depth_m"] = s.pop("depth_m", None)
    s["gps_fix"] = s.pop("fix", "NO_FIX")
    s["gps_sats"] = s.pop("satellites", 0)
    s["hdg"] = 0
    s["servo1"] = 0
    s["servo3"] = 0
    s["throttle_cmd"] = 1500
    s["steering_cmd"] = 1500
    s["mode"] = "FUSION"
    s["wp_idx"] = 0
    return s


# ── HTTP Server ───────────────────────────────────────────────
# Dashboard HTML would be loaded from src/dashboard/fusion_ui.html
# in a full deployment. For brevity, a minimal functional HTML is
# embedded. See the repository's dashboard/ directory for the
# production version.

_DASHBOARD_HTML = """<!DOCTYPE html><html><head>
<title>AQUABOT Fusion</title><meta charset="utf-8">
<style>
body{background:#0a0e1a;color:#e0e6f0;font-family:monospace;padding:10px}
h1{color:#4fd1c5}
img{max-width:640px;border:1px solid #2a3447}
pre{background:#131826;padding:10px;border-radius:4px;font-size:12px}
</style></head><body>
<h1>AQUABOT — Sensor Fusion Dashboard</h1>
<img src="/stream.mjpg" alt="Camera feed"/>
<pre id="s">Loading...</pre>
<script>
setInterval(async()=>{
  try{
    const r=await fetch('/state');const d=await r.json();
    document.getElementById('s').textContent=JSON.stringify(d,null,2);
  }catch(e){}
},500);
</script></body></html>"""


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, *a, **k):
        pass

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = _DASHBOARD_HTML.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        elif self.path == "/state":
            body = json.dumps(_get_state(), default=str).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(body)

        elif self.path == "/stream.mjpg":
            self.send_response(200)
            self.send_header(
                "Content-Type",
                "multipart/x-mixed-replace; boundary=FRAME",
            )
            self.end_headers()
            try:
                while not stop_event.is_set():
                    jpeg = camera.latest_jpeg
                    if jpeg is None:
                        time.sleep(0.05)
                        continue
                    self.wfile.write(b"--FRAME\r\n")
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(jpeg)))
                    self.end_headers()
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
                    time.sleep(0.05)
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_response(404)
            self.end_headers()


class _ThreadedServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


# ── Main ──────────────────────────────────────────────────────
def main():
    _autodetect_sensors()

    threads = []

    if lidar.available:
        t = threading.Thread(
            target=lidar.run, args=(stop_event,), daemon=True)
        threads.append(t)

    if sonar.available:
        t = threading.Thread(
            target=sonar.run, args=(stop_event,), daemon=True)
        threads.append(t)

    t = threading.Thread(
        target=gps.run, args=(stop_event,), daemon=True)
    threads.append(t)

    t = threading.Thread(
        target=logger.run, args=(_get_log_state, stop_event),
        daemon=True)
    threads.append(t)

    if camera.available:
        t = threading.Thread(target=_camera_thread, daemon=True)
        threads.append(t)

    t = threading.Thread(target=_volume_thread, daemon=True)
    threads.append(t)

    for t in threads:
        t.start()

    ip = _get_local_ip()
    print(f"\n{'=' * 56}")
    print(f"  AQUABOT Fusion Engine")
    print(f"  http://{ip}:{HTTP_PORT}/")
    print(f"  Camera: {camera.available}")
    print(f"  LiDAR:  {lidar.port or 'NONE'}")
    print(f"  Sonar:  {sonar.port or 'NONE'}")
    print(f"{'=' * 56}\n")

    server = _ThreadedServer(("0.0.0.0", HTTP_PORT), _Handler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[STOP]")
        stop_event.set()
        server.shutdown()


def _get_local_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "192.168.2.2"


if __name__ == "__main__":
    main()
