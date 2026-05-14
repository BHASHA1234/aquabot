"""
Multi-frame IOU-based object tracker for temporal persistence.

Implements Strategy C (Temporal Persistence) of the fusion pipeline.
Each camera detection is matched to existing tracks using Intersection-
over-Union (IOU). A detection must persist for PERSIST_FRAMES consecutive
frames to be promoted to "confirmed" status.

This is deliberately simple — no Kalman filter, no ReID features.
On a Pi 4 without GPU, this approach achieves the necessary frame-rate
while still filtering out transient false positives from spray, wave
crests, and sensor noise.
"""

import math
from typing import List, Tuple

IOU_THRESHOLD = 0.3
PERSIST_FRAMES = 3
MAX_MISSED_FRAMES = 3
CONF_THRESHOLD = 0.40

# Confidence weight vector: [LiDAR, Persistence, Size, Horizon]
W_LIDAR = 0.35
W_PERSIST = 0.30
W_SIZE = 0.15
W_HORIZON = 0.20


def _iou(b1: tuple, b2: tuple) -> float:
    """Compute IOU between two (x, y, w, h) boxes."""
    x1, y1, w1, h1 = b1
    x2, y2, w2, h2 = b2

    xa = max(x1, x2)
    ya = max(y1, y2)
    xb = min(x1 + w1, x2 + w2)
    yb = min(y1 + h1, y2 + h2)

    inter = max(0, xb - xa) * max(0, yb - ya)
    union = w1 * h1 + w2 * h2 - inter
    return inter / union if union > 0 else 0


class ObstacleTracker:
    """
    Frame-by-frame obstacle tracker.

    Call update() once per frame with the current set of detected
    bounding boxes. Returns only those detections that meet the
    persistence and confidence criteria.
    """

    def __init__(self):
        self._tracks: List[dict] = []
        self._next_id: int = 0

    def update(self,
               detections: list,
               lidar_counts: list,
               distances: list,
               water_ratios: list,
               horizon_y: int,
               frame_height: int) -> List[dict]:
        """
        Match detections to existing tracks and compute confidence.

        Parameters
        ----------
        detections : list of (x, y, w, h)
        lidar_counts : list of int (LiDAR points per box)
        distances : list of float or None
        water_ratios : list of float
        horizon_y : int (pixel row of horizon)
        frame_height : int

        Returns
        -------
        list of dict
            Confirmed tracks with keys: id, box, dist, conf, hits.
        """
        matched_tracks = set()
        matched_dets = set()

        # Greedy IOU matching
        for di, det in enumerate(detections):
            best_iou, best_ti = 0, -1
            for ti, track in enumerate(self._tracks):
                if ti in matched_tracks:
                    continue
                score = _iou(det, track["box"])
                if score > best_iou and score >= IOU_THRESHOLD:
                    best_iou = score
                    best_ti = ti

            if best_ti >= 0:
                tr = self._tracks[best_ti]
                tr["box"] = det
                tr["misses"] = 0
                tr["hits"] += 1
                tr["lidar_n"] = lidar_counts[di]
                tr["water_r"] = water_ratios[di]
                if distances[di] is not None:
                    tr["dist"] = distances[di]
                matched_tracks.add(best_ti)
                matched_dets.add(di)

        # Create new tracks for unmatched detections
        for di, det in enumerate(detections):
            if di in matched_dets:
                continue
            self._tracks.append({
                "id": self._next_id,
                "box": det,
                "hits": 1,
                "misses": 0,
                "dist": distances[di],
                "lidar_n": lidar_counts[di],
                "water_r": water_ratios[di],
            })
            self._next_id += 1

        # Increment misses on unmatched tracks
        for ti in range(len(self._tracks)):
            if ti not in matched_tracks:
                self._tracks[ti]["misses"] += 1

        # Prune stale tracks
        self._tracks = [
            t for t in self._tracks
            if t["misses"] <= MAX_MISSED_FRAMES
        ]

        # Compute confidence and filter
        confirmed = []
        for tr in self._tracks:
            conf = self._score(tr, horizon_y, frame_height)
            tr["conf"] = conf
            if tr["hits"] >= PERSIST_FRAMES and conf >= CONF_THRESHOLD:
                confirmed.append(tr)

        return confirmed

    @staticmethod
    def _score(track: dict, horizon_y: int,
               frame_height: int) -> float:
        """
        Confidence scoring (Strategy G).

        Combines four signals into a weighted score:
          L — LiDAR corroboration (0–1)
          P — Temporal persistence (0–1)
          S — Size plausibility (0–1)
          H — Horizon-relative position (0–1)
        """
        # L: LiDAR agreement
        lidar_score = min(1.0, track["lidar_n"] / 5.0)

        # P: Persistence (more frames → higher confidence)
        persist_score = min(1.0, track["hits"] / (PERSIST_FRAMES + 2))

        # S: Size plausibility (log-ratio vs ideal area)
        x, y, w, h = track["box"]
        area = w * h
        ideal = 0.05 * frame_height * 640  # ~5% of frame
        try:
            size_score = max(
                0.0,
                1.0 - abs(math.log10(area / ideal + 1e-6)) / 2.0,
            )
        except (ValueError, ZeroDivisionError):
            size_score = 0.5

        # H: Horizon position (at horizon = strong, far above = weak)
        box_top = y
        box_bottom = y + h
        if box_bottom < horizon_y:
            horizon_score = 0.2  # entirely above horizon → likely sky
        elif box_top < horizon_y < box_bottom:
            horizon_score = 1.0  # straddles horizon → strong signal
        else:
            horizon_score = 0.6 - track["water_r"] * 0.4

        return (W_LIDAR * lidar_score
                + W_PERSIST * persist_score
                + W_SIZE * size_score
                + W_HORIZON * horizon_score)
