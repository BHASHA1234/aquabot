"""
Seven-Strategy Confidence-Weighted Sensor Fusion Pipeline.

This module implements the primary contribution of the AQUABOT system:
a multi-strategy obstacle detection framework that fuses evidence from
camera, LiDAR, sonar, and temporal signals to produce robust detections
with quantified uncertainty.

Strategy Summary
----------------
A. LiDAR-Gate
   Cross-checks each camera bounding box against LiDAR returns falling
   within the same azimuth band. Boxes without corroborating LiDAR
   points (when LiDAR coverage exists) are penalised.

B. Water-Mask
   Uses an online-learned HSV colour model of the water surface
   (see water_learner.py) to suppress candidate detections that lie
   entirely within the water region — which are typically reflections
   or surface glare.

C. Temporal Persistence
   Requires a candidate to appear in at least N consecutive frames
   (tracked via IOU matching — see tracker.py) before promoting it
   to confirmed status. This eliminates transient false positives
   from spray, wave crests, or sensor noise.

D. Sonar-Drop
   Monitors the sonar depth stream for sudden decreases. A drop
   exceeding a threshold within the recent history suggests a
   submerged obstacle directly below the vehicle, triggering an
   alert independent of camera/LiDAR evidence.

E. LiDAR-Cluster
   Groups raw LiDAR returns into angular clusters (see lidar.py)
   and reports clusters within the forward arc as potential obstacles
   even when no camera detection exists at that bearing.

F. Adaptive-Water
   Continually refines the water-surface colour model using samples
   from the lower quadrant of each frame (assumed to be water during
   normal forward travel). The model adapts to changing light, wave
   conditions, and water colour over the course of a survey.

G. Confidence Scoring
   Combines partial scores from strategies A–F into a single
   confidence value per tracked detection. The formula:

       C = w_L · L + w_P · P + w_S · S + w_H · H

   where L = LiDAR agreement, P = persistence, S = size plausibility,
   H = horizon position. Detections with C < C_min are discarded.

References
----------
[1] Wang, H. et al. (2021). Multi-Sensor Fusion for Maritime
    Obstacle Detection. IEEE T-ITS, 22(7), 4327–4338.
[2] Halterman, R. & Bruch, M. (2010). Velodyne HDL-64E LiDAR
    for Unmanned Surface Vehicles. Proc. SPIE 7692.
"""

import math
from typing import List, Tuple, Optional

try:
    import numpy as np
    import cv2
    _HAS_VISION = True
except ImportError:
    _HAS_VISION = False

# Tunable parameters (also exposed via fusion_config.yaml)
CAMERA_HFOV_DEG = 53.5
LIDAR_MAX_DIST_M = 8.0
LIDAR_GATE_MIN_PTS = 1
MIN_OBSTACLE_AREA = 1500
MIN_BOX_FILL_RATIO = 0.18


def _normalise_angle(a: float) -> float:
    a = a % 360
    return a - 360 if a > 180 else a


def _lidar_angle_to_pixel_x(angle_deg: float,
                             frame_width: int) -> Optional[int]:
    """
    Map a LiDAR scan angle to a horizontal pixel coordinate in
    the camera frame, assuming coaxial mounting. Returns None if
    the angle falls outside the camera's horizontal FOV.
    """
    a = _normalise_angle(angle_deg)
    half_fov = CAMERA_HFOV_DEG / 2
    if abs(a) > half_fov:
        return None
    return int((a + half_fov) / CAMERA_HFOV_DEG * frame_width)


# ------------------------------------------------------------------
# Strategy A: LiDAR-Gate
# ------------------------------------------------------------------

def lidar_gate(box: Tuple[int, int, int, int],
               scan: list,
               frame_width: int) -> Tuple[int, Optional[float]]:
    """
    Count LiDAR points falling within the camera bounding box's
    azimuth band, and return the minimum distance among them.

    Returns
    -------
    (n_points, min_distance_m)
        n_points = 0 means no LiDAR corroboration.
    """
    x, y, w, h = box
    pts = []
    for quality, angle, dist_mm in scan:
        if dist_mm == 0 or quality == 0:
            continue
        if dist_mm > LIDAR_MAX_DIST_M * 1000:
            continue
        px = _lidar_angle_to_pixel_x(angle, frame_width)
        if px is not None and x <= px <= x + w:
            pts.append(dist_mm / 1000.0)

    if not pts:
        return 0, None
    return len(pts), min(pts)


# ------------------------------------------------------------------
# Strategy B + F: Water-Mask (see water_learner.py)
# ------------------------------------------------------------------

def compute_water_ratio(box: Tuple[int, int, int, int],
                        water_mask) -> float:
    """
    Fraction of the bounding box that overlaps the water-mask.
    High ratio → the candidate is mostly water (likely reflection).
    """
    if water_mask is None:
        return 0.0
    x, y, w, h = box
    sub = water_mask[y:y + h, x:x + w]
    if sub.size == 0:
        return 0.0
    return float(sub.sum()) / sub.size


# ------------------------------------------------------------------
# Strategy A + B combined filter
# ------------------------------------------------------------------

def gate_candidates(raw_boxes: list,
                    scan: list,
                    water_mask,
                    frame_width: int) -> Tuple[list, list, list, list]:
    """
    Apply LiDAR-Gate and Water-Mask to raw camera detections.

    Candidates with no LiDAR support AND high water overlap
    are suppressed. Returns parallel lists of surviving boxes,
    LiDAR counts, distances, and water ratios.
    """
    survivors, lidar_ns, dists, water_rs = [], [], [], []

    for box in raw_boxes:
        n_pts, min_d = lidar_gate(box, scan, frame_width)
        wr = compute_water_ratio(box, water_mask)

        # Suppress: no LiDAR AND mostly water
        if n_pts < LIDAR_GATE_MIN_PTS and wr > 0.6:
            continue

        survivors.append(box)
        lidar_ns.append(n_pts)
        dists.append(min_d)
        water_rs.append(wr)

    return survivors, lidar_ns, dists, water_rs


# ------------------------------------------------------------------
# Camera-level detection (contour-based)
# ------------------------------------------------------------------

def detect_contour_candidates(frame) -> list:
    """
    Extract candidate obstacle bounding boxes from a camera frame
    using Canny edge detection and morphological closing.

    Returns list of (x, y, w, h) tuples.
    """
    if not _HAS_VISION:
        return []

    grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(grey, (7, 7), 0)
    edges = cv2.Canny(blurred, 60, 180)
    closed = cv2.morphologyEx(
        edges, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)
    )
    contours, _ = cv2.findContours(
        closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )

    boxes = []
    frame_h, frame_w = frame.shape[:2]

    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < MIN_OBSTACLE_AREA:
            continue
        x, y, w, h = cv2.boundingRect(cnt)
        # Reject full-frame detections (background)
        if w >= frame_w * 0.9 or h >= frame_h * 0.9:
            continue
        # Reject very sparse contours
        if area / (w * h) < MIN_BOX_FILL_RATIO:
            continue
        boxes.append((x, y, w, h))

    return boxes


def detect_horizon(frame) -> int:
    """
    Estimate the horizon line (pixel row) by finding the row
    with maximum horizontal edge energy in the upper two-thirds
    of the frame. Falls back to mid-frame if no strong edge found.
    """
    if not _HAS_VISION:
        return frame.shape[0] // 2

    frame_h = frame.shape[0]
    grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(grey[:frame_h * 2 // 3], 50, 150)
    row_sums = edges.sum(axis=1)

    if row_sums.max() > 500:
        return int(np.argmax(row_sums))
    return frame_h // 2
