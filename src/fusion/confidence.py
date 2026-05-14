"""
Confidence scoring module.

The confidence computation is integrated into the ObstacleTracker
(see tracker.py, method _score). This module re-exports the weight
constants for external access and provides a standalone scoring
function for offline analysis of logged detections.
"""

from .tracker import W_LIDAR, W_PERSIST, W_SIZE, W_HORIZON, CONF_THRESHOLD

def score(lidar_n: int, hits: int, box_area: float,
          frame_area: float, horizon_pos: str,
          water_ratio: float) -> float:
    """
    Standalone confidence scorer for offline CSV analysis.

    Parameters
    ----------
    lidar_n : int
        Number of LiDAR points corroborating the detection.
    hits : int
        Number of consecutive frames the detection persisted.
    box_area : float
        Area of the bounding box in pixels.
    frame_area : float
        Total frame area in pixels.
    horizon_pos : str
        One of 'above', 'straddle', 'below'.
    water_ratio : float
        Fraction of box overlapping water mask.
    """
    L = min(1.0, lidar_n / 5.0)
    P = min(1.0, hits / 5.0)

    import math
    ideal = 0.05 * frame_area
    try:
        S = max(0.0, 1.0 - abs(math.log10(box_area / ideal + 1e-6)) / 2.0)
    except (ValueError, ZeroDivisionError):
        S = 0.5

    if horizon_pos == 'above':
        H = 0.2
    elif horizon_pos == 'straddle':
        H = 1.0
    else:
        H = 0.6 - water_ratio * 0.4

    return W_LIDAR * L + W_PERSIST * P + W_SIZE * S + W_HORIZON * H
