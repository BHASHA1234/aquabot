"""
Online water-surface colour model (Strategies B and F).

Learns the dominant HSV colour distribution of the water surface
by sampling the lower quadrant of each frame (assumed to be water
during forward travel). After accumulating LEARN_FRAMES samples,
the model produces a binary mask that classifies each pixel as
water or non-water.

The model adapts to gradual changes in lighting and water colour
over the course of a survey, reducing false obstacle detections
from surface reflections and glare.
"""

try:
    import numpy as np
    import cv2
    _AVAILABLE = True
except ImportError:
    _AVAILABLE = False

LEARN_FRAMES = 30


class WaterLearner:
    """
    Online HSV colour model for water-surface segmentation.

    Usage:
        learner = WaterLearner()
        for frame in camera_stream:
            horizon = detect_horizon(frame)
            learner.update(frame, horizon)
            mask = learner.mask(frame, horizon)
    """

    def __init__(self, tolerance=None):
        self.learned = False
        self._samples = []
        self._frame_count = 0

        if _AVAILABLE:
            # Default bounds (calm pool water in daylight)
            self._lo = np.array([90, 20, 40], dtype=np.uint8)
            self._hi = np.array([130, 255, 200], dtype=np.uint8)
            self._tol = (
                np.array(tolerance) if tolerance is not None
                else np.array([15, 60, 60])
            )

    def update(self, frame, horizon_y: int) -> None:
        """
        Accumulate water-colour samples from the lower portion
        of the frame, below the detected horizon line.
        """
        if self.learned or not _AVAILABLE:
            return

        h, w = frame.shape[:2]
        y0 = max(horizon_y + 20, h * 3 // 4)
        patch = frame[y0:h, w // 4:w * 3 // 4]
        if patch.size == 0:
            return

        hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
        self._samples.append(hsv.reshape(-1, 3))
        self._frame_count += 1

        if self._frame_count >= LEARN_FRAMES:
            all_samples = np.vstack(self._samples)
            median = np.median(all_samples, axis=0)
            self._lo = np.clip(
                median - self._tol, 0, 255
            ).astype(np.uint8)
            self._hi = np.clip(
                median + self._tol, 0, 255
            ).astype(np.uint8)
            self.learned = True
            self._samples = []  # free memory

    def mask(self, frame, horizon_y: int):
        """
        Generate a boolean mask where True = water pixel.
        Only pixels below the horizon are considered.
        """
        if not _AVAILABLE:
            return None

        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        colour_match = cv2.inRange(hsv, self._lo, self._hi) > 0

        ground_mask = np.zeros((h, w), dtype=bool)
        ground_mask[horizon_y:] = True

        return colour_match & ground_mask
