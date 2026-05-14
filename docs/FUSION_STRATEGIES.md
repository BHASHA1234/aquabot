# Fusion Strategies — Technical Description

## Overview

The AQUABOT fusion pipeline employs seven complementary strategies to classify obstacle candidates with quantified uncertainty. Each strategy addresses a specific failure mode of single-sensor detection in the maritime surface environment.

## Strategy A: LiDAR-Gate

**Problem addressed:** Camera contour detection produces bounding boxes for any high-contrast region, including reflections, waves, and shadows.

**Method:** For each camera bounding box, we project the box's horizontal extent into the LiDAR's angular coordinate system using the known camera HFOV (53.5°) and coaxial mounting assumption. LiDAR returns falling within this azimuth band are counted. Boxes with zero LiDAR corroboration in a region where LiDAR coverage exists are penalised.

**Parameters:**
- `LIDAR_GATE_MIN_PTS = 1` — minimum corroborating points to pass the gate.
- `CAMERA_HFOV_DEG = 53.5` — camera horizontal field of view.

## Strategy B: Water-Mask

**Problem addressed:** The water surface reflects sky, clouds, and pool walls, producing false contour detections.

**Method:** An online HSV colour model (see Strategy F) segments the frame into water/non-water regions. Candidate detections where > 60% of the bounding box overlaps the water mask are suppressed, as they likely represent reflections rather than physical obstacles.

## Strategy C: Temporal Persistence

**Problem addressed:** Transient false positives from spray, wave crests, and sensor noise.

**Method:** Each detection is tracked across frames using IOU-based matching (threshold 0.3). A candidate must appear in at least `PERSIST_FRAMES = 3` consecutive frames to be promoted to confirmed status. This filters single-frame noise without introducing excessive latency.

## Strategy D: Sonar-Drop

**Problem addressed:** Submerged obstacles (e.g., submerged walls, rocks) that the camera and LiDAR cannot detect.

**Method:** Monitors the sonar depth history (sliding window of 20 samples). If the depth drops by more than `DEPTH_DROP_ALERT_M = 1.0` metre within a 5-sample window, a submerged-obstacle alert is raised. This triggers independently of the camera/LiDAR pipeline.

## Strategy E: LiDAR-Cluster

**Problem addressed:** Obstacles that are too small or too diffuse for camera contour detection but produce measurable LiDAR reflections.

**Method:** Raw LiDAR returns are sorted by angle and grouped into clusters using a gap-based segmentation (gap threshold: 4°, minimum cluster size: 3 points). Each cluster is reported with its mean angle, mean distance, minimum distance, and point count. Clusters within the forward arc serve as independent obstacle candidates even when no camera detection exists.

## Strategy F: Adaptive-Water

**Problem addressed:** Fixed water-colour thresholds fail under changing lighting conditions during a survey (e.g., morning → afternoon, cloud cover changes).

**Method:** Continuously samples HSV values from the lower quadrant of each frame (below the detected horizon line, assumed to be water during forward travel). After accumulating 30 frames of samples, computes the median HSV and sets the water-mask bounds to median ± tolerance. This adapts the water model to the current optical conditions.

## Strategy G: Confidence Scoring

**Problem addressed:** Binary accept/reject decisions discard useful uncertainty information.

**Method:** Each confirmed track receives a weighted confidence score:

```
C = 0.35 · L + 0.30 · P + 0.15 · S + 0.20 · H
```

| Component | Description | Range |
|-----------|-------------|-------|
| L (LiDAR) | `min(1.0, n_lidar_pts / 5)` | [0, 1] |
| P (Persistence) | `min(1.0, hits / 5)` | [0, 1] |
| S (Size) | Log-ratio of box area to ideal area | [0, 1] |
| H (Horizon) | Position relative to horizon line | [0, 1] |

Detections with C < 0.40 are discarded. The confidence score is logged in every CSV row and displayed on the dashboard, enabling post-survey analysis of detection reliability.

## Novelty Claim

The combination of seven strategies operating on four sensor modalities with a unified confidence scorer is, to our knowledge, not present in existing low-cost USV platforms. Commercial systems typically use single-sensor (camera-only or LiDAR-only) approaches. Our multi-strategy architecture achieves robust detection on a single-board computer without GPU acceleration, which is a meaningful contribution to the low-cost autonomous maritime domain.
