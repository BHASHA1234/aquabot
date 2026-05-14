"""Unit tests for confidence scoring."""
import sys
sys.path.insert(0, '..')
from src.fusion.confidence import score, CONF_THRESHOLD

def test_high_confidence():
    c = score(lidar_n=5, hits=5, box_area=5000,
              frame_area=307200, horizon_pos='straddle',
              water_ratio=0.1)
    assert c > CONF_THRESHOLD, f"Expected > {CONF_THRESHOLD}, got {c}"

def test_low_confidence_no_lidar():
    c = score(lidar_n=0, hits=1, box_area=500,
              frame_area=307200, horizon_pos='above',
              water_ratio=0.8)
    assert c < CONF_THRESHOLD, f"Expected < {CONF_THRESHOLD}, got {c}"

def test_score_range():
    c = score(lidar_n=3, hits=3, box_area=3000,
              frame_area=307200, horizon_pos='below',
              water_ratio=0.3)
    assert 0 <= c <= 1, f"Score out of range: {c}"

if __name__ == "__main__":
    test_high_confidence()
    test_low_confidence_no_lidar()
    test_score_range()
    print("All confidence tests passed.")
