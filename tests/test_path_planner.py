"""Unit tests for lawnmower path planner."""
import sys
sys.path.insert(0, '..')
from src.navigation.path_planner import generate_lawnmower

BOUNDARY = [
    (77.186009, 28.545676), (77.186246, 28.545675),
    (77.186250, 28.546121), (77.186018, 28.546124),
]

def test_generates_waypoints():
    wps = generate_lawnmower(BOUNDARY)
    assert len(wps) > 0, "No waypoints generated"

def test_waypoints_inside_boundary():
    wps = generate_lawnmower(BOUNDARY, safety_inset_m=1.0)
    lons = [p[0] for p in BOUNDARY]
    lats = [p[1] for p in BOUNDARY]
    for lon, lat in wps:
        assert min(lons) <= lon <= max(lons)
        assert min(lats) <= lat <= max(lats)

def test_waypoints_come_in_pairs():
    wps = generate_lawnmower(BOUNDARY)
    assert len(wps) % 2 == 0, "Odd number of waypoints"

def test_spacing_affects_count():
    wps_tight = generate_lawnmower(BOUNDARY, line_spacing_m=1.0)
    wps_loose = generate_lawnmower(BOUNDARY, line_spacing_m=3.0)
    assert len(wps_tight) > len(wps_loose)

if __name__ == "__main__":
    test_generates_waypoints()
    test_waypoints_inside_boundary()
    test_waypoints_come_in_pairs()
    test_spacing_affects_count()
    print("All path planner tests passed.")
