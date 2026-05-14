"""Unit tests for geodetic utilities."""
import math
import sys
sys.path.insert(0, '..')
from src.utils.geo import meters_between, bearing_deg, heading_error

def test_zero_distance():
    p = (77.186, 28.545)
    assert meters_between(p, p) < 0.001

def test_north_bearing():
    p1 = (77.186, 28.545)
    p2 = (77.186, 28.546)
    brg = bearing_deg(p1, p2)
    assert abs(brg - 0.0) < 1.0, f"Expected ~0, got {brg}"

def test_east_bearing():
    p1 = (77.186, 28.545)
    p2 = (77.187, 28.545)
    brg = bearing_deg(p1, p2)
    assert abs(brg - 90.0) < 1.0, f"Expected ~90, got {brg}"

def test_heading_error_right():
    assert heading_error(0, 90) == 90

def test_heading_error_left():
    assert heading_error(90, 0) == -90

def test_heading_error_wrap():
    err = heading_error(350, 10)
    assert abs(err - 20) < 0.01

if __name__ == "__main__":
    test_zero_distance()
    test_north_bearing()
    test_east_bearing()
    test_heading_error_right()
    test_heading_error_left()
    test_heading_error_wrap()
    print("All geo tests passed.")
