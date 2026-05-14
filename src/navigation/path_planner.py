"""
Coverage path planner for lawnmower-pattern bathymetric surveys.

Generates a boustrophedon (back-and-forth) set of waypoints that
cover the interior of a convex polygon defined by GPS coordinates,
with a configurable safety inset from the boundary edges.

The planner operates in the geodetic domain directly, avoiding
a full Cartesian projection. This is valid for small survey areas
(< 1 km extent) where local scale-factor variation is negligible.
"""

import json
from typing import List, Tuple

# Default planning parameters
DEFAULT_LINE_SPACING_M = 1.5
DEFAULT_SAFETY_INSET_M = 1.0
DEFAULT_WP_RADIUS_M = 0.5

_DEG_PER_M_LAT = 1.0 / 111_000.0
_DEG_PER_M_LON = 1.0 / 97_600.0


def load_boundary(path: str) -> List[Tuple[float, float]]:
    """
    Load pool boundary from a JSON file.
    Expected format: {"boundary": [[lon, lat], ...]}
    """
    with open(path) as f:
        data = json.load(f)
    return [(p[0], p[1]) for p in data["boundary"]]


def generate_lawnmower(boundary: List[Tuple[float, float]],
                       line_spacing_m: float = DEFAULT_LINE_SPACING_M,
                       safety_inset_m: float = DEFAULT_SAFETY_INSET_M,
                       ) -> List[Tuple[float, float]]:
    """
    Generate lawnmower waypoints inside a convex boundary polygon.

    Parameters
    ----------
    boundary : list of (lon, lat)
        Vertices of the survey area in WGS-84.
    line_spacing_m : float
        East-west distance between adjacent survey lines.
    safety_inset_m : float
        Inward offset from the boundary edges.

    Returns
    -------
    list of (lon, lat)
        Ordered waypoints for the survey path.
    """
    lons = [p[0] for p in boundary]
    lats = [p[1] for p in boundary]

    min_lon = min(lons) + safety_inset_m * _DEG_PER_M_LON
    max_lon = max(lons) - safety_inset_m * _DEG_PER_M_LON
    min_lat = min(lats) + safety_inset_m * _DEG_PER_M_LAT
    max_lat = max(lats) - safety_inset_m * _DEG_PER_M_LAT

    spacing_deg = line_spacing_m * _DEG_PER_M_LON
    waypoints = []
    lon = min_lon
    direction = 1  # alternating north/south

    while lon <= max_lon:
        if direction == 1:
            waypoints.append((lon, min_lat))
            waypoints.append((lon, max_lat))
        else:
            waypoints.append((lon, max_lat))
            waypoints.append((lon, min_lat))
        lon += spacing_deg
        direction *= -1

    return waypoints


def waypoint_count(boundary: List[Tuple[float, float]],
                   line_spacing_m: float = DEFAULT_LINE_SPACING_M,
                   safety_inset_m: float = DEFAULT_SAFETY_INSET_M,
                   ) -> int:
    """Estimate the number of waypoints without generating them."""
    lons = [p[0] for p in boundary]
    extent_m = (max(lons) - min(lons)) / _DEG_PER_M_LON
    usable = extent_m - 2 * safety_inset_m
    n_lines = max(1, int(usable / line_spacing_m) + 1)
    return n_lines * 2
