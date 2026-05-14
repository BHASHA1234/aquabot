"""
Geodetic coordinate transformations and distance computations.

Uses a local tangent plane approximation valid for survey areas
under ~1 km extent, where spherical distortion is negligible.

Reference:
    Snyder, J. P. (1987). Map Projections — A Working Manual.
    USGS Professional Paper 1395, pp. 76–78.
"""

import math

# WGS-84 approximate local scale factors at 28.5°N (Delhi)
_DEG_PER_M_LAT = 1.0 / 111_000.0
_DEG_PER_M_LON = 1.0 / 97_600.0


def meters_between(p1: tuple, p2: tuple) -> float:
    """
    Euclidean distance (metres) between two (lon, lat) points
    on the local tangent plane.
    """
    dlon_m = (p2[0] - p1[0]) / _DEG_PER_M_LON
    dlat_m = (p2[1] - p1[1]) / _DEG_PER_M_LAT
    return math.sqrt(dlon_m * dlon_m + dlat_m * dlat_m)


def bearing_deg(origin: tuple, target: tuple) -> float:
    """
    True bearing (degrees, 0 = north, clockwise) from origin to target.
    Both are (lon, lat) tuples.
    """
    dlon_m = (target[0] - origin[0]) / _DEG_PER_M_LON
    dlat_m = (target[1] - origin[1]) / _DEG_PER_M_LAT
    return (math.degrees(math.atan2(dlon_m, dlat_m)) + 360) % 360


def heading_error(current_hdg: float, target_hdg: float) -> float:
    """
    Signed heading error in [-180, +180]. Positive means target
    is clockwise (right) of current heading.
    """
    return (target_hdg - current_hdg + 540) % 360 - 180


def latlon_to_xy(lat: float, lon: float,
                 lat0: float, lon0: float) -> tuple:
    """
    Convert (lat, lon) to local (x, y) in metres, relative to
    an origin (lat0, lon0). x = east, y = north.
    """
    x = (lon - lon0) / _DEG_PER_M_LON
    y = (lat - lat0) / _DEG_PER_M_LAT
    return x, y


def xy_to_latlon(x: float, y: float,
                 lat0: float, lon0: float) -> tuple:
    """Inverse of latlon_to_xy."""
    lat = lat0 + y * _DEG_PER_M_LAT
    lon = lon0 + x * _DEG_PER_M_LON
    return lat, lon


def offset_position(lat: float, lon: float,
                    heading_deg: float,
                    distance_m: float) -> tuple:
    """
    Advance a (lat, lon) position by distance_m along heading_deg.
    Returns new (lat, lon).
    """
    rad = math.radians(heading_deg)
    dlat = distance_m * math.cos(rad) * _DEG_PER_M_LAT
    dlon = distance_m * math.sin(rad) * _DEG_PER_M_LON
    return lat + dlat, lon + dlon
