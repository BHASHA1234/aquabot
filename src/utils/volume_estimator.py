"""
Bathymetric volume estimation via Delaunay triangulation.

Given a set of (latitude, longitude, depth) survey points, this
module constructs a 2D Delaunay triangulation of the horizontal
coordinates and integrates the depth over each triangular facet
to estimate the water volume.

The method follows standard bathymetric practice:
    V = Σ (area_i × mean_depth_i)

where area_i is the planar area of triangle i and mean_depth_i
is the average of the three vertex depths. This is equivalent to
a piecewise-linear interpolation of the depth surface.

For live estimation during a survey, call compute_volume()
periodically as new depth points accumulate. With fewer than 4
points, the Delaunay triangulation is undefined and None is returned.
"""

from typing import Optional, List, Tuple

_HAS_SCIPY = False
_HAS_NUMPY = False

try:
    import numpy as np
    _HAS_NUMPY = True
except ImportError:
    pass

try:
    from scipy.spatial import Delaunay
    _HAS_SCIPY = True
except ImportError:
    pass


def compute_volume(points: List[Tuple[float, float, float]]
                   ) -> Optional[float]:
    """
    Estimate water volume from sparse depth samples.

    Parameters
    ----------
    points : list of (lat, lon, depth_m)
        Each tuple is a georeferenced depth measurement.

    Returns
    -------
    float or None
        Estimated volume in cubic metres, or None if insufficient
        points (< 4) or missing dependencies.
    """
    if not _HAS_SCIPY or not _HAS_NUMPY:
        return None
    if len(points) < 4:
        return None

    arr = np.array(points)
    lats, lons, depths = arr[:, 0], arr[:, 1], arr[:, 2]

    # Convert to local metric coordinates
    x = (lons - lons.min()) * 97_600  # metres east
    y = (lats - lats.min()) * 111_000  # metres north
    xy = np.column_stack((x, y))

    tri = Delaunay(xy)
    volume = 0.0

    for simplex in tri.simplices:
        p1, p2, p3 = xy[simplex[0]], xy[simplex[1]], xy[simplex[2]]

        # Shoelace formula for triangle area
        area = 0.5 * abs(
            (p2[0] - p1[0]) * (p3[1] - p1[1])
            - (p3[0] - p1[0]) * (p2[1] - p1[1])
        )
        mean_depth = (
            depths[simplex[0]]
            + depths[simplex[1]]
            + depths[simplex[2]]
        ) / 3.0
        volume += area * mean_depth

    return volume
