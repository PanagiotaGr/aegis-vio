"""Offline-only diagnostics of sampled Nav2 path points in the published grid."""
import numpy as np


def sampled_grid_values(xy, data, width, height, resolution, origin_xy, origin_yaw):
    """Sample OccupancyGrid cells with the declared SE(2) origin.

    Return -2 outside the grid, -1 for unknown, or the published 0..100
    occupancy value. This is center-point sampling, not a footprint check.
    """
    p = np.asarray(xy, dtype=float)
    grid = np.asarray(data, dtype=int)
    if (p.ndim != 2 or p.shape[1] != 2 or not np.isfinite(p).all()
            or width <= 0 or height <= 0 or grid.size != width * height
            or not np.isfinite([resolution, *origin_xy, origin_yaw]).all()
            or resolution <= 0 or np.any((grid < -1) | (grid > 100))):
        raise ValueError("Invalid path or occupancy grid")
    c, s = np.cos(origin_yaw), np.sin(origin_yaw)
    local = (p - np.asarray(origin_xy)) @ np.array([[c, -s], [s, c]])
    cells = np.floor(local / resolution)
    valid = ((cells[:, 0] >= 0) & (cells[:, 0] < width)
             & (cells[:, 1] >= 0) & (cells[:, 1] < height))
    result = np.full(len(p), -2, dtype=int)
    ix, iy = cells[valid].astype(int).T
    result[valid] = grid.reshape(height, width)[iy, ix]
    return result
