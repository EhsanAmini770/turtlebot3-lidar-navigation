"""Project a local LiDAR scan into observed free cells and measured hit cells."""

import math

import numpy as np
from nav_msgs.msg import MapMetaData
from sensor_msgs.msg import LaserScan


def _cell_indices(x, y, grid: MapMetaData) -> np.ndarray:
    ix = np.floor((x - grid.origin.position.x) / grid.resolution).astype(int)
    iy = np.floor((y - grid.origin.position.y) / grid.resolution).astype(int)
    inside = (ix >= 0) & (ix < grid.width) & (iy >= 0) & (iy < grid.height)
    return np.unique(iy[inside] * grid.width + ix[inside])


def scan_cells(
    scan: LaserScan,
    lidar_pose: tuple[float, float, float],
    grid: MapMetaData,
    max_distance_m: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Return free cells along the rays and hit cells at finite returns."""
    limit = min(scan.range_max, max_distance_m)
    if (
        not math.isfinite(limit) or not 0.0 <= scan.range_min < limit
        or not math.isfinite(scan.angle_increment) or scan.angle_increment == 0.0
        or not math.isfinite(scan.angle_min) or not grid.resolution > 0.0
        or not all(math.isfinite(value) for value in lidar_pose)
    ):
        empty = np.empty(0, dtype=int)
        return empty, empty

    x, y, yaw = lidar_pose
    ranges = np.asarray(scan.ranges)
    angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment + yaw
    measured = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    hit = measured & (ranges <= limit)
    hits = _cell_indices(
        x + ranges[hit] * np.cos(angles[hit]), y + ranges[hit] * np.sin(angles[hit]), grid,
    )

    # Leave one cell of space before a measured surface. No-return beams can
    # observe free space as far as the local projection limit.
    visible = measured | np.isposinf(ranges)
    ray_limits = np.minimum(ranges[visible] - grid.resolution, limit)
    steps = np.arange(scan.range_min, limit, grid.resolution * 0.5)
    rays, samples = np.nonzero(steps <= ray_limits[:, None])
    bearings = angles[visible][rays]
    free = _cell_indices(
        x + steps[samples] * np.cos(bearings), y + steps[samples] * np.sin(bearings), grid,
    )
    return free, hits
