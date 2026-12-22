from dataclasses import dataclass
from typing import Tuple


@dataclass
class Pose2D:
    x: float
    y: float
    theta: float = 0.0


@dataclass
class MotionDelta:
    r1: float
    t: float
    r2: float


@dataclass
class GridSpec:
    """
    Grid specification for occupancy maps.
    size: number of cells per side (assumed square)
    resolution: meters per cell
    origin: (x, y) world coordinates of grid (0,0)
    """
    size: int
    resolution: float
    origin: Tuple[float, float]


@dataclass
class MapMeta:
    """
    Compact metadata for occupancy grids.
    """
    resolution: float
    width: int
    height: int
    origin: Tuple[float, float, float, float, float, float, float]


@dataclass
class SensorModel:
    z_hit: float
    z_rand: float
    l_occ: float
    l_free: float
    l_min: float
    l_max: float


__all__ = ['Pose2D', 'MotionDelta', 'GridSpec', 'MapMeta', 'SensorModel']
