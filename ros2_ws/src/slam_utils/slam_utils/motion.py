import math
from typing import Tuple

from .geometry import wrap_angle
from .types import MotionDelta


def compute_motion_delta(
    last_pose: Tuple[float, float, float],
    current_pose: Tuple[float, float, float],
) -> MotionDelta:
    """
    Compute motion deltas (r1, t, r2) between two poses (x, y, theta).
    """
    x_prev, y_prev, theta_prev = last_pose
    x_cur, y_cur, theta_cur = current_pose

    dx = x_cur - x_prev
    dy = y_cur - y_prev
    delta_t = math.hypot(dx, dy)

    if delta_t > 1e-6:
        delta_r1 = math.atan2(dy, dx) - theta_prev
        delta_r2 = theta_cur - theta_prev - delta_r1
    else:
        delta_r1 = 0.0
        delta_r2 = theta_cur - theta_prev

    delta_r1 = wrap_angle(delta_r1)
    delta_r2 = wrap_angle(delta_r2)

    return MotionDelta(delta_r1, delta_t, delta_r2)


__all__ = ['compute_motion_delta']
