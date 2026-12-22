from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class SafetyLimits:
    max_linear_mps: float = 0.10
    max_angular_radps: float = 0.75
    footprint_radius_m: float = 0.18
    stop_distance_m: float = 0.40
    slow_distance_m: float = 0.65
    front_half_angle_rad: float = 0.60
    scan_timeout_s: float = 0.55
    cmd_timeout_s: float = 0.35
    stop_latency_s: float = 0.35
    min_braking_mps2: float = 0.25

    def __post_init__(self):
        if any(not math.isfinite(value) or value < 0.0 for value in vars(self).values()):
            raise ValueError("Safety limits must be finite and nonnegative")
        if not self.footprint_radius_m <= self.stop_distance_m < self.slow_distance_m:
            raise ValueError("Safety distances must satisfy footprint <= stop < slow")
        if not 0.0 < self.front_half_angle_rad <= math.pi / 2:
            raise ValueError("Front half angle must be between 0 and pi/2")
        if min(self.footprint_radius_m, self.scan_timeout_s, self.cmd_timeout_s,
               self.stop_latency_s, self.min_braking_mps2) == 0.0:
            raise ValueError("Footprint and timeouts must be positive")


@dataclass(frozen=True)
class ScanClearance:
    forward_m: float | None = None
    rotation_m: float | None = None
    points: tuple[tuple[float, float], ...] = ()


@dataclass(frozen=True)
class SafetyDecision:
    state: str
    reason: str
    linear: float = 0.0
    angular: float = 0.0


def measure_clearance(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    lidar_in_base: tuple[float, float, float],
    limits: SafetyLimits,
    *,
    angle_max: float | None = None,
) -> ScanClearance:
    """Measure forward clearance in the swept corridor and radial clearance for turns."""
    lidar_x, lidar_y, lidar_yaw = lidar_in_base
    metadata = (angle_min, angle_increment, range_min, range_max, *lidar_in_base)
    if not all(math.isfinite(value) for value in metadata):
        return ScanClearance()
    step = abs(angle_increment)
    if (
        not 0.0 < step <= 0.05
        or not 0.0 <= range_min < range_max
        or range_max < limits.slow_distance_m + math.hypot(lidar_x, lidar_y)
        or range_min + math.hypot(lidar_x, lidar_y) >= limits.footprint_radius_m
        or not 2 <= len(ranges) <= 2000
    ):
        return ScanClearance()

    front_observed = False
    front_valid = True
    span = step * (len(ranges) - 1)
    full_scan = math.tau - 1.5 * step <= span <= math.tau + 1e-4
    if angle_max is not None and (
        not full_scan or not math.isclose(
            angle_max, angle_min + (len(ranges) - 1) * angle_increment,
            abs_tol=1e-4,
        )
    ):
        return ScanClearance()
    forward = rotation = math.inf
    points = []
    for index, distance in enumerate(ranges):
        angle = angle_min + index * angle_increment + lidar_yaw
        in_front = abs(math.remainder(angle, math.tau)) <= limits.front_half_angle_rad
        if not range_min <= distance <= range_max:
            if distance != math.inf:
                full_scan = False
                if in_front:
                    front_valid = False
            continue
        front_observed = front_observed or in_front
        x = lidar_x + distance * math.cos(angle)
        y = lidar_y + distance * math.sin(angle)
        points.append((x, y))
        if x >= 0.0 and abs(y) <= limits.footprint_radius_m:
            forward = min(forward, x)
        rotation = min(rotation, math.hypot(x, y))

    # Gazebo reports +Inf for no return. Reject a missing sector or an entirely
    # empty scan when checking the production full-circle sensor contract.
    if angle_max is not None and (not full_scan or not points):
        return ScanClearance()
    # A complete, valid scan can have only no-return beams in the front cone.
    front_observed = front_observed or (full_scan and bool(points))
    return ScanClearance(
        forward_m=forward if front_observed and front_valid else None,
        rotation_m=rotation if full_scan and rotation < math.inf else None,
        points=tuple(points),
    )


def _intersects_sweep(points, linear, angular, measured, limits):
    speed = max(linear, measured)
    stopping_time = limits.stop_latency_s + speed / (2 * limits.min_braking_mps2)
    distance = speed * stopping_time
    steps = max(1, math.ceil(distance / 0.02))
    # Account for travel between centers sampled along the arc.
    radius_squared = (limits.footprint_radius_m + distance / (2 * steps)) ** 2
    for index in range(steps + 1):
        time = stopping_time * index / steps
        if abs(angular) < 1e-6:
            cx, cy = speed * time, 0.0
        else:
            radius = speed / angular
            cx = radius * math.sin(angular * time)
            cy = radius * (1 - math.cos(angular * time))
        if any((x - cx)**2 + (y - cy)**2 <= radius_squared for x, y in points):
            return True
    return False


def filter_command(
    linear: float,
    angular: float,
    clearance: ScanClearance,
    scan_age_s: float,
    cmd_age_s: float,
    limits: SafetyLimits,
    measured_linear: float = 0.0,
) -> SafetyDecision:
    if scan_age_s >= limits.scan_timeout_s:
        return SafetyDecision("STOP", "scan_stale")
    if cmd_age_s >= limits.cmd_timeout_s:
        return SafetyDecision("STOP", "command_stale")
    if not math.isfinite(linear) or not math.isfinite(angular):
        return SafetyDecision("STOP", "invalid_command")
    if linear < 0.0:
        return SafetyDecision("STOP", "reverse_disabled")
    if (
        not math.isfinite(measured_linear)
        or not 0.0 <= measured_linear <= limits.max_linear_mps + 0.1
    ):
        return SafetyDecision("STOP", "invalid_speed")
    if linear == 0.0 and angular == 0.0:
        return SafetyDecision("STOP", "zero_command")

    angular = max(-limits.max_angular_radps, min(limits.max_angular_radps, angular))
    if angular:
        if clearance.rotation_m is None or clearance.rotation_m <= limits.footprint_radius_m:
            return SafetyDecision("STOP", "rotation_clearance")
        if linear == 0.0:
            if _intersects_sweep(clearance.points, 0.0, 0.0, measured_linear, limits):
                return SafetyDecision("STOP", "obstacle_ahead")
            return SafetyDecision("PASS", "rotation", angular=angular)

    if clearance.forward_m is None:
        return SafetyDecision("STOP", "forward_scan_invalid")
    if clearance.forward_m <= limits.stop_distance_m:
        return SafetyDecision("STOP", "obstacle_ahead")
    linear = min(linear, limits.max_linear_mps)
    if (
        _intersects_sweep(clearance.points, linear, 0.0, measured_linear, limits)
        or (
            angular
            and _intersects_sweep(clearance.points, linear, angular, measured_linear, limits)
        )
    ):
        return SafetyDecision("STOP", "obstacle_ahead")
    if linear > 0.0 and clearance.forward_m < limits.slow_distance_m:
        scale = (clearance.forward_m - limits.stop_distance_m) / (
            limits.slow_distance_m - limits.stop_distance_m
        )
        return SafetyDecision("SLOW", "obstacle_ahead", linear * scale, angular)
    return SafetyDecision("PASS", "clear", linear, angular)
