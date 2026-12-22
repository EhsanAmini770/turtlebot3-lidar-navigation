"""Planar pose interpolation and relative transforms for stamped sensors."""

from collections import deque
import math

from .geometry import wrap_angle
from .types import Pose2D


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def compose_pose(origin: Pose2D, relative: Pose2D) -> Pose2D:
    c, s = math.cos(origin.theta), math.sin(origin.theta)
    return Pose2D(
        origin.x + c * relative.x - s * relative.y,
        origin.y + s * relative.x + c * relative.y,
        wrap_angle(origin.theta + relative.theta),
    )


def relative_pose(origin: Pose2D, pose: Pose2D) -> Pose2D:
    c, s = math.cos(origin.theta), math.sin(origin.theta)
    dx, dy = pose.x - origin.x, pose.y - origin.y
    return Pose2D(c * dx + s * dy, -s * dx + c * dy, wrap_angle(pose.theta - origin.theta))


class PoseHistory:
    def __init__(self):
        self.samples = deque(maxlen=256)

    @property
    def latest(self):
        return self.samples[-1] if self.samples else None

    def clear(self):
        self.samples.clear()

    def append(self, stamp, pose):
        if self.samples and stamp <= self.samples[-1][0]:
            return False
        self.samples.append((stamp, pose))
        return True

    def at(self, stamp):
        if not self.samples or not self.samples[0][0] <= stamp <= self.samples[-1][0]:
            return None
        after_time, after_pose = self.samples[-1]
        for before_time, before_pose in reversed(self.samples):
            if before_time == stamp:
                return before_pose
            if before_time < stamp:
                fraction = (stamp - before_time) / (after_time - before_time)
                return Pose2D(
                    before_pose.x + fraction * (after_pose.x - before_pose.x),
                    before_pose.y + fraction * (after_pose.y - before_pose.y),
                    wrap_angle(before_pose.theta + fraction * wrap_angle(after_pose.theta - before_pose.theta)),
                )
            after_time, after_pose = before_time, before_pose
        return None
