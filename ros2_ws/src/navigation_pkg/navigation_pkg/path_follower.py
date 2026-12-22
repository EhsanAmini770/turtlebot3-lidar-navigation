import math
from typing import Callable, Optional, Sequence

from geometry_msgs.msg import Twist
from slam_utils.geometry import wrap_angle
from slam_utils.types import Pose2D


class PathFollower:
    """Follow a visible waypoint on the path with heading-error control."""

    def __init__(self, lookahead: float, max_linear: float, max_angular: float):
        self.lookahead = lookahead
        self.max_linear = max_linear
        self.max_angular = max_angular
        self.waypoint_index = 0

    def reset(self):
        self.waypoint_index = 0

    def compute_cmd(
        self,
        pose: Pose2D,
        path: Sequence[Pose2D],
        goal: Pose2D,
        is_segment_clear: Callable[[Pose2D, Pose2D], bool],
    ) -> Optional[Twist]:
        if not path:
            return None

        while self.waypoint_index < len(path) - 1:
            waypoint = path[self.waypoint_index]
            if math.hypot(waypoint.x - pose.x, waypoint.y - pose.y) >= self.lookahead * 0.5:
                break
            if not is_segment_clear(pose, path[self.waypoint_index + 1]):
                break
            self.waypoint_index += 1

        target = path[self.waypoint_index]
        if not is_segment_clear(pose, target):
            return None
        for waypoint in path[self.waypoint_index + 1:]:
            dist = math.hypot(waypoint.x - pose.x, waypoint.y - pose.y)
            if dist > self.lookahead or not is_segment_clear(pose, waypoint):
                break
            target = waypoint

        dx = target.x - pose.x
        dy = target.y - pose.y

        heading_error = wrap_angle(math.atan2(dy, dx) - pose.theta)

        cmd = Twist()
        if abs(heading_error) <= math.pi / 8.0:
            goal_distance = math.hypot(goal.x - pose.x, goal.y - pose.y)
            cmd.linear.x = min(self.max_linear, goal_distance, 2.0 * math.hypot(dx, dy))
        cmd.angular.z = max(-self.max_angular, min(self.max_angular, 1.6 * heading_error))
        return cmd
