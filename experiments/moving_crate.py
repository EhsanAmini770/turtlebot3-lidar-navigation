"""Drive a Gazebo crate along one crossing and record its measured pose."""

from collections import deque
from dataclasses import dataclass
import math
from time import monotonic

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from slam_utils.geometry import quaternion_to_yaw
from slam_utils.pose_history import PoseHistory, stamp_ns
from slam_utils.types import Pose2D


CRATE_COMMAND = "/moving_crate/cmd_vel"
CRATE_ODOMETRY = "/moving_crate/odom"
PLANAR_PLUGIN = """<plugin name="corner_crate_drive" filename="libgazebo_ros_planar_move.so">
  <ros><namespace>/moving_crate</namespace></ros>
  <odometry_frame>world</odometry_frame><robot_base_frame>moving_crate</robot_base_frame>
  <update_rate>200</update_rate><publish_rate>30</publish_rate>
  <publish_odom>true</publish_odom><publish_odom_tf>false</publish_odom_tf>
</plugin>"""


@dataclass(frozen=True)
class CrateMotion:
    start: tuple[float, float]
    end: tuple[float, float]
    speed_mps: float


@dataclass(frozen=True)
class CrateSample:
    stamp: int
    pose: Pose2D
    speed_mps: float


class MovingCrate:
    def __init__(self, node, motion):
        self.motion = motion
        dx, dy = (end - start for start, end in zip(motion.start, motion.end))
        self.length = math.hypot(dx, dy)
        self.direction = dx / self.length, dy / self.length
        self.robot_poses = PoseHistory()
        self.pending = deque()
        self.latest = None
        self.received_at = -math.inf
        self.last_command_ns = -math.inf
        self.invalid_pose = False
        self.settled = False
        self.publisher = node.create_publisher(Twist, CRATE_COMMAND, 10)
        self.subscription = node.create_subscription(Odometry, CRATE_ODOMETRY, self.on_odometry, 30)

    def on_odometry(self, message):
        stamp = stamp_ns(message.header.stamp)
        if self.latest is not None and stamp <= self.latest.stamp:
            return
        p, q = message.pose.pose.position, message.pose.pose.orientation
        v = message.twist.twist.linear
        if (
            message.header.frame_id != "world" or message.child_frame_id != "moving_crate"
            or not all(math.isfinite(value) for value in (p.x, p.y, q.x, q.y, q.z, q.w, v.x, v.y))
            or abs(q.x) > 0.01 or abs(q.y) > 0.01
        ):
            self.invalid_pose = True
            return
        pose = Pose2D(p.x, p.y, quaternion_to_yaw(q.x, q.y, q.z, q.w))
        self.latest = CrateSample(stamp, pose, math.hypot(v.x, v.y))
        self.received_at = monotonic()
        self.pending.append(self.latest)

    def step(self, sim_stamp, spawn_wall_age):
        if self.invalid_pose:
            return "invalid_moving_crate_pose"
        if self.latest is None:
            return "moving_crate_odom_missing" if spawn_wall_age > 2.0 else None
        if monotonic() - self.received_at > 0.5:
            return "moving_crate_odom_stale"
        if self.settled or sim_stamp - self.last_command_ns < 50_000_000:
            return None

        pose = self.latest.pose
        progress = sum((value - start) * direction for value, start, direction in zip(
            (pose.x, pose.y), self.motion.start, self.direction,
        ))
        command = Twist()
        if progress >= self.length - 0.01:
            self.settled = self.latest.speed_mps < 0.01
        else:
            vx, vy = (self.motion.speed_mps * direction for direction in self.direction)
            c, s = math.cos(pose.theta), math.sin(pose.theta)
            command.linear.x, command.linear.y = c * vx + s * vy, -s * vx + c * vy
        self.publisher.publish(command)
        self.last_command_ns = sim_stamp
        return None

    def stop(self):
        self.publisher.publish(Twist())
