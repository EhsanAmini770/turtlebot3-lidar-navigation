import math

import rclpy
from custom_msgs.msg import DeltaOdom
from geometry_msgs.msg import Pose2D, PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from slam_utils.geometry import quaternion_to_yaw
from slam_utils.motion import compute_motion_delta
from slam_utils.pose_history import stamp_ns


class DeltaPublisherNode(Node):
    def __init__(self):
        super().__init__("delta_publisher")
        self.max_path_points = int(self.declare_parameter("path_max_points", 2000).value)
        self.odom_topic = self.declare_parameter("odom_topic", "/calc_odom").value
        if self.max_path_points <= 0 or self.odom_topic not in ("/calc_odom", "/odom"):
            raise ValueError("Mapping requires a valid path length and one odometry source")
        self.last_odom = None
        self.last_clock = 0
        self.delta_pub = self.create_publisher(DeltaOdom, "/delta", 10)
        self.paths = {topic: Path() for topic in ("/odom", "/calc_odom")}
        self.path_publishers = {
            "/odom": self.create_publisher(Path, "/real_robot_path", 10),
            "/calc_odom": self.create_publisher(Path, "/calc_robot_path", 10),
        }
        for topic in self.paths:
            self.create_subscription(
                Odometry, topic, lambda msg, name=topic: self.on_odometry(msg, name),
                qos_profile_sensor_data,
            )

    def on_odometry(self, data, topic):
        now = self.get_clock().now().nanoseconds
        if now < self.last_clock:
            self.last_odom = None
            for path in self.paths.values():
                path.poses.clear()
        self.last_clock = now
        stamp = stamp_ns(data.header.stamp)
        frame = topic.removeprefix("/")
        if data.header.frame_id != frame or not 0 < stamp <= now + 150_000_000:
            return
        p, q = data.pose.pose.position, data.pose.pose.orientation
        if (
            not all(math.isfinite(value) for value in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            or not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1.0, abs_tol=1e-3)
        ):
            return
        path = self.paths[topic]
        if path.poses and stamp <= stamp_ns(path.header.stamp):
            return
        path.header = data.header
        path.poses.append(PoseStamped(header=data.header, pose=data.pose.pose))
        del path.poses[:-self.max_path_points]
        self.path_publishers[topic].publish(path)

        if topic != self.odom_topic:
            return
        pose = (p.x, p.y, quaternion_to_yaw(q.x, q.y, q.z, q.w))
        msg = DeltaOdom(
            header=data.header, previous_stamp=data.header.stamp,
            pose=Pose2D(x=pose[0], y=pose[1], theta=pose[2]),
        )
        if self.last_odom is not None:
            previous_stamp, previous_pose = self.last_odom
            delta = compute_motion_delta(previous_pose, pose)
            msg.previous_stamp = previous_stamp
            msg.dr1, msg.dt, msg.dr2 = delta.r1, delta.t, delta.r2
        self.last_odom = (data.header.stamp, pose)
        self.delta_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DeltaPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
