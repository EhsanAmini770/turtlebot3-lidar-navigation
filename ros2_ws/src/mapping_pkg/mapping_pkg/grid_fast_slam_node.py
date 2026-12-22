import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from geometry_msgs.msg import PoseStamped
from custom_msgs.msg import DeltaOdom
from slam_utils.config import default_config_path, load_config
from slam_utils.logging_utils import Log
from slam_utils.geometry import quaternion_to_yaw, yaw_to_quaternion
from slam_utils.motion import compute_motion_delta
from slam_utils.pose_history import PoseHistory, stamp_ns
from slam_utils.types import Pose2D
import mapping_cpp_core


class GridFastSLAMNode(Node):
    """
    Run grid FastSLAM as a ROS 2 node.

    Inputs: Delta odometry, laser scans, and config parameters
    Outputs: Publishes occupancy grid, pose, and path topics.
    """

    def __init__(self):
        super().__init__("GridFastSLAMNode")

        self.log = Log(self.get_logger(), "mapping")
        self._set_up_config()
        self.odom = PoseHistory()
        self.clock_ns = 0
        self.odom_frame = None
        self._set_up_core()
        self._set_up_interface()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        period = float(self.config["timing"]["publish_period_sec"])
        if not math.isfinite(period) or period <= 0.0:
            raise ValueError("Map publication period must be finite and positive")
        self.create_timer(period, self.publish_callback)

        self.log.info(
            f"GridFastSLAM initialized with {self.config['slam']['num_particles']} particles "
            f"using config {self.config_path_used}"
        )

    def _set_up_config(self):
        default_path = default_config_path("mapping_pkg", "config.py")
        config_path_param = self.declare_parameter(
            "config_path", str(default_path)
        ).value
        self.config, self.config_path_used = load_config(
            config_path_param, default_path
        )

    def _prob_to_log_odds(self, p):
        if not math.isfinite(p) or not 0.0 < p < 1.0:
            raise ValueError("Sensor probability must be between zero and one")
        return math.log(p / (1.0 - p))

    def _set_up_core(self):
        initial_pose = self._parse_initial_pose(self.config)
        grid_size = int(self.config["grid"]["size"])
        grid_resolution = float(self.config["grid"]["resolution"])
        half_extent = 0.5 * grid_size * grid_resolution
        origin_x = -half_extent
        origin_y = -half_extent
        self.core = mapping_cpp_core.FastSlamCore(
            int(self.config["slam"]["num_particles"]),
            grid_size,
            grid_resolution,
            origin_x,
            origin_y,
            float(self.config["sensor_model"]["z_hit"]),
            float(self.config["sensor_model"]["z_rand"]),
            float(self._prob_to_log_odds(self.config["sensor_model"]["occ_prob"])),
            float(self._prob_to_log_odds(self.config["sensor_model"]["free_prob"])),
            float(self.config["sensor_model"]["l_min"]),
            float(self.config["sensor_model"]["l_max"]),
            int(self.config["scan_processing"]["particle_ray_skip_max"]),
            float(self.config["scan_processing"]["front_view_half_angle_rad"]),
            float(self.config["scan_processing"]["front_view_center_rad"]),
            float(self.config["scan_processing"]["ray_density_decay_power"]),
            int(self.config["scan_processing"]["center_ray_skip_min"]),
            float(self.config["scan_processing"]["sensor_yaw_offset_rad"]),
            float(initial_pose.x),
            float(initial_pose.y),
            float(initial_pose.theta),
        )
        self.grid_meta = self.core.grid_meta()
        self.noise = tuple(float(x) for x in self.config["slam"]["odom_noise"])
        if len(self.noise) != 4 or any(not math.isfinite(x) or x < 0 for x in self.noise):
            raise ValueError("Expected four finite, nonnegative motion noise coefficients")
        self.min_translation = float(self.config["motion_update"]["min_translation"])
        self.min_rotation = float(self.config["motion_update"]["min_rotation"])
        if any(not math.isfinite(x) or x <= 0 for x in (self.min_translation, self.min_rotation)):
            raise ValueError("Mapping motion thresholds must be finite and positive")
        self.odom.clear()
        self.last_update_odom = Pose2D(0.0, 0.0)
        self.pending_scan = self.accepted_stamp = None
        self.last_scan_ns = 0
        self.path_points = []

    def _set_up_interface(self):
        self.create_subscription(DeltaOdom, "/delta", self.delta_callback, 50)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1)
        map_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", map_qos)
        self.pose_pub = self.create_publisher(
            PoseStamped, "/grid_fastslam_robot_pose", 10
        )
        self.path_pub = self.create_publisher(NavPath, "/grid_fastslam_path", 10)

    def _parse_initial_pose(self, config):
        initial_pose_vals = config["slam"]["initial_pose"]
        return Pose2D(
            float(initial_pose_vals[0]),
            float(initial_pose_vals[1]),
            float(initial_pose_vals[2]),
        )

    def _now(self):
        now = self.get_clock().now().nanoseconds
        if now < self.clock_ns:
            self._set_up_core()
            self.odom_frame = None
            self.log.warning("Clock reset cleared the in-memory map and motion history")
        self.clock_ns = now
        return now

    def delta_callback(self, msg):
        now = self._now()
        stamp = stamp_ns(msg.header.stamp)
        if not stamp or not -150_000_000 <= now - stamp <= 750_000_000:
            return
        if msg.header.frame_id not in ("odom", "calc_odom"):
            return
        pose = Pose2D(msg.pose.x, msg.pose.y, msg.pose.theta)
        if (
            not all(
                math.isfinite(value)
                for value in (msg.dr1, msg.dt, msg.dr2, pose.x, pose.y, pose.theta)
            )
            or msg.dt < 0
            or not 0 < stamp_ns(msg.previous_stamp) <= stamp
        ):
            return
        previous = self.odom.latest
        if previous is not None:
            if stamp <= previous[0] or msg.header.frame_id != self.odom_frame:
                return
        else:
            self.last_update_odom = pose
        self.odom_frame = msg.header.frame_id
        self.odom.append(stamp, pose)

    def scan_callback(self, msg):
        stamp = stamp_ns(msg.header.stamp)
        if stamp <= self.last_scan_ns:
            return
        self.last_scan_ns = stamp
        self.pending_scan = msg

    def publish_callback(self):
        now = self._now()
        if self.pending_scan is None:
            return
        scan = self.pending_scan
        stamp = stamp_ns(scan.header.stamp)
        if stamp > now or self.odom.latest is None or self.odom.latest[0] < stamp:
            return
        self.pending_scan = None
        scan_odom = self.odom.at(stamp)
        if scan_odom is None or now - stamp > 750_000_000:
            return
        if (
            not all(math.isfinite(value) for value in (
                scan.angle_min, scan.angle_increment, scan.time_increment,
                scan.range_min, scan.range_max,
            ))
            or not 0 < abs(scan.angle_increment) <= 0.05
            or not 0 < scan.range_min < scan.range_max
            or not 0 <= scan.time_increment * len(scan.ranges) <= 0.01
            or not 20 <= len(scan.ranges) <= 2000
        ):
            return
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        if np.count_nonzero((ranges >= scan.range_min) & (ranges < scan.range_max)) < 20:
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                "base_footprint", scan.header.frame_id, Time.from_msg(scan.header.stamp),
            ).transform
        except TransformException:
            return
        q = transform.rotation
        lidar = Pose2D(
            transform.translation.x, transform.translation.y,
            quaternion_to_yaw(q.x, q.y, q.z, q.w),
        )
        if not all(math.isfinite(value) for value in (lidar.x, lidar.y, lidar.theta)):
            return
        old = self.last_update_odom
        delta = compute_motion_delta(
            (old.x, old.y, old.theta), (scan_odom.x, scan_odom.y, scan_odom.theta),
        )
        if (self.accepted_stamp is not None and delta.t < self.min_translation
                and abs(delta.r1 + delta.r2) < self.min_rotation):
            return
        self.core.predict(delta.r1, delta.t, delta.r2, self.noise)
        self.last_update_odom = scan_odom
        accepted = self.core.process_scan(
            ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
            lidar.x, lidar.y, lidar.theta,
        )
        if not accepted:
            return
        if self.accepted_stamp is None:
            self.log.info(f"Accepted the first scan at {stamp} ns")
        self.accepted_stamp = scan.header.stamp
        self.core.resample()
        self.publish_map()
        self.publish_pose()
        self.publish_path()

    def publish_map(self):
        resolution, width, height, origin_x, origin_y = self.grid_meta
        grid_msg = OccupancyGrid()
        grid_msg.header.frame_id = "map"
        grid_msg.header.stamp = self.accepted_stamp
        grid_msg.info.resolution = float(resolution)
        grid_msg.info.width = int(width)
        grid_msg.info.height = int(height)
        grid_msg.info.origin.position.x = float(origin_x)
        grid_msg.info.origin.position.y = float(origin_y)
        grid_msg.info.origin.position.z = 0.0
        grid_msg.info.origin.orientation.w = 1.0

        data = self.core.occupancy_grid_data()
        grid_msg.data = data.tolist() if hasattr(data, "tolist") else list(data)
        self.map_pub.publish(grid_msg)

    def publish_pose(self):
        p = Pose2D(*self.core.last_best_pose())
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = "map"
        pose_msg.header.stamp = self.accepted_stamp
        pose_msg.pose.position.x = float(p.x)
        pose_msg.pose.position.y = float(p.y)
        pose_msg.pose.position.z = 0.0
        pose_msg.pose.orientation = yaw_to_quaternion(float(p.theta))
        self.pose_pub.publish(pose_msg)

        self.path_points.append(pose_msg)
        max_points = int(self.config["path"]["max_points"])
        if len(self.path_points) > max_points:
            self.path_points.pop(0)

    def publish_path(self):
        if not self.path_points:
            return
        path_msg = NavPath()
        path_msg.header.frame_id = "map"
        path_msg.header.stamp = self.accepted_stamp
        path_msg.poses = self.path_points
        self.path_pub.publish(path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = GridFastSLAMNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
