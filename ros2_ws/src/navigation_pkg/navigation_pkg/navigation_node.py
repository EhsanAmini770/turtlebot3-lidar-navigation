from enum import Enum, auto
from typing import Optional
from copy import deepcopy
import math
import json
from time import monotonic
from uuid import uuid4
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from custom_msgs.msg import NavigationCommand
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
import numpy as np
from scipy.ndimage import distance_transform_edt
from slam_utils.config import default_config_path, load_config
from slam_utils.logging_utils import Log
from slam_utils.map_io import MAX_MAP_CELLS, map_fingerprint
from slam_utils.pose_history import compose_pose, stamp_ns
from .path_follower import PathFollower
from slam_utils.types import Pose2D
from .localization import LocalizationModule
from .planner import PathPlanner
from .scan_grid import scan_cells
from .utils import is_at_goal, lidar_pose_in_base, validated_pose


class ControlState(Enum):
    IDLE = auto()
    MOVING = auto()
    PLANNING = auto()
    OBSTACLE = auto()


class NavigationNode(Node):
    """
    Wire localization, planning, and control for ROS 2.

    Inputs: Map, odometry, scan, and goal topics plus config
    Outputs: Publishes cmd_vel_raw, path, particles, and pose estimates.
    """

    def __init__(self):
        super().__init__("navigation_node")
        self.log = Log(self.get_logger(), "nav")
        self.control_state = ControlState.IDLE
        self.initial_map: OccupancyGrid = None
        self.current_pose: Pose2D = None
        self.goal: Pose2D = None
        self.path: list[Pose2D] = []
        self.last_scan: LaserScan = None
        self.last_scan_pose: Optional[Pose2D] = None
        self.last_obstacle_scan_stamp = None
        self.last_odom_received = -math.inf
        self.last_scan_received = -math.inf
        self.recovery_started = None
        self.dynamic_obstacles: Optional[np.ndarray] = None
        self.last_decay_time = None
        self.map_id = None
        self.gate_session = ""
        self.goal_id = ""
        self.goal_stamp_ns = 0
        self.sequence = 0
        self.clock_ns = 0
        self.pending_scan = None
        self.observed_scan_ns = 0
        self.scan_update = None
        self.scan_lidar = None

        default_cfg = default_config_path("navigation_pkg", "navigation_config.py")
        cfg_path_param = self.declare_parameter("config_path", str(default_cfg)).value
        self.config, _ = load_config(cfg_path_param, default_cfg)

        self.replan_period = self.config["obstacle"].get("replan_period_sec", 2.0)
        self.retry_timeout = float(self.config["obstacle"].get("retry_timeout_sec", 15.0))
        self.static_match_distance_m = float(
            self.config["obstacle"].get("static_match_distance_m", 0.13)
        )
        self.obstacle_detection_range_m = float(
            self.config["obstacle"].get("max_detection_range_m", math.inf)
        )
        self.last_obstacle_check = rclpy.time.Time(
            seconds=0, clock_type=self.get_clock().clock_type
        )

        self.map_frame = self.config["map"]["frame_id"]
        self.base_frame = self.config["robot"].get("base_frame", "base_footprint")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.localizer = LocalizationModule(
            num_particles=self.config["localization"]["num_particles"],
            motion_noise=self.config["localization"]["motion_noise"],
            likelihood_sigma_scale=self.config["localization"][
                "likelihood_sigma_scale"
            ],
            angle_offset=self.config["robot"].get("angle_offset", 0.0),
            occupancy_threshold=self.config["planning"]["occupancy_threshold"],
            recovery_search=self.config["localization"].get("recovery_search"),
        )

        planning = self.config["planning"]
        self.planner = PathPlanner(
            frame_id=self.map_frame,
            occupancy_threshold=planning["occupancy_threshold"],
            upsample_factor=planning["upsample_factor"],
            likelihood_sigma_scale=planning.get(
                "likelihood_sigma_scale", self.config["localization"]["likelihood_sigma_scale"],
            ),
            robot_radius_m=float(planning.get("robot_radius_m", 0.13)),
            safety_margin_m=float(planning.get("safety_margin_m", 0.05)),
        )

        self.follower = PathFollower(
            lookahead=self.config["control"]["lookahead_dist"],
            max_linear=self.config["control"]["max_linear"],
            max_angular=self.config["control"]["max_angular"],
        )
        self.sensor_timeout_s = float(self.config["control"].get("sensor_timeout_s", 0.75))
        self.stop_tolerance_m = float(self.config["control"].get(
            "stop_tolerance_m", planning["goal_tolerance"],
        ))
        if not 0.0 < self.stop_tolerance_m <= planning["goal_tolerance"]:
            raise ValueError(
                "Controller stop tolerance must be positive and within goal tolerance"
            )
        self.min_goal_match_fraction = float(self.config["control"].get(
            "min_goal_match_fraction", 0.0,
        ))
        if not 0.0 <= self.min_goal_match_fraction <= 1.0:
            raise ValueError("Minimum goal scan match fraction must be in [0, 1]")

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel_raw", 1)
        self.navigation_cmd_pub = self.create_publisher(
            NavigationCommand, "/navigation_command", 1,
        )
        self.status_pub = self.create_publisher(String, "/navigation_status", 10)
        self.path_pub = self.create_publisher(
            NavPath, self.config["topics"]["path"], 10
        )
        self.particles_pub = self.create_publisher(
            PointCloud2, self.config["topics"]["particles"], 10
        )
        self.pose_estimate_pub = self.create_publisher(
            PoseStamped, self.config["topics"]["pose_estimate"], 10
        )

        map_qos = QoSProfile(depth=1)
        map_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(String, "/gate_session", self.gate_session_callback, map_qos)

        self.map_sub = self.create_subscription(
            OccupancyGrid, self.config["topics"]["map"], self.map_callback, map_qos
        )

        self.create_subscription(
            PoseWithCovarianceStamped,
            self.config["topics"]["initial_pose"],
            self.initial_pose_callback,
            10,
        )

        self.create_subscription(
            PoseStamped, self.config["topics"]["goal_pose"], self.goal_callback, 10
        )

        self.create_subscription(
            Odometry, self.config["topics"]["odom"], self.odom_callback, 10
        )

        self.create_subscription(
            LaserScan, self.config["topics"]["scan"], self.scan_callback, 10
        )

        update_rate_hz = float(self.config["timing"]["update_rate_hz"])
        timer_period = 1.0 / update_rate_hz if update_rate_hz > 0.0 else 0.1
        self.timer = self.create_timer(
            timer_period, self.step, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def map_callback(self, msg: OccupancyGrid):
        try:
            if msg.header.frame_id != self.map_frame:
                raise ValueError(f"Expected map frame {self.map_frame}")
            if msg.info.width * msg.info.height * self.planner.upsample_factor**2 > MAX_MAP_CELLS:
                raise ValueError("Planning grid exceeds the cell limit")
            identity = map_fingerprint(msg)
        except ValueError as error:
            self.initial_map = self.map_id = None
            self._reset_navigation("invalid_map")
            self.log.warning(str(error))
            return
        if identity == self.map_id:
            return
        self.map_id = identity
        self.initial_map = msg
        self._reset_navigation("map_changed")
        self.localizer.set_map(msg)
        self.log.info("Received map message")

    def gate_session_callback(self, msg):
        if msg.data == self.gate_session:
            return
        previous = self.gate_session
        self.gate_session = msg.data
        self.sequence = 0
        if previous:
            self._reset_navigation("gate_session_changed")

    def initial_pose_callback(self, msg: PoseWithCovarianceStamped):
        self._reset_navigation("initial_pose")
        try:
            if self.initial_map is None or msg.header.frame_id != self.map_frame:
                raise ValueError("Initial pose requires the loaded map frame")
            pose = validated_pose(msg.pose.pose)
        except ValueError as error:
            self.log.warning(str(error))
            return
        self.localizer.set_pose_estimate(pose)
        self.current_pose = pose
        self.log.info(
            f"Initial pose set to x={pose.x:.2f}, y={pose.y:.2f}, theta={pose.theta:.2f}"
        )

    def goal_callback(self, msg: PoseStamped):
        self._discard_active_path()
        self.goal_id = uuid4().hex
        self.goal_stamp_ns = stamp_ns(msg.header.stamp)
        try:
            if msg.header.frame_id != self.map_frame:
                raise ValueError(f"Expected goal frame {self.map_frame}")
            self.goal = validated_pose(msg.pose)
        except ValueError as error:
            self.log.warning(str(error))
            self._finish_goal("invalid_goal")
            return
        if not self._sensors_are_fresh() or not self.gate_session:
            self._finish_goal("not_ready")
            return
        goal = self.goal
        self._publish_status("goal_accepted")
        self.log.info(
            f"Goal received x={goal.x:.2f}, y={goal.y:.2f}, theta={goal.theta:.2f}"
        )

    def odom_callback(self, msg: Odometry):
        if (msg.header.frame_id, msg.child_frame_id) not in (
            ("wheel_odom", self.base_frame), ("odom", self.base_frame),
            ("calc_odom", "calc_base_footprint"),
        ):
            return
        stamp = stamp_ns(msg.header.stamp)
        if not self._fresh_stamp(stamp, allow_early=True):
            return
        try:
            pose = validated_pose(msg.pose.pose)
        except ValueError:
            return
        if self.localizer.handle_odometry(stamp, pose):
            self.last_odom_received = monotonic()

    def scan_callback(self, msg: LaserScan):
        stamp = stamp_ns(msg.header.stamp)
        if stamp > self.observed_scan_ns and self._fresh_stamp(stamp, allow_early=True):
            self.observed_scan_ns = stamp
            self.pending_scan = (msg, monotonic())

    def _fresh_stamp(self, stamp, *, allow_early=False):
        now = self.get_clock().now().nanoseconds
        return (
            stamp > 0
            and (-150_000_000 if allow_early else 0) <= now - stamp <= self.sensor_timeout_s * 1e9
        )

    def _process_scan(self):
        if self.pending_scan is None:
            return
        scan, received = self.pending_scan
        stamp = stamp_ns(scan.header.stamp)
        if self.get_clock().now().nanoseconds < stamp:
            return
        if not self._fresh_stamp(stamp):
            self.pending_scan = None
            return
        latest = self.localizer.odom.latest
        if latest is None or latest[0] < stamp:
            return
        self.pending_scan = None
        self.scan_update = self.last_scan_pose = None
        try:
            lidar = Pose2D(*lidar_pose_in_base(
                self.tf_buffer, self.base_frame, scan.header.frame_id, scan.header.stamp,
            ))
        except TransformException:
            return
        update = self.localizer.handle_scan(scan, lidar)
        if update is None:
            return
        self.scan_update = update
        self.last_scan, self.last_scan_pose = scan, update.pose
        self.last_scan_received = received
        self.scan_lidar = lidar
        self._publish_localization_viz(scan.header.stamp)
        if update.recovered:
            self.log.info("Recovered localization from a confirmed LiDAR scan")
            self._publish_status("localization_recovered")

    def step(self):
        now = self.get_clock().now().nanoseconds
        if now < self.clock_ns:
            self._reset_navigation("clock_reset")
        self.clock_ns = now
        self._process_scan()
        if self.goal is not None and not self._sensors_are_fresh():
            self._command(Twist())
            if self.control_state == ControlState.MOVING:
                self.control_state = ControlState.PLANNING
            self._publish_status("waiting_for_localization")
            return
        self._publish_status()
        if self.control_state == ControlState.IDLE:
            self.idle_step()
            return
        if self.control_state == ControlState.MOVING:
            self.moving_step()
            return
        if self.control_state == ControlState.PLANNING:
            self.planning_step()
            return
        if self.control_state == ControlState.OBSTACLE:
            self.obstacle_step()

    def idle_step(self):
        if (
            self.initial_map is not None
            and self.current_pose is not None
            and self.goal is not None
        ):
            self.control_state = ControlState.PLANNING

    def planning_step(self):
        replacing_path = bool(self.path) or self.recovery_started is not None
        self._decay_dynamic_obstacles()
        self.current_pose = self.localizer.get_pose()
        self.planner.set_map(self._build_aggregated_map())
        self.path = self.planner.plan(self.current_pose, self.goal)
        self._publish_path()
        if not self.path:
            if replacing_path and self.retry_timeout > 0.0:
                if self.recovery_started is None:
                    self.recovery_started = self.get_clock().now()
                    self.log.warning("No safe replacement path. Holding position and retrying.")
                self._command(Twist())
                self.control_state = ControlState.OBSTACLE
                self._publish_status("replan_blocked")
                return
            self.log.warning(
                f"Plan failed from ({self.current_pose.x:.2f}, {self.current_pose.y:.2f}) "
                f"to ({self.goal.x:.2f}, {self.goal.y:.2f})"
            )
            self._finish_goal("plan_failed")
            return
        self.recovery_started = None
        self.follower.reset()
        self.control_state = ControlState.MOVING
        self._publish_status("plan_ready")

    def obstacle_step(self):
        elapsed = (self.get_clock().now() - self.recovery_started).nanoseconds / 1e9
        if elapsed >= self.retry_timeout:
            self.log.warning("No safe replacement path before the retry timeout.")
            self._finish_goal("replan_timeout")
            return
        if self._sensors_are_fresh() and self._update_dynamic_obstacles() is not None:
            self.control_state = ControlState.PLANNING

    def _sensors_are_fresh(self):
        oldest_sample = min(self.last_odom_received, self.last_scan_received)
        return (
            self.scan_update is not None
            and monotonic() - oldest_sample <= self.sensor_timeout_s
            and self._fresh_stamp(stamp_ns(self.last_scan.header.stamp))
            and self._fresh_stamp(self.localizer.odom.latest[0], allow_early=True)
        )

    def moving_step(self):
        if not self._sensors_are_fresh():
            self._command(Twist())
            return
        self.current_pose = self.localizer.get_pose()

        if self.goal and is_at_goal(
            self.current_pose, self.goal, self.stop_tolerance_m
        ):
            if self.scan_update.match_fraction < self.min_goal_match_fraction:
                self.log.warning("Goal estimate has insufficient LiDAR agreement")
                self._finish_goal("localization_lost")
                return
            self.log.info(
                f"Goal reached at ({self.current_pose.x:.2f}, {self.current_pose.y:.2f})"
            )
            self._finish_goal("goal_reached")
            return

        self.handle_new_obstacle()
        if self.control_state != ControlState.MOVING:
            self._command(Twist())
            return

        cmd = self.follower.compute_cmd(
            self.current_pose, self.path, self.goal, self.planner.is_segment_clear
        )
        if cmd is None:
            self.control_state = ControlState.PLANNING
            self._command(Twist())
            return
        self._command(cmd)

    def _discard_active_path(self):
        if self.goal is not None:
            self._finish_goal("goal_cancelled")

    def _finish_goal(self, reason="goal_cancelled"):
        self._command(Twist())
        self._publish_status(reason)
        self.goal = None
        self.goal_id = ""
        self.path = []
        self._publish_path()
        self.recovery_started = None
        self.control_state = ControlState.IDLE

    def _reset_navigation(self, reason):
        self._finish_goal(reason)
        self.localizer.reset()
        self.current_pose = self.scan_update = self.pending_scan = None
        self.last_scan_pose = None
        self.observed_scan_ns = 0
        self.last_odom_received = self.last_scan_received = -math.inf
        self.last_obstacle_check = rclpy.time.Time(clock_type=self.get_clock().clock_type)
        if self.initial_map is not None:
            self._initialize_dynamic_obstacles(self.initial_map)
        else:
            self.dynamic_obstacles = None

    def _command(self, twist):
        self.cmd_pub.publish(twist)
        if not self.gate_session or not self.goal_id:
            return
        self.sequence += 1
        command = NavigationCommand(
            stamp=self.get_clock().now().to_msg(), gate_session=self.gate_session,
            goal_id=self.goal_id, sequence=self.sequence, twist=twist,
        )
        if self.scan_update is not None:
            command.localization_stamp = self.last_scan.header.stamp
        self.navigation_cmd_pub.publish(command)

    def _publish_status(self, event="heartbeat"):
        now = self.get_clock().now().nanoseconds
        ready = self._sensors_are_fresh()
        status = {
            "event": event, "state": self.control_state.name, "goal_id": self.goal_id,
            "stamp_ns": now, "goal_stamp_ns": self.goal_stamp_ns, "map_id": self.map_id,
            "gate_session": self.gate_session, "localizer_ready": ready,
        }
        if ready:
            update = self.scan_update
            status.update(
                scan_stamp_ns=stamp_ns(self.last_scan.header.stamp),
                valid_beams=update.valid_beams, known_beams=update.known_beams,
                match_fraction=update.match_fraction, likelihood=update.likelihood,
            )
        self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))

    def handle_new_obstacle(self):
        if not self._update_dynamic_obstacles():
            return
        self.planner.set_map(self._build_aggregated_map())
        remaining = [self.current_pose, *self.path[self.follower.waypoint_index:]]
        if any(not self.planner.is_segment_clear(a, b) for a, b in zip(remaining, remaining[1:])):
            self.log.info("New obstacle blocks the remaining path. Stopping to replan.")
            self.control_state = ControlState.PLANNING

    def _update_dynamic_obstacles(self) -> Optional[bool]:
        """Return whether the occupied cells changed, or None when no scan was processed."""
        if self.last_scan_pose is None:
            return None
        scan_stamp = self.last_scan.header.stamp
        if scan_stamp == self.last_obstacle_scan_stamp:
            return None
        current_time = self.get_clock().now()
        time_since_last = (current_time - self.last_obstacle_check).nanoseconds / 1e9
        if time_since_last < self.replan_period:
            return None
        self.last_obstacle_check = current_time

        self.last_obstacle_scan_stamp = scan_stamp
        lidar = compose_pose(self.last_scan_pose, self.scan_lidar)
        lidar_pose = (lidar.x, lidar.y, lidar.theta + self.localizer.angle_offset)

        free, hits = scan_cells(
            self.last_scan, lidar_pose, self.initial_map.info, self.obstacle_detection_range_m,
        )
        threshold = self.planner.occupancy_threshold
        occupied_before = np.rint(self.dynamic_obstacles) >= threshold
        self._decay_dynamic_obstacles()
        self.dynamic_obstacles[free] = 0.0
        self.dynamic_obstacles[hits[self.unexpected_obstacle_cells[hits]]] = 100.0
        return bool(np.any(occupied_before != (np.rint(self.dynamic_obstacles) >= threshold)))

    def _publish_path(self):
        path_msg = self.planner.as_path_msg(self.path)
        path_msg.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(path_msg)

    def _publish_localization_viz(self, stamp):
        pointcloud_msg, pose_stamped = self.localizer.consume_visualization(
            self.map_frame, stamp, self.last_scan_pose,
        )
        if pointcloud_msg:
            self.particles_pub.publish(pointcloud_msg)
        if pose_stamped:
            self.pose_estimate_pub.publish(pose_stamped)

    def _initialize_dynamic_obstacles(self, map_msg: OccupancyGrid):
        map_data = np.asarray(map_msg.data).reshape(map_msg.info.height, map_msg.info.width)
        occupied = map_data >= self.planner.occupancy_threshold
        known_free = (map_data >= 0) & ~occupied
        if np.any(occupied):
            # Small map and pose errors can place a mapped surface in a nearby free cell.
            distance_m = distance_transform_edt(~occupied) * map_msg.info.resolution
            known_free &= distance_m > self.static_match_distance_m
        self.unexpected_obstacle_cells = known_free.ravel()
        self.dynamic_obstacles = np.zeros(map_data.size, dtype=np.float32)
        self.last_obstacle_scan_stamp = None
        self.last_decay_time = self.get_clock().now()

    def _decay_dynamic_obstacles(self):
        if self.dynamic_obstacles is None or self.last_decay_time is None:
            return
        now = self.get_clock().now()
        dt = (now - self.last_decay_time).nanoseconds / 1e9
        if dt <= 0.0:
            return
        decay_rate = max(0.0, float(self.config["obstacle"].get("decay_per_sec", 0.0)))
        if decay_rate <= 0.0:
            self.last_decay_time = now
            return
        decay_factor = math.exp(-decay_rate * dt)
        self.dynamic_obstacles *= decay_factor
        self.last_decay_time = now

    def _build_aggregated_map(self) -> OccupancyGrid:
        if self.initial_map is None:
            return None

        base = deepcopy(self.initial_map)
        if self.dynamic_obstacles is None:
            return base

        static_data = np.array(base.data, dtype=np.int16)
        dynamic = self.dynamic_obstacles
        if dynamic.size != static_data.size:
            return base

        dynamic_int = np.clip(np.rint(dynamic), 0, 100).astype(np.int16)
        unknown_mask = static_data == -1

        merged = static_data.copy()
        merged[~unknown_mask] = np.maximum(merged[~unknown_mask], dynamic_int[~unknown_mask])
        threshold = self.planner.occupancy_threshold
        merged[unknown_mask] = np.where(
            dynamic_int[unknown_mask] >= threshold, dynamic_int[unknown_mask], -1,
        )

        merged = np.clip(merged, -1, 100)
        base.data = merged.astype(int).tolist()
        return base


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
