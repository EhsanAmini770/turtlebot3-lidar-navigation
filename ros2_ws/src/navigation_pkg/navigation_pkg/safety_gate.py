import json
import math
import signal
from collections import deque
from time import monotonic
from uuid import uuid4

import rclpy
from custom_msgs.msg import NavigationCommand
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

from slam_utils.config import default_config_path, load_config
from slam_utils.pose_history import stamp_ns
from .safety_logic import (
    SafetyDecision, SafetyLimits, ScanClearance, filter_command, measure_clearance,
)
from .utils import lidar_pose_in_base, validated_pose


def fresh(stamp, now, timeout):
    return stamp is not None and stamp > 0 and 0 <= now - stamp < timeout * 1e9


def command_error(command, session, previous_sequence, now, timeout):
    if command.gate_session != session or not command.goal_id:
        return "command_session"
    if command.sequence <= previous_sequence:
        return "command_replay"
    if not fresh(stamp_ns(command.stamp), now, timeout):
        return "command_source_stale"
    return None


class SafetyGate(Node):
    """Authorize one command source and filter it before publishing final velocity."""

    def __init__(self):
        super().__init__("safety_gate")
        default_config = default_config_path("navigation_pkg", "navigation_config.py")
        config_path = self.declare_parameter("config_path", str(default_config)).value
        config, _ = load_config(config_path, default_config)
        self.mode = self.declare_parameter("mode", "navigation").value
        if self.mode not in ("navigation", "manual_mapping"):
            raise ValueError("Safety mode must be navigation or manual_mapping")
        self.manual_source = self.declare_parameter("manual_source", "mapping_teleop").value
        planning = config["planning"]
        defaults = {
            **vars(SafetyLimits()),
            "max_linear_mps": config["control"]["max_linear"],
            "max_angular_radps": config["control"]["max_angular"],
            "footprint_radius_m": (
                float(planning.get("robot_radius_m", 0.13))
                + float(planning.get("safety_margin_m", 0.05))
            ),
        }
        safety = config.get("safety", {})
        values = {name: float(safety.get(name, value)) for name, value in defaults.items()}
        if self.mode == "manual_mapping":
            values["max_linear_mps"] = min(values["max_linear_mps"], 0.08)
            values["max_angular_radps"] = min(values["max_angular_radps"], 0.55)
        self.limits = SafetyLimits(**{
            name: self.declare_parameter(name, value).value for name, value in values.items()
        })
        self.base_frame = self.declare_parameter(
            "base_frame", config["robot"].get("base_frame", "base_footprint"),
        ).value
        self.map_frame = config["map"]["frame_id"]
        self.pose_timeout = config["control"].get("sensor_timeout_s", 0.75)
        self.angle_offset = float(config["robot"].get("angle_offset", 0.0))
        if not math.isfinite(self.angle_offset):
            raise ValueError("LiDAR angle offset must be finite")
        self.clock_ns = 0
        self.brake_samples = None
        self.measured_linear = 0.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 1)
        self.state_pub = self.create_publisher(String, "/safety_state", 1)
        self.session_pub = self.create_publisher(
            String, "/gate_session",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._reset()
        if self.mode == "navigation":
            self.create_subscription(NavigationCommand, "/navigation_command", self.on_command, 1)
            self.create_subscription(String, "/navigation_status", self.on_status, 10)
            self.create_subscription(
                PoseStamped, config["topics"]["pose_estimate"], self.on_pose, 10,
            )
        else:
            self.create_subscription(Twist, "/cmd_vel_raw", self.on_manual_command, 1)
            self.create_service(SetBool, "/arm_mapping", self.on_arm)
        self.create_subscription(
            LaserScan, config["topics"]["scan"], self.on_scan, qos_profile_sensor_data,
        )
        odom_topic = self.declare_parameter(
            "braking_odom_topic", safety.get("braking_odom_topic", "/odom"),
        ).value
        self.create_subscription(Odometry, odom_topic, self.on_odometry, qos_profile_sensor_data)
        self.create_subscription(Bool, "/drive_command_ready", self.on_drive_ready, 1)
        self.create_timer(0.05, self.step, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _reset(self):
        self.session = uuid4().hex
        self.last_sequence = 0
        self.last_envelope = None
        self.status = None
        self.pose_samples = deque(maxlen=12)
        self.pending_scans = deque(maxlen=4)
        self.pending_odometry = deque(maxlen=16)
        self.armed = False
        self.drive_ready = False
        self.drive_ready_received = -math.inf
        self.last_cmd = Twist()
        self.clearance = ScanClearance()
        self.last_scan_stamp = self.last_odom_stamp = None
        self.last_scan_received = self.last_odom_received = self.last_cmd_received = -math.inf
        self.session_pub.publish(String(data=self.session))

    def on_arm(self, request, response):
        self.armed = request.data and self._source_is("/cmd_vel_raw", self.manual_source)
        self.last_cmd = Twist()
        self.last_cmd_received = -math.inf
        response.success = self.armed == request.data
        response.message = "armed" if self.armed else "disarmed or missing sole manual source"
        return response

    def on_manual_command(self, msg):
        if self.armed:
            self.last_cmd = msg
            self.last_cmd_received = monotonic()

    def on_command(self, msg):
        now = self.get_clock().now().nanoseconds
        error = command_error(
            msg, self.session, self.last_sequence, now, self.limits.cmd_timeout_s,
        )
        if error is not None:
            return
        self.last_sequence = msg.sequence
        self.last_envelope = msg
        self.last_cmd = msg.twist
        self.last_cmd_received = monotonic()

    def on_status(self, msg):
        try:
            status = json.loads(msg.data)
            if status["gate_session"] != self.session or not isinstance(status["stamp_ns"], int):
                return
            if self.status is None or status["stamp_ns"] >= self.status["stamp_ns"]:
                self.status = status
        except (ValueError, KeyError, TypeError):
            return

    def on_pose(self, msg):
        if msg.header.frame_id != self.map_frame:
            return
        try:
            validated_pose(msg.pose)
        except ValueError:
            return
        self.pose_samples.append((stamp_ns(msg.header.stamp), monotonic()))

    def on_scan(self, msg):
        self.pending_scans.append(msg)

    def _use_scan(self, msg):
        stamp = stamp_ns(msg.header.stamp)
        if stamp <= (self.last_scan_stamp or 0):
            return
        self.last_scan_stamp = stamp
        self.last_scan_received = monotonic()
        try:
            x, y, yaw = lidar_pose_in_base(
                self.tf_buffer, self.base_frame, msg.header.frame_id, msg.header.stamp,
            )
        except TransformException:
            self.clearance = ScanClearance()
            return
        self.clearance = measure_clearance(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
            (x, y, yaw + self.angle_offset), self.limits, angle_max=msg.angle_max,
        )

    def on_odometry(self, msg):
        self.pending_odometry.append(msg)

    def on_drive_ready(self, msg):
        self.drive_ready = msg.data
        self.drive_ready_received = monotonic()

    def _use_odometry(self, msg):
        stamp = stamp_ns(msg.header.stamp)
        if stamp <= (self.last_odom_stamp or 0) or msg.child_frame_id != self.base_frame:
            return
        self.last_odom_stamp = stamp
        self.last_odom_received = monotonic()
        twist = msg.twist.twist
        self.measured_linear = math.hypot(twist.linear.x, twist.linear.y)
        if self.brake_samples is not None:
            stationary = self.measured_linear < 0.01 and abs(twist.angular.z) < 0.05
            self.brake_samples = min(self.brake_samples + 1, 2) if stationary else 0

    def _source_is(self, topic, name):
        return [info.node_name for info in self.get_publishers_info_by_topic(topic)] == [name]

    def _authorization_error(self, now, receipt_now):
        if not self._source_is("/cmd_vel", self.get_name()):
            return "driver_authority"
        if not fresh(self.last_scan_stamp, now, self.limits.scan_timeout_s):
            return "scan_source_stale"
        if (not fresh(self.last_odom_stamp, now, self.limits.scan_timeout_s)
                or receipt_now - self.last_odom_received >= self.limits.scan_timeout_s):
            return "odom_stale"
        if (
            not self.drive_ready
            or receipt_now - self.drive_ready_received >= self.limits.cmd_timeout_s
        ):
            return "drive_needs_zero"
        if self.mode == "manual_mapping":
            if not self._source_is("/cmd_vel_raw", self.manual_source):
                self.armed = False
            return None if self.armed else "manual_disarmed"
        command, status = self.last_envelope, self.status
        if not self._source_is("/navigation_command", "navigation_node") or command is None:
            return "command_missing"
        if not fresh(stamp_ns(command.stamp), now, self.limits.cmd_timeout_s):
            return "command_source_stale"
        accepted_stamp = stamp_ns(command.localization_stamp)
        if (
            status is None or status.get("localizer_ready") is not True
            or status.get("goal_id") != command.goal_id or status.get("state") != "MOVING"
            or status.get("event") in {
                "goal_reached", "goal_cancelled", "localization_lost",
                "map_changed", "initial_pose",
                "invalid_map", "clock_reset", "gate_session_changed",
            }
            or not fresh(status.get("stamp_ns"), now, self.limits.cmd_timeout_s)
            or not fresh(accepted_stamp, now, self.pose_timeout)
            or not any(
                stamp == accepted_stamp and receipt_now - receipt < self.pose_timeout
                for stamp, receipt in self.pose_samples
            )
        ):
            return "localization_not_ready"
        return None

    def step(self):
        now = monotonic()
        clock = self.get_clock().now().nanoseconds
        if clock < self.clock_ns:
            self._reset()
        self.clock_ns = clock
        while self.pending_scans and stamp_ns(self.pending_scans[0].header.stamp) <= clock:
            self._use_scan(self.pending_scans.popleft())
        while self.pending_odometry and stamp_ns(self.pending_odometry[0].header.stamp) <= clock:
            self._use_odometry(self.pending_odometry.popleft())
        error = self._authorization_error(clock, now)
        decision = SafetyDecision("STOP", error) if error else filter_command(
            self.last_cmd.linear.x, self.last_cmd.angular.z, self.clearance,
            now - self.last_scan_received, now - self.last_cmd_received, self.limits,
            self.measured_linear,
        )
        decision = self._apply_brake_hold(decision, now)
        cmd = Twist()
        cmd.linear.x = decision.linear
        cmd.angular.z = decision.angular
        self.cmd_pub.publish(cmd)
        self.state_pub.publish(String(data=f"{decision.state} {decision.reason}"))

    def _apply_brake_hold(self, decision, now):
        if decision.state == "STOP":
            if decision.reason == "obstacle_ahead" and self.brake_samples is None:
                self.brake_samples = 0
        elif self.brake_samples is not None:
            if (
                self.brake_samples >= 2
                and now - self.last_odom_received < self.limits.scan_timeout_s
            ):
                self.brake_samples = None
            else:
                return SafetyDecision("STOP", "obstacle_braking")
        return decision


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = SafetyGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
            node.cmd_pub.wait_for_all_acked(Duration(seconds=0.2))
        node.destroy_node()
        rclpy.try_shutdown()
