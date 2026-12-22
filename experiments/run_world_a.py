"""Measure one autonomous trial against a fresh simulation."""

import argparse
from collections.abc import Callable
import csv
from dataclasses import asdict, dataclass, replace
import fcntl
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import signal
import subprocess
from time import monotonic
import xml.etree.ElementTree as ET
import yaml

from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMessage
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty

from slam_utils.config import load_config
from slam_utils.geometry import quaternion_to_yaw
from slam_utils.map_io import load_pickle_map, map_fingerprint
from slam_utils.types import Pose2D
from analyze_results import FIELDS, NEGATIVE_SCENARIOS, REASONS, read_results
from moving_crate import CRATE_COMMAND, CRATE_ODOMETRY, PLANAR_PLUGIN, CrateMotion, MovingCrate


WORLD = "team_world_a.world"
MAP = "team_world_a.pkl"
WORLD_SOURCE = f"ros2_ws/src/turtlebot3_custom_simulation/worlds/{WORLD}"
MAP_SOURCE = f"ros2_ws/src/navigation_pkg/maps/{MAP}"
CONFIG_SOURCE = "ros2_ws/src/navigation_pkg/config/navigation_config.py"
RADIUS = 0.13
CLEARANCE = 0.18
GOAL_TOLERANCE = 0.15
STOP_LINEAR = 0.01
STOP_ANGULAR = 0.05
STOP_DWELL = 1.0
BAG_TOPICS = (
    "/clock", "/tf", "/tf_static", "/scan", "/odom", "/wheel_odom", "/calc_odom", "/static_map",
    "/initialpose", "/goal_pose", "/planned_path", "/particle_pose", "/cmd_vel_raw",
    "/cmd_vel", "/safety_state", "/navigation_status", "/navigation_command", "/gate_session",
    "/drive_command_ready",
)


@dataclass(frozen=True)
class Box:
    name: str
    x: float
    y: float
    half_x: float
    half_y: float

    def distance(self, point):
        x, y = point
        return math.hypot(
            max(abs(x - self.x) - self.half_x, 0.0),
            max(abs(y - self.y) - self.half_y, 0.0),
        )


@dataclass(frozen=True)
class CrateInsertion:
    box: Box
    trigger: Callable[[tuple[float, float]], bool]
    motion: CrateMotion | None = None


@dataclass(frozen=True)
class Scenario:
    start: tuple[float, float]
    goal: tuple[float, float]
    timeout_s: float
    crate_insertion: CrateInsertion | None = None


CRATE = Box("g6_inserted_crate", 0.53, -0.10, 0.06, 0.24)
CORNER_CRATE = Box("corner_route_crate", 0.22, 0.74, 0.16, 0.16)
SHORT_INSERTION = CrateInsertion(CRATE, lambda position: position[0] >= 0.10)
CORNER_INSERTION = CrateInsertion(CORNER_CRATE, lambda position: CORNER_CRATE.distance(position) <= 0.34)
MOVING_INSERTION = CrateInsertion(
    replace(CORNER_CRATE, name="moving_crate"),
    lambda position: CORNER_CRATE.distance(position) <= 0.72,
    CrateMotion((0.70, 0.26), (-0.36, 1.32), 0.18),
)
CORNER_ROUTE = Scenario((2.45, -1.65), (-2.45, 1.65), 150.0)

SCENARIOS = {
    "A": Scenario((0.0, 0.0), (-1.55, 0.95), 65.0),
    "B": Scenario((2.55, -1.10), (2.55, 1.10), 65.0),
    "C": Scenario((0.0, 0.0), (0.90, 0.10), 75.0, crate_insertion=SHORT_INSERTION),
    "C2": Scenario((0.0, 0.0), (0.82, 0.12), 75.0, crate_insertion=SHORT_INSERTION),
    "C_NEG": Scenario((0.0, 0.0), (1.45, 0.0), 10.0),
    "C_OUT": Scenario((0.0, 0.0), (8.0, 0.0), 10.0),
    "D_CORNER": CORNER_ROUTE,
    "D_REPLAN": replace(CORNER_ROUTE, crate_insertion=CORNER_INSERTION),
    "D_MOVING": replace(CORNER_ROUTE, crate_insertion=MOVING_INSERTION),
}

DEPOT_WORLD = "delivery_depot.world"
DEPOT_MAP = "delivery_depot.pkl"
DEPOT_CRATE = Box("blocked_cross_aisle", -2.10, -2.90, 0.13, 0.31)
DEPOT_MOVING_CRATE = Box("moving_crate", -2.85, 2.70, 0.19, 0.19)
DEPOT_INSERTIONS = {
    "C2": CrateInsertion(DEPOT_CRATE, lambda p: DEPOT_CRATE.distance(p) <= 0.43),
    "D_MOVING": CrateInsertion(
        DEPOT_MOVING_CRATE, lambda p: DEPOT_MOVING_CRATE.distance(p) <= 0.76,
        CrateMotion((-2.85, 1.95), (-2.85, 3.36), 0.19),
    ),
}
DEPOT_SCENARIO_FILE = Path(__file__).with_name("delivery_depot_scenarios.yaml")
DEPOT_TRIAL_SETTINGS = yaml.safe_load(DEPOT_SCENARIO_FILE.read_text())
DEPOT_SCENARIOS = {
    name: Scenario(tuple(row["start"]), tuple(row["goal"]), float(row["timeout_s"]),
                   DEPOT_INSERTIONS.get(name))
    for name, row in DEPOT_TRIAL_SETTINGS.items()
}


def read_boxes(world_file):
    boxes = {}
    for link in ET.parse(world_file).findall(".//model/link"):
        size = link.findtext("collision/geometry/box/size")
        if size is None:
            continue
        x, y, _, roll, pitch, yaw = map(float, link.findtext("pose").split())
        if (roll, pitch, yaw) != (0.0, 0.0, 0.0):
            raise ValueError("Clearance measurement requires axis-aligned obstacle boxes")
        width, depth, _ = map(float, size.split())
        name = link.attrib["name"]
        boxes[name] = Box(name, x, y, width / 2, depth / 2)
    return boxes


def trial_assets(layout, source_root):
    if layout == "depot":
        world = f"ros2_ws/src/turtlebot3_custom_simulation/worlds/{DEPOT_WORLD}"
        map_file = f"ros2_ws/src/navigation_pkg/maps/{DEPOT_MAP}"
        return source_root / world, source_root / map_file, world, map_file
    world = Path(get_package_share_directory("turtlebot3_custom_simulation")) / "worlds" / WORLD
    map_file = Path(get_package_share_directory("navigation_pkg")) / "maps" / MAP
    return world, map_file, WORLD_SOURCE, MAP_SOURCE


def clearance(points, boxes):
    """Minimum center-to-box distance sampled at intervals no larger than 5 mm."""
    result = min(box.distance(points[0]) for box in boxes)
    for a, b in zip(points, points[1:]):
        steps = max(1, math.ceil(math.dist(a, b) / 0.005))
        for step in range(1, steps + 1):
            fraction = step / steps
            point = (a[0] + fraction * (b[0] - a[0]), a[1] + fraction * (b[1] - a[1]))
            result = min(result, *(box.distance(point) for box in boxes))
    return result


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def pose_xy(pose):
    return pose.position.x, pose.position.y


def zero_twist(command):
    return command is not None and (
        abs(command.linear.x) < 1e-6 and abs(command.angular.z) < 1e-6
    )


class WorldTrial(Node):
    def __init__(self, scenario_id, trial_id, map_file, boxes, timeout_s=None, *, scenario=None):
        super().__init__("world_a_trial")
        self.scenario_id = scenario_id
        self.trial_id = trial_id
        self.scenario = SCENARIOS[scenario_id] if scenario is None else scenario
        self.timeout_s = self.scenario.timeout_s if timeout_s is None else timeout_s
        self.wall_timeout_s = max(150, 2.5 * self.timeout_s)
        self.odom_topic = ""
        self.expected_map = load_pickle_map(map_file, "map")
        self.expected_map_id = map_fingerprint(self.expected_map)
        self.boxes = boxes
        self.active_boxes = list(boxes.values())

        self.clock = self.grid = self.odom = self.raw = self.gated = self.state = None
        self.scan_ns = self.odom_ns = -1
        self.raw_at = self.scan_at = self.odom_at = -math.inf
        self.gated_at = self.state_at = -math.inf
        self.start_wall = self.start_ns = None
        self.actual_start = None
        self.goal_request_ns = None
        self.goal_id = None
        self.nav_status = {}
        self.terminal_event = None
        self.terminal_ns = None
        self.end_ns = None
        self.dwell_start = None
        self.empty_path_seen = False
        self.gated_motion = False
        self.record_bag = False
        self.clock_reset = False
        self.trajectory = []
        self.paths = []
        self.events = []
        self.min_scan = self.latest_scan = self.min_center = math.inf
        self.contact_proxy = False
        self.collisions = 0
        self.path_length = 0.0
        self.hold_since = None
        self.suppression_active = False
        self.obstacle_stops = 0
        self.crate_request = self.crate_future = None
        self.paths_before_crate = None
        self.crate_inserted = self.crate_stop = self.crate_blocked_command = False
        self.crate_hold_at = None
        insertion = self.scenario.crate_insertion
        self.moving_crate = MovingCrate(self, insertion.motion) if insertion and insertion.motion else None
        self.crate_trajectory = []
        self.crate_motion_start_s = self.crate_crossed_s = self.crate_motion_end_s = None
        self.min_moving_crate_clearance = math.inf
        self.last_crate_relative = None

        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.spawn_client = self.create_client(SpawnEntity, "/spawn_entity")
        self.pause_client = self.create_client(Empty, "/pause_physics")
        for kind, topic, callback in (
            (Clock, "/clock", self.on_clock),
            (Odometry, "/odom", self.on_odom),
            (LaserScan, "/scan", self.on_scan),
            (Twist, "/cmd_vel_raw", self.on_raw),
            (Twist, "/cmd_vel", self.on_gated),
            (String, "/safety_state", self.on_state),
        ):
            self.create_subscription(kind, topic, callback, qos_profile_sensor_data)
        self.create_subscription(PathMessage, "/planned_path", self.on_path, 10)
        self.create_subscription(String, "/navigation_status", self.on_status, 30)
        self.create_subscription(
            OccupancyGrid, "/static_map", self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    @property
    def elapsed_sim(self):
        end = self.end_ns if self.end_ns is not None else stamp_ns(self.clock)
        return max(0.0, (end - self.start_ns) / 1e9)

    @property
    def elapsed_wall(self):
        return monotonic() - self.start_wall

    @property
    def position(self):
        return pose_xy(self.odom.pose.pose)

    @property
    def stationary(self):
        velocity = self.odom.twist.twist
        return math.hypot(velocity.linear.x, velocity.linear.y) < STOP_LINEAR and abs(velocity.angular.z) < STOP_ANGULAR

    def event(self, kind, detail=""):
        if self.start_ns is None:
            return
        self.events.append((
            self.elapsed_sim, self.elapsed_wall, kind, detail,
            self.raw.linear.x if self.raw is not None else "",
            self.raw.angular.z if self.raw is not None else "",
            self.gated.linear.x if self.gated is not None else "",
            self.gated.angular.z if self.gated is not None else "",
        ))

    def on_clock(self, message):
        if self.start_ns is not None and stamp_ns(message.clock) < stamp_ns(self.clock):
            self.clock_reset = True
        self.clock = message.clock

    def on_map(self, message):
        self.grid = message

    def on_odom(self, message):
        t = stamp_ns(message.header.stamp)
        if t <= self.odom_ns or (message.header.frame_id, message.child_frame_id) != ("odom", "base_footprint"):
            return
        xy = pose_xy(message.pose.pose)
        v = message.twist.twist
        q = message.pose.pose.orientation
        if not all(math.isfinite(value) for value in (
            *xy, v.linear.x, v.linear.y, v.angular.z, q.x, q.y, q.z, q.w,
        )):
            self.dwell_start = None
            return
        if t - self.odom_ns > 200_000_000:
            self.dwell_start = None
            if self.moving_crate is not None:
                self.moving_crate.robot_poses.clear()
        self.odom_ns = t
        self.odom_at = monotonic()
        self.odom = message
        if self.moving_crate is not None:
            self.moving_crate.robot_poses.append(t, Pose2D(*xy))
        if self.start_ns is None or t < self.start_ns:
            return
        distance_to_goal = math.dist(xy, self.scenario.goal)
        should_hold = (
            self.scenario_id in NEGATIVE_SCENARIOS or self.terminal_event == "localization_lost"
            or distance_to_goal <= GOAL_TOLERANCE
        )
        if should_hold and self.stationary and zero_twist(self.raw) and zero_twist(self.gated):
            if self.dwell_start is None:
                self.dwell_start = t
        else:
            self.dwell_start = None
        points = [self.trajectory[-1][2:4], xy] if self.trajectory else [xy]
        if self.trajectory:
            self.path_length += math.dist(*points)
        center = clearance(points, self.active_boxes)
        self.min_center = min(self.min_center, center)
        contact = center <= RADIUS
        if contact and not self.contact_proxy:
            self.collisions += 1
            self.event("footprint_overlap", f"{center:.6f} m")
        self.contact_proxy = contact
        self.trajectory.append((
            (t - self.start_ns) / 1e9, self.elapsed_wall, *xy,
            quaternion_to_yaw(q.x, q.y, q.z, q.w), v.linear.x, v.linear.y, v.angular.z, center,
            finite_value(self.latest_scan), self.state or "",
        ))

    def on_scan(self, message):
        t = stamp_ns(message.header.stamp)
        if t <= self.scan_ns:
            return
        self.scan_ns = t
        self.scan_at = monotonic()
        self.latest_scan = min(
            (r for r in message.ranges if message.range_min <= r <= message.range_max),
            default=math.inf,
        )
        if self.start_ns is not None and t >= self.start_ns:
            self.min_scan = min(self.min_scan, self.latest_scan)

    def on_raw(self, message):
        self.raw = message
        self.raw_at = monotonic()
        if not zero_twist(message):
            self.dwell_start = None

    def on_gated(self, message):
        self.gated = message
        self.gated_at = monotonic()
        if not zero_twist(message):
            self.crate_hold_at = None
            self.dwell_start = None
            if self.start_ns is not None:
                self.gated_motion = True

    def on_state(self, message):
        self.state_at = monotonic()
        if self.state != message.data:
            self.state = message.data
            self.event("safety_state", self.state)

    def on_path(self, message):
        if self.start_ns is None:
            return
        points = [pose_xy(pose.pose) for pose in message.poses]
        if not points:
            self.empty_path_seen = True
            if self.hold_since is None:
                self.hold_since = self.elapsed_sim
            self.event("empty_plan")
            return
        self.hold_since = None
        if self.paths and points == self.paths[-1][2]:
            return
        self.paths.append((self.elapsed_sim, self.elapsed_wall, points))
        self.event("initial_plan" if len(self.paths) == 1 else "replacement_plan",
                   f"{len(points)} poses")

    def on_status(self, message):
        status = json.loads(message.data)
        self.nav_status = status
        if self.goal_request_ns is None or status["goal_stamp_ns"] != self.goal_request_ns:
            return
        event = status["event"]
        if self.start_ns is None and event == "goal_accepted":
            self.goal_id = status["goal_id"]
            self.start_ns = status["stamp_ns"]
            self.start_wall = monotonic()
            self.actual_start = self.position
            self.event("goal_accepted", self.goal_id)
        if not self.goal_id or status["goal_id"] != self.goal_id:
            return
        if event == "localization_recovered":
            self.event(event, f"{status['match_fraction']:.3f} LiDAR match")
        if event in {
            "goal_reached", "plan_failed", "replan_timeout", "goal_cancelled", "clock_reset",
            "localization_lost",
        }:
            if self.terminal_event is None:
                self.terminal_event = event
                self.terminal_ns = status["stamp_ns"]
                self.event("controller_terminal", event)

    def ready(self):
        return (
            self.clock is not None and self.grid is not None and self.odom is not None
            and monotonic() - self.scan_at < 1.0 and self.gated is not None
            and self.nav_status.get("map_id") == self.expected_map_id
            and bool(self.nav_status.get("gate_session"))
            and all(any(info.node_name == "navigation_node" for info in self.get_subscriptions_info_by_topic(topic))
                    for topic in ("/initialpose", "/goal_pose"))
            and (not self.record_bag or all(any(info.node_name == "rosbag2_recorder"
                    for info in self.get_subscriptions_info_by_topic(topic))
                    for topic in ("/initialpose", "/goal_pose", "/static_map", "/tf_static")))
            and self.pause_client.service_is_ready()
            and (self.scenario.crate_insertion is None or self.spawn_client.service_is_ready())
            and [p.node_name for p in self.get_publishers_info_by_topic("/cmd_vel")]
            == ["safety_gate"]
            and [p.node_name for p in self.get_publishers_info_by_topic("/cmd_vel_raw")]
            == ["navigation_node"]
        )

    def navigation_odom(self):
        topics = [
            topic for topic in ("/wheel_odom", "/odom", "/calc_odom")
            if any(p.node_name == "navigation_node"
                   for p in self.get_subscriptions_info_by_topic(topic))
        ]
        if len(topics) != 1:
            raise RuntimeError(f"Expected one navigation odometry source, saw {topics}")
        return topics[0]

    def send_goal(self):
        deadline = monotonic() + 40
        while not self.ready():
            if monotonic() >= deadline:
                raise RuntimeError("Missing simulator, sensor, map, or navigation endpoint")
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.grid.info != self.expected_map.info or self.grid.data != self.expected_map.data:
            raise RuntimeError("Loaded map differs from the selected trial map")
        if math.dist(self.position, self.scenario.start) > 0.025 or not zero_twist(self.gated):
            raise RuntimeError(f"Expected idle spawn at {self.scenario.start}, saw {self.position}")
        self.odom_topic = self.navigation_odom()

        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = "map"
        initial.header.stamp = self.clock
        initial.pose.pose.position.x, initial.pose.pose.position.y = self.scenario.start
        initial.pose.pose.orientation.w = 1.0
        self.initial_pub.publish(initial)
        deadline = monotonic() + 8.0
        initial_ns = stamp_ns(initial.header.stamp)
        while not (
            self.nav_status.get("localizer_ready")
            and self.nav_status.get("scan_stamp_ns", 0) > initial_ns
        ):
            if monotonic() >= deadline:
                raise RuntimeError("No accepted scan after setting the initial pose")
            rclpy.spin_once(self, timeout_sec=0.05)

        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.clock
        goal.pose.position.x, goal.pose.position.y = self.scenario.goal
        goal.pose.orientation.w = 1.0
        self.goal_request_ns = stamp_ns(goal.header.stamp)
        self.goal_pub.publish(goal)
        deadline = monotonic() + 5.0
        while self.start_ns is None:
            if monotonic() >= deadline:
                raise RuntimeError(f"Goal was not accepted. Last status {self.nav_status}")
            rclpy.spin_once(self, timeout_sec=0.05)
        print(f"{self.scenario_id}{self.trial_id} {self.scenario.start} to {self.scenario.goal}", flush=True)

    def update_crate(self, insertion):
        box = insertion.box
        if self.crate_inserted:
            return None
        if self.crate_future is not None:
            if not self.crate_future.done():
                return "spawn_timeout" if self.elapsed_wall - self.crate_request > 10 else None
            if not self.crate_future.result().success:
                return "spawn_failed"
            self.crate_inserted = True
            self.event("crate_inserted", box.name)
            return None
        if not (self.paths and insertion.trigger(self.position) and self.gated.linear.x >= 0.05):
            return None
        if clearance(self.paths[-1][2], [box]) > 0.0:
            return "active_path_missed_crate"

        spawn_xy = insertion.motion.start if insertion.motion else (box.x, box.y)
        spawn_box = replace(box, x=spawn_xy[0], y=spawn_xy[1])
        if insertion.motion and clearance(self.paths[-1][2], [spawn_box]) == 0.0:
            return "moving_crate_starts_on_path"
        request = SpawnEntity.Request()
        request.name = box.name
        size = f"{2 * box.half_x} {2 * box.half_y} 0.50"
        static = "false" if insertion.motion else "true"
        gravity = "<gravity>false</gravity>" if insertion.motion else ""
        plugin = PLANAR_PLUGIN if insertion.motion else ""
        request.xml = f"""<sdf version="1.7"><model name="{box.name}">
          <static>{static}</static><link name="body">{gravity}
          <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
          <visual name="visual"><geometry><box><size>{size}</size></box></geometry>
          <material><ambient>0.96 0.31 0.13 1</ambient><diffuse>0.96 0.31 0.13 1</diffuse></material>
          </visual>
          </link>{plugin}</model></sdf>"""
        request.initial_pose.position.x, request.initial_pose.position.y = spawn_xy
        request.initial_pose.position.z = 0.255 if insertion.motion else 0.25
        request.initial_pose.orientation.w = 1.0
        request.reference_frame = "world"
        self.crate_request = self.elapsed_wall
        self.paths_before_crate = len(self.paths)
        if insertion.motion is None:
            self.active_boxes.append(box)
        self.event("crate_requested", f"robot at ({self.position[0]:.3f}, {self.position[1]:.3f}) m")
        self.crate_future = self.spawn_client.call_async(request)
        return None

    def observe_moving_crate(self, box):
        moving = self.moving_crate
        footprint = replace(box, x=0.0, y=0.0)
        initial_path = self.paths[self.paths_before_crate - 1][2]
        while moving.pending and moving.pending[0].stamp <= self.odom_ns:
            sample = moving.pending.popleft()
            robot = moving.robot_poses.at(sample.stamp)
            if robot is None:
                return "moving_crate_telemetry_gap"
            crate = sample.pose
            sim_s = (sample.stamp - self.start_ns) / 1e9
            if self.crate_trajectory and sim_s - self.crate_trajectory[-1][0] > 0.20:
                return "moving_crate_telemetry_gap"
            dx, dy = robot.x - crate.x, robot.y - crate.y
            c, s = math.cos(crate.theta), math.sin(crate.theta)
            relative = c * dx + s * dy, -s * dx + c * dy
            swept = [self.last_crate_relative, relative] if self.last_crate_relative else [relative]
            distance = clearance(swept, [footprint])
            self.last_crate_relative = relative
            self.crate_trajectory.append((sim_s, crate.x, crate.y, crate.theta, sample.speed_mps,
                                          robot.x, robot.y, distance))
            self.min_moving_crate_clearance = min(self.min_moving_crate_clearance, distance)
            self.min_center = min(self.min_center, distance)
            if distance <= RADIUS:
                self.collisions += 1
                self.event("moving_crate_overlap", f"{distance:.3f} m")
                return "collision_proxy"
            if distance < CLEARANCE:
                return "clearance_below_limit"
            if sample.speed_mps > 0.05:
                if self.crate_motion_start_s is None:
                    self.crate_motion_start_s = sim_s
                    self.event("moving_crate_in_motion", f"{sample.speed_mps:.3f} m/s measured")
                if self.crate_crossed_s is None:
                    measured_box = replace(box, x=crate.x, y=crate.y)
                    if clearance(initial_path, [measured_box]) == 0.0:
                        self.crate_crossed_s = sim_s
                        self.event("moving_crate_crossed_path", f"({crate.x:.3f}, {crate.y:.3f}) m")
                        print(f"  sim {sim_s:5.1f} s: moving crate crossed the original route", flush=True)
        if moving.settled and self.crate_motion_end_s is None:
            self.crate_motion_end_s = (moving.latest.stamp - self.start_ns) / 1e9
            self.event("moving_crate_stopped")
        return None

    def observe_stop(self):
        suppressed = (
            self.state == "STOP obstacle_ahead"
            and 0.0 <= self.state_at - self.raw_at < 0.25
            and abs(self.state_at - self.gated_at) < 0.10
            and not zero_twist(self.raw) and zero_twist(self.gated)
        )
        if suppressed and not self.suppression_active:
            self.obstacle_stops += 1
            self.event("motion_suppressed", self.state)
            if len(self.paths) == self.paths_before_crate and not self.crate_blocked_command:
                self.crate_blocked_command = True
                self.crate_hold_at = self.gated_at
        self.suppression_active = suppressed
        if (
            not self.crate_stop and self.crate_hold_at is not None
            and self.odom_at >= self.crate_hold_at and self.stationary
        ):
            self.crate_stop = True
            self.event("physical_stop_at_crate")

    def arrival_result(self):
        if self.scenario_id == "B":
            east, far = self.boxes["east"], self.boxes["far_crate"]
            lane = [row[2] for row in self.trajectory if abs(row[3] - far.y) <= far.half_y]
            if not lane or not all(far.x + far.half_x < x < east.x - east.half_x for x in lane):
                return "east_lane_not_traversed"
        insertion = self.scenario.crate_insertion
        if insertion is not None:
            if self.moving_crate is not None:
                return self.moving_crate_result(insertion)
            if not (self.crate_inserted and self.crate_stop and self.crate_blocked_command):
                return "obstacle_stop_not_observed"
            replacements = self.paths[self.paths_before_crate:]
            if not replacements or any(clearance(path, [insertion.box]) < CLEARANCE
                                       for _, _, path in replacements):
                return "safe_detour_not_observed"
        return "goal_reached"

    def moving_crate_result(self, insertion):
        if self.crate_crossed_s is None or self.crate_motion_end_s is None:
            return "moving_crate_crossing_unverified"
        first, last = self.crate_trajectory[0], self.crate_trajectory[-1]
        if math.dist(first[1:3], insertion.motion.start) > 0.04 or math.dist(last[1:3], insertion.motion.end) > 0.04:
            return "moving_crate_endpoints_unverified"
        replacements = self.paths[self.paths_before_crate:]
        if not any(self.crate_motion_start_s <= sim <= self.crate_motion_end_s for sim, _, _ in replacements):
            return "moving_crate_replan_unverified"
        return "goal_reached"

    def run(self):
        self.send_goal()
        insertion = self.scenario.crate_insertion
        next_report = 8.0
        while True:
            rclpy.spin_once(self, timeout_sec=0.04)
            if self.clock_reset:
                return "clock_reset"
            if self.collisions:
                return "collision_proxy"
            if self.min_center < CLEARANCE:
                return "clearance_below_limit"
            if insertion is not None:
                failure = self.update_crate(insertion)
                if failure:
                    return failure
            if self.moving_crate is not None and self.crate_inserted:
                failure = self.moving_crate.step(stamp_ns(self.clock), self.elapsed_wall - self.crate_request)
                failure = failure or self.observe_moving_crate(insertion.box)
                if failure:
                    return failure
            self.observe_stop()
            if self.terminal_event in {"goal_cancelled", "clock_reset", "replan_timeout"}:
                return self.terminal_event
            if monotonic() - min(self.scan_at, self.odom_at) >= 15:
                return "sensor_timeout"
            if self.elapsed_sim >= self.timeout_s or self.elapsed_wall >= self.wall_timeout_s:
                return "safety_stop_not_recovered" if self.state == "STOP obstacle_ahead" else "timeout"

            dwell = self.dwell_start is not None and (
                self.odom_ns - max(self.dwell_start, self.terminal_ns or self.odom_ns)
            ) / 1e9 >= STOP_DWELL and monotonic() - self.odom_at < 0.2
            if self.terminal_event == "localization_lost" and dwell:
                return "localization_lost"
            if self.terminal_event == "plan_failed":
                if self.scenario_id not in NEGATIVE_SCENARIOS:
                    return "plan_failed"
                if dwell and self.empty_path_seen and not self.paths and not self.gated_motion:
                    return "plan_failed"
            if self.terminal_event == "goal_reached":
                if dwell and self.paths:
                    return self.arrival_result()
                if (
                    stamp_ns(self.clock) - self.terminal_ns > 3_000_000_000
                    and monotonic() - self.odom_at < 0.2 and self.stationary
                    and math.dist(self.position, self.scenario.goal) > GOAL_TOLERANCE
                ):
                    return "localization_lost"
            if self.elapsed_wall >= next_report:
                x, y = self.position
                print(f"  sim {self.elapsed_sim:5.1f} s at ({x:.3f}, {y:.3f}), "
                      f"{self.state}, plans {len(self.paths)}", flush=True)
                next_report += 8.0

    def pause_after_failure(self):
        future = self.pause_client.call_async(Empty.Request())
        deadline = monotonic() + 2
        while not future.done() and monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)


def finite_value(value):
    return round(value, 6) if math.isfinite(value) else ""


def append_csv(path, fields, rows):
    with path.open("a", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        if stream.tell() == 0:
            writer.writerow(fields)
        writer.writerows(
            tuple(finite_value(value) if isinstance(value, float) else value for value in row)
            for row in rows
        )


def repo_path(path):
    root = Path(__file__).resolve().parents[1]
    return str(path.resolve().relative_to(root))


def file_record(path, source=None):
    contents = path.read_bytes()
    if source is not None and (Path(__file__).resolve().parents[1] / source).read_bytes() != contents:
        raise ValueError(f"Installed asset differs from source. Rebuild {path}.")
    if source is None:
        try:
            source = repo_path(path)
        except ValueError:
            source = str(path.resolve())
    return {"path": source, "sha256": sha256(contents).hexdigest()}


def initial_manifest(trial, world_file, map_file, commit, config, world_source, map_source):
    insertion = trial.scenario.crate_insertion
    intervention = "None"
    if insertion is not None:
        intervention = "Velocity-driven crate crossing" if insertion.motion else "Scripted crate insertion"
    control = load_config(None, config)[0]["control"]
    manifest = {
        "schema_version": 1, "scenario_id": trial.scenario_id, "trial_id": trial.trial_id,
        "status": "running", "commit_sha": commit,
        "world": file_record(world_file, world_source), "map": file_record(map_file, map_source),
        "config": file_record(config),
        "base_navigation_config": file_record(
            Path(get_package_share_directory("navigation_pkg")) / "config" / "navigation_config.py",
            CONFIG_SOURCE,
        ),
        "frame": "map", "start": [*trial.scenario.start, 0.0], "goal": [*trial.scenario.goal, 0.0],
        "goal_tolerance_m": GOAL_TOLERANCE, "goal_yaw_required": False,
        "timeout_s": trial.timeout_s, "max_linear_mps": control["max_linear"],
        "max_angular_radps": control["max_angular"],
        "required_center_clearance_m": CLEARANCE,
        "seed": {"gazebo": 42, "mcl": "random", "fastslam": "map loaded from packaged survey"},
        "clock": "Gazebo /clock, acceptance through independent terminal event",
        "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", "0"),
        "ros_localhost_only": os.environ.get("ROS_LOCALHOST_ONLY", "0"),
        "reset_protocol": "Fresh gzserver, robot, map loader, navigation and gate required for each trial",
        "raw_command_protocol": "NavigationCommand source stamp, gate session, goal ID and sequence",
        "real_pose": "/odom, Gazebo drive world-source pose and measured velocity in odom → base_footprint",
        "map_publisher": "static_map_loader on /static_map",
        "collision_method": "Entering overlap of 0.13 m robot bounding circle with SDF obstacle boxes",
        "clearance_method": "Minimum finite LiDAR beam across full scans at the sensor origin",
        "stop_linear_eps_mps": STOP_LINEAR, "stop_angular_eps_rps": STOP_ANGULAR, "stop_dwell_s": STOP_DWELL,
        "intervention": intervention,
        "crate_box": asdict(insertion.box) if insertion is not None else None,
        "crate_motion": asdict(insertion.motion) if insertion and insertion.motion else None,
        "video": None,
    }
    if world_file.name == DEPOT_WORLD:
        sources = Path(__file__).resolve().parent
        manifest.update(
            inherited_navigation_config=file_record(sources / "world_a_config.py"),
            scenario_file=file_record(sources / "delivery_depot_scenarios.yaml"),
        )
    return manifest


def finish_bag(recorder, path, bag_topics):
    if recorder is None:
        return None
    if recorder.poll() is None:
        recorder.send_signal(signal.SIGINT)
        try:
            recorder.wait(timeout=12)
        except subprocess.TimeoutExpired:
            recorder.terminate()
            recorder.wait(timeout=6)
    result = {"path": str(path.resolve()), "verified": False}
    info = subprocess.run(["ros2", "bag", "info", str(path)], capture_output=True, text=True)
    (path.parent / f"{path.name}_info.txt").write_text(info.stdout + info.stderr)
    if info.returncode:
        return result
    metadata = yaml.safe_load((path / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    topics = {entry["topic_metadata"]["name"]: entry["message_count"]
              for entry in metadata["topics_with_message_count"]}
    result.update(
        verified=all(topics.get(name, 0) > 0 for name in bag_topics),
        topics=topics,
        files={file.name: sha256(file.read_bytes()).hexdigest()
               for file in path.iterdir() if file.is_file()},
    )
    return result


def result_reason(detail):
    if detail in REASONS:
        return detail
    return {
        "collision_proxy": "collision",
        "sensor_timeout": "localization_lost",
        "goal_cancelled": "manual_intervention",
        "replan_timeout": "safety_stop_not_recovered",
        "clearance_below_limit": "safety_stop_not_recovered",
    }.get(detail, "software_error")


def save_trial(output, trial, detail, manifest, manifest_path, bag, valid_odom):
    reason = result_reason(detail)
    measured = (
        trial.start_ns is not None and not trial.clock_reset and bool(trial.trajectory)
        and math.isfinite(trial.min_scan) and detail not in {
            "sensor_timeout", "invalid_moving_crate_pose", "moving_crate_odom_missing",
            "moving_crate_odom_stale", "moving_crate_telemetry_gap",
        }
        and valid_odom
    )
    if reason == "goal_reached" and not measured:
        reason, detail = "software_error", "arrival_measurement_incomplete"
    identity = (trial.scenario_id, trial.trial_id)
    elapsed = trial.elapsed_sim if trial.start_ns is not None and not trial.clock_reset else ""
    start = trial.actual_start or trial.scenario.start
    telemetry = output / "telemetry" / "_".join(identity)
    telemetry.mkdir(parents=True)
    append_csv(telemetry / "trajectory.csv", (
        "scenario_id", "trial_id", "sim_s", "wall_s", "x_m", "y_m", "yaw_rad",
        "odom_linear_mps", "odom_lateral_mps", "odom_angular_radps", "center_clearance_m",
        "scan_min_m", "safety_state",
    ), ((*identity, *row) for row in trial.trajectory))
    append_csv(telemetry / "events.csv", (
        "scenario_id", "trial_id", "sim_s", "wall_s", "event", "detail",
        "raw_linear_mps", "raw_angular_radps", "gated_linear_mps", "gated_angular_radps",
    ), ((*identity, *row) for row in trial.events))
    append_csv(telemetry / "paths.csv", (
        "scenario_id", "trial_id", "sim_s", "wall_s", "path_id", "waypoint_index", "x_m", "y_m",
    ), ((*identity, sim, wall, path_id, index, *point)
        for path_id, (sim, wall, path) in enumerate(trial.paths, start=1)
        for index, point in enumerate(path)))
    if trial.moving_crate is not None:
        append_csv(telemetry / "moving_crate.csv", (
            "sim_s", "crate_x_m", "crate_y_m", "crate_yaw_rad", "crate_speed_mps",
            "robot_x_m", "robot_y_m", "center_clearance_m",
        ), trial.crate_trajectory)
        manifest.update(
            crate_motion_start_s=trial.crate_motion_start_s,
            crate_crossed_path_s=trial.crate_crossed_s,
            crate_motion_end_s=trial.crate_motion_end_s,
            min_moving_crate_clearance_m=finite_value(trial.min_moving_crate_clearance),
        )
    final_error = math.dist(trial.position, trial.scenario.goal) if trial.odom else math.inf
    manifest.update(
        status="completed", termination_reason=reason, termination_detail=detail,
        measurement_valid=measured, measurement_issue=None if measured else
        "Incomplete clock, goal acceptance, scan or continuous independent odometry",
        expected_behavior_pass=(trial.scenario_id in NEGATIVE_SCENARIOS and reason == "plan_failed" and measured),
        controller_terminal_event=trial.terminal_event, goal_id=trial.goal_id,
        accepted_stamp_ns=trial.start_ns, terminal_stamp_ns=trial.end_ns,
        measured_start_xy=trial.actual_start, navigation_odom=trial.odom_topic,
        final_goal_error_m=finite_value(final_error), min_center_clearance_m=finite_value(trial.min_center),
        obstacle_stops=trial.obstacle_stops, bag=bag,
        telemetry=str(telemetry.relative_to(output)),
    )
    temporary = manifest_path.with_suffix(".tmp")
    temporary.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n")
    temporary.replace(manifest_path)
    path = output / "results.csv"
    with path.open("a+", newline="", encoding="utf-8") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        stream.seek(0)
        if not stream.read(1):
            csv.writer(stream, lineterminator="\n").writerow(FIELDS)
        else:
            stream.seek(0)
            if identity in read_results(stream):
                raise ValueError(f"Duplicate result {identity}")
        csv.writer(stream, lineterminator="\n").writerow((
            *identity, manifest["world"]["path"], manifest["map"]["path"], *start, *trial.scenario.goal,
            str(reason == "goal_reached").lower(), reason,
            finite_value(elapsed) if isinstance(elapsed, float) else elapsed,
            finite_value(trial.path_length) if trial.trajectory else "",
            trial.collisions if trial.trajectory else "", finite_value(trial.min_scan),
            max(0, len(trial.paths) - 1) if trial.start_ns is not None else "", manifest["commit_sha"],
        ))
    print(f"{reason} ({detail}), goal error {final_error:.3f} m, center clearance "
          f"{trial.min_center:.3f} m, {max(0, len(trial.paths) - 1)} replans, "
          f"{trial.obstacle_stops} obstacle stops", flush=True)
    return reason


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=SCENARIOS)
    parser.add_argument("trial_id")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--bag-dir", type=Path)
    parser.add_argument("--timeout-s", type=float, help="Override the simulation-time limit")
    parser.add_argument("--layout", choices=("world-a", "depot"), default="world-a")
    parser.add_argument("--map-path", type=Path,
                        help="Use a saved survey map from outside the repository")
    parser.add_argument("--working-tree", action="store_true",
                        help="Record a development trial and hash the current source changes")
    args = parser.parse_args()
    if not args.trial_id.isascii() or not args.trial_id.isdecimal():
        parser.error("Trial ID must contain only ASCII decimal digits")
    if args.timeout_s is not None and (not math.isfinite(args.timeout_s) or args.timeout_s <= 0.0):
        parser.error("--timeout-s must be finite and positive")
    scenarios = DEPOT_SCENARIOS if args.layout == "depot" else SCENARIOS
    if args.scenario not in scenarios:
        parser.error(f"{args.scenario} is not defined for {args.layout}")
    manifest_dir = args.output / "manifests"
    manifest_dir.mkdir(parents=True, exist_ok=True)
    name = f"{args.scenario}_{args.trial_id}"
    manifest_path = manifest_dir / f"{name}.json"
    root = Path(__file__).resolve().parent
    world_file, map_file, world_source, map_source = trial_assets(args.layout, root.parent)
    config_name = (DEPOT_TRIAL_SETTINGS[args.scenario]["config"]
                   if args.layout == "depot" else "world_a_config.py")
    config = root / config_name
    if args.map_path is not None:
        map_file, map_source = args.map_path.resolve(), None
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip()
    changes = subprocess.check_output(
        ["git", "diff", "HEAD", "--", "../ros2_ws/src", "*.py"], cwd=root,
    )
    if changes and not args.working_tree:
        parser.error("Commit the executable sources before recording a trial")
    rclpy.init()
    trial = WorldTrial(args.scenario, args.trial_id, map_file, read_boxes(world_file), args.timeout_s,
                       scenario=scenarios[args.scenario])
    bag_topics = BAG_TOPICS + (CRATE_COMMAND, CRATE_ODOMETRY) if trial.moving_crate is not None else BAG_TOPICS
    recorder = log = None
    bag_path = args.bag_dir / name if args.bag_dir else None
    try:
        manifest = initial_manifest(trial, world_file, map_file, commit, config, world_source, map_source)
        if args.working_tree:
            manifest.update(
                working_tree=True,
                tracked_source_diff_sha256=sha256(changes).hexdigest(),
                trial_program=file_record(Path(__file__)),
            )
        with manifest_path.open("x", encoding="utf-8") as stream:
            json.dump(manifest, stream, indent=2)
        if bag_path is not None:
            bag_path.parent.mkdir(parents=True, exist_ok=True)
            log = (bag_path.parent / f"{name}_record.log").open("x")
            recorder = subprocess.Popen(
                ["ros2", "bag", "record", "--use-sim-time", "-o", str(bag_path), *bag_topics],
                stdout=log, stderr=subprocess.STDOUT,
            )
            trial.record_bag = True
        try:
            detail = trial.run()
        except (Exception, KeyboardInterrupt) as error:
            detail = "manual_intervention" if isinstance(error, KeyboardInterrupt) else "software_error"
            manifest["error"] = repr(error)
            trial.event("error", repr(error))
        if trial.start_ns is not None:
            trial.end_ns = stamp_ns(trial.clock)
            trial.event("trial_ended", detail)
        if trial.moving_crate is not None and rclpy.ok():
            trial.moving_crate.stop()
        if detail != "goal_reached" and rclpy.ok():
            trial.pause_after_failure()
        # Snapshot source freshness before stopping the recorder, which can take several seconds.
        valid_odom = monotonic() - trial.odom_at < 0.5
        bag = finish_bag(recorder, bag_path, bag_topics)
        reason = save_trial(args.output, trial, detail, manifest, manifest_path, bag, valid_odom)
        expected = manifest["expected_behavior_pass"]
        return int((reason != "goal_reached" and not expected) or (bag is not None and not bag["verified"]))
    finally:
        if recorder is not None and recorder.poll() is None:
            recorder.send_signal(signal.SIGINT)
            recorder.wait(timeout=12)
        if log is not None:
            log.close()
        trial.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
