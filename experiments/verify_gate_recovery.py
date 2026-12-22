"""Inject input faults into a standalone gate on a dedicated headless World A run."""

import argparse
from copy import deepcopy
import json
import math
import os
from pathlib import Path
from time import monotonic

from custom_msgs.msg import NavigationCommand
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty

from slam_utils.pose_history import stamp_ns


class GateProbe(Node):
    """Supply the gate's navigation interface while retaining real drive and scan feedback."""

    def __init__(self):
        super().__init__("navigation_node")
        self.samples = {}
        for message, topic in (
            (Odometry, "/odom"), (Odometry, "/calc_odom"), (Clock, "/clock"),
            (LaserScan, "/scan"), (Twist, "/cmd_vel"), (String, "/safety_state"),
        ):
            self.create_subscription(
                message, topic, lambda msg, name=topic: self.samples.__setitem__(name, msg),
                qos_profile_sensor_data,
            )
        self.create_subscription(
            String, "/gate_session", lambda msg: self.samples.__setitem__("/gate_session", msg),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.status = self.create_publisher(String, "/navigation_status", 10)
        self.pose = self.create_publisher(PoseStamped, "/particle_pose", 10)
        self.command = self.create_publisher(NavigationCommand, "/navigation_command", 1)
        self.scan = self.create_publisher(LaserScan, "/audit_gate_scan", qos_profile_sensor_data)
        self.physics_services = {name: self.create_client(Empty, f"/{name}") for name in (
            "pause_physics", "unpause_physics", "reset_simulation",
        )}
        self.sequence = 0
        self.last_command = None
        self.notes = {}

    @property
    def session(self):
        return self.samples["/gate_session"].data

    @property
    def clock(self):
        return self.samples["/clock"].clock

    def advance(self, duration, command="fresh", *, goal="test-goal", scan_policy="valid"):
        deadline = monotonic() + duration
        next_publish = 0.0
        self.peak_command = self.peak_speed = 0.0
        while monotonic() < deadline:
            if monotonic() >= next_publish and all(
                name in self.samples for name in ("/scan", "/clock", "/gate_session", "/odom")
            ):
                laser = self.samples["/scan"]
                if scan_policy == "valid":
                    self.scan.publish(laser)
                elif scan_policy == "partial":
                    partial = deepcopy(laser)
                    partial.ranges = partial.ranges[:90]
                    partial.angle_max = partial.angle_min + partial.angle_increment * 89
                    self.scan.publish(partial)
                estimate = PoseStamped()
                estimate.header.frame_id = "map"
                estimate.header.stamp = laser.header.stamp
                estimate.pose = self.samples["/odom"].pose.pose
                self.pose.publish(estimate)
                self.status.publish(String(data=json.dumps({
                    "event": "heartbeat", "state": "MOVING", "goal_id": goal,
                    "stamp_ns": stamp_ns(self.clock), "gate_session": self.session,
                    "scan_stamp_ns": stamp_ns(laser.header.stamp), "localizer_ready": True,
                })))
                if command == "fresh" or command == "zero":
                    self.sequence += 1
                    envelope = NavigationCommand(
                        gate_session=self.session, goal_id=goal, sequence=self.sequence,
                        stamp=self.clock, localization_stamp=laser.header.stamp,
                    )
                    envelope.twist.linear.x = 0.04 if command == "fresh" else 0.0
                    self.last_command = envelope
                    self.command.publish(envelope)
                elif isinstance(command, NavigationCommand):
                    self.command.publish(command)
                next_publish = monotonic() + 0.05
            rclpy.spin_once(self, timeout_sec=0.02)
            if "/cmd_vel" in self.samples and "/odom" in self.samples:
                self.peak_command = max(self.peak_command, self.samples["/cmd_vel"].linear.x)
                self.peak_speed = max(self.peak_speed, self.samples["/odom"].twist.twist.linear.x)

    def ready(self):
        expected = (
            "/scan", "/clock", "/gate_session", "/odom", "/calc_odom", "/cmd_vel", "/safety_state",
        )
        until = monotonic() + 15.0
        while not all(name in self.samples for name in expected):
            if monotonic() >= until:
                raise RuntimeError(f"Missing test endpoint. Observed {list(self.samples)}")
            self.advance(0.2, None)
        for topic, owner in (
            ("/clock", "gazebo"), ("/odom", "turtlebot3_diff_drive"),
            ("/cmd_vel", "safety_gate"), ("/navigation_command", "navigation_node"),
        ):
            names = [entry.node_name for entry in self.get_publishers_info_by_topic(topic)]
            if len(names) != 1 or (topic != "/clock" and names[0] != owner):
                raise RuntimeError(f"Expected one {topic} owner, got {names}")
            self.notes[topic + "_owner"] = names[0]
        if [entry.node_name for entry in self.get_subscriptions_info_by_topic("/audit_gate_scan")] != ["safety_gate"]:
            raise RuntimeError("The standalone gate must subscribe to /audit_gate_scan")
        # At the origin and yaw zero, beam 0 reaches the near crate's west face.
        scan = self.samples["/scan"]
        front = scan.ranges[0]
        assert scan.header.frame_id == "base_scan" and len(scan.ranges) == 360
        assert abs(front - 1.232) < 0.03, front
        self.notes["origin_front_beam_m"] = front
        self.notes["expected_front_beam_m"] = 1.232

    def call(self, name):
        client = self.physics_services[name]
        if not client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError(f"Missing Gazebo service {name}")
        future = client.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        if not future.done():
            raise RuntimeError(f"Gazebo service {name} timed out")

    def check(self, name, *, moving=False, physics=True):
        cmd = self.samples["/cmd_vel"]
        twist = self.samples["/odom"].twist.twist
        state = self.samples["/safety_state"].data
        self.notes[name] = {
            "gate_state": state, "command_linear_mps": cmd.linear.x,
            "actual_linear_mps": twist.linear.x, "actual_angular_rps": twist.angular.z,
            "clock_ns": stamp_ns(self.clock), "interval_peak_command_mps": self.peak_command,
            "interval_peak_speed_mps": self.peak_speed,
        }
        if moving:
            assert self.peak_command > 0.03 and self.peak_speed > 0.02, self.notes[name]
        else:
            assert cmd.linear.x == cmd.angular.z == 0.0, self.notes[name]
            if physics:
                assert abs(twist.linear.x) < 0.01 and abs(twist.angular.z) < 0.05, self.notes[name]

    def run(self):
        self.ready()
        self.advance(1.5)
        self.check("healthy_moving", moving=True)
        old = deepcopy(self.last_command)
        self.advance(0.9, None)
        self.check("command_stream_lost")
        self.advance(0.65, old)
        self.check("old_command_replayed")
        old.stamp = self.clock
        self.advance(0.2, old)
        self.check("repeated_sequence_with_fresh_stamp")
        self.sequence += 1
        old.sequence = self.sequence
        old.stamp = self.clock
        old.localization_stamp = self.samples["/scan"].header.stamp
        self.advance(0.25, old, goal="replacement")
        self.check("command_for_previous_goal")

        self.advance(1.25, goal="replacement")
        self.check("replacement_authorized", moving=True)
        self.advance(1.0, goal="replacement", scan_policy="missing")
        self.check("scan_stream_lost")
        self.advance(0.9, goal="replacement", scan_policy="partial")
        self.check("partial_scan")
        self.advance(1.2, goal="replacement")
        self.check("valid_scan_restored", moving=True)

        previous = deepcopy(self.last_command)
        self.call("pause_physics")
        self.advance(0.75, None)
        paused_clock = stamp_ns(self.clock)
        self.advance(0.35, None)
        assert stamp_ns(self.clock) == paused_clock
        self.check("paused_clock_watchdog", physics=False)
        self.call("unpause_physics")
        self.advance(0.75, previous, goal="replacement")
        self.check("old_command_after_unpause")

        session_before = self.session
        self.call("reset_simulation")
        self.advance(1.5, None)
        assert self.session != session_before
        assert stamp_ns(self.clock) < paused_clock
        previous.stamp = self.clock
        previous.localization_stamp = self.samples["/scan"].header.stamp
        self.advance(0.25, previous, goal="replacement")
        self.check("prior_session_after_clock_reset")
        calculated = self.samples["/calc_odom"]
        values = (calculated.pose.pose.position.x, calculated.pose.pose.position.y,
                  calculated.twist.twist.linear.x, calculated.twist.twist.angular.z)
        assert all(math.isfinite(value) for value in values)
        self.notes["calc_odom_after_reset"] = list(values)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or int(os.environ.get("ROS_DOMAIN_ID", "0")) == 0:
        parser.error("Use a dedicated nonzero localhost-only ROS domain")
    rclpy.init()
    probe = GateProbe()
    try:
        probe.run()
    finally:
        probe.advance(0.4, "zero", goal="replacement")
        args.output.write_text(json.dumps(probe.notes, indent=2) + "\n")
        probe.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
