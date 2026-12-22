import math
import unittest
from collections import deque
from unittest.mock import Mock, patch

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from navigation_pkg.safety_gate import SafetyGate
from navigation_pkg.safety_logic import SafetyLimits, ScanClearance


class SafetyGateBrakingTest(unittest.TestCase):
    def setUp(self):
        self.gate = SafetyGate.__new__(SafetyGate)
        self.gate.limits = SafetyLimits()
        self.gate.base_frame = "base_footprint"
        self.gate.clock_ns = 0
        self.gate.measured_linear = 0.0
        self.gate.pending_scans = deque()
        self.gate.pending_odometry = deque()
        self.gate.get_clock = Mock()
        self.gate.get_clock.return_value.now.return_value.nanoseconds = 1_000_000_000
        self.gate._authorization_error = Mock(return_value=None)
        self.gate.last_odom_stamp = None
        self.gate.last_odom_received = -math.inf
        self.gate.brake_samples = None
        self.gate.cmd_pub = Mock()
        self.gate.state_pub = Mock()
        self.now = 10.0
        clock = patch("navigation_pkg.safety_gate.monotonic", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)

    def odometry(self, stamp, linear=0.0, angular=0.0):
        msg = Odometry()
        msg.child_frame_id = "base_footprint"
        msg.header.stamp.nanosec = stamp
        msg.twist.twist.linear.x = linear
        msg.twist.twist.angular.z = angular
        self.gate._use_odometry(msg)

    def step(self, linear, angular):
        self.gate.last_cmd = Twist()
        self.gate.last_cmd.linear.x = linear
        self.gate.last_cmd.angular.z = angular
        self.gate.last_cmd_received = self.now
        self.gate.last_scan_received = self.now
        self.gate.clearance = ScanClearance(0.31, 0.31)
        self.gate.step()
        return self.gate.state_pub.publish.call_args.args[0].data

    def test_obstacle_stop_waits_for_two_new_stationary_samples_before_turning(self):
        self.odometry(1, linear=0.08)
        self.assertEqual(self.step(0.10, 0.20), "STOP obstacle_ahead")
        self.assertEqual(self.step(0.0, 0.70), "STOP obstacle_braking")
        self.gate.cmd_pub.publish.assert_called_with(Twist())

        self.odometry(2)
        self.odometry(2)
        self.assertEqual(self.step(0.0, 0.70), "STOP obstacle_braking")
        self.odometry(3, angular=0.06)
        self.odometry(4)
        self.assertEqual(self.step(0.0, 0.70), "STOP obstacle_braking")
        self.odometry(5)
        self.assertEqual(self.step(0.0, 0.70), "PASS rotation")

    def test_brake_hold_rejects_stale_odometry(self):
        self.assertEqual(self.step(0.10, 0.0), "STOP obstacle_ahead")
        self.odometry(1)
        self.odometry(2)
        self.now += 0.60
        self.assertEqual(self.step(0.0, 0.70), "STOP obstacle_braking")
        self.gate.cmd_pub.publish.assert_called_with(Twist())
