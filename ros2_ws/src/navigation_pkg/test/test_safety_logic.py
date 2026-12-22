import math
import unittest

from navigation_pkg.safety_logic import (
    SafetyLimits,
    ScanClearance,
    filter_command,
    measure_clearance,
)


class SafetyLogicTest(unittest.TestCase):
    limits = SafetyLimits()

    def decide(self, distance, linear=0.1, angular=0.0, scan_age=0.0, cmd_age=0.0):
        return filter_command(
            linear, angular, ScanClearance(distance, distance),
            scan_age, cmd_age, self.limits,
        )

    def scan(self, returns, angle_increment=math.tau / 360, lidar_x=0.0):
        readings = [math.inf] * 360
        for index, distance in returns.items():
            readings[index] = distance
        return measure_clearance(
            readings, 0.0, angle_increment, 0.12, 3.5,
            (lidar_x, 0.0, 0.0), self.limits,
        )

    def test_stop_zeroes_both_commands_inside_stop_distance(self):
        for distance in (0.20, self.limits.stop_distance_m):
            with self.subTest(distance=distance):
                result = self.decide(distance, angular=0.4)
                self.assertEqual(result.state, "STOP")
                self.assertEqual((result.linear, result.angular), (0.0, 0.0))

    def test_slow_and_pass_clamp_speed(self):
        distance = (self.limits.stop_distance_m + self.limits.slow_distance_m) / 2
        slow = self.decide(distance, linear=0.5, angular=-1.2)
        self.assertEqual(slow.state, "SLOW")
        self.assertAlmostEqual(slow.linear, 0.05)
        self.assertEqual(slow.angular, -0.75)
        clear = self.decide(0.9, linear=0.5, angular=1.2)
        self.assertEqual(clear.state, "PASS")
        self.assertEqual((clear.linear, clear.angular), (0.1, 0.75))

    def test_stale_scan_and_command_each_stop_motion(self):
        scan_stale = self.decide(0.9, scan_age=self.limits.scan_timeout_s)
        cmd_stale = self.decide(0.9, cmd_age=self.limits.cmd_timeout_s)
        self.assertEqual(scan_stale.reason, "scan_stale")
        self.assertEqual(cmd_stale.reason, "command_stale")
        for result in (scan_stale, cmd_stale):
            self.assertEqual((result.state, result.linear, result.angular), ("STOP", 0.0, 0.0))

    def test_reverse_and_nonfinite_commands_stop(self):
        self.assertEqual(self.decide(0.9, linear=-0.1).reason, "reverse_disabled")
        self.assertEqual(self.decide(0.9, angular=math.nan).reason, "invalid_command")

    def test_turn_requires_radial_clearance_and_can_turn_away_from_forward_stop(self):
        self.assertEqual(
            self.decide(self.limits.footprint_radius_m, linear=0.0, angular=0.4).reason,
            "rotation_clearance",
        )
        result = self.decide(0.25, linear=0.0, angular=0.4)
        self.assertEqual((result.reason, result.linear, result.angular), ("rotation", 0.0, 0.4))

    def test_scan_ignores_side_and_rear_for_forward_motion(self):
        clearance = self.scan({0: 1.2, 90: 0.21, 180: 0.14})
        self.assertAlmostEqual(clearance.forward_m, 1.2)
        self.assertAlmostEqual(clearance.rotation_m, 0.14)

    def test_scan_wraps_angles_and_accounts_for_lidar_offset(self):
        clearance = self.scan({359: 0.36}, lidar_x=-0.032)
        self.assertAlmostEqual(clearance.forward_m, 0.36 * math.cos(math.tau / 360) - 0.032)
        self.assertEqual(self.decide(clearance.forward_m).reason, "obstacle_ahead")

    def test_forward_visibility_and_invalid_scan_fail_closed(self):
        for clearance in (
            self.scan({}),
            self.scan({0: math.nan, 1: 1.2}),
            self.scan({0: 0.4}, angle_increment=0.0),
        ):
            with self.subTest(clearance=clearance):
                result = filter_command(0.1, 0.0, clearance, 0.0, 0.0, self.limits)
                self.assertEqual(result.reason, "forward_scan_invalid")
                self.assertEqual(result.linear, 0.0)

    def test_clear_front_of_valid_full_scan_allows_forward_motion(self):
        readings = [math.inf] * 360
        readings[90] = readings[180] = readings[270] = 2.5
        step = math.tau / 360
        clearance = measure_clearance(
            readings, 0.0, step, 0.12, 3.5, (-0.032, 0.0, 0.0), self.limits,
            angle_max=359 * step,
        )
        result = filter_command(0.1, 0.0, clearance, 0.0, 0.0, self.limits)
        self.assertEqual((result.state, result.linear), ("PASS", 0.1))

    def test_turn_stops_with_incomplete_scan(self):
        clearance = measure_clearance(
            [1.2] * 180, -math.pi / 2, math.tau / 360, 0.12, 3.5,
            (0.0, 0.0, 0.0), self.limits,
        )
        result = filter_command(0.0, 0.4, clearance, 0.0, 0.0, self.limits)
        self.assertEqual((result.reason, result.angular), ("rotation_clearance", 0.0))

    def test_production_scan_checks_span_and_rejects_invalid_sectors(self):
        step = math.tau / 360
        good = [1.0] * 360
        cases = (
            (good[:180], step, 179 * step),
            (good[:36], math.tau / 36, 35 * math.tau / 36),
            (good, step, math.pi),
            (good[:100] + [math.nan] + good[101:], step, 359 * step),
            ([math.inf] * 360, step, 359 * step),
        )
        for ranges, inc, angle_max in cases:
            with self.subTest(beams=len(ranges), angle_max=angle_max):
                clearance = measure_clearance(
                    ranges, 0.0, inc, 0.12, 3.5, (-0.032, 0.0, 0.0), self.limits,
                    angle_max=angle_max,
                )
                self.assertEqual(clearance, ScanClearance())

    def test_front_side_point_in_footprint_stops_a_straight_command(self):
        readings = [math.inf] * 360
        readings[0] = 1.4
        readings[45] = 0.24
        step = math.tau / 360
        clearance = measure_clearance(
            readings, 0.0, step, 0.12, 3.5, (-0.032, 0.0, 0.0), self.limits,
            angle_max=359 * step,
        )
        result = filter_command(0.10, 0.0, clearance, 0.0, 0.0, self.limits)
        self.assertEqual((result.state, result.reason), ("STOP", "obstacle_ahead"))


if __name__ == "__main__":
    unittest.main()
