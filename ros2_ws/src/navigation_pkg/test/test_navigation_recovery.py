import unittest
from unittest.mock import Mock

from geometry_msgs.msg import Twist
from rclpy.time import Time

from navigation_pkg.navigation_node import ControlState, NavigationNode
from slam_utils.types import Pose2D


class NavigationRecoveryTest(unittest.TestCase):
    def setUp(self):
        self.node = NavigationNode.__new__(NavigationNode)
        node = self.node
        node.control_state = ControlState.PLANNING
        node.goal = Pose2D(1.0, 0.0)
        node.path = [Pose2D(0.0, 0.0), node.goal]
        node.retry_timeout = 15.0
        node.recovery_started = None
        node.get_clock = Mock()
        node.get_clock.return_value.now.return_value = Time(seconds=20)
        node.localizer = Mock()
        node.localizer.get_pose.return_value = Pose2D(0.0, 0.0)
        node.planner = Mock()
        node.planner.plan.return_value = []
        node.follower = Mock()
        node.cmd_pub = Mock()
        node.gate_session = ""
        node.goal_id = ""
        node._publish_status = Mock()
        node.log = Mock()
        node._publish_path = Mock()
        node._decay_dynamic_obstacles = Mock()
        node._build_aggregated_map = Mock()
        node._sensors_are_fresh = Mock(return_value=True)
        node._update_dynamic_obstacles = Mock(return_value=False)

    def test_failed_replan_holds_then_resumes_the_same_goal(self):
        node = self.node
        goal = node.goal
        node.planning_step()
        self.assertEqual(node.control_state, ControlState.OBSTACLE)
        self.assertEqual(node.goal, goal)
        node.cmd_pub.publish.assert_called_once_with(Twist())

        node.obstacle_step()
        self.assertEqual(node.control_state, ControlState.PLANNING)
        node.planner.plan.return_value = [Pose2D(0.0, 0.0), goal]
        node.planning_step()
        self.assertEqual(node.control_state, ControlState.MOVING)
        self.assertEqual(node.goal, goal)
        self.assertIsNone(node.recovery_started)

    def test_recovery_requires_fresh_sensors_and_expires(self):
        node = self.node
        node.planning_step()
        node._sensors_are_fresh.return_value = False
        node.obstacle_step()
        self.assertEqual(node.control_state, ControlState.OBSTACLE)
        node._update_dynamic_obstacles.assert_not_called()

        node.get_clock.return_value.now.return_value = Time(seconds=35)
        node.obstacle_step()
        self.assertEqual(node.control_state, ControlState.IDLE)
        self.assertIsNone(node.goal)
        node.cmd_pub.publish.assert_called_with(Twist())

    def test_initial_plan_failure_stops_without_recovery(self):
        node = self.node
        node._finish_goal()
        node.goal = Pose2D(2.0, 0.0)
        node.control_state = ControlState.PLANNING
        node.cmd_pub.publish.reset_mock()
        node.planning_step()
        self.assertEqual(node.control_state, ControlState.IDLE)
        self.assertIsNone(node.goal)
        node.cmd_pub.publish.assert_called_once_with(Twist())

    def test_weak_scan_match_at_estimated_goal_stops_with_localization_failure(self):
        node = self.node
        node.control_state = ControlState.MOVING
        node.localizer.get_pose.return_value = node.goal
        node.stop_tolerance_m = 0.12
        node.min_goal_match_fraction = 0.70
        node.scan_update = Mock(match_fraction=0.51)

        node.moving_step()

        node._publish_status.assert_called_once_with("localization_lost")
        node.cmd_pub.publish.assert_called_once_with(Twist())
        self.assertIsNone(node.goal)


if __name__ == "__main__":
    unittest.main()
