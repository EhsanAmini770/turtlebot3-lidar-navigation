import unittest

from nav_msgs.msg import OccupancyGrid
from navigation_pkg.path_follower import PathFollower
from navigation_pkg.planner import PathPlanner
from slam_utils.types import Pose2D


def grid_with_passage(gap_cells):
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.width = 50
    grid.info.height = 32
    grid.info.resolution = 0.05
    grid.info.origin.orientation.w = 1.0
    gap_start = (grid.info.height - gap_cells) // 2
    grid.data = [
        100 if col == 25 and not gap_start <= row < gap_start + gap_cells else 0
        for row in range(grid.info.height)
        for col in range(grid.info.width)
    ]
    return grid


class PlannerClearanceTests(unittest.TestCase):
    def setUp(self):
        self.start = Pose2D(0.45, 0.80)
        self.goal = Pose2D(2.05, 0.80)
        self.planner = PathPlanner(
            'map', 30, 2, robot_radius_m=0.13, safety_margin_m=0.05
        )

    def test_point_can_pass_where_robot_does_not_fit(self):
        grid = grid_with_passage(6)
        point_planner = PathPlanner('map', 30, 2)
        point_planner.set_map(grid)
        self.assertTrue(point_planner.plan(self.start, self.goal))

        original = list(grid.data)
        self.planner.set_map(grid)
        self.assertEqual(self.planner.plan(self.start, self.goal), [])
        self.assertEqual(list(grid.data), original)

    def test_wide_passage_keeps_the_route_open(self):
        self.planner.set_map(grid_with_passage(14))
        path = self.planner.plan(self.start, self.goal)
        self.assertGreater(len(path), 1)
        for start, end in zip(path, path[1:]):
            self.assertTrue(self.planner.is_segment_clear(start, end))
        self.assertFalse(self.planner.is_segment_clear(Pose2D(0.8, 0.3), Pose2D(1.8, 0.3)))

    def test_unknown_cells_and_map_edges_are_blocked(self):
        grid = grid_with_passage(14)
        grid.data[16 * grid.info.width + 8] = -1
        self.planner.set_map(grid)
        self.assertEqual(self.planner.plan(self.goal, Pose2D(0.425, 0.825)), [])
        self.assertEqual(self.planner.plan(self.goal, Pose2D(0.08, 0.80)), [])
        self.assertEqual(self.planner.plan(self.goal, Pose2D(-0.08, 0.80)), [])


class PathFollowerClearanceTests(unittest.TestCase):
    def test_lookahead_stops_at_the_first_blocked_segment(self):
        follower = PathFollower(lookahead=0.3, max_linear=0.1, max_angular=0.75)
        start = Pose2D(0.0, 0.0)
        goal = Pose2D(0.18, 0.15)
        path = [start, Pose2D(0.05, 0.0), Pose2D(0.10, 0.10), goal]
        original = list(path)

        command = follower.compute_cmd(start, path, goal, lambda _, end: end.x < 0.10)

        self.assertEqual(path, original)
        self.assertEqual(follower.waypoint_index, 1)
        self.assertGreater(command.linear.x, 0.0)
        self.assertAlmostEqual(command.angular.z, 0.0)
        self.assertIsNone(follower.compute_cmd(start, path, goal, lambda *_: False))
