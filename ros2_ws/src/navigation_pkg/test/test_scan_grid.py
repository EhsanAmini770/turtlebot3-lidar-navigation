import math
import unittest

from nav_msgs.msg import MapMetaData
from sensor_msgs.msg import LaserScan

from navigation_pkg.scan_grid import scan_cells


class ScanGridTest(unittest.TestCase):
    grid = MapMetaData(width=12, height=4, resolution=0.10)
    lidar_pose = (0.05, 0.15, 0.0)

    def project(self, distance):
        scan = LaserScan(
            angle_increment=0.10, range_min=0.05, range_max=2.0, ranges=[distance],
        )
        return scan_cells(scan, self.lidar_pose, self.grid, 0.80)

    def test_obstacle_hit_is_occupied_and_cells_behind_it_are_unobserved(self):
        free, hits = self.project(0.49)
        self.assertIn(12 + 2, free)
        self.assertEqual(hits.tolist(), [12 + 5])
        self.assertNotIn(12 + 5, free)
        self.assertNotIn(12 + 6, free)

    def test_later_clear_ray_can_erase_an_old_hit_without_marking_its_range_limit(self):
        for distance in (1.10, math.inf):
            with self.subTest(distance=distance):
                free, hits = self.project(distance)
                self.assertIn(12 + 5, free)
                self.assertEqual(hits.size, 0)
                self.assertNotIn(12 + 9, free)

    def test_invalid_or_too_close_returns_do_not_clear_cells(self):
        for distance in (math.nan, -math.inf, 0.01, 2.10):
            with self.subTest(distance=distance):
                free, hits = self.project(distance)
                self.assertEqual((free.size, hits.size), (0, 0))
