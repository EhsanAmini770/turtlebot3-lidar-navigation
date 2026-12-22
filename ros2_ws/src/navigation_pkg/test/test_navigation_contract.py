from copy import deepcopy
from pathlib import Path
import pickle
from unittest.mock import Mock

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from custom_msgs.msg import NavigationCommand
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.clock import ClockType
from rclpy.time import Time as ClockTime
from sensor_msgs.msg import LaserScan

from navigation_pkg.localization import LocalizationModule
from navigation_pkg.navigation_node import ControlState, NavigationNode
from navigation_pkg.planner import PathPlanner
from navigation_pkg.safety_gate import command_error
from slam_utils.map_io import load_pickle_map, map_fingerprint, save_pickle_map
from slam_utils.pose_history import PoseHistory
from slam_utils.types import Pose2D


def simple_map():
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.height = grid.info.width = 4
    grid.info.resolution = 0.1
    grid.info.origin.orientation.w = 1.0
    grid.data = [-1, 100, *([0] * 14)]
    return grid


def test_map_identity_excludes_time_and_includes_geometry():
    grid = simple_map()
    original = map_fingerprint(grid)
    grid.header.stamp.sec = 15
    grid.info.map_load_time.sec = 14
    assert map_fingerprint(grid) == original
    grid.info.origin.position.x = 0.1
    assert map_fingerprint(grid) != original
    grid.info.origin.orientation.z = 1.0
    grid.info.origin.orientation.w = 0.0
    with pytest.raises(ValueError, match="Rotated"):
        map_fingerprint(grid)


def test_invalid_or_interrupted_map_save_preserves_last_file(tmp_path, monkeypatch):
    path = tmp_path / "world_a.pkl"
    grid = simple_map()
    save_pickle_map(grid, path)
    old = path.read_bytes()
    assert load_pickle_map(path, "map").data == grid.data
    grid.data = [0]
    with pytest.raises(ValueError):
        save_pickle_map(grid, path)
    assert path.read_bytes() == old
    grid = simple_map()

    def interrupted(*_args):
        raise OSError("rename interrupted")

    monkeypatch.setattr("slam_utils.map_io.os.replace", interrupted)
    with pytest.raises(OSError):
        save_pickle_map(grid, path)
    assert path.read_bytes() == old
    assert list(tmp_path.iterdir()) == [path]


def test_map_load_rejects_executable_payload(tmp_path):
    marker = tmp_path / "executed"

    class ExecutableMap:
        def __reduce__(self):
            return Path.write_text, (marker, "unsafe map")

    path = tmp_path / "unsafe.pkl"
    path.write_bytes(pickle.dumps(ExecutableMap()))
    with pytest.raises(ValueError, match="Unsupported map pickle instruction"):
        load_pickle_map(path, "map")
    assert not marker.exists()


def test_pose_interpolation_wraps_yaw_and_rejects_reordering():
    history = PoseHistory()
    assert history.append(100, Pose2D(0.0, 1.0, 3.1))
    assert history.append(200, Pose2D(1.0, 1.0, -3.1))
    assert not history.append(150, Pose2D(4.0, 2.0, 0.0))
    pose = history.at(150)
    assert pose.x == 0.5 and abs(pose.theta) > 3.13
    assert history.at(99) is None and history.at(201) is None


def test_invalid_scan_cannot_validate_stationary_seed():
    localizer = LocalizationModule(4, [0.0] * 4, 6.0, 0.0)
    localizer.set_map(simple_map())
    seed = Pose2D(0.1, 0.1)
    localizer.set_pose_estimate(seed)
    localizer.handle_odometry(1_000_000_000, seed)
    scan = LaserScan(
        angle_increment=0.02, range_min=0.12, range_max=3.5, ranges=[float("nan")] * 360,
    )
    scan.header.stamp.sec = 1
    assert localizer.handle_scan(scan, Pose2D(-0.032, 0.0)) is None
    assert localizer.get_pose() == seed


def test_localization_models_reverse_odometry_without_half_turns():
    localizer = LocalizationModule(4, [0.0] * 4, 6.0, 0.0)
    localizer.set_pose_estimate(Pose2D(0.0, 0.0))
    localizer.robot.move_particles = Mock()
    localizer.handle_odometry(100, Pose2D(0.0, 0.0))
    localizer.handle_odometry(200, Pose2D(-0.01, 0.0))
    localizer.robot.move_particles.assert_called_once_with({"r1": 0.0, "t": -0.01, "r2": 0.0})


def test_local_recovery_waits_for_a_distinct_confirming_scan():
    localizer = LocalizationModule(4, [0.0] * 4, 6.0, 0.0, recovery_search=(0.36, 0.9))
    localizer.set_map(simple_map())
    seed = Pose2D(0.1, 0.1)
    localizer.set_pose_estimate(seed)
    for stamp in range(1_000_000_000, 1_700_000_000, 100_000_000):
        localizer.handle_odometry(stamp, seed)
    evidence = (360, 360, 0.92, 0.88)
    localizer.robot.update_particles = Mock(side_effect=[evidence, None, evidence])
    target = np.array([0.22, 0.1, 0.3])
    localizer._recovery_scores = lambda scan, sensor, states: np.exp(
        -np.sum((states - target)**2, axis=1) / 0.004,
    )
    scan = LaserScan(angle_increment=0.02, range_min=0.12, range_max=3.5, ranges=[1.0] * 360)
    lidar = Pose2D(-0.032, 0.0)
    scan.header.stamp.sec = 1
    assert not localizer.handle_scan(scan, lidar).recovered
    scan.header.stamp.nanosec = 200_000_000
    assert localizer.handle_scan(scan, lidar) is None
    assert localizer.recovery_pending and localizer.get_pose().theta == pytest.approx(0.3)
    assert localizer.handle_scan(scan, lidar) is None
    scan.header.stamp.nanosec = 400_000_000
    assert localizer.handle_scan(scan, lidar).recovered


def test_decay_never_converts_unknown_to_free():
    node = NavigationNode.__new__(NavigationNode)
    node.initial_map = simple_map()
    node.planner = type("Planner", (), {"occupancy_threshold": 30})()
    node.dynamic_obstacles = np.full(16, 29.0, dtype=np.float32)
    assert node._build_aggregated_map().data[0] == -1
    node.dynamic_obstacles[0] = 30.0
    assert node._build_aggregated_map().data[0] == 30


def test_stamped_navigation_command_rejects_old_session_sequence_and_time():
    command = NavigationCommand(gate_session="old", goal_id="goal", sequence=9, stamp=Time(sec=1))
    assert command_error(command, "new", 0, 1_100_000_000, 0.35) == "command_session"
    assert command_error(command, "old", 9, 1_100_000_000, 0.35) == "command_replay"
    assert command_error(command, "old", 1, 1_400_000_000, 0.35) == "command_source_stale"
    assert command_error(command, "old", 1, 900_000_000, 0.35) == "command_source_stale"
    assert command_error(command, "old", 1, 1_100_000_000, 0.35) is None


def active_navigation():
    node = NavigationNode.__new__(NavigationNode)
    node.initial_map = simple_map()
    node.map_id = map_fingerprint(node.initial_map)
    node.map_frame = "map"
    node.goal = Pose2D(0.1, 0.2)
    node.goal_id = "previous"
    node.path = [node.goal]
    node.control_state = ControlState.MOVING
    node.gate_session = "test"
    node.planner = Mock(upsample_factor=1)
    node.localizer = Mock()
    node.log = Mock()
    node.get_clock = Mock()
    node.get_clock.return_value.clock_type = ClockType.ROS_TIME
    node.get_clock.return_value.now.return_value = ClockTime(seconds=2)
    node._command = Mock()
    node._publish_path = Mock()
    node._publish_status = Mock()
    node._initialize_dynamic_obstacles = Mock()
    node._sensors_are_fresh = Mock(return_value=True)
    return node


def test_identical_map_keeps_route_and_real_change_clears_navigation():
    node = active_navigation()
    repeated = deepcopy(node.initial_map)
    repeated.header.stamp.sec = 12
    node.map_callback(repeated)
    assert node.control_state == ControlState.MOVING
    node._command.assert_not_called()
    repeated.info.origin.position.x = 0.1
    node.map_callback(repeated)
    assert node.goal is None and node.path == [] and node.scan_update is None
    node._command.assert_called_once_with(Twist())
    node.localizer.set_map.assert_called_once_with(repeated)
    node._publish_status.assert_called_once_with("map_changed")


def test_new_goal_or_initial_pose_clears_old_route():
    node = active_navigation()
    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.pose.position.x = 0.3
    goal.pose.orientation.w = 1.0
    node.goal_callback(goal)
    assert node.path == [] and node.goal.x == 0.3 and node.goal_id != "previous"
    assert [call.args[0] for call in node._publish_status.call_args_list] == [
        "goal_cancelled", "goal_accepted",
    ]
    initial = PoseWithCovarianceStamped()
    initial.header.frame_id = "map"
    initial.pose.pose.orientation.w = 1.0
    node.initial_pose_callback(initial)
    assert node.goal is None and node.path == [] and node.scan_update is None
    assert node._command.call_count == 2


def test_planner_rejects_outside_or_occupied_goal():
    planner = PathPlanner("map", 30, 1)
    planner.set_map(simple_map())
    start = Pose2D(0.25, 0.25)
    assert planner.plan(start, Pose2D(0.15, 0.05)) == []
    assert planner.plan(start, Pose2D(2.0, 2.0)) == []
