"""Particle-filter localization on a static map using time-aligned scan endpoints."""

from dataclasses import dataclass
import math

import numpy as np
from geometry_msgs.msg import PoseStamped
from scipy.ndimage import distance_transform_edt
from slam_utils.geometry import wrap_angle, yaw_to_quaternion
from slam_utils.motion import compute_motion_delta
from slam_utils.pose_history import PoseHistory, compose_pose, relative_pose, stamp_ns
from slam_utils.types import MotionDelta, Pose2D
from .robot_functions import RobotFunctions
from .utils import create_pointcloud2


RECOVERY_MATCH_FRACTION = 0.70


@dataclass(frozen=True)
class ScanUpdate:
    pose: Pose2D
    valid_beams: int
    known_beams: int
    match_fraction: float
    likelihood: float
    recovered: bool = False


class LocalizationModule:
    def __init__(self, num_particles, motion_noise, likelihood_sigma_scale, angle_offset,
                 occupancy_threshold=30, *, recovery_search=None):
        if (
            not 1 <= num_particles <= 2000
            or len(motion_noise) != 4
            or any(not math.isfinite(value) or value < 0 for value in motion_noise)
            or not math.isfinite(likelihood_sigma_scale)
            or likelihood_sigma_scale <= 0
            or not math.isfinite(angle_offset)
        ):
            raise ValueError("Invalid particle filter configuration")
        self.likelihood_sigma_scale = likelihood_sigma_scale
        self.angle_offset = angle_offset
        self.occupancy_threshold = occupancy_threshold
        self.robot = RobotFunctions(num_particles, motion_noise, angle_offset)
        self.odom = PoseHistory()
        self.estimated_pose = None
        self.map_data = None
        self.recovery_search = recovery_search
        self.recovery_offsets = None
        if recovery_search is not None:
            xy, yaw = recovery_search
            if not 0 < xy <= 0.5 or not 0 < yaw <= math.pi / 2:
                raise ValueError("Invalid bounded localization recovery search")
            offsets = np.meshgrid(np.linspace(-xy, xy, 7), np.linspace(-xy, xy, 7),
                                  np.linspace(-yaw, yaw, 13), indexing="ij")
            states = np.stack(offsets, axis=-1).reshape(-1, 3)
            self.recovery_offsets = states[np.hypot(states[:, 0], states[:, 1]) <= xy + 1e-9]
        self.reset()

    def reset(self):
        self.estimated_pose = None
        self.odom.clear()
        self.previously_localized = False
        self.recovery_pending = False
        self.last_recovery_ns = -math.inf

    def set_pose_estimate(self, pose):
        self.reset()
        self._seed_particles(pose)

    def _seed_particles(self, pose):
        for particle in self.robot.particles:
            particle.set(pose.x, pose.y, pose.theta)
        self.robot.weights.fill(1.0 / len(self.robot.particles))
        self.estimated_pose = pose

    def set_map(self, msg):
        self.reset()
        cells = np.asarray(msg.data).reshape(msg.info.height, msg.info.width)
        self.known = cells >= 0
        occupied = cells >= self.occupancy_threshold
        self.distances = (
            distance_transform_edt(~occupied) * msg.info.resolution
            if occupied.any() else np.full(cells.shape, math.inf)
        )
        sigma = self.likelihood_sigma_scale * msg.info.resolution
        self.grid = np.exp(-0.5 * (self.distances / sigma)**2)
        self.map_data = msg

    def handle_odometry(self, stamp, pose):
        previous = self.odom.latest
        if not self.odom.append(stamp, pose):
            return False
        if previous is not None and self.estimated_pose is not None:
            old = previous[1]
            delta = compute_motion_delta((old.x, old.y, old.theta), (pose.x, pose.y, pose.theta))
            if abs(delta.r1) > math.pi / 2:
                # A reverse displacement should not inject noise from two half-turns.
                delta = MotionDelta(
                    wrap_angle(delta.r1 + math.pi), -delta.t, wrap_angle(delta.r2 + math.pi),
                )
            if delta.t or delta.r1 or delta.r2:
                self.robot.move_particles({"t": delta.t, "r1": delta.r1, "r2": delta.r2})
                self.estimated_pose = Pose2D(*self.robot.get_selected_state())
        return True

    def handle_scan(self, data, lidar):
        if self.estimated_pose is None or self.map_data is None:
            return None
        if (
            not all(math.isfinite(value) for value in (
                data.angle_min, data.angle_increment, data.range_min, data.range_max,
                data.time_increment, lidar.x, lidar.y, lidar.theta,
            ))
            or not 0 < abs(data.angle_increment) <= 0.05
            or not 0 < data.range_min < data.range_max
            or not 0 <= data.time_increment * len(data.ranges) <= 0.01
            or not 20 <= len(data.ranges) <= 2000
        ):
            return None
        scan_stamp = stamp_ns(data.header.stamp)
        if self.recovery_pending and scan_stamp <= self.last_recovery_ns:
            return None
        scan_odom = self.odom.at(scan_stamp)
        if scan_odom is None:
            return None
        scan_from_latest = relative_pose(self.odom.latest[1], scan_odom)
        sensor_pose = compose_pose(scan_from_latest, lidar)
        evidence = self.robot.update_particles(
            data, self.map_data, self.grid, self.known, self.distances, sensor_pose,
        )
        if evidence is None or (self.recovery_pending and evidence[2] < RECOVERY_MATCH_FRACTION):
            self._recover_while_stationary(data, sensor_pose, scan_stamp)
            return None
        recovered = self.recovery_pending
        self.recovery_pending = False
        self.previously_localized |= evidence[2] >= RECOVERY_MATCH_FRACTION
        self.estimated_pose = Pose2D(*self.robot.get_selected_state())
        return ScanUpdate(
            compose_pose(self.estimated_pose, scan_from_latest), *evidence, recovered,
        )

    def _recover_while_stationary(self, scan, sensor_pose, scan_stamp):
        if self.recovery_offsets is None or not self.previously_localized:
            return
        latest_stamp, _ = self.odom.latest
        stationary_since = latest_stamp - 300_000_000
        previous = self.odom.at(stationary_since)
        if (
            previous is None
            or scan_stamp - self.last_recovery_ns < 500_000_000
        ):
            return
        if any(
            math.hypot(pose.x - previous.x, pose.y - previous.y) > 0.005
            or abs(wrap_angle(pose.theta - previous.theta)) > 0.02
            for stamp, pose in self.odom.samples if stamp >= stationary_since
        ):
            return
        self.last_recovery_ns = scan_stamp
        pose = self.estimated_pose
        prior = np.array([pose.x, pose.y, pose.theta])
        coarse = prior + self.recovery_offsets
        scores = self._recovery_scores(scan, sensor_pose, coarse)
        best = int(np.argmax(scores))
        if scores[best] <= 0.0:
            return
        fine = coarse[best] + self.recovery_offsets / 3.0
        offsets = fine - prior
        xy, yaw = self.recovery_search
        fine = fine[(np.hypot(offsets[:, 0], offsets[:, 1]) <= xy + 1e-9)
                    & (np.abs(offsets[:, 2]) <= yaw + 1e-9)]
        fine_scores = self._recovery_scores(scan, sensor_pose, fine)
        winner = int(np.argmax(fine_scores))
        candidate = fine[winner]
        separation = coarse - candidate
        separate = (np.hypot(separation[:, 0], separation[:, 1]) > 0.18) | (
            np.abs(separation[:, 2]) > 0.26
        )
        if np.any(scores[separate] >= fine_scores[winner] - 0.03):
            return
        self._seed_particles(Pose2D(candidate[0], candidate[1], wrap_angle(candidate[2])))
        self.recovery_pending = True

    def _recovery_scores(self, scan, sensor_pose, states):
        scores = self.robot.score_poses(
            scan, self.map_data, self.grid, self.known, self.distances, sensor_pose, states,
        )
        if scores is None:
            return np.zeros(len(states))
        count, _, matches, likelihood = scores
        info = self.map_data.info
        x = np.floor((states[:, 0] - info.origin.position.x) / info.resolution).astype(int)
        y = np.floor((states[:, 1] - info.origin.position.y) / info.resolution).astype(int)
        inside = (x >= 0) & (x < info.width) & (y >= 0) & (y < info.height)
        x = x.clip(0, info.width - 1)
        y = y.clip(0, info.height - 1)
        free = inside & self.known[y, x] & (self.distances[y, x] > 0)
        return np.where(free & (matches >= RECOVERY_MATCH_FRACTION), likelihood / count, 0.0)

    def get_pose(self):
        return self.estimated_pose

    def consume_visualization(self, frame_id, stamp, pose):
        cloud = create_pointcloud2(
            self.robot.get_particle_states(), self.robot.get_weights(), frame_id, stamp,
        )
        estimate = PoseStamped()
        estimate.header.frame_id = frame_id
        estimate.header.stamp = stamp
        estimate.pose.position.x = pose.x
        estimate.pose.position.y = pose.y
        estimate.pose.orientation = yaw_to_quaternion(pose.theta)
        return cloud, estimate
