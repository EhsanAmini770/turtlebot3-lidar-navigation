import random
from copy import deepcopy
import numpy as np
from slam_utils.resampling import systematic_resample


class particle:
    def __init__(self):
        self.x = (random.random() - 0.5) * 2
        self.y = (random.random() - 0.5) * 2
        self.orientation = random.uniform(-np.pi, np.pi)
        self.weight = 1.0

    def set(self, new_x, new_y, new_orientation):
        """Set the particle position and orientation."""
        self.x = float(new_x)
        self.y = float(new_y)
        self.orientation = float(new_orientation)

    def move_odom(self, odom, noise):
        """Propagate the particle pose in place using noisy odometry."""
        x, y, theta = self.x, self.y, self.orientation
        delta_r1, delta_r2, delta_tr = odom["r1"], odom["r2"], odom["t"]
        alfa1, alfa2, alfa3, alfa4 = noise[0], noise[1], noise[2], noise[3]

        delta_r1_hat = delta_r1 + np.random.normal(
            0, alfa1 * np.abs(delta_r1) + alfa2 * np.abs(delta_tr)
        )
        delta_tr_hat = delta_tr + np.random.normal(
            0, alfa3 * np.abs(delta_tr) + alfa4 * (np.abs(delta_r1) + np.abs(delta_r2))
        )
        delta_r2_hat = delta_r2 + np.random.normal(
            0, alfa1 * np.abs(delta_r2) + alfa2 * np.abs(delta_tr)
        )

        x_new = x + delta_tr_hat * np.cos(theta + delta_r1_hat)
        y_new = y + delta_tr_hat * np.sin(theta + delta_r1_hat)
        theta_new = theta + delta_r1_hat + delta_r2_hat

        self.set(x_new, y_new, theta_new)

    def set_weight(self, weight):
        """Set the particle weight."""
        self.weight = float(weight)


class RobotFunctions:
    def __init__(self, num_particles, motion_noise, angle_offset):
        self.num_particles = int(num_particles) if num_particles else 0
        self.motion_noise = motion_noise
        self.angle_offset = angle_offset
        self.particles = []
        self.weights = np.array([])

        if self.num_particles > 0:
            for _ in range(self.num_particles):
                self.particles.append(particle())

            self.weights = np.ones(self.num_particles) / self.num_particles

    def get_weights(self):
        return self.weights

    def get_particle_states(self):
        samples = np.array([[p.x, p.y, p.orientation] for p in self.particles])
        return samples

    def move_particles(self, deltas):
        for part in self.particles:
            part.move_odom(deltas, self.motion_noise)

    def get_selected_state(self):
        """Return the weighted mean pose as x, y, and heading."""
        xs, ys, thetas = zip(*self.get_particle_states())
        weights = self.get_weights()
        xs, ys, thetas, weights = (
            np.asarray(xs),
            np.asarray(ys),
            np.asarray(thetas),
            np.asarray(weights),
        )

        wsum = np.sum(weights)
        w_normalized = weights / wsum

        x_hat = np.average(xs, weights=w_normalized)
        y_hat = np.average(ys, weights=w_normalized)

        sin_sum = np.sum(w_normalized * np.sin(thetas))
        cos_sum = np.sum(w_normalized * np.cos(thetas))
        theta_hat = np.arctan2(sin_sum, cos_sum)
        theta_hat = (theta_hat + np.pi) % (2 * np.pi) - np.pi

        return [float(x_hat), float(y_hat), float(theta_hat)]

    def score_poses(self, data, map_data, grid, known, distances, sensor_pose, states):
        """Measure static-map agreement for candidate poses from a LiDAR scan."""
        ranges = np.asarray(data.ranges)
        valid = np.isfinite(ranges) & (ranges >= data.range_min) & (ranges <= data.range_max)
        count = int(valid.sum())
        if count < 20 or not len(states):
            return None
        angles = data.angle_min + np.flatnonzero(valid) * data.angle_increment + self.angle_offset
        scan_x = sensor_pose.x + ranges[valid] * np.cos(angles + sensor_pose.theta)
        scan_y = sensor_pose.y + ranges[valid] * np.sin(angles + sensor_pose.theta)
        x, y, yaw = states.T
        c, s = np.cos(yaw[:, None]), np.sin(yaw[:, None])
        res = map_data.info.resolution
        ox = map_data.info.origin.position.x
        oy = map_data.info.origin.position.y
        ix = np.floor((x[:, None] + c * scan_x - s * scan_y - ox) / res).astype(int)
        iy = np.floor((y[:, None] + s * scan_x + c * scan_y - oy) / res).astype(int)
        inside = (ix >= 0) & (ix < grid.shape[1]) & (iy >= 0) & (iy < grid.shape[0])
        ix = ix.clip(0, grid.shape[1] - 1)
        iy = iy.clip(0, grid.shape[0] - 1)
        observed = inside & known[iy, ix]
        known_count = observed.sum(axis=1)
        near = (observed & (distances[iy, ix] <= 0.20)).sum(axis=1)
        likelihood = np.where(observed, grid[iy, ix], 0).sum(axis=1)
        return count, known_count, near / count, likelihood

    def update_particles(self, data, map_data, grid, known, distances, sensor_pose):
        """Weight particles from lidar and resample the particle set."""
        scores = self.score_poses(
            data, map_data, grid, known, distances, sensor_pose, self.get_particle_states(),
        )
        if scores is None:
            return None
        count, known_count, fraction, likelihood = scores
        eligible = (known_count >= max(20, count * 0.25)) & (fraction >= 0.35)
        weights = likelihood / np.maximum(known_count, 1)
        weights[~eligible] = 0.0
        best = int(np.argmax(weights))
        if weights[best] <= 0.0:
            return None
        evidence = (count, int(known_count[best]), float(fraction[best]), float(weights[best]))
        idxs = systematic_resample(weights)
        self.particles = [deepcopy(self.particles[j]) for j in idxs]
        for particles in self.particles:
            particles.weight = 1.0 / len(self.particles)
        return evidence

    def scan_refererence(
        self, ranges, range_min, range_max, angle_min, angle_increment, last_odom
    ):
        """Project valid lidar ranges into map-frame x and y coordinates."""
        angles = angle_min + np.arange(len(ranges)) * angle_increment
        valid_ranges_mask = (ranges >= range_min) & (ranges <= range_max)

        ranges = ranges[valid_ranges_mask]
        angles = angles[valid_ranges_mask]

        tx, ty, theta_robot = last_odom
        lidar_theta = self.angle_offset

        lidar_robot_transformation = np.array(
            [
                [np.cos(lidar_theta), -np.sin(lidar_theta), 0],
                [np.sin(lidar_theta), np.cos(lidar_theta), 0],
                [0, 0, 1],
            ]
        )

        robot_global_transformation = np.array(
            [
                [np.cos(theta_robot), -np.sin(theta_robot), tx],
                [np.sin(theta_robot), np.cos(theta_robot), ty],
                [0, 0, 1],
            ]
        )

        x_scans = ranges * np.cos(angles)
        y_scans = ranges * np.sin(angles)
        homogeneous_points_lidar = np.vstack([x_scans, y_scans, np.ones_like(y_scans)])

        robot_points = lidar_robot_transformation @ homogeneous_points_lidar
        global_points = robot_global_transformation @ robot_points

        points_map = [global_points[0, :], global_points[1, :]]

        return points_map
