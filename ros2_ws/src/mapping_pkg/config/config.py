import numpy as np

CONFIG = {
    "slam": {
        "num_particles": 240,
        "odom_noise": [0.2, 0.2, 0.02, 0.02],
        "initial_pose": [0.0, 0.0, 0.0],
    },
    "grid": {
        "size": 200,
        "resolution": 0.065,
    },
    "sensor_model": {
        "z_hit": 0.9,
        "z_rand": 0.4,
        "occ_prob": 0.9,
        "free_prob": 0.4,
        "l_min": -10.0,
        "l_max": 10.0,
    },
    "scan_processing": {
        "particle_ray_skip_max": 20,
        "front_view_half_angle_rad": np.pi,
        "front_view_center_rad": 0.0,
        "sensor_yaw_offset_rad": 0.0,
        "ray_density_decay_power": 2.0,
        "center_ray_skip_min": 10,
    },
    "motion_update": {
        "min_translation": 0.03,
        "min_rotation": 0.03,
    },
    "timing": {
        "publish_period_sec": 0.1,
    },
    "map_saving": {
        "interval_sec": 5.0,
        "path": "~/ros2_fastslam_maps/latest_map.pkl",
    },
    "path": {
        "max_points": 2000,
    },
    "logging": {
        "delta_threshold": 0.001,
        "scan_log_every": 10,
    },
}
