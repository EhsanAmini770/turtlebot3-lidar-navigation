CONFIG = {
    "robot": {
        "angle_offset": 0.0,
        "base_frame": "base_footprint",
    },
    "map": {
        "topic": "/static_map",
        "frame_id": "map",
        "map_file_name": None,
        "publish_loaded_map": True,
        "publish_period_sec": 1.0,
    },
    "topics": {
        "initial_pose": "/initialpose",
        "goal_pose": "/goal_pose",
        "odom": "/wheel_odom",
        "path": "/planned_path",
        "map": "/static_map",
        "scan": "/scan",
        "particles": "/particle_cloud",
        "pose_estimate": "/particle_pose",
    },
    "localization": {
        "num_particles": 500,
        "motion_noise": [0.2, 0.2, 0.02, 0.02],
        "likelihood_sigma_scale": 6.0,
    },
    "planning": {
        "occupancy_threshold": 30,
        "goal_tolerance": 0.15,
        "upsample_factor": 2,
        "robot_radius_m": 0.13,
        "safety_margin_m": 0.05,
    },
    "obstacle": {
        "replan_period_sec": 1.0,
        "retry_timeout_sec": 15.0,
        "static_match_distance_m": 0.13,
        "max_detection_range_m": 0.80,
        "decay_per_sec": 0.1,
    },
    "control": {
        "lookahead_dist": 0.3,
        "max_linear": 0.1,
        "max_angular": 0.75,
        "sensor_timeout_s": 0.75,
    },
    "safety": {
        "stop_distance_m": 0.40,
        "slow_distance_m": 0.65,
        "front_half_angle_rad": 0.60,
        "scan_timeout_s": 0.55,
        "cmd_timeout_s": 0.35,
    },
    "timing": {
        "update_rate_hz": 10.0,
        "likelihood_publish_period_sec": 1.0,
    },
}
