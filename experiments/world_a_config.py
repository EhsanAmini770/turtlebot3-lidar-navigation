from slam_utils.config import default_config_path, load_config


default_path = default_config_path("navigation_pkg", "navigation_config.py")
CONFIG, _ = load_config(None, default_path)
# Keep the route cost unchanged while sharpening the LiDAR likelihood for localization.
CONFIG["planning"]["likelihood_sigma_scale"] = CONFIG["localization"]["likelihood_sigma_scale"]
CONFIG["localization"]["likelihood_sigma_scale"] = 2.0
# Allow the LiDAR update to correct wheel slip observed during turns.
CONFIG["localization"]["motion_noise"] = [0.40, 0.20, 0.04, 0.01]
# Search at most 0.36 m and 0.90 rad around the prior pose while stationary.
CONFIG["localization"]["recovery_search"] = [0.36, 0.90]
# Require stronger LiDAR agreement at arrival than during motion.
CONFIG["control"]["min_goal_match_fraction"] = 0.70
# Allow for measured localization error within the independent 0.15 m criterion.
CONFIG["control"]["stop_tolerance_m"] = 0.12
