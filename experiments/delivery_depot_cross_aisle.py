"""Navigation settings used for the longer cross-aisle routes."""

from pathlib import Path

from slam_utils.config import load_config

CONFIG, _ = load_config(None, Path(__file__).with_name("delivery_depot_config.py"))
CONFIG["control"]["stop_tolerance_m"] = 0.09
CONFIG["localization"].update(
    motion_noise=[0.10, 0.08, 0.04, 0.01],
    likelihood_sigma_scale=2.5,
)
CONFIG["obstacle"].update(
    static_match_distance_m=0.22,
    max_detection_range_m=0.82,
    replan_period_sec=0.50,
)
